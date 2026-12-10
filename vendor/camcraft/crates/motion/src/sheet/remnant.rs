//! The final phase of a sheet cut (#4588): the skeleton chops and the remnant crop cut, laid after every part cut and judged by the kerf law.
//! Provenance: plate cropping and skeleton cut-up as the public Hypertherm ProNest and SigmaNEST documentation describe them (behaviour only), with the pierce and travel pattern of the shared sheet kernel; our own code.
//!
//! The cuts come from `camcraft_geometry::nesting::remnant`. Here they
//! become moves: per cut, the dark travel at the clearance plane, the
//! descent to the cut plane and the lit feeds along its centre line.
//! The part moves stay the unchanged head of the path, so no final cut
//! can run before a part is cut.
//!
//! An open run of a profile operation is not judged by the kerf law. A
//! final cut always is: a lit move whose kerf would reach a part is
//! refused by name, never trimmed here and never posted.

use camcraft_geometry::nesting::remnant::{FinalCut, FinalCutKind};

use crate::cl::{ContourRole, MoveKind, PathBuilder, Toolpath, TorchSpan};
use crate::geo2d::{Point2, Region, point_segment_distance, segment_gap};
use crate::geometry::Point3;
use crate::machining2d::GenError;

use super::laws::FIT_TOL;
use super::ring::dist;
use super::Voice;

/// How close (mm) a lit move's kerf may come to the part before the law
/// refuses it: the same figure as the plasma and waterjet kerf laws.
pub const KERF_TOL: f64 = 0.025;

/// What the final phase reads, in plain numbers (mm, mm/min).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FinalPhase {
    /// The kerf width of the part cuts.
    pub kerf: f64,
    /// The cut feed. `None` leaves the feed to the controller, which
    /// only a plasma path cut with the controller's feed permits.
    pub feed: Option<f64>,
    pub clearance_z: f64,
    /// The plane the lit moves ride (the sheet top).
    pub cut_z: f64,
    /// How much coarser than the importer's promise the model is, mm
    /// (#1053): the law gives it back out of [`KERF_TOL`].
    pub model_excess: f64,
    pub voice: Voice,
}

/// One lit final cut: its kind and its first and last move in the path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FinalSpan {
    pub kind: FinalCutKind,
    pub on: usize,
    pub off: usize,
}

/// The part cuts with the final phase behind them, and where each
/// final cut is lit.
#[derive(Clone, Debug, PartialEq)]
pub struct Sequenced {
    pub path: Toolpath,
    pub spans: Vec<FinalSpan>,
}

fn name(kind: FinalCutKind) -> &'static str {
    match kind {
        FinalCutKind::SkeletonChop => "skeleton chop",
        FinalCutKind::Crop => "crop cut",
    }
}

/// Every refusal of the numbers by name, before any geometry is read.
/// Gives the kerf law's tolerance on this model.
fn door(parts: &Toolpath, p: &FinalPhase) -> Result<f64, GenError> {
    let bad = |w: String| Err(p.voice.invalid(format!("final phase: {w}")));
    if !(p.kerf.is_finite() && p.kerf > 0.0) {
        return bad(format!("the kerf width must be a positive number (it is {})", p.kerf));
    }
    if let Some(rec) = &parts.plasma
        && (rec.kerf - p.kerf).abs() > 1e-9
    {
        return bad(format!(
            "the kerf width ({}) is not the kerf of the part cuts ({}) - one torch cuts the whole sheet",
            p.kerf, rec.kerf
        ));
    }
    match p.feed {
        Some(f) if !(f.is_finite() && f > 0.0) => {
            return bad(format!("the cut feed must be a positive number (it is {f})"));
        }
        None if !parts.plasma.as_ref().is_some_and(|rec| rec.auto_feed) => {
            return bad("the cut feed is not stated - only a path cut with the controller's feed may leave it out".into());
        }
        _ => {}
    }
    if !(p.clearance_z.is_finite() && p.cut_z.is_finite() && p.clearance_z > p.cut_z) {
        return bad(format!(
            "the clearance plane ({}) must stand above the cut plane ({})",
            p.clearance_z, p.cut_z
        ));
    }
    // #1053: the model's excess comes out of the tolerance. When nothing
    // is left, the law cannot prove the kerf clear: refuse, never fall
    // back to the full tolerance.
    match crate::verify::excess_floor(KERF_TOL, p.model_excess) {
        Some(tol) => Ok(tol),
        None => bad(format!(
            "the model is {} mm coarser than promised - that uses up the {KERF_TOL} mm kerf tolerance, so no final cut can be proved clear of the parts; import the model finer",
            p.model_excess
        )),
    }
}

/// The point of the chord `a`-`c` nearest to `q`.
fn foot(a: Point2, c: Point2, q: Point2) -> Point2 {
    let (dx, dy) = (c.x - a.x, c.y - a.y);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 { (((q.x - a.x) * dx + (q.y - a.y) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
    Point2::new(a.x + t * dx, a.y + t * dy)
}

/// Where the kerf of the lit chord `a`-`c` reaches `part`, if it does:
/// the chord starts inside a part, or it passes nearer than `reach` to
/// an edge of the silhouette (a crossing is a gap of zero). The test is
/// exact over the whole chord, not over samples of it, so no part is too
/// narrow to be seen.
fn reaches(part: &Region, a: Point2, c: Point2, reach: f64) -> Option<Point2> {
    if part.contains(a) {
        return Some(a);
    }
    let mut worst: Option<(f64, Point2)> = None;
    for lp in part.loops() {
        let pts = lp.points();
        for (&e0, &e1) in pts.iter().zip(pts.iter().cycle().skip(1)) {
            let gap = segment_gap(a, c, e0, e1);
            if (gap < reach || gap <= 0.0) && worst.is_none_or(|(g, _)| gap < g) {
                let near = if point_segment_distance(e0, a, c) <= point_segment_distance(e1, a, c) { e0 } else { e1 };
                worst = Some((gap, foot(a, c, near)));
            }
        }
    }
    worst.map(|(_, q)| q)
}

/// One cut's centre line, checked: finite, in range, without repeats, with length.
fn run_of(cut: &FinalCut, label: &str, v: Voice) -> Result<Vec<Point2>, GenError> {
    // Match geo2d::Loop's coordinate limit before any squared distance math.
    const COORD_LIMIT: f64 = 1e12;
    let mut pts: Vec<Point2> = Vec::with_capacity(cut.points.len());
    for q in &cut.points {
        if !(q.x.is_finite() && q.y.is_finite()) {
            return Err(v.invalid(format!("final phase: {label} carries a non-finite point")));
        }
        if q.x.abs() >= COORD_LIMIT || q.y.abs() >= COORD_LIMIT {
            return Err(v.invalid(format!("final phase: {label} carries an out-of-range point")));
        }
        if pts.last().is_none_or(|last| dist(*last, *q) > 1e-9) {
            pts.push(*q);
        }
    }
    let len: f64 = pts.windows(2).map(|w| dist(w[0], w[1])).sum();
    if pts.len() < 2 || len <= 1e-6 {
        return Err(v.invalid(format!("final phase: {label} has no length - there is nothing to cut along")));
    }
    Ok(pts)
}

/// Lay `cuts` after the part cuts of `parts`, in the order given.
///
/// `part` is the material that no kerf may reach: the placed parts of
/// the whole sheet. It is never empty here, because a final cut that
/// nothing judges is not laid. On a plasma path each final cut gets its
/// own torch span, so no final cut is posted with the torch off.
pub fn append_final_phase(mut parts: Toolpath, cuts: &[FinalCut], part: &Region, p: &FinalPhase) -> Result<Sequenced, GenError> {
    let v = p.voice;
    let tol = door(&parts, p)?;
    let Some(end) = parts.end() else {
        return Err(v.invalid("final phase: there is no part cut to follow - cut the parts first".into()));
    };
    if cuts.is_empty() {
        return Err(GenError::Empty(format!("{}: final phase: no final cut to lay", v.who)));
    }
    if part.is_empty() {
        return Err(v.invalid("final phase: no part silhouette to judge the cuts against - refused".into()));
    }
    let reach = p.kerf * 0.5 - tol;

    let mut b = PathBuilder::new(end);
    let mut local: Vec<(FinalCutKind, usize, usize, String)> = Vec::with_capacity(cuts.len());
    let (mut chops, mut crops) = (0usize, 0usize);
    for cut in cuts {
        let count = match cut.kind {
            FinalCutKind::SkeletonChop => &mut chops,
            FinalCutKind::Crop => &mut crops,
        };
        *count += 1;
        let label = format!("{} {}", name(cut.kind), *count);
        let pts = run_of(cut, &label, v)?;
        if b.at().z < p.clearance_z {
            b.push(MoveKind::Rapid, Point3::new(b.at().x, b.at().y, p.clearance_z), None);
        }
        b.push(MoveKind::Rapid, Point3::new(pts[0].x, pts[0].y, p.clearance_z), None);
        b.push(MoveKind::Rapid, Point3::new(pts[0].x, pts[0].y, p.cut_z), None);
        let on = b.moves_len();
        for q in &pts[1..] {
            b.push(MoveKind::Feed, Point3::new(q.x, q.y, p.cut_z), p.feed);
        }
        if b.moves_len() == on {
            return Err(v.invalid(format!("final phase: {label} lays down no cut")).with_ghost_moves(b.moves()));
        }
        local.push((cut.kind, on, b.moves_len() - 1, label));
    }
    b.push(MoveKind::Rapid, Point3::new(b.at().x, b.at().y, p.clearance_z), None);
    let tail = b.finish();

    // The kerf law over the moves just laid down: every lit chord, whole.
    for (_, on, off, label) in &local {
        for (i, m) in tail.moves.iter().enumerate().take(off + 1).skip(*on) {
            for (a, c) in m.chords(FIT_TOL) {
                if let Some(q) = reaches(part, a, c, reach) {
                    return Err(v
                        .invalid(format!(
                            "final phase: {label}: move {i} would carry the kerf into a part near X{:.3} Y{:.3} - refused",
                            q.x, q.y
                        ))
                        .with_ghost(&tail));
                }
            }
        }
    }

    let base = parts.moves.len();
    parts.moves.extend(tail.moves);
    let spans: Vec<FinalSpan> = local
        .iter()
        .map(|(kind, on, off, _)| FinalSpan { kind: *kind, on: on.saturating_add(base), off: off.saturating_add(base) })
        .collect();
    if let Some(rec) = &mut parts.plasma {
        let mut next = rec.torches.iter().map(|t| t.contour).max().map_or(0, |m| m.saturating_add(1));
        for s in &spans {
            rec.torches.push(TorchSpan { contour: next, role: ContourRole::Open, parent: None, on: s.on, off: s.off, small: None, tabbed: false });
            next = next.saturating_add(1);
        }
        if !rec.is_sane(&parts.moves) {
            return Err(v.invalid("final phase: the torch spans do not chain onto the part cuts - refused".into()).with_ghost(&parts));
        }
    }
    parts.notes.push(format!(
        "{}: final phase - {chops} skeleton chop(s), then {crops} crop cut(s), after the part cuts; each lit move judged by the kerf law",
        v.short
    ));
    Ok(Sequenced { path: parts, spans })
}
