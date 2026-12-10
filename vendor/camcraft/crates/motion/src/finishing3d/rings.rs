//! Split from `finishing3d.rs` by M5.0.1; structure only.

use crate::cl::{lattice, MoveKind, PathBuilder};
use crate::geo2d::Point2;
use crate::geometry::{Point3, Triangle};
use crate::machining2d::{fit_arcs, GenError};

use super::gaplink::straight_ok;
use super::params::{BLEND_MZ, Finish3DParams, FinishPattern, SPLIT_MZ, TOUCH_EPS, chord_budget};
use super::scan::{level_region, push_walk};
use super::grid::SupSet;
use super::support::{build_sups, closest_pt_tri, column_clear, dist2_pt_tri};

#[path = "rings_overhang.rs"]
mod overhang;

/// The contact normal at a tangent center: the unit vector from the
/// nearest facet point toward the center. `None` when the nearest
/// point IS the center (degenerate) or the vector isn't finite. The
/// caller reads steepness off its tilt - the ramp only wants normals
/// that lean past the 45° split (walls, not floors).
fn contact_normal(facets: &[Triangle], c: Point3) -> Option<Point3> {
    let mut best: Option<Point3> = None;
    let mut best_d2 = f64::INFINITY;
    for f in facets {
        let q = closest_pt_tri(c, &[f.a, f.b, f.c]);
        let dx = c.x - q.x;
        let dy = c.y - q.y;
        let dz = c.z - q.z;
        let d2 = dx * dx + dy * dy + dz * dz;
        if d2 < best_d2 {
            best_d2 = d2;
            best = Some(q);
        }
    }
    let q = best?;
    let (dx, dy, dz) = (c.x - q.x, c.y - q.y, c.z - q.z);
    let len = (dx * dx + dy * dy + dz * dz).sqrt();
    if !(len.is_finite() && len > 1e-12) {
        return None;
    }
    Some(Point3::new(dx / len, dy / len, dz / len))
}

/// Does a straight center move from `a` to `b` keep the ball clear of
/// every facet to within `tol` of its radius? The threshold is
/// `r - tol`, not `r`: a tessellated ring boundary sits a chord-sag
/// inside the true tangent locus, so a center exactly on the tangent
/// already measures a hair under `r` (the law probe's own currency).
pub(super) fn leg_clears(facets: &[Triangle], a: Point3, b: Point3, r: f64, tol: f64) -> bool {
    let limit = r - tol;
    // Only facets whose box can reach the swept volume need distance
    // tests: the leg's own box grown by the radius. A 100k-facet model
    // meets ~nothing here; the certify stays O(few) per ring.
    let (xlo, xhi) = (a.x.min(b.x) - r, a.x.max(b.x) + r);
    let (ylo, yhi) = (a.y.min(b.y) - r, a.y.max(b.y) + r);
    let (zlo, zhi) = (a.z.min(b.z) - r, a.z.max(b.z) + r);
    let near: Vec<[Point3; 3]> = facets
        .iter()
        .filter(|f| {
            let fxlo = f.a.x.min(f.b.x.min(f.c.x));
            let fxhi = f.a.x.max(f.b.x.max(f.c.x));
            let fylo = f.a.y.min(f.b.y.min(f.c.y));
            let fyhi = f.a.y.max(f.b.y.max(f.c.y));
            let fzlo = f.a.z.min(f.b.z.min(f.c.z));
            let fzhi = f.a.z.max(f.b.z.max(f.c.z));
            fxlo <= xhi && fxhi >= xlo && fylo <= yhi && fyhi >= ylo && fzlo <= zhi && fzhi >= zlo
        })
        .map(|f| [f.a, f.b, f.c])
        .collect();
    let steps = 8;
    for k in 0..=steps {
        let t = k as f64 / steps as f64;
        let p = Point3::new(
            a.x + (b.x - a.x) * t,
            a.y + (b.y - a.y) * t,
            a.z + (b.z - a.z) * t,
        );
        for tri in &near {
            let q = closest_pt_tri(p, tri);
            let dx = p.x - q.x;
            let dy = p.y - q.y;
            let dz = p.z - q.z;
            if (dx * dx + dy * dy + dz * dz).sqrt() < limit {
                return false;
            }
        }
    }
    true
}

/// The partition's tangency verdict (M2.5 A): of the facets a ball
/// centered at `c` grazes at ring distance - within `r + tol +
/// TOUCH_EPS`, the scan's own currency for "touching" - does a STEEP
/// one answer? A pure shallow tangency (a cone's flank, an inclined
/// plane) is ground the raster already rides, and the border law
/// says the ladder keeps its hands off it; a mixed touch at a
/// crease, or a pure wall, rides. A center that touches NOTHING
/// (unclassifiable - ring samples are tangencies by construction)
/// rides: a redundant cut costs a pass, a skipped one can leave
/// raw material, and the Prime Directive ranks those differently.
fn touches_steep(sups: &SupSet, c: Point3, r: f64, tol: f64, band: bool) -> bool {
    let lim = r + tol + TOUCH_EPS;
    let mut touched = false;
    let mut steep = false;
    let mut nearest_shallow = false;
    let mut best_d2 = f64::INFINITY;
    for s in sups {
        if c.x < s.xmin || c.x > s.xmax || c.y < s.ymin || c.y > s.ymax {
            continue;
        }
        let d2 = dist2_pt_tri(c, &s.tri);
        if d2 <= lim * lim {
            touched = true;
            // The Blend's one difference: a shallow facet past the
            // band line counts too - the ladder rides the band it
            // can promise on, shaving the border's staircase.
            steep |= !s.shallow || (band && s.m.z < BLEND_MZ);
        }
        if d2 < best_d2 {
            best_d2 = d2;
            nearest_shallow = s.shallow;
        }
    }
    if touched {
        steep
    } else {
        !nearest_shallow
    }
}

/// One ring level's loop split into the ladder's OWN runs: maximal
/// arcs of steep tangency, as `(points, closed)` pairs. An
/// all-steep loop passes through whole and closed - the waterline's
/// exact geometry, unchanged; an all-shallow loop yields nothing
/// (the raster rides it); a mixed loop breaks at the border into
/// open runs, each entered and exited by the same hop-and-plunge
/// choreography a ring always used, because a run of one level is
/// a ring of one level.
fn split_true_runs(pts: &[Point2], flags: &[bool], closed: bool) -> Vec<(Vec<Point2>, bool)> {
    let n = pts.len();
    if n < 2 || flags.len() != n {
        return Vec::new();
    }
    if flags.iter().all(|f| *f) {
        return vec![(pts.to_vec(), closed)];
    }
    if !flags.iter().any(|f| *f) {
        return Vec::new();
    }
    let start = if closed {
        (0..n).find(|&i| flags[i] != flags[(i + n - 1) % n]).unwrap_or(0)
    } else {
        0
    };
    let mut runs: Vec<(Vec<Point2>, bool)> = Vec::new();
    let mut cur: Vec<Point2> = Vec::new();
    for k in 0..n {
        let i = (start + k) % n;
        if flags[i] {
            let p = pts[i];
            if cur.last().is_none_or(|q| lattice(q.x) != lattice(p.x) || lattice(q.y) != lattice(p.y)) {
                cur.push(p);
            }
        } else if cur.len() >= 2 {
            runs.push((std::mem::take(&mut cur), false));
        } else {
            cur.clear();
        }
    }
    if cur.len() >= 2 {
        runs.push((cur, false));
    }
    runs
}

/// One ring level's loop split into the ladder's OWN runs: maximal
/// arcs of steep tangency, as `(points, closed)` pairs. An
/// all-steep loop passes through whole and closed - the waterline's
/// exact geometry, unchanged; an all-shallow loop yields nothing
/// (the raster rides it); a mixed loop breaks at the border into
/// open runs, each entered and exited by the same hop-and-plunge
/// choreography a ring always used, because a run of one level is
/// a ring of one level.
fn ring_runs(
    order: &[Point2],
    sups: &SupSet,
    cz: f64,
    r: f64,
    tol: f64,
    band: bool,
) -> Vec<(Vec<Point2>, bool)> {
    let flags: Vec<bool> = order
        .iter()
        .map(|q| touches_steep(sups, Point3::new(q.x, q.y, cz), r, tol, band))
        .collect();
    split_true_runs(order, &flags, true)
}

/// The ring ladder proper: one pass of the levels loop, appended to
/// `b`. `last` is the tip-Z of the path's last cut (or `None` when
/// the builder has never cut) - the choreography reads it exactly
/// like the waterline's own loop did, so a parallel path can hand
/// over after its raster with `last = Some(clearance_z)` and climb
/// in from there.
pub(super) fn emit_rings(
    b: &mut PathBuilder,
    p: &Finish3DParams,
    _r: f64,
    facets: &[Triangle],
    zs: &[f64],
    ds: &[(f64, f64)],
    last: &mut Option<f64>,
) -> Result<bool, GenError> {
    emit_rings_with_trim(b, p, facets, zs, ds, last, true)
}

/// [`emit_rings`] with control over whether vertical-column overhang trimming
/// runs along ring paths. 3-axis passes trim so no move passes beneath a canopy;
/// 5-axis swarf tilts the tool off +Z later and keeps under-equator rings.
pub(super) fn emit_rings_with_trim(
    b: &mut PathBuilder,
    p: &Finish3DParams,
    facets: &[Triangle],
    zs: &[f64],
    ds: &[(f64, f64)],
    last: &mut Option<f64>,
    trim_columns: bool,
) -> Result<bool, GenError> {
    emit_rings_seamed(b, p, facets, zs, ds, last, trim_columns, None, None)
}

/// [`emit_rings_with_trim`] with the user's start and exit points
/// (#3330, `ring_seam`): `None` walks every ring exactly as before.
#[allow(clippy::too_many_arguments)] // the ladder's flat inputs plus the seam
pub(super) fn emit_rings_seamed(
    b: &mut PathBuilder,
    p: &Finish3DParams,
    facets: &[Triangle],
    zs: &[f64],
    ds: &[(f64, f64)],
    last: &mut Option<f64>,
    trim_columns: bool,
    mut seam: Option<&mut super::ring_seam::SeamRun<'_>>,
    inside: Option<&str>,
) -> Result<bool, GenError> {
    let r = p.tool_diameter * 0.5;
    let hop = p.retract_z.unwrap_or(p.clearance_z).min(p.clearance_z);
    // The partition's eyes (M2.5 A): SteepShallow is the one pattern
    // that reads tangency before it rides a ring. Every other
    // pattern - and every file that predates this field - gets
    // `None` here and walks its loops exactly as the waterline
    // always did, byte for byte.
    // The supports are built for every pattern now: the partition
    // still consults them only when its flag is up, but the entry
    // column below is a certifier's question, not a partition's
    // (M2.5 A verdict lane: a plunge that digs through a canopy on
    // its way to a ring cuts nothing - it lies).
    let sups = build_sups(facets, r);
    let model_top = facets
        .iter()
        .map(|f| f.a.z.max(f.b.z).max(f.c.z))
        .fold(f64::NEG_INFINITY, f64::max);
    let steep = matches!(p.pattern, FinishPattern::SteepShallow);
    // Blend is the same walk with the border moved down the tilt to
    // the band line (M2.5 D): a run of the ladder survives when it
    // reaches past 30 degrees, so the 30-45° transition is ridden
    // twice by design and the seam's staircase is cut away.
    let band = matches!(p.pattern, FinishPattern::Blend);
    let mut any = false;
    let mut refused = 0usize;
    crate::progress::expect(zs.len()); // #4444: one progress step per level
    for &z_tip in zs {
        crate::cancel::check()?; // #3035: a cancelled job stops at the next level
        let region = level_region(facets, r, z_tip + r, ds)?;
        if region.is_empty() {
            continue; // no surface reaches this plane within a ball
        }
        // Outer loops only. A cw hole is a buried wavefront (the cone's
        // inner ring, R = (base - cz) - r√2: the 8.58 mm gouge), or an
        // inside wall that a kind naming itself refuses (#5643): the
        // whole law is `ring_holes`.
        let loops = super::ring_holes::outer_loops(&region, p, &sups, z_tip, inside)?;
        let col_top = p.clearance_z.max(z_tip) + r;
        let col_strict = r - p.tolerance.min(0.005);
        let col_lim = if p.tolerance <= 0.05 {
            col_strict
        } else {
            r - p.tolerance
        };
        let cz_lvl = z_tip + r;
        for l in loops {
            let stored: &[Point2] = l.points();
            if stored.len() < 2 {
                continue;
            }
            let order: Vec<Point2> = if p.climb {
                stored.to_vec()
            } else {
                stored.iter().rev().copied().collect()
            };
            // The partition (M2.5 A) breaks the loop at the border
            // into runs the ladder owns; every other pattern rides
            // the whole loop, as it always did.
            let raw_runs: Vec<(Vec<Point2>, bool)> = if steep || band {
                ring_runs(&order, &sups, cz_lvl, r, p.tolerance, band)
            } else {
                vec![(order, true)]
            };
            let mut runs: Vec<(Vec<Point2>, bool)> = Vec::new();
            if trim_columns {
                let law = overhang::ColumnLaw {
                    cz: cz_lvl,
                    top: col_top,
                    wall_lim: col_lim,
                    strict_lim: col_strict,
                    r,
                    sups: &sups,
                };
                for (run_pts, was_closed) in raw_runs {
                    let (clear_runs, trimmed) =
                        overhang::trim_blocked_columns(&run_pts, was_closed, &law);
                    if trimmed {
                        refused += 1;
                    }
                    runs.extend(clear_runs);
                }
            } else {
                runs = raw_runs;
            }
            for (mut poly, closed) in runs {
                if closed {
                    poly.push(poly[0]); // close the ring for the fitter
                }
            // The same chord law as the raster's: every XY shortcut of
            // the plan holds to a quarter of the cusp height, never the
            // full tolerance. The tessellated boundary already sits a
            // chord-sag inside the true offset locus; a ring fitted at
            // the full budget stacks its shortcut on top of that sag,
            // and at a corner - where the vertex-sphere's radius changes
            // fast - the Z-direction envelope sees more than the XY
            // figure of speech promised (the tilted wedge's low corner,
            // 0.144 mm at a full-tolerance fit). So the stated chord is
            // capped: a coarse value cannot bypass the quarter-cusp
            // envelope, while a finer value still tightens the fit.
            let mut walk = fit_arcs(&poly, chord_budget(p));
            let mut entry = poly[0];
            let cur = b.at();
            // The plane the air moves park above the ring entry:
            // the ramp's approach column certifies from its centers.
            let nominal_z = match *last {
                None => cur.z,
                Some(lz) if lz != z_tip => p.clearance_z,
                Some(_) => hop,
            }
            // A ring programmed above the approach plane is still
            // reached by descending, never by an UPWARD plunge:
            // the traverse plane lifts to meet the cut - the
            // march's law (march.rs), now the rings' too. A
            // "plunge" that rises through the flank is the exact
            // gouge the cone verdict measured (2.4963 mm at the
            // spire's first ring, tip 30 under a clearance of 25).
            .max(z_tip);
            // #3633: check the XY rapid at the same-level retract before
            // certifying the entry from that plane. Ramps use their own
            // start XY, which can differ from the ring's first point.
            let same_level = *last == Some(z_tip);
            let approach_z_at = |x, y| {
                if same_level
                    && nominal_z < p.clearance_z
                    && nominal_z < model_top
                    && !straight_ok(
                        Point3::new(cur.x, cur.y, nominal_z),
                        Point3::new(x, y, nominal_z),
                        r,
                        &sups,
                    )
                {
                    p.clearance_z
                } else {
                    nominal_z
                }
            };
            // A closed ring is a CYCLE: its start vertex is a choice,
            // not a law. When the head's plunge column is blocked -
            // the descent grazes a shoulder that the level loop itself
            // only touches tangentially (the laid stepped bar's -4
            // rung: its scan start stood over the r6-to-cone station,
            // where the ball passing down clips the corner edge) -
            // the same cut is reached from any vertex whose column
            // stands clear. Rotate there before refusing; an OPEN run
            // has ends, not a start of choice, and keeps the head the
            // partition gave it. The question asked of the candidates
            // is the refusal's own, spent identically: never a softer
            // currency than the column law's r - tol.
            // #3330: a picked start seats the ring there; its column is
            // judged below and refused by name, never moved.
            if closed && seam.as_deref_mut().is_some_and(|s| s.seat(&mut poly)) {
                entry = poly[0];
                walk = fit_arcs(&poly, chord_budget(p));
            }
            if closed && !p.entry_ramp {
                let blocked = |q: &Point2| {
                    !column_clear(q.x, q.y, z_tip + r, approach_z_at(q.x, q.y) + r, r - p.tolerance, &sups)
                };
                if blocked(&entry) {
                    if let Some(s) = seam.as_deref().filter(|s| s.start().is_some()) {
                        return Err(s.blocked_start(z_tip));
                    }
                    let n = poly.len() - 1; // poly[n] == poly[0]
                    let stride = (n / 256).max(1);
                    for i in (stride..n).step_by(stride) {
                        if !blocked(&poly[i]) {
                            poly[..n].rotate_left(i);
                            poly[n] = poly[0];
                            entry = poly[0];
                            walk = fit_arcs(&poly, chord_budget(p));
                            break;
                        }
                    }
                }
            }
                // M8.2 B: the ramped first contact. The plunge is the
                // law's own entry; `entry_ramp` is the opt-in that
                // engages a steep wall along its contact normal instead -
                // from a center one radius out along that normal, down a
                // certified column and in along a certified diagonal.
                // `None` below is silent (a gentle tangent: the plunge IS
                // the ramp there, no reason to talk); `Err` is a refusal
                // the user asked about, and it says its reason.
                let ramp = if p.entry_ramp {
                    let c = Point3::new(entry.x, entry.y, z_tip + r);
                    match contact_normal(facets, c) {
                        None => Some(Err("no contact direction at the ring entry".to_string())),
                        Some(n) => {
                            let tilt = (n.x * n.x + n.y * n.y).sqrt();
                            if n.z <= 0.25 {
                                Some(Err(
                                    "the contact faces down, or too near-horizontal to lift a ramp off it; an entry along such a normal is a lateral in-feed at depth".into(),
                                ))
                            } else if tilt < SPLIT_MZ {
                                None
                            } else {
                                let cs = Point3::new(c.x + r * n.x, c.y + r * n.y, c.z + r * n.z);
                                let approach_z = approach_z_at(cs.x, cs.y);
                                if cs.z > approach_z + r {
                                    Some(Err("the ramp start sits above the approach plane".into()))
                                } else if !leg_clears(
                                    facets,
                                    Point3::new(cs.x, cs.y, approach_z + r),
                                    cs,
                                    r,
                                    p.tolerance,
                                ) {
                                    Some(Err("the vertical approach bites the wall".into()))
                                } else if !leg_clears(facets, cs, c, r, p.tolerance) {
                                    Some(Err("the diagonal bites the wall".into()))
                                } else {
                                    Some(Ok((cs, approach_z)))
                                }
                            }
                        }
                    }
                } else {
                    None
                };
                let ramped = match ramp {
                    Some(Ok(entry)) => Some(entry),
                    Some(Err(why)) => {
                        b.note(format!("ramp entry at z {z_tip:.4} refused: {why}"));
                        None
                    }
                    None => None,
                };
                if let Some((cs, approach_z)) = ramped {
                    // Air to the start column at the approach plane...
                    match *last {
                        None => b.push(MoveKind::Rapid, Point3::new(cs.x, cs.y, approach_z), None),
                        Some(lz) => {
                            if lz != z_tip {
                                b.push(MoveKind::Rapid, Point3::new(cur.x, cur.y, approach_z), None);
                                b.push(MoveKind::Rapid, Point3::new(cs.x, cs.y, approach_z), None);
                            } else {
                                b.push(MoveKind::Feed, Point3::new(cur.x, cur.y, approach_z), Some(p.feed));
                                b.push(MoveKind::Rapid, Point3::new(cs.x, cs.y, approach_z), None);
                            }
                        }
                    }
                    // ...down the certified column (if there is air left
                    // to descend), then in along the certified diagonal
                    // to the tangent: the ring walk starts where it
                    // always did, already cutting.
                    if b.at().z > cs.z - r + 1e-9 {
                        b.push(
                            MoveKind::Plunge,
                            Point3::new(cs.x, cs.y, cs.z - r),
                            Some(p.plunge_feed),
                        );
                    }
                    b.push(
                        MoveKind::Feed,
                        Point3::new(entry.x, entry.y, z_tip),
                        Some(p.plunge_feed),
                    );
                } else {
                    let approach_z = approach_z_at(entry.x, entry.y);
                    // The column law (M2.5 A verdict lane): the tangent
                    // stop is clear by construction - the DESCENT must
                    // answer for itself. Under a canopy no vertical
                    // entry reaches a ring; a run that cannot be begun
                    // legally is refused by note, and the material it
                    // would have ridden stands as rest, reported.
                    if !column_clear(
                        entry.x,
                        entry.y,
                        z_tip + r,
                        approach_z + r,
                        r - p.tolerance,
                        &sups,
                    ) {
                        refused += 1;
                        continue;
                    }
                    match *last {
                        None => {
                            b.push(MoveKind::Rapid, Point3::new(entry.x, entry.y, approach_z), None);
                        }
                        Some(lz) => {
                            if lz != z_tip {
                                // Level to level: the new level engages
                                // material the previous one never touched -
                                // climb to the one plane safe over all of it.
                                b.push(MoveKind::Rapid, Point3::new(cur.x, cur.y, approach_z), None);
                                b.push(MoveKind::Rapid, Point3::new(entry.x, entry.y, approach_z), None);
                            } else {
                                // Ring to ring within one level: the hop.
                                b.push(MoveKind::Feed, Point3::new(cur.x, cur.y, approach_z), Some(p.feed));
                                b.push(MoveKind::Rapid, Point3::new(entry.x, entry.y, approach_z), None);
                            }
                        }
                    }
                    b.push(
                        MoveKind::Plunge,
                        Point3::new(entry.x, entry.y, z_tip),
                        Some(p.plunge_feed),
                    );
                }
                // #3330: a picked exit runs the lap on to the pick; the
                // retract column there is judged up to the clearance plane.
                if let (true, Some(s)) = (closed, seam.as_deref_mut())
                    && let Some(f) = s.run_on(&mut poly)
                {
                    if !column_clear(f.x, f.y, z_tip + r, p.clearance_z.max(z_tip) + r, r - p.tolerance, &sups) {
                        return Err(s.blocked_exit(z_tip));
                    }
                    walk = fit_arcs(&poly, chord_budget(p));
                }
                push_walk(b, &walk, z_tip, p.feed);
                *last = Some(z_tip);
                any = true;
            }
        }
    }
    if refused > 0 {
        b.note(format!(
            "rings: {refused} ring entries refused - their plunge column from the approach plane crosses the solid; what hides there stands as rest, reported not cut"
        ));
    }
    Ok(any)
}
