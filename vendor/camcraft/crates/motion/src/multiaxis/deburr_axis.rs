//! Multi-axis Deburr (#1894): the 3D Deburr's edge break with the
//! tool axis tilted to the break itself, so steep and vertical edges,
//! which a vertical cone cannot reach, break the same as level ones.
//!
//! The edges, the filters and the break size are the 3D Deburr's
//! (`finishing3d::deburr_scan`, `deburr_filter`, `DeburrBreak`). The
//! pose is `deburr_pose`'s: one cone flank lies on the chamfer plane,
//! and the axis turns about the plane's normal - the one freedom that
//! leaves the cut the same. On it the ride takes the nominal lean
//! (`lead - lag`); where the shank or holder would touch the part
//! (`avoid::shank_hits_at`, the stage F test), it takes the clear pose
//! nearest the previous one inside `max_tilt_deg`, so the axis moves
//! as little as it can. An edge segment that no admitted pose reaches
//! follows the 3D Deburr's unreachable-edge policy: skipped with a
//! note, or the whole ride refused by name. A turn of more than
//! `LINK_TURN_DEG` between two segments ends the run, and the tool
//! leaves along its axis and comes back in the air. A run that turns
//! toward the tool with one axis is ridden through its corners in one
//! piece (`deburr_ride`, #5636).
//!
//! Provenance: tilted chamfer-mill deburring and tool-axis tilt
//! against holder collision are published 5-axis practice (Gosselin
//! 2021 on holder-aware tilt; machine-tool handbook chamfer geometry).
//! Our own design notes; no vendor material consulted.

use std::collections::{BTreeMap, HashMap};

use crate::cl::{BreakFrame, EdgeBreak, EdgeBreakVolume, MoveKind, PathBuilder, Toolpath};
use crate::finishing3d::deburr_filter::{DeburrEdges, EdgeFilter};
use crate::finishing3d::deburr_scan::{scan, EdgeScan, Exposed};
use crate::finishing3d::deburr_size::clip;
use crate::finishing3d::{crease, DeburrParams, UnreachableEdges};
use crate::geometry::{Point3, Triangle};
use crate::machining2d::GenError;

use super::avoid::Shank;
use super::deburr_clear;
use super::deburr_pose::{cross, dot, sub, DeburrAxisMode, Lean};
use super::deburr_ride::Ride;
use super::deburr_station::{pair, Book, Station};
use super::deburr_unreached::Unreached;

/// The largest tilt cap, degrees: the escape cone of stage F.
pub const MAX_TILT_CAP_DEG: f64 = 85.0;

/// One multi-axis Deburr ride's numbers.
#[derive(Clone, Copy, Debug)]
pub struct AxisDeburrParams {
    /// The 3D Deburr's numbers: width, cone, window, feeds, filters,
    /// the unreachable-edge policy and the break size.
    pub base: DeburrParams,
    pub mode: DeburrAxisMode,
    /// Forward lean of the axis along the travel, degrees.
    pub lead_deg: f64,
    /// Backward lean of the axis along the travel, degrees.
    pub lag_deg: f64,
    /// The most the axis may turn off the edge's natural pose, degrees.
    pub max_tilt_deg: f64,
    /// The cone's largest diameter, mm: it sets the flank length.
    pub tool_diameter: f64,
    /// The physical shank and holder; `None` checks the cone only.
    pub shank: Option<Shank>,
    /// The line `Axis4` keeps every axis square to, unit, in the facets'
    /// frame (#3568: the mounted machine's tilting rotary). `Axis5`
    /// does not read it.
    pub rotary: Point3,
}

impl AxisDeburrParams {
    fn validate(&self, facets: &[Triangle]) -> Result<(), GenError> {
        self.base.validate(facets)?;
        let fin = [self.lead_deg, self.lag_deg, self.max_tilt_deg, self.tool_diameter];
        if fin.iter().any(|v| !v.is_finite()) {
            return Err(GenError::Invalid("multi-axis deburr angles and tool diameter must be finite".into()));
        }
        let len = self.rotary.x.hypot(self.rotary.y).hypot(self.rotary.z);
        if !(len.is_finite() && (len - 1.0).abs() <= 1e-9) {
            return Err(GenError::Invalid(format!("multi-axis deburr needs a unit Axis4 rotary axis, not {:?}", self.rotary)));
        }
        if self.tool_diameter <= 0.0 {
            return Err(GenError::Invalid("multi-axis deburr needs a tool diameter above zero".into()));
        }
        if !(0.0..=MAX_TILT_CAP_DEG).contains(&self.max_tilt_deg) {
            return Err(GenError::Invalid(format!(
                "multi-axis deburr max tilt must be 0 to {MAX_TILT_CAP_DEG} deg, not {}",
                self.max_tilt_deg
            )));
        }
        for (name, v) in [("lead", self.lead_deg), ("lag", self.lag_deg)] {
            if !(0.0..=MAX_TILT_CAP_DEG).contains(&v) {
                return Err(GenError::Invalid(format!("multi-axis deburr {name} must be 0 to {MAX_TILT_CAP_DEG} deg, not {v}")));
            }
        }
        if (self.lead_deg - self.lag_deg).abs() > self.max_tilt_deg {
            return Err(GenError::Invalid(format!(
                "multi-axis deburr lead minus lag ({} deg) is more than the max tilt ({} deg) - raise Max tilt or lower the lean",
                self.lead_deg - self.lag_deg,
                self.max_tilt_deg
            )));
        }
        Ok(())
    }
}

/// Break the exposed edges of `facets` with a tilted cone. See the
/// module notes for the laws.
pub fn multiaxis_deburr(facets: &[Triangle], p: &AxisDeburrParams, edges: &DeburrEdges<'_>) -> Result<Toolpath, GenError> {
    p.validate(facets)?;
    let b0 = &p.base;
    let half = 0.5 * b0.tip_angle_deg.to_radians();
    let lean = Lean {
        mode: p.mode,
        half,
        flank: 0.5 * p.tool_diameter / half.sin(),
        lean: (p.lead_deg - p.lag_deg).to_radians(),
        max_tilt_deg: p.max_tilt_deg,
        rotary: p.rotary,
    };
    let air_z = deburr_clear::air_height(&lean, p.shank.as_ref(), facets)
        .ok_or_else(|| GenError::Invalid("multi-axis deburr: tool clearance exceeds the finite horizon".into()))?;
    if b0.clearance_z <= air_z {
        return Err(GenError::Invalid(format!(
            "multi-axis deburr: clearance must be above {air_z} mm to keep the whole tool clear during axis turns"
        )));
    }
    let w = crease::vkey_scale(facets);
    let mut filter = EdgeFilter::new(facets, b0, edges, w)?;
    let EdgeScan { edges: exposed, flips, manifold } = scan(facets, w);

    // Keep the edges in the window, sized; group them by setback so a
    // run keeps one break (the 3D Deburr's grouping by drop).
    let mut book: Book = HashMap::new();
    let mut groups: BTreeMap<i64, Vec<crease::Seg>> = BTreeMap::new();
    let (mut out_of_size, mut degenerate) = (0usize, 0usize);
    for (e0, e1, kind) in &exposed {
        let bend = match kind {
            Exposed::Rim { .. } => None,
            Exposed::Crease { bend, .. } => Some(*bend),
        };
        if !filter.keeps(*e0, *e1, bend) || e0.z.max(e1.z) <= b0.bottom_z {
            continue;
        }
        let Some(cr) = cross(*e0, *e1, kind, facets) else {
            degenerate += 1;
            continue;
        };
        let Some(s) = b0.sizing.setback(b0.width, cr.wedge_deg) else {
            out_of_size += 1;
            continue;
        };
        let Some((q0, q1)) = clip(*e0, *e1, b0, 0.0) else {
            continue;
        };
        let (k0, k1) = (crease::vkey(q0, w), crease::vkey(q1, w));
        book.insert(pair(k0, k1), (cr, s, *e0, *e1));
        groups.entry((s * 1e9).round() as i64).or_default().push(crease::Seg { c0: q0, c1: q1, k0, k1 });
    }
    let mut runs: Vec<Vec<Point3>> = groups.values().flat_map(|g| crease::chain(g)).collect();
    runs.sort_by(|a, b| crease::cmp_pt(a[0], b[0]));

    // Pose every segment and cut each run into its pieces (`deburr_ride`).
    let ride = Ride { lean: &lean, base: b0, shank: p.shank.as_ref(), facets, step: p.tool_diameter };
    let mut miss = Unreached::default();
    let mut pieces: Vec<Vec<Station>> = Vec::new();
    for run in &runs {
        pieces.extend(ride.pieces(run, &book, w, &mut miss));
    }

    if miss.total() > 0 && b0.unreachable == UnreachableEdges::Refuse {
        return Err(miss.refuse());
    }
    if pieces.is_empty() {
        // Kept edges that no pose reaches are not "no exposed edge" (#5635).
        if miss.total() > 0 {
            return Err(miss.nothing_reached(!edges.include.is_empty(), p.max_tilt_deg));
        }
        if let Some(why) = filter.empty() {
            return Err(why);
        }
        return Err(GenError::Empty(
            "multi-axis deburr found no edge it can break inside the programmed window (0 edge segments have no clear pose) - an exposed edge is an open mesh's rim or a convex crease".into(),
        ));
    }

    let mut b = PathBuilder::approached(Point3::new(0.0, 0.0, b0.clearance_z));
    for (n, what) in [
        (flips, "shared edges skipped for inconsistent winding"),
        (manifold, "edges touch more than two facets and were skipped"),
        (degenerate, "edges have degenerate faces and were skipped"),
        (out_of_size, "edges have a wedge angle outside the break size's range and were skipped"),
        (miss.no_pose, "edge segments have no pose inside the max tilt, the rotary plane or the cone's flank and were skipped"),
        (miss.blocked, "edge segments where every pose touches the cone, shank or holder, crosses the bottom window or has an unsafe entry/exit sweep were skipped"),
    ] {
        if n > 0 {
            b.note(format!("multi-axis deburr: {n} {what}"));
        }
    }
    for note in filter.notes() {
        b.note(note);
    }
    for piece in &pieces {
        emit(&mut b, piece, &lean, b0, air_z)?;
    }
    let mut path = b.finish();
    if !path.all_finite() {
        return Err(GenError::Invalid("multi-axis deburr path left the finite horizon".into()));
    }
    path.breaks = pieces.iter().filter_map(|pc| declared(pc)).filter(EdgeBreak::is_sane).collect();
    Ok(path)
}

/// Ride one posed piece once for each pass: in along the first axis,
/// along the edge (a turn at a vertex is a feed at the contact, only
/// with an identical pose or through a joint of `deburr_ride`), and out
/// along the last axis.
fn emit(b: &mut PathBuilder, piece: &[Station], lean: &Lean, p: &DeburrParams, air_z: f64) -> Result<(), GenError> {
    let (Some(first), Some(last)) = (piece.first(), piece.last()) else {
        return Ok(());
    };
    let lost = || GenError::Invalid("multi-axis deburr: a joint of the pass has no meeting point of its two tip lines".into());
    for sk in p.sizing.pass_setbacks(first.s) {
        let (t0, _) = first.tips(lean, sk).ok_or_else(lost)?;
        // State the new pose in air before descending. The first
        // plunge ends with every intermediate tool pose above the
        // global part; the final plunge keeps the chosen pose.
        let lift = air_z;
        b.set_axis(Some(first.pose.a));
        b.push(MoveKind::Rapid, above(t0, first.pose.a, p.clearance_z, lean)?, None);
        let low = above(t0, first.pose.a, lift, lean)?;
        if dot(sub(low, b.at()), sub(low, b.at())) > 1e-18 {
            b.push(MoveKind::Plunge, low, Some(p.plunge_feed));
        }
        b.push(MoveKind::Plunge, t0, Some(p.plunge_feed));
        for st in piece {
            b.set_axis(Some(st.pose.a));
            let (start, end) = st.tips(lean, sk).ok_or_else(lost)?;
            let at = b.at();
            if dot(sub(start, at), sub(start, at)) > 1e-18 {
                b.push(MoveKind::Feed, start, Some(p.feed));
            }
            b.push(MoveKind::Feed, end, Some(p.feed));
        }
        // Feed until the whole tool stands above the global part,
        // then rapid the rest of the already checked exit sweep.
        let end = b.at();
        b.push(MoveKind::Feed, above(end, last.pose.a, lift, lean)?, Some(p.plunge_feed));
        b.push(MoveKind::Rapid, above(end, last.pose.a, p.clearance_z, lean)?, None);
    }
    Ok(())
}

/// The point on the axis line through `tip` at the clearance height:
/// the tool enters and leaves along its own axis, which only moves it
/// further off the chamfer plane. A tip above the clearance stays put.
fn above(tip: Point3, a: [f64; 3], clearance_z: f64, lean: &Lean) -> Result<Point3, GenError> {
    deburr_clear::above(tip, a, clearance_z, 2.0 * lean.flank * lean.half.sin()).ok_or_else(|| {
        GenError::Invalid("multi-axis deburr: an axis is too flat to leave to the clearance plane within the tool reach".into())
    })
}

/// The break one piece was asked to cut: a framed flat cap, the
/// chamfer plane's normal outward and the chord across (#1891).
fn declared(piece: &[Station]) -> Option<EdgeBreak> {
    let first = piece.first()?;
    let mut edge = vec![first.p];
    edge.extend(piece.iter().map(|st| st.q));
    let frames = piece
        .iter()
        .map(|st| BreakFrame { outward: [st.cr.n.x, st.cr.n.y, st.cr.n.z], across: [st.cr.c.x, st.cr.c.y, st.cr.c.z] })
        .collect();
    Some(EdgeBreak {
        edge,
        depth: first.cr.depth(first.s),
        slope: 0.0,
        volume: Some(EdgeBreakVolume { width: first.cr.chord(first.s), frames, profile: crate::cl::BreakProfile::Flat }),
    })
}
