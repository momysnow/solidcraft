//! Where a sheet cut starts on its kerf ring (#4586): the seats at the
//! outside corners of a contour, where the pierce mark is hidden, and the
//! straight lead from off the plate edge that starts a thick plate with
//! no pierce.
//!
//! Provenance: plain polygon geometry (the turn at a vertex, the nearest
//! point of a boundary). The corner start is the start-point behaviour
//! that the SheetCam manual describes; the edge start is Hypertherm's
//! public guidance for plate above the pierce capacity (behaviour only).
//! Our own code.

use crate::cl::ContourRole;
use crate::geo2d::{Point2, Region};

use super::lead::clear;
use super::nest::Contour;
use super::ring::{dist, nearest, unit};

/// The smallest turn (degrees) that counts as a corner: under it the
/// vertex is a facet of a curve, and a pierce there hides nothing.
pub const CORNER_MIN_TURN: f64 = 30.0;

/// How much nearer than the kerf radius (mm) an edge-start pierce may
/// stand to the plate edge: the offset's rounding, far under a kerf.
const EDGE_TOL: f64 = 0.01;

/// The start seats at the outside corners of `c`, sharpest first:
/// (edge index, point) on the kerf `ring`. An outside corner is a corner
/// of the material that points into the waste - a left turn on an outer
/// ring, a right turn on a hole, both stored counter-clockwise. The seat
/// is where the edge that the cut rides next begins, `r` off the vertex,
/// so the lead arrives past the corner and the pierce stands in the
/// waste beside it. `ccw` is the travel direction of the cut.
#[must_use]
pub fn corner_seats(c: &Contour, ring: &[Point2], r: f64, ccw: bool) -> Vec<(usize, Point2)> {
    let n = c.pts.len();
    if n < 3 || ring.is_empty() {
        return Vec::new();
    }
    let inner = c.role == ContourRole::Inner;
    let mut found: Vec<(f64, usize, Point2)> = Vec::new();
    for i in 0..n {
        let (u, v, w) = (c.pts[(i + n - 1) % n], c.pts[i], c.pts[(i + 1) % n]);
        let (e1, e2) = (unit(u, v), unit(v, w));
        let sign = e1.x * e2.y - e1.y * e2.x;
        if (inner && sign >= 0.0) || (!inner && sign <= 0.0) {
            continue;
        }
        let turn = (e1.x * e2.x + e1.y * e2.y).clamp(-1.0, 1.0).acos().to_degrees();
        if !(turn.is_finite() && turn >= CORNER_MIN_TURN) {
            continue;
        }
        // The edge the cut rides next, and its waste normal.
        let t = if ccw { e2 } else { Point2::new(-e1.x, -e1.y) };
        let left = Point2::new(-t.y, t.x);
        let waste = if inner == ccw { left } else { Point2::new(t.y, -t.x) };
        found.push((turn, i, Point2::new(v.x + waste.x * r, v.y + waste.y * r)));
    }
    found.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
    found.into_iter().map(|(_, _, q)| nearest(ring, q)).collect()
}

/// The pierce point of an edge start that leads onto `s`: `r` beyond the
/// nearest point of the plate boundary, on the line from `s` through that
/// point - or `s` itself when it stands off the plate already. `None`
/// when the point found does not stand off the plate by `r`, or when the
/// straight lead from it to `s` would carry the kerf into the part.
#[must_use]
pub fn edge_lead(s: Point2, plate: &Region, forbidden: Option<&Region>, r: f64) -> Option<Point2> {
    let gap = |q: Point2| {
        plate.loops().iter().map(|l| nearest(l.points(), q).1).map(|f| (dist(f, q), f)).min_by(|a, b| a.0.total_cmp(&b.0))
    };
    let (d, foot) = gap(s)?;
    if !d.is_finite() {
        return None;
    }
    // Verified, not assumed: a point stands off the plate when the plate
    // does not hold it and no stretch of the boundary is nearer than
    // the kerf radius.
    let off = |q: Point2| !plate.contains(q) && gap(q).is_some_and(|(g, _)| g + EDGE_TOL >= r);
    if !plate.contains(s) {
        // A part at the plate edge: the cut itself starts off the plate.
        return off(s).then_some(s);
    }
    if d <= 1e-9 {
        return None;
    }
    let out = unit(s, foot);
    let pierce = Point2::new(foot.x + out.x * r, foot.y + out.y * r);
    if !off(pierce) {
        return None;
    }
    clear(forbidden, &[pierce, s]).then_some(pierce)
}

/// The edge start of a whole ring: the vertex or edge middle of `ring`
/// with the shortest clear lead from off the plate - (edge index, start,
/// pierce). `None` when no point of the ring has one.
#[must_use]
pub fn edge_seat(ring: &[Point2], plate: &Region, forbidden: Option<&Region>, r: f64) -> Option<(usize, Point2, Point2)> {
    let n = ring.len();
    let mut best: Option<(f64, usize, Point2, Point2)> = None;
    for i in 0..n {
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        for s in [a, Point2::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5)] {
            let Some(pierce) = edge_lead(s, plate, forbidden, r) else { continue };
            let len = dist(pierce, s);
            if best.is_none_or(|(l, ..)| len < l - 1e-9) {
                best = Some((len, i, s, pierce));
            }
        }
    }
    best.map(|(_, i, s, pierce)| (i, s, pierce))
}
