//! Input and whole-wall clearance for sided open sketch contours (#4717).
//! Provenance: existing open-run normalization, segment distance and CL chord walkers.

use crate::cl::{ArcMove, Move, MoveKind, Toolpath};
use crate::geo2d::{Point2, point_segment_distance, segment_gap, segments_cross};
use crate::geometry::Point3;

use super::contour_run_side::simple;
use super::face::GenError;

const CONTACT: f64 = 1e-6;
// The existing open-run clearance law permits a 0.01 mm wall graze.
const GRAZE: f64 = 0.01;
const CHORD: f64 = 0.001;
// The largest sagitta a DXF chain sample requests. Only a capped or floored
// sample exceeds it.
const WALL_CHORD: f64 = 0.0005;

/// One selected wall as its sampled chords. `error` bounds how far those
/// chords stand from the drawn curve, in mm.
#[derive(Clone, Debug)]
pub struct SidedWall {
    pub label: String,
    pub pts: Vec<Point2>,
    pub error: f64,
}

/// A sided wall must be simple: adjacent retraces and non-adjacent touches
/// have no unambiguous material side. Forward collinear vertices are harmless.
pub fn sided_chain_simple(pts: &[Point2]) -> Result<Vec<Point2>, GenError> {
    simple_with_boxes(pts, true)
}

fn simple_with_boxes(pts: &[Point2], boxes: bool) -> Result<Vec<Point2>, GenError> {
    let run = simple(pts)?;
    // Joined primitives keep their original endpoints. A sub-contact join gap
    // must not make its neighbors look like a self-touch. Clean the CHECK only:
    // return the original normalized ride, including these tiny segments.
    let mut contact: Vec<Point2> = Vec::with_capacity(run.len());
    for &point in &run {
        if contact.last().is_none_or(|last| (point.x - last.x).hypot(point.y - last.y) > CONTACT) {
            contact.push(point);
        }
    }
    for w in contact.windows(3) {
        let (ax, ay) = (w[1].x - w[0].x, w[1].y - w[0].y);
        let (bx, by) = (w[2].x - w[1].x, w[2].y - w[1].y);
        let scale = ax.hypot(ay) * bx.hypot(by);
        if (ax * by - ay * bx).abs() <= CONTACT * scale && ax * bx + ay * by < 0.0 {
            return Err(GenError::Invalid("the sided wall doubles back or retraces itself; re-pick a simple open chain".into()));
        }
    }
    for (i, a) in contact.windows(2).enumerate() {
        for b in contact.windows(2).skip(i + 2) {
            if boxes && apart(a[0], a[1], b[0], b[1], CONTACT) { continue; }
            if segment_gap(a[0], a[1], b[0], b[1]) <= CONTACT {
                return Err(GenError::Invalid("the sided wall crosses or touches itself; re-pick a simple open chain".into()));
            }
        }
    }
    Ok(run)
}

// Segment bounds separated by more than the requested padding cannot have a
// smaller Euclidean gap. Strict separation retains contact/equality cases for
// the existing exact segment predicate; this is only a broad-phase rejection.
fn apart(a: Point2, b: Point2, c: Point2, d: Point2, pad: f64) -> bool {
    let finite = [a, b, c, d].iter().all(|p| p.x.is_finite() && p.y.is_finite());
    finite && (a.x.max(b.x) + pad < c.x.min(d.x) || c.x.max(d.x) + pad < a.x.min(b.x)
        || a.y.max(b.y) + pad < c.y.min(d.y) || c.y.max(d.y) + pad < a.y.min(b.y))
}

// The chord gap must exceed `floor`, so the drawn curves cannot touch, and
// reach `limit`. Errors beyond the requested ones come out of the graze.
fn room(distance: f64, wall_error: f64, move_error: f64) -> (f64, f64) {
    let graze = GRAZE.min(distance * 0.5);
    let excess = (wall_error - WALL_CHORD).max(0.0) + (move_error - CHORD).max(0.0);
    (wall_error + move_error, distance - graze + excess)
}

/// False when the wall's sampling error leaves no gap that a ride at
/// `distance` could prove. Such a wall must refuse, not pass on its chords.
#[must_use]
pub fn sided_wall_resolves(wall: &SidedWall, distance: f64) -> bool {
    let (floor, limit) = room(distance, wall.error, 0.0);
    floor < distance && limit < distance
}

// The first wall segment that `a`-`b` does not clear, with its wall.
fn blocking(
    a: Point2, b: Point2, walls: &[SidedWall], distance: f64, move_error: f64, boxes: bool,
) -> Option<(&SidedWall, Point2, Point2)> {
    walls.iter().find_map(|wall| {
        let (floor, limit) = room(distance, wall.error, move_error);
        wall.pts.windows(2).find(|w| {
            if boxes && floor.is_finite() && apart(a, b, w[0], w[1], floor.max(limit)) { return false; }
            let gap = segment_gap(a, b, w[0], w[1]);
            let clear = gap > floor && gap >= limit;
            !clear
        }).map(|w| (wall, w[0], w[1]))
    })
}

// Where the motion `a`-`b` crosses the wall segment `c`-`d`, else its nearest
// point to it. A tie keeps the deeper end, so a plunge points at its bottom.
fn contact(a: Point3, b: Point3, c: Point2, d: Point2) -> Point3 {
    let (a, b) = if a.z <= b.z { (a, b) } else { (b, a) };
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let at = |t: f64| Point3::new(a.x + t * dx, a.y + t * dy, a.z + t * (b.z - a.z));
    if segments_cross(Point2::new(a.x, a.y), Point2::new(b.x, b.y), c, d) {
        let (ex, ey) = (d.x - c.x, d.y - c.y);
        return at((((c.x - a.x) * ey - (c.y - a.y) * ex) / (dx * ey - dy * ex)).clamp(0.0, 1.0));
    }
    let len2 = dx * dx + dy * dy;
    let foot = |p: Point2| {
        if len2 > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 }
    };
    let gap = |p: Point3| point_segment_distance(Point2::new(p.x, p.y), c, d);
    let mut best = at(0.0);
    for t in [1.0, foot(c), foot(d)] {
        let next = at(t);
        if gap(next) < gap(best) { best = next; }
    }
    best
}

/// Check the ride before preview or path fitting, against every selected wall.
pub fn sided_chain_ride_clear(
    ride: &[Point2], walls: &[SidedWall], distance: f64,
) -> Result<(), GenError> {
    match ride.windows(2).find_map(|w| blocking(w[0], w[1], walls, distance, 0.0, true)) {
        Some((wall, ..)) => Err(GenError::Invalid(format!(
            "the sided ride cannot clear the whole selected wall of {} by cutter radius plus wall stock; choose a smaller tool or another side",
            wall.label
        ))),
        None => Ok(()),
    }
}

// How far the chords the walker made of this arc can stand from it. A circle's
// chords stand off by their sagitta. Where the end radii differ, the walker
// makes the radius linear in the sweep, so |p''| <= hypot(radius, 2|dr| / sweep)
// and a chord over `step` stays within |p''| step^2 / 8. This reads the count
// the walker used, so it also holds where the chord cap applies. A degenerate
// arc is one straight chord and keeps the requested error.
fn arc_error(m: &Move, arc: ArcMove, chords: usize) -> f64 {
    let (radius, sweep) = arc.radius_sweep(m.from, m.to);
    if sweep <= 0.0 { return CHORD; }
    // The walker's own radii, operation for operation.
    let (cu, cv) = arc.plane.center_uv(arc.center);
    let end_radius = |at: Point3| {
        let (u, v, _) = arc.plane.uvw(at);
        ((u - cu).powi(2) + (v - cv).powi(2)).sqrt()
    };
    let change = (end_radius(m.to) - end_radius(m.from)).abs();
    let step = sweep / chords as f64;
    let error = if change > 0.0 {
        radius.hypot(2.0 * change / sweep) * step * step / 8.0
    } else {
        2.0 * radius * (step / 4.0).sin().powi(2)
    };
    error.max(CHORD)
}

/// The generated path includes leads and their extensions, not just its ride.
/// Check plunges as points too. Only motion at or below the material top cuts.
pub fn sided_chain_path_clear(
    path: &Toolpath, walls: &[SidedWall], distance: f64, top: f64,
) -> Result<(), GenError> {
    path_with_boxes(path, walls, distance, top, true)
}

fn path_with_boxes(
    path: &Toolpath, walls: &[SidedWall], distance: f64, top: f64, boxes: bool,
) -> Result<(), GenError> {
    for (i, m) in path.moves.iter().enumerate() {
        if m.kind == MoveKind::Rapid { continue; }
        let segments = m.segments3(CHORD);
        let error = m.arc.map_or(0.0, |arc| arc_error(m, arc, segments.len()));
        // A vertical arc's chords stand off it in Z too. Keep every chord the
        // arc could be in the material under, not only those below the top.
        let clip = if m.arc.is_some_and(|arc| !arc.plane.is_xy()) { top + error } else { top };
        let at_clip = |from: Point3, to: Point3| {
            let t = (from.z - clip) / (from.z - to.z);
            Point3::new(from.x + t * (to.x - from.x), from.y + t * (to.y - from.y), clip)
        };
        for (mut a, mut b) in segments {
            if a.z.min(b.z) > clip { continue; }
            if a.z > clip {
                a = at_clip(a, b);
            } else if b.z > clip {
                b = at_clip(b, a);
            }
            if let Some((wall, c, d)) = blocking(
                Point2::new(a.x, a.y), Point2::new(b.x, b.y), walls, distance, error, boxes,
            ) {
                return Err(GenError::invalid_at(format!(
                    "a plunge, lead, extension or main pass enters the whole selected wall of {}; shorten the lead or choose another side",
                    wall.label
                ), contact(a, b, c, d)).with_ghost_moves(&path.moves[..=i]));
            }
        }
    }
    Ok(())
}

#[cfg(test)]
#[path = "contour_chain_room_tests.rs"]
mod tests;
