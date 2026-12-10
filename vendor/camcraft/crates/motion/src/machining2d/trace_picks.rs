//! Trace start and exit picks (#3325, design #1448). A trace rides closed
//! loops, each pass from a point of the loop round to the same point. A
//! start pick chooses the loop that is cut first and the point of that
//! loop where its pass starts; an exit pick chooses the loop that is cut
//! last and the point where its pass starts and so stops. A pick only
//! re-seats a loop (a cyclic shift of its points, with the pick's foot as
//! one more point on its own segment) and re-orders the loops: every loop
//! is cut whole, in the same sense, so no new move shape. A pick that the
//! trace cannot hold is refused by name, never moved.
//!
//! Provenance: elementary plane geometry (point to segment distance, a
//! cyclic shift of a closed polyline) over the general machining practice
//! of a chosen entry and exit position; our own design, no vendor material.

use crate::cl::Toolpath;
use crate::geo2d::{Loop, Point2, Region};
use crate::path_picks::{PathPicks, PickRole};

use super::face::GenError;
use super::slots::{TraceParams, trace, trace_passes};

/// Two distances this near are the same distance (mm).
const TIE: f64 = 1e-9;

/// Two points this near are one point of a loop (mm).
const SAME_POINT: f64 = 1e-9;

/// Two feet farther apart than this are two places on the trace (mm).
const SAME_PLACE: f64 = 1e-6;

/// The loops of `region` as open rings (no repeated first point), in the
/// trace's own order - `|area|` descending - and its own sense: the
/// loop's points under climb, reversed otherwise.
pub(super) fn rings(region: &Region, climb: bool) -> Vec<Vec<Point2>> {
    let mut loops: Vec<&Loop> = region.loops().iter().collect();
    loops.sort_by(|x, y| y.area().abs().total_cmp(&x.area().abs()));
    loops
        .iter()
        .map(|l| if climb { l.points().to_vec() } else { l.points().iter().rev().copied().collect() })
        .collect()
}

/// `ring` as a pass: closed on its first point, so the cut joins there.
pub(super) fn closed(mut ring: Vec<Point2>) -> Vec<Point2> {
    if let Some(&start) = ring.first() {
        ring.push(start);
    }
    ring
}

/// Where a pick meets the trace: the nearest point of the nearest loop.
#[derive(Clone, Copy, Debug)]
struct Foot {
    /// Index of the loop in [`rings`].
    ring: usize,
    /// Index of the loop segment (`seg` -> `seg + 1`, cyclic) it is on.
    seg: usize,
    at: Point2,
    /// Distance from the pick (mm).
    d: f64,
}

fn dist(a: Point2, b: Point2) -> f64 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt()
}

/// The foot of `q` on every segment of every ring.
fn feet(rings: &[Vec<Point2>], q: Point2) -> Vec<Foot> {
    let mut out = Vec::new();
    for (ring, pts) in rings.iter().enumerate() {
        for (seg, (a, b)) in pts.iter().zip(pts.iter().cycle().skip(1)).enumerate() {
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 0.0 { ((q.x - a.x) * dx + (q.y - a.y) * dy) / l2 } else { 0.0 };
            // A foot on a vertex is that vertex to the bit.
            let at = if t <= 0.0 || t.is_nan() {
                *a
            } else if t >= 1.0 {
                *b
            } else {
                Point2::new(a.x + t * dx, a.y + t * dy)
            };
            out.push(Foot { ring, seg, at, d: dist(q, at) });
        }
    }
    out
}

/// The foot of the pick of `role`; `Ok(None)` without that pick. Refused
/// by name: a pick farther than `reach` from every loop, and a pick the
/// same distance from two places of the trace.
fn picked(
    rings: &[Vec<Point2>],
    picks: &PathPicks,
    role: PickRole,
    reach: f64,
    kind: &str,
    boundary: &str,
) -> Result<Option<Foot>, GenError> {
    let Some(q) = picks.first(role).map(|k| k.xy) else {
        return Ok(None);
    };
    let what = role.word();
    let at = format!("{what} point ({:.3}, {:.3})", q.x, q.y);
    let all = feet(rings, q);
    let Some(best) = all.iter().copied().min_by(|x, y| x.d.total_cmp(&y.d)) else {
        return Err(GenError::Empty(format!("empty {kind} region")));
    };
    if best.d.is_nan() || best.d > reach {
        return Err(GenError::Invalid(format!(
            "{at} is {:.3} mm from the {boundary} line, farther than the {reach:.3} mm a {what} point \
             may sit from it - pick on or beside the loop to {what} at",
            best.d
        )));
    }
    if all.iter().any(|f| (f.d - best.d).abs() <= TIE && dist(f.at, best.at) > SAME_PLACE) {
        return Err(GenError::Invalid(format!(
            "{at} is the same distance from two places on the {boundary} line - pick nearer the place to {what} at"
        )));
    }
    Ok(Some(best))
}

/// `pts` (an open ring) re-sequenced to start at the foot `f`: the foot,
/// then the ring's points from the end of the foot's segment round to
/// its start. A foot on a vertex adds no point.
fn seated(pts: &[Point2], f: &Foot) -> Vec<Point2> {
    let mut out = Vec::with_capacity(pts.len() + 1);
    out.push(f.at);
    for v in pts.iter().cycle().skip(f.seg + 1).take(pts.len()) {
        if out.last().is_none_or(|l| dist(*l, *v) > SAME_POINT) {
            out.push(*v);
        }
    }
    if out.len() > 1 && out.last().is_some_and(|l| dist(*l, f.at) <= SAME_POINT) {
        out.pop();
    }
    out
}

/// [`trace`] under the user's start and exit picks. Without a pick it is
/// [`trace`] itself, to the move.
///
/// The loop nearest the start pick is cut first, and its pass starts
/// where the pick meets it. The loop nearest the exit pick is cut last,
/// and its pass starts - and, the loop being closed, stops - where the
/// pick meets it. The other loops keep the trace's order. `reach` is how
/// far (mm) a pick may sit from the traced line.
///
/// Refused by name: a pick that is not finite, a pick farther than
/// `reach` from every loop, a pick the same distance from two places of
/// the trace, and an exit pick on the loop of the start pick that the
/// start pick does not let it hold (another place of the one loop, or
/// that loop cut first among several).
pub fn trace_picked(region: &Region, p: &TraceParams, picks: &PathPicks, reach: f64) -> Result<Toolpath, GenError> {
    if picks.is_empty() {
        return trace(region, p);
    }
    if let Some(why) = picks.refusal() {
        return Err(GenError::Invalid(why));
    }
    p.validate()?;
    if region.is_empty() {
        return Err(GenError::Empty("empty trace region".into()));
    }
    let passes = seat_closed_rings(rings(region, p.climb), picks, reach, "trace", "traced")?;
    trace_passes(&passes, p)
}

/// Seat and order already oriented rings, without reversing or shortening them.
/// Each input omits the repeated closing point. The output passes include it.
pub(super) fn seat_closed_rings(
    mut rings: Vec<Vec<Point2>>,
    picks: &PathPicks,
    reach: f64,
    kind: &str,
    boundary: &str,
) -> Result<Vec<Vec<Point2>>, GenError> {
    if !reach.is_finite() || reach <= 0.0 {
        return Err(GenError::Invalid(format!(
            "{kind}: the distance a start or exit point may sit from the {boundary} line must be positive and finite"
        )));
    }
    let start = picked(&rings, picks, PickRole::Start, reach, kind, boundary)?;
    let exit = picked(&rings, picks, PickRole::Exit, reach, kind, boundary)?;
    if let (Some(s), Some(e), Some(q)) = (start, exit, picks.first(PickRole::Exit))
        && s.ring == e.ring
    {
        let at = format!("exit point ({:.3}, {:.3})", q.xy.x, q.xy.y);
        if rings.len() > 1 {
            return Err(GenError::Invalid(format!(
                "{at}: its nearest loop is the loop that the start point puts first, and of the {} {boundary} \
                 loops that loop cannot also be cut last - pick the exit on another loop, or clear the exit \
                 point or the start point",
                rings.len()
            )));
        }
        if dist(s.at, e.at) > SAME_PLACE {
            return Err(GenError::Invalid(format!(
                "{at}: the {boundary} loop is closed, so the pass that starts at ({:.3}, {:.3}) stops there, \
                 not at ({:.3}, {:.3}) where the exit point meets the loop - pick the exit at the start, \
                 or clear the exit point or the start point",
                s.at.x, s.at.y, e.at.x, e.at.y
            )));
        }
    }
    // The exit seats and orders its loop only where the start has not.
    let exit = exit.filter(|e| start.is_none_or(|s| s.ring != e.ring));
    let mut order: Vec<usize> = (0..rings.len()).collect();
    if let Some(s) = start {
        if let Some(r) = rings.get_mut(s.ring) {
            *r = seated(r, &s);
        }
        order.retain(|&i| i != s.ring);
        order.insert(0, s.ring);
    }
    if let Some(e) = exit {
        if let Some(r) = rings.get_mut(e.ring) {
            *r = seated(r, &e);
        }
        order.retain(|&i| i != e.ring);
        order.push(e.ring);
    }
    Ok(order.into_iter().filter_map(|i| rings.get(i).cloned()).map(closed).collect())
}
