//! Start picks of an offset open run (#1473): the pick is a point of the
//! source run (the picked edge), and the cutter rides an offset of it. A
//! pick is taken only at the source end whose exact perpendicular image
//! is the cutter's travel start; the cut is then the automatic cut,
//! unchanged. Each other pick is refused by name - it never reverses the
//! run, never projects, and never reads a cutter-frame point as a source
//! point.
//!
//! Provenance: open-profile contouring of published CAM practice (cutter
//! radius compensation engages at the end of an open profile, RS-274
//! G41/G42 semantics) and the textbook parallel-curve end point (the end
//! of an offset curve is the source end moved along its normal). The law
//! is ours. No vendor material consulted.

use std::borrow::Cow;

use crate::geo2d::Point2;
use crate::path_picks::PickRole;

use super::contour::ContourParams;
use super::face::GenError;

/// How near (mm) the cutter start must stand to the computed image of a
/// source end. `offset_run_side` writes a clear end from the same normal
/// formula, so only float noise separates them; a swallowed end stands a
/// real distance away.
const IMAGE_TOL: f64 = 1e-6;
/// Points closer than this (mm) are one point.
const SAME: f64 = 1e-9;

fn dist(a: Point2, b: Point2) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

/// Whether the tool centre rides the source run's own line: the ride is
/// the source, in its order or reversed. Otherwise the ride is an offset.
fn rides_the_line(source: &[Point2], ride: &[Point2]) -> bool {
    let same = |a: &Point2, b: &Point2| dist(*a, *b) <= SAME;
    source.len() == ride.len()
        && (source.iter().zip(ride).all(|(a, b)| same(a, b))
            || source.iter().zip(ride.iter().rev()).all(|(a, b)| same(a, b)))
}

/// Whether `at` is the image of the source end `end` (whose neighbour on
/// the run is `next`). One frame only, read from the ride: on the line
/// the image is the end itself; on an offset it is the end moved `d`
/// along either normal of its end leg, never the end itself.
fn is_image(at: Point2, end: Point2, next: Point2, d: f64, on_line: bool) -> bool {
    if on_line {
        return dist(at, end) <= IMAGE_TOL;
    }
    let l = dist(end, next);
    if !(l > SAME && d.is_finite() && d > 0.0) {
        return false;
    }
    let (nx, ny) = (-(next.y - end.y) / l * d, (next.x - end.x) / l * d);
    dist(at, Point2::new(end.x + nx, end.y + ny)) <= IMAGE_TOL
        || dist(at, Point2::new(end.x - nx, end.y - ny)) <= IMAGE_TOL
}

/// The parameters `contour_along_chain` rides `ride` with, and the note
/// of a taken pick. Without a start pick they are `p` itself. With one,
/// the pick must be the one end of `source` whose image is the travel
/// start of `ride` (its first point under climb, its last otherwise): the
/// end itself when `ride` is the source line, else the end moved `d`
/// along its leg normal. The pick then leaves the parameters, as the cut
/// is the automatic cut. `source` is the run before its offset, `ride`
/// the tool-centre run in climb order.
pub(super) fn source_start<'a>(
    source: &[Point2],
    ride: &[Point2],
    d: f64,
    p: &'a ContourParams,
) -> Result<(Cow<'a, ContourParams>, Option<String>), GenError> {
    let Some(q) = p.picks.first(PickRole::Start).map(|k| k.xy) else {
        return Ok((Cow::Borrowed(p), None));
    };
    let unproved = || {
        GenError::Invalid(format!(
            "start point ({:.3}, {:.3}): the offset open run has no proved source endpoint mapping at its start \
             (the offset swallows that end of the run); clear the start point",
            q.x, q.y
        ))
    };
    let n = source.len();
    let start = if p.climb { ride.first() } else { ride.last() };
    let (Some(&start), true) = (start, n >= 2) else {
        return Err(unproved());
    };
    let on_line = rides_the_line(source, ride);
    let ends = [(source[0], source[1]), (source[n - 1], source[n - 2])];
    let mut owners = ends.iter().filter(|(end, next)| is_image(start, *end, *next, d, on_line));
    // Exactly one end may own the start: two is a run too short to tell.
    let (Some(&(end, _)), None) = (owners.next(), owners.next()) else {
        return Err(unproved());
    };
    if dist(q, end) > SAME {
        return Err(GenError::Invalid(format!(
            "start point ({:.3}, {:.3}): this open run starts at its end ({:.3}, {:.3}), the end that the cut \
             direction chooses; pick that end or clear the start point",
            q.x, q.y, end.x, end.y
        )));
    }
    // The proved pick is the natural start, so the cut is the automatic
    // cut: hand on no start pick. The cutter point is not a user pick and
    // must not meet the pick bounds (it can stand one offset past them).
    let mut cp = p.clone();
    cp.picks.start.clear();
    let note = format!(
        "start point: the picked run end ({:.3}, {:.3}) starts the cut - the tool centre stands {:.3} mm off it at \
         ({:.3}, {:.3})",
        end.x,
        end.y,
        dist(start, end),
        start.x,
        start.y
    );
    Ok((Cow::Owned(cp), Some(note)))
}

#[cfg(test)]
#[path = "contour_run_pick_tests.rs"]
mod tests;
