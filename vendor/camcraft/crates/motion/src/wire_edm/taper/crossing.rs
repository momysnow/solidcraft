//! The taper's self-crossing law (#4794): one section of the leaning
//! wire path, judged against itself.
//!
//! The vertical cut's kerf law runs on the top plane, where the path
//! stands clear of itself. Further down the lean moves every side, and
//! two stretches of the path can move through each other: a neck that
//! the taper closes, a slot it shuts. Each such crossing puts the wire
//! on the far side of another stretch, in the product that stretch
//! keeps. So two sides of a section that are not neighbours and that
//! meet (cross, or stand within [`PATH_TOL`]) are refused by name.
//!
//! One crossing is the control's own and is told apart: the corner loop
//! of the cone rule. There the wire pivots about one top-plane point,
//! and where the taper narrows the corner the two sides overrun each
//! other on the lower plane before the pivot joins them. Every vertex
//! of that loop leans from the one top point, which is how it is known.
//! The loop lies between the section's path and the top path, so it is
//! in the product exactly where the product grows downward: a punch
//! that widens, a die that narrows. There the wire overruns the corner
//! by the loop's depth - how far its vertices stand off the two sides'
//! lines - and a depth above [`COVER_TOL`] is refused by name. That
//! tolerance is the cover law's, and for its reason: the facet turns of
//! a tessellated round lay loops of a micron, a drawn corner lays one
//! of the lean itself. On the other side the loop is in the waste.
//!
//! Provenance: plane geometry - the orientation test of two segments
//! and the distance of a point from a line (any computational-geometry
//! text, e.g. O'Rourke, "Computational Geometry in C", ch. 1 and 7),
//! and the self-intersection of an offset curve at a corner it shortens
//! (the "swallowtail" of the offset-curve literature). Our own code; no
//! vendor post, control manual or CAM product behaviour was consulted.

use super::super::{WireSide, COVER_TOL, PATH_TOL};
use super::planes::{meet, seg_dist, Cut};
use crate::geo2d::Point2;
use crate::geometry::Point3;
use crate::machining2d::GenError;

/// Judge the closed section `ring` (at height `z`) against itself;
/// `tops[i]` is the top-plane point that `ring[i]` leans from.
///
/// # Errors
/// Two sides that are not neighbours and meet, or a cone corner loop
/// deeper in the product than [`COVER_TOL`] - each by name, at the place.
pub(super) fn judge(cut: &Cut, ring: &[Point2], tops: &[Point2], z: f64) -> Result<(), GenError> {
    let n = ring.len();
    if n < 4 || tops.len() != n {
        return Ok(());
    }
    // The loop of a cone corner lies toward the top path: in the product
    // where the product grows downward.
    let widens = cut.angle_deg > 0.0;
    let in_product = match cut.side {
        WireSide::Die => !widens,
        _ => widens,
    };
    for i in 0..n {
        let (a0, a1) = (ring[i], ring[(i + 1) % n]);
        for j in i + 2..n {
            // The last side is the first side's neighbour round the ring.
            if i == 0 && j + 1 == n {
                continue;
            }
            let (b0, b1) = (ring[j], ring[(j + 1) % n]);
            if apart(a0, a1, b0, b1) || !touch(a0, a1, b0, b1) {
                continue;
            }
            // The vertices between the two sides, either way round.
            let pivot = one_top(tops, i + 1, j - i).or_else(|| one_top(tops, (j + 1) % n, n - (j - i)));
            let Some(q) = pivot else {
                return Err(GenError::invalid_at(
                    format!(
                        "wire contour: at Z{z:.3} the {:.3} degree taper leans the wire path through itself - the side from X{:.3} Y{:.3} meets the side from X{:.3} Y{:.3}, and the wire would cut through the {} between them; reduce the taper, or widen the profile there",
                        cut.angle_deg,
                        a0.x,
                        a0.y,
                        b0.x,
                        b0.y,
                        cut.side.word()
                    ),
                    Point3::new(a0.x, a0.y, z),
                ));
            };
            if !in_product {
                continue;
            }
            let depth = (0..n)
                .filter(|&v| near(tops[v], q))
                .map(|v| line_dist(ring[v], a0, a1).max(line_dist(ring[v], b0, b1)))
                .fold(0.0_f64, f64::max);
            if depth > COVER_TOL {
                return Err(GenError::invalid_at(
                    format!(
                        "wire contour: at the corner at X{:.3} Y{:.3} the cone corner rule turns the leaning wire back over its own path - at Z{z:.3} it cuts {depth:.4} mm into the {}; reduce the taper, or round the corner",
                        q.x,
                        q.y,
                        cut.side.word()
                    ),
                    Point3::new(q.x, q.y, z),
                ));
            }
        }
    }
    Ok(())
}

fn near(p: Point2, q: Point2) -> bool {
    (p.x - q.x).hypot(p.y - q.y) <= PATH_TOL
}

/// The one top-plane point that the `len` vertices from `first` (round
/// the ring) all lean from, if there is one: a pivot of the cone rule.
fn one_top(tops: &[Point2], first: usize, len: usize) -> Option<Point2> {
    let n = tops.len();
    let q = *tops.get(first % n)?;
    (0..len).all(|k| near(tops[(first + k) % n], q)).then_some(q)
}

/// Whether the boxes of the segments `a0 a1` and `b0 b1` stand further
/// apart than [`PATH_TOL`]: the cheap test before the exact one.
fn apart(a0: Point2, a1: Point2, b0: Point2, b1: Point2) -> bool {
    a0.x.max(a1.x) + PATH_TOL < b0.x.min(b1.x)
        || b0.x.max(b1.x) + PATH_TOL < a0.x.min(a1.x)
        || a0.y.max(a1.y) + PATH_TOL < b0.y.min(b1.y)
        || b0.y.max(b1.y) + PATH_TOL < a0.y.min(a1.y)
}

/// Whether the two segments cross or stand within [`PATH_TOL`] of each
/// other. Two segments that do not cross are nearest at an end of one.
fn touch(a0: Point2, a1: Point2, b0: Point2, b1: Point2) -> bool {
    meet(a0, a1, b0, b1) || seg_dist(a0, b0, b1).min(seg_dist(a1, b0, b1)).min(seg_dist(b0, a0, a1)).min(seg_dist(b1, a0, a1)) <= PATH_TOL
}

/// How far `q` stands from the line through `a` and `b` (from `a`
/// itself, when the two are one point).
fn line_dist(q: Point2, a: Point2, b: Point2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let l = dx.hypot(dy);
    if l > 0.0 {
        ((q.x - a.x) * dy - (q.y - a.y) * dx).abs() / l
    } else {
        (q.x - a.x).hypot(q.y - a.y)
    }
}
