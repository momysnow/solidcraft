//! The taper's section laws (#4762): the start hole and the lead of a
//! tapered Wire Contour, judged on the lower programmed plane and on the
//! sections of the ruled surface between it and the top plane.
//!
//! The vertical cut's laws run on the top plane only. Below it the wire
//! path stands elsewhere: at the depth fraction `u` (0 = the top plane,
//! 1 = the programmed plane) the wire's centre is at
//! `top + u * (lower - top)` of each move, the linear section of the
//! ruled surface that the moves' poses state. The start hole is upright,
//! so it is the same point on every section. On each section:
//!
//! - the start hole stands on the waste side of the path - inside it for
//!   a die, outside it for a punch (the path itself stands the kerf
//!   offset off the product, so its waste side is clear by that offset);
//! - the lead from the start hole to the path's first point crosses no
//!   other stretch of the path.
//!
//! Each is refused by name. The programmed plane is judged first, so the
//! refusal names it whenever the cut breaks there.
//!
//! Provenance: plane geometry - the winding number of a point about a
//! closed polygon and the orientation test of two segments (any
//! computational-geometry text, e.g. O'Rourke, "Computational Geometry
//! in C", ch. 1 and 7). Our own code; no vendor post, control manual or
//! CAM product behaviour was consulted.

use super::super::{WireSide, PATH_TOL};
use crate::geo2d::Point2;
use crate::geometry::Point3;
use crate::machining2d::GenError;

/// The sections judged below the top plane: `u = i / SECTIONS` for
/// `i = 1..=SECTIONS`, the last of them the programmed plane itself.
const SECTIONS: u32 = 8;

/// One judged cut: the moves' lower points and poses round the ring
/// (the closing repeat of the first one included), and where it stands.
pub(super) struct Cut<'a> {
    /// Each move's lower point and its pose toward the upper guide.
    pub lean: &'a [(Point2, [f64; 3])],
    pub start: Point2,
    pub side: WireSide,
    /// The top plane and the height down to the programmed plane.
    pub top_z: f64,
    pub height: f64,
    pub angle_deg: f64,
}

/// Judge every section of `cut` below the top plane.
///
/// # Errors
/// A start hole on the product side of a section's path, a lead that
/// crosses a section's path, or a section's path that crosses itself
/// (`crossing`) - each by name, at the place.
pub(super) fn judge(cut: &Cut) -> Result<(), GenError> {
    // The closing repeat of the first point is not a ring vertex.
    let Some((_, ring)) = cut.lean.split_last() else {
        return Ok(());
    };
    // The top point of each move: its lower point carried up the pose.
    let tops: Vec<Point2> = ring
        .iter()
        .map(|&(lo, axis)| {
            let k = if axis[2] > 0.0 { cut.height / axis[2] } else { 0.0 };
            Point2::new(lo.x + axis[0] * k, lo.y + axis[1] * k)
        })
        .collect();
    let mut section = Vec::with_capacity(ring.len());
    for i in (1..=SECTIONS).rev() {
        let u = f64::from(i) / f64::from(SECTIONS);
        section.clear();
        section.extend(ring.iter().zip(&tops).map(|(&(lo, _), top)| Point2::new(top.x + u * (lo.x - top.x), top.y + u * (lo.y - top.y))));
        let z = cut.top_z - u * cut.height;
        judge_section(cut, &section, z)?;
        // #4794: and the section's path against itself.
        super::crossing::judge(cut, &section, &tops, z)?;
    }
    Ok(())
}

fn judge_section(cut: &Cut, ring: &[Point2], z: f64) -> Result<(), GenError> {
    let n = ring.len();
    if n < 3 {
        return Ok(());
    }
    let s = cut.start;
    let on_path = (0..n).any(|i| seg_dist(s, ring[i], ring[(i + 1) % n]) <= PATH_TOL);
    if on_path {
        // On the path itself: the kerf offset off the product, and no
        // lead to judge.
        return Ok(());
    }
    let inside = winding(ring, s) != 0;
    let waste = match cut.side {
        WireSide::Die => inside,
        _ => !inside,
    };
    let at = Point3::new(s.x, s.y, z);
    if !waste {
        return Err(GenError::invalid_at(
            format!(
                "wire contour: the start hole at X{:.3} Y{:.3} is clear of the wire path on the top plane Z{:.3}, but at Z{z:.3} the {:.3} degree taper leans the path past it - a wire threaded there would burn the {}; move the start hole clear of the path on both planes",
                s.x,
                s.y,
                cut.top_z,
                cut.angle_deg,
                cut.side.word()
            ),
            at,
        ));
    }
    // The lead ends on the ring's first point: the two sides that meet
    // there share that end with it and cannot be crossed.
    for i in 1..n.saturating_sub(1) {
        let (a, b) = (ring[i], ring[i + 1]);
        if meet(s, ring[0], a, b) {
            return Err(GenError::invalid_at(
                format!(
                    "wire contour: the lead from the start hole at X{:.3} Y{:.3} crosses the leaning wire path at Z{z:.3} (the side from X{:.3} Y{:.3}) - the wire would burn the {} there; move the start hole so its lead meets the path without crossing it on any plane",
                    s.x,
                    s.y,
                    a.x,
                    a.y,
                    cut.side.word()
                ),
                at,
            ));
        }
    }
    Ok(())
}

/// Twice the signed area of the triangle `a b c`: positive when `c` is
/// on the left of `a -> b`.
fn orient(a: Point2, b: Point2, c: Point2) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

/// The winding number of the closed polygon `ring` about `q` (not on it).
fn winding(ring: &[Point2], q: Point2) -> i32 {
    let n = ring.len();
    let mut w = 0;
    for i in 0..n {
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        if a.y <= q.y {
            if b.y > q.y && orient(a, b, q) > 0.0 {
                w += 1;
            }
        } else if b.y <= q.y && orient(a, b, q) < 0.0 {
            w -= 1;
        }
    }
    w
}

/// How far `q` stands from the segment `a b`.
pub(super) fn seg_dist(q: Point2, a: Point2, b: Point2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((q.x - a.x) * dx + (q.y - a.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (q.x - (a.x + t * dx)).hypot(q.y - (a.y + t * dy))
}

/// Whether the closed segments `p q` and `a b` share a point - a touch
/// counts, so a lead that only grazes the path is refused, never cut.
pub(super) fn meet(p: Point2, q: Point2, a: Point2, b: Point2) -> bool {
    let (d1, d2, d3, d4) = (orient(p, q, a), orient(p, q, b), orient(a, b, p), orient(a, b, q));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return true;
    }
    let within = |u: Point2, v: Point2, w: Point2| w.x >= u.x.min(v.x) && w.x <= u.x.max(v.x) && w.y >= u.y.min(v.y) && w.y <= u.y.max(v.y);
    (d1 == 0.0 && within(p, q, a)) || (d2 == 0.0 && within(p, q, b)) || (d3 == 0.0 && within(a, b, p)) || (d4 == 0.0 && within(a, b, q))
}
