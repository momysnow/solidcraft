//! The link audit of the multi-axis curve pass (#4684): every rapid and
//! plunge of the finished stream is swept as the ball it carries and
//! measured against the model, and a link whose ball would pass
//! through material refuses the pass by name. The curve pass reaches
//! its chains from above (a vertical descent onto the first station,
//! a vertical rise off the last, travel on the hop plane); this audit
//! is what keeps those fixed link shapes honest on every input.
//!
//! Provenance: segment-triangle distance as the minimum of the endpoint
//! and edge-segment distances (closest-point laws of standard
//! computational geometry, e.g. Ericson, "Real-Time Collision
//! Detection", ch. 5) with the Moller-Trumbore crossing test. Written
//! from those sources and our own design notes; no vendor material
//! consulted.

use crate::cl::{Move, MoveKind};
use crate::finishing3d::closest_pt_tri;
use crate::geometry::{Point3, Triangle};
use crate::machining2d::GenError;

const UP: [f64; 3] = [0.0, 0.0, 1.0];

fn dot(a: Point3, b: Point3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

fn sub(a: Point3, b: Point3) -> Point3 {
    Point3::new(a.x - b.x, a.y - b.y, a.z - b.z)
}

fn cross(a: Point3, b: Point3) -> Point3 {
    Point3::new(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)
}

fn at(a: Point3, d: Point3, t: f64) -> Point3 {
    Point3::new(a.x + d.x * t, a.y + d.y * t, a.z + d.z * t)
}

fn len(v: Point3) -> f64 {
    dot(v, v).sqrt()
}

/// The ball centre of a tip held under `pose` (None: upright).
fn centre(tip: Point3, pose: Option<[f64; 3]>, r: f64) -> Point3 {
    let a = pose.unwrap_or(UP);
    Point3::new(tip.x + a[0] * r, tip.y + a[1] * r, tip.z + a[2] * r)
}

/// The distance between segments `p0 p1` and `q0 q1` (closest points
/// by clamped parameters; a zero-length segment is a point).
fn seg_seg(p0: Point3, p1: Point3, q0: Point3, q1: Point3) -> f64 {
    let (d1, d2, r) = (sub(p1, p0), sub(q1, q0), sub(p0, q0));
    let (a, e, f) = (dot(d1, d1), dot(d2, d2), dot(d2, r));
    let tiny = 1e-24;
    let (s, t) = if a <= tiny && e <= tiny {
        (0.0, 0.0)
    } else if a <= tiny {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = dot(d1, r);
        if e <= tiny {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = dot(d1, d2);
            let den = a * e - b * b;
            let mut s = if den > tiny { ((b * f - c * e) / den).clamp(0.0, 1.0) } else { 0.0 };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    len(sub(at(p0, d1, s), at(q0, d2, t)))
}

/// Does the segment `p0 p1` cross the triangle (Moller-Trumbore, both
/// faces, parameter inside the segment)?
fn crosses(p0: Point3, p1: Point3, f: &Triangle) -> bool {
    let d = sub(p1, p0);
    let (e1, e2) = (sub(f.b, f.a), sub(f.c, f.a));
    let h = cross(d, e2);
    let det = dot(e1, h);
    if !det.is_finite() || det.abs() <= 1e-18 {
        return false; // parallel: the edge distances answer instead
    }
    let inv = 1.0 / det;
    let s = sub(p0, f.a);
    let u = inv * dot(s, h);
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let q = cross(s, e1);
    let v = inv * dot(d, q);
    if v < 0.0 || u + v > 1.0 {
        return false;
    }
    let t = inv * dot(e2, q);
    (0.0..=1.0).contains(&t)
}

/// The distance between the segment `p0 p1` and a triangle.
fn seg_tri(p0: Point3, p1: Point3, f: &Triangle) -> f64 {
    if crosses(p0, p1, f) {
        return 0.0;
    }
    let tri = [f.a, f.b, f.c];
    let mut d = len(sub(p0, closest_pt_tri(p0, &tri))).min(len(sub(p1, closest_pt_tri(p1, &tri))));
    for (a, b) in [(f.a, f.b), (f.b, f.c), (f.c, f.a)] {
        d = d.min(seg_seg(p0, p1, a, b));
    }
    d
}

/// Sweep the ball of every rapid and plunge in `moves` and refuse the
/// first link whose ball comes nearer than `r - band` to any facet.
/// The ball travels from the centre under the pose held before the
/// move to the centre under the move's own pose (a standstill swing is
/// read as the chord of the centres). `boxes` are the facets' bounds.
pub(super) fn audit_links(
    moves: &[Move],
    facets: &[Triangle],
    boxes: &[[f64; 6]],
    r: f64,
    band: f64,
) -> Result<(), GenError> {
    let reach = r - band;
    let mut held: Option<[f64; 3]> = None;
    for (i, m) in moves.iter().enumerate() {
        let pose = m.axis.or(held);
        if matches!(m.kind, MoveKind::Rapid | MoveKind::Plunge) {
            let (c0, c1) = (centre(m.from, held, r), centre(m.to, pose, r));
            let lo = [c0.x.min(c1.x) - reach, c0.y.min(c1.y) - reach, c0.z.min(c1.z) - reach];
            let hi = [c0.x.max(c1.x) + reach, c0.y.max(c1.y) + reach, c0.z.max(c1.z) + reach];
            for (fi, f) in facets.iter().enumerate() {
                let b = boxes.get(fi).copied().unwrap_or([
                    f64::NEG_INFINITY,
                    f64::NEG_INFINITY,
                    f64::NEG_INFINITY,
                    f64::INFINITY,
                    f64::INFINITY,
                    f64::INFINITY,
                ]);
                if b[3] < lo[0] || b[0] > hi[0] || b[4] < lo[1] || b[1] > hi[1] || b[5] < lo[2] || b[2] > hi[2] {
                    continue;
                }
                let d = seg_tri(c0, c1, f);
                if d.is_nan() || d < reach {
                    let what = if m.kind == MoveKind::Plunge { "plunge" } else { "rapid" };
                    let e = GenError::Invalid(format!(
                        "multi-axis contour: the {what} link from ({:.3}, {:.3}, {:.3}) to \
                         ({:.3}, {:.3}, {:.3}) passes through the part - the pass reaches its \
                         chains from above; pick a chain open to the top, or raise the retract \
                         height",
                        m.from.x, m.from.y, m.from.z, m.to.x, m.to.y, m.to.z
                    ));
                    return Err(e.with_ghost_moves(&moves[..i]));
                }
            }
        }
        held = pose;
    }
    Ok(())
}

#[cfg(test)]
#[path = "curve_links_tests.rs"]
mod tests;
