//! The exact segment-to-triangle distance: the point, edge and face
//! reduction of Ericson, "Real-Time Collision Detection" (2005), 5.1.
//! Moved here unchanged from the Rotary Flow guard (#4754), so that the
//! crease pair and that guard prove a swept ball with one law.

use crate::geometry::{Point3, Triangle};

use super::support::closest_pt_tri;

/// The squared distance from `p` to the segment `a -> b`.
fn pt_seg2(p: Point3, a: Point3, b: Point3) -> f64 {
    let ab = b - a;
    let l = ab.dot(ab);
    let t = if l > 0.0 {
        ((p - a).dot(ab) / l).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let q = Point3::new(a.x + ab.x * t, a.y + ab.y * t, a.z + ab.z * t);
    let d = p - q;
    d.dot(d)
}

/// The distance between the segments `p1 -> q1` and `p2 -> q2`: the
/// clamped two-line solve, with every endpoint-to-segment distance as
/// the complete candidate set for the degenerate and parallel cases.
fn seg_seg(p1: Point3, q1: Point3, p2: Point3, q2: Point3) -> f64 {
    let mut best = pt_seg2(p1, p2, q2)
        .min(pt_seg2(q1, p2, q2))
        .min(pt_seg2(p2, p1, q1))
        .min(pt_seg2(q2, p1, q1));
    let (d1, d2, r) = (q1 - p1, q2 - p2, p1 - p2);
    let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    let (b, c) = (d1.dot(d2), d1.dot(r));
    let den = a * e - b * b;
    if a > 1e-30 && e > 1e-30 && den > 1e-18 * a * e {
        let s = ((b * f - c * e) / den).clamp(0.0, 1.0);
        let t = ((b * s + f) / e).clamp(0.0, 1.0);
        let s = ((b * t - c) / a).clamp(0.0, 1.0);
        let x = Point3::new(p1.x + d1.x * s, p1.y + d1.y * s, p1.z + d1.z * s);
        let y = Point3::new(p2.x + d2.x * t, p2.y + d2.y * t, p2.z + d2.z * t);
        let d = x - y;
        best = best.min(d.dot(d));
    }
    best.sqrt()
}

/// The exact distance between the segment `a -> b` and the facet `t`:
/// the two endpoint-to-face distances, the three edge pairs, and zero
/// where the segment pierces the face.
pub(crate) fn seg_tri(a: Point3, b: Point3, t: &Triangle) -> f64 {
    let (e0, e1) = (t.b - t.a, t.c - t.a);
    let n = e0.cross(e1);
    let nn = n.dot(n);
    if nn > 1e-24 {
        let (da, db) = (n.dot(a - t.a), n.dot(b - t.a));
        if da * db < 0.0 {
            let s = da / (da - db);
            let ab = b - a;
            let w = Point3::new(a.x + ab.x * s, a.y + ab.y * s, a.z + ab.z * s) - t.a;
            let (u, v) = (w.cross(e1).dot(n) / nn, e0.cross(w).dot(n) / nn);
            if u >= -1e-9 && v >= -1e-9 && u + v <= 1.0 + 1e-9 {
                return 0.0;
            }
        }
    }
    let pt = |p: Point3| {
        let d = p - closest_pt_tri(p, &[t.a, t.b, t.c]);
        d.dot(d).sqrt()
    };
    let mut d = pt(a).min(pt(b));
    for (p, q) in [(t.a, t.b), (t.b, t.c), (t.c, t.a)] {
        d = d.min(seg_seg(a, b, p, q));
    }
    d
}
