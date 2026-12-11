//! What a stock-removal simulation draws, as plain geometry: an arc move as points, the crease
//! edges and shading normals of a cut stock's mesh, the tool as stacked cylinders, and the ring
//! that shows the spindle's turning.

use std::collections::HashMap;
use std::f64::consts::TAU;
use std::hash::Hash;

use cad_mesh::Mesh;
use cad_values::Vec3;

use crate::det;
use crate::prelude::*;

/// A triangle corner: its position and the normal it shades with.
pub type Corner = (Vec3, Vec3);

/// The points of an arc move from `a` to `b` about `centre` and the axis `normal` (counter-clockwise
/// seen from the normal's tip when `ccw`), with `turns` more whole turns and any rise along the
/// normal shared out evenly (a helix): `segments_per_turn` pieces a turn, 2 to 4096 in all, `a` and
/// `b` included. Ends on one point make a full turn. Just `[a, b]` for no normal or no radius.
#[must_use]
pub fn arc_points(
    a: [f64; 3],
    b: [f64; 3],
    centre: [f64; 3],
    normal: [f64; 3],
    ccw: bool,
    turns: u32,
    segments_per_turn: usize,
) -> Vec<[f64; 3]> {
    let (av, bv, c) = (Vec3::from(a), Vec3::from(b), Vec3::from(centre));
    let Some(n) = Vec3::from(normal).normalized().filter(|n| n.is_finite()) else {
        return vec![a, b];
    };
    // Radial vectors in the arc's plane, the axial part kept apart (a helix climbs along the normal).
    let radial = |p: Vec3| {
        let d = p - c;
        let h = d.dot(n);
        (d - n * h, h)
    };
    let ((ra, ha), (rb, hb)) = (radial(av), radial(bv));
    let r = ra.len();
    if r.is_nan() || r <= 0.0 {
        return vec![a, b];
    }
    let ua = ra * (1.0 / r);
    let va = n.cross(ua);
    // The angle from a to b about n, counter-clockwise, then taken the way the arc goes.
    let mut sweep = det::atan2(rb.dot(va), rb.dot(ua));
    if ccw {
        if sweep <= 0.0 {
            sweep += TAU;
        }
    } else if sweep >= 0.0 {
        sweep -= TAU;
    }
    // Start and end on one point: a full circle.
    if av.dist(bv) < 1.0e-9 * r.max(1.0) && (hb - ha).abs() < 1.0e-9 {
        sweep = if ccw { TAU } else { -TAU };
    }
    let total = sweep + (f64::from(turns) * TAU).copysign(sweep);
    let steps = ((total.abs() / TAU * segments_per_turn as f64).ceil() as usize).clamp(2, 4096);
    let mut out = Vec::with_capacity(steps + 1);
    out.push(a);
    for s in 1..steps {
        let t = s as f64 / steps as f64;
        let (sn, cs) = det::sin_cos(total * t);
        let h = ha + (hb - ha) * t;
        out.push(<[f64; 3]>::from(c + (ua * cs + va * sn) * r + n * h));
    }
    out.push(b);
    out
}

/// The edges where two faces meet at more than the angle whose cosine is `crease_cos`, as their end
/// points. `key` names an edge by its two vertices, so the same edge of both faces gets the same key.
/// An edge with one face is a boundary and one with three or more is not a plain crease: neither is
/// given.
pub fn crease_edges<K: Eq + Hash>(
    mesh: &Mesh,
    key: impl Fn(u32, u32) -> K,
    crease_cos: f64,
) -> Vec<[Vec3; 2]> {
    /// An edge's end points and the normals of the faces on it, up to two.
    #[derive(Default)]
    struct Side {
        ends: [Vec3; 2],
        normals: [Option<Vec3>; 2],
        more: bool,
    }
    let mut sides: HashMap<K, Side> = HashMap::new();
    for &[i0, i1, i2] in &mesh.triangles {
        let [Some(a), Some(b), Some(c)] =
            [i0, i1, i2].map(|i| mesh.positions.get(i as usize).copied())
        else {
            continue;
        };
        // A degenerate triangle has no face to meet another along an edge.
        let Some(normal) = (b - a).cross(c - a).normalized() else {
            continue;
        };
        for (i, j, p, q) in [(i0, i1, a, b), (i1, i2, b, c), (i2, i0, c, a)] {
            let side = sides.entry(key(i, j)).or_insert_with(|| Side {
                ends: [p, q],
                ..Side::default()
            });
            match side.normals {
                [None, _] => side.normals = [Some(normal), None],
                [first, None] => side.normals = [first, Some(normal)],
                _ => side.more = true,
            }
        }
    }
    sides
        .into_values()
        .filter(|s| !s.more && matches!(s.normals, [Some(n), Some(m)] if n.dot(m) < crease_cos))
        .map(|s| s.ends)
        .collect()
}

/// Each triangle of `mesh` with its tag (its `tri_face`, 0 when it has none) and its corners, each
/// with the normal it shades with: the stored vertex normal while its cosine with the face's own is
/// at least `crease_cos`, else the face's, so a crease shades flat on each side instead of being
/// smoothed across. A triangle with a missing vertex, or with no face normal and no stored normal,
/// is left out.
#[must_use]
pub fn shaded_triangles(mesh: &Mesh, crease_cos: f64) -> Vec<(u32, [Corner; 3])> {
    let corners = |[i0, i1, i2]: [u32; 3]| -> Option<[Corner; 3]> {
        let [Some(pa), Some(pb), Some(pc)] =
            [i0, i1, i2].map(|i| mesh.positions.get(i as usize).copied())
        else {
            return None;
        };
        let face = (pb - pa).cross(pc - pa).normalized();
        let corner = |i: u32, p: Vec3| -> Option<Corner> {
            let n = match (mesh.normals.get(i as usize).copied(), face) {
                (Some(s), Some(f)) if s.dot(f) >= crease_cos => s,
                (_, Some(f)) => f,
                (s, None) => s?,
            };
            Some((p, n))
        };
        Some([corner(i0, pa)?, corner(i1, pb)?, corner(i2, pc)?])
    };
    mesh.triangles
        .iter()
        .enumerate()
        .filter_map(|(k, &t)| Some((mesh.tri_face.get(k).copied().unwrap_or(0), corners(t)?)))
        .collect()
}

/// The triangles of cylinders stacked along `axis` from `tip`, each a `(diameter, length)` that
/// starts where the one before it ends, as corners of (position, outward normal) with `sides` sides
/// (at least 3). Every triangle's winding agrees with its normals. A zero axis is taken as world Z.
#[must_use]
pub fn stacked_cylinders(
    tip: Vec3,
    axis: Vec3,
    parts: &[(f64, f64)],
    sides: usize,
) -> Vec<[Corner; 3]> {
    let sides = sides.max(3);
    // The axis, and two unit vectors across it for the circles. (u, v, w) is right-handed.
    let w = axis.normalized().unwrap_or(Vec3::Z);
    let u = w.any_perp();
    let v = w.cross(u);
    let radial = |k: usize| {
        let (sn, cs) = det::sin_cos(TAU * (k % sides) as f64 / sides as f64);
        u * cs + v * sn
    };
    let mut tris: Vec<[Corner; 3]> = Vec::with_capacity(sides * 4 * parts.len());
    let mut base = tip;
    for &(diameter, length) in parts {
        let top = base + w * length;
        let r = diameter / 2.0;
        for k in 0..sides {
            let (d0, d1) = (radial(k), radial(k + 1));
            let (p0, p1) = (base + d0 * r, base + d1 * r);
            let (q0, q1) = (top + d0 * r, top + d1 * r);
            tris.push([(p0, d0), (p1, d1), (q1, d1)]);
            tris.push([(p0, d0), (q1, d1), (q0, d0)]);
            tris.push([(base, -w), (p1, -w), (p0, -w)]);
            tris.push([(top, w), (q0, w), (q1, w)]);
        }
        base = top;
    }
    tris
}

/// The ring that shows a spindle turning: `steps + 1` points of 80% of a circle of `radius` about
/// `axis`, `lift` up the axis from `tip`, running clockwise seen from above the tool when
/// `clockwise`; and its arrowhead, the ring's last point with a point back along the ring and one
/// out from it. `None` for a zero axis.
#[must_use]
pub fn spindle_ring(
    tip: Vec3,
    axis: Vec3,
    radius: f64,
    lift: f64,
    clockwise: bool,
    steps: usize,
) -> Option<(Vec<Vec3>, [Vec3; 3])> {
    let n = axis.normalized()?;
    // The side the arrowhead sits on: world X (or Y, for an axis near X) crossed with the axis.
    let u = -n.any_perp();
    let v = n.cross(u);
    let top = tip + n * lift;
    let sign = if clockwise { -1.0 } else { 1.0 };
    let point = |a: f64| {
        let (sn, cs) = det::sin_cos(a);
        top + (u * cs + v * (sign * sn)) * radius
    };
    let sweep = TAU * 0.8;
    let steps = steps.max(1);
    let ring = (0..=steps)
        .map(|s| point(sweep * s as f64 / steps as f64))
        .collect();
    let (head, back) = (point(sweep), point(sweep - 0.35));
    let outward = back + (head - top) * 0.25;
    Some((ring, [head, back, outward]))
}

#[cfg(test)]
mod tests {
    use super::{arc_points, spindle_ring, stacked_cylinders};
    use crate::prelude::*;
    use cad_values::Vec3;

    #[test]
    fn a_half_turn_arc_stays_on_its_circle_and_ends_where_it_should() {
        let pts = arc_points(
            [1.0, 0.0, 0.0],
            [-1.0, 0.0, 0.0],
            [0.0; 3],
            [0.0, 0.0, 1.0],
            true,
            0,
            32,
        );
        assert_eq!(
            (pts.first(), pts.last()),
            (Some(&[1.0, 0.0, 0.0]), Some(&[-1.0, 0.0, 0.0]))
        );
        assert!(
            pts.iter()
                .all(|p| (Vec3::from(*p).len() - 1.0).abs() < 1e-12)
        );
        // Counter-clockwise about +Z goes through +Y.
        assert!(pts.iter().any(|p| p[1] > 0.99));
        assert_eq!(
            arc_points(
                [1.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [0.0; 3],
                [0.0; 3],
                true,
                0,
                32
            )
            .len(),
            2
        );
    }

    #[test]
    fn stacked_cylinders_reach_the_sum_of_their_lengths() {
        let tris = stacked_cylinders(Vec3::ZERO, Vec3::Z, &[(6.0, 10.0), (12.0, 5.0)], 24);
        assert_eq!(tris.len(), 2 * 24 * 4);
        let top = tris
            .iter()
            .flatten()
            .map(|(p, _)| p.z)
            .fold(f64::MIN, f64::max);
        assert!((top - 15.0).abs() < 1e-12);
        let widest = tris
            .iter()
            .flatten()
            .map(|(p, _)| Vec3::new(p.x, p.y, 0.0).len())
            .fold(0.0, f64::max);
        assert!((widest - 6.0).abs() < 1e-12);
    }

    #[test]
    fn every_face_of_a_cylinder_points_outward_on_any_axis() {
        for axis in [Vec3::Z, -Vec3::Z, Vec3::X, Vec3::ZERO] {
            let tris = stacked_cylinders(Vec3::new(1.0, 2.0, 3.0), axis, &[(6.0, 10.0)], 24);
            assert_eq!(tris.len(), 24 * 4);
            for [a, b, c] in tris {
                let geometric = (b.0 - a.0).cross(c.0 - a.0);
                for (_, n) in [a, b, c] {
                    assert!(
                        geometric.dot(n) > 0.0,
                        "axis {axis:?}: a triangle faces against its normal"
                    );
                }
            }
        }
    }

    #[test]
    fn a_spindle_ring_sits_round_the_axis_at_its_lift() {
        let (ring, [head, ..]) = spindle_ring(Vec3::ZERO, Vec3::Z, 2.0, 3.0, true, 24).unwrap();
        assert_eq!(ring.len(), 25);
        assert!(
            ring.iter().all(|p| (p.z - 3.0).abs() < 1e-12
                && (Vec3::new(p.x, p.y, 0.0).len() - 2.0).abs() < 1e-12)
        );
        assert_eq!(ring.last(), Some(&head));
        assert!(spindle_ring(Vec3::ZERO, Vec3::ZERO, 2.0, 3.0, true, 24).is_none());
    }
}
