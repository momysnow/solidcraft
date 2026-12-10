//! Does a triangle overlap the inside of a simple ring, with a slack band
//! on the ring's boundary (#2440)? A triangle that only touches the ring
//! (a shared vertex, an edge along the ring's edge) does not overlap it.
//! Used to find material above a floor inside the floor's inner ring.
//!
//! Provenance: our own code; the orientation predicate, the even-odd
//! point-in-polygon rule and the proper segment-crossing test of standard
//! computational geometry (O'Rourke, "Computational Geometry in C",
//! ch. 1 and 7). No vendor material consulted.

use super::Point2;

/// The axis-aligned bounds of `pts`, `(min, max)`. Infinite for an empty
/// slice, so nothing falls inside them.
#[must_use]
pub fn bounds(pts: &[Point2]) -> (Point2, Point2) {
    let mut lo = Point2::new(f64::INFINITY, f64::INFINITY);
    let mut hi = Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    for p in pts {
        lo = Point2::new(lo.x.min(p.x), lo.y.min(p.y));
        hi = Point2::new(hi.x.max(p.x), hi.y.max(p.y));
    }
    (lo, hi)
}

/// True when triangle `tri` overlaps the inside of the simple closed ring
/// `ring` by more than the slack `eps` (mm): a triangle corner is inside
/// the ring and more than `eps` from its boundary, a ring vertex is inside
/// the triangle by more than `eps`, the triangle's centroid is inside the
/// ring by more than `eps`, an edge of each crosses the other properly, or
/// the patch they share is more than `eps` wide: its area is more than half
/// of `eps` times its own perimeter (a strip of width `w` along a length
/// `L` has area `w L` and perimeter about `2 L`). The area proof finds an
/// overlap whose corners all sit on the other shape's boundary (shared
/// vertices), which the point tests miss. The slack scales with the shared
/// patch only, so the extent of the triangle outside the ring cannot hide
/// an overlap (#4546 review: a long facet over a small recess). A ring
/// of fewer than three points or a non-finite input overlaps nothing; the
/// caller decides what that means.
#[must_use]
pub fn triangle_overlaps_ring(tri: &[Point2; 3], ring: &[Point2], eps: f64) -> bool {
    let n = ring.len();
    if n < 3 || !eps.is_finite() || !tri.iter().chain(ring).all(|p| p.is_finite()) {
        return false;
    }
    let c = Point2::new((tri[0].x + tri[1].x + tri[2].x) / 3.0, (tri[0].y + tri[1].y + tri[2].y) / 3.0);
    if tri.iter().chain(std::iter::once(&c)).any(|&p| strictly_in_ring(p, ring, eps)) {
        return true;
    }
    if ring.iter().any(|&p| strictly_in_triangle(p, tri, eps)) {
        return true;
    }
    for i in 0..3 {
        let (a, b) = (tri[i], tri[(i + 1) % 3]);
        for j in 0..n {
            let (Some(&p), Some(&q)) = (ring.get(j), ring.get((j + 1) % n)) else { continue };
            if crosses(a, b, p, q, eps) {
                return true;
            }
        }
    }
    let (area, perimeter) = shared_patch(tri, ring);
    area > 0.5 * eps * perimeter
}

/// The area and the perimeter of the patch that triangle `tri` and the
/// simple ring `ring` share: the ring clipped by each edge of the triangle
/// in turn (Sutherland-Hodgman). The clip window is convex, so the clipped
/// polygon's area is exact also for a ring that is not convex. For such a
/// ring the clipped polygon can hold zero-width bridges along a clip edge;
/// they add to the perimeter only, which makes the slack larger, not
/// smaller. `(0, 0)` for a triangle with no area or no shared patch.
fn shared_patch(tri: &[Point2; 3], ring: &[Point2]) -> (f64, f64) {
    let turn = orient(tri[0], tri[1], tri[2]);
    if turn == 0.0 || !turn.is_finite() {
        return (0.0, 0.0);
    }
    let win = if turn > 0.0 { [tri[0], tri[1], tri[2]] } else { [tri[0], tri[2], tri[1]] };
    let mut poly: Vec<Point2> = ring.to_vec();
    for i in 0..3 {
        let (a, b) = (win[i], win[(i + 1) % 3]);
        let n = poly.len();
        let mut out = Vec::with_capacity(n + 2);
        for j in 0..n {
            let (Some(&s), Some(&e)) = (poly.get((j + n - 1) % n), poly.get(j)) else { continue };
            let (ds, de) = (orient(a, b, s), orient(a, b, e));
            if (ds >= 0.0) != (de >= 0.0) {
                let t = ds / (ds - de);
                out.push(Point2::new(s.x + t * (e.x - s.x), s.y + t * (e.y - s.y)));
            }
            if de >= 0.0 {
                out.push(e);
            }
        }
        poly = out;
        if poly.len() < 3 {
            return (0.0, 0.0);
        }
    }
    let n = poly.len();
    let edges = || (0..n).filter_map(|i| Some((poly.get(i)?, poly.get((i + 1) % n)?)));
    let twice: f64 = edges().map(|(p, q)| p.x * q.y - q.x * p.y).sum();
    let perimeter: f64 = edges().map(|(p, q)| (q.x - p.x).hypot(q.y - p.y)).sum();
    (0.5 * twice.abs(), perimeter)
}

/// Twice the signed area of `a b c`, positive counter-clockwise.
fn orient(a: Point2, b: Point2, c: Point2) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

/// Signed distance of `c` from the line `a b`; 0 for a zero-length span.
fn side(a: Point2, b: Point2, c: Point2) -> f64 {
    let len = (b.x - a.x).hypot(b.y - a.y);
    if len > 0.0 && len.is_finite() { orient(a, b, c) / len } else { 0.0 }
}

/// Distance from `p` to the segment `a b`.
fn seg_dist(p: Point2, a: Point2, b: Point2) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p.x - (a.x + t * dx)).hypot(p.y - (a.y + t * dy))
}

/// `p` is inside `ring` (even-odd) and more than `eps` from each edge.
fn strictly_in_ring(p: Point2, ring: &[Point2], eps: f64) -> bool {
    let n = ring.len();
    let mut is_in = false;
    for i in 0..n {
        let (Some(&a), Some(&b)) = (ring.get(i), ring.get((i + 1) % n)) else { continue };
        if seg_dist(p, a, b) <= eps {
            return false;
        }
        if (a.y > p.y) != (b.y > p.y) && p.x < (p.y - a.y) * (b.x - a.x) / (b.y - a.y) + a.x {
            is_in = !is_in;
        }
    }
    is_in
}

/// `p` is inside the triangle by more than `eps` from each of its edges.
/// A triangle with no area (a vertical facet seen from above) holds
/// nothing.
fn strictly_in_triangle(p: Point2, t: &[Point2; 3], eps: f64) -> bool {
    let s = orient(t[0], t[1], t[2]).signum();
    if s == 0.0 {
        return false;
    }
    (0..3).all(|i| s * side(t[i], t[(i + 1) % 3], p) > eps)
}

/// The segments `a b` and `p q` cross at one point inside both, each end
/// more than `eps` off the other segment's line.
fn crosses(a: Point2, b: Point2, p: Point2, q: Point2, eps: f64) -> bool {
    let (d1, d2) = (side(a, b, p), side(a, b, q));
    let (d3, d4) = (side(p, q, a), side(p, q, b));
    ((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps)) && ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: f64, y: f64) -> Point2 {
        Point2::new(x, y)
    }

    /// A diamond, half diagonal 3, centre (12, 0); its corner (15, 0)
    /// touches the line x = 15.
    fn diamond() -> Vec<Point2> {
        vec![p(15.0, 0.0), p(12.0, 3.0), p(9.0, 0.0), p(12.0, -3.0)]
    }

    #[test]
    fn a_triangle_inside_the_ring_overlaps_it() {
        assert!(triangle_overlaps_ring(&[p(11.0, -0.5), p(13.0, -0.5), p(12.0, 0.5)], &diamond(), 1e-5));
    }

    #[test]
    fn a_triangle_round_the_whole_ring_overlaps_it() {
        assert!(triangle_overlaps_ring(&[p(0.0, -10.0), p(30.0, -10.0), p(12.0, 20.0)], &diamond(), 1e-5));
    }

    #[test]
    fn a_strip_across_the_ring_overlaps_it() {
        // No corner of either is inside the other; the edges cross.
        assert!(triangle_overlaps_ring(&[p(0.0, -0.5), p(30.0, -0.5), p(0.0, 0.5)], &diamond(), 1e-5));
    }

    #[test]
    fn a_wall_that_only_touches_the_ring_does_not_overlap_it() {
        // A land beside the line x = 15, which meets the diamond at its
        // corner only, and a vertical wall seen from above.
        assert!(!triangle_overlaps_ring(&[p(15.0, -20.0), p(25.0, 20.0), p(15.0, 20.0)], &diamond(), 1e-5));
        assert!(!triangle_overlaps_ring(&[p(15.0, 0.0), p(15.0, 20.0), p(15.0, 20.0)], &diamond(), 1e-5));
        assert!(!triangle_overlaps_ring(&[p(15.0, -20.0), p(15.0, 20.0), p(25.0, 0.0)], &diamond(), 1e-5));
    }

    #[test]
    fn a_triangle_off_the_ring_or_bad_input_overlaps_nothing() {
        assert!(!triangle_overlaps_ring(&[p(20.0, 5.0), p(25.0, 5.0), p(22.0, 9.0)], &diamond(), 1e-5));
        assert!(!triangle_overlaps_ring(&[p(f64::NAN, 0.0), p(13.0, 0.0), p(12.0, 1.0)], &diamond(), 1e-5));
        assert!(!triangle_overlaps_ring(&[p(11.0, 0.0), p(13.0, 0.0), p(12.0, 1.0)], &diamond()[..2], 1e-5));
    }

    #[test]
    fn an_overlap_whose_corners_sit_on_shared_vertices_overlaps_the_ring() {
        // The #4546 pre-review case: the triangle and the 2 x 2 square
        // share two vertices and the triangle's third corner is outside.
        // No corner is strictly inside the other and no edges cross
        // properly, but they share 2 mm².
        let square = [p(0.0, 0.0), p(2.0, 0.0), p(2.0, 2.0), p(0.0, 2.0)];
        assert!(triangle_overlaps_ring(&[p(0.0, 0.0), p(2.0, 2.0), p(10.0, 0.0)], &square, 1e-5));
        // The other half of the prism top that the review split along
        // (0, 0)-(2, 2), and the two halves in the other winding.
        assert!(triangle_overlaps_ring(&[p(0.0, 0.0), p(2.0, 2.0), p(-8.0, 2.0)], &square, 1e-5));
        assert!(triangle_overlaps_ring(&[p(0.0, 0.0), p(10.0, 0.0), p(2.0, 2.0)], &square, 1e-5));
        assert!(triangle_overlaps_ring(&[p(-8.0, 2.0), p(2.0, 2.0), p(0.0, 0.0)], &square, 1e-5));
        // A triangle below the square, along its bottom edge, shares no
        // area.
        assert!(!triangle_overlaps_ring(&[p(0.0, 0.0), p(2.0, -10.0), p(10.0, 0.0)], &square, 1e-5));
    }

    #[test]
    fn the_shared_area_is_exact_for_a_ring_that_is_not_convex() {
        // An L-shaped ring, area 12. A triangle round it shares all of it.
        // The half-plane x + y >= 5 cuts the tip off each arm: two pieces
        // of 0.5 mm² each, with the notch between them outside.
        let ell = [p(0.0, 0.0), p(4.0, 0.0), p(4.0, 2.0), p(2.0, 2.0), p(2.0, 4.0), p(0.0, 4.0)];
        let (a, _) = shared_patch(&[p(0.0, 0.0), p(6.0, 0.0), p(0.0, 6.0)], &ell);
        assert!((a - 12.0).abs() < 1e-9, "{a}");
        let (a, _) = shared_patch(&[p(-1.0, 6.0), p(6.0, -1.0), p(6.0, 6.0)], &ell);
        assert!((a - 1.0).abs() < 1e-9, "{a}");
        assert!(shared_patch(&[p(5.0, 5.0), p(6.0, 5.0), p(5.0, 6.0)], &ell).0.abs() < 1e-12);
        assert!(shared_patch(&[p(1.0, 1.0), p(2.0, 2.0), p(3.0, 3.0)], &ell).0.abs() < 1e-12, "no area");
    }

    #[test]
    fn a_long_facet_over_a_small_ring_overlaps_it_at_each_length() {
        // The #4546 second pre-review case: a 0.1 x 0.1 recess and a facet
        // that shares two of its vertices and half of its area (0.005 mm²).
        // The far corner must not change the answer.
        let small = [p(0.0, 0.0), p(0.1, 0.0), p(0.1, 0.1), p(0.0, 0.1)];
        for far in [10.0, 300.0, 1.0e4] {
            assert!(triangle_overlaps_ring(&[p(0.0, 0.0), p(0.1, 0.1), p(far, 0.0)], &small, 1e-5), "x {far}");
            assert!(triangle_overlaps_ring(&[p(0.0, 0.0), p(0.1, 0.1), p(0.1 - far, 0.1)], &small, 1e-5), "x {far}");
        }
    }

    #[test]
    fn a_sliver_narrower_than_the_slack_does_not_overlap() {
        // A long triangle whose top edge is 5 µm above the bottom edge of
        // the 2 x 2 square. The shared strip is narrower than the 10 µm
        // slack, so it is a touch, not an overlap. At 20 µm it overlaps.
        let square = [p(0.0, 0.0), p(2.0, 0.0), p(2.0, 2.0), p(0.0, 2.0)];
        assert!(!triangle_overlaps_ring(&[p(-10.0, 5e-6), p(1.0, -10.0), p(12.0, 5e-6)], &square, 1e-5));
        assert!(triangle_overlaps_ring(&[p(-10.0, 2e-5), p(1.0, -10.0), p(12.0, 2e-5)], &square, 1e-5));
    }

    #[test]
    fn bounds_cover_the_points() {
        let (lo, hi) = bounds(&diamond());
        assert_eq!((lo, hi), (p(9.0, -3.0), p(15.0, 3.0)));
    }
}
