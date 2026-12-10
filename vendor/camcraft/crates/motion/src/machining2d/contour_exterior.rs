//! Provenance: conservative XY convex-hull bound and segment-distance geometry, using Andrew's published hull algorithm.

use camcraft_geometry::dxf_profile::ExtrudeAxis;
use camcraft_geometry::profile_derive::derive_extruded_from_facets;

use crate::geo2d::{Loop, Point2, Region};
use crate::geometry::Triangle;
use std::ops::Range;

use super::Ladder;

const BOUND_LIMIT: f64 = 1e9;

/// [`super::ladder`] of rings the user PICKED (#3443): a ring clear of the
/// model's XY hull keeps every level without a section. Whole-model
/// rings never take this: their unread planes must still refuse.
#[allow(clippy::too_many_arguments)]
pub(in crate::machining2d) fn ladder_picked(
    rings: &[Vec<Point2>],
    facets: &[Triangle],
    bodies: &[Range<usize>],
    zs: &[f64],
    top: f64,
    r: f64,
    leave: f64,
    notes: &mut Vec<String>,
) -> Ladder {
    let hull = bound(facets);
    super::ladder_in(rings, facets, bodies, zs, top, r, leave, notes, hull)
}

/// The XY hull contains every triangle at every height. An unavailable
/// bound leaves the existing per-plane checks in charge.
pub(super) fn bound(facets: &[Triangle]) -> Option<Region> {
    // Keep this optional broad-phase proof within a bounded numeric range.
    // Larger models retain the ordinary section validation and ladder.
    if facets.iter().flat_map(|t| [t.a, t.b, t.c]).any(|p| {
        !p.is_finite()
            || p.x.abs() >= BOUND_LIMIT
            || p.y.abs() >= BOUND_LIMIT
            || p.z.abs() >= BOUND_LIMIT
    }) {
        return None;
    }
    let (profile, _) = derive_extruded_from_facets(facets, ExtrudeAxis::Z).ok()?;
    let points = profile
        .points
        .iter()
        .map(|p| Point2::new(p.u, p.v))
        .collect();
    let region = Region::new(vec![Loop::new(points).ok()?]).ok()?;
    if region.is_empty() {
        return None;
    }
    Some(region)
}

fn cross(o: Point2, a: Point2, b: Point2) -> f64 {
    (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x)
}

fn segment_clear(p: Point2, q: Point2, a: Point2, b: Point2, need2: f64) -> bool {
    let opposite = |u: f64, v: f64| (u > 0.0 && v < 0.0) || (u < 0.0 && v > 0.0);
    if opposite(cross(a, b, p), cross(a, b, q)) && opposite(cross(p, q, a), cross(p, q, b)) {
        return false;
    }
    // Disjoint segments attain their minimum distance at an endpoint.
    super::dist2_seg(p, a, b)
        .min(super::dist2_seg(q, a, b))
        .min(super::dist2_seg(a, p, q))
        .min(super::dist2_seg(b, p, q))
        >= need2
}

/// Prove the entire closed cutter-center polyline clear, including the
/// space between samples. A concave wall or a shoulder inside the hull
/// fails this sufficient proof and keeps the normal depth ladder.
pub(super) fn clear(hull: &Region, ring: &[Point2], need: f64) -> bool {
    // An empty normalized hull proves nothing: fail closed so section checks run (#3517).
    if hull.is_empty() || !need.is_finite() {
        return false;
    }
    // Cover the hull API's 1e-6 mm point merge and polygon quantization.
    // This proof is slightly stricter than the ordinary ladder's slack.
    let need2 = (need.max(0.0) + 1e-5).powi(2);
    ring.len() >= 3
        && ring.iter().all(|p| {
            p.x.is_finite() && p.y.is_finite() && p.x.abs() < BOUND_LIMIT && p.y.abs() < BOUND_LIMIT
        })
        && super::clear_of(hull, ring, need2)
        && (0..ring.len()).all(|i| {
            let (p, q) = (ring[i], ring[(i + 1) % ring.len()]);
            hull.loops().iter().all(|l| {
                let pts = l.points();
                (0..pts.len()).all(|j| segment_clear(p, q, pts[j], pts[(j + 1) % pts.len()], need2))
            })
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Point3;

    fn rect_ring(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Point2> {
        vec![
            Point2::new(x0, y0),
            Point2::new(x1, y0),
            Point2::new(x1, y1),
            Point2::new(x0, y1),
        ]
    }

    fn unit_hull() -> Region {
        Region::new(vec![Loop::new(rect_ring(0.0, 0.0, 10.0, 10.0)).expect("loop")])
            .expect("hull")
    }

    #[test]
    fn clear_rejects_ring_inside_hull() {
        let hull = unit_hull();
        let inner = rect_ring(3.0, 3.0, 7.0, 7.0);
        assert!(!clear(&hull, &inner, 1.0));
    }

    #[test]
    fn clear_rejects_ring_crossing_hull() {
        let hull = unit_hull();
        // All vertices sit outside [0, 10]^2, but the base edge slices through y = 5.
        let crossing = vec![
            Point2::new(-5.0, 5.0),
            Point2::new(15.0, 5.0),
            Point2::new(5.0, 25.0),
        ];
        assert!(!clear(&hull, &crossing, 1.0));

        let partial = rect_ring(-5.0, 2.0, 5.0, 8.0);
        assert!(!clear(&hull, &partial, 1.0));
    }

    #[test]
    fn clear_rejects_ring_at_need_minus_epsilon() {
        let hull = unit_hull();
        let need = 3.0;
        let eps = 1e-3;
        let offset = need - eps;
        let too_close_enclosing = rect_ring(-offset, -offset, 10.0 + offset, 10.0 + offset);
        assert!(!clear(&hull, &too_close_enclosing, need));

        let too_close_side = rect_ring(10.0 + offset, 0.0, 20.0, 10.0);
        assert!(!clear(&hull, &too_close_side, need));
    }

    #[test]
    fn clear_accepts_ring_enclosing_hull_with_clearance() {
        let hull = unit_hull();
        let need = 3.0;
        let enclosing = rect_ring(-4.0, -4.0, 14.0, 14.0);
        assert!(clear(&hull, &enclosing, need));
    }

    #[test]
    fn clear_rejects_empty_hull_and_non_finite_need() {
        let empty = Region::empty();
        let ring = rect_ring(-20.0, -20.0, 30.0, 30.0);
        assert!(!clear(&empty, &ring, 3.0));

        let hull = unit_hull();
        assert!(!clear(&hull, &ring, f64::NAN));
        assert!(!clear(&hull, &ring, f64::INFINITY));
    }

    #[test]
    fn bound_returns_none_when_thin_hull_normalizes_to_empty() {
        // Long razor-thin triangle: area = 0.5 * 100 * 4e-7 = 2e-5 >= 1e-6 so
        // derive_extruded_from_facets succeeds, while 4e-7 * 1e6 = 0.4 rounds
        // to 0 on Region::new's integer grid and normalizes to an empty region.
        let thin = vec![Triangle::new(
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(100.0, 0.0, 0.0),
            Point3::new(50.0, 4e-7, 10.0),
        )];
        let (profile, _) = derive_extruded_from_facets(&thin, ExtrudeAxis::Z)
            .expect("razor-thin triangle passes profile hull derivation");
        let pts: Vec<Point2> = profile.points.iter().map(|p| Point2::new(p.u, p.v)).collect();
        let normalized = Region::new(vec![Loop::new(pts).expect("loop")]).expect("region");
        assert!(normalized.is_empty(), "quantization collapses thin hull to empty");

        assert!(bound(&thin).is_none(), "empty normalized hull must return None");
    }

    #[test]
    fn ladder_picked_does_not_skip_sections_on_empty_normalized_hull() {
        let thin = vec![Triangle::new(
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(100.0, 0.0, 0.0),
            Point3::new(50.0, 4e-7, 10.0),
        )];
        let ring = rect_ring(-20.0, -20.0, 120.0, 20.0);
        let zs = [8.0, 5.0, 2.0];
        let mut notes = Vec::new();
        let lad = ladder_picked(&[ring], &thin, &[], &zs, 10.0, 3.0, 0.0, &mut notes);
        assert!(
            lad.unread.first().and_then(|u| u.as_ref()).is_some(),
            "section check must run and catch the open thin triangle: {lad:?}, {notes:?}"
        );
        assert!(
            notes.iter().all(|n| !n.contains("solid below") && !n.contains("meets the part")),
            "unread section must not report solid material: {notes:?}"
        );
    }
}
