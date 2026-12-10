//! Pins of the curve pass's link audit and its pose law (#4684).

use super::seg_tri;
use crate::cl::{MoveKind, Toolpath};
use crate::geometry::{cube, Point3, Triangle};
use crate::machining2d::GenError;
use crate::multiaxis::curve::{contour_curve, CurveParams};
use crate::multiaxis::tilt::AxisControl;

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn params(clearance_z: f64, retract_z: Option<f64>) -> CurveParams {
    CurveParams { tool_diameter: 6.0, clearance_z, retract_z, feed: 500.0, plunge_feed: 100.0, climb: true }
}

fn control() -> AxisControl {
    AxisControl { lead_deg: 0.0, lag_deg: 0.0, max_tilt_deg: Some(90.0) }
}

/// No move with a fixed XY inside `[x0, x1] x [y0, y1]` crosses `z`.
fn no_vertical_crossing(path: &Toolpath, x: (f64, f64), y: (f64, f64), z: f64) {
    for m in &path.moves {
        let fixed = (m.from.x - m.to.x).abs() < 1e-9 && (m.from.y - m.to.y).abs() < 1e-9;
        let inside = m.from.x > x.0 && m.from.x < x.1 && m.from.y > y.0 && m.from.y < y.1;
        let spans = m.from.z.min(m.to.z) < z && m.from.z.max(m.to.z) > z;
        assert!(!(fixed && inside && spans), "a link crosses the plate: {m:?}");
    }
}

fn refused(r: Result<Toolpath, GenError>, needle: &str) {
    match r {
        Ok(path) => panic!("the pass posted {} moves instead of a refusal", path.moves.len()),
        Err(e) => {
            assert!(
                matches!(e, GenError::Invalid(_) | GenError::At { .. } | GenError::Ghosted { .. }),
                "{e}"
            );
            assert!(e.to_string().contains(needle), "{e}");
        }
    }
}

#[test]
fn a_down_facing_chain_never_plunges_through_the_plate() {
    // The audit's F2 case: a chain on the underside of a 4 mm plate.
    // The ball rests below the face, the pose points the spindle down,
    // and the vertical approach from the clearance plane would pass
    // through the plate. The pass must refuse, never post it.
    let plate = cube(p3(0.0, 0.0, 20.0), p3(40.0, 40.0, 24.0)).facets.to_vec();
    let chain = vec![vec![p3(16.0, 20.0, 20.0), p3(24.0, 20.0, 20.0)]];
    let got = contour_curve(&chain, &plate, &params(40.0, None), &control(), None);
    if let Ok(path) = &got {
        no_vertical_crossing(path, (0.0, 40.0), (0.0, 40.0), 22.0);
    }
    refused(got, "below the horizontal");
}

#[test]
fn a_plunge_under_an_overhang_is_refused() {
    // A wall chain under an overhanging plate: the pose is horizontal
    // (the pose law lets it pass), but the vertical plunge onto the
    // first station runs through the plate above it.
    let mut model = cube(p3(0.0, 0.0, 0.0), p3(40.0, 40.0, 10.0)).facets.to_vec();
    model.extend(cube(p3(0.0, -10.0, 20.0), p3(40.0, 40.0, 24.0)).facets.iter().copied());
    let chain = vec![vec![p3(10.0, 0.0, 5.0), p3(30.0, 0.0, 5.0)]];
    let got = contour_curve(&chain, &model, &params(40.0, None), &control(), None);
    refused(got, "plunge link");
}

#[test]
fn a_hop_plane_inside_the_part_is_refused() {
    // Two top chains and a retract plane below the top face: the hop
    // between the chains would rapid through the block.
    let block = cube(Point3::ZERO, p3(40.0, 40.0, 15.0)).facets.to_vec();
    let chains = vec![
        vec![p3(5.0, 10.0, 15.0), p3(35.0, 10.0, 15.0)],
        vec![p3(5.0, 30.0, 15.0), p3(35.0, 30.0, 15.0)],
    ];
    let got = contour_curve(&chains, &block, &params(30.0, Some(5.0)), &control(), None);
    refused(got, "passes through the part");
}

#[test]
fn top_chains_with_a_clear_hop_still_post() {
    let block = cube(Point3::ZERO, p3(40.0, 40.0, 15.0)).facets.to_vec();
    let chains = vec![
        vec![p3(5.0, 10.0, 15.0), p3(35.0, 10.0, 15.0)],
        vec![p3(5.0, 30.0, 15.0), p3(35.0, 30.0, 15.0)],
    ];
    let path = contour_curve(&chains, &block, &params(30.0, Some(20.0)), &control(), None)
        .expect("a clear hop plane posts");
    assert!(path.moves.iter().any(|m| m.kind == MoveKind::Feed));
}

#[test]
fn segment_triangle_distance_reads_crossings_edges_and_ends() {
    let f = Triangle::new(p3(0.0, 0.0, 0.0), p3(10.0, 0.0, 0.0), p3(0.0, 10.0, 0.0));
    // Straight through the face.
    assert_eq!(seg_tri(p3(2.0, 2.0, 5.0), p3(2.0, 2.0, -5.0), &f), 0.0);
    // Above the face, ending 3 over it.
    assert!((seg_tri(p3(2.0, 2.0, 9.0), p3(2.0, 2.0, 3.0), &f) - 3.0).abs() < 1e-12);
    // A point beside the hypotenuse x + y = 10, in the face's plane.
    let d = seg_tri(p3(8.0, 8.0, 0.0), p3(8.0, 8.0, 0.0), &f);
    assert!((d - 6.0 / std::f64::consts::SQRT_2).abs() < 1e-9, "{d}");
    // Skew past an edge: the segment x = -2, z = -4..4 at y = 5.
    assert!((seg_tri(p3(-2.0, 5.0, -4.0), p3(-2.0, 5.0, 4.0), &f) - 2.0).abs() < 1e-12);
}
