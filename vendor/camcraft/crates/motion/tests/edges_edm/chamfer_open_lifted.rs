//! Open chamfer runs with Top of Part Z above the picked edge (#5621):
//! the wall is read just under the edge's own Z. A run with no wall there
//! still refuses, and so does a lifted tool that meets the model above
//! the edge.
//!
//! Gate map (#5621): covers camcraft_motion::machining2d (chamfer_open,
//! chamfer_wall, chamfer_body).
//!
//! Provenance: our own fixtures (the made-up block 60 x 40 x 20 of the
//! issue's report, and a stepped block); no vendor material consulted.

use camcraft_motion::cl::MoveKind;
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::geometry::{cube, Point3, Triangle};
use camcraft_motion::machining2d::{
    chamfer_open_runs_on_edges, chamfer_open_runs_with_body, ChamferBody, ChamferParams, GenError,
};

/// The flat-tip correction of the report: the heights stand this far up.
const LIFT: f64 = 1.025;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    Region::new(vec![Loop::new(vec![
        Point2::new(x0, y0),
        Point2::new(x1, y0),
        Point2::new(x1, y1),
        Point2::new(x0, y1),
    ])
    .unwrap()])
    .unwrap()
}

/// The block 60 x 40 x 20.
fn block(z: f64) -> Result<Option<Region>, GenError> {
    Ok((0.0..=20.0).contains(&z).then(|| rect(0.0, 0.0, 60.0, 40.0)))
}

fn block_mesh() -> Vec<Triangle> {
    cube(Point3::new(0.0, 0.0, 0.0), Point3::new(60.0, 40.0, 20.0)).facets.to_vec()
}

/// Three sides of the block's top edge, the material on the left.
fn three_sides() -> Vec<Vec<Point2>> {
    vec![vec![
        Point2::new(0.0, 0.0),
        Point2::new(60.0, 0.0),
        Point2::new(60.0, 40.0),
        Point2::new(0.0, 40.0),
    ]]
}

/// 0.5 x 45 with the tool's axis 2.5 outside the wall, as in the report.
fn report(top_z: f64) -> ChamferParams {
    ChamferParams {
        width: 0.5,
        angle_deg: 45.0,
        minimum_cone_radius: 2.5,
        clearance_z: 40.0,
        retract_z: Some(25.0),
        top_z,
        feed: 600.0,
        plunge_feed: 300.0,
        climb: true,
        inside: false,
    }
}

fn err<T>(r: Result<T, GenError>) -> String {
    match r {
        Ok(_) => panic!("the door was meant to refuse"),
        Err(e) => e.to_string(),
    }
}

fn feeds(path: &camcraft_motion::cl::Toolpath) -> Vec<Point3> {
    path.moves.iter().filter(|m| m.kind == MoveKind::Feed).map(|m| m.to).collect()
}

#[test]
fn a_lifted_top_z_reads_the_wall_under_the_picked_edge() {
    let facets = block_mesh();
    let on_top = chamfer_open_runs_on_edges(&three_sides(), &[Some(20.0)], &report(20.0), &block, &facets, 5.0)
        .expect("Top Z on the edge generates");
    let lifted = chamfer_open_runs_on_edges(&three_sides(), &[Some(20.0)], &report(20.0 + LIFT), &block, &facets, 5.0)
        .expect("Top Z 1.025 over the edge generates");
    // The same ride, 1.025 higher: the wall side and the offset are those
    // of the run on the edge.
    let (low, high) = (feeds(&on_top), feeds(&lifted));
    assert!(!low.is_empty());
    assert_eq!(low.len(), high.len());
    for (a, b) in low.iter().zip(&high) {
        assert!((a.x - b.x).abs() < 1e-9 && (a.y - b.y).abs() < 1e-9, "{a:?} {b:?}");
        assert!((b.z - a.z - LIFT).abs() < 1e-9, "{a:?} {b:?}");
    }
    // The band's axis stands 2.5 outside the south wall.
    assert!(high.iter().any(|q| (q.y + 2.5).abs() < 1e-9), "{high:?}");
}

#[test]
fn top_z_on_the_edge_keeps_the_path_of_the_body_door() {
    let facets = block_mesh();
    let body = ChamferBody::over(&facets, 20.0, 5.0);
    let before = chamfer_open_runs_with_body(&three_sides(), &report(20.0), &block, &body).expect("body door");
    let after = chamfer_open_runs_on_edges(&three_sides(), &[Some(20.0)], &report(20.0), &block, &facets, 5.0)
        .expect("edge door");
    assert_eq!(before.moves, after.moves);
    // An edge with no single level reads as the body door does.
    let unknown = chamfer_open_runs_on_edges(&three_sides(), &[None], &report(20.0), &block, &facets, 5.0)
        .expect("edge door, no level");
    assert_eq!(before.moves, unknown.moves);
}

#[test]
fn a_lifted_run_without_a_wall_under_its_edge_still_refuses() {
    let facets = block_mesh();
    let p = report(20.0 + LIFT);
    // The edge Z is not known: the wall is looked for under Top Z only.
    let why = err(chamfer_open_runs_on_edges(&three_sides(), &[None], &p, &block, &facets, 5.0));
    assert!(why.contains("no model wall"), "{why}");
    let why = err(chamfer_open_runs_on_edges(&three_sides(), &[], &p, &block, &facets, 5.0));
    assert!(why.contains("no model wall"), "{why}");
    // A run 10 mm off the part has no wall under its own Z either.
    let off = vec![vec![Point2::new(0.0, -10.0), Point2::new(60.0, -10.0)]];
    let why = err(chamfer_open_runs_on_edges(&off, &[Some(20.0)], &p, &block, &facets, 5.0));
    assert!(why.contains("no model wall"), "{why}");
    assert!(why.contains("change Top of Part Z"), "{why}");
    // An edge Z above the part, or not finite, finds nothing.
    for z in [20.6, f64::NAN, f64::NEG_INFINITY] {
        let why = err(chamfer_open_runs_on_edges(&three_sides(), &[Some(z)], &p, &block, &facets, 5.0));
        assert!(why.contains("no model wall"), "edge Z {z}: {why}");
    }
}

/// Material over X0..40, Y0..30 up to Z10, and over X20..40 up to Z20.
fn step(z: f64) -> Result<Option<Region>, GenError> {
    Ok(if z <= 10.0 {
        Some(rect(0.0, 0.0, 40.0, 30.0))
    } else if z <= 20.0 {
        Some(rect(20.0, 0.0, 40.0, 30.0))
    } else {
        None
    })
}

fn step_mesh() -> Vec<Triangle> {
    let mut facets = cube(Point3::new(0.0, 0.0, 0.0), Point3::new(40.0, 30.0, 10.0)).facets.to_vec();
    facets.extend(cube(Point3::new(20.0, 0.0, 10.0), Point3::new(40.0, 30.0, 20.0)).facets.iter().copied());
    facets
}

fn shelf(top_z: f64) -> ChamferParams {
    ChamferParams {
        width: 1.0,
        angle_deg: 45.0,
        minimum_cone_radius: 0.0,
        clearance_z: 30.0,
        retract_z: None,
        top_z,
        feed: 500.0,
        plunge_feed: 100.0,
        climb: true,
        inside: false,
    }
}

fn shelf_edge(to_x: f64) -> Vec<Vec<Point2>> {
    vec![vec![Point2::new(0.0, 0.0), Point2::new(to_x, 0.0)]]
}

#[test]
fn a_lifted_tool_that_meets_the_model_above_the_edge_refuses() {
    // Top Z 2 mm over the shelf edge at Z10: the tip rides at Z11, in the
    // band of the riser (Z10..20) that the run ends at. The body is read
    // from the edge up, not from Top Z up.
    let facets = step_mesh();
    let why = err(chamfer_open_runs_on_edges(&shelf_edge(20.0), &[Some(10.0)], &shelf(12.0), &step, &facets, 3.0));
    assert!(why.contains("the chamfer tool on the selected open edge cuts the model"), "{why}");
    assert!(why.contains("ends at a wall"), "{why}");
    // 10 mm before the riser the lifted run is in air, and generates.
    let clear = chamfer_open_runs_on_edges(&shelf_edge(10.0), &[Some(10.0)], &shelf(12.0), &step, &facets, 3.0)
        .expect("the lifted run clear of the riser generates");
    let cut = feeds(&clear);
    assert!(cut.iter().any(|q| (q.z - 11.0).abs() < 1e-9), "the tip rides at Z11: {cut:?}");
    assert!(cut.iter().all(|q| q.z > 11.0 - 1e-9), "no feed below the lifted tip: {cut:?}");
}
