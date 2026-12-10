//! Pinning tests of common-line cutting (#1447): detection, refusals by name, the hold law.
//! Gate map: covers camcraft_geometry::nesting::common_line.

use super::*;
use crate::geo2d::{Loop, Point2};

const KERF: f64 = 1.5;

fn poly(points: &[(f64, f64)]) -> Loop {
    Loop::new(points.iter().map(|&(x, y)| Point2::new(x, y)).collect()).expect("fixture loop")
}

/// Counter-clockwise: edge 0 bottom, 1 right, 2 top, 3 left.
fn rect(id: u64, x: f64, y: f64, w: f64, h: f64) -> PlacedOutline {
    PlacedOutline { id, outline: poly(&[(x, y), (x + w, y), (x + w, y + h), (x, y + h)]) }
}

fn pair(gap: f64) -> Vec<PlacedOutline> {
    vec![rect(1, 0.0, 0.0, 10.0, 10.0), rect(2, 10.0 + gap, 0.0, 10.0, 10.0)]
}

fn pass(part: usize, units: &[usize]) -> CutPass {
    CutPass { part, units: units.to_vec() }
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

#[test]
fn two_rectangles_one_kerf_apart_share_one_line_centred_on_the_gap() {
    let layout = find_common_lines(&pair(KERF), KERF).expect("one kerf apart");
    assert_eq!(layout.lines.len(), 1);
    let line = layout.lines[0];
    assert_eq!((line.a, line.b), (UnitRef { part: 0, unit: 1 }, UnitRef { part: 1, unit: 3 }));
    // Part 1 ends at x = 10 and part 2 starts at x = 10 + kerf: the centre
    // line is half a kerf from each, so the kerf leaves the two parts at size.
    let centre = 10.0 + KERF / 2.0;
    assert!(close(line.start.x, centre) && close(line.end.x, centre));
    assert!(close(line.start.x - 10.0, KERF / 2.0) && close(10.0 + KERF - line.start.x, KERF / 2.0));
    assert!(close(line.start.y, 0.0) && close(line.end.y, 10.0) && close(line.gap, KERF));
    assert_eq!(layout.parts[0].units.len(), 4);
    assert_eq!(layout.parts[0].units[1].line, Some(0));
    assert_eq!(layout.parts[1].units[3].line, Some(0));
}

#[test]
fn the_plan_cuts_the_shared_edge_one_time_with_one_pierce_fewer() {
    let layout = find_common_lines(&pair(KERF), KERF).expect("one kerf apart");
    let (passes, report) = plan_common_cut(&layout).expect("legal plan");
    assert_eq!(passes, vec![pass(0, &[0, 1, 2, 3]), pass(1, &[0, 1, 2])]);
    // Eight edges, one of them shared: seven units. Two parts, one pierce.
    assert_eq!((report.steps, report.pierces, report.kerf_starts), (7, 1, 1));
    let apart = find_common_lines(&pair(2.0 * KERF), KERF).expect("separate cuts");
    assert!(apart.lines.is_empty());
    let (_, separate) = plan_common_cut(&apart).expect("legal plan");
    assert_eq!((separate.steps, separate.pierces, separate.kerf_starts), (8, 2, 0));
}

#[test]
fn no_part_is_free_before_its_last_pass() {
    let grid = vec![
        rect(1, 0.0, 0.0, 10.0, 10.0),
        rect(2, 10.0 + KERF, 0.0, 10.0, 10.0),
        rect(3, 0.0, 10.0 + KERF, 10.0, 10.0),
        rect(4, 10.0 + KERF, 10.0 + KERF, 10.0, 10.0),
        rect(5, 2.0 * (10.0 + KERF), 0.0, 10.0, 10.0),
    ];
    let layout = find_common_lines(&grid, KERF).expect("grid");
    assert_eq!(layout.lines.len(), 5);
    let (passes, report) = plan_common_cut(&layout).expect("legal plan");
    assert_eq!(report.release_step, report.last_step);
    assert_eq!((report.steps, report.pierces), (20 - 5, 1));
    assert_eq!(validate_common_cut(&layout, &passes), Ok(report));
}

#[test]
fn a_shared_edge_that_is_cut_last_is_refused_because_the_pair_is_free() {
    let layout = find_common_lines(&pair(KERF), KERF).expect("one kerf apart");
    // The two open passes close the outline of the pair. The pair is then
    // free of the sheet, and the shared edge is still to cut.
    let last = [pass(0, &[2, 3, 0]), pass(1, &[0, 1, 2]), pass(0, &[1])];
    assert_eq!(
        validate_common_cut(&layout, &last),
        Err(CommonLineError::FreedEarly { part: 1, step: 5 })
    );
    // The shared edge first: one pierce, and each part is free at its last unit.
    let first = [pass(0, &[1]), pass(1, &[0, 1, 2]), pass(0, &[2, 3, 0])];
    let report = validate_common_cut(&layout, &first).expect("legal order");
    assert_eq!((report.pierces, report.kerf_starts), (1, 2));
    assert_eq!(report.release_step, vec![6, 3]);
    assert_eq!(report.release_step, report.last_step);
}

#[test]
fn a_gap_that_is_not_one_kerf_is_refused_by_name() {
    for gap in [0.5 * KERF, 1.5 * KERF, KERF + 0.01] {
        let err = find_common_lines(&pair(gap), KERF).expect_err("not one kerf");
        match &err {
            CommonLineError::GapNotOneKerf { part_a: 1, edge_a: 1, part_b: 2, edge_b: 3, gap: g, kerf } => {
                assert!(close(*g, gap) && close(*kerf, KERF));
            }
            other => panic!("wrong refusal: {other}"),
        }
        assert!(err.to_string().contains("not one kerf"), "{err}");
    }
    // Inside the tolerance the pair is a common line.
    let near = find_common_lines(&pair(KERF + 0.5 * GAP_TOLERANCE), KERF).expect("in tolerance");
    assert_eq!(near.lines.len(), 1);
}

#[test]
fn close_edges_that_are_not_parallel_are_refused_by_name() {
    // Part 2 turns one degree about its lower left corner.
    let (sin, cos) = 1.0_f64.to_radians().sin_cos();
    let turn = |x: f64, y: f64| (10.0 + KERF + x * cos - y * sin, x * sin + y * cos);
    let tilted = PlacedOutline {
        id: 2,
        outline: poly(&[turn(0.0, 0.0), turn(10.0, 0.0), turn(10.0, 10.0), turn(0.0, 10.0)]),
    };
    let err = find_common_lines(&[rect(1, 0.0, 0.0, 10.0, 10.0), tilted], KERF)
        .expect_err("not parallel");
    match &err {
        CommonLineError::EdgesNotParallel { part_a: 1, edge_a: 1, part_b: 2, edge_b: 3, angle_deg } => {
            assert!((angle_deg - 1.0).abs() < 1e-6, "{angle_deg}");
        }
        other => panic!("wrong refusal: {other}"),
    }
    assert!(err.to_string().contains("not parallel"), "{err}");
}

#[test]
fn a_shorter_neighbour_splits_the_long_edge_and_winding_does_not_matter() {
    // Part 2 is clockwise, 4 mm high, at the middle of the right edge of part 1.
    let x = 10.0 + KERF;
    let short =
        PlacedOutline { id: 2, outline: poly(&[(x, 3.0), (x, 7.0), (x + 10.0, 7.0), (x + 10.0, 3.0)]) };
    let layout = find_common_lines(&[rect(1, 0.0, 0.0, 10.0, 10.0), short], KERF).expect("layout");
    assert_eq!(layout.lines.len(), 1);
    let line = layout.lines[0];
    assert_eq!((line.a, line.b), (UnitRef { part: 0, unit: 2 }, UnitRef { part: 1, unit: 0 }));
    assert!(close(line.start.y, 3.0) && close(line.end.y, 7.0));
    let spans: Vec<_> = layout.parts[0].units.iter().map(|u| (u.edge, u.from, u.to, u.line)).collect();
    assert_eq!(spans[1..4], [(1, 0.0, 3.0, None), (1, 3.0, 7.0, Some(0)), (1, 7.0, 10.0, None)]);
    assert_eq!((spans.len(), layout.parts[1].units.len()), (6, 4));
    let (_, report) = plan_common_cut(&layout).expect("legal plan");
    assert_eq!((report.steps, report.pierces, report.kerf_starts), (9, 1, 1));
    assert_eq!(report.release_step, report.last_step);
}

#[test]
fn bad_input_is_refused_and_does_not_panic() {
    let parts = pair(KERF);
    for kerf in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(matches!(find_common_lines(&parts, kerf), Err(CommonLineError::InvalidInput(_))));
    }
    let twice = vec![rect(7, 0.0, 0.0, 10.0, 10.0), rect(7, 30.0, 0.0, 10.0, 10.0)];
    assert!(matches!(find_common_lines(&twice, KERF), Err(CommonLineError::InvalidInput(_))));

    let layout = find_common_lines(&parts, KERF).expect("one kerf apart");
    let refused = |passes: &[CutPass]| validate_common_cut(&layout, passes).expect_err("refused");
    assert!(matches!(refused(&[pass(9, &[0])]), CommonLineError::InvalidInput(_)));
    assert!(matches!(refused(&[pass(0, &[4])]), CommonLineError::InvalidInput(_)));
    assert!(matches!(refused(&[pass(0, &[])]), CommonLineError::InvalidInput(_)));
    assert!(matches!(refused(&[pass(0, &[0, 2])]), CommonLineError::InvalidInput(_)));
    assert_eq!(refused(&[]), CommonLineError::Incomplete { part: 1, unit: 0 });
    // The shared unit is unit 1 of part 1 and unit 3 of part 2: one cut only.
    let both_sides = [pass(0, &[0, 1, 2, 3]), pass(1, &[3, 0, 1, 2])];
    assert_eq!(refused(&both_sides), CommonLineError::CutTwice { part: 2, unit: 3 });

    let mut broken = layout.clone();
    broken.lines.clear();
    let whole = [pass(0, &[0, 1, 2, 3]), pass(1, &[0, 1, 2])];
    assert!(matches!(
        validate_common_cut(&broken, &whole),
        Err(CommonLineError::InvalidInput(_))
    ));
}
