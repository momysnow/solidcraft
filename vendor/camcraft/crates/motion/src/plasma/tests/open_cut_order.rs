//! Regression pins for open-cut ordering (#4766).

use super::*;

#[test]
fn open_run_inside_a_plate_precedes_the_outline_it_crosses() {
    let loops = vec![rect(0.0, 0.0, 100.0, 100.0)];
    let part = Region::new(loops.clone()).unwrap();
    let run = vec![Point2::new(50.0, 50.0), Point2::new(50.0, 150.0)];
    let path = plasma_profile(&loops, &[run], &part, &params()).unwrap();
    let torches = &path.plasma.as_ref().unwrap().torches;
    let open = torches.iter().position(|t| t.role == ContourRole::Open).unwrap();
    let outline = torches.iter().position(|t| t.role == ContourRole::Outer).unwrap();
    assert!(open < outline, "open run must precede the intersected outline: {torches:?}");
    assert_eq!(torches[open].parent, None, "{torches:?}");
}

#[test]
fn open_run_precedes_each_disjoint_outline_it_crosses() {
    let loops = vec![rect(40.0, 0.0, 60.0, 15.0), rect(0.0, 0.0, 20.0, 20.0)];
    let part = Region::new(loops.clone()).unwrap();
    let run = vec![Point2::new(-10.0, 10.0), Point2::new(70.0, 10.0)];
    let path = plasma_profile(&loops, &[run], &part, &params()).unwrap();
    let torches = &path.plasma.as_ref().unwrap().torches;
    let open = torches.iter().position(|t| t.role == ContourRole::Open).unwrap();
    assert_eq!(torches.iter().filter(|t| t.role == ContourRole::Open).count(), 1, "{torches:?}");
    let outlines: Vec<_> = torches.iter().enumerate()
        .filter(|(_, t)| t.role == ContourRole::Outer)
        .map(|(i, _)| i)
        .collect();
    assert_eq!(outlines.len(), 2, "{torches:?}");
    assert!(outlines.iter().all(|&outline| open < outline), "open run must precede both intersected outlines: {torches:?}");
}

#[test]
fn open_run_that_touches_an_outline_at_its_endpoint_precedes_it() {
    let loops = vec![rect(0.0, 0.0, 100.0, 100.0)];
    let part = Region::new(loops.clone()).unwrap();
    let run = vec![Point2::new(100.0, 50.0), Point2::new(150.0, 50.0)];
    let path = plasma_profile(&loops, &[run], &part, &params()).unwrap();
    let torches = &path.plasma.as_ref().unwrap().torches;
    let open = torches.iter().position(|t| t.role == ContourRole::Open).unwrap();
    let outline = torches.iter().position(|t| t.role == ContourRole::Outer).unwrap();
    assert!(open < outline, "boundary-touching open run must precede the outline: {torches:?}");
}

fn cut_roles(outline: Loop, run: Vec<Point2>) -> Vec<ContourRole> {
    let loops = [outline];
    let part = Region::new(loops.to_vec()).unwrap();
    let path = plasma_profile(&loops, &[run], &part, &params()).unwrap();
    path.plasma.unwrap().torches.iter().map(|t| t.role).collect()
}

#[test]
fn open_run_ending_on_a_snapped_diagonal_precedes_the_outline() {
    let start = Point2::new(1000.0, 1000.0);
    let end = Point2::new(1100.0, 1100.0000004);
    let outline = Loop::new(vec![start, Point2::new(1100.0, 1000.0), end]).unwrap();
    // Normalization rounds the diagonal down, leaving its picked midpoint outside.
    let touch = Point2::new((start.x + end.x) * 0.5, (start.y + end.y) * 0.5);
    let run = vec![Point2::new(touch.x, touch.y + 50.0), touch];

    assert_eq!(cut_roles(outline, run), [ContourRole::Open, ContourRole::Outer]);
}

#[test]
fn open_run_ending_half_a_micron_outside_precedes_the_outline() {
    let outline = rect(0.0, 0.0, 100.0, 100.0);
    let run = vec![Point2::new(150.0, 50.0), Point2::new(100.0005, 50.0)];

    assert_eq!(cut_roles(outline, run), [ContourRole::Open, ContourRole::Outer]);
}

#[test]
fn open_run_passing_near_a_ring_vertex_precedes_the_outline() {
    let outline = rect(0.0, 0.0, 100.0, 100.0);
    let run = vec![Point2::new(90.0, 110.0005), Point2::new(110.0005, 90.0)];

    assert_eq!(cut_roles(outline, run), [ContourRole::Open, ContourRole::Outer]);
}

#[test]
fn open_run_beyond_ring_tolerance_keeps_its_order() {
    let outline = rect(0.0, 0.0, 100.0, 100.0);
    let run = vec![Point2::new(150.0, 50.0), Point2::new(100.002, 50.0)];

    assert_eq!(cut_roles(outline, run), [ContourRole::Outer, ContourRole::Open]);
}
