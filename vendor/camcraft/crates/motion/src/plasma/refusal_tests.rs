//! Malformed plasma input is refused by name (#4768): a duplicate closed
//! ring, and an overburn longer than the small hole's walk.
//!
//! Provenance: our own tests over our own fixtures.

use super::*;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).unwrap()
}

fn params() -> PlasmaParams {
    PlasmaParams {
        kerf: 1.5,
        control_comp: false,
        reversed: false,
        lead_in: 4.0,
        lead_out: 3.0,
        small_hole_dia: SMALL_HOLE_DIA,
        small_hole_feed: SMALL_HOLE_FEED,
        overburn: 2.0,
        thickness: 6.0,
        feed: Some(2500.0),
        clearance_z: 10.0,
        cut_z: 0.0,
        pierce_height: None,
        cut_height: None,
        pierce_delay: None,
        model_excess: 0.0,
        file_tolerance: false,
        rules: Default::default(),
        tabs: None,
        leads: Default::default(),
        finish: Default::default(),
    }
}

#[test]
fn a_duplicate_closed_contour_is_refused() {
    let r0 = rect(0.0, 0.0, 100.0, 60.0);
    let part = Region::new(vec![r0.clone()]).unwrap();
    let why = plasma_profile(&[r0.clone(), r0], &[], &part, &params()).unwrap_err();
    assert!(why.to_string().contains("same closed ring"), "{why}");
}

#[test]
fn two_different_contours_are_not_duplicates() {
    let plate = rect(-20.0, -20.0, 40.0, 40.0);
    let hole = rect(0.0, 0.0, 10.0, 10.0);
    let part = Region::new(vec![plate.clone(), hole.clone()]).unwrap();
    assert!(plasma_profile(&[plate, hole], &[], &part, &params()).is_ok());
}

#[test]
fn an_overburn_longer_than_the_small_hole_walk_is_refused() {
    let plate = rect(-20.0, -20.0, 40.0, 40.0);
    let hole = rect(0.0, 0.0, 10.0, 10.0);
    let part = Region::new(vec![plate.clone(), hole.clone()]).unwrap();
    let mut p = params();
    p.overburn = 100.0;
    let why = plasma_profile(&[plate, hole], &[], &part, &p).unwrap_err();
    assert!(why.to_string().contains("shorter than its 100.000 mm overburn"), "{why}");
}
