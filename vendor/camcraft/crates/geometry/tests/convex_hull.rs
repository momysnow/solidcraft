//! #4732: `Loop::convex_hull` gives the convex, counterclockwise loop of a
//! point set on the 1 nm region grid, or nothing when the set encloses no
//! area there. Provenance: our own tests of our own hull.
//!
//! Gate map (#4732): covers camcraft_geometry::geo2d::hull (Loop::convex_hull).

use camcraft_geometry::geo2d::{GeoError, Loop, Point2, Region};

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

#[test]
fn a_bow_tie_order_gives_the_simple_square() {
    // The ring 0,0 -> 2,2 -> 2,0 -> 0,2 crosses itself; its hull does not.
    let ring = [p(0.0, 0.0), p(2.0, 2.0), p(2.0, 0.0), p(0.0, 2.0)];
    let hull = Loop::convex_hull(&ring).expect("in range").expect("has area");
    assert_eq!(hull.points(), &[p(0.0, 0.0), p(2.0, 0.0), p(2.0, 2.0), p(0.0, 2.0)]);
    assert_eq!(Region::union_all(vec![hull]).expect("simple").area(), 4.0);
    // The raw ring is what the union refuses.
    let raw = Loop::new(ring.to_vec()).expect("a ring");
    assert!(matches!(Region::union_all(vec![raw]), Err(GeoError::Invalid(m)) if m == "loop crosses itself"));
}

#[test]
fn a_clockwise_ring_comes_back_counterclockwise_without_inner_points() {
    let ring = [p(0.0, 0.0), p(0.0, 3.0), p(1.0, 1.0), p(4.0, 3.0), p(2.0, 3.0), p(4.0, 0.0), p(2.0, 0.0)];
    let hull = Loop::convex_hull(&ring).expect("in range").expect("has area");
    assert_eq!(hull.points(), &[p(0.0, 0.0), p(4.0, 0.0), p(4.0, 3.0), p(0.0, 3.0)]);
    assert_eq!(hull.area(), 12.0);
}

#[test]
fn points_that_snap_to_one_line_or_one_point_are_no_loop() {
    // 0.4 nm off the line: on the grid the three points are collinear.
    let line = [p(0.0, 0.0), p(1.0, 0.000_000_4), p(2.0, 0.0)];
    assert_eq!(Loop::convex_hull(&line).expect("in range"), None);
    let dot = [p(1.0, 1.0), p(1.000_000_000_2, 1.0), p(1.0, 0.999_999_999_9)];
    assert_eq!(Loop::convex_hull(&dot).expect("in range"), None);
    assert_eq!(Loop::convex_hull(&[]).expect("in range"), None);
}

#[test]
fn bad_coordinates_are_refused_by_name() {
    assert!(matches!(Loop::convex_hull(&[p(0.0, 0.0), p(f64::NAN, 1.0), p(1.0, 0.0)]), Err(GeoError::Invalid(_))));
    assert!(matches!(Loop::convex_hull(&[p(0.0, 0.0), p(1e300, 1.0), p(1.0, 0.0)]), Err(GeoError::OutOfRange)));
}
