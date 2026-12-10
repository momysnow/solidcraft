//! #4584: the plasma laws read a cut's ring as its whole lap when the
//! cut carries corner loops - a loop comes back onto its own corner
//! before the lap closes, and is part of the ring, never the ring.
//!
//! Gate map (#4584): covers sim::verify::plasma.
//! Provenance: our own fixtures.

use camcraft_sim::geo2d::Point2;
use camcraft_sim::verify::plasma::{judge, CutRole, PlasmaCut, PlasmaFinding, PlasmaProgram};

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

fn square(x: f64, y: f64, s: f64) -> Vec<Point2> {
    vec![p(x, y), p(x + s, y), p(x + s, y + s), p(x, y + s), p(x, y)]
}

/// A square outline from the middle of its lower edge, counter-clockwise,
/// with a triangle loop of size `l` in the scrap at each corner.
fn looped_square(s: f64, l: f64) -> Vec<Point2> {
    vec![
        p(s / 2.0, 0.0),
        p(s, 0.0),
        p(s + l, 0.0),
        p(s, -l),
        p(s, 0.0),
        p(s, s),
        p(s, s + l),
        p(s + l, s),
        p(s, s),
        p(0.0, s),
        p(-l, s),
        p(0.0, s + l),
        p(0.0, s),
        p(0.0, 0.0),
        p(0.0, -l),
        p(-l, 0.0),
        p(0.0, 0.0),
        p(s / 2.0, 0.0),
    ]
}

fn cut(contour: u32, role: CutRole, parent: Option<u32>, path: Vec<Point2>) -> PlasmaCut {
    PlasmaCut { contour, role, parent, small: false, tabbed: false, path }
}

#[test]
fn a_corner_loop_is_part_of_the_ring_not_the_ring() {
    let outer = cut(1, CutRole::Outer, None, looped_square(100.0, 5.0));
    let ring = outer.ring().expect("the lap closes");
    assert_eq!(ring.len(), 17, "the whole lap with its four loops: {ring:?}");
    assert_eq!((ring[0].x, ring[0].y), (50.0, 0.0), "from the start of the lap");
    // A hole in the looped part is still enclosed by it: the nesting
    // the record states is confirmed, and the hole-first order passes.
    let hole = cut(2, CutRole::Inner, Some(1), square(40.0, 40.0, 20.0));
    let f = judge(&PlasmaProgram { kerf: 1.5, cuts: vec![hole.clone(), outer.clone()], rapids: vec![None, None] });
    assert_eq!(f, vec![]);
    let f = judge(&PlasmaProgram { kerf: 1.5, cuts: vec![outer, hole], rapids: vec![None, None] });
    assert_eq!(f, vec![PlasmaFinding::CutOrder { contour: 2, enclosing: 1 }]);
}

#[test]
fn a_corner_loop_through_an_earlier_part_is_a_cut_crossing() {
    // The earlier part stands 2 mm off the upper right corner; the loop
    // there comes back to the corner through it.
    let earlier = cut(3, CutRole::Outer, None, square(102.0, 90.0, 30.0));
    let outer = cut(1, CutRole::Outer, None, looped_square(100.0, 5.0));
    let f = judge(&PlasmaProgram { kerf: 1.5, cuts: vec![earlier.clone(), outer], rapids: vec![None, None] });
    assert!(matches!(f.as_slice(), [PlasmaFinding::CutCrossing { contour: 1, earlier: 3, .. }]), "{f:?}");
    assert!(f[0].refuses());
    // Shorter loops stay clear of it: only the open kerf beside it is warned.
    let short = cut(1, CutRole::Outer, None, looped_square(100.0, 1.0));
    let f = judge(&PlasmaProgram { kerf: 1.5, cuts: vec![earlier, short], rapids: vec![None, None] });
    assert!(f.iter().all(|x| !x.refuses()), "{f:?}");
}

#[test]
fn equal_straight_leads_do_not_widen_the_ring() {
    // G41/G42 leads: in from the pierce and back out to the same point.
    let mut path = vec![p(50.0, -3.0), p(50.0, 0.0)];
    path.extend([p(100.0, 0.0), p(100.0, 100.0), p(0.0, 100.0), p(0.0, 0.0), p(50.0, 0.0), p(50.0, -3.0)]);
    let c = cut(1, CutRole::Outer, None, path);
    let ring = c.ring().expect("the lap closes");
    assert_eq!(ring.len(), 5, "{ring:?}");
    assert_eq!((ring[0].x, ring[0].y), (50.0, 0.0), "the lap, not the lead: {ring:?}");
}
