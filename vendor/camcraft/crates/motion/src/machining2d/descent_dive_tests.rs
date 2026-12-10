//! Unit pin for `helix_cross_fallback`'s no-angle Ramp refusal (#5612, review
//! of #5742): the arm is reached on a hand-built level, since the public
//! pocket entries re-seat the pass start before this fallback is asked.
//!
//! Provenance: our own fixtures.

use super::super::descent::Lvl;
use super::super::levels::{Cert, Motion};
use super::helix_cross_fallback;
use crate::approach::RAMP_ENTRY_REFUSAL;
use crate::cl::PathBuilder;
use crate::entry::Entry3D;
use crate::geo2d::{Loop, Point2, Region};
use crate::geometry::Point3;
use crate::links::{Approach, Links};

/// A no-angle (or `ramp_angle`) Ramp ladder whose ramp cannot fit (leg limit
/// 0.1), centre-cutting; the tool stands over the pass start `e`.
fn run(ramp_angle: f64) -> (Vec<crate::cl::Move>, Vec<String>, bool) {
    let pts = vec![Point2::new(0.0, 0.0), Point2::new(40.0, 0.0), Point2::new(40.0, 30.0), Point2::new(0.0, 30.0)];
    let Ok(region) = Loop::new(pts).and_then(|l| Region::new(vec![l])) else {
        panic!("region");
    };
    let cen = Cert::Region(&region);
    let e = Point2::new(5.0, 15.0);
    let passes = vec![vec![e, Point2::new(35.0, 15.0)]];
    let l = Lvl { cen: &cen, passes: &passes, pass: &passes[0], walk: None, mat_top: 0.0, lift_mat_top: 0.0 };
    let approach = Approach { ramp_max_len: 0.1, center_cutting: true, ramp_angle, ..Approach::DEFAULT };
    let m = Motion::new(25.0, Some(15.0), 500.0, 100.0)
        .with_links(Links { approach, ..Links::PLANAR }, 2.0)
        .with_entry(Entry3D::Ramp, 2.0)
        .with_solid_restart();
    let mut b = PathBuilder::new(Point3::new(e.x, e.y, 15.0));
    let cuts = helix_cross_fallback(&mut b, &l, e, -4.0, 0.0, 15.0, &m);
    (b.moves().to_vec(), b.notes().to_vec(), cuts.is_empty())
}

#[test]
fn a_no_angle_ramp_whose_helix_crosses_an_earlier_cut_is_refused_by_name() {
    let (moves, notes, no_cuts) = run(0.0);
    assert!(no_cuts, "no cut is planned: {notes:?}");
    assert!(moves.is_empty(), "no dive into solid: {moves:?}");
    assert!(
        notes.iter().any(|n| n.contains(RAMP_ENTRY_REFUSAL) && n.contains("crosses an earlier cut")),
        "the named refusal: {notes:?}"
    );
}

#[test]
fn a_set_ramp_angle_keeps_the_named_dive_at_that_arm() {
    // Control (#5730 tracks it): with an angle set the arm is not taken.
    let (moves, notes, _) = run(3.0);
    assert!(!notes.iter().any(|n| n.contains(RAMP_ENTRY_REFUSAL)), "{notes:?}");
    assert!(notes.iter().any(|n| n.contains("any helix crosses an earlier cut")), "{notes:?}");
    assert!(!moves.is_empty(), "the dive is cut: {notes:?}");
}
