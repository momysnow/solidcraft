//! #4686: half B is held to the Bottom by where the ball touches the
//! model, not by the radial projection of its centre. A flat that
//! faces down at the Bottom is cut over its whole width.
//!
//! Provenance: our own fixtures (a bar with one flat).

use super::super::{rotary_parallel, AxisControl};
use super::*;
use crate::finishing3d::{self, Finish3DParams};

const BALL: f64 = 3.0;
const STILL: AxisControl = AxisControl { lead_deg: 0.0, lag_deg: 0.0, max_tilt_deg: None };

/// A closed prism along +x over the cross-section `ring` (y, z),
/// counter-clockwise and star-shaped from the axis.
fn prism(ring: &[(f64, f64)], x0: f64, x1: f64) -> Vec<Triangle> {
    let p = |x: f64, (y, z): (f64, f64)| Point3::new(x, y, z);
    let mut t = Vec::new();
    for k in 0..ring.len() {
        let (a, b) = (ring[k], ring[(k + 1) % ring.len()]);
        t.push(Triangle::new(p(x0, a), p(x0, b), p(x1, b)));
        t.push(Triangle::new(p(x0, a), p(x1, b), p(x1, a)));
        t.push(Triangle::new(p(x0, (0.0, 0.0)), p(x0, b), p(x0, a)));
        t.push(Triangle::new(p(x1, (0.0, 0.0)), p(x1, a), p(x1, b)));
    }
    t
}

fn arc(r: f64, n: usize, from: f64, to: f64) -> Vec<(f64, f64)> {
    (0..=n).map(|j| from + (to - from) * j as f64 / n as f64).map(|th| (r * th.cos(), r * th.sin())).collect()
}

/// A round bar R 10, stations 0..60, with a flat on its underside at
/// z = -6 (y -8..8) over stations 20..40.
fn flat_bar() -> Vec<Triangle> {
    let tau = std::f64::consts::TAU;
    let a = (6.0f64 / 10.0).asin();
    let round = &arc(10.0, 64, 0.0, tau)[..64];
    // From (8, -6) up over the top to (-8, -6); the ring closes along the flat.
    let dee = arc(10.0, 60, -a, tau / 2.0 + a);
    let mut t = prism(round, 0.0, 20.0);
    t.extend(prism(&dee, 20.0, 40.0));
    t.extend(prism(round, 40.0, 60.0));
    t
}

fn params(bottom: f64) -> Finish3DParams {
    Finish3DParams {
        gap_link: finishing3d::GapLink::Jump,
        pattern: finishing3d::FinishPattern::Parallel,
        stepover: Some(1.5),
        tool_diameter: 2.0 * BALL,
        tolerance: 0.1,
        chord_tolerance: None,
        clearance_z: 25.0,
        retract_z: None,
        top_z: 10.0,
        bottom_z: bottom,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        ramp: false,
        min_step: None,
        ramp_angle: 45.0,
        entry_ramp: false,
        steep_stepover: None,
        pencil_reference: None,
        waterlines: true,
    }
}

/// The ball centres of the posed cutting moves, sampled every 0.25 mm.
fn centres(path: &Toolpath) -> Vec<Point3> {
    let mut out = Vec::new();
    for m in path.moves.iter().filter(|m| m.kind == MoveKind::Feed) {
        let a = m.axis.unwrap_or([0.0, 0.0, 1.0]);
        let c = |t: Point3| Point3::new(t.x + BALL * a[0], t.y + BALL * a[1], t.z + BALL * a[2]);
        let (p, q) = (c(m.from), c(m.to));
        let n = ((q - p).dot(q - p).sqrt() / 0.25).ceil().clamp(1.0, 1e4) as usize;
        for k in 0..=n {
            let t = k as f64 / n as f64;
            out.push(Point3::new(p.x + (q.x - p.x) * t, p.y + (q.y - p.y) * t, p.z + (q.z - p.z) * t));
        }
    }
    out
}

fn near(cs: &[Point3], q: Point3, d: f64) -> bool {
    cs.iter().any(|c| (*c - q).dot(*c - q) <= d * d)
}

/// A rectangle in the laid frame as two facets.
fn quad(a: Point3, b: Point3, c: Point3, d: Point3) -> Vec<Triangle> {
    vec![Triangle::new(a, b, c), Triangle::new(a, c, d)]
}

/// One pass along x with the tip of a ball R 5 at (y, z).
fn pass(y: f64, z: f64) -> Toolpath {
    Toolpath::new(vec![Move::new(MoveKind::Feed, Point3::new(0.0, y, z), Point3::new(1.0, y, z), Some(100.0))])
}

fn cuts(path: &Toolpath) -> bool {
    path.moves.iter().any(|m| m.kind == MoveKind::Feed)
}

/// The issue's own reading: a ball R 5 under a flat that faces down at
/// z = -10 touches it at z = -10. With the Bottom at -10 the pass
/// stays, though the radial projection of its centre is at -10.84.
#[test]
fn a_pass_that_touches_a_flat_at_the_bottom_is_kept() {
    let p = |x: f64, y: f64| Point3::new(x, y, -10.0);
    let flat = quad(p(-5.0, 0.0), p(-5.0, 20.0), p(6.0, 20.0), p(6.0, 0.0));
    let got = over_bottom(&pass(10.0, -20.0), &Contact::of(&flat, 5.0, 0.01), 5.0, -10.0, 0.01);
    assert!(cuts(&got), "the pass on the flat was dropped: {:?}", got.moves);
    // The same flat 0.5 mm under the Bottom is left, as the Bottom asks.
    let got = over_bottom(&pass(10.0, -20.0), &Contact::of(&flat, 5.0, 0.01), 5.0, -9.5, 0.01);
    assert!(!cuts(&got), "a pass on a flat under the Bottom was kept: {:?}", got.moves);
}

/// The other side of the same defect: a ball that touches a wall
/// touches it at its centre's own height. The centre stands at z = -12,
/// under the Bottom at -10, so the pass goes - the radial projection
/// (-8.2) kept it.
#[test]
fn a_pass_that_touches_a_wall_under_the_bottom_is_dropped() {
    let p = |x: f64, z: f64| Point3::new(x, 15.0, z);
    let wall = quad(p(-5.0, -30.0), p(6.0, -30.0), p(6.0, 0.0), p(-5.0, 0.0));
    let got = over_bottom(&pass(10.0, -17.0), &Contact::of(&wall, 5.0, 0.01), 5.0, -10.0, 0.01);
    assert!(!cuts(&got), "a pass that touches the wall at z = -12 was kept: {:?}", got.moves);
    let got = over_bottom(&pass(10.0, -17.0), &Contact::of(&wall, 5.0, 0.01), 5.0, -12.0, 0.01);
    assert!(cuts(&got), "a pass that touches the wall at the Bottom was dropped: {:?}", got.moves);
}

/// Where the model states no point near the ball, the round-bar reading
/// stands: the contact is `r` in along the radial (-10.84 here).
#[test]
fn a_pass_far_from_every_facet_reads_the_radial_contact() {
    let none = Contact::of(&[], 5.0, 0.01);
    assert!(!cuts(&over_bottom(&pass(10.0, -20.0), &none, 5.0, -10.0, 0.01)));
    assert!(cuts(&over_bottom(&pass(10.0, -20.0), &none, 5.0, -10.9, 0.01)));
    // A facet with a corner that is not a number reads as no facet.
    let bad = vec![Triangle::new(Point3::new(f64::NAN, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0), Point3::new(0.0, 1.0, 0.0))];
    assert!(cuts(&over_bottom(&pass(10.0, -20.0), &Contact::of(&bad, 5.0, 0.01), 5.0, -10.9, 0.01)));
}

/// #4866 review: the two ends of a pass touch flats at the Bottom, and
/// its middle touches a wall 5 mm under it. The filter reads along the
/// pass, not at its two ends only: the middle goes, the two ends stay.
#[test]
fn a_wall_under_the_bottom_between_two_kept_ends_is_dropped() {
    let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
    let mut model = quad(p(-2.0, 0.0, -10.0), p(-2.0, 20.0, -10.0), p(3.0, 20.0, -10.0), p(3.0, 0.0, -10.0));
    model.extend(quad(p(17.0, 0.0, -10.0), p(17.0, 20.0, -10.0), p(22.0, 20.0, -10.0), p(22.0, 0.0, -10.0)));
    model.extend(quad(p(5.0, 5.0, -20.0), p(15.0, 5.0, -20.0), p(15.0, 5.0, -10.0), p(5.0, 5.0, -10.0)));
    let touch = Contact::of(&model, 5.0, 0.01);
    let feed = Move::new(MoveKind::Feed, p(0.0, 10.0, -20.0), p(20.0, 10.0, -20.0), Some(100.0));
    let got = over_bottom(&Toolpath::new(vec![feed]), &touch, 5.0, -10.0, 0.01);
    let feeds: Vec<&Move> = got.moves.iter().filter(|m| m.kind == MoveKind::Feed).collect();
    let on_wall = |m: &&Move| m.from.x.min(m.to.x) < 15.0 && m.from.x.max(m.to.x) > 5.0;
    assert!(!feeds.iter().any(on_wall), "a cut over the wall under the Bottom was kept: {feeds:?}");
    assert!(feeds.iter().any(|m| m.from.x.min(m.to.x) < 1.0), "the cut on the first flat was dropped: {feeds:?}");
    assert!(feeds.iter().any(|m| m.from.x.max(m.to.x) > 19.0), "the cut on the second flat was dropped: {feeds:?}");
}

/// #4866 review, round 2: a wall 0.3 mm wide stands between two
/// samples of the nearest-point reading, and the flats at each sample
/// hide it there. The swept ball touches it at z = -15, under the
/// Bottom at -10: that stretch goes, and the cuts on the flats stay.
#[test]
fn a_short_wall_between_two_samples_is_dropped() {
    let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
    let mut model = quad(p(-2.0, 0.0, -10.0), p(-2.0, 20.0, -10.0), p(0.5, 20.0, -10.0), p(0.5, 0.0, -10.0));
    model.extend(quad(p(1.0, 0.0, -10.0), p(1.0, 20.0, -10.0), p(22.0, 20.0, -10.0), p(22.0, 0.0, -10.0)));
    model.extend(quad(p(0.6, 5.0, -20.0), p(0.9, 5.0, -20.0), p(0.9, 5.0, -10.0), p(0.6, 5.0, -10.0)));
    let touch = Contact::of(&model, 5.0, 0.01);
    // The samples of the reading do not land on the wall.
    let n = (20.0 / touch.step()).ceil();
    assert!((1..n as usize).all(|i| !(0.55..=0.95).contains(&(20.0 * i as f64 / n))), "a sample lands on the wall");
    let feed = Move::new(MoveKind::Feed, p(0.0, 10.0, -20.0), p(20.0, 10.0, -20.0), Some(100.0));
    let got = over_bottom(&Toolpath::new(vec![feed]), &touch, 5.0, -10.0, 0.01);
    let feeds: Vec<&Move> = got.moves.iter().filter(|m| m.kind == MoveKind::Feed).collect();
    let over = |m: &&Move, x: f64| m.from.x.min(m.to.x) <= x && m.from.x.max(m.to.x) >= x;
    assert!(!feeds.iter().any(|m| over(m, 0.75)), "a cut over the short wall under the Bottom was kept: {feeds:?}");
    assert!(feeds.iter().any(|m| over(m, 10.0)), "the cut on the long flat was dropped: {feeds:?}");
    // The ball at each kept end clears the wall: no kept stretch reaches it.
    for m in &feeds {
        assert!(touch.clear(Point3::new(m.from.x, 10.0, -15.0), Point3::new(m.to.x, 10.0, -15.0), -10.01), "{m:?}");
    }
}

/// Through the generator: the flat under the bar, at the Bottom, is
/// cut out to both of its sides, not only under the axis.
#[test]
fn a_flat_at_the_bottom_is_cut_over_its_whole_width() {
    let path = rotary_parallel(&flat_bar(), &params(-6.0), &STILL).expect("the two halves");
    let cs = centres(&path);
    let on_flat: Vec<&Point3> = cs.iter().filter(|c| c.x > 23.0 && c.x < 37.0 && (c.z + 6.0 + BALL).abs() < 0.3).collect();
    let (y0, y1) = on_flat.iter().fold((f64::MAX, f64::MIN), |(l, h), c| (l.min(c.y), h.max(c.y)));
    eprintln!("flat: {} centre samples, y {y0:.2}..{y1:.2}; notes {:?}", on_flat.len(), path.notes);
    for y in [-5.0, -2.5, 2.5, 5.0] {
        assert!(
            near(&cs, Point3::new(30.0, y, -6.0 - BALL), 1.0),
            "no pass on the flat at y = {y}: kept y {y0:.2}..{y1:.2}"
        );
    }
}
