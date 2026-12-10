//! The taper's section laws (#4762): a start hole or a lead that is
//! clear on the top plane and inside the product further down is refused
//! by name, on both sides and under both corner rules.
//!
//! The wire and gap below are SYNTHETIC - a plausible size, from no
//! machine's manual (#290 D4, D10).

use super::planes::{judge, Cut};
use super::{wire_contour_tapered, WireCorner, WireTaper};
use crate::geo2d::{Loop, Point2};
use crate::wire_edm::{WireParams, WireSide};

fn params(side: WireSide, start: (f64, f64)) -> WireParams {
    WireParams {
        wire_diameter: 0.25,
        gap: 0.04,
        condition: "C110".into(),
        side,
        start: Some(Point2::new(start.0, start.1)),
        plane_z: -12.0,
        tabs: None,
        stock: None,
        clearance: 1.0,
        sharp_corners: false,
        overlap: 0.0,
    }
}

fn taper(angle_deg: f64, corner: WireCorner) -> WireTaper {
    WireTaper { angle_deg, top_z: 0.0, max_deg: Some(15.0), machine: "M".into(), corner }
}

fn poly(pts: &[(f64, f64)]) -> Loop {
    Loop::new(pts.iter().map(|&(x, y)| Point2::new(x, y)).collect()).unwrap()
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    poly(&[(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
}

/// A 40 x 20 rectangle centred on the origin, its corners of radius 2
/// drawn in 3-degree facets: a die's wire can cut each of them.
fn rounded() -> Loop {
    let (hx, hy, r) = (18.0, 8.0, 2.0);
    let mut pts = Vec::new();
    for (cx, cy, a0) in [(hx, hy, 0.0_f64), (-hx, hy, 90.0), (-hx, -hy, 180.0), (hx, -hy, 270.0)] {
        for s in 0..=30 {
            let t = (a0 + 3.0 * f64::from(s)).to_radians();
            pts.push((cx + r * t.cos(), cy + r * t.sin()));
        }
    }
    poly(&pts)
}

fn outcome(loops: &[Loop], p: &WireParams, t: &WireTaper) -> Result<(), String> {
    wire_contour_tapered(loops, &[], p, t).map(|_| ()).map_err(|e| e.to_string())
}

/// #4762, the issue's own cases: the start hole is clear of the top-plane
/// path, and on the programmed plane Z-12 it stands inside the product's
/// lower section (the lower finished edge of the punch is at x = -20.629).
#[test]
fn a_start_hole_inside_the_lower_section_is_refused_on_both_sides() {
    let loops = [rect(-20.0, -10.0, 20.0, 10.0)];
    let mut accepted = Vec::new();
    for (side, a, sx) in [(WireSide::Punch, 3.0, -20.4), (WireSide::Die, -3.0, -19.6)] {
        if outcome(&loops, &params(side, (sx, 0.0)), &taper(a, WireCorner::Mitre)).is_ok() {
            accepted.push(side);
        }
    }
    assert!(accepted.is_empty(), "a start hole inside the lower part section was accepted: {accepted:?}");
}

/// #4762: the refusal names the start hole, the plane and the side, under
/// the mitre and the cone corner rule. A die is cut on the rounded profile
/// (the sharp rectangle's corners are a different refusal).
#[test]
fn the_lower_plane_refusal_names_the_start_hole_and_the_plane() {
    let (sharp, round) = ([rect(-20.0, -10.0, 20.0, 10.0)], [rounded()]);
    for corner in [WireCorner::Mitre, WireCorner::Cone] {
        for (loops, side, a, sx) in [(&sharp, WireSide::Punch, 3.0, -20.4), (&round, WireSide::Die, -3.0, -19.6)] {
            let err = outcome(loops, &params(side, (sx, 0.0)), &taper(a, corner)).expect_err("refused");
            assert!(
                err.contains(&format!("the start hole at X{sx:.3} Y0.000")) && err.contains("Z-12.000") && err.contains(side.word()),
                "{corner:?} {side:?}: {err}"
            );
        }
    }
}

/// The controls: a start hole that is clear of the path on both planes
/// still cuts, on both sides and under both corner rules.
#[test]
fn a_start_hole_clear_on_both_planes_still_cuts() {
    let (sharp, round) = ([rect(-20.0, -10.0, 20.0, 10.0)], [rounded()]);
    for corner in [WireCorner::Mitre, WireCorner::Cone] {
        for (loops, side, a, sx) in [
            (&sharp, WireSide::Punch, 3.0, -20.8),
            (&sharp, WireSide::Punch, -3.0, -20.4),
            (&round, WireSide::Die, -3.0, -19.2),
            (&round, WireSide::Die, 3.0, -19.6),
        ] {
            let got = outcome(loops, &params(side, (sx, 0.0)), &taper(a, corner));
            assert!(got.is_ok(), "{corner:?} {side:?} {a} degrees from X{sx}: {got:?}");
        }
    }
}

/// #4762: a punch with a 0.8 mm neck, narrowed 3 degrees downward. The
/// start hole stands outside the path on each plane, and the lead to the
/// lower end of the neck's side crosses the lower path of the far side.
#[test]
fn a_lead_that_crosses_the_lower_wire_path_is_refused() {
    let neck = [poly(&[
        (-20.0, -10.0),
        (-10.0, -10.0),
        (-10.0, -0.4),
        (10.0, -0.4),
        (10.0, -10.0),
        (20.0, -10.0),
        (20.0, 10.0),
        (10.0, 10.0),
        (10.0, 0.4),
        (-10.0, 0.4),
        (-10.0, 10.0),
        (-20.0, 10.0),
    ])];
    let p = WireParams { sharp_corners: true, ..params(WireSide::Punch, (0.0, 5.0)) };
    let err = outcome(&neck, &p, &taper(-3.0, WireCorner::Mitre)).expect_err("refused");
    assert!(err.contains("the lead from the start hole at X0.000 Y5.000") && err.contains("crosses") && err.contains("Z-12.000"), "{err}");
    // The same lead on a neck that stays open on the lower plane cuts.
    let wide = [poly(&[
        (-20.0, -10.0),
        (-10.0, -10.0),
        (-10.0, -2.0),
        (10.0, -2.0),
        (10.0, -10.0),
        (20.0, -10.0),
        (20.0, 10.0),
        (10.0, 10.0),
        (10.0, 2.0),
        (-10.0, 2.0),
        (-10.0, 10.0),
        (-20.0, 10.0),
    ])];
    let got = outcome(&wide, &p, &taper(-3.0, WireCorner::Mitre));
    assert!(got.is_ok(), "{got:?}");
}

/// #4762: the sections between the two planes are judged too. A ruled
/// surface whose lower ring stands 20 mm along X from its top ring passes
/// over a start hole that is outside the ring on both planes.
#[test]
fn a_section_between_the_planes_is_judged() {
    let h = 12.0;
    let len = (20.0_f64 * 20.0 + h * h).sqrt();
    let pose = [-20.0 / len, 0.0, h / len];
    let lean: Vec<(Point2, [f64; 3])> =
        [(20.0, 5.0), (20.0, 0.0), (30.0, 0.0), (30.0, 10.0), (20.0, 10.0), (20.0, 5.0)].iter().map(|&(x, y)| (Point2::new(x, y), pose)).collect();
    let cut = |x: f64| Cut { lean: &lean, start: Point2::new(x, 5.0), side: WireSide::Punch, top_z: 0.0, height: h, angle_deg: 3.0 };
    // At X14 the start hole is outside the top ring (X0..10) and the lower
    // ring (X20..30); the section at Z-7.5 (X12.5..22.5) is the lowest one
    // that holds it.
    let err = judge(&cut(14.0)).expect_err("refused").to_string();
    assert!(err.contains("the start hole at X14.000 Y5.000") && err.contains("Z-7.500"), "{err}");
    // Past the lower ring the start hole is outside every section, and its
    // lead to the first point at (20, 5) crosses the side at X30.
    let err = judge(&cut(35.0)).expect_err("refused").to_string();
    assert!(err.contains("the lead from the start hole at X35.000 Y5.000") && err.contains("Z-12.000"), "{err}");
    // Before the top ring the start hole is outside every section, and its
    // lead meets the first point of each and crosses nothing.
    assert!(judge(&cut(-5.0)).is_ok());
}

/// The lobed profile of #4762 and #4794: two 10 x 20 lobes joined by a
/// neck `2 * half` wide between X-10 and X10.
fn lobes(half: f64) -> Loop {
    poly(&[
        (-20.0, -10.0),
        (-10.0, -10.0),
        (-10.0, -half),
        (10.0, -half),
        (10.0, -10.0),
        (20.0, -10.0),
        (20.0, 10.0),
        (10.0, 10.0),
        (10.0, half),
        (-10.0, half),
        (-10.0, 10.0),
        (-20.0, 10.0),
    ])
}

/// #4794, the issue's own case: a punch with a 0.8 mm neck, narrowed 3
/// degrees downward over 12 mm. The start hole and its lead are clear on
/// every plane. On the programmed plane the two sides of the neck have
/// changed places (the top paths are 1.130 mm apart, the lean is 0.629 mm
/// each), so the wire cuts through the neck there.
#[test]
fn a_neck_that_the_taper_closes_is_refused() {
    let p = WireParams { sharp_corners: true, ..params(WireSide::Punch, (-30.0, 5.0)) };
    for corner in [WireCorner::Mitre, WireCorner::Cone] {
        let got = outcome(&[lobes(0.4)], &p, &taper(-3.0, corner));
        let err = got.expect_err("the neck is cut through on the lower plane");
        assert!(
            err.contains("leans the wire path through itself") && err.contains("Z-12.000") && err.contains("cut through the punch"),
            "{corner:?}: {err}"
        );
        // The control: a 4 mm neck stays open on every plane, and cuts.
        let got = outcome(&[lobes(2.0)], &p, &taper(-3.0, corner));
        assert!(got.is_ok(), "{corner:?}: {got:?}");
    }
}

/// #4794: the lower neck sides do not cross, but their 4 nm gap is
/// within PATH_TOL. The distance fallback must refuse this near touch.
#[test]
fn a_neck_with_nonadjacent_sides_within_path_tolerance_is_refused() {
    let angle = 3.0_f64.to_radians();
    let half = 12.0 * angle.tan() - 0.165 / angle.cos() + 0.000002;
    let p = WireParams { sharp_corners: true, ..params(WireSide::Punch, (-30.0, 5.0)) };
    let err = outcome(&[lobes(half)], &p, &taper(-3.0, WireCorner::Mitre))
        .expect_err("the lower neck sides are only 4 nm apart");
    assert!(
        err.contains("leans the wire path through itself") && err.contains("Z-12.000") && err.contains("cut through the punch"),
        "{err}"
    );
}

/// #4794, the cone rule on each side. A corner that the taper narrows
/// makes a loop in the lower path. The loop is in the waste for a punch
/// and in the product for a die: the die is refused at the corner, by
/// name, and the punch cuts.
#[test]
fn a_cone_corner_loop_is_cut_in_the_waste_and_refused_in_the_product() {
    let sharp = [rect(-20.0, -10.0, 20.0, 10.0)];
    let cone = taper(-3.0, WireCorner::Cone);
    let punch = WireParams { sharp_corners: true, ..params(WireSide::Punch, (-30.0, 0.0)) };
    let got = outcome(&sharp, &punch, &cone);
    assert!(got.is_ok(), "a punch's narrowed corner loops in the waste: {got:?}");
    let die = WireParams { sharp_corners: true, ..params(WireSide::Die, (0.0, 0.0)) };
    let err = outcome(&sharp, &die, &cone).expect_err("a die's narrowed corner loops in the product");
    assert!(
        err.contains("the cone corner rule turns the leaning wire back over its own path") && err.contains("Z-12.000") && err.contains("into the die"),
        "{err}"
    );
    // The lean of 12 mm * tan 3 degrees turned a quarter: 0.6289 mm deep.
    assert!(err.contains("0.6289 mm"), "{err}");
    // The controls: the mitre rule lays no loop, and a die that the taper
    // widens downward opens its corners.
    for t in [taper(-3.0, WireCorner::Mitre), taper(3.0, WireCorner::Cone)] {
        let got = outcome(&sharp, &die, &t);
        assert!(got.is_ok(), "{t:?}: {got:?}");
    }
}

/// #4794, the other pair: a corner that turns the other way (an inside
/// corner of a punch) loops when the taper widens the profile downward.
/// There the loop is in the punch, and in a die's slug.
#[test]
fn a_cone_loop_at_an_inside_corner_of_a_punch_is_refused() {
    let wide = [lobes(2.0)];
    let cone = taper(3.0, WireCorner::Cone);
    let punch = WireParams { sharp_corners: true, ..params(WireSide::Punch, (-30.0, 5.0)) };
    let err = outcome(&wide, &punch, &cone).expect_err("the loop is in the punch");
    assert!(err.contains("the cone corner rule turns the leaning wire back over its own path") && err.contains("into the punch"), "{err}");
    let got = outcome(&wide, &punch, &taper(3.0, WireCorner::Mitre));
    assert!(got.is_ok(), "the mitre rule lays no loop: {got:?}");
    let die = WireParams { sharp_corners: true, ..params(WireSide::Die, (-16.0, 5.0)) };
    let got = outcome(&wide, &die, &cone);
    assert!(got.is_ok(), "the loop is in the die's slug: {got:?}");
}
