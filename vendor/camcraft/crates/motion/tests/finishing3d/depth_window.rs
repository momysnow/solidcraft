//! #4755: the crease pair (Corner, Pencil) and Geodesic keep the
//! programmed depth window exactly. The tolerance is the surface fit's
//! currency; it is never slack that lets a tip below `bottom_z`. Top
//! keeps its own rule (#4973): a tip may stand up to `tolerance` over
//! `top_z`, never more. Provenance: the audit's cases (#4653
//! F5, F6) on our own fixtures, per the Clean-Room Protocol.
//!
//! Gate map (M4.4): covers camcraft_motion::finishing3d (depth window law).

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::finishing3d::{corner, geodesic, pencil, Finish3DParams, FinishPattern};
use camcraft_motion::geometry::{Point3, Triangle};

const BOTTOM: f64 = 5.0;
const TOP: f64 = 20.0;
const TOL: f64 = 0.2;

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn params(pattern: FinishPattern, stepover: Option<f64>) -> Finish3DParams {
    Finish3DParams {
        gap_link: camcraft_motion::finishing3d::GapLink::Jump,
        pattern,
        stepover,
        tool_diameter: 6.0,
        tolerance: TOL,
        chord_tolerance: None,
        clearance_z: 40.0,
        retract_z: None,
        top_z: TOP,
        bottom_z: BOTTOM,
        feed: 500.0,
        plunge_feed: 100.0,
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

/// A floor at `z` (sky +z) and a wall at y = 0 (sky +y) that meet in a
/// 90 degree crease along x from 0 to 20.
fn crease(z: f64) -> Vec<Triangle> {
    let quad = |p: [Point3; 4]| vec![Triangle::new(p[0], p[1], p[2]), Triangle::new(p[0], p[2], p[3])];
    let mut f = quad([p3(0.0, 0.0, z), p3(20.0, 0.0, z), p3(20.0, 20.0, z), p3(0.0, 20.0, z)]);
    f.extend(quad([p3(0.0, 0.0, z), p3(0.0, 0.0, z + 20.0), p3(20.0, 0.0, z + 20.0), p3(20.0, 0.0, z)]));
    f
}

/// An open 20 x 20 pad at `z` on a 1 mm grid (sky +z): its rim is the
/// boundary that seeds the geodesic rings.
fn pad(z: f64) -> Vec<Triangle> {
    let mut f = Vec::new();
    for i in 0..20 {
        for j in 0..20 {
            let (x, y) = (f64::from(i), f64::from(j));
            let (a, b, c, d) = (p3(x, y, z), p3(x + 1.0, y, z), p3(x + 1.0, y + 1.0, z), p3(x, y + 1.0, z));
            f.push(Triangle::new(a, b, c));
            f.push(Triangle::new(a, c, d));
        }
    }
    f
}

/// The cutting tips (feed and plunge targets) of a toolpath.
fn cut_tips(t: &Toolpath) -> Vec<Point3> {
    t.moves
        .iter()
        .filter(|m| matches!(m.kind, MoveKind::Feed | MoveKind::Plunge))
        .map(|m| m.to)
        .collect()
}

/// The deepest and the highest cutting tip Z, if the pass cuts at all.
fn tip_span(t: &Toolpath) -> Option<(f64, f64)> {
    let tips = cut_tips(t);
    if tips.is_empty() {
        return None;
    }
    let lo = tips.iter().map(|q| q.z).fold(f64::INFINITY, f64::min);
    let hi = tips.iter().map(|q| q.z).fold(f64::NEG_INFINITY, f64::max);
    Some((lo, hi))
}

/// A pass may refuse (nothing rests in the window) or cut; what it
/// cuts keeps the floor.
fn assert_keeps_floor(what: &str, got: Result<Toolpath, impl std::fmt::Debug>) {
    let Ok(t) = got else { return };
    if let Some((lo, _)) = tip_span(&t) {
        assert!(lo >= BOTTOM - 1e-9, "{what}: deepest tip at z {lo}, below the programmed bottom {BOTTOM}");
    }
}

/// What a pass cuts keeps Top + tolerance (#4973).
fn assert_keeps_top(what: &str, got: Result<Toolpath, impl std::fmt::Debug>) {
    let Ok(t) = got else { return };
    if let Some((_, hi)) = tip_span(&t) {
        assert!(hi <= TOP + TOL + 1e-9, "{what}: highest tip at z {hi}, above Top {TOP} + tol {TOL}");
    }
}

#[test]
fn av_f5_corner_below_bottom_z() {
    // The audit's case (#4653 F5): the crease is 0.15 mm under Bottom,
    // inside the 0.2 mm tolerance. No tip may follow it down.
    assert_keeps_floor("corner", corner(&crease(4.85), &params(FinishPattern::Corner, None)));
}

#[test]
fn pencil_below_bottom_z() {
    // Pencil shares the resting law with Corner: the same floor.
    assert_keeps_floor("pencil", pencil(&crease(4.85), &params(FinishPattern::Pencil, None)));
}

#[test]
fn av_f6_geodesic_below_bottom_z() {
    // The audit's case (#4653 F6): a pad 0.15 mm under Bottom.
    assert_keeps_floor("geodesic", geodesic(&pad(4.85), &params(FinishPattern::Geodesic, Some(1.0))));
}

#[test]
fn geodesic_above_top_z() {
    // The Top rule (#4973): a pad 0.1 mm past Top + tolerance.
    assert_keeps_top("geodesic", geodesic(&pad(TOP + TOL + 0.1), &params(FinishPattern::Geodesic, Some(1.0))));
}

#[test]
fn corner_and_pencil_above_top_z() {
    // The Top rule for the crease pair (#4973): a crease 0.1 mm past
    // Top + tolerance.
    let f = crease(TOP + TOL + 0.1);
    assert_keeps_top("corner", corner(&f, &params(FinishPattern::Corner, None)));
    assert_keeps_top("pencil", pencil(&f, &params(FinishPattern::Pencil, None)));
}

#[test]
fn a_crease_on_bottom_still_cuts() {
    // The control: a crease exactly on Bottom is inside the window and
    // keeps its pass, its tips exactly on the floor.
    let t = corner(&crease(BOTTOM), &params(FinishPattern::Corner, None)).expect("crease on the floor");
    let (lo, _) = tip_span(&t).expect("the crease on the floor cuts");
    assert!((lo - BOTTOM).abs() < 1e-9, "deepest tip at z {lo}, want {BOTTOM}");
}

#[test]
fn a_pad_on_bottom_still_cuts() {
    let t = geodesic(&pad(BOTTOM), &params(FinishPattern::Geodesic, Some(1.0))).expect("pad on the floor");
    let (lo, hi) = tip_span(&t).expect("the pad on the floor cuts");
    assert!((lo - BOTTOM).abs() < 1e-9 && (hi - BOTTOM).abs() < 1e-9, "tips span z {lo}..{hi}, want {BOTTOM}");
}
