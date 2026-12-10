//! The lobe-valley laws (#2772, the radial-drop seed): the guide
//! chains' blend carries a radius that CHORDS the true surface, and
//! where that chord rides above a valley the ball used to float there
//! and leave the valley as rest. The fix seeds each station's push-out
//! with the radial drop's own touch at the station's own (v, th) -
//! `RadialDrop::centre_radius`, the shipped-but-unwired kernel - so
//! the ball descends to the true contact. What "right" means here:
//!
//! - every cut station's ball both keeps its radius off the part (no
//!   gouge) and RESTS on it: the ball-centre distance to the mesh is
//!   the ball radius plus the chord allowance, within the bisection's
//!   own slack - a floated station stands far outside that band, so
//!   the pin convicts the float and acquits the seed;
//! - the fixtures are the named shapes of the issue: the helical
//!   groove whose chains ride its RIMS (rho varies with theta and s -
//!   the screw rotor's valley), the oval strip whose two guide arcs
//!   chord the profile (rho varies with theta), and the D-flat
//!   cylinder whose band crosses the flat;
//! - each generates a Lift and a Spiral band about the stated axis,
//!   and the swept-ball guard's own proof runs inside the kernel.
//!
//! Provenance: our own fixtures and the sim's own exact distance law;
//! nothing of vendor binaries.

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::multiaxis::{rotary_flow, AxisControl};

use crate::fixture::*;

/// The groove's two RIM edge helices - the valley fixture's picks: the
/// band between them spans the groove, and the blend's carried radius
/// rides the rim height (`R_OUT`) over the floor a whole ball radius
/// below.
pub(crate) fn rim_pair(n_circ: usize, turns: usize, phase: f64) -> Vec<Vec<Point3>> {
    let step = TAU / n_circ as f64;
    let mut a = Vec::with_capacity(n_circ * turns + 1);
    let mut b = Vec::with_capacity(n_circ * turns + 1);
    for j in 0..=n_circ * turns {
        let th = phase + step * j as f64;
        a.push(gp(R_OUT, th, law(th)));
        b.push(gp(R_OUT, th, law(th) + W_V));
    }
    vec![a, b]
}

/// The valley pin (#2772): every cut station's ball both keeps its
/// radius off the part (no gouge) and RESTS on it - the ball-centre
/// distance to the mesh is the ball radius plus the chord allowance
/// (`ARC_FIT_TOL.min(tolerance)`), within the bisection's own slack.
/// Stations on the hop cylinders (the links' radius) stand out of the
/// band by construction and are skipped.
pub(crate) fn touches(path: &Toolpath, facets: &[Triangle], r: f64, clear: f64) {
    let margin = 0.01; // ARC_FIT_TOL.min(tolerance 0.05): the chord allowance
    for m in path.moves.iter().filter(|m| m.kind != MoveKind::Rapid) {
        let Some(c) = center_of(m, r) else { continue };
        if cyl(c).1 > clear - 2.0 {
            continue; // a hop cylinder, not a cut
        }
        let d = seg_dist(c, c, facets);
        assert!(d >= r - 1e-6, "a station's ball at {c:?} gouges by {:e}", r - d);
        assert!(
            d <= r + margin + 2e-3,
            "a station floats {:e} off the part at {c:?} - the carried radius left rest",
            d - r - margin
        );
    }
}

/// The oval band (rho varying with the azimuth): a strip of the oval
/// R(th) = 8 + 6 cos(2 th) over the valley's own concave stretch
/// (th in [0.7, 2.3]), v in [-3, 3]. Concave-up the whole way, so a
/// chord of the profile floats OVER the curve - never buries into it.
pub(crate) fn oval_strip() -> Vec<Triangle> {
    let (nth, nv) = (64usize, 12usize);
    let (th0, th1, v0, v1) = (0.7f64, 2.3f64, -3.0f64, 3.0f64);
    let r = |th: f64| 8.0 + 6.0 * (2.0 * th).cos();
    let pt = |i: usize, k: usize| {
        let th = th0 + (th1 - th0) * i as f64 / nth as f64;
        let v = v0 + (v1 - v0) * k as f64 / nv as f64;
        Point3::new(r(th) * th.cos(), r(th) * th.sin(), v)
    };
    let mut f = Vec::new();
    for i in 0..nth {
        for k in 0..nv {
            let (a, b, c, d) = (pt(i, k), pt(i + 1, k), pt(i + 1, k + 1), pt(i, k + 1));
            f.push(Triangle::new(a, b, c));
            f.push(Triangle::new(a, c, d));
        }
    }
    f
}

/// The oval's guide arcs: the two strip edges' inner neighbours, one
/// on each side of the band's stations, riding the strip's own grid a
/// fixed 0.85 rad of azimuth apart - the chord that floats.
pub(crate) fn oval_arcs() -> Vec<Vec<Point3>> {
    let (nth, nv) = (64usize, 12usize);
    let (th0, th1, v0, v1) = (0.7f64, 2.3f64, -3.0f64, 3.0f64);
    let r = |th: f64| 8.0 + 6.0 * (2.0 * th).cos();
    let step_th = (th1 - th0) / nth as f64;
    let step_v = (v1 - v0) / nv as f64;
    let arc = |i0: usize, k: usize| {
        (0..17)
            .map(|i| {
                let th = th0 + (i0 + i) as f64 * step_th;
                let v = v0 + k as f64 * step_v;
                Point3::new(r(th) * th.cos(), r(th) * th.sin(), v)
            })
            .collect()
    };
    vec![arc(6, 0), arc(40, nv)]
}

/// The D-flat cylinder (the named shape with the flat): the wall r10
/// with one flat chord at 8, as a closed ring pair about world Z - the
/// band crosses the flat, and every station reads the flat's true
/// radius there.
fn dflat_tube() -> Vec<Triangle> {
    let (nth, nv) = (64usize, 12usize);
    let r = |th: f64| if th.cos() >= 0.8 { 8.0 / th.cos() } else { 10.0 };
    let mut f = Vec::new();
    for i in 0..nth {
        let (th, thn) = (TAU * i as f64 / nth as f64, TAU * (i + 1) as f64 / nth as f64);
        for k in 0..nv {
            let (v0, v1) = (-5.0 + 10.0 * k as f64 / nv as f64, -5.0 + 10.0 * (k + 1) as f64 / nv as f64);
            let (a, b, c, d) = (gp(r(th), th, v0), gp(r(thn), thn, v0), gp(r(thn), thn, v1), gp(r(th), th, v1));
            f.push(Triangle::new(a, b, c));
            f.push(Triangle::new(a, c, d));
        }
    }
    f
}

/// The D-flat's two closed ring chains, at stations -3 and 3.
fn dflat_pair() -> Vec<Vec<Point3>> {
    let nth = 64usize;
    let r = |th: f64| if th.cos() >= 0.8 { 8.0 / th.cos() } else { 10.0 };
    let ring = |v: f64| {
        (0..=nth)
            .map(|i| {
                let th = TAU * (i % nth) as f64 / nth as f64;
                gp(r(th), th, v)
            })
            .collect()
    };
    vec![ring(-3.0), ring(3.0)]
}

#[test]
fn the_grooves_floor_is_reached_by_the_lift_band() {
    // The valley fixture: the chains ride the groove's rims, so the
    // blend's carried radius chords over the floor - the ball used to
    // ride the rim height a whole ball radius above the floor and
    // leave it as rest. The radial drop's touch at each station's own
    // (v, th) seeds the push-out, the ball descends, and every cut
    // station rests on the part.
    let facets = groove(N_CIRC, TURNS, 0.0);
    let chains = rim_pair(N_CIRC, TURNS, 0.0);
    let tool = ball(2.0);
    let path = rotary_flow(
        &chains,
        &facets,
        &stated_axis(),
        &params(&tool, Some(0.9)),
        &AxisControl::default(),
    )
    .unwrap();
    no_gouge(&path, &facets, 1.0);
    touches(&path, &facets, 1.0, 14.0);
    assert!(
        path.notes.iter().any(|n| n.contains("flow passes")),
        "the notes do not state the band: {:?}",
        path.notes
    );
}

#[test]
fn the_grooves_floor_is_reached_by_the_spiral_band() {
    // The same valley on the spiral link: the seam ramp rides the same
    // blend reads, seeded the same way, and the swept-ball guard
    // proves the whole program.
    let facets = groove(N_CIRC, TURNS, 0.0);
    let chains = rim_pair(N_CIRC, TURNS, 0.0);
    let tool = ball(2.0);
    let mut q = params(&tool, Some(0.9));
    q.link_style = camcraft_motion::multiaxis::RotaryLinkStyle::Spiral;
    let path = rotary_flow(&chains, &facets, &stated_axis(), &q, &AxisControl::default()).unwrap();
    no_gouge(&path, &facets, 1.0);
    no_swept_gouge(&path, &facets, 1.0);
    touches(&path, &facets, 1.0, 14.0);
}

#[test]
fn the_ovals_valley_is_reached_by_the_lift_band() {
    // The oval: the two guide arcs chord the concave profile, and the
    // chord's carried radius floats up to ~2.7 mm over the valley
    // floor - far past the 0.75 mm ball's reach. The seed descends the
    // ball to the true contact at each station's own azimuth.
    let facets = oval_strip();
    let chains = oval_arcs();
    let tool = ball(1.5);
    let path = rotary_flow(
        &chains,
        &facets,
        &stated_axis(),
        &params(&tool, Some(1.0)),
        &AxisControl::default(),
    )
    .unwrap();
    no_gouge(&path, &facets, 0.75);
    touches(&path, &facets, 0.75, 14.0);
}

#[test]
fn the_ovals_valley_is_reached_by_the_spiral_band() {
    let facets = oval_strip();
    let chains = oval_arcs();
    let tool = ball(1.5);
    let mut q = params(&tool, Some(1.0));
    q.link_style = camcraft_motion::multiaxis::RotaryLinkStyle::Spiral;
    let path = rotary_flow(&chains, &facets, &stated_axis(), &q, &AxisControl::default()).unwrap();
    no_gouge(&path, &facets, 0.75);
    no_swept_gouge(&path, &facets, 0.75);
    touches(&path, &facets, 0.75, 14.0);
}

#[test]
fn the_dflat_band_crosses_the_flat_and_rests_everywhere() {
    // The D-flat: the band's blend carries the profile's own radius
    // (the two rings read the same one), so the carried seed stands -
    // and the flat's true radius is read at the flat's own azimuths by
    // the push-out, the seam included.
    let facets = dflat_tube();
    let chains = dflat_pair();
    let tool = ball(2.0);
    let path = rotary_flow(
        &chains,
        &facets,
        &stated_axis(),
        &params(&tool, Some(0.9)),
        &AxisControl::default(),
    )
    .unwrap();
    no_gouge(&path, &facets, 1.0);
    touches(&path, &facets, 1.0, 14.0);
}

#[test]
fn the_dflat_band_rests_everywhere_on_the_spiral_link() {
    let facets = dflat_tube();
    let chains = dflat_pair();
    let tool = ball(2.0);
    let mut q = params(&tool, Some(0.9));
    q.link_style = camcraft_motion::multiaxis::RotaryLinkStyle::Spiral;
    let path = rotary_flow(&chains, &facets, &stated_axis(), &q, &AxisControl::default()).unwrap();
    no_gouge(&path, &facets, 1.0);
    no_swept_gouge(&path, &facets, 1.0);
    touches(&path, &facets, 1.0, 14.0);
}
