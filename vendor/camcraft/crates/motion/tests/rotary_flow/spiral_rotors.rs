//! The continuous spiral on the ROTORS that lie down: an X-axis rotor
//! rides its arcs in YZ, a Y-axis rotor in XZ - and an XZ plane's
//! center words are `(x, z)` while its right-handed `(u, v)` frame
//! reads `(z, x)`, so the fit must convert the stated origin through
//! `ArcPlane::center_uv`, never hand-swap it. The pins: an asymmetric
//! Y-axis origin still reads one constant radius about its own center
//! (the arcs exist), a posed vertical arc never spans a Z extremum
//! (the split vertex carries the pose that station holds, and the
//! swept pin reads it), and a tilted axis control - lead or lag - keeps
//! every station a straight chord, the fitted circle being a
//! pure-radial law.
//!
//! Gate map: covers camcraft_motion::multiaxis (rotary_flow_spiral,
//! rotary_flow_helix, rotary_flow_emit) on this crate's own fixtures.

use camcraft_motion::cl::{ArcPlane, MoveKind, Toolpath};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::multiaxis::axis::Axis;
use camcraft_motion::multiaxis::{AxisControl, RotaryLinkStyle, rotary_flow};

use crate::fixture::*;

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// A cylinder's wall about the X axis through `origin`: `n` side quads
/// with stations `v0..v1` along X. An open channel by design - the
/// kernel reads facets as the gouge oracle, never as a wrap.
fn cylinder_x(origin: Point3, n: usize, r: f64, v0: f64, v1: f64) -> Vec<Triangle> {
    let pt = |th: f64, x: f64| {
        p(
            x,
            origin.y + r * th.cos(),
            origin.z + r * th.sin(),
        )
    };
    let mut t = Vec::with_capacity(2 * n);
    for j in 0..n {
        let (t0, t1) = (TAU * j as f64 / n as f64, TAU * (j + 1) as f64 / n as f64);
        let (a0, a1) = (pt(t0, v0), pt(t1, v0));
        let (b0, b1) = (pt(t0, v1), pt(t1, v1));
        t.push(Triangle::new(a0, a1, b1));
        t.push(Triangle::new(a0, b1, b0));
    }
    t
}

/// A closed ring of `n` corners at radius `r` about the X axis
/// `origin`, at station `v` (the closing span carried).
fn ring_x(origin: Point3, n: usize, r: f64, v: f64) -> Vec<Point3> {
    (0..=n)
        .map(|k| {
            let th = TAU * (k % n) as f64 / n as f64;
            p(v, origin.y + r * th.cos(), origin.z + r * th.sin())
        })
        .collect()
}

/// A cylinder's wall about the Y axis through `origin`.
fn cylinder_y(origin: Point3, n: usize, r: f64, v0: f64, v1: f64) -> Vec<Triangle> {
    let pt = |th: f64, y: f64| {
        p(
            origin.x + r * th.cos(),
            y,
            origin.z + r * th.sin(),
        )
    };
    let mut t = Vec::with_capacity(2 * n);
    for j in 0..n {
        let (t0, t1) = (TAU * j as f64 / n as f64, TAU * (j + 1) as f64 / n as f64);
        let (a0, a1) = (pt(t0, v0), pt(t1, v0));
        let (b0, b1) = (pt(t0, v1), pt(t1, v1));
        t.push(Triangle::new(a0, a1, b1));
        t.push(Triangle::new(a0, b1, b0));
    }
    t
}

/// A closed ring of `n` corners at radius `r` about the Y axis
/// `origin`, at station `v`.
fn ring_y(origin: Point3, n: usize, r: f64, v: f64) -> Vec<Point3> {
    (0..=n)
        .map(|k| {
            let th = TAU * (k % n) as f64 / n as f64;
            p(origin.x + r * th.cos(), v, origin.z + r * th.sin())
        })
        .collect()
}

/// A cylinder's wall about the world Z axis through the origin.
fn cylinder_z(n: usize, r: f64, z0: f64, z1: f64) -> Vec<Triangle> {
    let pt = |th: f64, z: f64| p(r * th.cos(), r * th.sin(), z);
    let mut t = Vec::with_capacity(2 * n);
    for j in 0..n {
        let (t0, t1) = (TAU * j as f64 / n as f64, TAU * (j + 1) as f64 / n as f64);
        let (a0, a1) = (pt(t0, z0), pt(t1, z0));
        let (b0, b1) = (pt(t0, z1), pt(t1, z1));
        t.push(Triangle::new(a0, a1, b1));
        t.push(Triangle::new(a0, b1, b0));
    }
    t
}

fn axis_x(origin: Point3) -> Axis {
    Axis { origin, dir: p(1.0, 0.0, 0.0) }
}

fn axis_y(origin: Point3) -> Axis {
    Axis { origin, dir: p(0.0, 1.0, 0.0) }
}

/// The retraction-count minimum of a one-band spiral: one plunge in,
/// two rapids (the opening pose and the exit).
fn retraction_counts(path: &Toolpath) -> (usize, usize) {
    let plunges = path
        .moves
        .iter()
        .filter(|m| m.kind == MoveKind::Plunge)
        .count();
    let rapids = path.moves.iter().filter(|m| m.kind == MoveKind::Rapid).count();
    (plunges, rapids)
}

#[test]
fn the_y_axis_rotor_s_xz_arcs_read_their_own_center() {
    // The review's own numbers: a Y-axis rotor stated at origin
    // (10, 0, 0), wall R 10, ball centers riding R 13. An XZ center's
    // words are (x, z) = (10, 0) but the (u, v) frame reads (z, x): a
    // hand swap read the words as the frame and measured
    // hypot(z - 10, x - 0) - 20 mm at the seam, 10 at the quarter
    // turn - so nearly every run broke and the wind stayed chords.
    // The center_uv read keeps one radius and the revolution part's
    // helix rides its arcs.
    let origin = p(10.0, 0.0, 0.0);
    let facets = cylinder_y(origin, 180, 10.0, 0.0, 20.0);
    let chains = vec![
        ring_y(origin, 180, 10.0, 0.0),
        ring_y(origin, 180, 10.0, 20.0),
    ];
    let tool = ball(6.0);
    let mut q = params(&tool, Some(2.0));
    q.clearance = 20.0;
    q.link_style = RotaryLinkStyle::Spiral;
    let path = rotary_flow(&chains, &facets, &axis_y(origin), &q, &AxisControl::default())
        .expect("the Y-axis rotor's full band spirals");
    no_gouge(&path, &facets, 3.0);
    no_swept_gouge(&path, &facets, 3.0);
    let (plunges, rapids) = retraction_counts(&path);
    assert_eq!(plunges, 1, "the spiral re-entered the band: {:?}", path.notes);
    assert_eq!(rapids, 2, "the spiral indexed mid-pass: {:?}", path.notes);
    let arcs: Vec<_> = path
        .moves
        .iter()
        .filter(|m| m.kind == MoveKind::Feed)
        .filter_map(|m| m.arc.as_ref())
        .collect();
    assert!(
        !arcs.is_empty(),
        "the Y-axis rotor's helix rode no arcs - the center read broke the runs: {:?}",
        path.notes
    );
    assert!(
        arcs.iter().all(|a| a.plane == ArcPlane::Xz),
        "an arc left the XZ plane"
    );
    // Every arc reads one radius about the stated origin - the tips
    // ride the wall circle the ball center circle mirrors.
    for m in path.moves.iter().filter(|m| m.arc.is_some()) {
        let arc = m.arc.as_ref().expect("the arc");
        let (radius, sweep) = arc.radius_sweep(m.from, m.to);
        assert!(
            (radius - 10.0).abs() < 0.05 && sweep > 0.0,
            "an arc read radius {radius:.4}, sweep {sweep:.4} - not the wall's own circle"
        );
    }
}

#[test]
fn the_x_axis_rotor_s_arcs_split_at_the_z_extremum_and_hold_their_pose() {
    // An X-axis rotor rides its arcs in YZ, where Z is the circle's
    // own v: a full wind crosses the top and the bottom of the circle,
    // and a posed arc through its own Z extremum is no longer one
    // G2/G3-with-Z - the builder's split stamped the run's end pose on
    // the extremum vertex, a pose that station never held, and the
    // vertex's ball center dipped inside the ball-center cylinder.
    // The emission splits first, every piece carrying the poses of
    // its own two ends, so no arc spans an extremum and the swept pin
    // reads the vertex's own pose.
    let origin = p(0.0, 2.0, 3.0);
    let facets = cylinder_x(origin, 180, 10.0, 0.0, 20.0);
    let chains = vec![
        ring_x(origin, 180, 10.0, 0.0),
        ring_x(origin, 180, 10.0, 20.0),
    ];
    let tool = ball(6.0);
    let mut q = params(&tool, Some(2.0));
    q.clearance = 20.0;
    q.link_style = RotaryLinkStyle::Spiral;
    let path = rotary_flow(&chains, &facets, &axis_x(origin), &q, &AxisControl::default())
        .expect("the X-axis rotor's full band spirals");
    no_gouge(&path, &facets, 3.0);
    // The swept pin reads every chord's own interpolated poses - the
    // split vertex's own pose included.
    no_swept_gouge(&path, &facets, 3.0);
    let (plunges, rapids) = retraction_counts(&path);
    assert_eq!(plunges, 1, "the spiral re-entered the band: {:?}", path.notes);
    assert_eq!(rapids, 2, "the spiral indexed mid-pass: {:?}", path.notes);
    // Every vertical arc is Z-monotone: none turns past the top or
    // the bottom of its circle inside its own sweep.
    let mut arcs = 0usize;
    for m in &path.moves {
        let Some(arc) = m.arc.as_ref() else {
            continue;
        };
        if arc.plane.is_xy() {
            continue;
        }
        arcs += 1;
        let mid = arc
            .point_at(m.from, m.to, 0.5)
            .expect("the arc states its own midpoint");
        let (z0, z1, zm) = (m.from.z, m.to.z, mid.z);
        assert!(
            zm >= z0.min(z1) - 1e-9 && zm <= z0.max(z1) + 1e-9,
            "an arc turned past its Z extremum: z {z0:.4} -> {zm:.4} -> {z1:.4}"
        );
        assert!(
            arc.plane == ArcPlane::Yz,
            "an X-axis rotor's arc left the YZ plane"
        );
    }
    assert!(
        arcs > 0,
        "the X-axis rotor's helix rode no arcs at all: {:?}",
        path.notes
    );
}

#[test]
fn a_tilted_control_keeps_the_spiral_s_stations_chords() {
    // A lean law with lead turns every pose off the radial, so the
    // tips leave the circle the fit read: the fitted center no longer
    // carries the ball centers it was fitted on (the review's read:
    // the plunge's pure-radial 10.000 against the first tilted arc's
    // 10.233 about the stated center). Arcs ride only the pure-radial
    // wind; the tilted control keeps every station its own straight
    // chord, and the path still proves. The lead is small because the
    // kernel's own opening law hands the plunge over on the pure
    // radial (a descent parallel to the normal cannot lean - tilt.rs's
    // own degenerate frame), so the plunge-to-feed pose jump caps the
    // tilt the guard can prove across that first chord; the pin's law
    // - no arcs under tilt - holds at any lead.
    let facets = cylinder_z(180, 10.0, 0.0, 20.0);
    let chains = vec![
        ring(180, 10.0, 0.0),
        ring(180, 10.0, 20.0),
    ];
    let tool = ball(6.0);
    let mut q = params(&tool, Some(2.0));
    q.clearance = 20.0;
    q.link_style = RotaryLinkStyle::Spiral;
    let c = AxisControl {
        lead_deg: 2.0,
        ..AxisControl::default()
    };
    let path = rotary_flow(&chains, &facets, &stated_axis(), &q, &c)
        .expect("the tilted spiral plans");
    no_gouge(&path, &facets, 3.0);
    no_swept_gouge(&path, &facets, 3.0);
    let arcs = path
        .moves
        .iter()
        .filter(|m| m.arc.is_some())
        .count();
    assert_eq!(
        arcs, 0,
        "a tilted control posted {} fitted arcs - the fitted circle is a pure-radial law: {:?}",
        arcs, path.notes
    );
    let (plunges, rapids) = retraction_counts(&path);
    assert_eq!(plunges, 1, "the spiral re-entered the band: {:?}", path.notes);
    assert_eq!(rapids, 2, "the spiral indexed mid-pass: {:?}", path.notes);
}
