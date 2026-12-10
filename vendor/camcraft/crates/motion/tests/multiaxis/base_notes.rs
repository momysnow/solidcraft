//! #6181: each 5-axis operation keeps the notes of the base plan it
//! poses. The base plan's note is the status line's word for a
//! fallback it took; the 5-axis stamp builds a new path, and that
//! path must still say it. One pin per operation: the base plan is
//! run alone on a fixture that makes it speak, and every one of its
//! notes must stand on the posed path.
//!
//! Gate map (M4.4): covers camcraft_motion::multiaxis (contour5d,
//! parallel5d, flow5d, swarf5d, multiaxis_rough).
//! Provenance: project-internal invariant (cl `Toolpath::notes`); no
//! vendor material.

use camcraft_motion::cl::Toolpath;
use camcraft_motion::finishing3d::{self, Finish3DParams, FinishPattern};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::machining2d::GenError;
use camcraft_motion::machining2d::PocketStrategy;
use camcraft_motion::machining3d::{pocket3d, Entry3D, Pocket3DParams};
use camcraft_motion::multiaxis::{self, AxisControl};

const R: f64 = 3.0;
const TAU: f64 = std::f64::consts::TAU;

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn tri(a: (f64, f64, f64), b: (f64, f64, f64), c: (f64, f64, f64)) -> Triangle {
    Triangle::new(p3(a.0, a.1, a.2), p3(b.0, b.1, b.2), p3(c.0, c.1, c.2))
}

fn finish(top_z: f64, bottom_z: f64) -> Finish3DParams {
    Finish3DParams {
        gap_link: finishing3d::GapLink::Jump,
        pattern: FinishPattern::Waterline,
        stepover: None,
        tool_diameter: 2.0 * R,
        tolerance: 0.05,
        chord_tolerance: None,
        clearance_z: 30.0,
        retract_z: None,
        top_z,
        bottom_z,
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

fn control() -> AxisControl {
    AxisControl {
        lead_deg: 15.0,
        lag_deg: 0.0,
        max_tilt_deg: Some(60.0),
    }
}

/// A 40 x 30 floor at z = 0 with a 10 x 10 x 4 block on it: shallow
/// ground for a raster, steep walls the rings would cut.
fn floor_and_block() -> Vec<Triangle> {
    let mut f = vec![
        tri((0.0, 0.0, 0.0), (40.0, 0.0, 0.0), (40.0, 30.0, 0.0)),
        tri((0.0, 0.0, 0.0), (40.0, 30.0, 0.0), (0.0, 30.0, 0.0)),
    ];
    let (x0, x1, y0, y1, h) = (15.0, 25.0, 10.0, 20.0, 4.0);
    f.push(tri((x0, y0, h), (x1, y0, h), (x1, y1, h)));
    f.push(tri((x0, y0, h), (x1, y1, h), (x0, y1, h)));
    for ((ax, ay), (bx, by)) in [
        ((x0, y0), (x1, y0)),
        ((x1, y0), (x1, y1)),
        ((x1, y1), (x0, y1)),
        ((x0, y1), (x0, y0)),
    ] {
        f.push(tri((ax, ay, 0.0), (bx, by, 0.0), (bx, by, h)));
        f.push(tri((ax, ay, 0.0), (bx, by, h), (ax, ay, h)));
    }
    f
}

/// A tube about X (ruled along X): the swarf and flow kinds' blade.
fn tube() -> Vec<Triangle> {
    let (n_circ, n_x, radius, x_len) = (32, 8, 12.0, 30.0);
    let v = |j: usize, i: usize| {
        let th = TAU * j as f64 / n_circ as f64;
        p3(
            -x_len + 2.0 * x_len * i as f64 / n_x as f64,
            radius * th.cos(),
            radius * th.sin(),
        )
    };
    let mut t = Vec::new();
    for j in 0..n_circ {
        for i in 0..n_x {
            let (a, b, c, d) = (v(j, i), v(j + 1, i), v(j + 1, i + 1), v(j, i + 1));
            t.push(Triangle::new(a, b, c));
            t.push(Triangle::new(a, c, d));
        }
    }
    t
}

/// The base plan must speak on its fixture (else the pin proves
/// nothing), and every one of its notes must stand on the posed path.
fn assert_carries(op: &str, base: Result<Toolpath, GenError>, posed: Result<Toolpath, GenError>) {
    let base = base.unwrap_or_else(|e| panic!("{op}: the base plan runs on its fixture: {e:?}"));
    let posed =
        posed.unwrap_or_else(|e| panic!("{op}: the 5-axis plan runs on its fixture: {e:?}"));
    assert!(
        !base.notes.is_empty(),
        "{op}: the fixture makes the base plan speak"
    );
    assert!(!posed.moves.is_empty(), "{op}: the posed path cuts");
    for n in &base.notes {
        assert!(
            posed.notes.contains(n),
            "{op}: base note {n:?} missing from the posed notes {:?}",
            posed.notes
        );
    }
}

fn raster(top_z: f64, bottom_z: f64) -> Finish3DParams {
    let mut p = finish(top_z, bottom_z);
    p.pattern = FinishPattern::Parallel;
    p.stepover = Some(4.0);
    p.waterlines = false;
    p
}

#[test]
fn parallel5d_keeps_the_rasters_notes() {
    let (f, p) = (floor_and_block(), raster(5.0, 0.0));
    assert_carries(
        "parallel5d",
        finishing3d::parallel(&f, &p),
        multiaxis::parallel5d(&f, &p, &control(), None),
    );
}

#[test]
fn flow5d_keeps_the_flow_plans_notes() {
    let (f, p) = (floor_and_block(), raster(5.0, 0.0));
    assert_carries(
        "flow5d",
        multiaxis::flow3d(&f, &p),
        multiaxis::flow5d(&f, &p, &control(), None),
    );
}

#[test]
fn contour5d_keeps_the_waterlines_notes() {
    let (t, p) = (tube(), finish(11.0, -11.0));
    assert_carries(
        "contour5d",
        finishing3d::waterline(&t, &p),
        multiaxis::contour5d(&t, &p, &control(), None),
    );
}

#[test]
fn swarf5d_keeps_the_swarf_rasters_notes() {
    let t = tube();
    let p = finish(11.0, -11.0);
    let f = multiaxis::ruling::analyze(&t).expect("the tube is ruled");
    assert_carries(
        "swarf5d",
        finishing3d::swarf(&t, &p, f.ux, f.uy),
        multiaxis::swarf5d(&t, &p, &control()),
    );
}

#[test]
fn multiaxis_rough_keeps_the_pockets_notes() {
    let f = floor_and_block();
    let pp = Pocket3DParams {
        pass_start: Default::default(),
        links: camcraft_motion::links::Links::ROUGH3D,
        tool_diameter: 8.0,
        stepover: 3.0,
        stock_to_leave: 0.0,
        clearance_z: 5.0,
        top_z: 5.0,
        bottom_z: 0.0,
        stepdown: 2.0,
        feed: 500.0,
        plunge_feed: 100.0,
        climb: true,
        strategy: PocketStrategy::Zigzag,
        retract_z: None,
        entry: Entry3D::Ramp,
        helix_radius: 1.0,
        optimal_load: camcraft_motion::load::DEFAULT_OPTIMAL_LOAD,
    };
    let region =
        camcraft_motion::geometry::slice::project(&f, 64).expect("the part has a footprint");
    assert_carries(
        "multiaxis_rough",
        pocket3d(&f, &region, &pp),
        multiaxis::multiaxis_rough(&f, &region, &pp, &control(), None),
    );
}
