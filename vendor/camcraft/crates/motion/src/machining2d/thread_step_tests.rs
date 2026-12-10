//! #6125: `resolve_thread_steps` on a hand-made counterbored hole - the
//! narrow bore's top read from the model, and a model with a vertex that
//! is not a finite number refused by name.

use super::*;
use crate::cl::ThreadHand;
use crate::geo2d::Point2;
use crate::machining2d::{ThreadHole, ThreadParams, ThreadPasses};

/// M8 x 1.25's minor radius.
const R: f64 = 3.3235;

/// A counterbored hole about the origin, walls only: the minor bore from
/// z 4 to 15, the step floor at 15 and a Ø13 counterbore to the top at 20.
fn counterbore() -> Vec<Triangle> {
    let n = 48;
    let at = |r: f64, k: usize, z: f64| {
        let a = std::f64::consts::TAU * (k % n) as f64 / n as f64;
        Point3::new(r * a.cos(), r * a.sin(), z)
    };
    let mut f = Vec::new();
    for (r0, z0, r1, z1) in [(6.5, 20.0, 6.5, 15.0), (6.5, 15.0, R, 15.0), (R, 15.0, R, 4.0)] {
        for k in 0..n {
            f.push(Triangle::new(at(r1, k + 1, z1), at(r1, k, z1), at(r0, k, z0)));
            f.push(Triangle::new(at(r1, k + 1, z1), at(r0, k, z0), at(r0, k + 1, z0)));
        }
    }
    f
}

fn plan() -> ThreadParams {
    ThreadParams {
        through_run: None,
        holes: vec![ThreadHole { xy: Point2::new(0.0, 0.0), radius: R, top_z: 20.0, floor_z: 8.0, stepped: true, through: false }],
        pitch: 1.25,
        tool_diameter: 6.0,
        rows: 10,
        infeed: 0.25,
        external: false,
        hand: ThreadHand::Right,
        climb: true,
        passes: ThreadPasses::default(),
        clearance_z: 30.0,
        r_z: None,
        retract_z: None,
        feed: 300.0,
        plunge_feed: 150.0,
    }
}

#[test]
fn the_thread_starts_at_the_step_floor() {
    let mut p = plan();
    resolve_thread_steps(&counterbore(), &mut p).expect("a thread below the step");
    assert!((p.holes[0].top_z - 15.0).abs() < 1e-9, "{}", p.holes[0].top_z);
    assert!(!p.holes[0].stepped);
}

#[test]
fn a_vertex_that_is_no_number_is_refused_by_name() {
    // One facet in the counterbore's span with a NaN, then an infinite,
    // corner: nothing is read past it, so nothing is assumed.
    for bad in [f64::NAN, f64::INFINITY] {
        let mut f = counterbore();
        f.push(Triangle::new(Point3::new(3.6, 0.0, 17.0), Point3::new(3.6, 0.5, 17.0), Point3::new(bad, 0.2, 17.5)));
        let mut p = plan();
        let e = resolve_thread_steps(&f, &mut p).expect_err("refused").to_string();
        assert!(e.contains("not a finite number"), "{bad}: {e}");
        assert!(p.holes[0].stepped, "{bad}: the hole is left as it was");
    }
}
