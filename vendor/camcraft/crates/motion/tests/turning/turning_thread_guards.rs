//! #4799 (#4707): turning thread kernel non-finite input guards.
//! Every non-finite parameter (`NaN`, `+inf`, `-inf`) must return `Err`
//! rather than emit a `NaN` toolpath as `Ok`.
//!
//! Gate map (M4.4): covers camcraft_motion::turning (thread kernel guards).
//! Lane shape (M4.4): all tests here run in seconds.
//! Provenance: our own revolved-thread bar fixture (shared shape with
//! `turning_thread`), no vendor material consulted.

use camcraft_motion::cl::ThreadHand;
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::turning::{thread, ThreadParams};

const TAU: f64 = std::f64::consts::TAU;
const MAJOR: f64 = 6.0;
const PITCH: f64 = 2.0;
const DEPTH: f64 = 1.2;

fn threaded() -> Vec<Triangle> {
    let half = DEPTH * (30.0_f64).to_radians().tan();
    let root = MAJOR - DEPTH;
    let mut m = vec![(0.0, -16.0), (MAJOR, -16.0), (MAJOR, 8.0 - half)];
    let mut c = 8.0;
    while c <= 14.0 + 1e-9 {
        m.push((root, c));
        m.push((MAJOR, c + half));
        if c + PITCH <= 14.0 + 1e-9 {
            m.push((MAJOR, c + PITCH - half));
        }
        c += PITCH;
    }
    m.extend([(MAJOR, 14.0 + half), (MAJOR, 40.0), (0.0, 40.0)]);
    let v = |j: usize, r: f64, z: f64| {
        let th = TAU * j as f64 / 16.0;
        Point3::new(r * th.cos(), r * th.sin(), z)
    };
    let mut t = Vec::new();
    for seg in m.windows(2) {
        let ((ra, za), (rb, zb)) = (seg[0], seg[1]);
        for j in 0..16 {
            let (a1, a2, b1, b2) = (v(j, ra, za), v(j + 1, ra, za), v(j, rb, zb), v(j + 1, rb, zb));
            if ra <= 1e-12 {
                t.push(Triangle::new(a1, b2, b1));
            } else if rb <= 1e-12 {
                t.push(Triangle::new(a1, a2, b2));
            } else {
                t.push(Triangle::new(a1, a2, b2));
                t.push(Triangle::new(a1, b2, b1));
            }
        }
    }
    t
}

fn th(top_z: f64, bottom_z: f64) -> ThreadParams {
    ThreadParams {
        tolerance: 0.05,
        clearance_z: 24.0,
        top_z,
        bottom_z,
        pitch: PITCH,
        depth: DEPTH,
        infeed: 0.4,
        feed: 0.0,
        plunge_feed: 40.0,
        insert_width: 2.0 * DEPTH * (30.0_f64).to_radians().tan(),
        form_angle: 60.0,
        hand: ThreadHand::Right,
    }
}

#[test]
fn averify_f2_nan_pitch() {
    let mut p = th(14.3, 7.7);
    p.pitch = f64::NAN;
    let e = thread(&threaded(), &p).expect_err("non-finite pitch");
    assert!(format!("{e:?}").contains("pitch"), "{e:?}");
}

#[test]
fn non_finite_thread_params_are_refused() {
    type FieldCase = (&'static str, fn(&mut ThreadParams, f64));
    let bar = threaded();
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let cases: [FieldCase; 11] = [
            ("pitch", |p, v| p.pitch = v),
            ("depth", |p, v| p.depth = v),
            ("infeed", |p, v| p.infeed = v),
            ("feed", |p, v| p.feed = v),
            ("plunge_feed", |p, v| p.plunge_feed = v),
            ("tolerance", |p, v| p.tolerance = v),
            ("clearance_z", |p, v| p.clearance_z = v),
            ("top_z", |p, v| p.top_z = v),
            ("bottom_z", |p, v| p.bottom_z = v),
            ("insert_width", |p, v| p.insert_width = v),
            ("form_angle", |p, v| p.form_angle = v),
        ];
        for (name, set) in cases {
            let mut p = th(14.3, 7.7);
            set(&mut p, bad);
            assert!(
                thread(&bar, &p).is_err(),
                "{name} = {bad} must refuse instead of emitting a non-finite toolpath"
            );
        }
    }
}
