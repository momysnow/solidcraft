//! #5787: `is_unit_quat` accepts each output of `normalize_quat`, so a
//! loader can keep a saved rotation's bits, and it refuses a quaternion
//! that needs a re-scale.
//!
//! Provenance: our own inputs (a fixed linear congruential sequence and a
//! yaw grid) checked against IEEE 754 double rounding; no vendor material.

use super::{is_unit_quat, normalize_quat, quat_from_yaw};

fn assert_unit_output(q: [f64; 4]) {
    let a = normalize_quat(q).expect("finite non-zero quaternion");
    assert!(is_unit_quat(a), "the normalised {q:?} -> {a:?} does not read as unit");
}

/// The 3 degree stock of the report: a second re-scale moved it one bit.
#[test]
fn the_reported_rotation_reads_as_unit_and_a_rescale_moves_it() {
    let saved = [0.0, 0.0, 0.026_176_948_307_873_16, 0.999_657_324_975_557_5];
    assert!(is_unit_quat(saved));
    let again = normalize_quat(saved).expect("unit");
    assert_ne!(again.map(f64::to_bits), saved.map(f64::to_bits), "the defect that the loader avoids");
}

#[test]
fn each_normalised_yaw_of_a_fine_grid_reads_as_unit() {
    for i in 0..36_000 {
        assert_unit_output(quat_from_yaw((f64::from(i) / 100.0).to_radians()));
    }
}

#[test]
fn each_normalised_random_quaternion_of_any_scale_reads_as_unit() {
    let mut s: u64 = 0x5787_0000_dead_beef;
    let mut next = || {
        s = s.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        // 53 high bits to [-1, 1).
        ((s >> 11) as f64 / (1u64 << 52) as f64) - 1.0
    };
    for _ in 0..200_000 {
        let scale = 2f64.powf(4.0 * next());
        let q = [next() * scale, next() * scale, next() * scale, next() * scale];
        if q.iter().all(|c| *c == 0.0) {
            continue;
        }
        assert_unit_output(q);
    }
}

#[test]
fn a_quaternion_off_unit_or_not_finite_is_not_unit() {
    assert!(!is_unit_quat([0.0, 0.0, 0.0, 1.0 + 1e-9]));
    assert!(!is_unit_quat([0.0, 0.0, 0.0, 0.0]));
    assert!(!is_unit_quat([2.0, 0.0, 0.0, 0.0]));
    assert!(!is_unit_quat([f64::NAN, 0.0, 0.0, 1.0]));
    assert!(!is_unit_quat([f64::INFINITY, 0.0, 0.0, 1.0]));
}
