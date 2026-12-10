//! Unit tests of the feed-per-tooth diameter scale (#4605): `fz_scale` is continuous and
//! monotone in the cutter diameter, keeps the old factors at the old band edges, and is never
//! above the old banded value, so no suggestion gets more aggressive.
//!
//! Gate map (#4605): covers camcraft_tools::cutting.

use crate::cutting::fz_scale;

/// The five bands that `fz_scale` used before #4605, kept here as the bound that the new
/// factor must never exceed.
fn old_bands(d: f64) -> f64 {
    if d <= 3.0 {
        0.25
    } else if d <= 6.0 {
        0.5
    } else if d <= 12.0 {
        1.0
    } else if d <= 20.0 {
        1.4
    } else {
        1.8
    }
}

fn grid() -> impl Iterator<Item = f64> {
    (1..=5000).map(|i| f64::from(i) * 0.01)
}

#[test]
fn never_above_the_old_bands() {
    for d in grid() {
        assert!(fz_scale(d) <= old_bands(d) + 1e-12, "d {d}: {} > {}", fz_scale(d), old_bands(d));
    }
}

#[test]
fn keeps_the_old_factors_at_the_band_edges_and_the_10_mm_reference() {
    for (d, want) in [(3.0, 0.25), (6.0, 0.5), (10.0, 1.0), (11.0, 1.0), (12.0, 1.0), (20.0, 1.4), (32.0, 1.8), (50.0, 1.8)] {
        assert!((fz_scale(d) - want).abs() < 1e-12, "d {d}: {}", fz_scale(d));
    }
}

#[test]
fn is_continuous_at_every_knot() {
    for e in [3.0, 6.0, 10.0, 12.0, 20.0, 32.0] {
        let (lo, hi) = (fz_scale(e - 1e-9), fz_scale(e + 1e-9));
        assert!((hi - lo).abs() < 1e-6, "jump at {e}: {lo} -> {hi}");
    }
}

#[test]
fn rises_monotonically_with_diameter() {
    let mut prev = 0.0;
    for d in grid() {
        let f = fz_scale(d);
        assert!(f >= prev - 1e-12, "falls at {d}: {prev} -> {f}");
        prev = f;
    }
}

/// A 1/4-inch cutter: 0.5 + (6.35 − 6) / (10 − 6) × (1.0 − 0.5) = 0.543 75, not the 1.0 of
/// the old band above 6 mm. Below 3 mm the factor falls in proportion: 1 mm gives 0.25 / 3.
/// The table's own 10 mm reference keeps 1.0 up to 12 mm.
#[test]
fn hand_values_between_the_knots() {
    assert!((fz_scale(6.35) - (0.5 + 0.35 / 4.0 * 0.5)).abs() < 1e-12, "{}", fz_scale(6.35));
    assert!((fz_scale(8.0) - 0.75).abs() < 1e-12, "{}", fz_scale(8.0));
    assert!((fz_scale(1.0) - 0.25 / 3.0).abs() < 1e-12, "{}", fz_scale(1.0));
    assert!((fz_scale(16.0) - (1.0 + 4.0 / 8.0 * 0.4)).abs() < 1e-12, "{}", fz_scale(16.0));
    assert!((fz_scale(26.0) - (1.4 + 6.0 / 12.0 * 0.4)).abs() < 1e-12, "{}", fz_scale(26.0));
}

#[test]
fn no_diameter_gives_no_chip_load() {
    for d in [0.0, -3.0, f64::NAN, f64::NEG_INFINITY, f64::INFINITY] {
        assert_eq!(fz_scale(d), 0.0, "d {d}");
    }
}
