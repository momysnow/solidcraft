//! #4687: the station window on a bar lying flat. Stations are the
//! axial coordinates from the axis origin, as Rotary Contour reads
//! them; a window is never ignored. Gate map: covers
//! camcraft_motion::multiaxis::rotary_offset (the laid-bar window).

use super::*;

fn feed_x(path: &camcraft_motion::cl::Toolpath) -> (f64, f64) {
    path.moves
        .iter()
        .filter(|m| m.kind == MoveKind::Feed)
        .map(|m| m.to.x)
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x), hi.max(x)))
}

#[test]
fn a_laid_bar_roughs_only_inside_the_station_window() {
    let got = rotary_offset(&laid_bar(16), &params(14.0, 10.0), &control(0.0, 0.0, None))
        .expect("a window with material roughs");
    let (lo, hi) = feed_x(&got);
    assert!(lo >= 9.0 - 1e-6 && hi <= 15.0 + 1e-6, "feeds left window +- r: {lo}..{hi}");
    assert!(
        got.notes.iter().any(|n| n.contains("height window")),
        "a clipping window says so: {:?}",
        got.notes
    );
}

#[test]
fn a_laid_window_matches_the_standing_window() {
    let stood = rotary_offset(&lathe_bar(16), &params(14.0, 10.0), &control(0.0, 0.0, None)).unwrap();
    let lain = rotary_offset(&laid_bar(16), &params(14.0, 10.0), &control(0.0, 0.0, None)).unwrap();
    let (slo, shi) = stood
        .moves
        .iter()
        .filter(|m| m.kind == MoveKind::Feed)
        .map(|m| m.to.z)
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), z| (lo.min(z), hi.max(z)));
    let (llo, lhi) = feed_x(&lain);
    assert!((slo - llo).abs() < 1e-6 && (shi - lhi).abs() < 1e-6, "{slo}..{shi} vs {llo}..{lhi}");
}

#[test]
fn a_laid_window_that_covers_nothing_refuses_by_name() {
    let e = rotary_offset(&laid_bar(16), &params(48.0, 38.0), &control(0.0, 0.0, None))
        .expect_err("a window past the bar refuses");
    assert!(e.to_string().contains("no station"), "{e}");
}

#[test]
fn a_laid_window_that_covers_the_bar_is_silent_and_not_finite_refuses() {
    let got = rotary_offset(&laid_bar(16), &params(28.0, 0.0), &control(0.0, 0.0, None)).unwrap();
    assert!(got.notes.iter().all(|n| !n.contains("height window")), "{:?}", got.notes);
    let e = rotary_offset(&laid_bar(16), &params(f64::NAN, 0.0), &control(0.0, 0.0, None))
        .expect_err("a NaN window refuses");
    assert!(e.to_string().contains("finite"), "{e}");
}
