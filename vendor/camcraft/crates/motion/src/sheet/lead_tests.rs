//! Lead room-test laws (#5450): a lead's room test is exact chord by
//! chord, so a thin neighbour between two of its samples is never
//! missed, whatever the kerf.
//!
//! Provenance: our own tests over our own fixtures.

use super::lead::{clear, lead, LeadAsk, LeadStyle, LEAD_TRIES};
use crate::geo2d::{Loop, Point2, Region};

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).unwrap()
}

/// A 10 mm lead-out from the origin; the cut runs along +Y, the waste is on +X.
fn ask(style: LeadStyle) -> LeadAsk {
    LeadAsk { s: Point2::new(0.0, 0.0), t: Point2::new(0.0, 1.0), n: Point2::new(1.0, 0.0), len: 10.0, style, entry: false }
}

fn run(style: LeadStyle, forbidden: &Region) -> (Option<(Point2, usize)>, Vec<String>) {
    let mut notes = Vec::new();
    let got = lead(ask(style), Some(forbidden), LEAD_TRIES, &mut notes, ("waterjet", "contour C0"));
    (got.map(|(far, pieces)| (far, pieces.len())), notes)
}

#[test]
fn a_straight_lead_over_a_thin_neighbour_between_its_samples_is_refused() {
    // A 0.14 mm strip at X 0.63..0.77 crosses the 10, 5, 2.5 and 1.25 mm
    // tries. Eight samples for each try would miss it.
    let thin = Region::new(vec![rect(0.63, -0.5, 0.77, 0.5)]).unwrap();
    let (got, notes) = run(LeadStyle::Perpendicular, &thin);
    assert_eq!(got, None, "the lead must not pass over the strip; notes: {notes:?}");
}

#[test]
fn a_straight_lead_beside_a_thin_neighbour_keeps_its_full_length() {
    let beside = Region::new(vec![rect(0.63, 2.0, 0.77, 3.0)]).unwrap();
    let (got, notes) = run(LeadStyle::Perpendicular, &beside);
    assert_eq!(got, Some((Point2::new(10.0, 0.0), 1)));
    assert!(notes.is_empty(), "{notes:?}");
}

#[test]
fn an_arc_lead_over_a_thin_neighbour_between_its_samples_is_shortened_by_name() {
    // A 0.04 mm square at the middle of chord 8 of 16 holds no sample
    // point. The chords themselves must find it.
    let r = 2.0 * 10.0 / std::f64::consts::PI;
    let at = |k: f64| {
        let t = std::f64::consts::PI - (std::f64::consts::FRAC_PI_2) * k / 16.0;
        Point2::new(r + r * t.cos(), r * t.sin())
    };
    let (a, b) = (at(8.0), at(9.0));
    let (mx, my) = ((a.x + b.x) / 2.0, (a.y + b.y) / 2.0);
    let thin = Region::new(vec![rect(mx - 0.02, my - 0.02, mx + 0.02, my + 0.02)]).unwrap();
    let (got, notes) = run(LeadStyle::Arc, &thin);
    assert!(got.is_some(), "a shorter arc has room: {notes:?}");
    assert!(notes.iter().any(|n| n.contains("shortened")), "the long arc must be refused first: {notes:?}");
}

#[test]
fn clear_tests_a_polyline_chord_by_chord() {
    let thin = Region::new(vec![rect(0.63, -0.5, 0.77, 0.5)]).unwrap();
    let across = [Point2::new(0.0, 0.0), Point2::new(1.25, 0.0)];
    assert!(!clear(Some(&thin), &across), "a chord across the strip is not clear");
    let beside = [Point2::new(0.0, 1.0), Point2::new(1.25, 1.0)];
    assert!(clear(Some(&thin), &beside));
    assert!(clear(None, &across));
    assert!(clear(Some(&thin), &[]));
}

#[test]
fn a_long_arc_lead_is_tested_within_the_fit_tolerance() {
    // 16 chords of a 40 mm lead stand 0.031 mm inside its arc. A 0.016 mm
    // square on the arc, over the middle of chord 8, is outside those chords.
    let r = 2.0 * 40.0 / std::f64::consts::PI;
    let t = std::f64::consts::PI - std::f64::consts::FRAC_PI_2 * 8.5 / 16.0;
    let (x, y) = (r + (r - 0.006) * t.cos(), (r - 0.006) * t.sin());
    let thin = Region::new(vec![rect(x - 0.008, y - 0.008, x + 0.008, y + 0.008)]).unwrap();
    let mut notes = Vec::new();
    let long = LeadAsk { len: 40.0, ..ask(LeadStyle::Arc) };
    let got = lead(long, Some(&thin), LEAD_TRIES, &mut notes, ("waterjet", "contour C0"));
    assert!(got.is_some(), "a shorter arc has room: {notes:?}");
    assert!(notes.iter().any(|n| n.contains("shortened")), "the long arc must be refused first: {notes:?}");
}

#[test]
fn a_non_finite_point_is_never_clear_with_no_neighbour() {
    assert!(!clear(None, &[Point2::new(0.0, 0.0), Point2::new(f64::INFINITY, 0.0)]));
    assert!(!clear(None, &[Point2::new(f64::NAN, 0.0)]));
}
