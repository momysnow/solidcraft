//! The centre punch's laws (#4587): which contours are circles, which
//! circles the diameter band takes, where the marks stand, and each
//! refusal by name.
//!
//! Provenance: our own tests over our own fixtures.

use super::*;
use crate::cl::MoveKind;

fn circle(cx: f64, cy: f64, d: f64, n: usize) -> Loop {
    let pts = (0..n)
        .map(|k| {
            let a = std::f64::consts::TAU * k as f64 / n as f64;
            Point2::new(cx + 0.5 * d * a.cos(), cy + 0.5 * d * a.sin())
        })
        .collect();
    Loop::new(pts).unwrap()
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).unwrap()
}

fn params() -> PunchParams {
    PunchParams { min_diameter: 3.0, max_diameter: 12.0, dwell: 0.25, head: false, kerf: 1.5, clearance_z: 10.0, mark_z: 0.0 }
}

/// The marked points of a path, in order.
fn marks(path: &Toolpath) -> Vec<(f64, f64)> {
    let set = path.plasma.as_ref().and_then(|p| p.marks.as_ref()).expect("the mark set");
    set.at.iter().map(|&i| (path.moves[i].to.x, path.moves[i].to.y)).collect()
}

#[test]
fn a_sampled_circle_is_read_with_its_centre_and_diameter() {
    let c = circle_of(&circle(40.0, -25.0, 8.0, 48)).expect("a circle");
    assert!((c.centre.x - 40.0).abs() < 1e-6 && (c.centre.y + 25.0).abs() < 1e-6, "{c:?}");
    assert!((c.diameter - 8.0).abs() < 1e-6, "{c:?}");
    assert!(circle_of(&rect(0.0, 0.0, 10.0, 10.0)).is_none(), "a square is not a circle");
    assert!(circle_of(&circle(0.0, 0.0, 8.0, 6)).is_none(), "a hexagon is not a circle");
    // A D shape: every vertex lies on the circle, but one edge is a chord.
    let d: Vec<Point2> = circle(0.0, 0.0, 8.0, 48).points().iter().copied().filter(|p| p.x <= 2.0).collect();
    assert!(circle_of(&Loop::new(d).unwrap()).is_none(), "a D shape is not a circle");
}

#[test]
fn only_circles_inside_the_diameter_band_are_marked() {
    let loops = [
        rect(0.0, 0.0, 200.0, 100.0),
        circle(20.0, 20.0, 6.0, 48),
        circle(60.0, 20.0, 2.0, 32),
        circle(100.0, 50.0, 12.0, 64),
        circle(150.0, 50.0, 30.0, 96),
    ];
    let path = center_punch(&loops, &params()).unwrap();
    assert_eq!(marks(&path), vec![(20.0, 20.0), (100.0, 50.0)], "6 mm and 12 mm are in 3..12; 2 mm and 30 mm are not");
    let rec = path.plasma.as_ref().expect("record");
    assert!(rec.torches.is_empty(), "a mark is not a cut");
    assert!(rec.is_sane(&path.moves));
    assert!(path.moves.iter().all(|m| m.kind == MoveKind::Rapid), "a marking path feeds nowhere");
    let note = path.notes.join("\n");
    assert!(note.contains("2 mark(s)") && note.contains("2 circle(s) outside the band") && note.contains("1 contour(s) that are not circles"), "{note}");
}

#[test]
fn the_marks_run_nearest_first_from_the_lowest_left() {
    let loops = [circle(90.0, 10.0, 6.0, 48), circle(10.0, 10.0, 6.0, 48), circle(50.0, 12.0, 6.0, 48)];
    let path = center_punch(&loops, &params()).unwrap();
    assert_eq!(marks(&path), vec![(10.0, 10.0), (50.0, 12.0), (90.0, 10.0)]);
}

#[test]
fn concentric_circles_take_one_mark() {
    let loops = [circle(10.0, 10.0, 6.0, 48), circle(10.0, 10.0, 10.0, 64)];
    assert_eq!(marks(&center_punch(&loops, &params()).unwrap()), vec![(10.0, 10.0)]);
}

#[test]
fn the_marking_head_and_the_dwell_ride_the_record() {
    let p = PunchParams { head: true, dwell: 0.4, ..params() };
    let path = center_punch(&[circle(10.0, 10.0, 6.0, 48)], &p).unwrap();
    let set = path.plasma.as_ref().and_then(|r| r.marks.as_ref()).expect("marks");
    assert!(set.head && set.dwell == 0.4);
    let text = crate::cl::text::to_text(&path).unwrap();
    assert!(text.contains("; PLASMA KERF1500 AUTOFEED MARK400 HEAD") && text.contains("\n; MARK\n"), "{text}");
    assert_eq!(crate::cl::text::from_text(&text).unwrap().plasma, path.plasma, "the marks read back");
}

#[test]
fn bad_numbers_and_an_empty_band_are_refused_by_name() {
    let one = [circle(10.0, 10.0, 6.0, 48)];
    for (p, want) in [
        (PunchParams { dwell: 0.0, ..params() }, "the dwell must be"),
        (PunchParams { dwell: -1.0, ..params() }, "the dwell must be"),
        (PunchParams { dwell: f64::NAN, ..params() }, "the dwell must be"),
        (PunchParams { dwell: 61.0, ..params() }, "the dwell must be"),
        (PunchParams { min_diameter: 12.0, max_diameter: 3.0, ..params() }, "the minimum diameter (12.000) is above the maximum (3.000)"),
        (PunchParams { max_diameter: 0.0, min_diameter: 0.0, ..params() }, "the maximum diameter must be above zero"),
        (PunchParams { min_diameter: -1.0, ..params() }, "the minimum diameter must be zero or more"),
        (PunchParams { kerf: 0.0, ..params() }, "the kerf width"),
        (PunchParams { clearance_z: 0.0, ..params() }, "the clearance height"),
    ] {
        let why = center_punch(&one, &p).unwrap_err().to_string();
        assert!(why.contains("center punch") && why.contains(want), "{want}: {why}");
    }
    let why = center_punch(&[circle(10.0, 10.0, 20.0, 64), rect(0.0, 0.0, 5.0, 5.0)], &params()).unwrap_err().to_string();
    assert!(why.contains("no circle with a diameter in 3.000..12.000 mm") && why.contains("20.000"), "{why}");
    let why = center_punch(&[], &params()).unwrap_err().to_string();
    assert!(why.contains("no contour"), "{why}");
}
