//! #4702: an XZ / YZ arc is cut and measured from the true arc in each
//! stock engine. The dexel columns, the envelope scan and the field
//! read such an arc as chords at the engine's coarse tolerance (a
//! quarter of a cell, a quarter of the scan tolerance), so the floor
//! stood a chord sagitta above the arc's true bottom and a gouge of
//! that size was not seen. Each fixture is one G2 in XZ about (X0,
//! Z10), radius 10, from `(-x, 0, z1)` to `(x, 0, z1)` through the
//! bottom at Z0, with `z1` under the coarse tolerance so that the old
//! reading is one chord at `z1`.
//! Provenance: plane geometry (the sagitta of a circle's chord) and
//! RS-274/NGC G18 / G19 circular interpolation; our own fixtures, per
//! the Clean-Room Protocol.
//!
//! Gate map (M4.4): covers camcraft_sim::stock_sim (plane_arc, dexel,
//! dexel_bull, scan, field_cut).

use camcraft_sim::cl::{ArcPlane, Move, MoveKind};
use camcraft_sim::geo2d::Point2;
use camcraft_sim::geometry::{Point3, Triangle};
use camcraft_sim::stock_sim::{envelope_scan, Backend, SimOp, Stock, FIELD_BAND};

/// The arc's radius: the centre stands at (X0, Z`RAD`).
const RAD: f64 = 10.0;

/// The half-width and the end Z of the 2 mm tool fixtures: the chord
/// at `Z1` stands 0.202 mm above the arc's bottom, under the 0.25 mm
/// (a quarter of the 1 mm cell) the engines chord at.
const X1: f64 = 2.0;

fn z_at(x: f64) -> f64 {
    RAD - (RAD * RAD - x * x).sqrt()
}

/// G2 in XZ about (X0, Z`RAD`): `(-x, 0, z_at(x))` to `(x, 0, z_at(x))`
/// through the bottom `(0, 0, 0)`.
fn xz_move(x: f64) -> Move {
    let z = z_at(x);
    Move::new(MoveKind::Feed, Point3::new(-x, 0.0, z), Point3::new(x, 0.0, z), Some(500.0))
        .with_arc_in(Point2::new(0.0, RAD), false, ArcPlane::Xz)
}

/// The same arc in YZ: G3 about (Y0, Z`RAD`), `(0, -x, z)` to `(0, x, z)`.
fn yz_move(x: f64) -> Move {
    let z = z_at(x);
    Move::new(MoveKind::Feed, Point3::new(0.0, -x, z), Point3::new(0.0, x, z), Some(500.0))
        .with_arc_in(Point2::new(0.0, RAD), true, ArcPlane::Yz)
}

/// A level plate that covers the fixture at height `z`.
fn plate(z: f64) -> Vec<Triangle> {
    let p = |x: f64, y: f64| Point3::new(x, y, z);
    vec![Triangle::new(p(-20.0, -20.0), p(20.0, -20.0), p(0.0, 20.0))]
}

/// The path of `xz_move(x)` (`yz` false) or `yz_move(x)` as 100
/// straight moves with their ends on the circle: 0.02 um of sagitta.
fn fine(x: f64, yz: bool) -> Vec<Move> {
    let half = (x / RAD).asin();
    let at = |k: usize| {
        let t = -half + 2.0 * half * k as f64 / 100.0;
        let (u, z) = (RAD * t.sin(), RAD - RAD * t.cos());
        if yz { Point3::new(0.0, u, z) } else { Point3::new(u, 0.0, z) }
    };
    (0..100).map(|k| Move::new(MoveKind::Feed, at(k), at(k + 1), Some(500.0))).collect()
}

/// A 2 mm tool form: (ball, cone cotangent, bull-nose corner radius).
type Form = (bool, Option<f64>, Option<f64>);
const FORMS: [Form; 4] = [(false, None, None), (true, None, None), (false, Some(1.0), None), (false, None, Some(0.5))];

fn cut_form(backend: Backend, moves: &[Move], (ball, cone, corner): Form) -> Stock {
    let mut s = Stock::block(backend, -5.0, -5.0, 5.0, 5.0, 5.0, 1.0).expect("block");
    s.simulate(&[SimOp { moves, radius: 2.0, ball, cone, corner }]).expect("simulate");
    s
}

fn cut(backend: Backend, m: Move, ball: bool) -> Stock {
    cut_form(backend, &[m], (ball, None, None))
}

#[test]
fn the_column_engine_cuts_a_plane_arc_to_its_true_bottom() {
    assert!(z_at(X1) > 0.2 && z_at(X1) < 0.25, "the old reading is one chord at {}", z_at(X1));
    for m in [xz_move(X1), yz_move(X1)] {
        let s = cut(Backend::Column, m, false);
        // The flat tool's floor under the arc's bottom stands at Z0.
        let top = s.top(0.5, 0.5);
        assert!(top < 0.05, "the column top under the bottom of the arc is {top}, the arc reaches 0");
        // A plate 0.18 mm above the bottom is gouged by 0.18 mm.
        let dev = s.deviate(&plate(0.18), 0.05).expect("verdict");
        assert!(dev.max_gouge > 0.17, "a 0.18 mm gouge reads {}", dev.max_gouge);
        assert!(!dev.is_clean());
    }
}

#[test]
fn the_column_engine_cuts_a_ball_on_a_plane_arc_to_its_true_bottom() {
    // The column centre (0.5, 0.5) stands sqrt(0.5) from the ball's
    // lowest centre (0, 0, 2): the ball reaches 2 - sqrt(3.5) there.
    // The column's own reach law can read lower, never below the
    // ball's bottom at Z0.
    let want = 2.0 - 3.5f64.sqrt();
    for m in [xz_move(X1), yz_move(X1)] {
        let top = cut(Backend::Column, m, true).top(0.5, 0.5);
        assert!(top < want + 0.05, "the ball's column top is {top}, the arc reaches {want}");
        assert!(top > -1e-9, "the ball's column top {top} is below the ball's bottom");
    }
}

#[test]
fn the_envelope_scan_measures_a_plane_arc_at_its_true_bottom() {
    // A 1 mm ball on an arc whose ends stand 0.020 mm above the bottom
    // (under the 0.025 mm chord tolerance of a 0.1 mm scan). The plate
    // at Z0.11 is gouged by 0.11 mm: above a finish gate of 0.1078 mm.
    // The chord at Z0.020 read 0.09 mm, and the post was allowed.
    let x = (RAD * RAD - (RAD - 0.020) * (RAD - 0.020)).sqrt();
    assert!((z_at(x) - 0.020).abs() < 1e-12);
    for m in [xz_move(x), yz_move(x)] {
        let rep = envelope_scan(&plate(0.11), &[m], 1.0, 0.1).expect("scan");
        assert!(rep.gouge_mm > 0.1078, "a 0.11 mm gouge reads {} mm", rep.gouge_mm);
        assert!(rep.gouge_mm < 0.11 + 1e-9, "the gouge {} mm is more than the arc cuts", rep.gouge_mm);
    }
}

#[test]
fn the_field_engine_cuts_a_plane_arc_to_its_true_bottom() {
    for m in [xz_move(X1), yz_move(X1)] {
        let top = cut(Backend::Field { band: FIELD_BAND }, m, false).top(0.0, 0.0);
        assert!(top < 0.05, "the field top under the bottom of the arc is {top}, the arc reaches 0");
        assert!(top > -0.05, "the field top {top} is below the arc's bottom");
    }
}

#[test]
fn each_tool_form_cuts_a_plane_arc_as_its_fine_polyline() {
    // The cone atom, the bull-nose atom and the field's solids have no
    // simple closed form at a column here. The same path as 100
    // straight moves is the reference: an arc read as its one chord
    // left the columns under its bottom about 0.2 mm above it.
    for field in [false, true] {
        for form in FORMS {
            for (yz, m) in [(false, xz_move(X1)), (true, yz_move(X1))] {
                let backend = || if field { Backend::Field { band: FIELD_BAND } } else { Backend::Column };
                let arc = cut_form(backend(), &[m], form);
                let poly = cut_form(backend(), &fine(X1, yz), form);
                for (x, y) in [(0.5, 0.5), (-0.5, 0.5), (0.5, -0.5), (1.5, 0.5), (0.5, 1.5)] {
                    let (a, b) = (arc.top(x, y), poly.top(x, y));
                    assert!((a - b).abs() < 0.01, "field={field} {form:?} yz={yz} at ({x}, {y}): arc {a}, polyline {b}");
                }
            }
        }
    }
}

#[test]
fn the_envelope_scan_measures_a_posed_plane_arc_as_its_fine_polyline() {
    // A tilted pose takes the scan's posed arm, which chords each arc.
    let x = (RAD * RAD - (RAD - 0.020) * (RAD - 0.020)).sqrt();
    let (s, c) = 0.2f64.sin_cos();
    let posed = |mut ms: Vec<Move>| {
        for m in &mut ms {
            m.axis = Some([0.0, s, c]);
        }
        ms
    };
    let arc = envelope_scan(&plate(0.11), &posed(vec![xz_move(x)]), 1.0, 0.1).expect("scan");
    let poly = envelope_scan(&plate(0.11), &posed(fine(x, false)), 1.0, 0.1).expect("scan");
    assert!(poly.gouge_mm > 0.05, "the fixture gouges: {}", poly.gouge_mm);
    assert!((arc.gouge_mm - poly.gouge_mm).abs() < 0.002, "arc {} mm, polyline {} mm", arc.gouge_mm, poly.gouge_mm);
}
