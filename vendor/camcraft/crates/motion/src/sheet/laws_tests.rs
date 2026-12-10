//! Kerf law tests (#5450): a lit move that crosses a thin forbidden
//! feature between 0.25 mm intervals is refused at any kerf width.
//!
//! Provenance: our own tests over our own fixtures.

use super::laws::kerf_law;
use super::{Lit, Voice};
use crate::cl::{ArcMove, ArcPlane, ContourRole, Move, MoveKind, Toolpath};
use crate::geo2d::{Loop, Point2, Region};
use crate::geometry::Point3;
use crate::laser::{LaserParams, laser_profile};
use crate::plasma::{PlasmaParams, SMALL_HOLE_DIA, SMALL_HOLE_FEED, plasma_profile};
use crate::waterjet::{LeadShape, OpenSide};

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).unwrap()
}

fn feed_move(from: Point2, to: Point2) -> Move {
    Move {
        kind: MoveKind::Feed,
        from: Point3::new(from.x, from.y, 0.0),
        to: Point3::new(to.x, to.y, 0.0),
        feed: Some(1000.0),
        arc: None,
        axis: None,
        rotary: None,
    }
}

#[test]
fn kerf_law_refuses_a_thin_forbidden_strip_between_quarter_mm_samples() {
    // A 10 mm chord has 0.25 mm samples at 5.00 and 5.25; a 0.06 mm strip
    // at [5.095, 5.155] sits strictly between them.
    let path = Toolpath {
        moves: vec![feed_move(Point2::new(0.0, 0.0), Point2::new(10.0, 0.0))],
        ..Default::default()
    };
    let spans = [Lit { contour: 0, role: ContourRole::Outer, on: 0, off: 0 }];
    let forbidden = Region::new(vec![rect(5.095, -0.5, 5.155, 0.5)]).unwrap();
    let err = kerf_law(&path, &spans, &forbidden, Voice::LASER)
        .expect_err("kerf_law must refuse a chord crossing a thin forbidden strip")
        .to_string();
    assert!(err.contains("would carry the kerf into the part"), "{err}");
}

#[test]
fn kerf_law_accepts_clear_and_grazing_chords_and_refuses_interior_chords() {
    let forbidden = Region::new(vec![rect(2.0, 2.0, 4.0, 4.0)]).unwrap();
    let spans = [Lit { contour: 0, role: ContourRole::Outer, on: 0, off: 0 }];

    let clear = Toolpath {
        moves: vec![feed_move(Point2::new(0.0, 1.0), Point2::new(6.0, 1.0))],
        ..Default::default()
    };
    assert!(kerf_law(&clear, &spans, &forbidden, Voice::PLASMA).is_ok());

    // Grazes only the corner vertex (4, 4) from the outside without entering.
    let graze = Toolpath {
        moves: vec![feed_move(Point2::new(3.0, 5.0), Point2::new(5.0, 3.0))],
        ..Default::default()
    };
    assert!(kerf_law(&graze, &spans, &forbidden, Voice::PLASMA).is_ok());

    // Wholly inside without crossing a boundary edge.
    let inside = Toolpath {
        moves: vec![feed_move(Point2::new(2.5, 2.5), Point2::new(3.5, 3.5))],
        ..Default::default()
    };
    let err = kerf_law(&inside, &spans, &forbidden, Voice::PLASMA).unwrap_err().to_string();
    assert!(err.contains("would carry the kerf into the part"), "{err}");

    // Non-finite coordinates fail closed.
    let bad = Toolpath {
        moves: vec![feed_move(Point2::new(f64::NAN, 0.0), Point2::new(1.0, 0.0))],
        ..Default::default()
    };
    assert!(kerf_law(&bad, &spans, &forbidden, Voice::PLASMA).is_err());
}

#[test]
fn fine_kerf_laser_and_plasma_refuse_a_thin_neighbour_between_quarter_mm_samples() {
    // Main square [0, 9.8] x [0, 10.0]: at kerf = 0.2 (r = 0.1), the bottom
    // kerf edge runs (-0.1, -0.1) -> (9.9, -0.1) (exact 10.0 mm length), whose
    // 0.25 mm samples land at X = 4.90 and 5.15.
    // A 0.05 mm neighbour at [5.00, 5.05] x [-0.15, -0.05] grows by r - tol = 0.075
    // to [4.925, 5.125] x [-0.225, 0.025], strictly between 4.90 and 5.15.
    let main = rect(0.0, 0.0, 9.8, 10.0);
    let thin_neighbour = rect(5.00, -0.15, 5.05, -0.05);
    let part = Region::new(vec![main.clone(), thin_neighbour]).unwrap();

    let laser_p = LaserParams {
        kerf: 0.2,
        control_comp: false,
        reversed: false,
        lead_shape: LeadShape::Straight,
        lead_in: 1.0,
        lead_out: 0.0,
        open_side: OpenSide::Center,
        tabs: None,
        power: 80.0,
        pierce_time: 0.2,
        linearize: None,
        feed: 1500.0,
        clearance_z: 5.0,
        cut_z: 0.0,
        model_excess: 0.0,
        finish: Default::default(),
    };
    let err = laser_profile(std::slice::from_ref(&main), &[], &part, &laser_p)
        .expect_err("fine-kerf laser cut must refuse crossing a thin neighbour")
        .to_string();
    assert!(err.contains("laser profile:") && err.contains("would carry the kerf into the part"), "{err}");

    let plasma_p = PlasmaParams {
        kerf: 0.2,
        control_comp: false,
        reversed: false,
        lead_in: 1.0,
        lead_out: 0.0,
        small_hole_dia: SMALL_HOLE_DIA,
        small_hole_feed: SMALL_HOLE_FEED,
        overburn: 0.0,
        thickness: 1.0,
        feed: Some(2500.0),
        clearance_z: 10.0,
        cut_z: 0.0,
        pierce_height: None,
        cut_height: None,
        pierce_delay: None,
        model_excess: 0.0,
        file_tolerance: false,
        rules: Default::default(),
        tabs: None,
        leads: Default::default(),
        finish: Default::default(),
    };
    let err = plasma_profile(&[main], &[], &part, &plasma_p)
        .expect_err("fine-kerf plasma cut must refuse crossing a thin neighbour")
        .to_string();
    assert!(err.contains("plasma profile:") && err.contains("would carry the kerf into the part"), "{err}");
}

#[test]
fn kerf_law_refuses_an_arc_chord_crossing_a_thin_forbidden_strip() {
    // Radius 10 mm arc at FIT_TOL = 0.005 mm yields ~0.63 mm chords. A thin
    // radial strip across the arc at 45 degrees (~0.06 mm thick) lies well
    // under 0.25 mm along the chord and must still be refused.
    let arc_move = Move {
        kind: MoveKind::Feed,
        from: Point3::new(10.0, 0.0, 0.0),
        to: Point3::new(0.0, 10.0, 0.0),
        feed: Some(1000.0),
        arc: Some(ArcMove {
            center: Point2::new(0.0, 0.0),
            ccw: true,
            plane: ArcPlane::Xy,
        }),
        axis: None,
        rotary: None,
    };
    let path = Toolpath { moves: vec![arc_move], ..Default::default() };
    let spans = [Lit { contour: 0, role: ContourRole::Outer, on: 0, off: 0 }];
    let strip = Loop::new(vec![
        Point2::new(6.8, 6.84),
        Point2::new(7.4, 7.44),
        Point2::new(7.44, 7.4),
        Point2::new(6.84, 6.8),
    ])
    .unwrap();
    let forbidden = Region::new(vec![strip]).unwrap();
    let err = kerf_law(&path, &spans, &forbidden, Voice::WATERJET)
        .expect_err("kerf_law must refuse an arc crossing a thin forbidden strip")
        .to_string();
    assert!(err.contains("would carry the kerf into the part"), "{err}");
}
