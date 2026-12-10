//! #6181: the STAMP keeps the notes of the base plan it poses. Every
//! 5-axis operation (contour, parallel, flow, swarf, rough) reads its
//! base plan through `stamp_axes` or `stamp_axes_ruled`; a base note
//! (a fallback said on the status line) must reach the posed path.
//!
//! Provenance: project-internal invariant (cl `Toolpath::notes`); no
//! vendor material.

use crate::cl::{Move, MoveKind, Toolpath};
use crate::geometry::{Point3, Triangle};

use super::stamp::{stamp_axes, stamp_axes_ruled};
use super::tilt::AxisControl;

const BASE_NOTE: &str = "base: a fallback the status line must say";

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// A level floor at Z = 0 and a ball path on it (tips at Z = 0, the
/// tangent law holds at every station).
fn floor() -> Vec<Triangle> {
    vec![
        Triangle::new(
            p(-50.0, -50.0, 0.0),
            p(50.0, -50.0, 0.0),
            p(50.0, 50.0, 0.0),
        ),
        Triangle::new(
            p(-50.0, -50.0, 0.0),
            p(50.0, 50.0, 0.0),
            p(-50.0, 50.0, 0.0),
        ),
    ]
}

fn noted_base() -> Toolpath {
    let mut base = Toolpath::new(vec![
        Move::new(
            MoveKind::Rapid,
            p(-10.0, 0.0, 20.0),
            p(-10.0, 0.0, 0.0),
            None,
        ),
        Move::new(
            MoveKind::Feed,
            p(-10.0, 0.0, 0.0),
            p(10.0, 0.0, 0.0),
            Some(800.0),
        ),
    ]);
    base.notes = vec![BASE_NOTE.into(), "base: a second note".into()];
    base
}

fn control() -> AxisControl {
    AxisControl {
        lead_deg: 15.0,
        lag_deg: 0.0,
        max_tilt_deg: Some(60.0),
    }
}

#[test]
fn the_plane_stamp_keeps_the_base_plans_notes() {
    let base = noted_base();
    let posed = stamp_axes(&base, &floor(), 3.0, &control(), None).expect("a floor path poses");
    assert!(!posed.moves.is_empty());
    assert_eq!(
        posed.notes.get(..2),
        Some(&base.notes[..]),
        "the base notes lead the posed path's notes: {:?}",
        posed.notes
    );
}

#[test]
fn the_swarf_stamp_keeps_the_base_plans_notes() {
    let base = noted_base();
    let posed = stamp_axes_ruled(
        &base,
        &floor(),
        3.0,
        &control(),
        p(1.0, 0.0, 0.0),
        &[false, false],
        0.05,
    )
    .expect("a floor path poses");
    assert!(!posed.moves.is_empty());
    assert_eq!(
        posed.notes.get(..2),
        Some(&base.notes[..]),
        "the base notes lead the posed path's notes: {:?}",
        posed.notes
    );
}

#[test]
fn a_base_without_notes_stays_silent() {
    let mut base = noted_base();
    base.notes.clear();
    let posed = stamp_axes(&base, &floor(), 3.0, &control(), None).expect("a floor path poses");
    assert!(
        posed.notes.is_empty(),
        "the stamp adds no note of its own: {:?}",
        posed.notes
    );
}
