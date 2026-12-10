//! Pins for the posed shank and holder against the model facets in #4685.
//! Provenance: the issue's audit fixture and our own tool-coordinate fixtures.

use crate::geometry::{Point3, Triangle};

use super::avoid::{Shank, shank_hits_at};
use super::entry_ramp::boxes;
use super::retip::{UP, along};

const RADIUS: f64 = 4.0;
const STACK: Shank = Shank {
    flute_len: 6.0,
    shank_r: 5.0,
    shank_len: 20.0,
    holder_r: 8.0,
    holder_len: 10.0,
};
const NARROW: Shank = Shank {
    shank_r: 2.0,
    holder_len: 0.0,
    ..STACK
};

fn hits(tip: Point3, axis: [f64; 3], stack: &Shank, face: Triangle) -> bool {
    let facets = [face];
    shank_hits_at(
        along(tip, axis, RADIUS),
        axis,
        RADIUS,
        stack,
        &facets,
        &boxes(&facets),
    )
}

fn face(vertices: [[f64; 3]; 3]) -> Triangle {
    let [a, b, c] = vertices.map(|[x, y, z]| Point3::new(x, y, z));
    Triangle::new(a, b, c)
}

#[test]
fn shank_hits_the_reported_lip_inside_the_cutting_radius() {
    let lip = face([[3.0, -2.0, 15.0], [3.0, 2.0, 15.0], [3.0, 0.0, 25.0]]);
    assert!(hits(Point3::new(0.0, 0.0, 1.0), UP, &STACK, lip));
}

#[test]
fn shank_uses_tip_relative_axial_height_for_a_tilted_tool() {
    let tip = Point3::new(10.0, -8.0, 12.0);
    let axis = [0.6, 0.0, 0.8];
    let world = |verts: [[f64; 3]; 3]| {
        let [a, b, c] = verts.map(|[u, v, z]| {
            Point3::new(
                tip.x + 0.8 * u + 0.6 * z,
                tip.y + v,
                tip.z - 0.6 * u + 0.8 * z,
            )
        });
        Triangle::new(a, b, c)
    };
    let short_band = Shank {
        shank_r: 3.5,
        shank_len: 4.0,
        ..NARROW
    };
    // Lower than tip.z + flute_len in world Z, but already in the shank.
    let lip = world([[1.5, -0.5, 6.5], [1.5, 0.5, 6.5], [1.5, 0.0, 7.0]]);
    assert!(hits(tip, axis, &short_band, lip));
    // Higher than tip.z + flute_len in world Z, but below the shank's cap.
    let flute_face = world([[-3.0, -0.5, 5.8], [-3.0, 0.5, 5.8], [-3.0, 0.0, 5.9]]);
    assert!(!hits(tip, axis, &short_band, flute_face));
}

#[test]
fn crossing_facet_is_checked_only_where_the_shank_can_reach() {
    // No vertex is in the shank, but the edges enter just above the flute.
    let crossing = face([[-3.0, 0.0, 5.0], [3.0, 0.0, 7.0], [3.0, 1.0, 7.0]]);
    assert!(hits(Point3::ZERO, UP, &NARROW, crossing));
    // The part within radius 2 is all below the transition plane.
    let clear = face([[0.0, -1.0, 2.0], [0.0, 1.0, 2.0], [5.0, 0.0, 7.0]]);
    assert!(!hits(Point3::ZERO, UP, &NARROW, clear));
    // A face can also cover the axis with vertices and edges all outside.
    let across_disc = face([[-5.0, -3.0, 8.0], [5.0, -3.0, 8.0], [0.0, 6.0, 8.0]]);
    assert!(hits(Point3::ZERO, UP, &NARROW, across_disc));
    // A collapsed radial projection must not mistake the extension of
    // its segment through the axis for contact.
    let outside_disc = face([[1.6, 1.6, 8.0], [1.9, 1.9, 8.0], [1.7, 1.7, 9.0]]);
    assert!(!hits(Point3::ZERO, UP, &NARROW, outside_disc));
}

#[test]
fn flute_contact_and_clearance_past_the_holder_remain_clear() {
    let flute_side = face([[4.0, -1.0, 4.0], [4.0, 1.0, 4.0], [4.0, 0.0, 5.0]]);
    let flute_end = face([[3.0, -1.0, 6.0], [3.0, 1.0, 6.0], [2.0, 0.0, 6.0]]);
    let above_holder = face([[3.0, -1.0, 37.0], [3.0, 1.0, 37.0], [2.0, 0.0, 38.0]]);
    for f in [flute_side, flute_end, above_holder] {
        assert!(!hits(Point3::ZERO, UP, &STACK, f), "{f:?}");
    }
}

#[test]
fn holder_reaches_a_lip_above_the_shank_but_not_the_gap_below_it() {
    let holder_only = Shank {
        shank_r: 0.0,
        ..STACK
    };
    let lip = face([[3.0, -1.0, 30.0], [3.0, 1.0, 30.0], [3.0, 0.0, 31.0]]);
    let gap = face([[3.0, -1.0, 20.0], [3.0, 1.0, 20.0], [3.0, 0.0, 21.0]]);
    assert!(hits(Point3::ZERO, UP, &holder_only, lip));
    assert!(!hits(Point3::ZERO, UP, &holder_only, gap));
}
