//! The waterjet profile with no part silhouette (#4802): the part is
//! read from the closed contours by nesting parity, and each lead and
//! each lit move is judged against it, as with a given silhouette.
//!
//! Provenance: our own tests over our own fixtures.

use super::*;
use crate::cl::MoveKind;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).unwrap()
}

fn params() -> WaterjetParams {
    WaterjetParams {
        kerf: 1.0,
        control_comp: false,
        reversed: false,
        lead_shape: LeadShape::Arc,
        lead_in: 10.0,
        lead_out: 0.0,
        open_side: OpenSide::Center,
        tabs: None,
        pierce_time: 1.5,
        abrasive_delay: 0.5,
        linearize: None,
        feed: 300.0,
        clearance_z: 10.0,
        cut_z: 0.0,
        model_excess: 0.0,
        voice: Voice::WATERJET,
        finish: Default::default(),
    }
}

/// Nine 20 x 20 parts in a 3 x 3 grid, `gap` mm apart.
fn grid(gap: f64) -> Vec<Loop> {
    let pitch = 20.0 + gap;
    let mut out = Vec::new();
    for j in 0..3 {
        for i in 0..3 {
            let (x, y) = (f64::from(i) * pitch, f64::from(j) * pitch);
            out.push(rect(x, y, x + 20.0, y + 20.0));
        }
    }
    out
}

/// Each point where the jet is on: the pierce and the end of each feed.
fn lit_points(path: &Toolpath, cut_z: f64) -> Vec<Point2> {
    path.moves
        .iter()
        .filter(|m| m.kind == MoveKind::Feed || (m.kind == MoveKind::Rapid && m.to.z == cut_z && m.from.z > cut_z))
        .map(|m| Point2::new(m.to.x, m.to.y))
        .collect()
}

/// The band that the jet centre must not enter: the parts, grown by the
/// kerf radius less the tolerance.
fn band(loops: &[Loop], p: &WaterjetParams) -> Region {
    Region::new(loops.to_vec()).unwrap().offset(p.kerf * 0.5 - KERF_TOL).unwrap()
}

#[test]
fn a_pierce_keeps_off_a_neighbour_part_with_no_part_silhouette() {
    // The reading of #4802: a 10 mm arc lead-in between parts 2 mm apart.
    let loops = grid(2.0);
    let p = params();
    let path = waterjet_profile(&loops, &[], &Region::empty(), &p).unwrap();
    let forbidden = band(&loops, &p);
    for q in lit_points(&path, p.cut_z) {
        assert!(!forbidden.contains(q), "the jet is on at X{:.3} Y{:.3}, on a part", q.x, q.y);
    }
    assert!(path.notes.iter().any(|n| n.contains("read from the closed contours by nesting")), "{:?}", path.notes);
    assert!(!path.notes.iter().any(|n| n.contains("kerf law not run")), "{:?}", path.notes);
    // The given silhouette of the same rings gives the same moves.
    let given = waterjet_profile(&loops, &[], &Region::new(loops.clone()).unwrap(), &p).unwrap();
    assert_eq!(path.moves, given.moves);
}

#[test]
fn a_straight_lead_into_a_neighbour_part_is_refused_with_no_part_silhouette() {
    // Under control compensation the lead is straight and gets one try:
    // 10 mm across a 2 mm gap ends inside the neighbour.
    let p = WaterjetParams { control_comp: true, lead_out: 1.0, ..params() };
    let e = waterjet_profile(&grid(2.0), &[], &Region::empty(), &p).err().map(|e| e.to_string()).unwrap_or_default();
    assert!(e.contains("lead-in finds no room beside the part"), "{e}");
    let given = waterjet_profile(&grid(2.0), &[], &Region::new(grid(2.0)).unwrap(), &p).err().map(|e| e.to_string());
    assert_eq!(Some(e), given);
}

#[test]
fn a_kerf_that_reaches_a_neighbour_part_is_refused_with_no_part_silhouette() {
    // The parts stand 0.5 mm apart and the kerf is 1 mm wide: the cut of
    // one part removes 0.5 mm of the other.
    let p = WaterjetParams { lead_in: 0.0, ..params() };
    let e = waterjet_profile(&grid(0.5), &[], &Region::empty(), &p).err().map(|e| e.to_string()).unwrap_or_default();
    assert!(e.contains("would carry the kerf into the part"), "{e}");
    let given = waterjet_profile(&grid(0.5), &[], &Region::new(grid(0.5)).unwrap(), &p).err().map(|e| e.to_string());
    assert_eq!(Some(e), given);
}

#[test]
fn a_hole_and_an_island_are_read_by_parity_with_no_part_silhouette() {
    // A plate, a 40 x 40 hole in it, and a 10 x 10 island in the hole:
    // depth 0 and 2 are material, depth 1 is not.
    let loops = vec![rect(0.0, 0.0, 100.0, 100.0), rect(30.0, 30.0, 70.0, 70.0), rect(45.0, 45.0, 55.0, 55.0)];
    let p = WaterjetParams { lead_in: 4.0, lead_out: 2.0, ..params() };
    let path = waterjet_profile(&loops, &[], &Region::empty(), &p).unwrap();
    let forbidden = band(&loops, &p);
    for q in lit_points(&path, p.cut_z) {
        assert!(!forbidden.contains(q), "the jet is on at X{:.3} Y{:.3}, on the plate or the island", q.x, q.y);
    }
    let given = waterjet_profile(&loops, &[], &Region::new(loops.clone()).unwrap(), &p).unwrap();
    assert_eq!(path.moves, given.moves);
}

#[test]
fn open_runs_alone_have_no_part_to_read() {
    let run = vec![Point2::new(0.0, 0.0), Point2::new(30.0, 0.0)];
    let path = waterjet_profile(&[], &[run], &Region::empty(), &params()).unwrap();
    assert!(path.notes.iter().any(|n| n.contains("no part silhouette to judge")), "{:?}", path.notes);
}
