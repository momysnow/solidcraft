//! Provenance: rigid translation of a circle (center moves with its points), fixtures for #4708.
//! Gate map: covers camcraft_cl::cl (frame).

use camcraft_cl::cl::{ArcPlane, CompSide, CompSpan, Move, MoveKind, PathBuilder, TiltedFrame};
use camcraft_cl::geo2d::Point2;
use camcraft_cl::geometry::Point3;

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn upright() -> TiltedFrame {
    TiltedFrame::new(p(10.0, 0.0, 1.0), [0.0, 0.0, 1.0]).expect("a vertical axis is a frame")
}

#[test]
fn upright_xy_arc_center_translates_with_the_frame_origin() {
    let f = upright();
    let mut b = PathBuilder::new(p(5.0, 0.0, 0.0));
    b.push_arc(MoveKind::Feed, p(5.0, 2.0, -1.0), Some(800.0), Point2::new(5.0, 1.0), true);
    let m = &f.world_path(&b.finish(), 0.001).moves[0];
    assert_eq!(m.from, p(15.0, 0.0, 1.0));
    assert_eq!(m.to, p(15.0, 2.0, 0.0));
    let arc = m.arc.expect("an upright arc stays an arc");
    assert_eq!(arc.center, Point2::new(15.0, 1.0));
    assert!(arc.ccw);
    assert_eq!(arc.plane, ArcPlane::Xy);
}

/// One compensated span whose programmed move is an arc in `plane`
/// about `center` (word order), mapped through the upright frame.
fn comp_center(plane: ArcPlane, from: Point3, to: Point3, center: Point2) -> Point2 {
    let mut b = PathBuilder::new(from);
    b.push(MoveKind::Feed, to, Some(800.0));
    let mut local = b.finish();
    local.comps.push(CompSpan {
        side: CompSide::Left,
        radius: 3.0,
        wear: false,
        first: 0,
        last: 0,
        programmed: vec![Move::new(MoveKind::Feed, from, to, Some(800.0)).with_arc_in(center, true, plane)],
    });
    let world = upright().world_path(&local, 0.001);
    let m = &world.comps[0].programmed[0];
    assert_eq!(m.from, upright().to_world(from));
    assert_eq!(m.to, upright().to_world(to));
    m.arc.expect("a programmed arc stays an arc").center
}

#[test]
fn upright_compensation_arc_centers_translate_in_every_plane() {
    // XY words are (x, y): origin (10, 0, 1) moves (5, 1) to (15, 1).
    let xy = comp_center(ArcPlane::Xy, p(5.0, 0.0, 0.0), p(5.0, 2.0, 0.0), Point2::new(5.0, 1.0));
    assert_eq!(xy, Point2::new(15.0, 1.0));
    // XZ words are (x, z): (3, 7) moves to (13, 8).
    let xz = comp_center(ArcPlane::Xz, p(3.0, 0.0, 5.0), p(3.0, 0.0, 9.0), Point2::new(3.0, 7.0));
    assert_eq!(xz, Point2::new(13.0, 8.0));
    // YZ words are (y, z): (4, 7) moves to (4, 8).
    let yz = comp_center(ArcPlane::Yz, p(0.0, 4.0, 5.0), p(0.0, 4.0, 9.0), Point2::new(4.0, 7.0));
    assert_eq!(yz, Point2::new(4.0, 8.0));
}
