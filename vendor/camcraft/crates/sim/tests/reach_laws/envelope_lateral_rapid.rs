//! #4684 (review of PR #4759): an envelope path (curve 5-axis, swarf,
//! ...) takes no law (b2), and law (c) skips rapids. So the envelope's
//! rapid sweep (#4062) must judge EVERY rapid with the whole stack, not
//! only the vertical ones: a sideways rapid under a lean carries the
//! shank beside the ball, at the height of the ball centre.
//!
//! Provenance: our own fixtures, specced from the Prime Directive and
//! the shop rule "never traverse the part you keep"; no vendor material.
//!
//! Gate map: covers camcraft_sim::verify (engine, solid, solid_index).

use camcraft_sim::cl::{Move, MoveKind, Toolpath};
use camcraft_sim::geo2d::{Loop, Point2, Region};
use camcraft_sim::geometry::{Point3, cube};
use camcraft_sim::verify::{Cutter, Mode, ToolGeom, VerifyContext, Warning, verify};

/// A 6 mm ball: 10 mm flute, 40 mm shank of r 3, short holder.
fn ball() -> ToolGeom {
    ToolGeom {
        radius: 3.0, nose_radius: 0.0, flute_len: 10.0,
        shank_radius: 3.0, shank_len: 40.0, holder_radius: 10.0, holder_len: 20.0,
    }
}

/// Judge `moves` in `mode` against the boss X [20, 30], Y [-5, 5],
/// Z [0, 30]. The stock is the boss's own footprint: the rapids below
/// run in the air beside it, so no stock law reads them.
fn judge(moves: Vec<Move>, mode: Mode) -> Vec<Warning> {
    let region = match Loop::new(vec![
        Point2::new(20.0, -5.0), Point2::new(30.0, -5.0),
        Point2::new(30.0, 5.0), Point2::new(20.0, 5.0),
    ]).and_then(|l| Region::new(vec![l])) {
        Ok(r) => r,
        Err(e) => panic!("stock: {e:?}"),
    };
    let boss = cube(Point3::new(20.0, -5.0, 0.0), Point3::new(30.0, 5.0, 30.0));
    let tool = ball();
    let cutter = Cutter { corner_r: 3.0, ..Cutter::flat(&tool) };
    verify(&Toolpath::new(moves), &VerifyContext {
        region: &region, stock: Some(&region), model: Some(&boss.facets),
        mode, tool: &tool, cutter: Some(cutter),
        stock_top_z: 30.0, clearance_z: 80.0, gouge_tol: 0.01, z_tol: 0.001,
        finish_tol: Some(0.1), ..Default::default()
    })
}

/// The lateral rapid tip (22,-20,10) -> (28,-20,10) under `axis`. The
/// ball (Y -23..-17) stays 12 mm clear of the boss face Y -5.
fn lateral(axis: Option<[f64; 3]>) -> Move {
    let mut m = Move::new(MoveKind::Rapid, Point3::new(22.0, -20.0, 10.0), Point3::new(28.0, -20.0, 10.0), None);
    m.axis = axis;
    m
}

#[test]
fn a_horizontal_pose_rapid_with_the_shank_through_a_boss_blocks_in_envelope() {
    // Axis +Y: the shank runs from Y -20 to Y +30 at Z 10, through the boss.
    let w = judge(vec![lateral(Some([0.0, 1.0, 0.0]))], Mode::Envelope);
    assert!(w.contains(&Warning::RapidInPart { at: 0 }), "{w:?}");
    assert!(w.iter().any(Warning::blocks_post), "{w:?}");
}

#[test]
fn a_tilted_pose_rapid_with_the_shank_through_a_boss_blocks_in_envelope() {
    // 45 degrees toward +Y: the shank enters the boss at Y -5, Z 25.
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let w = judge(vec![lateral(Some([0.0, s, s]))], Mode::Envelope);
    assert!(w.contains(&Warning::RapidInPart { at: 0 }), "{w:?}");
}

#[test]
fn the_upright_twin_of_the_lateral_rapid_stays_clean_in_envelope() {
    // Control: the upright stack at Y -20 is 12 mm clear of the boss.
    let w = judge(vec![lateral(None)], Mode::Envelope);
    assert!(w.is_empty(), "{w:?}");
    let w = judge(vec![lateral(Some([0.0, 0.0, 1.0]))], Mode::Envelope);
    assert!(w.is_empty(), "{w:?}");
}

#[test]
fn the_area_verdict_of_the_lateral_rapid_does_not_change() {
    // Control: law (b2) already convicts it in Mode::Area.
    let w = judge(vec![lateral(Some([0.0, 1.0, 0.0]))], Mode::Area);
    assert!(w.contains(&Warning::RapidInPart { at: 0 }), "{w:?}");
    assert!(w.iter().any(Warning::blocks_post), "{w:?}");
}

#[test]
fn a_posed_retract_up_its_own_axis_from_a_finish_touch_stays_clear() {
    // A posed cut ends with the ball on the boss's Y -5 face, 0.05 mm
    // inside it (finish tolerance 0.1): the ball centre at Y -7.95. The
    // rapid leaves up its own axis, away from the face: its start pose
    // is the finish law's.
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let a = [0.0, -s, s];
    let tip = Point3::new(25.0, -7.95 + 3.0 * s, 10.0);
    let mut cut = Move::new(MoveKind::Feed, Point3::new(23.0, -7.95, 10.0), tip, None);
    cut.axis = Some(a);
    let up = Point3::new(tip.x, tip.y + a[1] * 30.0, tip.z + a[2] * 30.0);
    let mut lift = Move::new(MoveKind::Rapid, tip, up, None);
    lift.axis = Some(a);
    let w = judge(vec![cut, lift], Mode::Envelope);
    assert!(!w.iter().any(|w| matches!(w, Warning::RapidInPart { at: 1 })), "{w:?}");
}

/// A posed cut along the boss's Y -5 face that ends with the ball 0.05 mm
/// inside it (finish tolerance 0.1), then one rapid by `d` under the
/// same pose.
fn out_of_a_finish_touch(d: [f64; 3]) -> Vec<Warning> {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let a = [0.0, -s, s];
    let tip = Point3::new(25.0, -7.95 + 3.0 * s, 10.0);
    let mut cut = Move::new(MoveKind::Feed, Point3::new(23.0, tip.y, tip.z), tip, None);
    cut.axis = Some(a);
    let mut rapid = Move::new(MoveKind::Rapid, tip, Point3::new(tip.x + d[0], tip.y + d[1], tip.z + d[2]), None);
    rapid.axis = Some(a);
    judge(vec![cut, rapid], Mode::Envelope)
}

#[test]
fn a_posed_rapid_sideways_out_of_a_finish_touch_stays_clear() {
    // Off the face along -Y (not up the axis), and along the face in +X:
    // the edge never goes deeper than the finish law let the cut go.
    for d in [[0.0, -10.0, 0.0], [3.0, 0.0, 0.0]] {
        let w = out_of_a_finish_touch(d);
        assert!(!w.iter().any(|w| matches!(w, Warning::RapidInPart { at: 1 })), "{d:?}: {w:?}");
    }
}

#[test]
fn a_posed_rapid_that_drives_the_edge_deeper_than_the_finish_budget_blocks() {
    // 0.5 mm toward the face: the ball ends 0.55 mm inside the boss.
    let w = out_of_a_finish_touch([0.0, 0.5, 0.0]);
    assert!(w.contains(&Warning::RapidInPart { at: 1 }), "{w:?}");
}
