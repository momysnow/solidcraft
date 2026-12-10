//! Pins of the round-bottom slot (#4741): the centre-line path and the
//! depths by hand, the rows of a floor wider than the ball, the refusals.

use super::*;
use crate::cl::MoveKind;
use crate::entry::Entry3D;
use crate::links::Links;

fn p(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

/// A slot from (-10, 0) to (10, 0), top at Z0, cut with a 6 mm ball.
fn params(width: f64, bottom_z: f64) -> SlotParams {
    SlotParams {
        tool_diameter: 6.0,
        width,
        stock_to_leave: 0.0,
        clearance_z: 10.0,
        retract_z: None,
        top_z: 0.0,
        bottom_z,
        stepdown: 2.0,
        stepover: 1.0,
        feed: 600.0,
        plunge_feed: 200.0,
        climb: true,
        entry: Entry3D::Plunge,
        helix_radius: 1.0,
        blend_turns: false,
        blend_radius: None,
        links: Links::PLANAR,
    }
}

/// The moves that cut along a row (feed moves that travel in XY).
fn cuts(path: &Toolpath) -> Vec<(Point3, Point3)> {
    path.moves
        .iter()
        .filter(|m| m.kind != MoveKind::Rapid && (m.from.x != m.to.x || m.from.y != m.to.y))
        .map(|m| (m.from, m.to))
        .collect()
}

use crate::geometry::Point3;

#[test]
fn an_r3_slot_5_deep_is_the_centre_line_with_the_tip_on_the_floor() {
    // By hand: the floor radius is the ball radius, so one row on the
    // centre line. The floor's lowest point is Z-5: the tip is at Z-5
    // and the ball centre at Z-2, one ball radius over it.
    let sp = params(6.0, -5.0);
    let path = slot_round(p(-10.0, 0.0), p(10.0, 0.0), &sp, 3.0).expect("round-bottom slot");
    let rows = cuts(&path);
    assert!(!rows.is_empty());
    for (from, to) in &rows {
        assert_eq!((from.y, to.y), (0.0, 0.0), "on the centre line");
        assert!(from.x.abs() <= 10.0 && to.x.abs() <= 10.0, "between the ends: {from:?} {to:?}");
        assert_eq!(from.z, to.z, "a row is level");
    }
    let deepest = rows.iter().map(|(f, _)| f.z).fold(f64::INFINITY, f64::min);
    assert_eq!(deepest, -5.0, "the tip on the floor's lowest point");
    assert_eq!(deepest + 3.0, -2.0, "the ball centre");
    // Stepdowns: no level is more than one stepdown under the one before.
    let mut zs: Vec<f64> = rows.iter().map(|(f, _)| f.z).collect();
    zs.dedup();
    assert!(zs.len() >= 3, "5 mm at a 2 mm stepdown is 3 levels or more: {zs:?}");
    assert!(zs.windows(2).all(|w| w[0] - w[1] <= 2.0 + 1e-9 && w[0] > w[1]), "{zs:?}");
    // The flat slot's centre-line path, to the byte.
    assert_eq!(path, slot(p(-10.0, 0.0), p(10.0, 0.0), &sp).expect("flat twin"));
}

#[test]
fn a_floor_wider_than_the_ball_is_cut_in_rows_that_follow_the_radius() {
    // By hand: width 10, floor R5, ball R3. The centre band is
    // h = 5 - 3 = 2 and the ball centre rides rho = 5 - 3 = 2 about the
    // floor centre (y 0, Z0). Rows at d = -2..2 by 1: the tip is at
    // -5 + 2 - sqrt(4 - d^2) = -3, -4.268, -5, -4.268, -3.
    let sp = params(10.0, -5.0);
    let path = slot_round(p(-10.0, 0.0), p(10.0, 0.0), &sp, 5.0).expect("round-bottom slot");
    assert!(path.is_chained());
    let rows = cuts(&path);
    let floor_of = |d: f64| -5.0 + 2.0 - (4.0 - d * d).sqrt();
    for d in [-2.0, -1.0, 0.0, 1.0, 2.0] {
        let on_row: Vec<f64> = rows.iter().filter(|(f, t)| f.y == d && t.y == d).map(|(f, _)| f.z).collect();
        let deepest = on_row.iter().copied().fold(f64::INFINITY, f64::min);
        assert!((deepest - floor_of(d)).abs() < 1e-12, "row {d}: {deepest} vs {}", floor_of(d));
        // The ball touches the floor arc there: its centre is rho from the floor centre.
        let zc = deepest + 3.0;
        assert!(((d * d + zc * zc).sqrt() - 2.0).abs() < 1e-12, "row {d}");
        // Each row reaches the round end as far as the stadium lets it.
        let q = (4.0 - d * d).sqrt();
        let reach = rows.iter().filter(|(f, _)| f.y == d).flat_map(|(f, t)| [f.x, t.x]).fold(0.0_f64, |m, x| m.max(x.abs()));
        assert!((reach - (10.0 + q)).abs() < 1e-12, "row {d}: {reach}");
    }
    assert!(rows.iter().all(|(f, t)| f.y == t.y && [-2.0, -1.0, 0.0, 1.0, 2.0].contains(&f.y)), "no cut between rows");
    // No cut goes under the floor: every ball centre stays inside rho, or over the floor centre.
    for (f, _) in &rows {
        let zc = f.z + 3.0;
        assert!(zc >= 0.0 || (f.y * f.y + zc * zc).sqrt() <= 2.0 + 1e-12, "{f:?}");
    }
    // Between rows the tool travels on the clearance plane only.
    for m in path.moves.iter().filter(|m| m.kind == MoveKind::Rapid && (m.from.x != m.to.x || m.from.y != m.to.y)) {
        assert_eq!((m.from.z, m.to.z), (10.0, 10.0), "{m:?}");
    }
}

#[test]
fn a_large_floor_radius_keeps_the_requested_depth() {
    // The floor's lowest point is Z17. Even a nearly flat arc must not
    // change that depth when its radius is larger than Z's precision.
    for radius in [1e16, f64::MAX] {
        for width in [6.0, 10.0] {
            let sp = SlotParams {
                clearance_z: 30.0,
                top_z: 20.0,
                stepdown: 1.0,
                ..params(width, 17.0)
            };
            let path =
                slot_round(p(-10.0, 0.0), p(10.0, 0.0), &sp, radius).expect("large-radius floor");
            assert!(
                path.all_finite() && path.is_chained(),
                "R{radius}, width {width}"
            );
            let rows = cuts(&path);
            let deepest = rows.iter().map(|(f, _)| f.z).fold(f64::INFINITY, f64::min);
            assert_eq!(
                deepest, 17.0,
                "R{radius}, width {width}: the tip reaches the stated floor"
            );
            assert!(
                path.moves
                    .iter()
                    .all(|m| m.from.z >= 17.0 && m.to.z >= 17.0),
                "R{radius}, width {width}: no overcut"
            );
            for d in [-2.0, -1.0, 0.0, 1.0, 2.0] {
                if d != 0.0 && width == 6.0 {
                    continue;
                }
                assert!(
                    rows.iter().any(|(f, t)| f.y == d && t.y == d),
                    "R{radius}, width {width}: row {d}"
                );
            }
        }
    }
}

#[test]
fn a_stock_to_leave_that_is_not_exact_in_binary_cuts_the_same_rows() {
    // #5114 review: W10 / R5 / 6 mm ball. 0.25 is exact in binary; 0.1,
    // 0.2 and 0.3 are not. Each must generate (no false "narrower than
    // the tool"), with the same moves as 0.25, no wall lap (every cut is
    // along a row), and the centre row at Bottom Z plus the leave.
    let run = |leave: f64| {
        let sp = SlotParams { stock_to_leave: leave, ..params(10.0, -5.0) };
        slot_round(p(-10.0, 0.0), p(10.0, 0.0), &sp, 5.0)
            .unwrap_or_else(|e| panic!("leave {leave}: {e}"))
    };
    let exact = run(0.25);
    for leave in [0.1, 0.2, 0.25, 0.3] {
        let path = run(leave);
        assert!(path.is_chained() && path.all_finite(), "leave {leave}");
        assert_eq!(path.moves.len(), exact.moves.len(), "leave {leave}: the same rows as 0.25");
        let rows = cuts(&path);
        assert!(rows.iter().all(|(f, t)| f.y == t.y), "leave {leave}: a cut off the rows (a wall lap)");
        let deepest = rows.iter().map(|(f, _)| f.z).fold(f64::INFINITY, f64::min);
        assert!((deepest - (-5.0 + leave)).abs() < 1e-9, "leave {leave}: centre row at {deepest}");
        // The ball stays `leave` inside the floor arc (R5 about y0, Z0).
        for (f, _) in &rows {
            let zc = f.z + 3.0;
            assert!(zc >= 0.0 || (f.y * f.y + zc * zc).sqrt() <= 5.0 - 3.0 - leave + 1e-9, "leave {leave}: {f:?}");
        }
    }
}

#[test]
fn every_stepover_cuts_a_centre_row_to_bottom_z_with_mirrored_rows() {
    // #5114 review: a stepover of 0.7 gave an even row count and no row
    // on the centre line (W10 / R5 0.0025 mm high, W7 / R3.5 0.042 mm).
    for (width, radius) in [(10.0, 5.0), (7.0, 3.5), (12.0, 50.0)] {
        for stepover in [0.7, 1.0, 1.3, 6.0] {
            let sp = SlotParams { stepover, ..params(width, -5.0) };
            let path = slot_round(p(-10.0, 0.0), p(10.0, 0.0), &sp, radius).expect("round-bottom slot");
            let rows = cuts(&path);
            let deepest = rows.iter().map(|(f, _)| f.z).fold(f64::INFINITY, f64::min);
            assert_eq!(deepest, -5.0, "W{width} R{radius} stepover {stepover}: the tip on Bottom Z");
            let mut ys: Vec<f64> = rows.iter().map(|(f, _)| f.y).collect();
            ys.sort_by(f64::total_cmp);
            ys.dedup();
            assert!(ys.iter().all(|y| ys.iter().any(|o| (o + y).abs() < 1e-12)), "W{width} stepover {stepover}: rows mirror: {ys:?}");
            assert!(ys.windows(2).all(|w| w[1] - w[0] <= stepover + 1e-12), "W{width} stepover {stepover}: {ys:?}");
            let h = width * 0.5 - 3.0;
            assert_eq!((ys[0], ys[ys.len() - 1]), (-h, h), "W{width}: the wall rows");
        }
    }
}

#[test]
fn a_ball_wider_than_the_slot_is_refused_by_name() {
    // R5 reaches both walls and exceeds the ball radius. Only the
    // separate tool-fit guard refuses this 6 mm ball in a 4 mm slot.
    let e = slot_round(p(-10.0, 0.0), p(10.0, 0.0), &params(4.0, -5.0), 5.0)
        .expect_err("6 mm ball in a 4 mm slot")
        .to_string();
    assert!(e.contains("slot is narrower than the tool"), "{e}");
    assert!(
        e.contains("slot is 4.000 mm wide") && e.contains("tool is 6.000 mm"),
        "{e}"
    );
}

#[test]
fn a_floor_radius_smaller_than_the_ball_radius_is_refused_by_name() {
    let e = slot_round(p(-10.0, 0.0), p(10.0, 0.0), &params(6.0, -5.0), 2.0).expect_err("R2 floor, R3 ball").to_string();
    assert!(e.contains("floor radius is 2.000 mm and the ball radius is 3.000 mm"), "{e}");
    assert!(e.contains("4.000 mm diameter or less"), "{e}");
}

#[test]
fn a_floor_radius_that_does_not_reach_the_walls_is_refused_by_name() {
    let e = slot_round(p(-10.0, 0.0), p(10.0, 0.0), &params(10.0, -5.0), 3.0).expect_err("R3 floor, 10 wide").to_string();
    assert!(e.contains("floor radius is 3.000 mm and the slot is 10.000 mm wide"), "{e}");
}

#[test]
fn a_slot_too_shallow_for_its_round_floor_is_refused_by_name() {
    // Width 10, R5 floor, R3 ball: the wall rows stand 2 mm over the centre row.
    let e = slot_round(p(-10.0, 0.0), p(10.0, 0.0), &params(10.0, -1.5), 5.0).expect_err("1.5 deep").to_string();
    assert!(e.contains("too shallow for its round floor") && e.contains("2.000 mm higher") && e.contains("1.500 mm deep"), "{e}");
}

#[test]
fn numbers_no_floor_can_have_are_refused_cleanly() {
    for r in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(slot_round(p(-10.0, 0.0), p(10.0, 0.0), &params(6.0, -5.0), r).is_err(), "{r}");
    }
    assert!(round_floor_refusal(6.0, 6.0, 3.0).is_none());
    assert!(round_floor_refusal(10.0, 6.0, 5.0).is_none());
}
