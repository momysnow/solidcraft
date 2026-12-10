//! Motion integration tests for #4719: 2D Pocket fed vertical retracts.
//!
//! Provenance: NeoTech/Camcraft#4719; RS-274 / ISO 6983 G1/G0 vertical retract
//! from cut depth to the level's rapid-to-feed switch height; no vendor
//! parameters, text or code.

use camcraft_motion::approach::Approach;
use camcraft_motion::cl::{Move, MoveKind};
use camcraft_motion::entry::Entry3D;
use camcraft_motion::feed_start::FeedStart;
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::links::{Link, Links};
use camcraft_motion::machining2d::{PocketParams, PocketStrategy, pocket, pocket_avoid};
use camcraft_motion::verify::{AvoidItem, AvoidSpec, Cutter, ToolGeom};

const RF: f64 = 2540.0;

fn pocket_with_island() -> Region {
    let outer = Loop::new(vec![
        Point2::new(0.0, 0.0),
        Point2::new(40.0, 0.0),
        Point2::new(40.0, 30.0),
        Point2::new(0.0, 30.0),
    ])
    .expect("outer loop");
    let island = Loop::new(vec![
        Point2::new(15.0, 10.0),
        Point2::new(15.0, 20.0),
        Point2::new(25.0, 20.0),
        Point2::new(25.0, 10.0),
    ])
    .expect("island loop");
    Region::new(vec![outer, island]).expect("pocket with island")
}

fn plain_pocket() -> Region {
    Region::new(vec![
        Loop::new(vec![
            Point2::new(0.0, 0.0),
            Point2::new(40.0, 0.0),
            Point2::new(40.0, 30.0),
            Point2::new(0.0, 30.0),
        ])
        .expect("rect loop"),
    ])
    .expect("plain pocket")
}

fn base_params(retract_feed: Option<f64>) -> PocketParams {
    PocketParams {
        tool_diameter: 6.0,
        stepover: 3.0,
        stock_to_leave: 0.0,
        clearance_z: 10.0,
        retract_z: Some(5.0),
        top_z: 0.0,
        bottom_z: -5.0,
        stepdown: 2.5,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        strategy: PocketStrategy::Zigzag,
        entry: Entry3D::Plunge,
        helix_radius: 1.5,
        optimal_load: 0.2,
        blend_turns: false,
        blend_radius: None,
        links: Links {
            level: Link::Clearance,
            pass: Link::Retract,
            approach: Approach { plunge_height: 1.0, retract_feed, ..Approach::DEFAULT },
            ..Links::PLANAR
        },
    }
}

fn is_vertical_up(m: &Move) -> bool {
    (m.from.x - m.to.x).abs() < 1e-9
        && (m.from.y - m.to.y).abs() < 1e-9
        && m.to.z > m.from.z + 1e-9
}

#[test]
fn two_level_pocket_feeds_each_level_lift_and_final_lift_at_switch_height() {
    let reg = pocket_with_island();
    let p = base_params(Some(RF));
    let path = pocket(&reg, &p).expect("two-level pocket with retract feed");

    // Collect every vertical lift out of level 1 (z = -2.5, switch = 0 + 1 = 1.0)
    // and level 2 (z = -5.0, switch = -2.5 + 1 = -1.5).
    let mut l1_lifts = Vec::new();
    let mut l2_lifts = Vec::new();
    for (i, m) in path.moves.iter().enumerate() {
        if !is_vertical_up(m) {
            continue;
        }
        if (m.from.z + 2.5).abs() < 1e-6 {
            l1_lifts.push((i, m, path.moves.get(i + 1)));
        } else if (m.from.z + 5.0).abs() < 1e-6 {
            l2_lifts.push((i, m, path.moves.get(i + 1)));
        }
    }

    assert!(!l1_lifts.is_empty(), "expected vertical lifts out of level 1 (z = -2.5)");
    assert!(!l2_lifts.is_empty(), "expected vertical lifts out of level 2 (z = -5.0)");

    // Every level 1 lift feeds -2.5 -> 1.0 at RF, then rapids 1.0 -> hop(5) or clearance(10).
    let mut saw_l1_to_clearance = false;
    for (_, feed_mv, next_mv) in &l1_lifts {
        assert_eq!(feed_mv.kind, MoveKind::Feed, "L1 lift must feed first: {feed_mv:?}");
        assert_eq!(feed_mv.feed, Some(RF));
        assert!((feed_mv.to.z - 1.0).abs() < 1e-9, "L1 switch height is 1.0: {feed_mv:?}");
        let rapid = next_mv.expect("rapid after L1 fed lift");
        assert_eq!(rapid.kind, MoveKind::Rapid);
        assert!(is_vertical_up(rapid) && (rapid.from.z - 1.0).abs() < 1e-9);
        assert!(
            (rapid.to.z - 5.0).abs() < 1e-9 || (rapid.to.z - 10.0).abs() < 1e-9,
            "L1 rapid lands on retract(5) or clearance(10): {rapid:?}"
        );
        if (rapid.to.z - 10.0).abs() < 1e-9 {
            saw_l1_to_clearance = true;
        }
    }
    assert!(saw_l1_to_clearance, "level 1->2 lift must reach clearance 10.0");

    // Every level 2 lift feeds -5.0 -> -1.5 at RF, then rapids -1.5 -> hop(5) or clearance(10).
    for (_, feed_mv, next_mv) in &l2_lifts {
        assert_eq!(feed_mv.kind, MoveKind::Feed, "L2 lift must feed first: {feed_mv:?}");
        assert_eq!(feed_mv.feed, Some(RF));
        assert!((feed_mv.to.z + 1.5).abs() < 1e-9, "L2 switch height is -1.5: {feed_mv:?}");
        let rapid = next_mv.expect("rapid after L2 fed lift");
        assert_eq!(rapid.kind, MoveKind::Rapid);
        assert!(is_vertical_up(rapid) && (rapid.from.z + 1.5).abs() < 1e-9);
        assert!(
            (rapid.to.z - 5.0).abs() < 1e-9 || (rapid.to.z - 10.0).abs() < 1e-9,
            "L2 rapid lands on retract(5) or clearance(10): {rapid:?}"
        );
    }

    // Final lift of the entire path must be Feed(-5.0 -> -1.5, RF) then Rapid(-1.5 -> 10.0).
    let n = path.moves.len();
    assert!(n >= 2);
    let pen = &path.moves[n - 2];
    let last = &path.moves[n - 1];
    assert_eq!(pen.kind, MoveKind::Feed);
    assert_eq!(pen.feed, Some(RF));
    assert!((pen.from.z + 5.0).abs() < 1e-9 && (pen.to.z + 1.5).abs() < 1e-9, "final fed lift: {pen:?}");
    assert_eq!(last.kind, MoveKind::Rapid);
    assert!((last.from.z + 1.5).abs() < 1e-9 && (last.to.z - 10.0).abs() < 1e-9, "final rapid lift: {last:?}");
}

#[test]
fn lift_ending_below_switch_height_feeds_entire_length_without_rapid() {
    let reg = pocket_with_island();
    let mut p = base_params(Some(RF));
    p.clearance_z = 6.0;
    p.retract_z = Some(5.0);
    // Stated switch height above both retract (5.0) and clearance (6.0).
    p.links.approach.feed_start = FeedStart::AbsoluteZ(8.0);
    let path = pocket(&reg, &p).expect("pocket with switch above clearance");

    let up_moves: Vec<&Move> = path.moves.iter().filter(|m| is_vertical_up(m)).collect();
    assert!(!up_moves.is_empty());
    for mv in &up_moves {
        assert_eq!(
            mv.kind,
            MoveKind::Feed,
            "lift ending at z={} <= switch 8.0 must feed entire length: {mv:?}",
            mv.to.z
        );
        assert_eq!(mv.feed, Some(RF));
    }
}

#[test]
fn unset_retract_feed_preserves_exact_path_and_keep_down_links_stay_unchanged() {
    let reg = plain_pocket();
    let p_default = PocketParams {
        links: Links {
            level: Link::Retract,
            pass: Link::KeepDown,
            approach: Approach { plunge_height: 1.0, ..Approach::DEFAULT },
            ..Links::PLANAR
        },
        ..base_params(None)
    };
    let p_none = PocketParams {
        links: Links {
            approach: Approach { retract_feed: None, ..p_default.links.approach },
            ..p_default.links
        },
        ..p_default
    };
    let a = pocket(&reg, &p_default).expect("default");
    let b = pocket(&reg, &p_none).expect("explicit None");
    assert_eq!(a.moves, b.moves, "None retract_feed must match default byte for byte");

    // With retract_feed set, horizontal cutting moves and keep-down links remain identical.
    let p_fed = PocketParams {
        links: Links {
            approach: Approach { retract_feed: Some(RF), ..p_default.links.approach },
            ..p_default.links
        },
        ..p_default
    };
    let fed = pocket(&reg, &p_fed).expect("fed with keep-down");
    let horiz_feeds = |moves: &[Move]| -> Vec<Move> {
        moves
            .iter()
            .filter(|m| m.kind == MoveKind::Feed && (m.from.z - m.to.z).abs() < 1e-9)
            .cloned()
            .collect()
    };
    assert_eq!(
        horiz_feeds(&a.moves),
        horiz_feeds(&fed.moves),
        "cutting moves and keep-down links must be unchanged by retract_feed"
    );
}

#[test]
fn pocket_avoid_and_validation_honour_retract_feed() {
    let reg = pocket_with_island();
    let p = base_params(Some(RF));
    let avoid = outer_edge_avoid();
    let path = pocket_avoid(&reg, &p, &avoid).expect("pocket_avoid with retract_feed");
    let n = path.moves.len();
    assert_eq!(path.moves[n - 2].kind, MoveKind::Feed);
    assert_eq!(path.moves[n - 2].feed, Some(RF));
    assert_eq!(path.moves[n - 1].kind, MoveKind::Rapid);

    for bad in [0.0, -10.0, f64::NAN, f64::INFINITY, 2.0e6] {
        let err = base_params(Some(bad)).validate().expect_err("bad retract_feed must refuse");
        assert!(err.to_string().contains("retract feed"), "{bad}: {err}");
    }
}

#[test]
fn keep_down_level_link_with_ramp_to_depth_and_helix_feeds_to_departed_switch_height() {
    // 1. Link::KeepDown + Entry3D::Ramp + ramp_to_depth = true on a 2-level pocket:
    // leaving level 1 (z = -2.5, departed lift_mat_top = 0.0, switch height = 1.0)
    // climbs vertically from -2.5 up to zf = 1.0 before ramping down to level 2.
    // Every upward lift out of level 1 must feed at RF up to 1.0 (not rapid, and
    // not stopping at level 2's -1.5 switch height).
    let reg = plain_pocket();
    for ramp_angle in [0.0, 3.0] {
        let p_ramp = PocketParams {
            entry: Entry3D::Ramp,
            links: Links {
                level: Link::KeepDown,
                pass: Link::KeepDown,
                approach: Approach {
                    plunge_height: 1.0,
                    ramp_angle,
                    ramp_to_depth: true,
                    retract_feed: Some(RF),
                    ..Approach::DEFAULT
                },
                ..Links::PLANAR
            },
            ..base_params(Some(RF))
        };
        let ramp_path = pocket(&reg, &p_ramp).expect("keep-down ramp_to_depth pocket");
        let lvl1_up: Vec<&Move> = ramp_path
            .moves
            .iter()
            .filter(|m| is_vertical_up(m) && (m.from.z - (-2.5)).abs() < 1e-6)
            .collect();
        assert!(!lvl1_up.is_empty(), "ramp_angle={ramp_angle}: expected vertical lift from level 1");
        for mv in &lvl1_up {
            assert_eq!(mv.kind, MoveKind::Feed, "ramp_angle={ramp_angle}: level 1 upward lift must feed: {mv:?}");
            assert_eq!(mv.feed, Some(RF));
            assert!(
                (mv.to.z - 1.0).abs() < 1e-6,
                "ramp_angle={ramp_angle}: lift must feed to departed switch 1.0 (not -1.5), got {}",
                mv.to.z
            );
        }
    }

    // 2. Link::KeepDown + Entry3D::Helix on pocket with island: no vertical Rapid
    // may start below its departed level's switch height (1.0 on level 1, -1.5 on level 2).
    let reg_island = pocket_with_island();
    let p_helix = PocketParams {
        entry: Entry3D::Helix,
        helix_radius: 1.5,
        links: Links {
            level: Link::KeepDown,
            pass: Link::KeepDown,
            approach: Approach {
                plunge_height: 1.0,
                retract_feed: Some(RF),
                ..Approach::DEFAULT
            },
            ..Links::PLANAR
        },
        ..base_params(Some(RF))
    };
    let helix_path = pocket(&reg_island, &p_helix).expect("keep-down helix pocket");
    let mut seen_lvl2_cut = false;
    for mv in &helix_path.moves {
        if mv.kind != MoveKind::Rapid && mv.to.z < -4.9 {
            seen_lvl2_cut = true;
        }
        if is_vertical_up(mv) && mv.kind == MoveKind::Rapid {
            let expected_switch = if seen_lvl2_cut { -1.5 } else { 1.0 };
            assert!(
                mv.from.z >= expected_switch - 1e-6,
                "vertical rapid under KeepDown+Helix started below departed switch height {expected_switch}: {mv:?}"
            );
        }
    }
    let n = helix_path.moves.len();
    assert_eq!(helix_path.moves[n - 2].kind, MoveKind::Feed);
    assert_eq!(helix_path.moves[n - 2].feed, Some(RF));
    assert!((helix_path.moves[n - 2].to.z - (-1.5)).abs() < 1e-6);
    assert_eq!(helix_path.moves[n - 1].kind, MoveKind::Rapid);
    assert!((helix_path.moves[n - 1].to.z - 10.0).abs() < 1e-6);
}

/// The one place this suite builds an `AvoidSpec`, so a field added to or removed
/// from the struct on main is followed here once.
fn outer_edge_avoid() -> AvoidSpec {
    AvoidSpec {
        items: vec![AvoidItem {
            label: "outer edge".into(),
            tris: Vec::new(),
            edges: vec![([60.0, 0.0, -5.0], [60.0, 30.0, -5.0])],
        }],
        cutter: Cutter::flat(&ToolGeom {
            radius: 3.0,
            nose_radius: 0.0,
            flute_len: 12.0,
            shank_radius: 3.0,
            shank_len: 10.0,
            holder_radius: 3.0,
            holder_len: 20.0,
        }),
        clearance: 1.0,
    }
}
