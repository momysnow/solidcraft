//! #4417: the held state of a tilt chain. The post chooses the joint
//! solution nearest to the angles the rotaries hold, keeps the held A at
//! B = +-90, and refuses by name a cut whose only connection is a flip.
//! The machine check steps the same rule over the same moves.
//!
//! Gate map: covers machine::tilt_chain (`JointTrack`, `path_joints`),
//! machine::tilt_solve, post::tilt_chain (the `__tiltJoints` host call),
//! assets/posts/fanuc.cps, assets/posts/doosan-dnm.cps.

use super::tilt_chain_joints::{posted_angles, pose_axis, read, POSTS};
use camcraft_post::cl::MoveKind::{self, Feed, Rapid};
use camcraft_post::cl::{Move, Toolpath};
use camcraft_post::geometry::Point3;
use camcraft_post::machine::{parse_mch, tilt_chain, Machine, MachineCheck};
use camcraft_post::post::{engine, machine::mirror};

/// A toolpath of leaning moves along X, one per (kind, letters A, B).
fn leaning_path(poses: &[(MoveKind, f64, f64)]) -> Toolpath {
    let at = |k: usize| Point3 { x: 10.0 * k as f64, y: 0.0, z: 0.0 };
    Toolpath::new(
        poses
            .iter()
            .enumerate()
            .map(|(k, &(kind, a, b))| {
                let feed = (kind != MoveKind::Rapid).then_some(300.0);
                Move::new(kind, at(k.saturating_sub(1)), at(k), feed).with_axis(pose_axis(a, b))
            })
            .collect(),
    )
}

/// The stream of the same moves, letters at the stream's 0.001 deg.
fn leaning_stream(poses: &[(MoveKind, f64, f64)]) -> String {
    let mut s = String::from("PARAM ClearancePlane 20\nTOOL 1 T1\nPARAM SpindleSpeed 6000\nSECTION\n");
    for (k, &(kind, a, b)) in poses.iter().enumerate() {
        let (a, b) = ((a * 1000.0).round(), (b * 1000.0).round());
        let x = 10_000 * k;
        if kind == MoveKind::Rapid {
            s.push_str(&format!("Rapid X {x} Y 0 Z 20000 A {a} B {b} C 0\n"));
        } else {
            s.push_str(&format!("Feed X {x} Y 0 Z 0 F 300000 A {a} B {b} C 0\n"));
        }
    }
    s.push_str("ENDSECTION\n");
    s
}

/// The joints the machine check judges for each leaning move.
fn judged(mch: &Machine, path: &Toolpath) -> Vec<[f64; 3]> {
    tilt_chain::path_joints(mch, path)
        .into_iter()
        .flatten()
        .map(|s| s.expect("solved").joints)
        .collect()
}

#[test]
fn b_at_ninety_keeps_the_held_a() {
    // A30 B60 holds A49.107 B48.59 on the tilt head. The pole A0 B90 is
    // B90 for any A: the post keeps the held A, the check judges the same.
    let mch = parse_mch(&read("assets/machines/tilthead.mch")).expect("tilthead parses");
    let poses = [(Rapid, 30.0, 60.0), (Feed, 30.0, 60.0), (Feed, 0.0, 90.0)];
    let path = leaning_path(&poses);
    let mut check = MachineCheck::default();
    check.check_path(&mch, None, &path, [0.0; 3], [false; 3], false);
    assert!(check.is_ok(), "{:?}", check.problems);
    let judged = judged(&mch, &path);
    let held_a = judged[0][0];
    assert!((held_a - 49.107).abs() < 1e-3, "{judged:?}");
    assert_eq!(judged[2], [held_a, 90.0, 0.0], "the pole keeps the held A");
    // A lone pole pose keeps A0 (nothing held).
    assert_eq!(tilt_chain::joint_angles(&mch, [0.0, 90.0, 0.0]).expect("ok"), [0.0, 90.0, 0.0]);
    let options = serde_json::json!({ "rotaryBrake": true });
    for cps in POSTS {
        let out = engine::run_with(&read(cps), &mirror(&mch), &leaning_stream(&poses), &options).expect("post");
        assert!(out.warnings.is_empty(), "{cps}: {:?}", out.warnings);
        let posted = posted_angles(&out.program);
        assert_eq!(posted.last(), Some(&(held_a, 90.0)), "{cps}: {}", out.program);
        assert!(!out.program.contains("A0. B90."), "{cps}: no A turn at the pole: {}", out.program);
    }
}

#[test]
fn a_cut_whose_only_connection_is_a_flip_is_refused_by_name() {
    // A10 B95.8 holds A119.818 B78.455; at A10 B95.9 that branch needs
    // A120.2, outside the 120 travel. The only other solution turns A
    // 180 deg: the check and both posts refuse it and name both poses.
    let mch = parse_mch(&read("assets/machines/tilthead.mch")).expect("tilthead parses");
    let poses = [(Rapid, 10.0, 95.8), (Feed, 10.0, 95.8), (Feed, 10.0, 95.9)];
    let mut check = MachineCheck::default();
    check.check_path(&mch, None, &leaning_path(&poses), [0.0; 3], [false; 3], false);
    let why = check
        .problems
        .iter()
        .find_map(|p| p.split_once("move 2: ").map(|(_, why)| why))
        .expect("the check refuses the flip")
        .to_owned();
    assert!(
        why.starts_with("tilted cut has no continuous A/B joint branch inside the rotary travel from A119.818 B78.455 to A-59.759 B101.595"),
        "{why}"
    );
    let options = serde_json::json!({ "rotaryBrake": true });
    for cps in POSTS {
        let err = engine::run_with(&read(cps), &mirror(&mch), &leaning_stream(&poses), &options).expect_err("refused");
        assert!(err.to_string().contains(&why), "{cps}: {err}");
    }
}

#[test]
fn check_and_posts_agree_on_the_branch_at_a_near_singular_pose() {
    // A rapid to A10 B95.95 holds the far branch (A-59.56 B101.5): the
    // principal one needs A120.44. At A10 B95.7 the principal branch is
    // inside the travel again (A119.39), but it is 180 deg away. Both the
    // check and the posts keep the held branch.
    let mch = parse_mch(&read("assets/machines/tilthead.mch")).expect("tilthead parses");
    let poses = [(Rapid, 10.0, 95.95), (Feed, 10.0, 95.95), (Feed, 10.0, 95.7)];
    let path = leaning_path(&poses);
    let mut check = MachineCheck::default();
    check.check_path(&mch, None, &path, [0.0; 3], [false; 3], false);
    assert!(check.is_ok(), "{:?}", check.problems);
    let judged = judged(&mch, &path);
    assert!(judged.iter().all(|j| j[0] < 0.0 && j[1] > 90.0), "one branch: {judged:?}");
    let lone = tilt_chain::joint_angles(&mch, [10.0, 95.7, 0.0]).expect("ok");
    assert!(lone[0] > 90.0 && lone[1] < 90.0, "a lone pose takes the principal branch: {lone:?}");
    let options = serde_json::json!({ "rotaryBrake": true });
    for cps in POSTS {
        let out = engine::run_with(&read(cps), &mirror(&mch), &leaning_stream(&poses), &options).expect("post");
        assert!(out.warnings.is_empty(), "{cps}: {:?}", out.warnings);
        // A feed at the held pose writes no angle word.
        let posted = posted_angles(&out.program);
        let mut distinct = judged.clone();
        distinct.dedup();
        assert_eq!(posted.len(), distinct.len(), "{cps}: {}", out.program);
        for ((a, b), j) in posted.iter().zip(&distinct) {
            assert!((a - j[0]).abs() < 5e-4 && (b - j[1]).abs() < 5e-4, "{cps}: posted A{a} B{b}, judged {j:?}");
        }
    }
}
