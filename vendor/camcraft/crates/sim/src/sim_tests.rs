//! #4500: the replay turns the tilt chain's joint angles. The sim of a
//! chain machine solves each commanded pose with the same
//! `cl::tilt_chain::Chain::solve` the post's `chainAngles` and the
//! travel check run, times the rotary leg on the joint change, and
//! carries the joint words for the readout - and every machine without
//! the chain keeps the stage-G letter law bit for bit.
//! Provenance: our own tests over our own replay timeline; the joint
//! law is the post's own solve, shared one way.

use super::*;
use crate::cl::Toolpath;
use crate::geometry::Point3;

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// The tilthead head chain as the machine mirror states it: an A
/// rotary about X, a B about Y carried by it (`parent: "A"`, both
/// `turnsPart: false` - the nest words `cl::tilt_chain` reads), the
/// rates the `assets/machines/tilthead.mch` head states.
fn aouter_mirror() -> Value {
    serde_json::json!({
        "kinematics": { "static": { "axes": [], "rotaries": [
            {"letter": "A", "type": "rotary", "direction": [1.0, 0.0, 0.0],
             "travel": [-120.0, 120.0], "turnsPart": false,
             "speeds": {"normal": 2000.0, "rapid": 5000.0}},
            {"letter": "B", "type": "rotary", "direction": [0.0, 1.0, 0.0],
             "travel": [-120.0, 120.0], "parent": "A", "turnsPart": false,
             "speeds": {"normal": 2000.0, "rapid": 5000.0}},
        ] } }
    })
}

/// A feed at the pose letters [a, b, 0]: linear 10 mm at 6000
/// (0.1 s), so the rotary leg paces the block.
fn posed_feed(a: f64, b: f64) -> Toolpath {
    let mut t = Toolpath::default();
    t.moves.push(
        Move::new(
            MoveKind::Feed,
            p(0.0, 0.0, 0.0),
            p(10.0, 0.0, 0.0),
            Some(6000.0),
        )
        .with_axis(crate::cl::angles_to_axis([a, b, 0.0]).unwrap()),
    );
    t
}

#[test]
fn a_tilthead_chain_turns_the_joint_angles() {
    // #4500, the Done means: on the A-outer head chain the machine
    // rotates the JOINT angles the post's chainAngles solves from
    // the stream pose - not the letters themselves. The solve of
    // letters [10, 20] is principal Rx(A)·Ry(B): A =
    // atan2(sin 10 deg, cos 20 deg·cos 10 deg) = 10.628, B =
    // asin(sin 20 deg·cos 10 deg) = 19.683 (both at the word's
    // 0.001 deg).
    let tr = Traverse::from_machine(&aouter_mirror());
    assert!(tr.chain.has_pair(), "the mirror states the A/B pair");
    let sc = script([("H", &posed_feed(10.0, 20.0))], &tr);
    let seg = &sc.segs[0];
    // The pose letters stay the axis law's truth: the seg commands
    // them, the frame's tool axis rebuilds from them.
    assert_eq!(seg.abc.0, [0.0; 3]);
    assert_eq!(seg.abc.1, [10.0, 20.0, 0.0]);
    // The machine's joint words: solved, not the letters.
    let joints = [10.628, 19.683, 0.0];
    assert_eq!(seg.rot, Some(([0.0; 3], joints)), "{:?}", seg.rot);
    // The rotary leg divides the JOINT change: B turns 19.683 deg
    // at the cut rate 2000 deg/min = 0.59049 s - not the letters'
    // 20 deg = 0.6 s.
    assert!((seg.rl - 0.59049).abs() < 1e-9, "rl: {}", seg.rl);
    assert!((seg.secs - 0.59049).abs() < 1e-9, "secs: {}", seg.secs);
    // And the frames carry the words: arrived at the end, mid-turn
    // interpolated on the rotary clock.
    let end = sc.at(sc.total);
    assert_eq!(end.rot, Some(joints));
    let mid = sc.at(sc.total / 2.0);
    assert_eq!(mid.rot, Some([10.628 / 2.0, 19.683 / 2.0, 0.0]));
    // The end pose is still the commanded one: the axis law reads
    // the letters the seg keeps.
    assert_eq!(end.axis, crate::cl::angles_to_axis([10.0, 20.0, 0.0]).unwrap());
}

#[test]
fn the_chain_walk_holds_and_returns_home_in_joint_words() {
    // The held law in the machine's own words: a leaning feed solves
    // from the held joints (the check's JointTrack state), the modal
    // law's upright return turns home from the joint words the
    // machine stood at, and the connector between two programs holds
    // those words while the next program's walk starts fresh.
    let tr = Traverse::from_machine(&aouter_mirror());
    let mut t = posed_feed(10.0, 20.0);
    // A feed that states no axis: the upright return (the modal law).
    t.moves.push(Move::new(MoveKind::Feed, p(10.0, 0.0, 0.0), p(20.0, 0.0, 0.0), Some(600.0)));
    // A second lean, solved from the held joints.
    t.moves.push(
        Move::new(MoveKind::Feed, p(20.0, 0.0, 0.0), p(30.0, 0.0, 0.0), Some(6000.0))
            .with_axis(crate::cl::angles_to_axis([30.0, 25.0, 0.0]).unwrap()),
    );
    let chain = crate::cl::tilt_chain::Chain::from_rotaries(
        &serde_json::json!([
            {"name": "A", "direction": [1.0, 0.0, 0.0], "travel": [-120.0, 120.0], "turnsPart": false},
            {"name": "B", "direction": [0.0, 1.0, 0.0], "travel": [-120.0, 120.0], "parent": "A", "turnsPart": false},
        ]),
    );
    let s1 = chain.solve([10.0, 20.0, 0.0], None, true).expect("the first pose");
    let s2 = chain.solve([30.0, 25.0, 0.0], s1.held, true).expect("the second pose");
    let sc = script([("H", &t)], &tr);
    // The second lean's solve, from the held angles: the same
    // `Chain::solve` the check runs, from the upright return's words.
    let seg2 = &sc.segs[2];
    assert_eq!(seg2.rot, Some(([0.0; 3], s2.joints)), "{:?}", seg2.rot);
    assert!(
        (seg2.rl - 60.0 * s2.joints[0].abs().max(s2.joints[1].abs()) / 2000.0).abs() < 1e-9,
        "the leg divides the held joint change: {}",
        seg2.rl
    );
    // Two programs: the connector holds the joint words (no turn),
    // and the next program's unposed opening feed returns home in
    // them - the joint delta, not the letters'.
    let mut t2 = Toolpath::default();
    t2.moves.push(Move::new(MoveKind::Feed, p(50.0, 0.0, 0.0), p(60.0, 0.0, 0.0), Some(600.0)));
    let sc = script([("H", &t), ("H2", &t2)], &tr);
    let conn = &sc.segs[3];
    assert_eq!(conn.op, 1, "the connector arrives for the second op");
    assert_eq!(conn.rot, Some((s2.joints, s2.joints)), "the held words: {:?}", conn.rot);
    assert!(conn.rl == 0.0);
    let ret = &sc.segs[4];
    assert_eq!(ret.rot, Some((s2.joints, [0.0; 3])), "the return turn: {:?}", ret.rot);
    assert!(
        (ret.rl - 60.0 * s2.joints[0].abs().max(s2.joints[1].abs()) / 2000.0).abs() < 1e-9,
        "the return leg divides the joint change: {}",
        ret.rl
    );
}

#[test]
fn a_machine_without_the_chain_keeps_the_letter_words() {
    // The no-tilt-chain regression, word for word: a mirror whose
    // rotaries state no nest (no parent, no turns-part) solves
    // nothing on a two-turn pose - the letters stand in, the leg
    // divides the letter change, and the frames carry no joint
    // words. The whole timeline is the stage-G law, bit for bit.
    let m = serde_json::json!({
        "kinematics": { "static": { "axes": [], "rotaries": [
            {"letter": "A", "type": "rotary", "direction": [1.0, 0.0, 0.0],
             "speeds": {"normal": 2000.0, "rapid": 5000.0}},
            {"letter": "B", "type": "rotary", "direction": [0.0, 1.0, 0.0],
             "speeds": {"normal": 2000.0, "rapid": 5000.0}},
        ] } }
    });
    let tr = Traverse::from_machine(&m);
    assert!(tr.chain.has_pair(), "the pair is stated, the nest is not");
    let sc = script([("H", &posed_feed(10.0, 20.0))], &tr);
    let seg = &sc.segs[0];
    assert_eq!(seg.rot, None, "no joint words: the solve refuses the nest");
    assert!((seg.rl - 60.0 * 20.0 / 2000.0).abs() < 1e-9, "the letter leg: {}", seg.rl);
    assert_eq!(sc.at(sc.total).rot, None);
    // A machine whose only rotary is B states no A/B pair at all.
    let b_only = serde_json::json!({
        "kinematics": { "static": { "axes": [], "rotaries": [
            {"letter": "B", "type": "rotary", "direction": [0.0, 1.0, 0.0],
             "speeds": {"normal": 2000.0, "rapid": 5000.0}},
        ] } }
    });
    let tr = Traverse::from_machine(&b_only);
    assert!(!tr.chain.has_pair());
    let sc = script([("H", &posed_feed(0.0, 20.0))], &tr);
    assert_eq!(sc.segs[0].rot, None);
    assert!((sc.segs[0].rl - 0.6).abs() < 1e-9, "the letter leg: {}", sc.segs[0].rl);
}

#[test]
fn a_letters_nest_and_a_one_turn_pose_keep_their_letters() {
    // The degenerate law (#4500's Done): the solve keeps the
    // letters wherever the letters ARE the joint angles - a
    // B-carrying (letters) nest, and any pose that turns at most
    // one of the pair. The timeline there is the letter law,
    // byte-identical, with the words carried as the machine's own.
    let letters_nest = serde_json::json!({
        "kinematics": { "static": { "axes": [], "rotaries": [
            {"letter": "A", "type": "rotary", "direction": [1.0, 0.0, 0.0],
             "travel": [-120.0, 120.0], "turnsPart": false,
             "speeds": {"normal": 2000.0, "rapid": 5000.0}},
            {"letter": "B", "type": "rotary", "direction": [0.0, 1.0, 0.0],
             "travel": [-120.0, 120.0], "parent": "A", "turnsPart": true,
             "speeds": {"normal": 2000.0, "rapid": 5000.0}},
        ] } }
    });
    let tr = Traverse::from_machine(&letters_nest);
    assert!(tr.chain.has_pair());
    let sc = script([("H", &posed_feed(10.0, 20.0))], &tr);
    assert_eq!(sc.segs[0].rot, Some(([0.0; 3], [10.0, 20.0, 0.0])), "{:?}", sc.segs[0].rot);
    assert!((sc.segs[0].rl - 0.6).abs() < 1e-9, "the letter leg: {}", sc.segs[0].rl);
    // One turn only on the A-outer head: the letters are the
    // joints there too.
    let tr = Traverse::from_machine(&aouter_mirror());
    let sc = script([("H", &posed_feed(20.0, 0.0))], &tr);
    assert_eq!(sc.segs[0].rot, Some(([0.0; 3], [20.0, 0.0, 0.0])), "{:?}", sc.segs[0].rot);
    assert!((sc.segs[0].rl - 60.0 * 20.0 / 2000.0).abs() < 1e-9, "{}", sc.segs[0].rl);
}
