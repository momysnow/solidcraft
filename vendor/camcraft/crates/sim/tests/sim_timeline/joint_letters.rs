//! #4500: the replay turns the tilt chain's joint angles. On a tilt-chain
//! machine the machine does not turn the stream's A/B letters themselves
//! but the JOINT angles the post's `chainAngles` solves from them - the
//! same `cl::tilt_chain::Chain::solve` the travel check runs. The replay
//! turns those joints: the rotary legs' time divides the joint change,
//! and each seg and frame carries the joint words for the readout. A
//! machine without the chain keeps the letters everywhere, bit for bit.
//! Provenance: our own tests over our own timeline; the joint law is
//! `cl::tilt_chain`'s, the post's own rule (RS-274 modal rotary words).
//! Gate map: covers camcraft_sim::sim (the script timeline).

use camcraft_sim::cl::{Move, MoveKind, Toolpath, angles_to_axis, tilt_chain::Chain};
use camcraft_sim::geometry::Point3;
use camcraft_sim::sim::{Traverse, script};

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// The tilthead head chain as the machine mirror states it: an A
/// rotary about X, a B about Y carried by it (`parent: "A"`, both
/// `turnsPart: false` - the nest words `cl::tilt_chain` reads), the
/// rates the `assets/machines/tilthead.mch` head states.
fn aouter_mirror() -> serde_json::Value {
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

/// A two-rotary mirror that states no nest: no `parent` and no
/// `turnsPart`, so the solve refuses every two-turn pose
/// (`TiltNest::Unstated`).
fn unnested_mirror() -> serde_json::Value {
    serde_json::json!({
        "kinematics": { "static": { "axes": [], "rotaries": [
            {"letter": "A", "type": "rotary", "direction": [1.0, 0.0, 0.0],
             "speeds": {"normal": 2000.0, "rapid": 5000.0}},
            {"letter": "B", "type": "rotary", "direction": [0.0, 1.0, 0.0],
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
        .with_axis(angles_to_axis([a, b, 0.0]).unwrap()),
    );
    t
}

#[test]
fn a_tilthead_chain_turns_the_joint_angles() {
    // #4500, the Done means: on the A-outer head chain the machine
    // rotates the JOINT angles the post's chainAngles solves from
    // the stream pose - not the letters themselves. The solve of
    // letters [10, 20] is principal Rx(A)·Ry(B): A =
    // atan2(sin 10°, cos 20°·cos 10°) = 10.628, B = asin(sin 20°·
    // cos 10°) = 19.683 (both at the word's 0.001 deg).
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
    assert_eq!(end.axis, angles_to_axis([10.0, 20.0, 0.0]).unwrap());
}

#[test]
fn the_chain_walk_turns_and_holds_in_joint_words() {
    // The held law in the machine's own words, over main's canonical
    // letters: the first lean solves fresh, an unposed cut reads
    // vertical by the letter law and the head turns home in the
    // joint words its solve gives, the next lean solves FROM the held
    // joints (the check's JointTrack state), and the connector
    // between two programs holds the joint words the last program
    // ended holding - the same modal law the letters obey.
    let tr = Traverse::from_machine(&aouter_mirror());
    let mut t = posed_feed(10.0, 20.0);
    // A feed that states no axis: the letters read vertical (the
    // modal law with verify's reading), the head turns home.
    t.moves.push(Move::new(MoveKind::Feed, p(10.0, 0.0, 0.0), p(20.0, 0.0, 0.0), Some(600.0)));
    // A second lean, solved from the held joints.
    t.moves.push(
        Move::new(MoveKind::Feed, p(20.0, 0.0, 0.0), p(30.0, 0.0, 0.0), Some(6000.0))
            .with_axis(angles_to_axis([30.0, 25.0, 0.0]).unwrap()),
    );
    let sc = script([("H", &t)], &tr);
    // The same `Chain::solve` the check runs, stepped as the sim
    // steps the letters.
    let chain = Chain::from_rotaries(&serde_json::json!([
        {"name": "A", "direction": [1.0, 0.0, 0.0], "travel": [-120.0, 120.0], "turnsPart": false},
        {"name": "B", "direction": [0.0, 1.0, 0.0], "travel": [-120.0, 120.0], "parent": "A", "turnsPart": false},
    ]));
    let s1 = chain.solve([10.0, 20.0, 0.0], None, true).expect("the first pose");
    let s_home = chain.solve([0.0, 0.0, 0.0], s1.held, true).expect("the home letters solve");
    let hold = &sc.segs[1];
    assert_eq!(
        hold.rot,
        Some((s1.joints, s_home.joints)),
        "the unposed cut turns home in the joint words: {:?}",
        hold.rot
    );
    assert_eq!(s_home.joints, [0.0, 0.0, 0.0], "vertical letters are the home joints here");
    let want = 60.0 * (s_home.joints[0] - s1.joints[0]).abs().max((s_home.joints[1] - s1.joints[1]).abs()) / 2000.0;
    assert!((hold.rl - want).abs() < 1e-9, "the leg divides the held joint change: {}", hold.rl);
    // The second lean's solve, from the held angles after the return.
    let s2 = chain.solve([30.0, 25.0, 0.0], s_home.held, true).expect("the second pose");
    let seg2 = &sc.segs[2];
    assert_eq!(seg2.rot, Some((s_home.joints, s2.joints)), "{:?}", seg2.rot);
    assert!(
        (seg2.rl - 60.0 * (s2.joints[0] - s_home.joints[0]).abs().max((s2.joints[1] - s_home.joints[1]).abs()) / 2000.0).abs() < 1e-9,
        "the leg divides the held joint change: {}",
        seg2.rl
    );
    // Two programs: the connector holds the joint words the first
    // program ended holding, and the second program's walk carries
    // them.
    let mut t2 = Toolpath::default();
    t2.moves.push(Move::new(MoveKind::Feed, p(50.0, 0.0, 0.0), p(60.0, 0.0, 0.0), Some(600.0)));
    let sc = script([("H", &t), ("H2", &t2)], &tr);
    let conn = &sc.segs[3];
    assert_eq!(conn.op, 1, "the connector arrives for the second op");
    assert_eq!(conn.rot, Some((s2.joints, s2.joints)), "the held words: {:?}", conn.rot);
    assert!(conn.rl == 0.0);
}

#[test]
fn two_programs_at_one_lean_hold_the_joint_words_through_the_connector() {
    // The round-5 probe: two programs that end and start at the
    // letters [10, 20] on the A-outer chain. The letters hold through
    // the connector (`abc: (held, held)`), so the joint words hold
    // too: the connector draws no turn and charges no rotary leg, op
    // 2's first move solves to the joints the first program ended
    // holding and charges no phantom leg (it was 0.59049 s), and the
    // readout never leaves the solved joints.
    let tr = Traverse::from_machine(&aouter_mirror());
    let mut t2 = Toolpath::default();
    t2.moves.push(
        Move::new(MoveKind::Feed, p(20.0, 0.0, 0.0), p(30.0, 0.0, 0.0), Some(6000.0))
            .with_axis(angles_to_axis([10.0, 20.0, 0.0]).unwrap()),
    );
    let joints = [10.628, 19.683, 0.0];
    let sc = script([("H", &posed_feed(10.0, 20.0)), ("H2", &t2)], &tr);
    // The connector: the letters hold, the joint words hold, no leg.
    let conn = &sc.segs[1];
    assert_eq!(conn.op, 1, "the connector arrives for the second op");
    assert_eq!(conn.abc.0, [10.0, 20.0, 0.0], "the letters hold: {:?}", conn.abc);
    assert_eq!(conn.abc.1, conn.abc.0);
    assert_eq!(conn.rot, Some((joints, joints)), "the words hold: {:?}", conn.rot);
    assert_eq!(conn.rl, 0.0);
    // Op 2's first move: the same lean holds, no phantom rotary leg,
    // and the block paces on its linear leg alone.
    let seg = &sc.segs[2];
    assert_eq!(seg.abc.0, seg.abc.1, "the letters hold: {:?}", seg.abc);
    assert_eq!(seg.rot, Some((joints, joints)), "{:?}", seg.rot);
    assert_eq!(seg.rl, 0.0, "no leg for a non-turn: {}", seg.rl);
    // The readout holds the solved joints from the connector's start
    // through the second program's first block and the end.
    assert_eq!(sc.at(sc.cum[0]).rot, Some(joints));
    let mid = (sc.cum[0] + sc.cum[1]) / 2.0;
    assert_eq!(sc.at(mid).rot, Some(joints));
    assert_eq!(sc.at(sc.total).rot, Some(joints));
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

#[test]
fn a_repeated_refused_pose_stays_refused_in_the_joint_words() {
    // The static pre-check probe of PR #5174: a pose the solve
    // refuses must stay refused when it repeats. The words carry
    // their solve status with them: a second move at the refused
    // letters (the letters hold) gains no joint words, and neither
    // does the op connector nor the second program's first move -
    // never Some(raw letters). A later pose the solve accepts turns
    // the words again, and a repeat of THAT pose holds them.
    // A real nest whose solve refuses: the A-outer head with A
    // stated along -X (the post writes the pose angle unnegated, so
    // every pose that turns A is refused).
    let minus_x = serde_json::json!({
        "kinematics": { "static": { "axes": [], "rotaries": [
            {"letter": "A", "type": "rotary", "direction": [-1.0, 0.0, 0.0],
             "travel": [-120.0, 120.0], "turnsPart": false,
             "speeds": {"normal": 2000.0, "rapid": 5000.0}},
            {"letter": "B", "type": "rotary", "direction": [0.0, 1.0, 0.0],
             "travel": [-120.0, 120.0], "parent": "A", "turnsPart": false,
             "speeds": {"normal": 2000.0, "rapid": 5000.0}},
        ] } }
    });
    let tr = Traverse::from_machine(&minus_x);
    assert!(tr.chain.has_pair(), "the mirror states the A/B pair");
    let mut t = posed_feed(10.0, 20.0);
    // The same refused letters again: the letters hold.
    t.moves.push(
        Move::new(MoveKind::Feed, p(10.0, 0.0, 0.0), p(20.0, 0.0, 0.0), Some(6000.0))
            .with_axis(angles_to_axis([10.0, 20.0, 0.0]).unwrap()),
    );
    // A pose the solve accepts (a one-turn pose keeps the letters),
    // then the same one again.
    t.moves.push(
        Move::new(MoveKind::Feed, p(20.0, 0.0, 0.0), p(30.0, 0.0, 0.0), Some(6000.0))
            .with_axis(angles_to_axis([0.0, 20.0, 0.0]).unwrap()),
    );
    t.moves.push(
        Move::new(MoveKind::Feed, p(30.0, 0.0, 0.0), p(40.0, 0.0, 0.0), Some(6000.0))
            .with_axis(angles_to_axis([0.0, 20.0, 0.0]).unwrap()),
    );
    let sc = script([("H", &t)], &tr);
    assert_eq!(sc.segs[0].rot, None, "the refused pose: {:?}", sc.segs[0].rot);
    assert_eq!(
        sc.segs[1].abc.0,
        sc.segs[1].abc.1,
        "the letters hold at the repeat: {:?}",
        sc.segs[1].abc
    );
    assert_eq!(sc.segs[1].rot, None, "the repeat stays refused: {:?}", sc.segs[1].rot);
    // The readout invents no word over the refused blocks.
    assert_eq!(sc.at((sc.cum[0] + sc.cum[1]) / 2.0).rot, None);
    // The accepted pose turns the words again, and its repeat holds
    // them (the valid-repeat law, no regression).
    assert_eq!(sc.segs[2].rot, None, "the turn out of a refused pose starts unsolved");
    assert_eq!(sc.segs[3].rot, Some(([0.0, 20.0, 0.0], [0.0, 20.0, 0.0])), "{:?}", sc.segs[3].rot);
    assert_eq!(sc.segs[3].rl, 0.0, "no leg for a held word: {}", sc.segs[3].rl);
    assert_eq!(sc.at(sc.total).rot, Some([0.0, 20.0, 0.0]));

    // The no-nest mirror refuses every two-turn pose: the refusal
    // rides the words across the ops - the connector and the second
    // program's first move at the same refused letters stay refused.
    let tr = Traverse::from_machine(&unnested_mirror());
    let sc = script([("H", &posed_feed(10.0, 20.0)), ("H2", &posed_feed(10.0, 20.0))], &tr);
    assert_eq!(sc.segs[0].rot, None, "the refused pose: {:?}", sc.segs[0].rot);
    let conn = &sc.segs[1];
    assert_eq!(conn.op, 1, "the connector arrives for the second op");
    assert_eq!(conn.rot, None, "the connector keeps the refusal: {:?}", conn.rot);
    assert_eq!(sc.segs[2].rot, None, "the repeat stays refused: {:?}", sc.segs[2].rot);
    assert_eq!(sc.at(sc.total).rot, None);
}
