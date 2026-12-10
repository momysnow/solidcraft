//! #4225: three small output faults of the DIN/ISO post. A feed under
//! 0.5 mm/min is refused, not written as `F0`; a rigid tap with `Q200=0`
//! says so in the program and posts; and no note keeps the tilde, the
//! block continuation mark of the control.

use super::*;

/// A traverse, then one cut at `feed`: a plunge, or an XY arc.
fn one_cut(feed: f64, arc: bool) -> engine::PostOutput {
    let mut rs = setup(3000.0);
    rs.push(mv(MoveKind::Rapid, 10.0, 20.0, 10.0, None));
    if arc {
        rs.push(mv(MoveKind::Plunge, 10.0, 20.0, -1.0, Some(100.0)));
        rs.push(Record::Move(MoveRec {
            kind: MoveKind::Feed, x: 20.0, y: 30.0, z: -1.0, feed: Some(feed),
            center: Some((20.0, 20.0)), ccw: false, plane: Default::default(), abc: None,
        }));
    } else {
        rs.push(mv(MoveKind::Plunge, 10.0, 20.0, -1.0, Some(feed)));
    }
    finish(&mut rs);
    post(&stream(&rs))
}

fn has_word(program: &str, word: &str) -> bool {
    bodies(program).iter().any(|b| b.split_whitespace().any(|w| w == word))
}

#[test]
fn a_feed_that_rounds_to_zero_is_refused_never_written_as_f0() {
    for (arc, what, g) in [(false, "feed move G01", "G01"), (true, "arc move G02", "G02")] {
        let out = one_cut(0.4, arc);
        assert_eq!(out.warnings.len(), 1, "{what}: {:?}", out.warnings);
        assert!(
            out.warnings[0].contains(&format!("{what} feed 0.4 mm/min writes F0")),
            "{:?}",
            out.warnings
        );
        assert!(!has_word(&out.program, "F0"), "{}", out.program);
        assert!(!has_word(&out.program, g), "the refused move is not posted: {}", out.program);

        // The smallest feed that this post can write posts as F1.
        let ok = one_cut(0.5, arc);
        assert!(ok.warnings.is_empty(), "{what}: {:?}", ok.warnings);
        assert!(has_word(&ok.program, g) && has_word(&ok.program, "F1"), "{}", ok.program);
    }
}

fn one_tap(kind: CycleKind, r: f64, dwell: f64) -> engine::PostOutput {
    let mut rs = setup(3000.0);
    let mut n = 0;
    add_hole(&mut rs, &mut n, hole(kind, 10.0, r, -6.0, 0.0, dwell, Some(300.0)), None);
    add_hole(&mut rs, &mut n, hole(kind, 30.0, r, -6.0, 0.0, dwell, Some(300.0)), None);
    finish(&mut rs);
    post(&stream(&rs))
}

#[test]
fn a_rigid_tap_with_no_set_up_clearance_warns_in_the_program_and_posts() {
    let out = one_tap(CycleKind::Tap, 0.0, 0.0);
    // The warning is a program comment: a counted message blocks the post.
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let bs = bodies(&out.program);
    let def = bs.iter().position(|b| b.starts_with("G207 Q200=+0 ")).unwrap_or_else(|| panic!("{bs:?}"));
    assert!(bs[def - 1].starts_with("; WARNING G207 Q200=+0 "), "{bs:?}");
    assert_eq!(bs.iter().filter(|b| b.starts_with("; WARNING")).count(), 1, "once for one definition: {bs:?}");
    assert_eq!(calls(&bs), 2, "{bs:?}");

    for (kind, r, dwell) in [(CycleKind::Tap, 2.0, 0.0), (CycleKind::FloatingTap, 0.0, 0.25), (CycleKind::Drill, 0.0, 0.0)] {
        let quiet = one_tap(kind, r, dwell);
        assert!(quiet.warnings.is_empty(), "{:?}", quiet.warnings);
        assert!(!quiet.program.contains("WARNING"), "{}", quiet.program);
    }
}

#[test]
fn no_setup_operation_or_tool_note_keeps_the_tilde() {
    let mut rs = vec![
        param("SetupName", json!("Top~side")),
        param("OperationName", json!("Face~one")),
        param("SpindleSpeed", json!(3000.0)),
        param("ClearancePlane", json!(10.0)),
        Record::Tool { number: 4, name: "EM~6".into() },
        Record::Section { begin: true },
        mv(MoveKind::Rapid, 10.0, 20.0, 10.0, None),
        mv(MoveKind::Plunge, 10.0, 20.0, -1.0, Some(100.0)),
    ];
    finish(&mut rs);
    let out = post(&stream(&rs));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert!(!out.program.contains('~'), "{}", out.program);
    for text in ["SETUP: Top side", "OPERATION: Face one", "EM 6"] {
        assert!(out.program.contains(text), "{text}: {}", out.program);
    }
}
