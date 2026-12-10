//! #5137: the left-hand tap through the posts. `PARAM TapHand left` makes the
//! Haas post write G74 (the left-hand tapping cycle) under S.. M4, from the
//! Haas Mill NGC Operator's Manual 2025 (G74 p. 371, M03/M04 p. 436), read for
//! behaviour only; a post without `leftHandTapping = true` refuses the section by name.
//! Gate map: covers assets/posts/haas.cps, assets/posts/fanuc.cps, camcraft_post::post::engine
//! and camcraft_post::post::tap_hand.

use camcraft_post::post::{cnc::Record, engine, tap_hand};
use std::path::Path;

fn read(rel: &str) -> String {
    std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../").join(rel)).expect("fixture")
}

/// Two tapping sections at 600 rpm and a 1 mm pitch (F600): the first
/// states `extra` before it opens (for example `PARAM TapHand left`), the
/// second is a plain right-hand tap. `cycle` is the first section's kind.
fn stream(extra: &str, cycle: &str) -> String {
    let hole = |x: i64| {
        format!(
            "Rapid X {x} Y 0 Z 45000\nRapid X {x} Y 0 Z 20000\nCYCLE {cycle} X {x} Y 0 Z 8000 R 20000 ENTRY 0 Q 0 P 0 F 600000\n\
             Plunge X {x} Y 0 Z 8000 F 600000\nPlunge X {x} Y 0 Z 20000 F 600000\nRapid X {x} Y 0 Z 45000\n"
        )
    };
    let right = hole(30000).replace(&format!("CYCLE {cycle} "), "CYCLE TAP ");
    format!(
        "; HSMW-CNC v1\nPARAM WorkOffset G54\nPARAM ClearancePlane 45.000000\n\
         PARAM OperationName Left1\nPARAM SpindleSpeed 600.000000\nPARAM RetractPlane 20.000000\n{extra}TOOL 2 TAP-LH\nSECTION\n{}ENDSECTION\n\
         PARAM OperationName Right2\nPARAM SpindleSpeed 600.000000\nPARAM RetractPlane 20.000000\nTOOL 3 TAP-RH\nSECTION\n{right}ENDSECTION\n",
        hole(0)
    )
}

fn run(post: &str, stream: &str) -> engine::PostOutput {
    let machine = serde_json::from_str(&read("assets/machines/3axis-vmc.mch")).expect("machine");
    engine::run(&read(post), &machine, stream).expect("post engine")
}

#[test]
fn haas_posts_a_left_hand_tap_as_g74_under_m4_and_the_next_tap_as_g84_under_m3() {
    let out = run("assets/posts/haas.cps", &stream("PARAM TapHand left\n", "TAP"));
    assert!(out.warnings.is_empty(), "the post declares leftHandTapping: {:?}", out.warnings);
    let starts: Vec<&str> = out.program.lines().filter(|l| l.starts_with('S')).collect();
    assert_eq!(starts, ["S600 M4", "S600 M3"], "{}", out.program);
    let taps: Vec<&str> = out.program.lines().filter(|l| l.starts_with("G74") || l.starts_with("G84")).collect();
    assert_eq!(taps, ["G74 X0. Y0. Z8. R20. F600.", "G84 X30. Y0. Z8. R20. F600."], "{}", out.program);
}

#[test]
fn haas_refuses_a_drill_cycle_in_a_left_hand_tap_section() {
    let out = run("assets/posts/haas.cps", &stream("PARAM TapHand left\n", "DRILL"));
    assert!(
        out.warnings.iter().any(|w| w.contains("left-hand tap section") && w.contains("G81")),
        "named refusal: {:?}",
        out.warnings
    );
    assert!(!out.program.lines().any(|l| l.starts_with("G81")), "no drill block: {}", out.program);
}

const TAP_HOLE: &str = "Rapid X 0 Y 0 Z 45000\nRapid X 0 Y 0 Z 20000\nCYCLE TAP X 0 Y 0 Z 8000 R 20000 ENTRY 0 Q 0 P 0 F 600000\n\
                        Plunge X 0 Y 0 Z 8000 F 600000\nPlunge X 0 Y 0 Z 20000 F 600000\nRapid X 0 Y 0 Z 45000\n";

#[test]
fn haas_refuses_a_left_hand_tap_section_that_states_no_spindle_speed() {
    // The left-hand section states no speed of its own. The section before
    // it ended with M5: the tap has no spindle start, and no G74 is written.
    let s = format!(
        "; HSMW-CNC v1\nPARAM WorkOffset G54\nPARAM ClearancePlane 45.000000\n\
         PARAM OperationName Fwd0\nPARAM SpindleSpeed 600.000000\nPARAM RetractPlane 20.000000\nTOOL 2 TAP-LH\nSECTION\n\
         Rapid X 0 Y 0 Z 45000\nFeed X 0 Y 0 Z 30000 F 600000\nRapid X 0 Y 0 Z 45000\nENDSECTION\n\
         PARAM OperationName Left1\nPARAM RetractPlane 20.000000\nPARAM TapHand left\nSECTION\n{TAP_HOLE}ENDSECTION\n"
    );
    let out = run("assets/posts/haas.cps", &s);
    assert!(
        out.warnings.iter().any(|w| w.contains("G74") && w.contains("spindle stopped")),
        "named refusal: {:?}\n{}",
        out.warnings,
        out.program
    );
    assert!(!out.program.lines().any(|l| l.starts_with("G74") || l.starts_with("G84")), "no tap block: {}", out.program);
}

/// A stream without SECTION records has no M5 between its operations: the
/// spindle start of the first one is still turning when the second one taps.
fn legacy(first: &str, second: &str) -> String {
    format!(
        "; HSMW-CNC v1\nPARAM WorkOffset G54\nPARAM ClearancePlane 45.000000\n\
         PARAM OperationName First\nPARAM SpindleSpeed 600.000000\nPARAM RetractPlane 20.000000\n{first}TOOL 2 TAP\n\
         Rapid X 0 Y 0 Z 45000\nFeed X 0 Y 0 Z 30000 F 600000\nRapid X 0 Y 0 Z 45000\n\
         PARAM OperationName Second\n{second}{TAP_HOLE}"
    )
}

#[test]
fn haas_refuses_a_g74_under_a_spindle_left_running_m3() {
    let out = run("assets/posts/haas.cps", &legacy("", "PARAM TapHand left\n"));
    assert!(out.program.lines().any(|l| l == "S600 M3"), "the first operation starts M3: {}", out.program);
    assert!(
        out.warnings.iter().any(|w| w.contains("G74 (left-hand tap) with the spindle running forward (M3)")),
        "named refusal: {:?}\n{}",
        out.warnings,
        out.program
    );
    assert!(!out.program.lines().any(|l| l.starts_with("G74") || l.starts_with("G84")), "no tap block: {}", out.program);
}

#[test]
fn haas_refuses_a_g84_under_a_spindle_left_running_m4() {
    let out = run("assets/posts/haas.cps", &legacy("PARAM TapHand left\n", ""));
    assert!(out.program.lines().any(|l| l == "S600 M4"), "the first operation starts M4: {}", out.program);
    assert!(
        out.warnings.iter().any(|w| w.contains("G84 (right-hand tap)") && w.contains("reverse (M4)")),
        "named refusal: {:?}\n{}",
        out.warnings,
        out.program
    );
    assert!(!out.program.lines().any(|l| l.starts_with("G74") || l.starts_with("G84")), "no tap block: {}", out.program);
}

#[test]
fn a_post_without_left_hand_tapping_refuses_the_section_by_name() {
    let out = run("assets/posts/fanuc.cps", &stream("PARAM TapHand left\n", "TAP"));
    assert!(
        out.warnings
            .iter()
            .any(|w| w.contains("operation Left1") && w.contains("left-hand tap") && w.contains("leftHandTapping")),
        "named refusal: {:?}",
        out.warnings
    );
}

#[test]
fn an_unknown_tap_hand_word_is_never_read_as_right_hand() {
    let out = run("assets/posts/fanuc.cps", &stream("PARAM TapHand sideways\n", "TAP"));
    assert!(out.warnings.iter().any(|w| w.contains("left-hand tap")), "{:?}", out.warnings);
    let out = run("assets/posts/fanuc.cps", &stream("PARAM TapHand right\n", "TAP"));
    assert!(!out.warnings.iter().any(|w| w.contains("left-hand tap")), "{:?}", out.warnings);
}

#[test]
fn ask_left_states_the_hand_once_before_the_section_opens() {
    let mut records = vec![
        Record::Param { name: "OperationName".into(), value: serde_json::json!("Tap1") },
        Record::Section { begin: true },
        Record::Section { begin: false },
    ];
    tap_hand::ask_left(&mut records);
    tap_hand::ask_left(&mut records);
    let at: Vec<usize> = records
        .iter()
        .enumerate()
        .filter(|(_, r)| matches!(r, Record::Param { name, .. } if name == tap_hand::PARAM))
        .map(|(i, _)| i)
        .collect();
    assert_eq!(at, [1], "{records:?}");
}
