//! Provenance: #3446, original tests of our stream and Tormach post coolant contract.
//! Gate map: covers assets/posts/tormach.cps, camcraft_post::post::engine.

use crate::recorded;
use camcraft_post::machine::parse_mch;
use camcraft_post::post::{engine, machine, PostOutput};
use std::path::Path;

fn read(path: &str) -> String {
    std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(path))
        .expect("fixture")
}

/// One face section on `mch`, with `coolant` as its `PARAM Coolant`
/// line (empty: the stream's silent flood).
fn post(mch: &str, coolant: &str) -> PostOutput {
    post_stream(mch, &section("F", coolant))
}

fn section(op: &str, coolant: &str) -> String {
    format!(
        "PARAM OperationName {op}\nPARAM SpindleSpeed 10000\n{coolant}TOOL 1 ROUTER\nPARAM ClearancePlane 25\nPARAM RetractPlane 10\nSECTION\nRapid 0 0 10000\nFeed 0 0 -1000 F500000\nFeed 20000 0 -1000 F500000\nRapid 20000 0 10000\nENDSECTION\n"
    )
}

fn post_stream(mch: &str, stream: &str) -> PostOutput {
    let mch = parse_mch(&read(mch)).expect("machine");
    engine::run(&read("assets/posts/tormach.cps"), &machine::mirror(&mch), stream).expect("post")
}

/// #3446: an Off ask holds for its own section only; the next section,
/// which states no ask, floods.
#[test]
fn tormach_coolant_ask_does_not_leak_into_the_next_section() {
    let stream = section("A", "PARAM Coolant off\n") + &section("B", "");
    let out = post_stream("assets/machines/tormach-770mx.mch", &stream);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert_eq!(coolant_words(&out.program), ["M8", "M9"], "{}", out.program);
}

fn coolant_words(program: &str) -> Vec<&str> {
    program
        .split_whitespace()
        .filter(|w| matches!(*w, "M7" | "M8" | "M9"))
        .collect()
}

/// #3446: the 24R states no coolant. Off posts with no warning and no
/// coolant word; Flood still posts silently on that machine.
#[test]
fn tormach_24r_posts_coolant_off_with_no_coolant_word() {
    let off = post("assets/machines/tormach-24r.mch", "PARAM Coolant off\n");
    assert!(off.warnings.is_empty(), "{:?}", off.warnings);
    assert!(coolant_words(&off.program).is_empty(), "{}", off.program);
    let flood = post("assets/machines/tormach-24r.mch", "");
    assert!(flood.warnings.is_empty(), "{:?}", flood.warnings);
    assert!(coolant_words(&flood.program).is_empty(), "{}", flood.program);
}

/// #3446: on a machine that states Flood M8 and Mist M7, Off writes no
/// coolant word, Mist writes M7, and Flood writes M8.
#[test]
fn tormach_770mx_posts_each_coolant_ask_from_the_machine_list() {
    let m = "assets/machines/tormach-770mx.mch";
    let off = post(m, "PARAM Coolant off\n");
    assert!(off.warnings.is_empty(), "{:?}", off.warnings);
    assert!(coolant_words(&off.program).is_empty(), "{}", off.program);
    let mist = post(m, "PARAM Coolant mist\n");
    assert!(mist.warnings.is_empty(), "{:?}", mist.warnings);
    assert_eq!(coolant_words(&mist.program), ["M7", "M9"], "{}", mist.program);
    let flood = post(m, "");
    assert!(flood.warnings.is_empty(), "{:?}", flood.warnings);
    assert_eq!(coolant_words(&flood.program), ["M8", "M9"], "{}", flood.program);
}

/// #3446: an ask that the machine cannot serve is refused by name,
/// never posted as flood.
#[test]
fn tormach_refuses_a_coolant_the_machine_does_not_state() {
    let out = post("assets/machines/tormach-770mx.mch", "PARAM Coolant through-tool\n");
    assert!(
        out.warnings.iter().any(|w| w.contains("through-tool") && w.contains("operation F")),
        "{:?}",
        out.warnings
    );
    assert!(!coolant_words(&out.program).contains(&"M8"), "{}", out.program);
}

/// Each coolant word of a PathPilot program, the 1500MX through-spindle
/// pair (`M207` on, `M210` off) included.
fn all_coolant_words(program: &str) -> Vec<&str> {
    program
        .split_whitespace()
        .filter(|w| matches!(*w, "M7" | "M8" | "M9" | "M207" | "M209" | "M210"))
        .collect()
}

/// #4519: the 1500MX states through-spindle coolant as `M207`. The
/// section end stops it with its own word, `M210`, before `M9`: no
/// Tormach page says that `M9` stops it. The golden pins the program.
#[test]
fn tormach_1500mx_stops_through_spindle_coolant_with_its_own_word() {
    let out = post("assets/machines/tormach-1500mx.mch", "PARAM Coolant through-tool\n");
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert_eq!(all_coolant_words(&out.program), ["M207", "M210", "M9"], "{}", out.program);
    recorded::app_golden("nc/tormach/tsc_1500mx_face.nc", &out.program);
}

/// #4519: Explain says the through-spindle words in our own text.
#[test]
fn tormach_explain_says_the_through_spindle_coolant_words() {
    let mch = parse_mch(&read("assets/machines/tormach-1500mx.mch")).expect("machine");
    let stream = section("F", "PARAM Coolant through-tool\n");
    let opts = serde_json::json!({ "Explain": true });
    let out = engine::run_with(&read("assets/posts/tormach.cps"), &machine::mirror(&mch), &stream, &opts).expect("post");
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let lines: Vec<&str> = out.program.lines().collect();
    assert!(lines.contains(&"M207 (THROUGH-SPINDLE COOLANT ON)"), "{}", out.program);
    assert!(lines.contains(&"M210 (THROUGH-SPINDLE COOLANT OFF)"), "{}", out.program);
}

/// #4519: `M210` belongs to `M207` only. Flood and mist on the 1500MX
/// keep `M9`, and each section stops what it started.
#[test]
fn tormach_1500mx_writes_m210_only_after_m207() {
    let m = "assets/machines/tormach-1500mx.mch";
    let stream = section("A", "PARAM Coolant through-tool\n")
        + &section("B", "")
        + &section("C", "PARAM Coolant mist\n");
    let out = post_stream(m, &stream);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert_eq!(
        all_coolant_words(&out.program),
        ["M207", "M210", "M9", "M8", "M9", "M7", "M9"],
        "{}",
        out.program
    );
}

/// #4519: a through-spindle entry with a different word is the shop's
/// own valve. The post does not guess its stop word: `M9` only.
#[test]
fn tormach_keeps_m9_for_a_shop_stated_through_spindle_word() {
    let mist = "{ \"name\": \"Mist\", \"mCode\": \"M7\" }";
    let tsc = "{ \"name\": \"Through-spindle\", \"mCode\": \"M64\" }";
    let file = read("assets/machines/tormach-770mx.mch");
    assert!(file.contains(mist), "the 770MX machine file states Mist M7");
    let mch = parse_mch(&file.replace(mist, &format!("{mist}, {tsc}"))).expect("machine");
    let stream = section("F", "PARAM Coolant through-tool\n");
    let out = engine::run(&read("assets/posts/tormach.cps"), &machine::mirror(&mch), &stream).expect("post");
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert_eq!(all_coolant_words(&out.program), ["M9"], "{}", out.program);
    assert!(out.program.split_whitespace().any(|w| w == "M64"), "{}", out.program);
}
