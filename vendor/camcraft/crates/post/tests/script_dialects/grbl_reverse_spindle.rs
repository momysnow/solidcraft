//! #4292: the Grbl 1.1 and grblHAL posts start a reverse section `S.. M4`
//! (PARAM MillSpindle reverse, #988), and an opt-in post option writes
//! `G92.1` in the header. `grbl.cps` writes `M4` only for a machine file
//! that states a spindle direction output (`spindle.direction_output:
//! true`): a Grbl 1.1 board without that output turns the spindle
//! clockwise under `M4`, so the post refuses the section by name.
//!
//! Provenance: the Grbl v1.1 and grblHAL G-code references (M3 / M4 / M5,
//! G92 / G92.1; behaviour only); our own synthetic streams.
//!
//! Gate map (M4.4): covers assets/posts/grbl.cps, assets/posts/grblhal.cps
//! (onParameter MillSpindle, startPreamble, onOpen),
//! camcraft_post::machine::parse_mch, camcraft_post::post::machine,
//! camcraft_post::post::engine.

use camcraft_post::machine::parse_mch;
use camcraft_post::post::{engine, machine};
use serde_json::{Value, json};
use std::path::Path;

const GRBL: &str = "assets/posts/grbl.cps";
const GRBLHAL: &str = "assets/posts/grblhal.cps";
const GRBL_MCH: &str = "assets/machines/grbl-3axis.mch";
const GRBLHAL_MCH: &str = "assets/machines/grblhal-3axis.mch";

fn read(path: &str) -> String {
    std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(path)).expect("fixture")
}

/// The Grbl machine file, with `spindle.direction_output` stated or not.
fn grbl_mch(direction_output: Option<Value>) -> String {
    let text = read(GRBL_MCH);
    let Some(word) = direction_output else { return text };
    let stated = text.replace("\"max_speed\": 24000.0 }", &format!("\"max_speed\": 24000.0, \"direction_output\": {word} }}"));
    assert_ne!(stated, text, "the fixture's spindle object changed");
    stated
}

fn section(op: &str, reverse: bool) -> String {
    let rev = if reverse { "PARAM MillSpindle reverse\n" } else { "" };
    format!(
        "PARAM OperationName {op}\nPARAM SpindleSpeed 3000\n{rev}TOOL 1 MILL\nPARAM ClearancePlane 25.4\nPARAM RetractPlane 12.7\nSECTION\nRapid 20000 10000 2000\nPlunge 20000 10000 -1000 F120000\nRapid 20000 10000 2000\nENDSECTION\n"
    )
}

fn post(script: &str, mch: &str, stream: &str, options: &Value) -> engine::PostOutput {
    let mch = parse_mch(mch).expect("machine");
    engine::run_with(&read(script), &machine::mirror(&mch), stream, options).expect("post")
}

fn starts(program: &str) -> Vec<&str> {
    program.lines().filter(|l| l.starts_with("S3000 ")).collect()
}

#[test]
fn grblhal_starts_a_reverse_section_m4_and_the_next_section_m3() {
    let stream = format!("{}{}", section("Left1", true), section("Right1", false));
    let out = post(GRBLHAL, &read(GRBLHAL_MCH), &stream, &Value::Null);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert_eq!(starts(&out.program), ["S3000 M4", "S3000 M3"], "{}", out.program);
}

#[test]
fn grbl_starts_a_reverse_section_m4_when_the_machine_states_a_direction_output() {
    let stream = format!("{}{}", section("Left1", true), section("Right1", false));
    let out = post(GRBL, &grbl_mch(Some(json!(true))), &stream, &Value::Null);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert_eq!(starts(&out.program), ["S3000 M4", "S3000 M3"], "{}", out.program);
}

#[test]
fn grbl_reads_a_stated_direction_output_from_the_raw_machine_file() {
    // The raw door: the `.mch` JSON itself, not the mirror.
    let raw: Value = serde_json::from_str(&grbl_mch(Some(json!(true)))).expect("machine json");
    let out = engine::run(&read(GRBL), &raw, &section("Left1", true)).expect("post");
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert_eq!(starts(&out.program), ["S3000 M4"], "{}", out.program);
}

#[test]
fn grbl_refuses_a_reverse_section_by_name_without_a_stated_direction_output() {
    for stated in [None, Some(json!(false))] {
        let stream = format!("{}{}", section("Left1", true), section("Right1", false));
        let out = post(GRBL, &grbl_mch(stated.clone()), &stream, &Value::Null);
        assert_eq!(out.warnings.len(), 1, "{stated:?}: one refusal, by name: {:?}", out.warnings);
        let said = &out.warnings[0];
        assert!(
            said.contains("operation Left1") && said.contains("M4") && said.contains("spindle.direction_output"),
            "{stated:?}: {said}"
        );
        // The refused section starts no spindle and cuts nothing; the
        // right-hand section after it is not touched.
        assert_eq!(starts(&out.program), ["S3000 M3"], "{stated:?}: {}", out.program);
        assert_eq!(out.program.lines().filter(|l| l.starts_with("G1 ")).count(), 1, "{stated:?}: {}", out.program);
        assert!(!out.program.contains("M4"), "{stated:?}: {}", out.program);
    }
}

#[test]
fn grbl_starts_no_coolant_in_a_refused_section_and_the_next_section_starts_its_own() {
    // Forward, refused reverse, forward: the refused section writes no
    // coolant on or off, and the section after it starts flood again.
    let stream = format!("{}{}{}", section("Right0", false), section("Left1", true), section("Right2", false));
    let out = post(GRBL, &grbl_mch(None), &stream, &Value::Null);
    assert_eq!(out.warnings.len(), 1, "one refusal: {:?}", out.warnings);
    let spindle_and_coolant: Vec<&str> =
        out.program.lines().filter(|l| l.starts_with("S3000 ") || ["M7", "M8", "M9"].contains(l)).collect();
    assert_eq!(spindle_and_coolant, ["S3000 M3", "M8", "M9", "S3000 M3", "M8", "M9"], "{}", out.program);
}

#[test]
fn a_direction_output_that_is_not_a_boolean_refuses_the_machine_file_by_name() {
    for bad in [json!("yes"), json!(1)] {
        let err = parse_mch(&grbl_mch(Some(bad.clone()))).expect_err("a word the reader cannot read");
        assert!(err.contains("spindle.direction_output must be true or false"), "{bad}: {err}");
    }
    // Unstated, `null` and the two booleans are read.
    for good in [None, Some(Value::Null), Some(json!(false)), Some(json!(true))] {
        parse_mch(&grbl_mch(good.clone())).unwrap_or_else(|e| panic!("{good:?}: {e}"));
    }
}

#[test]
fn the_clear_g92_option_writes_g92_1_in_the_header_and_off_changes_nothing() {
    for (script, mch) in [(GRBL, GRBL_MCH), (GRBLHAL, GRBLHAL_MCH)] {
        let stream = section("Right1", false);
        let plain = post(script, &read(mch), &stream, &Value::Null);
        let off = post(script, &read(mch), &stream, &json!({ "clearG92": false }));
        let on = post(script, &read(mch), &stream, &json!({ "clearG92": true }));
        for out in [&plain, &off, &on] {
            assert!(out.warnings.is_empty(), "{script}: {:?}", out.warnings);
        }
        assert!(!plain.program.contains("G92"), "{script}: the default writes no G92 word: {}", plain.program);
        assert_eq!(off.program, plain.program, "{script}: off is the default");
        let header = |p: &str| p.lines().find(|l| l.starts_with("G21 ")).map(str::to_owned).expect("header block");
        assert_eq!(header(&on.program), format!("{} G92.1", header(&plain.program)), "{script}");
        assert_eq!(on.program.matches("G92.1").count(), 1, "{script}: once, in the header: {}", on.program);
        // Only the header block differs.
        let rest = |p: &str| p.lines().filter(|l| !l.starts_with("G21 ")).map(str::to_owned).collect::<Vec<_>>();
        assert_eq!(rest(&on.program), rest(&plain.program), "{script}");
    }
}
