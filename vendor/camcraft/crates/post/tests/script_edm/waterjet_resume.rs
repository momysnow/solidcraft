//! Pins of #4589 on the waterjet post (`assets/posts/waterjet-iso.cps`):
//! each cut has a program-wide sequence marker, a partial program
//! (`resumeFrom`, `skipCuts`) keeps the whole preamble and writes only
//! the cuts that are left, and an unsafe or malformed resume state is
//! refused by name.
//!
//! Provenance: original. General sheet-cutting restart practice (a
//! restart program repeats the modal preamble, then starts at a pierce
//! point); the recorded plate stream of `waterjet_iso_post.rs`.
//!
//! Gate map (M4.4): covers assets/posts/waterjet-iso.cps,
//! camcraft_post::post::cut_resume, camcraft_post::post::engine.

use camcraft_post::post::engine;
use serde_json::{json, Value};
use std::path::Path;

fn cps() -> String {
    std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/posts/waterjet-iso.cps")).expect("the waterjet post")
}

/// The recorded plate: cut 1 is the hole (C0 INNER), cut 2 the outline (C1 OUTER).
fn plate() -> String {
    std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/golden/waterjet/plate.cnc"))
        .expect("the plate stream")
        .replace("\r\n", "\n")
}

/// The plate two times in one program: two operations, four cuts.
fn two_plates() -> String {
    let one = plate();
    let body = one.split_once('\n').expect("a header line").1;
    format!("{one}{}", body.replace("Plate 100x60", "Plate two"))
}

fn post(stream: &str, options: &Value) -> engine::PostOutput {
    engine::run_with(&cps(), &json!({ "name": "Test waterjet", "kind": "waterjet" }), stream, options).expect("the post runs")
}

fn lines(out: &engine::PostOutput) -> Vec<&str> {
    out.program.lines().collect()
}

fn assert_refused(out: &engine::PostOutput, why: &str) {
    assert!(out.warnings.iter().any(|w| w.contains(why)), "expected a refusal with {why:?}, got {:?}", out.warnings);
}

#[test]
fn waterjet_cuts_carry_a_program_wide_sequence_marker() {
    let out = post(&two_plates(), &json!({}));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let marks: Vec<&str> = lines(&out).into_iter().filter(|l| l.starts_with("(CUT ")).collect();
    assert_eq!(marks, ["(CUT 1 - C0 INNER)", "(CUT 2 - C1 OUTER)", "(CUT 3 - C0 INNER)", "(CUT 4 - C1 OUTER)"]);
    assert!(!out.program.contains("PARTIAL PROGRAM"), "a full program is not marked partial:\n{}", out.program);
    // The same stream posts to the same markers.
    assert_eq!(post(&two_plates(), &json!({})).program, out.program);
}

#[test]
fn waterjet_resume_from_keeps_the_preamble_and_writes_only_the_cuts_left() {
    let full = post(&plate(), &json!({}));
    let out = post(&plate(), &json!({ "resumeFrom": 2 }));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let l = lines(&out);
    // The whole preamble: unit, modal state, the work offset.
    for word in ["G21", "G90 G94 G17 G40", "G54", "(PARTIAL PROGRAM - RESUMES AT CUT 2)", "(CUT 1 - C0 INNER - SKIPPED AS ALREADY CUT)"] {
        assert!(l.contains(&word), "missing {word:?}:\n{}", out.program);
    }
    // Nothing of cut 1: no rapid to its pierce point, no arc, one jet span only.
    assert!(!l.contains(&"G0 X50 Y30") && !l.iter().any(|b| b.starts_with("G3 ")), "{}", out.program);
    assert_eq!(l.iter().filter(|b| **b == "M10").count(), 1, "{}", out.program);
    // Cut 2 is block for block the cut of the full program, from its rapid on.
    let tail = |p: &str| p[p.find("G0 X-0.5 Y-5.5").expect("the rapid to cut 2")..].to_owned();
    assert_eq!(tail(&out.program), tail(&full.program));
}

#[test]
fn waterjet_skip_list_skips_a_cut_in_the_middle_of_a_program() {
    let out = post(&two_plates(), &json!({ "skipCuts": "2-3", "confirmSkips": true }));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let l = lines(&out);
    for word in [
        "(PARTIAL PROGRAM - SKIPS CUTS 2-3)",
        "(CUT 1 - C0 INNER)",
        "(CUT 2 - C1 OUTER - SKIPPED AS ALREADY CUT)",
        "(CUT 3 - C0 INNER - SKIPPED AS ALREADY CUT)",
        "(CUT 4 - C1 OUTER)",
        "(OPERATION: Plate two - WATERJET PROFILE)",
    ] {
        assert!(l.contains(&word), "missing {word:?}:\n{}", out.program);
    }
    assert_eq!(l.iter().filter(|b| **b == "M10").count(), 2, "{}", out.program);
    assert_eq!(l.iter().filter(|b| **b == "G0 X50 Y30").count(), 1, "{}", out.program);
}

#[test]
fn waterjet_refuses_to_skip_a_hole_whose_outline_is_still_cut() {
    let out = post(&plate(), &json!({ "skipCuts": "1" }));
    assert_refused(&out, "operation Plate 100x60: cut 1 (C0 inner) is skipped, but cut 2 (C1 outer) is still cut");
    assert_refused(&out, "confirmSkips");
    let ok = post(&plate(), &json!({ "skipCuts": "1", "confirmSkips": true }));
    assert!(ok.warnings.is_empty(), "{:?}", ok.warnings);
    // The outline skipped and the hole kept: nothing is freed too early.
    let outer = post(&plate(), &json!({ "skipCuts": "2" }));
    assert!(outer.warnings.is_empty(), "{:?}", outer.warnings);
}

#[test]
fn waterjet_refuses_a_malformed_resume_state_by_name() {
    for (options, why) in [
        (json!({ "resumeFrom": 0 }), "the resumeFrom option is 0 - a cut number is a whole number from 1"),
        (json!({ "resumeFrom": 1.5 }), "the resumeFrom option is 1.5 - a cut number is a whole number from 1"),
        (json!({ "resumeFrom": 3 }), "the resumeFrom option is 3, but the program has 2 cuts"),
        (json!({ "skipCuts": "one" }), "the skipCuts option is \"one\" - write cut numbers and ranges, for example 2,5-7"),
        (json!({ "skipCuts": "2-1" }), "the skipCuts option is \"2-1\" - write cut numbers and ranges, for example 2,5-7"),
        (json!({ "skipCuts": "0" }), "the skipCuts option is \"0\" - write cut numbers and ranges, for example 2,5-7"),
        (json!({ "skipCuts": "2,9" }), "the skipCuts option names cut 9, but the program has 2 cuts"),
        (json!({ "skipCuts": "1-2", "confirmSkips": true }), "each cut is skipped - the program would cut nothing"),
    ] {
        assert_refused(&post(&plate(), &options), why);
    }
}
