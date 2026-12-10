//! Pins of #4589 on the plasma post (`assets/posts/tormach-plasma.cps`):
//! each cut has a program-wide sequence marker, a partial program
//! (`resumeFrom`, `skipCuts`) keeps the whole preamble and writes only
//! the cuts that are left, and a skipped contour whose enclosing contour
//! is still cut is refused by name until the user confirms it.
//!
//! Provenance: original. General sheet-cutting restart practice (a
//! restart program repeats the modal preamble, then starts at a pierce
//! point); the stream is written here by hand in the `.cnc` record form.
//!
//! Gate map (M4.4): covers assets/posts/tormach-plasma.cps,
//! camcraft_post::post::cut_resume, camcraft_post::post::engine.

use camcraft_post::post::engine;
use serde_json::{json, Value};

const CPS: &str = include_str!("../../../../assets/posts/tormach-plasma.cps");

/// One plate: cut 1 is a hole (C0 in C2), cut 2 a second hole (C1 in
/// C2), cut 3 the outline (C2), cut 4 a loose slit (C3, open).
fn plate() -> String {
    let hole = |id: u32, x: i32| {
        format!(
            "Rapid X {x} Y 30000 Z 0\nTORCH ON C{id} INNER PARENT2\nFeed X {a} Y 30000 Z 0 F 2000000\n\
             Arc CCW X {b} Y 30000 Z 0 F 2000000 I {x} J 30000\nArc CCW X {a} Y 30000 Z 0 F 2000000 I {x} J 30000\nTORCH OFF C{id}\n",
            a = x + 5000,
            b = x - 5000
        )
    };
    format!(
        "; HSMW-CNC v1\nPARAM OperationName Plate\nPARAM OperationKind Plasma Profile\nPARAM SetupName Sheet\nPARAM WorkOffset 1\n\
         PLASMA KERF1500\nSECTION\n{}{}\
         Rapid X -5000 Y 0 Z 0\nTORCH ON C2 OUTER\nFeed X 0 Y 0 Z 0 F 2000000\nFeed X 100000 Y 0 Z 0 F 2000000\n\
         Feed X 100000 Y 60000 Z 0 F 2000000\nFeed X 0 Y 60000 Z 0 F 2000000\nFeed X 0 Y 0 Z 0 F 2000000\nTORCH OFF C2\n\
         Rapid X 120000 Y 10000 Z 0\nTORCH ON C3 OPEN\nFeed X 120000 Y 50000 Z 0 F 2000000\nTORCH OFF C3\n\
         Rapid X 0 Y 0 Z 0\nENDSECTION\n",
        hole(0, 30000),
        hole(1, 70000)
    )
}

fn post(options: &Value) -> engine::PostOutput {
    engine::run_with(CPS, &json!({ "name": "Test plasma", "kind": "plasma" }), &plate(), options).expect("the post runs")
}

fn lines(out: &engine::PostOutput) -> Vec<&str> {
    out.program.lines().collect()
}

fn assert_refused(out: &engine::PostOutput, why: &str) {
    assert!(out.warnings.iter().any(|w| w.contains(why)), "expected a refusal with {why:?}, got {:?}", out.warnings);
}

#[test]
fn plasma_cuts_carry_a_program_wide_sequence_marker() {
    let out = post(&json!({}));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let marks: Vec<&str> = lines(&out).into_iter().filter(|l| l.starts_with("(CUT ")).collect();
    assert_eq!(marks, ["(CUT 1 - C0 INNER IN C2)", "(CUT 2 - C1 INNER IN C2)", "(CUT 3 - C2 OUTER)", "(CUT 4 - C3 OPEN)"]);
    assert!(!out.program.contains("PARTIAL PROGRAM"), "a full program is not marked partial:\n{}", out.program);
    assert_eq!(post(&json!({})).program, out.program);
}

#[test]
fn plasma_resume_from_keeps_the_preamble_and_writes_only_the_cuts_left() {
    let full = post(&json!({}));
    let out = post(&json!({ "resumeFrom": 3 }));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let l = lines(&out);
    // The whole preamble: unit, modal state, the work offset, the torch offset, the G30 height.
    for word in [
        "G21",
        "G90 G91.1 G94 G17 G40 G49 G80",
        "G64 P0.005 Q0.005",
        "G54",
        "G43 H1",
        "(PARTIAL PROGRAM - RESUMES AT CUT 3)",
        "(CUT 1 - C0 INNER IN C2 - SKIPPED AS ALREADY CUT)",
        "(CUT 2 - C1 INNER IN C2 - SKIPPED AS ALREADY CUT)",
    ] {
        assert!(l.contains(&word), "missing {word:?}:\n{}", out.program);
    }
    // Nothing of the two holes: no arc, no rapid to a hole, two torch spans only.
    assert!(!l.iter().any(|b| b.starts_with("G3 ") || *b == "G0 X30 Y30" || *b == "G0 X70 Y30"), "{}", out.program);
    assert_eq!(l.iter().filter(|b| **b == "G16").count(), 2, "{}", out.program);
    assert_eq!(l.iter().filter(|b| **b == "M205").count(), 2, "{}", out.program);
    // The cuts left are block for block the cuts of the full program.
    let tail = |p: &str| p[p.find("(CUT 3 - C2 OUTER)").expect("the marker of cut 3")..].to_owned();
    assert_eq!(tail(&out.program), tail(&full.program));
}

#[test]
fn plasma_refuses_to_skip_a_contour_whose_enclosing_contour_is_still_cut() {
    let out = post(&json!({ "skipCuts": "2" }));
    assert_refused(&out, "operation Plate: cut 2 (C1 inner) is skipped, but cut 3 (C2 outer), which encloses it, is still cut");
    assert_refused(&out, "confirmSkips");
    let ok = post(&json!({ "skipCuts": "2", "confirmSkips": true }));
    assert!(ok.warnings.is_empty(), "{:?}", ok.warnings);
    let l = lines(&ok);
    assert!(l.contains(&"(PARTIAL PROGRAM - SKIPS CUTS 2)") && l.contains(&"(CUT 2 - C1 INNER IN C2 - SKIPPED AS ALREADY CUT)"), "{}", ok.program);
    assert_eq!(l.iter().filter(|b| **b == "G16").count(), 3, "{}", ok.program);
    // The outline skipped with its holes, or a loose slit skipped: nothing is freed too early.
    for skip in ["3", "1-3", "4"] {
        let free = post(&json!({ "skipCuts": skip }));
        assert!(free.warnings.is_empty(), "skipCuts {skip}: {:?}", free.warnings);
    }
}

#[test]
fn plasma_refuses_a_malformed_resume_state_by_name() {
    for (options, why) in [
        (json!({ "resumeFrom": -1 }), "the resumeFrom option is -1 - a cut number is a whole number from 1"),
        (json!({ "resumeFrom": 5 }), "the resumeFrom option is 5, but the program has 4 cuts"),
        (json!({ "skipCuts": "3;4" }), "the skipCuts option is \"3;4\" - write cut numbers and ranges, for example 2,5-7"),
        (json!({ "skipCuts": "7" }), "the skipCuts option names cut 7, but the program has 4 cuts"),
        (json!({ "resumeFrom": 4, "skipCuts": "4" }), "each cut is skipped - the program would cut nothing"),
    ] {
        assert_refused(&post(&options), why);
    }
}
