//! Issue #4587: the Tormach plasma post writes a center punch mark - a
//! short timed fire of the torch, or the machine file's marking head at
//! its XY offset - and refuses by name what it cannot mean.
//!
//! Provenance: Tormach's public 1300PL manual UM10720 sections 7.1-7.2
//! (M200, M209, G15, G16, M205, G30), the public LinuxCNC G-code
//! reference (G4 P seconds; M100-M199 user codes), and the SheetCam TNG
//! manual for the behaviour (plasma center marks, plate marker offset).
//! Original clean-room expectations.
//!
//! Gate map: covers assets/posts/tormach-plasma.cps, camcraft_post::post::engine,
//! camcraft_post::post::cnc, camcraft_post::machine::marking_head.

use camcraft_post::cl::MoveKind;
use camcraft_post::post::cnc_torch::PlasmaRec;
use camcraft_post::post::{cnc, engine};
use serde_json::{json, Value};

const CPS: &str = include_str!("../../../../assets/posts/tormach-plasma.cps");
const MILL_CPS: &str = include_str!("../../../../assets/posts/tormach.cps");
const MACHINE_JSON: &str = include_str!("../../../../assets/machines/tormach-1300pl.mch");

fn rapid(x: f64, y: f64, z: f64) -> cnc::Record {
    cnc::Record::Move(cnc::MoveRec {
        kind: MoveKind::Rapid,
        x,
        y,
        z,
        feed: None,
        center: None,
        ccw: false,
        plane: Default::default(),
        abc: None,
    })
}

/// A marking section: two marks, at (50, 20) and (120, 20) mm.
fn stream(mark: Option<(f64, bool)>) -> String {
    let header = cnc::Record::Plasma(PlasmaRec {
        kerf: 1.5,
        control_comp: false,
        pierce_height: None,
        cut_height: None,
        pierce_delay: None,
        auto_feed: true,
        reversed: false,
        edge_start: false,
        mark,
    });
    cnc::serialize(&[
        cnc::Record::Param { name: "OperationName".into(), value: json!("Punch1") },
        cnc::Record::Param { name: "SetupName".into(), value: json!("Table") },
        cnc::Record::Param { name: "WorkOffset".into(), value: json!("G54") },
        cnc::Record::Tool { number: 1, name: "Torch".into() },
        header,
        cnc::Record::Section { begin: true },
        rapid(50.0, 20.0, 10.0),
        rapid(50.0, 20.0, 0.0),
        cnc::Record::Mark,
        rapid(50.0, 20.0, 10.0),
        rapid(120.0, 20.0, 10.0),
        rapid(120.0, 20.0, 0.0),
        cnc::Record::Mark,
        rapid(120.0, 20.0, 10.0),
        cnc::Record::Section { begin: false },
    ])
}

/// The 1300PL as the app hands it to a script (the machine mirror),
/// with a marking head 2 in right of and 1 in behind the torch.
fn machine(head: bool) -> Value {
    let mut mch: Value = serde_json::from_str(MACHINE_JSON).expect("mch json");
    if head {
        mch["tooling"]["marking_head"] = json!({ "dx": 2.0, "dy": -1.0, "on_code": 110, "off_code": 111 });
    }
    let parsed = camcraft_post::machine::parse_mch(&mch.to_string()).expect("the machine file reads");
    camcraft_post::post::machine::mirror(&parsed)
}

/// The program's blocks with the explain comments cut off.
fn blocks(program: &str) -> Vec<String> {
    program
        .lines()
        .map(|l| if l.starts_with('(') { l.to_owned() } else { l.split(" (").next().unwrap_or(l).to_owned() })
        .collect()
}

#[test]
fn the_mark_record_reads_back_from_the_stream_text() {
    let text = stream(Some((0.25, true)));
    assert!(text.contains("PLASMA KERF1500 AUTOFEED MARK250 HEAD\n") && text.contains("\nMARK\n"), "{text}");
    let recs = cnc::parse(&text).expect("parses");
    assert_eq!(recs.iter().filter(|r| matches!(r, cnc::Record::Mark)).count(), 2);
    assert_eq!(cnc::serialize(&recs), text, "the stream round-trips");
    assert!(cnc::parse(&text.replace("\nMARK\n", "\nMARK 3\n")).is_err(), "MARK takes no words");
}

#[test]
fn a_mark_comment_with_words_is_refused_at_its_line() {
    let text = stream(Some((0.25, false)));
    let commented = text.replace("\nMARK\n", "\n; MARKER note\n; MARK\n");
    let records = cnc::parse(&commented).expect("commented records parse");
    assert_eq!(cnc::serialize(&records), text);

    for words in ["3", "extra"] {
        let bad = text.replacen("\nMARK\n", &format!("\n; MARK {words}\n"), 1);
        let line = bad.lines().position(|line| line.starts_with("; MARK ")).expect("malformed mark") + 1;
        assert!(matches!(
            cnc::parse(&bad),
            Err(cnc::CncError::Syntax { line: actual, why }) if actual == line && why == "MARK takes no words"
        ));
    }
}

#[test]
fn a_mark_while_the_torch_is_lit_is_refused_by_name() {
    let text = stream(Some((0.25, false))).replacen("\nMARK\n", "\nTORCH ON C7 OUTER\nMARK\nTORCH OFF C7\n", 1);
    let out = engine::run(CPS, &machine(false), &text).expect("runs");
    assert!(out.warnings.iter().any(|w| w.contains("MARK while C7 is lit - refused")), "{:?}", out.warnings);
    assert_eq!(blocks(&out.program).iter().filter(|line| *line == "(MARK - TORCH)").count(), 1);
}

#[test]
fn the_torch_marks_with_a_timed_fire_and_no_lit_move() {
    let out = engine::run(CPS, &machine(false), &stream(Some((0.25, false)))).expect("runs");
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let got = blocks(&out.program);
    let at = got.iter().position(|l| l == "(MARK - TORCH)").expect("the first mark");
    assert_eq!(
        got[at..at + 16],
        [
            "(MARK - TORCH)", "G0 X50 Y20", "M200", "M209 P0.25", "G15", "G16", "M205", "G30",
            "(MARK - TORCH)", "G0 X120 Y20", "M200", "M209 P0.25", "G15", "G16", "M205", "G30",
        ],
        "{}",
        out.program
    );
    assert!(!got.iter().any(|l| l.starts_with("G1 ") || l.starts_with("G2 ") || l.starts_with("G3 ")), "a mark cuts nowhere:\n{}", out.program);
    assert_eq!(got.last().map(String::as_str), Some("M30"));
}

#[test]
fn the_marking_head_marks_at_its_offset_and_never_strikes_the_torch() {
    let out = engine::run(CPS, &machine(true), &stream(Some((0.4, true)))).expect("runs");
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let got = blocks(&out.program);
    let at = got.iter().position(|l| l.starts_with("(MARK - MARKING HEAD")).expect("the first mark");
    // The head stands at (+50.8, -25.4) mm from the torch: the torch
    // goes to the mark minus that.
    assert_eq!(
        got[at..at + 10],
        [
            "(MARK - MARKING HEAD AT X50 Y20)", "G0 X-0.8 Y45.4", "M110", "G4 P0.4", "M111",
            "(MARK - MARKING HEAD AT X120 Y20)", "G0 X69.2 Y45.4", "M110", "G4 P0.4", "M111",
        ],
        "{}",
        out.program
    );
    for word in ["M200", "G15", "G16", "M205"] {
        assert!(!got.iter().any(|l| l == word), "{word} strikes the torch:\n{}", out.program);
    }
}

fn assert_partial_program_refuses_marks(options: Value) {
    // The first cut removes material at the first mark. Leave a second cut
    // so the recovery options can produce a valid partial program.
    let cuts = "\
PARAM OperationName Profile
PLASMA KERF1500
SECTION
Rapid X 45000 Y 20000 Z 0
TORCH ON C0 INNER
Feed X 55000 Y 20000 Z 0 F 2000000
TORCH OFF C0
Rapid X 130000 Y 20000 Z 0
TORCH ON C1 OPEN
Feed X 140000 Y 20000 Z 0 F 2000000
TORCH OFF C1
ENDSECTION
";
    for head in [false, true] {
        let text = stream(Some((0.25, head))) + cuts;
        let out = engine::run_with(CPS, &machine(head), &text, &options).expect("runs");
        assert_eq!(
            out.warnings.as_slice(),
            ["operation Punch1: Center Punch marks are refused in a partial program. Suppress Center Punch or post the full program."],
            "marking head {head}, options {options}"
        );
        let got = blocks(&out.program);
        assert!(got.iter().any(|line| line == "(CUT 1 - C0 INNER - SKIPPED AS ALREADY CUT)"));
        assert!(got.iter().any(|line| line == "(CUT 2 - C1 OPEN)"));
        assert!(!got.iter().any(|line| line.starts_with("(MARK -") || matches!(line.as_str(), "M209 P0.25" | "M110" | "G4 P0.25" | "M111")));
    }
}

#[test]
fn resume_from_refuses_center_punch_marks_in_a_partial_program() {
    assert_partial_program_refuses_marks(json!({ "resumeFrom": 2 }));
}

#[test]
fn skip_cuts_refuses_center_punch_marks_in_a_partial_program() {
    assert_partial_program_refuses_marks(json!({ "skipCuts": "1", "confirmSkips": true }));
}

#[test]
fn a_marking_head_the_machine_does_not_state_is_refused_by_name() {
    let out = engine::run(CPS, &machine(false), &stream(Some((0.4, true)))).expect("runs");
    assert!(
        out.warnings.iter().any(|w| w.contains("operation Punch1") && w.contains("tooling.marking_head")),
        "{:?}",
        out.warnings
    );
    assert!(!out.program.contains("G4 P"), "no mark is written without its head:\n{}", out.program);
}

#[test]
fn a_mark_the_stream_cannot_mean_is_refused_by_name() {
    // No MARK<ms> in the header.
    let out = engine::run(CPS, &machine(false), &stream(None)).expect("runs");
    assert!(out.warnings.iter().any(|w| w.contains("MARK with no PLASMA header that states MARK<ms>")), "{:?}", out.warnings);
    assert!(!out.program.contains("M209"), "{}", out.program);
    // A script with no onMark.
    let out = engine::run(MILL_CPS, &machine(false), &stream(Some((0.25, false)))).expect("runs");
    assert!(out.warnings.iter().any(|w| w.contains("does not define onMark")), "{:?}", out.warnings);
    // A dwell the header cannot state.
    let bad = stream(Some((0.25, false))).replace("MARK250", "MARK0");
    assert!(cnc::parse(&bad).is_err(), "MARK0 is no dwell");
}
