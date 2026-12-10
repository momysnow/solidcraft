//! Issue #4231: Tormach plasma post active-comment guard.
//!
//! Provenance: public LinuxCNC G-code reference (linuxcnc.org/docs)
//! for active comment keywords (MSG, DEBUG, PRINT, LOG, PROBEOPEN, ABORT).
//! Original clean-room tests.
//!
//! Gate map: covers assets/posts/tormach-plasma.cps, camcraft_post::post::engine.

// #4587: the center punch marks.
#[path = "tormach_plasma_post/marks.rs"]
mod marks;

use camcraft_post::cl::MoveKind;
use camcraft_post::post::cnc_torch::PlasmaRec;
use camcraft_post::post::{cnc, engine, ProgramId};
use serde_json::{json, Value};

const CPS: &str = include_str!("../../../assets/posts/tormach-plasma.cps");
const MACHINE_JSON: &str = include_str!("../../../assets/machines/tormach-1300pl.mch");

fn plasma_stream() -> String {
    let rapid = |x, y| {
        cnc::Record::Move(cnc::MoveRec {
            kind: MoveKind::Rapid,
            x,
            y,
            z: 0.0,
            feed: None,
            center: None,
            ccw: false,
            plane: Default::default(),
            abc: None,
        })
    };
    let plasma_header = cnc::Record::Plasma(PlasmaRec {
        kerf: 1.5,
        control_comp: false,
        pierce_height: None,
        cut_height: None,
        pierce_delay: None,
        auto_feed: true,
        reversed: false,
        edge_start: false,
        mark: None,
    });
    cnc::serialize(&[
        cnc::Record::Param { name: "OperationName".into(), value: json!("Cut1") },
        cnc::Record::Param { name: "SetupName".into(), value: json!("Table") },
        cnc::Record::Param { name: "WorkOffset".into(), value: json!("G54") },
        cnc::Record::Tool { number: 1, name: "Torch".into() },
        plasma_header,
        cnc::Record::Section { begin: true },
        rapid(0.0, 5.0),
        rapid(10.0, 5.0),
        cnc::Record::Section { begin: false },
    ])
}

#[test]
fn active_comment_guard_protects_machine_name_on_plasma() {
    for (name, expected) in [
        ("MSG, 1300PL Plasma", "(- MSG, 1300PL Plasma)"),
        ("msg, lowercase", "(- msg, lowercase)"),
        ("DEBUG, test message", "(- DEBUG, test message)"),
        ("PRINT, output log", "(- PRINT, output log)"),
        ("ABORT, emergency stop", "(- ABORT, emergency stop)"),
        ("LOGOPEN filename.txt", "(- LOGOPEN filename.txt)"),
        ("Tormach 1300PL", "(Tormach 1300PL)"),
        ("CAMCRAFT", "(CAMCRAFT)"),
    ] {
        let mut mch: Value = serde_json::from_str(MACHINE_JSON).expect("mch json");
        mch["general"]["model"] = json!(name);
        mch["name"] = json!(name);
        let out = engine::run(CPS, &mch, &plasma_stream()).expect("runs");
        assert!(out.warnings.is_empty(), "{:?}", out.warnings);
        assert!(
            out.program.lines().any(|l| l == expected),
            "expected line {expected:?} for machine name {name:?}:\n{}",
            out.program
        );
    }
}

#[test]
fn active_comment_guard_protects_user_comment_on_plasma() {
    let mch: Value = serde_json::from_str(MACHINE_JSON).expect("mch json");
    let id = ProgramId {
        notes: vec!["MSG, operator torch inspection".into(), "DEBUG, test plasma feed".into()],
        ..Default::default()
    };
    let out = engine::run_program_with(CPS, &mch, &plasma_stream(), &json!(null), &id).expect("runs");
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert!(
        out.program.lines().any(|l| l == "(- MSG, operator torch inspection)"),
        "expected guarded comment in:\n{}",
        out.program
    );
    assert!(
        out.program.lines().any(|l| l == "(- DEBUG, test plasma feed)"),
        "expected guarded comment in:\n{}",
        out.program
    );
}

// ---- #4230: extended work offsets and the end-unit word -------------------
// Provenance: Tormach's public 1300PL operator's manuals (UM10720, UM10770:
// the work offset tables and the unit words) and the LinuxCNC G-code
// reference (G54-G59.3, G54.1 P). Original clean-room expectations.

/// One plasma section at 1-based work offset `n`, posted with `opts`.
fn post_offset(n: u32, opts: Value) -> engine::PostOutput {
    let mch: Value = serde_json::from_str(MACHINE_JSON).expect("mch json");
    let stated = format!("PARAM WorkOffset {n}\n");
    let text: String = plasma_stream()
        .lines()
        .map(|l| if l.starts_with("PARAM WorkOffset ") { stated.clone() } else { format!("{l}\n") })
        .collect();
    assert!(text.contains(&stated), "the fixture states the offset:\n{text}");
    engine::run_with(CPS, &mch, &text, &opts).expect("runs")
}

/// The whole program of that section, with `wcs` as its offset block and
/// `tail` as the blocks after the last G30.
fn golden(wcs: &str, unit: &str, tail: &str) -> String {
    [
        "(Tormach 1300PL)",
        unit,
        "G90 G91.1 G94 G17 G40 G49 G80",
        "G64 P0.005 Q0.005",
        "(SETUP: Table)",
        "(OPERATION: Cut1)",
        "(T1 Torch - PLASMA TORCH - KERF 1.5)",
        wcs,
        "G43 H1",
        "G30",
        tail,
    ]
    .join("\n")
}

#[test]
fn plasma_offsets_seven_to_nine_post_as_g59_1_to_g59_3() {
    for (n, word) in [(7, "G59.1"), (8, "G59.2"), (9, "G59.3")] {
        let out = post_offset(n, json!(null));
        assert!(out.warnings.is_empty(), "offset {n}: {:?}", out.warnings);
        assert_eq!(out.program, golden(word, "G21", "M30\n"), "offset {n}");
    }
}

#[test]
fn plasma_offsets_above_nine_post_as_g54_1_p() {
    for n in [10, 500] {
        let out = post_offset(n, json!(null));
        assert!(out.warnings.is_empty(), "offset {n}: {:?}", out.warnings);
        assert_eq!(out.program, golden(&format!("G54.1 P{n}"), "G21", "M30\n"), "offset {n}");
    }
}

#[test]
fn plasma_offset_past_the_maximum_is_refused_by_setup_name() {
    let out = post_offset(501, json!(null));
    assert!(
        out.warnings.iter().any(|w| w.contains("setup Table") && w.contains("work offset 501") && w.contains("1-500")),
        "{:?}",
        out.warnings
    );
    assert!(!out.program.contains("P501"), "no word for a refused offset:\n{}", out.program);
}

#[test]
fn plasma_writes_the_end_unit_word_before_m30() {
    let mm = post_offset(1, json!({ "Units": "mm", "EndUnits": "inch" }));
    assert!(mm.warnings.is_empty(), "{:?}", mm.warnings);
    assert_eq!(mm.program, golden("G54", "G21", "G20\nM30\n"));
    let inch = post_offset(1, json!({ "Units": "inch", "EndUnits": "mm" }));
    assert!(inch.warnings.is_empty(), "{:?}", inch.warnings);
    assert_eq!(inch.program, golden("G54", "G20", "G21\nM30\n").replace("KERF 1.5", "KERF 0.0591"));
    // The same unit asks for no word: the program is the plain one.
    for unit in ["mm", "inch"] {
        let plain = post_offset(1, json!({ "Units": unit }));
        let same = post_offset(1, json!({ "Units": unit, "EndUnits": unit }));
        assert_eq!(same.program, plain.program, "{unit}");
    }
}
