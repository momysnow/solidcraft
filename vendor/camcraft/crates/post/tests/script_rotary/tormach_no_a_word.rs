//! #2473: a move with no A word inside an operation indexed away from A0
//! is refused by name; the post never turns A back to 0 on it.
//! Provenance: original record streams over our microARC machine and post.
//!
//! Gate map (M4.4): covers assets/posts/tormach.cps, camcraft_post::post::engine,
//! camcraft_post::post::machine.

use camcraft_post::cl::{CycleKind, MoveKind};
use camcraft_post::machine::parse_mch;
use camcraft_post::post::{self, cnc, engine, machine, probe_rec};
use serde_json::json;

const POST: &str = include_str!("../../../../assets/posts/tormach.cps");
const MICROARC: &str = include_str!("../../../../assets/machines/tormach-770mx-microarc4.mch");

fn mv(kind: MoveKind, z: f64, abc: Option<[f64; 3]>) -> cnc::Record {
    let feed = (kind != MoveKind::Rapid).then_some(600.0);
    cnc::Record::Move(cnc::MoveRec {
        kind,
        x: 0.0,
        y: 0.0,
        z,
        feed,
        center: None,
        ccw: false,
        plane: Default::default(),
        abc,
    })
}

/// One operation: its moves, after the tool, spindle and planes it needs.
fn section(name: &str, moves: Vec<cnc::Record>) -> Vec<cnc::Record> {
    let mut records = vec![
        cnc::Record::Param {
            name: "OperationName".into(),
            value: json!(name),
        },
        cnc::Record::Param {
            name: "SpindleSpeed".into(),
            value: json!(6000),
        },
        cnc::Record::Param {
            name: "ClearancePlane".into(),
            value: json!(40.0),
        },
        cnc::Record::Param {
            name: "RetractPlane".into(),
            value: json!(20.0),
        },
        cnc::Record::Param {
            name: "WorkOffset".into(),
            value: json!("G54"),
        },
        cnc::Record::Tool {
            number: 3,
            name: "BALL".into(),
        },
        cnc::Record::Section { begin: true },
    ];
    records.extend(moves);
    records.push(cnc::Record::Section { begin: false });
    records
}

fn run_records(records: &[cnc::Record]) -> engine::PostOutput {
    let mch = machine::mirror(&parse_mch(MICROARC).expect("shipped microARC parses"));
    engine::run_with(POST, &mch, &cnc::serialize(records), &json!({"Units": "mm"})).expect("post runs")
}

fn run(moves: Vec<cnc::Record>) -> engine::PostOutput {
    run_records(&section("Index", moves))
}

#[test]
fn an_unmarked_axisless_section_after_a90_is_refused_before_motion() {
    let a90 = Some([90.0, 0.0, 0.0]);
    let mut records = section("Index", vec![mv(MoveKind::Rapid, 30.0, a90), mv(MoveKind::Feed, 10.0, a90)]);
    records.extend(section("Next", vec![mv(MoveKind::Rapid, 31.0, None), mv(MoveKind::Feed, 7.0, None)]));
    let out = run_records(&records);
    assert!(
        out.warnings.iter().any(|w| w.contains("operation Next states no A angle")),
        "warnings: {:?}\n{}",
        out.warnings,
        out.program
    );
    assert_eq!(angles(&out.program), [90.0], "{}", out.program);
    assert!(
        !out.program.split_whitespace().any(|w| matches!(w, "Z31" | "Z7")),
        "the second section moved:\n{}",
        out.program
    );
}

/// The A words of the program's blocks (comments skipped).
fn angles(program: &str) -> Vec<f64> {
    program
        .lines()
        .filter(|line| !line.starts_with('('))
        .flat_map(str::split_whitespace)
        .filter_map(|word| word.strip_prefix('A').and_then(|a| a.parse().ok()))
        .collect()
}

/// An operation indexed to A90, then one record with no A word.
fn indexed_then_bare(record: cnc::Record) -> engine::PostOutput {
    let a90 = Some([90.0, 0.0, 0.0]);
    run(vec![
        mv(MoveKind::Rapid, 30.0, a90),
        mv(MoveKind::Feed, 10.0, a90),
        record,
    ])
}

fn assert_refused_without_a0(out: &engine::PostOutput, kind: &str) {
    let warning = out.warnings.join("\n");
    assert!(
        warning.contains(&format!("{kind} in operation Index states no A angle while the operation holds A")),
        "{warning}"
    );
    assert!(
        warning.contains("holds A90") || warning.contains("holds A-90"),
        "{warning}"
    );
    let posted = angles(&out.program);
    assert!(!posted.is_empty(), "the section indexes A first:\n{}", out.program);
    assert!(
        posted.iter().all(|a| (a.abs() - 90.0).abs() < 1e-9),
        "A never turns back to 0: {posted:?}\n{}",
        out.program
    );
}

#[test]
fn a_rapid_with_no_a_word_in_an_indexed_operation_is_refused() {
    assert_refused_without_a0(&indexed_then_bare(mv(MoveKind::Rapid, 5.0, None)), "move");
}

#[test]
fn a_linear_move_with_no_a_word_in_an_indexed_operation_is_refused() {
    assert_refused_without_a0(&indexed_then_bare(mv(MoveKind::Feed, 5.0, None)), "move");
}

#[test]
fn an_arc_with_no_a_word_in_an_indexed_operation_is_refused() {
    let arc = cnc::MoveRec {
        kind: MoveKind::Feed, x: 5.0, y: 5.0, z: 10.0, feed: Some(600.0),
        center: Some((0.0, 5.0)), ccw: true, plane: Default::default(), abc: None,
    };
    let out = indexed_then_bare(cnc::Record::Move(arc));
    assert_refused_without_a0(&out, "arc move");
    assert!(!out.program.split_whitespace().any(|w| matches!(w, "G2" | "G3")), "{}", out.program);
}

#[test]
fn a_canned_cycle_with_no_a_word_in_an_indexed_operation_is_refused() {
    let drill = cnc::CycleRec {
        kind: CycleKind::Drill, x: 0.0, y: 0.0, entry_z: 10.0, r_z: 5.0,
        bottom_z: -2.0, peck: 0.0, dwell: 0.0, first_move: 2, feed: Some(100.0),
    };
    let out = indexed_then_bare(cnc::Record::Cycle(drill));
    assert_refused_without_a0(&out, "canned cycle");
    assert!(!out.program.split_whitespace().any(|w| w == "G81"), "{}", out.program);
}

fn touch() -> cnc::Record {
    cnc::Record::Touch(probe_rec::TouchRec {
        target: [0.0, 0.0, 3.0], expect: [0.0, 0.0, 4.0], feed: 60.0, measure: Some(0),
    })
}

#[test]
fn a_probe_with_no_a_word_in_an_indexed_operation_is_refused() {
    let guard = cnc::Record::Guard(probe_rec::GuardRec { to: [0.0, 0.0, 5.0], feed: 60.0 });
    for probe in [touch(), guard] {
        let out = indexed_then_bare(probe);
        assert_refused_without_a0(&out, "probe move");
        assert!(!out.program.split_whitespace().any(|w| matches!(w, "G38.2" | "G38.3")), "{}", out.program);
    }
}

#[test]
fn an_empty_upright_section_cannot_clear_the_previous_pose_or_declare_the_next_section_upright() {
    let a90 = Some([90.0, 0.0, 0.0]);
    let mut records = section("Index", vec![mv(MoveKind::Rapid, 30.0, a90)]);
    let mut empty = section("Empty", vec![]);
    post::set_section_mode(&mut empty, post::SectionMode::ThreeAxis);
    records.extend(empty);
    let retreat = cnc::Record::Retreat(probe_rec::RetreatRec {
        delta: [0.0, 0.0, 1.0], expect: [0.0, 0.0, 5.0], feed: 60.0,
    });
    let result = cnc::Record::Found(probe_rec::FoundRec {
        set_wcs: Some(0), tol_mm: 0.1,
        axes: vec![probe_rec::FoundAxisRec { axis: 2, expected: 4.0, measures: vec![0] }],
    });
    records.extend(section("Next", vec![touch(), retreat, result, mv(MoveKind::Rapid, 7.0, Some([45.0, 0.0, 0.0]))]));
    let out = run_records(&records);
    assert!(
        out.warnings.iter().any(|w| w.contains("probe move in operation Next states no A angle after A90")),
        "{:?}\n{}", out.warnings, out.program
    );
    assert_eq!(angles(&out.program), [90.0], "{}", out.program);
    assert!(!out.program.split_whitespace().any(|w| matches!(w, "G38.2" | "G91" | "G10")), "{}", out.program);
    assert!(!out.program.contains("#190="), "the refused trip produced a deviation:\n{}", out.program);
}

/// A stream that states its turn to A0 keeps posting: after the A0 word
/// the operation holds A0, and a move with no A word stays upright.
#[test]
fn a_stated_turn_to_a0_then_a_move_with_no_a_word_still_posts() {
    let out = run(vec![
        mv(MoveKind::Rapid, 30.0, Some([90.0, 0.0, 0.0])),
        mv(MoveKind::Feed, 10.0, Some([90.0, 0.0, 0.0])),
        mv(MoveKind::Feed, 10.0, Some([0.0, 0.0, 0.0])),
        mv(MoveKind::Feed, 5.0, None),
    ]);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert_eq!(angles(&out.program).last(), Some(&0.0), "{}", out.program);
}
