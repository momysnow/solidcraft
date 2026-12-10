//! The Haas post's airTest option (#5320): an empty spindle moves X Y Z and
//! A together and nothing cuts, as in an air-cut test (#5315). No T.. M6, no G43,
//! no spindle start and no coolant; M5 before the first move; feeds with the
//! spindle stopped are posted, G93 where they turn A. A stream made for a
//! tool (a tool change, a spindle speed above 0, a canned cycle) is refused
//! wherever the record stands in the stream, never posted without them.
//! Without the option the same stream is refused as feeds with the
//! spindle stopped (#1359): the option is what lets it by. The command-line
//! post states the program's number and comment (#258), as the app does,
//! and refuses a number outside 1-99999; it never posts another number.
//!
//! Provenance: our own synthetic stream on the shipped HRT210 machine.
//!
//! Gate map (M4.4): covers haas.cps (onOpen, onToolChange, onSpindleSpeed,
//! startPreamble, spindleStopped, onCycle, tapPitchHolds, progNo, oWord,
//! endPreamble), post::engine, the post bin's --program / --comment.

use camcraft_post::machine::parse_mch;
use camcraft_post::post::js::ProgramId;
use camcraft_post::post::{engine, machine};
use serde_json::json;
use std::path::{Path, PathBuf};
use std::process::Command;

fn repo(rel: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(rel)
}

fn read(rel: &str) -> String {
    std::fs::read_to_string(repo(rel)).unwrap_or_else(|e| panic!("{rel}: {e}"))
}

/// One operation: a rapid to the start, then two feeds that turn the
/// tool's angle (millidegrees) while X Y Z move. `head` goes before the
/// SECTION: a TOOL record or a spindle speed.
fn stream(head: &str) -> String {
    format!(
        "; HSMW-CNC v1\nPARAM WorkOffset 1\nPARAM OperationName AIR\n{head}SECTION AIR\n\
         Rapid X -50000 Y 20000 Z 250000 A -60000 B 0 C 0\n\
         Feed X -51000 Y 21000 Z 249000 F 120000 A -59000 B 0 C 0\n\
         Feed X -52000 Y 22000 Z 248000 F 120000 A -58000 B 0 C 0\nENDSECTION\n"
    )
}

/// The same operation with `inside` after the SECTION record, before the
/// first move: a record that stands inside the section.
fn stream_inside(inside: &str) -> String {
    stream("").replacen("SECTION AIR\n", &format!("SECTION AIR\n{inside}"), 1)
}

fn post_stream(stream: &str, air: bool) -> Result<engine::PostOutput, String> {
    let m = parse_mch(&read("assets/machines/haas-vf2-hrt210.mch")).expect("the machine");
    let opts = json!({ "Units": "mm", "airTest": air });
    engine::run_with(&read("assets/posts/haas.cps"), &machine::mirror(&m), stream, &opts).map_err(|e| e.to_string())
}

fn post(head: &str, air: bool) -> Result<engine::PostOutput, String> {
    post_stream(&stream(head), air)
}

/// The command-line post on `stream` with the airTest option and `extra`
/// arguments: (success, the program file's text or "", stderr).
fn cli(tag: &str, stream: &str, extra: &[&str]) -> (bool, String, String) {
    let dir = std::env::temp_dir().join(format!("camcraft_air_test_{tag}_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("temp dir");
    let (cnc, nc) = (dir.join("air.cnc"), dir.join("air.nc"));
    std::fs::write(&cnc, stream).expect("write the stream");
    let r = Command::new(env!("CARGO_BIN_EXE_post"))
        .args(["--machine"])
        .arg(repo("assets/machines/haas-vf2-hrt210.mch"))
        .args(["--units", "mm", "--option", "airTest=true"])
        .args(extra)
        .arg(repo("assets/posts/haas.cps"))
        .arg(&cnc)
        .arg(&nc)
        .output()
        .expect("run post");
    let program = std::fs::read_to_string(&nc).unwrap_or_default();
    let _ = std::fs::remove_dir_all(&dir);
    (r.status.success(), program, String::from_utf8_lossy(&r.stderr).into_owned())
}

/// The program's blocks as words, comments dropped.
fn blocks(program: &str) -> Vec<Vec<String>> {
    program
        .lines()
        .map(|l| l.split('(').next().unwrap_or("").split_whitespace().map(str::to_owned).collect())
        .collect()
}

fn moves(ws: &[String]) -> bool {
    ws.iter().any(|w| w.len() > 1 && matches!(&w[..1], "X" | "Y" | "Z"))
}

#[test]
fn an_air_test_moves_with_no_tool_and_the_spindle_stopped() {
    let out = post("", true).expect("an air test posts");
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert!(out.program.contains("(AIR TEST - SPINDLE EMPTY AND STOPPED - NOTHING CUTS)"), "{}", out.program);
    let bs = blocks(&out.program);
    for ws in &bs {
        for w in ws {
            assert!(
                !matches!(w.as_str(), "M6" | "G43" | "M3" | "M4" | "M8" | "M88") && !w.starts_with('S'),
                "{w} in an air test:\n{}",
                out.program
            );
        }
    }
    let stop = bs.iter().position(|ws| ws.iter().any(|w| w == "M5")).expect("M5");
    let first = bs.iter().position(|ws| moves(ws)).expect("a move");
    assert!(stop < first, "M5 after the first move:\n{}", out.program);
    let turning: Vec<&Vec<String>> = bs.iter().filter(|ws| ws.iter().any(|w| w == "G1") && ws.iter().any(|w| w.starts_with('A'))).collect();
    assert!(turning.len() >= 2 && turning[0].iter().any(|w| w == "G93"), "{}", out.program);
    assert!(turning.iter().all(|ws| ws.iter().any(|w| w.starts_with('F'))), "a G93 block without F:\n{}", out.program);
    let g94 = bs.iter().rposition(|ws| ws.iter().any(|w| w == "G94")).expect("G94");
    let last_turn = bs.iter().rposition(|ws| ws.iter().any(|w| w == "G1") && ws.iter().any(|w| w.starts_with('A'))).expect("a turn");
    assert!(g94 > last_turn, "the program leaves G93 on:\n{}", out.program);
}

#[test]
fn without_the_option_the_same_stream_is_refused_as_a_stopped_spindle() {
    let out = post("", false).expect("the post runs");
    assert!(out.warnings.iter().any(|w| w.contains("spindle stopped")), "{:?}", out.warnings);
    assert!(!out.program.contains("G93"), "{}", out.program);
}

#[test]
fn a_tool_change_or_a_spindle_start_refuses_the_air_test() {
    let tool = post("TOOL 20 PROBE\n", true).expect_err("a tool change is refused");
    assert!(tool.contains("air test") && tool.contains("T20"), "{tool}");
    let spin = post("PARAM SpindleSpeed 1000\n", true).expect_err("a spindle start is refused");
    assert!(spin.contains("nothing turns"), "{spin}");
}

/// The refusal does not depend on where the record stands: a TOOL record
/// inside the section, after it, or in a stream with no SECTION at all is
/// refused as the one before the SECTION is.
#[test]
fn a_tool_change_anywhere_in_the_stream_refuses_the_air_test() {
    let inside = stream_inside("TOOL 20 PROBE\n");
    let after = format!("{}TOOL 20 PROBE\n", stream(""));
    let bare = stream_inside("TOOL 20 PROBE\n").replace("SECTION AIR\n", "").replace("ENDSECTION\n", "");
    for (at, s) in [("inside", &inside), ("after", &after), ("no section", &bare)] {
        let e = post_stream(s, true).expect_err("a tool change is refused");
        assert!(e.contains("air test") && e.contains("T20"), "{at}: {e}");
    }
    let (ok, program, err) = cli("tool", &inside, &[]);
    assert!(!ok && program.is_empty(), "posted with a tool change inside the section:\n{program}");
    assert!(err.contains("air test") && err.contains("T20"), "{err}");
}

/// A spindle start is refused wherever it stands. A stated 0 rpm starts
/// nothing: it is not refused.
#[test]
fn a_spindle_start_anywhere_in_the_stream_refuses_the_air_test() {
    let inside = stream_inside("PARAM SpindleSpeed 1000\n");
    let after = format!("{}PARAM SpindleSpeed 1000\n", stream(""));
    let bare = stream_inside("PARAM SpindleSpeed 1000\n").replace("SECTION AIR\n", "").replace("ENDSECTION\n", "");
    for (at, s) in [("inside", &inside), ("after", &after), ("no section", &bare)] {
        let e = post_stream(s, true).expect_err("a spindle start is refused");
        assert!(e.contains("air test") && e.contains("nothing turns"), "{at}: {e}");
    }
    let (ok, program, err) = cli("spin", &inside, &[]);
    assert!(!ok && program.is_empty(), "posted with a spindle start inside the section:\n{program}");
    assert!(err.contains("nothing turns"), "{err}");
    let stopped = post_stream(&stream_inside("PARAM SpindleSpeed 0\n"), true).expect("0 rpm starts nothing");
    assert!(stopped.warnings.is_empty(), "{:?}", stopped.warnings);
    assert!(!blocks(&stopped.program).iter().flatten().any(|w| matches!(w.as_str(), "M3" | "M4")), "{}", stopped.program);
}

/// The same operation with a canned cycle of `kind` after its first rapid.
fn cycle_stream(kind: &str) -> String {
    let rapid = "Rapid X -50000 Y 20000 Z 250000 A -60000 B 0 C 0\n";
    let cycle = format!("CYCLE {kind} X 0 Y 0 Z -5000 R 2000 ENTRY 5000 F 100000 AT 1\n");
    stream("").replacen(rapid, &format!("{rapid}{cycle}"), 1)
}

/// A tapping cycle (G84 / G74) starts the spindle itself, so the M5 of an
/// air test does not hold through it; the boring cycles stop, orient or
/// restart it. No canned cycle is verified with the spindle empty: each is
/// refused by name, and no program is written.
#[test]
fn every_canned_cycle_refuses_the_air_test() {
    for kind in ["TAP", "SPOT", "DRILL", "PECK", "DEEP", "BORE", "BACKBORE", "REAM", "FINEBORE"] {
        let e = post_stream(&cycle_stream(kind), true).expect_err("a canned cycle is refused");
        assert!(e.contains("air test") && e.contains(&format!("canned cycle ({kind})")), "{kind}: {e}");
    }
}

#[test]
fn a_tapping_cycle_in_an_air_test_writes_no_program() {
    let (ok, program, err) = cli("tap", &cycle_stream("TAP"), &[]);
    assert!(!ok, "the command-line post accepted a tapping cycle in an air test:\n{program}");
    assert!(program.is_empty(), "a program was written:\n{program}");
    assert!(err.contains("air test") && err.contains("canned cycle (TAP)"), "{err}");
}

/// A touch probe's section feeds with the spindle stopped (#574), so the
/// stopped-spindle refusal lets it by. A tapping cycle there has no speed
/// and would start the spindle itself: refused by name, no G84 posted.
#[test]
fn a_tapping_cycle_with_no_spindle_speed_is_refused() {
    let s = "; HSMW-CNC v1\nPARAM WorkOffset 1\nPARAM OperationName PROBE\nPARAM SpindleSpeed 0\n\
             PARAM ToolKind touch probe\nPARAM ClearancePlane 40\nPARAM RetractPlane 10\nSECTION PROBE\n\
             Rapid X 0 Y 0 Z 10000\nCYCLE TAP X 0 Y 0 Z -5000 R 2000 ENTRY 5000 F 100000 AT 1\nENDSECTION\n";
    let out = post_stream(s, false).expect("the post runs");
    assert!(out.warnings.iter().any(|w| w.contains("(tap) with no spindle speed")), "{:?}\n{}", out.warnings, out.program);
    assert!(!blocks(&out.program).iter().flatten().any(|w| w == "G84" || w == "G74"), "{}", out.program);
}

/// `--program` at its bounds on the Haas post: 0 and 100000 are refused
/// and nothing is written; 1 and 99999 post their own O-word. A refused
/// number is never replaced by another one.
#[test]
fn the_program_number_is_refused_outside_1_to_99999_and_never_replaced() {
    let s = stream("");
    for (n, o_word) in [("1", "O00001"), ("99999", "O99999")] {
        let (ok, program, err) = cli(&format!("o{n}"), &s, &["--program", n]);
        assert!(ok, "--program {n}: {err}");
        assert!(program.lines().nth(1).is_some_and(|l| l.split(' ').next() == Some(o_word)), "--program {n}:\n{program}");
    }
    for (n, why) in [("0", "--program 0 is not a program number"), ("100000", "program number 100000 is outside O00001-O99999")] {
        let (ok, program, err) = cli(&format!("o{n}"), &s, &["--program", n]);
        assert!(!ok, "--program {n} was accepted:\n{program}");
        assert!(program.is_empty(), "--program {n} wrote a program:\n{program}");
        assert!(err.contains(why), "--program {n}: {err}");
    }
}

/// The script's own door: a host that states program 0 is refused by the
/// Haas post by name. It does not post O00001.
#[test]
fn the_haas_post_refuses_a_stated_program_number_0() {
    let m = parse_mch(&read("assets/machines/haas-vf2-hrt210.mch")).expect("the machine");
    let opts = json!({ "Units": "mm", "airTest": true });
    let run = |number: u32| {
        let id = ProgramId { number, numbered: true, comment: String::new(), notes: Vec::new() };
        engine::run_program_with(&read("assets/posts/haas.cps"), &machine::mirror(&m), &stream(""), &opts, &id)
            .map_err(|e| e.to_string())
    };
    let zero = run(0).expect_err("program 0 is refused");
    assert!(zero.contains("program number 0 is outside O00001-O99999"), "{zero}");
    let one = run(1).expect("program 1 posts");
    assert!(one.program.lines().nth(1).is_some_and(|l| l.starts_with("O00001")), "{}", one.program);
}

#[test]
fn the_command_line_post_states_the_program_number_and_comment() {
    let (ok, program, err) = cli("cli", &stream(""), &["--program", "1234", "--comment", "AIR CHECK"]);
    assert!(ok, "{err}");
    assert!(program.lines().nth(1) == Some("O01234 (AIR CHECK)"), "{program}");
    let bad = Command::new(env!("CARGO_BIN_EXE_post")).args(["--program", "two", "a", "b", "c"]).output().expect("run post");
    assert!(!bad.status.success() && String::from_utf8_lossy(&bad.stderr).contains("whole number"));
}
