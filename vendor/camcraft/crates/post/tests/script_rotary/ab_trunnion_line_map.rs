//! The engine's line map after the non-RTCP trunnion pass: a program line names the record of the stream it came
//! from. The pass does not post a move that goes nowhere, and writes a turning move as several; counted in the
//! pass's own records, a line after such a move named a record of the pass's output, not the stream's (here the
//! last G1 named record 74; the stream's last move is record 9), and a viewer that follows the map highlighted the
//! wrong move.
//!
//! Provenance: our own synthetic machine (the AC test trunnion with its platter renamed B) and the AC pass tests'
//! points.
//!
//! Gate map: covers post::engine (line_map, blocks), post::trunnion_ik.

use crate::ab_trunnion_pass::{trunnion, HAAS};
use crate::ac_trunnion_pass::POINTS;
use camcraft_post::post::cnc::{self, Record};
use camcraft_post::post::engine;
use serde_json::json;

/// One section: a rapid, two feeds, the second feed again (zero motion: not posted), then a third feed. The
/// program's last feed is the stream's last move, and its line says so.
#[test]
fn a_line_names_its_own_record_after_a_move_the_pass_did_not_post() {
    let w = |p: &([f64; 3], [f64; 3])| {
        let m = |v: f64| (v * 1000.0).round() as i64;
        format!("X {} Y {} Z {} A {} B {} C {}", m(p.0[0]), m(p.0[1]), m(p.0[2]), m(p.1[0]), m(p.1[1]), m(p.1[2]))
    };
    let [p0, p1, p2, p3] = POINTS;
    let text = format!(
        "; HSMW-CNC v1\nPARAM OperationName S5\nPARAM SectionMode simultaneous 5-axis\nTOOL 1 BALL6\nPARAM SpindleSpeed 8000\nSECTION\n\
         Rapid {}\nFeed {} F 500000\nFeed {} F 500000\nFeed {} F 500000\nFeed {} F 500000\nENDSECTION\n",
        w(&p0),
        w(&p1),
        w(&p2),
        w(&p2),
        w(&p3)
    );
    let records = cnc::parse(&text).expect("parses");
    let last_move = records.iter().rposition(|r| matches!(r, Record::Move(_))).expect("a move");
    let out = engine::run_with(HAAS, &trunnion("B", "tool_rh"), &text, &json!({ "Units": "mm" })).expect("posts");
    let feeds = |l: &str| l.split('(').next().unwrap_or("").split_whitespace().any(|t| t == "G1");
    let line = out.program.lines().enumerate().filter(|(_, l)| feeds(l)).map(|(i, _)| i).last().expect("a G1");
    let named = out.line_map.iter().find(|m| m.line == line).and_then(|m| m.record);
    assert_eq!(named, Some(last_move), "the last G1 (line {line}) is the stream's record {last_move}\n{}", out.program);
    let traced = out.blocks.iter().find(|b| b.first <= line && line < b.last).and_then(|b| b.record);
    assert_eq!(traced, Some(last_move), "and the trace's block says the same\n{}", out.program);
}
