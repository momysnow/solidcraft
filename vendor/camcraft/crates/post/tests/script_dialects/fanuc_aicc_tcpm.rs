//! #3321: AI contour control (G05.1 Q1) is off when the Fanuc post
//! commands the TCPM arm (G43.4) or a G31 skip. The G43.4 arm is bracketed
//! by G05.1 Q0 and a new G05.1 Q1, so the leaned cut keeps AICC.
//!
//! Provenance: Fanuc G05.1 Q1 R / Q0 form from the machine owner's own
//! programs (31i-A5 Robodrill, issue #2603); RS-274 / FANUC tool centre
//! point control (G43.4 / G49) as the post scripts already implement it;
//! our own design notes only.
//!
//! Gate map: covers assets/posts/fanuc.cps, camcraft_post::post::engine, post::dump.

use camcraft_post::cl::{Move, MoveKind, Toolpath};
use camcraft_post::geometry::Point3;
use camcraft_post::post::{self, cnc, engine, Dump};
use serde_json::{json, Value};
use std::path::Path;

fn read(rel: &str) -> String {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../").join(rel);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{rel}: {e}"))
}

fn tilthead() -> Value {
    post::machine::mirror(&camcraft_post::machine::parse_mch(&read("assets/machines/tilthead.mch")).expect("tilthead"))
}

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3 { x, y, z }
}

/// Upright down to the part, one feed leaned 20 degrees about Y, the exit.
fn leaned_stream() -> String {
    let up = [0.0, 0.0, 1.0];
    let (s, c) = (20f64.to_radians().sin(), 20f64.to_radians().cos());
    let lean = [s, 0.0, c];
    let path = Toolpath::new(vec![
        Move::new(MoveKind::Rapid, p(0.0, 0.0, 50.0), p(0.0, 0.0, 20.0), None).with_axis(up),
        Move::new(MoveKind::Rapid, p(0.0, 0.0, 20.0), p(0.0, 0.0, 5.0), None).with_axis(up),
        Move::new(MoveKind::Feed, p(0.0, 0.0, 5.0), p(0.0, 0.0, 0.0), Some(300.0)).with_axis(up),
        Move::new(MoveKind::Feed, p(0.0, 0.0, 0.0), p(10.0, 0.0, 0.0), Some(500.0)).with_axis(lean),
        Move::new(MoveKind::Rapid, p(10.0, 0.0, 0.0), p(10.0, 0.0, 20.0), None).with_axis(lean),
    ]);
    let d = Dump {
        op_name: "Lean1",
        tool_number: 1,
        tool_name: "BN-0600",
        tool_diameter: 6.0,
        rpm: 8000.0,
        clearance_z: 20.0,
        retract_z: 10.0,
        top_z: 0.0,
        wcs: 1,
        origin: [0.0; 3],
        stock: [-50.0, 50.0, -50.0, 50.0],
        stock_top_z: 0.0,
        ..Default::default()
    };
    cnc::serialize(&post::dump(&path, &d))
}

/// For each line: is AICC armed after it (the last G05.1 so far is Q1)?
fn armed_at(lines: &[&str]) -> Vec<bool> {
    let mut on = false;
    lines
        .iter()
        .map(|l| {
            if l.contains("G05.1 Q1") {
                on = true;
            } else if l.contains("G05.1 Q0") {
                on = false;
            }
            on
        })
        .collect()
}

#[test]
fn fanuc_aicc_is_off_at_the_g43_4_arm_and_back_on_for_the_cut() {
    let out = engine::run_with(&read("assets/posts/fanuc.cps"), &tilthead(), &leaned_stream(), &json!({ "aiContourControl": true }))
        .expect("posts");
    let prog = &out.program;
    assert!(out.warnings.is_empty(), "{:?}\n{prog}", out.warnings);
    let lines: Vec<&str> = prog.lines().collect();
    let arm = lines.iter().position(|l| l.contains("G43.4")).unwrap_or_else(|| panic!("the lean arms TCPM:\n{prog}"));
    let armed = armed_at(&lines);
    assert!(arm > 0 && !armed[arm - 1], "G05.1 Q0 before G43.4:\n{prog}");
    assert!(lines[arm - 1].contains("G05.1 Q0"), "the off is the block before the arm:\n{prog}");
    assert!(lines.get(arm + 1).is_some_and(|l| l.contains("G05.1 Q1 R5")), "AICC on again after the arm:\n{prog}");
    // The leaned feed runs under AICC; no G43.4 or G49 is written while it is armed.
    let lean = (arm..lines.len())
        .find(|&i| lines[i].split_whitespace().any(|w| w.starts_with('B') && w != "B0."))
        .unwrap_or_else(|| panic!("a leaned move:\n{prog}"));
    assert!(armed[lean], "the leaned move runs under AICC:\n{prog}");
    for (i, l) in lines.iter().enumerate() {
        let before = i > 0 && armed[i - 1];
        assert!(!(before && (l.contains("G43.4") || l.contains("G49"))), "line {i} under AICC: {l}\n{prog}");
    }
    let ons = lines.iter().filter(|l| l.contains("G05.1 Q1")).count();
    let offs = lines.iter().filter(|l| l.contains("G05.1 Q0")).count();
    assert_eq!(ons, offs, "each on has its off:\n{prog}");
}

/// A probing move in a section whose spindle runs (not a touch-probe
/// section, so AICC arms): the G31 skip is written with AICC off.
const SPUN_PROBE: &str = "; HSMW-CNC v1
PARAM StartX 10.000000
PARAM StartY 10.000000
PARAM StartZ 10.000000
PARAM OperationName Touch
PARAM SpindleSpeed 1000
PARAM WorkOffset 1
PARAM ClearancePlane 10.000000
PARAM RetractPlane 3.000000
TOOL 1 PROBE
SECTION
GUARD 10000 10000 5000 F 300000
TOUCH 10000 10000 -5000 EXPECT 10000 10000 0 F 30000 M -
RETREAT 0 0 1000 EXPECT 10000 10000 1000 F 300000
ENDSECTION
";

#[test]
fn fanuc_aicc_is_off_at_each_g31_skip() {
    let vmc: Value = serde_json::from_str(&read("assets/machines/3axis-vmc.mch")).expect("vmc machine json");
    let out = engine::run_with(&read("assets/posts/fanuc.cps"), &vmc, SPUN_PROBE, &json!({ "aiContourControl": true })).expect("posts");
    let prog = &out.program;
    assert!(prog.contains("G05.1 Q1"), "the spun section arms AICC:\n{prog}");
    let lines: Vec<&str> = prog.lines().collect();
    let armed = armed_at(&lines);
    let skips: Vec<usize> = lines.iter().enumerate().filter(|(_, l)| l.contains("G31")).map(|(i, _)| i).collect();
    assert_eq!(skips.len(), 2, "the guard and the touch:\n{prog}");
    for i in skips {
        assert!(i > 0 && !armed[i - 1], "G31 at line {i} under AICC:\n{prog}");
    }
}
