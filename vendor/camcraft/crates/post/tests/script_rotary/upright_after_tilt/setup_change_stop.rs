//! #4511: a setup-change stop (M0 / M1) after a tilted section cancels
//! G43.4 before it lifts Z. A reference return under TCPM is not a safe
//! lift: FANUC B-63944EN/02, Safety Precautions warning 12, tells the
//! programmer to cancel compensation before a reference return, and
//! FANUC A-79348E p.27 says a G49 can move the tool by its offset.
//!
//! #4511 review: a bare G49 can move the tool by that offset, and tip
//! clearance alone does not prove a safe envelope. Fanuc cancels only at
//! a verified clearance exit on a machine that declares cancellation
//! verified for its installation. Every other case is refused by name.
//!
//! Provenance: our synthetic streams and the two posts' own Go-home
//! order; public control manuals cited in docs/decisions/4511-*.md.
//! Gate map: covers assets/posts/fanuc.cps and doosan-dnm.cps (afterOp).

use super::{dump_of, read, tilted_path, tilthead, upright_path};
use camcraft_post::cl::Toolpath;
use camcraft_post::post::{AfterOperation, Dump, cnc, dump, engine};
use serde_json::{Value, json};

/// The machine-file declaration the Fanuc post requires before G49.
const VERIFIED_OPTION: &str = "tcp-cancellation-verified";

/// State the installation declaration on a machine value. The fact rides
/// the existing controller.identity.installed_options field; no schema
/// change is needed.
fn declare(m: &mut Value) {
    m["controller"]["identity"] = json!({
        "model": "TEST TILT HEAD",
        "nc_software": "test-1",
        "installed_options": [VERIFIED_OPTION],
    });
}

fn verified_machine() -> Value {
    let mut m = tilthead();
    declare(&mut m);
    m
}

/// A machine whose Z stroke ends just above the section's exit height.
fn tight_machine() -> Value {
    let mut m = tilthead();
    let mut tightened = false;
    if let Some(axes) = m.pointer_mut("/kinematics/static/axes").and_then(Value::as_array_mut) {
        for a in axes.iter_mut() {
            if a.get("letter").and_then(Value::as_str) == Some("Z") {
                a["travel"] = json!([-30.0, 25.0]);
                tightened = true;
            }
        }
    }
    assert!(tightened, "the tilt-head machine states a Z travel");
    m
}

/// The tilted section asks for the stop and names the next setup; the
/// upright section that follows opens a new preamble.
fn stream_from(after: AfterOperation, path: &Toolpath) -> Vec<cnc::Record> {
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
        after,
        ..Default::default()
    };
    let mut r = dump(path, &d);
    r.insert(0, cnc::Record::Param { name: "SetupChange".into(), value: json!("Flip B") });
    r.extend(dump_of(&upright_path(), "Flat2", 1));
    r
}

fn stop_stream(after: AfterOperation) -> Vec<cnc::Record> {
    stream_from(after, &tilted_path())
}

/// The reviewer's probe: remove only the final clearance rapid from the
/// first section. The section then ends at the cut, not at a verified
/// clearance pose.
fn no_exit_stream(after: AfterOperation) -> Vec<cnc::Record> {
    let mut path = tilted_path();
    path.moves.pop();
    stream_from(after, &path)
}

fn words(l: &str) -> Vec<&str> {
    l.split_whitespace().filter(|w| !w.starts_with('N')).collect()
}

fn lift_at(w: &[&str]) -> bool {
    w.contains(&"G28") && w.iter().any(|v| *v == "Z0" || v.starts_with("Z"))
}

fn post(stem: &str, m: &Value, r: &[cnc::Record]) -> engine::PostOutput {
    engine::run_with(&read(&format!("assets/posts/{stem}.cps")), m, &cnc::serialize(r), &json!({ "rotaryBrake": true }))
        .unwrap_or_else(|e| panic!("{stem}: the stream posts or refuses by warning: {e}"))
}

/// A script error stops the post: no program is written at all.
fn refusal(stem: &str, m: &Value, r: &[cnc::Record]) -> String {
    engine::run_with(&read(&format!("assets/posts/{stem}.cps")), m, &cnc::serialize(r), &json!({ "rotaryBrake": true }))
        .expect_err("{stem}: the post must refuse by name, not write a program")
        .to_string()
}

/// Isolate the setup-change lift: the last M5 of the stopped section up
/// to and excluding the M0 / M1 that the operator sees.
fn lift_gap<'a>(lines: &'a [Vec<&'a str>], stop: &str, stem: &str, prog: &str) -> Vec<&'a [&'a str]> {
    let stop_at = lines.iter().position(|w| w.contains(&stop))
        .unwrap_or_else(|| panic!("{stem}: {stop} is written:\n{prog}"));
    let m5 = lines[..stop_at].iter().rposition(|w| w.contains(&"M5"))
        .unwrap_or_else(|| panic!("{stem}: the stopped section stops its spindle:\n{prog}"));
    lines[m5..stop_at].iter().map(Vec::as_slice).collect()
}

fn check_stop(stem: &str, m: &Value, after: AfterOperation, stop: &str) {
    let out = post(stem, m, &stop_stream(after));
    assert!(out.warnings.is_empty(), "{stem}: no refusal: {:?}\n{}", out.warnings, out.program);
    let prog = &out.program;
    let lines: Vec<Vec<&str>> = prog.lines().map(words).collect();
    let arm = lines.iter().position(|w| w.contains(&"G43.4"))
        .unwrap_or_else(|| panic!("{stem}: the tilted section arms TCPM:\n{prog}"));
    let gap = lift_gap(&lines, stop, stem, prog);
    let stop_at = lines.iter().position(|w| w.contains(&stop)).expect("stop word");
    assert!(arm < stop_at, "{stem}: TCPM is armed before the stop:\n{prog}");
    let lifts: Vec<usize> = gap.iter().enumerate().filter(|(_, w)| lift_at(w)).map(|(i, _)| i).collect();
    assert_eq!(lifts.len(), 1, "{stem}: one Z lift before {stop}: {gap:?}\n{prog}");
    let cancel = gap.iter().position(|w| w.contains(&"G49"))
        .unwrap_or_else(|| panic!("{stem}: G49 before the setup-change lift:\n{prog}"));
    assert!(cancel < lifts[0], "{stem}: G49 precedes the lift, as Go home does:\n{prog}");

    // #4341: the stop already lifted Z, so the next preamble must not
    // lift a second time before the upright section's first cut.
    let next = prog.lines().position(|l| l.contains("Flat2")).expect("upright section");
    let cut = prog.lines().skip(next).position(|l| words(l).contains(&"G01"))
        .expect("upright cut") + next;
    let after_stop = &lines[stop_at + 1..cut];
    assert!(
        !after_stop.iter().any(|w| lift_at(w)),
        "{stem}: no second lift after the setup-change stop:\n{prog}"
    );
}

#[test]
fn fanuc_and_doosan_cancel_tcpm_before_the_setup_change_lift() {
    let m = verified_machine();
    for stem in ["fanuc", "doosan-dnm"] {
        check_stop(stem, &m, AfterOperation::ProgramStop, "M0");
        check_stop(stem, &m, AfterOperation::OptionalStop, "M1");
    }
}

#[test]
fn a_missing_clearance_exit_is_refused_by_name() {
    let m = verified_machine();
    for (after, stop) in [(AfterOperation::ProgramStop, "M0"), (AfterOperation::OptionalStop, "M1")] {
        let why = refusal("fanuc", &m, &no_exit_stream(after));
        assert!(why.contains("Fanuc") && why.contains("Lean1") && why.contains("Flip B"),
            "{stop}: the refusal names the post, the operation and the next setup: {why}");
        assert!(why.contains("G43.4") && why.contains("setup change"),
            "{stop}: the refusal names the unsafe class: {why}");
        assert!(why.contains("clearance plane"),
            "{stop}: the refusal names the missing clearance exit: {why}");
    }
}

#[test]
fn an_unverified_cancellation_machine_is_refused_by_name() {
    for (after, stop) in [(AfterOperation::ProgramStop, "M0"), (AfterOperation::OptionalStop, "M1")] {
        let why = refusal("fanuc", &tilthead(), &stop_stream(after));
        assert!(why.contains("Fanuc") && why.contains("Lean1") && why.contains("setup change"),
            "{stop}: the refusal names the unsafe class: {why}");
        assert!(why.contains(VERIFIED_OPTION) && why.contains("installation"),
            "{stop}: the refusal names the missing declaration: {why}");
    }
}

#[test]
fn a_verified_cancellation_and_clearance_exit_keep_g49_before_the_return() {
    let m = verified_machine();
    for stem in ["fanuc", "doosan-dnm"] {
        check_stop(stem, &m, AfterOperation::ProgramStop, "M0");
        check_stop(stem, &m, AfterOperation::OptionalStop, "M1");
    }
}

#[test]
fn the_reference_return_never_precedes_g49_in_an_allowed_case() {
    let m = verified_machine();
    for stem in ["fanuc", "doosan-dnm"] {
        for (after, stop) in [(AfterOperation::ProgramStop, "M0"), (AfterOperation::OptionalStop, "M1")] {
            let out = post(stem, &m, &stop_stream(after));
            let prog = &out.program;
            let lines: Vec<Vec<&str>> = prog.lines().map(words).collect();
            let gap = lift_gap(&lines, stop, stem, prog);
            let cancel = gap.iter().position(|w| w.contains(&"G49"))
                .unwrap_or_else(|| panic!("{stem} {stop}: G49 before the return:\n{prog}"));
            let home = gap.iter().position(|w| w.contains(&"G28") || w.contains(&"G53"))
                .unwrap_or_else(|| panic!("{stem} {stop}: the reference return:\n{prog}"));
            assert!(cancel < home, "{stem} {stop}: no reference return while G43.4 is armed:\n{prog}");
        }
    }
}

/// A tight Z envelope does not permit an unproven cancellation. Fanuc
/// refuses by name without the declaration; with it, the safe word order
/// still holds. There is never a silent lift under G43.4.
#[test]
fn a_tight_z_envelope_never_gets_a_lift_under_tcpm() {
    let mut tight = tight_machine();
    for (after, stop) in [(AfterOperation::ProgramStop, "M0"), (AfterOperation::OptionalStop, "M1")] {
        let why = refusal("fanuc", &tight, &stop_stream(after));
        assert!(why.contains(VERIFIED_OPTION) && why.contains("Lean1"),
            "{stop}: the tight envelope with no declaration is refused by name: {why}");
    }
    declare(&mut tight);
    for stem in ["fanuc", "doosan-dnm"] {
        let out = post(stem, &tight, &stop_stream(AfterOperation::ProgramStop));
        let prog = &out.program;
        let lines: Vec<Vec<&str>> = prog.lines().map(words).collect();
        let gap = lift_gap(&lines, "M0", stem, prog);
        let lift = gap.iter().position(|w| lift_at(w))
            .unwrap_or_else(|| panic!("{stem}: the stop lifts Z:\n{prog}"));
        let cancel = gap.iter().position(|w| w.contains(&"G49"))
            .unwrap_or_else(|| panic!("{stem}: refusal or G49 before the lift:\n{prog}"));
        assert!(cancel < lift, "{stem}: no lift while G43.4 is armed:\n{prog}");
    }
}
