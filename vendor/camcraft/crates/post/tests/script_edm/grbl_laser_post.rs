//! Pins of #4081, the Grbl 1.1 laser-mode post
//! (`assets/posts/grbl-laser.cps`): its program for a recorded plate (one
//! hole, one outer contour) as goldens, in mm and in inch, the beam
//! order of each cut (rapid, G1 with the feed, M3 pierce with its G4
//! dwell, M4 for the cut, M5 before the next rapid), the S word against
//! the maxPower option, and its refusals by name - a section with no
//! laser power, a spindle rpm, a coolant ask, a machine that is not a
//! laser cutter, a cut outside the stated travel, a Z cut, a canned
//! cycle, G41 / G42, a power that is out of range or rounds to S0.
//!
//! Regenerate after an intentional change, then read the diff:
//! `WRITE_GOLDEN=1 cargo test -p camcraft-post --test script_edm grbl_laser_post::`
//!
//! Provenance: our own tests over our own hand-written stream; the words
//! they pin are the ones `assets/posts/grbl-laser.cps` cites from the
//! public Grbl wiki.
//!
//! Gate map (M4.4): covers assets/posts/grbl-laser.cps,
//! camcraft_post::post::engine, camcraft_post::post::cnc.

use camcraft_post::post::engine;
use serde_json::{json, Value};
use std::path::{Path, PathBuf};

fn here() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/golden/laser")
}

fn cps() -> String {
    std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/posts/grbl-laser.cps")).expect("the laser post")
}

fn plate() -> String {
    std::fs::read_to_string(here().join("plate.cnc")).expect("the plate stream").replace("\r\n", "\n")
}

fn laser_machine() -> Value {
    json!({ "name": "Test laser", "kind": "laser" })
}

fn post(mch: &Value, stream: &str, options: &Value) -> engine::PostOutput {
    engine::run_with(&cps(), mch, stream, options).expect("the post runs")
}

fn golden(name: &str, text: &str) {
    let path = here().join(name);
    if std::env::var_os("WRITE_GOLDEN").is_some() {
        std::fs::write(&path, text).expect("write the golden");
        return;
    }
    let want = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("cannot read golden {}: {e}; create it with WRITE_GOLDEN=1", path.display()));
    assert_eq!(want.replace("\r\n", "\n"), text, "golden {} is stale; regenerate with WRITE_GOLDEN=1", path.display());
}

/// The counted warnings of one post.
fn refusals(mch: &Value, stream: &str) -> Vec<String> {
    post(mch, stream, &json!({})).warnings
}

fn assert_refused(w: &[String], why: &str) {
    assert!(w.iter().any(|w| w.contains(why)), "expected a refusal with {why:?}, got {w:?}");
}

#[test]
fn laser_plate_posts_the_golden() {
    let out = post(&laser_machine(), &plate(), &json!({}));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    golden("plate.nc", &out.program);
    assert!(out.program.lines().all(|l| l.len() <= 80), "Grbl 1.1 keeps 80 characters of a line");
}

#[test]
fn laser_plate_inch_posts_the_golden() {
    let out = post(&laser_machine(), &plate(), &json!({ "Units": "inch", "maxPower": 255 }));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert!(out.program.contains("\nG20\n") && out.program.contains("M4 S204"), "{}", out.program);
    golden("plate_inch.nc", &out.program);
}

/// The lines of the program that are words, not comments.
fn words(program: &str) -> Vec<&str> {
    program.lines().filter(|l| !l.starts_with('(')).collect()
}

#[test]
fn each_cut_pierces_at_constant_power_then_cuts_at_dynamic_power() {
    let out = post(&laser_machine(), &plate(), &json!({}));
    let w = words(&out.program);
    // The first cut: the rapid, the feed mode, the pierce, the cut power.
    let at = w.iter().position(|l| *l == "G0 X50 Y30").expect("the rapid to the first pierce");
    assert_eq!(&w[at + 1..at + 6], ["G1 F1200", "M3 S800", "G4 P0.4", "M4 S800", "G1 X59.9 Y30"], "{}", out.program);
    // Two cuts, two pierces, and each M4 has its M5 before the next rapid.
    assert_eq!(w.iter().filter(|l| **l == "M3 S800").count(), 2);
    assert_eq!(w.iter().filter(|l| **l == "M4 S800").count(), 2);
    let mut lit = false;
    for l in &w {
        // A trailing space keeps M30 and G21 out of the beam and arc words.
        if l.starts_with("M3 ") || l.starts_with("M4 ") {
            lit = true;
        } else if *l == "M5" {
            lit = false;
        } else if l.starts_with("G0 ") {
            assert!(!lit, "a rapid with the beam on: {l}\n{}", out.program);
        } else if l.starts_with("G1 X") || l.starts_with("G2 ") || l.starts_with("G3 ") {
            assert!(lit, "a cutting move with the beam off: {l}\n{}", out.program);
        }
    }
    assert!(!lit, "the beam is off at the end");
    assert!(out.program.ends_with("M5\nM30\n"), "{}", out.program);
    // No Z word: the stream's Z-only rapids write nothing.
    assert!(!w.iter().any(|l| l.contains('Z')), "{}", out.program);
    // The header states the control settings the program depends on.
    assert!(out.program.contains("(GRBL LASER MODE - SET $32=1 BEFORE THE RUN)"), "{}", out.program);
    assert!(out.program.contains("(FULL POWER IS S1000 - $30 MUST BE 1000)"), "{}", out.program);
}

#[test]
fn a_cut_with_no_pierce_time_writes_no_m3_and_no_dwell() {
    let out = post(&laser_machine(), &plate().replace("PARAM LaserPierce 0.400000", "PARAM LaserPierce 0.000000"), &json!({}));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let w = words(&out.program);
    assert!(!w.iter().any(|l| l.starts_with("M3 ") || l.starts_with("G4 ")), "{}", out.program);
    let at = w.iter().position(|l| *l == "G0 X50 Y30").expect("the rapid");
    assert_eq!(&w[at + 1..at + 3], ["M4 S800", "G1 X59.9 Y30 F1200"], "{}", out.program);
}

#[test]
fn laser_post_refuses_a_section_that_states_no_laser_power() {
    let mill = plate().replace("PARAM LaserPower 80.000000\n", "").replace("Laser Profile", "2D Contour");
    let out = post(&laser_machine(), &mill, &json!({}));
    assert_refused(&out.warnings, "operation Plate 100x60: a 2D Contour operation states no laser power - this post writes only laser paths");
    assert!(!out.program.contains("M3 S") && !out.program.contains("M4 S") && !out.program.contains("G1 X"), "{}", out.program);
}

/// Grbl 1.1 reads `!` (feed hold) and `~` (cycle start) at any place in
/// the stream, comments included: no user name may carry one into the
/// file. A comment that would open with an active word (`MSG`) is led by
/// "- " so the control and the sender show it as plain text.
#[test]
fn user_names_carry_no_grbl_real_time_character_and_no_active_comment_word() {
    let named = plate()
        .replace("PARAM SetupName Sheet 1", "PARAM SetupName Sheet~1")
        .replace("PARAM OperationName Plate 100x60", "PARAM OperationName Plate~100x60!")
        .replace("TOOL 1 Beam", "TOOL 1 MSG,Beam!");
    let out = post(&laser_machine(), &named, &json!({}));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert!(!out.program.contains('!') && !out.program.contains('~'), "{}", out.program);
    assert!(out.program.contains("(SETUP: Sheet 1)"), "{}", out.program);
    assert!(out.program.contains("(OPERATION: Plate 100x60)"), "{}", out.program);
    assert!(out.program.contains("(- MSG,Beam)"), "{}", out.program);
    assert!(!out.program.lines().any(|l| l.starts_with("(MSG")), "{}", out.program);
}

#[test]
fn laser_post_refuses_a_power_it_cannot_write() {
    for (power, why) in [("0.000000", "it must be more than 0 and at most 100 %"), ("140.000000", "it must be more than 0 and at most 100 %")] {
        let s = plate().replace("PARAM LaserPower 80.000000", &format!("PARAM LaserPower {power}"));
        assert_refused(&refusals(&laser_machine(), &s), why);
    }
    // 0.5 % of S10 rounds to S1; 0.01 % of S10 rounds to S0 - refused.
    let tiny = plate().replace("PARAM LaserPower 80.000000", "PARAM LaserPower 0.010000");
    let out = post(&laser_machine(), &tiny, &json!({ "maxPower": 10 }));
    assert_refused(&out.warnings, "rounds to S0 against full power S10 - the beam would stay off");
    let neg = plate().replace("PARAM LaserPierce 0.400000", "PARAM LaserPierce -1.000000");
    assert_refused(&refusals(&laser_machine(), &neg), "the pierce time is -1 - it must be 0 or more seconds");
}

#[test]
fn laser_post_refuses_spindle_and_coolant_words_by_name() {
    let rpm = plate().replace("PARAM OriginZ", "PARAM SpindleSpeed 1200.000000\nPARAM OriginZ");
    assert_refused(&refusals(&laser_machine(), &rpm), "operation Plate 100x60: states 1200 rpm - a laser cutter turns no spindle, and its S word is the beam power");
    let css = plate().replace("PARAM OriginZ", "PARAM SurfaceSpeed 200.000000\nPARAM OriginZ");
    assert_refused(&refusals(&laser_machine(), &css), "constant surface speed - a laser cutter turns no spindle (no G96)");
    let mist = plate().replace("PARAM OriginZ", "PARAM Coolant mist\nPARAM OriginZ");
    assert_refused(&refusals(&laser_machine(), &mist), "asks mist coolant - this post writes no coolant word");
}

#[test]
fn laser_post_refuses_a_machine_that_is_not_a_laser_cutter() {
    let out = post(&Value::Null, &plate(), &json!({}));
    assert_refused(&out.warnings, "no machine is stated, so none is declared a laser machine");
    assert!(!out.program.contains("M3 ") && !out.program.contains("M4 "), "no beam word for a machine that is no laser:\n{}", out.program);
    let mill = json!({ "name": "VMC", "kind": "mill" });
    assert_refused(&refusals(&mill, &plate()), "VMC is not declared a laser machine");
}

#[test]
fn laser_post_refuses_a_cut_outside_the_stated_travel() {
    let small = json!({
        "name": "Small laser", "kind": "laser",
        "kinematics": { "static": { "axes": [
            { "letter": "X", "direction": [1, 0, 0], "travel": [-10.0, 90.0] },
            { "letter": "Y", "direction": [0, 1, 0], "travel": [-10.0, 500.0] }
        ], "rotaries": [] } }
    });
    let w = refusals(&small, &plate());
    assert_refused(&w, "the cut runs X -5.1 to 100.1 - outside the machine's stated X travel -10 to 90");
    assert!(!w.iter().any(|w| w.contains("Y travel")), "{w:?}");
}

#[test]
fn laser_post_refuses_a_z_cut_a_cycle_and_control_compensation() {
    let z = plate().replace("Feed X 100100 Y 60100 Z 3000", "Feed X 100100 Y 60100 Z 2000");
    assert_refused(&refusals(&laser_machine(), &z), "a cutting move changes Z - a laser program cuts in X and Y only");
    let cycle = plate().replace("ENDSECTION", "CYCLE DRILL X 0 Y 0 Z -1000 R 2000\nENDSECTION");
    assert_refused(&refusals(&laser_machine(), &cycle), "a canned cycle - a laser cutter has no drilling cycle");
    let comp = plate().replace("Feed X -100 Y -100 Z 3000 F 1200000\nFeed X -100 Y 60100", "COMP LEFT 100\nFeed X -100 Y -100 Z 3000 F 1200000\nFeed X -100 Y 60100");
    assert_refused(&refusals(&laser_machine(), &comp), "asks G41/G42 in the control - Grbl has no cutter compensation");
    let bad = post(&laser_machine(), &plate(), &json!({ "maxPower": 0 }));
    assert!(!bad.warnings.is_empty(), "a maxPower of 0 is refused: {:?}", bad.warnings);
}
