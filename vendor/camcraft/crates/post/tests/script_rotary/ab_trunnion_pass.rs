//! A Haas TR trunnion through the shared non-RTCP pass: A tilts the cradle
//! about X and carries B, the platter, about the cradle's own Z. The pass
//! solves it as the AC trunnion it is, with the platter named B, and
//! haas.cps writes the solved section as G93 blocks.
//!
//! Provenance: our own synthetic machine (the AC test trunnion with its
//! platter renamed B) and the AC pass tests' stream.
//!
//! Gate map: covers post::trunnion_config, post::trunnion_ik, haas.cps
//! (solvedMove, g94), post::engine.

use crate::ac_trunnion_pass::{spec, stream, POINTS};
use crate::ac_trunnion_support::trunnion_mch_json;
use camcraft_post::cl::angles_to_axis;
use camcraft_post::machine::parse_mch;
use camcraft_post::post::{engine, machine};
use serde_json::{json, Value};

pub(crate) const HAAS: &str = include_str!("../../../../assets/posts/haas.cps");

/// Writes each motion's words and its inverse-time F.
const WORDS: &str = r#"
var trunnionInverseKinematics = true;
function w(t) {
  var p = properties;
  writeln(t + " X" + p.X + " Y" + p.Y + " Z" + p.Z + " A" + p.A + " B" + p.B + " C" + p.C + " FI" + p.InverseTimeFeed);
}
function onRapid() { w("R"); }
function onLinear() { w("L"); }
"#;

/// The AC test trunnion (rtcp false), its platter named `letter`, each
/// rotary stating `sign`.
pub(crate) fn trunnion(letter: &str, sign: &str) -> Value {
    trunnion_rated(letter, sign, true)
}

/// As [`trunnion`]; `rotary_rates` false leaves A's and the platter's rates unstated.
fn trunnion_rated(letter: &str, sign: &str, rotary_rates: bool) -> Value {
    let mut v: Value = serde_json::from_str(&trunnion_mch_json(&spec(Some(false)))).expect("json");
    let a = &mut v["kinematics"]["default"]["parts"][0]["parts"][0];
    a["sign_convention"] = json!(sign);
    let c = &mut a["parts"][0];
    c["name"] = json!(letter);
    c["sign_convention"] = json!(sign);
    let parts = &mut v["controller"]["synced_configuration"]["parts"];
    let speed = parts["C"].take();
    parts.as_object_mut().expect("parts").remove("C");
    parts[letter] = speed;
    if !rotary_rates {
        for k in ["A", letter] {
            if let Some(o) = parts[k].as_object_mut() {
                o.remove("max_normal_speed");
                o.remove("max_rapid_speed");
            }
        }
    }
    machine::mirror(&parse_mch(&v.to_string()).expect("parses"))
}

/// The AC pass tests' section, with a spindle speed for the Haas post.
pub(crate) fn haas_text(body: &str) -> String {
    body.replace("TOOL 1 BALL6\n", "TOOL 1 BALL6\nPARAM SpindleSpeed 8000\n")
}

/// A word's number: `X12.5` -> 12.5.
pub(crate) fn num(block: &[String], letter: char) -> Option<f64> {
    block.iter().find(|w| w.starts_with(letter)).and_then(|w| w[1..].parse().ok())
}

/// The program's blocks as words, comments and N numbers dropped.
pub(crate) fn blocks(program: &str) -> Vec<Vec<String>> {
    program
        .lines()
        .map(|l| {
            l.split('(').next().unwrap_or("").split_whitespace().filter(|w| !w.starts_with('N')).map(str::to_owned).collect()
        })
        .filter(|b: &Vec<String>| !b.is_empty())
        .collect()
}

/// The pass's solved motion, as the WORDS script writes it: (rapid, x y z a b, F).
pub(crate) fn solved(m: &Value, text: &str) -> Vec<(bool, [f64; 5], Option<f64>)> {
    solved_by(WORDS, m, text)
}

/// [`solved`], posted by `script`.
fn solved_by(script: &str, m: &Value, text: &str) -> Vec<(bool, [f64; 5], Option<f64>)> {
    let out = engine::run_with(script, m, text, &Value::Null).expect("posts").program;
    out.lines()
        .map(|l| {
            let w: Vec<String> = l.split_whitespace().map(str::to_owned).collect();
            let n = |c: char| num(&w, c).unwrap_or_else(|| panic!("{c} in {l}"));
            (l.starts_with('R'), [n('X'), n('Y'), n('Z'), n('A'), n('B')], w.iter().find_map(|t| t.strip_prefix("FI")).and_then(|v| v.parse().ok()))
        })
        .collect()
}

#[test]
fn a_platter_named_b_is_solved_as_the_same_trunnion_named_c() {
    let text = stream("simultaneous 5-axis");
    let run = |m: &Value| engine::run_with(WORDS, m, &text, &Value::Null).expect("posts").program;
    let (ac, ab) = (run(&trunnion("C", "table_rh")), run(&trunnion("B", "table_rh")));
    // Swap the B and C words of each AB line: it must read as the AC line,
    // the X Y Z and the inverse-time F (timed by the platter's own rate) too.
    let swapped: Vec<String> = ab
        .lines()
        .map(|l| {
            let t: Vec<&str> = l.split(' ').collect();
            let (b, c) = (t.iter().position(|w| w.starts_with('B')).expect("B"), t.iter().position(|w| w.starts_with('C')).expect("C"));
            let mut o: Vec<String> = t.iter().map(|s| (*s).to_owned()).collect();
            o[b] = format!("B{}", &t[c][1..]);
            o[c] = format!("C{}", &t[b][1..]);
            o.join(" ")
        })
        .collect();
    assert_eq!(swapped, ac.lines().collect::<Vec<_>>(), "AB:\n{ab}\nAC:\n{ac}");
    assert!(ac.lines().any(|l| !l.contains(" C0 ")), "the section turns the platter:\n{ac}");
    assert!(ac.lines().any(|l| l.contains(" FI") && !l.ends_with("FInull")), "{ac}");
}

#[test]
fn haas_writes_a_solved_ab_section_in_g93() {
    let m = trunnion("B", "tool_rh");
    let text = haas_text(&stream("simultaneous 5-axis"));
    let want = solved(&m, &text);
    let out = engine::run_with(HAAS, &m, &text, &json!({ "Units": "mm" })).expect("posts");
    assert!(out.warnings.is_empty(), "{:?}\n{}", out.warnings, out.program);
    let b = blocks(&out.program);
    // The first move indexes as a 3+2 section does: Z up, A and B, X Y, then Z.
    let first = &want[0];
    assert!(first.0 && first.2.is_none(), "{want:?}");
    let up = b.iter().position(|w| w[..] == ["G53", "G0", "Z0."]).unwrap_or_else(|| panic!("{}", out.program));
    let near = |w: &[String], c: char, v: f64| num(w, c).is_some_and(|x| (x - v).abs() <= 0.0006);
    assert!(b[up + 1][0] == "G0" && near(&b[up + 1], 'A', first.1[3]) && near(&b[up + 1], 'B', first.1[4]), "{}", out.program);
    assert!(b[up + 2][0] == "G0" && near(&b[up + 2], 'X', first.1[0]) && near(&b[up + 2], 'Y', first.1[1]) && b[up + 2].len() == 3, "{}", out.program);
    assert!(b[up + 3][0] == "G0" && near(&b[up + 3], 'Z', first.1[2]) && b[up + 3].len() == 2, "{}", out.program);
    // Every solved feed, in order, unchanged, its F floored to 0.001.
    let g1: Vec<&Vec<String>> = b.iter().filter(|w| w.iter().any(|t| t == "G1") && num(w, 'B').is_some()).collect();
    let feeds: Vec<_> = want.iter().filter(|s| !s.0).collect();
    assert_eq!(g1.len(), feeds.len(), "{}", out.program);
    assert_eq!(g1[0][0], "G93", "{}", out.program);
    for (w, s) in g1.iter().zip(&feeds) {
        for (k, c) in ['X', 'Y', 'Z', 'A', 'B'].into_iter().enumerate() {
            assert!(near(w, c, s.1[k]), "{c} of {w:?} != {:?}\n{}", s.1, out.program);
        }
        let (f, fi) = (num(w, 'F').expect("F"), s.2.expect("FI"));
        assert!(f <= fi + 1e-9 && f > fi - 0.001 - 1e-9, "F{f} for FI {fi}");
    }
    // G94 ends it, and the program turns the table home at its end.
    let last = b.iter().rposition(|w| w.iter().any(|t| t == "G1") && num(w, 'B').is_some()).expect("a G1");
    assert!(b[last + 1..].iter().any(|w| w[..] == ["G94"]), "{}", out.program);
    let home = b.iter().rposition(|w| w[0] == "G0" && num(w, 'A').is_some()).expect("a turn");
    assert!(near(&b[home], 'A', 0.0) && near(&b[home], 'B', 0.0) && home > last, "{}", out.program);
}

/// The turn right-handed about unit `k` by `phi` radians.
pub(crate) fn rot(k: [f64; 3], phi: f64) -> [[f64; 3]; 3] {
    let (c, s, v) = (phi.cos(), phi.sin(), 1.0 - phi.cos());
    let [x, y, z] = k;
    [
        [x * x * v + c, x * y * v - z * s, x * z * v + y * s],
        [y * x * v + z * s, y * y * v + c, y * z * v - x * s],
        [z * x * v - y * s, z * y * v + x * s, z * z * v + c],
    ]
}

pub(crate) fn apply(m: [[f64; 3]; 3], p: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|i| m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2])
}

#[test]
fn the_solved_words_stand_the_tool_axis_up_by_the_3_plus_2_law() {
    // haas.cps's index (trunWords): the table turn R_A(phiA) R_B(phiB) takes
    // the part to where the tool is vertical, a word being zero + sign*phi
    // (tool_rh: sign -1). The pass's words must read the same way, or a
    // simultaneous program and a 3+2 one on the same machine disagree.
    let m = trunnion("B", "tool_rh");
    let text = haas_text(&stream("simultaneous 5-axis"));
    let out = engine::run_with(HAAS, &m, &text, &json!({ "Units": "mm" })).expect("posts");
    let b = blocks(&out.program);
    let last = b.iter().rev().find(|w| w.iter().any(|t| t == "G1") && num(w, 'B').is_some()).expect("a G1");
    let (a, bb) = (num(last, 'A').expect("A"), num(last, 'B').expect("B"));
    let n = angles_to_axis(POINTS[3].1).expect("finite");
    let up = apply(rot([1.0, 0.0, 0.0], (-a).to_radians()), apply(rot([0.0, 0.0, 1.0], (-bb).to_radians()), n));
    assert!(up.iter().zip([0.0, 0.0, 1.0]).all(|(u, z)| (u - z).abs() < 1e-4), "A{a} B{bb} takes {n:?} to {up:?}");
    assert!(a.abs() > 1.0, "the last pose is tilted: A{a}");
}

/// A feed down to `POINTS[1]`, then a rapid to `POINTS[2]` that turns B 20.
fn turning_rapid() -> String {
    let [p0, p1, p2, _] = POINTS;
    let w = |p: &([f64; 3], [f64; 3])| {
        let m = |v: f64| (v * 1000.0).round() as i64;
        format!("X {} Y {} Z {} A {} B {} C {}", m(p.0[0]), m(p.0[1]), m(p.0[2]), m(p.1[0]), m(p.1[1]), m(p.1[2]))
    };
    format!(
        "; HSMW-CNC v1\nPARAM OperationName S5\nPARAM SectionMode simultaneous 5-axis\nTOOL 1 BALL6\nPARAM SpindleSpeed 8000\nSECTION\n\
         Rapid {}\nFeed {} F 500000\nRapid {}\nENDSECTION\n",
        w(&p0), w(&p1), w(&p2)
    )
}

#[test]
fn haas_times_a_rapid_that_turns_a_or_b_by_the_stated_rates() {
    // #5313: a G0 lets each axis arrive in its own time, off the solved
    // line. Asked (trunnionTimedTurns), the pass times each sub-move of the
    // turn by the slowest axis at its stated rate, and haas.cps writes them
    // as G93 G1 blocks on the solved line.
    let (m, text) = (trunnion("B", "tool_rh"), turning_rapid());
    let untimed = solved(&m, &text);
    let want = solved_by(&format!("{WORDS}var trunnionTimedTurns = true;\n"), &m, &text);
    let feed = want.iter().rposition(|s| !s.0).expect("a feed");
    let turn = &want[feed + 1..];
    assert!(turn.len() > 1 && turn.iter().all(|s| s.0 && s.2.is_some()), "timed: {want:?}");
    assert!(untimed[feed + 1..].iter().all(|s| s.0 && s.2.is_none()), "unasked, untimed: {untimed:?}");
    // The test machine's rates: X Y 4000, Z 3000 mm/min, A 1500, B 2000 deg/min.
    let rate = [4000.0, 4000.0, 3000.0, 1500.0, 2000.0];
    let mut from = want[feed].1;
    for s in turn {
        let dt = (0..5).map(|k| (s.1[k] - from[k]).abs() / rate[k]).fold(0.0, f64::max);
        let fi = s.2.expect("FI");
        assert!((fi * dt - 1.0).abs() < 1e-9, "FI {fi} for {:?} -> {:?}", from, s.1);
        from = s.1;
    }
    let out = engine::run_with(HAAS, &m, &text, &json!({ "Units": "mm" })).expect("posts");
    assert!(out.warnings.is_empty(), "{:?}\n{}", out.warnings, out.program);
    let b = blocks(&out.program);
    let g1: Vec<&Vec<String>> = b.iter().filter(|w| w.iter().any(|t| t == "G1") && num(w, 'B').is_some()).collect();
    assert_eq!(g1.len(), want.iter().filter(|s| !s.0).count() + turn.len(), "{}", out.program);
    let near = |w: &[String], c: char, v: f64| num(w, c).is_some_and(|x| (x - v).abs() <= 0.0006);
    for (w, s) in g1[g1.len() - turn.len()..].iter().zip(turn) {
        for (k, c) in ['X', 'Y', 'Z', 'A', 'B'].into_iter().enumerate() {
            assert!(near(w, c, s.1[k]), "{c} of {w:?} != {:?}\n{}", s.1, out.program);
        }
        let (f, fi) = (num(w, 'F').expect("F"), s.2.expect("FI"));
        assert!(f <= fi + 1e-9 && f > fi - 0.001 - 1e-9, "F{f} for FI {fi}");
    }
}

#[test]
fn haas_refuses_a_rapid_that_turns_a_or_b_with_no_stated_rate() {
    let m = trunnion_rated("B", "tool_rh", false);
    let err = engine::run_with(HAAS, &m, &turning_rapid(), &json!({ "Units": "mm" })).expect_err("refused");
    assert!(err.to_string().contains("a rapid turns A or B"), "{err}");
}

#[test]
fn haas_writes_a_solved_rapid_z_first_going_up_and_xy_first_going_down() {
    // A and B held through both rapids, the table tilted: a move along the
    // part's own axes moves machine X Y and Z together, which one G0 would
    // not run on a straight line (each axis at the same speed, Haas
    // 96-8000). Up: Z, then X Y. Down: X Y, then Z.
    let pose = [0.0, 20.0, 0.0];
    let w = |p: [f64; 3]| {
        let m = |v: f64| (v * 1000.0).round() as i64;
        format!("X {} Y {} Z {} A {} B {} C {}", m(p[0]), m(p[1]), m(p[2]), m(pose[0]), m(pose[1]), m(pose[2]))
    };
    let text = format!(
        "; HSMW-CNC v1\nPARAM OperationName S5\nPARAM SectionMode simultaneous 5-axis\nTOOL 1 BALL6\nPARAM SpindleSpeed 8000\nSECTION\n\
         Rapid {}\nFeed {} F 500000\nRapid {}\nRapid {}\nFeed {} F 500000\nENDSECTION\n",
        w([10.0, 5.0, 30.0]),
        w([10.0, 5.0, 2.0]),
        w([10.0, 5.0, 30.0]),
        w([30.0, 0.0, 6.0]),
        w([30.0, 0.0, 2.0])
    );
    let m = trunnion("B", "tool_rh");
    let want = solved(&m, &text);
    let kinds: Vec<bool> = want.iter().map(|s| s.0).collect();
    assert_eq!(kinds, [true, false, true, true, false], "one solved record per stream move: {want:?}");
    let (cut, up, down) = (want[1].1, want[2].1, want[3].1);
    assert!(up[2] > cut[2] + 1.0 && down[2] < up[2] - 1.0, "the rapids rise, then fall: {want:?}");
    for (from, to) in [(cut, up), (up, down)] {
        assert!((to[0] - from[0]).abs() > 1.0 || (to[1] - from[1]).abs() > 1.0, "each rapid moves X or Y too: {want:?}");
    }
    let out = engine::run_with(HAAS, &m, &text, &json!({ "Units": "mm" })).expect("posts");
    let b = blocks(&out.program);
    let first = b.iter().position(|w| w.iter().any(|t| t == "G1")).expect("a feed");
    let next = first + 1 + b[first + 1..].iter().position(|w| w.iter().any(|t| t == "G1")).expect("a second feed");
    let g0: Vec<&Vec<String>> = b[first + 1..next].iter().filter(|w| w[0] == "G0").collect();
    let near = |w: &[String], c: char, v: f64| num(w, c).is_some_and(|x| (x - v).abs() <= 0.0006);
    let z_only = |w: &[String], z: f64| w.len() == 2 && near(w, 'Z', z);
    let xy_only = |w: &[String], p: [f64; 5]| w.len() == 3 && near(w, 'X', p[0]) && near(w, 'Y', p[1]);
    assert_eq!(g0.len(), 4, "{}", out.program);
    assert!(z_only(g0[0], up[2]) && xy_only(g0[1], up), "up: Z first, then X Y\n{}", out.program);
    assert!(xy_only(g0[2], down) && z_only(g0[3], down[2]), "down: X Y first, then Z\n{}", out.program);
}
