//! A Haas TR trunnion's simultaneous section from a turned or shifted
//! setup (#5223): the pass reads the stream in the part's own frame about
//! the section's work offset origin, so a setup that turns the part or
//! moves its offset posts the same machine words as the part's own
//! section, and haas.cps keeps every setup on one offset on one pivot.
//!
//! Provenance: our own synthetic machine and stream (the AC pass tests').
//!
//! Gate map: covers post::trunnion_frame, post::trunnion_ik, haas.cps
//! (solvedMove, trunPivot).

use crate::ab_trunnion_pass::{apply, blocks, haas_text, num, rot, solved, trunnion};
use crate::ac_trunnion_pass::{stream, POINTS};
use camcraft_post::cl::{angles_to_axis, axis_to_angles};
use camcraft_post::post::engine;
use serde_json::json;

const HAAS: &str = include_str!("../../../../assets/posts/haas.cps");

const I3: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

fn mul(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [0, 1, 2].map(|i| [0, 1, 2].map(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}

/// A turn whose tool axes land off the stream's milli-degree lattice.
fn odd_turn() -> [[f64; 3]; 3] {
    mul(rot([1.0, 0.0, 0.0], 0.6), mul(rot([0.0, 0.0, 1.0], 1.1), rot([0.0, 1.0, 0.0], 0.3)))
}

/// The AC pass tests' section as a setup sees it, named `name`: the part
/// turned by `r` (stated as `PartTurn` and `PartShift` unless `r` is
/// the identity), its points from the work offset origin `o`.
fn section(name: &str, r: [[f64; 3]; 3], o: [f64; 3], shift: [f64; 3]) -> String {
    let m = |v: f64| (v * 1000.0).round() as i64;
    let word = |p: &([f64; 3], [f64; 3])| {
        let t = apply(r, p.0);
        let abc = axis_to_angles(apply(r, angles_to_axis(p.1).expect("finite")));
        format!("X {} Y {} Z {} A {} B {} C {}", m(t[0] + o[0]), m(t[1] + o[1]), m(t[2] + o[2]), m(abc[0]), m(abc[1]), m(abc[2]))
    };
    let turn = if r == I3 {
        String::new()
    } else {
        let w: Vec<String> = r.iter().flatten().map(|v| format!("{v:.9}")).collect();
        format!("PARAM PartTurn {}\nPARAM PartShift {} {} {}\n", w.join(" "), shift[0], shift[1], shift[2])
    };
    let [p0, p1, p2, p3] = POINTS;
    format!(
        "PARAM OperationName {name}\nPARAM SectionMode simultaneous 5-axis\nPARAM OriginX {}\nPARAM OriginY {}\nPARAM OriginZ {}\n{turn}\
         TOOL 1 BALL6\nPARAM SpindleSpeed 8000\nSECTION\nRapid {}\nFeed {} F 500000\nFeed {} F 500000\nFeed {} F 500000\nFeed {} F 500000\nENDSECTION\n",
        o[0], o[1], o[2], word(&p0), word(&p1), word(&p2), word(&p3), word(&p3)
    )
}

fn seen(r: [[f64; 3]; 3], o: [f64; 3]) -> String {
    format!("; HSMW-CNC v1\n{}", section("S5", r, o, [0.0; 3]))
}

/// The largest X Y Z or A B difference of two solved runs, which must have
/// the same moves of the same kinds.
fn worst(a: &[(bool, [f64; 5], Option<f64>)], b: &[(bool, [f64; 5], Option<f64>)]) -> f64 {
    assert_eq!(a.iter().map(|s| s.0).collect::<Vec<_>>(), b.iter().map(|s| s.0).collect::<Vec<_>>(), "{a:?}\n{b:?}");
    a.iter().zip(b).flat_map(|(x, y)| (0..5).map(move |k| (x.1[k] - y.1[k]).abs())).fold(0.0, f64::max)
}

#[test]
fn a_shifted_setups_section_solves_about_its_origin() {
    let m = trunnion("B", "tool_rh");
    let own = solved(&m, &stream("simultaneous 5-axis"));
    let shifted = solved(&m, &seen(I3, [5.0, -7.0, 2.0]));
    assert!(worst(&own, &shifted) < 1e-9, "{own:?}\n{shifted:?}");
    let out = engine::run_with(HAAS, &m, &haas_text(&seen(I3, [5.0, -7.0, 2.0])), &json!({ "Units": "mm" }));
    assert!(out.is_ok(), "{:?}", out.err());
}

#[test]
fn a_turned_setups_section_solves_as_the_parts_own() {
    // Turned back, the stream's tool axes stand up to about 1e-5 rad off
    // the part's, the platter axis among them: read as off that pole, the
    // platter would turn on the rounding.
    let m = trunnion("B", "tool_rh");
    let own = solved(&m, &stream("simultaneous 5-axis"));
    let turned = solved(&m, &seen(odd_turn(), [5.0, -7.0, 2.0]));
    let w = worst(&own, &turned);
    assert!(w < 0.003, "worst {w}\n{own:?}\n{turned:?}");
}

#[test]
fn haas_posts_a_turned_setups_section_as_the_parts_own() {
    let m = trunnion("B", "tool_rh");
    let opts = json!({ "Units": "mm", "trunnionSetups": "index" });
    let own = engine::run_with(HAAS, &m, &haas_text(&stream("simultaneous 5-axis")), &opts).expect("posts");
    let turned = engine::run_with(HAAS, &m, &seen(odd_turn(), [5.0, -7.0, 2.0]), &opts).expect("posts");
    assert!(turned.warnings.is_empty(), "{:?}\n{}", turned.warnings, turned.program);
    let g1 = |p: &str| -> Vec<Vec<String>> { blocks(p).into_iter().filter(|w| w.iter().any(|t| t == "G1") && num(w, 'B').is_some()).collect() };
    let (a, b) = (g1(&own.program), g1(&turned.program));
    assert!(!a.is_empty() && a.len() == b.len(), "{}\n{}", own.program, turned.program);
    for (x, y) in a.iter().zip(&b) {
        for c in ['X', 'Y', 'Z', 'A', 'B'] {
            let (u, v) = (num(x, c).expect("own"), num(y, c).expect("turned"));
            assert!((u - v).abs() < 0.003, "{c}: {x:?} vs {y:?}");
        }
    }
}

#[test]
fn haas_refuses_a_turned_setups_section_unless_it_indexes_setups() {
    let err = engine::run_with(HAAS, &trunnion("B", "tool_rh"), &seen(odd_turn(), [0.0; 3]), &json!({ "Units": "mm" }))
        .expect_err("refused");
    assert!(err.to_string().contains("trunnionSetups"), "{err}");
}

#[test]
fn haas_keeps_two_turned_setups_on_one_offset_on_one_pivot() {
    // A setup's origin, turned back past its shift, is the document point
    // its offset stands on: one G54 is one pivot, so every setup on it must
    // name the same point (here [3, 4, 5]).
    let at = |r: [[f64; 3]; 3], shift: [f64; 3], off: f64| -> [f64; 3] {
        let p = apply(r, [3.0, 4.0, 5.0]);
        [p[0] + shift[0] + off, p[1] + shift[1], p[2] + shift[2]]
    };
    let (r1, s1) = (odd_turn(), [1.0, 2.0, 3.0]);
    let (r2, s2) = (rot([1.0, 0.0, 0.0], 0.5), [-4.0, 0.0, 6.0]);
    let text = |off: f64| format!("; HSMW-CNC v1\n{}{}", section("S1", r1, at(r1, s1, 0.0), s1), section("S2", r2, at(r2, s2, off), s2));
    let (m, opts) = (trunnion("B", "tool_rh"), json!({ "Units": "mm", "trunnionSetups": "index" }));
    let same = engine::run_with(HAAS, &m, &text(0.0), &opts);
    assert!(same.is_ok(), "{:?}", same.err());
    let err = engine::run_with(HAAS, &m, &text(1.0), &opts).expect_err("refused");
    assert!(err.to_string().contains("from where it stood in operation"), "{err}");
}

#[test]
fn haas_forgets_a_part_turn_at_the_end_of_its_section() {
    // Review audit of #5418: no test held haas.cps's reset of tTurn and
    // tShift at the section end. An unturned setup after a turned one, on
    // the same pivot, posts as it does after the part's own S1: not turned by S1.
    let (r1, s1) = (odd_turn(), [1.0, 2.0, 3.0]);
    let p = apply(r1, [3.0, 4.0, 5.0]);
    let o1 = [p[0] + s1[0], p[1] + s1[1], p[2] + s1[2]];
    let s2 = section("S2", I3, [3.0, 4.0, 5.0], [0.0; 3]);
    let (m, opts) = (trunnion("B", "tool_rh"), json!({ "Units": "mm", "trunnionSetups": "index" }));
    let post = |first: String| engine::run_with(HAAS, &m, &format!("; HSMW-CNC v1\n{first}{s2}"), &opts);
    let both = post(section("S1", r1, o1, s1)).expect("an unturned setup after a turned one posts");
    let own = post(section("S1", I3, [3.0, 4.0, 5.0], [0.0; 3])).expect("posts");
    let g1 = |p: &str| -> Vec<Vec<String>> {
        let tail = p.split("(OPERATION: S2").nth(1).unwrap_or("");
        blocks(tail).into_iter().filter(|w| w.iter().any(|t| t == "G1") && num(w, 'B').is_some()).collect()
    };
    let (a, b) = (g1(&own.program), g1(&both.program));
    assert!(!a.is_empty() && a.len() == b.len(), "{}\n---\n{}", own.program, both.program);
    for (x, y) in a.iter().zip(&b) {
        for c in ['X', 'Y', 'Z', 'A', 'B'] {
            let (u, v) = (num(x, c).expect("own"), num(y, c).expect("S2"));
            assert!((u - v).abs() < 0.003, "{c}: {x:?} vs {y:?}\n{}", both.program);
        }
    }
}

#[test]
fn the_pass_refuses_an_unreadable_part_turn() {
    let text = seen(odd_turn(), [0.0; 3]);
    let bad = text.lines().map(|l| if l.starts_with("PARAM PartTurn") { "PARAM PartTurn 1 0 0" } else { l }).collect::<Vec<_>>().join("\n");
    let err = engine::run_with(HAAS, &trunnion("B", "tool_rh"), &bad, &json!({ "Units": "mm", "trunnionSetups": "index" })).expect_err("refused");
    assert!(err.to_string().contains("PartTurn must be nine finite numbers"), "the pass, not the script, refuses it: {err}");
}

#[test]
fn the_pass_refuses_a_part_turn_that_is_not_a_rotation() {
    // Review of #5418: a scale, a shear, a singular matrix or a reflection
    // read as a turn moves every posted point (2I doubled them).
    let text = seen(odd_turn(), [0.0; 3]);
    for turn in ["2 0 0 0 2 0 0 0 2", "1 0.2 0 0 1 0 0 0 1", "1 0 0 0 1 0 0 0 0", "1 0 0 0 1 0 0 0 -1", "-1 0 0 0 -1 0 0 0 -1"] {
        let line = format!("PARAM PartTurn {turn}");
        let bad = text.lines().map(|l| if l.starts_with("PARAM PartTurn") { line.as_str() } else { l }).collect::<Vec<_>>().join("\n");
        let out = engine::run_with(HAAS, &trunnion("B", "tool_rh"), &bad, &json!({ "Units": "mm", "trunnionSetups": "index" }));
        let err = out.expect_err(turn);
        assert!(err.to_string().contains("PartTurn must be a rotation"), "{turn}: {err}");
    }
}

#[test]
fn the_pass_refuses_a_stated_platter_in_a_setup_that_turns_the_part() {
    // Turned about Z alone, a vertical tool stays on the platter's pole,
    // where the letters' C would state the platter: in the setup's frame,
    // not the platter's.
    let r = rot([0.0, 0.0, 1.0], 0.5);
    let w: Vec<String> = r.iter().flatten().map(|v| format!("{v:.9}")).collect();
    let text = format!(
        "; HSMW-CNC v1\nPARAM OperationName S5\nPARAM SectionMode simultaneous 5-axis\nPARAM PartTurn {}\nPARAM PartShift 0 0 0\n\
         TOOL 1 BALL6\nPARAM SpindleSpeed 8000\nSECTION\nRapid X 10000 Y 0 Z 30000 A 0 B 0 C 45000\n\
         Feed X 10000 Y 0 Z 2000 A 0 B 0 C 45000 F 500000\nENDSECTION\n",
        w.join(" ")
    );
    let err = engine::run_with(HAAS, &trunnion("B", "tool_rh"), &text, &json!({ "Units": "mm", "trunnionSetups": "index" })).expect_err("refused");
    assert!(err.to_string().contains("states C at the platter's pole in a setup that turns the part"), "{err}");
}
