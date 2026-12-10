//! A Haas TR trunnion through the shared non-RTCP pass (`ab_trunnion_pass`):
//! a solved section after another section, solved or indexed, and a
//! platter that a stated C turns where the tool stands along its axis.
//!
//! Provenance: our own synthetic machine (the AC test trunnion with its
//! platter renamed B) and the AC pass tests' points.
//!
//! Gate map: covers post::trunnion_ik, kinematics::path, haas.cps
//! (solvedMove), post::engine.

use crate::ab_trunnion_pass::{blocks, num, solved, trunnion, HAAS};
use crate::ac_trunnion_pass::POINTS;
use camcraft_post::post::engine;
use serde_json::json;

/// Two solved sections: S1 cuts down to `POINTS[1]` and on to `POINTS[2]`,
/// ending tilted; S2 starts above `POINTS[2]` in that pose. The post indexes
/// into S2 at its first move, and the pass keeps only S1's winding: linked
/// from S1's end, S2 was refused at its first move (a discontinuous path).
#[test]
fn haas_posts_a_solved_section_after_a_solved_section() {
    let w = |p: &([f64; 3], [f64; 3])| {
        let m = |v: f64| (v * 1000.0).round() as i64;
        format!("X {} Y {} Z {} A {} B {} C {}", m(p.0[0]), m(p.0[1]), m(p.0[2]), m(p.1[0]), m(p.1[1]), m(p.1[2]))
    };
    let section = |name: &str, a: ([f64; 3], [f64; 3]), b: ([f64; 3], [f64; 3])| {
        format!(
            "PARAM OperationName {name}\nPARAM SectionMode simultaneous 5-axis\nTOOL 1 BALL6\nPARAM SpindleSpeed 8000\nSECTION\n\
             Rapid {}\nFeed {} F 500000\nFeed {} F 500000\nENDSECTION\n",
            w(&([a.0[0], a.0[1], 30.0], a.1)), w(&a), w(&b)
        )
    };
    let [_, p1, p2, p3] = POINTS;
    let text = format!("; HSMW-CNC v1\n{}{}", section("S1", p1, p2), section("S2", p2, p3));
    let out = engine::run_with(HAAS, &trunnion("B", "tool_rh"), &text, &json!({ "Units": "mm" })).expect("posts");
    let b = blocks(&out.program);
    let g93: Vec<usize> = b.iter().enumerate().filter(|(_, w)| w.iter().any(|t| t == "G93")).map(|(i, _)| i).collect();
    assert_eq!(g93.len(), 2, "one G93 run a section\n{}", out.program);
    let last = b[..g93[1]].iter().rposition(|w| w.iter().any(|t| t == "G1") && num(w, 'B').is_some()).expect("S1's last");
    assert!(b[last..g93[1]].iter().any(|w| w.len() == 3 && w[..2] == ["G53", "G0"]), "a lift between\n{}", out.program);
    // S2 starts in S1's last pose, on S1's winding.
    for c in ['A', 'B'] {
        let (s1, s2) = (num(&b[last], c).expect("S1"), num(&b[g93[1]], c).expect("S2"));
        assert!((s1 - s2).abs() <= 0.0006, "{c}{s1} then {c}{s2}\n{}", out.program);
    }
}

/// A setup whose part turn the post indexes (its moves in its own turned
/// frame), then a simultaneous section that starts tilted: the post
/// indexes into the solved section as it does at a program's start, and
/// the section posts exactly as it does alone. Read as a vertical pose
/// at the turned setup's last tip, the start was linked by a rapid that
/// turned A and B, and the post refused it.
#[test]
fn haas_indexes_into_a_solved_section_after_a_turned_setup() {
    let w = |p: &([f64; 3], [f64; 3])| {
        let m = |v: f64| (v * 1000.0).round() as i64;
        format!("X {} Y {} Z {} A {} B {} C {}", m(p.0[0]), m(p.0[1]), m(p.0[2]), m(p.1[0]), m(p.1[1]), m(p.1[2]))
    };
    let [_, _, p2, p3] = POINTS;
    let above = ([p2.0[0], p2.0[1], 30.0], p2.1);
    let s5 = format!(
        "PARAM OperationName S5\nPARAM SectionMode simultaneous 5-axis\nTOOL 1 BALL6\nPARAM SpindleSpeed 8000\nSECTION\n\
         Rapid {}\nFeed {} F 500000\nFeed {} F 500000\nENDSECTION\n",
        w(&above), w(&p2), w(&p3)
    );
    // The part turned 30 degrees about X.
    let turned = "PARAM OperationName TURNED\nPARAM PartTurn 1 0 0 0 0.866025404 -0.5 0 0.5 0.866025404\nPARAM PartShift 0 0 0\n\
                  TOOL 1 BALL6\nPARAM SpindleSpeed 8000\nSECTION\nRapid X 0 Y 0 Z 30000\nFeed X 0 Y 0 Z 2000 F 500000\n\
                  Rapid X 0 Y 0 Z 30000\nENDSECTION\n";
    let (m, opts) = (trunnion("B", "tool_rh"), json!({ "Units": "mm", "trunnionSetups": "index" }));
    let alone = engine::run_with(HAAS, &m, &format!("; HSMW-CNC v1\n{s5}"), &opts).expect("posts alone");
    let both = engine::run_with(HAAS, &m, &format!("; HSMW-CNC v1\n{turned}{s5}"), &opts).expect("posts after the turned setup");
    assert!(both.warnings.is_empty(), "{:?}\n{}", both.warnings, both.program);
    let g1 = |p: &str| -> Vec<Vec<String>> {
        blocks(p).into_iter().filter(|w| w.iter().any(|t| t == "G1") && num(w, 'B').is_some()).collect()
    };
    assert!(!g1(&alone.program).is_empty(), "{}", alone.program);
    assert_eq!(g1(&both.program), g1(&alone.program), "{}", both.program);
    // Z up to the safe Z, then A and B, X Y and Z, before the first G93.
    let b = blocks(&both.program);
    let g93 = b.iter().position(|w| w.iter().any(|t| t == "G93")).expect("a G93");
    let up = b[..g93].iter().rposition(|w| w.len() == 3 && w[..2] == ["G53", "G0"] && w[2].starts_with('Z')).expect("a lift");
    assert!(b[up + 1][0] == "G0" && num(&b[up + 1], 'A').is_some() && num(&b[up + 1], 'B').is_some(), "{}", both.program);
    assert!(b[up + 2][0] == "G0" && num(&b[up + 2], 'X').is_some() && num(&b[up + 2], 'Y').is_some(), "{}", both.program);
    assert!(b[up + 3][0] == "G0" && num(&b[up + 3], 'Z').is_some() && b[up + 3].len() == 2, "{}", both.program);
}

/// A simultaneous section in the letters of a platter turn (A tilts, C
/// turns, B 0), each move at `tip` (mm) with its A and C (degrees).
fn turns(tip: [f64; 3], moves: &[(f64, f64)]) -> String {
    let m = |v: f64| (v * 1000.0).round() as i64;
    let w = |(a, c): &(f64, f64)| format!("X {} Y {} Z {} A {} B 0 C {}", m(tip[0]), m(tip[1]), m(tip[2]), m(*a), m(*c));
    let mut s = "; HSMW-CNC v1\nPARAM OperationName S5\nPARAM SectionMode simultaneous 5-axis\nTOOL 1 BALL6\nPARAM SpindleSpeed 8000\nSECTION\n".to_owned();
    s += &format!("Rapid {}\n", w(&moves[0]));
    for mv in &moves[1..] {
        s += &format!("Feed {} F 500000\n", w(mv));
    }
    s + "ENDSECTION\n"
}

/// Upright, the tool axis lies along the platter's and leaves the platter
/// free; a stream that states its platter in C states it there. Turning C
/// with the tip held on the part turns B, X and Y following the tip round
/// the platter's centre (the work offset, on this trunnion). Read as the
/// axis alone, every move was a zero-motion duplicate, and the section
/// posted its first point and nothing else.
#[test]
fn a_turn_of_c_upright_turns_b_with_the_tip_held() {
    let m = trunnion("B", "tool_rh");
    let spin: Vec<(f64, f64)> = (0..=9).map(|k| (0.0, 10.0 * f64::from(k))).collect();
    let text = turns([10.0, 5.0, 30.0], &spin);
    let s = solved(&m, &text);
    assert!(s.len() >= 10 && s[1..].iter().all(|x| !x.0 && x.2.is_some()), "one feed or more per turn of C: {s:?}");
    let b: Vec<f64> = s.iter().map(|x| x.1[4]).collect();
    assert!(b.windows(2).all(|w| w[1] > w[0]) && (b[b.len() - 1] - 90.0).abs() < 1e-9, "{b:?}");
    for (_, p, _) in &s {
        assert!(p[3].abs() < 1e-12 && (p[2] - 30.0).abs() < 1e-9, "A0, Z held: {s:?}");
        assert!((p[0].hypot(p[1]) - 125f64.sqrt()).abs() < 1e-9, "the tip round the platter's centre: {s:?}");
    }
    // tool_rh: B90 turns the part's (10, 5) a quarter turn clockwise.
    let end = s[s.len() - 1].1;
    assert!((end[0] - 5.0).abs() < 1e-9 && (end[1] + 10.0).abs() < 1e-9, "{end:?}");
    let out = engine::run_with(HAAS, &m, &text, &json!({ "Units": "mm" })).expect("posts");
    let g1: Vec<Vec<String>> = blocks(&out.program).into_iter().filter(|w| w.iter().any(|t| t == "G1")).collect();
    assert!(g1.len() == s.len() - 1 && g1[0][0] == "G93" && num(&g1[g1.len() - 1], 'B') == Some(90.0), "{}", out.program);
}

/// A turn back to upright ends at the B its C states: from A0.5 C0.5 to
/// A0 C0, B ends at 0, not at the 0.5 the tilt left it.
#[test]
fn a_turn_back_upright_ends_at_the_b_its_c_states() {
    let m = trunnion("B", "tool_rh");
    let s = solved(&m, &turns([10.0, 5.0, 30.0], &[(0.5, 0.5), (0.25, 0.25), (0.0, 0.0)]));
    let end = s[s.len() - 1].1;
    assert!(end[3].abs() < 1e-12 && end[4].abs() < 1e-9, "ends at A0 B0: {s:?}");
    assert!((end[0] - 10.0).abs() < 1e-9 && (end[1] - 5.0).abs() < 1e-9, "the tip at the part's (10, 5): {s:?}");
}

/// Letters that never state a C (the canonical form, `cl::pose`) leave the
/// platter where the solver's winding has it when the axis comes upright.
#[test]
fn letters_with_no_c_keep_the_winding_upright() {
    let m = trunnion("B", "tool_rh");
    let w = |b: i64| format!("X 10000 Y 5000 Z 30000 A 0 B {b} C 0");
    let text = format!(
        "; HSMW-CNC v1\nPARAM OperationName S5\nPARAM SectionMode simultaneous 5-axis\nTOOL 1 BALL6\nPARAM SpindleSpeed 8000\nSECTION\n\
         Rapid {}\nFeed {} F 500000\nENDSECTION\n",
        w(20000),
        w(0)
    );
    let s = solved(&m, &text);
    let (tilted, end) = (s[0].1, s[s.len() - 1].1);
    assert!(tilted[4].abs() > 1.0 && (end[4] - tilted[4]).abs() < 1e-9 && end[3].abs() < 1e-9, "{s:?}");
}

/// A solved section, then a turn of C upright: the post indexes into the
/// second at its first move, and the pass keeps only the first one's
/// winding and the platter the letters state there. The turn posts as it
/// does alone.
#[test]
fn haas_indexes_into_a_turn_of_c_upright_after_a_solved_section() {
    let [_, p1, p2, _] = POINTS;
    let w = |p: ([f64; 3], [f64; 3])| {
        let m = |v: f64| (v * 1000.0).round() as i64;
        format!("X {} Y {} Z {} A {} B {} C {}", m(p.0[0]), m(p.0[1]), m(p.0[2]), m(p.1[0]), m(p.1[1]), m(p.1[2]))
    };
    let s1 = format!(
        "PARAM OperationName S1\nPARAM SectionMode simultaneous 5-axis\nTOOL 1 BALL6\nPARAM SpindleSpeed 8000\nSECTION\n\
         Rapid {}\nFeed {} F 500000\nFeed {} F 500000\nENDSECTION\n",
        w(([p1.0[0], p1.0[1], 30.0], p1.1)),
        w(p1),
        w(p2)
    );
    let spin: Vec<(f64, f64)> = (3..=9).map(|k| (0.0, 10.0 * f64::from(k))).collect();
    let s2 = turns([10.0, 5.0, 30.0], &spin);
    let (m, opts) = (trunnion("B", "tool_rh"), json!({ "Units": "mm" }));
    let alone = engine::run_with(HAAS, &m, &s2, &opts).expect("posts alone");
    let text = s2.replacen("; HSMW-CNC v1\n", &format!("; HSMW-CNC v1\n{s1}"), 1);
    let both = engine::run_with(HAAS, &m, &text, &opts).expect("posts after a solved section");
    let g1 = |p: &str| -> Vec<Vec<String>> {
        blocks(p).into_iter().filter(|w| w.iter().any(|t| t == "G1") && num(w, 'B').is_some()).collect()
    };
    let (a, b) = (g1(&alone.program), g1(&both.program));
    assert!(a.len() >= 6 && num(&a[a.len() - 1], 'B') == Some(90.0), "{}", alone.program);
    assert!(b.len() > a.len() && b[b.len() - a.len()..] == a[..], "{}", both.program);
}
