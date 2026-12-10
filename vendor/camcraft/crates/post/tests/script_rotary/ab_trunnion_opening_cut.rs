//! A solved section that opens with a cut. `ab_trunnion_sections` opens each of its sections with a rapid; a path
//! may open with its plunge instead, and the Haas post, which indexes to a section's first move by rapid, must then
//! be positioned where the path STARTS, not at the plunge's end.
//!
//! Provenance: our own synthetic machine (the AC test trunnion with its platter renamed B) and the AC pass tests'
//! points.
//!
//! Gate map: covers post::trunnion_opening, post::trunnion_ik, haas.cps (solvedMove), post::engine.

use crate::ab_trunnion_pass::{blocks, num, trunnion, HAAS};
use crate::ac_trunnion_pass::POINTS;
use camcraft_post::post::engine;
use serde_json::json;

/// One section: from `POINTS[0]` (28 over the cut) a plunge down to `POINTS[1]`, then a feed on to `POINTS[2]`,
/// tilting. The stream states the path's start either way; `rapid` writes the rapid to it as a move of the section.
fn section(rapid: bool) -> String {
    let w = |p: &([f64; 3], [f64; 3])| {
        let m = |v: f64| (v * 1000.0).round() as i64;
        format!("X {} Y {} Z {} A {} B {} C {}", m(p.0[0]), m(p.0[1]), m(p.0[2]), m(p.1[0]), m(p.1[1]), m(p.1[2]))
    };
    let [p0, p1, p2, _] = POINTS;
    let lead = if rapid { format!("Rapid {}\n", w(&p0)) } else { String::new() };
    format!(
        "; HSMW-CNC v1\nPARAM StartX {:.6}\nPARAM StartY {:.6}\nPARAM StartZ {:.6}\nPARAM OperationName S5\n\
         PARAM SectionMode simultaneous 5-axis\nTOOL 1 BALL6\nPARAM SpindleSpeed 8000\nSECTION\n\
         {lead}Plunge {} F 500000\nFeed {} F 500000\nENDSECTION\n",
        p0.0[0],
        p0.0[1],
        p0.0[2],
        w(&p1),
        w(&p2)
    )
}

/// The plunge is fed. Positioned at the first move's end, the section opened with a rapid 28 mm down onto the
/// start of the cut, and the plunge was gone from the program.
#[test]
fn haas_feeds_the_plunge_a_solved_section_opens_with() {
    let (m, opts) = (trunnion("B", "tool_rh"), json!({ "Units": "mm" }));
    let cut = engine::run_with(HAAS, &m, &section(false), &opts).expect("posts opened by its plunge");
    let led = engine::run_with(HAAS, &m, &section(true), &opts).expect("posts opened by a rapid");
    assert!(cut.warnings.is_empty(), "{:?}\n{}", cut.warnings, cut.program);
    let b = blocks(&cut.program);
    let g93 = b.iter().position(|w| w.iter().any(|t| t == "G93")).expect("a G93");
    let down = b[..g93].iter().rev().find(|w| w.len() == 2 && w[0] == "G0" && num(w, 'Z').is_some()).expect("the approach's Z");
    let (stop, fed) = (num(down, 'Z').expect("Z"), num(&b[g93], 'Z').expect("the first feed's Z"));
    assert!(
        (stop - fed - 28.0).abs() < 1e-6,
        "the rapid stops where the path starts, 28 over the cut, and the plunge is fed down: G0 Z{stop}, then G1 Z{fed}\n{}",
        cut.program
    );
    // Opened by its plunge, the section is the program it is behind a rapid to the same start.
    assert_eq!(b, blocks(&led.program), "{}\n---\n{}", cut.program, led.program);
}
