//! #4095: the DIN/ISO post (`heidenhain.cps`) writes a helix (an XY arc
//! whose Z changes) in polar coordinates: the pole block `I.. J..`, then
//! `G12` (CW) / `G13` (CCW) `G91 H..` (the incremental total angle, with
//! the sign of the direction) `Z..` (the incremental height), then `G01
//! G90` to the path end, because G91 is modal. HEIDENHAIN TNC 640 ISO
//! Programming User's Manual 892909-25 (9/2016) pp. 269-274 and iTNC 530
//! ISO manual 340 490-xx (12/2005) pp. 216-217, behaviour only. The post
//! refuses by name a helix whose end, as the control computes it from H,
//! is farther from the path end than the end tolerance.
//!
//! Regenerate the golden after an intentional change, then read the diff:
//! `WRITE_GOLDEN=1 cargo test -p camcraft-post --test script_dialects heidenhain_helix::`
//!
//! Gate map (M4.4): covers post::post (assets/posts/heidenhain.cps).

use crate::recorded;
use camcraft_post::machine::parse_mch;
use camcraft_post::post::{engine, machine};
use serde_json::Value;

const STREAM: &str = include_str!("../klartext/contour.cnc");
const MCH: &str = include_str!("../../../../assets/machines/fehlmann-picomax55.mch");

const ARCS: &str = "Plunge X 110000 Y 25000 Z 9000 F 120000\n\
Arc CCW X 100000 Y 35000 Z 9000 F 350000 I 100000 J 25000\n\
Arc CW X 110000 Y 25000 Z 9000 F 350000 I 100000 J 25000\n";

/// A helical entry: one full turn from Z11 to Z10 (world), then a CCW and a
/// CW quarter turn down to Z9, then the contour's own exit.
const HELIX_ENTRY: &str = "Plunge X 110000 Y 25000 Z 11000 F 120000\n\
Arc CCW X 110000 Y 25000 Z 10000 F 350000 I 100000 J 25000\n\
Arc CCW X 100000 Y 35000 Z 9500 F 350000 I 100000 J 25000\n\
Arc CW X 110000 Y 25000 Z 9000 F 350000 I 100000 J 25000\n";

fn picomax() -> Value {
    machine::mirror(&parse_mch(MCH).expect("the Picomax machine file"))
}

fn script() -> String {
    std::fs::read_to_string(recorded::repo().join("assets/posts/heidenhain.cps")).expect("shipped post")
}

/// The contour stream with `body` in place of its plunge and arcs.
fn with_arcs(body: &str) -> String {
    let out = STREAM.replacen(ARCS, body, 1);
    assert_ne!(out, STREAM, "the variant must change the stream");
    out
}

fn run(machine: &Value, stream: &str) -> engine::PostOutput {
    engine::run(&script(), machine, stream).expect("the script runs")
}

/// The block bodies without their N numbers and the closing `*`.
fn bodies(nc: &str) -> Vec<String> {
    nc.lines()
        .filter_map(|l| l.strip_prefix('N').and_then(|l| l.split_once(' ')).map(|(_, b)| b.trim_end_matches('*').to_string()))
        .collect()
}

#[test]
fn din_iso_helix_posts_on_the_picomax_golden() {
    let out = run(&picomax(), &with_arcs(HELIX_ENTRY));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    recorded::compare("heidenhain.cps", "picomax_helix", "nc", &out.program);
}

#[test]
fn a_helix_writes_the_pole_then_g91_h_and_z_of_one_sign_then_g90() {
    let out = run(&picomax(), &with_arcs(HELIX_ENTRY));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let b = bodies(&out.program);
    let hs: Vec<usize> = b.iter().enumerate().filter(|(_, l)| l.contains(" G91 ")).map(|(i, _)| i).collect();
    assert_eq!(hs.len(), 3, "{b:#?}");
    // Ends equal in the stream: one full turn. Origin Z is 5: Z11 -> Z10 is Z-1.
    assert_eq!(b[hs[0]], "G13 G91 H+360 Z-1 F350");
    assert_eq!(b[hs[1]], "G13 G91 H+90 Z-0.5 F350");
    // CW: G12 and a negative H together.
    assert_eq!(b[hs[2]], "G12 G91 H-90 Z-0.5 F350");
    for &i in &hs {
        // The pole is the arc centre, in the preset frame, in the block before.
        assert_eq!(b[i - 1], "I+0 J+0", "{b:#?}");
        // G90 at once: no later word is read incrementally.
        assert!(b[i + 1].starts_with("G01 G90 X"), "{b:#?}");
    }
    assert_eq!(b[hs[0] + 1], "G01 G90 X+10 Y+0 Z+5 F350");
    assert_eq!(b[hs[1] + 1], "G01 G90 X+0 Y+10 Z+4.5 F350");
    assert_eq!(b[hs[2] + 1], "G01 G90 X+10 Y+0 Z+4 F350");
    // No Cartesian arc: each arc of this stream is a helix.
    assert!(!b.iter().any(|l| l.starts_with("G02") || l.starts_with("G03")), "{b:#?}");
}

/// A Z change under the 1 um grid of the words is no helix: the G03 block
/// is written at the start Z. Before #4095 this arc was refused.
#[test]
fn a_z_change_under_the_word_grid_writes_a_cartesian_arc() {
    let stream = STREAM.replacen("Arc CCW X 100000 Y 35000 Z 9000", "Arc CCW X 100000 Y 35000 Z 8999.6", 1);
    assert_ne!(stream, STREAM);
    let out = run(&picomax(), &stream);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let b = bodies(&out.program);
    assert!(!b.iter().any(|l| l.contains("G91")), "{b:#?}");
    assert!(b.iter().any(|l| l == "G03 X+0 Y+10 Z+4 F350"), "{b:#?}");
}

/// Radius 100 mm, from (100, 0) to (28, 96) in the preset frame: the sweep
/// is 73.7397953... degrees, so H+73.7398 ends 8.2e-6 mm off the path end.
/// It posts at the Picomax tolerance; at 0.000001 mm it is refused by name
/// and nothing of the helix is written.
#[test]
fn a_helix_whose_computed_end_leaves_the_path_end_is_refused_by_name() {
    let stream = with_arcs(
        "Rapid X 200000 Y 25000 Z 15000\n\
Plunge X 200000 Y 25000 Z 9000 F 120000\n\
Arc CCW X 128000 Y 121000 Z 8000 F 350000 I 100000 J 25000\n",
    )
    .replacen("Rapid X 110000 Y 25000 Z 15000\n", "", 1)
    .replace("PARAM StartX 110", "PARAM StartX 200")
    .replace("Feed X 115000 Y 25000 Z 9000", "Feed X 128000 Y 121000 Z 9000")
    .replace("Rapid X 115000 Y 25000 Z 15000", "Rapid X 128000 Y 121000 Z 15000");
    let out = run(&picomax(), &stream);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert!(bodies(&out.program).iter().any(|l| l == "G13 G91 H+73.7398 Z-1 F350"), "{}", out.program);
    let mut tight = picomax();
    tight["arcTolerance"] = serde_json::json!(0.000001);
    let refused = run(&tight, &stream);
    assert!(
        refused.warnings.iter().any(|w| w.contains(
            "operation Arc contour: helix end point: G91 H+73.7398 ends 0.000008 mm from the path end X28 Y96, limit 0.000001 mm - refused, not posted"
        )),
        "{:?}",
        refused.warnings
    );
    assert!(!refused.program.contains("G91"), "{}", refused.program);
}

/// A second section of the same tool opens with a helix: no tool change, so
/// the section's first motion block owes `G40 G90` (`modalWait`). That word
/// pair is written in a positioning block of its own before the pole, never
/// in the `G91` helix block (a block with G90 and G91 has no defined reading).
#[test]
fn a_helix_that_opens_a_section_without_a_tool_change_keeps_g90_out_of_its_g91_block() {
    let second = STREAM
        .split("TOOL 2 FLAT-6\n")
        .next()
        .expect("the stream's parameters")
        .replace("PARAM OperationName Arc contour", "PARAM OperationName Helix bore")
        .replace("PARAM StartX 110", "PARAM StartX 115")
        + "SECTION\n\
Arc CCW X 115000 Y 25000 Z 14000 F 350000 I 105000 J 25000\n\
Feed X 110000 Y 25000 Z 14000 F 220000\n\
Rapid X 110000 Y 25000 Z 15000\n\
ENDSECTION\n";
    let out = run(&picomax(), &format!("{STREAM}{second}"));
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let b = bodies(&out.program);
    assert_eq!(b.iter().filter(|l| l.starts_with("T")).count(), 1, "one tool call only: {b:#?}");
    let words = |l: &str| l.split(' ').map(str::to_string).collect::<Vec<_>>();
    for l in &b {
        let w = words(l);
        assert!(!(w.iter().any(|x| x == "G90") && w.iter().any(|x| x == "G91")), "G90 and G91 in one block: {l}");
    }
    let h = b.iter().position(|l| l.starts_with("G13 G91")).expect("the second section's helix");
    assert_eq!(b[h], "G13 G91 H+360 Z-1 F350", "{b:#?}");
    assert_eq!(b[h - 1], "I+5 J+0", "the pole: {b:#?}");
    // The section's G40 G90 rides a positioning block at the helix start,
    // after the first section's last block and before the pole.
    assert_eq!(b[h - 2], "G01 G40 G90 X+15 Y+0 Z+10 F350", "{b:#?}");
    assert_eq!(b[h + 1], "G01 G90 X+15 Y+0 Z+9 F350", "{b:#?}");
    assert!(!b[h + 2].contains("G40"), "{b:#?}");
}

/// The end limit of the helix is 0.016 mm when the machine's own
/// `arcTolerance` is larger. Radius 100 mm, a quarter turn from (100, 0) in
/// the preset frame; the end is moved out along the radius, so the
/// computed end is that far from the path end.
#[test]
fn the_helix_end_limit_is_0_016_mm_under_a_larger_arc_tolerance() {
    let stream = |end_y: &str| {
        with_arcs(&format!(
            "Rapid X 200000 Y 25000 Z 15000\n\
Plunge X 200000 Y 25000 Z 9000 F 120000\n\
Arc CCW X 100000 Y {end_y} Z 8000 F 350000 I 100000 J 25000\n"
        ))
        .replacen("Rapid X 110000 Y 25000 Z 15000\n", "", 1)
        .replace("PARAM StartX 110", "PARAM StartX 200")
        .replace("Feed X 115000 Y 25000 Z 9000", &format!("Feed X 100000 Y {end_y} Z 9000"))
        .replace("Rapid X 115000 Y 25000 Z 15000", &format!("Rapid X 100000 Y {end_y} Z 15000"))
    };
    let mut loose = picomax();
    loose["arcTolerance"] = serde_json::json!(1.0);
    let posted = run(&loose, &stream("125015"));
    assert!(posted.warnings.is_empty(), "{:?}", posted.warnings);
    assert!(bodies(&posted.program).iter().any(|l| l == "G13 G91 H+90 Z-1 F350"), "{}", posted.program);
    let refused = run(&loose, &stream("125017"));
    assert!(
        refused.warnings.iter().any(|w| w.contains("ends 0.017000 mm from the path end X0 Y100.017, limit 0.016 mm - refused, not posted")),
        "{:?}",
        refused.warnings
    );
    assert!(!refused.program.contains("G91"), "{}", refused.program);
}
