//! Provenance: clean-room tests of how the non-RTCP AC trunnion post pass
//! (#3590) moves between poses: a rapid that tilts, the move into a
//! section, the C winding across sections, and the frame of the linear
//! travel (review of PR #4991).
//!
//! Gate map: covers post::trunnion_ik, post::kinematics.

use crate::ac_trunnion_pass::{lines, mirror, reference, Line, OPT_IN};
use camcraft_post::kinematics::{forward_part, MachinePose};
use camcraft_post::post::{engine, PostError};
use serde_json::Value;

fn word(kind: &str, p: [f64; 3], abc: [f64; 3]) -> String {
    let m = |v: f64| (v * 1000.0).round() as i64;
    let f = if kind == "Feed" { " F 500000" } else { "" };
    format!(
        "{kind} X {} Y {} Z {} A {} B {} C {}{f}\n",
        m(p[0]), m(p[1]), m(p[2]), m(abc[0]), m(abc[1]), m(abc[2])
    )
}

/// One section with `moves` (kind, tip, stream A B C).
fn section(name: &str, mode: &str, moves: &[(&str, [f64; 3], [f64; 3])]) -> String {
    let body: String = moves.iter().map(|(k, p, abc)| word(k, *p, *abc)).collect();
    format!("PARAM OperationName {name}\nPARAM SectionMode {mode}\nTOOL 1 BALL6\nSECTION\n{body}ENDSECTION\n")
}

fn post(sections: &[String]) -> Result<String, PostError> {
    let stream = format!("; HSMW-CNC v1\n{}", sections.concat());
    engine::run_with(OPT_IN, &mirror(Some(false)), &stream, &Value::Null).map(|o| o.program)
}

fn tip(l: &Line) -> [f64; 3] {
    let at = MachinePose { xyz: l.xyz, a_deg: l.a, c_deg: l.c };
    forward_part(&reference(), at).expect("forward").tip
}

/// The largest distance of the tip from the straight line between the
/// stated tips of two posted blocks, while the machine moves each axis
/// linearly from one block to the next.
fn worst_chord(posted: &[Line]) -> f64 {
    let mut worst = 0.0f64;
    for w in posted.windows(2) {
        let (p, q) = (&w[0], &w[1]);
        let (tp, tq) = (tip(p), tip(q));
        for s in [0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875] {
            let lerp = |a: f64, b: f64| a + (b - a) * s;
            let at = MachinePose {
                xyz: [0, 1, 2].map(|k| lerp(p.xyz[k], q.xyz[k])),
                a_deg: lerp(p.a, q.a),
                c_deg: lerp(p.c, q.c),
            };
            let got = forward_part(&reference(), at).expect("forward").tip;
            let want = [0, 1, 2].map(|k| lerp(tp[k], tq[k]));
            let d = (0..3).map(|k| (got[k] - want[k]).powi(2)).sum::<f64>().sqrt();
            worst = worst.max(d);
        }
    }
    worst
}

const SIM: &str = "simultaneous 5-axis";
const T: [f64; 3] = [0.0, 0.0, 20.0];

#[test]
fn a_rapid_that_tilts_keeps_the_tip_on_its_line() {
    let s = section("TILT", SIM, &[("Rapid", T, [0.0; 3]), ("Rapid", T, [30.0, 0.0, 0.0]), ("Feed", [0.0, 0.0, 10.0], [30.0, 0.0, 0.0])]);
    let program = post(&[s]).expect("posts");
    let posted = lines(&program);
    assert!(posted.iter().filter(|l| l.kind == 'R').count() > 2, "the tilting rapid is subdivided:\n{program}");
    let worst = worst_chord(&posted);
    assert!(worst <= 0.02, "the tip leaves its line by {worst:.4} mm:\n{program}");
}

#[test]
fn the_move_into_a_section_from_a_3_axis_pose_is_subdivided() {
    let top = [0.0, 0.0, 40.0];
    let flat = section("FLAT", "3-axis", &[("Rapid", top, [0.0; 3])]);
    let tilt = section("TILT", SIM, &[("Rapid", top, [30.0, 0.0, 0.0]), ("Feed", [0.0, 0.0, 30.0], [30.0, 0.0, 0.0])]);
    let program = post(&[flat, tilt]).expect("posts");
    let posted = lines(&program);
    assert!(posted.len() > 3, "the entry is subdivided:\n{program}");
    let worst = worst_chord(&posted);
    assert!(worst <= 0.02, "the tip leaves its line by {worst:.4} mm:\n{program}");
}

#[test]
fn the_next_section_keeps_the_c_winding_of_the_last() {
    let top = [0.0, 0.0, 40.0];
    let turn: Vec<_> = (0..=10).map(|i| ("Feed", top, [30.0, 0.0, 35.0 * i as f64])).collect();
    let mut first = vec![("Rapid", top, [30.0, 0.0, 0.0])];
    first.extend(turn);
    let again = section("AGAIN", SIM, &[("Rapid", top, [30.0, 0.0, 350.0]), ("Feed", [0.0, 0.0, 30.0], [30.0, 0.0, 350.0])]);
    let program = post(&[section("TURN", SIM, &first), again]).expect("posts");
    let posted = lines(&program);
    // The last block of TURN and the first block of AGAIN: the same pose.
    let rapids: Vec<usize> = posted.iter().enumerate().filter(|(_, l)| l.kind == 'R').map(|(i, _)| i).collect();
    let k = *rapids.last().expect("AGAIN opens with a rapid");
    let (end, open) = (&posted[k - 1], &posted[k]);
    assert!(end.c.abs() > 300.0, "TURN winds C to {}:\n{program}", end.c);
    assert!((open.c - end.c).abs() < 1e-6, "C {} -> {}: a full table turn for the same pose:\n{program}", end.c, open.c);
    assert!(worst_chord(&posted) <= 0.02, "{program}");
}

#[test]
fn the_linear_travel_is_read_in_program_coordinates() {
    // The default work datum is the C centre at home, Z -122; at A = C = 0
    // the posted XYZ is the tip. The fixture's Z travel is [-250, 250].
    let at = |z: f64| section("Z", SIM, &[("Rapid", [0.0, 0.0, z], [0.0; 3]), ("Feed", [0.0, 0.0, z + 10.0], [0.0; 3])]);
    let why = match post(&[at(250.5)]) {
        Err(PostError::Refused(why)) => why,
        other => panic!("posted Z 250.5 is outside the travel, got {other:?}"),
    };
    assert!(why.contains("outside the Z travel [-250, 250]") && why.contains("program coordinates"), "{why}");
    let program = post(&[at(-200.0)]).expect("posted Z -200 is inside the travel");
    assert!((lines(&program)[0].xyz[2] + 200.0).abs() < 1e-9, "{program}");
}

#[test]
fn a_section_after_a_tilted_pose_that_the_pass_did_not_solve_is_refused() {
    let top = [0.0, 0.0, 40.0];
    let indexed = section("IDX", "3+2 indexed", &[("Rapid", top, [30.0, 0.0, 0.0])]);
    let tilt = section("TILT", SIM, &[("Rapid", top, [30.0, 0.0, 0.0]), ("Feed", [0.0, 0.0, 30.0], [30.0, 0.0, 0.0])]);
    let why = match post(&[indexed, tilt]) {
        Err(PostError::Refused(why)) => why,
        other => panic!("expected a refusal, got {other:?}"),
    };
    assert!(why.contains("operation TILT") && why.contains("the machine pose there is not known"), "{why}");
}

#[test]
fn an_unsolved_entry_requires_all_stated_rotary_angles_to_be_zero() {
    // These rotations leave the tool axis vertical. They do not establish
    // the machine pose that an unseeded solver assumes.
    for abc in [[0.0, 0.0, 90.0], [360.0, 0.0, 0.0], [0.0, 360.0, 0.0], [0.0, 0.0, 360.0], [0.0, 0.0, -0.001]] {
        let top = [0.0, 0.0, 40.0];
        let end = [5.0, 0.0, 40.0];
        let indexed = section("IDX", "3+2 indexed", &[("Rapid", top, abc), ("Feed", end, abc)]);
        let tilt = section("TILT", SIM, &[("Rapid", end, [30.0, 0.0, 90.0]), ("Feed", [5.0, 0.0, 30.0], [30.0, 0.0, 90.0])]);
        let why = match post(&[indexed, tilt]) {
            Err(PostError::Refused(why)) => why,
            other => panic!("expected a refusal for unsolved angles {abc:?}, got {other:?}"),
        };
        assert!(why.contains("operation TILT") && why.contains("the machine pose there is not known"), "{abc:?}: {why}");
    }
}

#[test]
fn an_unsolved_entry_from_a_setup_that_turns_the_part_is_not_known() {
    // Turned about Z alone, the tool axis stays vertical and the stated
    // angles zero, but the post stood the table at the setup's turn.
    let top = [0.0, 0.0, 40.0];
    let indexed = format!("PARAM PartTurn 0 -1 0 1 0 0 0 0 1\n{}", section("IDX", "3+2 indexed", &[("Rapid", top, [0.0; 3])]));
    let tilt = section("TILT", SIM, &[("Rapid", top, [30.0, 0.0, 0.0]), ("Feed", [0.0, 0.0, 30.0], [30.0, 0.0, 0.0])]);
    let why = match post(&[indexed, tilt]) {
        Err(PostError::Refused(why)) => why,
        other => panic!("expected a refusal, got {other:?}"),
    };
    assert!(why.contains("operation TILT") && why.contains("turns the part"), "{why}");
}
