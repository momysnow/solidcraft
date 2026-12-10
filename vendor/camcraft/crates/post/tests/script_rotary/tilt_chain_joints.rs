//! #4417: a G43.4 post writes the joint angles of the machine's own
//! tilt chain, not the stream's pose letters. On the tilt head (A carries
//! B) the tool axis of the posted words is `Rx(A)·Ry(B)·Z`; the pose law
//! of the letters is `Ry(B)·Rx(A)·Z`. Each posted block must give back
//! the stream's tool axis on the machine's forward kinematics, and the
//! machine check judges the same angles that the post writes.
//!
//! Gate map: covers post::tilt_chain (the prelude `chainAngles`),
//! machine::tilt_chain, machine::judge, assets/posts/fanuc.cps,
//! assets/posts/doosan-dnm.cps.

use camcraft_post::cl::{Move, MoveKind, Toolpath};
use camcraft_post::geometry::Point3;
use camcraft_post::machine::{parse_mch, tilt_chain, Machine, MachineCheck, RotarySignConvention};
use camcraft_post::post::{Dump, cnc, dump, engine, machine::mirror};
use serde_json::Value;
use std::path::Path;

pub(super) const POSTS: [&str; 2] = ["assets/posts/fanuc.cps", "assets/posts/doosan-dnm.cps"];

pub(super) fn read(rel: &str) -> String {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../").join(rel);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{rel}: {e}"))
}

/// The tilt head with its two rotaries' names and axes swapped: B carries A.
fn swap_nest(text: &str) -> String {
    let mut v: Value = serde_json::from_str(text).expect("tilthead is JSON");
    let a = v.pointer_mut("/kinematics/default/parts/0/parts/1/parts/0").expect("the A part");
    let (an, aa) = (a["name"].clone(), a["axis"].clone());
    let b = &mut a["parts"][0];
    let (bn, ba) = (b["name"].clone(), b["axis"].clone());
    b["name"] = an;
    b["axis"] = aa;
    let a = v.pointer_mut("/kinematics/default/parts/0/parts/1/parts/0").expect("the A part");
    a["name"] = bn;
    a["axis"] = ba;
    v.to_string()
}

fn with_travel(text: &str, a: f64, b: f64) -> String {
    let mut v: Value = serde_json::from_str(text).expect("JSON");
    let outer = v.pointer_mut("/kinematics/default/parts/0/parts/1/parts/0").expect("outer rotary");
    let set = |p: &mut Value, t: f64| p["travel"] = serde_json::json!({ "min": -t, "max": t });
    let lim = |p: &Value| if p["name"] == "A" { a } else { b };
    let t = lim(outer);
    set(outer, t);
    let inner = &mut outer["parts"][0];
    let t = lim(inner);
    set(inner, t);
    v.to_string()
}

const POSES: [(f64, f64); 5] = [(30.0, 0.0), (-40.588, 68.859), (25.0, -50.0), (0.0, 45.0), (-60.0, -30.0)];

fn stream() -> String {
    let mut s = String::from("PARAM ClearancePlane 20\nTOOL 1 T1\nPARAM SpindleSpeed 6000\nSECTION\nRapid X 0 Y 0 Z 20000 A 30000 B 0 C 0\n");
    for (k, (a, b)) in POSES.iter().enumerate().skip(1) {
        let x = 10_000 * k;
        s.push_str(&format!("Feed X {x} Y 0 Z 0 F 300000 A {} B {} C 0\n", (a * 1000.0).round(), (b * 1000.0).round()));
    }
    s.push_str("ENDSECTION\n");
    s
}

pub(super) fn pose_axis(a: f64, b: f64) -> [f64; 3] {
    let (sa, ca) = a.to_radians().sin_cos();
    let (sb, cb) = b.to_radians().sin_cos();
    [sb * ca, -sa, cb * ca]
}

/// Forward kinematics of a head chain: `a_outer` is Rx(A)·Ry(B)·Z.
fn chain_axis(a: f64, b: f64, a_outer: bool) -> [f64; 3] {
    if !a_outer {
        return pose_axis(a, b);
    }
    let (sa, ca) = a.to_radians().sin_cos();
    let (sb, cb) = b.to_radians().sin_cos();
    [sb, -sa * cb, ca * cb]
}

fn word(line: &str, k: char) -> Option<f64> {
    line.split(' ').find_map(|w| w.strip_prefix(k).and_then(|r| r.parse::<f64>().ok()))
}

/// The modal (A, B) of each block that writes an X word and an angle word.
pub(super) fn posted_angles(program: &str) -> Vec<(f64, f64)> {
    let (mut a, mut b) = (0.0, 0.0);
    let mut out = Vec::new();
    for l in program.lines() {
        a = word(l, 'A').unwrap_or(a);
        b = word(l, 'B').unwrap_or(b);
        if word(l, 'X').is_some() && (l.contains(" A") || l.contains(" B")) {
            out.push((a, b));
        }
    }
    out
}

fn post(cps: &str, mch: &Machine) -> engine::PostOutput {
    let options = serde_json::json!({ "rotaryBrake": true });
    let out = engine::run_with(cps, &mirror(mch), &stream(), &options).expect("post");
    assert!(out.warnings.is_empty(), "{:?}\n{}", out.warnings, out.program);
    out
}

fn assert_axes(out: &engine::PostOutput, mch: &Machine, a_outer: bool) {
    let got = posted_angles(&out.program);
    assert_eq!(got.len(), POSES.len(), "one angle block per pose: {}", out.program);
    for ((pa, pb), (ja, jb)) in POSES.iter().zip(&got) {
        let want = pose_axis(*pa, *pb);
        let have = chain_axis(*ja, *jb, a_outer);
        let err = (0..3).map(|k| (want[k] - have[k]).abs()).fold(0.0, f64::max);
        assert!(err < 1e-4, "pose A{pa} B{pb}: posted A{ja} B{jb} gives {have:?}, the stream states {want:?}\n{}", out.program);
        // The machine check judges these very angles.
        let j = tilt_chain::joint_angles(mch, [*pa, *pb, 0.0]).expect("judged");
        assert!((j[0] - ja).abs() < 1.5e-3 && (j[1] - jb).abs() < 1.5e-3, "check {j:?} vs posted A{ja} B{jb}");
    }
}

#[test]
fn fanuc_posts_the_joint_angles_of_a_chain_where_a_carries_b() {
    let mch = parse_mch(&read("assets/machines/tilthead.mch")).expect("tilthead parses");
    let out = post(&read("assets/posts/fanuc.cps"), &mch);
    assert_axes(&out, &mch, true);
}

#[test]
fn doosan_dnm_posts_the_joint_angles_of_a_chain_where_a_carries_b() {
    let mch = parse_mch(&read("assets/machines/tilthead.mch")).expect("tilthead parses");
    let out = post(&read("assets/posts/doosan-dnm.cps"), &mch);
    assert_axes(&out, &mch, true);
}

#[test]
fn a_chain_where_b_carries_a_posts_the_pose_letters() {
    let mch = parse_mch(&swap_nest(&read("assets/machines/tilthead.mch"))).expect("swapped tilthead parses");
    for cps in POSTS {
        let out = post(&read(cps), &mch);
        assert_axes(&out, &mch, false);
        assert!(out.program.contains("A-40.588 B68.859"), "{cps}: the letters as they come: {}", out.program);
    }
}

#[test]
fn a_chain_with_no_stated_nest_is_refused_by_name() {
    let mch = serde_json::json!({
        "kinematics": { "static": { "rotaries": [
            { "letter": "A", "type": "rotary", "direction": [1.0, 0.0, 0.0] },
            { "letter": "B", "type": "rotary", "direction": [0.0, 1.0, 0.0] } ] } }
    });
    let options = serde_json::json!({ "rotaryBrake": true });
    for cps in POSTS {
        let out = engine::run_with(&read(cps), &mch, &stream(), &options).expect("post");
        assert_eq!(
            out.warnings,
            vec!["tilted move turns A and B - the machine file does not state which of the two rotaries carries the other, so their joint angles are unknown"],
            "{cps}"
        );
    }
}

fn leaning(a: f64, b: f64) -> Toolpath {
    Toolpath::new(vec![Move::new(
        MoveKind::Feed,
        Point3 { x: 0.0, y: 0.0, z: 0.0 },
        Point3 { x: 10.0, y: 0.0, z: 0.0 },
        Some(100.0),
    )
    .with_axis(pose_axis(a, b))])
}

#[test]
fn the_machine_check_judges_the_joint_angles_not_the_letters() {
    // A -40.588 B 68.859 holds A -67.2 B 45.1 on the tilt head: inside
    // the letters' 60/70 travel, outside the joint's.
    let head = read("assets/machines/tilthead.mch");
    let tight = parse_mch(&with_travel(&head, 60.0, 70.0)).expect("parses");
    let mut out = MachineCheck::default();
    out.check_path(&tight, None, &leaning(-40.588, 68.859), [0.0; 3], [false; 3], false);
    assert!(out.problems.iter().any(|p| p.contains("commands A -67.")), "{:?}", out.problems);
    // The same travel on the chain where B carries A holds the letters.
    let swapped = parse_mch(&with_travel(&swap_nest(&head), 60.0, 70.0)).expect("parses");
    let mut out = MachineCheck::default();
    out.check_path(&swapped, None, &leaning(-40.588, 68.859), [0.0; 3], [false; 3], false);
    assert!(out.problems.is_empty(), "{:?}", out.problems);
}

#[test]
fn a_pose_past_ninety_takes_the_second_solution_inside_the_travel() {
    // A 0 B 120 is the same rotation in either order; A 10 B 110 is not,
    // and its principal solution (B in -90..90) holds A 152.7, outside
    // the 120 travel - the other solution (A -27.3 B 112.3) is inside it.
    let mch = parse_mch(&read("assets/machines/tilthead.mch")).expect("tilthead parses");
    assert_eq!(tilt_chain::joint_angles(&mch, [0.0, 120.0, 0.0]).expect("ok"), [0.0, 120.0, 0.0]);
    let j = tilt_chain::joint_angles(&mch, [10.0, 110.0, 0.0]).expect("ok");
    assert!(j[0].abs() <= 120.0 && j[1].abs() <= 120.0, "{j:?}");
    let want = pose_axis(10.0, 110.0);
    let have = chain_axis(j[0], j[1], true);
    // The joints are the posted words, at 0.001 deg.
    assert!((0..3).all(|k| (want[k] - have[k]).abs() < 2e-5), "{have:?} vs {want:?}");
}

#[test]
fn both_g43_4_posts_and_machine_check_choose_the_solution_that_fits_signed_travel() {
    let mut mch = parse_mch(&read("assets/machines/tilthead.mch")).expect("tilthead parses");
    mch.sign_convention = Some(RotarySignConvention::TableRh);
    let a = mch.axes.iter_mut().find(|ax| ax.name == "A").expect("A rotary");
    a.travel = Some((-40.0, 160.0));
    let b = mch.axes.iter_mut().find(|ax| ax.name == "B").expect("B rotary");
    b.sign_convention = Some(RotarySignConvention::ToolRh);
    b.travel = Some((0.0, 120.0));

    // Unsigned principal A is about +153°, but its posted value is -153°.
    // Only the second solution fits the travel after applying the sign.
    let mut check = MachineCheck::default();
    check.check_path(&mch, None, &leaning(10.0, 110.0), [0.0; 3], [false; 3], false);
    assert!(check.is_ok(), "{:?}", check.problems);

    let stream = "\
PARAM ClearancePlane 20
TOOL 1 T1
PARAM SpindleSpeed 6000
SECTION
Rapid X 0 Y 0 Z 20000 A 11000 B 110000 C 0
Feed X 10000 Y 0 Z 0 F 300000 A 10000 B 110000 C 0
ENDSECTION
";
    let want = pose_axis(10.0, 110.0);
    let options = serde_json::json!({ "rotaryBrake": true });
    for cps in POSTS {
        let out = engine::run_with(&read(cps), &mirror(&mch), stream, &options).expect("post");
        assert!(out.warnings.is_empty(), "{cps}: {:?}\n{}", out.warnings, out.program);
        assert!(out.program.contains("G43.4"), "{cps}: {}", out.program);
        let angles = posted_angles(&out.program);
        let &(a, b) = angles.last().expect("the feed writes both rotary words");
        assert!((0.0..=160.0).contains(&a) && (90.0..=120.0).contains(&b), "{cps}: {angles:?}");
        let have = chain_axis(-a, b, true);
        assert!((0..3).all(|k| (want[k] - have[k]).abs() < 1e-4), "{cps}: {have:?} vs {want:?}");
    }
}

#[test]
fn a_cut_cannot_jump_between_reachable_joint_branches() {
    let mch = parse_mch(&read("assets/machines/tilthead.mch")).expect("tilthead parses");
    let stream = "\
PARAM ClearancePlane 20
TOOL 1 T1
PARAM SpindleSpeed 6000
SECTION
Rapid X 0 Y 0 Z 20000 A 10000 B 95800 C 0
Feed X 10000 Y 0 Z 0 F 300000 A 10000 B 95800 C 0
Feed X 20000 Y 0 Z 0 F 300000 A 10000 B 95900 C 0
ENDSECTION
";
    let options = serde_json::json!({ "rotaryBrake": true });
    for cps in POSTS {
        let script = read(cps);
        let err = engine::run_with(&script, &mirror(&mch), stream, &options)
            .expect_err("cut must not change branch");
        assert!(err.to_string().contains("no continuous A/B joint branch"), "{cps}: {err}");

        // A small change on the far-side branch is valid when a rapid
        // first positions there. The guard does not ban B past 90.
        let continuous = stream.replace("B 95800", "B 95950");
        let out = engine::run_with(&script, &mirror(&mch), &continuous, &options)
            .expect("one joint branch");
        assert!(out.warnings.is_empty(), "{cps}: {:?}", out.warnings);
        assert!(
            out.program.lines().any(|line| line.starts_with("G01 X20.") && word(line, 'B').is_some()),
            "{cps}: {}", out.program
        );
    }
}

#[test]
fn machine_check_and_posts_use_serialized_pose_for_branch_selection() {
    let head = read("assets/machines/tilthead.mch");
    let mch = parse_mch(&with_travel(&head, 119.9995, 120.0)).expect("tilthead parses");
    // Without stream rounding, principal A ≈ 119.99927 fits. After
    // serialization the principal word is A120., which does not fit.
    // A rapid states the pose first, so the feed starts from a known angle.
    let axis = pose_axis(10.0, 95.8428);
    let origin = Point3 { x: 0.0, y: 0.0, z: 0.0 };
    let path = Toolpath::new(vec![
        Move::new(MoveKind::Rapid, origin, origin, None).with_axis(axis),
        Move::new(MoveKind::Feed, origin, Point3 { x: 10.0, y: 0.0, z: 0.0 }, Some(100.0)).with_axis(axis),
    ]);
    // Each name is stated: the serializer writes a PARAM for each, and the
    // stream reader refuses a PARAM with an empty value.
    let stream = cnc::serialize(&dump(&path, &Dump {
        op_name: "tilt",
        op_kind: "2D Contour",
        setup_name: "Setup 1",
        tool_kind: "flat",
        tool_number: 1,
        tool_name: "T1",
        rpm: 6000.0,
        clearance_z: 20.0,
        ..Dump::default()
    }));
    assert!(stream.contains("A 10000 B 95843 C 0"), "{stream}");

    let mut check = MachineCheck::default();
    check.check_path(&mch, None, &path, [0.0; 3], [false; 3], false);
    assert!(check.is_ok(), "{:?}", check.problems);
    let [ja, jb, _] = tilt_chain::joint_angles(&mch, [10.0, 95.8428, 0.0]).expect("judged");
    assert!(ja < 0.0 && jb > 90.0, "must judge the alternate branch: A{ja} B{jb}");
    let options = serde_json::json!({ "rotaryBrake": true });
    for cps in POSTS {
        let out = engine::run_with(&read(cps), &mirror(&mch), &stream, &options).expect("post");
        assert!(out.warnings.is_empty(), "{cps}: {:?}", out.warnings);
        let angles = posted_angles(&out.program);
        let &(a, b) = angles.last().expect("writes the solved angles");
        assert!((a - ja).abs() <= 0.0005 && (b - jb).abs() <= 0.0005, "{cps}: {angles:?}");
    }
}

#[test]
fn doosan_unclamps_before_each_motion_that_changes_solved_a() {
    let mch = parse_mch(&read("assets/machines/tilthead.mch")).expect("tilthead parses");
    let cps = read(POSTS[1]);
    for record in [
        "Rapid X 10000 Y 10000 Z 20000 A 30000 B 30000 C 0",
        "Feed X 10000 Y 10000 Z 20000 F 300000 A 30000 B 30000 C 0",
        "Arc CCW X 10000 Y 10000 Z 20000 A 30000 B 30000 C 0 F 300000 I 0 J 10000",
    ] {
        let stream = format!("\
PARAM ClearancePlane 20
TOOL 1 T1
PARAM SpindleSpeed 6000
SECTION
Rapid X 0 Y 0 Z 20000 A 30000 B 0 C 0
{record}
ENDSECTION
");
        let options = serde_json::json!({ "rotaryBrake": true });
        let out = engine::run_with(&cps, &mirror(&mch), &stream, &options).expect("post");
        assert!(out.warnings.is_empty(), "{record}: {:?}", out.warnings);
        let lines: Vec<_> = out.program.lines().collect();
        let initial = lines.iter().position(|line| word(line, 'A') == Some(30.0)).expect("first A");
        let changed = lines.iter().position(|line| word(line, 'A') == Some(33.69)).expect("changed A");
        let between = &lines[initial + 1..changed];
        let clamp = between.iter().position(|line| *line == "M10").expect("clamp after rapid");
        assert!(between[clamp + 1..].contains(&"M11"), "{record}: {}", out.program);
    }
}

