//! Provenance: clean-room tests of what the non-RTCP AC trunnion post
//! pass (#3590) leaves alone, what it refuses by name, its setup
//! overrides and the per-axis rotary sign convention.
//!
//! Gate map: covers post::trunnion_ik, post::trunnion_config,
//! post::kinematics.

use crate::ac_trunnion_pass::{lines, mirror, reference, spec, stream, OFFSET, OPT_IN, PIVOT, POINTS};
use crate::ac_trunnion_support::{trunnion_mch_json, TrunnionSpec};
use camcraft_post::kinematics::{
    analytical_branches, forward_machine, forward_part, MachinePose, PartPose, RotarySignConvention,
};
use camcraft_post::machine::{parse_mch, Machine};
use camcraft_post::post::trunnion_config::{ac_trunnion, machine_of, TrunnionOverrides};
use camcraft_post::post::{engine, machine, PostError};
use serde_json::{json, Value};

fn post(cps: &str, mch: &Value, stream: &str) -> Result<String, PostError> {
    engine::run_with(cps, mch, stream, &Value::Null).map(|o| o.program)
}

/// Each posted line is the stream point itself, with no inverse-time F.
fn untouched(program: &str) {
    let posted = lines(program);
    assert_eq!(posted.len(), 5, "{program}");
    for (l, p) in posted.iter().zip([0, 1, 2, 3, 3]) {
        assert_eq!(l.xyz, POINTS[p].0, "{program}");
        assert!(l.fi.is_none(), "{program}");
    }
}

#[test]
fn rtcp_machines_scripts_without_the_flag_and_3_axis_sections_post_unchanged() {
    let sim = stream("simultaneous 5-axis");
    untouched(&post(OPT_IN, &mirror(Some(true)), &sim).expect("rtcp true"));
    untouched(&post(OPT_IN, &mirror(None), &sim).expect("rtcp unstated"));
    let no_flag = OPT_IN.replace("var trunnionInverseKinematics = true;", "");
    untouched(&post(&no_flag, &mirror(Some(false)), &sim).expect("no manifest flag"));
    untouched(&post(OPT_IN, &mirror(Some(false)), &stream("3-axis")).expect("3-axis"));
    untouched(&post(OPT_IN, &mirror(Some(false)), &stream("3+2 indexed")).expect("3+2"));
}

fn refusal(mch: &Value, stream: &str) -> String {
    match post(OPT_IN, mch, stream) {
        Err(PostError::Refused(why)) => why,
        other => panic!("expected a refusal, got {other:?}"),
    }
}

#[test]
fn an_arc_in_a_simultaneous_section_is_refused_by_name() {
    let arc = stream("simultaneous 5-axis")
        .replacen("Feed X 20000", "Arc CCW X 20000", 1)
        .replacen("C 0 F 500000\nFeed X 30000", "C 0 F 500000 I 15000 J 5000\nFeed X 30000", 1);
    let why = refusal(&mirror(Some(false)), &arc);
    assert!(why.contains("operation S5") && why.contains("is an arc") && why.contains("linearize"), "{why}");
}

/// The raw `.mch` tree, with one key of rotary C removed.
fn raw_without(key: &str) -> Value {
    let mut v: Value = serde_json::from_str(&trunnion_mch_json(&spec(Some(false)))).expect("json");
    if let Some(c) = v.pointer_mut("/kinematics/default/parts/0/parts/0/parts/0").and_then(Value::as_object_mut) {
        c.remove(key);
    }
    v
}

#[test]
fn incomplete_trunnion_geometry_is_refused_by_name() {
    let sim = stream("simultaneous 5-axis");
    let why = refusal(&raw_without("offset"), &sim);
    assert!(why.contains("rotary C states no offset"), "{why}");
    // The raw door with the full geometry posts.
    assert!(post(OPT_IN, &raw_without("none"), &sim).is_ok());
    let m = parse_mch(&trunnion_mch_json(&spec(Some(false)))).expect("parses");
    let mut no_pivot = m.clone();
    for a in no_pivot.axes.iter_mut().filter(|a| a.name == "A") {
        a.pivot = None;
    }
    let why = ac_trunnion(&no_pivot, &TrunnionOverrides::default()).expect_err("no pivot");
    assert!(why.contains("rotary A states no pivot"), "{why}");
    let ov = TrunnionOverrides { a_pivot: Some(PIVOT), ..TrunnionOverrides::default() };
    assert!(ac_trunnion(&no_pivot, &ov).is_ok());
    let mut three = m;
    three.axes.retain(|a| a.name != "C");
    let why = ac_trunnion(&three, &TrunnionOverrides::default()).expect_err("no C");
    assert!(why.contains("exactly the rotaries A and C"), "{why}");
}

/// Each class of machine that is not an AC table-table is refused by name.
#[test]
fn a_machine_that_is_not_an_ac_table_table_is_refused_by_name() {
    let m = parse_mch(&trunnion_mch_json(&spec(Some(false)))).expect("parses");
    let refused = |edit: &dyn Fn(&mut Machine)| {
        let mut x = m.clone();
        edit(&mut x);
        ac_trunnion(&x, &TrunnionOverrides::default()).expect_err("refused")
    };
    let on = |x: &mut Machine, name: &str, f: &dyn Fn(&mut camcraft_post::machine::AxisLimits)| {
        x.axes.iter_mut().filter(|a| a.name == name).for_each(f);
    };
    type Edit<'e> = &'e dyn Fn(&mut Machine);
    let cases: [(Edit<'_>, &str); 6] = [
        (
            &|x| {
                let mut b = x.axes.iter().find(|a| a.name == "A").cloned().expect("A");
                b.name = "B".into();
                x.axes.push(b);
            },
            "exactly the rotaries A and C",
        ),
        (&|x| on(x, "C", &|a| a.parent = None), "rotary C must ride on rotary A"),
        (&|x| on(x, "A", &|a| a.parent = Some("C".into())), "rotary C must ride on rotary A"),
        (&|x| on(x, "C", &|a| a.turns_part = Some(false)), "rotary C turns the head"),
        (&|x| on(x, "A", &|a| a.axis = None), "rotary A states no axis vector"),
        (&|x| on(x, "C", &|a| a.axis = None), "rotary C states no axis vector"),
    ];
    for (edit, want) in cases {
        let why = refused(edit);
        assert!(why.contains(want), "want {want:?}: {why}");
    }
}

#[test]
fn a_foreign_record_in_a_simultaneous_section_is_refused_by_name() {
    let sim = stream("simultaneous 5-axis");
    for (rec, name) in [
        ("CYCLE DRILL X 10000 Y 5000 Z 0 R 11000 ENTRY 10000 Q 0 P 500 F 1", "a canned cycle"),
        ("COMP LEFT 3000", "cutter compensation"),
        ("PROBE 50", "a probing record"),
    ] {
        let with = sim.replacen("ENDSECTION", &format!("{rec}\nENDSECTION"), 1);
        let why = refusal(&mirror(Some(false)), &with);
        assert!(why.contains(&format!("operation S5: {name} in a simultaneous 5-axis section")), "{rec}: {why}");
    }
}

/// The mirror of `s`, with the travel of each linear axis set to `lim`.
fn mirror_with_travel(s: &TrunnionSpec<'_>, lim: [f64; 2]) -> Value {
    let mut v = machine::mirror(&parse_mch(&trunnion_mch_json(s)).expect("parses"));
    for a in v.pointer_mut("/kinematics/static/axes").and_then(Value::as_array_mut).into_iter().flatten() {
        if matches!(a.get("letter").and_then(Value::as_str), Some("X" | "Y" | "Z")) {
            a["travel"] = json!(lim);
        }
    }
    v
}

#[test]
fn a_solved_pose_outside_the_linear_travel_is_refused_by_name() {
    // A machine-zero datum: each stream point is inside the travel, but the
    // tilt about the far A pivot swings Y out of it.
    let s = TrunnionSpec { pivot: [0.0, -12.5, -400.0], offset: [0.0, 12.5, 400.0], ..spec(Some(false)) };
    assert!(POINTS.iter().all(|(p, _)| p.iter().all(|v| v.abs() <= 35.0)));
    let sim = stream("simultaneous 5-axis");
    let why = refusal(&mirror_with_travel(&s, [-35.0, 35.0]), &sim);
    assert!(why.contains("operation S5") && why.contains("outside the Y travel [-35, 35]"), "{why}");
    // A travel that holds each solved pose posts.
    assert!(post(OPT_IN, &mirror_with_travel(&s, [-500.0, 500.0]), &sim).is_ok());
}

#[test]
fn setup_params_override_the_datum_and_a_bad_value_is_refused() {
    let base = stream("simultaneous 5-axis");
    let with = |param: &str| base.replacen("TOOL 1", &format!("{param}\nTOOL 1"), 1);
    let program = post(OPT_IN, &mirror(Some(false)), &with("PARAM TrunnionWorkDatum 0 0 0")).expect("posts");
    let first = &lines(&program)[0];
    // A machine-zero datum: the home pose posts at tip + pivot + offset.
    for k in 0..3 {
        assert!((first.xyz[k] - (POINTS[0].0[k] + PIVOT[k] + OFFSET[k])).abs() < 1e-9, "{program}");
    }
    let why = refusal(&mirror(Some(false)), &with("PARAM TrunnionWcsOffset 1 2"));
    assert!(why.contains("TrunnionWcsOffset must be three finite numbers"), "{why}");
}

#[test]
fn a_zero_motion_duplicate_rapid_is_not_posted() {
    let base = stream("simultaneous 5-axis");
    let rapid = base.lines().find(|l| l.starts_with("Rapid ")).expect("rapid").to_owned();
    let doubled = base.replacen(&rapid, &format!("{rapid}\n{rapid}"), 1);
    let once = lines(&post(OPT_IN, &mirror(Some(false)), &base).expect("base"));
    let twice = lines(&post(OPT_IN, &mirror(Some(false)), &doubled).expect("doubled"));
    assert_eq!(twice.iter().filter(|l| l.kind == 'R').count(), 1);
    assert_eq!(twice.len(), once.len());
}

#[test]
fn the_builder_reads_both_doors_and_each_axis_sign() {
    let raw = parse_mch(&trunnion_mch_json(&spec(Some(false)))).expect("raw");
    let (from_raw, limits) = ac_trunnion(&raw, &TrunnionOverrides::default()).expect("raw door");
    let mirrored = machine_of(&mirror(Some(false))).expect("mirror door");
    let (from_mirror, _) = ac_trunnion(&mirrored, &TrunnionOverrides::default()).expect("mirror door");
    for cfg in [&from_raw, &from_mirror] {
        assert_eq!((cfg.a_pivot, cfg.c_offset), (PIVOT, OFFSET));
        assert_eq!(cfg.work_datum, reference().work_datum);
        assert_eq!(cfg.a.travel, Some((-110.0, 30.0)));
    }
    assert_eq!(from_raw.sign, RotarySignConvention::TableRightHand);
    assert_eq!(limits.rotary_deg_per_min[0], Some(1500.0));
    // One axis states its own convention; the other keeps the machine's.
    let mut v: Value = serde_json::from_str(&trunnion_mch_json(&spec(Some(false)))).expect("json");
    v["kinematics"]["default"]["parts"][0]["parts"][0]["sign_convention"] = json!("tool_rh");
    let m = parse_mch(&v.to_string()).expect("parses");
    let (mixed, _) = ac_trunnion(&m, &TrunnionOverrides::default()).expect("mixed");
    assert_eq!(mixed.a.sign, Some(RotarySignConvention::ToolRightHand));
    // Tool right-hand A at +t is table right-hand A at -t; C is unchanged.
    let pose = |a: f64| MachinePose { xyz: [3.0, -4.0, 5.0], a_deg: a, c_deg: 40.0 };
    let p = forward_part(&mixed, pose(25.0)).expect("mixed");
    let q = forward_part(&from_raw, pose(-25.0)).expect("table");
    for k in 0..3 {
        assert!((p.tip[k] - q.tip[k]).abs() < 1e-9 && (p.axis[k] - q.axis[k]).abs() < 1e-12, "{p:?} {q:?}");
    }
    let part = PartPose { tip: [3.0, -4.0, 5.0], axis: [0.3, -0.2, 0.93] };
    let (mp, ap) = forward_machine(&mixed, part, 25.0, 40.0).expect("a own");
    let (mq, aq) = forward_machine(&from_raw, part, -25.0, 40.0).expect("table");
    for k in 0..3 {
        assert!((mp.xyz[k] - mq.xyz[k]).abs() < 1e-9, "{mp:?} {mq:?}");
        assert!((ap[k] - aq[k]).abs() < 1e-12, "{ap:?} {aq:?}");
    }
    let a_key = |b: &camcraft_post::kinematics::AcCandidate, flip: f64| ((flip * b.a_deg * 1e6).round(), (b.c_deg * 1e6).round());
    let mut own: Vec<_> = analytical_branches(&mixed, part.axis, 0.0).expect("a own").iter().map(|b| a_key(b, -1.0)).collect();
    let mut table: Vec<_> = analytical_branches(&from_raw, part.axis, 0.0).expect("table").iter().map(|b| a_key(b, 1.0)).collect();
    own.sort_by(|x, y| x.partial_cmp(y).expect("finite"));
    table.sort_by(|x, y| x.partial_cmp(y).expect("finite"));
    assert_eq!(own, table);
    // The same for C: tool right-hand C at +t is table right-hand C at -t,
    // in the forward maps and in the IK branches.
    let mut v: Value = serde_json::from_str(&trunnion_mch_json(&spec(Some(false)))).expect("json");
    v["kinematics"]["default"]["parts"][0]["parts"][0]["parts"][0]["sign_convention"] = json!("tool_rh");
    let (c_own, _) = ac_trunnion(&parse_mch(&v.to_string()).expect("parses"), &TrunnionOverrides::default()).expect("c");
    assert_eq!((c_own.a.sign, c_own.c.sign), (None, Some(RotarySignConvention::ToolRightHand)));
    let at = |a: f64, c: f64| MachinePose { xyz: [3.0, -4.0, 5.0], a_deg: a, c_deg: c };
    let p = forward_part(&c_own, at(-25.0, 40.0)).expect("c own");
    let q = forward_part(&from_raw, at(-25.0, -40.0)).expect("table");
    for k in 0..3 {
        assert!((p.tip[k] - q.tip[k]).abs() < 1e-9 && (p.axis[k] - q.axis[k]).abs() < 1e-12, "{p:?} {q:?}");
    }
    let part = PartPose { tip: [3.0, -4.0, 5.0], axis: [0.3, -0.2, 0.93] };
    let (mp, _) = forward_machine(&c_own, part, -25.0, 40.0).expect("c own");
    let (mq, _) = forward_machine(&from_raw, part, -25.0, -40.0).expect("table");
    for k in 0..3 {
        assert!((mp.xyz[k] - mq.xyz[k]).abs() < 1e-9, "{mp:?} {mq:?}");
    }
    let key = |b: &camcraft_post::kinematics::AcCandidate, flip: f64| ((b.a_deg * 1e6).round(), (flip * b.c_deg * 1e6).round());
    let mut own: Vec<_> = analytical_branches(&c_own, part.axis, 0.0).expect("c own").iter().map(|b| key(b, -1.0)).collect();
    let mut table: Vec<_> = analytical_branches(&from_raw, part.axis, 0.0).expect("table").iter().map(|b| key(b, 1.0)).collect();
    own.sort_by(|x, y| x.partial_cmp(y).expect("finite"));
    table.sort_by(|x, y| x.partial_cmp(y).expect("finite"));
    assert_eq!(own, table);
}
