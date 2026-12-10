//! The units, frames and limits of a URDF machine model (#3640): metres
//! to mm and radians to degrees at load, the `root_frame` placement, the
//! `sign` and `zero` of the axis map, the machine-file travel kept as the
//! program limit with a named note where a URDF `<limit>` disagrees, and
//! the report of each joint past its URDF mechanical stop (never a clamp).
//!
//! Provenance: our own tests over invented, hand-written URDF fixtures
//! (the public URDF XML specification; research #2593 for the limit
//! contract). No external model.
//!
//! Gate map (M4.4): covers camcraft_sim::machine_model.

use camcraft_sim::machine_model::urdf::{self, AxisKind, UrdfAxis, UrdfRootFrame, MM_PER_M};
use camcraft_sim::machine_model::MechanicalLimit;

use crate::urdf_fixture::{assert_span, axis, centre, of, spec, TempDir};

const TOL: f64 = 1e-9;

/// A root box, a fixed child placed by an origin in metres and radians,
/// a prismatic Z and a revolute A, and a continuous C.
const STAND: &str = r#"<robot name="stand">
  <link name="root"><collision><origin xyz="0.05 0 0"/><geometry><box size="0.1 0.2 0.3"/></geometry></collision></link>
  <link name="bracket"><collision><geometry><box size="0.01 0.02 0.04"/></geometry></collision></link>
  <link name="slide"><collision><geometry><box size="0.01 0.01 0.01"/></geometry></collision></link>
  <link name="tilt"><collision><origin xyz="0.1 0 0"/><geometry><box size="0.01 0.01 0.01"/></geometry></collision></link>
  <link name="spin"/>
  <joint name="mount" type="fixed"><parent link="root"/><child link="bracket"/>
    <origin xyz="0.1 0.2 0.3" rpy="1.5707963267948966 0 0"/></joint>
  <joint name="z_way" type="prismatic"><parent link="root"/><child link="slide"/><axis xyz="0 0 1"/>
    <limit lower="-0.2" upper="0.2"/></joint>
  <joint name="a_tilt" type="revolute"><parent link="root"/><child link="tilt"/><axis xyz="0 1 0"/>
    <limit lower="-1.5707963267948966" upper="1.5707963267948966"/></joint>
  <joint name="c_spin" type="continuous"><parent link="tilt"/><child link="spin"/><axis xyz="0 0 1"/></joint>
</robot>"#;

fn axes() -> Vec<UrdfAxis> {
    vec![
        axis("Z", AxisKind::Linear, "z_way", 1.0),
        axis("A", AxisKind::Rotary, "a_tilt", 1.0),
        axis("C", AxisKind::Rotary, "c_spin", 1.0),
    ]
}

fn zero_pose() -> [(&'static str, f64); 3] {
    [("Z", 0.0), ("A", 0.0), ("C", 0.0)]
}

#[test]
fn origins_and_sizes_go_from_metres_and_radians_to_mm_and_degrees() {
    assert_eq!(MM_PER_M, 1000.0);
    let dir = TempDir::new("units");
    let model = urdf::load(&spec(dir.path(), STAND, axes())).expect("loads");
    let home = model.pose(&zero_pose()).expect("pose");
    // The root box: 100 x 200 x 300 mm, its centre 50 mm along x.
    assert_span(&home, "root", [0.0, -100.0, -150.0], [100.0, 100.0, 150.0], TOL);
    // The bracket (10 x 20 x 40 mm) at (100, 200, 300) mm, rolled 90
    // degrees (pi/2 rad): its y extent goes onto z, its z extent onto y.
    assert_span(&home, "bracket", [95.0, 180.0, 290.0], [105.0, 220.0, 310.0], 1e-9);
}

#[test]
fn the_root_frame_places_the_root_link_in_mm_and_degrees() {
    let dir = TempDir::new("root");
    let mut s = spec(dir.path(), STAND, axes());
    s.root_frame = Some(UrdfRootFrame { offset: [10.0, 20.0, 30.0], rpy: [0.0, 0.0, 90.0] });
    let model = urdf::load(&s).expect("loads");
    let home = model.pose(&zero_pose()).expect("pose");
    // Yaw 90: (x, y) -> (-y, x), then the offset.
    assert_span(&home, "root", [-90.0, 20.0, -120.0], [110.0, 120.0, 180.0], 1e-9);
    // The bracket centre (100, 200, 300) -> (-200, 100, 300) + offset.
    let c = centre(of(&home, "bracket")[0]);
    assert!((c[0] + 190.0).abs() < 1e-9 && (c[1] - 120.0).abs() < 1e-9 && (c[2] - 330.0).abs() < 1e-9, "{c:?}");
}

#[test]
fn sign_and_zero_map_an_axis_value_to_the_joint_value() {
    let dir = TempDir::new("sign");
    let mut a = axes();
    a[0] = UrdfAxis { sign: -1.0, zero: 5.0, ..a[0].clone() };
    a[1] = UrdfAxis { zero: 90.0, ..a[1].clone() };
    let model = urdf::load(&spec(dir.path(), STAND, a)).expect("loads");
    // Z20 -> joint 5 - 20 = -15 mm along +z.
    let posed = model.pose(&[("Z", 20.0), ("A", 0.0), ("C", 0.0)]).expect("pose");
    assert_span(&posed, "slide", [-5.0, -5.0, -20.0], [5.0, 5.0, -10.0], 1e-9);
    // A0 -> joint 90 deg about +y: the box 100 mm along x goes to -z.
    let c = centre(of(&posed, "tilt")[0]);
    assert!(c[0].abs() < 1e-9 && (c[2] + 100.0).abs() < 1e-9, "{c:?}");
}

#[test]
fn the_urdf_limits_are_mechanical_stops_in_mm_and_degrees() {
    let dir = TempDir::new("stops");
    let model = urdf::load(&spec(dir.path(), STAND, axes())).expect("loads");
    let stops: Vec<(&str, &str, f64, f64)> = model
        .mechanical_limits()
        .iter()
        .map(|MechanicalLimit { axis, joint, lower, upper, .. }| (axis.as_str(), joint.as_str(), *lower, *upper))
        .collect();
    assert_eq!(stops.len(), 2, "a continuous joint has no stop: {stops:?}");
    assert_eq!((stops[0].0, stops[0].1), ("Z", "z_way"));
    assert!((stops[0].2 + 200.0).abs() < 1e-9 && (stops[0].3 - 200.0).abs() < 1e-9, "{stops:?}");
    assert_eq!((stops[1].0, stops[1].1), ("A", "a_tilt"));
    assert!((stops[1].2 + 90.0).abs() < 1e-9 && (stops[1].3 - 90.0).abs() < 1e-9, "{stops:?}");
}

#[test]
fn a_joint_past_its_stop_is_reported_and_never_clamped() {
    let dir = TempDir::new("past");
    let model = urdf::load(&spec(dir.path(), STAND, axes())).expect("loads");
    let inside = [("Z", 150.0), ("A", -45.0), ("C", 1000.0)];
    assert!(model.limit_findings(&inside).expect("checks").is_empty());
    let past = [("Z", 250.0), ("A", -100.0), ("C", 1.0e5)];
    let found = model.limit_findings(&past).expect("checks");
    assert_eq!(found.len(), 2, "{found:?}");
    assert_eq!((found[0].axis.as_str(), found[0].joint.as_str(), found[0].joint_value), ("Z", "z_way", 250.0));
    assert_eq!((found[1].axis.as_str(), found[1].joint.as_str(), found[1].joint_value), ("A", "a_tilt", -100.0));
    let text = found[0].to_string();
    for w in ["axis Z", "joint z_way", "250", "past the mechanical limit", "mm"] {
        assert!(text.contains(w), "{text}");
    }
    assert!(found[1].to_string().contains("deg"), "{}", found[1]);
    // The pose is not clamped: the slide stands at 250 mm.
    let posed = model.pose(&past).expect("a pose past the stop still poses");
    assert_span(&posed, "slide", [-5.0, -5.0, 245.0], [5.0, 5.0, 255.0], 1e-9);
    // Bad values refuse as in pose.
    let why = model.limit_findings(&[("Z", 0.0), ("A", 0.0)]).expect_err("C is missing");
    assert!(why.contains("axis C") && why.contains("no axis value"), "{why}");
}

#[test]
fn the_machine_file_travel_wins_and_a_disagreeing_limit_is_a_named_note() {
    let dir = TempDir::new("travel");
    let load = |z: Option<(f64, f64)>, a: Option<(f64, f64)>, sign: f64, zero: f64| {
        let mut ax = axes();
        ax[0].travel = z;
        ax[1] = UrdfAxis { travel: a, sign, zero, ..ax[1].clone() };
        urdf::load(&spec(dir.path(), STAND, ax)).expect("loads")
    };
    let limit_notes = |m: &camcraft_sim::machine_model::MachineModel| -> Vec<String> {
        m.notes.iter().filter(|n| n.contains("<limit>")).cloned().collect()
    };
    // Agreeing travel: no note. A linear travel is compared by its span only.
    assert!(limit_notes(&load(Some((-200.0, 200.0)), Some((-90.0, 90.0)), 1.0, 0.0)).is_empty());
    assert!(limit_notes(&load(Some((0.0, 400.0)), None, 1.0, 0.0)).is_empty());
    // A rotary travel is compared as joint values (zero + sign * travel).
    assert!(limit_notes(&load(None, Some((-90.0, 90.0)), -1.0, 0.0)).is_empty());
    assert!(limit_notes(&load(None, Some((-100.0, 80.0)), 1.0, 10.0)).is_empty());
    // Disagreeing: one named note each; the stops and the pose do not change.
    let m = load(Some((-150.0, 150.0)), Some((-120.0, 120.0)), 1.0, 0.0);
    let notes = limit_notes(&m);
    assert_eq!(notes.len(), 2, "{notes:?}");
    for (n, words) in notes.iter().zip([
        ["axis Z", "joint z_way", "span 400", "300", "machine-file travel stays the program limit"],
        ["axis A", "joint a_tilt", "-90..90", "-120..120", "machine-file travel stays the program limit"],
    ]) {
        for w in words {
            assert!(n.contains(w), "the note does not name {w:?}: {n}");
        }
    }
    assert!((m.mechanical_limits()[0].upper - 200.0).abs() < 1e-9, "the URDF stop stays the URDF stop");
}
