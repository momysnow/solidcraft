//! Loading and posing a URDF machine model (#3640): a 3-axis mill and a
//! 5-axis trunnion mill, with inline primitives, binary and ASCII STL,
//! OBJ, `<mesh scale>`, and `<collision>` preferred over `<visual>`. Each
//! body is marked `BodySource::Urdf`, which a check reports apart from a
//! generated model.
//!
//! Provenance: our own tests over invented, hand-written URDF fixtures
//! (the public URDF XML specification; forward kinematics of a serial
//! chain, J. J. Craig, "Introduction to Robotics"). No external model.
//!
//! Gate map (M4.4): covers camcraft_sim::machine_model.

use std::f64::consts::PI;

use camcraft_sim::machine_model::urdf::{self, AxisKind, UrdfSource};
use camcraft_sim::machine_model::{BodyKind, BodySource, SIDES};

use crate::urdf_fixture::{
    ascii_stl, assert_span, axis, binary_stl, box_tris, centre, obj, of, spec, TempDir,
};

/// A 3-axis mill: Y and X move the table, Z moves the head on a fixed
/// column. The saddle is an ASCII STL in metres, the table a binary STL
/// in mm with `scale 0.001`, the column an OBJ that only a `<visual>`
/// states, the head a cylinder; the nose frame states no geometry.
const VMC: &str = r#"<robot name="vmc3">
  <link name="base">
    <collision><origin xyz="0 0 -0.35"/><geometry><box size="0.8 0.5 0.1"/></geometry></collision>
  </link>
  <link name="saddle">
    <collision><origin xyz="0 0 -0.25"/><geometry><mesh filename="meshes/saddle.stl"/></geometry></collision>
  </link>
  <link name="table">
    <visual><geometry><sphere radius="1"/></geometry></visual>
    <collision><geometry><mesh filename="meshes/table.stl" scale="0.001 0.001 0.001"/></geometry></collision>
  </link>
  <link name="column"><visual><geometry><mesh filename="meshes/column.obj"/></geometry></visual></link>
  <link name="head">
    <collision><geometry><cylinder radius="0.05" length="0.2"/></geometry><origin xyz="0 0 0.1"/></collision>
  </link>
  <link name="nose_frame"/>
  <joint name="y_way" type="prismatic">
    <parent link="base"/><child link="saddle"/><axis xyz="0 1 0"/><limit lower="-0.25" upper="0.25"/>
  </joint>
  <joint name="col_mount" type="fixed"><parent link="base"/><child link="column"/><origin xyz="0 0.4 0"/></joint>
  <joint name="x_way" type="prismatic">
    <parent link="saddle"/><child link="table"/><axis xyz="1 0 0"/><limit lower="-0.4" upper="0.4"/>
  </joint>
  <joint name="z_way" type="prismatic">
    <parent link="column"/><child link="head"/><origin xyz="0 -0.4 0.1"/><axis xyz="0 0 1"/>
    <limit lower="-0.3" upper="0.1"/>
  </joint>
  <joint name="nose" type="fixed"><parent link="head"/><child link="nose_frame"/></joint>
</robot>"#;

fn vmc_dir() -> TempDir {
    let dir = TempDir::new("vmc");
    dir.write("meshes/saddle.stl", ascii_stl(&box_tris([-0.1; 3], [0.1; 3])).as_bytes());
    dir.write("meshes/table.stl", &binary_stl(&box_tris([-200.0, -100.0, -50.0], [200.0, 100.0, 0.0])));
    dir.write("meshes/column.obj", obj(&box_tris([-0.1, -0.1, 0.0], [0.1, 0.1, 0.6])).as_bytes());
    dir
}

fn vmc_axes() -> Vec<urdf::UrdfAxis> {
    vec![
        axis("X", AxisKind::Linear, "x_way", -1.0),
        axis("Y", AxisKind::Linear, "y_way", -1.0),
        axis("Z", AxisKind::Linear, "z_way", 1.0),
    ]
}

const TOL: f64 = 1e-6;

#[test]
fn a_3_axis_urdf_mill_loads_and_poses_at_two_positions() {
    let dir = vmc_dir();
    let mut s = spec(dir.path(), VMC, vmc_axes());
    s.tool_link = Some("head".into());
    s.table_link = Some("table".into());
    let model = urdf::load(&s).expect("the 3-axis URDF loads");
    let ids: Vec<&str> = model.part_ids().collect();
    assert_eq!(ids, ["base", "saddle", "column", "table", "head", "nose_frame"]);
    assert_eq!((model.tool_part(), model.table_part()), (Some(4), Some(3)));
    assert_eq!(model.bodies.len(), 5, "no body for the nose frame");

    let home = model.pose(&[("X", 0.0), ("Y", 0.0), ("Z", 0.0)]).expect("home pose");
    assert_span(&home, "base", [-400.0, -250.0, -400.0], [400.0, 250.0, -300.0], TOL);
    assert_span(&home, "saddle", [-100.0, -100.0, -350.0], [100.0, 100.0, -150.0], TOL);
    assert_span(&home, "table", [-200.0, -100.0, -50.0], [200.0, 100.0, 0.0], 1e-4);
    assert_span(&home, "column", [-100.0, 300.0, 0.0], [100.0, 500.0, 600.0], TOL);
    let allow = 50.0 / (PI / SIDES as f64).cos();
    let (lo, hi) = crate::urdf_fixture::bbox(&of(&home, "head")[0].triangles);
    assert!((lo[2] - 100.0).abs() < TOL && (hi[2] - 300.0).abs() < TOL, "head z {lo:?}..{hi:?}");
    assert!(hi[0] >= 50.0 - TOL && hi[0] <= allow + TOL, "head radius {}", hi[0]);

    // X100 Y-50 Z-200: the table moves against X and Y (sign -1) and
    // rides on the saddle; the head rides on Z; base and column stay.
    let cut = model.pose(&[("Z", -200.0), ("x", 100.0), ("Y", -50.0)]).expect("cut pose");
    assert_span(&cut, "table", [-300.0, -50.0, -50.0], [100.0, 150.0, 0.0], 1e-4);
    assert_span(&cut, "saddle", [-100.0, -50.0, -350.0], [100.0, 150.0, -150.0], TOL);
    assert_span(&cut, "base", [-400.0, -250.0, -400.0], [400.0, 250.0, -300.0], TOL);
    assert_span(&cut, "column", [-100.0, 300.0, 0.0], [100.0, 500.0, 600.0], TOL);
    let c = centre(of(&cut, "head")[0]);
    assert!(c.iter().zip([0.0, 0.0, 0.0]).all(|(a, b)| (a - b).abs() < TOL), "head centre {c:?}");
}

#[test]
fn collision_is_preferred_over_visual_and_each_fallback_is_a_named_note() {
    let dir = vmc_dir();
    let model = urdf::load(&spec(dir.path(), VMC, vmc_axes())).expect("loads");
    // The table states a 1 m visual sphere and a collision mesh: the mesh wins.
    let table = of(&model.bodies, "table");
    assert_eq!(table.len(), 1);
    assert_eq!(table[0].triangles.len(), 12, "the collision box, not the visual sphere");
    assert_eq!(model.notes.len(), 2, "{:?}", model.notes);
    assert!(model.notes.iter().any(|n| n.contains("link column") && n.contains("no <collision>") && n.contains("<visual>")),
        "{:?}", model.notes);
    assert!(model.notes.iter().any(|n| n.contains("link nose_frame") && n.contains("no body")), "{:?}", model.notes);
}

#[test]
fn each_urdf_body_is_marked_urdf_and_judged_apart_from_a_generated_model() {
    let dir = vmc_dir();
    let model = urdf::load(&spec(dir.path(), VMC, vmc_axes())).expect("loads");
    let posed = model.pose(&[("X", 10.0), ("Y", 0.0), ("Z", 0.0)]).expect("pose");
    for bodies in [&model.bodies, &posed] {
        for b in bodies.iter() {
            assert_eq!((b.source, b.kind), (BodySource::Urdf, BodyKind::Link), "{}", b.part_id);
        }
    }
    assert_eq!(BodySource::Urdf.judged_on(), "judged on a URDF machine model");
    assert_ne!(BodySource::Urdf.judged_on(), BodySource::Generated.judged_on());
    assert!(!BodySource::Urdf.judged_on().contains("generated"));
}

#[test]
fn a_urdf_file_is_read_from_the_base_directory() {
    let dir = vmc_dir();
    dir.write("robot.urdf", VMC.as_bytes());
    let mut s = spec(dir.path(), "", vmc_axes());
    s.source = UrdfSource::File("robot.urdf".into());
    let model = urdf::load(&s).expect("the file loads");
    assert_eq!(model.bodies.len(), 5);
}

/// A 5-axis trunnion mill: X, Y carry the cradle (A about X) and the
/// platter (C about Z, its joint origin yawed 90 degrees); Z carries the
/// head sphere. The cradle is an OBJ; the platter a disc and a marker box.
const TRUNNION: &str = r#"<robot name="trunnion5">
  <link name="base"><collision><origin xyz="0 0 -0.5"/><geometry><box size="1 1 0.1"/></geometry></collision></link>
  <link name="x_carriage"/>
  <link name="y_carriage"/>
  <link name="z_head"><collision><geometry><sphere radius="0.04"/></geometry></collision></link>
  <link name="cradle"><collision><geometry><mesh filename="cradle.OBJ"/></geometry></collision></link>
  <link name="platter">
    <collision><origin xyz="0 0 0.01"/><geometry><cylinder radius="0.08" length="0.02"/></geometry></collision>
    <collision><origin xyz="0.05 0 0.01"/><geometry><box size="0.02 0.02 0.02"/></geometry></collision>
  </link>
  <joint name="x" type="prismatic"><parent link="base"/><child link="x_carriage"/><axis xyz="1 0 0"/>
    <limit lower="-0.3" upper="0.3"/></joint>
  <joint name="y" type="prismatic"><parent link="x_carriage"/><child link="y_carriage"/><axis xyz="0 1 0"/>
    <limit lower="-0.2" upper="0.2"/></joint>
  <joint name="z" type="prismatic"><parent link="base"/><child link="z_head"/><origin xyz="0 0 0.3"/>
    <axis xyz="0 0 1"/><limit lower="-0.25" upper="0.05"/></joint>
  <joint name="a" type="revolute"><parent link="y_carriage"/><child link="cradle"/><origin xyz="0 0 0.1"/>
    <axis xyz="1 0 0"/><limit lower="-2.0943951023931953" upper="2.0943951023931953"/></joint>
  <joint name="c" type="continuous"><parent link="cradle"/><child link="platter"/>
    <origin xyz="0 0 0" rpy="0 0 1.5707963267948966"/><axis xyz="0 0 1"/></joint>
</robot>"#;

fn trunnion() -> (TempDir, urdf::UrdfLoadSpec) {
    let dir = TempDir::new("trunnion");
    dir.write("cradle.OBJ", obj(&box_tris([-0.15, -0.1, -0.1], [0.15, 0.1, 0.0])).as_bytes());
    let axes = vec![
        axis("X", AxisKind::Linear, "x", -1.0),
        axis("Y", AxisKind::Linear, "y", -1.0),
        axis("Z", AxisKind::Linear, "z", 1.0),
        axis("A", AxisKind::Rotary, "a", 1.0),
        axis("C", AxisKind::Rotary, "c", 1.0),
    ];
    let s = spec(dir.path(), TRUNNION, axes);
    (dir, s)
}

#[track_caller]
fn assert_near(got: [f64; 3], want: [f64; 3]) {
    assert!(got.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-6), "got {got:?}, want {want:?}");
}

#[test]
fn a_5_axis_trunnion_urdf_mill_loads_and_poses_at_two_positions() {
    let (_dir, s) = trunnion();
    let model = urdf::load(&s).expect("the 5-axis URDF loads");
    assert_eq!(model.bodies.len(), 5, "base, head, cradle, disc, marker");
    assert_eq!(model.notes.len(), 2, "two carriages state no geometry: {:?}", model.notes);
    let at = |x: f64, z: f64, a: f64, c: f64| {
        model.pose(&[("X", x), ("Y", 0.0), ("Z", z), ("A", a), ("C", c)]).expect("pose")
    };

    // Position 1: X10 Z-50 A0 C0. The marker sits 50 along the platter's
    // local x, which the 90 degree yaw of the C origin lays along +y.
    let p1 = at(10.0, -50.0, 0.0, 0.0);
    let platter = of(&p1, "platter");
    assert_near(centre(platter[1]), [-10.0, 50.0, 110.0]);
    assert_near(centre(platter[0]), [-10.0, 0.0, 110.0]);
    assert_near(centre(of(&p1, "z_head")[0]), [0.0, 0.0, 250.0]);
    assert_span(&p1, "cradle", [-160.0, -100.0, 0.0], [140.0, 100.0, 100.0], TOL);
    // C90 turns the marker about the platter's z: local +y is cradle -x.
    assert_near(centre(of(&at(10.0, -50.0, 0.0, 90.0), "platter")[1]), [-60.0, 0.0, 110.0]);

    // Position 2: X0 Z0 A90 C0. A turns the cradle about +x through its
    // origin (0, 0, 100): the disc axis lies along -y, the marker at
    // cradle (0, 50, 10) goes to (0, -10, 150).
    let p2 = at(0.0, 0.0, 90.0, 0.0);
    let platter = of(&p2, "platter");
    assert_near(centre(platter[1]), [0.0, -10.0, 150.0]);
    let (lo, hi) = crate::urdf_fixture::bbox(&platter[0].triangles);
    assert!((lo[1] + 20.0).abs() < 1e-6 && hi[1].abs() < 1e-6, "disc along -y: {lo:?}..{hi:?}");
    let (lo, hi) = crate::urdf_fixture::bbox(&of(&p2, "cradle")[0].triangles);
    assert_near(lo, [-150.0, 0.0, 0.0]);
    assert_near(hi, [150.0, 100.0, 200.0]);
}
