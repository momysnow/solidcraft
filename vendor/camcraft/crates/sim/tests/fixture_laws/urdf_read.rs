//! The URDF document reader of the machine model (#3640): links, joints
//! and collision/visual geometry as plain data, with the numbers as the
//! file states them (metres, radians) and the specification's defaults.
//! Unsafe or malformed XML, a root that is not `<robot>`, a missing name
//! or required attribute, and a number that is not finite refuse by name.
//!
//! Provenance: our own tests over hand-written URDF text, from the public
//! URDF XML specification. No external model.
//!
//! Gate map (M4.4): covers camcraft_sim::machine_model.

use std::f64::consts::FRAC_PI_2;

use camcraft_sim::machine_model::urdf::{
    read_urdf, AxisKind, UrdfAxis, UrdfJointType, UrdfLimit, UrdfOrigin, UrdfShape,
};

const DOC: &str = r#"<?xml version="1.0"?>
<!-- a two-axis test stand -->
<robot name="stand">
  <material name="grey"><color rgba="0.5 0.5 0.5 1"/></material>
  <link name="base">
    <inertial><mass value="10"/></inertial>
    <collision>
      <origin xyz="0 0 -0.05" rpy="0 0 1.5707963267948966"/>
      <geometry><box size="0.4 0.3 0.1"/></geometry>
    </collision>
    <visual><geometry><mesh filename="meshes/base.stl"/></geometry></visual>
  </link>
  <link name="slide">
    <visual><geometry><cylinder radius="0.02" length="0.1"/></geometry></visual>
    <collision><geometry><mesh filename="meshes/slide.obj" scale="0.001 0.001 0.002"/></geometry></collision>
    <collision><geometry><sphere radius="0.01"/></geometry></collision>
  </link>
  <link name="frame"/>
  <joint name="x_slide" type="prismatic">
    <parent link="base"/>
    <child link="slide"/>
    <origin xyz="0.1 0.2 0.3" rpy="0.1 0.2 0.3"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.25" upper="0.5" effort="100" velocity="1"/>
  </joint>
  <joint name="c_turn" type="continuous">
    <parent link="slide"/>
    <child link="frame"/>
  </joint>
  <transmission name="t"><type>simple</type></transmission>
</robot>
"#;

#[test]
fn reads_links_joints_and_geometry_as_the_file_states_them() {
    let doc = read_urdf(DOC).expect("the document reads");
    assert_eq!(doc.name, "stand");
    let names: Vec<&str> = doc.links.iter().map(|l| l.name.as_str()).collect();
    assert_eq!(names, ["base", "slide", "frame"]);

    let base = &doc.links[0];
    assert_eq!(base.collisions.len(), 1);
    assert_eq!(base.collisions[0].origin, UrdfOrigin { xyz: [0.0, 0.0, -0.05], rpy: [0.0, 0.0, FRAC_PI_2] });
    assert_eq!(base.collisions[0].shape, UrdfShape::Box { size: [0.4, 0.3, 0.1] });
    assert_eq!(base.visuals[0].shape, UrdfShape::Mesh { filename: "meshes/base.stl".into(), scale: [1.0; 3] });

    let slide = &doc.links[1];
    assert_eq!(slide.visuals[0].shape, UrdfShape::Cylinder { radius: 0.02, length: 0.1 });
    assert_eq!(slide.visuals[0].origin, UrdfOrigin::default());
    assert_eq!(slide.collisions.len(), 2);
    assert_eq!(slide.collisions[0].shape, UrdfShape::Mesh { filename: "meshes/slide.obj".into(), scale: [0.001, 0.001, 0.002] });
    assert_eq!(slide.collisions[1].shape, UrdfShape::Sphere { radius: 0.01 });
    assert!(doc.links[2].collisions.is_empty() && doc.links[2].visuals.is_empty());

    let x = &doc.joints[0];
    assert_eq!((x.name.as_str(), &x.kind), ("x_slide", &UrdfJointType::Prismatic));
    assert_eq!((x.parent.as_str(), x.child.as_str()), ("base", "slide"));
    assert_eq!(x.origin, UrdfOrigin { xyz: [0.1, 0.2, 0.3], rpy: [0.1, 0.2, 0.3] });
    assert_eq!(x.axis, [0.0, 0.0, 1.0]);
    assert_eq!(x.limit, Some(UrdfLimit { lower: -0.25, upper: 0.5 }));

    // The specification's defaults: axis 1 0 0, zero origin, no limit.
    let c = &doc.joints[1];
    assert_eq!(c.kind, UrdfJointType::Continuous);
    assert_eq!(c.axis, [1.0, 0.0, 0.0]);
    assert_eq!(c.origin, UrdfOrigin::default());
    assert_eq!(c.limit, None);
}

#[test]
fn joint_types_keep_the_file_word() {
    for (word, kind) in [
        ("revolute", UrdfJointType::Revolute),
        ("fixed", UrdfJointType::Fixed),
        ("floating", UrdfJointType::Floating),
        ("planar", UrdfJointType::Planar),
        ("spherical", UrdfJointType::Unknown("spherical".into())),
    ] {
        let text = DOC.replace("type=\"continuous\"", &format!("type=\"{word}\""));
        let doc = read_urdf(&text).expect("reads");
        assert_eq!(doc.joints[1].kind, kind);
        assert_eq!(doc.joints[1].kind.word(), word);
    }
    // An unstated <limit> bound is zero.
    let doc = read_urdf(&DOC.replace("lower=\"-0.25\" ", "")).expect("reads");
    assert_eq!(doc.joints[0].limit, Some(UrdfLimit { lower: 0.0, upper: 0.5 }));
}

#[test]
fn an_axis_map_entry_defaults_to_sign_one_zero_zero_and_no_travel() {
    let a = UrdfAxis::new("X", AxisKind::Linear, "x_slide");
    assert_eq!((a.letter.as_str(), a.kind, a.joint.as_deref()), ("X", AxisKind::Linear, Some("x_slide")));
    assert_eq!((a.sign, a.zero, a.travel), (1.0, 0.0, None));
}

#[track_caller]
fn refused(text: &str, words: &[&str]) {
    let why = read_urdf(text).expect_err("the document must refuse");
    assert!(why.starts_with("machine model: URDF"), "{why}");
    for w in words {
        assert!(why.contains(w), "the refusal does not name {w:?}: {why}");
    }
}

#[test]
fn unsafe_xml_refuses_by_name() {
    let doctype = DOC.replace("<robot name", "<!DOCTYPE robot [<!ENTITY x \"y\">]>\n<robot name");
    refused(&doctype, &["<!DOCTYPE", "refused"]);
    refused(&DOC.replace("<link name=\"frame\"/>", "<!ENTITY x \"y\">"), &["<!ENTITY", "refused"]);
    let deep = format!("<robot>{}{}</robot>", "<a>".repeat(40), "</a>".repeat(40));
    refused(&deep, &["nesting", "32"]);
    refused("<robot><link name=\"a\"></robot>", &["not readable XML"]);
    refused("not xml at all", &["not readable XML"]);
}

#[test]
fn the_root_must_be_a_robot() {
    refused("<model name=\"m\"/>", &["<model>", "<robot>"]);
}

#[test]
fn a_link_or_joint_must_state_its_name_type_and_ends() {
    refused(&DOC.replace("<link name=\"frame\"/>", "<link/>"), &["<link>", "no name"]);
    refused(&DOC.replace("name=\"c_turn\" ", ""), &["<joint>", "no name"]);
    refused(&DOC.replace(" type=\"continuous\"", ""), &["joint c_turn", "no type"]);
    refused(&DOC.replace("<parent link=\"slide\"/>", ""), &["joint c_turn", "<parent link>"]);
    refused(&DOC.replace("<child link=\"frame\"/>", "<child/>"), &["joint c_turn", "<child link>"]);
}

#[test]
fn geometry_must_state_one_known_shape() {
    refused(&DOC.replace("<geometry><sphere radius=\"0.01\"/></geometry>", ""), &["link slide", "no <geometry>"]);
    refused(&DOC.replace("<sphere radius=\"0.01\"/>", ""), &["link slide", "no shape"]);
    refused(&DOC.replace("<sphere radius=\"0.01\"/>", "<sphere radius=\"0.01\"/><box size=\"1 1 1\"/>"), &["link slide", "more than one shape"]);
    refused(&DOC.replace("<sphere radius=\"0.01\"/>", "<capsule radius=\"0.01\" length=\"1\"/>"), &["link slide", "<capsule>", "not a supported geometry"]);
    refused(&DOC.replace("<sphere radius=\"0.01\"/>", "<sphere/>"), &["link slide", "<sphere>", "radius"]);
    refused(&DOC.replace("filename=\"meshes/base.stl\"", ""), &["link base", "<mesh>", "no filename"]);
}

#[test]
fn a_number_must_be_finite_and_complete() {
    refused(&DOC.replace("xyz=\"0.1 0.2 0.3\"", "xyz=\"0.1 nan 0.3\""), &["joint x_slide", "<origin xyz>", "finite"]);
    refused(&DOC.replace("rpy=\"0.1 0.2 0.3\"", "rpy=\"0.1 0.2\""), &["joint x_slide", "<origin rpy>", "3 finite numbers"]);
    refused(&DOC.replace("upper=\"0.5\"", "upper=\"inf\""), &["joint x_slide", "<limit upper>", "finite"]);
    refused(&DOC.replace("<axis xyz=\"0 0 1\"/>", "<axis xyz=\"0 0 1e999\"/>"), &["joint x_slide", "<axis xyz>", "finite"]);
    refused(&DOC.replace("size=\"0.4 0.3 0.1\"", "size=\"0.4 0.3 0.1 9\""), &["link base", "<box size>"]);
    refused(&DOC.replace("radius=\"0.02\"", "radius=\"NaN\""), &["link slide", "<cylinder radius>", "finite"]);
    refused(&DOC.replace("scale=\"0.001 0.001 0.002\"", "scale=\"0.001 x 0.002\""), &["link slide", "<mesh scale>"]);
}
