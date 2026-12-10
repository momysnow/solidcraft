//! The URDF loader refuses degenerate values and unsafe input by name
//! (#3640): a zero `<axis>`, a reversed `<limit>`, a moving joint with no
//! `<limit>`, a primitive size or `<mesh scale>` that is not more than
//! zero, a body origin or corner past `MAX_DIM`, a non-finite `root_frame`, a non-finite number in the file,
//! unsafe XML, and a URDF file that cannot be read.
//!
//! Provenance: our own tests of the refusal list of research #2593 over
//! an invented, hand-written URDF fixture. No external model.
//!
//! Gate map (M4.4): covers camcraft_sim::machine_model.

use camcraft_sim::machine_model::urdf::{UrdfRootFrame, UrdfSource};

use crate::urdf_fixture::Case;

#[test]
fn a_zero_axis_refuses_by_joint_name() {
    Case::new().text("<axis xyz=\"1 0 0\"/>\n    <limit lower=\"-1\"", "<axis xyz=\"0 0 0\"/>\n    <limit lower=\"-1\"")
        .refuses(&["joint a_turn", "<axis>", "zero"]);
}

#[test]
fn a_reversed_limit_refuses_by_joint_name() {
    Case::new().text("lower=\"-0.1\" upper=\"0.1\"", "lower=\"0.1\" upper=\"-0.1\"")
        .refuses(&["joint x_way", "<limit>", "lower", "upper"]);
}

#[test]
fn a_revolute_or_prismatic_joint_with_no_limit_refuses_by_joint_name() {
    Case::new().text("<limit lower=\"-1\" upper=\"1\"/>", "").refuses(&["joint a_turn", "revolute", "<limit>"]);
    Case::new().text("<limit lower=\"-0.1\" upper=\"0.1\"/>", "").refuses(&["joint x_way", "prismatic", "<limit>"]);
}

#[test]
fn a_primitive_size_must_be_more_than_zero() {
    for (from, to, words) in [
        ("<box size=\"0.1 0.1 0.1\"/>", "<box size=\"0.1 0 0.1\"/>", ["link base", "<box size>"]),
        ("<box size=\"0.1 0.1 0.1\"/>", "<box size=\"0.1 -0.1 0.1\"/>", ["link base", "<box size>"]),
        ("radius=\"0.01\" length=\"0.1\"", "radius=\"0\" length=\"0.1\"", ["link arm", "<cylinder radius>"]),
        ("radius=\"0.01\" length=\"0.1\"", "radius=\"0.01\" length=\"-0.1\"", ["link arm", "<cylinder length>"]),
        ("<sphere radius=\"0.01\"/>", "<sphere radius=\"0\"/>", ["link tip", "<sphere radius>"]),
    ] {
        Case::new().text(from, to).refuses(&[words[0], words[1], "more than zero"]);
    }
    // Over MAX_DIM (100 m) after the conversion to mm.
    Case::new().text("<sphere radius=\"0.01\"/>", "<sphere radius=\"200\"/>").refuses(&["link tip", "<sphere radius>", "over"]);
}

#[test]
fn a_mesh_scale_must_be_more_than_zero() {
    for scale in ["0 1 1", "1 -1 1", "1 1 0"] {
        Case::new()
            .text("filename=\"m/slide.stl\"", &format!("filename=\"m/slide.stl\" scale=\"{scale}\""))
            .refuses(&["link slide", "<mesh scale>", "more than zero"]);
    }
}

#[test]
fn a_root_frame_must_be_finite() {
    for frame in [
        UrdfRootFrame { offset: [f64::NAN, 0.0, 0.0], rpy: [0.0; 3] },
        UrdfRootFrame { offset: [0.0; 3], rpy: [0.0, f64::INFINITY, 0.0] },
    ] {
        let mut case = Case::new();
        case.spec.root_frame = Some(frame);
        case.refuses(&["root_frame", "finite"]);
    }
}

#[test]
fn a_non_finite_number_in_the_file_refuses_by_name() {
    Case::new().text("lower=\"-1\"", "lower=\"nan\"").refuses(&["joint a_turn", "<limit lower>", "finite"]);
}

#[test]
fn unsafe_or_malformed_xml_refuses() {
    Case::new().text("<robot name=\"r\">", "<!DOCTYPE robot [<!ENTITY e \"x\">]><robot name=\"r\">").refuses(&["<!DOCTYPE", "refused"]);
    Case::new().text("</robot>", "").refuses(&["not readable XML"]);
}

#[test]
fn a_urdf_file_that_cannot_be_read_refuses_by_path() {
    let mut case = Case::new();
    case.spec.source = UrdfSource::File("missing.urdf".into());
    case.refuses(&["file", "missing.urdf", "cannot be read"]);
}

/// Review of #5092: a body's `<origin xyz>` is refused when it is over `MAX_DIM` (100 m) or not
/// finite after the conversion to mm, by the link's name.
#[test]
fn a_body_origin_over_max_dim_or_not_finite_refuses_by_link_name() {
    for xyz in ["1000 0 0", "0 0 1e306", "0 -1e306 0"] {
        Case::new()
            .text("<link name=\"tip\"><collision><geometry>", &format!("<link name=\"tip\"><collision><origin xyz=\"{xyz}\"/><geometry>"))
            .refuses(&["link tip", "<origin xyz>"]);
    }
}

/// Review of #5092: each body corner after its `<mesh scale>` and `<origin>` is finite and at
/// most `MAX_DIM`, or the link is refused by name.
#[test]
fn a_body_past_max_dim_after_its_mesh_scale_refuses_by_link_name() {
    for scale in ["1 1 1e306", "1e6 1 1"] {
        Case::new()
            .text("filename=\"m/slide.stl\"", &format!("filename=\"m/slide.stl\" scale=\"{scale}\""))
            .refuses(&["link slide", "body", "over"]);
    }
}

/// Review of #5092: a `<limit>` that is not finite, or (prismatic) over `MAX_DIM`, after the
/// conversion to mm or degrees is refused by the joint's name.
#[test]
fn a_limit_past_its_range_after_conversion_refuses_by_joint_name() {
    for (from, to, joint) in [
        ("lower=\"-0.1\" upper=\"0.1\"", "lower=\"-0.1\" upper=\"1e306\"", "joint x_way"),
        ("lower=\"-0.1\" upper=\"0.1\"", "lower=\"-1000\" upper=\"0.1\"", "joint x_way"),
        ("lower=\"-1\" upper=\"1\"", "lower=\"-1\" upper=\"1e307\"", "joint a_turn"),
    ] {
        Case::new().text(from, to).refuses(&[joint, "<limit>"]);
    }
}
