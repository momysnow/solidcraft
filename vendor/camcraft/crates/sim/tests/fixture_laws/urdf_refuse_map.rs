//! The URDF loader refuses a bad axis-to-joint map by name (#3640): an
//! unmapped moving joint, a mapped fixed joint, an unsupported joint
//! type, a driven axis with no joint, an unknown joint, a letter or joint
//! mapped two times, a linear/rotary mismatch, and a sign, zero or travel
//! that is not a real number. Each refusal names the axis letter and the
//! joint; none loads a model with a guessed map.
//!
//! Provenance: our own tests of the refusal list of research #2593 over
//! an invented, hand-written URDF fixture. No external model.
//!
//! Gate map (M4.4): covers camcraft_sim::machine_model.

use camcraft_sim::machine_model::urdf::{self, AxisKind, UrdfAxis};

use crate::urdf_fixture::{axis, Case};

#[test]
fn the_refusal_base_loads() {
    let case = Case::new();
    let model = urdf::load(&case.spec).expect("the base case loads");
    assert_eq!(model.bodies.len(), 4);
    model.pose(&[("X", 1.0), ("A", 2.0)]).expect("poses");
}

#[test]
fn an_unmapped_moving_joint_refuses_by_joint_name() {
    for kind in ["revolute", "continuous"] {
        let mut case = Case::new().text("name=\"a_turn\" type=\"revolute\"", &format!("name=\"a_turn\" type=\"{kind}\""));
        case.spec.axes.truncate(1);
        case.refuses(&["joint a_turn", kind, "driven by no axis"]);
    }
    let mut case = Case::new();
    case.spec.axes.remove(0);
    case.refuses(&["joint x_way", "prismatic", "driven by no axis"]);
}

#[test]
fn a_mapped_fixed_joint_refuses_by_joint_and_letter() {
    let mut case = Case::new();
    case.spec.axes.push(axis("B", AxisKind::Rotary, "tip_mount", 1.0));
    case.refuses(&["axis B", "joint tip_mount", "fixed"]);
}

#[test]
fn an_unsupported_joint_type_refuses_by_joint_and_type() {
    for kind in ["floating", "planar", "spherical"] {
        let case = Case::new().text("type=\"fixed\"", &format!("type=\"{kind}\""));
        case.refuses(&["joint tip_mount", kind, "not supported"]);
    }
}

#[test]
fn a_driven_axis_with_no_joint_refuses_by_letter() {
    let mut case = Case::new();
    case.spec.axes[1].joint = None;
    case.refuses(&["axis A", "no URDF joint"]);
}

#[test]
fn an_unknown_joint_name_refuses_by_letter_and_joint() {
    let mut case = Case::new();
    case.spec.axes[1].joint = Some("b_turn".into());
    case.refuses(&["axis A", "b_turn", "not a <joint>"]);
}

#[test]
fn a_letter_stated_two_times_refuses_by_letter() {
    let mut case = Case::new();
    case.spec.axes.push(axis("x", AxisKind::Rotary, "a_turn", 1.0));
    case.refuses(&["axis x", "two times"]);
    let mut case = Case::new();
    case.spec.axes[1].letter = " ".into();
    case.refuses(&["axis", "letter", "empty"]);
}

#[test]
fn a_joint_driven_by_two_letters_refuses_by_joint_and_letters() {
    let mut case = Case::new();
    case.spec.axes.push(axis("U", AxisKind::Linear, "x_way", 1.0));
    case.refuses(&["joint x_way", "axis X", "U", "two axes"]);
}

#[test]
fn a_linear_or_rotary_kind_mismatch_refuses_by_letter_and_joint() {
    let mut case = Case::new();
    case.spec.axes[0].kind = AxisKind::Rotary;
    case.refuses(&["axis X", "rotary", "prismatic", "joint x_way"]);
    let mut case = Case::new();
    case.spec.axes[1].kind = AxisKind::Linear;
    case.refuses(&["axis A", "linear", "revolute", "joint a_turn"]);
    let mut case = Case::new().text("type=\"revolute\"", "type=\"continuous\"");
    case.spec.axes[1].kind = AxisKind::Linear;
    case.refuses(&["axis A", "linear", "continuous", "joint a_turn"]);
}

#[test]
fn a_sign_must_be_one_or_minus_one() {
    for sign in [0.5, 0.0, -2.0, f64::NAN] {
        let mut case = Case::new();
        case.spec.axes[0] = UrdfAxis { sign, ..case.spec.axes[0].clone() };
        case.refuses(&["axis X", "sign", "1 or -1"]);
    }
}

#[test]
fn a_zero_must_be_a_finite_value() {
    for zero in [f64::NAN, f64::INFINITY, 1.0e9] {
        let mut case = Case::new();
        case.spec.axes[1].zero = zero;
        case.refuses(&["axis A", "zero"]);
    }
}

#[test]
fn a_travel_must_be_finite_with_max_over_min() {
    for travel in [(5.0, -5.0), (1.0, 1.0), (f64::NAN, 1.0), (0.0, f64::INFINITY)] {
        let mut case = Case::new();
        case.spec.axes[0].travel = Some(travel);
        case.refuses(&["axis X", "travel"]);
    }
}
