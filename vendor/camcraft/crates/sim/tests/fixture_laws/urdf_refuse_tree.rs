//! The URDF loader refuses a link set that is not one tree by name
//! (#3640): a duplicate link or joint name, an unknown link reference, a
//! self-parent joint, a link with two parent joints, a cycle, zero or
//! several root links, more than `MAX_PARTS` links, and a `tool_link` or
//! `table_link` that names no link. No link is dropped silently.
//!
//! Provenance: our own tests of the refusal list of research #2593 over
//! an invented, hand-written URDF fixture. No external model.
//!
//! Gate map (M4.4): covers camcraft_sim::machine_model.

use camcraft_sim::machine_model::MAX_PARTS;

use crate::urdf_fixture::Case;

const LAST_JOINT: &str = "<joint name=\"tip_mount\"";

#[test]
fn a_duplicate_link_name_refuses_by_name() {
    Case::new().text("<link name=\"tip\">", "<link name=\"slide\">").refuses(&["link slide", "two <link>"]);
}

#[test]
fn a_duplicate_joint_name_refuses_by_name() {
    Case::new().text("name=\"tip_mount\"", "name=\"a_turn\"").refuses(&["joint a_turn", "two <joint>"]);
}

#[test]
fn an_unknown_link_reference_refuses_by_joint_and_link() {
    Case::new().text("<parent link=\"arm\"/>", "<parent link=\"nowhere\"/>").refuses(&["joint tip_mount", "nowhere", "not a <link>"]);
}

#[test]
fn a_self_parent_joint_refuses_by_joint_and_link() {
    Case::new().text("<parent link=\"arm\"/>", "<parent link=\"tip\"/>").refuses(&["joint tip_mount", "link tip", "own parent"]);
}

#[test]
fn a_link_with_two_parent_joints_refuses_by_link_and_joints() {
    let extra = "<joint name=\"brace\" type=\"fixed\"><parent link=\"base\"/><child link=\"arm\"/></joint>\n  ";
    Case::new()
        .text(LAST_JOINT, &format!("{extra}{LAST_JOINT}"))
        .refuses(&["link arm", "a_turn", "brace", "closed kinematic chain"]);
}

#[test]
fn a_cycle_refuses_as_a_closed_kinematic_chain() {
    let ring = "<link name=\"p\"/><link name=\"q\"/>\
        <joint name=\"pq\" type=\"fixed\"><parent link=\"p\"/><child link=\"q\"/></joint>\
        <joint name=\"qp\" type=\"fixed\"><parent link=\"q\"/><child link=\"p\"/></joint>\n  ";
    Case::new().text(LAST_JOINT, &format!("{ring}{LAST_JOINT}")).refuses(&["link p", "closed kinematic chain"]);
}

#[test]
fn zero_root_links_refuse() {
    let back = "<joint name=\"back\" type=\"fixed\"><parent link=\"tip\"/><child link=\"base\"/></joint>\n  ";
    Case::new().text(LAST_JOINT, &format!("{back}{LAST_JOINT}")).refuses(&["no root link", "closed kinematic chain"]);
}

#[test]
fn several_root_links_refuse_by_name() {
    Case::new().text(LAST_JOINT, &format!("<link name=\"stray\"/>\n  {LAST_JOINT}")).refuses(&["2 root links", "base", "stray"]);
}

#[test]
fn a_file_with_no_link_refuses() {
    let mut case = Case::new();
    case.spec.axes.clear();
    case.spec.source = camcraft_sim::machine_model::urdf::UrdfSource::Text("<robot name=\"empty\"/>".into());
    case.refuses(&["no <link>"]);
}

#[test]
fn more_than_max_parts_links_refuse() {
    let crowd: String = (0..MAX_PARTS).map(|i| format!("<link name=\"e{i}\"/>")).collect();
    Case::new()
        .text(LAST_JOINT, &format!("{crowd}{LAST_JOINT}"))
        .refuses(&[&format!("{} links", MAX_PARTS + 4), &format!("over {MAX_PARTS}")]);
}

#[test]
fn a_tool_or_table_link_that_names_no_link_refuses_by_key() {
    let mut case = Case::new();
    case.spec.tool_link = Some("spindle".into());
    case.refuses(&["tool_link spindle", "not a <link>"]);
    let mut case = Case::new();
    case.spec.table_link = Some("platter".into());
    case.refuses(&["table_link platter", "not a <link>"]);
    let mut case = Case::new();
    case.spec.tool_link = Some("tip".into());
    case.spec.table_link = Some("base".into());
    urdf_loads(&case);
}

fn urdf_loads(case: &Case) {
    camcraft_sim::machine_model::urdf::load(&case.spec).expect("named links load");
}
