//! #3638: the optional `kinematics.default.urdf` block of a `.mch` file -
//! the two joint forms, `root_frame`, the inch scaling, and each named
//! refusal. Pinned on hand-written trees and on the shipped machine files.
//! Provenance: our own test over our own machine-file grammar
//! (`assets/machines/AGENTS.md`).
//!
//! Gate map (M4.4): covers camcraft_post::machine (urdf, tree).

use camcraft_post::machine::{parse_mch, parse_mch_tree, urdf_refusals, urdf_text_refusals, UrdfJointMap, UrdfRootFrame, UrdfSpec};

const PARTS: &str = r#"[
    { "id": "x", "name": "X", "type": "linear" },
    { "id": "y", "name": "Y", "type": "linear" },
    { "id": "a", "name": "A", "type": "rotary", "axis": [1, 0, 0] },
    { "id": "head", "type": "head" }
]"#;

const JOINTS: &str = r#"{ "X": "slide_x", "y": "slide_y", "A": "table_a" }"#;

fn text(units: &str, parts: &str, urdf: &str) -> String {
    format!(
        r#"{{ "general": {{ "model": "URDF test" }},
            "kinematics": {{ "default": {{ "units": {{ "length": "{units}" }}, "parts": {parts}, "urdf": {urdf} }} }} }}"#
    )
}

fn spec(units: &str, urdf: &str) -> UrdfSpec {
    let t = parse_mch_tree(&text(units, PARTS, urdf)).unwrap_or_else(|e| panic!("{urdf}: {e}"));
    t.urdf.unwrap_or_else(|| panic!("{urdf}: no urdf block was read"))
}

/// The refusal of the tree reader. The shared helper must state the
/// same key and rule first, and `parse_mch` must not change.
fn refusal_in(parts: &str, urdf: &str) -> String {
    let text = text("mm", parts, urdf);
    let error = parse_mch_tree(&text).expect_err("the tree must refuse");
    let v: serde_json::Value = serde_json::from_str(&text).expect("json");
    let (key, rule) = urdf_refusals(&v).into_iter().next().expect("the helper must refuse");
    assert_eq!(error, format!("machine file: {key}: {rule}"));
    assert!(parse_mch(&text).is_ok(), "parse_mch must not read the urdf block");
    error
}

fn refusal(urdf: &str) -> String {
    refusal_in(PARTS, urdf)
}

fn with_joints(rest: &str) -> String {
    format!(r#"{{ "file": "m.urdf", "joints": {JOINTS}{rest} }}"#)
}

fn joint(axis: &str, joint: &str, sign: f64, zero: f64) -> UrdfJointMap {
    UrdfJointMap { axis: axis.to_owned(), joint: joint.to_owned(), sign, zero }
}

#[test]
fn a_file_without_urdf_reads_as_before() {
    let plain = format!(r#"{{ "kinematics": {{ "default": {{ "parts": {PARTS} }} }} }}"#);
    let t = parse_mch_tree(&plain).expect("tree");
    assert_eq!(t.urdf, None);
    assert_eq!(t.parts.len(), 4);
    let null = parse_mch_tree(&text("mm", PARTS, "null")).expect("tree");
    assert_eq!(null.urdf, None);
    assert_eq!(null.parts, t.parts);
    let v: serde_json::Value = serde_json::from_str(&plain).expect("json");
    assert!(urdf_refusals(&v).is_empty());
}

#[test]
fn no_shipped_machine_file_states_urdf() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/machines");
    let mut read = 0;
    for entry in std::fs::read_dir(dir).expect("assets/machines") {
        let path = entry.expect("dir entry").path();
        if path.extension().and_then(|e| e.to_str()) != Some("mch") {
            continue;
        }
        let text = std::fs::read_to_string(&path).expect("machine text");
        let t = parse_mch_tree(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        assert_eq!(t.urdf, None, "{}", path.display());
        read += 1;
    }
    assert!(read >= 40, "only {read} machine files found");
}

#[test]
fn string_joints_read_with_sign_one_and_zero_zero() {
    let s = spec("mm", &with_joints(""));
    assert_eq!(s.file, "m.urdf");
    // The letters are in uppercase and in letter order.
    assert_eq!(
        s.joints,
        vec![joint("A", "table_a", 1.0, 0.0), joint("X", "slide_x", 1.0, 0.0), joint("Y", "slide_y", 1.0, 0.0)]
    );
    assert_eq!((s.root_frame, s.tool_link, s.table_link), (None, None, None));
}

#[test]
fn object_joints_read_sign_and_zero() {
    let s = spec(
        "mm",
        r#"{ "file": "cell/m.urdf", "tool_link": "spindle_nose", "table_link": "table_top", "joints": {
            "x": { "joint": "slide_x", "sign": -1, "zero": 12.5 },
            "Y": { "joint": "slide_y" },
            "A": { "joint": "table_a", "sign": 1, "zero": -90 } } }"#,
    );
    assert_eq!(
        s.joints,
        vec![joint("A", "table_a", 1.0, -90.0), joint("X", "slide_x", -1.0, 12.5), joint("Y", "slide_y", 1.0, 0.0)]
    );
    assert_eq!(s.file, "cell/m.urdf");
    assert_eq!(s.tool_link.as_deref(), Some("spindle_nose"));
    assert_eq!(s.table_link.as_deref(), Some("table_top"));
}

#[test]
fn root_frame_reads_offset_and_rpy() {
    let s = spec("mm", &with_joints(r#", "root_frame": { "offset": [1, 2, 3], "rpy": [0, 0, 90] }"#));
    assert_eq!(s.root_frame, Some(UrdfRootFrame { offset: [1.0, 2.0, 3.0], rpy: [0.0, 0.0, 90.0] }));
    let s = spec("mm", &with_joints(r#", "root_frame": { "rpy": [0, 0, 180] }"#));
    assert_eq!(s.root_frame, Some(UrdfRootFrame { offset: [0.0; 3], rpy: [0.0, 0.0, 180.0] }));
}

#[test]
fn an_inch_file_scales_lengths_and_keeps_angles() {
    let s = spec(
        "inch",
        r#"{ "file": "m.urdf", "root_frame": { "offset": [1, 0, -2], "rpy": [10, 20, 30] }, "joints": {
            "X": { "joint": "slide_x", "zero": 2 }, "Y": "slide_y", "A": { "joint": "table_a", "zero": 45 } } }"#,
    );
    assert_eq!(s.root_frame, Some(UrdfRootFrame { offset: [25.4, 0.0, -50.8], rpy: [10.0, 20.0, 30.0] }));
    assert_eq!(s.joints[1], joint("X", "slide_x", 1.0, 50.8));
    // A rotary zero is in degrees.
    assert_eq!(s.joints[0], joint("A", "table_a", 1.0, 45.0));
}

#[test]
fn a_block_that_is_not_an_object_or_has_an_unknown_key_refuses() {
    assert_eq!(refusal(r#""m.urdf""#), r#"machine file: kinematics.default.urdf: "m.urdf" must be an object"#);
    assert_eq!(
        refusal(&with_joints(r#", "mesh": "m.stl""#)),
        r#"machine file: kinematics.default.urdf: unknown key "mesh" (the keys are file, joints, root_frame, tool_link, table_link)"#
    );
}

#[test]
fn a_bad_file_path_refuses() {
    let file = |f: &str| refusal(&format!(r#"{{ "file": {f}, "joints": {JOINTS} }}"#));
    let required = "machine file: urdf.file: required - the relative path of the URDF file";
    assert_eq!(refusal(&format!(r#"{{ "joints": {JOINTS} }}"#)), required);
    assert_eq!(file(r#""""#), required);
    assert_eq!(file(r#""  ""#), required);
    assert_eq!(file("7"), required);
    for path in ["/opt/m.urdf", "\\\\\\\\host\\\\m.urdf", "C:\\\\m.urdf", "c:/m.urdf"] {
        let e = file(&format!("\"{path}\""));
        assert!(e.starts_with("machine file: urdf.file: ") && e.ends_with("must be a relative path, not an absolute path"), "{e}");
    }
    for path in ["http://host/m.urdf", "https://host/m.urdf", "package://cell/m.urdf", "file:///m.urdf"] {
        let e = file(&format!("\"{path}\""));
        assert_eq!(e, format!("machine file: urdf.file: \"{path}\" must be a relative file path, not a URL"));
    }
    assert_eq!(file(r#""m\u0000.urdf""#), "machine file: urdf.file: must not contain a null byte");
}

#[test]
fn a_bad_joints_object_refuses() {
    let joints = |j: &str| refusal(&format!(r#"{{ "file": "m.urdf", "joints": {j} }}"#));
    let required = "machine file: urdf.joints: required - an object keyed by axis letter";
    assert_eq!(refusal(r#"{ "file": "m.urdf" }"#), required);
    assert_eq!(joints(r#"["slide_x"]"#), required);
    let rest = r#""Y": "slide_y", "A": "table_a""#;
    let x = |entry: &str| joints(&format!(r#"{{ "X": {entry}, {rest} }}"#));
    assert_eq!(x(r#""""#), "machine file: urdf.joints X: joint must be a name that is not empty");
    assert_eq!(x("3"), "machine file: urdf.joints X: 3 must be a joint name or { joint, sign, zero }");
    assert_eq!(x(r#"{ "sign": 1 }"#), "machine file: urdf.joints X: joint must be a name that is not empty");
    assert_eq!(
        x(r#"{ "joint": "slide_x", "scale": 2 }"#),
        r#"machine file: urdf.joints X: unknown key "scale" (the keys are joint, sign, zero)"#
    );
    for sign in ["0", "2", "-1.5", "\"-1\"", "null"] {
        let e = x(&format!(r#"{{ "joint": "slide_x", "sign": {sign} }}"#));
        assert_eq!(e, format!("machine file: urdf.joints X: sign {sign} must be 1 or -1"));
    }
    assert_eq!(
        x(r#"{ "joint": "slide_x", "zero": "0" }"#),
        r#"machine file: urdf.joints X: zero "0" must be a finite number"#
    );
}

#[test]
fn the_joint_letters_must_be_the_driven_axes() {
    let joints = |j: &str| refusal(&format!(r#"{{ "file": "m.urdf", "joints": {j} }}"#));
    assert_eq!(
        joints(r#"{ "X": "slide_x", "A": "table_a" }"#),
        "machine file: urdf.joints: axis Y of kinematics.default.parts has no joint"
    );
    assert_eq!(
        joints(r#"{ "X": "slide_x", "Y": "slide_y", "A": "table_a", "B": "table_b" }"#),
        "machine file: urdf.joints B: is not a driven axis of kinematics.default.parts"
    );
    // A head or table part is not a driven axis.
    assert_eq!(
        joints(r#"{ "X": "slide_x", "Y": "slide_y", "A": "table_a", "head": "spindle" }"#),
        "machine file: urdf.joints head: is not a driven axis of kinematics.default.parts"
    );
    assert_eq!(
        joints(r#"{ "X": "slide_x", "x": "slide_x2", "Y": "slide_y", "A": "table_a" }"#),
        "machine file: urdf.joints x: is stated twice (a letter is read without its case)"
    );
    assert_eq!(
        joints(r#"{ "X": "slide", "Y": { "joint": "slide" }, "A": "table_a" }"#),
        r#"machine file: urdf.joints Y: joint "slide" is also the joint of axis X"#
    );
    // A file with no part tree has no driven axis.
    let mirror = r#"{ "kinematics": { "default": { "urdf": { "file": "m.urdf", "joints": { "X": "slide_x" } } } } }"#;
    assert_eq!(
        parse_mch_tree(mirror).expect_err("the tree must refuse"),
        "machine file: urdf.joints X: is not a driven axis of kinematics.default.parts"
    );
}

#[test]
fn a_bad_root_frame_or_link_refuses() {
    let frame = |f: &str| refusal(&with_joints(&format!(r#", "root_frame": {f}"#)));
    assert_eq!(frame("[0, 0, 0]"), "machine file: urdf.root_frame: [0,0,0] must be an object { offset, rpy }");
    assert_eq!(
        frame(r#"{ "xyz": [0, 0, 0] }"#),
        r#"machine file: urdf.root_frame: unknown key "xyz" (the keys are offset, rpy)"#
    );
    assert_eq!(frame(r#"{ "offset": [0, 0] }"#), "machine file: urdf.root_frame.offset: [0,0] must be three finite numbers");
    assert_eq!(
        frame(r#"{ "rpy": [0, "90", 0] }"#),
        r#"machine file: urdf.root_frame.rpy: [0,"90",0] must be three finite numbers"#
    );
    for word in ["tool_link", "table_link"] {
        let e = refusal(&with_joints(&format!(r#", "{word}": """#)));
        assert_eq!(e, format!("machine file: urdf.{word}: \"\" must be a link name that is not empty"));
    }
}

#[test]
fn a_length_that_is_not_finite_in_mm_refuses() {
    let inch = |urdf: &str| parse_mch_tree(&text("inch", PARTS, urdf)).expect_err("the tree must refuse");
    assert_eq!(
        inch(&with_joints(r#", "root_frame": { "offset": [1e308, 0, 0] }"#)),
        "machine file: urdf.root_frame.offset: is not finite after conversion to mm"
    );
    assert_eq!(
        inch(r#"{ "file": "m.urdf", "joints": { "X": { "joint": "slide_x", "zero": 1e308 }, "Y": "slide_y", "A": "table_a" } }"#),
        "machine file: urdf.joints X: zero is not finite after conversion to mm"
    );
    // A rotary zero is not scaled, so the same number is legal there.
    let s = spec("inch", r#"{ "file": "m.urdf", "joints": { "X": "slide_x", "Y": "slide_y", "A": { "joint": "table_a", "zero": 1e308 } } }"#);
    assert_eq!(s.joints[0].zero, 1e308);
}

#[test]
fn urdf_and_a_part_body_together_refuse() {
    let parts = PARTS.replace(r#""id": "y","#, r#""id": "y", "body": { "box": [1, 2, 3] },"#);
    assert_eq!(
        refusal_in(&parts, &with_joints("")),
        "machine file: kinematics.default.urdf: part y states body: a file states urdf or a body for each part, not the two"
    );
    // A body with no urdf block is not this rule's concern.
    assert!(parse_mch_tree(&text("mm", &parts, "null")).is_ok_and(|t| t.urdf.is_none()));
}

#[test]
fn literal_duplicate_joint_letters_refuse_before_json_keys_are_lost() {
    for second in [
        r#""X": "other_slide""#,
        r#""X": "safe_slide""#,
        r#""\u0058": { "joint": "other_slide" }"#,
    ] {
        let block =
            format!(r#"{{ "file": "m.urdf", "joints": {{ "X": "safe_slide", {second} }} }}"#);
        let text = text(
            "mm",
            r#"[{ "id": "x", "name": "X", "type": "linear" }]"#,
            &block,
        );
        let want =
            "machine file: urdf.joints X: is stated twice (a letter is read without its case)";
        assert_eq!(parse_mch_tree(&text).expect_err("duplicate letter"), want);
        let v = serde_json::from_str(&text).expect("json");
        let shared = urdf_text_refusals(&text, &v);
        assert_eq!(shared.len(), 1);
        assert_eq!(
            format!("machine file: {}: {}", shared[0].0, shared[0].1),
            want
        );
        assert!(parse_mch(&text).is_ok(), "parse_mch does not read URDF");
    }
}

#[test]
fn duplicate_keys_outside_the_effective_urdf_joint_map_keep_reading() {
    let block = with_joints("");
    let valid = text("mm", PARTS, &block);
    let expected = parse_mch_tree(&valid).expect("valid tree");
    let unrelated = valid.replacen(
        r#""general": { "model": "URDF test" }"#,
        r#""general": { "model": "old", "model": "URDF test", "joints": { "X": "one", "X": "two" } }"#,
        1,
    );
    assert_eq!(
        parse_mch_tree(&unrelated).expect("unrelated keys"),
        expected
    );
    // A repeated parent uses the last value, just as serde_json::Value does.
    let parents = valid.replacen(
        r#""urdf": "#,
        r#""urdf": { "file": "old.urdf", "joints": { "X": "one", "X": "two" } }, "urdf": "#,
        1,
    );
    assert_eq!(
        parse_mch_tree(&parents).expect("effective last parent"),
        expected
    );
}
