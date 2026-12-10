//! Refusal and CLI destination-preservation tests for `heidenhain-klartext.cps`.
//!
//! Provenance: split out of `script_heidenhain_klartext.rs` along the
//! refusal-pinning seam; rules follow the iTNC 530 Klartext manual (533 190-22).

use super::*;

#[test]
fn an_unknown_software_or_unconfirmed_change_mode_cannot_inherit_the_profile() {
    // #5258: the machine model is no longer a condition; an unverified
    // manual change (one flag false) is.
    for (field, value) in [
        ("/controller/identity/nc_software", Value::from("340420-03")),
        ("/controller/identity/model", Value::from("TNC 640")),
        (
            "/tooling/manual_change_verified/halts_on_m0",
            Value::from(false),
        ),
        ("/tooling/tool_change", Value::from("automatic")),
    ] {
        let mut machine: Value = serde_json::from_str(MCH).unwrap();
        *machine.pointer_mut(field).unwrap() = value.clone();
        assert!(
            post(&machine.to_string(), STREAM, &Value::Null).is_err(),
            "{field} = {value}"
        );
    }
}

#[test]
fn unsupported_motion_or_missing_setup_data_is_refused() {
    let unsafe_streams = [
        STREAM.replace("PARAM StockZBottom 3\n", ""),
        STREAM.replace("PARAM ClearancePlane 15", "PARAM ClearancePlane 10"),
        STREAM.replace("PARAM StartZ 15", "PARAM StartZ 9"),
        STREAM.replace("TOOL 2 FLAT-6\n", ""),
        STREAM.replace("PARAM ToolDiameter 6\n", ""),
        STREAM.replace("PARAM SpindleSpeed 3500", "PARAM SpindleSpeed 0"),
        STREAM.replace("PARAM SpindleSpeed 3500", "PARAM SpindleSpeed 9001"),
        STREAM.replace("F 220000", "F 100000000"),
        STREAM.replace("Plunge X", "PROBE 10\nPlunge X"),
        STREAM.replace("9000 F 120000", "9000 F 120000 A 0 B 0 C 0"),
        format!(
            "{STREAM}{}",
            STREAM.replace("PARAM WorkOffset 2", "PARAM WorkOffset 3")
        ),
        // #4095: a helix posts as CP IPA IZ now
        // (klartext/helix_tests.rs, a_helix_from_the_contour_stream_posts).
        STREAM.replace("I 100000 J 25000", "I 100000 K 9000"),
        STREAM.replace("Plunge X", "COMP LEFT 3000\nPlunge X"),
        STREAM.replace(
            "Plunge X",
            "CYCLE TAP X 110000 Y 25000 Z 9000 R 15000 F 120000\nPlunge X",
        ),
        STREAM.replace("PARAM Coolant off", "PARAM Coolant mist"),
        STREAM.replace("Rapid X 115000 Y 25000 Z 15000\n", ""),
        STREAM.replace(
            "PARAM Coolant off",
            // #4095: smoothing posts as cycle 32 now; a rough ask has no
            // HSC-MODE on the Picomax (no option 2 listed) and is refused.
            "PARAM Smoothing 0.01\nPARAM SmoothingMode rough\nPARAM Coolant off",
        ),
    ];
    for stream in unsafe_streams {
        assert!(
            post(MCH, &stream, &Value::Null).is_err(),
            "unexpectedly posted:\n{stream}"
        );
    }
    assert!(post(MCH, STREAM, &serde_json::json!({"Units":"inch"})).is_err());
}

#[test]
fn an_unconfirmed_release_preserves_an_existing_cli_output() {
    let temp = std::env::temp_dir();
    let nc = temp.join(format!("camcraft-klartext-kept-{}.H", std::process::id()));
    let mch = temp.join(format!(
        "camcraft-klartext-other-{}.mch",
        std::process::id()
    ));
    std::fs::write(&nc, "old program").unwrap();
    std::fs::write(&mch, MCH.replace("340490-03", "340420-03")).unwrap();
    let run = std::process::Command::new(env!("CARGO_BIN_EXE_post"))
        .arg("--machine")
        .arg(&mch)
        .arg(recorded::repo().join("assets/posts").join(SCRIPT))
        .arg(recorded::repo().join("crates/post/tests/klartext/contour.cnc"))
        .arg(&nc)
        .output()
        .unwrap();
    let saved = std::fs::read_to_string(&nc).unwrap();
    std::fs::remove_file(nc).unwrap();
    std::fs::remove_file(mch).unwrap();
    assert!(!run.status.success());
    assert!(String::from_utf8_lossy(&run.stderr).contains("controller profile"));
    assert_eq!(saved, "old program");
}

fn assert_cli_keeps_destination(case: &str, stream: &str, diagnostic: &str) {
    let dir = std::env::temp_dir().join(format!("camcraft-klartext-{case}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let input = dir.join("job.cnc");
    let nc = dir.join("job.H");
    std::fs::write(&input, stream).unwrap();
    std::fs::write(&nc, "old program").unwrap();
    let run = std::process::Command::new(env!("CARGO_BIN_EXE_post"))
        .arg("--machine")
        .arg(recorded::repo().join("assets/machines/fehlmann-picomax55.mch"))
        .arg(recorded::repo().join("assets/posts").join(SCRIPT))
        .arg(&input)
        .arg(&nc)
        .output()
        .unwrap();
    assert!(!run.status.success());
    let stderr = String::from_utf8_lossy(&run.stderr);
    assert!(stderr.contains(diagnostic), "{stderr}");
    assert_eq!(std::fs::read_to_string(&nc).unwrap(), "old program");
    std::fs::remove_file(nc).unwrap();
    std::fs::remove_file(input).unwrap();
    std::fs::remove_dir(dir).unwrap();
}

#[test]
fn an_engine_refusal_after_a_valid_preset_preserves_the_cli_destination() {
    // The engine rejects the second index before onParameter sees it.
    let stream = STREAM.replace(
        "PARAM WorkOffset 2",
        "PARAM WorkOffset 2\nPARAM WorkOffset 7",
    );
    assert_cli_keeps_destination("work-offset", &stream, "work offset 7");
}

#[test]
fn conflicting_definitions_of_one_tool_preserve_the_cli_destination() {
    // These tool names would look identical after sanitizing them for an NC comment.
    let first = STREAM.replace("FLAT-6", "FLAT/6");
    let other_slot = first.replace("TOOL 2", "TOOL 3");
    for (field, changed) in [
        ("name", first.replace("FLAT/6", "FLAT?6")),
        ("kind", first.replace("Flat end mill", "ball-nose")),
        (
            "diameter",
            first.replace("ToolDiameter 6", "ToolDiameter 12"),
        ),
        (
            "corner",
            first.replace(
                "ToolDiameter 6",
                "ToolDiameter 6\nPARAM ToolCornerRadius 0.5",
            ),
        ),
    ] {
        for (order, middle) in [("adjacent", ""), ("returned", other_slot.as_str())] {
            assert_cli_keeps_destination(
                &format!("{field}-{order}"),
                &format!("{first}{middle}{changed}"),
                "conflicting definitions for tool T2",
            );
        }
    }
}

#[test]
fn milling_cutter_kinds_are_explicit_and_incompatible_tools_refuse_the_cli_save() {
    for kind in ["flat end mill", "ball-nose", "bull-nose", "chamfer mill"] {
        let stream = STREAM.replace("Flat end mill", kind);
        assert!(post(MCH, &stream, &Value::Null).is_ok(), "{kind}");
    }
    for kind in ["wire", "turning insert", "touch probe"] {
        let stream = STREAM.replace("Flat end mill", kind);
        assert_cli_keeps_destination("non-mill", &stream, "unsupported tool kind");
    }
    // #4227: a drill or a tap is a tool of this post, but only in a drilling cycle.
    for kind in ["drill", "tap"] {
        let stream = STREAM.replace("Flat end mill", kind);
        assert_cli_keeps_destination("axial", &stream, "tool cuts only inside its drilling cycle");
    }
}

#[test]
fn only_explicit_single_spindle_xyz_geometry_and_a_confirmed_change_can_post() {
    let mut wrong_axis: Value = serde_json::from_str(MCH).unwrap();
    wrong_axis["kinematics"]["default"]["parts"][0]["name"] = Value::from("U");
    let why = post(&wrong_axis.to_string(), STREAM, &Value::Null).expect_err("unknown X travel");
    assert!(why.contains("XYZ"), "{why}");

    let mut combined_axes: Value = serde_json::from_str(MCH).unwrap();
    let x = &mut combined_axes["kinematics"]["default"]["parts"][0];
    x["name"] = Value::from("X,Y");
    x["parts"] = serde_json::json!([{"id":"table", "name":"Table", "type":"table"}]);
    let why = post(&combined_axes.to_string(), STREAM, &Value::Null)
        .expect_err("one axis name cannot qualify two linear axes");
    assert!(why.contains("XYZ"), "{why}");

    let mut missing_mode: Value = serde_json::from_str(MCH).unwrap();
    missing_mode.as_object_mut().unwrap().remove("tooling");
    let why =
        post(&missing_mode.to_string(), STREAM, &Value::Null).expect_err("unstated tool change");
    assert!(why.contains("manual-retract-top"), "{why}");

    let machine: Value = serde_json::from_str(MCH).unwrap();
    assert_eq!(
        machine.pointer("/controller/post").unwrap(),
        "Heidenhain Klartext"
    );
    for field in ["min_speed", "max_speed"] {
        let mut missing_limit = machine.clone();
        missing_limit["kinematics"]["default"]["parts"][1]["parts"][0]["spindle"]
            .as_object_mut()
            .unwrap()
            .remove(field);
        let why = post(&missing_limit.to_string(), STREAM, &Value::Null)
            .expect_err("unstated spindle limit");
        assert!(why.contains("spindle"), "{field}: {why}");
    }

    let below_minimum = STREAM.replace("PARAM SpindleSpeed 3500", "PARAM SpindleSpeed 30");
    let why = post(MCH, &below_minimum, &Value::Null).expect_err("below 50 rpm");
    assert!(why.contains("minimum"), "{why}");
}

#[test]
fn contour_feed_above_picomax_maximum_is_refused_and_at_limit_posts() {
    let at_limit = STREAM.replace("F 220000", "F 11000000");
    let nc = post(MCH, &at_limit, &Value::Null).expect("11,000 mm/min posts on Picomax");
    assert!(nc.contains("L X+15 Y+0 Z+4 R0 F11000"), "{nc}");

    for over in ["F 11001000", "F 20000000"] {
        let stream = STREAM.replace("F 220000", over);
        let why = post(MCH, &stream, &Value::Null)
            .expect_err("feed above 11,000 mm/min must be refused");
        assert!(why.contains("within the machine maximum"), "{over}: {why}");
    }

    assert_cli_keeps_destination(
        "feed-over-max",
        &STREAM.replace("F 220000", "F 20000000"),
        "within the machine maximum",
    );
}
