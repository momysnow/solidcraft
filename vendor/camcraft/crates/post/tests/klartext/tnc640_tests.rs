//! #4095 step 3b: the Klartext post serves the TNC 640 (NC 34059x) on a
//! manual tool change machine. The resolver flags decide the words: M137,
//! cycle 9 for the dwell, the cycle name texts (`247 DATUM SETTING` up to
//! 34059x-07, `247 PRESETTING` from -08; `206 TAPPING NEW` and `207 RIGID
//! TAPPING NEW` up to -08, `206 TAPPING` and `207 RIGID TAPPING` from -11,
//! a tapping cycle refused on -09 and -10)
//! and Q395 in cycle 200 (from 34059x-04). The machine is the Picomax with a
//! synthetic TNC 640 identity: CamCraft ships no TNC 640 machine.
//! Sources: docs/decisions/4095-tnc640.md.

use super::*;

const CYCLES: &str = include_str!("cycles.cnc");

fn machine(model: &str, nc: &str) -> String {
    let mut machine: Value = serde_json::from_str(MCH).unwrap();
    machine["controller"]["identity"] = serde_json::json!({ "model": model, "nc_software": nc });
    machine.to_string()
}

fn tnc640(nc: &str) -> String {
    machine("TNC 640", nc)
}

/// Each TNC 640 release that the resolver knows.
const RELEASES: [&str; 12] = [
    "340590-01", "340590-02", "340594-04", "340595-05", "340595-06", "340595-07",
    "340595-08", "340595-09", "340595-10", "340595-11", "340595-16", "340595-18",
];

/// The contour program (no cycle) is the Picomax program on each TNC 640
/// release; only the name text of cycle 247 changes from 34059x-08.
#[test]
fn each_tnc640_release_posts_the_contour_as_the_picomax() {
    let want = post(MCH, STREAM, &Value::Null).expect("the Picomax posts");
    assert!(want.contains("CYCL DEF 247 DATUM SETTING ~"), "{want}");
    for nc in RELEASES {
        let got = post(&tnc640(nc), STREAM, &Value::Null).unwrap_or_else(|e| panic!("{nc}: {e}"));
        let release: u8 = nc[7..9].parse().unwrap();
        if release >= 8 {
            assert!(got.contains("CYCL DEF 247 PRESETTING ~"), "{nc}: {got}");
            assert!(!got.contains("DATUM SETTING"), "{nc}: {got}");
            assert_eq!(got.replace("247 PRESETTING", "247 DATUM SETTING"), want, "{nc}");
        } else {
            assert_eq!(got, want, "{nc}: the output differs from the Picomax");
        }
    }
}

/// 34059x-07: the old name texts, Q395 in cycle 200, and the DEEP dwell as
/// cycle 9 (the release's newer form FUNCTION DWELL is not written).
#[test]
fn tnc640_07_writes_the_old_cycle_names_golden() {
    let nc = post(&tnc640("340595-07"), CYCLES, &Value::Null).expect("TNC 640 -07 posts the cycles");
    recorded::compare(SCRIPT, "tnc640_34059x_07_cycles", "nc", &nc);
    for text in [
        "CYCL DEF 247 DATUM SETTING ~",
        "CYCL DEF 206 TAPPING NEW ~",
        "CYCL DEF 207 RIGID TAPPING NEW ~",
        "CYCL DEF 9.0 DWELL TIME",
        "Q395=+0",
        "M137",
    ] {
        assert!(nc.contains(text), "{text}: {nc}");
    }
    assert!(!nc.contains("FUNCTION DWELL"), "{nc}");
    // The iTNC 530 60642x-04 has the same flags for these words: same program.
    let itnc = post(&machine("iTNC 530", "606420-04"), CYCLES, &Value::Null).unwrap();
    assert_eq!(nc, itnc);
}

/// 34059x-18: the new name texts, Q395 in cycle 200, the DEEP dwell as cycle 9.
#[test]
fn tnc640_18_writes_the_new_cycle_names_golden() {
    let nc = post(&tnc640("340595-18"), CYCLES, &Value::Null).expect("TNC 640 -18 posts the cycles");
    recorded::compare(SCRIPT, "tnc640_34059x_18_cycles", "nc", &nc);
    for text in [
        "CYCL DEF 247 PRESETTING ~",
        "CYCL DEF 206 TAPPING ~",
        "CYCL DEF 207 RIGID TAPPING ~",
        "CYCL DEF 9.0 DWELL TIME",
        "Q395=+0",
        "M137",
    ] {
        assert!(nc.contains(text), "{text}: {nc}");
    }
    for old in ["DATUM SETTING", "TAPPING NEW", "FUNCTION DWELL"] {
        assert!(!nc.contains(old), "{old}: {nc}");
    }
}

/// The boundaries: 247 at -07/-08; 206/207 NEW on -08, short on -11.
#[test]
fn tnc640_name_boundaries_are_pinned_on_both_sides() {
    let words = |nc: &str| {
        let out = post(&tnc640(nc), CYCLES, &Value::Null).unwrap_or_else(|e| panic!("{nc}: {e}"));
        let new = out.contains("206 TAPPING NEW ~") && out.contains("207 RIGID TAPPING NEW ~");
        let short = out.contains("206 TAPPING ~") && out.contains("207 RIGID TAPPING ~");
        (out.contains("247 PRESETTING ~"), new, short)
    };
    assert_eq!(words("340595-07"), (false, true, false));
    assert_eq!(words("340595-08"), (true, true, false));
    assert_eq!(words("340595-11"), (true, false, true));
}

/// The 34059x-09 and -10 manuals print both name forms of cycles 206/207
/// (overview short, examples with the German "NEU"): a tapping cycle is
/// refused by name there; a program without one posts.
#[test]
fn tnc640_09_and_10_refuse_a_tapping_cycle_by_name() {
    for (nc, profile) in [("340595-09", "tnc640-c"), ("340595-10", "tnc640-d")] {
        let why = post(&tnc640(nc), CYCLES, &Value::Null).expect_err(nc);
        assert!(
            why.contains(&format!("controller profile {profile} (NC 340595-{}) does not confirm the name text of cycle 207", &nc[7..9])),
            "{nc}: {why}"
        );
        let contour = post(&tnc640(nc), STREAM, &Value::Null).unwrap_or_else(|e| panic!("{nc}: {e}"));
        assert!(contour.contains("CYCL DEF 247 PRESETTING ~"), "{nc}: {contour}");
    }
}

/// Cycle 32 on the TNC 640: HSC-MODE without an option; T up to 10 mm from
/// 34059x-08, a wider T before.
#[test]
fn tnc640_smoothing_follows_the_flags() {
    let smooth = |tol: &str, mode: &str| {
        STREAM.replacen("TOOL 2 FLAT-6", &format!("PARAM Smoothing {tol}\nPARAM SmoothingMode {mode}\nTOOL 2 FLAT-6"), 1)
    };
    let nc = post(&tnc640("340595-18"), &smooth("0.1", "rough"), &Value::Null).expect("rough posts");
    assert!(nc.lines().any(|l| l.ends_with(" CYCL DEF 32.2 HSC-MODE:1 TA0")), "{nc}");
    let why = post(&tnc640("340595-18"), &smooth("10.001", "finish"), &Value::Null).expect_err("T > 10 mm");
    assert!(why.contains("smoothing tolerance T10.001 mm is above the largest T of controller profile tnc640-d (10 mm)"), "{why}");
    let wide = post(&tnc640("340595-06"), &smooth("10.001", "finish"), &Value::Null).expect("-06 takes T > 10 mm");
    assert!(wide.lines().any(|l| l.ends_with(" CYCL DEF 32.1 T10.001")), "{wide}");
}

/// Each control that step 3b does not serve is refused by name.
#[test]
fn the_controls_outside_step_3b_are_refused_by_name() {
    let names = "the name text of cycle 247, which this post writes";
    for (model, nc, diagnostic) in [
        ("TNC 620", "817601-18", format!("controller profile tnc620-81760x (TNC 620 NC 817601-18) does not confirm M137, {names}")),
        ("TNC 320", "771851-18", format!("controller profile tnc320-77185x (TNC 320 NC 771851-18) does not confirm M137, {names}")),
        ("TNC 640", "340595-03", "unsupported controller profile: TNC 640 NC 340595-03 is not in the HEIDENHAIN dialect table".into()),
        ("TNC 640", "340590-00", "unsupported controller profile: NC software \"340590-00\": release 00 does not exist".into()),
        ("TNC7", "817625-17", "controller profile tnc7 (TNC7 NC 817625-17) is a TNC7; this post is not specced for the TNC7 dialect yet".into()),
        ("TNC7 basic", "817625-16", "controller profile tnc7 (TNC7 basic NC 817625-16) is a TNC7".into()),
        ("TNC 124", "246xxx-01", "unsupported controller profile: TNC 124 is a paraxial positioning control".into()),
        ("TNC 128", "771841-05", "unsupported controller profile: TNC 128 is a paraxial positioning control".into()),
        ("TNC 310", "286040-01", "controller profile tnc310 (TNC 310 NC 286040-01) does not confirm M140 MB MAX, cycle 247 as a preset-table row, M137".into()),
        ("TNC 410", "286060-01", "controller profile tnc410 (TNC 410 NC 286060-01) does not confirm M140 MB MAX, cycle 247 as a preset-table row, M137".into()),
        ("TNC 426", "280476-01", "controller profile tnc426-476 (TNC 426 NC 280476-01) does not confirm cycle 247 as a preset-table row, M137".into()),
    ] {
        let why = post(&machine(model, nc), STREAM, &Value::Null).expect_err(nc);
        assert!(why.contains(&diagnostic), "{model} {nc}: {why}");
    }
}

/// Automatic tool change on a TNC 640 is step 3c: the post keeps the manual
/// quill procedure and refuses a tool changer by name.
#[test]
fn a_tnc640_with_a_tool_changer_is_refused_by_name() {
    let mut m: Value = serde_json::from_str(&tnc640("340595-18")).unwrap();
    m["tooling"]["tool_change"] = "changer".into();
    let why = post(&m.to_string(), STREAM, &Value::Null).expect_err("a tool changer");
    assert!(why.contains("requires the manual-retract-top tool change configuration"), "{why}");
}
