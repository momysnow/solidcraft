//! #4095: the Klartext post reads the shared dialect resolver. It writes
//! L M140 MB MAX, CYCL DEF 247 with Q339 (a preset-table row) and M137, so a
//! profile that does not confirm one of these is refused by name. Step 3a:
//! each iTNC 530 release from NC 340422 posts, and the resolver flags decide
//! the words (cycle 200 Q395 on 60642x-04, cycle 32 HSC-MODE and its T
//! limit). The manual quill procedure is a machine-file fact (#4114, #5258,
//! `manual_change_tests.rs`).

use super::*;

const CYCLES: &str = include_str!("cycles.cnc");

fn with_identity(model: &str, nc: &str) -> String {
    let mut machine: Value = serde_json::from_str(MCH).unwrap();
    machine["controller"]["identity"] = serde_json::json!({ "model": model, "nc_software": nc });
    machine.to_string()
}

fn itnc(nc: &str) -> String {
    with_identity("iTNC 530", nc)
}

/// The contour stream with a smoothing ask before its first tool.
fn smoothing(tol: &str, mode: &str) -> String {
    let out = STREAM.replacen(
        "TOOL 2 FLAT-6",
        &format!("PARAM Smoothing {tol}\nPARAM SmoothingMode {mode}\nTOOL 2 FLAT-6"),
        1,
    );
    assert_ne!(out, STREAM, "the variant must change the stream");
    out
}

#[test]
fn the_dialect_resolver_decides_the_klartext_profile() {
    for (model, nc, diagnostic) in [
        (
            "iTNC 530",
            "340420-03",
            "controller profile itnc-340420 (iTNC 530 NC 340420-03) does not confirm cycle 247 as a preset-table row, the name text of cycle 247, which this post writes",
        ),
        (
            "TNC 410",
            "286060-01",
            "controller profile tnc410 (TNC 410 NC 286060-01) does not confirm M140 MB MAX, cycle 247 as a preset-table row, M137",
        ),
        // #4095 step 3b: the TNC 640 posts (tnc640_tests.rs); the TNC 620 does not.
        ("TNC 620", "817601-17", "controller profile tnc620-81760x (TNC 620 NC 817601-17) does not confirm M137"),
        ("iTNC 530", "340490-09", "unsupported controller profile: iTNC 530 NC 340490-09 is not in the HEIDENHAIN dialect table"),
        ("iTNC 530", "606420-05", "unsupported controller profile: iTNC 530 NC 606420-05 is not in the HEIDENHAIN dialect table"),
        ("iTNC 530", "340490-3", "unsupported controller profile: NC software \"340490-3\" is not a canonical HEIDENHAIN identifier"),
        ("Sinumerik 840D", "340490-03", "unsupported controller profile: controller model \"Sinumerik 840D\" is not a HEIDENHAIN control"),
    ] {
        let why = post(&with_identity(model, nc), STREAM, &Value::Null).expect_err(nc);
        assert!(why.contains(diagnostic), "{model} {nc}: {why}");
    }
}

/// The releases with the flags of the Picomax control (q211 cycle 200, cycle
/// 32 T only without option 2) post byte for byte what the Picomax posts.
#[test]
fn the_itnc_releases_with_the_picomax_flags_post_the_same_program() {
    let streams = [
        STREAM.to_string(),
        CYCLES.to_string(),
        smoothing("0.02", "finish"),
    ];
    let want: Vec<String> = streams
        .iter()
        .map(|s| post(MCH, s, &Value::Null).expect("the Picomax posts"))
        .collect();
    let releases = (1..=8)
        .map(|r| format!("340490-{r:02}"))
        .chain((1..=3).map(|r| format!("606420-{r:02}")))
        .chain(["340422-01", "340494-02", "340492-06", "606425-03 SP2"].map(String::from));
    for nc in releases {
        for (stream, want) in streams.iter().zip(&want) {
            let got =
                post(&itnc(&nc), stream, &Value::Null).unwrap_or_else(|e| panic!("{nc}: {e}"));
            assert_eq!(&got, want, "{nc}: the output differs from the Picomax");
        }
    }
}

/// 60642x-04 (profile itnc-60642x-04) has cycle 200 with Q395: each cycle 200
/// ends with Q395=+0 (depth to the tool tip); taps keep their Q list.
#[test]
fn release_60642x_04_writes_q395_in_cycle_200_golden() {
    let nc = post(&itnc("606420-04"), CYCLES, &Value::Null).expect("60642x-04 posts the cycles");
    recorded::compare(SCRIPT, "itnc_60642x_04_cycles", "nc", &nc);
    let lines: Vec<&str> = nc.lines().map(str::trim).collect();
    let drills: Vec<usize> = lines
        .iter()
        .enumerate()
        .filter(|(_, l)| l.ends_with("CYCL DEF 200 DRILLING ~"))
        .map(|(i, _)| i)
        .collect();
    assert!(!drills.is_empty(), "{nc}");
    for i in drills {
        let end = (i..lines.len())
            .find(|&j| !lines[j].ends_with('~'))
            .unwrap();
        assert!(lines[end - 1].starts_with("Q211="), "{nc}");
        assert_eq!(lines[end], "Q395=+0", "{nc}");
    }
    assert_eq!(
        nc.matches("Q395").count(),
        nc.matches("200 DRILLING").count(),
        "{nc}"
    );
    let sp8 = post(&itnc("606425-04 SP8"), CYCLES, &Value::Null).expect("60642x-04 SP8 posts");
    assert_eq!(sp8, nc);
    let old = post(MCH, CYCLES, &Value::Null).unwrap();
    assert!(!old.contains("Q395"), "{old}");
}

/// An iTNC 530 identity with `installed_options`.
fn itnc_with_options(nc: &str, options: &[&str]) -> String {
    let mut machine: Value = serde_json::from_str(&itnc(nc)).unwrap();
    machine["controller"]["identity"]["installed_options"] = serde_json::json!(options);
    machine.to_string()
}

/// 340422 (profile itnc-340422) takes HSC-MODE only with software option 2,
/// as 34049x does (375 738-24, printed p6, p451; the words: p453). With
/// option 2 a finish ask writes 32.2 HSC-MODE:0 and a rough ask HSC-MODE:1,
/// byte for byte as the Picomax with option 2. Without option 2 a finish
/// ask writes T only (the release sweep above) and a rough ask is refused
/// (`each_release_smoothing_limit_is_refused_by_name`).
#[test]
fn release_340422_writes_hsc_mode_only_with_option_2_golden() {
    let stream = format!("{}{STREAM}", smoothing("0.02", "finish"));
    let mch = itnc_with_options("340422-01", &["2"]);
    let nc = post(&mch, &stream, &Value::Null).expect("340422 with option 2 posts a finish ask");
    recorded::compare(SCRIPT, "itnc_340422_smoothing", "nc", &nc);
    assert!(
        nc.lines()
            .any(|l| l.ends_with(" CYCL DEF 32.2 HSC-MODE:0 TA0")),
        "{nc}"
    );
    let picomax = itnc_with_options("340490-03", &["2"]);
    assert_eq!(nc, post(&picomax, &stream, &Value::Null).unwrap());
    let rough = post(&mch, &smoothing("0.1", "rough"), &Value::Null)
        .expect("340422 with option 2 posts a rough ask");
    assert!(
        rough
            .lines()
            .any(|l| l.ends_with(" CYCL DEF 32.2 HSC-MODE:1 TA0")),
        "{rough}"
    );
    let plain = post(&itnc("340422-01"), &stream, &Value::Null).expect("340422 posts T only");
    assert!(!plain.contains("HSC-MODE"), "{plain}");
}

/// The cycle 32 limits of the flags: no rough ask without option 2 on
/// itnc-49x, and T at most 10 mm on 340422 and 34049x-01..-04.
#[test]
fn each_release_smoothing_limit_is_refused_by_name() {
    for (nc, stream, diagnostic) in [
        ("340490-01", smoothing("0.1", "rough"), "smoothing mode rough: controller profile itnc-49x takes CYCL DEF 32.2 HSC-MODE only with software option 2"),
        ("340490-08", smoothing("0.1", "rough"), "smoothing mode rough: controller profile itnc-49x takes CYCL DEF 32.2 HSC-MODE only with software option 2"),
        ("606420-04", smoothing("0.1", "rough"), "smoothing mode rough: controller profile itnc-60642x-04 takes CYCL DEF 32.2 HSC-MODE only with software option 2"),
        ("340422-01", smoothing("0.1", "rough"), "smoothing mode rough: controller profile itnc-340422 takes CYCL DEF 32.2 HSC-MODE only with software option 2"),
        ("340422-01", smoothing("10.001", "finish"), "smoothing tolerance T10.001 mm is above the largest T of controller profile itnc-340422 (10 mm)"),
        ("340490-01", smoothing("10.001", "finish"), "smoothing tolerance T10.001 mm is above the largest T of controller profile itnc-49x (10 mm)"),
        ("340494-04", smoothing("10.001", "finish"), "smoothing tolerance T10.001 mm is above the largest T of controller profile itnc-49x (10 mm)"),
    ] {
        let why = post(&itnc(nc), &stream, &Value::Null).expect_err(nc);
        assert!(why.contains(diagnostic), "{nc}: {why}");
    }
    // From 34049x-05 the T range is wide: 10.001 mm posts.
    let nc = post(
        &itnc("340490-05"),
        &smoothing("10.001", "finish"),
        &Value::Null,
    )
    .expect("34049x-05 takes T > 10 mm");
    assert!(
        nc.lines().any(|l| l.ends_with(" CYCL DEF 32.1 T10.001")),
        "{nc}"
    );
}

/// The Picomax control resolves to 4 coordinate decimals (0.1 um input,
/// profile itnc-49x): a 0.3 um step keeps its fourth decimal.
#[test]
fn the_picomax_profile_writes_four_decimals() {
    let stream = STREAM.replace(
        "Arc CCW X 100000 Y 35000 Z 9000 F 350000 I 100000 J 25000",
        "Arc CCW X 100000 Y 35000.3 Z 9000 F 350000 I 100000 J 25000",
    );
    assert_ne!(stream, STREAM, "the variant must change the stream");
    let nc = post(MCH, &stream, &Value::Null).expect("the Picomax posts");
    assert!(nc.contains("C X+0 Y+10.0003 DR+"), "{nc}");
}
