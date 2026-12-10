//! #3695: the dev `post` binary and Haas below-step feed refusal pins.
//! Provenance: our own tests over our own post, stream format, and CLI binary.
//!
//! Gate map: covers assets/posts/haas.cps, camcraft_post::post::engine, the post binary.
//! Lane shape: all tests here run in milliseconds.

use super::haas_feed_decimal_point::{MILL, PROBE, cycle, has_feed, post};
use std::path::Path;
use std::process::Command;

#[test]
fn dev_post_cannot_write_f0_for_a_below_step_feed() {
    // #3695: the dev `post` binary logs warnings instead of failing, so
    // the below-step path must emit no F0. word into the output file.
    let dir = tempfile::tempdir().expect("temp dir");
    let input = dir.path().join("below_step.cnc");
    let output = dir.path().join("below_step.nc");
    let log = dir.path().join("below_step.log");
    let cps = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/posts/haas.cps");
    std::fs::write(&input, MILL.replace("F 600000", "F 1")).expect("write stream");

    let run = Command::new(env!("CARGO_BIN_EXE_post"))
        .args(["--units", "inch"])
        .arg(&cps)
        .arg(&input)
        .arg(&output)
        .output()
        .expect("run post binary");
    let stderr = String::from_utf8_lossy(&run.stderr);
    assert!(
        stderr.contains("below the smallest feed"),
        "stderr: {stderr}"
    );
    if let Ok(program) = std::fs::read_to_string(&output) {
        assert!(!has_feed(&program, "F0."), "dev post wrote F0.:\n{program}");
    }

    let _ = std::fs::remove_file(&output);
    let log_run = Command::new(env!("CARGO_BIN_EXE_post"))
        .args(["--units", "inch", "--log"])
        .arg(&log)
        .arg(&cps)
        .arg(&input)
        .arg(&output)
        .output()
        .expect("run post binary with --log");
    let logged = std::fs::read_to_string(&log).unwrap_or_default();
    let log_stderr = String::from_utf8_lossy(&log_run.stderr);
    assert!(
        logged.contains("below the smallest feed")
            || log_stderr.contains("below the smallest feed"),
        "log: {logged}\nstderr: {log_stderr}"
    );
    if let Ok(program) = std::fs::read_to_string(&output) {
        assert!(
            !has_feed(&program, "F0."),
            "dev post wrote F0. with --log:\n{program}"
        );
    }
}

#[test]
fn haas_feed_refusal_stops_later_tap_pitch_and_motion_checks() {
    // Once an earlier move refuses a feed, later G84 cycles, moves, and probe
    // hooks stop immediately without running tapPitchHolds, compRefuse, or
    // spindleStopped checks.
    let first = MILL.replace("F 600000", "F 1");
    let tap_next = cycle(4, "TAP", "0")
        .replace("AT 2", "AT 9")
        .replace("F 60000", "F 2000")
        .replace(
            "PARAM SpindleSpeed 1500.000000",
            "PARAM SpindleSpeed 100.000000",
        );
    let tap_out = post(&format!("{first}{tap_next}"), "inch").expect("tap follow-up runs");
    assert_eq!(
        tap_out.warnings,
        vec!["feed rate 0.001 mm/min is below the smallest feed this post writes"],
        "later G84 must not emit secondary tap pitch warnings"
    );
    assert!(
        !tap_out.program.contains("G84")
            && !tap_out.program.contains("T5 M6")
            && !tap_out.program.contains("G28")
            && !tap_out.program.contains("G53")
            && !has_feed(&tap_out.program, "F0."),
        "{}",
        tap_out.program
    );

    let stopped_mill = MILL
        .replace("TOOL 1 10MM END MILL", "TOOL 2 10MM END MILL")
        .replace(
            "PARAM SpindleSpeed 6000.000000",
            "PARAM SpindleSpeed 0.000000",
        )
        .replace("Arc CCW", "COMP LEFT 5000\nArc CCW");
    let probe_next = PROBE
        .replace("GUARD ", "COMP LEFT 5000\nGUARD ")
        .replace("F 25400 M -", "F 25400 M 0")
        .replace(
            "ENDSECTION",
            "FOUND SET 1 TOL 500 AXIS X 10000 0\nENDSECTION",
        );
    let follow_out = post(&format!("{first}{stopped_mill}{probe_next}"), "inch")
        .expect("stopped follow-up runs");
    assert_eq!(
        follow_out.warnings,
        vec!["feed rate 0.001 mm/min is below the smallest feed this post writes"],
        "later linear/arc/probe handlers must not emit secondary warnings"
    );
    assert!(
        !follow_out.program.contains("T2 M6")
            && !follow_out.program.contains("T20 M6")
            && !follow_out.program.contains("G31")
            && !follow_out.program.contains("G91 G1")
            && !follow_out.program.contains("G10")
            && !follow_out.program.contains("G3 "),
        "{}",
        follow_out.program
    );
}
