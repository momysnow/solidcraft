//! The dwell of a floating-holder tap on the LinuxCNC post (#5195): G84
//! takes an optional P in seconds, so the tap posts it, and the golden in
//! `tests/golden/tap_dwell/linuxcnc.nc` is the input of the read-back test
//! in `camcraft-gcode` (`parse::linuxcnc_tap`). From the LinuxCNC G-code
//! reference (G84: P is the dwell in seconds), behaviour only. The golden
//! is our mapping's regression record, not a reading taken on a control.
//!
//! Regenerate after an intentional change, then read the diff:
//! `WRITE_GOLDEN=1 cargo test -p camcraft-post --test script_cycles linuxcnc_tap_dwell::`
//!
//! Gate map: covers assets/posts/linuxcnc.cps, camcraft_post::post::engine.

use crate::recorded;
use crate::tormach_tap_dwell::stream;

use camcraft_post::cl::CycleKind;
use camcraft_post::machine::parse_mch;
use camcraft_post::post::{engine, machine};
use std::path::{Path, PathBuf};

fn repo(rel: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../").join(rel)
}

fn read(rel: &str) -> String {
    std::fs::read_to_string(repo(rel))
        .unwrap_or_else(|e| panic!("{rel}: {e}"))
        .replace("\r\n", "\n")
}

/// LinuxCNC posts a floating-holder tap as G84 (a rigid tap is G33.1).
/// The shipped machine states no safe Z retract, which the post refuses
/// (#2303), so this copy states the top of Z travel.
fn run(holes: &[(CycleKind, f64)]) -> engine::PostOutput {
    let rel = "assets/machines/linuxcnc-3axis.mch";
    let z = r#""name": "Z", "type": "linear", "travel": { "min": -100.0, "max": 100.0 },"#;
    let text = read(rel);
    assert!(text.contains(z), "{rel}: the Z axis line changed");
    let text = text.replace(z, &format!(r#"{z} "safe_retract": 100.0,"#));
    let mch = machine::mirror(&parse_mch(&text).unwrap_or_else(|e| panic!("{rel}: {e}")));
    engine::run(&read("assets/posts/linuxcnc.cps"), &mch, &stream(holes))
        .unwrap_or_else(|e| panic!("post engine: {e}"))
}

#[test]
fn linuxcnc_floating_tap_dwell_posts_p_seconds_on_g84() {
    let out = run(&[(CycleKind::FloatingTap, 2.0)]);
    assert!(out.warnings.is_empty(), "{:?}\n{}", out.warnings, out.program);
    assert!(
        out.program
            .lines()
            .any(|l| l.starts_with("G84 ") && l.split_whitespace().any(|w| w == "P2")),
        "the 2 s dwell must post as P2 on the G84 block:\n{}",
        out.program
    );
}

#[test]
fn linuxcnc_tap_dwell_matches_its_golden() {
    let out = run(&[(CycleKind::FloatingTap, 2.0), (CycleKind::FloatingTap, 0.0)]);
    assert!(out.warnings.is_empty(), "{:?}\n{}", out.warnings, out.program);
    let out = recorded::with_synthetic_marker("linuxcnc", &out.program);
    let rel = "crates/post/tests/golden/tap_dwell/linuxcnc.nc";
    if std::env::var_os("WRITE_GOLDEN").is_some() {
        let p = repo(rel);
        if let Some(dir) = p.parent() {
            std::fs::create_dir_all(dir).unwrap_or_else(|e| panic!("{rel}: {e}"));
        }
        std::fs::write(p, &out).unwrap_or_else(|e| panic!("{rel}: {e}"));
        return;
    }
    assert_eq!(out, read(rel), "{rel} is stale; regenerate with WRITE_GOLDEN=1");
}
