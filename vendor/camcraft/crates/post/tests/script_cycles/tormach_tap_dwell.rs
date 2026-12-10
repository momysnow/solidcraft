//! The dwell of a tap on the Tormach mill post (#4518): G84 takes an
//! optional P in seconds, so a tap cycle that carries a dwell posts it and
//! never drops it. The rigid `CYCLE TAP` record is the stream that reached
//! G84 with no diagnostic; a floating tap is refused by the engine
//! (`floatingTapping` is not declared by this post). From Tormach's published "PathPilot Post Processor
//! Guidelines" (the G84 row: P is optional) and the LinuxCNC G-code
//! reference (P is the dwell in seconds). The golden in
//! `tests/golden/tap_dwell/` is our mapping's regression record, not a
//! reading taken on a control.
//!
//! Regenerate after an intentional change, then read the diff:
//! `WRITE_GOLDEN=1 cargo test -p camcraft-post --test script_cycles tormach_tap_dwell::`
//!
//! Gate map: covers assets/posts/tormach.cps, camcraft_post::post::engine,
//! camcraft_post::post::cnc.

use crate::recorded;

use camcraft_post::cl::{CycleKind, MoveKind};
use camcraft_post::machine::parse_mch;
use camcraft_post::post::{
    cnc::{self, CycleRec, MoveRec, Record},
    engine, machine,
};
use serde_json::json;
use std::path::{Path, PathBuf};

fn repo(rel: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../").join(rel)
}

fn read(rel: &str) -> String {
    std::fs::read_to_string(repo(rel))
        .unwrap_or_else(|e| panic!("{rel}: {e}"))
        .replace("\r\n", "\n")
}

/// Back-to-back taps `(kind, dwell s)` at one XY: M6x1 at 1000 rpm, so
/// the feed is 1000 mm/min. An unchanged signature keeps the group open.
pub(crate) fn stream(holes: &[(CycleKind, f64)]) -> String {
    let mut records = vec![
        Record::Param { name: "SpindleSpeed".into(), value: json!(1000.0) },
        Record::Param { name: "ClearancePlane".into(), value: json!(10.0) },
        Record::Param { name: "RetractPlane".into(), value: json!(10.0) },
        Record::Tool { number: 5, name: "M6X1 TAP".into() },
        Record::Section { begin: true },
        Record::Move(MoveRec {
            kind: MoveKind::Rapid,
            x: 10.0,
            y: 10.0,
            z: 2.0,
            feed: None,
            center: None,
            ccw: false,
            plane: Default::default(),
            abc: None,
        }),
    ];
    for &(kind, dwell) in holes {
        records.push(Record::Cycle(CycleRec {
            kind,
            x: 10.0,
            y: 10.0,
            r_z: 2.0,
            bottom_z: -10.0,
            entry_z: 0.0,
            peck: 0.0,
            dwell,
            first_move: 1,
            feed: Some(1000.0),
        }));
    }
    records.push(Record::Section { begin: false });
    cnc::serialize(&records)
}

/// The 1100MX taps from its spindle encoder, so it posts G84.
fn run(holes: &[(CycleKind, f64)]) -> engine::PostOutput {
    let rel = "assets/machines/tormach-1100mx.mch";
    let mch = machine::mirror(&parse_mch(&read(rel)).unwrap_or_else(|e| panic!("{rel}: {e}")));
    engine::run(&read("assets/posts/tormach.cps"), &mch, &stream(holes))
        .unwrap_or_else(|e| panic!("post engine: {e}"))
}

/// Each tapped hole as its P word: a G84 block gives `Some(P word)` or
/// `Some("")` for no P; a bare X Y block in an open group gives `None`.
fn taps(program: &str) -> Vec<Option<String>> {
    let mut out = Vec::new();
    let mut open = false;
    for line in program.lines() {
        let words: Vec<&str> = line.split_whitespace().collect();
        if words.contains(&"G84") {
            open = true;
            let p = words.iter().find(|w| w.starts_with('P')).unwrap_or(&"");
            out.push(Some(p.to_string()));
        } else if words.contains(&"G80") {
            open = false;
        } else if open
            && !words.is_empty()
            && words.iter().all(|w| w.starts_with('X') || w.starts_with('Y'))
        {
            out.push(None);
        }
    }
    out
}

fn pins(input: &[(CycleKind, f64)], want: &[Option<&str>]) {
    let out = run(input);
    assert!(out.warnings.is_empty(), "{:?}\n{}", out.warnings, out.program);
    let want: Vec<Option<String>> = want.iter().map(|p| p.map(str::to_string)).collect();
    assert_eq!(taps(&out.program), want, "each tap must post its own dwell:\n{}", out.program);
}

#[test]
fn tap_dwell_posts_p_seconds_on_g84() {
    let out = run(&[(CycleKind::Tap, 2.0)]);
    assert!(out.warnings.is_empty(), "{:?}\n{}", out.warnings, out.program);
    assert!(
        out.program.lines().any(|l| l == "G84 X10 Y10 Z-10 R2 P2 F1000"),
        "the 2 s dwell must post as P2 on the G84 block:\n{}",
        out.program
    );
    pins(&[(CycleKind::Tap, 0.25)], &[Some("P0.25")]);
}

#[test]
fn tap_with_no_dwell_posts_no_p() {
    let out = run(&[(CycleKind::Tap, 0.0)]);
    assert!(out.warnings.is_empty(), "{:?}\n{}", out.warnings, out.program);
    assert!(
        out.program.lines().any(|l| l == "G84 X10 Y10 Z-10 R2 F1000"),
        "a tap with no dwell posts as before:\n{}",
        out.program
    );
}

/// `tormach.cps` does not declare `floatingTapping`, so the engine counts
/// a refusal for a floating tap and the program is never released. The
/// G84 block of that held program still states the dwell.
#[test]
fn floating_tap_stays_refused_by_name_and_keeps_its_dwell() {
    let out = run(&[(CycleKind::FloatingTap, 2.0)]);
    assert!(
        out.warnings.iter().any(|w| w.contains("floating-holder tapping is not supported by this post")),
        "{:?}",
        out.warnings
    );
    assert_eq!(taps(&out.program), vec![Some("P2".to_string())], "{}", out.program);
}

#[test]
fn changed_tap_dwell_reopens_the_cycle() {
    // P is modal in an open group: a bare X Y hole would run the old dwell.
    pins(
        &[(CycleKind::Tap, 0.5), (CycleKind::Tap, 0.75)],
        &[Some("P0.5"), Some("P0.75")],
    );
    pins(
        &[(CycleKind::Tap, 0.5), (CycleKind::Tap, 0.0)],
        &[Some("P0.5"), Some("")],
    );
    pins(
        &[(CycleKind::Tap, 0.0), (CycleKind::Tap, 0.5)],
        &[Some(""), Some("P0.5")],
    );
}

#[test]
fn same_tap_dwell_keeps_the_open_group() {
    pins(
        &[(CycleKind::Tap, 0.5), (CycleKind::Tap, 0.5)],
        &[Some("P0.5"), None],
    );
    pins(&[(CycleKind::Tap, 0.0), (CycleKind::Tap, 0.0)], &[Some(""), None]);
}

#[test]
fn tormach_tap_dwell_matches_its_golden() {
    let out = run(&[(CycleKind::Tap, 2.0), (CycleKind::Tap, 0.0)]);
    assert!(out.warnings.is_empty(), "{:?}\n{}", out.warnings, out.program);
    let out = recorded::with_synthetic_marker("tormach", &out.program);
    let rel = "crates/post/tests/golden/tap_dwell/tormach.nc";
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
