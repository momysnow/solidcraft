//! #2470: the five refusals of a move that turns A inside an operation (PR #2386)
//! in the Tormach PathPilot post, each pinned by a stream that causes it.
//! Provenance: original streams over our microARC machine and post.
//!
//! Gate map (M4.4): covers assets/posts/tormach.cps, camcraft_post::post::engine,
//! camcraft_post::post::machine.

use camcraft_post::cl::MoveKind;
use camcraft_post::machine::parse_mch;
use camcraft_post::post::{cnc, engine, machine};
use serde_json::json;

const POST: &str = include_str!("../../../../assets/posts/tormach.cps");
const MICROARC: &str = include_str!("../../../../assets/machines/tormach-770mx-microarc4.mch");

/// One motion record: kind, tip X Y Z, feed, arc centre (X Y, ccw), A angle.
struct Mv {
    kind: MoveKind,
    at: [f64; 3],
    feed: Option<f64>,
    arc: Option<(f64, f64)>,
    a: f64,
}

fn rapid(at: [f64; 3], a: f64) -> Mv {
    Mv {
        kind: MoveKind::Rapid,
        at,
        feed: None,
        arc: None,
        a,
    }
}

fn feed(at: [f64; 3], f: Option<f64>, a: f64) -> Mv {
    Mv {
        kind: MoveKind::Feed,
        at,
        feed: f,
        arc: None,
        a,
    }
}

/// One milling section, operation "Turn", spindle on. `clearance` false
/// leaves out the ClearancePlane, so the post cannot make its first traverse.
fn stream(clearance: bool, moves: &[Mv]) -> String {
    let mut records = vec![
        cnc::Record::Param {
            name: "OperationName".into(),
            value: json!("Turn"),
        },
        cnc::Record::Param {
            name: "SpindleSpeed".into(),
            value: json!(6000),
        },
        cnc::Record::Param {
            name: "WorkOffset".into(),
            value: json!("G54"),
        },
    ];
    if clearance {
        records.push(cnc::Record::Param {
            name: "ClearancePlane".into(),
            value: json!(40.0),
        });
    }
    records.push(cnc::Record::Tool {
        number: 3,
        name: "BALL".into(),
    });
    records.push(cnc::Record::Section { begin: true });
    for m in moves {
        records.push(cnc::Record::Move(cnc::MoveRec {
            kind: m.kind,
            x: m.at[0],
            y: m.at[1],
            z: m.at[2],
            feed: m.feed,
            center: m.arc,
            ccw: m.arc.is_some(),
            plane: Default::default(),
            abc: Some([m.a, 0.0, 0.0]),
        }));
    }
    records.push(cnc::Record::Section { begin: false });
    cnc::serialize(&records)
}

fn post(clearance: bool, moves: &[Mv]) -> engine::PostOutput {
    let mch = machine::mirror(&parse_mch(MICROARC).expect("shipped microARC parses"));
    engine::run_with(
        POST,
        &mch,
        &stream(clearance, moves),
        &json!({"Units": "mm"}),
    )
    .expect("post runs")
}

/// The A words of the program, comments left out.
fn angles(program: &str) -> Vec<f64> {
    program
        .lines()
        .filter(|line| !line.starts_with('('))
        .flat_map(str::split_whitespace)
        .filter_map(|word| word.strip_prefix('A').and_then(|a| a.parse().ok()))
        .collect()
}

/// The post is refused with `message` (by its two parts when the middle
/// holds a reading), and no A word other than the A0 index is written.
fn assert_refused(out: &engine::PostOutput, head: &str, tail: &str) {
    let hit = out.warnings.iter().any(|w| {
        w.contains(head) && w[w.find(head).map_or(0, |i| i + head.len())..].contains(tail)
    });
    assert!(hit, "no refusal '{head}...{tail}' in {:?}", out.warnings);
    let posted = angles(&out.program);
    assert!(
        posted.iter().all(|a| a.abs() < 1e-9),
        "the refused turn is never written: {posted:?}\n{}",
        out.program
    );
}

/// The control of the five: the same turning feed with a feed rate posts
/// with no warning, so each refusal below comes from its one change.
#[test]
fn a_turning_feed_with_a_feed_rate_posts() {
    let out = post(
        true,
        &[
            rapid([0.0, 0.0, 10.0], 0.0),
            feed([20.0, 0.0, 10.0], Some(600.0), 90.0),
        ],
    );
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert_eq!(angles(&out.program).last(), Some(&90.0), "{}", out.program);
}

/// tormach.cps indexFor: an arc that turns A is refused by name.
#[test]
fn a_turning_arc_is_refused_by_name() {
    let arc = Mv {
        kind: MoveKind::Feed,
        at: [0.0, 10.0, 0.0],
        feed: Some(600.0),
        arc: Some((0.0, 0.0)),
        a: 90.0,
    };
    let out = post(true, &[rapid([10.0, 0.0, 0.0], 0.0), arc]);
    assert_refused(
        &out,
        "arc move in operation Turn turns A - the post writes a turning A on straight G0 / G1 moves only",
        "",
    );
    assert!(
        !out.program
            .split_whitespace()
            .any(|w| matches!(w, "G2" | "G3" | "G02" | "G03")),
        "no arc block is written:\n{}",
        out.program
    );
}

/// tormach.cps turnMove: the first traverse was refused (no clearance
/// height), so X Y are unknown when the next move turns A.
#[test]
fn a_turn_from_an_unknown_start_is_refused_by_name() {
    let out = post(
        false,
        &[
            rapid([0.0, 0.0, 10.0], 0.0),
            feed([20.0, 0.0, 10.0], Some(600.0), 90.0),
        ],
    );
    assert_refused(
        &out,
        "a move that turns A in operation Turn from a start point the post does not know - its path and time cannot be judged",
        "",
    );
}

/// tormach.cps turnMove: a feed that turns A and states no feed rate.
#[test]
fn a_turning_feed_without_a_feed_rate_is_refused_by_name() {
    let out = post(
        true,
        &[
            rapid([0.0, 0.0, 10.0], 0.0),
            feed([20.0, 0.0, 10.0], Some(0.0), 90.0),
        ],
    );
    assert_refused(
        &out,
        "a feed that turns A in operation Turn has no feed rate",
        "",
    );
}

/// tormach.cps turnMove: a tip 1000 mm off the A centreline bows about
/// 0.017 mm off a 170 degree turn split 256 times (R * (1 - cos(t / 2)),
/// t = 170 / 256 degrees), over the 0.005 mm limit.
#[test]
fn a_turn_that_still_bows_after_256_splits_is_refused_by_name() {
    let out = post(
        true,
        &[
            rapid([0.0, 0.0, 1000.0], 0.0),
            feed([0.0, 0.0, 1000.0], Some(600.0), 170.0),
        ],
    );
    assert_refused(
        &out,
        "a move that turns A in operation Turn still bows ",
        " off its path split 256 times - shorten the toolpath's segments",
    );
}

/// tormach.cps turnMove: 20 mm at 0.01 mm/min is 2000 minutes, so the
/// G93 F word (1 / minutes) floors under 0.001 and cannot be written.
#[test]
fn a_turning_feed_over_1000_minutes_is_refused_by_name() {
    let out = post(
        true,
        &[
            rapid([0.0, 0.0, 0.0], 0.0),
            feed([20.0, 0.0, 0.0], Some(0.01), 90.0),
        ],
    );
    assert_refused(
        &out,
        "a feed that turns A in operation Turn would take over 1000 minutes - its F word cannot be written",
        "",
    );
}
