//! Provenance: our own pins of #5472. TinyG's serial input takes `!`
//! (feedhold) and ctrl-X (reset) at any position, also inside a G-code
//! comment, and `~` (cycle start) and `%` (queue flush) at a line's start
//! (TinyG wiki, "TinyG Feedhold and Resume",
//! https://github.com/synthetos/TinyG/wiki/TinyG-Feedhold-and-Resume).
//! A `?` requests a status report; the wiki ("TinyG Status Reports",
//! https://github.com/synthetos/TinyG/wiki/TinyG-Status-Reports) does not
//! say if a `?` inside a comment acts, so the post treats it as active.
//! No comment of the TinyG post may write one of them, or a byte from 0x80
//! up, from a user name or a note.
//!
//! Gate map: `cargo xtask gate test tinyg_realtime_comments --crate camcraft-post`.

use camcraft_post::cl::{Move, MoveKind, Toolpath};
use camcraft_post::geometry::Point3;
use camcraft_post::post::{Dump, ProgramId, cnc, dump, engine};
use serde_json::json;
use std::path::Path;

fn read(rel: &str) -> String {
    let p = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../")
        .join(rel);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{rel}: {e}"))
}

fn path() -> Toolpath {
    let p = |x, y, z| Point3 { x, y, z };
    Toolpath::new(vec![
        Move::new(MoveKind::Rapid, p(0.0, 0.0, 10.0), p(5.0, 5.0, 10.0), None),
        Move::new(
            MoveKind::Plunge,
            p(5.0, 5.0, 10.0),
            p(5.0, 5.0, -1.0),
            Some(200.0),
        ),
        Move::new(
            MoveKind::Feed,
            p(5.0, 5.0, -1.0),
            p(25.0, 5.0, -1.0),
            Some(800.0),
        ),
        Move::new(
            MoveKind::Rapid,
            p(25.0, 5.0, -1.0),
            p(25.0, 5.0, 10.0),
            None,
        ),
    ])
}

/// The names of one run: machine, setup, operation, tool, program note.
struct Names {
    machine: &'static str,
    setup: &'static str,
    op: &'static str,
    tool: &'static str,
    note: &'static str,
}

/// User text with each TinyG single-character command: a non-ASCII letter,
/// a typed `?`, `!`, `~`, `%` and a ctrl-X (0x18).
const HOSTILE: Names = Names {
    machine: "Mill Fräser?",
    setup: "a~b!c",
    op: "Pocket?",
    tool: "Fräser\u{18}à",
    note: "50% Check? then! go~",
};

/// The same comments, printable ASCII without a single-character command.
const HOSTILE_KEPT: [&str; 6] = [
    "(Mill Fr_ser)",
    "(MACHINE: Mill Fr_ser)",
    "(SETUP: a b c)",
    "(OPERATION: Pocket - 2D CONTOUR",
    " Fr_ser__",
    "(50 Check then go)",
];

const PLAIN: Names = Names {
    machine: "Mill 3",
    setup: "Setup A",
    op: "Rough pass",
    tool: "EM6",
    note: "Clamp the vice",
};

const PLAIN_KEPT: [&str; 6] = [
    "(Mill 3)",
    "(MACHINE: Mill 3)",
    "(SETUP: Setup A)",
    "(OPERATION: Rough pass - 2D CONTOUR",
    " EM6",
    "(Clamp the vice)",
];

fn post(n: &Names) -> String {
    let d = Dump {
        op_name: n.op,
        op_kind: "2D Contour",
        setup_name: n.setup,
        tool_number: 3,
        tool_name: n.tool,
        tool_kind: "flat",
        tool_diameter: 6.0,
        rpm: 8000.0,
        clearance_z: 10.0,
        retract_z: 5.0,
        ..Default::default()
    };
    let mut m: serde_json::Value =
        serde_json::from_str(&read("assets/machines/3axis-vmc.mch")).expect("machine json");
    m["name"] = json!(n.machine);
    let id = ProgramId {
        notes: vec![n.note.into()],
        ..Default::default()
    };
    let options = json!({ "writeMachine": true, "writeToolList": true });
    let out = engine::run_program_with(
        &read("assets/posts/tinyg.cps"),
        &m,
        &cnc::serialize(&dump(&path(), &d)),
        &options,
        &id,
    )
    .unwrap_or_else(|e| panic!("tinyg: must post: {e}"));
    assert!(out.warnings.is_empty(), "tinyg: {:?}", out.warnings);
    out.program
}

/// No line of the program holds a TinyG single-character command or a byte
/// from 0x80 up.
fn assert_no_command_char(nc: &str) {
    for l in nc.lines() {
        assert!(l.is_ascii(), "tinyg: a byte from 0x80 up in {l:?}\n{nc}");
        assert!(
            !l.contains(['?', '!', '~', '%', '\u{18}', '\u{4}']),
            "tinyg: a single-character command in {l:?}\n{nc}"
        );
    }
}

fn assert_kept(nc: &str, kept: &[&str]) {
    for text in kept {
        assert!(nc.contains(text), "tinyg: no {text:?}\n{nc}");
    }
}

#[test]
fn tinyg_comments_hold_no_single_character_command_from_user_text() {
    let nc = post(&HOSTILE);
    assert_no_command_char(&nc);
    assert_kept(&nc, &HOSTILE_KEPT);
}

#[test]
fn tinyg_plain_names_post_unchanged() {
    let nc = post(&PLAIN);
    assert_no_command_char(&nc);
    assert_kept(&nc, &PLAIN_KEPT);
}
