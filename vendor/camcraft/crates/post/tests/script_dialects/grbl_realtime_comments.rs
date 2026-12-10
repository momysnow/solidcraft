//! Provenance: our own pins of #5444. Grbl takes `?`, `!`, `~` and each byte
//! from 0x80 up out of the serial stream at any position, comments included
//! (Grbl v1.1 wiki, "Grbl v1.1 Commands", section "Real-time commands",
//! https://github.com/gnea/grbl/wiki/Grbl-v1.1-Commands). No comment of a
//! Grbl-family post may write one of them from a user name or a note.
//!
//! Gate map: `cargo xtask gate test grbl_realtime_comments --crate camcraft-post`.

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

/// User text with each Grbl real-time character: a non-ASCII letter (`ä`,
/// and `à`, whose UTF-8 bytes C3 A0 hold Grbl's 0xA0 flood-coolant toggle),
/// a typed `?`, `!` and `~`.
const HOSTILE: Names = Names {
    machine: "Mill Fräser?",
    setup: "a~b!c",
    op: "Pocket?",
    tool: "Fräser à",
    note: "Check? then! go~",
};

/// The same comments, printable ASCII without a real-time character.
const HOSTILE_KEPT: [&str; 6] = [
    "(Mill Fr_ser)",
    "(MACHINE: Mill Fr_ser)",
    "SETUP: a b c",
    "(OPERATION: Pocket - 2D CONTOUR",
    " Fr_ser _",
    "(Check then go)",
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
    "SETUP: Setup A",
    "(OPERATION: Rough pass - 2D CONTOUR",
    " EM6",
    "(Clamp the vice)",
];

fn post_mill(stem: &str, n: &Names) -> String {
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
    let script = read(&format!("assets/posts/{stem}.cps"));
    let out = engine::run_program_with(
        &script,
        &m,
        &cnc::serialize(&dump(&path(), &d)),
        &options,
        &id,
    )
    .unwrap_or_else(|e| panic!("{stem}: must post: {e}"));
    assert!(out.warnings.is_empty(), "{stem}: {:?}", out.warnings);
    out.program
}

/// No line of the program holds a Grbl real-time character.
fn assert_no_real_time(stem: &str, nc: &str) {
    for l in nc.lines() {
        assert!(l.is_ascii(), "{stem}: a byte from 0x80 up in {l:?}\n{nc}");
        assert!(
            !l.contains(['?', '!', '~']),
            "{stem}: a real-time character in {l:?}\n{nc}"
        );
    }
}

fn assert_kept(stem: &str, nc: &str, kept: &[&str]) {
    for text in kept {
        assert!(nc.contains(text), "{stem}: no {text:?}\n{nc}");
    }
}

fn check_mill(stem: &str) {
    let nc = post_mill(stem, &HOSTILE);
    assert_no_real_time(stem, &nc);
    assert_kept(stem, &nc, &HOSTILE_KEPT);
    let nc = post_mill(stem, &PLAIN);
    assert_no_real_time(stem, &nc);
    assert_kept(stem, &nc, &PLAIN_KEPT);
}

#[test]
fn grbl_comments_hold_no_real_time_character_from_user_text() {
    check_mill("grbl");
}

#[test]
fn grblhal_comments_hold_no_real_time_character_from_user_text() {
    check_mill("grblhal");
}

#[test]
fn fluidnc_comments_hold_no_real_time_character_from_user_text() {
    check_mill("fluidnc");
}

#[test]
fn carvera_comments_hold_no_real_time_character_from_user_text() {
    check_mill("carvera");
}

fn mv(kind: MoveKind, x: f64, feed: Option<f64>) -> cnc::Record {
    cnc::Record::Move(cnc::MoveRec {
        kind,
        x,
        y: 0.0,
        z: 0.0,
        feed,
        center: None,
        ccw: false,
        plane: Default::default(),
        abc: None,
    })
}

fn post_laser(n: &Names) -> String {
    let p = |name: &str, value: serde_json::Value| cnc::Record::Param {
        name: name.into(),
        value,
    };
    let records = vec![
        p("SetupName", json!(n.setup)),
        p("OperationName", json!(n.op)),
        p("OperationKind", json!("Laser Profile")),
        p("LaserPower", json!(50.0)),
        p("LaserPierce", json!(0.5)),
        cnc::Record::Tool {
            number: 1,
            name: n.tool.into(),
        },
        cnc::Record::Section { begin: true },
        mv(MoveKind::Rapid, 0.0, None),
        mv(MoveKind::Feed, 20.0, Some(600.0)),
        cnc::Record::Section { begin: false },
    ];
    let m = json!({ "name": n.machine, "kind": "laser" });
    let id = ProgramId {
        notes: vec![n.note.into()],
        ..Default::default()
    };
    let out = engine::run_program_with(
        &read("assets/posts/grbl-laser.cps"),
        &m,
        &cnc::serialize(&records),
        &json!({}),
        &id,
    )
    .unwrap_or_else(|e| panic!("grbl-laser: must post: {e}"));
    assert!(out.warnings.is_empty(), "grbl-laser: {:?}", out.warnings);
    out.program
}

#[test]
fn grbl_laser_comments_hold_no_real_time_character_from_user_text() {
    let nc = post_laser(&HOSTILE);
    assert_no_real_time("grbl-laser", &nc);
    assert_kept(
        "grbl-laser",
        &nc,
        &[
            "(Mill Fr_ser)",
            "(SETUP: a b c)",
            "(OPERATION: Pocket)",
            "(Fr_ser _)",
            "(Check then go)",
        ],
    );
    let nc = post_laser(&PLAIN);
    assert_no_real_time("grbl-laser", &nc);
    assert_kept(
        "grbl-laser",
        &nc,
        &[
            "(Mill 3)",
            "(SETUP: Setup A)",
            "(OPERATION: Rough pass)",
            "(EM6)",
            "(Clamp the vice)",
        ],
    );
}

fn post_g_edm(n: &Names) -> String {
    let p = |name: &str, value: serde_json::Value| cnc::Record::Param {
        name: name.into(),
        value,
    };
    let records = vec![
        p("StartX", json!(-30.0)),
        p("StartY", json!(0.0)),
        p("OperationName", json!(n.op)),
        p("OperationKind", json!("Wire Contour")),
        p("SetupName", json!(n.setup)),
        p("WireSide", json!("punch")),
        p("EdmCondition", json!("R1")),
        cnc::Record::Section { begin: true },
        mv(MoveKind::Feed, -20.0, None),
        cnc::Record::Section { begin: false },
    ];
    let m = json!({ "name": n.machine, "kind": "wire_edm", "edm": { "awt": false } });
    let id = ProgramId {
        notes: vec![n.note.into()],
        ..Default::default()
    };
    let out = engine::run_program_with(
        &read("assets/posts/g-edm.cps"),
        &m,
        &cnc::serialize(&records),
        &json!({}),
        &id,
    )
    .unwrap_or_else(|e| panic!("g-edm: must post: {e}"));
    assert!(out.warnings.is_empty(), "g-edm: {:?}", out.warnings);
    out.program
}

#[test]
fn g_edm_comments_hold_no_question_mark_or_non_ascii_from_user_text() {
    let nc = post_g_edm(&HOSTILE);
    assert_no_real_time("g-edm", &nc);
    assert_kept(
        "g-edm",
        &nc,
        &[
            "(Mill Fr_ser)",
            "(Pocket - Wire Contour)",
            "(SETUP a b c)",
            "(Check then go)",
        ],
    );
    let nc = post_g_edm(&PLAIN);
    assert_no_real_time("g-edm", &nc);
    assert_kept(
        "g-edm",
        &nc,
        &[
            "(Mill 3)",
            "(Rough pass - Wire Contour)",
            "(SETUP Setup A)",
            "(Clamp the vice)",
        ],
    );
}
