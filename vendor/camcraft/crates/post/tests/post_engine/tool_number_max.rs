//! Provenance: our own design (#5614) - the machine file's tool table limit
//! (`tooling.max_tool_number`, #4087) judged once by the engine, for every post.
//! Gate map (M4.4): covers post::post, post::machine, assets/posts/haas.cps,
//! assets/posts/fanuc.cps, assets/posts/grbl.cps, assets/posts/linuxcnc.cps,
//! assets/posts/tormach.cps, assets/posts/heidenhain.cps,
//! assets/posts/heidenhain-klartext.cps.

use camcraft_post::{
    machine::parse_mch,
    post::{engine, machine, PostError},
};
use serde_json::{json, Value};
use std::path::Path;

const HAAS_DM1: &str = include_str!("../../../../assets/machines/haas-dm1.mch");
const PICOMAX: &str = include_str!("../../../../assets/machines/fehlmann-picomax55.mch");
const LIMIT: u32 = 18;

fn script(name: &str) -> String {
    std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../assets/posts/{name}")))
        .expect("shipped post")
}

/// The Klartext post gets the stream its own tests post (a stated work
/// offset, stock and heights); the others a short milling pass.
fn stream(post: &str, tool: u32) -> String {
    if post == "heidenhain-klartext.cps" {
        return include_str!("../klartext/contour.cnc").replace("TOOL 2 FLAT-6", &format!("TOOL {tool} FLAT-6"));
    }
    format!(
        "PARAM SetupName Setup1\nPARAM OperationName Drill A\nPARAM SpindleSpeed 6000\nPARAM WorkOffset 1\nPARAM ClearancePlane 10\nPARAM RetractPlane 5\nTOOL {tool} END MILL\nSECTION\nRapid 10000 20000 5000\nFeed 10000 20000 -1000 F300000\nFeed 20000 20000 -1000 F300000\nRapid 20000 20000 10000\nENDSECTION\n"
    )
}

fn limited() -> Value {
    json!({"tooling": {"max_tool_number": LIMIT}})
}

/// The Klartext post needs a stated controller profile: it gets the shipped
/// Picomax file with its tool table limit set to `LIMIT`.
fn machine_for(post: &str) -> Value {
    if post != "heidenhain-klartext.cps" {
        return limited();
    }
    let mut file: Value = serde_json::from_str(PICOMAX).expect("shipped machine");
    file["tooling"]["max_tool_number"] = json!(LIMIT);
    file
}

/// The shipped Haas DM-1 file with the limit stated, raw and as the parsed mirror.
fn haas_inputs() -> [Value; 2] {
    let mut file: Value = serde_json::from_str(HAAS_DM1).expect("shipped machine");
    file["tooling"]["max_tool_number"] = json!(LIMIT);
    let text = serde_json::to_string(&file).expect("json");
    let mirrored = machine::mirror(&parse_mch(&text).expect("valid machine"));
    [file, mirrored]
}

fn assert_refused(post: &str, mch: &Value, tool: u32) {
    match engine::run(&script(post), mch, &stream(post, tool)) {
        Err(PostError::Refused(why)) => {
            assert!(why.contains(&format!("tool number {tool}")), "{post}: {why}");
            assert!(why.contains("tooling.max_tool_number"), "{post}: {why}");
            assert!(why.contains(&LIMIT.to_string()), "{post}: {why}");
        }
        Err(other) => panic!("{post}: tool {tool} must be refused by the tool table limit, got {other}"),
        Ok(out) => panic!("{post}: tool {tool} above the limit {LIMIT} posted:\n{}", out.program),
    }
}

/// The LinuxCNC post refuses a G53 lift without a stated safe Z; these
/// tests are about the tool number, so it lifts with G28.
fn options(post: &str) -> Value {
    if post == "linuxcnc.cps" { json!({ "retractMode": "g28" }) } else { Value::Null }
}

fn assert_posts(post: &str, mch: &Value, tool: u32) -> String {
    let out = engine::run_with(&script(post), mch, &stream(post, tool), &options(post))
        .unwrap_or_else(|e| panic!("{post}: tool {tool} must post: {e}"));
    assert!(out.warnings.is_empty(), "{post}: {:?}", out.warnings);
    out.program
}

/// #5614: the confirmed run - the Haas DM-1 with `max_tool_number` 18 posted
/// `T24 M6`. Refused by name through the raw file and the mirror; 18 posts.
#[test]
fn haas_refuses_a_tool_number_above_the_machine_limit_and_posts_the_limit() {
    for mch in haas_inputs() {
        assert_refused("haas.cps", &mch, 24);
        assert_refused("haas.cps", &mch, LIMIT + 1);
        let at = assert_posts("haas.cps", &mch, LIMIT);
        assert!(at.contains("T18 M6"), "{at}");
        assert_posts("haas.cps", &mch, LIMIT - 1);
    }
}

/// A real program has several tools: T1 is within the limit, T24 later is
/// not. The engine judges every `TOOL` record, so the program is refused by
/// the later tool's number and no output is returned (an `Err`, no program).
#[test]
fn a_later_tool_above_the_limit_refuses_the_whole_program_by_name() {
    let program = stream("haas.cps", 1) + &stream("haas.cps", 24).replace("Drill A", "Drill B");
    for mch in haas_inputs() {
        match engine::run(&script("haas.cps"), &mch, &program) {
            Err(PostError::Refused(why)) => {
                assert!(why.contains("tool number 24"), "{why}");
                assert!(why.contains("tooling.max_tool_number"), "{why}");
                assert!(why.contains(&LIMIT.to_string()), "{why}");
            }
            Err(other) => panic!("later tool 24 must be refused by the tool table limit, got {other}"),
            Ok(out) => panic!("later tool 24 above the limit {LIMIT} posted:\n{}", out.program),
        }
    }
    // Both tools within the limit post both.
    let ok = stream("haas.cps", 1) + &stream("haas.cps", LIMIT).replace("Drill A", "Drill B");
    let out = engine::run(&script("haas.cps"), &haas_inputs()[0], &ok).expect("both tools within the limit post");
    assert!(out.program.contains("T1 M6") && out.program.contains("T18 M6"), "{}", out.program);
}

/// One family each: above the limit is refused, at and below it post.
/// A `>=` in place of `>` fails the at-limit row.
#[test]
fn every_post_family_refuses_above_and_posts_at_and_below_the_limit() {
    for post in [
        "haas.cps",
        "fanuc.cps",
        "grbl.cps",
        "linuxcnc.cps",
        "tormach.cps",
        "heidenhain.cps",
        "heidenhain-klartext.cps",
    ] {
        let mch = machine_for(post);
        assert_refused(post, &mch, LIMIT + 1);
        let at = assert_posts(post, &mch, LIMIT);
        assert!(at.contains("T18") || at.contains("CALL 18"), "{post}: no tool 18 call:\n{at}");
        assert_posts(post, &mch, 1);
    }
}

/// Every shipped post is refused before it writes a word: the check is the
/// engine's, not a copy in each script.
#[test]
fn every_shipped_post_is_refused_above_the_limit() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/posts");
    let mut seen = 0;
    for entry in std::fs::read_dir(dir).expect("posts folder") {
        let name = entry.expect("entry").file_name().to_string_lossy().into_owned();
        if name.ends_with(".cps") {
            assert_refused(&name, &limited(), LIMIT + 1);
            seen += 1;
        }
    }
    assert!(seen >= 20, "only {seen} posts found");
}

/// A machine that states no limit keeps today's behaviour: a high tool posts.
#[test]
fn a_machine_without_a_limit_posts_a_high_tool_number() {
    for (post, mch) in [("haas.cps", Value::Null), ("fanuc.cps", json!({"tooling": {"number_of_tools": 18}}))] {
        let out = assert_posts(post, &mch, 99);
        assert!(out.contains("T99"), "{post}: {out}");
    }
}
