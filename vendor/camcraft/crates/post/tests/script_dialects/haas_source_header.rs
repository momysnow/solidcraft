//! The Haas post's source header (sourceProject, sourceSha256, sourcePost): the program names the project it was posted
//! from, that project's sha256 and the post, so a check can post the project again and compare every byte. Unset, the
//! program is exactly as before; a value the header would have to alter is refused, never written changed.
//!
//! Provenance: our own synthetic stream and a made-up project name.
//!
//! Gate map: covers assets/posts/haas.cps (writeSource, writeHeaderExtras), camcraft_post::post::engine.
//! Lane shape: all tests here run in milliseconds.

use camcraft_post::post::engine;
use serde_json::{json, Value};

const HAAS: &str = include_str!("../../../../assets/posts/haas.cps");
const SHA: &str = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

/// One operation on T1: down 8 at feed, across, up.
fn stream() -> String {
    "PARAM OperationName FACE\nPARAM ToolDiameter 10.000000\nPARAM SpindleSpeed 6000.000000\nPARAM WorkOffset G54\n\
     TOOL 1 TEST TOOL\nSECTION\nRapid X 30000 Y 30000 Z 50000\nPlunge X 30000 Y 30000 Z -8000 F 50800\n\
     Feed X 60000 Y 30000 Z -8000 F 600000\nRapid X 60000 Y 30000 Z 50000\nENDSECTION\n"
        .to_owned()
}

fn mill() -> Value {
    json!({ "name": "Test mill", "spindleMax": 8000, "coolants": [{ "name": "Flood", "mCode": "M8" }] })
}

fn run(extra: Value) -> Result<String, String> {
    let mut o = json!({ "Units": "mm" });
    for (k, v) in extra.as_object().expect("an object") {
        o[k] = v.clone();
    }
    engine::run_with(HAAS, &mill(), &stream(), &o).map(|out| out.program).map_err(|e| e.to_string())
}

fn source_lines(p: &str) -> Vec<&str> {
    p.lines().filter(|l| l.starts_with("(SOURCE ")).collect()
}

#[test]
fn unset_the_program_is_as_before() {
    let plain = run(json!({})).expect("posts");
    assert!(source_lines(&plain).is_empty(), "{plain}");
}

#[test]
fn a_sha_or_a_post_without_a_project_is_refused_by_name() {
    // Review of PR #5842: they were dropped without a word before.
    for extra in [json!({ "sourceSha256": SHA }), json!({ "sourcePost": "Haas" }), json!({ "sourceSha256": "abc", "sourcePost": "Haas" })] {
        let e = run(extra.clone()).expect_err("refused");
        assert!(e.contains("need sourceProject"), "{extra}: {e}");
    }
}

#[test]
fn a_blank_project_is_refused() {
    let e = run(json!({ "sourceProject": "   ", "sourceSha256": SHA })).expect_err("refused");
    assert!(e.contains("sourceProject is blank"), "{e}");
}

#[test]
fn a_long_post_is_written_whole_in_lines_of_at_most_52_characters() {
    // 39 characters: one over the 38 that fit on one SOURCE POST line.
    let post = "posts/a-made-up-folder/haas-variant.cps";
    assert_eq!(post.len(), 39);
    let p = run(json!({ "sourceProject": "made_up.camproj", "sourceSha256": SHA, "sourcePost": post })).expect("posts");
    let lines = source_lines(&p);
    assert!(lines.iter().all(|l| l.len() <= 52), "{lines:?}");
    let posts: Vec<&str> = lines.iter().filter_map(|l| l.strip_prefix("(SOURCE POST ")?.strip_suffix(')')).collect();
    assert_eq!(posts, ["posts/a-made-up-folder/haas-variant.cp", "s"], "{p}");
    assert_eq!(posts.concat(), post, "written whole, never changed");
}

#[test]
fn the_header_names_the_project_its_sha256_and_the_post() {
    // The classic control always writes the O line; an unnumbered program for the NGC has none.
    let p = run(json!({ "control": "classic", "sourceProject": "jobs/a-made-up-project/with-a-long-name.camproj", "sourceSha256": SHA.to_uppercase(), "sourcePost": "Haas" }))
        .expect("posts");
    assert_eq!(
        source_lines(&p),
        [
            "(SOURCE PROJECT jobs/a-made-up-project/with-a-long-)",
            "(SOURCE PROJECT name.camproj)",
            "(SOURCE SHA256 0123456789abcdef0123456789abcdef)",
            "(SOURCE SHA256 0123456789abcdef0123456789abcdef)",
            "(SOURCE POST Haas)",
        ]
    );
    assert!(source_lines(&p).iter().all(|l| l.len() <= 52), "{p}");
    let lines: Vec<&str> = p.lines().collect();
    let o = lines.iter().position(|l| l.starts_with('O')).expect("an O line");
    assert_eq!(lines[o + 1], "(SOURCE PROJECT jobs/a-made-up-project/with-a-long-)", "right after the O line");
    // Everything else is the plain program's, line for line.
    let rest: Vec<&str> = lines.into_iter().filter(|l| !l.starts_with("(SOURCE ")).collect();
    assert_eq!(rest, run(json!({ "control": "classic" })).expect("posts").lines().collect::<Vec<_>>());
}

#[test]
fn a_value_the_header_would_alter_is_refused() {
    let e = run(json!({ "sourceProject": "a (copy).camproj", "sourceSha256": SHA })).expect_err("refused");
    assert!(e.contains("plain text"), "{e}");
    let e = run(json!({ "sourceProject": "made_up.camproj", "sourceSha256": SHA, "sourcePost": "Haas;2" })).expect_err("refused");
    assert!(e.contains("plain text"), "{e}");
    let e = run(json!({ "sourceProject": "made_up.camproj", "sourceSha256": "abc123" })).expect_err("refused");
    assert!(e.contains("64 hex digits"), "{e}");
    let e = run(json!({ "sourceProject": "made_up.camproj", "sourceSha256": "" })).expect_err("refused");
    assert!(e.contains("64 hex digits"), "an empty sha with a project: {e}");
    for bad in ["made\tup.camproj", "made_up_\u{e9}.camproj"] {
        let e = run(json!({ "sourceProject": bad, "sourceSha256": SHA })).expect_err("refused");
        assert!(e.contains("plain text"), "{bad:?}: {e}");
    }
}
