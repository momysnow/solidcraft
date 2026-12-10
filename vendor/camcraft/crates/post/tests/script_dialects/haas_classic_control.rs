//! #5083: the Haas post's `control` option uses the machine by default.
//! Unspecified machines post as NGC. For Classic, the O word is always
//! written, a positive smoothing tolerance is refused, and a coolant code that
//! this post has from the NGC manual only (M7, M73) is refused by name.
//! A counted warning prevents a requested corner tolerance from being lost.
//! Provenance: our own tests over our own post and stream format; the
//! sources of each difference are in docs/decisions/5083-haas-classic-control.md.
//!
//! Regenerate the golden after an intentional change, then read the diff:
//! `WRITE_GOLDEN=1 cargo test -p camcraft-post --test script_dialects haas_classic_control::`
//!
//! Gate map: covers assets/posts/haas.cps, camcraft_post::post::engine.
//! Lane shape: all tests here run in milliseconds.

use camcraft_post::machine::parse_mch;
use camcraft_post::post::{engine, machine, options, ProgramId};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};

fn repo(rel: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(rel)
}

fn haas() -> String {
    let p = repo("assets/posts/haas.cps");
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{}: {e}", p.display()))
}

/// One contour section named `name`; `params` are extra PARAM lines.
fn section(name: &str, tool: u32, params: &str) -> String {
    format!(
        "PARAM OperationName {name}
PARAM ToolDiameter 10.000000
PARAM SpindleSpeed 6000.000000
PARAM WorkOffset G54
PARAM ClearancePlane 50.000000
PARAM RetractPlane 25.000000
{params}TOOL {tool} 10MM END MILL
SECTION
Rapid X 30000 Y 30000 Z 50000
Rapid X 30000 Y 30000 Z 14000
Plunge X 30000 Y 30000 Z -8000 F 50800
Feed X 60000 Y 30000 Z -8000 F 600000
Arc CCW X 60000 Y 50800 Z -8000 F 254000 I 60000 J 40400
Feed X 30000 Y 50800 Z -8000 F 600000
Rapid X 30000 Y 50800 Z 50000
ENDSECTION
"
    )
}

/// A machine in the static form with one coolant entry.
fn bench(coolant: &str, code: &str) -> Value {
    json!({
        "name": "Haas VF-7 Classic",
        "spindleMax": 7500,
        "coolants": [{ "name": coolant, "mCode": code }],
    })
}

struct Posted {
    program: String,
    warnings: Vec<String>,
}

fn post_as(mch: &Value, stream: &str, control: Option<&str>, id: &ProgramId) -> Posted {
    let options = control.map_or(Value::Null, |c| json!({ "control": c }));
    let out = engine::run_program_with(&haas(), mch, stream, &options, id)
        .unwrap_or_else(|e| panic!("control {control:?}: {e}"));
    Posted { program: out.program, warnings: out.warnings.iter().map(|w| w.to_string()).collect() }
}

fn post(mch: &Value, stream: &str, control: Option<&str>) -> Posted {
    post_as(mch, stream, control, &ProgramId::default())
}

/// The blocks of `program` that are exactly `word`.
fn count_blocks(program: &str, word: &str) -> usize {
    program.lines().filter(|l| l.trim() == word).count()
}

fn clean(p: &Posted, what: &str) {
    assert!(p.warnings.is_empty(), "{what}: {:?}\n{}", p.warnings, p.program);
}

#[test]
fn ngc_is_the_default_and_its_output_does_not_change() {
    let mch = bench("Flood", "M8");
    let stream = section("Edge", 1, "PARAM Smoothing 0.010000\n");
    let unstated = post(&mch, &stream, None);
    let ngc = post(&mch, &stream, Some("ngc"));
    clean(&unstated, "default");
    clean(&ngc, "ngc");
    assert_eq!(unstated.program, ngc.program, "ngc is the default");
    let second = ngc.program.lines().nth(1).unwrap_or("");
    assert!(second.starts_with('('), "NGC writes no O word for an unnumbered document: {second}");
    assert!(ngc.program.contains("G187 P1 E0.01"), "NGC writes G187 P E:\n{}", ngc.program);
    assert!(!ngc.program.contains("CLASSIC"), "{}", ngc.program);
}

#[test]
fn classic_always_writes_the_program_number() {
    let mch = bench("Flood", "M8");
    let stream = section("Edge", 1, "");
    let unnumbered = post(&mch, &stream, Some("classic"));
    clean(&unnumbered, "classic, unnumbered");
    let mut lines = unnumbered.program.lines();
    assert_eq!(lines.next(), Some("%"));
    let second = lines.next().unwrap_or("");
    assert!(second.starts_with("O00001 ("), "classic names the program O00001 when the document states no number: {second}");

    let id = ProgramId { number: 1234, numbered: true, ..ProgramId::default() };
    let numbered = post_as(&mch, &stream, Some("classic"), &id);
    clean(&numbered, "classic, numbered");
    let second = numbered.program.lines().nth(1).unwrap_or("");
    assert!(second.starts_with("O01234 ("), "classic writes the document's number: {second}");
}

#[test]
fn classic_refuses_each_requested_smoothing_tolerance_by_operation() {
    let mch = bench("Flood", "M8");
    let stream = section("Rough", 1, "PARAM Smoothing 0.050000\n")
        + &section(
            "Finish",
            2,
            "PARAM Smoothing 0.010000\nPARAM SmoothingMode finish\n",
        );
    let ngc = post(&mch, &stream, None);
    clean(&ngc, "ngc");
    assert!(
        ngc.program.contains("G187 P1 E0.05") && ngc.program.contains("G187 P3 E0.01"),
        "{}",
        ngc.program
    );

    let classic = post(&mch, &stream, Some("classic"));
    assert_eq!(
        classic.warnings.len(),
        2,
        "each operation must refuse its tolerance: {:?}",
        classic.warnings
    );
    for (operation, tolerance) in [("Rough", "0.05"), ("Finish", "0.01")] {
        assert!(
            classic.warnings.iter().any(|warning| {
                warning.contains(&format!("operation {operation}:"))
                    && warning.contains(&format!("smoothing tolerance {tolerance}"))
                    && warning.contains("cannot be enforced")
                    && warning.contains("classic Haas control")
            }),
            "missing counted refusal for {operation}: {:?}",
            classic.warnings
        );
    }
    assert!(
        !classic
            .program
            .lines()
            .any(|line| line.trim_start().starts_with("G187")),
        "{}",
        classic.program
    );

    for params in ["", "PARAM Smoothing 0.000000\n"] {
        let plain = post(&mch, &section("Edge", 1, params), Some("classic"));
        clean(&plain, "no positive tolerance");
        assert!(!plain.program.contains("G187"), "{}", plain.program);
    }
}

#[test]
fn classic_refuses_the_coolant_codes_of_the_ngc_manual_by_name() {
    for (name, code, ask, off) in [
        ("Mist", "M7", "mist", "M9"),
        ("Flood", "M07", "flood", "M9"),
        ("Air-blast", "M73", "air", "M74"),
    ] {
        let mch = bench(name, code);
        let stream = section("Edge", 1, &format!("PARAM Coolant {ask}\n"));
        let ngc = post(&mch, &stream, None);
        clean(&ngc, code);
        assert_eq!(count_blocks(&ngc.program, code), 1, "NGC starts {code}:\n{}", ngc.program);
        assert_eq!(count_blocks(&ngc.program, off), 1, "NGC stops {code} with {off}:\n{}", ngc.program);

        let classic = post(&mch, &stream, Some("classic"));
        assert_eq!(classic.warnings.len(), 1, "{code}: one refusal: {:?}", classic.warnings);
        let w = &classic.warnings[0];
        assert!(w.contains("operation Edge") && w.contains(code) && w.contains("classic"), "the refusal names the operation, the code and the control: {w}");
        assert_eq!(count_blocks(&classic.program, code), 0, "classic never writes {code}:\n{}", classic.program);
        assert_eq!(count_blocks(&classic.program, "M74"), 0, "classic never writes M74:\n{}", classic.program);
    }
}

#[test]
fn classic_keeps_the_coolant_codes_that_the_classic_manual_lists() {
    for (name, code, ask, off) in [
        ("Flood", "M8", "flood", "M9"),
        ("Through-spindle", "M88", "through-tool", "M89"),
        ("Air", "M83", "air", "M84"),
    ] {
        let mch = bench(name, code);
        let stream = section("Edge", 1, &format!("PARAM Coolant {ask}\n"));
        let classic = post(&mch, &stream, Some("classic"));
        clean(&classic, code);
        assert_eq!(count_blocks(&classic.program, code), 1, "classic starts {code}:\n{}", classic.program);
        assert_eq!(count_blocks(&classic.program, off), 1, "classic stops {code} with {off}:\n{}", classic.program);
    }
}

#[test]
fn an_unknown_control_is_refused_by_name() {
    let err = match engine::run_with(&haas(), &Value::Null, &section("Edge", 1, ""), &json!({ "control": "fanuc" })) {
        Ok(out) => panic!("an unknown control must not post:\n{}", out.program),
        Err(e) => e.to_string(),
    };
    assert!(err.contains("control") && err.contains("fanuc"), "{err}");
}

/// One classic 3-axis program, byte for byte: two tools and flood coolant,
/// with no smoothing request, for a document with no number.
#[test]
fn classic_program_matches_its_golden() {
    let mch = bench("Flood", "M8");
    let stream = section("Rough", 1, "") + &section("Finish", 2, "");
    let classic = post(&mch, &stream, Some("classic"));
    clean(&classic, "classic golden");
    let path = repo("crates/post/tests/golden/haas_classic/contour.nc");
    if std::env::var_os("WRITE_GOLDEN").is_some() {
        std::fs::write(&path, &classic.program).expect("write golden");
    }
    let want = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    assert_eq!(classic.program, want);
}

/// Both the mounted machine and the raw file select Classic without an override.
#[test]
fn the_shipped_classic_machine_posts_a_classic_program() {
    let p = repo("assets/machines/haas-vf7-classic.mch");
    let text = std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{}: {e}", p.display()));
    let raw: Value = serde_json::from_str(&text).expect("strict JSON");
    let mounted = machine::mirror(&parse_mch(&text).expect("shipped machine parses"));
    let script = haas();
    let schema = options::declared_options(&script).expect("Haas option schema");
    let defaults = options::merge_post_options(&schema, &Value::Null, &Default::default())
        .expect("resolve the defaults without a user override");
    for mch in [&mounted, &raw] {
        let plain = post(mch, &section("Edge", 1, ""), None);
        clean(&plain, "shipped classic machine");
        assert_eq!(plain.program.lines().nth(1), Some("O00001 (HAAS VF-7 CLASSIC)"));
        assert_eq!(count_blocks(&plain.program, "M8"), 1, "{}", plain.program);

        let finish = section(
            "Finish",
            1,
            "PARAM Smoothing 0.010000\nPARAM SmoothingMode finish\n",
        );
        for opts in [&Value::Null, &defaults] {
            let smoothed = engine::run_program_with(&script, mch, &finish, opts, &ProgramId::default())
                .expect("post with no user override");
            assert_eq!(smoothed.warnings.len(), 1, "{:?}", smoothed.warnings);
            assert!(
                smoothed.warnings[0].to_string().contains("operation Finish: smoothing tolerance 0.01"),
                "{:?}",
                smoothed.warnings
            );
            assert!(!smoothed.program.contains("G187"), "{}", smoothed.program);
        }

        let ngc = post(mch, &finish, Some("ngc"));
        clean(&ngc, "explicit NGC override");
        assert!(ngc.program.contains("G187 P3 E0.01"), "{}", ngc.program);
    }
}

#[test]
fn an_unknown_machine_haas_control_is_refused_by_name() {
    let bad_control = json!({ "controller": { "haas_control": "unknown" } });
    let err = parse_mch(&bad_control.to_string()).expect_err("machine reader must refuse a typo");
    assert!(err.contains("controller.haas_control") && err.contains("unknown"), "{err}");
    let err = engine::run_with(&haas(), &bad_control, &section("Edge", 1, ""), &Value::Null)
        .expect_err("static machine input must also refuse a typo");
    let err = err.to_string();
    assert!(err.contains("controller.haas_control") && err.contains("unknown"), "{err}");
}
