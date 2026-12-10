//! Provenance: original #4290 pins for the opt-in modes of the RichAuto DSP A11
//! post: the `Read G54` work offsets (RS-274 / ISO 6983 G54 to G59), the manual
//! bit change on a `Read T` pendant, and the engine's manual tool change law
//! (#4085). The facts about the pendant settings come from the A11 audit (#4130).
use super::*;
use camcraft_post::post::options::OptionKind;

/// A router whose machine file states a manual tool change in `mode`.
fn manual_machine(mode: &str) -> Value {
    json!({
        "name": "Shop Router",
        "model": "RichAuto A11",
        "spindleMax": 24000,
        "coolants": [],
        "tooling": { "tool_change": mode }
    })
}

fn run_on(machine: &Value, stream: &str, options: &Value) -> Result<engine::PostOutput, PostError> {
    engine::run_with(&read("assets/posts/richauto.cps"), machine, stream, options)
}

fn two_tools() -> String {
    format!("{}{}", program(CUT), program(CUT).replace("TOOL 1 ROUTER", "TOOL 2 VBIT"))
}

fn offset(n: u32) -> String {
    program(CUT).replace("WorkOffset 1", &format!("WorkOffset {n}"))
}

fn warned(out: &engine::PostOutput, words: &[&str]) {
    let all = out.warnings.join(" ");
    for word in words {
        assert!(all.contains(word), "expected {word}: {:?}", out.warnings);
    }
}

#[test]
fn the_two_modes_are_declared_options_that_default_to_off() {
    let schema = declared_options(&read("assets/posts/richauto.cps")).expect("declaredOptions parses");
    for key in ["ReadG54", "ReadT"] {
        let option = schema.iter().find(|o| o.key == key).unwrap_or_else(|| panic!("{key} is declared"));
        assert!(matches!(option.kind, OptionKind::Boolean), "{key}");
        assert_eq!(option.default, OptionValue::Bool(false), "{key}");
    }
    let base = run(&program(CUT), &Value::Null);
    let off = run(&program(CUT), &json!({"ReadG54": false, "ReadT": false}));
    clean(&off);
    assert_eq!(off.program, base.program, "an option that is off changes nothing");
}

#[test]
fn read_g54_writes_the_offset_word_before_the_spindle_start() {
    for (n, word) in [(1, "G54"), (2, "G55"), (6, "G59")] {
        let out = run(&offset(n), &json!({"ReadG54": true}));
        clean(&out);
        let b = bodies(&out.program);
        let at = b.iter().position(|l| *l == word).unwrap_or_else(|| panic!("no {word} block: {}", out.program));
        let spin = b.iter().position(|l| *l == "M03S8000").expect("spindle start");
        assert!(at < spin, "{word} comes before the spindle start: {}", out.program);
        assert_eq!(b.iter().filter(|l| l.starts_with("G5")).count(), 1, "{}", out.program);
        assert!(out.program.contains("(WORK ORIGIN: G54-G59 - PENDANT SET TO READ G54)"), "{}", out.program);
        assert!(!out.program.contains("NO G54"), "{}", out.program);
    }
}

#[test]
fn read_g54_writes_a_changed_offset_only_and_matches_its_golden() {
    let stream = format!("{}{}{}", offset(2), offset(2), offset(3));
    let out = run(&stream, &json!({"ReadG54": true}));
    clean(&out);
    let words: Vec<&str> = bodies(&out.program).into_iter().filter(|l| l.starts_with("G5")).collect();
    assert_eq!(words, ["G55", "G56"], "{}", out.program);
    recorded::compare("richauto.cps", "read_g54", "nc", &out.program);
}

#[test]
fn offsets_2_to_6_without_the_option_are_refused_and_name_the_option() {
    for n in [2, 6] {
        let out = run(&offset(n), &Value::Null);
        warned(&out, &[&format!("work offset {n}"), "ReadG54", "Read G54"]);
        let blocks = bodies(&out.program);
        assert!(!blocks.iter().any(|l| l.starts_with("G5")), "no offset word without the option: {}", out.program);
    }
    // Offset 7 is past G59: the engine refuses it with or without the option.
    for options in [Value::Null, json!({"ReadG54": true})] {
        let out = run(&offset(7), &options);
        warned(&out, &["work offset 7", "1-6"]);
    }
}

#[test]
fn a_bad_mode_option_is_refused_by_name() {
    for key in ["ReadG54", "ReadT"] {
        for value in [json!("yes"), json!(1)] {
            let out = run(&program(CUT), &json!({ key: value }));
            warned(&out, &[key, "true or false"]);
        }
    }
}

#[test]
fn a_manual_change_machine_posts_a_one_tool_program_unchanged() {
    let base = run(&program(CUT), &Value::Null);
    for options in [Value::Null, json!({"ReadT": true})] {
        let out = run_on(&manual_machine("manual"), &program(CUT), &options)
            .unwrap_or_else(|e| panic!("a manual machine posts one tool: {e}"));
        clean(&out);
        assert_eq!(out.program, base.program, "one tool writes no change and no stop");
    }
}

#[test]
fn read_t_on_a_manual_machine_writes_the_stop_and_the_z_measure_note() {
    let out = run_on(&manual_machine("manual"), &two_tools(), &json!({"ReadT": true})).expect("posts");
    clean(&out);
    let b = bodies(&out.program);
    let stop = b.iter().position(|l| *l == "T2M06").unwrap_or_else(|| panic!("no T2M06 stop: {}", out.program));
    assert_eq!(b.iter().filter(|l| l.contains("M06")).count(), 1, "the first tool writes no change: {}", out.program);
    // Before the stop: the retract, the spindle stop and the notes.
    let before = &b[..stop];
    let off = before.iter().rposition(|l| *l == "M05").expect("spindle stop before the change");
    assert_eq!(before[off - 1], "G00Z10.000", "{}", out.program);
    assert!(!before[off..].iter().any(|l| l.starts_with("G") || l.starts_with("M03")), "{}", out.program);
    for note in [
        "(TOOL CHANGE: T2 VBIT)",
        "(PENDANT SET TO READ T - THE CONTROL STOPS HERE)",
        "(CHANGE THE BIT - THEN MEASURE Z AGAIN)",
    ] {
        assert!(before[off..].contains(&note), "missing {note}: {}", out.program);
    }
    // After the stop: the spindle start, then Z clearance before the first XY.
    let after = &b[stop + 1..];
    let spin = after.iter().position(|l| *l == "M03S8000").expect("spindle start after the change");
    assert_eq!(after[spin + 1], "G00Z10.000", "Z is stated again after the measure: {}", out.program);
    assert!(!after[..spin].iter().any(|l| l.contains('X') && !l.starts_with('(')), "{}", out.program);
    recorded::compare("richauto.cps", "manual_change", "nc", &out.program);
}

#[test]
fn a_repeated_tool_number_writes_no_stop() {
    let stream = format!("{}{}", program(CUT), program(CUT));
    let out = run_on(&manual_machine("manual"), &stream, &json!({"ReadT": true})).expect("posts");
    clean(&out);
    assert!(!out.program.contains("M06"), "{}", out.program);
}

#[test]
fn a_legacy_stream_refuses_each_different_tool_after_motion() {
    let first = program(CUT).replace("ENDSECTION\n", "").replace("SECTION\n", "");
    for (tools, next) in [("TOOL 2 VBIT\n", 2), ("TOOL 1 ROUTER\nTOOL 3 BALL\n", 3)] {
        let stream = format!("{first}{tools}Rapid X 20000 Y 0 Z 10000\nPlunge X 20000 Y 0 Z 0 F 300000\n");
        let out = run_on(&manual_machine("manual"), &stream, &json!({"ReadT": true})).expect("runs");
        warned(&out, &[&format!("tool change from T1 to T{next}"), "ENDSECTION"]);
        assert!(!out.program.contains("X20.000"), "second path must not run: {}", out.program);
        assert!(!out.program.contains("M06"), "refused tool must not run: {}", out.program);
    }
}

#[test]
fn a_legacy_stream_accepts_the_first_and_repeated_tool_without_a_stop() {
    let first = program(CUT).replace("ENDSECTION\n", "").replace("SECTION\n", "");
    let stream = format!("{first}TOOL 1 ROUTER\nRapid X 20000 Y 0 Z 10000\nPlunge X 20000 Y 0 Z 0 F 300000\n");
    let out = run_on(&manual_machine("manual"), &stream, &json!({"ReadT": true})).expect("posts");
    clean(&out);
    assert!(out.program.contains("X20.000"), "second path must run: {}", out.program);
    assert!(!out.program.contains("M06"), "first and repeated tool need no stop: {}", out.program);
}

#[test]
fn a_new_section_is_refused_while_the_previous_body_is_at_cutting_depth() {
    let cut = "Rapid X 10000 Y 0 Z 5000\nPlunge X 10000 Y 0 Z 0 F 300000\n";
    for header in [HEADER.to_owned(), HEADER.replace("SECTION\n", "")] {
        for tool in ["TOOL 1 ROUTER", "TOOL 2 VBIT"] {
            let stream = format!("{header}{cut}SECTION\n{tool}\nRapid X 20000 Y 0 Z 5000\nPlunge X 20000 Y 0 Z 0 F 300000\nENDSECTION\n");
            let out = run_on(&manual_machine("manual"), &stream, &json!({"ReadT": true})).expect("runs");
            warned(&out, &["SECTION inside an active section", "ENDSECTION"]);
            assert!(out.program.contains("G1Z0.000F300.0"), "the first cut reaches depth: {}", out.program);
            assert!(!out.program.contains("X20.000"), "second path must not run: {}", out.program);
            assert!(!out.program.contains("M06"), "no tool change at cutting depth: {}", out.program);
        }
    }
}

#[test]
fn a_work_offset_change_is_refused_during_each_active_body() {
    let cut = "Rapid X 10000 Y 0 Z 5000\nPlunge X 10000 Y 0 Z 0 F 300000\n";
    for header in [HEADER.to_owned(), HEADER.replace("SECTION\n", "")] {
        for options in [Value::Null, json!({"ReadG54": true})] {
            for next in [2, 6] {
                let stream = format!("{header}{cut}PARAM WorkOffset {next}\nRapid X 20000 Y 0 Z 5000\nPlunge X 20000 Y 0 Z 0 F 300000\nENDSECTION\n");
                let out = run(&stream, &options);
                warned(&out, &[&format!("work offset change from 1 to {next}"), "ENDSECTION"]);
                assert!(out.program.contains("G1Z0.000F300.0"), "the first cut reaches depth: {}", out.program);
                assert!(!out.program.contains("X20.000"), "second path must not run: {}", out.program);
                assert!(!bodies(&out.program).iter().any(|b| matches!(*b, "G55" | "G59")), "refused offset must not run: {}", out.program);
            }
        }
    }
}

#[test]
fn a_repeated_work_offset_keeps_the_active_body() {
    let first = program(CUT).replace("ENDSECTION\n", "").replace("SECTION\n", "");
    for options in [Value::Null, json!({"ReadG54": true})] {
        let stream = format!("{first}PARAM WorkOffset G54\nRapid X 20000 Y 0 Z 10000\nPlunge X 20000 Y 0 Z 0 F 300000\n");
        let out = run(&stream, &options);
        clean(&out);
        assert!(out.program.contains("X20.000"), "same offset keeps the body: {}", out.program);
        let expected = usize::from(options["ReadG54"] == true);
        assert_eq!(bodies(&out.program).iter().filter(|b| **b == "G54").count(), expected, "{}", out.program);
    }
}

#[test]
fn a_second_tool_is_refused_unless_the_machine_and_the_option_agree() {
    // Machine manual, option off: the single-tool refusal, with the way out.
    let out = run_on(&manual_machine("manual"), &two_tools(), &Value::Null).expect("runs");
    warned(&out, &["single-tool", "tool change from T1 to T2", "ReadT"]);
    assert!(!out.program.contains("M06"), "{}", out.program);
    // Option on, no manual machine: refused, and the machine fact is named.
    for machine in [json!({"model": "RichAuto A11", "spindleMax": 24000, "coolants": []}), manual_machine("changer")] {
        let out = run_on(&machine, &two_tools(), &json!({"ReadT": true})).expect("runs");
        warned(&out, &["tool change from T1 to T2", "tooling.tool_change", "manual"]);
        assert!(!out.program.contains("M06"), "{}", out.program);
    }
}

#[test]
fn a_retract_top_machine_is_refused_by_the_engine() {
    let err = run_on(&manual_machine("manual-retract-top"), &program(CUT), &json!({"ReadT": true}))
        .expect_err("the post declares the plain manual mode only");
    let why = err.to_string();
    assert!(matches!(err, PostError::Refused(_)), "{why}");
    assert!(why.contains("the RichAuto DSP A11 post handles only the manual tool change modes manual"), "{why}");
}
