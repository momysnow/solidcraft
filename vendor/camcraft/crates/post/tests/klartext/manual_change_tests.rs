//! #4114, #5258: the manual quill procedure of the Klartext post is safe only
//! where the machine file states `tooling.manual_change_verified` with both
//! flags true (the owners' decision on #4095 of 2026-12-02). A machine that
//! states neither, or only one, is refused, and the refusal names each missing
//! flag. The fixed machine model check is gone: another machine that states
//! both flags posts the Picomax 55 program.

use super::*;

const VERIFIED: &str = "tooling.manual_change_verified";

/// The Picomax file with `tooling.manual_change_verified` set to `flags`
/// (`None` removes it) and the machine model set to `model`.
fn installation(flags: Option<Value>, model: &str) -> String {
    let mut file: Value = serde_json::from_str(MCH).unwrap();
    let tooling = file["tooling"].as_object_mut().unwrap();
    match flags {
        Some(v) => tooling.insert("manual_change_verified".into(), v),
        None => tooling.remove("manual_change_verified"),
    };
    file["general"]["model"] = model.into();
    file.to_string()
}

#[test]
fn klartext_refuses_a_manual_change_machine_that_does_not_state_both_flags() {
    let both = [
        format!("{VERIFIED}.m92_is_change_position"),
        format!("{VERIFIED}.halts_on_m0"),
    ];
    let cases = [
        ("no field", None, vec![0, 1]),
        (
            "only M92",
            Some(serde_json::json!({"m92_is_change_position": true, "halts_on_m0": false})),
            vec![1],
        ),
        (
            "only M0",
            Some(serde_json::json!({"m92_is_change_position": false, "halts_on_m0": true})),
            vec![0],
        ),
    ];
    for (what, flags, missing) in cases {
        let mch = installation(flags, "Fehlmann Picomax 55 (iTNC 530)");
        let why = post(&mch, STREAM, &Value::Null).expect_err(what);
        assert!(
            why.contains("Heidenhain Klartext: the manual quill procedure needs the machine file to state"),
            "{what}: {why}"
        );
        // #5258: an older project copy of the machine is told how to recover.
        assert!(
            why.contains("load the machine again from the machine library or its .mch file"),
            "{what}: {why}"
        );
        for (i, flag) in both.iter().enumerate() {
            assert_eq!(why.contains(flag.as_str()), missing.contains(&i), "{what}: {flag}: {why}");
        }
    }
}

#[test]
fn klartext_posts_any_machine_that_states_both_flags_as_the_picomax() {
    let flags = serde_json::json!({"m92_is_change_position": true, "halts_on_m0": true});
    let picomax = post(MCH, STREAM, &Value::Null).expect("the Picomax posts");
    let other = installation(Some(flags), "Knee Mill (iTNC 530)");
    let nc = post(&other, STREAM, &Value::Null).expect("a verified machine posts");
    assert_eq!(
        nc,
        picomax.replace("Fehlmann Picomax 55 (iTNC 530)", "Knee Mill (iTNC 530)")
    );
}
