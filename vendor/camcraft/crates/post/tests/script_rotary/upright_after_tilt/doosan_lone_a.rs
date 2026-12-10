//! #3541: the Doosan DNM post's upright return for a machine with one
//! rotary axis A (`assets/machines/doosan-dnm.mch`). A turning A is
//! unclamped (`M11`), returned (`G00 A0.`), and clamped (`M10`) in three
//! separate consecutive blocks before any tool change or X/Y traverse,
//! for both normal (`[1, 0, 0]`) and reversed (`[-1, 0, 0]`) A axes.
//!
//! Provenance: DN Solutions DNM manual (M10/M11 rotary brake), RS-274
//! modal rotary words, and our own `doosan-dnm.mch` / `doosan-dnm.cps`.
//!
//! Gate map: covers assets/posts/doosan-dnm.cps (`uprightAfterTilt`,
//! `rotariesToZero`, `reversedLoneXRotary`), assets/machines/doosan-dnm.mch.

use super::{dump_of, is_motion, read, upright_path, word, Toolpath};
use camcraft_post::machine::parse_mch;
use camcraft_post::post::{self, cnc, engine};
use serde_json::{json, Value};

const POST: &str = "assets/posts/doosan-dnm.cps";
const MCH: &str = "assets/machines/doosan-dnm.mch";

fn rotary_part(v: &mut Value) -> Option<&mut Value> {
    if v.get("type").and_then(Value::as_str) == Some("rotary") {
        return Some(v);
    }
    match v {
        Value::Array(arr) => arr.iter_mut().find_map(rotary_part),
        Value::Object(_) => v.get_mut("parts").and_then(rotary_part),
        _ => None,
    }
}

/// Build the mirrored `doosan-dnm.mch` machine. When `rtcp` is `Some(false)`,
/// configures 4-axis indexing mode with the stated A direction and sign convention.
fn doosan_lone_a_machine(rtcp: Option<bool>, direction: f64, conv: Option<&str>) -> Value {
    let mut raw: Value = serde_json::from_str(&read(MCH)).expect("doosan-dnm.mch parses as json");
    let rot = rotary_part(&mut raw["kinematics"]["default"]["parts"]).expect("A rotary in doosan-dnm.mch");
    assert_eq!(rot["name"], json!("A"));
    rot["axis"] = json!([direction, 0.0, 0.0]);
    if let Some(c) = conv {
        raw["kinematics"]["default"]["sign_convention"] = json!(c);
    }
    if let Some(r) = rtcp {
        raw["controller"]["rtcp"] = json!(r);
    }
    let m = parse_mch(&raw.to_string()).expect("doosan machine parses");
    post::machine::mirror(&m)
}

/// An indexed 30-degree A-axis path (+30 deg about X).
fn tilted_a_path() -> Toolpath {
    let (s, c) = (30f64.to_radians().sin(), 30f64.to_radians().cos());
    let lean = [0.0, -s, c];
    Toolpath::new(upright_path().moves.iter().map(|m| m.with_axis(lean)).collect())
}

fn post_tilted_then_upright(mch: &Value, second_tool: u32, retract: &str) -> engine::PostOutput {
    let mut records = dump_of(&tilted_a_path(), "LeanA1", 1);
    records.extend(dump_of(&upright_path(), "Flat2", second_tool));
    let opts = json!({ "rotaryBrake": true, "safeRetract": retract });
    engine::run_with(&read(POST), mch, &cnc::serialize(&records), &opts)
        .unwrap_or_else(|e| panic!("doosan-dnm posts: {e}"))
}

/// Assert `LeanA1` posts the expected `A` angle and `Flat2` retracts, then
/// emits `M11`, `G00 A0.`, `M10` as three consecutive blocks in order
/// before any tool change, X/Y traverse, or cut.
fn assert_lone_a_return_order(
    out: &engine::PostOutput,
    expected_lean_a: f64,
    second_tool: u32,
    retract: &str,
    case: &str,
) {
    let prog = &out.program;
    assert!(out.warnings.is_empty(), "{case}: no warnings: {:?}\n{prog}", out.warnings);
    let lines: Vec<&str> = prog.lines().collect();
    let start = lines
        .iter()
        .position(|l| l.contains("Flat2"))
        .unwrap_or_else(|| panic!("{case}: Flat2 section opens:\n{prog}"));

    assert!(
        lines[..start]
            .iter()
            .any(|l| word(l, 'A').is_some_and(|v| (v - expected_lean_a).abs() < 1e-9)),
        "{case}: LeanA1 posts A{expected_lean_a}:\n{prog}"
    );

    let rest = &lines[start..];
    let cut = rest
        .iter()
        .position(|l| l.split_whitespace().any(|w| w == "G01" || w == "G1"))
        .unwrap_or_else(|| panic!("{case}: Flat2 cuts:\n{prog}"));

    let zero = rest[..cut]
        .iter()
        .position(|l| l.trim() == "G00 A0.")
        .unwrap_or_else(|| panic!("{case}: Flat2 commands `G00 A0.` before cut:\n{prog}"));
    assert!(zero >= 1 && zero + 1 < cut, "{case}: `G00 A0.` has room for M11/M10:\n{prog}");
    assert_eq!(rest[zero - 1].trim(), "M11", "{case}: `M11` immediately precedes `G00 A0.`:\n{prog}");
    assert_eq!(rest[zero + 1].trim(), "M10", "{case}: `M10` immediately follows `G00 A0.`:\n{prog}");

    let unclamp = zero - 1;
    let clamp = zero + 1;
    assert!(
        rest[..unclamp].iter().any(|l| l.contains(retract)),
        "{case}: tool retracts ({retract}) before M11:\n{prog}"
    );

    if second_tool != 1 {
        let m6 = rest[..cut]
            .iter()
            .position(|l| l.contains(&format!("T{second_tool:02}")) && l.contains("M6"))
            .unwrap_or_else(|| panic!("{case}: tool change T{second_tool:02} M6:\n{prog}"));
        assert!(clamp < m6, "{case}: `M10` precedes tool change:\n{prog}");
    }

    let traverse = rest[..cut]
        .iter()
        .position(|l| is_motion(l) && (word(l, 'X').is_some() || word(l, 'Y').is_some()))
        .unwrap_or_else(|| panic!("{case}: Flat2 traverses X/Y:\n{prog}"));
    assert!(clamp < traverse, "{case}: `M10` precedes first X/Y traverse:\n{prog}");
}

#[test]
fn doosan_lone_a_unclamps_returns_and_clamps_after_tilted_section() {
    let mch = doosan_lone_a_machine(None, 1.0, None);
    for tool in [1, 2] {
        for retract in ["G28", "G53"] {
            let out = post_tilted_then_upright(&mch, tool, retract);
            assert_lone_a_return_order(&out, 30.0, tool, retract, &format!("default tool={tool} {retract}"));
        }
    }
}

#[test]
fn doosan_non_rtcp_lone_a_returns_in_order_for_normal_and_reversed_axis() {
    for (dir, conv, expected_a) in [
        (1.0, "tool_rh", 30.0),
        (1.0, "table_rh", -30.0),
        (-1.0, "tool_rh", -30.0),
        (-1.0, "table_rh", 30.0),
    ] {
        let mch = doosan_lone_a_machine(Some(false), dir, Some(conv));
        for tool in [1, 2] {
            for retract in ["G28", "G53"] {
                let out = post_tilted_then_upright(&mch, tool, retract);
                assert_lone_a_return_order(
                    &out,
                    expected_a,
                    tool,
                    retract,
                    &format!("dir={dir} {conv} tool={tool} {retract}"),
                );
            }
        }
    }
}
