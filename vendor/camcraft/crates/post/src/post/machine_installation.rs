//! The machine and post views of installation facts, from Camcraft's .mch design (#3181).

use crate::machine::{self, Machine, installation};
use serde_json::{Map, Value, json};
use std::borrow::Cow;

/// File-form input through the public engine receives the same typed facts, limits and axis
/// inventory as the app and standalone CLI, which normally supply the static machine mirror.
pub(super) fn checked_input(m: &Value) -> Result<Cow<'_, Value>, String> {
    let has_facts = installation::FACT_KEYS
        .iter()
        .any(|key| m.pointer(key).is_some_and(|v| !v.is_null()));
    if has_facts {
        if m.pointer("/kinematics/default/parts").is_some() {
            return Ok(Cow::Owned(super::machine::mirror(&machine::parse_mch(
                &m.to_string(),
            )?)));
        }
        installation::identity(m)?;
        installation::haas_control(m)?;
        installation::tool_change(m)?;
        installation::manual_change_verified(m)?;
        installation::max_tool_number(m)?;
        installation::work_offset_max(m)?;
        installation::d_number(m)?;
    }
    Ok(Cow::Borrowed(m))
}

pub(super) fn mirror(m: &Machine, out: &mut Map<String, Value>) {
    if let Some(id) = &m.controller_identity {
        out.entry("controller").or_insert_with(|| json!({}))["identity"] = json!(id);
        out.insert("kind".into(), json!(machine::kind(Some(m)).word()));
        // The legacy static motion tree carries XYZ only. Retain additional named linear
        // axes so a post requiring exactly three can detect them.
        let extra: Vec<_> = m
            .axes
            .iter()
            .filter(|a| !a.rotary)
            .map(|a| a.name.as_str())
            .filter(|n| !matches!(*n, "X" | "Y" | "Z"))
            .collect();
        if !extra.is_empty() {
            out.insert("additionalLinearAxes".into(), json!(extra));
        }
    }
    if let Some(mode) = m.tool_change {
        out.entry("tooling").or_insert_with(|| json!({}))["tool_change"] = json!(mode);
    }
    if let Some(v) = m.manual_change_verified {
        out.entry("tooling").or_insert_with(|| json!({}))["manual_change_verified"] = json!(v);
    }
    if let Some(n) = m.max_tool_number {
        out.entry("tooling").or_insert_with(|| json!({}))["max_tool_number"] = json!(n);
    }
    if let Some(control) = m.haas_control {
        out.entry("controller").or_insert_with(|| json!({}))["haas_control"] = json!(control);
    }
    if let Some(n) = m.work_offset_max {
        out.entry("controller").or_insert_with(|| json!({}))["work_offset_max"] = json!(n);
    }
    if let Some(rule) = m.d_number {
        out.entry("tooling").or_insert_with(|| json!({}))["d_number"] = json!(rule.word());
    }
    // #4292: the stated spindle direction output; absent when unstated.
    if let Some(b) = m.spindle_direction_output {
        out.entry("spindle").or_insert_with(|| json!({}))["direction_output"] = json!(b);
    }
}

/// The stated spindle direction output (#4292): the mirror's key, or -
/// through the raw door - the file form's head spindle, read by the
/// app's own parser. A raw file that the parser refuses states none.
fn spindle_direction_output(m: &Value) -> Option<bool> {
    if let Some(v) = m.pointer("/spindle/direction_output") {
        return v.as_bool();
    }
    if m.pointer("/kinematics/default/parts").is_some() {
        return machine::parse_mch(&m.to_string()).ok()?.spindle_direction_output;
    }
    None
}

pub(super) fn script_props(m: &Value, props: &mut Value) {
    if let Some(id) = m.pointer("/controller/identity").filter(|v| !v.is_null()) {
        props["controllerIdentity"] = id.clone();
        // #4095: the HEIDENHAIN dialect of the stated control, or the refusal by name.
        props["heidenhainDialect"] = super::heidenhain_dialect::script_value(id);
        let mut axes: Vec<_> = m
            .pointer("/kinematics/static/axes")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .map(|a| a.get("letter").and_then(Value::as_str))
            .collect();
        if let Some(extra) = m.get("additionalLinearAxes").and_then(Value::as_array) {
            // A malformed extra entry cannot supply a missing XYZ axis.
            axes.extend(
                extra
                    .iter()
                    .map(|v| v.as_str().filter(|s| !matches!(*s, "X" | "Y" | "Z"))),
            );
        }
        props["linearAxes"] = json!(axes);
    }
    if let Some(control) = m.pointer("/controller/haas_control").filter(|v| !v.is_null()) {
        props["haasControl"] = control.clone();
    }
    if let Some(mode) = m.pointer("/tooling/tool_change").and_then(Value::as_str) {
        props["toolChangeMode"] = json!(mode);
    }
    // #5258: the stated installation facts of a manual change, typed (both
    // keys, both booleans) or absent. The loader refuses a malformed value.
    if let Ok(Some(v)) = installation::manual_change_verified(m) {
        props["manualChangeVerified"] = json!(v);
    }
    if let Some(tol) = m
        .pointer("/controller/arc_tolerance")
        .and_then(Value::as_f64)
        .or_else(|| m.pointer("/controller/arcTolerance").and_then(Value::as_f64))
        .or_else(|| m.get("arc_tolerance").and_then(Value::as_f64))
        .or_else(|| m.get("arcTolerance").and_then(Value::as_f64))
    {
        props["arcTolerance"] = json!(tol);
    }
    // #4087: absent when unstated; the posts keep their own limit then.
    if let Some(n) = m.pointer("/tooling/max_tool_number").and_then(Value::as_u64) {
        props["toolNumberMax"] = json!(n);
    }
    // #4292: true only when the file STATES a spindle direction output.
    // Unstated and `false` read the same: the Grbl 1.1 post writes no M4.
    props["spindleDirectionOutput"] = json!(spindle_direction_output(m) == Some(true));
    // #4143: the stated D rule ("first-edge" / "tool-number"); absent when unstated.
    if let Some(rule) = m.pointer("/tooling/d_number").and_then(Value::as_str) {
        props["dNumber"] = json!(rule);
    }
}
