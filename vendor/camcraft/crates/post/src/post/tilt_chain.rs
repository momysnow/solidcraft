//! The joint angles of a two-rotary tilt chain (#4417), in the prelude
//! every post script sees: `chainAngles(p, cutting)` turns the stream's
//! pose letters into the angles that the machine's A and B rotaries hold
//! for the nest order of the machine file.
//!
//! Provenance: a thin host call into `machine::tilt_chain` (the product
//! of rotations along a serial chain, J. J. Craig, "Introduction to
//! Robotics", ch. 2-4, and our `cl::pose` law). The rule is implemented
//! once, in Rust: the post and the machine check call the same
//! [`Chain::solve`] with the same held state, so the check judges the
//! joint solution that the post writes.

use crate::machine::tilt_chain::Chain;
use boa_engine::{Context, JsResult, JsString, JsValue};
use serde_json::{json, Value};

/// The name of the host call in the prelude.
pub const HOST_CALL: &str = "__tiltJoints";

/// Appended to [`super::js::PRELUDE`]. The held state lives here; the
/// engine sets it back to null at each SECTION, as the machine check
/// starts each toolpath with nothing held.
pub const TILT_CHAIN_JS: &str = r#"
var _tiltHeld = null;   // [A, B] of the last leaning pose of this section (#4417)
var tiltChainWhy = "";  // the refusal of the last chainAngles that returned null
function _tiltNum(v) { return v !== null && v !== undefined && isFinite(v) ? Number(v) : 0; }
// The joint angles {A, B, C} that the machine's rotaries hold for the
// pose letters of `p`, or null (the reason in tiltChainWhy). Throws for
// a word outside the travel of a tilt rotary and for a cut with no
// continuous joint branch: a counted warning would still let the
// standalone CLI write the program.
function chainAngles(p, cutting) {
  var rs = (typeof machine !== "undefined" && machine && machine.rotaries) || [];
  var ask = { rotaries: rs, letters: [_tiltNum(p.A), _tiltNum(p.B), _tiltNum(p.C)], held: _tiltHeld, cut: cutting === true };
  var r = JSON.parse(String(__tiltJoints(JSON.stringify(ask))));
  if (r.refused) { tiltChainWhy = r.refused; return null; }
  if (r.travel) throw new Error(r.travel);
  if (r.broken) throw new Error(r.broken);
  _tiltHeld = r.held;
  if (r.letters) return { A: p.A, B: p.B, C: p.C };
  return { A: r.joints[0], B: r.joints[1], C: p.C };
}
"#;

/// The answer to one `__tiltJoints` ask (a JSON text):
/// `{rotaries, letters: [A, B, C], held: [A, B] | null, cut}`.
fn answer(ask: &str) -> Value {
    let Ok(ask) = serde_json::from_str::<Value>(ask) else {
        return json!({ "refused": "tilted move - the tilt chain ask is not readable" });
    };
    let chain = Chain::from_rotaries(ask.get("rotaries").unwrap_or(&Value::Null));
    let angle = |v: Option<&Value>| v.and_then(Value::as_f64).unwrap_or(f64::NAN);
    let l = ask.get("letters");
    let letters = [0, 1, 2].map(|k| angle(l.and_then(|l| l.get(k))));
    let held = ask.get("held").and_then(Value::as_array).and_then(|h| {
        let (a, b) = (h.first()?.as_f64()?, h.get(1)?.as_f64()?);
        (a.is_finite() && b.is_finite()).then_some([a, b])
    });
    let cut = ask.get("cut").and_then(Value::as_bool).unwrap_or(false);
    match chain.solve(letters, held, cut) {
        Err(why) => json!({ "refused": why }),
        Ok(step) => json!({
            "joints": step.joints,
            "letters": step.letters,
            "held": step.held,
            "travel": chain.travel_refusal(step.joints),
            "broken": step.broken,
        }),
    }
}

/// The host function behind [`HOST_CALL`]: one JSON text in, one out.
///
/// # Errors
/// Only when the argument cannot be read as a string.
pub(super) fn host_call(_this: &JsValue, args: &[JsValue], ctx: &mut Context) -> JsResult<JsValue> {
    let ask = match args.first() {
        Some(v) => v.to_string(ctx)?.to_std_string_escaped(),
        None => String::new(),
    };
    Ok(JsValue::from(JsString::from(answer(&ask).to_string().as_str())))
}
