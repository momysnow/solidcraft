//! The `.mch` reader: JSON in, Machine out, with the file-form grammar
//! documented in `assets/machines/AGENTS.md`. Refusals name their
//! reason (Prime Directive); unstated numbers read `None`.
//!
//! Provenance: our own parser, specced from the observable shape of a
//! machine file and RS-274/ISO 6983 axis-lettering convention.

use super::def::Machine;

/// The number a machine field reads as, with the unstated-limit law:
/// absent, null, non-numeric, or exactly zero reads `None` for a
/// rate (a broken rate is checked at the point of use). A travel is
/// read by `stated_travel`: a stated range with `max <= min` is a
/// refusal that names the axis, never a silent `None` (#4681).
pub(super) fn rate(v: Option<&serde_json::Value>) -> Option<f64> {
    let x = v?.as_f64()?;
    if x.is_finite() && x > 0.0 {
        Some(x)
    } else {
        None
    }
}

/// Length-unit factor: a file declaring inches multiplies every
/// distance - and every distance-per-minute - by 25.4 on the way in,
/// so the whole checker stays mm-only.
pub(super) fn mm_factor(units: Option<&serde_json::Value>) -> Option<f64> {
    match units?.get("length")?.as_str()? {
        "inch" | "inches" => Some(25.4),
        _ => Some(1.0),
    }
}

/// Parse a `.mch` machine file. Malformed JSON refuses; a well-formed
/// file that describes nothing answers with an all-`None` Machine -
/// an empty machine checks nothing, which is the truth rather than a
/// silently stricter one. The holder library is the caller's (#828):
/// this door judges `tooling.default_holder` as a word only - the app's
/// reader passes its library through [`parse_mch_with`].
pub fn parse_mch(text: &str) -> Result<Machine, String> {
    parse_mch_with(text, None)
}

/// [`parse_mch`] with the caller's holder library (#828), so an unknown
/// default holder, or one off the stated mount, is refused by name.
pub fn parse_mch_with(text: &str, holders: Option<super::HolderLookup>) -> Result<Machine, String> {
    let v: serde_json::Value =
        serde_json::from_str(text).map_err(|e| format!("machine file: {e}"))?;
    if !v.is_object() {
        return Err("machine file: expected a machine object".to_owned());
    }

    super::installation::check_input_form(&v)?;
    let general = v.pointer("/general");
    let mut m = Machine {
        model: text_of(general.and_then(|g| g.get("model"))),
        vendor: text_of(general.and_then(|g| g.get("vendor"))),
        controller_identity: super::installation::identity(&v)?,
        haas_control: super::installation::haas_control(&v)?,
        tool_change: super::installation::tool_change(&v)?,
        manual_change_verified: super::installation::manual_change_verified(&v)?,
        max_tool_number: super::installation::max_tool_number(&v)?,
        work_offset_max: super::installation::work_offset_max(&v)?,
        d_number: super::installation::d_number(&v)?,
        ..Default::default()
    };

    // The declared kind (M3.3 C) and its per-kind door rules.
    let declared = super::kind::declared_kind(&v)?;
    m.kind = declared.as_ref().map(|(_, w)| w.clone());
    m.operator_side = super::operator_side::parse(&v)?; // #2632

    // #828: the spindle mount and the default holder, refused by name.
    let (mount, holder) = super::tooling::parse_tooling(&v, holders).map_err(|e| format!("machine file: {e}"))?;
    m.spindle_mount = mount;
    m.default_holder = holder;
    m.reserved_tools = super::reservations::parse(&v).map_err(|e| format!("machine file: {e}"))?;

    // #760: optional controller coordinate rotation capability (`G68` / `ROT`).
    m.coordinate_rotation = match v.pointer("/controller/coordinate_rotation") {
        None | Some(serde_json::Value::Null) => None,
        Some(serde_json::Value::Bool(b)) => Some(*b),
        Some(x) => {
            return Err(format!(
                "machine file: controller.coordinate_rotation must be true or false, not {x}"
            ));
        }
    };

    m.post = super::post_name::parse_post_name(&v).map_err(|e| format!("machine file: controller.post: {e}"))?;

    let kine = v.pointer("/kinematics/default/parts");
    let f = mm_factor(v.pointer("/kinematics/default/units")).unwrap_or(1.0);
    m.arc_tolerance = v.pointer("/controller/arc_tolerance")
        .and_then(serde_json::Value::as_f64)
        .or_else(|| v.pointer("/controller/arcTolerance").and_then(serde_json::Value::as_f64))
        .or_else(|| v.get("arc_tolerance").and_then(serde_json::Value::as_f64))
        .or_else(|| v.get("arcTolerance").and_then(serde_json::Value::as_f64))
        .map(|tol| tol * f);
    // #5763: the required path tolerance, a length in the file's unit; a bad value refuses by name.
    m.path_tolerance = match v.pointer("/controller/path_tolerance") {
        None | Some(serde_json::Value::Null) => None,
        Some(x) => match x.as_f64().map(|t| t * f) {
            Some(t) if t.is_finite() && t > 0.0 => Some(t),
            _ => {
                return Err(format!("machine file: controller.path_tolerance must be a length above 0, not {x}"));
            }
        },
    };
    // #131: keep the stated unit for the posts (the numbers stay mm).
    let length = v.pointer("/kinematics/default/units/length").and_then(|u| u.as_str());
    if matches!(length, Some("inch" | "inches")) {
        m.units = Some("inch".to_owned());
    }

    // #4587: the marking head of a sheet machine, lengths in the file's unit.
    m.marking_head = super::marking_head::parse(&v, f).map_err(|e| format!("machine file: {e}"))?;
    if let Some(why) = super::marking_head::refusal(&m) {
        return Err(format!("machine file: {why}"));
    }

    // #530: the EDM section - only an EDM kind states one, and only
    // its own kind's keys; anything else refuses the file by name.
    m.edm = super::edm::parse_edm(v.get("edm"), f, declared.map(|(k, _)| k))?;
    // #533: the control's own words (D5), read beside the section.
    m.edm_codes = super::edm_codes::parse_codes(v.get("edm"))?;
    let tr_err = |(k, r): (String, String)| format!("machine file: {k}: {r}");
    m.controller_rtcp = super::trunnion::controller_rtcp(&v).map_err(tr_err)?;
    m.sign_convention = super::trunnion::machine_sign_convention(&v).map_err(tr_err)?;

    if let Some(parts) = kine {
        super::parse_parts::read(&v, parts, f, &mut m)?;
    }
    Ok(m)
}

fn text_of(v: Option<&serde_json::Value>) -> String {
    v.and_then(|x| x.as_str()).unwrap_or("unknown").to_owned()
}

pub(super) fn scale(v: Option<f64>, f: f64) -> Option<f64> {
    v.map(|x| x * f)
}

