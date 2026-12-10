//! Build the AC table-table solver geometry and the axis speed limits from
//! a machine (#3590), with the setup's optional geometry overrides.
//! Provenance: our own `.mch` schema and machine mirror
//! (`assets/machines/AGENTS.md`) mapped onto the clean-room XYZAC trunnion
//! model of `crate::kinematics`; no vendor material consulted.
//!
//! The platter may be named C or B (a Haas TR's: A tilts the cradle about
//! X and carries B, the platter, about the cradle's own Z). It is the same
//! solver: the geometry is the axis vectors, never the letter.
//!
//! Incomplete geometry is refused by name, never guessed: a machine
//! without exactly the rotaries A and C (or B), a C that does not ride on A, a
//! rotary without its axis vector, an A without its pivot (unless the
//! setup states it) and a C without its offset from that pivot.

use serde_json::Value;

use crate::kinematics::{
    validate_trunnion, AcTrunnionConfig, AxisSpeedLimits, RotaryAxisConfig,
    RotarySignConvention as IkSign,
};
use crate::machine::{parse_mch, AxisLimits, Machine, RotarySignConvention};

/// `PARAM` that moves the A pivot for one setup (mm, machine coordinates).
pub const A_PIVOT_PARAM: &str = "TrunnionAPivot";
/// `PARAM` for the part origin's offset from the C centre at home (mm).
pub const WCS_OFFSET_PARAM: &str = "TrunnionWcsOffset";
/// `PARAM` for the work datum in machine coordinates (mm).
pub const WORK_DATUM_PARAM: &str = "TrunnionWorkDatum";

/// The setup's geometry overrides; `None` keeps the machine's value.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TrunnionOverrides {
    /// Replaces rotary A's `pivot`.
    pub a_pivot: Option<[f64; 3]>,
    /// Part origin offset from the C centre at home; default zero.
    pub wcs_offset: Option<[f64; 3]>,
    /// Work datum in machine coordinates; default the C centre at home,
    /// so that at `A = C = 0` the posted XYZ is the stream's tool tip.
    pub work_datum: Option<[f64; 3]>,
}

impl TrunnionOverrides {
    /// Read one override `PARAM`. `Ok(false)` when `name` is not one of them.
    pub fn read(&mut self, name: &str, value: &Value) -> Result<bool, String> {
        let slot = match name {
            A_PIVOT_PARAM => &mut self.a_pivot,
            WCS_OFFSET_PARAM => &mut self.wcs_offset,
            WORK_DATUM_PARAM => &mut self.work_datum,
            _ => return Ok(false),
        };
        *slot = Some(vec3(value).ok_or_else(|| {
            format!("stream parameter {name} must be three finite numbers in mm (X Y Z), got {value}")
        })?);
        Ok(true)
    }
}

/// Three finite numbers: a JSON array, or the stream's text form
/// (`0 0 -150`, `[0, 0, -150]`).
fn vec3(value: &Value) -> Option<[f64; 3]> {
    let nums: Vec<f64> = match value {
        Value::Array(a) => a.iter().map(Value::as_f64).collect::<Option<_>>()?,
        Value::String(s) => s
            .trim_matches(|c| c == '[' || c == ']')
            .split(|c: char| c == ',' || c.is_whitespace())
            .filter(|t| !t.is_empty())
            .map(|t| t.parse::<f64>().ok())
            .collect::<Option<_>>()?,
        _ => return None,
    };
    match nums.as_slice() {
        [x, y, z] if nums.iter().all(|n| n.is_finite()) => Some([*x, *y, *z]),
        _ => None,
    }
}

const fn ik_sign(s: RotarySignConvention) -> IkSign {
    match s {
        RotarySignConvention::ToolRh => IkSign::ToolRightHand,
        RotarySignConvention::TableRh => IkSign::TableRightHand,
    }
}

fn rotary(model: &str, a: &AxisLimits) -> Result<RotaryAxisConfig, String> {
    let axis = a.axis.ok_or_else(|| {
        format!("machine {model}: rotary {} states no axis vector, which the AC trunnion solver needs", a.name)
    })?;
    Ok(RotaryAxisConfig {
        name: a.name.clone(),
        axis,
        travel: a.travel,
        zero_offset_deg: a.zero_offset.unwrap_or(0.0),
        rollover: a.rollover.unwrap_or(false),
        sign: a.sign_convention.map(ik_sign),
    })
}

/// The AC trunnion solver geometry and the axis speed limits of `m`.
pub fn ac_trunnion(m: &Machine, ov: &TrunnionOverrides) -> Result<(AcTrunnionConfig, AxisSpeedLimits), String> {
    let model = if m.model.is_empty() { "(unnamed)" } else { m.model.as_str() };
    let rots = m.rotary_axes();
    let names: Vec<&str> = rots.iter().map(|a| a.name.as_str()).collect();
    let (Some(a), Some(c), 2) = (
        rots.iter().find(|r| r.name == "A"),
        rots.iter().find(|r| r.name == "C" || r.name == "B"),
        rots.len(),
    ) else {
        return Err(format!(
            "machine {model}: the AC trunnion pass needs exactly the rotaries A and C (or B, the platter riding on A), the machine states {names:?}"
        ));
    };
    let p = c.name.as_str();
    if c.parent.as_deref() != Some("A") || a.parent.is_some() {
        return Err(format!(
            "machine {model}: rotary {p} must ride on rotary A ({p} states parent A, A states no parent) for an AC table-table trunnion"
        ));
    }
    if let Some(head) = [a, c].into_iter().find(|r| r.turns_part == Some(false)) {
        return Err(format!("machine {model}: rotary {} turns the head, not the table", head.name));
    }
    let a_pivot = ov.a_pivot.or(a.pivot).ok_or_else(|| {
        format!(
            "machine {model}: rotary A states no pivot (the trunnion pivot in machine coordinates) - state it in the machine file or as PARAM {A_PIVOT_PARAM}"
        )
    })?;
    let c_offset = c.offset.ok_or_else(|| {
        format!("machine {model}: rotary {p} states no offset (from the A pivot to the {p} centre at home)")
    })?;
    let centre = [a_pivot[0] + c_offset[0], a_pivot[1] + c_offset[1], a_pivot[2] + c_offset[2]];
    let cfg = AcTrunnionConfig {
        a: rotary(model, a)?,
        c: rotary(model, c)?,
        a_pivot,
        c_offset,
        wcs_offset: ov.wcs_offset.unwrap_or([0.0; 3]),
        work_datum: ov.work_datum.unwrap_or(centre),
        sign: ik_sign(m.sign_convention.unwrap_or(RotarySignConvention::ToolRh)),
        ..AcTrunnionConfig::default()
    };
    validate_trunnion(&cfg).map_err(|e| format!("machine {model}: {e}"))?;
    let mut limits = AxisSpeedLimits::from_machine(m);
    if p == "B" {
        // The solver times the platter as its C.
        limits.rotary_deg_per_min[2] = limits.rotary_deg_per_min[1];
    }
    Ok((cfg, limits))
}

/// The machine of either door: a raw `.mch` tree (`kinematics.default`)
/// or the engine's mirror (`kinematics.static`, what the app posts with).
pub fn machine_of(mch: &Value) -> Result<Machine, String> {
    if mch.pointer("/kinematics/default/parts").is_some() {
        return parse_mch(&mch.to_string());
    }
    let mut m = Machine {
        model: mch.get("name").and_then(Value::as_str).unwrap_or("").to_owned(),
        sign_convention: mch.get("signConvention").and_then(Value::as_str).and_then(RotarySignConvention::from_word),
        controller_rtcp: mch.pointer("/controller/rtcp").and_then(Value::as_bool),
        ..Machine::default()
    };
    let list = |key: &str| mch.pointer(&format!("/kinematics/static/{key}")).and_then(Value::as_array).cloned();
    for (rotary, entries) in [(false, list("axes")), (true, list("rotaries"))] {
        for e in entries.unwrap_or_default() {
            m.axes.push(mirror_axis(&e, rotary));
        }
    }
    Ok(m)
}

fn mirror_axis(e: &Value, rotary: bool) -> AxisLimits {
    let v3 = |k: &str| e.get(k).and_then(vec3);
    let travel = e.get("travel").and_then(Value::as_array).and_then(|t| match t.as_slice() {
        [lo, hi] => Some((lo.as_f64()?, hi.as_f64()?)),
        _ => None,
    });
    AxisLimits {
        name: e.get("letter").and_then(Value::as_str).unwrap_or("").to_owned(),
        rotary,
        feed: e.pointer("/speeds/normal").and_then(Value::as_f64),
        travel,
        axis: if rotary { v3("direction") } else { None },
        parent: e.get("parent").and_then(Value::as_str).map(str::to_owned),
        pivot: v3("pivot"),
        offset: v3("offset"),
        zero_offset: e.get("zeroOffset").and_then(Value::as_f64),
        rollover: e.get("rollover").and_then(Value::as_bool),
        sign_convention: e.get("signConvention").and_then(Value::as_str).and_then(RotarySignConvention::from_word),
        turns_part: e.get("turnsPart").and_then(Value::as_bool),
        ..AxisLimits::default()
    }
}
