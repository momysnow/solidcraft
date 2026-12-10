//! Issue #3573: the reamer and counterbore tool kinds - a reamer's lead chamfer and a counterbore's pilot as numbers, rules and an outline; the geometry is the general description of machine-tool handbooks (Machinery's Handbook reamer and counterbore chapters), no vendor material consulted.
//!
//! The two kinds add no field. A reamer reads `tip_angle` as the lead
//! chamfer's included angle and `tip_diameter` as the front diameter
//! the chamfer starts at. A counterbore reads `tip_diameter` as the
//! pilot's diameter and `width` as the pilot's length. Zero means a
//! square front or no pilot.
//!
//! Lengths are measured from the tool's tip, as on every kind: a
//! piloted counterbore's tip is the end of its pilot, and its cutting
//! face stands one pilot length above it.

use crate::tools::{Tool, ToolKind, add_pt};

/// Does this kind read `tip_diameter` (a reamer's front, a
/// counterbore's pilot)? The chamfer mill's tip rules ask.
#[must_use]
pub fn reads_tip_diameter(kind: ToolKind) -> bool {
    matches!(kind, ToolKind::Reamer | ToolKind::Counterbore)
}

/// A reamer's lead chamfer: the front radius and the height above the
/// tip where the chamfer meets the body. `None` for a square front,
/// another kind, or numbers that draw no chamfer.
#[must_use]
pub fn lead(t: &Tool) -> Option<(f64, f64)> {
    if t.kind != ToolKind::Reamer {
        return None;
    }
    let (r, r0, a) = (t.diameter * 0.5, t.tip_diameter * 0.5, t.tip_angle);
    if !(a.is_finite() && a > 0.0 && a < 180.0 && r0.is_finite() && r0 > 0.0 && r.is_finite() && r0 < r) {
        return None;
    }
    let tan_half = (a.to_radians() * 0.5).tan();
    let len = (r - r0) / tan_half;
    (tan_half.is_finite() && tan_half > 0.0 && len.is_finite() && len > 0.0).then_some((r0, len))
}

/// A counterbore's pilot: its radius and its length below the cutting
/// face. `None` for no pilot, another kind, or numbers that draw none.
#[must_use]
pub fn pilot(t: &Tool) -> Option<(f64, f64)> {
    if t.kind != ToolKind::Counterbore {
        return None;
    }
    let (r, pr, len) = (t.diameter * 0.5, t.tip_diameter * 0.5, t.width);
    (pr.is_finite() && pr > 0.0 && r.is_finite() && pr < r && len.is_finite() && len > 0.0).then_some((pr, len))
}

/// The first rule the reamer or counterbore breaks, in plain words, or
/// `None` (`Tool::why_not_sane` reads it; the shared rules ran first).
#[must_use]
pub fn refusal(t: &Tool) -> Option<String> {
    let (d, td, a, fl) = (t.diameter, t.tip_diameter, t.tip_angle, t.flute_len);
    match t.kind {
        ToolKind::Reamer => {
            if a < 0.0 {
                return Some(format!("a reamer's lead angle {a} degrees is negative"));
            }
            if td == 0.0 && a == 0.0 {
                return None;
            }
            if a == 0.0 {
                return Some(format!(
                    "a reamer's front diameter {td} mm needs a lead angle over 0 (the chamfer's included angle)"
                ));
            }
            if !(td > 0.0 && td < d) {
                return Some(format!(
                    "a reamer's front diameter {td} mm must be over 0 and under the {d} mm diameter"
                ));
            }
            match lead(t) {
                Some((_, len)) if len < fl => None,
                Some((_, len)) => Some(format!(
                    "a reamer's lead chamfer is {len} mm long, not under the {fl} mm flute length"
                )),
                None => Some(format!("a reamer's lead angle {a} degrees draws no chamfer")),
            }
        }
        ToolKind::Counterbore => {
            let len = t.width;
            if td == 0.0 {
                return (len != 0.0).then(|| {
                    format!("a counterbore's pilot length {len} mm needs a pilot diameter (it states none)")
                });
            }
            if !(td > 0.0 && td < d) {
                return Some(format!(
                    "a counterbore's pilot diameter {td} mm must be over 0 and under the {d} mm diameter"
                ));
            }
            if !(len > 0.0 && len < fl) {
                return Some(format!(
                    "a counterbore's pilot length {len} mm must be over 0 and under the {fl} mm flute length"
                ));
            }
            None
        }
        _ => None,
    }
}

/// Draw the tip of a reamer with a lead chamfer or of a piloted
/// counterbore into `p`, from the tip centre up to the full radius.
/// `false` when the tool has a square front: the caller draws the rim.
pub(crate) fn outline(t: &Tool, p: &mut Vec<(f64, f64)>) -> bool {
    let r = t.diameter.max(0.0) * 0.5;
    let zc = t.flute_len.max(0.0);
    if let Some((r0, len)) = lead(t) {
        add_pt(p, 0.0, r0);
        // A chamfer longer than the flute stops at the flute top.
        let top = len.min(zc);
        add_pt(p, top, r0 + (r - r0) * top / len);
        return true;
    }
    if let Some((pr, len)) = pilot(t) {
        let top = len.min(zc);
        add_pt(p, 0.0, pr);
        add_pt(p, top, pr);
        add_pt(p, top, r);
        return true;
    }
    false
}

/// Why a stock simulation cannot represent this hole tool, or `None`.
/// A full cylinder removes the material below a reamer's lead chamfer.
#[must_use]
pub fn simulation_refusal(t: &Tool) -> Option<String> {
    lead(t).map(|_| {
        "a chamfered reamer is not simulated yet: the stock model does not read the lead chamfer - \
         use a reamer with a square front"
            .to_string()
    })
}

/// Why a hole cycle cannot cut with this tool, or `None`. A piloted
/// counterbore is refused: the simulation and the gouge check read one
/// cylinder from the tip, so they would cut the pilot's length too deep.
/// #4990 opens the cycles to it.
#[must_use]
pub fn cycle_refusal(t: &Tool) -> Option<String> {
    pilot(t).map(|(pr, len)| {
        format!(
            "a piloted counterbore (pilot dia. {} x {len} mm) is not cut yet: no check reads the pilot - \
             use a counterbore without a pilot",
            2.0 * pr
        )
    })
}

#[cfg(test)]
#[path = "hole_kinds_tests.rs"]
mod tests;
