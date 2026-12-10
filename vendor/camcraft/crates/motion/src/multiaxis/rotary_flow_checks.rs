//! The Rotary Flow refusals that name their input (#2824): the tool,
//! the numbers, the stated axis and the model facets, each refused at
//! the command's door - before a pass is generated, never inside one
//! (the "Validate early" law of AGENTS.md's Prime Directive).
//!
//! Provenance: general CAM validation practice - a malformed setup is
//! refused by name, with the input it names. No vendor material
//! consulted.

use crate::geometry::Triangle;
use crate::machining2d::{GenError, ARC_FIT_TOL};
use crate::tools::ToolKind;

use super::axis::Axis;
use super::rotary_flow::RotaryFlowParams;

/// The model, or the refusal that names its first non-finite facet:
/// the bounds and the distance oracle would read past a NaN.
pub(super) fn validate_facets(facets: &[Triangle]) -> Result<(), GenError> {
    match facets
        .iter()
        .position(|f| !(f.a.is_finite() && f.b.is_finite() && f.c.is_finite()))
    {
        Some(i) => Err(GenError::Invalid(format!(
            "Rotary Flow: model facet {} carries a non-finite vertex - repair the model before \
             it is machined",
            i + 1
        ))),
        None => Ok(()),
    }
}

/// The tool and the numbers, or the refusal that names them.
pub(super) fn validate_numbers(p: &RotaryFlowParams) -> Result<f64, GenError> {
    if p.tool.kind != ToolKind::BallNose {
        return Err(GenError::Invalid(format!(
            "Rotary Flow cuts with a ball-nose tool; the setup's tool is a {} - mount a \
             ball-nose tool, or finish the band with a kind that takes it",
            p.tool.kind
        )));
    }
    let r = p.tool.diameter * 0.5;
    if !(r.is_finite() && r > 0.0) {
        return Err(GenError::Invalid(format!(
            "Rotary Flow needs a finite positive ball diameter; the tool states {} mm",
            p.tool.diameter
        )));
    }
    for (name, v) in [("feed", p.feed), ("plunge feed", p.plunge_feed)] {
        if !v.is_finite() {
            return Err(GenError::Invalid(format!(
                "Rotary Flow needs a finite {name}, not {v}"
            )));
        }
    }
    if !(p.clearance.is_finite() && p.retract.is_none_or(f64::is_finite)) {
        return Err(GenError::Invalid(
            "Rotary Flow needs finite clearance and retract radii".into(),
        ));
    }
    if let Some(s) = p.stepover
        && !(s.is_finite() && s > 0.0)
    {
        return Err(GenError::Invalid(format!(
            "Rotary Flow needs a positive finite stepover, not {s} mm"
        )));
    }
    if !(p.tolerance.is_finite() && p.tolerance > 0.0) {
        return Err(GenError::Invalid(format!(
            "Rotary Flow needs a positive finite tolerance, not {} mm",
            p.tolerance
        )));
    }
    // The scallop ceiling, the finishing kinds' own law (params.rs): a
    // stepover a ball diameter apart leaves uncut ground, and the auto
    // law reaches a full diameter at half the ball radius.
    if let Some(s) = p.stepover
        && s >= p.tool.diameter
    {
        return Err(GenError::Invalid(format!(
            "Rotary Flow stepover {s} mm reaches the scallop ceiling: passes a ball diameter \
             ({} mm) apart leave uncut ground, not a cusp",
            p.tool.diameter
        )));
    }
    if p.tolerance >= r / 2.0 {
        return Err(GenError::Invalid(format!(
            "Rotary Flow tolerance {} mm reaches the scallop ceiling: at half the ball radius \
             ({:.3} mm) the scallop stepover is a full ball diameter",
            p.tolerance,
            r / 2.0
        )));
    }
    if !p.lateral_shift.is_finite() {
        return Err(GenError::Invalid(format!(
            "Rotary Flow needs a finite lateral shift, not {} mm",
            p.lateral_shift
        )));
    }
    Ok(r)
}

/// The heights and the lateral shift against the work (#677, #6037),
/// or the refusal that names them. Each height is the RADIAL COMPONENT
/// of the ball centre along the tool axis (`rotary_flow_frame`): with
/// a shift `d` the centre stands `hypot(h, d) >= h` off the axis, so a
/// height that clears the work's radius plus the ball unshifted clears
/// it shifted too - the law reads the smaller, safe number. A shift
/// that reaches past the work's radius plus the ball touches nothing
/// anywhere: refused by name, never a path in the air.
pub(super) fn validate_reach(p: &RotaryFlowParams, rho_mesh: f64, r: f64) -> Result<(), GenError> {
    let hop = p.retract.unwrap_or(p.clearance);
    for (name, v) in [("clearance", p.clearance), ("retract", hop)] {
        if !(v.is_finite() && v > rho_mesh + r + ARC_FIT_TOL) {
            // #677's own words, a radius this time: no spot is named.
            return Err(GenError::Invalid(format!(
                "Rotary Flow reads its {name} height as a ball-center radius about the stated \
                 axis: {v:.3} mm does not clear the work's {rho_mesh:.3} mm radius plus the \
                 {r:.3} mm ball - raise it"
            )));
        }
    }
    let d = p.lateral_shift;
    // A NaN on either side is not `Less`, so it is refused too.
    if d != 0.0 && d.abs().partial_cmp(&(rho_mesh + r)) != Some(std::cmp::Ordering::Less) {
        return Err(GenError::Invalid(format!(
            "Rotary Flow: the {d:.3} mm lateral shift puts the ball beside the work - the work's \
             {rho_mesh:.3} mm radius plus the {r:.3} mm ball does not reach it; the band is out of \
             reach, lower the lateral shift"
        )));
    }
    Ok(())
}

/// The status note of a shifted program (#6037): what the readout's
/// heights mean once the ball stands beside the axis.
pub(super) fn shift_note(d: f64) -> Option<String> {
    (d != 0.0).then(|| {
        format!(
            "Rotary Flow: the ball stands {d:.3} mm beside the axis (lateral shift, along axis x \
             radial); the heights read as the radial component along the tool axis"
        )
    })
}

/// The stated axis, or the refusal that names what is wrong with it.
pub(super) fn validate_axis(ax: &Axis) -> Result<(), GenError> {
    if !ax.origin.is_finite() || !ax.dir.is_finite() {
        return Err(GenError::Invalid(
            "the stated rotation axis carries a non-finite point or direction".into(),
        ));
    }
    let l = ax.dir.dot(ax.dir).sqrt();
    if (l - 1.0).abs() > 1e-6 {
        return Err(GenError::Invalid(format!(
            "the stated rotation axis direction is not unit length ({l:.6}) - the stated-axis \
             resolver or the caller must normalize it"
        )));
    }
    Ok(())
}
