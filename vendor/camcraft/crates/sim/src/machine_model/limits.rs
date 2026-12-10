//! The mechanical limits of a URDF machine model (#3640): the URDF
//! `<limit>` of each driven joint, and a report of each posed joint past
//! its limit. Nothing is clamped: [`MachineModel::pose`] puts the bodies
//! where the stated values put them, and this report names each joint
//! that went past its stop. The machine-file travel stays the program
//! limit (the post's check); this is the steel's stop.
//!
//! Provenance: our own limit law (research #2593: report, never clamp);
//! the `<limit lower upper>` element of the public URDF XML specification.

use std::fmt;

use super::urdf::AxisKind;
use super::{pose, MachineModel};

/// A joint value at most this far past a stop is not past it (mm or
/// degrees): float dust of the unit conversion.
const STOP_DUST: f64 = 1e-9;

/// The mechanical stop of one driven URDF joint, in joint values: mm on a
/// prismatic joint, degrees on a revolute joint. A continuous joint has
/// none.
#[derive(Clone, Debug, PartialEq)]
pub struct MechanicalLimit {
    /// The axis letter that drives the joint.
    pub axis: String,
    /// The URDF joint name.
    pub joint: String,
    pub kind: AxisKind,
    pub lower: f64,
    pub upper: f64,
    /// The index of the part that the joint moves.
    pub(super) part: usize,
}

/// One driven joint that a set of axis values puts past its stop.
#[derive(Clone, Debug, PartialEq)]
pub struct LimitFinding {
    pub axis: String,
    pub joint: String,
    pub kind: AxisKind,
    /// The joint value `zero + sign * axis value` (mm or degrees).
    pub joint_value: f64,
    pub lower: f64,
    pub upper: f64,
}

/// `v` for a note: at most six decimals, no trailing zeros, so a value
/// converted from radians reads as its degrees (`90`, not `90.00000000000001`).
pub(super) fn shown(v: f64) -> String {
    let s = format!("{v:.6}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".to_owned() } else { s.to_owned() }
}

fn unit(kind: AxisKind) -> &'static str {
    match kind {
        AxisKind::Linear => "mm",
        AxisKind::Rotary => "deg",
    }
}

impl fmt::Display for LimitFinding {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let u = unit(self.kind);
        write!(
            f,
            "machine model: axis {} (URDF joint {}): the joint value {} {u} is past the mechanical limit {}..{} {u}",
            self.axis,
            self.joint,
            shown(self.joint_value),
            shown(self.lower),
            shown(self.upper)
        )
    }
}

impl MachineModel {
    /// The URDF mechanical stop of each driven joint that states one.
    /// Empty on a generated model.
    #[must_use]
    pub fn mechanical_limits(&self) -> &[MechanicalLimit] {
        &self.limits
    }

    /// Each driven joint that `values` (as for [`MachineModel::pose`])
    /// put past its URDF mechanical stop. Bad values refuse as in `pose`.
    pub fn limit_findings(&self, values: &[(&str, f64)]) -> Result<Vec<LimitFinding>, String> {
        let stated = pose::joint_values(&self.links, &self.drives, values)?;
        let mut out = Vec::new();
        for lim in &self.limits {
            let Some(Some(q)) = stated.get(lim.part).copied() else { continue };
            if q < lim.lower - STOP_DUST || q > lim.upper + STOP_DUST {
                out.push(LimitFinding {
                    axis: lim.axis.clone(),
                    joint: lim.joint.clone(),
                    kind: lim.kind,
                    joint_value: q,
                    lower: lim.lower,
                    upper: lim.upper,
                });
            }
        }
        Ok(out)
    }
}
