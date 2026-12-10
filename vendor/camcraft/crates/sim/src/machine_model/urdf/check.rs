//! The value checks of a URDF machine model (#3640): each joint states a
//! supported type, a real `<axis>` and, when it moves to a stop, a
//! `<limit>` with lower at most upper, each finite and in range in mm or
//! degrees; each axis of the map states a
//! letter, a sign of 1 or -1, a finite zero and a real travel; the root
//! frame is finite. A refusal names the joint, the axis letter or the key.
//!
//! Provenance: our own validation law (AGENTS.md "Prime Directive":
//! validate early, refuse by name); the joint types, `<axis>` and
//! `<limit>` rules of the public URDF XML specification.

use super::doc::{UrdfJoint, UrdfJointType};
use super::{AxisKind, UrdfAxis, UrdfRootFrame};
use crate::machine_model::pose::MAX_ANGLE;
use crate::machine_model::MAX_DIM;

fn err(why: String) -> String {
    format!("machine model: URDF {why}")
}

/// A joint of the file.
pub(super) fn joint(j: &UrdfJoint) -> Result<(), String> {
    let name = &j.name;
    let word = j.kind.word();
    let needs_limit = match j.kind {
        UrdfJointType::Fixed => return Ok(()),
        UrdfJointType::Revolute | UrdfJointType::Prismatic => true,
        UrdfJointType::Continuous => false,
        _ => {
            return Err(err(format!(
                "joint {name}: the joint type {word} is not supported (supported: revolute, continuous, prismatic, fixed)"
            )))
        }
    };
    let [x, y, z] = j.axis;
    if (x * x + y * y + z * z).sqrt() <= 1e-9 {
        return Err(err(format!("joint {name}: the <axis> is the zero vector; a moving joint needs a direction")));
    }
    // Review of #5092: the stop as the checks read it (mm or degrees) must
    // be a finite number in range, or the travel law can never see it.
    if let Some(l) = j.limit {
        let (unit, most, conv): (&str, f64, fn(f64) -> f64) = match j.kind {
            UrdfJointType::Prismatic => ("mm", MAX_DIM, |v| v * super::MM_PER_M),
            _ => ("deg", MAX_ANGLE, f64::to_degrees),
        };
        for (key, v) in [("lower", l.lower), ("upper", l.upper)] {
            let at = conv(v);
            if !at.is_finite() || at.abs() > most {
                return Err(err(format!(
                    "joint {name}: the <limit> {key} {v} is {at} {unit}, past the {most} {unit} that a stop can be"
                )));
            }
        }
    }
    match j.limit {
        Some(l) if l.lower > l.upper => {
            Err(err(format!("joint {name}: the <limit> lower {} is over its upper {}", l.lower, l.upper)))
        }
        None if needs_limit => Err(err(format!(
            "joint {name}: a {word} joint states no <limit> (the URDF specification requires one)"
        ))),
        _ => Ok(()),
    }
}

/// Axis `i` of the map.
pub(super) fn axis(i: usize, a: &UrdfAxis) -> Result<(), String> {
    let letter = a.letter.trim();
    if letter.is_empty() {
        return Err(err(format!("axis at index {i}: the letter is empty")));
    }
    if a.sign != 1.0 && a.sign != -1.0 {
        return Err(err(format!("axis {letter}: sign must be 1 or -1 (got {})", a.sign)));
    }
    let most = match a.kind {
        AxisKind::Linear => MAX_DIM,
        AxisKind::Rotary => MAX_ANGLE,
    };
    if !a.zero.is_finite() || a.zero.abs() > most {
        return Err(err(format!("axis {letter}: zero must be a finite value of at most {most} (got {})", a.zero)));
    }
    if let Some((lo, hi)) = a.travel
        && (!lo.is_finite() || !hi.is_finite() || hi <= lo)
    {
        return Err(err(format!("axis {letter}: travel must be two finite numbers with max more than min (got {lo}..{hi})")));
    }
    Ok(())
}

/// The root frame of the spec.
pub(super) fn root_frame(f: &UrdfRootFrame) -> Result<(), String> {
    if f.offset.iter().chain(&f.rpy).any(|v| !v.is_finite()) {
        return Err(err(format!(
            "root_frame: offset and rpy must be finite numbers (got offset {:?}, rpy {:?})",
            f.offset, f.rpy
        )));
    }
    Ok(())
}
