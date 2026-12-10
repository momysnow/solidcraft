//! The pose of each part frame of the machine model (#2584) for a set of
//! axis values: forward kinematics along the serial chain. A part frame
//! is its parent's frame, then its 6-DOF origin (`offset`, then the
//! fixed-axis X-Y-Z `rpy` turn, #3640), then its own joint.
//!
//! Provenance: the product of rigid transforms along a kinematic chain
//! (J. J. Craig, "Introduction to Robotics", ch. 2-3), the rotation about
//! an axis by Rodrigues' formula (any kinematics text) and the fixed-axis
//! roll-pitch-yaw angles of Craig ch. 2 (the `rpy` of the public URDF XML
//! specification); written from the published formulas.

use super::check::{Joint, Link};
use super::vec::{add, dot, scale, sub, V3};
use super::MAX_DIM;

/// The largest angle a pose may state (degrees).
pub(super) const MAX_ANGLE: f64 = 1.0e6;

/// A rigid transform: `p -> r * p + t`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Frame {
    r: [V3; 3],
    t: V3,
}

impl Frame {
    const IDENTITY: Frame = Frame { r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], t: [0.0; 3] };

    fn shift(t: V3) -> Frame {
        Frame { t, ..Frame::IDENTITY }
    }

    /// The 6-DOF origin of a part: the turn of `rpy` degrees (fixed-axis
    /// X-Y-Z: `Rz(yaw) * Ry(pitch) * Rx(roll)`), then the shift `offset`.
    pub(super) fn origin(offset: V3, rpy: V3) -> Frame {
        let o = [0.0; 3];
        let roll = Frame::turn([1.0, 0.0, 0.0], rpy[0], o);
        let pitch = Frame::turn([0.0, 1.0, 0.0], rpy[1], o);
        let yaw = Frame::turn([0.0, 0.0, 1.0], rpy[2], o);
        Frame::shift(offset).after(&yaw.after(&pitch.after(&roll)))
    }

    /// A turn of `degrees` about the unit `axis` through `pivot`,
    /// right-handed.
    fn turn(axis: V3, degrees: f64, pivot: V3) -> Frame {
        let (s, c) = degrees.to_radians().sin_cos();
        let [x, y, z] = axis;
        let v = 1.0 - c;
        let r = [
            [c + x * x * v, x * y * v - z * s, x * z * v + y * s],
            [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
            [z * x * v - y * s, z * y * v + x * s, c + z * z * v],
        ];
        let turned = [dot(r[0], pivot), dot(r[1], pivot), dot(r[2], pivot)];
        Frame { r, t: sub(pivot, turned) }
    }

    pub(super) fn apply(&self, p: V3) -> V3 {
        add([dot(self.r[0], p), dot(self.r[1], p), dot(self.r[2], p)], self.t)
    }

    /// `self` after `inner`: `p -> self(inner(p))`.
    pub(super) fn after(&self, inner: &Frame) -> Frame {
        let col = |k: usize| [inner.r[0][k], inner.r[1][k], inner.r[2][k]];
        let row = |i: usize| [dot(self.r[i], col(0)), dot(self.r[i], col(1)), dot(self.r[i], col(2))];
        Frame { r: [row(0), row(1), row(2)], t: self.apply(inner.t) }
    }
}

/// One driven axis of a URDF model (#3640): its letter, the part that
/// its joint moves, and the map of an axis value `v` to the joint value
/// `zero + sign * v` (mm or degrees).
#[derive(Clone, Debug)]
pub(super) struct Drive {
    pub letter: String,
    pub part: usize,
    pub sign: f64,
    pub zero: f64,
}

/// The value of each joint, by part index. With no `drives` (a generated
/// model) `values` name part ids; with `drives` (a URDF model) they name
/// axis letters. Each driven joint must be stated one time.
pub(super) fn joint_values(links: &[Link], drives: &[Drive], values: &[(&str, f64)]) -> Result<Vec<Option<f64>>, String> {
    if !drives.is_empty() {
        return axis_values(links, drives, values);
    }
    let mut out = vec![None; links.len()];
    for &(id, value) in values {
        let Some(i) = links.iter().position(|l| l.id == id) else {
            return Err(format!("machine model: pose: no part {id} is in the model"));
        };
        let limit = match links[i].joint {
            Joint::Fixed => {
                return Err(format!("machine model: pose: part {id} is fixed and takes no axis value"));
            }
            Joint::Linear { .. } => MAX_DIM,
            Joint::Rotary { .. } => MAX_ANGLE,
        };
        if !value.is_finite() {
            return Err(format!("machine model: pose: part {id}: the axis value must be finite (got {value})"));
        }
        if value.abs() > limit {
            return Err(format!("machine model: pose: part {id}: the axis value {value} is over {limit}"));
        }
        if out[i].replace(value).is_some() {
            return Err(format!("machine model: pose: part {id} has two values"));
        }
    }
    Ok(out)
}

/// [`joint_values`] by axis letter (any case): each axis one time, with
/// a finite value of a real size; the joint value is `zero + sign * v`.
fn axis_values(links: &[Link], drives: &[Drive], values: &[(&str, f64)]) -> Result<Vec<Option<f64>>, String> {
    let mut out = vec![None; links.len()];
    let mut seen = vec![false; drives.len()];
    for &(letter, value) in values {
        let Some(d) = drives.iter().position(|d| d.letter.eq_ignore_ascii_case(letter)) else {
            return Err(format!("machine model: pose: no axis {letter} is in the model"));
        };
        let drive = &drives[d];
        let limit = match links.get(drive.part).map(|l| l.joint) {
            Some(Joint::Rotary { .. }) => MAX_ANGLE,
            _ => MAX_DIM,
        };
        if !value.is_finite() {
            return Err(format!("machine model: pose: axis {letter}: the axis value must be finite (got {value})"));
        }
        if value.abs() > limit {
            return Err(format!("machine model: pose: axis {letter}: the axis value {value} is over {limit}"));
        }
        if std::mem::replace(&mut seen[d], true) {
            return Err(format!("machine model: pose: axis {letter} has two values"));
        }
        if let Some(slot) = out.get_mut(drive.part) {
            *slot = Some(drive.zero + drive.sign * value);
        }
    }
    if let Some(d) = drives.iter().zip(&seen).find(|(_, s)| !**s) {
        return Err(format!("machine model: pose: axis {}: no axis value is stated", d.0.letter));
    }
    Ok(out)
}

/// The frame of each part in the machine frame for the joint values
/// `stated` (from [`joint_values`]). A part frame is its parent's frame,
/// then the part's origin (`offset` and `rpy`), then its own joint.
pub(super) fn frames(links: &[Link], stated: Vec<Option<f64>>) -> Result<Vec<Frame>, String> {
    let mut out: Vec<Frame> = Vec::with_capacity(links.len());
    for (link, value) in links.iter().zip(stated) {
        let missing = || format!("machine model: pose: part {}: no axis value is stated", link.id);
        let joint = match link.joint {
            Joint::Fixed => Frame::IDENTITY,
            Joint::Linear { axis } => Frame::shift(scale(axis, value.ok_or_else(missing)?)),
            Joint::Rotary { axis, pivot } => Frame::turn(axis, value.ok_or_else(missing)?, pivot),
        };
        // `check::links` proved that a parent is ahead of its part.
        let parent = link.parent.and_then(|p| out.get(p)).copied().unwrap_or(Frame::IDENTITY);
        out.push(parent.after(&Frame::origin(link.offset, link.rpy)).after(&joint));
    }
    Ok(out)
}
