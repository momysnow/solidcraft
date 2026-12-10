// Provenance: clean-room rotary chain model from the product-of-exponentials form (Murray, Li and
// Sastry 1994, ch. 3) and the ISO 841 / RS-274 rotary sign rule; design in docs/decisions/4597-rotary-chain-solver.md.

//! `RotaryChain`: a two-rotary 5-axis machine stated as data (#4597).
//!
//! Each rotary is on the table side (it turns the part) or on the head side (it turns the
//! spindle). Axes and pivots are stated at home (all angles zero) in the machine frame, as the
//! product-of-exponentials form needs. A head pivot is stated relative to the gauge point (the
//! spindle nose centre, which the linear axes carry). No code path depends on a machine or a letter.

use crate::machine::RotarySignConvention;

use super::math::{cross, norm, normalize_finite};
use super::types::KinematicsError;

/// Sine of the angle under which two unit vectors count as parallel.
const PARALLEL_SIN_TOL: f64 = 1e-6;

/// Which part of the machine a rotary turns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// Turns the part (a trunnion cradle or a rotary table).
    Table,
    /// Turns the spindle (a tilting or swivel head).
    Head,
}

/// The layout class of a two-rotary chain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LayoutClass {
    /// Two table rotaries: the outer one carries the inner one.
    TableTable,
    /// One head rotary and one table rotary.
    HeadTable,
    /// Two head rotaries: the outer one carries the inner one.
    HeadHead,
}

/// One rotary as stated by a machine definition.
#[derive(Clone, Debug, PartialEq)]
pub struct RotarySpec {
    /// Axis letter for messages and output (`A`, `B` or `C`).
    pub letter: String,
    /// Table or head.
    pub side: Side,
    /// Axis direction at home, machine frame.
    pub axis: [f64; 3],
    /// A point on the axis at home: machine frame for a table rotary, relative to the gauge
    /// point for a head rotary (mm).
    pub point: [f64; 3],
    /// Command angle at the physical zero (deg).
    pub zero_offset_deg: f64,
    /// The sign convention stated on this axis, if any.
    pub sign: Option<RotarySignConvention>,
    /// Inclusive command travel (deg). `None` = continuous, which only a turn axis may state.
    pub travel: Option<(f64, f64)>,
}

/// A two-rotary machine stated as data, before validation.
#[derive(Clone, Debug, PartialEq)]
pub struct ChainSpec {
    /// The rotaries. Table rotaries are listed from the machine frame toward the part, head
    /// rotaries from the machine frame toward the tool. Exactly two are accepted.
    pub rotaries: Vec<RotarySpec>,
    /// The machine-level sign convention, used where an axis states none.
    pub machine_sign: Option<RotarySignConvention>,
    /// Spindle direction at home (from the tool tip toward the spindle), machine frame.
    pub spindle_axis: [f64; 3],
    /// Part origin at home (all angles zero), machine frame (mm).
    pub part_origin_home: [f64; 3],
    /// Work datum subtracted from machine coordinates (mm).
    pub work_datum: [f64; 3],
    /// Linear travel of X, Y, Z in machine coordinates (mm); `None` = unstated.
    pub linear_travel: [Option<(f64, f64)>; 3],
    /// Branch weights for the two rotaries, in the order of `rotaries`.
    pub weights: [f64; 2],
    /// Sine of the angle from the pole under which the pole rotary keeps its modal angle.
    pub pole_sin_tol: f64,
}

/// One validated rotary.
#[derive(Clone, Debug, PartialEq)]
pub struct ChainRotary {
    /// Axis letter.
    pub letter: String,
    /// Table or head.
    pub side: Side,
    /// Unit axis at home.
    pub axis: [f64; 3],
    /// A point on the axis at home.
    pub point: [f64; 3],
    /// Command angle at the physical zero (deg).
    pub zero_offset_deg: f64,
    /// `+1` or `-1`: physical rotation of the turned body about `axis` = factor × (command − zero).
    pub factor: f64,
    /// Inclusive command travel (deg), `None` = continuous.
    pub travel: Option<(f64, f64)>,
}

/// A validated two-rotary chain.
#[derive(Clone, Debug, PartialEq)]
pub struct RotaryChain {
    /// The layout class.
    pub class: LayoutClass,
    /// The two rotaries, in the order of the spec.
    pub rotaries: [ChainRotary; 2],
    /// Unit spindle axis at home.
    pub spindle_axis: [f64; 3],
    /// Part origin at home, machine frame.
    pub part_origin_home: [f64; 3],
    /// Work datum.
    pub work_datum: [f64; 3],
    /// Linear travel of X, Y, Z.
    pub linear_travel: [Option<(f64, f64)>; 3],
    /// Branch weights.
    pub weights: [f64; 2],
    /// Pole tolerance (sine).
    pub pole_sin_tol: f64,
}

fn finite3(v: [f64; 3], field: &'static str) -> Result<[f64; 3], KinematicsError> {
    if v.iter().all(|x| x.is_finite()) {
        Ok(v)
    } else {
        Err(KinematicsError::NonFiniteInput { field })
    }
}

fn parallel(a: [f64; 3], b: [f64; 3]) -> bool {
    norm(cross(a, b)) < PARALLEL_SIN_TOL
}

/// The physical-rotation factor of a rotary from its side and its sign convention.
///
/// ISO 841 / RS-274 (`ToolRh`): a positive command turns the tool right-handed about the axis
/// relative to the work. A head rotary turns the tool, so it turns by `+command`; a table rotary
/// turns the work, so it turns by `-command`. `TableRh` is the reverse statement.
#[must_use]
pub fn sign_factor(side: Side, sign: RotarySignConvention) -> f64 {
    match (side, sign) {
        (Side::Head, RotarySignConvention::ToolRh) | (Side::Table, RotarySignConvention::TableRh) => 1.0,
        (Side::Head, RotarySignConvention::TableRh) | (Side::Table, RotarySignConvention::ToolRh) => -1.0,
    }
}

fn validate_rotary(
    r: &RotarySpec,
    machine_sign: Option<RotarySignConvention>,
) -> Result<ChainRotary, KinematicsError> {
    if r.letter.trim().is_empty() {
        return Err(KinematicsError::ChainShape { message: "a rotary has no letter".to_owned() });
    }
    let axis = normalize_finite(r.axis, "rotary axis").map_err(|e| KinematicsError::Degenerate {
        message: format!("axis {}: {e}", r.letter),
    })?;
    let point = finite3(r.point, "rotary point")?;
    if !r.zero_offset_deg.is_finite() {
        return Err(KinematicsError::NonFiniteInput { field: "zero_offset_deg" });
    }
    let Some(sign) = r.sign.or(machine_sign) else {
        return Err(KinematicsError::SignUnstated { axis: r.letter.clone() });
    };
    if let Some((lo, hi)) = r.travel {
        if !lo.is_finite() || !hi.is_finite() {
            return Err(KinematicsError::NonFiniteInput { field: "rotary travel" });
        }
        if lo > hi {
            return Err(KinematicsError::InvalidConfig {
                message: format!("axis {} travel bounds are inverted ({lo} > {hi})", r.letter),
            });
        }
    }
    Ok(ChainRotary {
        letter: r.letter.clone(),
        side: r.side,
        axis,
        point,
        zero_offset_deg: r.zero_offset_deg,
        factor: sign_factor(r.side, sign),
        travel: r.travel,
    })
}

/// Index of the turn rotary: the one whose angle is undefined at the pole.
///
/// table/table: the inner table; head/table: the table; head/head: the outer head.
#[must_use]
pub(crate) fn turn_index(class: LayoutClass, sides: [Side; 2]) -> usize {
    match class {
        LayoutClass::TableTable => 1,
        LayoutClass::HeadHead => 0,
        LayoutClass::HeadTable => usize::from(sides[0] != Side::Table),
    }
}

impl RotaryChain {
    /// Index of the turn rotary (see [`turn_index`]); the other one is the tilt rotary.
    #[must_use]
    pub fn turn_index(&self) -> usize {
        turn_index(self.class, [self.rotaries[0].side, self.rotaries[1].side])
    }

    /// Validates a spec. Each degenerate chain is refused by name.
    pub fn new(spec: &ChainSpec) -> Result<Self, KinematicsError> {
        if spec.rotaries.len() != 2 {
            return Err(KinematicsError::ChainShape {
                message: format!(
                    "rotary chain has {} rotaries; this solver needs two",
                    spec.rotaries.len()
                ),
            });
        }
        let r0 = validate_rotary(&spec.rotaries[0], spec.machine_sign)?;
        let r1 = validate_rotary(&spec.rotaries[1], spec.machine_sign)?;
        let spindle_axis = normalize_finite(spec.spindle_axis, "spindle axis").map_err(|e| {
            KinematicsError::Degenerate { message: format!("spindle axis: {e}") }
        })?;
        let class = match (r0.side, r1.side) {
            (Side::Table, Side::Table) => LayoutClass::TableTable,
            (Side::Head, Side::Head) => LayoutClass::HeadHead,
            _ => LayoutClass::HeadTable,
        };
        if parallel(r0.axis, r1.axis) {
            return Err(KinematicsError::Degenerate {
                message: format!("axis {} and axis {} are parallel", r0.letter, r1.letter),
            });
        }
        // The head rotary that carries the spindle directly must not be parallel to it: it would
        // only spin the tool. (A spindle parallel to the OUTER head axis at home is the pole of a
        // C/A head and is legal.)
        let carrier = match class {
            LayoutClass::HeadHead => Some(&r1),
            LayoutClass::HeadTable => Some(if r0.side == Side::Head { &r0 } else { &r1 }),
            LayoutClass::TableTable => None,
        };
        if let Some(h) = carrier
            && parallel(h.axis, spindle_axis)
        {
            return Err(KinematicsError::Degenerate {
                message: format!("axis {} is parallel to the spindle and only spins the tool", h.letter),
            });
        }
        if class == LayoutClass::TableTable && parallel(r0.axis, spindle_axis) {
            return Err(KinematicsError::Degenerate {
                message: format!(
                    "outer table axis {} is parallel to the spindle; the tool can never tilt",
                    r0.letter
                ),
            });
        }
        // Only the turn rotary (the one that owns the pole) may be continuous. A tilt rotary
        // without travel would tilt the tool past any real machine, so its travel must be stated.
        let turn = turn_index(class, [r0.side, r1.side]);
        for (i, r) in [&r0, &r1].into_iter().enumerate() {
            if r.travel.is_none() && i != turn {
                return Err(KinematicsError::ChainShape {
                    message: format!("tilt axis {} states no travel", r.letter),
                });
            }
        }
        let weights = spec.weights;
        if !weights.iter().all(|w| w.is_finite() && *w >= 0.0) || weights[0] + weights[1] <= 0.0 {
            return Err(KinematicsError::InvalidConfig {
                message: format!("branch weights {weights:?} must be non-negative with a positive sum"),
            });
        }
        if !(spec.pole_sin_tol > 0.0 && spec.pole_sin_tol < 1.0) {
            return Err(KinematicsError::InvalidConfig {
                message: format!("pole_sin_tol must lie in (0, 1), got {}", spec.pole_sin_tol),
            });
        }
        for t in spec.linear_travel.iter().flatten() {
            if !t.0.is_finite() || !t.1.is_finite() || t.0 > t.1 {
                return Err(KinematicsError::InvalidConfig {
                    message: format!("linear travel {t:?} must be finite and ordered"),
                });
            }
        }
        Ok(Self {
            class,
            rotaries: [r0, r1],
            spindle_axis,
            part_origin_home: finite3(spec.part_origin_home, "part_origin_home")?,
            work_datum: finite3(spec.work_datum, "work_datum")?,
            linear_travel: spec.linear_travel,
            weights,
            pole_sin_tol: spec.pole_sin_tol,
        })
    }

    /// Indices of the table rotaries, from the machine frame toward the part.
    pub(crate) fn table_indices(&self) -> Vec<usize> {
        (0..2).filter(|&i| self.rotaries[i].side == Side::Table).collect()
    }

    /// Indices of the head rotaries, from the machine frame toward the tool.
    pub(crate) fn head_indices(&self) -> Vec<usize> {
        (0..2).filter(|&i| self.rotaries[i].side == Side::Head).collect()
    }
}
