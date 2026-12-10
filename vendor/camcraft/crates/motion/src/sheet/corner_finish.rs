//! The numbers of the corner loops and the contour overcut of the sheet
//! cuts (#4584): the loop shape, its size and minimum angle, the
//! overcut, and their door. The geometry is `super::corner`.
//!
//! Provenance: split out of `super::corner` (see its head: general
//! plasma, waterjet and laser practice). Our own code.

use crate::machining2d::GenError;

use super::Voice;

/// The shape of a corner loop.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LoopShape {
    /// Straight out, straight across, straight back.
    #[default]
    Triangle,
    /// Straight out, round on one arc, straight back.
    Arc,
}

impl LoopShape {
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            LoopShape::Triangle => "triangle",
            LoopShape::Arc => "arc",
        }
    }
}

/// Corner loops: an outside corner that turns the cut by `min_angle`
/// degrees or more takes a loop. `size` is its straight run from the
/// offset-edge intersection; an arc reaches farther into the scrap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CornerLoops {
    pub min_angle: f64,
    pub size: f64,
    pub shape: LoopShape,
}

/// What a closed contour's cut does beside its plain lap: loops at its
/// sharp outside corners, and an overcut past its start (mm, 0 = none).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContourFinish {
    pub corner_loops: Option<CornerLoops>,
    pub overcut: f64,
}

impl ContourFinish {
    /// No loops and no overcut: the plain lap.
    #[must_use]
    pub fn is_plain(&self) -> bool {
        self.corner_loops.is_none() && self.overcut == 0.0
    }

    /// The first number out of range, by name; `None` when all are in.
    #[must_use]
    pub fn refusal(&self) -> Option<String> {
        if !(self.overcut.is_finite() && self.overcut >= 0.0) {
            return Some(format!("the overcut must be zero or more (it is {})", self.overcut));
        }
        let l = self.corner_loops?;
        if !(l.min_angle.is_finite() && l.min_angle > 0.0 && l.min_angle < 180.0) {
            return Some(format!(
                "the minimum corner angle of the corner loops must lie between 0 and 180 degrees (it is {})",
                l.min_angle
            ));
        }
        if !(l.size.is_finite() && l.size > 0.0) {
            return Some(format!("the corner loop size must be a positive number (it is {})", l.size));
        }
        None
    }

    /// [`Self::refusal`], then the pair the control cannot take: a loop
    /// or an overcut is cut on the computer's offset path, and G41/G42
    /// programs the part contour.
    #[must_use]
    pub fn refusal_under(&self, control_comp: bool) -> Option<String> {
        self.refusal().or_else(|| {
            (control_comp && !self.is_plain()).then(|| {
                "corner loops and the overcut are cut on the computer's kerf offset - turn control compensation (G41/G42) off, or the corner loops and the overcut off".into()
            })
        })
    }

    /// The door: every refusal of the numbers by name, in the cut's voice.
    pub fn door(&self, control_comp: bool, v: Voice) -> Result<(), GenError> {
        self.refusal_under(control_comp).map_or(Ok(()), |why| Err(v.invalid(why)))
    }
}

