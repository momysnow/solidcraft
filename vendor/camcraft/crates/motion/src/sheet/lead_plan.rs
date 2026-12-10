//! The lead plan of a sheet cut (#4586): the lead style of each end, the
//! corner start, the edge start, the lead overrides of single contours
//! and the manual cut sequence. The default plan is the cut of each
//! earlier file: arc leads, the automatic start, the automatic order.
//!
//! Provenance: the lead-in styles, the start points and the cut sequence
//! as the SheetCam TNG manual describes them (behaviour only), and
//! Hypertherm's public guidance on an edge start for thick plate. Our
//! own code and words.

use crate::cl::ContourRole;
use crate::machining2d::GenError;

use super::lead::LeadStyle;
use super::nest::Contour;
use super::Voice;

/// The lead override of one contour. `contour` is its number, from 1: the
/// closed contours in the order given, then the open runs. A blank field
/// keeps the value of the operation.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ContourLead {
    pub contour: usize,
    pub style_in: Option<LeadStyle>,
    pub style_out: Option<LeadStyle>,
    pub lead_in: Option<f64>,
    pub lead_out: Option<f64>,
    pub corner_start: Option<bool>,
}

/// The lead plan of one operation.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LeadPlan {
    pub style_in: LeadStyle,
    pub style_out: LeadStyle,
    /// Start each contour at an outside corner, where the pierce mark
    /// is hidden, when it has one with room for the leads.
    pub corner_start: bool,
    /// Start each contour off the plate edge (thick plate, no pierce).
    pub edge_start: bool,
    pub contours: Vec<ContourLead>,
    /// The manual cut sequence: contour numbers from 1, each contour
    /// one time. Empty is the automatic inner-first order.
    pub order: Vec<usize>,
}

/// The leads of one contour, the overrides applied.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContourLeads {
    pub style_in: LeadStyle,
    pub style_out: LeadStyle,
    pub lead_in: f64,
    pub lead_out: f64,
    pub corner_start: bool,
    /// The contour has an override of its own.
    pub own: bool,
}

/// The name of contour `k` (an index into the contour list) in a
/// refusal: the words that the contour reader uses.
#[must_use]
pub fn contour_name(cs: &[Contour], k: usize) -> String {
    let closed = cs.iter().filter(|c| c.role != ContourRole::Open).count();
    if k < closed { format!("picked contour {}", k + 1) } else { format!("open run {}", k + 1 - closed) }
}

impl LeadPlan {
    /// Is this the plan of each earlier file?
    #[must_use]
    pub fn is_default(&self) -> bool {
        *self == LeadPlan::default()
    }

    /// The door: each refusal of the plan's own numbers by name, before
    /// any geometry is read. `straight_min` is the shortest lead that
    /// control compensation accepts (the kerf radius), when it is on.
    pub fn door(&self, v: Voice, straight_min: Option<f64>) -> Result<(), GenError> {
        let bad = |why: String| Err(v.invalid(why));
        for (end, style) in [("lead-in", self.style_in), ("lead-out", self.style_out)] {
            if let Some(why) = style.refusal(end) {
                return bad(why);
            }
        }
        for (i, c) in self.contours.iter().enumerate() {
            let n = c.contour;
            if n == 0 {
                return bad(format!("lead override {}: contour numbers start at 1 (it names 0)", i + 1));
            }
            if self.contours[..i].iter().any(|q| q.contour == n) {
                return bad(format!("contour {n} has two lead overrides - keep one"));
            }
            for (end, style) in [("lead-in", c.style_in), ("lead-out", c.style_out)] {
                if let Some(why) = style.and_then(|s| s.refusal(end)) {
                    return bad(format!("the lead override of contour {n}: {why}"));
                }
            }
            for (end, len) in [("lead-in", c.lead_in), ("lead-out", c.lead_out)] {
                let Some(len) = len else { continue };
                if !(len.is_finite() && len >= 0.0) {
                    return bad(format!("the lead override of contour {n}: the {end} must be zero or more (it is {len})"));
                }
                if let Some(r) = straight_min.filter(|r| len + 1e-9 < *r) {
                    return bad(format!(
                        "the lead override of contour {n}: control compensation (G41/G42) needs a straight {end} of at least the kerf radius ({r:.3} mm) - the {end} is {len:.3} mm"
                    ));
                }
            }
        }
        for (i, &n) in self.order.iter().enumerate() {
            if n == 0 {
                return bad("the cut sequence: contour numbers start at 1 (it names 0)".into());
            }
            if self.order[..i].contains(&n) {
                return bad(format!("the cut sequence names contour {n} two times - each contour is cut one time"));
            }
        }
        Ok(())
    }

    /// Refuse an override that names no closed contour of `cs`.
    pub fn check(&self, cs: &[Contour], v: Voice) -> Result<(), GenError> {
        for c in &self.contours {
            let Some(target) = c.contour.checked_sub(1).and_then(|k| cs.get(k)) else {
                return Err(v.invalid(format!(
                    "a lead override names contour {}, but the cut has {} contour(s) - remove the override or give it a contour of this cut",
                    c.contour,
                    cs.len()
                )));
            };
            if target.role == ContourRole::Open {
                return Err(v.invalid(format!(
                    "a lead override names contour {} ({}) - an open run is cut on its centre line and takes no lead; remove the override",
                    c.contour,
                    contour_name(cs, c.contour - 1)
                )));
            }
        }
        Ok(())
    }

    /// The leads of contour `k` (an index into the contour list), from
    /// the operation's lengths and the override of that contour.
    #[must_use]
    pub fn of(&self, k: usize, lead_in: f64, lead_out: f64) -> ContourLeads {
        let own = self.contours.iter().find(|c| c.contour == k + 1);
        ContourLeads {
            style_in: own.and_then(|c| c.style_in).unwrap_or(self.style_in),
            style_out: own.and_then(|c| c.style_out).unwrap_or(self.style_out),
            lead_in: own.and_then(|c| c.lead_in).unwrap_or(lead_in),
            lead_out: own.and_then(|c| c.lead_out).unwrap_or(lead_out),
            corner_start: own.and_then(|c| c.corner_start).unwrap_or(self.corner_start),
            own: own.is_some(),
        }
    }
}
