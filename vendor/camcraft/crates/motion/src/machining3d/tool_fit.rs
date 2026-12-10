//! #4739: the 3-D ladder's level fit by the tool's true tip, and the
//! note that names each level the ladder skips. Provenance: the
//! profile of a ball or a bull-nose tip (a quarter circle of the corner
//! radius about a point `r - c` off the axis, `c` over the tip) is
//! plain solid geometry; the sampled band bound below is our own
//! construction over the islands law of `rest`. No vendor material
//! consulted.
//!
//! ## The law
//!
//! The flat law erodes the level's target (the open area at the tip
//! plane `z`, read at `z - a` for the axial leave `a`) by `r + s`, the
//! tool radius and the radial leave. That is exact for a square end:
//! its full radius stands at the tip. A ball or a bull nose is
//! narrower there. With the corner radius `c`, the tool offset by the
//! leave `s` has, at the height `t` over the tip, the guard radius
//!
//! ```text
//! g(t) = (r - c) + sqrt((c + s)^2 - (c - t)^2)   for -s <= t <= c
//! g(t) = r + s                                    for t >= c
//! ```
//!
//! The islands only grow as the plane falls (`rest::level_target`), so
//! on a band `[t_k, t_k+1]` of tip heights the material is inside the
//! islands at `z + t_k`, and the guard is at most `g(t_k+1)`. The centre
//! area is then the intersection of the targets at `z + t_k`, each
//! eroded by `g(t_k+1)`, over bands from `t_0 = -a` up to `t_n = c`.
//! Above `c` the tool is a cylinder of radius `r + s`, inside the last
//! term. Every point of that area keeps the whole guard clear of the
//! islands: the bound can only refuse room, never invent it. The bands
//! are equal steps of the guard radius (at most [`FIT_STEP`]), so the
//! area comes within one step of the true one at every height.
//!
//! The area at a plane is also legal at every plane above it (each
//! target only grows as the plane rises): the superset law that the
//! entry arms read holds as it does for the flat law.
//!
//! ## A flute shorter than the corner (#4976)
//!
//! The arc is the tool only inside the flute. With a flute length
//! `f < c` the body stands from the height `f`, and its bottom edge,
//! offset by the leave, reaches down to `f - s`. A band whose top is
//! over `f - s` takes the full guard `r + s`: the body is never wider
//! than that in this law, so the bound again only refuses room.
//!
//! The flat law stays the answer wherever it leaves room. Only a level
//! that the flat law finds empty is read again by the tip, so every
//! level that cut before keeps its moves.

use super::params::Pocket3DParams;
use super::rest::level_target;

use crate::cl::PathBuilder;
use crate::geo2d::Region;
use crate::geometry::Triangle;
use crate::machining2d::GenError;

/// The largest step of the guard radius between two tip samples (mm).
/// The centre area comes within this distance of the true one.
pub const FIT_STEP: f64 = 0.05;

/// The most tip samples for one level: a tip of more than 3.2 mm corner
/// radius (plus leave) takes coarser steps, never more slices.
const MAX_SAMPLES: usize = 64;

/// The first words of the note that names the skipped levels.
pub const SKIPPED_LEVELS: &str = "3D Pocket skipped levels that are too narrow";

/// The cutter-centre area of the level at `z` whose target (read at
/// `z - axial_leave`) is `target`: the flat law, and where it leaves no
/// room and the tool has a corner radius, the law of its true tip.
pub(super) fn center(
    facets: &[Triangle],
    footprint: &Region,
    p: &Pocket3DParams,
    z: f64,
    axial_leave: f64,
    target: &Region,
) -> Result<Region, GenError> {
    let r = p.tool_diameter * 0.5;
    let flat = target.offset(-(r + p.stock_to_leave))?;
    let c = p.links.approach.tool_corner.min(r);
    if !flat.is_empty() || c.is_nan() || c <= 0.0 {
        return Ok(flat);
    }
    // #4976: the arc ends at the flute; over it the guard is full.
    let flute = p.links.approach.tool_flute;
    let full_from = if flute < c { flute - p.stock_to_leave } else { f64::INFINITY };
    let band = Band { facets, footprint, z, r, c, s: p.stock_to_leave, a: axial_leave.max(0.0), full_from };
    band.center(target)
}

/// One level's tip read: the plane, the tool and its leaves.
struct Band<'a> {
    facets: &'a [Triangle],
    footprint: &'a Region,
    z: f64,
    r: f64,
    c: f64,
    s: f64,
    a: f64,
    /// The tip height over which the guard is the full `r + s`.
    full_from: f64,
}

impl Band<'_> {
    fn center(&self, target: &Region) -> Result<Region, GenError> {
        let cs = self.c + self.s;
        // The guard's corner term at the lowest read, `t_0 = -a`.
        let ca = self.c + self.a;
        let u0 = (cs * cs - ca * ca).max(0.0).sqrt();
        let span = cs - u0;
        let steps = (span / FIT_STEP).ceil();
        let n = if steps.is_finite() && steps >= 1.0 { (steps as usize).min(MAX_SAMPLES) } else { 1 };
        let u = |k: usize| u0 + span * k as f64 / n as f64;
        // The tip height of the guard radius `(r - c) + uk`.
        let height = |uk: f64| self.c - (cs * cs - uk * uk).max(0.0).sqrt();
        // The top band first: it holds the full radius, so a level that
        // the flat law refused for walls alone is refused after one read.
        let mut out: Option<Region> = None;
        for k in (0..n).rev() {
            let top = u(k + 1);
            let guard = if height(top) > self.full_from { self.r + self.s } else { (self.r - self.c) + top };
            let read;
            let at = if k == 0 {
                target
            } else {
                read = level_target(self.facets, self.footprint, self.z + height(u(k)))?;
                &read
            };
            let term = at.offset(-guard)?;
            let acc = match out {
                None => term,
                Some(o) => o.intersect(&term)?,
            };
            if acc.is_empty() {
                return Ok(acc);
            }
            out = Some(acc);
        }
        Ok(out.unwrap_or_default())
    }
}

/// The levels a ladder skipped because the tool and its leave do not
/// fit, kept for one note.
#[derive(Default)]
pub(super) struct Skipped {
    zs: Vec<f64>,
}

impl Skipped {
    pub(super) fn level(&mut self, z: f64) {
        self.zs.push(z);
    }

    pub(super) fn any(&self) -> bool {
        !self.zs.is_empty()
    }

    /// Name each skipped level and the reason on the path. Not a held
    /// warning: no move is unsafe (decision #4739), but the material
    /// that stays must never read as a clean result.
    pub(super) fn say(&self, b: &mut PathBuilder, p: &Pocket3DParams) {
        if self.zs.is_empty() {
            return;
        }
        let list: Vec<String> = self.zs.iter().map(|&z| format!("Z{}", mm(z))).collect();
        b.note(format!(
            "{SKIPPED_LEVELS} for the {} mm tool and {} mm stock to leave. Material stays at these levels: {}",
            p.tool_diameter,
            p.stock_to_leave,
            list.join(", "),
        ));
    }
}

/// A level's Z to the micron, with no trailing zeros.
fn mm(z: f64) -> String {
    let s = format!("{z:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.into() }
}

#[cfg(test)]
mod tests {
    use super::mm;

    #[test]
    fn a_level_z_reads_without_trailing_zeros() {
        assert_eq!(mm(15.0), "15");
        assert_eq!(mm(20.0), "20");
        assert_eq!(mm(14.1), "14.1");
        assert_eq!(mm(-2.25), "-2.25");
        assert_eq!(mm(-0.0001), "0");
    }
}
