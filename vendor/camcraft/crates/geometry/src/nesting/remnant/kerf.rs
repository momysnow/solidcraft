//! The kerf of the final-phase cuts as a region (#4588): what the Region proof intersects with the parts.
//! Provenance: the buffer of a polyline (a Minkowski sum with a disc), general computational geometry; our own code.

use super::FinalCut;
use crate::geo2d::{GeoError, Loop, Point2, Region};

/// Half the width (mm) of the strip that stands for a centre line
/// before the round offset grows it to the kerf.
const HAIR: f64 = 0.002;
/// The chords of a round offset lie inside the true arc by up to this
/// much (mm, [`crate::geo2d`]'s arc tolerance); the kerf is grown by it
/// so that the region never understates the cut.
const FLATTEN: f64 = 0.005;
/// A segment shorter than this (mm) has no direction to offset.
const MIN_SEGMENT: f64 = 1e-6;

/// The material that `cuts` remove with a kerf `kerf` mm wide: each
/// centre line grown by the kerf radius, round at its ends and corners.
/// The region covers the true kerf: it is never smaller.
pub fn kerf_region(cuts: &[FinalCut], kerf: f64) -> Result<Region, GeoError> {
    if !(kerf.is_finite() && kerf * 0.5 > HAIR) {
        return Err(GeoError::Invalid(format!(
            "the kerf width must be more than {} mm (it is {kerf})",
            2.0 * HAIR
        )));
    }
    let mut strips: Vec<Loop> = Vec::new();
    for cut in cuts {
        for w in cut.points.windows(2) {
            let (a, b) = (w[0], w[1]);
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let len = dx.hypot(dy);
            if !len.is_finite() {
                return Err(GeoError::Invalid("a cut carries a non-finite point".into()));
            }
            if len < MIN_SEGMENT {
                continue;
            }
            // The left normal, HAIR long: the strip runs counter-clockwise.
            let (nx, ny) = (-dy / len * HAIR, dx / len * HAIR);
            strips.push(Loop::new(vec![
                Point2::new(a.x - nx, a.y - ny),
                Point2::new(b.x - nx, b.y - ny),
                Point2::new(b.x + nx, b.y + ny),
                Point2::new(a.x + nx, a.y + ny),
            ])?);
        }
    }
    if strips.is_empty() {
        return Ok(Region::empty());
    }
    Region::union_all(strips)?.offset(kerf * 0.5 - HAIR + FLATTEN)
}
