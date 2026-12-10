//! Whole-model 2D contour (#2672): where the outline grows by more than the
//! tool sweeps, stock over the shoulder stays between the sweeps of the two
//! outlines and can stand as a thin free wall. The contour walks outlines
//! only, so it does not clear that stock; it names it in a note. The moves do
//! not change. Provenance: polygon union, offset and difference from textbook
//! computational geometry; no vendor material consulted.

use crate::geo2d::Region;

use super::contour_entry::say;
use super::contour_params::ContourParams;
use super::contour_whole_fence::Planned;
use super::contour_whole_reach::band_sweep;
use super::face::GenError;

/// Half the width (mm) under which a left strip is offset noise (two slices
/// of one wall tessellate apart by the arc sag), not standing stock.
const NOISE_HALF_WIDTH: f64 = 0.025;

/// The outer outlines of `region`, filled: a bore or a pocket is not a step.
fn filled(region: &Region) -> Result<Region, GenError> {
    let mut out = Region::empty();
    for l in region.loops().iter().filter(|l| l.is_ccw()) {
        out = out.union(&Region::new(vec![l.clone()])?)?;
    }
    Ok(out)
}

/// Add one note when stock over a shoulder is outside every sweep. `walked` is
/// the outline of each depth band from the top down, and `planned` holds the
/// rings that are cut.
///
/// A shoulder is the lower outline minus the upper outline grown by the radial
/// stock and one tool diameter: nearer than that, the stock is in the sweep of
/// the upper ring, or it is the cusp that a round tool leaves in an inside
/// corner.
pub(super) fn say_gap(
    notes: &mut Vec<String>,
    walked: &[Region],
    planned: &[Planned],
    p: &ContourParams,
) -> Result<(), GenError> {
    if walked.len() < 2 {
        return Ok(());
    }
    let r = p.tool_diameter * 0.5;
    let mut cover = Region::empty();
    for pl in planned {
        for (li, l) in pl.band.loops.iter().enumerate() {
            if pl.lad.ring(li).is_empty() {
                continue;
            }
            cover = cover.union(&band_sweep(&Region::new(vec![l.clone()])?, r)?)?;
        }
    }
    for pair in walked.windows(2) {
        let [upper, lower] = pair else { continue };
        let reach = filled(upper)?.offset(p.stock_to_leave + p.tool_diameter)?;
        let left = filled(lower)?.difference(&reach)?.difference(&cover)?.offset(-NOISE_HALF_WIDTH)?;
        let Some(at) = left.loops().iter().find_map(|l| l.points().first()) else { continue };
        say(
            notes,
            format!(
                "whole-model contour: stock stays near ({:.3}, {:.3}) between the sweeps of two outlines, up to \
                 Top Z {:.3} - the contour does not clear it, and a thin wall there can break off",
                at.x, at.y, p.top_z
            ),
        );
        break;
    }
    Ok(())
}
