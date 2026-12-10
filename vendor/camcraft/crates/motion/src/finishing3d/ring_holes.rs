//! The loops of a waterline level that the ring ladder rides, and the
//! inside walls that it leaves (#5643).
//!
//! The ladder rides the OUTER (ccw) loops of the forbidden-centre region
//! only. A hole of that region is a set of centres farther than r from
//! every facet. Around a buried hole the ring grazes the surface from the
//! far side, the side inside the solid's own material: the cone proved
//! it. At low levels its region is an annulus between the tangent circle
//! that the tool can reach (from outside) and an inner wavefront (from
//! inside), and a walk of the cw inner loop plunged the ball into live
//! material (the 8.58 mm gouge at (7.56, -1.06)). Islands of the model
//! are separate ccw components, never cw holes, so the orientation filter
//! keeps islands and drops those wavefronts.
//!
//! But a cw hole is not always buried. A through window or a pocket open
//! from above gives the same cw hole, and its ring is the window's own
//! wall, which a ball can reach down an open column. The ladder still
//! does not ride it. For a 5-Axis Contour with its band in such a window
//! that left a path that answered `ok` and cut nothing inside the band.
//! A kind that names itself here refuses that level by name instead: a
//! cw hole with an open column from the approach plane is an inside wall
//! that the outside-only ladder would leave. A hole whose every column
//! crosses the solid is the buried wavefront and stays dropped silently.
//!
//! Provenance: first principles over this codebase's own forbidden-centre
//! region and its column law (`support::column_clear`). No vendor
//! material consulted.

use crate::geo2d::{Loop, Region};
use crate::machining2d::GenError;

use super::grid::SupSet;
use super::params::Finish3DParams;
use super::support::column_clear;

/// The ccw loops of `region`, largest first: the rings the ladder rides
/// at tip `z_tip`. With `inside = Some(kind)`, a cw hole that a ball can
/// reach down an open column refuses the level by name (#5643); `None`
/// drops every cw hole, as the ladder always did.
pub(super) fn outer_loops<'a>(
    region: &'a Region,
    p: &Finish3DParams,
    sups: &SupSet,
    z_tip: f64,
    inside: Option<&str>,
) -> Result<Vec<&'a Loop>, GenError> {
    if let Some(kind) = inside
        && let Some((x, y)) = open_hole(region, p, sups, z_tip)
    {
        return Err(GenError::Invalid(format!(
            "{kind} rides the outside of the model only: at Z {z_tip:.3} its band meets an inside wall \
             (a hole or window open from above, at X {x:.3} Y {y:.3}) that it would leave uncut - \
             move the band out of the opening, or machine the inside wall with a 2D Contour or 2D Pocket"
        )));
    }
    let mut loops: Vec<&Loop> = region.loops().iter().filter(|l| l.is_ccw()).collect();
    loops.sort_by(|a, b| b.area().abs().total_cmp(&a.area().abs()));
    Ok(loops)
}

/// A point of a cw hole of `region` whose ball column stands clear from
/// the approach plane down to the level: the inside wall is reachable.
/// The column is the entry test's own (`rings.rs`, `r - tolerance`).
/// A hole smaller than tolerance squared is a sliver of the union, not a
/// wall: a ball centred in it leaves less than the tolerance there.
fn open_hole(region: &Region, p: &Finish3DParams, sups: &SupSet, z_tip: f64) -> Option<(f64, f64)> {
    let r = p.tool_diameter * 0.5;
    let top = p.clearance_z.max(z_tip) + r;
    let lim = r - p.tolerance;
    let floor = p.tolerance * p.tolerance;
    region
        .loops()
        .iter()
        .filter(|l| !l.is_ccw() && l.area().abs() >= floor)
        .find_map(|l| {
            let pts = l.points();
            let stride = (pts.len() / 256).max(1);
            pts.iter()
                .step_by(stride)
                .find(|q| column_clear(q.x, q.y, z_tip + r, top, lim, sups))
                .map(|q| (q.x, q.y))
        })
}
