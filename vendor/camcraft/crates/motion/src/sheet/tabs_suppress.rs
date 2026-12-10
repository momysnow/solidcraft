//! Suppressed automatic tabs (#5169): a stated world XY removes the one
//! automatic tab whose gap middle stands nearest it, so a user can drop
//! one badly placed tab and keep the others where they were laid.
//!
//! Provenance: general sheet-cutting practice (the SheetCam and
//! LightBurn manuals describe removing single automatic tabs, behaviour
//! only) over the gaps of [`super::tabs`]. Our own code.

use crate::geo2d::Point2;
use crate::machining2d::GenError;

use super::ring::dist;
use super::tabs::Gap;
use super::Voice;

/// Remove from `out` (the gaps of each contour) the automatic tab that
/// each point of `at` names: the automatic gap whose middle stands
/// nearest the point, no farther than `reach` mm. A point that names no
/// automatic tab, or a tab that another point already names, is refused
/// by name: a stale suppression never passes silently.
pub(super) fn apply(out: &mut [Vec<Gap>], at: &[Point2], reach: f64, v: Voice) -> Result<(), GenError> {
    let mut hits: Vec<(usize, usize, usize)> = Vec::with_capacity(at.len());
    for (i, p) in at.iter().enumerate() {
        let no = i + 1;
        let best = out
            .iter()
            .enumerate()
            .flat_map(|(k, gaps)| gaps.iter().enumerate().filter(|(_, g)| g.auto).map(move |(j, g)| (k, j, dist(*p, g.mid))))
            .min_by(|a, b| a.2.total_cmp(&b.2));
        let Some((k, j, _)) = best.filter(|b| b.2.is_finite() && b.2 <= reach) else {
            return Err(v.invalid(format!(
                "suppressed tab {no} at X{:.3} Y{:.3} names no automatic tab within {reach:.3} mm - remove it, or state the middle of an automatic tab",
                p.x, p.y
            )));
        };
        if let Some(&(_, _, first)) = hits.iter().find(|h| h.0 == k && h.1 == j) {
            return Err(v.invalid(format!("suppressed tabs {first} and {no} name the same automatic tab - keep one of them")));
        }
        hits.push((k, j, no));
    }
    for (k, gaps) in out.iter_mut().enumerate() {
        let mut j = 0;
        gaps.retain(|_| {
            let keep = !hits.iter().any(|h| h.0 == k && h.1 == j);
            j += 1;
            keep
        });
    }
    Ok(())
}
