//! Provenance: fail-closed section-readability and picked-wall laws for 2.5D
//! Z-level contouring; our own code, no vendor material consulted.

use crate::cl::Toolpath;
use crate::geo2d::Point2;
use crate::geometry::Triangle;

use super::super::contour_params::Side;
use super::super::face::GenError;
use super::{Ladder, SAME_LEVEL};

/// Classify an unreadable-section refusal: open, non-manifold and holed slice
/// errors map to [`GenError::Model`]; other slice failures map to
/// [`GenError::Invalid`] (carrying a ghost preview when a partial path exists).
pub(in crate::machining2d) fn unread_error(
    msg: String,
    why: &str,
    partial: Option<&Toolpath>,
) -> GenError {
    if why.contains("open") || why.contains("non-manifold") || why.contains("hole") {
        return GenError::Model(msg);
    }
    match partial {
        Some(p) if !p.moves.is_empty() => GenError::Invalid(msg).with_ghost(p),
        _ => GenError::Invalid(msg),
    }
}

/// Refuse any ring in a non-picked contour band whose depth ladder stopped on
/// an unreadable section (#3518, #4666). Deeper levels are unproven and must
/// neither produce a partial toolpath nor report solid material below.
pub(in crate::machining2d) fn check_band_unread(
    rings: &[Vec<Point2>],
    zs: &[f64],
    lad: &Ladder,
    bottom_z: f64,
) -> Result<(), GenError> {
    for (li, why) in lad.unread.iter().enumerate() {
        let Some(why) = why else { continue };
        let at = rings
            .get(li)
            .and_then(|r| r.first().copied())
            .unwrap_or(Point2::new(0.0, 0.0));
        let k = zs.iter().position(|z| !lad.walks(li, *z)).unwrap_or(0);
        let z_bad = zs.get(k).copied().unwrap_or(bottom_z);
        let skipped: Vec<String> = zs[k..].iter().map(|z| format!("{z:.3}")).collect();
        let stopped = lad.ring(li).last().copied().map_or_else(
            || format!("before first level Z {z_bad:.3}"),
            |z| format!("at Z {z:.3} above Z {z_bad:.3}"),
        );
        let msg = format!(
            "contour ring at ({:.3}, {:.3}) stopped {stopped} (Bottom Z {bottom_z:.3}) - \
             cannot section deeper ({}): {why}",
            at.x,
            at.y,
            skipped.join(", ")
        );
        return Err(unread_error(msg, why, None));
    }
    Ok(())
}

/// The highest part vertex near `ring`: the facets whose XY box comes
/// within `reach` of the ring's XY box. `None` = no part stands near it.
fn local_top(ring: &[Point2], facets: &[Triangle], reach: f64) -> Option<f64> {
    let (mut x0, mut y0, mut x1, mut y1) =
        (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for p in ring {
        (x0, y0, x1, y1) = (x0.min(p.x), y0.min(p.y), x1.max(p.x), y1.max(p.y));
    }
    let (x0, y0, x1, y1) = (x0 - reach, y0 - reach, x1 + reach, y1 + reach);
    facets
        .iter()
        .filter(|t| {
            let xs = [t.a.x, t.b.x, t.c.x];
            let ys = [t.a.y, t.b.y, t.c.y];
            let lo = |v: [f64; 3]| v.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = |v: [f64; 3]| v.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            lo(xs) <= x1 && hi(xs) >= x0 && lo(ys) <= y1 && hi(ys) >= y0
        })
        .flat_map(|t| [t.a.z, t.b.z, t.c.z])
        .filter(|z| z.is_finite())
        .reduce(f64::max)
}

/// #1927, the picked-ring law: a ring the user PICKED must trim its wall
/// at one level at least. The ladder above stops a ring where it stands
/// in the part, but a level at or above the part's top is legal for any
/// ring - nothing stands there - so a ring on the wrong side of its wall
/// (Outside of a hole, Inside of a boss) kept only the top plane and cut
/// air with no word. When the flat ladder asks for a level under the
/// part's top near the ring and the ring walks none, the side the user
/// chose lies in the part at every level: refused by name. When the ring
/// stopped because the part could not be SECTIONED there (the ladder's
/// fail-closed slice error), the refusal names that error and the skipped
/// levels instead - the side is not at fault, even if `local_top` is `None`.
/// A whole-model section never calls this - its rings come from the part itself.
pub(in crate::machining2d) fn picked_law(
    rings: &[Vec<Point2>],
    facets: &[Triangle],
    zs: &[f64],
    lad: &Ladder,
    reach: f64,
    side: Side,
) -> Result<(), GenError> {
    for (li, ring) in rings.iter().enumerate() {
        let at = ring.first().copied().unwrap_or(Point2::new(0.0, 0.0));
        let top = local_top(ring, facets, reach);
        if let Some(Some(why)) = lad.unread.get(li) {
            // A required plane could not be sectioned under the ring.
            // Deeper levels remain unproven even if earlier ones were
            // clear: name the mesh error, not a floor or the chosen side.
            let skipped: Vec<String> = match top {
                Some(t) if zs.iter().any(|&z| z < t - SAME_LEVEL) => zs
                    .iter()
                    .filter(|&&z| z < t - SAME_LEVEL && !lad.walks(li, z))
                    .map(|z| format!("{z:.3}"))
                    .collect(),
                _ => zs
                    .iter()
                    .filter(|&&z| !lad.walks(li, z))
                    .map(|z| format!("{z:.3}"))
                    .collect(),
            };
            let msg = match top {
                Some(t) => format!(
                    "the picked ring at ({:.3}, {:.3}) cannot reach every requested level below \
                     the part top Z {t:.3}: the part cannot be sectioned under it, so no deeper \
                     level is proven clear - levels below skipped ({}): {why}",
                    at.x,
                    at.y,
                    skipped.join(", ")
                ),
                None => format!(
                    "the picked ring at ({:.3}, {:.3}) cannot reach every requested level: \
                     the part cannot be sectioned under it, so no deeper level is proven clear - \
                     levels below skipped ({}): {why}",
                    at.x,
                    at.y,
                    skipped.join(", ")
                ),
            };
            return Err(unread_error(msg, why, None));
        }
        let Some(top) = top else { continue };
        let asks_below = zs.iter().any(|&z| z < top - SAME_LEVEL);
        let trims = lad.ring(li).iter().any(|&z| z < top - SAME_LEVEL);
        if !asks_below || trims {
            continue;
        }
        let what = match side {
            // The side here is the RESOLVED one (the app turns Auto into
            // Inside or Outside first), and a tool containment moves the
            // ring too - so the advice names both, never "use Auto".
            Side::Inside => {
                "the cutter Inside this ring stands in the part material - if the ring bounds material, set Side to Outside; else check the tool containment"
            }
            Side::Outside => {
                "the cutter Outside this ring stands in the part material - if the ring bounds a hole, set Side to Inside; else check the tool containment"
            }
            _ => "the cutter stands in the part material - check Side and the tool containment",
        };
        return Err(GenError::Invalid(format!(
            "the picked ring at ({:.3}, {:.3}) meets its wall at no level below the part top Z {top:.3}: {what}",
            at.x, at.y
        )));
    }
    Ok(())
}
