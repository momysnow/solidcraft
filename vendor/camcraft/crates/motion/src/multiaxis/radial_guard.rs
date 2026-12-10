//! The #3490 review's ONE law for the radial band: after band selection
//! or trim, the WHOLE kept cut ladder is checked end to end. Every cut
//! tip must stand inside the stated band by its REAL radius, or the
//! operation refuses and names the move and its radius.
//!
//! A tip whose ball center crosses the axis stands at `|rho|`, never at
//! 0: the real-radius read is the same one every band decision uses, so a
//! clamp cannot call a crossed tip covered. The guard sits at the
//! selector's door in the generator, which a stale or hand-edited
//! project file cannot bypass, and it runs after selection rather than
//! on one span. Rapids are air and stay with the envelope law; the kept
//! Feed/Plunge tips are the band's law. A Feed is read along every chord
//! of its polyline, not just at its two record ends (#3490 review F1).
//!
//! Provenance: the Prime Directive's "correct, or visibly refused",
//! applied to the band of cylinders from public turning practice. Nothing
//! of any vendor's consulted.

use crate::cl::{MoveKind, Toolpath};
use crate::geometry::Point3;
use crate::machining2d::{ARC_FIT_TOL, GenError};

use super::radial_band::chord_extremum;
use super::radial_band::band_text;

/// The error budget of the band-edge solves (ternary search and bisection)
/// and of the plan: a tip on a closed edge stands inside the band.
pub(super) const EDGE_TOL: f64 = 1e-3;

/// Check every kept cut tip of `path` against the closed band `lo`..=`hi`.
/// `rho` is the SIGNED radius in the selector's own frame; the guard reads
/// its absolute value, the same real radius the band decisions read.
/// `kind` names the operation.
pub(super) fn guard_band(
    path: &Toolpath,
    band: (f64, f64),
    rho: &dyn Fn(f64, f64, f64) -> f64,
    kind: &str,
) -> Result<(), GenError> {
    let (lo, hi) = band;
    let span = format!("{} mm", band_text(lo, hi));
    let check = |i: usize, p: Point3, r: f64| -> Result<(), GenError> {
        if !(r >= lo - EDGE_TOL && r <= hi + EDGE_TOL) {
            return Err(GenError::invalid_at(
                format!(
                    "{kind}: its band {span} about the bar's axis refuses cut move {i}: the tip stands at radius {r:.3} mm, outside the band"
                ),
                p,
            ));
        }
        Ok(())
    };
    for (i, m) in path.moves.iter().enumerate() {
        match m.kind {
            // A kept Feed is cut along its whole polyline. The signed rho
            // is convex on each chord, so the peaks of |rho| are at its
            // ends and at the signed minimum - and a dip of that minimum
            // to or below zero with an end at or above zero reaches the
            // real radius 0 (two crossings when both ends are positive).
            // Read all of them, never only the two record ends (#3490
            // review F1 and B1).
            MoveKind::Feed => {
                for (a, b) in m.segments3(ARC_FIT_TOL) {
                    let (mid, reaches_zero) = chord_extremum(&a, &b, rho);
                    check(i, a, rho(a.x, a.y, a.z).abs())?;
                    check(i, mid, rho(mid.x, mid.y, mid.z).abs())?;
                    check(i, b, rho(b.x, b.y, b.z).abs())?;
                    if reaches_zero && lo > 0.0 {
                        check(i, mid, 0.0)?;
                    }
                }
            }
            // A Plunge lands on a cut tip; its start is relink air.
            MoveKind::Plunge => {
                let p = m.to;
                check(i, p, rho(p.x, p.y, p.z).abs())?;
            }
            MoveKind::Rapid => {}
        }
    }
    Ok(())
}

#[cfg(test)]
#[path = "radial_guard_tests.rs"]
mod tests;
