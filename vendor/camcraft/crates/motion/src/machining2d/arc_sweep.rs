//! Chord-sweep verification for 2D arc fitting (`arcs::arc_over`).
//!
//! Provenance: circular arc sagitta bound (`cos(step / 2) >= 1 - tol / r`,
//! elementary plane geometry); no vendor material consulted.

use std::f64::consts::PI;

use crate::geo2d::Point2;

use super::ring::dist;

/// Maximum chord length and retreat (mm) of a backward step the arc fitter
/// forgives as integer-lattice rounding noise (`geo2d::SCALE = 1e6`, 1 unit =
/// 1e-6 mm). Five lattice units absorbs single and diagonal micro-jogs from
/// polygon booleans and offsets while staying 200x below the 1 um CL lattice
/// and 2000x below `ARC_FIT_TOL` (#5309).
pub(super) const ARC_MICRO_BACKSTEP: f64 = 5e-6;

/// Verified net angular sweep of `run` around `(c, r)` in direction `ccw`,
/// or `None` when any chord exceeds the sagitta bound `tol` or retreats past
/// the sub-lattice micro-backstep allowance.
///
/// A genuine backward step wraps through `rem_euclid(2 * PI)` to near a full
/// turn and fails the sagitta bound. A sub-lattice jitter step (at most
/// `min(ARC_MICRO_BACKSTEP, tol * 1e-2)` in both chord length and cumulative
/// retreat behind the furthest forward angle reached) is subtracted from the
/// net sweep instead of splitting the arc on last-bit platform differences.
pub(super) fn checked_sweep(
    run: &[Point2],
    c: Point2,
    r: f64,
    ccw: bool,
    tol: f64,
) -> Option<f64> {
    let sag_bound = 1.0 - tol / r;
    let micro_back = ARC_MICRO_BACKSTEP.min(tol * 1e-2);
    let mut total = 0.0;
    let mut peak = 0.0_f64;
    for w in run.windows(2) {
        let t0 = (w[0].y - c.y).atan2(w[0].x - c.x);
        let t1 = (w[1].y - c.y).atan2(w[1].x - c.x);
        let step = if ccw { t1 - t0 } else { t0 - t1 };
        if !step.is_finite() {
            return None;
        }
        let step = step.rem_euclid(2.0 * PI);
        if (step * 0.5).cos() < sag_bound {
            let back = 2.0 * PI - step;
            let d = dist(w[0], w[1]);
            let next = total - back;
            if back <= 0.5 * PI && d <= micro_back && (peak - next) * r <= micro_back {
                total = next;
                continue;
            }
            return None;
        }
        total += step;
        peak = peak.max(total);
    }
    if total <= 0.0 || peak > 2.0 * PI + tol / r {
        return None;
    }
    Some(total)
}

/// True when each of the `k` pieces that `arcs::fit_arcs_sided` posts for
/// `run` (split at `len * m / k`, `0 < m < k`) sweeps forward from its own
/// endpoints, and the pieces add up to the checked `total`.
///
/// `checked_sweep` forgives a micro-backstep on the net sweep of the whole
/// run, but the control reads each posted piece from its own endpoints: a
/// piece that holds only jitter vertices can end behind its start, and its
/// own sweep then wraps to a near-full circle in the wrong place (#5357).
/// Such a piece adds about `2 * PI` to the sum, so the sum check refuses it;
/// a piece with no sweep at all is refused too.
pub(super) fn pieces_advance(
    run: &[Point2],
    c: Point2,
    r: f64,
    ccw: bool,
    tol: f64,
    total: f64,
    k: usize,
) -> bool {
    let last = run.len().saturating_sub(1);
    let k = k.max(1);
    let mut sum = 0.0;
    let mut from = 0usize;
    for m in 1..=k {
        let to = if m == k { last } else { last * m / k };
        let (Some(a), Some(b)) = (run.get(from), run.get(to)) else {
            return false;
        };
        let t0 = (a.y - c.y).atan2(a.x - c.x);
        let t1 = (b.y - c.y).atan2(b.x - c.x);
        let step = if ccw { t1 - t0 } else { t0 - t1 };
        if !step.is_finite() {
            return false;
        }
        let step = step.rem_euclid(2.0 * PI);
        if step <= 0.0 {
            return false;
        }
        sum += step;
        from = to;
    }
    (sum - total).abs() <= tol / r
}
