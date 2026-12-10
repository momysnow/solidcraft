//! lid.rs - the smooth lid over a closed opening (#5587): a
//! thin-plate spline interpolated from the rim's sampled surface
//! heights, so the lid over the opening continues the surrounding
//! surface instead of planing flat across the gap.
//!
//! Provenance: the thin-plate spline is published literature (Duchon,
//! "Splines minimizing rotation-invariant semi-norms in Sobolev
//! spaces", 1977; Bookstein, "Principal warps", IEEE Transactions on
//! Pattern Analysis and Machine Intelligence, 1989): the
//! bend-minimising interpolant `f(p) = a0 + a1·x + a2·y + Σ wᵢ·U(|p −
//! pᵢ|)` with `U(r) = r²·ln r`, reproducing affine data exactly. The
//! dense solve, the rim walk, the rim floor and the lid mesh below are
//! our own, written from geometry, not from any vendor's code or
//! output.
//!
//! ## The laws here
//!
//! - **The rim is the anchor.** The samples come from real surface
//!   just outside the footprint (`fill.rs`'s rim walk), so the fit is
//!   held by the model, never by the hole's own lip or by a raised
//!   level of the closing.
//! - **C0 at the rim.** The fit is interpolating: it must re-read
//!   every sampled rim height to a hair before it is used (`C0_HOLD`).
//!   A fit that misses keeps the flat lid.
//! - **Never below the rim.** Every lid height is clamped to the rim's
//!   lowest sampled height: a lid below the rim gouges the part at the
//!   edge - the one hard refusal-class constraint of #5587. The
//!   swept-ball guard stays the backstop that judges the real model.
//! - **Never above the rim.** An interpolating fit can still overshoot
//!   the rim between anchors, and a lid above the rim sends the ball
//!   through air above the part, leaving the rim's high side uncut.
//!   The clamp is the GLOBAL BAND: every lid height is clamped never
//!   below the component's lowest sampled height and never above its
//!   highest sampled height. Between two mid-height anchors the fit
//!   may pass above the LOCAL rim line - over the opening's interior
//!   that is inside the opening's air, and the lid stays smooth with
//!   the roof - but it never rises above the component's highest
//!   sample: air-ride above the part's rim maximum is what leaves
//!   uncut material. That is the constraint the counted review of
//!   #5694 states (the rim's highest sample, not the local rim line);
//!   an earlier design call took the upper clamp local (the max of the
//!   two nearest anchors near the rim), which pinned interior vertices
//!   to a low anchor's level on a sloped roof and was replaced.
//! - **One mesh, no steps.** The lid is one height per footprint
//!   vertex, emitted as two triangles per lid cell: C0 across every
//!   shared edge, so no step edge costs the ball its seat.
//! - **The flat fallback.** A rim whose sampled heights span past
//!   [`LID_SPAN_TOL`], a rim wider than the solve takes
//!   ([`LID_SAMPLES_CAP`]), a rim too sparse to fit, or a fit that
//!   misses the rim keeps the flat lid at the opening's highest closed
//!   level - the shipped behaviour, safe on a landform where the fit's
//!   own overshoot is not held by the sampling.

use super::fill::Grid;
use crate::geometry::{Point3, Triangle};
use crate::machining2d::GenError;

/// A rim whose sampled heights span more than this (mm) is a
/// landform, not a hole's lip: the fit's overshoot on such a slope is
/// not held by the sampling, so the opening keeps the flat lid.
pub(crate) const LID_SPAN_TOL: f64 = 2.0;

/// A rim with more sampled cells than this keeps the flat lid: the
/// dense solve would outrun the pass for a surface the ball reads the
/// same either way.
pub(crate) const LID_SAMPLES_CAP: usize = 512;

/// The C0 hold: after the solve, the fit must re-read every sampled
/// rim height to this accuracy (mm), or it has not anchored on the
/// surface and the lid stays flat.
const C0_HOLD: f64 = 1e-6;

/// The interpolating thin-plate spline through `samples`
/// (`(x, y, height)`): `f(p) = a0 + a1·x + a2·y + Σ wᵢ·U(|p − pᵢ|)`,
/// `U(r) = r²·ln r`. Coordinates are centred and scaled to the rim's
/// own span first, so the solve's conditioning does not follow the
/// model's size.
struct Fit {
    centre: (f64, f64),
    scale: f64,
    pts: Vec<(f64, f64)>,
    w: Vec<f64>,
    poly: [f64; 3],
}

impl Fit {
    /// `None` when the samples cannot carry a fit: bunched to a point,
    /// collinear enough to degenerate the system, or a solve that
    /// failed. The caller keeps the flat lid.
    fn new(samples: &[(f64, f64, f64)]) -> Option<Fit> {
        let n = samples.len();
        let cx = samples.iter().map(|s| s.0).sum::<f64>() / n as f64;
        let cy = samples.iter().map(|s| s.1).sum::<f64>() / n as f64;
        let scale =
            samples.iter().map(|s| (s.0 - cx).hypot(s.1 - cy)).fold(0.0_f64, f64::max);
        if !(scale.is_finite() && scale > 1e-9) {
            return None;
        }
        let m = n + 3;
        let pts: Vec<(f64, f64)> =
            samples.iter().map(|s| ((s.0 - cx) / scale, (s.1 - cy) / scale)).collect();
        let mut a = vec![0.0; m * m];
        let mut b = vec![0.0; m];
        for (i, &(ui, vi)) in pts.iter().enumerate() {
            for (j, &(uj, vj)) in pts.iter().enumerate() {
                let r = (ui - uj).hypot(vi - vj);
                a[i * m + j] = if r > 0.0 { r * r * r.ln() } else { 0.0 };
            }
            a[i * m + n] = 1.0;
            a[i * m + n + 1] = ui;
            a[i * m + n + 2] = vi;
            b[i] = samples[i].2;
        }
        for (j, &(uj, vj)) in pts.iter().enumerate() {
            a[n * m + j] = uj;
            a[(n + 1) * m + j] = vj;
            a[(n + 2) * m + j] = 1.0;
        }
        solve(&mut a, &mut b, m)?;
        if !b.iter().all(|v| v.is_finite()) {
            return None;
        }
        Some(Fit {
            centre: (cx, cy),
            scale,
            pts,
            w: b[..n].to_vec(),
            poly: [b[n], b[n + 1], b[n + 2]],
        })
    }

    /// The fitted height at `(x, y)` in model coordinates.
    fn at(&self, x: f64, y: f64) -> f64 {
        let (u, v) = ((x - self.centre.0) / self.scale, (y - self.centre.1) / self.scale);
        let mut z = self.poly[0] + self.poly[1] * u + self.poly[2] * v;
        for (&(pu, pv), &wi) in self.pts.iter().zip(&self.w) {
            let r = (u - pu).hypot(v - pv);
            if r > 0.0 {
                z += wi * r * r * r.ln();
            }
        }
        z
    }
}

/// Gaussian elimination with partial pivoting, in place on the
/// augmented system `a · x = b` of side `m`. `None` on a singular or
/// non-finite system: the caller keeps the flat lid.
fn solve(a: &mut [f64], b: &mut [f64], m: usize) -> Option<()> {
    for col in 0..m {
        let (mut piv, mut best) = (col, a[col * m + col].abs());
        for r in col + 1..m {
            let v = a[r * m + col].abs();
            if v > best {
                best = v;
                piv = r;
            }
        }
        if !(best > 1e-10 && best.is_finite()) {
            return None;
        }
        if piv != col {
            for c in 0..m {
                a.swap(col * m + c, piv * m + c);
            }
            b.swap(col, piv);
        }
        let d = a[col * m + col];
        for r in col + 1..m {
            let f = a[r * m + col] / d;
            if f != 0.0 {
                for c in col..m {
                    a[r * m + c] -= f * a[col * m + c];
                }
                b[r] -= f * b[col];
            }
        }
    }
    for r in (0..m).rev() {
        let mut acc = b[r];
        for c in r + 1..m {
            acc -= a[r * m + c] * b[c];
        }
        b[r] = acc / a[r * m + r];
        if !b[r].is_finite() {
            return None;
        }
    }
    Some(())
}

/// Stamp the smooth lid's heights into `field` over the footprint's
/// vertices: the fit at each vertex, clamped to the rim's sampled
/// band - never below the rim's lowest sampled height, never above its
/// highest (see the laws above). Vertices an earlier lid set stand.
/// `false` when the rim cannot carry the fit (see the laws above): the
/// caller keeps the flat lid.
pub(crate) fn stamp_smooth(
    grid: &Grid,
    samples: &[(usize, f64)],
    lid: &[bool],
    field: &mut [f64],
) -> bool {
    if samples.len() < 4 || samples.len() > LID_SAMPLES_CAP {
        return false;
    }
    let (lo, hi) = samples
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &(_, z)| (lo.min(z), hi.max(z)));
    let span = hi - lo;
    if span > LID_SPAN_TOL || !span.is_finite() {
        return false;
    }
    let pts: Vec<(f64, f64, f64)> = samples
        .iter()
        .map(|&(k, z)| {
            let (x, y) = grid.centre(k);
            (x, y, z)
        })
        .collect();
    let Some(fit) = Fit::new(&pts) else {
        return false;
    };
    for &(x, y, z) in &pts {
        let residual = (fit.at(x, y) - z).abs();
        if residual > C0_HOLD || !residual.is_finite() {
            return false;
        }
    }
    let s = grid.cell;
    // The band clamp (the law above): the fit's own height, held
    // inside the component's sampled band. No distance rule and no
    // jump: the clamp is smooth with the roof everywhere, and it never
    // lifts the fit (it only ever cuts), so the below-clamp stays the
    // one guard at the low side.
    for j in 0..grid.ny {
        for i in 0..grid.nx {
            if !lid[j * grid.nx + i] {
                continue;
            }
            for (vi, vj) in [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)] {
                let v = vj * (grid.nx + 1) + vi;
                if field[v].is_nan() {
                    let z = fit.at(grid.x0 + vi as f64 * s, grid.y0 + vj as f64 * s);
                    field[v] = z.min(hi).max(lo);
                }
            }
        }
    }
    true
}

/// Stamp the flat fallback: every still-unset vertex of the footprint
/// at the opening's highest closed level.
pub(crate) fn stamp_flat(grid: &Grid, lid: &[bool], top: f64, field: &mut [f64]) {
    for j in 0..grid.ny {
        for i in 0..grid.nx {
            if !lid[j * grid.nx + i] {
                continue;
            }
            for (vi, vj) in [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)] {
                let v = vj * (grid.nx + 1) + vi;
                if field[v].is_nan() {
                    field[v] = top;
                }
            }
        }
    }
}

/// The lid mesh: one two-triangle quad per lid cell, its corners at
/// the stamped vertex heights - C0 across every shared edge, never a
/// step. An unset or non-finite corner is a bug upstream and is
/// refused by name, never passed on silently.
pub(crate) fn emit(
    grid: &Grid,
    lid: &[bool],
    field: &[f64],
    out: &mut Vec<Triangle>,
) -> Result<(), GenError> {
    let s = grid.cell;
    for j in 0..grid.ny {
        for i in 0..grid.nx {
            if !lid[j * grid.nx + i] {
                continue;
            }
            let z = |vi: usize, vj: usize| field[vj * (grid.nx + 1) + vi];
            let corners = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
            if corners.iter().any(|&(vi, vj)| !z(vi, vj).is_finite()) {
                return Err(GenError::Invalid(
                    "the land lid left a vertex unset over an opening - its fit did not cover the footprint".into(),
                ));
            }
            let (xa, ya) = (grid.x0 + i as f64 * s, grid.y0 + j as f64 * s);
            let (xb, yb) = (xa + s, ya + s);
            let p = |x: f64, y: f64, zz: f64| Point3::new(x, y, zz);
            out.push(Triangle::new(
                p(xa, ya, z(i, j)),
                p(xb, ya, z(i + 1, j)),
                p(xb, yb, z(i + 1, j + 1)),
            ));
            out.push(Triangle::new(
                p(xa, ya, z(i, j)),
                p(xb, yb, z(i + 1, j + 1)),
                p(xa, yb, z(i, j + 1)),
            ));
        }
    }
    Ok(())
}
