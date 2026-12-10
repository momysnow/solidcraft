// Provenance: clean-room Paden-Kahan subproblems 1 and 2 from Murray, Li and Sastry (1994),
// "A Mathematical Introduction to Robotic Manipulation", ch. 3; class mapping per
// docs/decisions/4597-rotary-chain-solver.md section 3.2.

//! Tool-axis orientation for the three layout classes in one closed form (#4597).
//!
//! Each class reduces to subproblem 2: find `t1`, `t2` with `R(w1, t1) R(w2, t2) p = q`.
//!
//! | class | equation | w1, w2, p, q |
//! |---|---|---|
//! | table/table | `T1(φ1) T2(φ2) u = s` | T1, T2, u, s |
//! | head/head | `u = H1(φ1) H2(φ2) s` | H1, H2, s, u |
//! | head/table | `T(φt) u = H(φh) s`, so `H(−φh) T(φt) u = s` | H (t1 = −φh), T, u, s |

use super::chain::{LayoutClass, RotaryChain, Side};
use super::math::{add, cross, dot, norm, rodrigues, scale, sub};
use super::types::KinematicsError;

/// `γ²` below this counts as one (touching) solution.
const TOUCH_TOL: f64 = 1e-12;

/// One orientation solution as physical rotations (rad) of the two rotaries, in chain order.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrientCandidate {
    /// Physical rotation of each rotary about its home axis (rad).
    pub phi: [f64; 2],
    /// True when the tool axis is inside the pole tolerance: the turn rotary keeps the given
    /// hold angle and the candidate is the one continuous solution.
    pub at_pole: bool,
}

/// Subproblem 1: the rotation `t` about unit `w` with `R(w, t) p = q`, or `None` when `p` is
/// parallel to `w` (the angle is undefined).
#[must_use]
pub fn subproblem1(w: [f64; 3], p: [f64; 3], q: [f64; 3], sin_tol: f64) -> Option<f64> {
    let pp = sub(p, scale(w, dot(w, p)));
    let qp = sub(q, scale(w, dot(w, q)));
    if norm(pp) <= sin_tol * norm(p).max(f64::MIN_POSITIVE) || norm(qp) <= sin_tol * norm(q).max(f64::MIN_POSITIVE) {
        return None;
    }
    Some(dot(w, cross(pp, qp)).atan2(dot(pp, qp)))
}

/// Subproblem 2: every `(t1, t2)` with `R(w1, t1) R(w2, t2) p = q`, for unit `w1` not parallel
/// to `w2` and unit `p`, `q`. Empty when no solution exists. Neither angle may be undefined
/// here: the caller handles the poles first.
#[must_use]
pub fn subproblem2(w1: [f64; 3], w2: [f64; 3], p: [f64; 3], q: [f64; 3]) -> Vec<(f64, f64)> {
    // The intermediate point c = R(w2, t2) p = R(w1, -t1) q keeps w2·p and w1·q:
    // c = α w1 + β w2 + γ (w1 × w2).
    let c12 = dot(w1, w2);
    let den = c12 * c12 - 1.0;
    let alpha = (c12 * dot(w2, p) - dot(w1, q)) / den;
    let beta = (c12 * dot(w1, q) - dot(w2, p)) / den;
    let w1xw2 = cross(w1, w2);
    let n2 = dot(w1xw2, w1xw2);
    let gamma2 = (dot(p, p) - alpha * alpha - beta * beta - 2.0 * alpha * beta * c12) / n2;
    let base = add(scale(w1, alpha), scale(w2, beta));
    // A tiny positive γ² is two real, nearly equal solutions (an axis just off the pole); it is
    // never rounded to zero, which would put c on the axis and lose the turn angle.
    let gammas: Vec<f64> = if gamma2 < -TOUCH_TOL {
        Vec::new()
    } else if gamma2 <= 0.0 {
        vec![0.0]
    } else {
        let g = gamma2.sqrt();
        vec![g, -g]
    };
    let mut out = Vec::with_capacity(gammas.len());
    for g in gammas {
        let c = add(base, scale(w1xw2, g));
        // Neither p nor q is parallel to its axis here, so c is not either.
        if let (Some(t2), Some(t1)) = (subproblem1(w2, p, c, 0.0), subproblem1(w1, c, q, 0.0)) {
            out.push((t1, t2));
        }
    }
    out
}

/// The subproblem-2 setup of a class: (index of the rotary for `t1`, index for `t2`, sign that
/// maps `t1` to that rotary's physical rotation, p, q).
fn setup(chain: &RotaryChain, u: [f64; 3]) -> (usize, usize, f64, [f64; 3], [f64; 3]) {
    let s = chain.spindle_axis;
    match chain.class {
        LayoutClass::TableTable => (0, 1, 1.0, u, s),
        LayoutClass::HeadHead => (0, 1, 1.0, s, u),
        LayoutClass::HeadTable => {
            let (h, t) = if chain.rotaries[0].side == Side::Head { (0, 1) } else { (1, 0) };
            (h, t, -1.0, u, s)
        }
    }
}

/// All orientation solutions for the part-frame tool axis `u` (unit).
///
/// `hold_phi` is the physical rotation (rad) that the turn rotary keeps at the pole.
pub fn orient_candidates(
    chain: &RotaryChain,
    u: [f64; 3],
    hold_phi: f64,
) -> Result<Vec<OrientCandidate>, KinematicsError> {
    let (i1, i2, sign1, p, q) = setup(chain, u);
    let w1 = chain.rotaries[i1].axis;
    let w2 = chain.rotaries[i2].axis;
    let tol = chain.pole_sin_tol;
    let turn = chain.turn_index();
    let place = |t1: f64, t2: f64| {
        let mut phi = [0.0; 2];
        phi[i1] = sign1 * t1;
        phi[i2] = t2;
        phi
    };

    // Pole on t2: p is parallel to w2, so t2 is free. Pole on t1: q is parallel to w1.
    let pole2 = norm(cross(p, w2)) <= tol;
    let pole1 = norm(cross(q, w1)) <= tol;
    if pole2 || pole1 {
        // The turn rotary owns the pole; hold it and solve the other one by subproblem 1.
        let hold_t = if turn == i1 { sign1 * hold_phi } else { hold_phi };
        let (t1, t2) = if pole2 {
            let c = rodrigues(w2, hold_t, p);
            (subproblem1(w1, c, q, 0.0), Some(hold_t))
        } else {
            let c = rodrigues(w1, -hold_t, q);
            (Some(hold_t), subproblem1(w2, p, c, 0.0))
        };
        return match (t1, t2) {
            (Some(t1), Some(t2)) => Ok(vec![OrientCandidate { phi: place(t1, t2), at_pole: true }]),
            // Both free means the two axes are parallel, which the chain refuses at build time.
            _ => Ok(Vec::new()),
        };
    }

    let sols = subproblem2(w1, w2, p, q);
    if sols.is_empty() {
        return Err(KinematicsError::UnreachableOrientation {
            axis_name: chain.rotaries[1 - turn].letter.clone(),
            reason: format!(
                "no rotation of axes {} and {} gives tool axis [{:.6}, {:.6}, {:.6}]",
                chain.rotaries[0].letter, chain.rotaries[1].letter, u[0], u[1], u[2]
            ),
        });
    }
    Ok(sols
        .into_iter()
        .map(|(t1, t2)| OrientCandidate { phi: place(t1, t2), at_pole: false })
        .collect())
}

/// The tool axis in the part frame for physical rotations `phi` (the forward orientation).
#[must_use]
pub fn tool_axis_in_part(chain: &RotaryChain, phi: [f64; 2]) -> [f64; 3] {
    // Machine-frame tool axis: head rotaries from the tool outward (inner first).
    let mut t = chain.spindle_axis;
    for &i in chain.head_indices().iter().rev() {
        t = rodrigues(chain.rotaries[i].axis, phi[i], t);
    }
    // Undo the table rotaries: outer first.
    for &i in &chain.table_indices() {
        t = rodrigues(chain.rotaries[i].axis, -phi[i], t);
    }
    t
}
