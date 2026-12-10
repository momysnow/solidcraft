// Provenance: clean-room product-of-exponentials forward chain (Murray, Li and Sastry 1994, ch. 3)
// with pivots stated at home; tool-length rule per docs/decisions/4597-rotary-chain-solver.md 3.3, 3.9.

//! Linear X/Y/Z of a two-rotary chain once the angles are known (#4597).
//!
//! - Table side: a part point `x` sits at `part_origin_home + x` at home. Each table rotary turns
//!   it about its home axis line, the inner rotary first, then the outer one.
//! - Head side: the tool tip sits at `−L s` from the gauge point at home (`L` = tool length).
//!   Each head rotary turns it about its home axis line (stated relative to the gauge point),
//!   the inner rotary first.
//! - X/Y/Z is the machine position of the gauge point on a chain with a head rotary (the post
//!   writes `G49`; the solver applies the full length), and of the tool tip on a table/table
//!   chain (the control applies the length along the fixed spindle with `G43`). Minus the work datum.

use super::chain::RotaryChain;
use super::math::{add, rodrigues, sub};

fn turn_about(axis: [f64; 3], point: [f64; 3], phi: f64, x: [f64; 3]) -> [f64; 3] {
    add(point, rodrigues(axis, phi, sub(x, point)))
}

/// Machine position of the part point `tip` (part frame) for physical rotations `phi`.
#[must_use]
pub fn table_point(chain: &RotaryChain, phi: [f64; 2], tip: [f64; 3]) -> [f64; 3] {
    let mut y = add(chain.part_origin_home, tip);
    for &i in chain.table_indices().iter().rev() {
        let r = &chain.rotaries[i];
        y = turn_about(r.axis, r.point, phi[i], y);
    }
    y
}

/// The part point (part frame) at machine position `p` for physical rotations `phi`.
#[must_use]
pub fn part_point(chain: &RotaryChain, phi: [f64; 2], p: [f64; 3]) -> [f64; 3] {
    let mut y = p;
    for &i in &chain.table_indices() {
        let r = &chain.rotaries[i];
        y = turn_about(r.axis, r.point, -phi[i], y);
    }
    sub(y, chain.part_origin_home)
}

/// The tool tip relative to the controlled point for physical rotations `phi` and tool length
/// `tool_length` (mm): `[0, 0, 0]` on a table/table chain, the rotated `−L s` on a head chain.
#[must_use]
pub fn head_tip_offset(chain: &RotaryChain, phi: [f64; 2], tool_length: f64) -> [f64; 3] {
    let heads = chain.head_indices();
    if heads.is_empty() {
        return [0.0; 3];
    }
    let s = chain.spindle_axis;
    let mut x = [-tool_length * s[0], -tool_length * s[1], -tool_length * s[2]];
    for &i in heads.iter().rev() {
        let r = &chain.rotaries[i];
        x = turn_about(r.axis, r.point, phi[i], x);
    }
    x
}

/// Machine X/Y/Z (minus the work datum) that put the tool tip on part point `tip`.
#[must_use]
pub fn machine_xyz(chain: &RotaryChain, phi: [f64; 2], tip: [f64; 3], tool_length: f64) -> [f64; 3] {
    let p = table_point(chain, phi, tip);
    sub(sub(p, head_tip_offset(chain, phi, tool_length)), chain.work_datum)
}

/// The part-frame tool tip for machine X/Y/Z (minus the work datum) and rotations `phi`.
#[must_use]
pub fn tip_from_xyz(chain: &RotaryChain, phi: [f64; 2], xyz: [f64; 3], tool_length: f64) -> [f64; 3] {
    let p = add(add(xyz, chain.work_datum), head_tip_offset(chain, phi, tool_length));
    part_point(chain, phi, p)
}
