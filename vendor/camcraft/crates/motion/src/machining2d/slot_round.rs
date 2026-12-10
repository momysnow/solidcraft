//! The round-bottom slot (#4741): a slot whose floor is an arc of a
//! stated radius across its width, cut with a ball end mill.
//!
//! Provenance: our own closed form from plane geometry (a ball of radius
//! `r` that touches a concave arc of radius `R` has its centre on the
//! concentric arc of radius `R - r`; any machining handbook's radius
//! groove); no vendor material consulted.
//!
//! The section across the slot: walls at `+-width / 2`, and a floor arc
//! of radius `floor_radius` whose lowest point is `bottom_z` on the
//! centre line. The ball centre rides the arc of radius
//! `rho = floor_radius - r - leave` about the floor's own centre
//! `bottom_z + floor_radius`; the posted point is the ball TIP, one ball
//! radius under the centre. At the lateral offset `d` the tip is at
//! `bottom_z + leave + rho - sqrt(rho^2 - d^2)`.
//!
//! Each row is one centre-line slot (`slots::slot` at the tool's own
//! width) cut to its own depth, so every row keeps the flat slot's
//! level, entry, link and approach laws, and lifts to the clearance
//! plane before the next. A floor radius equal to the ball radius is one
//! row: the flat slot's centre-line path, to the byte.

use crate::cl::{MoveKind, Toolpath};
use crate::geo2d::Point2;

use super::face::{GenError, band};
use super::slot_predrilled::slot;
use super::slots::SlotParams;

/// Slack on the radius comparisons, mm: a floor radius typed as the
/// ball radius is the ball radius.
pub const FLOOR_TOL: f64 = 1e-6;

/// Why a ball of `tool_diameter` cannot cut a round floor of
/// `floor_radius` in a slot `width` wide. `None` when it can. One
/// sentence for the generator and for the command that assigns the tool.
#[must_use]
pub fn round_floor_refusal(width: f64, tool_diameter: f64, floor_radius: f64) -> Option<String> {
    if !(width.is_finite() && tool_diameter.is_finite() && floor_radius.is_finite()) {
        return Some("parameters must be finite".into());
    }
    if floor_radius <= 0.0 {
        return Some("the slot's floor radius must be positive".into());
    }
    let r = tool_diameter * 0.5;
    if floor_radius < r - FLOOR_TOL {
        return Some(format!(
            "the slot's floor radius is {floor_radius:.3} mm and the ball radius is {r:.3} mm: a ball cannot cut a floor radius smaller than its own - use a ball of {:.3} mm diameter or less",
            floor_radius * 2.0
        ));
    }
    if floor_radius < width * 0.5 - FLOOR_TOL {
        return Some(format!(
            "the slot's floor radius is {floor_radius:.3} mm and the slot is {width:.3} mm wide: a round floor needs a radius of half the width ({:.3} mm) or more to reach both walls",
            width * 0.5
        ));
    }
    None
}

/// The ball tip's Z on the row at lateral offset `d`: see the module
/// doc. `rho` is the ball-centre arc's radius; a `d` past it (only by
/// rounding) clamps to the arc's end.
fn row_tip_z(bottom_z: f64, leave: f64, rho: f64, d: f64) -> f64 {
    // Rationalize rho - sqrt(rho^2 - d^2) before adding the depth.
    // Normalizing by rho also avoids squaring a large finite radius.
    let rise = if rho == 0.0 {
        0.0
    } else {
        let d = d.abs().min(rho);
        let q = d / rho;
        d * q / (1.0 + ((1.0 - q) * (1.0 + q)).sqrt())
    };
    bottom_z + leave + rise
}

/// Mill the round-bottom slot between `a` and `b` with a ball end mill
/// of `p.tool_diameter`. `p.bottom_z` is the floor's lowest point (the
/// ball tip on the centre line); `p.stepover` spaces the rows of a floor
/// wider than the ball. Refuses, by name: a floor radius smaller than
/// the ball radius or than half the width, a tool wider than the slot,
/// and a slot too shallow to hold its own round floor.
pub fn slot_round(a: Point2, b: Point2, p: &SlotParams, floor_radius: f64) -> Result<Toolpath, GenError> {
    p.validate()?;
    if let Some(why) = round_floor_refusal(p.width, p.tool_diameter, floor_radius) {
        return Err(GenError::Invalid(why));
    }
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let len = (dx * dx + dy * dy).sqrt();
    if len == 0.0 || !len.is_finite() {
        return Err(GenError::Invalid("slot endpoints must be distinct".into()));
    }
    let Some(h) = super::slot_band::slot_centre_band(p.width, p.tool_diameter, p.stock_to_leave)? else {
        return Err(GenError::Invalid(format!(
            "slot is narrower than the tool: the slot is {:.3} mm wide ({:.3} mm left on each wall) and the tool is {:.3} mm",
            p.width, p.stock_to_leave, p.tool_diameter
        )));
    };
    // h <= rho by the refusals above (width / 2 <= floor_radius).
    let rho = (floor_radius - p.tool_diameter * 0.5 - p.stock_to_leave).max(h);
    let u = Point2::new(dx / len, dy / len);
    let n = Point2::new(-u.y, u.x);
    // Rows mirror about the centre line (#5114 review): one row is ON
    // it, so the tip reaches Bottom Z for every stepover, and the two
    // halves of the floor are cut alike. `band` keeps its pass budget.
    let half = band(0.0, h, 0.0, p.stepover)?;
    let ds: Vec<f64> = half.iter().rev().map(|d| -d).chain(half.iter().skip(1).copied()).collect();
    let rise = row_tip_z(p.bottom_z, p.stock_to_leave, rho, h);
    if rise >= p.top_z {
        return Err(GenError::Invalid(format!(
            "the slot is too shallow for its round floor: the floor is {:.3} mm higher at the walls than on the centre line, and the slot is {:.3} mm deep - cut deeper, or state a larger floor radius",
            rise - p.bottom_z,
            p.top_z - p.bottom_z
        )));
    }
    let mut out: Option<Toolpath> = None;
    for (i, &d) in ds.iter().enumerate() {
        let s = super::slot_lap::cap_point(a, u, n, h, d, false);
        let e = super::slot_lap::cap_point(b, u, n, h, d, true);
        let (s, e) = if p.climb == (i % 2 == 0) { (s, e) } else { (e, s) };
        // One centre-line slot at the tool's own width: no row turns.
        // The row band is exactly zero by construction (#5114 review):
        // the leave is already in `rho` (across) and in the row depth
        // (normal to the floor), so the row carries none of its own. A
        // band recomputed from `diameter + 2 * leave` rounds a hair
        // below zero (a false "narrower than the tool") or above it (a
        // spurious wall lap) for most leaves.
        let row = SlotParams {
            width: p.tool_diameter,
            stock_to_leave: 0.0,
            bottom_z: row_tip_z(p.bottom_z, p.stock_to_leave, rho, d),
            blend_turns: false,
            blend_radius: None,
            ..*p
        };
        let path = slot(s, e, &row)?;
        out = Some(match out {
            None => path,
            Some(done) => joined(done, path, p.clearance_z)?,
        });
    }
    let path = out.ok_or_else(|| GenError::Empty("the round-bottom slot has no row".into()))?;
    if !path.is_chained() || !path.all_finite() {
        return Err(GenError::Invalid("the round-bottom slot's rows do not join".into()));
    }
    Ok(path)
}

/// `done` then `next`, as one chained path. `done` ends on the clearance
/// plane and `next` opens with a move on it, so the join is a traverse
/// on that plane; anything else is refused, never posted.
fn joined(mut done: Toolpath, next: Toolpath, clearance_z: f64) -> Result<Toolpath, GenError> {
    let end = done.end().ok_or_else(|| GenError::Empty("a round-bottom slot row is empty".into()))?;
    let mut moves = next.moves;
    let first = moves.first_mut().ok_or_else(|| GenError::Empty("a round-bottom slot row is empty".into()))?;
    let on_plane = |z: f64| (z - clearance_z).abs() <= FLOOR_TOL;
    if first.kind != MoveKind::Rapid || !on_plane(end.z) || !on_plane(first.from.z) || !on_plane(first.to.z) {
        return Err(GenError::Invalid(
            "the round-bottom slot's rows do not join on the clearance plane".into(),
        ));
    }
    first.from = end;
    done.moves.extend(moves);
    for note in next.notes {
        if !done.notes.contains(&note) {
            done.notes.push(note);
        }
    }
    Ok(done)
}

#[cfg(test)]
#[path = "slot_round_tests.rs"]
mod tests;
