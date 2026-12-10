//! Radial (cross) drilling: the traverse law between stations, split from
//! `cross.rs` (#4798, the 400-line law; structure only).
//!
//! Provenance: ours - each rapid between holes runs outside the stock's
//! radius, and opposite stations travel over the end face (M5.2 F2, G).

use super::cylinder::coord;
use super::hole::CrossHole;

use crate::cl::{MoveKind, PathBuilder};
use crate::geometry::Point3;

/// The position at signed travel `d` from a hole's mouth: `d > 0`
/// stands outward (air), `d < 0` is depth - the mouth convention
/// [`CrossHole`] carries.
pub(super) fn along(h: &CrossHole, d: f64) -> Point3 {
    Point3::new(
        h.origin.x - h.dir.x * d,
        h.origin.y - h.dir.y * d,
        h.origin.z - h.dir.z * d,
    )
}

/// Reuse the cursor for roundoff-only travel, but still let the builder
/// record a changed station pose. Exact float equality otherwise leaves
/// an extra rapid when a measured bar radius differs by a few ULPs (#151).
/// This is local to radial rapids, not a change to the CL builder's law.
pub(super) fn rapid(b: &mut PathBuilder, to: Point3) {
    let delta = to - b.at();
    let to = if delta.dot(delta) <= 1e-18 { b.at() } else { to };
    b.push(MoveKind::Rapid, to, None);
}

/// The dominant axis of an axis-aligned unit plunge direction.
pub(super) fn plunge_axis(dir: Point3) -> Option<usize> {
    let mut hit = None;
    for i in 0..3 {
        let a = coord(dir, i).abs();
        if (a - 1.0).abs() <= 1e-9 {
            if hit.is_some() {
                return None; // two unit components: not a coordinate axis
            }
            hit = Some(i);
        } else if a > 1e-9 {
            return None; // an off-axis component: not axis-aligned
        }
    }
    hit
}

/// The hop radius for a traverse from one station's hole to
/// another's: the smallest plane `s >= hop_s` whose chord between the
/// two hop points (`along(h, start_d(h, s))`, one on each hole's own
/// column) never comes closer than `hop_s` to the spindle axis. For
/// mouths ON their stations' centre lines a quarter turn apart this is
/// the closed form `hop_s * sqrt(2 / (1 + cos dtheta))` (the chord's
/// closest approach is `s * cos(dtheta/2)`); a mouth OFF its centre
/// line (#81) moves the columns, so the chord is measured, not
/// assumed: the plane grows from that closed form until the chord
/// clears, then bisects back to the smallest clear plane. Same
/// station: the chord is the slide between two mouths on one column,
/// clear at `hop_s`. Opposite stations: no finite plane saves the
/// chord - it crosses the spindle at ANY radius - so `None` says
/// "take the detour". `from.dot(to)` on unit XY plunges is cos(dtheta).
pub(super) fn traverse_s(from: &CrossHole, to: &CrossHole, hop_s: f64) -> Option<f64> {
    let dot = from.dir.x * to.dir.x + from.dir.y * to.dir.y;
    if dot < -0.9 {
        return None;
    }
    let guess = hop_s * (2.0 / (1.0 + dot)).sqrt();
    let clear = |s: f64| chord_reach(from, to, s) >= hop_s - 1e-9;
    if clear(guess) {
        // Never below the closed form: on-centre holes keep their
        // proven plane exactly (no drift in existing chains).
        return Some(guess);
    }
    let mut lo = guess;
    let mut hi = guess;
    for _ in 0..64 {
        hi *= 2.0;
        if clear(hi) {
            break;
        }
        lo = hi;
    }
    if !clear(hi) {
        return None; // no plane clears it: the detour (or its refusal) speaks
    }
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if clear(mid) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    Some(hi)
}

/// The closest the straight chord between the two holes' hop points at
/// plane `s` comes to the spindle (the world Z axis), in XY - the
/// segment-to-origin distance, endpoints included.
fn chord_reach(from: &CrossHole, to: &CrossHole, s: f64) -> f64 {
    let a = along(from, start_d(from, s));
    let b = along(to, start_d(to, s));
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (-(a.x * dx + a.y * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    let (px, py) = (a.x + t * dx, a.y + t * dy);
    let r = (px * px + py * py).sqrt();
    if r.is_finite() { r } else { 0.0 }
}

/// The axial detour between opposite stations (M5.2 G): lift on the
/// old column (the caller has the tool standing there, outside
/// `hop_s`), index the turret in the clear, rapid above the bar's
/// END FACE - a plane no radial chord could reach - then descend on
/// the new column. Every leg is provably stock-free: the columns
/// stand outside the bar's radius by the traverse law, and the
/// swing plane clears the top by `clearance.max(margin)` - the
/// margin half is what keeps the horizontal body's own rim
/// (`d/2` below the tip line) off the end face.
pub(super) fn detour(b: &mut PathBuilder, prev: &CrossHole, h: &CrossHole, hop_s: f64, z_top: f64) {
    let p0 = along(prev, start_d(prev, hop_s));
    rapid(b, Point3::new(p0.x, p0.y, z_top));
    // The index: the pose flips to the NEW plunge, shank behind
    // the tip, while the tool hangs above the bar.
    b.set_axis(Some([-h.dir.x, -h.dir.y, -h.dir.z]));
    let p1 = along(h, start_d(h, hop_s));
    rapid(b, Point3::new(p1.x, p1.y, z_top));
    rapid(b, p1);
}

/// The travel `d` at which the hole's point reaches radial distance
/// `s` from the spindle axis, standing on the mouth's OWN side of
/// it - a station's hop plane is its column, never the opposite
/// one (the old signed-coordinate reading parked a negative-side
/// station on the far column, straight through the spindle). `dir`
/// is an axis-aligned unit, so this is exact, not projected; the
/// side is the mouth's coordinate sign (a radial mouth on a centered
/// stock never sits at 0; if it did, the station stands behind the
/// tip, `-dir`).
pub(super) fn start_d(h: &CrossHole, s: f64) -> f64 {
    let a = plunge_axis(h.dir).unwrap_or(2);
    let dcomp = coord(h.dir, a);
    let oc = coord(h.origin, a);
    let side = if oc < 0.0 {
        -1.0
    } else if oc > 0.0 {
        1.0
    } else {
        -dcomp.signum()
    };
    (oc - side * s) / dcomp
}
