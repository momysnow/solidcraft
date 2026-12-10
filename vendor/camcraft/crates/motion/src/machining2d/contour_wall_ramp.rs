//! The wall side's ramp entry: a contour with `side` outside (or auto)
//! and `entry` ramp or helix descends by the zig-zag ramp along the
//! lead-in and the ring, at the entry's ramp angle, instead of the
//! straight dive at the lead-in. Every point of the zig-zag lies on the
//! lead-in or the ring, the very path that the level cuts at full depth
//! after it, so the ramp is never nearer to the part than the cut itself
//! and needs no chord or orbit proved over the grown region (which holds
//! the part's own interior). A helix needs bounded air that the wall
//! side does not have, so it stands down to this ramp, named.
//!
//! Provenance: standard zig-zag ramp entry and RS-274 / ISO 6983 helical
//! circular interpolation (G2/G3 with a Z word) of published CAM practice
//! and machining handbooks; no vendor material consulted.

use std::f64::consts::PI;

use crate::cl::{ArcMove, ArcPlane, MoveKind, PathBuilder, arc_chords};
use crate::entry::Entry3D;
use crate::geo2d::Point2;
use crate::geometry::Point3;
use crate::links::{DEFAULT_RAMP_ANGLE, MAX_ZIG_LEGS};
use crate::ring_zig::MIN_ARC_CHORD;

use super::arcs::{ARC_FIT_TOL, Seg};
use super::contour_bore::level_angle;
use super::contour_entry::Engage;
use super::contour_step::Step;
use super::lead_ext::{arc_sweep, length};
use super::ring::dist;

#[derive(Clone, Copy)]
enum ZigPiece {
    Line { from: Point2, to: Point2, len: f64 },
    Arc { from: Point2, center: Point2, ccw: bool, to: Point2, len: f64 },
}

impl ZigPiece {
    fn len(&self) -> f64 {
        match *self {
            Self::Line { len, .. } | Self::Arc { len, .. } => len,
        }
    }
}

/// Chorded XY travel length of a `ZigPiece::Arc` when emitted, so both
/// arc-length and chord-sum ramp-angle checks stay within the angle.
fn arc_emit_len(from: Point2, center: Point2, ccw: bool, to: Point2, tol: f64) -> f64 {
    if dist(from, to) < MIN_ARC_CHORD {
        return dist(from, to);
    }
    let arc = ArcMove { center, ccw, plane: ArcPlane::Xy };
    arc_chords(from, to, arc, tol).into_iter().map(|(a, b)| dist(a, b)).sum()
}

/// Prefix of `segs` starting at `e0` up to arc length `len`, preserving
/// lines and splitting arcs only when longer than `PI` so every piece
/// stays unambiguous for `PathBuilder::push_arc`.
fn seg_prefix(e0: Point2, segs: &[Seg], len: f64, tol: f64) -> Vec<ZigPiece> {
    let mut out = Vec::new();
    let mut at = e0;
    let mut rem = len;
    for seg in segs {
        if rem <= 1e-9 {
            break;
        }
        match seg {
            Seg::Line(qs) => {
                for &q in qs {
                    let d = dist(at, q);
                    if d <= 1e-12 {
                        at = q;
                        continue;
                    }
                    if d <= rem + 1e-9 {
                        out.push(ZigPiece::Line { from: at, to: q, len: d });
                        rem = (rem - d).max(0.0);
                        at = q;
                    } else {
                        let t = (rem / d).clamp(0.0, 1.0);
                        let end = Point2::new(at.x + (q.x - at.x) * t, at.y + (q.y - at.y) * t);
                        let ed = dist(at, end);
                        if ed > 1e-9 {
                            out.push(ZigPiece::Line { from: at, to: end, len: ed });
                        }
                        rem = 0.0;
                        break;
                    }
                }
            }
            Seg::Arc { center, ccw, to } => {
                let r0 = dist(at, *center);
                let r1 = dist(*to, *center);
                let sweep = arc_sweep(at, *center, *ccw, *to);
                if !(r0.is_finite() && r0 > 1e-9 && r1.is_finite() && sweep > 1e-9 && sweep.is_finite()) {
                    at = *to;
                    continue;
                }
                let arc_len = 0.5 * (r0 + r1) * sweep;
                let full = arc_len <= rem + 1e-9;
                let take = if full { arc_len } else { rem };
                let phi = (sweep * (take / arc_len)).clamp(0.0, sweep);
                let pieces = ((phi / PI).ceil() as usize).clamp(1, 2);
                let a0 = (at.y - center.y).atan2(at.x - center.x);
                let sense = if *ccw { 1.0 } else { -1.0 };
                let mut prev = at;
                for j in 1..=pieces {
                    let u = j as f64 / pieces as f64;
                    let next = if full && j == pieces {
                        *to
                    } else {
                        let ang = a0 + sense * phi * u;
                        let rad = r0 + (r1 - r0) * (phi * u / sweep);
                        Point2::new(center.x + rad * ang.cos(), center.y + rad * ang.sin())
                    };
                    if dist(prev, next) > 1e-9 {
                        let elen = arc_emit_len(prev, *center, *ccw, next, tol);
                        if elen > 1e-9 {
                            out.push(ZigPiece::Arc { from: prev, center: *center, ccw: *ccw, to: next, len: elen });
                            prev = next;
                        }
                    }
                }
                if full {
                    rem = (rem - arc_len).max(0.0);
                    at = *to;
                } else {
                    break;
                }
            }
        }
    }
    out
}

fn plan_zig_segs(
    e0: Point2,
    segs: &[Seg],
    dz: f64,
    angle_deg: f64,
    max_leg: f64,
    tol: f64,
) -> Option<(Vec<ZigPiece>, f64, usize)> {
    let tan = angle_deg.to_radians().tan();
    let avail = length(e0, segs);
    if !(dz.is_finite() && dz > 0.0 && tan.is_finite() && tan > 0.0 && avail.is_finite() && avail > 1e-6) {
        return None;
    }
    let chord_tol = if tol.is_finite() && tol > 0.0 { tol } else { ARC_FIT_TOL };
    let run = dz / tan;
    let reach = if max_leg > 0.0 && max_leg.is_finite() { avail.min(max_leg) } else { avail };
    let mut n = (run / (2.0 * reach)).ceil().max(1.0);
    while n <= MAX_ZIG_LEGS as f64 {
        let target = run / (2.0 * n);
        let mut leg = target.min(reach);
        let mut pieces = seg_prefix(e0, segs, leg, chord_tol);
        let mut lap: f64 = pieces.iter().map(ZigPiece::len).sum();
        if lap.is_finite() && lap > 1e-6 && lap < target && leg < reach {
            // Arc chord sum is slightly shorter than arc length; stretch leg within reach so 2*n*lap >= run.
            leg = (leg + (target - lap) * 1.05 + 1e-6).min(reach);
            pieces = seg_prefix(e0, segs, leg, chord_tol);
            lap = pieces.iter().map(ZigPiece::len).sum();
        }
        if lap.is_finite() && lap > 1e-6 && !pieces.is_empty() && 2.0 * lap * n + 1e-9 >= run {
            return Some((pieces, lap, n as usize));
        }
        n += 1.0;
    }
    None
}

fn emit_zig_piece(b: &mut PathBuilder, piece: &ZigPiece, forward: bool, z: f64, feed: f64) {
    match *piece {
        ZigPiece::Line { from, to, .. } => {
            let q = if forward { to } else { from };
            b.push(MoveKind::Feed, Point3::new(q.x, q.y, z), Some(feed));
        }
        ZigPiece::Arc { from, center, ccw, to, .. } => {
            let (a, q, dir) = if forward { (from, to, ccw) } else { (to, from, !ccw) };
            if dist(a, q) >= MIN_ARC_CHORD {
                b.push_arc(MoveKind::Feed, Point3::new(q.x, q.y, z), Some(feed), center, dir);
            } else {
                b.push(MoveKind::Feed, Point3::new(q.x, q.y, z), Some(feed));
            }
        }
    }
}

fn push_zig_segs(b: &mut PathBuilder, pieces: &[ZigPiece], lap: f64, n: usize, z_from: f64, z_to: f64, feed: f64) {
    let total = 2.0 * lap * n as f64;
    if !(total.is_finite() && total > 0.0) || pieces.is_empty() {
        return;
    }
    let mut s = 0.0;
    for k in 0..n {
        for piece in pieces {
            s += piece.len();
            let z = z_from - (z_from - z_to) * (s / total);
            emit_zig_piece(b, piece, true, z, feed);
        }
        for (j, piece) in pieces.iter().rev().enumerate() {
            s += piece.len();
            let last = k + 1 == n && j + 1 == pieces.len();
            let z = if last { z_to } else { z_from - (z_from - z_to) * (s / total) };
            emit_zig_piece(b, piece, false, z, feed);
        }
    }
}

/// Zig-zag from `zf` down to `z` at `deg` degrees along `lead` first
/// (so the air end of the lead-in takes the ramp before any move runs
/// onto `walk`), falling back to `[lead, walk]` when `lead` is empty or
/// too short within [`MAX_ZIG_LEGS`]. Preserves `Seg::Arc` pieces as
/// helical arcs. `false` (nothing pushed) when even `[lead, walk]` is
/// too short for the angle.
#[allow(clippy::too_many_arguments)]
pub(super) fn zig_segs_onto(
    b: &mut PathBuilder,
    e0: Point2,
    lead: &[Seg],
    walk: &[Seg],
    leg: Point2,
    tz: f64,
    zf: f64,
    z: f64,
    deg: f64,
    max_len: f64,
    tol: f64,
    fd: f64,
) -> bool {
    let dz = zf - z;
    let plan = (!lead.is_empty()).then(|| plan_zig_segs(e0, lead, dz, deg, max_len, tol)).flatten().or_else(|| {
        if lead.is_empty() {
            plan_zig_segs(e0, walk, dz, deg, max_len, tol)
        } else {
            let both = [lead, walk].concat();
            plan_zig_segs(e0, &both, dz, deg, max_len, tol)
        }
    });
    let Some((pieces, lap, n)) = plan else {
        return false;
    };
    if leg.x != e0.x || leg.y != e0.y {
        b.push(MoveKind::Rapid, Point3::new(e0.x, e0.y, tz), None);
    }
    b.push(MoveKind::Rapid, Point3::new(e0.x, e0.y, zf), None);
    push_zig_segs(b, &pieces, lap, n, zf, z, fd);
    true
}

/// Post the ramp of one wall-side level onto `(s.e2, s.z)`: `true` when it
/// stands (the tool ends on the lead-in's start at the cut plane), `false`
/// with nothing posted when the lead-in and ring are too short for the
/// angle, so the caller grazes by name.
pub(super) fn wall_ramp(b: &mut PathBuilder, eng: &Engage, s: &Step, tz: f64, lead: &[Seg], walk: &[Seg]) -> bool {
    let p = eng.p;
    let a = &p.links.approach;
    // The bore side's heights, read the same way: the plane above, or the
    // top of the cut on the first engagement.
    let fresh_top = s.first || s.prev_z >= p.clearance_z;
    let top = if fresh_top { p.entry_top().min(s.prev_z) } else { s.prev_z };
    let from = if fresh_top { (top + a.plunge_height).min(s.prev_z) } else { s.prev_z };
    let zf = if a.ramp_to_depth { (p.entry_top() + a.plunge_height).min(s.prev_z) } else { from };
    let angle = if a.ramp_zigs() {
        a.ramp_angle
    } else if !s.first && p.links.transition == Some(Entry3D::Ramp) {
        level_angle(p.links.ramp_angle)
    } else {
        DEFAULT_RAMP_ANGLE
    };
    let cur = b.at();
    zig_segs_onto(b, s.e2, lead, walk, Point2::new(cur.x, cur.y), tz, zf, s.z, angle, a.ramp_max_len, p.tolerance, a.descent_feed(p.feed))
}
