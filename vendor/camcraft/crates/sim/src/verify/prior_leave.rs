//! Provenance: our own design (#5680) - a vertical rapid beside a wall that an earlier operation left stock on, read from the shop rule "never rapid through stock"; plain geometry of a triangle and a vertical cylinder, no vendor material consulted.
//!
//! The setup's earlier operations leave `prior_leave` of stock on every
//! wall they finished. A later operation that keeps less (`own_leave`)
//! rides those walls closer: its cutter's edge stands inside that skin.
//! Its own flutes clear the skin only where its own feeds passed the
//! same spot: each feed clears the band from its height up one flute
//! length. Above the first gap in those bands the skin still stands, and
//! a vertical rapid there runs the cutter's edge through it. The rest
//! grid cannot see a skin this thin (its cell is an eighth of the
//! smallest radius ahead), so the law reads the part itself: the skin
//! is within `prior_leave` of the part, so the cutter meets it where part
//! material stands within `radius + prior_leave` of its axis.

use super::types::Warning;

use crate::cl::{ArcPlane, Move, MoveKind, Toolpath};
use crate::geometry::{Point3, Triangle};

/// Below this the two leaves are the same number: no skin is left.
pub const LEAVE_TOL: f64 = 1e-3;

/// A rapid whose XY moves no more than this is vertical, for the
/// generator and for verify alike.
pub const VERTICAL_TOL: f64 = 1e-6;

/// A feed of the operation clears the skin at a rapid's axis only when it
/// passed this close to it (mm, in XY).
pub const FEED_NEAR: f64 = 0.05;

/// The skin law of one operation: its cutter's radius, the largest leave
/// of the operations ahead, its own leave, its flute length and its
/// corner radius (a bull nose's or a ball's: the edge cuts the full
/// radius only from that height over the tip up).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LeaveLaw {
    pub radius: f64,
    pub prior_leave: f64,
    pub own_leave: f64,
    pub flute: f64,
    pub corner: f64,
}

impl LeaveLaw {
    /// `Some` only when an earlier operation left more than this one keeps
    /// and every number is a number: with no thicker skin ahead there is
    /// nothing to read, and the path is what it was. A flute length that
    /// is not a positive number clears nothing above a feed's own height;
    /// a corner that is not a number reads as the whole radius (the
    /// narrowest band, the safe side).
    #[must_use]
    pub fn of(radius: f64, prior_leave: f64, own_leave: f64, flute: f64, corner: f64) -> Option<Self> {
        let own = if own_leave.is_finite() { own_leave.max(0.0) } else { 0.0 };
        let flute = if flute.is_finite() { flute.max(0.0) } else { 0.0 };
        let corner = if corner.is_finite() { corner.clamp(0.0, radius.max(0.0)) } else { radius.max(0.0) };
        (radius.is_finite() && radius > 0.0 && prior_leave.is_finite() && prior_leave > own + LEAVE_TOL)
            .then_some(Self { radius, prior_leave, own_leave: own, flute, corner })
    }

    /// The top of the skin that the vertical rapid `moves[at]` runs
    /// through: `Some(part top + prior_leave)` when part material within
    /// `radius + prior_leave` of its axis stands above the height the
    /// feeds before it cleared there (from its lower end up), and the
    /// rapid's flutes (one flute length over its tip) reach above that
    /// height. `None` is a clear rapid, or a move that is not a vertical
    /// rapid.
    #[must_use]
    pub fn skin_top(&self, facets: &[Triangle], moves: &[Move], at: usize) -> Option<f64> {
        let m = moves.get(at)?;
        if !is_vertical_rapid(m) {
            return None;
        }
        let (x, y) = (m.from.x, m.from.y);
        let (lo, hi) = (m.from.z.min(m.to.z), m.from.z.max(m.to.z));
        if !(x.is_finite() && y.is_finite() && lo.is_finite() && hi.is_finite()) {
            return None;
        }
        let rho = self.radius + self.prior_leave - LEAVE_TOL;
        let top = part_top_in_disc(facets, x, y, rho)? + self.prior_leave;
        if top <= lo + LEAVE_TOL {
            return None;
        }
        let cleared = self.cleared_to(moves.get(..at).unwrap_or(&[]), x, y, lo);
        (top > cleared + LEAVE_TOL && hi + self.flute > cleared + LEAVE_TOL).then_some(top)
    }

    /// The height up to which the feeds in `before` cleared the skin at
    /// (`x`, `y`), from `lo` up without a gap. A feed's stretch within
    /// [`FEED_NEAR`] clears at the full radius from one corner radius over
    /// its lowest height there up one flute length over its highest. The
    /// run starts at `lo` (#6190): the rapid's own corner (a ball's or a
    /// bull nose's) still sweeps the band from its tip up one corner
    /// radius, so that band is cleared only by a feed whose tip went as
    /// low as `lo` there - its corner was at least as wide at each height
    /// of the band.
    fn cleared_to(&self, before: &[Move], x: f64, y: f64, lo: f64) -> f64 {
        let mut bands: Vec<(f64, f64)> = before
            .iter()
            .filter(|m| m.kind != MoveKind::Rapid)
            .filter_map(|m| heights_near(m, x, y, FEED_NEAR))
            .map(|(a, b)| {
                let from = if a <= lo + LEAVE_TOL { lo.min(a + self.corner) } else { a + self.corner };
                (from, b + self.flute)
            })
            .filter(|(a, b)| a.is_finite() && b.is_finite() && b >= a)
            .collect();
        bands.sort_by(|p, q| p.0.total_cmp(&q.0));
        let mut top = lo;
        for (a, b) in bands {
            if a > top + LEAVE_TOL {
                break;
            }
            top = top.max(b);
        }
        top
    }
}

/// A straight rapid that changes Z and moves no more than
/// [`VERTICAL_TOL`] in XY.
#[must_use]
pub fn is_vertical_rapid(m: &Move) -> bool {
    m.kind == MoveKind::Rapid
        && m.arc.is_none()
        && (m.to.x - m.from.x).hypot(m.to.y - m.from.y) <= VERTICAL_TOL
        && (m.to.z - m.from.z).abs() > VERTICAL_TOL
}

/// The lowest and highest Z of move `m` where it passes within `near` of
/// (`x`, `y`) in XY, or `None` where it does not. A straight move reads
/// its stretch inside the circle; an XY arc its end points inside and,
/// where its sweep crosses the point's bearing near the circle, the Z
/// there; an arc in another plane its end points only.
fn heights_near(m: &Move, x: f64, y: f64, near: f64) -> Option<(f64, f64)> {
    let mut zs: Vec<f64> = Vec::new();
    match m.arc {
        None => {
            let (s0, s1) = edge_inside(m.from, m.to, x, y, near * near)?;
            zs.push(m.from.z + (m.to.z - m.from.z) * s0);
            zs.push(m.from.z + (m.to.z - m.from.z) * s1);
        }
        Some(a) => {
            for p in [m.from, m.to] {
                if (p.x - x).hypot(p.y - y) <= near {
                    zs.push(p.z);
                }
            }
            if a.plane == ArcPlane::Xy {
                let (cx, cy) = (a.center.x, a.center.y);
                let r = (m.from.x - cx).hypot(m.from.y - cy);
                let d = (x - cx).hypot(y - cy);
                if (d - r).abs() <= near {
                    let ang = |px: f64, py: f64| (py - cy).atan2(px - cx);
                    let (a0, a1, ap) = (ang(m.from.x, m.from.y), ang(m.to.x, m.to.y), ang(x, y));
                    let span = |s: f64, e: f64| (e - s).rem_euclid(std::f64::consts::TAU);
                    let (part, whole) = if a.ccw { (span(a0, ap), span(a0, a1)) } else { (span(ap, a0), span(a1, a0)) };
                    if whole > 0.0 && part <= whole {
                        zs.push(m.from.z + (m.to.z - m.from.z) * (part / whole));
                    }
                }
            }
        }
    }
    let lo = zs.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    (lo <= hi).then_some((lo, hi))
}

/// The highest part point within `rho` of the vertical line through
/// (`x`, `y`): the maximum of z over every facet cut by that cylinder.
#[must_use]
pub fn part_top_in_disc(facets: &[Triangle], x: f64, y: f64, rho: f64) -> Option<f64> {
    if !(rho.is_finite() && rho > 0.0) {
        return None;
    }
    let mut best: Option<f64> = None;
    for t in facets {
        let (x0, x1) = (t.a.x.min(t.b.x).min(t.c.x), t.a.x.max(t.b.x).max(t.c.x));
        let (y0, y1) = (t.a.y.min(t.b.y).min(t.c.y), t.a.y.max(t.b.y).max(t.c.y));
        if x0 > x + rho || x1 < x - rho || y0 > y + rho || y1 < y - rho {
            continue;
        }
        if let Some(z) = facet_top_in_disc(t, x, y, rho)
            && z.is_finite()
        {
            best = Some(best.map_or(z, |b| b.max(z)));
        }
    }
    best
}

/// The maximum of z over the part of `t` within `rho` of the line. z is
/// linear on the facet, so the maximum lies on the boundary of the cut
/// region: a vertex inside, an end of an edge's inside stretch, or (on a
/// facet that is not vertical) the circle's point up the facet's slope,
/// or its centre on a level facet.
fn facet_top_in_disc(t: &Triangle, x: f64, y: f64, rho: f64) -> Option<f64> {
    let r2 = rho * rho;
    let inside = |p: Point3| (p.x - x) * (p.x - x) + (p.y - y) * (p.y - y) <= r2;
    let mut best: Option<f64> = None;
    let mut keep = |z: f64| best = Some(best.map_or(z, |b: f64| b.max(z)));
    for v in [t.a, t.b, t.c] {
        if inside(v) {
            keep(v.z);
        }
    }
    for (p, q) in [(t.a, t.b), (t.b, t.c), (t.c, t.a)] {
        if let Some((s0, s1)) = edge_inside(p, q, x, y, r2) {
            keep(p.z + (q.z - p.z) * s0);
            keep(p.z + (q.z - p.z) * s1);
        }
    }
    // The facet's plane: n . (P - a) = 0, so z = a.z - (nx (x - a.x) + ny (y - a.y)) / nz.
    let (u, w) = (t.b - t.a, t.c - t.a);
    let n = Point3::new(u.y * w.z - u.z * w.y, u.z * w.x - u.x * w.z, u.x * w.y - u.y * w.x);
    let nn = (n.x * n.x + n.y * n.y + n.z * n.z).sqrt();
    if nn > 0.0 && n.z.abs() > 1e-9 * nn {
        let z_at = |px: f64, py: f64| t.a.z - (n.x * (px - t.a.x) + n.y * (py - t.a.y)) / n.z;
        let (gx, gy) = (-n.x / n.z, -n.y / n.z);
        let g = gx.hypot(gy);
        let mut probe = |px: f64, py: f64| {
            if in_projection(t, px, py) {
                keep(z_at(px, py));
            }
        };
        probe(x, y);
        if g > 0.0 && g.is_finite() {
            probe(x + rho * gx / g, y + rho * gy / g);
        }
    }
    best
}

/// The stretch `[s0, s1]` of edge `p`..`q` (as fractions of its length)
/// whose XY lies within the circle, or `None`.
fn edge_inside(p: Point3, q: Point3, x: f64, y: f64, r2: f64) -> Option<(f64, f64)> {
    let (dx, dy) = (q.x - p.x, q.y - p.y);
    let (fx, fy) = (p.x - x, p.y - y);
    let a = dx * dx + dy * dy;
    let c = fx * fx + fy * fy - r2;
    if a <= 0.0 {
        // A vertical edge: all of it or none of it.
        return (c <= 0.0).then_some((0.0, 1.0));
    }
    let b = 2.0 * (fx * dx + fy * dy);
    let disc = b * b - 4.0 * a * c;
    if disc.is_nan() || disc < 0.0 {
        return None;
    }
    let sq = disc.sqrt();
    let (s0, s1) = ((-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a));
    let (s0, s1) = (s0.max(0.0), s1.min(1.0));
    (s0 <= s1).then_some((s0, s1))
}

/// Whether (`px`, `py`) lies in the XY projection of `t` (edges included).
fn in_projection(t: &Triangle, px: f64, py: f64) -> bool {
    let side = |a: Point3, b: Point3| (b.x - a.x) * (py - a.y) - (b.y - a.y) * (px - a.x);
    let (d0, d1, d2) = (side(t.a, t.b), side(t.b, t.c), side(t.c, t.a));
    let neg = d0 < 0.0 || d1 < 0.0 || d2 < 0.0;
    let pos = d0 > 0.0 || d1 > 0.0 || d2 > 0.0;
    !(neg && pos)
}

/// Law (d) for the skin (#5680): every vertical rapid of `path` that runs
/// through the stock an earlier operation left on a wall, above what the
/// path's own feeds cleared there, is convicted as
/// [`Warning::RapidInStock`] - up or down, the cutter's edge drags through
/// that metal at rapid. A rapid already convicted keeps its one warning.
pub fn convict_rapids_through_leave(path: &Toolpath, facets: &[Triangle], law: &LeaveLaw, warns: &mut Vec<Warning>) {
    for at in 0..path.moves.len() {
        let w = Warning::RapidInStock { at };
        if law.skin_top(facets, &path.moves, at).is_some() && !warns.contains(&w) {
            warns.push(w);
        }
    }
}

#[cfg(test)]
#[path = "prior_leave_tests.rs"]
mod prior_leave_tests;
