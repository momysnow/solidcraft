//! The open run's run-out judged exactly against the stock (#4848): the
//! straight line the wire is threaded along (or leaves by) is split at
//! every crossing with a stock loop edge, and each piece - wholly inside
//! or wholly outside the stock - is judged at its own interior points.
//! So stock narrower than any fixed sample spacing (a thin rib or wall on
//! the run-out line) is still seen; the same split as the open run's
//! enters-stock check (#4763). The line is then judged as a band (#4974):
//! the kerf reaches the kerf offset to each side of the wire centre, so
//! stock beside the line and closer than that offset is refused too.
//!
//! Provenance: plain 2D geometry (segment-segment intersection by the
//! cross-product form, a polygon point-in and point-to-edge distance).
//! Our own code; no vendor post, control manual or CAM product behaviour
//! was consulted.

use crate::geo2d::{Point2, Region};

use super::open::EDGE_TOL;
use super::ring::dist;

/// Interior witnesses for each piece (the midpoint is one of them).
const PIECE_SAMPLES: u32 = 8;

/// The parameters `t` in `[0, 1]` where the segment `p`-`q` crosses a
/// stock loop edge, with both ends, in order.
fn cuts(stock: &Region, p: Point2, q: Point2) -> Vec<f64> {
    let mut ts = vec![0.0, 1.0];
    let (dx, dy) = (q.x - p.x, q.y - p.y);
    for l in stock.loops() {
        let pts = l.points();
        for i in 0..pts.len() {
            let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
            let (ex, ey) = (b.x - a.x, b.y - a.y);
            let den = dx * ey - dy * ex;
            // A parallel or collinear edge has no single crossing; the
            // pieces' interior points still read the stock along it.
            if den == 0.0 || !den.is_finite() {
                continue;
            }
            let t = ((a.x - p.x) * ey - (a.y - p.y) * ex) / den;
            let u = ((a.x - p.x) * dy - (a.y - p.y) * dx) / den;
            if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
                ts.push(t);
            }
        }
    }
    ts.sort_by(f64::total_cmp);
    ts
}

/// What a run-out cuts that it may not.
pub(super) enum RunOutCut {
    /// The stock at the run's own end, deeper than the kerf offset the
    /// wire already stands in there.
    PastEnd(Point2),
    /// Stock the wire meets again after it left the run's end - a rib, a
    /// wall or a corner of the stock on the run-out line.
    Crosses(Point2, f64),
    /// Stock beside the run-out line, closer to the wire centre than the
    /// kerf offset: the centre never enters it, the kerf burns it (#4974).
    Beside(Point2, f64),
    /// More stock outline points stand inside the kerf band than the
    /// check judges (the count): refused, never passed unjudged.
    TooFine(usize),
}

/// The most stock outline points inside one run-out's kerf band that the
/// band check judges; each adds two lines to judge, so this bounds the
/// work on a hand-edited or degenerate outline.
const MAX_BAND_POINTS: usize = 512;

/// Walk the pieces of `from`-`to` between its stock crossings and hand
/// each piece's interior witnesses to `judge` with whether the piece
/// holds the line's start (it starts within `EDGE_TOL` of `from`).
fn pieces(stock: &Region, from: Point2, to: Point2, mut judge: impl FnMut(bool, Point2) -> Option<RunOutCut>) -> Option<RunOutCut> {
    let len = dist(from, to);
    let at = |t: f64| Point2::new(from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t);
    let ts = cuts(stock, from, to);
    for w in ts.windows(2) {
        let (a, b) = (w[0], w[1]);
        let lead = a * len <= EDGE_TOL;
        for j in 1..PIECE_SAMPLES {
            if let Some(cut) = judge(lead, at(a + (b - a) * f64::from(j) / f64::from(PIECE_SAMPLES))) {
                return Some(cut);
            }
        }
    }
    None
}

/// Judge the run-out `from`-`to` against the stock. `depth` is the signed
/// depth inside the stock (positive inside). The piece that holds the
/// run's end (it starts within `EDGE_TOL` of `from`) may stand up to the
/// kerf offset `k` deep - the wire's own kerf at the run's end; every
/// other piece may not enter the stock at all (more than `EDGE_TOL`).
/// Then the kerf band is judged: no stock may stand closer to the line
/// than `k` on either side, other than the stock the run leaves (#4974).
pub(super) fn run_out_cut(stock: &Region, from: Point2, to: Point2, k: f64, depth: impl Fn(Point2) -> f64) -> Option<RunOutCut> {
    // Only the piece that holds the run's end (it starts at `from`, or
    // within the edge tolerance of it) is the wire's own kerf; a piece
    // that starts later is stock met again, however close (#4858).
    let centre = pieces(stock, from, to, |lead, q| {
        let d = depth(q);
        if lead && d > k + EDGE_TOL {
            Some(RunOutCut::PastEnd(q))
        } else if !lead && d > EDGE_TOL {
            Some(RunOutCut::Crosses(q, d))
        } else {
            None
        }
    });
    centre.or_else(|| band_cut(stock, from, to, k, &depth))
}

/// The kerf band of the run-out (#4974): the strip `k` wide on each side
/// of `from`-`to`. Stock in it is cut by the kerf though the wire centre
/// never enters it. The band is judged along lines parallel to the wire
/// centre: its two rims, the line through every stock outline point that
/// stands inside the band, and the line midway between each neighbouring
/// pair of those. Stock inside the band has outline points at two
/// different offsets (or crosses a rim), so a midway line passes through
/// its inside - a sliver thinner than any fixed line spacing is still
/// seen. On each line the piece that holds the line's start is the stock
/// the run leaves (the kerf at the run's end, as on a slanted edge) and
/// is not judged here, but only when the sideways step from the run's end
/// to that start crosses no stock edge and the piece ends on the edge the
/// run leaves by (`exit_chord`, #4996); every other piece may not enter
/// the stock. Stock
/// whose face stands exactly `k` off the centre is touched, not cut.
fn band_cut(stock: &Region, from: Point2, to: Point2, k: f64, depth: &impl Fn(Point2) -> f64) -> Option<RunOutCut> {
    let len = dist(from, to);
    if !(len.is_finite() && len > 0.0 && k.is_finite() && k > 0.0) {
        return None;
    }
    let dir = Point2::new((to.x - from.x) / len, (to.y - from.y) / len);
    let normal = Point2::new(-dir.y, dir.x);
    let mut offsets = vec![-k, 0.0, k];
    for v in stock.loops().iter().flat_map(|l| l.points().iter()) {
        let (rx, ry) = (v.x - from.x, v.y - from.y);
        let (along, across) = (rx * dir.x + ry * dir.y, rx * normal.x + ry * normal.y);
        if (0.0..=len).contains(&along) && across.abs() < k {
            offsets.push(across);
        }
    }
    if offsets.len() - 3 > MAX_BAND_POINTS {
        return Some(RunOutCut::TooFine(offsets.len() - 3));
    }
    offsets.sort_by(f64::total_cmp);
    offsets.dedup();
    let mids: Vec<f64> = offsets.windows(2).map(|w| 0.5 * (w[0] + w[1])).collect();
    for s in offsets.into_iter().chain(mids) {
        // The centre line has its own, stricter judgement above.
        if s == 0.0 {
            continue;
        }
        let shift = |q: Point2| Point2::new(q.x + normal.x * s, q.y + normal.y * s);
        // The lead piece is the stock the run leaves only when the band
        // line starts in that stock: the sideways step from the run's end
        // to the line's start crosses no stock edge. Else the line starts
        // in other stock (a second body or a wall past a slanted edge), and
        // its lead piece is judged like every other piece.
        let leaves = cuts(stock, from, shift(from)).iter().all(|&t| t * s.abs() <= EDGE_TOL || t >= 1.0)
            && exit_chord(stock, from, shift(from), shift(to), s, depth);
        let cut = pieces(stock, shift(from), shift(to), |lead, q| {
            let d = depth(q);
            ((!lead || !leaves) && d > EDGE_TOL).then_some(RunOutCut::Beside(q, d))
        });
        if cut.is_some() {
            return cut;
        }
    }
    None
}

/// Whether the lead piece of the band line `p`-`q` (offset `s` from the
/// centre) is the edge the run leaves by (#4996). The point `e` where the
/// band line leaves the stock stands on the outline; the run's end `from`
/// stands on it too, or up to the kerf offset inside. On a straight exit
/// edge the depth along the chord `from`-`e` falls linearly from `from`'s
/// depth to zero; a quarter of the offset more admits a faceted or curved
/// exit edge. A wall face on or near the wire centre line puts the chord
/// about `s / 2` deep inside the wall, so its lead piece is judged. A band
/// line that never leaves the stock has no exit edge at all.
fn exit_chord(stock: &Region, from: Point2, p: Point2, q: Point2, s: f64, depth: &impl Fn(Point2) -> f64) -> bool {
    let len = dist(p, q);
    let lerp = |a: Point2, b: Point2, t: f64| Point2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
    let Some(&b) = cuts(stock, p, q).iter().find(|&&t| t * len > EDGE_TOL) else {
        return false;
    };
    if b >= 1.0 {
        return false;
    }
    let e = lerp(p, q, b);
    let d0 = depth(from).max(0.0);
    let tol = EDGE_TOL + 0.25 * s.abs();
    (1..PIECE_SAMPLES).all(|j| {
        let t = f64::from(j) / f64::from(PIECE_SAMPLES);
        depth(lerp(from, e, t)) <= (1.0 - t) * d0 + tol
    })
}
