//! The pass round one run of the multi-axis Deburr (#5636): which
//! stretches are cut, with which pose, and where one piece goes on
//! through a corner of the run.
//!
//! The law. Two neighbouring edge segments whose poses have the same
//! axis are joined at their vertex when the two tip lines meet in one
//! point and the turn is toward the tool (or the run goes straight on).
//! The tip then stops at that meeting point (a mitre) and does not go
//! to the vertex: at the vertex the cone would cut the next break too
//! deep by `d (1 - cos turn)`, with `d` the distance from the axis to
//! the wall. A cone with its apex on both chamfer planes and one axis
//! is tangent to both planes, so it stays on the outer side of both.
//! A joined stretch is checked with the breaks of its neighbours
//! excused (`deburr_clear::Near`). A join counts only while the two
//! stretches at the vertex are both cut with the joined pose: the
//! joins are taken away one by one until that holds for each of them,
//! so no stretch relies on a neighbour that is not cut.
//!
//! Provenance: the cone tangency law of `deburr_pose` and the mitre of
//! `deburr_station`. Our own design notes; no vendor material consulted.

use crate::finishing3d::DeburrParams;
use crate::geometry::{Point3, Triangle};

use super::avoid::Shank;
use super::deburr_clear::{self, Near};
use super::deburr_pose::{ang, Lean, Pose};
use super::deburr_station::{clipped, dist2, layout, meet, Book, Seg, Side, Station, WELD2};
use super::deburr_unreached::Unreached;

/// The most neighbour breaks on each side that one stretch is checked
/// against. A run with more of them inside the tool's reach is closed
/// there, as at an end of the run.
const MAX_NEAR: usize = 64;

/// Why one stretch is not cut.
#[derive(Clone, Copy)]
enum Skip {
    /// No pose inside the max tilt, the rotary plane or the flank.
    NoPose,
    /// Every admitted pose fails the clearance check.
    Blocked,
}

/// What one stretch came to: its posed station, or why it has none.
type Pick = Result<Station, Skip>;

/// The fixed inputs of one ride.
pub(super) struct Ride<'a> {
    pub lean: &'a Lean,
    pub base: &'a DeburrParams,
    pub shank: Option<&'a Shank>,
    pub facets: &'a [Triangle],
    /// The longest stretch, mm: the tool diameter.
    pub step: f64,
}

/// One run laid out: segments, their first pose and the live joints.
/// `link[i]` joins segment `i` to the segment after it.
struct Net {
    segs: Vec<Seg>,
    lead: Vec<Option<Pose>>,
    link: Vec<bool>,
    closed: bool,
}

impl Net {
    fn next(&self, i: usize) -> Option<usize> {
        (i + 1 < self.segs.len()).then_some(i + 1).or((self.closed && !self.segs.is_empty()).then_some(0))
    }

    fn prev(&self, i: usize) -> Option<usize> {
        i.checked_sub(1).or((self.closed && !self.segs.is_empty()).then(|| self.segs.len() - 1))
    }

    fn side(&self, i: usize) -> Option<Side> {
        let (g, pose) = (self.segs.get(i)?, self.lead.get(i).copied().flatten()?);
        Some(Side { cr: g.cr, g: pose.g, t: g.t })
    }

    /// The segments joined to `i` within `reach` of its ends, as counts
    /// before and after it, and whether the span closes all the way round
    /// a closed loop through the live joint after `hi`.
    fn span(&self, i: usize, reach: f64) -> (usize, usize, bool) {
        // No segment twice on a short closed run: the two walks share
        // the run's other segments.
        let others = self.segs.len().saturating_sub(1);
        let (mut lo, mut left, mut far) = (i, 0usize, 0.0);
        while left < MAX_NEAR.min(others) && far < reach {
            let Some(p) = self.prev(lo).filter(|&p| self.link[p]) else { break };
            (lo, left, far) = (p, left + 1, far + self.segs[p].len);
        }
        let (mut hi, mut right, mut far) = (i, 0usize, 0.0);
        while right < MAX_NEAR.min(others - left) && far < reach {
            let Some(j) = self.next(hi).filter(|_| self.link[hi]) else { break };
            (hi, right, far) = (j, right + 1, far + self.segs[j].len);
        }
        let wrap = self.closed && others > 0 && left + right == others && self.link[hi];
        (left, right, wrap)
    }

    /// The breaks of that span in travel order.
    fn near(&self, i: usize, (left, right, wrap): (usize, usize, bool)) -> Vec<Near> {
        let mut at = i;
        for _ in 0..left {
            at = self.prev(at).unwrap_or(at);
        }
        let mut out = Vec::with_capacity(left + right + 1);
        for k in 0..=left + right {
            let g = &self.segs[at];
            out.push(Near { cr: g.cr, edge: g.edge, joined: k < left + right || wrap });
            at = self.next(at).unwrap_or(at);
        }
        out
    }
}

impl Ride<'_> {
    /// The pieces of one run: each is ridden in one go, with one plunge
    /// and one retract. A piece ends where a stretch is unreachable,
    /// and where the pose or the plane changes without a joint: no
    /// unchecked interpolation at contact.
    pub fn pieces(&self, run: &[Point3], book: &Book, w: f64, miss: &mut Unreached) -> Vec<Vec<Station>> {
        let (segs, stations) = layout(run, book, w, self.step, self.lean);
        let n = segs.len();
        let closed = n >= 3 && run.first().zip(run.last()).is_some_and(|(a, b)| dist2(*a, *b) <= WELD2);
        let lead = segs.iter().map(|g| self.lean.candidates(&g.cr, g.t, g.cr.chord(g.s)).first().copied()).collect();
        let mut net = Net { segs, lead, link: vec![false; n], closed };
        for i in 0..n {
            net.link[i] = net.next(i).is_some_and(|j| self.joins(&net, i, j, run.len()));
        }
        // Take the joints away that are not ridden on both sides, until
        // none is left: each round ends with fewer joints.
        let mut picks: Vec<(Option<Key>, Pick)> = vec![(None, Err(Skip::Blocked)); stations.len()];
        loop {
            let mut toward: Option<[f64; 3]> = None;
            for (k, st) in stations.iter().enumerate() {
                let key = (net.span(st.seg, self.step), self.ends(&net, k, st), toward.map(|a| a.map(f64::to_bits)));
                if picks[k].0 != Some(key) {
                    picks[k] = (Some(key), self.pick(&net, k, st, key.0, toward));
                }
                toward = picks[k].1.as_ref().ok().map(|got| got.pose.a);
            }
            let mut cut = false;
            for i in 0..net.segs.len() {
                let Some(j) = net.next(i).filter(|_| net.link[i]) else { continue };
                let rides = matches!(&picks[net.segs[i].last].1, Ok(a) if a.to.is_some()) && matches!(&picks[net.segs[j].first].1, Ok(b) if b.from.is_some());
                if !rides {
                    net.link[i] = false;
                    cut = true;
                }
            }
            if !cut {
                break;
            }
        }

        let mut out: Vec<Vec<Station>> = Vec::new();
        let mut cur: Vec<Station> = Vec::new();
        for (k, (_, pick)) in picks.iter().enumerate() {
            match pick {
                Ok(st) => {
                    if cur.last().is_some_and(|last| !rides_on(last, st)) {
                        out.push(std::mem::take(&mut cur));
                    }
                    cur.push(*st);
                }
                Err(why) => {
                    miss.add(matches!(why, Skip::NoPose), stations[k].p);
                    out.extend((!cur.is_empty()).then(|| std::mem::take(&mut cur)));
                }
            }
        }
        out.extend((!cur.is_empty()).then_some(cur));
        // A closed run whose seam is a joint: the last piece rides on
        // into the first.
        let seam = out.first().and_then(|pc| pc.first()).is_some_and(|st| st.from.is_some() && st.seg == 0)
            && out.last().and_then(|pc| pc.last()).is_some_and(|st| st.to.is_some() && st.seg + 1 == n);
        if seam && out.len() >= 2 {
            let head = out.remove(0);
            if let Some(tail) = out.last_mut() {
                tail.extend(head);
            }
        }
        out
    }

    /// Whether segment `i` can ride on into segment `j` at their vertex:
    /// consecutive whole edges, one break (setback and wedge, so the
    /// piece declares one depth and one width), one axis, and tip lines
    /// that meet on each pass.
    fn joins(&self, net: &Net, i: usize, j: usize, points: usize) -> bool {
        let (a, b) = (&net.segs[i], &net.segs[j]);
        let follows = if j > i { b.win == a.win + 1 } else { a.win + 2 == points && b.win == 0 };
        let vertex = dist2(a.ends.1, b.ends.0) <= WELD2 && dist2(a.edge.1, a.ends.1) <= WELD2 && dist2(b.edge.0, b.ends.0) <= WELD2;
        let (Some(sa), Some(sb)) = (net.side(i), net.side(j)) else { return false };
        let one_break = a.s == b.s && (a.cr.wedge_deg - b.cr.wedge_deg).abs() <= 1e-9;
        let one_axis = net.lead[i].zip(net.lead[j]).is_some_and(|(x, y)| same_axis(x.a, y.a));
        follows && vertex && one_break && one_axis && self.base.sizing.pass_setbacks(a.s).all(|sk| meet(self.lean, &sa, &sb, a.ends.1, sk).is_some())
    }

    /// The joints at the two ends of stretch `k`, when they are live.
    fn ends(&self, net: &Net, k: usize, st: &Station) -> (bool, bool) {
        let g = &net.segs[st.seg];
        (
            k == g.first && net.prev(st.seg).is_some_and(|p| net.link[p]),
            k == g.last && net.next(st.seg).is_some() && net.link[st.seg],
        )
    }

    /// The pose of one stretch: the first admitted pose, with its
    /// joints and the breaks of its neighbours; where that one is not
    /// clear, the clear pose nearest the previous axis, on its own.
    fn pick(&self, net: &Net, k: usize, st: &Station, span: (usize, usize, bool), toward: Option<[f64; 3]>) -> Pick {
        let g = &net.segs[st.seg];
        let cands = self.lean.candidates(&g.cr, g.t, g.cr.chord(g.s));
        let Some(first) = cands.first() else { return Err(Skip::NoPose) };
        let (from, to) = self.ends(net, k, st);
        let from = from.then(|| net.prev(st.seg).and_then(|p| net.side(p))).flatten();
        let to = to.then(|| net.next(st.seg).and_then(|j| net.side(j))).flatten();
        if let Some(got) = self.clear(st, first, (from, to), &net.near(st.seg, span)) {
            return Ok(got);
        }
        let mut rest = cands[1..].to_vec();
        let toward = toward.unwrap_or(first.a);
        rest.sort_by(|x, y| ang(x.a, toward).total_cmp(&ang(y.a, toward)));
        rest.into_iter().find_map(|c| self.clear(st, &c, (None, None), &[])).ok_or(Skip::Blocked)
    }

    /// The stretch with `pose`, trimmed to the bottom window, when each
    /// pass of it is clear. A joint is kept only at an untrimmed end.
    fn clear(&self, st: &Station, pose: &Pose, (from, to): (Option<Side>, Option<Side>), near: &[Near]) -> Option<Station> {
        let mut probe = clipped(st, self.lean, pose, self.base, self.shank)?;
        probe.from = from.filter(|_| dist2(probe.p, st.p) == 0.0);
        probe.to = to.filter(|_| dist2(probe.q, st.q) == 0.0);
        self.base
            .sizing
            .pass_setbacks(probe.s)
            .all(|sk| {
                probe.tips(self.lean, sk).is_some_and(|tips| {
                    deburr_clear::clear(self.lean, pose, &probe.cr, sk, probe.edge, tips, self.base.clearance_z, self.shank, self.facets, near)
                })
            })
            .then_some(probe)
    }
}

/// What decides the pose of one stretch: the joined span about its
/// segment, its own live joints and the axis it turns toward.
type Key = ((usize, usize, bool), (bool, bool), Option<[u64; 3]>);

fn same_axis(a: [f64; 3], b: [f64; 3]) -> bool {
    a.iter().zip(&b).all(|(x, y)| (x - y).abs() <= 1e-9)
}

/// Whether the tool feeds from `last` into `st` at the contact: through
/// a joint, or on one chamfer plane with an identical pose. Where the
/// plane turns without a joint, the tip between two planes would cut
/// the corner.
fn rides_on(last: &Station, st: &Station) -> bool {
    let joint = last.to.is_some() && st.from.is_some();
    let same = last.cr.n == st.cr.n
        && dist2(last.q, st.p) <= WELD2
        && last.s == st.s
        && last.cr.o1 == st.cr.o1
        && last.cr.c == st.cr.c
        && last.cr.wedge_deg == st.cr.wedge_deg
        && last.pose.a == st.pose.a;
    joint || same
}
