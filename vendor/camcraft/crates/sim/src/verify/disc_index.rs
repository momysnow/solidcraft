//! Law (c)'s discs, indexed once per path (#5625) - the same uniform-grid cells as [`super::sample_grid`], inverted so one plane of samples can ask them and then be dropped.
//!
//! Each disc is stored once (the #5808 review: copying a disc into every
//! cell of its box cost about 2.2 KB per path point, with no bound). The
//! answer is the same set, in the same order, as that copy:
//!
//! - a disc's box is the cell range a [`super::sample_grid`] range query
//!   reads for it (same `query_margin`, same `SPAN_LIMIT`);
//! - a disc whose box is `w` cells wide goes to the width class
//!   `s = max(w, 1)`, in the one coarse cell (`s` x `s` fine cells) that
//!   holds its box's low corner;
//! - a sample in fine cell `ix` lies in a box only if `ix - s <= x0 <= ix`,
//!   so the box's corner sits in the sample's coarse cell or the one
//!   below it: a query reads 2 x 2 coarse cells per class and keeps the
//!   discs whose box holds the sample's fine cell;
//! - a disc the grid cannot bound is asked of every sample, and a sample
//!   the grid cannot place is asked of every disc, as before.
//!
//! Memory is one stored `usize` id per disc (plus at most one map slot per
//! disc) and O(number of discs) total space, the owned `Vec<Disc>` and
//! reserved bucket/map capacity included.

use std::collections::HashMap;

use super::rest::Cut;
use super::sample_grid::{SPAN_LIMIT, cell_index, query_margin};
use crate::geo2d::Point2;

/// One band disc along a move. The spatial index stores its index, not a copy.
pub(super) struct Disc {
    pub pc: Point2,
    pub rad: f64,
    pub r2: f64,
    pub tip: Point2,
    pub kerf2: f64,
    pub h0: f64,
    pub mov: usize,
    pub group: usize,
    pub slot: usize,
    pub upto: usize,
    pub partial: Option<[Cut; 2]>,
}

/// One width class: the coarse cell width in fine cells, and its buckets.
struct Class {
    span: i64,
    buckets: HashMap<(i64, i64), Vec<usize>>,
}

/// Discs, each stored once, answering which of them a sample-grid range
/// query would have read a sample for. A disc the grid cannot bound is
/// asked of every sample. A sample the grid cannot place is asked of
/// every disc.
pub(super) struct DiscIndex {
    cell: f64,
    discs: Vec<Disc>,
    /// Ordered by `span`; at most `SPAN_LIMIT` classes.
    classes: Vec<Class>,
    always: Vec<usize>,
}

/// The fine-cell box `[x0, y0, x1, y1]` a range query reads for `d`, or
/// `None` where the grid cannot bound it (the query scans everything).
fn disc_box(d: &Disc, cell: f64) -> Option<[i64; 4]> {
    let m = query_margin(d.rad, d.pc.x, d.pc.y);
    let x0 = cell_index(d.pc.x - m, cell)?;
    let y0 = cell_index(d.pc.y - m, cell)?;
    let x1 = cell_index(d.pc.x + m, cell)?;
    let y1 = cell_index(d.pc.y + m, cell)?;
    if x1.saturating_sub(x0) > SPAN_LIMIT || y1.saturating_sub(y0) > SPAN_LIMIT {
        return None;
    }
    Some([x0, y0, x1, y1])
}

impl DiscIndex {
    pub(super) fn new(discs: Vec<Disc>, cell: f64) -> Self {
        let cell = if cell.is_finite() && cell > 0.0 { cell } else { f64::NAN };
        let mut classes: Vec<Class> = Vec::new();
        let mut always = Vec::new();
        for (id, d) in discs.iter().enumerate() {
            let Some([x0, y0, x1, y1]) = disc_box(d, cell) else {
                always.push(id);
                continue;
            };
            // 1..=SPAN_LIMIT: an empty box (never matched) still sits in class 1.
            let span = x1.saturating_sub(x0).max(y1.saturating_sub(y0)).clamp(1, SPAN_LIMIT);
            let k = match classes.binary_search_by_key(&span, |c| c.span) {
                Ok(k) => k,
                Err(k) => {
                    classes.insert(k, Class { span, buckets: HashMap::new() });
                    k
                }
            };
            if let Some(c) = classes.get_mut(k) {
                c.buckets.entry((x0.div_euclid(span), y0.div_euclid(span))).or_default().push(id);
            }
        }
        Self { cell, discs, classes, always }
    }

    /// The disc of id `k` (an id [`Self::cover`] gave).
    pub(super) fn disc(&self, k: usize) -> Option<&Disc> {
        self.discs.get(k)
    }

    /// Ids of the discs whose box holds `q`, ascending, then the discs
    /// the grid cannot bound. Cleared into `out`.
    pub(super) fn cover(&self, q: Point2, out: &mut Vec<usize>) {
        out.clear();
        let (Some(ix), Some(iy)) = (cell_index(q.x, self.cell), cell_index(q.y, self.cell)) else {
            out.extend(0..self.discs.len());
            return;
        };
        for c in &self.classes {
            let (cx, cy) = (ix.div_euclid(c.span), iy.div_euclid(c.span));
            for bx in [cx.saturating_sub(1), cx] {
                for by in [cy.saturating_sub(1), cy] {
                    let Some(ids) = c.buckets.get(&(bx, by)) else { continue };
                    out.extend(ids.iter().copied().filter(|&k| {
                        self.discs
                            .get(k)
                            .and_then(|d| disc_box(d, self.cell))
                            .is_some_and(|[x0, y0, x1, y1]| x0 <= ix && ix <= x1 && y0 <= iy && iy <= y1)
                    }));
                }
            }
        }
        out.sort_unstable();
        out.extend(self.always.iter().copied());
    }

    /// Ids the index holds: each disc once, in a bucket or in `always`.
    #[cfg(test)]
    pub(super) fn stored_entries(&self) -> usize {
        self.classes.iter().flat_map(|c| c.buckets.values()).map(Vec::len).sum::<usize>() + self.always.len()
    }
}
