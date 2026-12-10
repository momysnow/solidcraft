//! Provenance: original split of coaxial wall chains at enclosed cavities, from straight-tool
//! reach (a tool fed along the axis passes no wall narrower than the walls it came through), for #5186.

use super::cylinder::{cmp64, hypot};
use super::recognize::{Found, FIT_TOL, MERGE_DXY};

/// Where each coaxial wall component goes after the cavity split.
pub(super) struct Runs {
    /// The run of each component; `None` for an enclosed cavity wall.
    pub(super) id: Vec<Option<usize>>,
    /// For each run: (air beyond its low end, air beyond its high end).
    pub(super) air: Vec<(bool, bool)>,
}

/// Two components on one axis line whose spans touch or overlap.
fn touches(a: &Found, b: &Found) -> bool {
    hypot(a.cu - b.cu, a.cv - b.cv) <= MERGE_DXY
        && a.smin <= b.smax + 1e-6
        && b.smin <= a.smax + 1e-6
}

/// Combined axial span `(smin, smax, max_rad)` of a non-empty contiguous
/// block of walls, or `None` if any wall has a non-finite or inverted span.
fn block_span(found: &[Found], block: &[usize]) -> Option<(f64, f64, f64)> {
    if block.is_empty() {
        return None;
    }
    let mut smin = f64::INFINITY;
    let mut smax = f64::NEG_INFINITY;
    let mut max_rad = f64::NEG_INFINITY;
    for &idx in block {
        let w = found[idx];
        if !w.smin.is_finite() || !w.smax.is_finite() || !w.rad.is_finite() || w.smax < w.smin {
            return None;
        }
        smin = smin.min(w.smin);
        smax = smax.max(w.smax);
        max_rad = max_rad.max(w.rad);
    }
    let span = smax - smin;
    (span.is_finite() && span >= 0.0).then_some((smin, smax, max_rad))
}

/// An internal groove (an O-ring, circlip or relief groove) in a bore
/// of radius `bore`: a contiguous block of wider walls whose combined
/// axial span is no longer than the bore diameter. It does not split
/// the chain: the walls fold as before #5186, into one hole with the
/// narrowest radius, the whole span and the `stepped` flag. A drill of
/// that radius passes each wall of the run, so the through verdict of
/// the fold stays true for it. Only a longer chamber (single-wall or
/// stepped) is an enclosed cavity between two holes. A non-finite or
/// inverted span is never a groove.
fn is_groove(found: &[Found], block: &[usize], bore: f64) -> bool {
    let Some((smin, smax, _)) = block_span(found, block) else {
        return false;
    };
    let span = smax - smin;
    span.is_finite() && bore.is_finite() && span <= 2.0 * bore + FIT_TOL
}

/// Mark each wall in a sorted coaxial chain that belongs to an enclosed
/// cavity rather than a bore, counterbore or internal groove.
fn find_cavities(found: &[Found], chain: &[usize]) -> Vec<bool> {
    let m = chain.len();
    let r: Vec<f64> = chain.iter().map(|&i| found[i].rad).collect();
    let mut cavity = vec![false; m];
    loop {
        let mut changed = false;
        let mut seg_lo = 0;
        while seg_lo < m {
            if cavity[seg_lo] {
                seg_lo += 1;
                continue;
            }
            let mut seg_hi = seg_lo;
            while seg_hi < m && !cavity[seg_hi] {
                seg_hi += 1;
            }
            let len = seg_hi - seg_lo;
            // Narrowest wall strictly before / after each position inside this segment.
            let mut before = vec![f64::INFINITY; len];
            for k in 1..len {
                before[k] = before[k - 1].min(r[seg_lo + k - 1]);
            }
            let mut after = vec![f64::INFINITY; len];
            for k in (0..len.saturating_sub(1)).rev() {
                after[k] = after[k + 1].min(r[seg_lo + k + 1]);
            }
            // 1. Interior contiguous enclosed blocks: wider than a wall on
            // each side. A contiguous block whose combined axial span
            // exceeds the bore diameter is a cavity (single-wall or
            // stepped), not a groove.
            let is_enclosed = |j: usize| {
                let rad = r[seg_lo + j];
                rad > before[j] + FIT_TOL && rad > after[j] + FIT_TOL
            };
            let mut k = 0;
            while k < len {
                if !is_enclosed(k) {
                    k += 1;
                    continue;
                }
                let lo = k;
                while k < len && is_enclosed(k) {
                    k += 1;
                }
                let hi = k;
                let bore = before[lo].min(after[hi - 1]);
                if !is_groove(found, &chain[seg_lo + lo..seg_lo + hi], bore) {
                    cavity[seg_lo + lo..seg_lo + hi].fill(true);
                    changed = true;
                }
            }
            // 2. Cavity-edge steps exposed by a split: a wall bordering
            // cavity air that is wider than a wall toward the open mouth
            // cannot be reached by a straight tool from either end.
            if seg_lo > 0 {
                for j in 0..len {
                    if r[seg_lo + j] > after[j] + FIT_TOL {
                        if !cavity[seg_lo + j] {
                            cavity[seg_lo + j] = true;
                            changed = true;
                        }
                    } else {
                        break;
                    }
                }
            }
            if seg_hi < m {
                for j in (0..len).rev() {
                    if r[seg_lo + j] > before[j] + FIT_TOL {
                        if !cavity[seg_lo + j] {
                            cavity[seg_lo + j] = true;
                            changed = true;
                        }
                    } else {
                        break;
                    }
                }
            }
            seg_lo = seg_hi;
        }
        if !changed {
            break;
        }
    }
    cavity
}

/// Split each chain of touching coaxial walls where a contiguous block
/// of walls is wider than a wall on each side of it. A straight tool
/// enters a hole from one end and passes only walls no narrower than
/// those before it, so such a block is reached from neither end: it is
/// an enclosed cavity (#5186), not a counterbore. A counterbore at
/// either end is reached from its own end and stays in the run, so a
/// stepped hole folds as before. A groove (`is_groove`) is no cavity
/// and stays in the run. The runs on the two sides of a cavity are
/// separate holes, and the split is logged as a warning.
pub(super) fn split(found: &[Found]) -> Runs {
    let n = found.len();
    let mut id = vec![None; n];
    let mut air: Vec<(bool, bool)> = Vec::new();
    let mut seen = vec![false; n];
    for start in 0..n {
        if seen[start] {
            continue;
        }
        seen[start] = true;
        let mut chain = vec![start];
        let mut k = 0;
        while k < chain.len() {
            let a = found[chain[k]];
            for j in 0..n {
                if !seen[j] && touches(&a, &found[j]) {
                    seen[j] = true;
                    chain.push(j);
                }
            }
            k += 1;
        }
        // From the high end to the low end of the axis.
        chain.sort_by(|&a, &b| {
            cmp64(found[b].smax, found[a].smax).then(cmp64(found[b].smin, found[a].smin))
        });
        let m = chain.len();
        let cavity = find_cavities(found, &chain);
        let mut current: Option<usize> = None;
        let mut air_high = false;
        let mut k = 0;
        while k < m {
            if cavity[k] {
                let lo = k;
                while k < m && cavity[k] {
                    k += 1;
                }
                let first = found[chain[lo]];
                let (smin, smax, max_rad) =
                    block_span(found, &chain[lo..k]).unwrap_or((first.smin, first.smax, first.rad));
                tracing::warn!(
                    "hole recognition: enclosed cavity R{:.3} spans {:.3}..{:.3} on the axis at \
                     ({:.3}, {:.3}); the bores on its two sides are separate holes and each is \
                     blind at the cavity - set the depth by hand to drill across it (#5186)",
                    max_rad,
                    smin,
                    smax,
                    first.cu,
                    first.cv
                );
                if let Some(run) = current.take() {
                    air[run].0 = true;
                }
                air_high = true;
                continue;
            }
            let run = match current {
                Some(run) => run,
                None => {
                    air.push((false, air_high));
                    air_high = false;
                    current = Some(air.len() - 1);
                    air.len() - 1
                }
            };
            id[chain[k]] = Some(run);
            k += 1;
        }
    }
    Runs { id, air }
}
