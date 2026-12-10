//! The manual cut sequence of a sheet cut (#4586): the user's order of
//! the contours, taken only when nothing in it is cut after the contour
//! that frees it. An unsafe order is refused by name, never reordered.
//!
//! Provenance: the inner-before-outer rule of `super::nest` (Tormach's
//! 1300PL manual, the LinuxCNC Plasma Primer) and the sheet order law of
//! `geometry::nesting::cut_order` (#2159); the manual sequence is the
//! behaviour that the SheetCam manual describes. Our own code.

use crate::cl::ContourRole;
use crate::geo2d::Loop;
use camcraft_geometry::nesting::cut_order::{validate_cut_order, CutFeature, CutGeometry, CutPhase, CutSide, PlannedCut};
use crate::machining2d::GenError;

use super::lead_plan::contour_name;
use super::nest::{self, Contour};
use super::Voice;

/// The cut order of `cs`: the automatic inner-first order when `manual`
/// is empty, else `manual` (contour numbers from 1) as indices - refused
/// by name when it is not each contour one time, when it cuts a contour
/// after a ring that frees it, or when the sheet order law refuses it.
pub fn resolve(cs: &[Contour], manual: &[usize], v: Voice) -> Result<Vec<usize>, GenError> {
    if manual.is_empty() {
        return Ok(nest::cut_order(cs));
    }
    let mut at: Vec<Option<usize>> = vec![None; cs.len()];
    for (pos, &n) in manual.iter().enumerate() {
        let Some(slot) = n.checked_sub(1).and_then(|k| at.get_mut(k)) else {
            return Err(v.invalid(format!(
                "the cut sequence names contour {n}, but the cut has {} contour(s) - give each contour of this cut one time",
                cs.len()
            )));
        };
        if slot.replace(pos).is_some() {
            return Err(v.invalid(format!("the cut sequence names contour {n} two times - each contour is cut one time")));
        }
    }
    if let Some(k) = at.iter().position(Option::is_none) {
        return Err(v.invalid(format!(
            "the cut sequence leaves out contour {} ({}) - give each contour of this cut one time, or clear the sequence",
            k + 1,
            contour_name(cs, k)
        )));
    }
    let order: Vec<usize> = manual.iter().map(|n| n - 1).collect();
    let pos = |k: usize| at.get(k).copied().flatten().unwrap_or(usize::MAX);
    for (k, c) in cs.iter().enumerate() {
        // Each ring around `k` frees it: `k` is cut first.
        let mut up = c.parent;
        let mut depth = 0usize;
        while let Some(ring) = up {
            if pos(ring) < pos(k) {
                return Err(unsafe_order(cs, ring, k, v));
            }
            depth += 1;
            if depth > cs.len() {
                break;
            }
            up = cs.get(ring).and_then(|q| q.parent);
        }
        // An open run that enters or touches a ring is cut before it.
        if c.role == ContourRole::Open {
            for (ring, q) in cs.iter().enumerate() {
                if q.role != ContourRole::Open && nest::run_affects_ring(&c.pts, q) && pos(ring) < pos(k) {
                    return Err(unsafe_order(cs, ring, k, v));
                }
            }
        }
    }
    // The sheet order law reads the same order by its own nesting.
    let mut features = Vec::with_capacity(cs.len());
    for (k, c) in cs.iter().enumerate() {
        let closed = c.role != ContourRole::Open;
        features.push(CutFeature {
            id: k as u64 + 1,
            geometry: if closed { CutGeometry::Closed(Loop::new(c.pts.clone())?) } else { CutGeometry::Open(c.pts.clone()) },
            side: CutSide::Auto,
            passes: vec![CutPhase::Breakthrough],
            release_phase: closed.then_some(CutPhase::Breakthrough),
        });
    }
    let cuts: Vec<PlannedCut> = manual.iter().map(|&n| PlannedCut { feature_id: n as u64, phase: CutPhase::Breakthrough }).collect();
    validate_cut_order(&features, &cuts).map_err(|e| v.invalid(format!("the cut sequence is refused by the sheet order law: {e}")))?;
    Ok(order)
}

fn unsafe_order(cs: &[Contour], ring: usize, inside: usize, v: Voice) -> GenError {
    v.invalid(format!(
        "the cut sequence cuts contour {} ({}) before contour {} ({}), which lies inside it or touches it - the outer cut frees the material, so the inner cut must come first; move contour {} earlier, or clear the sequence",
        ring + 1,
        contour_name(cs, ring),
        inside + 1,
        contour_name(cs, inside),
        inside + 1
    ))
}
