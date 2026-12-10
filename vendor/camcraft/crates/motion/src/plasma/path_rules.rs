//! The plasma cut's path rules and action points (#4583): each planned
//! contour becomes a [`Stretch`], the rules and the action points lay
//! their intervals on it, and its lit pieces are split and marked with
//! the feed factor, the THC lock and the signals that hold over them.
//!
//! Provenance: see `crate::sheet::rules` (LinuxCNC Plasma Primer, the
//! SheetCam plasma manual, behaviour only). Our own code.

use crate::geo2d::Point2;
use crate::sheet::corner::Detour;
use crate::machining2d::GenError;
use crate::sheet::lead::Piece;
use crate::sheet::nest::Contour;
use crate::sheet::rules_apply::{piece_len, rule_intervals, split, Interval, Marked, Stretch};
use crate::sheet::Voice;

use super::{PlasmaParams, PICK_REACH_KERFS};

/// What the rules need of one planned contour: where its torch is
/// struck, its lit pieces, how many of them are the lead-in and the
/// lead-out, whether the small-hole rule cut it, and its ring's lap.
pub(super) struct Planned<'a> {
    pub id: u32,
    pub pierce: Point2,
    pub lit: &'a [Piece],
    pub n_in: usize,
    pub n_out: usize,
    pub small: bool,
    pub lap: f64,
    pub contour: &'a Contour,
    /// The corner loops of the ride, from the start of the ride (#4584).
    pub detours: &'a [Detour],
}

fn pieces_len(start: Point2, pieces: &[Piece]) -> Vec<f64> {
    let mut at = start;
    pieces
        .iter()
        .map(|q| {
            let l = piece_len(at, *q);
            at = q.to();
            l
        })
        .collect()
}

fn plain(lit: &[Piece]) -> Vec<Marked> {
    lit.iter().map(|q| Marked { piece: *q, feed: 1.0, thc: false, signals: Vec::new() }).collect()
}

/// Split and mark every planned contour's lit pieces. With no rule the
/// pieces come back as they went in, each at the plain feed.
pub(super) fn lay(plans: &[Planned], p: &PlasmaParams, notes: &mut Vec<String>) -> Result<Vec<Vec<Marked>>, GenError> {
    let r = &p.rules;
    if r.is_empty() {
        return Ok(plans.iter().map(|q| plain(q.lit)).collect());
    }
    let stretches: Vec<Stretch> = plans
        .iter()
        .map(|q| {
            let lens = pieces_len(q.pierce, q.lit);
            let total: f64 = lens.iter().sum();
            let r0: f64 = lens.iter().take(q.n_in).sum();
            let tail: f64 = lens.iter().rev().take(q.n_out).sum();
            Stretch {
                start: q.pierce,
                pieces: q.lit,
                ride: (r0, (total - tail).max(r0)),
                small: q.small,
                nominal: &q.contour.pts,
                closed: q.contour.role != crate::cl::ContourRole::Open,
                lap: q.lap,
                // The ride starts where the lead-in ends.
                detours: q.detours.iter().map(|d| Detour { from: d.from + r0, to: d.to + r0, extra: d.extra }).collect(),
            }
        })
        .collect();
    let mut ivs: Vec<Vec<Interval>> = Vec::with_capacity(plans.len());
    let mut corners = 0usize;
    for st in &stretches {
        let (v, hits) = rule_intervals(r, st);
        corners += hits;
        ivs.push(v);
    }
    let reach = PICK_REACH_KERFS * p.kerf;
    for (i, a) in r.actions.iter().enumerate() {
        let n = i + 1;
        let best = stretches
            .iter()
            .enumerate()
            .filter_map(|(k, st)| st.project(a.at, (0.0, st.total())).map(|(s, d)| (k, s, d)))
            .min_by(|x, y| x.2.total_cmp(&y.2));
        let Some((k, s, d)) = best.filter(|b| b.2 <= reach) else {
            return Err(Voice::PLASMA.invalid(format!(
                "action point A{n} at ({:.3}, {:.3}) stands farther than {reach:.3} mm from every cut - move it onto a contour",
                a.at.x, a.at.y
            )));
        };
        let total = stretches[k].total();
        if s + a.length > total + 1e-9 {
            notes.push(format!(
                "plasma: action point A{n} runs past the torch off of contour C{} - it holds to the end of the cut, {:.3} mm",
                plans[k].id,
                total - s
            ));
        }
        notes.push(format!("plasma: action point A{n} lies on contour C{} ({d:.3} mm from the picked point)", plans[k].id));
        ivs[k].push(Interval { from: s, to: (s + a.length).min(total), feed: a.feed, thc: a.thc_lock, signal: a.signal.clone() });
    }
    let out: Vec<Vec<Marked>> = stretches.iter().zip(&ivs).map(|(st, v)| split(st, v)).collect();
    let slowed = out.iter().flatten().filter(|m| m.feed < 1.0).count();
    let locked = out.iter().flatten().filter(|m| m.thc).count();
    notes.push(format!(
        "plasma: path rules - {corners} corner(s) found, {slowed} piece(s) slowed, the THC locked over {locked} piece(s)"
    ));
    Ok(out)
}
