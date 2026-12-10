//! Laws (c), (c3) and (e), shank/holder reach against rest material, the mid-turn sweep and cycle reach - the shop practice of comparing cutter reach against wall height (machine-tool handbooks) on our own conservative rest model (split from `engine.rs` by M13.7; structure only).

use super::rest::Rest;
use super::types::{Mode, VerifyContext, Warning};

use crate::cl::{CycleKind, Toolpath};

/// What one law (c) run cost (#3588): the island slices it asked
/// for the sample set, and the (band, point, sample) pairs it tested.
/// Counted always - two integer adds - and read only by the tests.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) struct ReachStats {
    pub(super) slices: usize,
    pub(super) sample_tests: usize,
    /// Longest raw sample list one grid indexed (#5625). The tests read it.
    pub(super) max_raw: usize,
    /// Sum of those raw lists, before each grid's own dedup.
    pub(super) raw_sum: usize,
}

/// See [`band_reach_counted`].
pub(super) fn band_reach(
    path: &Toolpath,
    cx: &VerifyContext,
    rest: &Rest,
    chord_tol: f64,
    warns: &mut Vec<Warning>,
) {
    band_reach_counted(path, cx, rest, chord_tol, warns);
}

/// (c) Shank/holder reach against rest material, then (c3) its
/// mid-turn sweep twin. Mode::Radial stands it down (M5.2 F2) for
/// the reason Revolve's doctrine names inverted: a horizontal shank
/// lives in the meridian's world, and the enclosure built for it is
/// a vertical column - it over-reports a graze into the bore's own
/// walls, steel the door law already measured as the hole. (c3)'s
/// sweeps ride the same column and stand with it; the kernel's
/// chain self-check and door margins are the band law here.
///
/// #3588: the samples of all planes stay one logical set - the law reads
/// no sample's plane, so a wall sliced far below a move can still convict
/// it - but each band disc reads only the samples a grid places near it.
/// #5625: that grid is built and dropped one cut plane at a time. The
/// reserve of one grid is one plane, not the sum. The verdict over a
/// disc is a max over its samples (part outranks stock outranks clean)
/// and every reading is pure in the sample, so neither the order nor a
/// repeated sample can move it.
pub(super) fn band_reach_counted(
    path: &Toolpath,
    cx: &VerifyContext,
    rest: &Rest,
    chord_tol: f64,
    warns: &mut Vec<Warning>,
) -> ReachStats {
    let mut stats = ReachStats::default();
    // #1444: an undercut path's bands answer to the undercut law.
    if cx.mode == Mode::Undercut {
        return stats;
    }
    if !matches!(
        cx.mode,
        Mode::Engrave | Mode::Carve | Mode::Radial | Mode::Rotary
    ) {
        super::sample_batch::judge(path, cx, rest, chord_tol, warns, &mut stats);
    }
    stats
}

/// (e) Cycle reach: measure from the hole's material entry to the
/// commanded tip depth. The cutter radius is the only bore clearance
/// the cycle can establish. A wider band must stay at or above the
/// mouth, even when law (c) has no boundary samples in its annulus.
/// Keep the full assembly limit when all bands fit. Report the part
/// collision at the cycle's first move, without repeating the same hit.
///
/// The band limit applies only to a cycle whose cutter makes its own
/// bore (`cuts_its_own_bore`). A tap, bore or ream runs in a hole that
/// an earlier operation opened. The record does not carry that hole's
/// diameter, and the app judges such a shank against the real hole
/// (#84). Those cycles keep the full assembly limit here.
pub(super) fn cycle_reach(path: &Toolpath, cx: &VerifyContext, warns: &mut Vec<Warning>) {
    if path.cycles.is_empty() {
        return;
    }
    let cutter = super::Cutter::judged(cx.tool, cx.cutter);
    let full = cutter.flute_len + cutter.shank_len + cutter.holder_len;
    let mut reach = full;
    let dimensions_valid = cutter.radius > 0.0
        && full.is_finite()
        && [
            cutter.radius,
            cutter.flute_len,
            cutter.shank_len,
            cutter.holder_len,
            cutter.shank_radius,
            cutter.holder_radius,
        ]
        .into_iter()
        .all(|dimension| dimension.is_finite() && dimension >= 0.0);
    if dimensions_valid {
        for (above, radius, length) in cutter.shank_bands().into_iter().chain(cutter.holder_bands()) {
            if length > 0.0 && radius > cutter.radius {
                reach = reach.min(above);
            }
        }
    }
    for c in &path.cycles {
        let depth = c.entry_z - c.bottom_z;
        let limit = if cuts_its_own_bore(c.kind) { reach } else { full };
        if !dimensions_valid || !depth.is_finite() || depth > limit {
            let hit = Warning::ShankHit {
                at: c.first_move,
                part: true,
            };
            if !warns.contains(&hit) {
                warns.push(hit);
            }
        }
    }
}

/// True when the cycle's own cutter makes the bore that the tool body
/// follows down, so the cutter radius is the bore's only known
/// clearance. A tap, bore or ream follows a bore that an earlier
/// operation made. No wildcard arm: a new kind must choose its law.
fn cuts_its_own_bore(kind: CycleKind) -> bool {
    match kind {
        CycleKind::Spot | CycleKind::Drill | CycleKind::Peck | CycleKind::Deep => true,
        CycleKind::Tap
        | CycleKind::FloatingTap
        | CycleKind::Bore
        | CycleKind::BackBore
        | CycleKind::Ream
        | CycleKind::FineBore => false,
    }
}
