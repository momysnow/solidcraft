//! The `verify` dispatcher: runs the verifier's laws (a)-(f2) in their fixed order, each specced from the public sources named in `verify`'s module law (split from `verify.rs` by M5.0.1 and into law modules by M13.7; structure only).

use super::types::{VerifyContext, Warning};
use super::laws::{bands_vs_fixtures, rapids_vs_fixtures_spindle};
use super::axis_door::axis_door;
use super::rest::Rest;
use super::types::Mode;
use super::{crossing, finish, rapids, reach, section};

use crate::cl::Toolpath;
use crate::stock_sim::Columns;

/// Verify a generated path. Grid-bucketed in feed count (crossings), linear
/// per sample for the rest; called by the operation layer after
/// generation, never on a systems hot path.
pub fn verify(path: &Toolpath, cx: &VerifyContext) -> Vec<Warning> {
    verify_bodies(path, cx, &[])
}

/// [`verify`] of a path cut on a model that is the union of touching
/// bodies (M13.11): `bodies` are the per-solid index ranges of
/// `cx.model`, and every plane-section reader (the gouge law's islands,
/// the column surface, the posed rapid's overhead) reads the plane as
/// the 2D union of the bodies' own sections - a seam of two coincident
/// walls between two models is interior, never a failed slice that
/// convicts every move at that plane. Fewer than two ranges is
/// [`verify`], byte for byte.
pub fn verify_bodies(
    path: &Toolpath,
    cx: &VerifyContext,
    bodies: &[std::ops::Range<usize>],
) -> Vec<Warning> {
    verify_bodies_with_prior(path, cx, bodies, || None, 0.0)
}

/// Verify the bodies, re-reading only law (c)'s reach warnings against
/// the material left by earlier operations. The prior grid is requested
/// only when that law reports a shank or holder collision. Solid-law,
/// undercut, cycle and mid-turn warnings retain their own verdicts.
pub fn verify_bodies_with_prior<'a>(
    path: &Toolpath,
    cx: &VerifyContext,
    bodies: &[std::ops::Range<usize>],
    prior: impl FnOnce() -> Option<Columns<'a>>,
    z_tol: f64,
) -> Vec<Warning> {
    let mut warns: Vec<Warning> = Vec::new();

    // The axis door (#1312): a non-finite or zero-length tool axis is
    // NonFinite's, and a non-unit one is normalised once, so no law
    // below reads a scaled or unreadable pose.
    let door = axis_door(path);
    let path: &Toolpath = &door.path;
    for (i, m) in path.moves.iter().enumerate() {
        if !(m.from.is_finite() && m.to.is_finite()) || door.refused.contains(&i) {
            warns.push(Warning::NonFinite { at: i });
        }
    }

    // The chord budget is shared by laws (a)-(f), so it is bound here,
    // outside every mode gate.
    let chord_tol = cx.gouge_tol;

    // (a) Crossing - [`crossing::crossings`].
    warns.extend(crossing::crossings(path, cx, chord_tol));

    // The plane-section cache and rest-material surface shared by laws
    // (b), (c), (c3) and (d) - [`Rest`].
    let rest = Rest::new(path, cx, chord_tol, bodies);

    // (b) Gouge, then (b2) the solid law, with the op's real tip
    // (M13.7) - [`section`].
    let cutter = super::Cutter::judged(cx.tool, cx.cutter);
    let lift = cutter.tip_height();
    if section::judged(cx.mode) {
        section::tangency(path, cx, &rest, lift, chord_tol, &mut warns);
        section::solid(path, cx, &cutter, &mut warns);
    } else if cx.mode == Mode::Undercut {
        // #1444: no region tangency under a roof; the mesh still speaks.
        section::solid(path, cx, &cutter, &mut warns);
    } else if cx.mode == Mode::Envelope
        && !(cx.tool.nose_radius.is_finite() && cx.tool.nose_radius > 0.0)
        && let Some(facets) = cx.model
    {
        // #4062: the envelope measures cutting, and (d)'s height field
        // cannot see an upward rapid crossing a roof. #4684: nor a posed
        // sideways rapid whose shank passes through the part while the
        // ball is clear, and law (c) skips rapids. Sweep EVERY rapid
        // against the part with the whole stack, in both directions.
        // Nose-center turning paths stay with the revolved verdict (f).
        let law = super::SolidLaw {
            step: 0.0, // only straight rapids enter this check
            allow: cx.tightened(cx.gouge_tol),
            hole_walls: false,
        };
        warns.extend(super::solid::envelope_rapid_hits(path, facets, &cutter, &law, cx.finish_tol));
    }

    // (c) Shank/holder reach and (c3) the mid-turn sweep - [`reach`].
    // Keep this law's warnings separate: a prior height field cannot
    // acquit the solid or undercut laws' shank collisions.
    let mut reach_warns = Vec::new();
    reach::band_reach(path, cx, &rest, chord_tol, &mut reach_warns);
    if reach_warns.iter().any(|w| matches!(w, Warning::ShankHit { .. }))
        && let Some(prior) = prior()
    {
        super::prior::acquit_reach_by_prior(path, cx, &prior, z_tol, &mut reach_warns);
    }
    warns.extend(reach_warns);

    // (g) The undercut law (#1444) - [`super::undercut`]: it owns the
    // bands and the Z moves of an undercut path.
    if cx.mode == Mode::Undercut {
        super::undercut::undercut_law(path, cx, &rest, &cutter, &mut warns);
    }

    // (c2) Bands against fixtures (M3.2 stage B) - the law lives in
    // [`bands_vs_fixtures`] so the post gate can run it without a
    // region. Run for EVERY mode: steel has no tangency courtesy.
    if !cx.fixtures.is_empty() {
        warns.extend(bands_vs_fixtures(
            path,
            cx.tool,
            cx.fixtures,
            cx.spindle,
            chord_tol,
        ));
    }

    // (d) Rapids in stock - [`rapids`].
    let mut rapid_warns = Vec::new();
    rapids::rapids_in_stock(path, cx, &rest, &cutter, &mut rapid_warns);
    // #1445: a fine bore's stopped-spindle rapids are read with the
    // stopped bar, inside the cylinder its own feed in cut. Only law (d)
    // is acquitted: the solid law's shank and holder collisions remain.
    super::fine_bore::acquit(path, cx.tool.radius, cx.tool.shank_radius, &mut rapid_warns);
    warns.extend(rapid_warns);

    // (d2) Rapids against fixtures (M3.2 stage B) - the law lives in
    // [`rapids_vs_fixtures`] so the post gate can run it without a
    // region.
    if !cx.fixtures.is_empty() {
        warns.extend(rapids_vs_fixtures_spindle(path, cx.tool, cx.fixtures, cx.spindle));
    }

    // (d3) Feed plunge depth (#3679) - [`plunge_depth`]: a feed descent
    // judged against the floor the cuts before it left under the full
    // disc, at the op's stated stepdown. Advisory by the #3525 pattern.
    super::plunge_depth::plunge_depth(path, cx, &rest, &cutter, &mut warns);

    // (d4) Descents into the thin stock the prism misses (#5681) -
    // [`super::thin_stock`]: silent unless the context names that stock.
    super::thin_stock::thin_stock(path, cx, &rest, &cutter, &mut warns);

    // (e) Cycle reach - [`reach::cycle_reach`].
    reach::cycle_reach(path, cx, &mut warns);

    // (f) Finish envelope and (f2) posed contact - [`finish`].
    finish::finish_envelope(path, cx, chord_tol, &mut warns);

    warns
}
