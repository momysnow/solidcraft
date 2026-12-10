//! The plasma cut's tabbed contours (#4585): a closed contour held by
//! tabs is cut as the stretches between its tab gaps, the torch struck
//! and put out once per stretch. Each stretch enters through the seat of
//! each closed contour ([`super::seat::Seat::stretch`], #4586): the
//! contour's own lead lengths and styles, and the edge start with its
//! refusals. A lead style that would run into the tab is laid square to
//! the cut. A tab on a hole the small-hole rule cuts, or on a contour
//! that carries a start or exit pick, is refused by name.
//!
//! Provenance: general plasma practice (tabs or micro-joints hold a
//! small part in the skeleton so it cannot tip up into the torch; the
//! SheetCam plasma manual, behaviour only) over the shared tab engine
//! ([`crate::sheet::tabs`]). Our own code.

use crate::machining2d::GenError;
use crate::path_picks::PickRole;
use crate::sheet::lead::LeadStyle;
use crate::sheet::nest::Contour;
use crate::sheet::tabs::{self, Gap};
use crate::sheet::Voice;

use super::emit::{is_small, Plan};
use super::seat::Seat;

fn invalid(why: String) -> GenError {
    Voice::PLASMA.invalid(why)
}

/// The style of a lead beside a tab. An arc or a tangent lead-in comes
/// from behind its start, and an arc or a tangent lead-out runs on past
/// its end - over the gap - and the two kerfs under one tab could cut
/// the tab free. So each style that leans to the gap (the arc, the
/// tangent, an angle under 90 degrees) is laid square to the cut. An
/// angle of 90 degrees or more leans away from the gap and stays.
fn beside_tab(style: LeadStyle) -> LeadStyle {
    match style {
        LeadStyle::Angled(a) if a >= 90.0 => style,
        _ => LeadStyle::Perpendicular,
    }
}

/// Plan the stretches of the contour of `seat` between the tab `gaps` on
/// its kerf ring (counter-clockwise). One plan per stretch, in cut order.
pub(super) fn plan(seat: &Seat<'_>, gaps: &[Gap], notes: &mut Vec<String>) -> Result<Vec<Plan>, GenError> {
    let Seat { c, ring, p, ask, label, .. } = *seat;
    let ccw = (c.role == crate::cl::ContourRole::Inner) != p.reversed;
    let held = gaps.first().map_or_else(|| "a tab".to_owned(), Gap::name);
    if is_small(c, p) {
        return Err(invalid(format!(
            "{label} is a small hole and carries {held} - the small-hole rule cuts a hole in one pass from its centre, so no tab can hold its slug; move the tab off the hole, or lower the small-hole diameter"
        )));
    }
    if let Some(at) = ask.start.map(|q| q.at(PickRole::Start)).or_else(|| ask.exit.map(|q| q.at(PickRole::Exit))) {
        return Err(invalid(format!(
            "{at}: {label} is held by tabs - each stretch between two tabs is pierced on its own, so the cut has no one start or exit; clear the point, or take the tabs off this contour"
        )));
    }
    // The leads of the contour (its override applied), each style turned
    // off the gap.
    let mut leads = seat.leads;
    let asked = (leads.style_in, leads.style_out);
    (leads.style_in, leads.style_out) = (beside_tab(asked.0), beside_tab(asked.1));
    let seat = Seat { leads, ..*seat };
    // The stretches come in the ring's counter-clockwise order. Cut them
    // in the order of travel, so each hop is over one tab only and the
    // spans of the contour walk once round it.
    let mut runs = tabs::stretches(ring, gaps, ccw);
    if !ccw {
        runs.reverse();
    }
    if !p.finish.is_plain() {
        // #4584: said, not dropped in silence.
        notes.push(format!("plasma: {label} (tabbed) takes no corner loops and no overcut - each stretch ends beside a tab"));
    }
    let mut out = Vec::with_capacity(runs.len());
    for (j, run) in runs.iter().enumerate() {
        if run.len() < 2 {
            continue;
        }
        let here = format!("{label} stretch {}", j + 1);
        let done = seat.stretch(run, &here, notes)?;
        // The path rules read this stretch's corners on the part contour
        // under it, as an open run.
        let under = Contour::run(tabs::under(&c.pts, run, ccw));
        out.push(Plan { pierce: done.pierce, lit: done.lit, small: None, comp: None, n_in: done.n_in, n_out: done.n_out, lap: 0.0, under: Some(under), detours: Vec::new() });
    }
    notes.push(format!(
        "plasma: {label} is held by {} tab(s) - cut as {} stretch(es), the torch struck once for each, led in and out straight",
        gaps.len(),
        out.len()
    ));
    // Said, not dropped in silence (#4586): what the lead plan asked and
    // a tabbed contour does not take as asked.
    let leans = |s: LeadStyle| s != LeadStyle::Arc && s != beside_tab(s);
    if leans(asked.0) || leans(asked.1) {
        notes.push(format!(
            "plasma: {label} (tabbed) is led in and out square to the cut - its tangent or angled lead would run over a tab"
        ));
    }
    if leads.corner_start {
        notes.push(format!("plasma: {label} (tabbed) starts each stretch beside its tab - the corner start is not used"));
    }
    if p.leads.edge_start {
        notes.push(format!(
            "plasma: {label} (tabbed) starts each of its {} stretch(es) off the plate edge - a straight lead-in from the edge, with no pierce through the plate",
            out.len()
        ));
    }
    if p.control_comp {
        notes.push(format!(
            "plasma: {label} (tabbed) rides the computer's kerf offset - each stretch is too short a G41/G42 span to trust"
        ));
    }
    Ok(out)
}
