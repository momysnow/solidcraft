//! Pre-drilled entry on the 3-D rough's plain ladder (#1449, fifth
//! slice): a level whose cutter-centre area holds a hole an earlier
//! operation opened is entered by a straight plunge down that hole, at
//! the plunge feed, to the level's plane - no helix, no ramp - and the
//! cut leaves the hole along one feed on the plane to the first pass.
//!
//! The generator never decides a hole is there: the caller hands over
//! only holes it has PROVED open under the tool's disc, each with the
//! depth it is open to ([`PreHole::floor`], the 2-D pocket's type and
//! proof). The ladder then asks three things of a hole at each level:
//! - it is open to the level's plane (`floor <= z`);
//! - its centre is inside the level's cutter-centre area as the level
//!   law computes it BEFORE the re-machining mask (the mask drops the
//!   air of the hole itself; the unmasked area is where the tool stands
//!   clear of the part at this plane and, by the superset law, at every
//!   plane above it);
//! - the plan, re-seated on the hole by the 2-D pocket's re-seat
//!   (`machining2d::predrilled::reseat`: the pass point nearest the
//!   hole becomes the first pass start; an open pass is split there
//!   into its tail and its head), is reached from the hole by a chord
//!   inside that area that crosses no planned pass.
//!
//! The head of a split pass, and any pass the links cannot reach at
//! depth afterwards, is restarted by the ladder's own restart law
//! (`reentry`), as on every 3-D level: a straight plunge where this
//! path has cut the column (the split point, beside the hole), else the
//! asked entry.
//!
//! A level that fails one keeps the asked entry and says why by name.
//! So does a level this slice does not read: a tool that is not
//! centre-cutting (the plunge law reads only this path's own cuts), a
//! forced pass start (Inside / Outside), and a level the HSM plan
//! spirals (its plan grows from its own entry bore; seating it on a
//! hole is owed, named on #1449). A level entered from the air outside
//! the stock keeps that entry: it bores into nothing already.
//!
//! Provenance: the shop practice of drilling a start hole and plunging
//! the end mill down it (machine-tool handbooks: pocket milling entry
//! methods); the selection and proof rules are this crate's. No vendor
//! material consulted.

use super::descent::{self, Ask, feed_down};
use super::feed::{guard_input, home};
use super::floor_levels::{coarse_step, cut_levels};
use super::hsm::LevelPlan;
use super::ladder::ladder;
use super::level_ctx::{LevelCtx, feed_leg, traverse};
use super::open_side::OpenStock;
use super::params::Pocket3DParams;

use crate::cl::{PathBuilder, Toolpath, lattice};
use crate::entry::chord_hits_plan;
use crate::geo2d::{Point2, Region};
use crate::geometry::Triangle;
use crate::machining2d::{AdaptiveMethod, GenError, PassStart, PreHole, chord_clears, reseat_on_hole};
use crate::stock_sim::Columns;

/// Height slack: a hole open exactly to the level's plane serves it.
const Z_EPS: f64 = 1e-6;

/// Said where the tool may not plunge down a hole it did not cut.
pub const PREDRILLED_NOT_CENTER_CUTTING: &str =
    "entry: pre-drilled entry not used - the tool is not centre-cutting, and the plunge law cannot yet read a hole it did not cut; the asked entry stands";

/// Said where the user's pass start orders the level's rings.
pub const PREDRILLED_PASS_START: &str =
    "entry: pre-drilled entry not used - Pass starts at (Inside / Outside) orders the passes of each level; the asked entry stands";

/// Said where the HSM plan spirals a level out of its own entry bore.
pub const PREDRILLED_HSM: &str =
    "entry: pre-drilled entry not used on the levels the Adaptive plan spirals - that plan is not seated on a hole yet; the asked entry stands";

/// [`super::pocket3d_open_prev`] with the holes the caller proved open.
/// With no hole, or with pre-drilled entry off in the approach, it is
/// that path, move for move.
pub fn pocket3d_predrilled(
    facets: &[Triangle],
    footprint: &Region,
    stock: Option<OpenStock<'_>>,
    p: &Pocket3DParams,
    mask: Option<&Columns<'_>>,
    holes: &[PreHole],
) -> Result<Toolpath, GenError> {
    guard_input(facets, footprint, p)?;
    let zs = cut_levels(facets, p, coarse_step(p))?;
    ladder(facets, footprint, p, &zs, None, mask, home(p), false, None, stock, None, AdaptiveMethod::Spiral, p.stock_to_leave, None, holes)
}

fn usable(h: &PreHole) -> bool {
    h.at.x.is_finite() && h.at.y.is_finite() && h.floor.is_finite()
}

/// The plan re-seated on the hole `h` (inside `center`) by the 2-D
/// pocket's re-seat, or `None` where the cut cannot leave the hole for
/// the first pass: the chord from the hole to the pass start must stay
/// inside `center` and cross none of the plan.
fn seated(passes: &[Vec<Point2>], h: &PreHole, center: &Region) -> Option<Vec<Vec<Point2>>> {
    let plan = reseat_on_hole(passes.to_vec(), std::slice::from_ref(h), center, true);
    let e = *plan.first()?.first()?;
    (h.at == e || (chord_clears(center, h.at, e) && !chord_hits_plan(h.at, e, &plan))).then_some(plan)
}

/// The hole the level at plane `z` is entered down, its plan re-seated
/// on it (see the module law); `None` - the plan untouched, the reason
/// said - where no hole serves. `center` is the level's cutter-centre
/// area before the re-machining mask.
pub(super) fn seat(b: &mut PathBuilder, lp: &mut LevelPlan, holes: &[PreHole], center: &Region, p: &Pocket3DParams, z: f64) -> Option<Point2> {
    let ap = &p.links.approach;
    if !ap.predrilled || !holes.iter().any(usable) || lp.air_entry {
        return None;
    }
    if !ap.center_cutting {
        b.note_once(PREDRILLED_NOT_CENTER_CUTTING);
        return None;
    }
    if p.pass_start != PassStart::Auto {
        b.note_once(PREDRILLED_PASS_START);
        return None;
    }
    if lp.hsm || lp.arcs.is_some() || lp.joins.iter().any(Option::is_some) {
        b.note_once(PREDRILLED_HSM);
        return None;
    }
    // The hole's centre on the path's lattice: the moves posted at it
    // are then the very point the restart law reads.
    let on_lattice = |h: &PreHole| PreHole { at: Point2::new(lattice(h.at.x), lattice(h.at.y)), floor: h.floor };
    let mut open: Vec<PreHole> = holes.iter().filter(|h| usable(h) && h.floor <= z + Z_EPS).map(on_lattice).collect();
    let why = if open.is_empty() {
        let deepest = holes.iter().filter(|h| usable(h)).map(|h| h.floor).fold(f64::INFINITY, f64::min);
        format!("the deepest proved hole is open only to Z {deepest:.3}, above this level at Z {z:.3}")
    } else {
        open.retain(|h| center.contains(h.at));
        open.sort_by(|a, b| a.floor.total_cmp(&b.floor));
        for h in &open {
            if let Some(plan) = seated(&lp.passes, h, center) {
                lp.passes = plan;
                b.note_once(&format!(
                    "entry: down the pre-drilled hole at ({:.3}, {:.3}), open to Z {:.3} - a straight plunge, no helix or ramp",
                    h.at.x, h.at.y, h.floor
                ));
                return Some(h.at);
            }
        }
        format!("no hole open to Z {z:.3} lies where the tool stands clear of the part and the cut can leave it for a pass")
    };
    b.note_once(&format!("entry: pre-drilled entry not used here - {why}; the asked entry stands"));
    None
}

/// The level's descent: down `hole` where [`seat`] chose one - the
/// axial arm's own motion (`descent::descend`'s plunge: the traverse,
/// the rapid to the plunge height, the feed down) at the hole, then the
/// one feed on the plane that [`seat`] proved onto the pass start - or
/// the asked descent. Returns where it dove when not on the pass start.
pub(super) fn descend(b: &mut PathBuilder, lvl: &LevelCtx, a: &Ask, hole: Option<Point2>) -> Option<Point2> {
    let Some(h) = hole else {
        return descent::descend(b, lvl, a);
    };
    let p = lvl.p;
    traverse(b, lvl, h);
    feed_down(b, lvl, a, h, lvl.tip(h, 0.0), p.links.approach.plunge(p.plunge_feed));
    if h.x == a.entry.x && h.y == a.entry.y {
        return None;
    }
    feed_leg(b, lvl, a.entry, 0.0);
    Some(h)
}
