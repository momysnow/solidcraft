//! Split from `drilling.rs` by M5.0.1; structure only.

use super::hole::{
    auto_kind, peck_step, through_tip_run, CHIP_BREAK, CycleChoice, CycleParams, FIT_TOL, Hole, SPOT_DEPTH,
};

use crate::cl::{lattice, Cycle, CycleKind, MoveKind, PathBuilder, Toolpath};
use crate::geo2d::Point2;
use crate::geometry::Point3;
use crate::machining2d::GenError;
use crate::tools::ToolKind;
/// Machine a hole list: a contiguous cut group per hole (positioning
/// rapids sit between the groups) plus one [`Cycle`] record each. The
/// chain is chained and finite by construction; nonsense in,
/// `GenError` out.
pub fn drill(p: &CycleParams) -> Result<Toolpath, GenError> {
    let d = p.tool.diameter;
    if !(d.is_finite() && d > 0.0) || !p.r_z.is_finite() || !p.clearance_z.is_finite() {
        return Err(GenError::Invalid("drill tool or heights not usable".into()));
    }
    if p.hop_z.is_some_and(|z| !z.is_finite()) || p.bottom_z.is_some_and(|z| !z.is_finite()) {
        return Err(GenError::Invalid("drill override heights not usable".into()));
    }
    if !p.holes.iter().all(|h| h.all_finite() && h.radius > 0.0 && h.floor_z < h.entry_z) {
        return Err(GenError::Invalid("malformed hole list".into()));
    }
    if !(p.peck.is_finite() && p.feed.is_finite() && p.plunge_feed.is_finite() && p.dwell.is_finite() && p.dwell >= 0.0) {
        return Err(GenError::Invalid("cycle parameters not usable".into()));
    }
    if !(p.through_clear.is_finite() && p.through_clear >= 0.0) {
        return Err(GenError::Invalid("the through-hole break-through must be zero or positive".into()));
    }
    if p.holes.is_empty() {
        return Err(GenError::Empty("no holes to drill".into()));
    }
    let tap_feed = p.tool.rpm * p.tool.pitch;
    let taps = matches!(p.cycle, CycleChoice::Tap | CycleChoice::FloatingTap)
        || (matches!(p.cycle, CycleChoice::Auto) && p.tool.kind == ToolKind::Tap);
    if taps && !(tap_feed.is_finite() && tap_feed > 0.0) {
        return Err(GenError::Invalid("a tap cycle needs a positive pitch x rpm feed".into()));
    }

    // Snap once; every move and every cycle reads these, so the two
    // truths agree bit for bit, not by luck.
    let hs: Vec<Hole> = p
        .holes
        .iter()
        .map(|h| Hole {
            xy: Point2::new(lattice(h.xy.x), lattice(h.xy.y)),
            radius: lattice(h.radius),
            entry_z: lattice(h.entry_z),
            floor_z: lattice(h.floor_z),
            through: h.through,
            stepped: h.stepped,
        })
        .collect();

    let tip_run = if p.bottom_z.is_none() && hs.iter().any(|h| h.through) {
        through_tip_run(p.tool, p.cycle, p.through_clear, p.break_through_from)?
    } else {
        0.0
    };

    let start_z = p.clearance_z.max(p.r_z);
    let hop = p.hop_z.unwrap_or(p.clearance_z).max(p.r_z);
    let mut b = PathBuilder::new(Point3::new(hs[0].xy.x, hs[0].xy.y, start_z));
    for (i, h) in hs.iter().enumerate() {
        if i > 0 {
            // The previous hole's exit left the tool at (prev_xy, hop):
            // move over, then down onto this hole's R plane.
            b.push(MoveKind::Rapid, Point3::new(h.xy.x, h.xy.y, hop), None);
        }
        b.push(MoveKind::Rapid, Point3::new(h.xy.x, h.xy.y, p.r_z), None);
        let floor_bottom = h.floor_z - if h.through { tip_run } else { 0.0 };
        let bottom = match p.bottom_z {
            Some(z) => z,
            // SPOT_DEPTH's own words: the dimple hangs off the ENTRY
            // plane - the hole's mouth - not the R plane, so a hole on
            // a pocket floor gets its dimple and not an air cut
            // (M8.3; the radial frame already read the mouth, cross.rs).
            None if matches!(p.cycle, CycleChoice::Spot) => (h.entry_z - SPOT_DEPTH).max(h.floor_z),
            None => floor_bottom,
        };
        // #261 part 2: every refusal about this hole points at its mouth.
        let mouth = Point3::new(h.xy.x, h.xy.y, h.entry_z);
        if !bottom.is_finite() || bottom >= p.r_z {
            return Err(GenError::invalid_at(
                format!("hole at ({}, {}) bottoms at {bottom}, not below the R plane {}", h.xy.x, h.xy.y, p.r_z),
                mouth,
            ));
        }
        let kind = match p.cycle {
            // #2443: the depth in material - from the higher of the mouth
            // and the material over it (`material_top`), never above the
            // R plane: the air between them is not depth, uncut stock is.
            CycleChoice::Auto => auto_kind(p.tool.kind, material_top(p, i, h) - bottom, d),
            _ => resolve_choice(p),
        };
        refuse_solid_cycle(p.tool, kind, mouth)?;
        // #3573: a counterbore wider than the hole is cut to a stated
        // depth. With none it would follow the narrow hole to its floor.
        if p.tool.kind == ToolKind::Counterbore && p.bottom_z.is_none() && (h.stepped || 0.5 * d > h.radius + FIT_TOL) {
            return Err(GenError::invalid_at(
                format!(
                    "counterbore dia. {d} is wider than the dia. {} hole at ({}, {}): state the counterbore depth \
                     (the hole bottom) - without it the cycle would run to the hole's floor",
                    2.0 * h.radius,
                    h.xy.x,
                    h.xy.y
                ),
                mouth,
            ));
        }
        // The bore door (M8.3): the slide's whole cutting diameter
        // travels inside the hole's wall, so a tool wider than the
        // wall's radius is a wall-cutting plunge. And a stepped hole
        // (a folded counterbore) has a ring the cycle's single radius
        // cannot reach. Refused here, by name, not left to the
        // verifier's generic gouge after the fact.
        if matches!(kind, CycleKind::Bore | CycleKind::BackBore | CycleKind::Ream | CycleKind::FineBore) {
            if h.stepped {
                return Err(GenError::invalid_at(
                    format!(
                        "{} cycle at ({}, {}): that hole is a counterbore - the cycle would bore \
                         the narrow dia. {} through and miss the ring",
                        if kind == CycleKind::Ream { "ream" } else { "bore" },
                        h.xy.x,
                        h.xy.y,
                        2.0 * h.radius
                    ),
                    mouth,
                ));
            }
            if 0.5 * d > h.radius + FIT_TOL {
                return Err(GenError::invalid_at(
                    format!(
                        "{} tool dia. {d} will not enter the dia. {} hole at ({}, {})",
                        if kind == CycleKind::Ream { "ream" } else { "bore" },
                        2.0 * h.radius,
                        h.xy.x,
                        h.xy.y
                    ),
                    mouth,
                ));
            }
        }
        let fm = b.moves_len();
        let mut peck = 0.0;
        match kind {
            CycleKind::Spot | CycleKind::Drill => {
                b.push(MoveKind::Plunge, Point3::new(h.xy.x, h.xy.y, bottom), Some(p.plunge_feed));
                b.push(MoveKind::Rapid, Point3::new(h.xy.x, h.xy.y, p.r_z), None);
            }
            CycleKind::Peck | CycleKind::Deep => {
                let step = peck_step(p.peck, kind, d);
                let travel = p.r_z - bottom;
                if !(step.is_finite() && step > 0.0 && travel.is_finite()) || travel / step > 4096.0 {
                    return Err(GenError::Invalid("peck plan unusable".into()));
                }
                peck = step;
                // Pecks march DOWN by step: z decreases. The retract
                // (a G73 hop up, or a G83 full return to R) follows
                // every peck but the last, which reaches the bottom.
                let mut t = (p.r_z - step).max(bottom);
                loop {
                    b.push(MoveKind::Plunge, Point3::new(h.xy.x, h.xy.y, t), Some(p.plunge_feed));
                    if t <= bottom {
                        break;
                    }
                    let up = if kind == CycleKind::Peck {
                        (t + CHIP_BREAK).min(p.r_z)
                    } else {
                        p.r_z
                    };
                    b.push(MoveKind::Rapid, Point3::new(h.xy.x, h.xy.y, up), None);
                    let next = (t - step).max(bottom);
                    if next >= t {
                        return Err(GenError::Invalid("peck plan unusable: a peck makes no progress".into()));
                    }
                    t = next;
                }
                if kind == CycleKind::Peck {
                    b.push(MoveKind::Rapid, Point3::new(h.xy.x, h.xy.y, p.r_z), None);
                }
            }
            CycleKind::Tap | CycleKind::FloatingTap => {
                b.push(MoveKind::Feed, Point3::new(h.xy.x, h.xy.y, bottom), Some(tap_feed));
                b.push(MoveKind::Feed, Point3::new(h.xy.x, h.xy.y, p.r_z), Some(tap_feed));
            }
            CycleKind::Bore => {
                b.push(MoveKind::Plunge, Point3::new(h.xy.x, h.xy.y, bottom), Some(p.plunge_feed));
                b.push(MoveKind::Rapid, Point3::new(h.xy.x, h.xy.y, p.r_z), None);
            }
            CycleKind::BackBore => {
                // #1480: G89 (and the G85 a post writes for a back-bore
                // with no dwell) has one F word for both directions, so
                // the chain feeds out at the feed it fed in at - what the
                // control runs is what the verifier and simulation read.
                b.push(MoveKind::Plunge, Point3::new(h.xy.x, h.xy.y, bottom), Some(p.plunge_feed));
                b.push(MoveKind::Feed, Point3::new(h.xy.x, h.xy.y, p.r_z), Some(p.plunge_feed));
            }
            CycleKind::FineBore => {
                // #1445: G76 - feed in, (dwell), spindle stopped at its
                // orientation, the tip shifted off the wall, rapid out at
                // the shifted XY, shift back at R. The chain makes the
                // shift, so the verifier and the simulation read the
                // retract where the control runs it, and a post reads its
                // shift words from this move.
                let [dx, dy] = super::fine_bore::shift_door(p.tool, p.cycle, mouth)?;
                let (sx, sy) = (lattice(h.xy.x + dx), lattice(h.xy.y + dy));
                b.push(MoveKind::Plunge, Point3::new(h.xy.x, h.xy.y, bottom), Some(p.plunge_feed));
                b.push(MoveKind::Rapid, Point3::new(sx, sy, bottom), None);
                b.push(MoveKind::Rapid, Point3::new(sx, sy, p.r_z), None);
                b.push(MoveKind::Rapid, Point3::new(h.xy.x, h.xy.y, p.r_z), None);
            }
            CycleKind::Ream => {
                // G85: one F word drives both directions, so the chain
                // feeds out at the feed it fed in at - what the canned
                // cycle does is what the verifier and simulation read.
                b.push(MoveKind::Plunge, Point3::new(h.xy.x, h.xy.y, bottom), Some(p.plunge_feed));
                b.push(MoveKind::Feed, Point3::new(h.xy.x, h.xy.y, p.r_z), Some(p.plunge_feed));
            }
        }
        // #1480: a back-bore carries the dwell too (G89 dwells at the
        // bottom); each post writes its own P unit or refuses by name.
        let dwell = match kind {
            CycleKind::Spot
            | CycleKind::Drill
            | CycleKind::Deep
            | CycleKind::Bore
            | CycleKind::BackBore
            | CycleKind::FineBore
            | CycleKind::FloatingTap => p.dwell,
            _ => 0.0,
        };
        b.push_cycle(Cycle {
            kind,
            xy: h.xy,
            r_z: p.r_z,
            bottom_z: bottom,
            entry_z: h.entry_z,
            peck,
            dwell,
            first_move: fm,
        });
        // Lift to the hop plane for the traverse to the next hole.
        b.push(MoveKind::Rapid, Point3::new(h.xy.x, h.xy.y, hop), None);
    }
    let last = hs[hs.len() - 1];
    b.push(MoveKind::Rapid, Point3::new(last.xy.x, last.xy.y, start_z), None);
    let t = b.finish();
    if !t.is_chained() || !t.all_finite() {
        // The builder cannot produce this; if it ever did, the path is
        // not fit to leave this function.
        return Err(GenError::Invalid("drill chain self-check failed".into()));
    }
    Ok(t)
}

/// The centre-cutting law on a hole (M11.3 owed (5)): spot, drill and
/// peck cycles feed the tool's whole end axially into solid, so a tool
/// that is not centre-cutting is refused there by definition. Tap, bore
/// and back-bore cycles open a hole that is already drilled - the cycle
/// itself says so - and pass.
/// `at` is the hole's mouth: the sentence names its X and Y, the
/// refusal points at it (#261 part 2).
pub(super) fn refuse_solid_cycle(tool: &crate::tools::Tool, kind: CycleKind, at: Point3) -> Result<(), GenError> {
    // #3573: no check reads a counterbore's pilot yet, on any cycle.
    if let Some(why) = camcraft_tools::hole_kinds::cycle_refusal(tool) {
        return Err(GenError::invalid_at(why, at));
    }
    if tool.center_cutting
        || matches!(kind, CycleKind::Tap | CycleKind::FloatingTap | CycleKind::Bore | CycleKind::BackBore | CycleKind::Ream | CycleKind::FineBore)
    {
        return Ok(());
    }
    let (x, y) = (at.x, at.y);
    Err(GenError::invalid_at(
        format!(
            "{} - a {kind:?} cycle at ({x}, {y}) plunges into solid; drill the hole with a centre-cutting tool \
             (a tap or bore cycle reads it as pre-drilled)",
            crate::approach::CENTER_CUT_REFUSAL
        ),
        at,
    ))
}

/// The top of the material over hole `i` (#2443): the higher of its mouth
/// and the caller's material top there, clamped to the R plane.
fn material_top(p: &CycleParams, i: usize, h: &Hole) -> f64 {
    let over = p.material_top.get(i).copied().filter(|z| z.is_finite());
    over.map_or(h.entry_z, |z| z.max(h.entry_z)).min(p.r_z)
}

pub(super) fn resolve_choice(p: &CycleParams) -> CycleKind {
    match p.cycle {
        CycleChoice::Auto => CycleKind::Drill, // never taken: drill() routes Auto through auto_kind
        CycleChoice::Spot => CycleKind::Spot,
        CycleChoice::Drill => CycleKind::Drill,
        CycleChoice::Peck => CycleKind::Peck,
        CycleChoice::Deep => CycleKind::Deep,
        CycleChoice::Tap => CycleKind::Tap,
        CycleChoice::FloatingTap => CycleKind::FloatingTap,
        CycleChoice::Bore => CycleKind::Bore,
        CycleChoice::BackBore => CycleKind::BackBore,
        CycleChoice::Ream => CycleKind::Ream,
        CycleChoice::FineBore { .. } => CycleKind::FineBore,
    }
}

// ------------------------------------------------------------------- tests
