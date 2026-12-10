//! Laws (f) and (f2), the finish-envelope verdict and posed contact.
//! Ball-rolling paths use `stock_sim::envelope_scan`. Upright, straight
//! bull-nose cuts use the solid sweep for gouge and leave rest unjudged.

use super::laws::dist2_seg;
use super::midpose;
use super::probe::{Cutter, Frame};
use super::solid_index::SolidIndex;
use super::types::{Mode, VerifyContext, Warning};
use super::upright::is_upright;

use crate::cl::{MoveKind, Toolpath};

/// (f) Finish envelope - the measured verdict that replaces law (b)
/// for ball-rolling paths (`stock_sim::envelope_scan`): `gouge` is
/// facet truth (M5.2 E), model surface standing inside the swept
/// envelope - the exact distance of each triangle to each ball
/// center, honest on tilts, walls and under-passes where a column
/// floor was none of those; `rest` is distance truth, model
/// standing outside every ball at ridge points - surface points
/// the center path passed twice inside the promise band, where
/// the stepdown law promised tolerance. The band is `tol` wide,
/// so the tolerance is handed to the scan as well as to the gate.
/// The SAMPLED readings (rest, scallop) are read at lattice points,
/// so they are judged against `finish_tol` plus the scan's own
/// quantization floor, `cell^2 / (2r)` - the ball's sagitta across
/// one cell, the smallest deviation that measurement can honestly
/// resolve; a verdict tighter than the measurement is a lie in the
/// other direction. The gouge reading is not sampled: the lattice
/// only bins its triangles, so it is judged against the tolerance
/// alone, whatever the span of the part made of the cell (#5771).
/// The rest this law does NOT report - untouched
/// columns, shelves and crowns and missing-pass gaps - is another
/// op's jurisdiction (rest machining, M2.3), law documented in
/// finishing3d.rs. An Envelope context that cannot measure - no
/// model, no tolerance, an unscanable lattice - has proven
/// nothing, and proves-not reports as a gouge at the first cut,
/// never as silence (the law (b) slice-proof precedent).
pub(super) fn finish_envelope(
    path: &Toolpath,
    cx: &VerifyContext,
    chord_tol: f64,
    warns: &mut Vec<Warning>,
) {
    if matches!(cx.mode, Mode::Envelope | Mode::Rotary) {
        // The envelope ball is the CUT CIRCLE the path rolls: a
        // ground ball's great circle - the tool radius - or a turning
        // insert's smaller nose circle when the tool states one
        // (M5.2 A; `ToolGeom::nose_radius` is 0.0 for every mill
        // kind, so this reads unchanged for all pre-turning paths).
        // A stated nose radius marks the turning convention too: the
        // generator walked the nose CENTER, so the moves are centers
        // already and the scan must not lift them (M5.2 E; a `+r`
        // tilt-lift on an outward-facing cone reads a gouge of
        // r - r/v2 that no ball ever cut).
        let nose_centers = cx.tool.nose_radius.is_finite() && cx.tool.nose_radius > 0.0;
        let r = if nose_centers {
            cx.tool.nose_radius
        } else {
            cx.tool.radius
        };
        let first_cut = path
            .moves
            .iter()
            .position(|m| m.kind != MoveKind::Rapid)
            .unwrap_or(0);
        if cx.mode == Mode::Envelope
            && !nose_centers
            && let Some(cutter) = cx.cutter.filter(|c| {
                c.corner_r > 0.0 && c.corner_r < c.radius && c.tip_angle == 0.0 && c.undercut.is_none()
            })
        {
            match bullnose_gouge(path, cx, cutter, first_cut) {
                Ok(gouge) => {
                    warns.extend(gouge.map(|at| Warning::Gouge { at }));
                    warns.push(Warning::RestUnjudged { at: first_cut, cells: 0, claims: 0 });
                }
                // Law (f) holds the post when the geometry cannot be judged.
                Err(at) => warns.push(Warning::Gouge { at }),
            }
            return;
        }
        let verdict = match cx.model.zip(cx.finish_tol) {
            Some((facets, tol)) => match if nose_centers {
                // #1408: the work turns under the nose - the hidden
                // half reads the spindle the caller fitted, if any,
                // and lets a rough's own leave stand.
                crate::stock_sim::envelope_scan_turned(facets, &path.moves, r, tol, (cx.lathe_axis, cx.stock_to_leave))
            } else {
                crate::stock_sim::envelope_scan(facets, &path.moves, r, tol)
            } {
                Ok(rep) => {
                    // The hidden half unjudged (M13.1): said by name,
                    // beside whatever the judged half found - a rest
                    // number that covers only the ridge law must never
                    // pass as the whole verdict.
                    warns.extend(Warning::hidden_unjudged(&rep, first_cut));
                    // The allowance of the SAMPLED readings only (rest,
                    // scallop): the sagitta one lattice cell can hide.
                    let sampling_floor = rep.cell * rep.cell / (2.0 * r);
                    let sampled_gate = tol + sampling_floor + 1e-9;
                    // The cutting move nearest a deviation's XY: where
                    // a verdict is reported.
                    let nearest = |q: crate::geo2d::Point2| {
                        let mut at = 0usize;
                        let mut best = f64::INFINITY;
                        for (i, m) in path.moves.iter().enumerate() {
                            if m.kind == MoveKind::Rapid {
                                continue;
                            }
                            for (a, b) in m.chords(chord_tol) {
                                let d = dist2_seg(q, a, b);
                                if d < best {
                                    best = d;
                                    at = i;
                                }
                            }
                        }
                        at
                    };
                    // The spacing's scallop (M13.9): its own non-blocking
                    // kind, beside the envelope verdict, never in it.
                    if rep.scallop_mm > sampled_gate {
                        warns.push(Warning::Scallop {
                            at: nearest(rep.scallop_at),
                            mm: rep.scallop_mm.clamp(0.0, 1e9),
                            gate_mm: sampled_gate,
                        });
                    }
                    // #864: the gouge half answers to the tolerance
                    // less a coarse model's excess chord error (its true
                    // convex surface stands that far outside the facets
                    // the scan measured); the rest half and the scan's
                    // own band keep the op's tolerance. #5771: the gouge
                    // is the exact distance of the model triangles to the
                    // ball centres, so no lattice term stands in its gate
                    // - a wide part must not buy a deeper gouge.
                    let gouge_gate = cx.tightened(tol) + 1e-9;
                    if rep.gouge_mm > gouge_gate || rep.rest_mm > sampled_gate {
                        Some(Warning::Envelope {
                            at: nearest(rep.at),
                            gouge_mm: rep.gouge_mm.clamp(0.0, 1e9),
                            rest_mm: rep.rest_mm.clamp(0.0, 1e9),
                        })
                    } else {
                        None
                    }
                }
                Err(_) => Some(Warning::Gouge { at: first_cut }),
            },
            None => Some(Warning::Gouge { at: first_cut }),
        };
        warns.extend(verdict);
        // (f2) The posed-contact law: a LEANING cut claims its ball
        // rests on the part (the lean laws are functions of the
        // contact normal), so a leaning ball standing off the skin is
        // a pose and a position that disagree - the pivot-law failure
        // the ridge rest law cannot see (it judges only points two
        // passes came near; an all-air pass is near nothing). Mill
        // balls in Envelope only: the rotary kinds pose radially in
        // air by design (their radial field law owns them), and a
        // nose-centre turning path never leans.
        if cx.mode == Mode::Envelope
            && !nose_centers
            && let Some((facets, tol)) = cx.model.zip(cx.finish_tol)
        {
            warns.extend(super::contact::posed_contact(path, facets, cx.tool, r, tol, cx.stock_to_leave));
        }
    }
}

/// First gouging move of an upright, straight bull-nose cut. An error
/// locates a cut we cannot judge. The cutting atoms intersect the model
/// solid; they carry no evidence about remaining stock.
fn bullnose_gouge(
    path: &Toolpath,
    cx: &VerifyContext,
    cutter: Cutter,
    first_cut: usize,
) -> Result<Option<usize>, usize> {
    let (facets, tol) = cx
        .model
        .zip(cx.finish_tol)
        .filter(|(facets, tol)| !facets.is_empty() && tol.is_finite() && *tol > 0.0)
        .ok_or(first_cut)?;
    let judged = Cutter::judged(cx.tool, Some(cutter));
    if judged.corner_r != cutter.corner_r {
        return Err(first_cut);
    }
    let mut atoms = judged.atoms();
    atoms.retain(|a| a.z0 < judged.flute_len);
    if atoms.is_empty() {
        return Err(first_cut);
    }
    let mut model = SolidIndex::build(facets).ok_or(first_cut)?;
    let allow = cx.tightened(tol);
    for (at, (m, (from, to))) in path.moves.iter().zip(midpose::poses(path)).enumerate() {
        if m.kind == MoveKind::Rapid {
            continue;
        }
        if m.arc.is_some() || !m.from.is_finite() || !m.to.is_finite()
            || !from.as_ref().is_none_or(is_upright) || !to.as_ref().is_none_or(is_upright)
        {
            return Err(at);
        }
        let frame = Frame::new(m.from, None);
        if model.hits(&frame, frame.local(m.to), &atoms, allow, 0.0, &[], &[], false, &[]) {
            return Ok(Some(at));
        }
    }
    Ok(None)
}
