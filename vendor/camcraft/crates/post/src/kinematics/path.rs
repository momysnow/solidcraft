// Provenance: clean-room implementation from public 5-axis XYZAC trunnion geometry and rotary chord bisection.

//! Path-level XYZAC solving, rotary chord subdivision, pole C-reindex splitting, and CL adapter.

use camcraft_cl::cl::{MoveKind, Toolpath};

use super::emit::{at_pole, emit_continuous_segment, emit_pole_c_reorient, platter_turn};
use super::math::{
    dot, ensure_finite_scalar, ensure_finite_vec, forward_machine_validated, forward_part_validated, norm,
    normalize_finite, sub,
};
use super::solve::AcSolver;
use super::types::{
    AcTrunnionConfig, KinematicsError, MachinePose, PartPose, PathMove, PathOptions,
    SectionBoundary, SolvedMove,
};

const POSE_MATCH_POS_TOL_MM: f64 = 1e-7;
const POSE_MATCH_AXIS_DOT: f64 = 1.0 - 1e-12;

/// Solves a sequence of part-space moves into machine-space coordinates with rotary chord subdivision.
/// A rotary travel refusal includes the index of the original input move.
pub fn solve_path(
    cfg: &AcTrunnionConfig,
    moves: &[PathMove],
    opts: &PathOptions,
) -> Result<Vec<SolvedMove>, KinematicsError> {
    solve_path_from(cfg, None, moves, opts)
}

/// [`solve_path`] from a known machine pose: the first move must start at
/// `start`'s part pose, and the solver keeps `start`'s A and C winding.
pub fn solve_path_from(
    cfg: &AcTrunnionConfig,
    start: Option<MachinePose>,
    moves: &[PathMove],
    opts: &PathOptions,
) -> Result<Vec<SolvedMove>, KinematicsError> {
    solve_path_platter(cfg, start, moves, &[], opts)
}

/// [`solve_path_from`] with the `C` angle each move states for its end
/// (`platter[i]`, deg; a shorter slice states none for the rest). Where the
/// tool axis lies along the `C` axis (the pole) it leaves `C` free, and a
/// stated angle sets it there: its turn nearest the solver's winding,
/// turned with the tip on its line when the move starts at the pole too,
/// else turned at the pole once the move has arrived; a path's first move
/// that starts at the pole starts at it. Off the pole it is not read.
pub fn solve_path_platter(
    cfg: &AcTrunnionConfig,
    start: Option<MachinePose>,
    moves: &[PathMove],
    platter: &[Option<f64>],
    opts: &PathOptions,
) -> Result<Vec<SolvedMove>, KinematicsError> {
    solve_linked(cfg, start, true, moves, platter, opts)
}

/// [`solve_path_platter`] keeping `winding`'s A and C winding (the
/// machine's last solved pose), the first move linked from nowhere: the
/// caller moves the machine to it itself (a post's index).
pub fn solve_path_wound(
    cfg: &AcTrunnionConfig,
    winding: MachinePose,
    moves: &[PathMove],
    platter: &[Option<f64>],
    opts: &PathOptions,
) -> Result<Vec<SolvedMove>, KinematicsError> {
    solve_linked(cfg, Some(winding), false, moves, platter, opts)
}

/// `start` sets the winding; `link` also makes the first move start there.
fn solve_linked(
    cfg: &AcTrunnionConfig,
    start: Option<MachinePose>,
    link: bool,
    moves: &[PathMove],
    platter: &[Option<f64>],
    opts: &PathOptions,
) -> Result<Vec<SolvedMove>, KinematicsError> {
    let chord_tol_mm = ensure_finite_scalar(opts.chord_tol_mm, "chord_tol_mm")?;
    if chord_tol_mm <= 0.0 {
        return Err(KinematicsError::InvalidConfig {
            message: format!("chord_tol_mm must be positive, got {chord_tol_mm}"),
        });
    }
    if let Some(max_deg) = opts.max_angular_step_deg {
        let max_deg = ensure_finite_scalar(max_deg, "max_angular_step_deg")?;
        if max_deg <= 0.0 {
            return Err(KinematicsError::InvalidConfig {
                message: format!("max_angular_step_deg must be positive, got {max_deg}"),
            });
        }
    }

    let mut solver = AcSolver::new(cfg)?;
    let mut out = Vec::new();
    let mut prev_end: Option<(PartPose, MachinePose)> = None;
    if let Some(m) = start {
        let p = forward_part_validated(solver.trunnion(), m)?;
        solver.set_modal_angles(m.a_deg, m.c_deg);
        if link {
            prev_end = Some((p, m));
        }
    }

    for (source_index, mv) in moves.iter().enumerate() {
        let from_tip = ensure_finite_vec(mv.from_tip, "move from_tip")?;
        let to_tip = ensure_finite_vec(mv.to_tip, "move to_tip")?;
        let from_axis = normalize_finite(mv.from_axis, "move from_axis")?;
        let to_axis = normalize_finite(mv.to_axis, "move to_axis")?;
        if let Some(feed) = mv.feed {
            let _ = ensure_finite_scalar(feed, "move feed")?;
        }

        let p_from = PartPose {
            tip: from_tip,
            axis: from_axis,
        };
        let p_to = PartPose {
            tip: to_tip,
            axis: to_axis,
        };

        let at_move = |error| match error {
            KinematicsError::TravelLimitExceeded { .. } => {
                KinematicsError::PathTravelLimitExceeded {
                    source_index,
                    source: Box::new(error),
                }
            }
            _ => error,
        };

        let stated = platter.get(source_index).copied().flatten().filter(|_| at_pole(&solver, p_to));
        let m_from = match prev_end {
            Some((prev_part, prev_mach)) if same_part_pose(prev_part, p_from) => prev_mach,
            Some(_) => return Err(KinematicsError::DiscontinuousPath { source_index }),
            None => {
                let m = solver
                    .solve_pose(p_from, SectionBoundary::Continuous)
                    .map_err(at_move)?;
                match stated {
                    Some(c) if at_pole(&solver, p_from) => {
                        let c = platter_turn(&solver, c, m.c_deg).map_err(at_move)?;
                        let (m, _) = forward_machine_validated(solver.trunnion(), p_from, m.a_deg, c)?;
                        solver.set_modal_angles(m.a_deg, m.c_deg);
                        m
                    }
                    _ => m,
                }
            }
        };

        if let Some(c) = stated {
            let m_end = if at_pole(&solver, p_from) {
                let c = platter_turn(&solver, c, m_from.c_deg).map_err(at_move)?;
                emit_pole_c_reorient(&mut solver, source_index, mv.kind, mv.feed, opts, p_from, m_from, p_to, c, &mut out)
                    .map_err(at_move)?
            } else {
                let m = emit_continuous_segment(&mut solver, source_index, mv.kind, mv.feed, opts, p_from, m_from, p_to, 0, &mut out)
                    .map_err(at_move)?;
                let c = platter_turn(&solver, c, m.c_deg).map_err(at_move)?;
                if (c - m.c_deg).abs() <= 1e-9 {
                    m
                } else {
                    emit_pole_c_reorient(&mut solver, source_index, mv.kind, mv.feed, opts, p_to, m, p_to, c, &mut out)
                        .map_err(at_move)?
                }
            };
            prev_end = Some((p_to, m_end));
            continue;
        }

        // A clearance marker does not establish clearance before the lift finishes.
        // Keep the winding through the lift; refuse exhausted travel instead of
        // synthesizing an unchecked unwind, even after reaching clearance.
        let allow_subdivide =
            mv.safe_retract || mv.kind != MoveKind::Rapid || opts.subdivide_rapids;

        if !allow_subdivide {
            let m_to = solver
                .solve_pose(p_to, SectionBoundary::Continuous)
                .map_err(at_move)?;
            out.push(SolvedMove {
                source_index,
                kind: mv.kind,
                feed: mv.feed,
                from: m_from,
                to: m_to,
                tip_from: p_from.tip,
                tip_to: p_to.tip,
                axis_from: p_from.axis,
                axis_to: p_to.axis,
            });
            prev_end = Some((p_to, m_to));
            continue;
        }

        let m_end = emit_continuous_segment(
            &mut solver,
            source_index,
            mv.kind,
            mv.feed,
            opts,
            p_from,
            m_from,
            p_to,
            0,
            &mut out,
        )
        .map_err(at_move)?;
        prev_end = Some((p_to, m_end));
    }

    Ok(out)
}

/// Adapts a CL [`Toolpath`] into [`PathMove`] entries and solves it for an AC trunnion machine.
/// Returns [`KinematicsError::UnsupportedArc`] for arcs; callers must linearize them within tolerance.
pub fn solve_toolpath(
    cfg: &AcTrunnionConfig,
    toolpath: &Toolpath,
    opts: &PathOptions,
) -> Result<Vec<SolvedMove>, KinematicsError> {
    let mut path_moves = Vec::with_capacity(toolpath.moves.len());
    let mut prev_axis = [0.0, 0.0, 1.0];

    for (source_index, mv) in toolpath.moves.iter().enumerate() {
        // PathMove represents straight segments only. Never discard CL arc geometry.
        if mv.arc.is_some() {
            return Err(KinematicsError::UnsupportedArc { source_index });
        }
        let axis = mv.axis.unwrap_or([0.0, 0.0, 1.0]);
        let from_tip = [mv.from.x, mv.from.y, mv.from.z];
        let to_tip = [mv.to.x, mv.to.y, mv.to.z];
        let xy_delta = (to_tip[0] - from_tip[0]).hypot(to_tip[1] - from_tip[1]);
        let dz = to_tip[2] - from_tip[2];
        let same_axis = (axis[0] - prev_axis[0]).abs() <= 1e-9
            && (axis[1] - prev_axis[1]).abs() <= 1e-9
            && (axis[2] - prev_axis[2]).abs() <= 1e-9;
        let safe_retract =
            mv.kind == MoveKind::Rapid && dz > 1e-6 && xy_delta <= 1e-6 && same_axis;

        path_moves.push(PathMove {
            kind: mv.kind,
            from_tip,
            to_tip,
            from_axis: axis,
            to_axis: axis,
            feed: mv.feed,
            safe_retract,
        });
        prev_axis = axis;
    }

    solve_path(cfg, &path_moves, opts)
}

#[inline]
pub(super) fn same_part_pose(a: PartPose, b: PartPose) -> bool {
    norm(sub(a.tip, b.tip)) <= POSE_MATCH_POS_TOL_MM && dot(a.axis, b.axis) >= POSE_MATCH_AXIS_DOT
}
