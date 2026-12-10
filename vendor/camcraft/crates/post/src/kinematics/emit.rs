// Provenance: clean-room implementation from public 5-axis XYZAC trunnion geometry and rotary chord bisection.

//! The pieces of one move of the XYZAC path: a continuous segment subdivided until its chord and its
//! angular step hold, and the turn of C at the pole, with the tests each subdivision reads.

use camcraft_cl::cl::MoveKind;

use super::math::{
    cross, ensure_finite_scalar, forward_machine_validated, forward_part_validated, lerp3, norm, slerp_unit, sub,
};
use super::path::same_part_pose;
use super::solve::AcSolver;
use super::travel::{check_in_travel, travel_err_c};
use super::types::{KinematicsError, MachinePose, PartPose, PathOptions, SectionBoundary, SolvedMove};
use crate::cl::unwrap_near;

const MAX_SUBDIV_DEPTH: u8 = 14;

#[allow(clippy::too_many_arguments)]
pub(super) fn emit_continuous_segment(
    solver: &mut AcSolver,
    source_index: usize,
    kind: MoveKind,
    feed: Option<f64>,
    opts: &PathOptions,
    p0: PartPose,
    m0: MachinePose,
    p1: PartPose,
    depth: u8,
    out: &mut Vec<SolvedMove>,
) -> Result<MachinePose, KinematicsError> {
    let mut trial = solver.clone();
    let m1 = trial.solve_pose(p1, SectionBoundary::Continuous)?;

    // When leaving the pole while A travel blocks the smooth -A meridian, re-index C first at fixed pose.
    let at_start_pole = norm(cross(solver.trunnion().c_unit, p0.axis)) <= solver.trunnion().pole_sin_tol;
    if at_start_pole && (m1.c_deg - m0.c_deg).abs() > 1.0 && !same_part_pose(p0, p1) {
        let mut cur_m = emit_pole_c_reorient(
            solver,
            source_index,
            kind,
            feed,
            opts,
            p0,
            m0,
            p0,
            m1.c_deg,
            out,
        )?;
        cur_m = emit_continuous_segment(
            solver,
            source_index,
            kind,
            feed,
            opts,
            p0,
            cur_m,
            p1,
            depth,
            out,
        )?;
        return Ok(cur_m);
    }

    let needs_split = exceeds_angular_step(m0, m1, opts.max_angular_step_deg)
        || exceeds_chord_tol(solver, p0, m0, p1, m1, opts.chord_tol_mm)?;
    if needs_split && depth >= MAX_SUBDIV_DEPTH {
        return Err(KinematicsError::SubdivisionLimitExceeded {
            source_index,
            stage: "continuous segment",
        });
    }

    if !needs_split {
        let committed = solver.solve_pose(p1, SectionBoundary::Continuous)?;
        out.push(SolvedMove {
            source_index,
            kind,
            feed,
            from: m0,
            to: committed,
            tip_from: p0.tip,
            tip_to: p1.tip,
            axis_from: p0.axis,
            axis_to: p1.axis,
        });
        return Ok(committed);
    }

    let p_mid = PartPose {
        tip: lerp3(p0.tip, p1.tip, 0.5),
        axis: slerp_unit(p0.axis, p1.axis, 0.5),
    };
    let m_mid = emit_continuous_segment(
        solver,
        source_index,
        kind,
        feed,
        opts,
        p0,
        m0,
        p_mid,
        depth + 1,
        out,
    )?;
    emit_continuous_segment(
        solver,
        source_index,
        kind,
        feed,
        opts,
        p_mid,
        m_mid,
        p1,
        depth + 1,
        out,
    )
}

#[allow(clippy::too_many_arguments)]
pub(super) fn emit_pole_c_reorient(
    solver: &mut AcSolver,
    source_index: usize,
    kind: MoveKind,
    feed: Option<f64>,
    opts: &PathOptions,
    p_pole: PartPose,
    m0: MachinePose,
    p_end: PartPose,
    target_c_deg: f64,
    out: &mut Vec<SolvedMove>,
) -> Result<MachinePose, KinematicsError> {
    let total_dc = (target_c_deg - m0.c_deg).abs();
    let max_step = opts.max_angular_step_deg.unwrap_or(5.0).min(10.0);
    let mut steps = (total_dc / max_step).ceil().max(1.0) as usize;
    steps = steps.min(4096);
    // The tip at step i of n: fixed for a turn in place, else on its line to
    // `p_end` (both ends at the pole), and so checked at every step.
    let fixed = p_pole.tip == p_end.tip;
    let at = |i: usize, n: usize| PartPose {
        tip: if fixed { p_pole.tip } else { lerp3(p_pole.tip, p_end.tip, i as f64 / n as f64) },
        axis: p_pole.axis,
    };

    // Refine step count until fixed-pole C-spin chords stay inside chord_tol_mm.
    loop {
        let dc = (target_c_deg - m0.c_deg) / (steps as f64);
        let mut needs_split = false;
        let checked = if fixed { 1 } else { steps };
        for i in 0..checked {
            let mid_c0 = m0.c_deg + dc * i as f64;
            let mid_c1 = m0.c_deg + dc * (i + 1) as f64;
            let (seg0, _) = forward_machine_validated(solver.trunnion(), at(i, steps), m0.a_deg, mid_c0)?;
            let (seg1, _) = forward_machine_validated(solver.trunnion(), at(i + 1, steps), m0.a_deg, mid_c1)?;
            if exceeds_angular_step(seg0, seg1, opts.max_angular_step_deg)
                || exceeds_chord_tol(solver, at(i, steps), seg0, at(i + 1, steps), seg1, opts.chord_tol_mm)?
            {
                needs_split = true;
                break;
            }
        }
        if !needs_split {
            break;
        }
        if steps >= 4096 {
            return Err(KinematicsError::SubdivisionLimitExceeded {
                source_index,
                stage: "pole C reorientation",
            });
        }
        steps = (steps * 2).min(4096);
    }

    let mut cur_m = m0;
    for i in 1..=steps {
        let t = (i as f64) / (steps as f64);
        let c_next = m0.c_deg + (target_c_deg - m0.c_deg) * t;
        let (next_m, _) =
            forward_machine_validated(solver.trunnion(), at(i, steps), m0.a_deg, c_next)?;
        out.push(SolvedMove {
            source_index,
            kind,
            feed,
            from: cur_m,
            to: next_m,
            tip_from: at(i - 1, steps).tip,
            tip_to: at(i, steps).tip,
            axis_from: p_pole.axis,
            axis_to: p_end.axis,
        });
        cur_m = next_m;
    }

    solver.set_modal_angles(cur_m.a_deg, cur_m.c_deg);
    Ok(cur_m)
}

/// Whether `p`'s tool axis lies along the `C` axis, where it leaves `C` free.
pub(super) fn at_pole(solver: &AcSolver, p: PartPose) -> bool {
    norm(cross(solver.trunnion().c_unit, p.axis)) <= solver.trunnion().pole_sin_tol
}

/// The turn of a stated `C` angle nearest `near`, inside the `C` travel.
pub(super) fn platter_turn(solver: &AcSolver, c: f64, near: f64) -> Result<f64, KinematicsError> {
    let c = unwrap_near(ensure_finite_scalar(c, "stated C angle")?, near);
    check_in_travel(c, solver.trunnion().c.travel).ok_or_else(|| {
        travel_err_c(&solver.trunnion().c, c, "the stated C angle has no turn near the winding inside C travel")
    })
}

fn exceeds_angular_step(m0: MachinePose, m1: MachinePose, max_step: Option<f64>) -> bool {
    let Some(limit) = max_step else {
        return false;
    };
    (m1.a_deg - m0.a_deg).abs() > limit + 1e-9 || (m1.c_deg - m0.c_deg).abs() > limit + 1e-9
}

fn exceeds_chord_tol(
    solver: &AcSolver,
    p0: PartPose,
    m0: MachinePose,
    p1: PartPose,
    m1: MachinePose,
    chord_tol_mm: f64,
) -> Result<bool, KinematicsError> {
    let v = solver.trunnion();
    for s in [0.25, 0.5, 0.75] {
        let interp = MachinePose {
            xyz: lerp3(m0.xyz, m1.xyz, s),
            a_deg: m0.a_deg + (m1.a_deg - m0.a_deg) * s,
            c_deg: m0.c_deg + (m1.c_deg - m0.c_deg) * s,
        };
        let actual = forward_part_validated(v, interp)?;
        let desired_tip = lerp3(p0.tip, p1.tip, s);
        if norm(sub(actual.tip, desired_tip)) > chord_tol_mm {
            return Ok(true);
        }
    }
    Ok(false)
}
