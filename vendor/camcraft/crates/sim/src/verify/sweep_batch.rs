//! Law (c3) over one cut plane's samples (#5625) - the same reachable-set column as `sweep` (public G-code manuals' simultaneous linear and rotary blocks, behavior only), merged after every plane.

use super::rest::Steps;
use super::sweep::{Hidden, cells_hit, held_after, swing_cells, swing_hit};
use super::turn_cells::Cell;
use super::types::Warning;
use crate::cl::{MoveKind, Toolpath};
use crate::geo2d::Point2;

/// Column answers are pure in the sample, so one memo serves every plane.
pub(super) struct ReachMemo {
    map: std::collections::HashMap<(u64, u64), (bool, Steps, bool)>,
}

impl ReachMemo {
    pub(super) fn new() -> Self {
        Self { map: std::collections::HashMap::new() }
    }
}

/// Turn cells of each move, once per path. `None` is a move the sweep
/// does not read (a rapid, a held pose, or every band upright).
pub(super) fn prepare_turns(
    path: &Toolpath,
    bands: &[(f64, f64, f64)],
    r: f64,
    grow: f64,
    chord_tol: f64,
) -> Vec<Option<Vec<Cell>>> {
    let mut held = [0.0f64; 3];
    let mut out = Vec::with_capacity(path.moves.len());
    for m in &path.moves {
        let next = held_after(m, held);
        let cells = if m.kind != MoveKind::Rapid && held != next {
            let built = swing_cells(m, held, next, bands, r, grow, chord_tol);
            if built.is_empty() { None } else { Some(built) }
        } else {
            None
        };
        held = next;
        out.push(cells);
    }
    out
}

/// Sample half of one sweep, over one plane's columns. The cells were
/// built once ([`prepare_turns`]). The backstop stays off: a clean plane
/// must not convict a move that another plane hits. Part outranks stock,
/// so a later plane can still raise a stock hit.
#[allow(clippy::too_many_arguments)]
pub(super) fn fold_sweep_samples(
    turns: &[Option<Vec<Cell>>],
    r: f64,
    gouge_tol: f64,
    samples: &[Point2],
    in_stock: &dyn Fn(Point2) -> bool,
    surface: &dyn Fn(Point2) -> Steps,
    part_at: &dyn Fn(Point2) -> bool,
    hit: &mut [Option<bool>],
    reach: &mut ReachMemo,
) {
    for (i, cells) in turns.iter().enumerate() {
        let Some(cells) = cells else { continue };
        if hit.get(i) == Some(&Some(true)) {
            continue;
        }
        if let Some(part) = cells_hit(
            cells, i + 1, r, gouge_tol, samples, &mut reach.map, in_stock, surface, part_at,
        ) && let Some(slot) = hit.get_mut(i)
        {
            *slot = Some(slot.unwrap_or(false) || part);
        }
    }
}

/// Sweep warnings once every plane has reported. A move law (c) convicted
/// for the part was never swept. A stock-only sweep on a move law (c)
/// already convicted is the same event and is dropped. The backstop runs
/// only where no plane's columns hit.
#[allow(clippy::too_many_arguments)]
pub(super) fn finish_sweep_hits(
    path: &Toolpath,
    bands: &[(f64, f64, f64)],
    r: f64,
    (gouge_tol, grow): (f64, f64),
    chord_tol: f64,
    shanked: &[usize],
    shanked_part: &[usize],
    hit: &[Option<bool>],
    in_stock: &dyn Fn(Point2) -> bool,
    surface: &dyn Fn(Point2) -> Steps,
    part_at: &dyn Fn(Point2) -> bool,
    hidden: &Hidden<'_>,
) -> Vec<Warning> {
    let mut warns = Vec::new();
    let mut held = [0.0f64; 3];
    let mut reach = std::collections::HashMap::new();
    for (i, m) in path.moves.iter().enumerate() {
        let next = held_after(m, held);
        if m.kind != MoveKind::Rapid && held != next && !shanked_part.contains(&i) {
            let mut part = hit.get(i).copied().flatten();
            if part.is_none() {
                part = swing_hit(
                    m,
                    i + 1,
                    held,
                    next,
                    bands,
                    r,
                    (gouge_tol, grow),
                    chord_tol,
                    &[],
                    &mut reach,
                    in_stock,
                    surface,
                    part_at,
                    hidden,
                );
            }
            if let Some(part) = part
                && (part || !shanked.contains(&i))
            {
                warns.push(Warning::SweepHit { at: i, part });
            }
        }
        held = next;
    }
    warns
}
