//! Common-line cutting on a sheet nest (#1447): the shared straight edges of placed parts, their refusals, and the cut-order law.
//! Provenance: Manber & Israni, "Pierce point minimization and optimal torch path determination in flame cutting" (J. Manufacturing Systems 3(1), 1984); Dewil, Vansteenwegen & Cattrysse, "A review of cutting path algorithms for laser cutters" (Int. J. Adv. Manuf. Technol. 87, 2016). Our own code; no other CAM product consulted.
//!
//! Inputs are finished-size part outlines, already placed, in sheet
//! millimetres. Two parts share a line where two of their edges face each
//! other, are parallel and are one kerf apart: the kerf centre line of the one
//! edge is then the kerf centre line of the other, and one pass cuts the two.
//!
//! The rule of this module: facing edges that come closer than two kerf
//! widths must be such a common line. If they are not, the layout is refused
//! by name. This module is not a clearance check of the nest. It reads the
//! outlines only; the holes of a part keep their own order
//! (`nesting::cut_order`).

use crate::geo2d::{COORD_LIMIT, Loop, Point2, SCALE};
use thiserror::Error;

mod detect;
mod order;
#[cfg(test)]
mod tests;

pub use order::{CutPass, CutReport, plan_common_cut, validate_common_cut};

/// Largest error of a gap against the kerf, and shortest shared span (mm).
/// Half of it is the largest size error that a shared pass leaves on a part.
pub const GAP_TOLERANCE: f64 = 1e-3;

/// Largest sine of the angle between two edges that count as parallel.
pub const PARALLEL_SINE_TOLERANCE: f64 = 1e-6;

/// One placed part: a stable id and its outline at finished size.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacedOutline {
    pub id: u64,
    pub outline: Loop,
}

/// A unit of one part in a layout: `part` and `unit` are indices into
/// `CommonLineLayout::parts` and `PartUnits::units`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UnitRef {
    pub part: usize,
    pub unit: usize,
}

/// One piece of a part outline that is cut in one go. Edge `edge` runs from
/// outline vertex `edge` to the next vertex; `from` and `to` are millimetres
/// along it (`from < to`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CutUnit {
    pub edge: usize,
    pub from: f64,
    pub to: f64,
    /// The common line that this unit is one side of, as an index into
    /// `CommonLineLayout::lines`. `None`: the unit bounds this part only.
    pub line: Option<usize>,
}

/// The outline of one part as a ring of cut units, in outline order.
#[derive(Clone, Debug, PartialEq)]
pub struct PartUnits {
    pub id: u64,
    /// Lowest corner of the bounding box; the planner sorts the parts by it.
    pub low_left: Point2,
    pub units: Vec<CutUnit>,
}

/// One shared pass. `start` to `end` is the kerf centre line, in the
/// direction of the edge of part `a`. It is `gap / 2` from each of the two
/// edges, so that the two parts stay at size.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CommonLine {
    pub a: UnitRef,
    pub b: UnitRef,
    pub start: Point2,
    pub end: Point2,
    /// The measured gap between the two edges (one kerf within `GAP_TOLERANCE`).
    pub gap: f64,
}

/// The cut units of each part and the common lines between them.
#[derive(Clone, Debug, PartialEq)]
pub struct CommonLineLayout {
    pub kerf: f64,
    /// In the order of the input.
    pub parts: Vec<PartUnits>,
    pub lines: Vec<CommonLine>,
}

#[derive(Clone, Debug, PartialEq, Error)]
pub enum CommonLineError {
    #[error("common-line cutting: invalid input: {0}")]
    InvalidInput(String),
    #[error(
        "common-line cutting refused: edge {edge_a} of part {part_a} and edge {edge_b} of part {part_b} are {gap:.4} mm apart, not one kerf ({kerf:.4} mm)"
    )]
    GapNotOneKerf {
        part_a: u64,
        edge_a: usize,
        part_b: u64,
        edge_b: usize,
        gap: f64,
        kerf: f64,
    },
    #[error(
        "common-line cutting refused: edge {edge_a} of part {part_a} and edge {edge_b} of part {part_b} come closer than two kerf widths and are not parallel ({angle_deg:.4} degrees)"
    )]
    EdgesNotParallel {
        part_a: u64,
        edge_a: usize,
        part_b: u64,
        edge_b: usize,
        angle_deg: f64,
    },
    #[error(
        "common-line cut order refused: part {part} is free of the sheet at step {step}, before its last pass"
    )]
    FreedEarly { part: u64, step: usize },
    #[error("common-line cut order refused: unit {unit} of part {part} is cut two times")]
    CutTwice { part: u64, unit: usize },
    #[error("common-line cut order refused: unit {unit} of part {part} is not cut")]
    Incomplete { part: u64, unit: usize },
}

fn invalid(message: impl Into<String>) -> CommonLineError {
    CommonLineError::InvalidInput(message.into())
}

/// One shared span on one edge, before the edge is split into units.
struct Span {
    from: f64,
    to: f64,
    line: usize,
    is_a: bool,
}

/// Find each common line of the placed parts, and split each outline into
/// cut units. Facing edges closer than two kerf widths that are not one
/// kerf apart, or not parallel, are refused by name.
pub fn find_common_lines(
    parts: &[PlacedOutline],
    kerf: f64,
) -> Result<CommonLineLayout, CommonLineError> {
    if !kerf.is_finite() || !(1.0 / SCALE..COORD_LIMIT).contains(&kerf) {
        return Err(invalid(
            "kerf must be finite, at least one geometry grid unit, and within range",
        ));
    }
    let mut ids: Vec<u64> = parts.iter().map(|p| p.id).collect();
    ids.sort_unstable();
    if let Some(pair) = ids.windows(2).find(|pair| pair[0] == pair[1]) {
        return Err(invalid(format!("part id {} is used two times", pair[0])));
    }
    let mut rings = Vec::with_capacity(parts.len());
    for part in parts {
        rings.push(detect::Ring::new(part.id, &part.outline)?);
    }
    // spans[part][edge]: the shared spans of that edge.
    let mut spans: Vec<Vec<Vec<Span>>> =
        rings.iter().map(|r| r.edges.iter().map(|_| Vec::new()).collect()).collect();
    let mut lines = Vec::new();
    for (ia, ra) in rings.iter().enumerate() {
        for (ib, rb) in rings.iter().enumerate().skip(ia + 1) {
            if !ra.near(rb, 2.0 * kerf) {
                continue;
            }
            // Of the refusals of one pair of parts, the longest overlap is reported.
            let mut refused: Option<(detect::Refusal, usize, usize)> = None;
            for (ea, edge_a) in ra.edges.iter().enumerate() {
                for (eb, edge_b) in rb.edges.iter().enumerate() {
                    let hit = match detect::classify(edge_a, edge_b, kerf) {
                        Ok(Some(hit)) => hit,
                        Ok(None) => continue,
                        Err(refusal) => {
                            if refused.as_ref().is_none_or(|(r, ..)| refusal.overlap > r.overlap) {
                                refused = Some((refusal, ea, eb));
                            }
                            continue;
                        }
                    };
                    let line = lines.len();
                    spans[ia][ea].push(Span { from: hit.a.0, to: hit.a.1, line, is_a: true });
                    spans[ib][eb].push(Span { from: hit.b.0, to: hit.b.1, line, is_a: false });
                    let none = UnitRef { part: ia, unit: 0 };
                    lines.push(CommonLine {
                        a: none,
                        b: UnitRef { part: ib, unit: 0 },
                        start: hit.start,
                        end: hit.end,
                        gap: hit.gap,
                    });
                }
            }
            if let Some((refusal, ea, eb)) = refused {
                return Err(refusal.name(ra.id, ea, rb.id, eb, kerf));
            }
        }
    }
    let mut out = Vec::with_capacity(rings.len());
    for (ring, edge_spans) in rings.iter().zip(spans.iter_mut()) {
        let mut units = Vec::new();
        for (edge, (geometry, shared)) in ring.edges.iter().zip(edge_spans.iter_mut()).enumerate() {
            shared.sort_by(|l, r| l.from.total_cmp(&r.from));
            let mut at = 0.0;
            for span in shared.iter() {
                if span.from < at - GAP_TOLERANCE {
                    return Err(invalid(format!(
                        "edge {edge} of part {} has two common lines on one span",
                        ring.id
                    )));
                }
                if span.from - at > GAP_TOLERANCE {
                    units.push(CutUnit { edge, from: at, to: span.from, line: None });
                }
                let unit = units.len();
                if let Some(line) = lines.get_mut(span.line) {
                    if span.is_a { line.a.unit = unit } else { line.b.unit = unit }
                }
                units.push(CutUnit { edge, from: span.from, to: span.to, line: Some(span.line) });
                at = span.to;
            }
            if geometry.len - at > GAP_TOLERANCE {
                units.push(CutUnit { edge, from: at, to: geometry.len, line: None });
            }
        }
        out.push(PartUnits { id: ring.id, low_left: ring.low, units });
    }
    Ok(CommonLineLayout { kerf, parts: out, lines })
}
