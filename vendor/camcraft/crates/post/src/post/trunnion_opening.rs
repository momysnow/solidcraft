//! A solved section that opens with a cut (the non-RTCP trunnion pass, `trunnion_ik`).
//!
//! A post that indexes to each section's first move (`trunnionIndexAtSectionStart`) reaches that move by rapid: it
//! lifts, turns and goes to the move's END. That is right for a path that opens with a rapid to a clear point. A
//! path that opens with its plunge - no rapid before it - had the plunge written as that rapid: straight down to
//! the plunge's end, at the start of the cut. The stream states where a path starts (`StartX`, `StartY`, `StartZ`):
//! such a section is positioned there, in its first move's own pose, and the cut after it posts as the cut it is.
//!
//! Provenance: our own rule, from a posted section whose first plunge came out as `G0 Z`.

use super::cnc::{MoveRec, Record};
use crate::cl::MoveKind;
use serde_json::Value;

/// The records a section is solved from - `positioned` when the post indexes to the section, else `None` (the chunk
/// as it is) - and, for each of them, the index from `base` of the stream record it came from. The positioning
/// rapid stands for the move it goes before.
pub(super) fn opening(chunk: &[Record], index_at_start: bool, base: usize) -> (Option<Vec<Record>>, impl Fn(usize) -> usize) {
    let opened = if index_at_start { positioned(chunk) } else { None };
    let first = opened.as_deref().and_then(|c| c.iter().position(|r| matches!(r, Record::Move(_))));
    (opened, move |k: usize| base.saturating_add(k).saturating_sub(usize::from(first.is_some_and(|f| k > f))))
}

/// `chunk` with a positioning rapid before its first move, when that move is a cut and the stream states a start
/// away from the move's end. `None`: the section opens as the post expects, or states no start.
pub(super) fn positioned(chunk: &[Record]) -> Option<Vec<Record>> {
    let (k, m) = chunk.iter().enumerate().find_map(|(k, r)| match r {
        Record::Move(m) => Some((k, m)),
        _ => None,
    })?;
    // An arc is the pass's own refusal, by its own move number.
    if m.kind == MoveKind::Rapid || m.center.is_some() {
        return None;
    }
    let real = |v: &Value| v.as_f64().or_else(|| v.as_str().and_then(|t| t.trim().parse().ok()));
    let stated = |n: &str| {
        chunk[..k].iter().rev().find_map(|r| match r {
            Record::Param { name, value } if name == n => real(value),
            _ => None,
        })
    };
    let at = [stated("StartX")?, stated("StartY")?, stated("StartZ")?];
    if (at[0] - m.x).abs() <= 1e-9 && (at[1] - m.y).abs() <= 1e-9 && (at[2] - m.z).abs() <= 1e-9 {
        return None;
    }
    let lead = MoveRec { kind: MoveKind::Rapid, x: at[0], y: at[1], z: at[2], feed: None, ..m.clone() };
    Some(chunk[..k].iter().cloned().chain([Record::Move(lead)]).chain(chunk[k..].iter().cloned()).collect())
}
