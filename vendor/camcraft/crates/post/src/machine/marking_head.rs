//! The marking head of a 2D sheet machine (#4587): a second head (a
//! pneumatic punch, a scribe) that rides at a fixed X and Y offset from
//! the cutting head, and the two M codes that work it.
//!
//! Provenance: our own grammar (`tooling.marking_head`), specced from
//! public sheet-cutting practice - the SheetCam TNG manual's plate
//! marker, set by its offset from the torch (behaviour only) - and the
//! public LinuxCNC G-code reference (M100-M199 are user-defined codes;
//! M0-M9, M30 and M60 have fixed meanings) with Tormach's public 1300PL
//! manual UM10720 section 7.2 (M200-M213 are the plasma codes).
//!
//! The offset is where the marking head stands FROM the cutting head,
//! in machine X and Y: to mark a point, the post sends the cutting head
//! to that point minus the offset.

use serde::{Deserialize, Serialize};
use serde_json::Value;

use super::def::{kind, Kind, Machine};

/// The key of the block in a `.mch` file.
pub const KEY: &str = "tooling.marking_head";

/// The marking head: its offset from the cutting head (mm, whatever the
/// file's unit) and the M code numbers that switch it on and off.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MarkingHead {
    pub dx: f64,
    pub dy: f64,
    pub on_code: u32,
    pub off_code: u32,
}

/// Does a control already give `M<code>` a meaning that a marking head
/// must not take? Program stops and ends, the spindle and coolant words
/// and the tool change (LinuxCNC), and the plasma codes (UM10720 7.2).
fn taken(code: u32) -> bool {
    matches!(code, 0..=9 | 30 | 60 | 200..=213)
}

impl MarkingHead {
    /// Why this head cannot be meant, as `"key: rule"`; `None` when it can.
    #[must_use]
    pub fn refusal(&self) -> Option<String> {
        if !(self.dx.is_finite() && self.dy.is_finite()) {
            return Some(format!("{KEY}: dx and dy must be numbers"));
        }
        if self.dx == 0.0 && self.dy == 0.0 {
            return Some(format!("{KEY}: an offset of zero is the cutting head itself - state where the marking head stands"));
        }
        for (name, code) in [("on_code", self.on_code), ("off_code", self.off_code)] {
            if !(1..=999).contains(&code) {
                return Some(format!("{KEY}.{name}: M{code} must be in M1-M999"));
            }
            if taken(code) {
                return Some(format!("{KEY}.{name}: the control already gives M{code} a meaning - state the code that works the marking head"));
            }
        }
        if self.on_code == self.off_code {
            return Some(format!("{KEY}: on_code and off_code are both M{} - the head could never be switched off", self.on_code));
        }
        None
    }
}

/// May a machine of this kind state a marking head? Only the 2D sheet
/// machines: a plasma table, a waterjet, a laser.
#[must_use]
pub fn sheet_kind(k: Kind) -> bool {
    matches!(k, Kind::Plasma | Kind::Waterjet | Kind::Laser)
}

/// Why the stored machine's marking head cannot be meant.
#[must_use]
pub fn refusal(m: &Machine) -> Option<String> {
    let head = m.marking_head.as_ref()?;
    if !sheet_kind(kind(Some(m))) {
        return Some(format!("{KEY}: only a plasma, waterjet or laser machine states a marking head"));
    }
    head.refusal()
}

/// Read `tooling.marking_head`; `f` is the file's length factor to mm.
/// The caller checks the kind through [`refusal`].
pub(super) fn parse(v: &Value, f: f64) -> Result<Option<MarkingHead>, String> {
    let Some(block) = v.pointer("/tooling/marking_head").filter(|b| !b.is_null()) else {
        return Ok(None);
    };
    let mut head = serde_json::from_value::<MarkingHead>(block.clone()).map_err(|why| format!("{KEY}: {why}"))?;
    head.dx *= f;
    head.dy *= f;
    Ok(Some(head))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::parse_mch;

    fn file(kind: &str, head: &str) -> String {
        format!(
            r#"{{ "general": {{ "model": "T", "kind": "{kind}" }},
               "kinematics": {{ "default": {{ "units": {{ "length": "inch" }}, "parts": [] }} }},
               "tooling": {{ "marking_head": {head} }} }}"#
        )
    }

    #[test]
    fn the_head_reads_in_millimetres_and_round_trips() {
        let m = parse_mch(&file("plasma", r#"{ "dx": 2.0, "dy": -1.0, "on_code": 110, "off_code": 111 }"#)).unwrap();
        let head = m.marking_head.expect("the head");
        assert_eq!(head, MarkingHead { dx: 50.8, dy: -25.4, on_code: 110, off_code: 111 });
        let again: Machine = serde_json::from_str(&serde_json::to_string(&m).unwrap()).unwrap();
        assert_eq!(again.marking_head, Some(head));
        assert!(again.is_sane());
        assert!(parse_mch(&file("plasma", "null")).unwrap().marking_head.is_none());
    }

    #[test]
    fn a_head_with_an_offset_that_overflows_millimetres_is_refused_by_name() {
        for head in [
            r#"{ "dx": 1e308, "dy": 1, "on_code": 110, "off_code": 111 }"#,
            r#"{ "dx": 1, "dy": -1e308, "on_code": 110, "off_code": 111 }"#,
        ] {
            let why = parse_mch(&file("plasma", head)).unwrap_err();
            assert!(why.contains(KEY) && why.contains("dx and dy must be numbers"), "{why}");
        }
    }

    #[test]
    fn a_head_that_cannot_be_meant_is_refused_by_name() {
        for (kind, head, want) in [
            ("plasma", r#"{ "dx": 0, "dy": 0, "on_code": 110, "off_code": 111 }"#, "an offset of zero"),
            ("plasma", r#"{ "dx": 1, "dy": 0, "on_code": 110, "off_code": 110 }"#, "both M110"),
            ("plasma", r#"{ "dx": 1, "dy": 0, "on_code": 205, "off_code": 111 }"#, "already gives M205 a meaning"),
            ("plasma", r#"{ "dx": 1, "dy": 0, "on_code": 110, "off_code": 30 }"#, "already gives M30 a meaning"),
            ("plasma", r#"{ "dx": 1, "dy": 0, "on_code": 1000, "off_code": 111 }"#, "must be in M1-M999"),
            ("plasma", r#"{ "dx": 1, "dy": 0, "on_code": 110 }"#, "missing field `off_code`"),
            ("plasma", r#"{ "dx": 1, "dy": 0, "on_code": 110, "off_code": 111, "dz": 1 }"#, "unknown field `dz`"),
            ("mill", r#"{ "dx": 1, "dy": 0, "on_code": 110, "off_code": 111 }"#, "only a plasma, waterjet or laser machine"),
        ] {
            let why = parse_mch(&file(kind, head)).unwrap_err();
            assert!(why.contains(KEY) && why.contains(want), "{want}: {why}");
        }
    }
}
