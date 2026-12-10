//! The machine KIND: what a `.mch` declares itself to be (mill or router, lathe,
//! mill-turn, plasma, wire or sinker EDM), and the axis-inventory inference for files that
//! declare nothing.
//!
//! Provenance: general machine-tool practice (a mill moves a cutter in
//! X/Y/Z, a lathe turns the part under an X/Z tool, a mill-turn does
//! both); the plasma kind (#669) from Tormach's public 1300PL
//! Operator's Manual UM10720 v1223A §2 (an X/Y gantry whose Z is the
//! torch lifter) - behaviour only, our own words. Split out of `def`
//! (#669) along the kind seam, so `def` stays the plain data.

use serde_json::Value;

use super::def::{AxisLimits, Machine};

/// What a machine is, inferred from its axis inventory (M3.2 stage E -
/// the workspaces-by-kind law, refined by M5.1 stage A). Provenance:
/// general machine-tool practice - a mill moves a cutter in X, Y and
/// Z; a lathe turns the part and moves a tool in X and Z only; a
/// mill-turn does both, which an ordinary file reveals as a Y axis
/// with a TURNING rotary among its axes: one whose direction is the Z
/// column (a C table) or unstated. A rotary that states a LEANING
/// direction (an A or B head or trunnion) tilts a milling cutter and
/// turns nothing - a Y machine with only those is still a [`Kind::Mill`],
/// five axes of it. The inference stays deliberately the minimal
/// honest one: anything the axis list cannot decide - an unnamed file,
/// a file with no X/Z pair - reads [`Kind::Mill`], because a mill is
/// what every assumption in this codebase currently is, and an
/// invented lathe workspace would be the silent wrong answer.
///
/// [`Kind::Plasma`] (#669) is DECLARED only, never inferred: a plasma
/// table's X/Y/Z inventory is a mill's, so a file that does not say
/// "plasma" reads as the mill its axes describe. The declaration
/// carries the plasma rules (no spindle, no rotary, Z is the torch
/// lifter - `plasma::refusals`), so the word is never decoration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Mill,
    Lathe,
    MillTurn,
    /// A plasma cutting table (#669): X and Y cut, Z lifts the torch
    /// (the control owns it - pierce height, cut height, THC), and no
    /// spindle turns.
    Plasma,
    /// Abrasive waterjet: X/Y cutting, optional Z, no spindle.
    Waterjet,
    /// A laser cutter (#4081): X and Y cut, an optional Z sets the focus,
    /// and no spindle turns. Declared only.
    Laser,
    /// Wire EDM (#530): a wire through lower and upper guides, X/Y plus
    /// U/V for taper. Declared only - no axis inventory infers it.
    WireEdm,
    /// Sinker (die-sink, ram) EDM (#530): an electrode burned down Z.
    /// Declared only.
    SinkerEdm,
}

impl Kind {
    /// The word the pages and tips use for the kind.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Kind::Mill => "milling",
            Kind::Lathe => "turning",
            Kind::MillTurn => "mill-turning",
            Kind::Plasma => "plasma cutting",
            Kind::Waterjet => "waterjet cutting",
            Kind::Laser => "laser cutting",
            Kind::WireEdm => "wire EDM",
            Kind::SinkerEdm => "sinker EDM",
        }
    }

    /// The word a machine file writes for this kind - the canonical
    /// spelling the editor's combo emits, the subset `from_word`
    /// accepts.
    #[must_use]
    pub const fn word(self) -> &'static str {
        match self {
            Kind::Mill => "mill",
            Kind::Lathe => "lathe",
            Kind::MillTurn => "mill-turn",
            Kind::Plasma => "plasma",
            Kind::Waterjet => "waterjet",
            Kind::Laser => "laser",
            Kind::WireEdm => "wire_edm",
            Kind::SinkerEdm => "sinker_edm",
        }
    }

    /// Read a declared kind word (M3.3 stage C): case- and
    /// punctuation-tolerant over the public vocabulary (a mill is
    /// also "milling", a lathe also "turning", and the hybrid's
    /// hyphen is optional). `None` = not a kind word; the caller
    /// refuses rather than guessing, because a typo'd declaration
    /// that silently inferred would be the declaration law undone.
    #[must_use]
    pub fn from_word(w: &str) -> Option<Kind> {
        let n: String = w
            .chars()
            .filter(|c| c.is_alphanumeric())
            .flat_map(char::to_lowercase)
            .collect();
        match n.as_str() {
            // #2410: a router is a mill in every rule (axes, spindle, post);
            // `is_router` reads the word for what a router offers more.
            "mill" | "milling" | "router" | "cncrouter" | "routing" => Some(Kind::Mill),
            "lathe" | "turning" | "turn" => Some(Kind::Lathe),
            "millturn" | "turnmill" | "millturning" | "turningmill" => Some(Kind::MillTurn),
            "plasma" | "plasmacutting" | "plasmatable" => Some(Kind::Plasma),
            "waterjet" => Some(Kind::Waterjet),
            "laser" | "lasercutter" | "lasercutting" => Some(Kind::Laser),
            "wireedm" | "wedm" | "wirecut" => Some(Kind::WireEdm),
            "sinkeredm" | "sinker" | "diesinker" | "ramedm" | "diesinkedm" => Some(Kind::SinkerEdm),
            _ => None,
        }
    }
}

/// Whether a declared kind word names a router (#2410): the router
/// spellings that `Kind::from_word` reads as [`Kind::Mill`].
#[must_use]
pub fn is_router_word(w: &str) -> bool {
    let n: String = w.chars().filter(|c| c.is_alphanumeric()).flat_map(char::to_lowercase).collect();
    matches!(n.as_str(), "router" | "cncrouter" | "routing")
}

/// Whether the machine declares itself a router (#2410). A router is
/// never inferred: its X/Y/Z inventory is a mill's, so only the stated
/// word makes one. The unstated machine is not a router.
#[must_use]
pub fn is_router(machine: Option<&Machine>) -> bool {
    machine.and_then(|m| m.kind.as_deref()).is_some_and(is_router_word)
}

/// The geometric tilt question (M5.1 stage A): can this machine lean
/// its tool? `machine.rtcp`'s law, restated for the checker's parsed
/// axes - true iff some rotary states a direction that is not the Z
/// column (z² < 0.99·(x²+y²+z²)). A C table is not tilt; a trunnion
/// or a tilting head is. An UNSTATED direction tilts nothing this
/// app may verify against: capability must be claimed, never
/// assumed.
#[must_use]
pub fn can_tilt(machine: &Machine) -> bool {
    machine.axes.iter().any(|a| a.rotary && is_tilt_axis(a))
}

/// Is `a` a rotary whose stated direction LEANS (off the Z column)?
fn is_tilt_axis(a: &AxisLimits) -> bool {
    a.axis
        .is_some_and(|d| d[2] * d[2] < 0.99 * (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]))
}

/// Does a leaning rotary carry `a` (#1970)? The C platter of an AC
/// trunnion turns about Z only while A is at zero: it tilts with A, so
/// it is part of the trunnion, not a turning axis. Walks the `parent`
/// chain of #1962, at most once round the axes (a cycle ends the walk).
fn rides_on_tilt(m: &Machine, a: &AxisLimits) -> bool {
    let mut parent = a.parent.as_deref();
    for _ in 0..m.axes.len() {
        let Some(p) = m.axes.iter().find(|x| x.rotary && Some(x.name.as_str()) == parent) else { return false };
        if is_tilt_axis(p) {
            return true;
        }
        parent = p.parent.as_deref();
    }
    false
}

/// The machine's kind (M3.3 stage C): what the file DECLARES wins;
/// a silent file falls to the axis-inventory law of M3.2 stage E
/// (below), which the same files always produced. An unparseable
/// declaration cannot arrive here - `parse_mch` refuses it at the
/// front door and `is_sane` gates hand-edited project files - so by
/// the time a Machine exists, a stated kind is a known word.
///
/// Rotary axes alone do not make a mill-turn: a turning center with
/// a C axis still has no Y, and the file says "lathe". And (M5.1 A)
/// a TILTING rotary makes no more a mill-turn than a table does:
/// A and B heads and trunnions lean a milling cutter without ever
/// spinning a part for turning. The turning question is the same
/// geometry `can_tilt` answers, inverted - a rotary counts toward
/// "turning" unless its stated direction says lean, or a leaning
/// rotary carries it (#1970: the C platter of an AC trunnion); unstated
/// rotaries stay counted, the stage-E law for the files that
/// predate the vectors.
#[must_use]
pub fn kind(machine: Option<&Machine>) -> Kind {
    let Some(m) = machine else {
        return Kind::Mill; // the unstated machine is today's document
    };
    if let Some(w) = &m.kind
        && let Some(k) = Kind::from_word(w)
    {
        return k;
    }
    let has = |n: &str| m.axes.iter().any(|a| a.name.eq_ignore_ascii_case(n));
    let stated = |a: &AxisLimits| {
        a.rotary || ["A", "B", "C"].iter().any(|r| a.name.eq_ignore_ascii_case(r))
    };
    let turning = m.axes.iter().any(|a| stated(a) && !is_tilt_axis(a) && !rides_on_tilt(m, a));
    match (has("Y"), has("X"), has("Z"), turning) {
        (true, _, _, true) => Kind::MillTurn,
        (true, _, _, false) => Kind::Mill,
        (false, true, true, _) => Kind::Lathe,
        _ => Kind::Mill,
    }
}


/// The declared kind (M3.3 C) as `(kind, the file's word)`, `None`
/// when the file states none. A stated word must be a known one: a file
/// that declares "drill_press" is not silently demoted to the inference,
/// as the declaration was the point of writing it. A declared kind keeps
/// its door rules here (#669 plasma, #530 EDM): the first one broken
/// names its key.
///
/// # Errors
/// An unknown or non-word kind, or the first per-kind rule broken.
pub(super) fn declared_kind(v: &Value) -> Result<Option<(Kind, String)>, String> {
    match v.pointer("/general/kind") {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(w)) if w.is_empty() => Ok(None),
        Some(Value::String(w)) => {
            let Some(k) = Kind::from_word(w) else {
                return Err(format!(
                    "machine file: kind {w:?} is not mill, router, lathe, mill-turn, plasma, waterjet, laser, wire_edm or sinker_edm"
                ));
            };
            let broken = match k {
                Kind::Plasma => super::plasma::plasma_refusals(v),
                Kind::Waterjet => super::waterjet::waterjet_refusals(v),
                Kind::Laser => super::laser::laser_refusals(v),
                Kind::WireEdm | Kind::SinkerEdm => super::edm::edm_refusals(v),
                Kind::Mill | Kind::Lathe | Kind::MillTurn => Vec::new(),
            };
            if let Some((key, rule)) = broken.into_iter().next() {
                return Err(format!("machine file: {key}: {rule}"));
            }
            Ok(Some((k, w.clone())))
        }
        Some(other) => Err(format!("machine file: kind must be a word, not {other}")),
    }
}
