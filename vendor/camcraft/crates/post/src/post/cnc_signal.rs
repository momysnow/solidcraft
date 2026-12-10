//! The plasma signal records of the intermediate stream (#4583): `THC
//! OFF` / `THC ON` around a THC lock and `SIGNAL ON` / `SIGNAL OFF
//! <NAME>` around a named signal, as `cl::PlasmaCut` states them. The
//! law over them is `cnc_torch::TorchLaw::signal`.
//!
//! Provenance: our own line format; the words are the `.cl` dump's
//! (`cl::Signal`), so one reader takes both. Behaviour from the LinuxCNC
//! Plasma Primer (THC lock where the torch slows). Our own code.

use super::js::Script;
use super::PostError;
use crate::cl::{PlasmaCut, Signal};
use serde_json::{json, Value};
use std::collections::BTreeMap;

/// The record's text: `THC OFF`, `SIGNAL ON MARK`, ...
#[must_use]
pub fn word(g: &Signal, start: bool) -> String {
    let l = if start { g.start_line() } else { g.end_line() };
    l.trim_start_matches("; ").to_owned()
}

/// One signal record of the stream (#4583): `THC OFF` / `THC ON` around
/// a THC lock, `SIGNAL ON <NAME>` / `SIGNAL OFF <NAME>` around a named
/// signal. The words are the `.cl` dump's (`cl::Signal`), so one reader
/// takes both.
#[derive(Clone, Debug, PartialEq)]
pub struct SignalRec {
    pub signal: Signal,
    pub start: bool,
}

impl SignalRec {
    /// The hook pair: (span start, span end).
    #[must_use]
    pub fn hooks(&self) -> (&'static str, &'static str) {
        match self.signal {
            Signal::ThcLock => ("onThcOff", "onThcOn"),
            Signal::Named(_) => ("onSignalOn", "onSignalOff"),
        }
    }

    /// The canonical line.
    #[must_use]
    pub fn line(&self) -> String {
        format!("{}\n", word(&self.signal, self.start))
    }

    #[must_use]
    pub fn label(&self) -> String {
        match (&self.signal, self.start) {
            (Signal::ThcLock, true) => "THC locked".into(),
            (Signal::ThcLock, false) => "THC released".into(),
            (Signal::Named(n), true) => format!("signal {n} on"),
            (Signal::Named(n), false) => format!("signal {n} off"),
        }
    }

    #[must_use]
    pub fn props(&self) -> BTreeMap<String, Value> {
        let mut m = BTreeMap::new();
        if let Signal::Named(n) = &self.signal {
            m.insert("Signal".into(), json!(n));
        }
        let (on, off) = self.hooks();
        m.insert("command".into(), json!(if self.start { on } else { off }));
        m
    }

    /// Read a stream line (or the `.cl` comment text): `None` when it is
    /// not a signal record.
    pub fn parse(line: &str) -> Result<Option<Self>, String> {
        Ok(Signal::parse(line)?.map(|(signal, start)| SignalRec { signal, start }))
    }
}

/// The signal records due before move `mi` (spans that open there) or,
/// with `end`, after it (spans that close there, innermost first).
#[must_use]
pub fn signals_at(p: &PlasmaCut, mi: usize, end: bool) -> Vec<SignalRec> {
    let pick = |g: &&crate::cl::SignalSpan| if end { g.last == mi } else { g.first == mi };
    let mut v: Vec<SignalRec> = p.signals.iter().filter(pick).map(|g| SignalRec { signal: g.signal.clone(), start: !end }).collect();
    if end {
        v.reverse();
    }
    v
}

/// Fire the hook of a signal record the law admitted.
pub fn fire_signal(s: &mut Script, g: &SignalRec) -> Result<(), PostError> {
    let (on, off) = g.hooks();
    s.call(if g.start { on } else { off }, "")?;
    Ok(())
}
