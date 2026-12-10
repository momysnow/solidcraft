//! Plasma signal spans (#4583): a stretch of lit moves over which the
//! torch height control is locked (THC off), or over which a named
//! machine signal is held on. The path rules and the manual action
//! points of `motion::sheet::rules` lay them down; a post voices them
//! in its control's words, or refuses them by name.
//!
//! Provenance: our own record, specced from public plasma practice -
//! the LinuxCNC Plasma Primer (lock the THC where the torch slows: tight
//! corners, small holes, the approach to an open kerf at the cut end)
//! and SheetCam's public plasma manual (path rules and action points,
//! behaviour only). No vendor CAM output was read.

/// What a span holds: the THC locked at its present height, or a named
/// signal (an upper-case word the post maps to its control's codes).
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Signal {
    ThcLock,
    Named(String),
}

/// The longest signal name the records accept.
pub const SIGNAL_NAME_MAX: usize = 24;

impl Signal {
    /// Is `name` a legal signal name: 1-24 characters of `A-Z`, `0-9`
    /// and `_`, a letter first, and not the reserved word `THC`?
    #[must_use]
    pub fn name_ok(name: &str) -> bool {
        let mut cs = name.chars();
        cs.next().is_some_and(|c| c.is_ascii_uppercase())
            && name.len() <= SIGNAL_NAME_MAX
            && name.chars().all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_')
            && name != "THC"
    }

    #[must_use]
    pub fn is_ok(&self) -> bool {
        match self {
            Signal::ThcLock => true,
            Signal::Named(n) => Self::name_ok(n),
        }
    }

    /// The line before the span's first move (no newline).
    #[must_use]
    pub fn start_line(&self) -> String {
        match self {
            Signal::ThcLock => "; THC OFF".into(),
            Signal::Named(n) => format!("; SIGNAL ON {n}"),
        }
    }

    /// The line after the span's last move (no newline).
    #[must_use]
    pub fn end_line(&self) -> String {
        match self {
            Signal::ThcLock => "; THC ON".into(),
            Signal::Named(n) => format!("; SIGNAL OFF {n}"),
        }
    }

    /// Read a record (the text after `; `, or a stream line): `Some((signal,
    /// true))` opens a span, `Some((signal, false))` closes one, `None` is
    /// not a signal record. A malformed signal record is an error.
    pub fn parse(line: &str) -> Result<Option<(Signal, bool)>, String> {
        let line = line.trim();
        match line {
            "THC OFF" => return Ok(Some((Signal::ThcLock, true))),
            "THC ON" => return Ok(Some((Signal::ThcLock, false))),
            _ => {}
        }
        if line.starts_with("THC") {
            return Err(format!("THC needs OFF or ON, found {line:?}"));
        }
        let Some(rest) = line.strip_prefix("SIGNAL") else {
            return Ok(None);
        };
        let mut it = rest.split_whitespace();
        let start = match it.next() {
            Some("ON") => true,
            Some("OFF") => false,
            _ => return Err(format!("SIGNAL needs ON or OFF, found {line:?}")),
        };
        let name = it.next().ok_or("SIGNAL needs a name")?;
        if it.next().is_some() || !Self::name_ok(name) {
            return Err(format!(
                "signal name {name:?} must be 1-{SIGNAL_NAME_MAX} of A-Z, 0-9 and _ (a letter first, not THC)"
            ));
        }
        Ok(Some((Signal::Named(name.into()), start)))
    }
}

/// One signal span: `signal` holds from before `moves[first]` to after
/// `moves[last]`, inside one torch span.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct SignalSpan {
    pub first: usize,
    pub last: usize,
    pub signal: Signal,
}

/// The canonical order of a span list: by first move, then last move,
/// then signal - the order the dump reader gives back.
pub fn canonical(spans: &mut [SignalSpan]) {
    spans.sort();
}

/// Does every span hold a legal signal, cover at least one move, lie
/// inside one lit `(on, off)` range, and keep off every other span of
/// the same signal?
#[must_use]
pub fn spans_sane(spans: &[SignalSpan], lit: &[(usize, usize)]) -> bool {
    spans.iter().enumerate().all(|(i, s)| {
        s.signal.is_ok()
            && s.first <= s.last
            && lit.iter().any(|&(on, off)| on <= s.first && s.last <= off)
            && !spans[..i].iter().any(|o| o.signal == s.signal && o.first <= s.last && s.first <= o.last)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signal_records_round_trip_and_refuse_bad_names() {
        for s in [Signal::ThcLock, Signal::Named("MARK_1".into())] {
            assert_eq!(Signal::parse(&s.start_line()[2..]).unwrap(), Some((s.clone(), true)));
            assert_eq!(Signal::parse(&s.end_line()[2..]).unwrap(), Some((s.clone(), false)));
        }
        assert!(Signal::parse("SIGNAL ON THC").is_err());
        assert!(Signal::parse("SIGNAL ON mark").is_err());
        assert!(Signal::parse("THC LOCK").is_err());
        assert_eq!(Signal::parse("TORCH ON C0 OUTER").unwrap(), None);
    }

    #[test]
    fn spans_must_sit_inside_a_torch_and_not_overlap_their_own_kind() {
        let sp = |first, last, s: Signal| SignalSpan { first, last, signal: s };
        let lit = [(1, 5), (8, 9)];
        assert!(spans_sane(&[sp(1, 2, Signal::ThcLock), sp(4, 5, Signal::ThcLock), sp(2, 4, Signal::Named("A".into()))], &lit));
        assert!(!spans_sane(&[sp(4, 8, Signal::ThcLock)], &lit), "crosses a rapid gap");
        assert!(!spans_sane(&[sp(1, 3, Signal::ThcLock), sp(3, 4, Signal::ThcLock)], &lit), "overlap");
        assert!(!spans_sane(&[sp(3, 2, Signal::ThcLock)], &lit), "empty");
    }

    #[test]
    fn signal_spans_round_trip_through_the_dump() {
        use crate::cl::text::{from_text, to_text};
        use crate::cl::{ContourRole, Move, MoveKind, PlasmaCut, Toolpath, TorchSpan};
        use crate::geometry::Point3;
        let p = |x: f64, z: f64| Point3::new(x, 0.0, z);
        let moves = vec![
            Move::new(MoveKind::Rapid, p(0.0, 5.0), p(0.0, 1.0), None),
            Move::new(MoveKind::Feed, p(0.0, 1.0), p(1.0, 1.0), Some(1000.0)),
            Move::new(MoveKind::Feed, p(1.0, 1.0), p(2.0, 1.0), Some(500.0)),
            Move::new(MoveKind::Feed, p(2.0, 1.0), p(3.0, 1.0), Some(1000.0)),
            Move::new(MoveKind::Rapid, p(3.0, 1.0), p(3.0, 5.0), None),
        ];
        let mut t = Toolpath::new(moves);
        let mut signals = vec![
            SignalSpan { first: 2, last: 3, signal: Signal::ThcLock },
            SignalSpan { first: 1, last: 3, signal: Signal::Named("MARK".into()) },
        ];
        canonical(&mut signals);
        t.plasma = Some(PlasmaCut {
            kerf: 1.5,
            torches: vec![TorchSpan { contour: 0, role: ContourRole::Open, parent: None, on: 1, off: 3, small: None, tabbed: false }],
            signals,
            ..PlasmaCut::default()
        });
        let text = to_text(&t).unwrap();
        assert!(text.contains("; SIGNAL ON MARK\nFeed"), "{text}");
        assert!(text.contains("; THC ON\n; SIGNAL OFF MARK\n; TORCH OFF C0"), "{text}");
        let back = from_text(&text).unwrap();
        assert_eq!(back.plasma, t.plasma);
        let bad = text.replace("; THC ON\n", "");
        assert!(from_text(&bad).is_err(), "an unclosed THC lock is refused");
    }
}
