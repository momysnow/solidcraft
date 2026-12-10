//! Mark records (#4587): the points a sheet path marks without cutting
//! (a centre punch at a hole centre), how long each mark lasts, and
//! which head makes it.
//!
//! Provenance: our own model, specced from public sheet-cutting
//! practice: the SheetCam TNG manual (behaviour only: a plasma drilling
//! operation dimples the centres of small circles for a later drill,
//! and a plate marker rides at a fixed offset from the torch). No
//! vendor CAM output was read.
//!
//! The moves stay the truth: a mark stands at the END of a rapid, and
//! that end is the point the mark is made at, in part coordinates. A
//! path that marks with the machine's marking head says only `HEAD`;
//! the head's offset and its codes are the machine file's, read at
//! post time, so a path can never carry a stale offset.

use super::moves::{Move, MoveKind};

/// The longest mark, seconds. A mark is a short fire: a longer one is
/// a pierce, and a stationary arc burns through the plate.
pub const MAX_MARK_DWELL: f64 = 60.0;

/// The marks of a path: how long each lasts (seconds), whether the
/// machine's marking head makes them (`false` = the torch itself, a
/// short timed fire), and the moves they follow - `at[k]` is the index
/// of the rapid whose end is mark `k`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MarkSet {
    pub dwell: f64,
    pub head: bool,
    pub at: Vec<usize>,
}

impl MarkSet {
    /// Is the dwell a statable time (at least one millisecond, at most
    /// [`MAX_MARK_DWELL`]), and does every mark follow a rapid of these
    /// moves, in increasing order?
    #[must_use]
    pub fn is_sane(&self, moves: &[Move]) -> bool {
        if !dwell_ok(self.dwell) {
            return false;
        }
        let mut next = 0usize;
        for &i in &self.at {
            if i < next || moves.get(i).is_none_or(|m| m.kind != MoveKind::Rapid) {
                return false;
            }
            next = i + 1;
        }
        true
    }

    /// The words this set adds to the `; PLASMA` header: `MARK<ms>`,
    /// then `HEAD` when the marking head makes the marks.
    #[must_use]
    pub fn header_words(&self) -> String {
        let mut s = format!(" MARK{}", (self.dwell * 1000.0).round() as i64);
        if self.head {
            s.push_str(" HEAD");
        }
        s
    }
}

/// A dwell the header can state: finite, one millisecond or more, and
/// no longer than [`MAX_MARK_DWELL`].
#[must_use]
pub fn dwell_ok(dwell: f64) -> bool {
    dwell.is_finite() && (dwell * 1000.0).round() >= 1.0 && dwell <= MAX_MARK_DWELL
}

/// The `; MARK` line that follows a marked rapid (no newline).
pub const MARK_LINE: &str = "; MARK";

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Point3;

    fn rapid(x: f64) -> Move {
        Move::new(MoveKind::Rapid, Point3::new(x - 1.0, 0.0, 5.0), Point3::new(x, 0.0, 5.0), None)
    }

    #[test]
    fn a_mark_follows_a_rapid_in_order() {
        let moves = vec![rapid(1.0), rapid(2.0)];
        let set = MarkSet { dwell: 0.5, head: true, at: vec![0, 1] };
        assert!(set.is_sane(&moves));
        assert_eq!(set.header_words(), " MARK500 HEAD");
        assert!(!MarkSet { at: vec![1, 0], ..set.clone() }.is_sane(&moves), "out of order");
        assert!(!MarkSet { at: vec![0, 0], ..set.clone() }.is_sane(&moves), "one rapid, two marks");
        assert!(!MarkSet { at: vec![2], ..set.clone() }.is_sane(&moves), "past the moves");
        let feed = Move::new(MoveKind::Feed, Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0), Some(100.0));
        assert!(!MarkSet { at: vec![0], ..set }.is_sane(&[feed]), "a mark after a feed");
    }

    #[test]
    fn a_mark_comment_with_words_is_refused_at_its_line() {
        let path = "; PLASMA KERF1500 MARK250\nSTART 0 0 5\nRapid 1 0 5\n; MARK\nRapid 2 0 5\n; MARK";
        let with_comment = path.replace("; MARK\n", "; MARKER note\n; MARK\n");
        let read = super::super::text::from_text(&with_comment).expect("a path with two marks");
        assert_eq!(read.plasma.expect("plasma header").marks.expect("marks").at, [0, 1]);

        for words in ["3", "extra"] {
            let bad = path.replacen("; MARK", &format!("; MARK {words}"), 1);
            let err = super::super::text::from_text(&bad).unwrap_err();
            assert_eq!(err.line, 4);
            assert_eq!(err.why, "MARK takes no words");
        }
    }

    #[test]
    fn a_cached_mark_with_an_invalid_dwell_is_unsane() {
        let moves = [rapid(1.0)];
        let set = MarkSet { dwell: 0.25, head: false, at: vec![0] };
        assert!(set.is_sane(&moves));
        for dwell in [0.0, f64::NAN, MAX_MARK_DWELL + 0.001] {
            assert!(!MarkSet { dwell, ..set.clone() }.is_sane(&moves), "dwell {dwell}");
        }
    }

    #[test]
    fn a_head_in_the_plasma_header_needs_a_mark_dwell() {
        let read = super::super::torch::parse_header("KERF1500 HEAD MARK250").expect("header with mark dwell");
        assert_eq!(read.marks, Some(MarkSet { dwell: 0.25, head: true, at: vec![] }));
        assert_eq!(
            super::super::torch::parse_header("KERF1500 HEAD").unwrap_err(),
            "PLASMA HEAD needs MARK<ms>"
        );
    }

    #[test]
    fn a_dwell_that_is_not_a_short_fire_is_refused() {
        for bad in [0.0, -1.0, 0.0004, f64::NAN, f64::INFINITY, MAX_MARK_DWELL + 0.001] {
            assert!(!dwell_ok(bad), "{bad}");
        }
        assert!(dwell_ok(0.001) && dwell_ok(MAX_MARK_DWELL));
    }
}
