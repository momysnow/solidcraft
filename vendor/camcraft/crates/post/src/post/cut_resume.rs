//! The cut sequence and partial program law of the sheet posts (issue
//! #4589): one rule, in the prelude every post script sees, for a plasma
//! or waterjet post that numbers its cuts and posts a program again
//! after a failed cut.
//!
//! Provenance: original. General sheet-cutting restart practice, as the
//! public SheetCam TNG manual and the public LinuxCNC QtPlasmaC
//! documentation describe it (behaviour only): a program is cut contour
//! by contour, a restart begins at a pierce point with the modal state
//! stated again, and an inner contour is cut before the contour that
//! frees its piece. The decision is
//! `docs/decisions/4589-sheet-cut-recovery.md`.
//!
//! The helper keeps the law only. The marker text, the pierce words and
//! the preamble are each dialect's own, in its post script.
//!
//! The law:
//! - a cut is one torch or jet span. Its number counts from 1 through
//!   the whole program, in the order of the stream, so it stays unique
//!   when a program has more than one operation;
//! - option `resumeFrom` (a whole number from 1) skips each cut before
//!   that number: the cuts the machine did before the failure;
//! - option `skipCuts` (numbers and ranges, `2,5-7`) skips the cuts it
//!   names;
//! - a cut that `skipCuts` names, while the contour that encloses it is
//!   still cut, is refused unless option `confirmSkips` is true: if the
//!   skipped cut is not cut through, it cannot be cut after its piece is
//!   free. A record that states its parent contour is judged by it. A
//!   record that states none is judged by role: a skipped inner contour
//!   and a later outer contour of the same operation;
//! - a number outside the program, a malformed option and a program
//!   that would cut nothing are refused by name.
//!
//! The use, from a post script:
//! - `var st = cutResumeNew(postOptions);` in `onOpen`. Each text in
//!   `st.errors` is a refusal. A non-empty `cutResumeHeader(st)` is the
//!   note that marks the program partial.
//! - each torch-on or jet-on: `c = cutResumeNext(st, contour, role,
//!   parent)`. `c.seq` is the cut number, `c.skip` says to write none of
//!   the span, a non-empty `c.error` is the refusal.
//! - `cutResumeAhead(st)` says that the next cut is skipped (a post
//!   that writes the rapid to a pierce point before the span asks it).
//! - the section's end: `cutResumeSection(st)` (contour ids are per
//!   operation).
//! - `onClose`: each text of `cutResumeEnd(st)` is a refusal.

/// Appended to [`super::js::PRELUDE`]: plain JS, no host calls.
pub const CUT_RESUME_JS: &str = r#"
// #4589 (cut_resume.rs): cut numbers and the partial program law.
function _cutListed(st, n) {
  for (var i = 0; i < st.ranges.length; i++) {
    if (n >= st.ranges[i][0] && n <= st.ranges[i][1]) return true;
  }
  return false;
}
function _cutCount(n) { return n === 1 ? "1 cut" : n + " cuts"; }
function cutResumeNew(options) {
  var o = options || {};
  var st = { from: 1, ranges: [], confirm: o.confirmSkips === true, errors: [], seq: 0, kept: 0, held: [] };
  var rf = o.resumeFrom;
  if (rf !== undefined && rf !== null) {
    if (typeof rf === "number" && rf >= 1 && Math.floor(rf) === rf) st.from = rf;
    else st.errors.push("the resumeFrom option is " + rf + " - a cut number is a whole number from 1");
  }
  var text = o.skipCuts === undefined || o.skipCuts === null ? "" : String(o.skipCuts).trim();
  var parts = text === "" ? [] : text.split(/[\s,]+/);
  for (var i = 0; i < parts.length; i++) {
    var m = /^(\d{1,7})(?:-(\d{1,7}))?$/.exec(parts[i]);
    var a = m ? parseInt(m[1], 10) : 0;
    var b = m && m[2] !== undefined ? parseInt(m[2], 10) : a;
    if (!m || a < 1 || b < a) {
      st.errors.push("the skipCuts option is " + JSON.stringify(text) + " - write cut numbers and ranges, for example 2,5-7");
      st.ranges = [];
      break;
    }
    st.ranges.push([a, b]);
  }
  return st;
}
function cutResumeHeader(st) {
  var said = [];
  if (st.from > 1) said.push("RESUMES AT CUT " + st.from);
  if (st.ranges.length > 0) {
    var r = [];
    for (var i = 0; i < st.ranges.length; i++) {
      r.push(st.ranges[i][0] === st.ranges[i][1] ? String(st.ranges[i][0]) : st.ranges[i][0] + "-" + st.ranges[i][1]);
    }
    said.push("SKIPS CUTS " + r.join(","));
  }
  return said.length > 0 ? "PARTIAL PROGRAM - " + said.join(" - ") : "";
}
function cutResumeAhead(st) { return st.seq + 1 < st.from || _cutListed(st, st.seq + 1); }
function cutResumeNext(st, contour, role, parent) {
  st.seq += 1;
  var n = st.seq, listed = _cutListed(st, n), skip = n < st.from || listed, error = "";
  var word = String(role || "").toLowerCase();
  var said = "C" + contour + (word ? " " + word : "");
  var nested = typeof parent === "number" && isFinite(parent);
  if (skip) {
    if (listed && !st.confirm) st.held.push({ n: n, said: said, role: word, nested: nested, parent: parent });
    return { seq: n, skip: true, error: "" };
  }
  st.kept += 1;
  for (var i = 0; i < st.held.length && !error; i++) {
    var h = st.held[i];
    if (h.nested ? h.parent !== contour : !(h.role === "inner" && word === "outer")) continue;
    error = "cut " + h.n + " (" + h.said + ") is skipped, but cut " + n + " (" + said + ")" +
      (h.nested ? ", which encloses it," : "") + " is still cut - if cut " + h.n +
      " is not cut through, it cannot be cut after cut " + n +
      " frees its piece; set the confirmSkips option to state that each skipped cut is cut through";
  }
  return { seq: n, skip: false, error: error };
}
function cutResumeSection(st) { st.held = []; }
function cutResumeEnd(st) {
  var e = [], total = st.seq;
  if (st.from > 1 && st.from > total) {
    e.push("the resumeFrom option is " + st.from + ", but the program has " + _cutCount(total) + " - no cut is left to resume at");
  }
  for (var i = 0; i < st.ranges.length; i++) {
    if (st.ranges[i][1] > total) {
      e.push("the skipCuts option names cut " + st.ranges[i][1] + ", but the program has " + _cutCount(total));
      break;
    }
  }
  if (e.length === 0 && total > 0 && st.kept === 0) e.push("each cut is skipped - the program would cut nothing");
  return e;
}
"#;
