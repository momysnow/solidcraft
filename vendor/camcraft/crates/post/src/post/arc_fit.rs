//! The written arc centre (issue #4656: #4353, #4517): one rule, in the
//! prelude every post script sees, for the centre words of a centre-format
//! arc that are increments from the start point (I J K).
//!
//! Provenance: original. RS-274 / ISO 6983 circular interpolation in
//! centre format: the control adds the increment words to the current
//! position (the start as the program wrote it), then compares the start
//! radius with the end radius and stops above a limit (the published
//! LinuxCNC G-code reference, "G2, G3 Arc Move", and the PathPilot and
//! wire ISO programming manuals named in the issues; behaviour only).
//!
//! The rule (decision `docs/decisions/4656-arc-centre-written-start.md`):
//! - each increment is the centre minus the WRITTEN start, rounded once
//!   as the script writes it. An increment from the unrounded start puts
//!   the control's centre off by the start's own rounding;
//! - the two radii are then read from the written words, as the control
//!   reads them. Inside the limit, those words are the block. A written
//!   radius of zero (under half a step) is never inside it;
//! - outside it, the centre moves by whole output steps (two at most on
//!   each axis) to the nearest written centre that is inside the limit;
//! - no such centre: the fit is not ok, and the script refuses the arc
//!   by name. It never writes a block that stops the control.

/// Appended to [`super::js::PRELUDE`]: plain JS, no host calls. It uses
/// `_arcNum` and `_arcWordNum` of [`super::arc_guard::ARC_GUARD_JS`].
pub const ARC_FIT_JS: &str = r#"
// #4656 (arc_fit.rs): the I J K increments of an arc, fitted to the words
// as written. `a` is an arcShapeOf() shape. `o` states the script's words:
//   word(axis, value)  the text of a position word (as for arcFate);
//   fmt(mm)            the text of an increment's number;
//   rel(axis, value)   the value's origin-relative millimetres;
//   unit               millimetres in one program unit (25.4 in inch);
//   step               the increment's output step, in program units;
//   tol                the control's radius limit, in program units;
//   scale(axis)        optional: the position word's scale (a lathe's
//                      diameter X is 2).
// Returns null when the shape states no in-plane centre (the script's own
// code handles it). Else { ok, gap, text: {axis: number text}, inc }:
// `text` has the two in-plane axes, `gap` is the radius difference of the
// written words (program units), and `inc(axis, delta)` is the arcFate
// `inc` of exactly these words.
function arcCentreFit(a, o) {
  var ax = a.plane === "XZ" ? ["Z", "X"] : (a.plane === "YZ" ? ["Y", "Z"] : ["X", "Y"]);
  var u = ax[0], v = ax[1], s = a.start, e = a.end, c = a.center;
  if (!_arcNum(s[u]) || !_arcNum(s[v]) || !_arcNum(e[u]) || !_arcNum(e[v]) || !_arcNum(c[u]) || !_arcNum(c[v])) return null;
  function scale(k) { return typeof o.scale === "function" ? o.scale(k) : 1; }
  function at(k, p) { return _arcWordNum(o.word(k, p)) / scale(k); }  // a written position, program units
  function snap(n) { return _arcWordNum(o.fmt(n * o.unit)); }         // onto the increment's own lattice
  var su = at(u, s[u]), sv = at(v, s[v]), eu = at(u, e[u]), ev = at(v, e[v]);
  // The increment from the written start, rounded once.
  var nu = snap(o.rel(u, c[u]) / o.unit - su), nv = snap(o.rel(v, c[v]) / o.unit - sv);
  if (!isFinite(su) || !isFinite(sv) || !isFinite(eu) || !isFinite(ev) || !isFinite(nu) || !isFinite(nv)) return null;
  // A written radius under half an output step is zero: the centre is on
  // the start or the end, and the words state no arc (PR #4850 review). No
  // gap can make such words a block.
  var zero = o.step * 0.5;
  function gap(iu, iv) {
    var du = eu - su - iu, dv = ev - sv - iv;
    var rs = Math.sqrt(iu * iu + iv * iv), re = Math.sqrt(du * du + dv * dv);
    if (!(rs >= zero) || !(re >= zero)) return Infinity;
    return Math.abs(rs - re);
  }
  // A hair inside the limit: float noise never puts a written arc outside it.
  var lim = o.tol * 0.999;
  var best = { iu: nu, iv: nv, g: gap(nu, nv), d: 0 };
  if (best.g > lim) {
    for (var ju = -2; ju <= 2; ju++) {
      for (var jv = -2; jv <= 2; jv++) {
        var iu = snap(nu + ju * o.step), iv = snap(nv + jv * o.step);
        var g = gap(iu, iv), d = ju * ju + jv * jv;
        // Inside the limit beats outside; inside, the least move of the
        // centre wins, then the least gap. Outside, the least gap wins.
        var inB = best.g <= lim, inC = g <= lim;
        var better = inC !== inB ? inC : (inC ? (d < best.d || (d === best.d && g < best.g)) : g < best.g);
        if (isFinite(g) && better) best = { iu: iu, iv: iv, g: g, d: d };
      }
    }
  }
  var num = {}, text = {};
  num[u] = best.iu; num[v] = best.iv;
  text[u] = o.fmt(best.iu * o.unit); text[v] = o.fmt(best.iv * o.unit);
  return {
    ok: best.g <= lim, gap: best.g, text: text,
    inc: function (k, d) { return _arcNum(num[k]) ? num[k] * scale(k) : _arcWordNum(o.fmt(d)) * scale(k); }
  };
}
"#;
