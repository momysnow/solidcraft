//! Automatic holding tabs (#4585): a count of tabs, or a tab each
//! spacing, spread evenly by arc length around one closed contour. The
//! first tab's ideal place is the middle of the ring's longest segment;
//! each tab then slides inside its own share of the ring until its gap
//! stands clear of every sharp corner of the part contour (half a gap
//! and one kerf width, in a straight line) and of every manual tab. A
//! tab that finds no such place is refused by name; it is never laid on
//! a corner. A spacing is a bound, not a pitch: after the slide no
//! stretch of cut between two gaps is longer than the spacing. Where a
//! slide makes one longer, one more tab is laid, up to the tab limit.
//!
//! Provenance: the behaviour of automatic tabs in the SheetCam TNG and
//! LightBurn manuals (count or spacing, behaviour only) over plain
//! arc-length geometry ([`super::arclen`]). The corner test is the turn
//! angle at a vertex of the part contour. Our own code.

use crate::geo2d::Point2;
use crate::machining2d::GenError;

use super::arclen::ArcRing;
use super::ring::{dist, longest_mid};
use super::tabs::{AutoTabs, Gap, MAX_TABS, MIN_RUN};
use super::Voice;

/// A vertex of the part contour that turns the cut by this many degrees
/// or more is a sharp corner: no automatic tab lies on it. A curve drawn
/// as chords turns less than this at each vertex.
pub const SHARP_TURN_DEG: f64 = 30.0;
/// The most places one tab tries inside its share of the ring.
const MAX_TRIES: f64 = 20_000.0;

/// The sharp corners of the closed part contour `pts`.
#[must_use]
pub fn sharp_corners(pts: &[Point2]) -> Vec<Point2> {
    let n = pts.len();
    let mut out = Vec::new();
    for i in 0..n {
        let (p, v, q) = (pts[(i + n - 1) % n], pts[i], pts[(i + 1) % n]);
        let (a, b) = (Point2::new(v.x - p.x, v.y - p.y), Point2::new(q.x - v.x, q.y - v.y));
        let (la, lb) = (a.x.hypot(a.y), b.x.hypot(b.y));
        if la <= 1e-9 || lb <= 1e-9 {
            continue;
        }
        let cos = ((a.x * b.x + a.y * b.y) / (la * lb)).clamp(-1.0, 1.0);
        if cos.acos().to_degrees() >= SHARP_TURN_DEG {
            out.push(v);
        }
    }
    out
}

/// Lay the automatic tabs `ask` around `ring` (the kerf ring of the part
/// contour `edge`, both counter-clockwise). `manual` is the gaps already
/// laid on this ring, `h` half a gap and `r` the kerf radius.
pub(super) fn place(
    ask: AutoTabs,
    ring: &[Point2],
    edge: &[Point2],
    manual: &[Gap],
    (h, r): (f64, f64),
    label: &str,
    v: Voice,
) -> Result<Vec<Gap>, GenError> {
    let a = ArcRing::new(ring);
    let len = a.len;
    if ring.len() < 3 || !(len.is_finite() && len > 0.0) {
        return Err(v.invalid(format!("{label} has no length - automatic tabs have nothing to lie on")));
    }
    let (n, bound) = match ask {
        AutoTabs::Count(n) => (n, None),
        AutoTabs::Spacing(s) => {
            let n = (len / s).ceil().max(1.0);
            if !(n.is_finite() && n <= f64::from(MAX_TABS)) {
                return Err(v.invalid(format!(
                    "{label}: a tab each {s:.3} mm is more than {MAX_TABS} tabs on its {len:.3} mm cut - widen the spacing"
                )));
            }
            (n as u32, Some(s))
        }
    };
    let Some(s) = bound else {
        return spread(n, &a, ring, edge, manual, (h, r), label, v);
    };
    // #4585 review: the slide off a corner can stretch the cut between
    // two gaps past the spacing. Lay one more tab until none is longer.
    let mut n = n;
    loop {
        let out = spread(n, &a, ring, edge, manual, (h, r), label, v)?;
        let longest = longest_stretch(&out, manual, len);
        if longest <= s + 1e-9 {
            return Ok(out);
        }
        if n >= MAX_TABS {
            return Err(v.invalid(format!(
                "{label}: no {MAX_TABS} tabs or fewer keep each stretch of cut within the {s:.3} mm spacing clear of the sharp corners (the longest is {longest:.3} mm) - widen the spacing, or place its tabs by hand"
            )));
        }
        n += 1;
    }
}

/// The longest stretch of cut (mm along the ring of length `len`)
/// between two consecutive gaps of `auto` and `manual`, gap edge to gap
/// edge. One gap leaves the whole ring less its width.
#[must_use]
pub(super) fn longest_stretch(auto: &[Gap], manual: &[Gap], len: f64) -> f64 {
    let mut at: Vec<(f64, f64)> =
        auto.iter().chain(manual).map(|g| (((g.lo + g.hi) * 0.5).rem_euclid(len), g.half)).collect();
    at.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut longest: f64 = 0.0;
    for (i, &(c, half)) in at.iter().enumerate() {
        let (c2, half2) = at[(i + 1) % at.len()];
        let mut d = (c2 - c).rem_euclid(len);
        if d <= 1e-12 {
            d = len;
        }
        longest = longest.max(d - half - half2);
    }
    longest
}

/// Spread `n` automatic tabs evenly around `ring`, each slid inside its
/// own share clear of the corners and the manual tabs.
#[allow(clippy::too_many_arguments)]
fn spread(
    n: u32,
    a: &ArcRing,
    ring: &[Point2],
    edge: &[Point2],
    manual: &[Gap],
    (h, r): (f64, f64),
    label: &str,
    v: Voice,
) -> Result<Vec<Gap>, GenError> {
    let len = a.len;
    let pitch = len / f64::from(n.max(1));
    // Each tab keeps to its own share of the ring, so two automatic tabs
    // never meet; `slack` is how far it may slide from its ideal place.
    let slack = pitch * 0.5 - h - MIN_RUN;
    if slack < 0.0 {
        return Err(v.invalid(format!(
            "{label}: {n} automatic tab(s) with a gap of {:.3} mm each leave no cut on its {len:.3} mm - ask for fewer or narrower tabs",
            2.0 * h
        )));
    }
    // What a gap must stand clear of. A sharp corner: the gap's middle
    // stays half a gap and one kerf width from the corner itself, in a
    // straight line. A manual tab: by arc length, (middle, half width).
    let corners = sharp_corners(edge);
    let keep: Vec<(f64, f64)> = manual.iter().map(|g| ((g.lo + g.hi) * 0.5, g.half + MIN_RUN)).collect();
    let blocked = |c: f64| {
        let mid = a.at(c);
        corners.iter().any(|q| dist(mid, *q) < h + 2.0 * r)
            || keep.iter().any(|&(at, half)| {
                let d = (c - at).rem_euclid(len);
                d.min(len - d) < h + half
            })
    };
    let (seg, mid) = longest_mid(ring);
    let c0 = a.cum.get(seg).copied().unwrap_or(0.0) + ring.get(seg).map_or(0.0, |q| dist(*q, mid));
    let step = (h * 0.25).max(0.01).max(slack / MAX_TRIES);
    let mut out = Vec::with_capacity(n as usize);
    for i in 0..n {
        let ideal = c0 + f64::from(i) * pitch;
        let mut found = None;
        let mut d = 0.0;
        while d <= slack {
            if let Some(c) = [ideal + d, ideal - d].into_iter().find(|c| !blocked(*c)) {
                found = Some(c);
                break;
            }
            d += step;
        }
        let Some(c) = found else {
            return Err(v.invalid(format!(
                "{label}: automatic tab {} finds no place clear of the sharp corners and the manual tabs inside its {pitch:.3} mm share of the cut - ask for fewer or narrower tabs, or turn the automatic tabs off for this contour with a tab override and place its tabs by hand",
                i + 1
            )));
        };
        let c = c.rem_euclid(len);
        out.push(Gap { no: i as usize + 1, auto: true, lo: c - h, hi: c + h, mid: a.at(c), half: h });
    }
    Ok(out)
}
