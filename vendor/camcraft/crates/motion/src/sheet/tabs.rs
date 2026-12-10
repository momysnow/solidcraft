//! Holding tabs of a 2D sheet cut (#1883, shared by #4585): short uncut
//! gaps in a closed contour's cut that hold the part in the sheet. A
//! manual tab is laid on the kerf ring nearest its stated position; an
//! automatic tab is laid by count or by spacing around a contour
//! ([`super::tabs_auto`]). Each is a gap of its width plus the kerf; the
//! ring between gaps is cut as open stretches, each pierced and led in
//! on its own. Plasma, laser and waterjet hold their parts with it.
//!
//! Provenance: general sheet-cutting practice (tabs or micro-joints
//! hold a part in the skeleton; the SheetCam and LightBurn manuals for
//! the behaviour of automatic and manual tabs, behaviour only) over
//! plain arc-length geometry on the ring ([`super::arclen`]). Moved out
//! of `waterjet::tabs` without change of behaviour. Our own code.

use crate::cl::{MoveKind, Toolpath};
use crate::geo2d::Point2;
use crate::machining2d::GenError;

use super::arclen::ArcRing;
use super::laws::pt_seg;
use super::nest::Contour;
use super::ring::{dist, nearest, unit};
use super::tabs_auto;
use super::Voice;

/// The most tabs one operation lays, manual and automatic together.
pub const MAX_TABS: u32 = 256;
/// The shortest stretch (mm) of cut between two tabs.
pub(super) const MIN_RUN: f64 = 1e-3;

/// Automatic tabs around one closed contour: a fixed count, or as many
/// as keep the tabs no farther apart than a spacing (mm along the cut).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AutoTabs {
    Count(u32),
    Spacing(f64),
}

/// One contour's own automatic tabs: the closed contour nearest `near`
/// takes `auto` in place of the operation's (`None`: no automatic tabs
/// on that contour).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TabOverride {
    pub near: Point2,
    pub auto: Option<AutoTabs>,
}

/// Tabs left as uncut gaps: how wide (mm, along the part edge), one
/// position per manual tab near a closed contour (world XY, `count` of
/// them), the automatic tabs of every outer contour, and the contours
/// that take their own. `suppress` (#5169) names automatic tabs to leave
/// out, each by a world XY near the tab's middle.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SheetTabs {
    pub count: u32,
    pub width: f64,
    pub at: Vec<Point2>,
    pub auto: Option<AutoTabs>,
    pub overrides: Vec<TabOverride>,
    pub suppress: Vec<Point2>,
}

impl SheetTabs {
    /// Does any contour ask for automatic tabs?
    #[must_use]
    pub fn automatic(&self) -> bool {
        self.auto.is_some() || self.overrides.iter().any(|o| o.auto.is_some())
    }

    /// The door: count, width, positions and the automatic numbers, by
    /// name.
    pub fn door(&self, v: Voice) -> Result<(), GenError> {
        if self.count > MAX_TABS || (self.count == 0 && !self.automatic()) {
            return Err(v.invalid(format!(
                "the tab count must be 1 to {MAX_TABS} (it states {}) - for no tabs, turn tabs off; for automatic tabs, state a count or a spacing",
                self.count
            )));
        }
        if !(self.width.is_finite() && self.width > 0.0) {
            return Err(v.invalid(format!("the tab width must be a positive number of mm (it states {})", self.width)));
        }
        if self.at.len() != self.count as usize {
            return Err(v.invalid(format!(
                "the tab count is {} but {} tab position(s) are stated - each tab needs exactly one position",
                self.count,
                self.at.len()
            )));
        }
        if self.at.iter().any(|p| !(p.x.is_finite() && p.y.is_finite())) {
            return Err(v.invalid("a tab position is not a finite point".into()));
        }
        if self.overrides.iter().any(|o| !(o.near.x.is_finite() && o.near.y.is_finite())) {
            return Err(v.invalid("a tab override's position is not a finite point".into()));
        }
        if self.suppress.iter().any(|p| !(p.x.is_finite() && p.y.is_finite())) {
            return Err(v.invalid("a suppressed tab's position is not a finite point".into()));
        }
        if self.suppress.len() > MAX_TABS as usize {
            return Err(v.invalid(format!("{} tabs are suppressed, more than {MAX_TABS}", self.suppress.len())));
        }
        if !self.suppress.is_empty() && !self.automatic() {
            return Err(v.invalid(
                "a tab is suppressed but no contour asks for automatic tabs - only an automatic tab can be suppressed".into(),
            ));
        }
        for a in self.auto.iter().chain(self.overrides.iter().filter_map(|o| o.auto.as_ref())) {
            match *a {
                AutoTabs::Count(n) if n == 0 || n > MAX_TABS => {
                    return Err(v.invalid(format!(
                        "the automatic tab count must be 1 to {MAX_TABS} for a contour (it states {n}) - for no automatic tabs, turn them off"
                    )));
                }
                AutoTabs::Spacing(s) if !(s.is_finite() && s > 0.0) => {
                    return Err(v.invalid(format!("the automatic tab spacing must be a positive number of mm (it states {s})")));
                }
                _ => {}
            }
        }
        Ok(())
    }
}

/// One tab's gap on a ring, by arc length on the counter-clockwise ring
/// (`lo < hi`, `lo` may be negative or `hi` past the length: wrapped).
#[derive(Clone, Copy, Debug)]
pub struct Gap {
    /// The tab's number: among the manual tabs, or - `auto` - among the
    /// automatic tabs of its contour.
    pub no: usize,
    pub auto: bool,
    pub lo: f64,
    pub hi: f64,
    /// The gap's middle on the ring (the cover law's exemption centre).
    pub mid: Point2,
    /// Half the gap: half the width plus the kerf radius.
    pub half: f64,
}

impl Gap {
    /// The tab's name in a refusal.
    #[must_use]
    pub fn name(&self) -> String {
        if self.auto { format!("automatic tab {}", self.no) } else { format!("tab {}", self.no) }
    }
}

/// The closed ring nearest `at`: its contour, the segment and the foot
/// on it, and how far `at` stands from it.
fn nearest_ring(rings: &[Option<Vec<Point2>>], at: Point2) -> Option<(usize, usize, Point2, f64)> {
    rings
        .iter()
        .enumerate()
        .filter_map(|(k, ring)| ring.as_ref().filter(|g| g.len() >= 3).map(|g| (k, nearest(g, at))))
        .map(|(k, (seg, foot))| (k, seg, foot, dist(at, foot)))
        .min_by(|a, b| a.3.total_cmp(&b.3))
}

/// Lay every tab. `cs[k]` is contour `k`, `rings[k]` its kerf ring
/// (counter-clockwise), `None` for an open run; `label(k)` names it in
/// a refusal. A manual tab lies on the ring nearest it. The automatic
/// tabs go around each outer contour, or around the contour an override
/// names, clear of the sharp corners and of the manual tabs. Returns
/// the gaps per contour, sorted along the ring.
pub fn lay(
    t: &SheetTabs,
    cs: &[Contour],
    rings: &[Option<Vec<Point2>>],
    r: f64,
    label: &dyn Fn(usize) -> String,
    v: Voice,
) -> Result<Vec<Vec<Gap>>, GenError> {
    let mut out: Vec<Vec<Gap>> = vec![Vec::new(); rings.len()];
    let h = t.width * 0.5 + r;
    let reach = r + t.width + 1e-9;
    for (i, at) in t.at.iter().enumerate() {
        let no = i + 1;
        let Some((k, seg, foot, off)) = nearest_ring(rings, *at) else {
            return Err(v.invalid(format!("tab {no} has no closed contour to lie on - tabs hold closed contours only")));
        };
        if !(off.is_finite() && off <= reach) {
            return Err(v.invalid(format!(
                "tab {no} at X{:.3} Y{:.3} stands {off:.3} mm from the nearest cut - place it on a contour's edge",
                at.x, at.y
            )));
        }
        let Some(ring) = rings.get(k).and_then(Option::as_ref) else { continue };
        let a = ArcRing::new(ring);
        let c = a.cum.get(seg).copied().unwrap_or(0.0) + dist(ring[seg], foot);
        out[k].push(Gap { no, auto: false, lo: c - h, hi: c + h, mid: foot, half: h });
    }
    // Which contour asks for automatic tabs: each outer contour takes
    // the operation's, a contour an override names takes its own.
    let mut asks: Vec<Option<AutoTabs>> = (0..rings.len())
        .map(|k| t.auto.filter(|_| rings[k].is_some() && cs.get(k).is_some_and(|c| c.role == crate::cl::ContourRole::Outer)))
        .collect();
    let mut named: Vec<Option<usize>> = vec![None; rings.len()];
    for (i, o) in t.overrides.iter().enumerate() {
        let no = i + 1;
        let Some((k, _, _, off)) = nearest_ring(rings, o.near) else {
            return Err(v.invalid(format!("tab override {no} has no closed contour to name - tabs hold closed contours only")));
        };
        if !(off.is_finite() && off <= reach) {
            return Err(v.invalid(format!(
                "tab override {no} at X{:.3} Y{:.3} stands {off:.3} mm from the nearest cut - place it on a contour's edge",
                o.near.x, o.near.y
            )));
        }
        if let Some(first) = named[k] {
            return Err(v.invalid(format!("tab overrides {first} and {no} name the same contour ({}) - keep one of them", label(k))));
        }
        named[k] = Some(no);
        asks[k] = o.auto;
    }
    for (k, ask) in asks.iter().enumerate() {
        let (Some(ask), Some(ring), Some(c)) = (ask, rings.get(k).and_then(Option::as_ref), cs.get(k)) else { continue };
        let laid = tabs_auto::place(*ask, ring, &c.pts, &out[k], (h, r), &label(k), v)?;
        out[k].extend(laid);
    }
    // The automatic tabs the user left out (#5169); the others keep the
    // places they were laid at.
    super::tabs_suppress::apply(&mut out, &t.suppress, reach, v)?;
    let all: usize = out.iter().map(Vec::len).sum();
    if all > MAX_TABS as usize {
        return Err(v.invalid(format!(
            "the cut lays {all} tabs in all, more than {MAX_TABS} - ask for fewer automatic tabs, or a wider spacing"
        )));
    }
    for (k, gaps) in out.iter_mut().enumerate() {
        if gaps.is_empty() {
            continue;
        }
        let Some(ring) = rings.get(k).and_then(Option::as_ref) else { continue };
        let len = ArcRing::new(ring).len;
        gaps.sort_by(|a, b| a.lo.total_cmp(&b.lo));
        let n = gaps.len();
        for i in 0..n {
            let (g, next) = (gaps[i], gaps[(i + 1) % n]);
            let next_lo = if i + 1 == n { next.lo + len } else { next.lo };
            if next_lo - g.hi < MIN_RUN {
                return Err(v.invalid(if n == 1 {
                    format!("{} leaves no contour to cut - its gap ({:.3} mm) takes the whole cut", g.name(), 2.0 * g.half)
                } else if g.auto || next.auto {
                    format!("{} and {} of {} overlap or leave no cut between them - spread them apart", g.name(), next.name(), label(k))
                } else {
                    format!("tabs {} and {} overlap or leave no cut between them - spread them apart", g.no.min(next.no), g.no.max(next.no))
                }));
            }
        }
    }
    Ok(out)
}

/// The stretches of a ring between its gaps, each as points in the
/// direction of travel (`ccw`: along the ring, else against it).
#[must_use]
pub fn stretches(ring: &[Point2], gaps: &[Gap], ccw: bool) -> Vec<Vec<Point2>> {
    let a = ArcRing::new(ring);
    let n = gaps.len();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let from = gaps[i].hi;
        let to = if i + 1 == n { gaps[0].lo + a.len } else { gaps[i + 1].lo };
        let mut pts = vec![a.at(from)];
        for q in a.walk(from, to) {
            if pts.last().is_none_or(|l| dist(*l, q) > 1e-9) {
                pts.push(q);
            }
        }
        if !ccw {
            pts.reverse();
        }
        if pts.len() >= 2 {
            out.push(pts);
        }
    }
    out
}

/// The part contour under one stretch: the points of the ring `pts`
/// (counter-clockwise) from the foot of the stretch's start to the foot
/// of its end, in the stretch's direction of travel (`ccw`: along the
/// ring). The path rules read a stretch's corners there.
#[must_use]
pub fn under(pts: &[Point2], run: &[Point2], ccw: bool) -> Vec<Point2> {
    let (Some(s), Some(e)) = (run.first(), run.last()) else { return Vec::new() };
    let a = ArcRing::new(pts);
    if pts.len() < 2 || !(a.len.is_finite() && a.len > 0.0) {
        return Vec::new();
    }
    let (from, end) = (a.nearest_on(0.0, a.len, *s), a.nearest_on(0.0, a.len, *e));
    let to = match (ccw, end > from) {
        (true, true) | (false, false) => end,
        (true, false) => end + a.len,
        (false, true) => end - a.len,
    };
    let mut out = vec![a.at(from)];
    out.extend(a.walk(from, to));
    out
}

/// Is `q` (a point of the part edge) under one of the gaps' bridges?
#[must_use]
pub fn bridged(gaps: &[Gap], q: Point2) -> bool {
    gaps.iter().any(|g| dist(g.mid, q) <= g.half)
}

/// How far (mm) from the part edge the bridge law walks out: past the
/// far kerf of the longest lead, straight or a quarter arc (whose far
/// point stands 4 / pi of its length off the ring), with slack.
#[must_use]
pub fn bridge_reach(kerf: f64, lead_in: f64, lead_out: f64) -> f64 {
    2.0 * kerf + lead_in.max(lead_out) * 4.0 / std::f64::consts::PI + 0.1
}

/// The bridge law: each tab must join the part to the sheet. From the
/// part edge under the gap's middle, a line runs out along the waste
/// normal for `reach` mm; no lit chord may come within the kerf radius
/// `r` of it. Such a line is a strip of uncut material from the part to
/// beyond every lead, so the tab holds. `edge` is the contour's part
/// edge, `chords` every lit move as chords. Returns the first tab whose
/// bridge is cut, with the point where the kerf crosses it.
pub fn bridge_law(gaps: &[Gap], edge: &[Point2], chords: &[(Point2, Point2)], r: f64, reach: f64) -> Result<(), (Gap, Point2)> {
    if edge.len() < 3 || !(reach.is_finite() && reach > 0.0) {
        return Ok(());
    }
    let step = (r * 0.25).clamp(1e-3, 0.05);
    let n_steps = (reach / step).ceil().min(1e6) as u32;
    for g in gaps {
        let (_, foot) = nearest(edge, g.mid);
        let n = unit(foot, g.mid);
        for k in 0..=n_steps {
            let v = f64::from(k) * step;
            let q = Point2::new(foot.x + n.x * v, foot.y + n.y * v);
            let d = chords.iter().map(|(a, b)| pt_seg(q, *a, *b)).fold(f64::INFINITY, f64::min);
            if d <= r {
                return Err((*g, q));
            }
        }
    }
    Ok(())
}

/// The bridge law over a whole finished cut: every tab of every contour
/// (`gaps[k]` of contour `cs[k]`, `order[pos]` the cut order) against
/// every lit move of `path`, chorded within `tol`. Refused by name.
pub fn bridges_hold(
    gaps: &[Vec<Gap>],
    cs: &[Contour],
    order: &[usize],
    path: &Toolpath,
    (r, tol, reach): (f64, f64, f64),
    v: Voice,
) -> Result<(), GenError> {
    if gaps.iter().all(Vec::is_empty) {
        return Ok(());
    }
    let chords: Vec<_> = path.moves.iter().filter(|m| m.kind == MoveKind::Feed).flat_map(|m| m.chords(tol)).collect();
    for (pos, &k) in order.iter().enumerate() {
        let (Some(c), Some(g)) = (cs.get(k), gaps.get(k)) else { continue };
        if let Err((tab, q)) = bridge_law(g, &c.pts, &chords, r, reach) {
            return Err(v.invalid(format!(
                "contour C{pos}: {} holds nothing - a lit move cuts through its bridge near X{:.3} Y{:.3}, so the part falls free; move the tab or shorten the leads",
                tab.name(),
                q.x,
                q.y
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
#[path = "tabs_tests.rs"]
mod tests;
