//! Turning start and exit points of the blade kinds (#3331 slice 3: Groove
//! Rough, Groove Finish). The pick is a point in the lathe's (Z, X) plane,
//! as for the nose kinds ([`super::start_exit`]): the first plunge starts
//! at the start pick and the last plunge leaves at the exit pick. The moves
//! carry the middle of the blade's tip; the blade has a width, and its body
//! stands outward of the tip. A pick that the laws below cannot hold is
//! refused by name and never moved.
//!
//! The laws, each in the meridian plane:
//! - the pick stands in air: the tip outside the bar's radius by the
//!   tolerance, or the blade's side past the bar's free end;
//! - the pick lies in the lathe's (Z, X) plane on the side of the axis that
//!   the path cuts: a pick that would have to be folded over is refused;
//! - a rapid to or from the pick does not cross that bar;
//! - the feed between the pick and the cut is read as the band that the
//!   verdict reads ([`super::revolve`]): the whole stretch of stations that
//!   the blade travels, grown by half the width on each side, at the lower
//!   tip radius. The part in that band, and the stock to leave on it, stay
//!   under the tip. Thus the two side faces of the blade are tested, not
//!   only its middle;
//! - where that feed is inside the bar, the blade's band stays in the
//!   groove window: the stock outside the window is never cut;
//! - the start feed runs before the blade has cut: where its band is in
//!   the stock (the part, without a stock), the feed travels along the
//!   axis by no more than the tolerance. The slant is in air only, and the
//!   blade is never dragged sideways through the bar;
//! - that feed runs along the blade's length: the pick stands outward of
//!   the cut, so the blade is not dragged sideways along a floor.
//!
//! Provenance: the approach and retract of a grooving blade along its own
//! length (machine-tool handbooks); the band test is this crate's boxcar
//! law ([`super::revolve::span_max`]). No vendor material consulted.

use crate::cl::{Move, MoveKind, Toolpath};
use crate::geometry::Triangle;
use crate::machining2d::GenError;
use crate::path_picks::{PathPick, PathPicks, PickRole};

use super::profile::{self, Frame};
use super::revolve::{self, Segs};
use super::start_exit::{said, Bar, Sr, EPS};

/// What the blade pick law reads of the operation.
#[derive(Clone, Copy, Debug)]
pub struct BladePickLaw<'a> {
    /// The kind's label: each refusal starts with it.
    pub kind: &'a str,
    /// The blade's width (mm): the moves carry the middle of its tip.
    pub width: f64,
    /// The stock that the kind leaves on the floor (mm); 0 for a finish.
    pub leave: f64,
    /// The kind's tolerance (mm): the slack of the clearance test, and
    /// the least gap of a pick over the bar's radius.
    pub tolerance: f64,
    /// The groove window: the kind's top and bottom Z (world, mm). The
    /// blade cuts the bar only between them.
    pub window: (f64, f64),
}

/// The least radius that the feed gains for each mm of its length: a
/// climb of about 6 degrees, the nose law's lift.
const RISE: f64 = 0.1;

/// The band test of one feed between a pick and the cut.
struct Sweep<'a> {
    sg: &'a Segs,
    half: f64,
    leave: f64,
    tol: f64,
}

impl Sweep<'_> {
    /// Does the blade on the move `a -> b` enter the part or its stock to
    /// leave? The band is the stations that the blade covers on the move.
    fn crossed(&self, a: Sr, b: Sr) -> bool {
        let (lo, hi) = (a.0.min(b.0) - self.half, a.0.max(b.0) + self.half);
        let tip = a.1.min(b.1);
        revolve::span_max(self.sg, lo, hi) + self.leave > tip + self.tol + EPS
    }
}

/// The stretch of the feed `a -> b` that is inside the bar: does the blade's
/// band on it leave the window `win` (stations, low to high)? The band is
/// the stations of the stretch, grown by half the width on each side.
fn off_window(bar: &Bar, a: Sr, b: Sr, half: f64, win: (f64, f64), tol: f64) -> bool {
    let Some((t0, t1)) = bar.inside(a, b) else {
        return false;
    };
    let (s0, s1) = (a.0 + t0 * (b.0 - a.0), a.0 + t1 * (b.0 - a.0));
    s0.min(s1) - half < win.0 - tol - EPS || s0.max(s1) + half > win.1 + tol + EPS
}

/// The most pieces of [`side_cut`]: a bound on the work; a longer feed only
/// gets longer pieces, and a longer piece is read more strictly.
const PIECES_MAX: f64 = 4096.0;

/// The start feed `p -> t` runs before the blade has cut: the material is
/// the stock (`mat`, its silhouette; without a stock, the part). Is the
/// blade's band in that material while the feed still has more than `tol`
/// to travel along the axis? Then the blade is dragged sideways through
/// the stock. The stretch of the last `tol` of axial travel is not read.
/// The rest is read in pieces of at most `tol` along the axis, each with
/// its whole band and its lowest tip: a contact is never missed.
fn side_cut(mat: &Segs, p: Sr, t: Sr, half: f64, tol: f64) -> bool {
    let ds = (t.0 - p.0).abs();
    if !ds.is_finite() {
        return true;
    }
    if ds <= tol + EPS {
        return false;
    }
    let end = (ds - tol) / ds;
    let n = ((ds - tol) / tol).ceil().clamp(1.0, PIECES_MAX);
    let at = |u: f64| (p.0 + u * (t.0 - p.0), p.1 + u * (t.1 - p.1));
    let mut a = p;
    for i in 1..=n as u32 {
        let b = at(end * f64::from(i) / n);
        let (lo, hi) = (a.0.min(b.0) - half, a.0.max(b.0) + half);
        if revolve::span_max(mat, lo, hi) > a.1.min(b.1) + tol + EPS {
            return true;
        }
        a = b;
    }
    false
}

/// Does the feed from the cut's end `cut` to `pick` (or back) run along the
/// blade's length? The pick stands outward of the cut by [`RISE`].
fn along(pick: Sr, cut: Sr) -> bool {
    let len = ((pick.0 - cut.0).powi(2) + (pick.1 - cut.1).powi(2)).sqrt();
    len > EPS && pick.1 - cut.1 >= RISE * len
}

/// `path` with the start and exit picks of `picks` laid on, for a blade.
/// No pick gives the path back unchanged. `stock` is the setup's stock,
/// read in the part's frame; without it the part is the bar.
pub fn with_blade_picks(
    mut path: Toolpath,
    facets: &[Triangle],
    stock: Option<&[Triangle]>,
    picks: &PathPicks,
    law: &BladePickLaw,
) -> Result<Toolpath, GenError> {
    if picks.is_empty() {
        return Ok(path);
    }
    let refuse = |why: String| GenError::Invalid(format!("{}: {why}", law.kind));
    if !(law.width.is_finite() && law.leave.is_finite() && law.tolerance.is_finite()) || law.width <= 0.0 || law.tolerance <= 0.0 {
        return Err(refuse("a start or exit point needs a blade width and a tolerance that are positive sizes".into()));
    }
    if !(law.window.0.is_finite() && law.window.1.is_finite()) {
        return Err(refuse("a start or exit point needs a top and a bottom Z of the groove that are finite".into()));
    }
    if !(path.cycles.is_empty() && path.comps.is_empty() && path.threads.is_empty()) {
        return Err(refuse("a start or exit point is not taken on a path with canned cycles or control compensation - clear it".into()));
    }
    if path.moves.iter().any(|m| m.arc.is_some()) {
        return Err(refuse("a start or exit point is not taken on a blade path with arcs - clear it".into()));
    }
    let f = Frame::about(facets)?;
    let pts = profile::silhouette(facets, &f, law.tolerance * 0.25)?;
    let sg = revolve::segs(&pts);
    // The material before the first cut: the stock, or the part without one.
    let stock_sg;
    let mat: &Segs = match stock.filter(|s| !s.is_empty()) {
        Some(s) => {
            stock_sg = revolve::segs(&profile::silhouette(s, &f, law.tolerance * 0.25)?);
            &stock_sg
        }
        None => &sg,
    };
    let half = law.width * 0.5;
    // The tip clear of the bar's radius clears the blade (#130), with a gap
    // of the tolerance; its side is past the free end when the middle is
    // half a width past it.
    let bar = Bar::grown(facets, stock, &f, (law.tolerance, half), "the tolerance in radius, or by half the blade width")?;
    let win = {
        let (a, b) = (f.station_of(law.window.0), f.station_of(law.window.1));
        (a.min(b), a.max(b))
    };
    // A turning pick is stated in the lathe's (Z, X) plane, its X the
    // radius. A negative X stands on the far side of the axis, and a Y off
    // that plane would be turned into it: each is refused, never folded over.
    let in_plane = |pick: PathPick, p: Sr, what: &str| -> Result<(), String> {
        if pick.xy.x >= 0.0 && pick.xy.y.abs() <= law.tolerance {
            return Ok(());
        }
        let why = if pick.xy.x < 0.0 {
            "has a negative X: it stands on the far side of the axis".to_string()
        } else {
            format!("has a Y of {:.3}: it stands out of the lathe's (Z, X) plane", pick.xy.y)
        };
        Err(format!(
            "the {what} {} {why} - a point is never folded over; state X as a positive radius and Y as 0, or clear it",
            said(&f, p)
        ))
    };
    let leaves = |from: &str, to: &str, p: Sr| {
        format!(
            "the move from the {from} to the {to} takes the blade through the stock outside the groove (Z {:.3} to {:.3}) - the blade is {:.3} mm wide and the pick is {}; move the point in line with the cut or clear it",
            law.window.0.min(law.window.1),
            law.window.0.max(law.window.1),
            law.width,
            said(&f, p)
        )
    };
    let sweep = Sweep { sg: &sg, half, leave: law.leave.max(0.0), tol: law.tolerance };
    let leave_word = if law.leave > 0.0 { " or its stock to leave" } else { "" };
    let crosses = |from: &str, to: &str, p: Sr| {
        format!(
            "the move from the {from} to the {to} crosses the part{leave_word} with the blade - the blade is {:.3} mm wide and the pick is {}; move the point in line with the cut or clear it",
            law.width,
            said(&f, p)
        )
    };

    if let Some(pick) = picks.first(PickRole::Start) {
        let what = "start point";
        let p = bar.in_air(&f, pick, what).map_err(refuse)?;
        in_plane(pick, p, what).map_err(refuse)?;
        let (Some(first), Some(open)) = (path.moves.iter().position(|m| m.kind == MoveKind::Feed), path.moves.first().copied()) else {
            return Err(refuse(format!("the path has no pass to start at the {what} - clear it")));
        };
        let cut = path.moves[first];
        let (a, t) = (f.sr(open.from), f.sr(cut.to));
        if bar.crossed(a, p) {
            return Err(refuse(format!("the rapid to the {what} {} crosses the stock - move the point or clear it", said(&f, p))));
        }
        if sweep.crossed(p, t) {
            return Err(refuse(crosses(what, "first pass", p)));
        }
        if off_window(&bar, p, t, half, win, law.tolerance) {
            return Err(refuse(leaves(what, "first pass", p)));
        }
        if side_cut(mat, p, t, half, law.tolerance) {
            return Err(refuse(format!(
                "the move from the {what} {} to the first pass drags the blade sideways through the stock ({:.3} mm along the axis) - a blade enters the stock along its length; move the point in line with the cut or clear it",
                said(&f, p),
                (t.0 - p.0).abs()
            )));
        }
        if !along(p, t) {
            return Err(refuse(format!(
                "the move from the {what} {} to the first pass does not come down onto the cut - a blade enters along its length; move the point outward of the cut or clear it",
                said(&f, p)
            )));
        }
        let at = f.point(p.1, p.0);
        let lead = [Move { kind: MoveKind::Rapid, to: at, feed: None, arc: None, ..open }, Move { from: at, ..cut }];
        path.moves.splice(..=first, lead);
    }

    if let Some(pick) = picks.first(PickRole::Exit) {
        let what = "exit point";
        let p = bar.in_air(&f, pick, what).map_err(refuse)?;
        in_plane(pick, p, what).map_err(refuse)?;
        let (Some(last), Some(home)) = (path.moves.iter().rposition(|m| m.kind == MoveKind::Feed), path.moves.last().copied()) else {
            return Err(refuse(format!("the path has no pass to leave at the {what} - clear it")));
        };
        let cut = path.moves[last];
        let (e, h) = (f.sr(cut.to), f.sr(home.to));
        if sweep.crossed(e, p) {
            return Err(refuse(crosses("last pass", what, p)));
        }
        if off_window(&bar, e, p, half, win, law.tolerance) {
            return Err(refuse(leaves("last pass", what, p)));
        }
        if !along(p, e) {
            return Err(refuse(format!(
                "the move from the last pass to the {what} {} runs along the surface that the pass cut - a blade leaves along its length; move the point outward of the cut or clear it",
                said(&f, p)
            )));
        }
        if bar.crossed(p, h) {
            return Err(refuse(format!("the rapid from the {what} {} crosses the stock - move the point or clear it", said(&f, p))));
        }
        let at = f.point(p.1, p.0);
        let feed = cut.feed.or(home.feed);
        let tail = [Move { kind: MoveKind::Feed, from: cut.to, to: at, feed, arc: None, ..cut }, Move { kind: MoveKind::Rapid, from: at, feed: None, arc: None, ..home }];
        path.moves.splice(last + 1.., tail);
    }
    Ok(path)
}

#[cfg(test)]
#[path = "start_exit_blade_tests.rs"]
mod tests;
