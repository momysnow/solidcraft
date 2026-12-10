//! Provenance: our own design (#5680) - a vertical link beside a wall an earlier operation left stock on runs at feed through that stock, from the shop rule "never rapid through stock"; no vendor material consulted.
//!
//! A 3D Pocket after an operation that left more stock on a wall than this
//! one keeps can end a pass with its cutter's edge inside that skin, above
//! the band its own feeds cleared there ([`camcraft_sim::verify::LeaveLaw`]).
//! A straight rapid up (or down) there drags the edge through that metal.
//! Each such rapid becomes a feed through the skin and a rapid above it:
//! the same line, the same end points, only the stretch in metal at feed.
//! The skin's top is the part top plus the leave ahead, or the rest grid's
//! highest column near the axis (stock no operation ahead faced),
//! whichever is higher.

use camcraft_sim::verify::{LeaveLaw, prior_surface};

use crate::cl::{Move, MoveKind, Toolpath};
use crate::geo2d::Point2;
use crate::geometry::{Point3, Triangle};
use crate::stock_sim::Columns;

/// How far above the skin the feed stretch ends before the rapid takes over.
pub const SKIN_CLEAR: f64 = 1.0;

/// The path's note when any link was fed through the skin.
pub const SKIN_FED: &str = "vertical links beside a wall an earlier operation left stock on run at feed through that stock";

/// The feeds of the fed stretches: up (a retract), down (a plunge), mm/min.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SkinFeeds {
    pub up: f64,
    pub down: f64,
}

/// Rewrite every vertical rapid of `path` that runs through the skin of
/// `law` as a feed through it and a rapid above it. `mask` is the rest
/// grid ahead; without one the skin's top reads `stock_top`. Returns the
/// number of rapids rewritten. A rapid whose feed is not a positive number,
/// or whose upper end is inside the skin, stays as it is, and so does
/// every move of a path that carries
/// move-indexed records (cycles, compensation spans, probes, thread
/// cycles, edge breaks): verify's skin law then convicts it by name.
pub fn feed_through_skin(
    path: &mut Toolpath,
    facets: &[Triangle],
    law: &LeaveLaw,
    mask: Option<&Columns<'_>>,
    stock_top: f64,
    feeds: SkinFeeds,
) -> usize {
    if !path.cycles.is_empty()
        || !path.comps.is_empty()
        || !path.probes.is_empty()
        || !path.threads.is_empty()
        || !path.breaks.is_empty()
    {
        return 0;
    }
    const EPS: f64 = 1e-9;
    let usable = |f: f64| (f.is_finite() && f > 0.0).then_some(f);
    let mut out: Vec<Move> = Vec::with_capacity(path.moves.len());
    let mut fed = 0usize;
    for (i, m) in path.moves.iter().enumerate() {
        let up = m.to.z > m.from.z;
        let feed = usable(if up { feeds.up } else { feeds.down });
        let skin = feed.and_then(|f| law.skin_top(facets, &path.moves, i).map(|s| (f, s)));
        let Some((feed, skin)) = skin else {
            out.push(*m);
            continue;
        };
        let reach = law.radius + law.prior_leave;
        let standing = match mask {
            Some(cols) => prior_surface(cols, Point2::new(m.from.x, m.from.y), reach).unwrap_or(stock_top),
            None => stock_top,
        };
        let top = skin.max(if standing.is_finite() { standing } else { skin }) + SKIN_CLEAR;
        let hi = m.from.z.max(m.to.z);
        // A link whose upper end is inside the skin (a retract plane set
        // under its top) cannot leave it at feed: the hop that follows
        // runs through it anyway. It stays, and verify refuses it by name.
        if top > hi + EPS {
            out.push(*m);
            continue;
        }
        let split = top.min(hi);
        let fed_move = |from: Point3, to: Point3| Move { kind: MoveKind::Feed, from, to, feed: Some(feed), ..*m };
        let rapid_move = |from: Point3, to: Point3| Move { from, to, ..*m };
        if hi <= split + EPS {
            out.push(fed_move(m.from, m.to));
        } else if up {
            let mid = Point3::new(m.from.x, m.from.y, split);
            out.push(fed_move(m.from, mid));
            out.push(rapid_move(mid, m.to));
        } else {
            let mid = Point3::new(m.to.x, m.to.y, split);
            out.push(rapid_move(m.from, mid));
            out.push(fed_move(mid, m.to));
        }
        fed += 1;
    }
    if fed > 0 {
        path.moves = out;
        if !path.notes.iter().any(|n| n == SKIN_FED) {
            path.notes.push(SKIN_FED.to_string());
        }
    }
    fed
}

#[cfg(test)]
#[path = "skin_lift_tests.rs"]
mod skin_lift_tests;
