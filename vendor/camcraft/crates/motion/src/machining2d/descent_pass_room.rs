//! Pass-room helpers for the descent dive: points along a pass for entry
//! placement, and the link check from a dive point to the pass start.
//! Moved out of `descent_dive.rs` by #5990 to bring it under the 400-line
//! law. Provenance: our own design notes; no vendor material consulted.

use crate::cl::lattice;
use crate::entry::chord_hits_plan;
use crate::geo2d::Point2;

use super::descent::Lvl;
use super::descent_dive::wall_margin;
use super::levels::Motion;

/// Points along the first pass past its start, every half millimetre up
/// to four tool diameters (or the pass's end): where an entry may land
/// when the start itself sits on the wall, joined back to it by a feed
/// along the pass's own line.
pub(super) fn along_pass(l: &Lvl, m: &Motion) -> Vec<Point2> {
    const STEP: f64 = 0.5;
    let reach = (m.arc_radius * 4.0).max(4.0);
    let mut out = Vec::new();
    let mut run = 0.0;
    for w in l.pass.windows(2) {
        let d = (w[1].x - w[0].x).hypot(w[1].y - w[0].y);
        if !(d.is_finite() && d > 0.0) {
            continue;
        }
        let mut t = (STEP - run % STEP) % STEP;
        if t == 0.0 {
            t = STEP;
        }
        // The pass point, then the points a wall margin to either side of
        // it - a row that runs ON the wall still has room just inside.
        let off = wall_margin(m) * 1.5;
        let (nx, ny) = (-(w[1].y - w[0].y) / d * off, (w[1].x - w[0].x) / d * off);
        while t <= d && run + t <= reach && out.len() < 1200 {
            let f = t / d;
            let (px, py) = (w[0].x + (w[1].x - w[0].x) * f, w[0].y + (w[1].y - w[0].y) * f);
            for (dx, dy) in [(0.0, 0.0), (nx, ny), (-nx, -ny)] {
                out.push(Point2::new(lattice(px + dx), lattice(py + dy)));
            }
            t += STEP;
        }
        run += d;
        if run > reach {
            break;
        }
    }
    out
}

/// May a dive at `q` link to the pass start `e` at depth - inside the
/// certified area, crossing no planned pass (the dive link's own law)?
pub(super) fn links_to(l: &Lvl, q: Point2, e: Point2) -> bool {
    l.cen.chord_ok(q, e) && !chord_hits_plan(q, e, l.passes)
}