//! Issue #96 review: law (d)'s vertical dives read the stock the setup's earlier operations left standing (the re-machining rest grid), not only the raw block - our own reading of the shop rule "never traverse through uncut stock" on the dexel model; no vendor material consulted.

use super::reach_points::{reach_points, reach_step};
use super::types::{VerifyContext, Warning};
use super::upright::is_upright;

use crate::cl::{MoveKind, Toolpath};
use crate::geo2d::Point2;
use crate::stock_sim::Columns;

/// `warns` without the convictions of vertical rapids DOWN that the
/// program ahead of this operation already made safe. Law (d) judges a
/// vertical dive against `min(this op's own cuts before it, the stock
/// top)` at its column; the operations ahead of it in the same setup
/// have cut too, and their rest grid `prior` is the third term of that
/// min. So a conviction stands exactly while the dive also ends below
/// the prior surface - an acquittal by the prior is the same verdict
/// the column law would give with the prior in its min.
///
/// Read conservatively: the prior surface under a dive is the HIGHEST
/// grid column the tool's disc of radius `tool_r` covers (the whole
/// footprint must have been cut, not just the centre); cells off the
/// grid are outside the stock (air); a disc that covers no cell, or a
/// cell whose height is not a number, leaves the conviction standing -
/// an unknown prior is the raw stock. Lateral rapids keep every
/// conviction: only the vertical dive's verdict is re-read here.
pub fn acquit_by_prior(path: &Toolpath, prior: &Columns<'_>, tool_r: f64, z_tol: f64, warns: &mut Vec<Warning>) {
    warns.retain(|w| {
        let Warning::RapidInStock { at } = *w else { return true };
        let Some(m) = path.moves.get(at) else { return true };
        let (dx, dy) = (m.to.x - m.from.x, m.to.y - m.from.y);
        let vertical_down = m.kind == MoveKind::Rapid && dx * dx + dy * dy <= z_tol * z_tol && m.to.z < m.from.z;
        if !vertical_down {
            return true;
        }
        match prior_surface(prior, Point2::new(m.to.x, m.to.y), tool_r) {
            Some(top) => m.to.z < top - z_tol,
            None => true,
        }
    });
}

/// `warns` without the convictions of law (d3), the feed plunge depth
/// (#3679), that the program ahead of this operation already made
/// safe. Law (d3) judges a feed descent against this op's own rest
/// floor - the surface its cuts before the dive left, capped at the
/// raw stock top - and the operations ahead of it in the same setup
/// have cut too: their grid `prior` is a third term of that floor's
/// min, the same acquittal [`acquit_by_prior`] gives a dive. A
/// conviction stands exactly while the dive's own bite also reaches
/// deeper than one stepdown below the prior surface.
///
/// Read conservatively, the dive's own rules: the prior surface under
/// the disc is the HIGHEST grid column the tool's full radius covers
/// (the whole footprint must have been cut), and a dive whose tip
/// ends within one stepdown of that surface cannot convict at any
/// sample - the bite's floor is the lesser of the move's start, the
/// op's own floor and the prior's, and `lift_at` is never negative.
/// A prior that cannot be read (`None`) leaves the conviction
/// standing, and `!(.. <= ..)` reads a limit no number can read as no
/// acquittal - the law's own fail-closed form.
pub fn acquit_plunge_by_prior(path: &Toolpath, prior: &Columns<'_>, tool_r: f64, z_tol: f64, warns: &mut Vec<Warning>) {
    warns.retain(|w| {
        let Warning::PlungeTooDeep { at, limit_mm, .. } = *w else { return true };
        let Some(m) = path.moves.get(at) else { return true };
        let (dx, dy) = (m.to.x - m.from.x, m.to.y - m.from.y);
        let feed_descent = m.kind != MoveKind::Rapid
            && dx * dx + dy * dy <= z_tol * z_tol
            && m.to.z < m.from.z - z_tol;
        if !feed_descent {
            return true; // not the plunge law's shape: keep the word
        }
        // The `partial_cmp` form is the law's own fail-closed
        // `!(.. <= ..)`: a limit no number can read is no acquittal.
        match prior_surface(prior, Point2::new(m.to.x, m.to.y), tool_r) {
            Some(top) => (top - m.to.z).partial_cmp(&(limit_mm + z_tol)).is_none_or(|o| o.is_gt()),
            None => true,
        }
    });
}

/// `warns` contains only the output of `reach::band_reach`, before the
/// engine joins it with the other laws. Remove law (c)'s shank and holder
/// convictions that the material standing before this operation cannot
/// make. Law (c) holds a
/// part sample as material up to the stock top - it cannot know how high
/// the part stands there - so beside any wall a band below that top
/// convicts on every pass, whatever the program ahead cleared over it: a
/// deep bore under air an earlier rough (or a carried stock) already
/// cleared convicted on every level. The program ahead's grid `prior`
/// bounds every material from above, the part's included: at each point
/// law (c) reads ([`reach_points`]), a band whose bottom stands over the
/// HIGHEST prior column under its whole disc - the flutes' own kerf
/// included - meets nothing there. A conviction stands while any band at
/// any point does not, on a rapid or a leaning move, on a move that
/// changes the held pose (its mid-turn sweep was not asked), on a cycle's first
/// move (the cycle depth law's word, not the band law's), and wherever
/// [`prior_surface`] cannot read a disc that stands over columns - an
/// unknown prior is the raw stock. A disc wholly past the stock is not
/// unknown ([`past_the_stock`]): out there no column holds material, raw
/// or cut, so a contour that runs off the block's edge keeps its
/// acquittal for the stretch where its holder is over what the program
/// ahead cleared. The grid reads as the rapid law's acquittal reads it: a
/// sliver thinner than a cell between two cut column centres is below it.
pub(super) fn acquit_reach_by_prior(path: &Toolpath, cx: &VerifyContext, prior: &Columns<'_>, z_tol: f64, warns: &mut Vec<Warning>) {
    let cutter = super::Cutter::judged(cx.tool, cx.cutter);
    let r = cx.tool.radius;
    // The bands law (c) judges upright: a length, and wider than the cutter.
    let bands: Vec<(f64, f64, f64)> =
        cutter.shank_bands().into_iter().chain(cutter.holder_bands()).filter(|b| b.2 > 0.0 && b.1 > r).collect();
    let (chord_tol, grow) = (cx.gouge_tol, cx.band_growth());
    let step = reach_step(r, &bands, chord_tol);
    // A move that changes the held pose keeps its conviction (#5381
    // review): law (c3) skipped its mid-turn sweep (or dropped the
    // sweep's stock word) because law (c) had convicted it, and the
    // upright test below reads only the END pose - a return home from
    // a lean swings the holder through material outside this disc.
    let turning = super::sweep::turning_moves(path);
    warns.retain(|w| {
        let Warning::ShankHit { at, .. } = *w else { return true };
        let Some(m) = path.moves.get(at) else { return true };
        if turning.get(at).is_none_or(|&t| t) {
            return true;
        }
        if m.kind == MoveKind::Rapid || m.axis.is_some_and(|a| !is_upright(&a)) || path.cycles.iter().any(|c| c.first_move == at) {
            return true;
        }
        !reach_points(m, chord_tol, step).iter().all(|&(p, z)| {
            bands.iter().all(|&(above, band_r, _)| {
                let rad = band_r + grow;
                let over = |top: f64| z + above >= top + z_tol;
                match prior_surface(prior, p, rad) {
                    Some(top) => over(top),
                    // No column centre under the disc. Wholly past the
                    // stock it is over air; with its rim in a boundary
                    // cell it answers to that cell, read one cell out.
                    None => past_the_stock(prior, p, rad) || prior_surface(prior, p, rad + prior.cell()).is_some_and(over),
                }
            })
        })
    });
}

/// Whether the disc (q, r) stands wholly past the prior's columns: q's
/// own cell is not one, and no column's centre lies within a cell of
/// the disc. Cells off the grid are outside the stock (air), so a band
/// over such a disc has nothing under it to meet - which is not the
/// same word as a disc [`prior_surface`] cannot read. The cell of
/// margin keeps the edge conservative: a disc whose rim stands in a
/// boundary cell short of its centre is not past the stock, and the
/// acquittal reads that cell instead. Input that is not a number is not
/// air either: `false`, the conviction's side.
fn past_the_stock(dex: &Columns<'_>, q: Point2, r: f64) -> bool {
    let cell = dex.cell();
    if !(r.is_finite() && r >= 0.0 && cell > 0.0 && q.x.is_finite() && q.y.is_finite()) {
        return false;
    }
    if dex.col(q).is_some() {
        return false;
    }
    let o = dex.origin();
    let reach = r + cell;
    let rr = reach + cell * 0.5;
    let lo = |v: f64, o: f64| ((v - rr - o) / cell).floor().max(0.0);
    let hi = |v: f64, o: f64, n: usize| ((v + rr - o) / cell).ceil().min(n as f64);
    let (ix0, ix1) = (lo(q.x, o.x), hi(q.x, o.x, dex.nx()));
    let (iy0, iy1) = (lo(q.y, o.y), hi(q.y, o.y, dex.ny()));
    let r2 = reach * reach;
    let (mut iy, mut ix);
    iy = iy0;
    while iy < iy1 {
        ix = ix0;
        while ix < ix1 {
            let c = dex.center(ix as usize, iy as usize);
            let (ex, ey) = (c.x - q.x, c.y - q.y);
            if ex * ex + ey * ey <= r2 && dex.col(c).is_some() {
                return false;
            }
            ix += 1.0;
        }
        iy += 1.0;
    }
    true
}

/// The highest material the prior stock holds under the disc (q, r):
/// `None` when the disc covers no column or a height is unreadable.
/// Issue #89: drilling's reach, R-plane and holder laws read the same
/// conservative surface the rapid law does. Read through the column
/// seam (#585, M7.3): a rest grid or a field stock answers alike.
pub fn prior_surface(dex: &Columns<'_>, q: Point2, r: f64) -> Option<f64> {
    let cell = dex.cell();
    if !(r.is_finite() && r >= 0.0 && cell > 0.0 && q.x.is_finite() && q.y.is_finite()) {
        return None;
    }
    let o = dex.origin();
    // Every cell whose centre lies in the disc, plus q's own cell (a
    // disc narrower than a cell still stands on one).
    let rr = r + cell * 0.5;
    let lo = |v: f64, o: f64| ((v - rr - o) / cell).floor().max(0.0);
    let hi = |v: f64, o: f64, n: usize| ((v + rr - o) / cell).ceil().min(n as f64);
    let (ix0, ix1) = (lo(q.x, o.x), hi(q.x, o.x, dex.nx()));
    let (iy0, iy1) = (lo(q.y, o.y), hi(q.y, o.y, dex.ny()));
    let mut top: Option<f64> = dex.col(q).map(|(ix, iy)| dex.top_at(ix, iy));
    let r2 = r * r;
    let (mut iy, mut ix);
    iy = iy0;
    while iy < iy1 {
        ix = ix0;
        while ix < ix1 {
            let c = dex.center(ix as usize, iy as usize);
            let (ex, ey) = (c.x - q.x, c.y - q.y);
            if ex * ex + ey * ey <= r2
                && let Some((cx, cy)) = dex.col(c)
            {
                let z = dex.top_at(cx, cy);
                top = Some(top.map_or(z, |t| t.max(z)));
                if z.is_nan() {
                    return None;
                }
            }
            ix += 1.0;
        }
        iy += 1.0;
    }
    top.filter(|t| !t.is_nan())
}

/// Like [`prior_surface`], but reads retained continuous carried spans on a
/// column grid when available so an undercut air gap or cut-through overhang
/// is seen as air rather than a single column top (#5622). Falls back to
/// [`prior_surface`] (fail-closed) when no finite continuous history is
/// present or an exact ray exceeds its budget.
pub fn prior_material_top(dex: &Columns<'_>, q: Point2, r: f64, z_slack: f64) -> Option<f64> {
    if let Some(Ok(top)) = dex.grid().and_then(|g| g.carried_top_in_disk(q, r, z_slack)) {
        return top;
    }
    prior_surface(dex, q, r)
}

#[cfg(test)]
#[path = "prior_tests.rs"]
mod tests;
