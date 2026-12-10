//! The convex hull of a point set on the region grid (#4732): the loop a
//! convex contribution (one clipped facet, one swept footprint) hands to
//! `Region::union_all`. The hull is built from the grid points, in exact
//! integer arithmetic, so the loop the boolean engine reads is the loop
//! that was built: it cannot cross itself after the snap to the grid.
//! Provenance: Andrew's monotone chain (A. M. Andrew, "Another efficient
//! algorithm for convex hulls in two dimensions", Information Processing
//! Letters 9, 1979); no vendor material consulted.

use super::{GeoError, Loop, Point2, SCALE, quantize};

/// Twice the signed area of the triangle `o`, `a`, `b`: positive for a
/// left turn. Exact: grid coordinates are far below 2^62 (`COORD_LIMIT`).
fn turn(o: (i64, i64), a: (i64, i64), b: (i64, i64)) -> i128 {
    let (ax, ay) = (i128::from(a.0) - i128::from(o.0), i128::from(a.1) - i128::from(o.1));
    let (bx, by) = (i128::from(b.0) - i128::from(o.0), i128::from(b.1) - i128::from(o.1));
    ax * by - ay * bx
}

/// One half of the chain: the points that make only left turns.
fn chain(pts: impl Iterator<Item = (i64, i64)>) -> Vec<(i64, i64)> {
    let mut out: Vec<(i64, i64)> = Vec::new();
    for p in pts {
        while let [.., o, a] = out[..]
            && turn(o, a, p) <= 0
        {
            out.pop();
        }
        out.push(p);
    }
    out
}

impl Loop {
    /// The convex hull of `pts`, counterclockwise, with its vertices on
    /// the region grid (1 nm). `None` when the points fall on one grid
    /// point or one grid line: such a set encloses no area, so it is no
    /// loop. Each point moves by at most half a grid unit; a point that is
    /// not finite or is out of range is refused, as in [`Loop::new`].
    pub fn convex_hull(pts: &[Point2]) -> Result<Option<Loop>, GeoError> {
        let mut grid = Vec::with_capacity(pts.len());
        for p in pts {
            grid.push((quantize(p.x)?, quantize(p.y)?));
        }
        grid.sort_unstable();
        grid.dedup();
        if grid.len() < 3 {
            return Ok(None);
        }
        let mut hull = chain(grid.iter().copied());
        let upper = chain(grid.iter().rev().copied());
        // Each half ends where the other starts.
        hull.pop();
        hull.extend_from_slice(&upper[..upper.len().saturating_sub(1)]);
        if hull.len() < 3 {
            return Ok(None);
        }
        let pts = hull.iter().map(|&(x, y)| Point2::new(x as f64 / SCALE, y as f64 / SCALE)).collect();
        Ok(Some(Loop { pts }))
    }
}
