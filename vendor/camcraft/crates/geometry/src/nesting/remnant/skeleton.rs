//! The skeleton cut-up (#4588): a grid of open cuts over the scrap, trimmed off each part.
//! Provenance: skeleton cut-up as the public Hypertherm ProNest and SigmaNEST documentation describe it (behaviour only); our own grid over `Region::clip_polyline`.

use super::SkeletonGrid;
use crate::geo2d::{Point2, Region};
use crate::nesting::types::{NestError, SheetInput};

fn length(pts: &[Point2]) -> f64 {
    pts.windows(2).map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y)).sum()
}

/// The positions of the grid lines across `span`: each whole multiple
/// of `cell` that stands more than one kerf inside the two sheet edges.
fn stations(cell: f64, span: f64, kerf: f64) -> Vec<f64> {
    let mut out = Vec::new();
    let mut k = 1u32;
    loop {
        let at = cell * f64::from(k);
        if !(at.is_finite() && at < span - kerf) || k > super::MAX_GRID_LINES as u32 {
            return out;
        }
        if at > kerf {
            out.push(at);
        }
        k += 1;
    }
}

/// Chop the scrap: the lines along Y from left to right, then the lines
/// along X from bottom to top, each second line walked backward to
/// shorten the travel. `allowed` is where a kerf centre line may stand;
/// each grid line is kept only inside it, so a line that would cross a
/// part is trimmed there. A stretch shorter than the stated minimum
/// (and never shorter than one kerf) is not worth a pierce.
pub(super) fn chop(
    grid: &SkeletonGrid,
    sheet: &SheetInput,
    allowed: &Region,
    kerf: f64,
) -> Result<Vec<Vec<Point2>>, NestError> {
    let least = grid.min_cut.max(kerf);
    let mut out: Vec<Vec<Point2>> = Vec::new();
    let mut lay = |line: [Point2; 2], backward: bool| -> Result<(), NestError> {
        let mut kept: Vec<Vec<Point2>> =
            allowed.clip_polyline(&line, true)?.into_iter().filter(|s| s.len() >= 2 && length(s) >= least).collect();
        if backward {
            kept.reverse();
            for s in &mut kept {
                s.reverse();
            }
        }
        out.extend(kept);
        Ok(())
    };
    for (n, x) in stations(grid.cell_x, sheet.width, kerf).into_iter().enumerate() {
        lay([Point2::new(x, 0.0), Point2::new(x, sheet.height)], n % 2 == 1)?;
    }
    for (n, y) in stations(grid.cell_y, sheet.height, kerf).into_iter().enumerate() {
        lay([Point2::new(0.0, y), Point2::new(sheet.width, y)], n % 2 == 1)?;
    }
    Ok(out)
}
