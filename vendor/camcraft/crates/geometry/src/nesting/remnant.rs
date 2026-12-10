//! Remnant crop cuts and skeleton cut-up over the waste of a nested sheet (#4588).
//! Provenance: plate cropping and skeleton cut-up as the public Hypertherm ProNest and SigmaNEST documentation describe them (behaviour only); our own geometry over the geo2d region model.
//!
//! A crop cut is a straight or stepped parting cut that severs the
//! unused end of a sheet as a reusable remnant. A skeleton cut-up is a
//! grid of open cuts that chops the scrap between the parts into small
//! pieces. The two are cut after every part: the chops first, on a
//! sheet that the remnant still holds, then the crop cut.
//!
//! Each cut is the centre line of the kerf. It stands off every placed
//! part by the stated clearance plus the kerf radius. A grid line that
//! would cross a part is trimmed there. The finished plan is checked
//! again with [`kerf_region`]: a kerf that shares area with a part, its
//! clearance band or the remnant refuses the plan by name.

mod crop;
mod kerf;
mod skeleton;

pub use kerf::kerf_region;

use super::types::{NestError, SheetInput, SheetPlacement};
use crate::geo2d::{COORD_LIMIT, Loop, Point2, Region};

/// Extra stand-off (mm) of each centre line beyond clearance plus kerf
/// radius. It covers the flattening of a round offset (5 um) and the
/// micron lattice, so the Region proof holds with no tolerance.
pub const GUARD: f64 = 0.02;
/// The smallest kerf (mm) the stand-off arithmetic holds for.
pub const MIN_KERF: f64 = 0.05;
/// The most steps one stepped crop cut states.
pub const MAX_STEPS: usize = 64;
/// The most grid lines one skeleton cut-up states.
pub const MAX_GRID_LINES: usize = 4096;

/// The sheet end that the remnant is severed from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RemnantSide {
    /// The remnant is the +X end; the cut runs along Y.
    #[default]
    Right,
    /// The remnant is the +Y end; the cut runs along X.
    Top,
}

/// The shape of the crop cut.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CropStyle {
    /// One line from sheet edge to sheet edge, beside the farthest part.
    #[default]
    Straight,
    /// `steps` equal bands along the cut; in each band the line stands
    /// beside the farthest part of that band. A band with no part
    /// belongs to the remnant whole.
    Stepped { steps: usize },
}

/// One crop cut request.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CropSpec {
    pub side: RemnantSide,
    pub style: CropStyle,
    /// The narrowest remnant (mm) worth a cut; a narrower one is refused.
    pub min_width: f64,
}

/// One skeleton cut-up request: the grid cell (mm) and the shortest
/// chop (mm) worth a pierce.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SkeletonGrid {
    pub cell_x: f64,
    pub cell_y: f64,
    pub min_cut: f64,
}

/// What to cut after the parts. `kerf` is the cut width and
/// `clearance` the uncut material left between a kerf edge and a part
/// footprint, both in mm.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RemnantRequest {
    pub kerf: f64,
    pub clearance: f64,
    pub crop: Option<CropSpec>,
    pub skeleton: Option<SkeletonGrid>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FinalCutKind {
    SkeletonChop,
    Crop,
}

/// One open cut of the final phase: the kerf centre line, in cut
/// direction, in sheet millimetres.
#[derive(Clone, Debug, PartialEq)]
pub struct FinalCut {
    pub kind: FinalCutKind,
    pub points: Vec<Point2>,
}

/// The final phase of one sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct RemnantPlan {
    /// In cut order: each skeleton chop, then each crop cut.
    pub cuts: Vec<FinalCut>,
    /// The severed remnant outline, its kerf and [`GUARD`] removed;
    /// empty when no crop cut was asked. Each point of it is material.
    pub remnant: Region,
    /// The waste on the part side of the crop cut (the whole waste when
    /// no crop cut was asked).
    pub skeleton: Region,
    pub notes: Vec<String>,
}

fn invalid(why: String) -> NestError {
    NestError::InvalidInput(format!("remnant cuts: {why}"))
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Result<Loop, NestError> {
    Ok(Loop::new(vec![
        Point2::new(x0, y0),
        Point2::new(x1, y0),
        Point2::new(x1, y1),
        Point2::new(x0, y1),
    ])?)
}

/// Every refusal of the numbers by name, before any geometry is read.
fn door(sheet: &SheetInput, req: &RemnantRequest) -> Result<(), NestError> {
    let range = |name: &str, v: f64| {
        if v.is_finite() && v.abs() >= COORD_LIMIT / 4.0 {
            return Err(NestError::OutOfRange(format!("remnant cuts: the {name} ({v}) is out of range")));
        }
        Ok(())
    };
    for (name, v) in [("sheet width", sheet.width), ("sheet height", sheet.height)] {
        range(name, v)?;
        if !(v.is_finite() && v > 0.0) {
            return Err(invalid(format!("the {name} must be a positive number (it is {v})")));
        }
    }
    range("kerf width", req.kerf)?;
    if !(req.kerf.is_finite() && req.kerf >= MIN_KERF) {
        return Err(invalid(format!(
            "the kerf width must be at least {MIN_KERF} mm (it is {})",
            req.kerf
        )));
    }
    range("safety clearance", req.clearance)?;
    if !(req.clearance.is_finite() && req.clearance >= 0.0) {
        return Err(invalid(format!(
            "the safety clearance must be zero or more (it is {})",
            req.clearance
        )));
    }
    if req.crop.is_none() && req.skeleton.is_none() {
        return Err(invalid("no crop cut and no skeleton grid is asked - there is nothing to plan".into()));
    }
    if let Some(c) = &req.crop {
        range("minimum remnant width", c.min_width)?;
        if !(c.min_width.is_finite() && c.min_width >= 0.0) {
            return Err(invalid(format!(
                "the minimum remnant width must be zero or more (it is {})",
                c.min_width
            )));
        }
        if let CropStyle::Stepped { steps } = c.style
            && !(1..=MAX_STEPS).contains(&steps)
        {
            return Err(invalid(format!(
                "the step count of a stepped crop cut must be 1 to {MAX_STEPS} (it is {steps})"
            )));
        }
    }
    if let Some(g) = &req.skeleton {
        let least = 2.0 * req.kerf;
        let mut lines = 0.0f64;
        for (name, cell, span) in [("X", g.cell_x, sheet.width), ("Y", g.cell_y, sheet.height)] {
            if !(cell.is_finite() && cell >= least) {
                return Err(invalid(format!(
                    "the skeleton grid cell in {name} must be at least two kerf widths ({least} mm; it is {cell})"
                )));
            }
            lines += (span / cell).floor();
        }
        if lines > MAX_GRID_LINES as f64 {
            return Err(invalid(format!(
                "the skeleton grid cell gives {lines} grid lines, more than {MAX_GRID_LINES} - state a larger cell"
            )));
        }
        if !(g.min_cut.is_finite() && g.min_cut >= 0.0) {
            return Err(invalid(format!(
                "the shortest skeleton cut must be zero or more (it is {})",
                g.min_cut
            )));
        }
    }
    Ok(())
}

/// The part material no cut may reach: `(footprints and outlines, the
/// footprints with their holes filled)`. The filled form keeps the
/// cuts out of the holes of a part too: the slug of a hole is gone
/// before the final phase.
fn protected(placement: &SheetPlacement) -> Result<(Region, Region), NestError> {
    let mut raw = Region::empty();
    let mut shells: Vec<Loop> = Vec::new();
    for part in &placement.placements {
        raw = raw.union(&part.cut_footprint)?;
        shells.extend(part.cut_footprint.loops().iter().filter(|l| l.area() > 0.0).cloned());
        if let Some(outer) = &part.outer {
            let outline = Region::new(vec![outer.clone()])?;
            raw = raw.union(&outline)?;
            shells.extend(outline.loops().iter().filter(|l| l.area() > 0.0).cloned());
        }
    }
    if shells.is_empty() {
        return Ok((raw, Region::empty()));
    }
    Ok((raw, Region::union_all(shells)?))
}

/// Plan the final phase of one nested sheet: the skeleton chops, then
/// the crop cut, and the severed remnant outline.
pub fn plan_remnant(
    sheet: &SheetInput,
    placement: &SheetPlacement,
    req: &RemnantRequest,
) -> Result<RemnantPlan, NestError> {
    door(sheet, req)?;
    let (raw, filled) = protected(placement)?;
    if filled.is_empty() {
        return Err(invalid(format!(
            "sheet {} has no placed part - there is no part cut to follow",
            placement.sheet_index
        )));
    }
    let sheet_region = Region::new(vec![rect(0.0, 0.0, sheet.width, sheet.height)?])?;
    let r = req.kerf * 0.5;
    let guard = filled.offset(req.clearance + r + GUARD)?;
    let mut notes = Vec::new();
    let mut cuts = Vec::new();

    let cropped = match &req.crop {
        Some(spec) => Some(crop::plan(spec, sheet, &guard, req.kerf)?),
        None => None,
    };
    let (remnant, skeleton) = match &cropped {
        Some(c) => {
            let remnant = sheet_region.difference(&c.scrap.offset_sharp(r + GUARD)?)?;
            let skeleton = placement.waste_region.intersect(&c.scrap)?;
            (remnant, skeleton)
        }
        None => (Region::empty(), placement.waste_region.clone()),
    };

    if let Some(grid) = &req.skeleton {
        // A chop ends a quarter kerf short of the crop line: the two
        // kerfs still meet, and the chop's end never reaches the remnant.
        let base = match &cropped {
            Some(c) => placement.waste_region.intersect(&c.scrap.offset_sharp(-req.kerf * 0.25)?)?,
            None => placement.waste_region.clone(),
        };
        let allowed = base.difference(&guard)?;
        let chops = skeleton::chop(grid, sheet, &allowed, req.kerf)?;
        if chops.is_empty() {
            notes.push("remnant cuts: the skeleton grid finds no scrap wide enough to chop - no skeleton cut".to_string());
        } else {
            notes.push(format!(
                "remnant cuts: {} skeleton chop(s) on a {} x {} mm grid, trimmed {:.3} mm off each part",
                chops.len(),
                grid.cell_x,
                grid.cell_y,
                req.clearance
            ));
        }
        cuts.extend(chops.into_iter().map(|points| FinalCut { kind: FinalCutKind::SkeletonChop, points }));
    }
    if let Some(c) = cropped {
        notes.push(format!(
            "remnant cuts: {} crop cut(s) sever a remnant of {:.1} mm2, {:.3} mm off each part",
            c.pieces.len(),
            remnant.area(),
            req.clearance
        ));
        cuts.extend(c.pieces.into_iter().map(|points| FinalCut { kind: FinalCutKind::Crop, points }));
    }
    if cuts.is_empty() {
        return Err(invalid("the request lays down no cut - the scrap is too narrow for the stated grid".into()));
    }

    // The proof, independent of the construction above: the kerf of the
    // finished cuts against the parts, their clearance band and the remnant.
    let swept = kerf_region(&cuts, req.kerf)?;
    let band = if req.clearance > 0.0 { filled.offset(req.clearance)? } else { filled };
    for (what, region) in [("a placed part", &raw), ("the clearance band of a part", &band), ("the remnant", &remnant)] {
        let hit = swept.intersect(region)?;
        if !hit.is_empty() {
            let at = hit.bounds().map_or(Point2::new(0.0, 0.0), |(lo, _)| lo);
            return Err(invalid(format!(
                "a cut would carry the kerf into {what} near X{:.3} Y{:.3} - refused",
                at.x, at.y
            )));
        }
    }
    Ok(RemnantPlan { cuts, remnant, skeleton, notes })
}
