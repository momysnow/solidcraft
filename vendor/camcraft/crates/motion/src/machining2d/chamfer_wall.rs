//! Where an open 2D Chamfer run reads its model wall (#5621).
//!
//! The wall is read at the programmed chamfer depth, under Top of Part Z.
//! When Top of Part Z stands above the picked edge and no wall is there,
//! the wall is read just under the picked edge's own Z. A run with no wall
//! at either place is refused by name.
//!
//! Provenance: this codebase's open contour run side probe
//! (`contour_run_side::material_side`) and public handbook cone geometry.
//! No vendor material consulted.

use crate::geo2d::{Point2, Region};

use super::chamfer::ChamferParams;
use super::contour_run_side::{LIFT, SectionAt, Words, material_side};
use super::face::GenError;

const CHAMFER_WORDS: Words = Words {
    body: "selected model",
    both: "a chamfer on that edge would meet material on both sides; pick a boundary edge with air on one side",
};

/// Heights closer than this (mm) are one height.
const SAME_Z: f64 = 1e-6;

/// The wall of one open chamfer run.
pub(super) struct Wall {
    /// The model's material is left of the run's travel.
    pub(super) material_left: bool,
    /// The sections that showed the wall, with their heights.
    pub(super) levels: Vec<(f64, Region)>,
    /// `Some(z)` when the wall was read under the picked edge at `z`,
    /// below Top of Part Z: the tool then stands over the model from `z`
    /// up, and its body must be read from there.
    pub(super) under_edge: Option<f64>,
}

fn sections(section: &SectionAt<'_>, heights: [f64; 2]) -> Result<Vec<(f64, Region)>, GenError> {
    let mut levels = Vec::with_capacity(2);
    for at in heights {
        if !at.is_finite() {
            continue;
        }
        if let Some(region) = section(at)?
            && !region.is_empty()
        {
            levels.push((at, region));
        }
    }
    Ok(levels)
}

/// Read the wall of `run`. `edge_z` is the picked edge's own Z, when the
/// caller knows it.
pub(super) fn read(run: &[Point2], p: &ChamferParams, section: &SectionAt<'_>, edge_z: Option<f64>) -> Result<Wall, GenError> {
    let depth = p.break_depth();
    let probe = LIFT.min(depth * 0.25);
    let levels = sections(section, [p.corner_z() + probe, p.top_z - probe])?;
    if let Some(material_left) = material_side(run, &levels, &CHAMFER_WORDS)? {
        return Ok(Wall { material_left, levels, under_edge: None });
    }
    // #5621: Top of Part Z stands above the picked edge. The cone is then
    // above the part, and the wall is the one under the edge itself.
    if let Some(z) = edge_z.filter(|z| z.is_finite() && *z < p.top_z - SAME_Z) {
        let levels = sections(section, [z - depth + probe, z - probe])?;
        if let Some(material_left) = material_side(run, &levels, &CHAMFER_WORDS)? {
            return Ok(Wall { material_left, levels, under_edge: Some(z) });
        }
    }
    Err(GenError::Invalid(
        "the selected open chamfer edge has no model wall at the programmed chamfer depth - pick an edge on the part, or change Top of Part Z"
            .into(),
    ))
}
