//! The chamfer mill's body above the chamfer's top plane, held clear of
//! the model along an open 2D Chamfer ride (#4735). A run that ends at a
//! wall, or a model that stands within the tool's reach above the
//! chamfer, is refused by name. It is never cut. The sections at the
//! sampled heights prove that the tool is not inside the model; the facets
//! above the top plane prove that no wall meets it between those heights.
//!
//! Provenance: machine-tool handbook cone geometry (the radius of a cone
//! grows by `1 / tan(angle)` for each unit above its tip, up to the
//! tool's own radius), and the swept-disc clearance test of this
//! codebase's open contour run. No vendor material consulted.

use crate::geo2d::{Point2, Region};
use crate::geometry::{Point3, Triangle};

use super::chamfer::ChamferParams;
use super::chamfer_body_walls::first_hit;
use super::contour_run_side::{LIFT, SectionAt};
use super::face::GenError;

/// How far (mm) the check stays inside the tool's edge, so that an edge
/// that only touches a wall is not read as a cut.
const GRAZE: f64 = 0.01;
/// The smallest overlap (mm^2) of tool and model that counts as a cut.
const CUT_AREA: f64 = 1e-4;
/// Heights closer than this (mm) are one height.
const SAME_Z: f64 = 1e-6;
/// The most heights one check reads: each one is a section of the model.
const MAX_HEIGHTS: usize = 96;

/// The tool above the chamfer: its largest radius, the heights above the
/// top plane where the model is read against it, and the model's facets
/// above that plane, checked at each height between.
#[derive(Clone, Debug, PartialEq)]
pub struct ChamferBody {
    /// The tool's radius above its cone (mm).
    pub radius: f64,
    /// Heights above the chamfer's top plane, ascending.
    pub heights: Vec<f64>,
    /// The model's facets that reach above the top plane.
    pub walls: Vec<Triangle>,
}

impl ChamferBody {
    /// The body of a tool of `radius` over the model `facets`. Between
    /// two vertex heights each facet is linear in Z, so each such band
    /// above `top_z` is read at its two ends and its middle. A model with
    /// more bands than `MAX_HEIGHTS` reads is read at evenly spread ones.
    #[must_use]
    pub fn over(facets: &[Triangle], top_z: f64, radius: f64) -> Self {
        let mut zs: Vec<f64> = facets
            .iter()
            .flat_map(|t| [t.a.z, t.b.z, t.c.z])
            .filter(|z| z.is_finite() && *z > top_z + SAME_Z)
            .collect();
        let walls: Vec<Triangle> = facets
            .iter()
            .filter(|t| {
                let ps = [t.a, t.b, t.c];
                ps.iter().all(|q| q.x.is_finite() && q.y.is_finite() && q.z.is_finite())
                    && ps.iter().any(|q| q.z > top_z + SAME_Z)
            })
            .copied()
            .collect();
        zs.sort_by(f64::total_cmp);
        zs.dedup_by(|b, a| (*b - *a).abs() <= SAME_Z);
        let mut heights = Vec::with_capacity(zs.len().saturating_mul(3));
        let mut lo = top_z;
        for hi in zs {
            let mid = lo + (hi - lo) * 0.5;
            if hi - lo > 4.0 * LIFT {
                heights.extend([lo + LIFT, mid, hi - LIFT]);
            } else {
                heights.push(mid);
            }
            lo = hi;
        }
        if heights.len() > MAX_HEIGHTS {
            let last = heights.len() - 1;
            heights = (0..MAX_HEIGHTS)
                .filter_map(|k| heights.get(k.saturating_mul(last) / (MAX_HEIGHTS - 1)).copied())
                .collect();
        }
        Self { radius, heights, walls }
    }
}

/// The model's sections at a body's heights, read once for all runs, and
/// the facets above the top plane.
pub(super) struct BodyLevels<'a> {
    radius: f64,
    slope: f64,
    floor: f64,
    levels: Vec<(f64, Region)>,
    walls: &'a [Triangle],
}

impl<'a> BodyLevels<'a> {
    pub(super) fn read(body: &'a ChamferBody, p: &ChamferParams, section: &SectionAt<'_>) -> Result<Self, GenError> {
        Self::read_above(body, p, section, p.top_z)
    }

    /// [`Self::read`] from `floor` up instead of from the top plane
    /// (#5621): a run whose Top of Part Z stands above its picked edge has
    /// the whole tool over the model from that edge up. `body` must be
    /// [`ChamferBody::over`] the same `floor`.
    pub(super) fn read_above(body: &'a ChamferBody, p: &ChamferParams, section: &SectionAt<'_>, floor: f64) -> Result<Self, GenError> {
        if !(body.radius.is_finite() && body.radius > 0.0) {
            return Err(GenError::Invalid("the chamfer tool's radius must be positive".into()));
        }
        if !floor.is_finite() {
            return Err(GenError::Invalid("the chamfer tool's lowest read height left the finite horizon".into()));
        }
        let mut levels = Vec::with_capacity(body.heights.len());
        for &z in &body.heights {
            if !(z.is_finite() && z > floor) {
                continue;
            }
            if let Some(region) = section(z)?
                && !region.is_empty()
            {
                levels.push((z, region));
            }
        }
        Ok(Self {
            radius: body.radius,
            slope: p.angle_deg.to_radians().tan(),
            // The facet check starts at the top plane itself: the sampled
            // heights start `LIFT` above it, and a wall in that strip must
            // not pass unread (#4838 review, round 2).
            floor,
            levels,
            walls: &body.walls,
        })
    }

    /// The tool, its tip on `ride` at `tip_z`, must not overlap the model
    /// at any height above the top plane.
    pub(super) fn clear(&self, ride: &[Point2], tip_z: f64) -> Result<(), GenError> {
        let Some(&start) = ride.first() else {
            return Ok(());
        };
        for (z, region) in &self.levels {
            // The cone's radius at this height, no more than the tool's.
            let cone = if self.slope > 1e-12 { (z - tip_z) / self.slope } else { self.radius };
            let r = cone.min(self.radius) - GRAZE;
            if !r.is_finite() || r <= 0.0 {
                continue;
            }
            let tool = Region::sweep(&[ride.to_vec()], r)?;
            let cut = tool.intersect(region)?;
            if cut.area() > CUT_AREA {
                let (x, y) = cut.bounds().map_or((start.x, start.y), |(lo, hi)| ((lo.x + hi.x) * 0.5, (lo.y + hi.y) * 0.5));
                return Err(self.refusal(Point3::new(x, y, *z)));
            }
        }
        // At each height from the top plane up, also between and below
        // the sampled heights: no facet comes within the tool's radius
        // (#4735 review).
        match first_hit(self.walls, ride, self.floor, tip_z, self.radius, self.slope, GRAZE) {
            Some(at) => Err(self.refusal(at)),
            None => Ok(()),
        }
    }

    fn refusal(&self, at: Point3) -> GenError {
        GenError::invalid_at(
            format!(
                "the chamfer tool on the selected open edge cuts the model at Z {:.3} near ({:.3}, {:.3}) - \
                 the edge ends at a wall, or the model stands within the tool's {:.3} mm radius above the chamfer; \
                 pick an edge that ends in air, or a smaller tool",
                at.z, at.x, at.y, self.radius
            ),
            at,
        )
    }

    /// [`Self::clear`] for a ride that carries its own tip height.
    pub(super) fn clear_ride(&self, ride: &[Point3]) -> Result<(), GenError> {
        let Some(first) = ride.first() else {
            return Ok(());
        };
        let flat: Vec<Point2> = ride.iter().map(|q| Point2::new(q.x, q.y)).collect();
        self.clear(&flat, first.z)
    }
}
