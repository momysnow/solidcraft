//! Conservative stock cover for plunge clearance.
//! Provenance: this project's stock-as-solid design; the existing Andrew hull and polygon offset APIs.

use crate::geo2d::{COORD_LIMIT, Loop, Point2, Region};

use super::Triangle;
use super::stock::{CYLINDER_SEGMENTS, StockShape};

/// Cover every stock facet in XY, including material between slice planes.
/// Only separate stock is transformed; declared stock used as material is already local.
/// `mesh_allowance` bounds the distance from the mesh to the declared stock.
/// No declared stock or unknown fidelity must supply `None`, which gives no cover.
/// An invalid or unrepresentable cover is `None`: callers must treat it as solid.
pub fn footprint(
    stock: Option<&[Triangle]>,
    material: &[Triangle],
    mesh_allowance: Option<f64>,
    to_local: impl FnOnce(&[Triangle]) -> Vec<Triangle>,
) -> Option<Region> {
    let allowance = mesh_allowance?;
    if !allowance.is_finite() || allowance < 0.0 {
        return None;
    }
    if !finite(stock.unwrap_or(material)) {
        return None;
    }
    let local = stock.map(to_local);
    let facets = local.as_deref().unwrap_or(material);
    if !finite(facets) {
        return None;
    }
    let points: Vec<_> = facets
        .iter()
        .flat_map(|t| [t.a, t.b, t.c])
        .map(|p| Point2::new(p.x, p.y))
        .collect();
    let hull = Loop::convex_hull(&points).ok().flatten()?;
    // At the permitted 1e12 mm coordinate limit, f64 grid conversions can
    // move a vertex by less than 0.001 mm in total. A 0.01 mm outward pad
    // covers this rounding as well as the hull's nearest-grid snap. Mesh
    // chord error is separate: rigid transforms and XY projection cannot
    // increase its distance bound, so the same allowance covers tilted stock.
    let pad = allowance + 0.01;
    if !pad.is_finite() || pad >= COORD_LIMIT {
        return None;
    }
    let cover = Region::new(vec![hull]).ok()?.offset_sharp(pad).ok()?;
    if cover.is_empty()
        || cover
            .loops()
            .iter()
            .flat_map(|ring| ring.points())
            .any(|p| {
                !p.x.is_finite()
                    || !p.y.is_finite()
                    || p.x.abs() >= COORD_LIMIT
                    || p.y.abs() >= COORD_LIMIT
            })
    {
        return None;
    }
    Some(cover)
}

fn finite(facets: &[Triangle]) -> bool {
    facets
        .iter()
        .flat_map(|t| [t.a, t.b, t.c])
        .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
}

/// Maximum distance from analytic stock to its generated mesh, in mm.
/// Provenance: the sagitta of a regular inscribed polygon, r*(1-cos(pi/n)).
/// Model copies need their recorded import fidelity instead.
#[must_use]
pub fn mesh_chord_error(shape: &StockShape) -> Option<f64> {
    if !shape.is_sane() || !shape.is_bounded() {
        return None;
    }
    match shape {
        StockShape::Box { .. } => Some(0.0),
        StockShape::Cylinder { diameter, .. } => {
            let angle = std::f64::consts::PI / f64::from(CYLINDER_SEGMENTS);
            Some(diameter * 0.5 * (1.0 - angle.cos()))
        }
        StockShape::FromModel { .. } => None,
    }
}
