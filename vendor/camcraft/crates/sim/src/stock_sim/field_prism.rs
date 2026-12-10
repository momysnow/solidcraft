//! The analytic prism stock (#4047): a straight convex prism's distance
//! in closed form, so a cylinder stock needs no seed scan and no band
//! fill. The seed scan of `field_gen::from_mesh` met its per-facet cell
//! budget on the long cap facets of a round wider than about 1000 cells,
//! and refused a stock that the column arm builds. The prism here is the
//! stock's own shell - its convex hull, read back from the facets - so
//! the parity sign and the magnitude describe the same solid.
//!
//! Provenance: the textbook distance to a convex polygon (the nearest
//! half-plane inside, the nearest edge segment outside) and the product
//! law for an extrusion (the Euclidean sum of the two exterior parts);
//! our own design after the #633 box.

use std::sync::Arc;

use super::field::{center_of, SdfField};
use super::field_shell::validate_shell;
use super::field_box::Analytic;
use super::kernel::StockError;
use crate::geometry::{Point3, Triangle};

/// A straight prism: the convex polygon `ring` (counter-clockwise in the
/// two coordinates after `axis`, cyclic) extruded from `lo` to `hi` along
/// world axis `axis`.
#[derive(Clone, Debug, PartialEq)]
pub struct AnalyticPrism {
    axis: usize,
    lo: f64,
    hi: f64,
    ring: Arc<[[f64; 2]]>,
}

/// World coordinate `a` of `p`.
fn coord(p: Point3, a: usize) -> f64 {
    match a {
        0 => p.x,
        1 => p.y,
        _ => p.z,
    }
}

/// The point at axial `w` and section `(u, v)` for a prism on `axis`.
fn place(axis: usize, w: f64, [u, v]: [f64; 2]) -> Point3 {
    let mut c = [0.0; 3];
    c[axis] = w;
    c[(axis + 1) % 3] = u;
    c[(axis + 2) % 3] = v;
    Point3::new(c[0], c[1], c[2])
}

/// The section coordinates of `p` for a prism on `axis`.
fn section(axis: usize, p: Point3) -> [f64; 2] {
    [coord(p, (axis + 1) % 3), coord(p, (axis + 2) % 3)]
}

/// The convex hull of `pts`, counter-clockwise, collinear points dropped
/// (Andrew's monotone chain). Fewer than three points out: no area.
fn hull(mut pts: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    pts.dedup();
    if pts.len() < 3 {
        return pts;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let rev: Vec<[f64; 2]> = pts.iter().rev().copied().collect();
    let mut out: Vec<[f64; 2]> = Vec::with_capacity(pts.len() + 1);
    for pass in [&pts, &rev] {
        let start = out.len();
        for &p in pass.iter() {
            while out.len() >= start + 2 && cross(out[out.len() - 2], out[out.len() - 1], p) <= 0.0 {
                out.pop();
            }
            out.push(p);
        }
        out.pop(); // the last point starts the other chain
    }
    out
}

impl AnalyticPrism {
    /// The prism a closed shell is, or `None` when the shell is not one:
    /// every vertex on one of two planes across some axis, and the two
    /// planes' hulls equal bit for bit (a straight, untwisted extrusion).
    /// The shell must also be convex, which the caller states: a stock
    /// primitive's mesh is.
    #[must_use]
    pub fn of_shell(facets: &[Triangle]) -> Option<AnalyticPrism> {
        let pts: Vec<Point3> = facets.iter().flat_map(|t| [t.a, t.b, t.c]).collect();
        (0..3).find_map(|axis| {
            let (lo, hi) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| {
                (l.min(coord(*p, axis)), h.max(coord(*p, axis)))
            });
            if !(lo.is_finite() && hi.is_finite() && lo < hi) {
                return None;
            }
            if pts.iter().any(|p| coord(*p, axis) != lo && coord(*p, axis) != hi) {
                return None;
            }
            let ring_at = |w: f64| hull(pts.iter().filter(|p| coord(**p, axis) == w).map(|p| section(axis, *p)).collect());
            let ring = ring_at(lo);
            (ring.len() >= 3 && ring == ring_at(hi)).then(|| AnalyticPrism { axis, lo, hi, ring: ring.into() })
        })
    }

    /// The exact unsigned distance from `p` to the prism's surface:
    /// outside, the Euclidean distance to the solid; inside, the depth
    /// to the nearest face.
    #[must_use]
    pub fn distance(&self, p: Point3) -> f64 {
        let w = coord(p, self.axis);
        let [qu, qv] = section(self.axis, p);
        let n = self.ring.len();
        // The largest outward offset over the edge lines: <= 0 inside the
        // section, where its negation is the exact depth (convexity).
        let mut over = f64::NEG_INFINITY;
        let mut near = f64::INFINITY;
        for k in 0..n {
            let (a, b) = (self.ring[k], self.ring[(k + 1) % n]);
            let (du, dv) = (b[0] - a[0], b[1] - a[1]);
            let len2 = du * du + dv * dv;
            if len2.is_nan() || len2 <= 0.0 {
                continue;
            }
            let (pu, pv) = (qu - a[0], qv - a[1]);
            over = over.max((dv * pu - du * pv) / len2.sqrt());
            let t = ((pu * du + pv * dv) / len2).clamp(0.0, 1.0);
            near = near.min((pu - t * du).hypot(pv - t * dv));
        }
        let axial = (self.lo - w).max(w - self.hi);
        if over <= 0.0 && axial <= 0.0 {
            return (-over).min(-axial).max(0.0);
        }
        let side = if over <= 0.0 { 0.0 } else { near };
        side.hypot(axial.max(0.0))
    }

    /// The distance at lattice cell `key`'s centre.
    #[must_use]
    pub fn at_cell(&self, key: [i32; 3], cell: f64) -> f64 {
        self.distance(Point3::new(center_of(key[0], cell), center_of(key[1], cell), center_of(key[2], cell)))
    }

    /// The same prism with every point moved by `map`, a signed axis
    /// permutation (`field_turn`'s bake). Negation and swap are exact, so
    /// the moved prism is the moved solid bit for bit; the hull is taken
    /// again because a mirror reverses the ring's turn.
    pub(crate) fn mapped(&self, map: impl Fn(Point3) -> Point3) -> AnalyticPrism {
        let (a, b) = (map(place(self.axis, self.lo, [0.0, 0.0])), map(place(self.axis, self.hi, [0.0, 0.0])));
        let axis = (0..3).find(|&k| coord(a, k) != coord(b, k)).unwrap_or(self.axis);
        let (lo, hi) = (coord(a, axis).min(coord(b, axis)), coord(a, axis).max(coord(b, axis)));
        let pts: Vec<[f64; 2]> = self.ring.iter().map(|q| section(axis, map(place(self.axis, self.lo, *q)))).collect();
        AnalyticPrism { axis, lo, hi, ring: hull(pts).into() }
    }
}

impl SdfField {
    /// A convex prism stock's field (#4047): the shell is the parity and
    /// bounds source, as for any field, and its band magnitudes are read
    /// in closed form - no brick is stored at build, so no facet's seed
    /// scan can meet the per-facet budget. A shell that is not a straight
    /// prism is refused by name.
    pub fn from_prism(facets: &[Triangle], cell: f64, band: u32) -> Result<SdfField, StockError> {
        validate_shell(facets, cell, band)?;
        let prism = AnalyticPrism::of_shell(facets).ok_or_else(|| {
            StockError::Invalid("sdf field: the stock shell is not a straight prism - no closed-form distance".into())
        })?;
        Ok(super::field_box::closed_form(facets.to_vec(), cell, band, Analytic::Prism(prism)))
    }
}

#[cfg(test)]
#[path = "field_prism_tests.rs"]
mod tests;
