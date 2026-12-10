//! A thread below a counterbore step (#6125): recognition folds a
//! counterbored hole into one record, its narrow radius and its full
//! height, and calls it `stepped`. The thread mill's kernel refuses such
//! a record, because it cannot tell where the narrow bore starts. This
//! module reads that start from the model: the top of the narrow wall
//! that runs unbroken down to the thread's floor. The thread then starts
//! there, at the step floor, and threads the narrow bore only. A step
//! that the mill's teeth could reach (any of the model inside the
//! thread's major circle above that start) and a narrow bore with no
//! full turn of thread in it stay refused by name.
//!
//! Provenance: public machine-tool handbook practice (a tapped hole under
//! a counterbore is threaded from the counterbore floor down); the model
//! reading is our own design. No vendor material consulted.

use crate::geometry::{Point3, Triangle};
use super::face::GenError;
use super::thread_mill::{ThreadHole, ThreadParams};
use crate::verify::WALL_SAG;

/// How far a narrow-wall vertex may stand off the record's radius, mm:
/// recognition's circle-fit tolerance (0.02) plus the lattice snap.
const R_TOL: f64 = 0.03;
/// A facet whose normal leans further than this along the axis is a
/// cap (a step floor, a cone), not the wall: recognition's own bound.
const WALL_NZ: f64 = 0.7;
const Z_TOL: f64 = 1e-6;

/// Resolve every stepped internal hole of `plan` against the model
/// `facets`: its thread starts at the top of the narrow bore, and the
/// hole is no longer stepped for the kernel. Why one cannot be threaded,
/// by name, otherwise. Other holes and an external thread are untouched.
pub fn resolve_thread_steps(facets: &[Triangle], plan: &mut ThreadParams) -> Result<(), GenError> {
    if plan.external {
        return Ok(());
    }
    let (depth, pitch) = (plan.depth(), plan.pitch);
    for h in plan.holes.iter_mut().filter(|h| h.stepped) {
        let mouth = Point3::new(h.xy.x, h.xy.y, h.top_z);
        let at = |m: String| GenError::invalid_at(m, mouth);
        // `+ 0.0`: a recognised axis at -0 is named at 0.
        let (x, y, d) = (h.xy.x + 0.0, h.xy.y + 0.0, h.radius * 2.0);
        // A vertex that is no number could stand anywhere: the step and
        // the bore cannot be read past it, so nothing is assumed.
        if facets.iter().any(|t| [t.a, t.b, t.c].iter().any(|p| !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()))) {
            return Err(at(format!(
                "the stepped hole at ({x:.3}, {y:.3}): the model holds a vertex that is not a finite number, so the \
                 step above the thread cannot be read"
            )));
        }
        let Some(top) = narrow_top(facets, h) else {
            return Err(at(format!(
                "the stepped hole at ({x:.3}, {y:.3}): its {d:.3} mm bore does not run unbroken down to the \
                 thread's floor at z {:.3} - thread milling cuts only a bore it can see",
                h.floor_z
            )));
        };
        if top < h.top_z - Z_TOL {
            if top - h.floor_z < pitch {
                return Err(at(format!(
                    "the thread at ({x:.3}, {y:.3}) reaches into the step: its {d:.3} mm bore ends at z {top:.3}, \
                     less than one {pitch} mm pitch above the thread's floor at z {:.3}",
                    h.floor_z
                )));
            }
            let major = h.radius + depth;
            if let Some(z) = step_inside(facets, h, top, major + WALL_SAG) {
                return Err(at(format!(
                    "the step above the thread at ({x:.3}, {y:.3}) stands inside the thread's {:.3} mm major \
                     diameter at z {z:.3} - the mill's teeth would cut it",
                    major * 2.0
                )));
            }
            h.top_z = top;
        }
        h.stepped = false;
    }
    Ok(())
}

/// The top of the narrow wall of `h` that runs unbroken from the
/// thread's floor up, or `None` when no such wall reaches the floor.
fn narrow_top(facets: &[Triangle], h: &ThreadHole) -> Option<f64> {
    let off = |p: crate::geometry::Point3| ((p.x - h.xy.x).hypot(p.y - h.xy.y) - h.radius).abs();
    let mut spans: Vec<(f64, f64)> = facets
        .iter()
        .filter(|t| t.normal().z.abs() < WALL_NZ && [t.a, t.b, t.c].iter().all(|p| off(*p) <= R_TOL))
        .map(|t| (t.a.z.min(t.b.z).min(t.c.z), t.a.z.max(t.b.z).max(t.c.z)))
        .filter(|(lo, hi)| lo.is_finite() && hi.is_finite())
        .collect();
    spans.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut run: Option<(f64, f64)> = None;
    for (lo, hi) in spans {
        run = match run {
            Some((rl, rh)) if lo <= rh + Z_TOL => Some((rl, rh.max(hi))),
            Some((rl, rh)) if rl <= h.floor_z + Z_TOL && rh >= h.floor_z - Z_TOL => break,
            _ => Some((lo, hi)),
        };
    }
    run.filter(|(rl, rh)| *rl <= h.floor_z + Z_TOL && *rh >= h.floor_z - Z_TOL).map(|(_, rh)| rh)
}

/// The lowest height above the narrow bore's `top`, up to the hole's
/// mouth, at which the model stands inside `reach` of the axis, or
/// `None`. Each facet is clipped to that slab and read whole - a cone or
/// a chamfer whose corners all stand outside `reach` can still pass
/// inside it between them.
fn step_inside(facets: &[Triangle], h: &ThreadHole, top: f64, reach: f64) -> Option<f64> {
    let (lo, hi) = (top + Z_TOL, h.top_z + Z_TOL);
    let mut lowest: Option<f64> = None;
    for t in facets {
        let poly = clip(&clip(&[t.a, t.b, t.c], lo, true), hi, false);
        if poly.len() < 3 || xy_distance(&poly, h.xy.x, h.xy.y) >= reach {
            continue;
        }
        let z = poly.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        if z.is_finite() {
            lowest = Some(lowest.map_or(z, |l: f64| l.min(z)));
        }
    }
    lowest
}

/// `poly` clipped to `z >= at` (`keep_above`) or `z <= at`.
fn clip(poly: &[Point3], at: f64, keep_above: bool) -> Vec<Point3> {
    let inside = |p: &Point3| if keep_above { p.z >= at } else { p.z <= at };
    let mut out = Vec::with_capacity(poly.len() + 1);
    for (i, a) in poly.iter().enumerate() {
        let b = &poly[(i + 1) % poly.len()];
        if inside(a) {
            out.push(*a);
        }
        if inside(a) != inside(b) {
            let dz = b.z - a.z;
            if dz.abs() > f64::EPSILON {
                let u = ((at - a.z) / dz).clamp(0.0, 1.0);
                out.push(Point3::new(a.x + u * (b.x - a.x), a.y + u * (b.y - a.y), at));
            }
        }
    }
    out
}

/// The least plan (XY) distance from the point (`x`, `y`) to the convex
/// polygon `poly` seen from above: 0 when the point lies under it.
fn xy_distance(poly: &[Point3], x: f64, y: f64) -> f64 {
    let n = poly.len();
    let mut sign: Option<bool> = None;
    let mut under = true;
    let mut least = f64::INFINITY;
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        let (ex, ey) = (b.x - a.x, b.y - a.y);
        let cross = ex * (y - a.y) - ey * (x - a.x);
        if cross.abs() > 1e-12 {
            match sign {
                None => sign = Some(cross > 0.0),
                Some(s) if s != (cross > 0.0) => under = false,
                Some(_) => {}
            }
        }
        let len2 = ex * ex + ey * ey;
        let u = if len2 > 0.0 { (((x - a.x) * ex + (y - a.y) * ey) / len2).clamp(0.0, 1.0) } else { 0.0 };
        least = least.min((a.x + u * ex - x).hypot(a.y + u * ey - y));
    }
    // A polygon seen edge-on from above (a vertical wall) covers no
    // point: only its edges are near.
    if under && sign.is_some() { 0.0 } else { least }
}

#[cfg(test)]
#[path = "thread_step_tests.rs"]
mod tests;
