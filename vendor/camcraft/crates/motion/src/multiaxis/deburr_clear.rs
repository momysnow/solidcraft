//! Continuous deburr tool clearance, from convex support planes and
//! Sutherland-Hodgman polygon clipping. The cone/cylinder polyhedra
//! enclose the real tool; support offsets enclose its complete sweep.
//! Only the finite triangular prism of the requested chamfer is excused,
//! and for a stretch that rides through a joint of its run (#5636) the
//! prisms of the joined neighbours, never deeper than any of their
//! chamfer planes.
//! Provenance: elementary convex geometry and our own chamfer model.

use crate::geometry::{Point3, Triangle};

use super::avoid::{shank_hits_at, Shank};
use super::deburr_pose::{add, dot, scale, sub, unit, Cross, Lean, Pose};
use super::facet_clip::{all_inside, covered_by_union, intersection, Plane};

const SIDES: usize = 32;
const EPS: f64 = 1e-9;
/// Refuse an approach longer than this many tool diameters. The
/// facet proof below remains mandatory even inside this travel bound.
const REACH_DIAMETERS: f64 = 100.0;

/// Exact lowest point of the cone, relative to its tip.
pub(super) fn cone_floor(lean: &Lean, pose: &Pose) -> f64 {
    let h = lean.flank * lean.half.cos();
    let r = lean.flank * lean.half.sin();
    (h * pose.a[2] - r * (1.0 - pose.a[2] * pose.a[2]).max(0.0).sqrt()).min(0.0)
}

/// Lowest point of the complete posed tool, relative to its tip: the
/// cone, and the shank and holder bands when they are given (#3568).
/// `None` for a band with a non-finite or negative dimension.
pub(super) fn tool_floor(lean: &Lean, pose: &Pose, shank: Option<&Shank>) -> Option<f64> {
    let radial_z = (1.0 - pose.a[2] * pose.a[2]).max(0.0).sqrt();
    let mut floor = cone_floor(lean, pose);
    if let Some(sh) = shank {
        for (z, r, len) in [(sh.flute_len, sh.shank_r, sh.shank_len), (sh.flute_len + sh.shank_len, sh.holder_r, sh.holder_len)] {
            if [z, r, len].iter().any(|v| !v.is_finite() || *v < 0.0) {
                return None;
            }
            if len > 0.0 {
                // The lower rim of a band, at either end of its length.
                floor = floor.min((z * pose.a[2]).min((z + len) * pose.a[2]) - r * radial_z);
            }
        }
    }
    floor.is_finite().then_some(floor)
}

/// Clearance endpoint with a finite, bounded axis-line reach.
pub(super) fn above(tip: Point3, a: [f64; 3], z: f64, diameter: f64) -> Option<Point3> {
    if !tip.is_finite() || a.iter().any(|v| !v.is_finite()) || a[2] <= 1e-3 {
        return None;
    }
    let reach = (z - tip.z).max(0.0) / a[2];
    if !reach.is_finite() || reach > REACH_DIAMETERS * diameter {
        return None;
    }
    let q = add(tip, scale(Point3::new(a[0], a[1], a[2]), reach));
    q.is_finite().then_some(q)
}

/// A height that keeps the whole tool above every facet for any
/// upward pose, including intermediate orientations of an air turn.
pub(super) fn air_height(lean: &Lean, shank: Option<&Shank>, facets: &[Triangle]) -> Option<f64> {
    let mut radius = lean.flank * lean.half.sin();
    if let Some(sh) = shank {
        radius = radius.max(sh.shank_r).max(sh.holder_r);
    }
    let sky = facets.iter().flat_map(|f| [f.a.z, f.b.z, f.c.z]).fold(f64::NEG_INFINITY, f64::max);
    let air = sky + radius + 1.0;
    air.is_finite().then_some(air)
}

/// One break of the run that a joined stretch may also enter: the
/// chamfer plane and the whole edge of a segment, in travel order.
/// `joined` says that the next entry goes on from this one at their
/// common vertex (`deburr_ride`).
#[derive(Clone, Copy)]
pub(super) struct Near {
    pub cr: Cross,
    pub edge: (Point3, Point3),
    pub joined: bool,
}

/// Cut, entry and exit are checked separately with one constant pose.
/// No point sampling is used to decide clearance. An empty `near`
/// excuses the prism of `edge` alone.
#[allow(clippy::too_many_arguments)]
pub(super) fn clear(
    lean: &Lean,
    pose: &Pose,
    cr: &Cross,
    setback: f64,
    edge: (Point3, Point3),
    tips: (Point3, Point3),
    clearance: f64,
    shank: Option<&Shank>,
    facets: &[Triangle],
    near: &[Near],
) -> bool {
    let Some(air) = air_height(lean, shank, facets) else { return false };
    if clearance <= air {
        return false;
    }
    let diameter = 2.0 * lean.flank * lean.half.sin();
    if shank.is_some_and(|sh| !holder_compatible(tips, pose.a, diameter * 0.5, sh, facets)) {
        return false;
    }
    let Some(floor) = tool_floor(lean, pose, shank) else { return false };
    let sky = facets.iter().flat_map(|f| [f.a.z, f.b.z, f.c.z]).fold(f64::NEG_INFINITY, f64::max);
    // Every rapid and every axis change then stands wholly above
    // the part, including intermediate positions between runs.
    if clearance + floor <= sky {
        return false;
    }
    let (Some(start), Some(end)) = (above(tips.0, pose.a, clearance, diameter), above(tips.1, pose.a, clearance, diameter)) else {
        return false;
    };
    [(tips.0, tips.1), (start, tips.0), (tips.1, end)]
        .into_iter()
        .all(|sweep| sweep_clear(lean, pose, cr, setback, edge, sweep, shank, facets, Some(near)))
        && [start, end].into_iter().all(|tip| sweep_clear(lean, pose, cr, setback, edge, (tip, tip), shank, facets, None))
}

#[allow(clippy::too_many_arguments)]
fn sweep_clear(
    lean: &Lean,
    pose: &Pose,
    cr: &Cross,
    setback: f64,
    edge: (Point3, Point3),
    sweep: (Point3, Point3),
    shank: Option<&Shank>,
    facets: &[Triangle],
    excuse: Option<&[Near]>,
) -> bool {
    let a = Point3::new(pose.a[0], pose.a[1], pose.a[2]);
    let h = lean.flank * lean.half.cos();
    let r = lean.flank * lean.half.sin();
    // The first side is the exact tangent chamfer plane. The other
    // sides circumscribe the circular cone; they never inscribe it.
    let Some(v) = unit(add(scale(cr.n, -1.0), scale(a, lean.half.sin()))) else {
        return false;
    };
    let side = a.cross(v);
    let near = excuse.unwrap_or(&[]);
    let region = match excuse {
        Some(n) if !n.is_empty() => {
            let Some(reg) = BreakRegion::new(setback, n) else {
                return false;
            };
            Some(reg)
        }
        _ => None,
    };
    let excused_poly = |poly: &[Point3]| match (excuse, &region) {
        (None, _) => false,
        (Some(_), Some(reg)) => reg.covers(poly),
        (Some(_), None) => poly.iter().all(|&q| in_break(q, cr, setback, edge)),
    };
    let mut cone = planes(sweep, a, v, side, 0.0, h, 0.0, lean.half.tan());
    // The exact support of the cone toward each neighbour's chamfer
    // plane: the circumscribed sides alone would stand through a plane
    // that the round cone only touches.
    let others = || near.iter().filter(|k| k.cr.n != cr.n);
    cone.extend(others().map(|k| toward(k, a, sweep, 0.0, h, 0.0, r)));
    if !facets.iter().all(|f| intersection(f, &cone).is_some_and(|poly| poly.is_empty() || excused_poly(&poly))) {
        return false;
    }
    let Some(sh) = shank else { return true };
    // All physical bands matter, including radii no wider than the
    // cutter. The ball-kerf discount is invalid for a tilted cone.
    let bands = [
        (h, r, (sh.flute_len - h).max(0.0), true),
        (sh.flute_len, sh.shank_r, sh.shank_len, false),
        (sh.flute_len + sh.shank_len, sh.holder_r, sh.holder_len, false),
    ];
    bands.into_iter().all(|(z, radius, length, cutting)| {
        if length <= 0.0 || radius <= 0.0 {
            return true;
        }
        if [z, radius, length].iter().any(|v| !v.is_finite()) {
            return false;
        }
        let mut band = planes(sweep, a, v, side, z, z + length, radius, 0.0);
        // Axial/radial supports alone lose their correlation during
        // a sweep. Preserve the exact support toward the chamfer so
        // a tangent cutting flute does not falsely enter the part.
        let n = scale(cr.n, -1.0);
        let na = dot(n, a);
        let support = (z * na).max((z + length) * na) + radius * (dot(n, n) - na * na).max(0.0).sqrt();
        band.push(Plane { n, d: dot(n, sweep.0) + support + dot(n, sub(sweep.1, sweep.0)).max(0.0) });
        band.extend(others().map(|k| toward(k, a, sweep, z, z + length, radius, radius)));
        facets.iter().all(|f| {
            intersection(f, &band).is_some_and(|poly| {
                // The flute continuation cuts the same requested wedge.
                // True shank/holder bands never receive this exemption.
                poly.is_empty() || (cutting && excused_poly(&poly))
            })
        })
    })
}

/// Retain the verifier's conservative holder-column verdict as an
/// additional filter. Continuous physical sweeps remain mandatory.
fn holder_compatible((p, q): (Point3, Point3), a: [f64; 3], r: f64, sh: &Shank, facets: &[Triangle]) -> bool {
    let boxes: Vec<_> = facets
        .iter()
        .map(|f| {
            [
                f.a.x.min(f.b.x.min(f.c.x)),
                f.a.y.min(f.b.y.min(f.c.y)),
                f.a.z.min(f.b.z.min(f.c.z)),
                f.a.x.max(f.b.x.max(f.c.x)),
                f.a.y.max(f.b.y.max(f.c.y)),
                f.a.z.max(f.b.z.max(f.c.z)),
            ]
        })
        .collect();
    let d = sub(q, p);
    let n = ((dot(d, d).sqrt() / r.max(1e-3)).ceil() as usize).clamp(1, 64);
    let axis = Point3::new(a[0], a[1], a[2]);
    (0..=n).all(|i| {
        let tip = add(p, scale(d, i as f64 / n as f64));
        !shank_hits_at(add(tip, scale(axis, r)), a, r, sh, facets, &boxes)
    })
}

/// An outer polyhedron of a cone or cylinder translated along a line.
/// Moving each support plane by its maximum endpoint projection
/// encloses every intermediate translated solid, not only endpoints.
#[allow(clippy::too_many_arguments)]
fn planes((p, q): (Point3, Point3), a: Point3, v: Point3, side: Point3, lo: f64, hi: f64, radius: f64, slope: f64) -> Vec<Plane> {
    let delta = sub(q, p);
    let mut out = Vec::with_capacity(2 * SIDES + 2);
    let mut push = |n: Point3, offset: f64| {
        out.push(Plane { n, d: dot(n, p) + offset + dot(n, delta).max(0.0) });
    };
    push(scale(a, -1.0), -lo);
    push(a, hi);
    for i in 0..SIDES {
        let theta = std::f64::consts::TAU * i as f64 / SIDES as f64;
        let radial = add(scale(v, theta.cos()), scale(side, theta.sin()));
        push(sub(radial, scale(a, slope)), radius);
        // The cone translated up its axis has a cylindrical upper
        // envelope, not an indefinitely widening cone. This extra
        // support also tightens sweeps in arbitrary travel directions.
        if slope > 0.0 {
            push(radial, radius + hi * slope);
        }
    }
    out
}

/// The support plane, toward the chamfer plane of `k`, of the solid of
/// revolution about `a` between the axial stations `lo` and `hi` with
/// the radii `r_lo` and `r_hi`, swept along `sweep`. It is exact for a
/// cone and a cylinder, so it never cuts into the real tool.
fn toward(k: &Near, a: Point3, sweep: (Point3, Point3), lo: f64, hi: f64, r_lo: f64, r_hi: f64) -> Plane {
    let n = scale(k.cr.n, -1.0);
    let na = dot(n, a);
    let radial = (dot(n, n) - na * na).max(0.0).sqrt();
    let support = (lo * na + r_lo * radial).max(hi * na + r_hi * radial);
    Plane { n, d: dot(n, sweep.0) + support + dot(n, sub(sweep.1, sweep.0)).max(0.0) }
}

/// Where `q` stands in the removal prism of one edge: inside its
/// triangular section, how far along the edge, and the edge's length.
fn in_section(q: Point3, cr: &Cross, s: f64, (p, end): (Point3, Point3)) -> Option<(bool, f64, f64)> {
    let t = unit(sub(end, p))?;
    let d = sub(q, p);
    let h = dot(d, cr.n);
    let depth = cr.depth(s);
    let spread = 0.5 * cr.chord(s) / depth;
    let inside = q.is_finite() && h >= -depth - EPS && h <= EPS && dot(d, cr.c).abs() <= -h * spread + EPS;
    Some((inside, dot(d, t), dot(sub(end, p), t)))
}

/// The finite triangular removal prism, never the whole adjacent
/// facet. An obstacle in front of the edge or past either end is not
/// part of the requested chamfer and receives no exemption.
fn in_break(q: Point3, cr: &Cross, s: f64, edge: (Point3, Point3)) -> bool {
    in_section(q, cr, s, edge).is_some_and(|(inside, along, len)| inside && along >= -EPS && along <= len + EPS)
}

/// The removal region of a joined stretch (#5636): the convex `above`
/// halfspaces (not deeper than any neighbour chamfer plane) intersected with
/// the non-convex union of each neighbour's finite removal prism and each
/// joined corner zone. Proving `poly` is covered by subtracting every convex
/// piece guarantees no obstacle interior spanning across an opening can be
/// excused merely because its vertices touch wall prisms.
struct BreakRegion {
    above: Vec<Plane>,
    pieces: Vec<Vec<Plane>>,
}

impl BreakRegion {
    fn new(s: f64, near: &[Near]) -> Option<Self> {
        let mut above = Vec::with_capacity(near.len());
        let mut segs = Vec::with_capacity(near.len());
        for k in near {
            let (p, end) = k.edge;
            let t = unit(sub(end, p))?;
            let depth = k.cr.depth(s);
            let chord = k.cr.chord(s);
            let spread = 0.5 * chord / depth;
            if ![depth, chord, spread].iter().all(|v| v.is_finite() && *v > 0.0) {
                return None;
            }
            let neg_n = scale(k.cr.n, -1.0);
            let below_plane = Plane { n: neg_n, d: dot(neg_n, p) + depth + EPS };
            above.push(below_plane);
            let n3 = add(k.cr.c, scale(k.cr.n, spread));
            let n4 = add(scale(k.cr.c, -1.0), scale(k.cr.n, spread));
            let section = [
                below_plane,
                Plane { n: k.cr.n, d: dot(k.cr.n, p) + EPS },
                Plane { n: n3, d: dot(n3, p) + EPS },
                Plane { n: n4, d: dot(n4, p) + EPS },
            ];
            segs.push((p, end, t, chord, section));
        }
        let mut pieces = Vec::with_capacity(near.len() * 3);
        for &(p, end, t, _, section) in &segs {
            let neg_t = scale(t, -1.0);
            let mut prism = Vec::with_capacity(6);
            prism.extend_from_slice(&section);
            prism.push(Plane { n: neg_t, d: dot(neg_t, p) + EPS });
            prism.push(Plane { n: t, d: dot(t, end) + EPS });
            pieces.push(prism);
        }
        // Each joined corner ends one chord from the vertex, as the declared
        // cap does (`cl::EdgeBreakVolume`), so a sharp reversal has no tongue.
        // A wrapped closed span sets `joined` on its last entry too.
        if near.len() >= 2 {
            for (i, k) in near.iter().enumerate() {
                if !k.joined {
                    continue;
                }
                let j = (i + 1) % near.len();
                let (_, end0, t0, chord0, sec0) = segs[i];
                let (p1, _, t1, _, sec1) = segs[j];
                let far = chord0 + EPS;
                let neg_t0 = scale(t0, -1.0);
                let neg_t1 = scale(t1, -1.0);
                let slab = [
                    Plane { n: neg_t0, d: dot(neg_t0, end0) + EPS },
                    Plane { n: t0, d: dot(t0, end0) + far },
                    Plane { n: t1, d: dot(t1, p1) + EPS },
                    Plane { n: neg_t1, d: dot(neg_t1, p1) + far },
                ];
                for sec in [sec0, sec1] {
                    let mut corner = Vec::with_capacity(8);
                    corner.extend_from_slice(&sec);
                    corner.extend_from_slice(&slab);
                    pieces.push(corner);
                }
            }
        }
        Some(Self { above, pieces })
    }

    fn covers(&self, poly: &[Point3]) -> bool {
        all_inside(poly, &self.above) == Some(true) && covered_by_union(poly, &self.pieces)
    }
}
