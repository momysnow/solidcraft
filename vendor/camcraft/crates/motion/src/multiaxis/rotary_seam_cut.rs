//! The rotary wrap's cut seam (issue #5794): where no azimuth passes the
//! turned-seam law ([`super::rotary_seam::seam_columns`], two alike
//! meridian columns) because the mesh is unstructured - a CAD kernel's
//! triangulation of a trimmed cylinder puts every vertex at its own
//! azimuth - the wrap CUTS the mesh on one meridian section in a plain
//! band and splits the development there.
//!
//! The law is not loosened: a ragged seam is still never wrapped (PR
//! #210's review: its cover ends read another lap's metal as air). The
//! seam is MADE straight instead. Every facet that straddles the section
//! at ψ is split on the half-plane through the axis at ψ, each crossing
//! point computed once for its world edge (endpoints in one fixed order),
//! so both facets on an edge get the same point bit for bit and the
//! pieces weld. The mesh's surface does not move; only its triangulation
//! changes. Every seam edge then lies on the one column ψ, the two cover
//! ends are the same section one period apart, and the curtains are the
//! meridian wall they are on a revolve.
//!
//! ψ is taken only where EVERY facet it would cut is plain: a facet of
//! the outer skin (three vertices on the work's largest radius, within
//! [`PLAIN_TOL`]) or a facet standing at one station (an end cap). The
//! section there is the bar's own rectangle - no pocket floor, flat,
//! keyway or smaller diameter - so the curtain under it hides nothing.
//! Of the plain sections the wrap takes the one farthest from any that
//! is not: the middle of the widest plain band. A facet spread over half
//! a turn or more is never cut, with one exception made exact first: the
//! end-cap facet a fitted axis passes through (the fit stands microns off
//! the cap's own centre vertex) gets the axis point put into it
//! ([`pierced`]), so it is the cap fan's three wedges. The cut sheet is
//! then judged by its own law ([`straight`]) before anything is cut in
//! metal: no facet left across the branch, no edge open or on the wrong
//! lap, every seam edge on the one column, the sheet one period wide.
//! Anything else keeps the refusal. A piece's vertex ON the section reads
//! azimuth +π or -π by rounding alone, so each piece states its cover end
//! ([`Lap`]); laid without that the pieces ride either end, the law
//! refuses the sheet, and wrapped regardless it puts tips in the part
//! (measured on #5794's drum).
//!
//! Provenance: splitting a triangle mesh by a plane (edge-plane
//! intersection, one point per shared edge) from standard
//! computational-geometry texts; the development of a cylinder cut along
//! one meridian from differential-geometry texts; composed on this
//! crate's own wrap map. No vendor material.

use crate::geometry::{Point3, Triangle};
use crate::machining2d::GenError;

use super::axis;
use super::rotary_seam;
use super::rotary_seam_angle::{self, arc_dist, candidates, nearest, shortest_arc, COL_TOL};
use super::rotary_sheet::{self, polar, Basis, Lap, Sheet};

const TAU: f64 = std::f64::consts::TAU;
const PI: f64 = std::f64::consts::PI;
/// A facet is on the outer skin when its radii are within this fraction
/// of the work's largest radius of it, and stands at one station when
/// its stations are within the same length of each other. Not float
/// noise: a FITTED axis stands microns off a meshed part's true one (6 um
/// on #5794's D50 drum, meshed at a 5 um chord), so the skin's radii
/// read that far apart. A facet wholly inside a shell this thin holds no
/// feature a tool enters (25 um deep on that drum).
const PLAIN_TOL: f64 = 1e-3;
/// The least barycentric weight of the axis point in a cap facet it is
/// put into: under this the axis meets the facet's rim, and the split
/// would leave a sliver.
const INSIDE: f64 = 1e-9;
/// How far (as a fraction of the period) a cut seam's edges may stand
/// off its column: float rounding of the azimuth, nothing more.
const COLUMN_TOL: f64 = 1e-9;

/// The developed sheet of `facets` and the basis it is laid about: the
/// default seam where that is turned, else a seam angle that is (#226),
/// else a seam cut in a plain band (#5794), else the seam refusal.
pub(super) fn sheet(
    facets: &[Triangle],
    ax: &axis::Axis,
    basis: Basis,
    rho_ref: f64,
    rho_eps: f64,
    rho_max: f64,
) -> Result<(Sheet, Basis), GenError> {
    let sheet = rotary_sheet::lay(facets, ax, basis, rho_ref, rho_eps);
    let Some(n) = rotary_seam::seam_columns(&sheet.seam_cols, rho_max) else {
        return Ok((sheet, basis));
    };
    if let Some(delta) = rotary_seam_angle::turned_seam(facets, ax, basis, rho_eps, rho_max)? {
        let turned = basis.turned(ax.dir, delta);
        let sheet = rotary_sheet::lay(facets, ax, turned, rho_ref, rho_eps);
        return match rotary_seam::seam_columns(&sheet.seam_cols, rho_max) {
            Some(n) => Err(rotary_seam::seam_refusal(n, false)),
            None => Ok((sheet, turned)),
        };
    }
    let refusal = || rotary_seam::seam_refusal(n, true);
    let Some(cut) = cut_seam(facets, ax, basis, rho_eps, rho_max) else {
        return Err(refusal());
    };
    let turned = basis.turned(ax.dir, cut.delta);
    let sheet = rotary_sheet::lay_cut(&cut.facets, &cut.laps, ax, turned, rho_ref, rho_eps);
    if rotary_seam::refuse_open(&cut.facets).is_err() || !straight(&sheet, rho_ref) {
        return Err(refusal());
    }
    Ok((sheet, turned))
}

/// A mesh cut on one meridian section.
pub(super) struct CutSeam {
    /// The turn that puts the basis' ±π branch on the section.
    pub(super) delta: f64,
    /// The work's facets, each straddler of the section split on it.
    pub(super) facets: Vec<Triangle>,
    /// The cover end of each facet of `facets`.
    pub(super) laps: Vec<Lap>,
}

/// Cut `facets` on the meridian section in the middle of the widest plain
/// band, or `None` when no section is plain (or a cut would not be exact).
pub(super) fn cut_seam(facets: &[Triangle], ax: &axis::Axis, b: Basis, rho_eps: f64, scale: f64) -> Option<CutSeam> {
    let tol = PLAIN_TOL * scale;
    let facets = &pierced(facets, ax, b, rho_eps, tol)?;
    // Every vertex's (azimuth in [0, 2π), station, radius); the off-axis ones.
    let read: Vec<[(f64, f64, f64); 3]> = facets
        .iter()
        .map(|t| {
            [t.a, t.b, t.c].map(|q| {
                let (th, v, rho) = polar(ax, b, rho_eps, q);
                (th.rem_euclid(TAU), v, rho)
            })
        })
        .collect();
    let polys: Vec<Vec<(f64, f64, f64)>> = read.iter().map(|r| r.iter().copied().filter(|p| p.2 > rho_eps).collect()).collect();
    let cands = candidates(&polys);
    if cands.is_empty() {
        return None;
    }
    // A candidate inside the arc of a facet that is not plain is barred
    // (a difference array over the sorted candidates).
    let mut bar = vec![0i64; cands.len() + 1];
    let mut mark = |lo: usize, hi: usize| {
        if lo < hi {
            if let Some(x) = bar.get_mut(lo) {
                *x += 1;
            }
            if let Some(x) = bar.get_mut(hi) {
                *x -= 1;
            }
        }
    };
    for (r, vs) in read.iter().zip(&polys) {
        let Some((start, len)) = shortest_arc(vs) else { continue };
        if len >= PI - COL_TOL {
            return None; // spread over half a turn: never cut
        }
        if plain(r, rho_eps, scale, tol) {
            continue;
        }
        let end = start + len;
        mark(cands.partition_point(|&c| c <= start), cands.partition_point(|&c| c < end.min(TAU)));
        if end > TAU {
            mark(0, cands.partition_point(|&c| c < end - TAU));
        }
    }
    let mut depth = 0i64;
    let barred: Vec<bool> = bar.iter().take(cands.len()).map(|d| {
        depth += d;
        depth > 0
    }).collect();
    let refused: Vec<f64> = cands.iter().zip(&barred).filter(|(_, no)| **no).map(|(c, _)| *c).collect();
    // The plain candidate farthest from any barred one; a tie goes to the
    // one nearest the default seam (π), then the lower azimuth - the
    // turned-seam search's own order.
    let mut best: Option<(f64, f64, f64)> = None;
    for (&psi, _) in cands.iter().zip(&barred).filter(|(_, no)| !**no) {
        let (clear, off) = (nearest(&refused, psi), arc_dist(psi, PI));
        let better = match best {
            None => true,
            // `==` first: two candidates with nothing barred are both
            // infinitely clear, and their difference is not a number.
            Some((bc, boff, _)) => clear > bc + COL_TOL || ((clear == bc || (clear - bc).abs() <= COL_TOL) && off < boff - COL_TOL),
        };
        if better {
            best = Some((clear, off, psi));
        }
    }
    let psi = best?.2;

    // The section's half-plane: `d` points along it, `n` across it the
    // way the azimuth grows.
    let (sn, cs) = psi.sin_cos();
    let mix = |p: f64, q: f64| Point3::new(b.e1.x * p + b.e2.x * q, b.e1.y * p + b.e2.y * q, b.e1.z * p + b.e2.z * q);
    let knife = Knife { o: ax.origin, d: mix(cs, sn), n: mix(-sn, cs), rho_eps };
    let mut out = Vec::with_capacity(facets.len() + 64);
    let mut laps = Vec::with_capacity(facets.len() + 64);
    for (t, r) in facets.iter().zip(&read) {
        // Each vertex's side of the section: its azimuth from ψ in
        // [-π, π), `None` on the axis.
        let rel = r.map(|(th, _, rho)| (rho > rho_eps).then(|| (th - psi + PI).rem_euclid(TAU) - PI));
        let (lo, hi) = rel.iter().flatten().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), a| (lo.min(*a), hi.max(*a)));
        if !(lo < 0.0 && hi > 0.0 && hi - lo < PI) {
            out.push(*t);
            laps.push(Lap::Free);
            continue;
        }
        let lap = |a: f64| if a > 0.0 { Lap::Low } else { Lap::High };
        let w = [t.a, t.b, t.c];
        let mut piece = |a: Point3, b: Point3, c: Point3, l: Lap| {
            out.push(Triangle::new(a, b, c));
            laps.push(l);
        };
        match rel {
            [Some(a0), Some(a1), Some(a2)] => {
                if a0 == 0.0 || a1 == 0.0 || a2 == 0.0 {
                    return None;
                }
                // The vertex alone on its side leads; the winding stays.
                let k = if (a1 > 0.0) == (a2 > 0.0) {
                    0
                } else if (a0 > 0.0) == (a2 > 0.0) {
                    1
                } else {
                    2
                };
                let (p, q, s) = (w[k], w[(k + 1) % 3], w[(k + 2) % 3]);
                let (ap, aq) = ([a0, a1, a2][k], [a0, a1, a2][(k + 1) % 3]);
                let (m1, m2) = (knife.cross(p, q)?, knife.cross(p, s)?);
                piece(p, m1, m2, lap(ap));
                piece(m1, q, s, lap(aq));
                piece(m1, s, m2, lap(aq));
            }
            // One vertex on the axis: the section runs from it to the rim edge.
            [None, Some(a1), Some(_)] | [Some(_), None, Some(a1)] | [Some(a1), Some(_), None] => {
                if a1 == 0.0 {
                    return None;
                }
                let k = rel.iter().position(Option::is_none)?;
                let (a, q, s) = (w[k], w[(k + 1) % 3], w[(k + 2) % 3]);
                let m = knife.cross(q, s)?;
                piece(a, q, m, lap(a1));
                piece(a, m, s, lap(-a1));
            }
            _ => return None,
        }
    }
    Some(CutSeam { delta: psi - PI, facets: out, laps })
}

/// `facets` with the axis put into every end-cap facet it passes through.
/// A fitted axis misses a cap's own centre vertex by microns, so one cap
/// facet holds the axis inside it: its azimuths spread over half a turn
/// or more, and no development of it as one triangle is the wall it is.
/// Split at the axis point into three, each piece is the cap fan's wedge
/// ([`rotary_sheet::lay`]'s rectangle law). `None` when a facet spread
/// that wide is not a cap, or the axis meets its rim.
fn pierced(facets: &[Triangle], ax: &axis::Axis, b: Basis, rho_eps: f64, tol: f64) -> Option<Vec<Triangle>> {
    let mut out = Vec::with_capacity(facets.len() + 8);
    for t in facets {
        let r = [t.a, t.b, t.c].map(|q| {
            let (th, v, rho) = polar(ax, b, rho_eps, q);
            (th.rem_euclid(TAU), v, rho)
        });
        let off: Vec<(f64, f64, f64)> = r.iter().copied().filter(|p| p.2 > rho_eps).collect();
        if !shortest_arc(&off).is_some_and(|(_, len)| len >= PI - COL_TOL) {
            out.push(*t);
            continue;
        }
        if off.len() < 3 || !level(&r, tol) {
            return None;
        }
        // Where the axis meets the facet's plane, and its barycentric
        // weights there (each a sub-triangle's share of the facet).
        let nf = (t.b - t.a).cross(t.c - t.a);
        let (nn, un) = (nf.dot(nf), ax.dir.dot(nf));
        if !(nn > 0.0 && un.abs() > 0.0) {
            return None;
        }
        let k = (t.a - ax.origin).dot(nf) / un;
        let o = Point3::new(ax.origin.x + ax.dir.x * k, ax.origin.y + ax.dir.y * k, ax.origin.z + ax.dir.z * k);
        let share = |p: Point3, q: Point3| (p - o).cross(q - o).dot(nf) / nn;
        let inside = [share(t.b, t.c), share(t.c, t.a), share(t.a, t.b)].iter().all(|w| w.is_finite() && *w > INSIDE);
        if !inside || polar(ax, b, rho_eps, o).2 > rho_eps {
            return None;
        }
        out.extend([Triangle::new(o, t.a, t.b), Triangle::new(o, t.b, t.c), Triangle::new(o, t.c, t.a)]);
    }
    Some(out)
}

/// Does the facet stand at one station (an end cap)?
fn level(r: &[(f64, f64, f64); 3], tol: f64) -> bool {
    let (v_lo, v_hi) = r.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p.1), hi.max(p.1)));
    v_hi - v_lo <= tol
}

/// Is the facet plain: on the outer skin (every vertex on the work's
/// largest radius `scale`) or standing at one station (an end cap)?
fn plain(r: &[(f64, f64, f64); 3], rho_eps: f64, scale: f64, tol: f64) -> bool {
    let skin = r.iter().all(|&(_, _, rho)| rho > rho_eps && (rho - scale).abs() <= tol);
    skin || level(r, tol)
}

/// The meridian half-plane the mesh is cut on.
struct Knife {
    o: Point3,
    d: Point3,
    n: Point3,
    rho_eps: f64,
}

impl Knife {
    /// Where the world edge `p`-`q` crosses the half-plane: computed from
    /// the endpoints in one fixed order, so the two facets sharing the
    /// edge get one point. `None` unless the ends stand strictly either
    /// side and the point is a finite one on the section's own half.
    fn cross(&self, p: Point3, q: Point3) -> Option<Point3> {
        let first = [p.x, p.y, p.z].iter().zip([q.x, q.y, q.z]).map(|(a, b)| a.total_cmp(&b)).find(|o| o.is_ne());
        let (a, b) = if first == Some(std::cmp::Ordering::Greater) { (q, p) } else { (p, q) };
        let (sa, sb) = ((a - self.o).dot(self.n), (b - self.o).dot(self.n));
        let either_side = sa * sb < 0.0;
        if !either_side {
            return None;
        }
        let t = sa / (sa - sb);
        if !(t > 0.0 && t < 1.0) {
            return None;
        }
        let m = Point3::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t);
        let along = (m - self.o).dot(self.d);
        (m.x.is_finite() && m.y.is_finite() && m.z.is_finite() && along > self.rho_eps).then_some(m)
    }
}

/// The cut seam's law: is the sheet laid from a cut mesh split on ONE
/// straight column? No facet is left across the branch, no edge is open
/// or developed on the wrong lap, there is a seam, each of its edges
/// stands on the branch column at both cover ends, and the first copy is
/// one period wide.
pub(super) fn straight(sheet: &Sheet, rho_ref: f64) -> bool {
    let (half, period) = (PI * rho_ref, TAU * rho_ref);
    let tol = COLUMN_TOL * period.abs().max(1.0);
    let seam = rotary_seam::seam_edges(&sheet.edges, period);
    let on = |p: Point3, s: f64| (p.x - s).abs() <= tol;
    sheet.seam_cols.is_empty()
        && seam.loose == 0
        && !seam.cut.is_empty()
        && seam.cut.iter().all(|(lo, hi)| on(lo.0, -half) && on(lo.1, -half) && on(hi.0, half) && on(hi.1, half))
        && sheet.s_lo >= -half - tol
        && sheet.s_hi <= half + period + tol
}

#[cfg(test)]
mod tests {
    use super::*;

    fn z_axis() -> (axis::Axis, Basis) {
        let ax = axis::Axis { origin: Point3::new(0.0, 0.0, 0.0), dir: Point3::new(0.0, 0.0, 1.0) };
        (ax, Basis { e1: Point3::new(1.0, 0.0, 0.0), e2: Point3::new(0.0, 1.0, 0.0) })
    }

    #[test]
    fn an_edge_crosses_the_section_at_one_point_from_either_end() {
        // The half-plane at azimuth 0 (the +x side of the xz plane).
        let k = Knife { o: Point3::new(0.0, 0.0, 0.0), d: Point3::new(1.0, 0.0, 0.0), n: Point3::new(0.0, 1.0, 0.0), rho_eps: 1e-12 };
        let (p, q) = (Point3::new(3.1, -0.7, 1.3), Point3::new(2.9, 0.33, -4.1));
        let (m, w) = (k.cross(p, q).expect("crosses"), k.cross(q, p).expect("crosses"));
        assert!(m.x.to_bits() == w.x.to_bits() && m.y.to_bits() == w.y.to_bits() && m.z.to_bits() == w.z.to_bits(), "{m:?} {w:?}");
        assert!(m.y.abs() < 1e-15 && m.x > 2.9 && m.x < 3.1, "{m:?}");
        // The far half of the plane, and an edge on one side, are no crossing.
        assert!(k.cross(Point3::new(-3.0, -1.0, 0.0), Point3::new(-3.0, 1.0, 0.0)).is_none());
        assert!(k.cross(Point3::new(3.0, 0.5, 0.0), Point3::new(3.0, 1.0, 0.0)).is_none());
    }

    #[test]
    fn the_axis_is_put_into_the_cap_facet_it_passes_through() {
        let (ax, b) = z_axis();
        let cap = Triangle::new(Point3::new(2.0, -1.0, 5.0), Point3::new(-1.0, 3.0, 5.0), Point3::new(-2.0, -2.0, 5.0));
        let side = Triangle::new(Point3::new(2.0, -1.0, 5.0), Point3::new(2.0, 1.0, 5.0), Point3::new(2.0, 1.0, 0.0));
        let out = pierced(&[cap, side], &ax, b, 1e-12, 1e-3).expect("a cap");
        assert_eq!(out.len(), 4, "three wedges and the facet left alone");
        for t in out.iter().take(3) {
            assert!(t.a.x.abs() < 1e-12 && t.a.y.abs() < 1e-12 && (t.a.z - 5.0).abs() < 1e-12, "{t:?}");
        }
        // A facet round the axis that is not a cap is never split.
        let cone = Triangle::new(Point3::new(2.0, -1.0, 5.0), Point3::new(-1.0, 3.0, 6.0), Point3::new(-2.0, -2.0, 5.0));
        assert!(pierced(&[cone], &ax, b, 1e-12, 1e-3).is_none());
    }

    #[test]
    fn a_facet_under_the_skin_is_not_plain() {
        let at = |rho: f64, v: f64| (0.0, v, rho);
        assert!(plain(&[at(25.0, 0.0), at(25.0, 9.0), at(24.99, 4.0)], 1e-12, 25.0, 0.025));
        assert!(!plain(&[at(25.0, 0.0), at(25.0, 9.0), at(24.9, 4.0)], 1e-12, 25.0, 0.025), "a 0.1 deep facet");
        assert!(plain(&[at(25.0, 7.0), at(3.0, 7.0), at(0.0, 7.0)], 1e-12, 25.0, 0.025), "an end cap's fan");
    }
}
