//! The continuous spiral's arc fit (#5584): where the spiral's chorded
//! stations ride ONE circle about the stated axis at one radius - a
//! revolution part's own helix - consecutive stations emit as G2/G3
//! arcs in the axis-aligned plane, the axial coordinate riding linear
//! in the sweep (the helix law of `cl::moves`), each sweep under half
//! a turn so no arc reaches its own zero-sweep whole circle. Anywhere
//! else - an oval, a lobed cam, a radius that changes along the wind,
//! an axis off the world lines - the stations stay straight chords.
//! Every emitted arc, like every chord, is proved against every facet
//! by the swept-ball guard.
//!
//! Provenance: G2/G3 helical interpolation per RS-274 / ISO 6983 (the
//! cl arc module's own plane and direction convention); the fit is
//! this codebase's own chord-budget law. No vendor material consulted.

use crate::cl::ArcPlane;
use crate::geo2d::Point2;
use crate::geometry::Point3;

use super::axis::Axis;
use super::rotary_flow_unwrap::TAU;

/// One fitted emission step: the station index it travels TO, and the
/// arc it rides (`None`: the straight chord). The first step travels
/// to station 1, the last to the final station.
pub(super) struct FitStep {
    pub to: usize,
    pub arc: Option<(Point2, bool, ArcPlane)>,
}

/// The arc plane the stated axis supports, with the circle center in
/// the plane's word order: a world-Z axis turns in XY, an X axis in
/// YZ, a Y axis in XZ. Any other direction states no arc.
fn plane_of(ax: &Axis) -> Option<(ArcPlane, Point2)> {
    let d = ax.dir;
    let o = ax.origin;
    let aligned = |c: f64| (c.abs() - 1.0).abs() < 1e-9;
    if aligned(d.z) {
        Some((ArcPlane::Xy, Point2::new(o.x, o.y)))
    } else if aligned(d.x) {
        Some((ArcPlane::Yz, Point2::new(o.y, o.z)))
    } else if aligned(d.y) {
        Some((ArcPlane::Xz, Point2::new(o.x, o.z)))
    } else {
        None
    }
}

/// The fitted emission steps over `centers`: arc runs where the
/// stations ride one circle at one radius within the chord budget
/// `tol`, lines everywhere else. The sweep cap keeps an arc's own
/// chord dip plus the pose-blend drift (`rotary_flow_guard`'s
/// interpolated-axis bound, `tool_r` the ball radius) inside the
/// budget - the same law that spaces the pass chords.
pub(super) fn fit(ax: &Axis, centers: &[Point3], tol: f64, tool_r: f64) -> Vec<FitStep> {
    let n = centers.len();
    let Some((plane, center)) = plane_of(ax).filter(|_| n >= 2) else {
        return (1..n.max(1)).map(|to| FitStep { to, arc: None }).collect();
    };
    let mut out = Vec::with_capacity(n - 1);
    let mut i = 0;
    while i + 1 < n {
        // The in-plane circle read of a station about the axis's own
        // center: the word-order center through the plane's own
        // `center_uv` - a hand swap of the pair reads one plane's
        // coordinates in another's order (an XZ center is (x, z) in
        // words but (z, x) in the right-handed (u, v) frame).
        let (cu, cv) = plane.center_uv(center);
        let read = |k: usize| {
            let (u, v, w) = plane.uvw(centers[k]);
            (
                ((u - cu).powi(2) + (v - cv).powi(2)).sqrt(),
                (v - cv).atan2(u - cu),
                w,
            )
        };
        let (r0, th0, w0) = read(i);
        if !(r0.is_finite() && r0 > 1e-9 && th0.is_finite()) {
            out.push(FitStep {
                to: i + 1,
                arc: None,
            });
            i += 1;
            continue;
        }
        // The arc may stand only a quarter of the chord budget off its
        // stations (the rest buys the chord flattening and the pose
        // drift the guard demands), and may span only the sweep whose
        // pose blend stays inside that quarter: the drift is
        // `tool_r * (1 - cos(phi / 2))`.
        let gate = 0.25 * tol;
        let phi_max = 2.0 * ((1.0 - gate / tool_r.max(1e-9)).clamp(-1.0, 1.0)).acos();
        // Strictly under half a turn: a sweep at or over PI folds into
        // (-PI, PI] below and flips the direction it states - and a
        // budget that loose (tol over 4 tool radii) buys no real arc
        // anyway.
        let phi_max = phi_max.min(std::f64::consts::PI * (1.0 - 1e-9));
        // Grow the run while every station keeps the radius, the
        // in-plane sweep stays under the cap and the direction holds.
        let mut j = i + 1;
        let mut th_prev = th0;
        let mut ccw: Option<bool> = None;
        while j < n {
            let (rj, thj_raw, _) = read(j);
            if !(rj.is_finite() && (rj - r0).abs() <= gate) {
                break;
            }
            let d = (thj_raw - th_prev).rem_euclid(TAU);
            let d = if d > std::f64::consts::PI { d - TAU } else { d };
            if !d.is_finite() || d.abs() < 1e-12 || (th_prev - th0 + d).abs() > phi_max {
                break;
            }
            let dir = d > 0.0;
            if ccw.is_some_and(|c| c != dir) {
                break;
            }
            ccw = Some(dir);
            th_prev += d;
            j += 1;
        }
        if j == i + 1 {
            out.push(FitStep {
                to: i + 1,
                arc: None,
            });
            i += 1;
            continue;
        }
        // Shrink the run until the arc's axial ride (linear in the
        // sweep) keeps every station within the chord budget - a chain
        // vertex's own v kink ends the run there. The run's stations
        // are `i ..= j - 1`: station `j` is the one that broke a gate.
        let run_end = (i + 2..=j.saturating_sub(1))
            .rev()
            .find(|&e| axial_rides_linear(centers, plane, center, i, e, th0, w0, gate))
            .unwrap_or(i + 1);
        let (_, th_e, _) = read(run_end);
        let d = (th_e - th0).rem_euclid(TAU);
        let d = if d > std::f64::consts::PI { d - TAU } else { d };
        if d.abs() < 1e-6 {
            out.push(FitStep {
                to: run_end,
                arc: None,
            });
        } else {
            out.push(FitStep {
                to: run_end,
                arc: Some((center, d > 0.0, plane)),
            });
        }
        i = run_end;
    }
    out
}

/// Does the arc from station `i` to station `e` - one circle about
/// `center` in `plane`, its axial coordinate linear in the sweep -
/// keep every station between within `tol`?
#[allow(clippy::too_many_arguments)] // one run's flat read
fn axial_rides_linear(
    centers: &[Point3],
    plane: ArcPlane,
    center: Point2,
    i: usize,
    e: usize,
    th0: f64,
    w0: f64,
    tol: f64,
) -> bool {
    let read = |k: usize| {
        let (cu, cv) = plane.center_uv(center);
        let (u, v, w) = plane.uvw(centers[k]);
        ((v - cv).atan2(u - cu), w)
    };
    let (th_e, w_e) = read(e);
    let sweep = (th_e - th0).rem_euclid(TAU);
    let sweep = if sweep > std::f64::consts::PI {
        sweep - TAU
    } else {
        sweep
    };
    if sweep.abs() < 1e-12 {
        return true;
    }
    (i + 1..e).all(|k| {
        let (thk, wk) = read(k);
        let d = (thk - th0).rem_euclid(TAU);
        let d = if d > std::f64::consts::PI { d - TAU } else { d };
        let want = w0 + (w_e - w0) * (d / sweep);
        (wk - want).abs() <= tol
    })
}

/// The arc's start angle and SIGNED sweep from `from` to `to` about
/// `center` (word order) in `plane`: the angle the travel starts at,
/// and the sweep it carries with its own direction's sign (positive
/// for the ccw sense, negative for cw). `None` for a degenerate arc -
/// zero sweep or a non-finite read.
fn arc_read(
    from: Point3,
    to: Point3,
    center: Point2,
    ccw: bool,
    plane: ArcPlane,
) -> Option<(f64, f64)> {
    let (cu, cv) = plane.center_uv(center);
    let (u0, v0, _) = plane.uvw(from);
    let (u1, v1, _) = plane.uvw(to);
    let a0 = (v0 - cv).atan2(u0 - cu);
    let a1 = (v1 - cv).atan2(u1 - cu);
    let mut d = if ccw { a1 - a0 } else { a0 - a1 };
    if !d.is_finite() {
        return None;
    }
    d = d.rem_euclid(TAU);
    if d <= 1e-12 {
        return None;
    }
    Some((a0, if ccw { d } else { -d }))
}

/// The fractions in (0, 1) where the arc from `from` to `to` about
/// `center` (word order) in `plane` crosses a Z extremum - the top or
/// bottom of its circle, where a posed vertical arc stops being one
/// G2/G3-with-Z reading (`cl::plane`'s own split law, spelled for the
/// emitter: the split vertex must carry the pose the station holds,
/// not the run's end pose). Empty for XY arcs - Z never turns inside
/// one - and for arcs whose extrema sit at (or past) their endpoints.
pub(super) fn z_extremum_fractions(
    from: Point3,
    to: Point3,
    center: Point2,
    ccw: bool,
    plane: ArcPlane,
) -> Vec<f64> {
    let angles: &[f64] = match plane {
        ArcPlane::Xy => return Vec::new(),
        ArcPlane::Xz => &[0.0, std::f64::consts::PI],
        ArcPlane::Yz => &[0.5 * std::f64::consts::PI, 1.5 * std::f64::consts::PI],
    };
    let Some((a0, d)) = arc_read(from, to, center, ccw, plane) else {
        return Vec::new();
    };
    let mut fs: Vec<f64> = angles
        .iter()
        .filter_map(|&te| {
            // The directed read from the start angle to the extremum,
            // over the signed sweep: a fraction in the travel's own
            // direction, whatever way the wind runs.
            let de = te - a0;
            let de = if d > 0.0 {
                de.rem_euclid(TAU)
            } else {
                (a0 - te).rem_euclid(TAU)
            };
            let f = de / d.abs();
            (f > 1e-9 && f < 1.0 - 1e-9).then_some(f)
        })
        .collect();
    fs.sort_by(f64::total_cmp);
    fs
}

/// The arc's point at sweep fraction `f` (0 = `from`, 1 = `to`), the
/// normal coordinate linear in the sweep - `cl`'s own `point_at`
/// reading, spelled for the emitter's split (the run's stations ride
/// one circle by the fit's own gate, so the endpoints state it). The
/// sweep fraction rides the TRAVEL's own direction: `th` walks `a0`
/// by the signed sweep, never the magnitude alone.
pub(super) fn arc_point(
    from: Point3,
    to: Point3,
    center: Point2,
    ccw: bool,
    plane: ArcPlane,
    f: f64,
) -> Point3 {
    let (cu, cv) = plane.center_uv(center);
    let (u0, v0, w0) = plane.uvw(from);
    let (u1, v1, w1) = plane.uvw(to);
    let Some((a0, d)) = arc_read(from, to, center, ccw, plane) else {
        return from;
    };
    let th = a0 + d * f;
    // The circle the CL's own read states: the larger end radius,
    // `cl::sweep`'s law - the emitted arc is the one those endpoints
    // reconstruct.
    let rad = (((u0 - cu).powi(2) + (v0 - cv).powi(2)).sqrt())
        .max(((u1 - cu).powi(2) + (v1 - cv).powi(2)).sqrt());
    plane.point(
        cu + rad * th.cos(),
        cv + rad * th.sin(),
        w0 + (w1 - w0) * f,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p3(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    #[test]
    fn a_loose_budget_never_folds_a_sweep_past_half_a_turn() {
        // tol 12 at tool radius 1 would read phi_max = 2 PI unclamped:
        // a run that accumulated 1.3 turns folded into (-PI, PI] and
        // flipped the direction it stated - an arc emitted the wrong
        // way round. The clamp keeps every stated sweep under PI.
        let ax = Axis {
            origin: Point3::ZERO,
            dir: p3(1.0, 0.0, 0.0),
        };
        // One full revolution of ball centers on a radius-10 circle
        // about the X axis, the station riding linear in the sweep (a
        // revolution part's own helix), 72 stations.
        let n = 72;
        let centers: Vec<Point3> = (0..=n)
            .map(|k| {
                let th = TAU * k as f64 / n as f64;
                p3(0.5 * th / TAU, 10.0 * th.cos(), 10.0 * th.sin())
            })
            .collect();
        let steps = fit(&ax, &centers, 12.0, 1.0);
        let mut arcs = 0usize;
        let mut from_i = 0usize;
        for step in &steps {
            let Some((center, ccw, plane)) = step.arc else {
                from_i = step.to;
                continue;
            };
            arcs += 1;
            let (cu, cv) = plane.center_uv(center);
            let angle = |q: Point3| {
                let (u, v, _) = plane.uvw(q);
                (v - cv).atan2(u - cu)
            };
            let (a0, a1) = (angle(centers[from_i]), angle(centers[step.to]));
            let d = if ccw { a1 - a0 } else { a0 - a1 };
            let d = d.rem_euclid(TAU);
            assert!(
                d < std::f64::consts::PI + 1e-6,
                "an arc stated a sweep of {d:.6} rad - folded past half a turn"
            );
            // The stated sweep is the run stations' own advance, not
            // its fold: an arc emitted the short way round while the
            // stations walked the long way cuts the wrong wind.
            let mut advance = 0.0f64;
            let mut prev_th = angle(centers[from_i]);
            for q in &centers[from_i + 1..=step.to] {
                let th = angle(*q);
                let s = th - prev_th;
                let s = if s > std::f64::consts::PI {
                    s - TAU
                } else if s < -std::f64::consts::PI {
                    s + TAU
                } else {
                    s
                };
                advance += s;
                prev_th = th;
            }
            assert!(
                (d - advance.abs()).abs() < 1e-6,
                "an arc stated {d:.6} rad of sweep for a run that advanced {:.6} rad",
                advance.abs()
            );
            from_i = step.to;
        }
        assert!(arcs > 0, "the revolution part's wind rode no arcs");
    }
}
