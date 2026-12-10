//! Programmed part-contour geometry and inside-corner room law for
//! open-contour control compensation (#5433).
//!
//! Provenance: RS-274 / ISO 6983 G41 / G42 / G40 offset-curve rules
//! (parallel-curve radius trim at inside corners and concentric
//! lead-in/lead-out arcs of radius `R_arc + r` about the cutter-centre
//! lead arc centre). Clean-room model; no vendor material consulted.

use crate::cl::{Move, MoveKind};
use crate::geo2d::Point2;
use crate::geometry::Point3;

use super::arcs::Seg;
use super::contour::{ContourParams, Lead};
use super::contour_comp::refused;
use super::face::GenError;
use super::ring::dist;

/// A vertex turn under this reads as a facet of a tessellated arc,
/// matching [`super::contour_comp_room`].
const ARC_FACET_TURN: f64 = std::f64::consts::FRAC_PI_3;

/// Append the fitted open part contour moves from `s3` to `e3` at `z`.
pub(super) fn push_prog_walk(
    out: &mut Vec<Move>,
    prog_walk: &[Seg],
    s3: Point3,
    e3: Point3,
    z: f64,
    feed: f64,
) {
    let mut at = s3;
    for seg in prog_walk {
        match seg {
            Seg::Line(qs) => {
                for q in qs {
                    let to = Point3::new(q.x, q.y, z);
                    if to != at {
                        out.push(Move::new(MoveKind::Feed, at, to, Some(feed)));
                        at = to;
                    }
                }
            }
            Seg::Arc { center, ccw, to } => {
                let to = Point3::new(to.x, to.y, z);
                if to != at {
                    out.push(Move::new(MoveKind::Feed, at, to, Some(feed)).with_arc(*center, *ccw));
                    at = to;
                }
            }
        }
    }
    if at != e3 {
        out.push(Move::new(MoveKind::Feed, at, e3, Some(feed)));
    }
}

/// Append the programmed lead-in moves from `moves[first].from` to the
/// part contour start `s3`.
#[allow(clippy::too_many_arguments)]
pub(super) fn push_prog_lead_in(
    out: &mut Vec<Move>,
    lead: Lead,
    moves: &[Move],
    first: usize,
    walk_at: usize,
    s3: Point3,
    r: f64,
    tol: f64,
) -> Result<(), GenError> {
    let m_in = moves[first];
    match lead {
        Lead::Perpendicular { .. } | Lead::Linear { .. } => {
            out.push(Move::new(MoveKind::Feed, m_in.from, s3, m_in.feed));
            Ok(())
        }
        Lead::Arc { .. } | Lead::Tangential { .. } => {
            let m_arc = moves[walk_at - 1];
            let Some(arc) = m_arc.arc else {
                return Err(refused("expected a tangent lead-in arc after the straight engage extension"));
            };
            let o = arc.center;
            let from_c = Point2::new(m_arc.from.x, m_arc.from.y);
            let rad_c = dist(from_c, o);
            if rad_c <= 1e-9 {
                return Err(refused("degenerate lead-in arc"));
            }
            let e_arc_p = Point2::new(
                from_c.x + (from_c.x - o.x) / rad_c * r,
                from_c.y + (from_c.y - o.y) / rad_c * r,
            );
            let want_r = rad_c + r;
            let end_r = dist(Point2::new(s3.x, s3.y), o);
            if (end_r - want_r).abs() > tol + 0.02 {
                return Err(refused("programmed lead-in arc does not stay concentric with the cutter path"));
            }
            let p_mid = Point3::new(e_arc_p.x, e_arc_p.y, s3.z);
            out.push(Move::new(MoveKind::Feed, m_in.from, p_mid, m_in.feed));
            out.push(Move::new(MoveKind::Feed, p_mid, s3, m_arc.feed).with_arc(o, arc.ccw));
            Ok(())
        }
        _ => Err(refused("unsupported lead-in shape")),
    }
}

/// Append the programmed lead-out moves from the part contour end `e3`
/// to `moves[last].to`.
#[allow(clippy::too_many_arguments)]
pub(super) fn push_prog_lead_out(
    out: &mut Vec<Move>,
    lead: Lead,
    moves: &[Move],
    out_at: usize,
    last: usize,
    e3: Point3,
    r: f64,
    tol: f64,
) -> Result<(), GenError> {
    let m_out = moves[last];
    match lead {
        Lead::Perpendicular { .. } | Lead::Linear { .. } => {
            out.push(Move::new(MoveKind::Feed, e3, m_out.to, m_out.feed));
            Ok(())
        }
        Lead::Arc { .. } | Lead::Tangential { .. } => {
            let m_arc = moves[out_at];
            let Some(arc) = m_arc.arc else {
                return Err(refused("expected a tangent lead-out arc before the straight cancel extension"));
            };
            let o = arc.center;
            let to_c = Point2::new(m_arc.to.x, m_arc.to.y);
            let rad_c = dist(to_c, o);
            if rad_c <= 1e-9 {
                return Err(refused("degenerate lead-out arc"));
            }
            let q_arc_p = Point2::new(
                to_c.x + (to_c.x - o.x) / rad_c * r,
                to_c.y + (to_c.y - o.y) / rad_c * r,
            );
            let want_r = rad_c + r;
            let start_r = dist(Point2::new(e3.x, e3.y), o);
            if (start_r - want_r).abs() > tol + 0.02 {
                return Err(refused("programmed lead-out arc does not stay concentric with the cutter path"));
            }
            let p_mid = Point3::new(q_arc_p.x, q_arc_p.y, e3.z);
            out.push(Move::new(MoveKind::Feed, e3, p_mid, m_arc.feed).with_arc(o, arc.ccw));
            out.push(Move::new(MoveKind::Feed, p_mid, m_out.to, m_out.feed));
            Ok(())
        }
        _ => Err(refused("unsupported lead-out shape")),
    }
}

/// The inside-corner room law over an open programmed polyline `pts`
/// travelled in direction `pts[0] -> ... -> pts[n-1]`, where the tool
/// stands left under climb (G41) and right under conventional (G42).
pub(super) fn open_corners(pts: &[Point2], p: &ContourParams) -> Result<(), GenError> {
    let n = pts.len();
    if n < 3 {
        return Ok(());
    }
    let r = p.tool_diameter * 0.5;
    let slack = p.tolerance.max(1e-6) + 1e-3;
    let left = p.climb;
    let mut inside = vec![0.0; n];
    for i in 1..n - 1 {
        let (a, b, c) = (pts[i - 1], pts[i], pts[i + 1]);
        let (ux, uy) = (b.x - a.x, b.y - a.y);
        let (vx, vy) = (c.x - b.x, c.y - b.y);
        let cross = ux * vy - uy * vx;
        let dot = ux * vx + uy * vy;
        let ang = cross.abs().atan2(dot);
        if (cross > 0.0) == left && cross != 0.0 {
            inside[i] = ang.min(std::f64::consts::PI - 1e-9);
        }
    }
    for i in 0..n - 1 {
        let (ta, tb) = (inside[i], inside[i + 1]);
        if ta == 0.0 && tb == 0.0 {
            continue;
        }
        let len = dist(pts[i], pts[i + 1]);
        let need = r * ((ta * 0.5).tan() + (tb * 0.5).tan());
        if len + slack >= need {
            continue;
        }
        let at = Point2::new((pts[i].x + pts[i + 1].x) * 0.5, (pts[i].y + pts[i + 1].y) * 0.5);
        if ta > 0.0 && tb > 0.0 && ta < ARC_FACET_TURN && tb < ARC_FACET_TURN {
            let phi = ta.max(tb);
            let rad = len / (2.0 * (phi * 0.5).sin()).max(1e-12);
            return Err(refused(format!(
                "cannot cut the inside corner at ({:.3}, {:.3}): its radius {rad:.3} mm is under the tool's {r:.3} mm - use Compensation: In computer",
                at.x, at.y
            )));
        }
        return Err(refused(format!(
            "cannot cut the inside corner at ({:.3}, {:.3}): its {len:.3} mm edge is shorter than the {need:.3} mm the tool's {r:.3} mm offset needs - use Compensation: In computer",
            at.x, at.y
        )));
    }
    Ok(())
}
