//! Clip a facet against convex support planes. Provenance: Sutherland-Hodgman
//! polygon clipping, shared by the posed-tool collision checks.

use crate::geometry::{Point3, Triangle};

/// Upper bound on remainder polygon fragments when subtracting a union of
/// convex excuse pieces; exceeding it fails closed (not excused).
const MAX_REMAINDER: usize = 256;

#[derive(Clone, Copy)]
pub(super) struct Plane {
    pub(super) n: Point3,
    pub(super) d: f64,
}

fn push_unique(out: &mut Vec<Point3>, q: Point3) {
    if out.last().is_none_or(|&last| last != q) {
        out.push(q);
    }
}

/// Clip a convex polygon to one halfspace (`plane.n · x <= plane.d`).
/// `None` means arithmetic could not prove the clip.
pub(super) fn clip_poly(poly: &[Point3], plane: &Plane) -> Option<Vec<Point3>> {
    if !plane.n.is_finite() || !plane.d.is_finite() {
        return None;
    }
    if poly.is_empty() {
        return Some(Vec::new());
    }
    let mut next = Vec::with_capacity(poly.len() + 1);
    let mut prev = *poly.last()?;
    let mut dp = plane.n.dot(prev) - plane.d;
    for &cur in poly {
        let dc = plane.n.dot(cur) - plane.d;
        if !dp.is_finite() || !dc.is_finite() {
            return None;
        }
        if (dp < 0.0 && dc > 0.0) || (dp > 0.0 && dc < 0.0) {
            let denom = dp - dc;
            if !denom.is_finite() || denom == 0.0 {
                return None;
            }
            let delta = cur - prev;
            let t = dp / denom;
            let q = Point3::new(prev.x + t * delta.x, prev.y + t * delta.y, prev.z + t * delta.z);
            if !q.is_finite() {
                return None;
            }
            push_unique(&mut next, q);
        }
        if dc <= 0.0 {
            push_unique(&mut next, cur);
        }
        prev = cur;
        dp = dc;
    }
    if next.len() > 1 && next.first() == next.last() {
        next.pop();
    }
    Some(next)
}

/// True when every vertex of `poly` satisfies every halfspace in `planes`.
/// `None` on non-finite arithmetic.
pub(super) fn all_inside(poly: &[Point3], planes: &[Plane]) -> Option<bool> {
    for plane in planes {
        if !plane.n.is_finite() || !plane.d.is_finite() {
            return None;
        }
        for &v in poly {
            let s = plane.n.dot(v) - plane.d;
            if !s.is_finite() {
                return None;
            }
            if s > 0.0 {
                return Some(false);
            }
        }
    }
    Some(true)
}

/// True when some halfspace plane of a convex piece keeps all of `poly` on
/// its outside (`>= 0`) with at least one vertex strictly outside (`> 0`).
/// `None` on non-finite arithmetic.
fn separated(poly: &[Point3], planes: &[Plane]) -> Option<bool> {
    for plane in planes {
        if !plane.n.is_finite() || !plane.d.is_finite() {
            return None;
        }
        let mut all_ge = true;
        let mut any_gt = false;
        for &v in poly {
            let s = plane.n.dot(v) - plane.d;
            if !s.is_finite() {
                return None;
            }
            if s < 0.0 {
                all_ge = false;
                break;
            }
            if s > 0.0 {
                any_gt = true;
            }
        }
        if all_ge && any_gt {
            return Some(true);
        }
    }
    Some(false)
}

/// True when every point of the convex polygon `poly` lies inside the union
/// of the convex halfspace polyhedra `pieces`. Subtracting each convex piece
/// by sequential halfspace splitting leaves the exact uncovered remainder.
/// Fails closed (`false`) on non-finite arithmetic or fragment overflow.
pub(super) fn covered_by_union(poly: &[Point3], pieces: &[Vec<Plane>]) -> bool {
    if poly.is_empty() {
        return true;
    }
    if !poly.iter().all(|p| p.is_finite()) {
        return false;
    }
    for planes in pieces {
        if all_inside(poly, planes) == Some(true) {
            return true;
        }
    }
    let mut rem: Vec<Vec<Point3>> = vec![poly.to_vec()];
    for planes in pieces {
        let mut next_rem: Vec<Vec<Point3>> = Vec::new();
        for piece in rem {
            let Some(disjoint) = separated(&piece, planes) else {
                return false;
            };
            if disjoint {
                next_rem.push(piece);
                continue;
            }
            let Some(contained) = all_inside(&piece, planes) else {
                return false;
            };
            if contained {
                continue;
            }
            let mut inside = piece;
            for plane in planes {
                if inside.is_empty() {
                    break;
                }
                let Some(in_half) = all_inside(&inside, std::slice::from_ref(plane)) else {
                    return false;
                };
                if in_half {
                    continue;
                }
                let opp = Plane { n: Point3::new(-plane.n.x, -plane.n.y, -plane.n.z), d: -plane.d };
                let Some(out_part) = clip_poly(&inside, &opp) else {
                    return false;
                };
                if !out_part.is_empty() {
                    next_rem.push(out_part);
                    if next_rem.len() > MAX_REMAINDER {
                        return false;
                    }
                }
                let Some(in_part) = clip_poly(&inside, plane) else {
                    return false;
                };
                inside = in_part;
            }
        }
        rem = next_rem;
        if rem.is_empty() {
            return true;
        }
    }
    false
}

/// Clip a triangle to all halfspaces. None means arithmetic could not
/// prove clearance. The vertices of the result stay in boundary order.
pub(super) fn intersection(f: &Triangle, planes: &[Plane]) -> Option<Vec<Point3>> {
    let mut poly = vec![f.a, f.b, f.c];
    for plane in planes {
        if !plane.n.is_finite() || !plane.d.is_finite() {
            return None;
        }
        if poly.is_empty() {
            break;
        }
        poly = clip_poly(&poly, plane)?;
    }
    Some(poly)
}
