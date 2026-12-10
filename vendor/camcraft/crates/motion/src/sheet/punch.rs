//! The centre punch (#4587): the closed contours that are circles, the
//! circles whose diameter lies in a band, and one mark at each centre -
//! a rapid to the centre, down to the plate, the mark, and back up.
//! Nothing is cut: the path feeds nowhere.
//!
//! Provenance: our own code. The behaviour is public sheet-cutting
//! practice as the SheetCam TNG manual describes it (a plasma drilling
//! operation over the circles between a minimum and a maximum diameter
//! dimples each centre for a later drill; behaviour only). The circle
//! is fitted by least squares: I. Kasa, "A circle fitting procedure
//! and its error analysis", IEEE Trans. Instrum. Meas. 25 (1976) 8-14.

use crate::cl::{lattice, mark_dwell_ok, MarkSet, MoveKind, PathBuilder, PlasmaCut, Toolpath, MAX_MARK_DWELL};
use crate::geo2d::{Loop, Point2};
use crate::geometry::Point3;
use crate::machining2d::GenError;

/// How far a vertex may stand off the fitted circle, mm, and as a share
/// of the radius: the larger of the two is the tolerance.
const VERTEX_TOL: (f64, f64) = (0.01, 0.002);
/// How far an edge's midpoint may stand inside the fitted circle (the
/// chord's sagitta), mm and as a share of the radius. A circle sampled
/// with 13 edges or more passes; a hexagon, or a D shape's chord, does not.
const SAG_TOL: (f64, f64) = (0.05, 0.03);
/// Two centres closer than this are one mark, mm.
const SAME_CENTRE: f64 = 1e-3;
/// The band's ends take a circle this far outside them, mm.
const BAND_TOL: f64 = 1e-6;

/// A closed contour read as a circle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle {
    pub centre: Point2,
    pub diameter: f64,
}

/// Everything the generator reads, as plain numbers (mm, seconds).
#[derive(Clone, Debug, PartialEq)]
pub struct PunchParams {
    /// The band of circle diameters that take a mark, both ends included.
    pub min_diameter: f64,
    pub max_diameter: f64,
    /// How long each mark lasts, seconds.
    pub dwell: f64,
    /// The machine's marking head makes the marks (`false` = the torch).
    pub head: bool,
    /// The torch's kerf width: the record's header states it.
    pub kerf: f64,
    /// The travel plane, and the plane a mark stands at (the plate top).
    pub clearance_z: f64,
    pub mark_z: f64,
}

fn invalid(why: String) -> GenError {
    GenError::Invalid(format!("center punch: {why}"))
}

impl PunchParams {
    /// The door: every refusal of the numbers by name, before any
    /// geometry is read.
    pub fn door(&self) -> Result<(), GenError> {
        if !(self.min_diameter.is_finite() && self.min_diameter >= 0.0) {
            return Err(invalid(format!("the minimum diameter must be zero or more (it is {})", self.min_diameter)));
        }
        if !(self.max_diameter.is_finite() && self.max_diameter > 0.0) {
            return Err(invalid(format!("the maximum diameter must be above zero (it is {})", self.max_diameter)));
        }
        if self.min_diameter > self.max_diameter {
            return Err(invalid(format!(
                "the minimum diameter ({:.3}) is above the maximum ({:.3})",
                self.min_diameter, self.max_diameter
            )));
        }
        if !mark_dwell_ok(self.dwell) {
            return Err(invalid(format!(
                "the dwell must be from 0.001 s to {MAX_MARK_DWELL:.0} s (it is {}) - a mark is a short fire",
                self.dwell
            )));
        }
        if !(self.kerf.is_finite() && self.kerf > 0.0) {
            return Err(invalid(format!("the kerf width must be a positive number (it is {})", self.kerf)));
        }
        if !(self.clearance_z.is_finite() && self.mark_z.is_finite() && self.clearance_z > self.mark_z) {
            return Err(invalid(format!(
                "the clearance height ({}) must be above the plate top ({})",
                self.clearance_z, self.mark_z
            )));
        }
        Ok(())
    }
}

/// Read a closed contour as a circle: the least-squares circle through
/// its vertices, taken only when every vertex lies on it and no edge
/// cuts a corner off it. `None` for every other contour.
#[must_use]
pub fn circle_of(l: &Loop) -> Option<Circle> {
    let pts = l.points();
    let n = pts.len();
    if n < 8 {
        return None;
    }
    let nf = n as f64;
    let (mx, my) = pts.iter().fold((0.0, 0.0), |(x, y), p| (x + p.x / nf, y + p.y / nf));
    // Kasa's fit about the mean: u^2 + v^2 = 2 a u + 2 b v + c.
    let (mut suu, mut suv, mut svv, mut suz, mut svz, mut sz) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for p in pts {
        let (u, v) = (p.x - mx, p.y - my);
        let z = u * u + v * v;
        suu += u * u;
        suv += u * v;
        svv += v * v;
        suz += u * z;
        svz += v * z;
        sz += z;
    }
    let det = suu * svv - suv * suv;
    if !(det.is_finite() && det.abs() > f64::EPSILON * (suu + svv).powi(2).max(f64::MIN_POSITIVE)) {
        return None;
    }
    let a = 0.5 * (suz * svv - svz * suv) / det;
    let b = 0.5 * (svz * suu - suz * suv) / det;
    let r2 = a * a + b * b + sz / nf;
    if !(r2.is_finite() && r2 > 0.0) {
        return None;
    }
    let r = r2.sqrt();
    let centre = Point2::new(mx + a, my + b);
    let off = |p: Point2| ((p.x - centre.x).hypot(p.y - centre.y) - r).abs();
    let vertex_tol = VERTEX_TOL.0.max(VERTEX_TOL.1 * r);
    let sag_tol = SAG_TOL.0.max(SAG_TOL.1 * r);
    for (k, p) in pts.iter().enumerate() {
        let q = pts[(k + 1) % n];
        let mid = Point2::new(0.5 * (p.x + q.x), 0.5 * (p.y + q.y));
        if off(*p) > vertex_tol || off(mid) > sag_tol {
            return None;
        }
    }
    (centre.x.is_finite() && centre.y.is_finite()).then_some(Circle { centre, diameter: 2.0 * r })
}

/// The circles of `loops` whose diameter lies in the band, one for each
/// centre, and the count of circles outside the band and of contours
/// that are not circles.
fn pick(loops: &[Loop], p: &PunchParams) -> (Vec<Circle>, Vec<f64>, usize) {
    let (mut taken, mut outside, mut other): (Vec<Circle>, Vec<f64>, usize) = (Vec::new(), Vec::new(), 0);
    for l in loops {
        let Some(c) = circle_of(l) else {
            other += 1;
            continue;
        };
        if c.diameter < p.min_diameter - BAND_TOL || c.diameter > p.max_diameter + BAND_TOL {
            outside.push(c.diameter);
        } else if !taken.iter().any(|t| (t.centre.x - c.centre.x).hypot(t.centre.y - c.centre.y) < SAME_CENTRE) {
            taken.push(c);
        }
    }
    (taken, outside, other)
}

/// The marks in travel order: from the lowest-left centre, each next
/// mark is the nearest one not yet made (the earlier contour on a tie).
fn order(mut left: Vec<Circle>) -> Vec<Point2> {
    let mut out: Vec<Point2> = Vec::with_capacity(left.len());
    let first = left
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| a.centre.x.total_cmp(&b.centre.x).then(a.centre.y.total_cmp(&b.centre.y)))
        .map(|(i, _)| i);
    let mut next = first;
    while let Some(i) = next {
        let at = left.remove(i).centre;
        // The marks stand on the path lattice, like every stated point.
        out.push(Point2::new(lattice(at.x), lattice(at.y)));
        next = left
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                let d = |c: &Circle| (c.centre.x - at.x).hypot(c.centre.y - at.y);
                d(a).total_cmp(&d(b))
            })
            .map(|(i, _)| i);
    }
    out
}

/// Generate the marking path over `loops` (closed contours, in part
/// XY): one mark at the centre of each circle in the band.
pub fn center_punch(loops: &[Loop], p: &PunchParams) -> Result<Toolpath, GenError> {
    p.door()?;
    if loops.is_empty() {
        return Err(GenError::Empty("center punch: no contour to read a circle from".into()));
    }
    let (taken, outside, other) = pick(loops, p);
    if taken.is_empty() {
        let seen = if outside.is_empty() {
            "no contour is a circle".to_owned()
        } else {
            let lo = outside.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = outside.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            format!("{} circle(s) seen, with diameters {lo:.3}..{hi:.3} mm", outside.len())
        };
        return Err(invalid(format!(
            "no circle with a diameter in {:.3}..{:.3} mm - {seen}",
            p.min_diameter, p.max_diameter
        )));
    }
    let points = order(taken);
    let Some(first) = points.first() else {
        return Err(GenError::Empty("center punch: no mark to make".into()));
    };
    let mut b = PathBuilder::new(Point3::new(first.x, first.y, p.clearance_z));
    let mut set = MarkSet { dwell: p.dwell, head: p.head, at: Vec::with_capacity(points.len()) };
    for q in &points {
        b.push(MoveKind::Rapid, Point3::new(q.x, q.y, p.clearance_z), None);
        b.push(MoveKind::Rapid, Point3::new(q.x, q.y, p.mark_z), None);
        let Some(at) = b.moves_len().checked_sub(1) else {
            return Err(invalid("a mark lays down no move".into()));
        };
        set.at.push(at);
        b.push(MoveKind::Rapid, Point3::new(q.x, q.y, p.clearance_z), None);
    }
    let mut path = b.finish();
    path.notes.push(format!(
        "center punch: {} mark(s) of {:.3} s by the {}, circles {:.3}..{:.3} mm; {} circle(s) outside the band, {} contour(s) that are not circles",
        set.at.len(),
        p.dwell,
        if p.head { "marking head" } else { "torch" },
        p.min_diameter,
        p.max_diameter,
        outside.len(),
        other
    ));
    let rec = PlasmaCut { kerf: p.kerf, auto_feed: true, marks: Some(set), ..PlasmaCut::default() };
    if !rec.is_sane(&path.moves) {
        return Err(invalid("the marks do not sit on the moves - refused".into()));
    }
    path.plasma = Some(rec);
    Ok(path)
}

#[cfg(test)]
#[path = "punch_tests.rs"]
mod tests;
