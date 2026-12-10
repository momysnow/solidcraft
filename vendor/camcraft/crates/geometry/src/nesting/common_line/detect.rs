//! Edge-pair test of common-line cutting (#1447): facing, parallel, one kerf apart.
//! Provenance: plane vector algebra (projection of a segment on the frame of an edge); our own code.

use super::{CommonLineError, GAP_TOLERANCE, PARALLEL_SINE_TOLERANCE, invalid};
use crate::geo2d::{Loop, Point2};

/// One outline edge in its own frame: `dir` along the edge, `out` to the
/// outer side of the part. The two are unit vectors.
pub(super) struct Edge {
    pub start: Point2,
    pub dir: (f64, f64),
    pub out: (f64, f64),
    pub len: f64,
}

/// One part outline: its edges, in outline order, and its bounding box.
pub(super) struct Ring {
    pub id: u64,
    pub edges: Vec<Edge>,
    pub low: Point2,
    pub high: Point2,
}

impl Ring {
    pub(super) fn new(id: u64, outline: &Loop) -> Result<Self, CommonLineError> {
        let pts = outline.points();
        let first = pts.first().ok_or_else(|| invalid(format!("part {id} has no outline")))?;
        let mut area2 = 0.0;
        let (mut low, mut high) = (*first, *first);
        let next = pts.iter().cycle().skip(1);
        for (p, q) in pts.iter().zip(next.clone()) {
            // Relative to the first vertex: a far placement does not cost precision.
            area2 += (p.x - first.x) * (q.y - first.y) - (q.x - first.x) * (p.y - first.y);
            low = Point2::new(low.x.min(p.x), low.y.min(p.y));
            high = Point2::new(high.x.max(p.x), high.y.max(p.y));
        }
        if !area2.is_finite() || area2.abs() <= GAP_TOLERANCE * GAP_TOLERANCE {
            return Err(invalid(format!("the outline of part {id} has no area")));
        }
        // A counter-clockwise outline has its outer side on the right of each edge.
        let turn = if area2 > 0.0 { 1.0 } else { -1.0 };
        let mut edges = Vec::with_capacity(pts.len());
        for (edge, (p, q)) in pts.iter().zip(next).enumerate() {
            let (dx, dy) = (q.x - p.x, q.y - p.y);
            let len = dx.hypot(dy);
            if !len.is_finite() || len <= 0.0 {
                return Err(invalid(format!("edge {edge} of part {id} has no length")));
            }
            let dir = (dx / len, dy / len);
            edges.push(Edge { start: *p, dir, out: (dir.1 * turn, -dir.0 * turn), len });
        }
        Ok(Ring { id, edges, low, high })
    }

    /// The two bounding boxes come closer than `reach`.
    pub(super) fn near(&self, other: &Ring, reach: f64) -> bool {
        self.low.x - reach <= other.high.x
            && other.low.x - reach <= self.high.x
            && self.low.y - reach <= other.high.y
            && other.low.y - reach <= self.high.y
    }
}

/// A common line between two edges: the span on each edge (mm along it) and
/// the kerf centre line, directed along edge `a`.
pub(super) struct Hit {
    pub a: (f64, f64),
    pub b: (f64, f64),
    pub start: Point2,
    pub end: Point2,
    pub gap: f64,
}

/// Why two close facing edges are not a common line. `overlap` is the
/// length on which the two face each other: the longest one names the pair.
pub(super) struct Refusal {
    pub overlap: f64,
    kind: Kind,
}

enum Kind {
    Gap(f64),
    Angle(f64),
}

impl Refusal {
    pub(super) fn name(
        self,
        part_a: u64,
        edge_a: usize,
        part_b: u64,
        edge_b: usize,
        kerf: f64,
    ) -> CommonLineError {
        match self.kind {
            Kind::Gap(gap) => {
                CommonLineError::GapNotOneKerf { part_a, edge_a, part_b, edge_b, gap, kerf }
            }
            Kind::Angle(angle_deg) => {
                CommonLineError::EdgesNotParallel { part_a, edge_a, part_b, edge_b, angle_deg }
            }
        }
    }
}

/// Classify edge `b` of one part against edge `a` of a different part.
/// `Ok(None)`: the two do not face each other, do not overlap along `a`, or
/// stay two kerf widths or more apart.
pub(super) fn classify(a: &Edge, b: &Edge, kerf: f64) -> Result<Option<Hit>, Refusal> {
    if a.out.0 * b.out.0 + a.out.1 * b.out.1 >= 0.0 {
        return Ok(None);
    }
    // The two ends of `b` in the frame of `a`: `s` along the edge, `g` to its outer side.
    let frame = |x: f64, y: f64| {
        let (rx, ry) = (x - a.start.x, y - a.start.y);
        (rx * a.dir.0 + ry * a.dir.1, rx * a.out.0 + ry * a.out.1)
    };
    let (s0, g0) = frame(b.start.x, b.start.y);
    let (s1, g1) = frame(b.start.x + b.dir.0 * b.len, b.start.y + b.dir.1 * b.len);
    let run = s1 - s0;
    if !run.is_finite() || run.abs() <= GAP_TOLERANCE {
        return Ok(None);
    }
    let (lo, hi) = (s0.min(s1).max(0.0), s0.max(s1).min(a.len));
    if hi - lo <= GAP_TOLERANCE {
        return Ok(None);
    }
    let gap_at = |s: f64| g0 + (g1 - g0) * (s - s0) / run;
    let (gap_lo, gap_hi) = (gap_at(lo), gap_at(hi));
    if gap_lo.min(gap_hi) >= 2.0 * kerf - GAP_TOLERANCE || gap_lo.max(gap_hi) <= -GAP_TOLERANCE {
        return Ok(None);
    }
    let sine = (a.dir.0 * b.dir.1 - a.dir.1 * b.dir.0).abs();
    if sine > PARALLEL_SINE_TOLERANCE {
        let kind = Kind::Angle(sine.min(1.0).asin().to_degrees());
        return Err(Refusal { overlap: hi - lo, kind });
    }
    // The end with the larger error names the refusal.
    let worst = if (gap_lo - kerf).abs() >= (gap_hi - kerf).abs() { gap_lo } else { gap_hi };
    if (worst - kerf).abs() > GAP_TOLERANCE {
        return Err(Refusal { overlap: hi - lo, kind: Kind::Gap(worst) });
    }
    let gap = (gap_lo + gap_hi) / 2.0;
    let on_b = |s: f64| (b.len * (s - s0) / run).clamp(0.0, b.len);
    let (t_lo, t_hi) = (on_b(lo), on_b(hi));
    let centre = |s: f64, g: f64| {
        Point2::new(
            a.start.x + a.dir.0 * s + a.out.0 * g / 2.0,
            a.start.y + a.dir.1 * s + a.out.1 * g / 2.0,
        )
    };
    Ok(Some(Hit {
        a: (lo, hi),
        b: (t_lo.min(t_hi), t_lo.max(t_hi)),
        start: centre(lo, gap_lo),
        end: centre(hi, gap_hi),
        gap,
    }))
}
