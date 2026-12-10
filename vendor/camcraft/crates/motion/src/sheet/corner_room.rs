//! The room test of a corner loop (#4584, #5450): the loop is sampled
//! as a polyline, and each chord of it is tested exactly against the
//! region the kerf must stay out of, so a thin neighbour between two
//! samples is never missed.
//!
//! Provenance: plain 2D segment-against-polygon geometry of our own
//! (segment crossings and an inside test between them), as any
//! computational geometry text gives it.

use crate::geo2d::{Point2, Region};

use super::ring::dist;

fn finite(p: Point2) -> bool {
    p.x.is_finite() && p.y.is_finite()
}

/// How far apart (mm) a loop is sampled for its room test.
pub(super) const STEP: f64 = 0.25;
/// The most samples a loop piece takes: a longer one is too long to test
/// (#5068 review: a part between two sparse samples went unseen).
pub(super) const MAX_SAMPLES: f64 = 4096.0;

/// Samples `a`..`b` at [`STEP`] or closer; `false`, nothing pushed, when
/// that takes more than [`MAX_SAMPLES`] (never sampled more sparsely).
pub(super) fn sample_line(a: Point2, b: Point2, out: &mut Vec<Point2>) -> bool {
    let need = (dist(a, b) / STEP).ceil();
    let ok = need <= MAX_SAMPLES;
    if ok {
        let k = need.max(1.0) as u32;
        out.extend((0..=k).map(|j| {
            let f = f64::from(j) / f64::from(k);
            Point2::new(a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f)
        }));
    }
    ok
}

/// The chord `a -> b` keeps out of `f`: neither end is inside it, and
/// no stretch between two of the chord's crossings of an edge of `f` is
/// either (#5450: a thin region between two samples is never missed; a
/// chord that only grazes an edge stays clear). A non-finite end is
/// never clear.
fn chord_clear(f: &Region, lo: Point2, hi: Point2, a: Point2, b: Point2) -> bool {
    if !(finite(a) && finite(b)) {
        return false;
    }
    let (clo, chi) = (Point2::new(a.x.min(b.x), a.y.min(b.y)), Point2::new(a.x.max(b.x), a.y.max(b.y)));
    if chi.x < lo.x || clo.x > hi.x || chi.y < lo.y || clo.y > hi.y {
        return true;
    }
    if f.contains(a) || f.contains(b) {
        return false;
    }
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let dd = dx * dx + dy * dy;
    if dd <= 0.0 {
        return true;
    }
    let len = dd.sqrt();
    let mut ts = vec![0.0, 1.0];
    for l in f.loops() {
        let p = l.points();
        for i in 0..p.len() {
            let (ea, eb) = (p[i], p[(i + 1) % p.len()]);
            if ea.x.max(eb.x) < clo.x || ea.x.min(eb.x) > chi.x || ea.y.max(eb.y) < clo.y || ea.y.min(eb.y) > chi.y {
                continue;
            }
            let (ex, ey) = (eb.x - ea.x, eb.y - ea.y);
            let (wx, wy) = (ea.x - a.x, ea.y - a.y);
            let den = dx * ey - dy * ex;
            if den.abs() <= 1e-12 * len * ex.hypot(ey) {
                // Parallel: a collinear edge splits the chord at its ends.
                if (wx * dy - wy * dx).abs() <= 1e-9 * len {
                    ts.extend([ea, eb].iter().map(|q| ((q.x - a.x) * dx + (q.y - a.y) * dy) / dd).filter(|t| *t > 0.0 && *t < 1.0));
                }
                continue;
            }
            let (t, u) = ((wx * ey - wy * ex) / den, (wx * dy - wy * dx) / den);
            if (-1e-12..=1.0 + 1e-12).contains(&u) && t > 0.0 && t < 1.0 {
                ts.push(t);
            }
        }
    }
    ts.sort_by(f64::total_cmp);
    ts.windows(2).filter(|w| w[1] > w[0]).all(|w| {
        let t = 0.5 * (w[0] + w[1]);
        !f.contains(Point2::new(a.x + dx * t, a.y + dy * t))
    })
}

/// The polyline `run` keeps out of `forbidden`, chord by chord, exactly
/// (#5450): the room test of a loop does not rest on its samples alone.
pub(super) fn run_clear(forbidden: Option<&Region>, run: &[Point2]) -> bool {
    let Some(f) = forbidden else {
        return true;
    };
    let Some((lo, hi)) = f.bounds() else {
        return run.iter().all(|q| finite(*q));
    };
    match run {
        [] => true,
        [p] => finite(*p) && !f.contains(*p),
        _ => run.windows(2).all(|w| chord_clear(f, lo, hi, w[0], w[1])),
    }
}

