//! Law: every arc piece that `fit_arcs` / `fit_arcs_sided` posts sweeps
//! forward from its own endpoints, so a run that the micro-backstep
//! allowance accepts (#5309) never posts a piece of jitter vertices that
//! ends behind its start as a near-full circle (#5357).
//!
//! Gate map (M4.4): covers motion::machining2d (fit_arcs, fit_arcs_sided).

use std::f64::consts::PI;

use camcraft_motion::geo2d::Point2;
use camcraft_motion::machining2d::{Seg, fit_arcs, fit_arcs_sided};

fn p2(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

/// The sweep of one posted arc piece, read from its own endpoints as a
/// control reads a G2/G3 block.
fn own_sweep(from: Point2, to: Point2, c: Point2, ccw: bool) -> f64 {
    let t0 = (from.y - c.y).atan2(from.x - c.x);
    let t1 = (to.y - c.y).atan2(to.x - c.x);
    let d = if ccw { t1 - t0 } else { t0 - t1 };
    d.rem_euclid(2.0 * PI)
}

/// Sum of the own sweeps of all arc pieces; panics on a piece that sweeps
/// past 1.5 pi (no run in these inputs turns that far in one piece).
fn assert_pieces_forward(pts: &[Point2], segs: &[Seg], what: &str) -> f64 {
    let mut from = pts[0];
    let mut sum = 0.0;
    for s in segs {
        match s {
            Seg::Arc { center, ccw, to } => {
                let sw = own_sweep(from, *to, *center, *ccw);
                assert!(
                    sw > 0.0 && sw < 1.5 * PI,
                    "{what}: piece {from:?} -> {to:?} sweeps {sw} rad from its own endpoints; {segs:?}"
                );
                sum += sw;
                from = *to;
            }
            Seg::Line(qs) => {
                if let Some(q) = qs.last() {
                    from = *q;
                }
            }
        }
    }
    sum
}

fn on_circle(r: f64) -> impl Fn(f64) -> Point2 {
    move |t: f64| p2(r * t.cos(), r * t.sin())
}

/// Two forward chords of 1.6 rad at r = 1.5 mm, tol = 1 mm, then a 1 nm
/// step forward and a 2 nm step back: the run sweeps > pi, splits by index
/// at the third vertex, and the second piece holds only jitter.
fn coarse_jitter_tail() -> Vec<Point2> {
    let r = 1.5;
    let at = on_circle(r);
    vec![at(0.0), at(1.6), at(3.2), at(3.2 + 1e-6 / r), at(3.2 - 2e-6 / r)]
}

/// The shipped fit tolerance 0.01 mm at r = 5 mm: 28 real vertices over
/// 3.2 rad, then 30 vertices that jitter by a few nm at the end.
fn fine_jitter_tail() -> Vec<Point2> {
    let r = 5.0;
    let at = on_circle(r);
    let mut pts: Vec<_> = (0..28).map(|i| at(3.2 * f64::from(i) / 27.0)).collect();
    for j in 0..29 {
        pts.push(at(3.2 + if j % 2 == 0 { 1e-6 / r } else { 0.0 }));
    }
    pts.push(at(3.2 - 2e-6 / r));
    pts
}

#[test]
fn a_split_piece_of_jitter_never_posts_a_reversed_full_circle() {
    let pts = coarse_jitter_tail();
    for air_left in [None, Some(true), Some(false)] {
        let segs = fit_arcs_sided(&pts, 1.0, air_left);
        assert_pieces_forward(&pts, &segs, &format!("coarse, air_left {air_left:?}"));
    }
}

#[test]
fn a_jitter_tail_at_the_shipped_tolerance_never_posts_a_reversed_full_circle() {
    let pts = fine_jitter_tail();
    for air_left in [None, Some(true), Some(false)] {
        let segs = fit_arcs_sided(&pts, 0.01, air_left);
        assert_pieces_forward(&pts, &segs, &format!("fine, air_left {air_left:?}"));
    }
}

#[test]
fn a_clean_closed_ring_still_posts_as_forward_pieces_of_one_turn() {
    let at = on_circle(5.0);
    let n = 72;
    let mut pts: Vec<_> = (0..n).map(|i| at(2.0 * PI * f64::from(i) / f64::from(n))).collect();
    pts.push(pts[0]);
    let segs = fit_arcs(&pts, 0.01);
    assert!(segs.iter().all(|s| matches!(s, Seg::Arc { .. })), "ring fits as arcs only: {segs:?}");
    let sum = assert_pieces_forward(&pts, &segs, "ring");
    assert!((sum - 2.0 * PI).abs() < 1e-6, "ring pieces sum to one turn, got {sum}");
}
