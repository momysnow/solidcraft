//! #5445 and #5440 on made-up shapes: the lead from the air into a ring
//! start beside the stock, the ring turned to start where it has one, and
//! a ring level's arcs under the crossing law. A module of `level_side`.
//! Provenance: our own fixtures; no vendor material consulted.

use super::{lead_in, ring_arcs, ring_lead, seat_in_air};
use crate::geo2d::{Loop, Point2, Region};
use crate::machining2d::Seg;

fn pt(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

fn square(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    Region::new(vec![Loop::new(vec![pt(x0, y0), pt(x1, y0), pt(x1, y1), pt(x0, y1)]).expect("loop")]).expect("region")
}

fn near(a: Point2, b: Point2) -> bool {
    (a.x - b.x).hypot(a.y - b.y) < 1e-9
}

/// A 40 mm square stock, the level's tool-centre area 20 past it, r 5.
#[test]
fn a_ring_start_beside_the_stock_is_fed_in_from_the_air() {
    let (stock, open, r) = (square(0.0, 0.0, 40.0, 40.0), square(-20.0, -20.0, 60.0, 60.0), 5.0);
    // 2 off the stock's side: down 5.5 off it, straight out from it.
    let a = lead_in(&stock, &open, pt(42.0, 20.0), r).expect("a lead");
    assert!(near(a, pt(45.5, 20.0)), "{a:?}");
    // A start already in the air is its own lead; one over the stock has none.
    assert!(lead_in(&stock, &open, pt(50.0, 20.0), r).is_some_and(|a| near(a, pt(50.0, 20.0))));
    assert!(lead_in(&stock, &open, pt(20.0, 20.0), r).is_none());
    // The lead must stand inside the area.
    assert!(lead_in(&stock, &square(-20.0, -20.0, 44.0, 60.0), pt(42.0, 20.0), r).is_none());
    // A ring running along the side takes it; one running straight out
    // would cut back along its own leg, and a path across the lead would
    // be crossed: no lead.
    let along = [pt(42.0, 20.0), pt(42.0, 30.0)];
    assert!(ring_lead(&stock, &open, &along, 0, r, &[]).is_some());
    assert!(ring_lead(&stock, &open, &[pt(42.0, 20.0), pt(50.0, 20.0)], 0, r, &[]).is_none());
    assert!(ring_lead(&stock, &open, &along, 0, r, &[vec![pt(44.0, 15.0), pt(44.0, 25.0)]]).is_none());
}

/// A closed ring entered from above whose own start has no lead starts at
/// the vertex with one nearest that start, lead and all; one whose start
/// has a lead, and an open pass, keep their starts.
#[test]
fn a_ring_entered_from_above_starts_where_it_has_a_lead() {
    let center = square(-50.0, -50.0, 50.0, 50.0);
    let ring = vec![pt(0.0, 0.0), pt(10.0, 0.0), pt(10.0, 10.0), pt(0.0, 10.0), pt(0.0, 0.0)];
    // Leads at (10, 10), 1 long, 15.1 with the way back, and at (0, 10), 0.5 long, 10.5 with it.
    let lead = |w: &[Point2], k: usize| {
        if near(w[k], pt(10.0, 10.0)) {
            Some(1.0)
        } else if near(w[k], pt(0.0, 10.0)) {
            Some(0.5)
        } else {
            None
        }
    };
    let mut passes = vec![ring.clone()];
    seat_in_air(&center, &mut passes, lead);
    assert_eq!(passes[0], vec![pt(0.0, 10.0), pt(0.0, 0.0), pt(10.0, 0.0), pt(10.0, 10.0), pt(0.0, 10.0)]);
    let own = |w: &[Point2], k: usize| (k == 0 || near(w[k], pt(0.0, 10.0))).then_some(0.5);
    let mut passes = vec![ring.clone()];
    seat_in_air(&center, &mut passes, own);
    assert_eq!(passes[0], ring);
    let open = vec![pt(0.0, 0.0), pt(10.0, 0.0), pt(10.0, 10.0)];
    let mut passes = vec![open.clone()];
    seat_in_air(&center, &mut passes, lead);
    assert_eq!(passes[0], open);
}

/// A ring of 128 chords round R 10 rides arcs. A pass that ends on one of
/// its chords, 0.003 inside the true circle (as a ring piece ends on the
/// ring it meets), would be crossed by the arc there: that arc stays
/// chords, and the law says so.
#[test]
fn a_ring_arc_that_would_cross_another_feed_stays_chords() {
    let center = square(-50.0, -50.0, 50.0, 50.0);
    let ring: Vec<Point2> = (0..=128)
        .map(|k| {
            let t = f64::from(k % 128) * std::f64::consts::TAU / 128.0;
            pt(10.0 * t.cos(), 10.0 * t.sin())
        })
        .collect();
    let arcs = |runs: &[Vec<Seg>]| runs[0].iter().filter(|s| matches!(s, Seg::Arc { .. })).count();
    let (free, note) = ring_arcs(&center, std::slice::from_ref(&ring), (0.0, 5.0, 1000.0), |_| None);
    assert!(arcs(&free) > 0, "the ring rides arcs");
    assert!(note.is_none(), "{note:?}");
    let m = pt((ring[40].x + ring[41].x) * 0.5, (ring[40].y + ring[41].y) * 0.5);
    let piece = vec![pt(m.x * 1.5, m.y * 1.5), m];
    let (held, note) = ring_arcs(&center, &[ring.clone(), piece], (0.0, 5.0, 1000.0), |_| None);
    assert!(note.as_deref().is_some_and(|n| n.contains("would cross another feed")), "{note:?}");
    // The chords between vertex 40 and 41 are walked as the plan's own.
    let walked: Vec<Point2> = held[0].iter().filter_map(|s| match s { Seg::Line(q) => Some(q.clone()), Seg::Arc { .. } => None }).flatten().collect();
    assert!(walked.iter().any(|&q| near(q, ring[41])), "vertex 41 is walked");
}
