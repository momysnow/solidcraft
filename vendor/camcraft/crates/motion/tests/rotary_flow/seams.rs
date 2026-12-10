//! The spiral seam's pass-start law (#5090, the review's non-blocking
//! note on the F1 pin): the feed comparison alone does not check the
//! passes' order. On mkinney's 21-point guide case each pass must
//! start where Lift starts it - at the pass's own first station,
//! never at the seam ramp's far end.
//!
//! Gate map: covers camcraft_motion::multiaxis (rotary_flow_ramp's
//! seam_link) on this crate's own fixtures.

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::geometry::Point3;
use camcraft_motion::multiaxis::{rotary_flow, AxisControl};

use crate::fixture::*;

/// The pass's own station size on this fixture: the ball rides at
/// about 20 + 3.05 mm off the stated axis, the clearance cylinder at
/// 30 - a center above 25 mm is a retract ride, never a pass station.
const PASS_RHO_MAX: f64 = 25.0;

/// The pass stations of a path's feed moves, in path order: the
/// on-surface feed centers only, the clearance rides left out.
fn pass_stations(path: &Toolpath, r: f64) -> Vec<Point3> {
    path.moves
        .iter()
        .filter(|m| m.kind == MoveKind::Feed)
        .filter_map(|m| center_of(m, r))
        .filter(|c| cyl(*c).1 < PASS_RHO_MAX)
        .collect()
}

/// Each plunge's landing ball center, in path order.
fn plunge_landings(path: &Toolpath, r: f64) -> Vec<Point3> {
    path.moves
        .iter()
        .filter(|m| m.kind == MoveKind::Plunge)
        .filter_map(|m| center_of(m, r))
        .collect()
}

#[test]
fn the_spiral_pass_starts_where_the_lift_pass_starts() {
    // mkinney's 21-point guide case (#5090 F1): the lens band's
    // two-point guides subdivided to 21 points. Under the collapsed
    // closed read every pass started from the x=1 ramp end - the feed
    // stayed near Lift's while the order was wrong. The pin walks the
    // Spiral program against the Lift program pass by pass: each
    // Lift pass's own feed centers appear in the Spiral program, in
    // order, and the station the tool holds when the pass begins is
    // the same pass's plunge landing in Lift.
    let facets = prism(180, 20.0, 0.0, 20.0);
    let n = 20; // 21 points per guide
    let a: Vec<Point3> = (0..=n)
        .map(|k| gp(20.0, 0.0, 20.0 * k as f64 / n as f64))
        .collect();
    let b: Vec<Point3> = (0..=n)
        .map(|k| {
            let f = k as f64 / n as f64;
            gp(20.0, 12.0 * TAU / 180.0, 20.0 * (1.0 - f))
        })
        .collect();
    let tool = ball(6.0);
    let mut q = params(&tool, Some(2.0));
    q.clearance = 30.0;
    q.link_style = camcraft_motion::multiaxis::RotaryLinkStyle::Spiral;
    let spiral =
        rotary_flow(&[a.clone(), b.clone()], &facets, &stated_axis(), &q, &AxisControl::default())
            .unwrap();
    no_gouge(&spiral, &facets, 3.0);
    // The control: the same band with Lift.
    let mut l = params(&tool, Some(2.0));
    l.clearance = 30.0;
    let lift = rotary_flow(&[a, b], &facets, &stated_axis(), &l, &AxisControl::default()).unwrap();
    // Lift's per-pass feed runs, split at the plunges; the retract
    // ride at the clearance cylinder is not a pass station.
    let mut runs: Vec<Vec<Point3>> = Vec::new();
    let mut run: Vec<Point3> = Vec::new();
    for m in &lift.moves {
        match m.kind {
            MoveKind::Plunge => {
                if !run.is_empty() {
                    runs.push(std::mem::take(&mut run));
                }
            }
            MoveKind::Feed => {
                if let Some(c) = center_of(m, 3.0)
                    && cyl(c).1 < PASS_RHO_MAX
                {
                    run.push(c);
                }
            }
            _ => {}
        }
    }
    if !run.is_empty() {
        runs.push(run);
    }
    let lands = plunge_landings(&lift, 3.0);
    assert_eq!(
        runs.len(),
        lands.len(),
        "the Lift control holds {} runs against {} plunges: {:?}",
        runs.len(),
        lands.len(),
        lift.notes
    );
    assert!(runs.len() >= 2, "the Lift control did not divide the band: {:?}", lift.notes);
    // The Spiral program's own plunge: the first pass enters on it;
    // every later pass is chained by its seam.
    let plunges = spiral
        .moves
        .iter()
        .filter(|m| m.kind == MoveKind::Plunge)
        .count();
    assert_eq!(plunges, 1, "the spiral program hopped between passes: {:?}", spiral.notes);
    let spiral_c = pass_stations(&spiral, 3.0);
    let mut j = 0usize;
    for (i, run) in runs.iter().enumerate() {
        // The pass's first feed center, found at or after the
        // previous match - the order holds.
        let mut at = None;
        for (k, c) in spiral_c.iter().enumerate().skip(j) {
            let d = *c - run[0];
            if d.dot(d) <= 1e-8 {
                at = Some(k);
                break;
            }
        }
        let Some(at) = at else {
            panic!(
                "spiral pass {} never cuts Lift pass {}'s own line ({} centers, {:?})",
                i,
                i,
                run.len(),
                spiral.notes
            );
        };
        // The pass's whole feed run follows, center for center.
        for (m, want) in run.iter().enumerate() {
            let d = spiral_c[at + m] - *want;
            assert!(
                d.dot(d) <= 1e-8,
                "spiral pass {} center {m} stands off Lift's: {:?}",
                i,
                spiral.notes
            );
        }
        // The station the tool holds when the pass begins: the center
        // just before the run. The first pass enters on its plunge;
        // every later pass must be dropped on ITS plunge landing -
        // never left at the seam ramp's far end.
        if i > 0 {
            let d = spiral_c[at - 1] - lands[i];
            let d = d.dot(d).sqrt();
            assert!(
                d <= 1e-3,
                "spiral pass {} starts {:.4} mm off Lift's plunge landing: {:?}",
                i,
                d,
                spiral.notes
            );
        } else {
            assert_eq!(at, 0, "the spiral program cut before its first pass");
        }
        j = at + run.len();
    }
}
