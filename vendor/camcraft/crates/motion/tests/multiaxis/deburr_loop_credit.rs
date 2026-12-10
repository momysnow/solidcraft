//! The multi-axis Deburr's pass round a closed loop against the stock
//! verdict (#5636): what the cone removes at the corners of a window
//! mouth is the break that the operation declares, corner included. A
//! declared break that ended square at each vertex would leave the cut
//! of the mitred corner convicted as a gouge.
//!
//! Provenance: our own fixture (a block with a window right through
//! it) and the column stock verdict of `camcraft_sim::stock_sim`.
//! Gate map: covers camcraft_motion::multiaxis (deburr_axis,
//! deburr_ride, deburr_station, deburr_clear), camcraft_motion::cl.
//! Lane shape: two column simulations on a 0.05 mm lattice about the
//! mouth; seconds in debug.

use camcraft_motion::finishing3d::{DeburrBreak, DeburrEdges, DeburrParams, UnreachableEdges};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::multiaxis::{multiaxis_deburr, AxisDeburrParams, DeburrAxisMode};
use camcraft_sim::stock_sim::{credit_breaks, Dexel, SimOp, Stock};

const TOP: f64 = 20.0;

/// The mouth loop of the window, 30 x 20 about the origin,
/// counter-clockwise seen from +Z: `arc` facets on each R4 corner, or
/// four sharp corners for `arc` 0.
fn mouth(arc: usize) -> Vec<(f64, f64)> {
    let (hx, hy, r) = (15.0, 10.0, 4.0);
    if arc == 0 {
        return vec![(hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)];
    }
    let mut out = Vec::new();
    for (k, (cx, cy)) in [(hx - r, hy - r), (r - hx, hy - r), (r - hx, r - hy), (hx - r, r - hy)].into_iter().enumerate() {
        for i in 0..=arc {
            let th = (k as f64 + i as f64 / arc as f64) * std::f64::consts::FRAC_PI_2;
            out.push((cx + r * th.cos(), cy + r * th.sin()));
        }
    }
    out
}

/// A closed block, 20 mm tall, with the window right through it; its
/// outline is the mouth scaled by 2.5.
fn window_block(arc: usize) -> Vec<Triangle> {
    let inner = mouth(arc);
    let n = inner.len();
    let at = |(x, y): (f64, f64), k: f64, z: f64| Point3::new(x * k, y * k, z);
    let mut f = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        let (it0, it1, ot0, ot1) = (at(inner[i], 1.0, TOP), at(inner[j], 1.0, TOP), at(inner[i], 2.5, TOP), at(inner[j], 2.5, TOP));
        let (ib0, ib1, ob0, ob1) = (at(inner[i], 1.0, 0.0), at(inner[j], 1.0, 0.0), at(inner[i], 2.5, 0.0), at(inner[j], 2.5, 0.0));
        for (a, b, c) in
            [(it0, ot0, ot1), (it0, ot1, it1), (ib0, ob1, ob0), (ib0, ib1, ob1), (ob0, ob1, ot1), (ob0, ot1, ot0), (ib0, it1, ib1), (ib0, it0, it1)]
        {
            f.push(Triangle::new(a, b, c));
        }
    }
    f
}

fn params() -> AxisDeburrParams {
    AxisDeburrParams {
        base: DeburrParams {
            width: std::f64::consts::SQRT_2,
            tip_angle_deg: 90.0,
            clearance_z: 60.0,
            top_z: TOP,
            bottom_z: 10.0,
            feed: 400.0,
            plunge_feed: 100.0,
            min_edge_angle_deg: 30.0,
            exclude_holes: false,
            hole_min_diameter: 0.0,
            hole_max_diameter: 0.0,
            unreachable: UnreachableEdges::SkipWithNote,
            sizing: DeburrBreak::default(),
        },
        mode: DeburrAxisMode::Axis5,
        lead_deg: 0.0,
        lag_deg: 0.0,
        max_tilt_deg: 30.0,
        tool_diameter: 6.0,
        shank: None,
        rotary: Point3::new(1.0, 0.0, 0.0),
    }
}

/// Cut the mouth on a stock block about it and judge the result
/// against the model: the gouge cells before and after the credit of
/// the declared breaks.
fn verdict(arc: usize) -> (usize, usize, f64) {
    let facets = window_block(arc);
    let path = multiaxis_deburr(&facets, &params(), &DeburrEdges::default()).expect("the mouth breaks");
    let mut stock = Stock::Column(Dexel::block(-18.0, -13.0, 18.0, 13.0, TOP, 0.05).expect("stock about the mouth"));
    // The column engine cuts an upright tool only, and it reads an
    // axis that is off +Z by roundoff as posed. The mouth is cut with
    // +Z within 1e-12, so its moves are stated without a pose. The
    // tilted pieces are the vertical corner edges of the outline; they
    // are outside this stock block and are left out.
    let upright = |a: [f64; 3]| a[0].abs() < 1e-12 && a[1].abs() < 1e-12 && a[2] > 0.0;
    let moves: Vec<_> = path
        .moves
        .iter()
        .filter(|m| m.axis.is_none_or(upright))
        .cloned()
        .map(|mut m| {
            m.axis = None;
            m
        })
        .collect();
    let in_block = |p: &Point3| p.x.abs() < 18.0 && p.y.abs() < 13.0;
    assert!(path.moves.iter().all(|m| m.axis.is_none_or(upright) || !in_block(&m.to)), "a tilted move stands over the stock block");
    stock.simulate(&[SimOp { moves: &moves, radius: 3.0, ball: false, cone: Some(1.0), corner: None }]).expect("the upright cone sweep");
    let mut deviation = stock.deviate(&facets, 0.01).expect("model deviation");
    let before = deviation.gouge_cells;
    credit_breaks(&mut deviation, stock.column().expect("column stock"), &facets, &path.breaks);
    (before, deviation.gouge_cells, deviation.max_gouge)
}

#[test]
fn the_cut_of_a_rounded_window_mouth_is_the_declared_break_corners_included() {
    let (before, after, worst) = verdict(6);
    assert!(before > 1000, "the break is cut: {before} cells stand below the sharp model");
    assert_eq!(after, 0, "each cut column is inside the declared break; the worst is {worst} mm deep");
}

#[test]
fn the_cut_of_a_sharp_window_corner_is_the_declared_break_corner_included() {
    let (before, after, worst) = verdict(0);
    assert!(before > 1000, "the break is cut: {before} cells stand below the sharp model");
    assert_eq!(after, 0, "each cut column is inside the declared break; the worst is {worst} mm deep");
}
