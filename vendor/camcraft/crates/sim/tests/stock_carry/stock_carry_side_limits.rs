//! #1805: exact carry past its explicit budgets takes the column hull, never the raw
//! block; an invalid sweep is refused and leaves the stock as it was.
//! Provenance: our own stock and outside-cut fixtures at the budget limits.
//! Gate map (#1805): covers camcraft_sim::stock_sim (carry_exact, carry_history).

use camcraft_sim::cl::{Move, MoveKind};
use camcraft_sim::geometry::Point3;
use camcraft_sim::stock_sim::{Body, CarriedStock, CarryTurn, Dexel, SimOp};

fn side() -> CarryTurn {
    CarryTurn::from_matrix(
        [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]],
        [0.0; 3],
    )
    .expect("side turn")
}

fn cut(stock: &mut CarriedStock, moves: &[Move]) {
    stock
        .simulate(&[SimOp {
            moves,
            radius: 0.1,
            ball: false,
            cone: None,
            corner: None,
        }])
        .expect("valid cuts outside stock");
}

/// A `size` cube on the floor, cut `n` times well clear of it along the
/// new tool axis, across every turned column (the cuts are retained and
/// read on every column, the stock is untouched), carried side-on.
fn outside_cuts_then_side(size: f64, n: usize) -> Body {
    let mut stock = CarriedStock::Column(Body::on_floor(
        Dexel::block(0.0, 0.0, size, size, size, 1.0).expect("block"),
        0.0,
    ));
    let outside = Move::new(
        MoveKind::Feed,
        Point3::new(0.0, size + 100.0, 0.0),
        Point3::new(size, size + 100.0, 0.0),
        Some(300.0),
    );
    cut(&mut stock, &vec![outside; n]);
    stock
        .carry_through(&side())
        .expect("past the exact budgets the column hull carries")
        .into_body()
        .expect("body")
}

#[test]
fn past_the_read_budget_the_side_carry_takes_the_column_hull() {
    // Ten thousand turned columns, with a thousand and one retained cuts,
    // need just over ten million reads. Refused, the app judged the next
    // setup against the raw block; the column hull holds the whole cube.
    let body = outside_cuts_then_side(100.0, 1_001);
    assert!(
        (body.volume() - 1.0e6).abs() < 1e-6,
        "volume {}",
        body.volume()
    );
}

#[test]
fn a_ray_past_its_budget_takes_the_column_hull() {
    // The one-column read stays below the overall read budget. The cuts
    // miss the stock, so the ray remains occupied until its budget ends.
    let body = outside_cuts_then_side(1.0, 100_001);
    assert!(
        (body.volume() - 1.0).abs() < 1e-9,
        "volume {}",
        body.volume()
    );
}

fn refused_cut_keeps_stock(radius: f64, from: Point3, to: Point3, message: &str) {
    let mut stock = CarriedStock::Column(Body::on_floor(
        Dexel::block(0.0, 0.0, 12.0, 10.0, 6.0, 1.0).expect("block"),
        0.0,
    ));
    let before = stock
        .clone()
        .carry_through(&side())
        .expect("uncut side turn")
        .into_body()
        .expect("body");
    let moves = [Move::new(MoveKind::Feed, from, to, Some(300.0))];
    let error = stock
        .simulate(&[SimOp {
            moves: &moves,
            radius,
            ball: false,
            cone: None,
            corner: None,
        }])
        .expect_err("invalid exact sweep");
    assert!(error.to_string().contains(message), "{error}");
    let after = stock
        .carry_through(&side())
        .expect("a refused cut leaves carry valid")
        .into_body()
        .expect("body");
    assert_eq!(after.volume(), before.volume());
    for k in 0..before.dex.nx * before.dex.ny {
        assert_eq!(
            after.dex.top_at(k),
            before.dex.top_at(k),
            "top changed at column {k}"
        );
        assert_eq!(
            after.floor_at(k),
            before.floor_at(k),
            "floor changed at column {k}"
        );
    }
}

#[test]
fn exact_carry_refuses_radius_squared_overflow_without_changing_stock() {
    refused_cut_keeps_stock(
        1e200,
        Point3::new(0.0, 0.0, 1.0),
        Point3::new(1.0, 0.0, 1.0),
        "exact side-on carry tool coordinates exceed finite geometric arithmetic",
    );
}

#[test]
fn exact_carry_refuses_chord_length_overflow_without_changing_stock() {
    for end in [1e200, f64::MAX] {
        refused_cut_keeps_stock(
            1.0,
            Point3::new(-end, 0.0, 1.0),
            Point3::new(end, 0.0, 1.0),
            "exact side-on carry tool coordinates exceed finite geometric arithmetic",
        );
    }
}

#[test]
fn exact_carry_refuses_flank_overflow_without_changing_stock() {
    refused_cut_keeps_stock(
        f64::MAX,
        Point3::new(0.0, 0.0, 1.0),
        Point3::new(1.0, 0.0, 1.0),
        "exact side-on carry tool span is not finite",
    );
}
