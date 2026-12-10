//! Pins of the acquittals by the program ahead (`super`): a dive, a
//! plunge and a shank or holder conviction re-read against the stock the
//! earlier operations left (#5322). Our own fixtures: made-up blocks and
//! pockets on a small lattice.

use super::*;
use crate::cl::Move;
use crate::geometry::Point3;
use crate::stock_sim::Dexel;

fn dive(z0: f64, z1: f64) -> Toolpath {
    let mv = |kind, a: f64, b: f64| Move {
        rotary: None,
        kind,
        from: Point3::new(0.0, 0.0, a),
        to: Point3::new(0.0, 0.0, b),
        feed: if kind == MoveKind::Rapid { None } else { Some(80.0) },
        arc: None,
        axis: None,
    };
    Toolpath {
        moves: vec![mv(MoveKind::Rapid, z0, z1), mv(MoveKind::Plunge, z1, z1 - 4.0)],
        cycles: Vec::new(),
        notes: Vec::new(),
        comps: Vec::new(),
        threads: Vec::new(),
        probes: Vec::new(),
        breaks: Vec::new(),
        plasma: None,
    }
}

/// A 40 x 40 block, top Z 25, with a 10 x 10 pocket at the origin
/// cleared to Z 15 by an earlier operation.
fn pocketed() -> Dexel {
    let mut d = match Dexel::block(-20.0, -20.0, 20.0, 20.0, 25.0, 0.25) {
        Ok(d) => d,
        Err(e) => panic!("block: {e:?}"),
    };
    for iy in 0..d.ny {
        for ix in 0..d.nx {
            let c = d.center(ix, iy);
            if c.x.abs() < 5.0
                && c.y.abs() < 5.0
                && let Some(k) = d.col(c)
            {
                d.lower(k, 15.0);
            }
        }
    }
    d
}

#[test]
fn a_dive_into_a_pocket_an_earlier_op_cleared_is_acquitted() {
    // A drill rapids 35 -> 16 over the pocket floor (Z 15): its own
    // law convicts it against the raw top Z 25; the prior says air.
    let mut w = vec![Warning::RapidInStock { at: 0 }];
    acquit_by_prior(&dive(35.0, 16.0), &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
    assert!(w.is_empty(), "{w:?}");
}

#[test]
fn a_dive_past_the_prior_floor_still_stands() {
    let mut w = vec![Warning::RapidInStock { at: 0 }];
    acquit_by_prior(&dive(35.0, 14.0), &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
    assert_eq!(w, vec![Warning::RapidInStock { at: 0 }]);
}

#[test]
fn a_tool_wider_than_the_cleared_pocket_still_stands() {
    // A 12 mm disc over a 10 mm pocket: its rim meets the raw top.
    let mut w = vec![Warning::RapidInStock { at: 0 }];
    acquit_by_prior(&dive(35.0, 16.0), &Columns::of_grid(&pocketed()), 6.0, 1e-3, &mut w);
    assert_eq!(w, vec![Warning::RapidInStock { at: 0 }]);
}

/// A rapid to `z0` over the station, then a feed plunge `z0` -> `z1`.
fn feed_dive(z0: f64, z1: f64) -> Toolpath {
    let mv = |kind, a: f64, b: f64| Move {
        rotary: None,
        kind,
        from: Point3::new(0.0, 0.0, a),
        to: Point3::new(0.0, 0.0, b),
        feed: if kind == MoveKind::Rapid { None } else { Some(80.0) },
        arc: None,
        axis: None,
    };
    Toolpath {
        moves: vec![mv(MoveKind::Rapid, 35.0, z0), mv(MoveKind::Plunge, z0, z1)],
        cycles: Vec::new(),
        notes: Vec::new(),
        comps: Vec::new(),
        threads: Vec::new(),
        probes: Vec::new(),
        breaks: Vec::new(),
        plasma: None,
    }
}

#[test]
fn a_plunge_conviction_over_stock_the_prior_cleared_within_one_stepdown_is_acquitted() {
    // The earlier op left Z 15 under the disc; the feed to Z 11
    // takes 4 mm of what stands - one stepdown, no conviction.
    let mut w = vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }];
    acquit_plunge_by_prior(&feed_dive(35.0, 11.0), &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
    assert!(w.is_empty(), "{w:?}");
}

#[test]
fn a_plunge_below_the_prior_floor_still_stands() {
    // To Z 9 the feed takes 6 mm of what stands: over one stepdown.
    let mut w = vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }];
    acquit_plunge_by_prior(&feed_dive(35.0, 9.0), &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
    assert_eq!(w, vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }]);
}

#[test]
fn a_plunge_conviction_a_wider_tool_cannot_clear_stands() {
    // A 12 mm disc over the 10 mm pocket: its rim meets the raw top.
    let mut w = vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }];
    acquit_plunge_by_prior(&feed_dive(35.0, 11.0), &Columns::of_grid(&pocketed()), 6.0, 1e-3, &mut w);
    assert_eq!(w, vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }]);
}

#[test]
fn a_lateral_feed_keeps_its_plunge_conviction() {
    // Only the feed descent's verdict is re-read here.
    let mut p = feed_dive(35.0, 11.0);
    if let Some(m) = p.moves.get_mut(1) {
        m.to.x = 3.0;
    }
    let mut w = vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }];
    acquit_plunge_by_prior(&p, &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
    assert_eq!(w, vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }]);
}

#[test]
fn a_limit_no_number_can_read_keeps_the_plunge_conviction() {
    // The law's own fail-closed form: an unreadable limit is no
    // acquittal, the prior's word included.
    let mut w = vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: f64::NAN }];
    acquit_plunge_by_prior(&feed_dive(35.0, 11.0), &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
    // A NaN limit cannot be compared: the conviction stands as is.
    assert_eq!(w.len(), 1, "an unreadable limit acquits nothing: {w:?}");
    assert!(matches!(w[0], Warning::PlungeTooDeep { at: 1, .. }), "{w:?}");
}

#[test]
fn a_lateral_conviction_is_never_re_read() {
    let mut p = dive(35.0, 16.0);
    if let Some(m) = p.moves.get_mut(0) {
        m.to.x = 3.0;
    }
    let mut w = vec![Warning::RapidInStock { at: 0 }];
    acquit_by_prior(&p, &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
    assert_eq!(w, vec![Warning::RapidInStock { at: 0 }]);
}

/// A 40 x 40 block, top Z 25, that an earlier operation faced to
/// `z` right across.
fn faced(z: f64) -> Dexel {
    let mut d = match Dexel::block(-20.0, -20.0, 20.0, 20.0, 25.0, 0.25) {
        Ok(d) => d,
        Err(e) => panic!("block: {e:?}"),
    };
    for iy in 0..d.ny {
        for ix in 0..d.nx {
            if let Some(k) = d.col(d.center(ix, iy)) {
                d.lower(k, z);
            }
        }
    }
    d
}

/// One feed along Y -30, 10 mm in front of the block's front face,
/// tip at Z 8, from X `x0` to X 0. The 6 mm cutter carries a 30 mm
/// holder from 10 mm over its tip: bottom at Z 18, rim 5 mm over
/// the block at the move's end.
fn pass_in_front(x0: f64) -> Toolpath {
    Toolpath {
        moves: vec![Move {
            rotary: None,
            kind: MoveKind::Feed,
            from: Point3::new(x0, -30.0, 8.0),
            to: Point3::new(0.0, -30.0, 8.0),
            feed: Some(500.0),
            arc: None,
            axis: None,
        }],
        cycles: Vec::new(),
        notes: Vec::new(),
        comps: Vec::new(),
        threads: Vec::new(),
        probes: Vec::new(),
        breaks: Vec::new(),
        plasma: None,
    }
}

fn reach_after(path: &Toolpath, prior: &Dexel) -> Vec<Warning> {
    use super::super::types::ToolGeom;
    let tool = ToolGeom {
        radius: 3.0,
        nose_radius: 0.0,
        flute_len: 10.0,
        shank_radius: 3.0,
        shank_len: 0.0,
        holder_radius: 15.0,
        holder_len: 30.0,
    };
    let cx = VerifyContext { tool: &tool, stock_top_z: 25.0, gouge_tol: 0.01, z_tol: 1e-6, ..Default::default() };
    let mut w = vec![Warning::ShankHit { at: 0, part: false }];
    acquit_reach_by_prior(path, &cx, &Columns::of_grid(prior), 1e-3, &mut w);
    w
}

#[test]
fn a_holder_over_cleared_stock_is_acquitted_on_a_move_that_starts_past_the_block() {
    // The pass starts 40 mm to the left of the block: there the
    // holder's disc covers no column at all. Over the block it
    // stands 3 mm above what the facing left (Z 15). Out past the
    // stock is air, not an unknown prior.
    assert_eq!(reach_after(&pass_in_front(-60.0), &faced(15.0)), Vec::new());
}

#[test]
fn the_same_move_over_stock_still_standing_keeps_its_conviction() {
    // Faced only to Z 20: the holder's bottom (Z 18) is in it.
    assert_eq!(reach_after(&pass_in_front(-60.0), &faced(20.0)), vec![Warning::ShankHit { at: 0, part: false }]);
}

#[test]
fn a_move_wholly_over_the_block_reads_as_before() {
    // No point of this pass is past the stock: cleared acquits,
    // standing convicts, as the law already read it.
    assert_eq!(reach_after(&pass_in_front(-10.0), &faced(15.0)), Vec::new());
    assert_eq!(reach_after(&pass_in_front(-10.0), &faced(20.0)), vec![Warning::ShankHit { at: 0, part: false }]);
}

#[test]
fn a_disc_whose_rim_is_within_a_cell_of_the_block_is_not_past_it() {
    let d = faced(15.0);
    let cols = Columns::of_grid(&d);
    // Rim 0.1 mm short of the front face: no column centre under
    // the disc, yet the block is right there.
    assert!(prior_surface(&cols, Point2::new(0.0, -35.1), 15.0).is_none());
    assert!(!past_the_stock(&cols, Point2::new(0.0, -35.1), 15.0));
    // There the acquittal reads the boundary cells one cell out.
    assert_eq!(prior_surface(&cols, Point2::new(0.0, -35.1), 15.25), Some(15.0));
    // A clear 5 mm out it is air.
    assert!(past_the_stock(&cols, Point2::new(0.0, -40.0), 15.0));
    // Over the block it never is, and a radius that is not a number
    // is not air.
    assert!(!past_the_stock(&cols, Point2::new(0.0, 0.0), 15.0));
    assert!(!past_the_stock(&cols, Point2::new(0.0, -40.0), f64::NAN));
}

/// #5622: `prior_material_top` reads retained continuous carried spans so a
/// hole drilled through a lug into an undercut air gap (or through a single
/// overhanging lug into open air) is seen as air, while uncut or shallowly
/// drilled stock and off-grid points are still refused.
#[test]
fn prior_material_top_reads_carried_gap_and_cut_through_overhang() {
    use crate::stock_sim::{Body, CarriedStock, SideTurn, SimOp};

    let feed = |a: Point3, b: Point3| Move {
        kind: MoveKind::Feed,
        from: a,
        to: b,
        feed: Some(500.0),
        arc: None,
        axis: None,
        rotary: None,
    };
    let turn = SideTurn::from_matrix([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]], [0.0; 3]).expect("90 deg X");
    let hole_xy = Point2::new(0.0, -35.0);

    // 1. Two-lug clevis: stock 60 x 70 x 50, slot Y -15..15 Z 15..50 leaves lugs Y -35..-15 and Y 15..35.
    let dex = Dexel::block(-30.0, -35.0, 30.0, 35.0, 50.0, 1.0).expect("block");
    let mut stock = CarriedStock::Column(Body::on_floor(dex, 0.0));
    let slot_moves = [
        feed(Point3::new(-30.0, -5.0, 15.0), Point3::new(30.0, -5.0, 15.0)),
        feed(Point3::new(-30.0, 5.0, 15.0), Point3::new(30.0, 5.0, 15.0)),
    ];
    stock.simulate(&[SimOp { moves: &slot_moves, radius: 10.0, ball: false, cone: None, corner: None }]).expect("slot");
    let mut turned = match stock {
        CarriedStock::Column(b) => b.carry_side(&turn).expect("carry side"),
        CarriedStock::Field(_) => unreachable!(),
    };
    // Simulate a column-hull fallback (READ_BUDGET on a large part) where `active` is false
    // and the column top fills the gap, while retained history still holds Setup1's slot.
    let mut hull = {
        let mut h = turned.clone();
        h.dex.force_hull_fallback_for_test(35.0);
        CarriedStock::Column(h)
    };
    // Drill through the near lug (Z 15..35) down to Z 14 (1 mm into the gap).
    let drill_moves = [feed(Point3::new(0.0, -35.0, 36.0), Point3::new(0.0, -35.0, 14.0))];
    let drill_op = [SimOp { moves: &drill_moves, radius: 7.0, ball: false, cone: None, corner: None }];
    hull.simulate(&drill_op).expect("drill hull");
    let hull_dex = hull.into_body().expect("hull body").dex;
    let hull_cols = Columns::of_grid(&hull_dex);
    // Column hull alone reports the drill's bottom (14.0); `prior_material_top` sees the far lug (-15.0).
    assert_eq!(prior_surface(&hull_cols, hole_xy, 5.0), Some(14.0));
    assert_eq!(prior_material_top(&hull_cols, hole_xy, 5.0, 1e-6), Some(-15.0));

    // Stopping short inside the near lug (Z 18) still reports Z 18.0 (not air).
    let shallow_moves = [feed(Point3::new(0.0, -35.0, 36.0), Point3::new(0.0, -35.0, 18.0))];
    let mut shallow = CarriedStock::Column(turned.clone());
    shallow.simulate(&[SimOp { moves: &shallow_moves, radius: 7.0, ball: false, cone: None, corner: None }]).expect("shallow");
    let shallow_dex = shallow.into_body().expect("shallow body").dex;
    assert_eq!(prior_material_top(&Columns::of_grid(&shallow_dex), hole_xy, 5.0, 1e-6), Some(18.0));

    // 2. Single overhanging lug (cut away Y -35..15 Z 15..50): drilling through leaves empty spans.
    let dex2 = Dexel::block(-30.0, -35.0, 30.0, 35.0, 50.0, 1.0).expect("block");
    let mut one_lug = CarriedStock::Column(Body::on_floor(dex2, 0.0));
    let open_moves = [
        feed(Point3::new(-30.0, -25.0, 15.0), Point3::new(30.0, -25.0, 15.0)),
        feed(Point3::new(-30.0, -5.0, 15.0), Point3::new(30.0, -5.0, 15.0)),
        feed(Point3::new(-30.0, 5.0, 15.0), Point3::new(30.0, 5.0, 15.0)),
    ];
    one_lug.simulate(&[SimOp { moves: &open_moves, radius: 10.0, ball: false, cone: None, corner: None }]).expect("open");
    turned = match one_lug {
        CarriedStock::Column(b) => b.carry_side(&turn).expect("carry side"),
        CarriedStock::Field(_) => unreachable!(),
    };
    let mut one = CarriedStock::Column(turned);
    one.simulate(&drill_op).expect("drill overhang");
    let one_dex = one.into_body().expect("one body").dex;
    let one_cols = Columns::of_grid(&one_dex);
    // `prior_surface` sees `empty_top` (15.0); `prior_material_top` sees air (-inf).
    assert_eq!(prior_surface(&one_cols, hole_xy, 5.0), Some(15.0));
    assert_eq!(prior_material_top(&one_cols, hole_xy, 5.0, 1e-6), Some(f64::NEG_INFINITY));
    // Off-grid remains unreadable (`None`), never air.
    assert_eq!(prior_material_top(&one_cols, Point2::new(200.0, 200.0), 5.0, 1e-6), None);
}
