//! #4848: the open run's run-out is judged exactly against the stock. A
//! rib of stock on the run-out line - thinner than the kerf, or thinner
//! than one sample step - is refused by name; a rib beside the line and
//! the plain cut-off still pass. The wire and gap are SYNTHETIC (#290).

use super::*;

/// 100 x 50 plate, and optionally a rib along X at `y0..y1` over `x0..x1`.
fn stock(rib: Option<(f64, f64, f64, f64)>) -> Region {
    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| {
        Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).unwrap()
    };
    let mut loops = vec![rect(0.0, 0.0, 100.0, 50.0)];
    loops.extend(rib.map(|(x0, y0, x1, y1)| rect(x0, y0, x1, y1)));
    Region::new(loops).unwrap()
}

fn params(side: WireSide, stock: Region, clearance: f64) -> WireParams {
    WireParams {
        wire_diameter: 0.25,
        gap: 0.04,
        condition: "C110".into(),
        side,
        start: None,
        plane_z: -12.0,
        stock: Some(stock),
        clearance,
        sharp_corners: false,
        tabs: None,
        overlap: 0.0,
    }
}

/// The cut-off across the plate at X60, travelling +Y.
fn cut_off() -> Vec<Vec<Point2>> {
    vec![vec![Point2::new(60.0, 0.0), Point2::new(60.0, 50.0)]]
}

/// A rib 0.2 mm wide (under twice the 0.165 mm kerf offset, so no point
/// of it stands deeper than the offset) 0.6 mm past the plate's edge: the
/// run-out leaves the plate, crosses the rib and would cut it.
#[test]
fn a_run_out_through_a_rib_thinner_than_the_kerf_is_refused_by_name() {
    let rib = stock(Some((0.0, 50.6, 100.0, 50.8)));
    for side in [WireSide::Right, WireSide::Left, WireSide::Centre] {
        let why = wire_contour(&[], &cut_off(), &params(side, rib.clone(), 1.0)).expect_err("a run-out through stock never generates").to_string();
        assert!(why.contains("wire's run-out near") && why.contains("crosses the stock"), "{side:?}: {why}");
    }
}

/// A 0.5 mm rib 50 mm past the edge, with a 100 mm clearance: the 256
/// run-out samples stand about 0.59 mm apart, so a rib between two of
/// them was stepped over. Each place along the run-out is refused.
#[test]
fn a_rib_thinner_than_one_sample_step_on_the_run_out_line_is_refused() {
    for i in 0..12 {
        let y0 = 100.0 + 0.05 * f64::from(i);
        let rib = stock(Some((0.0, y0, 100.0, y0 + 0.5)));
        let why = wire_contour(&[], &cut_off(), &params(WireSide::Right, rib, 100.0)).expect_err("refused").to_string();
        assert!(why.contains("crosses the stock"), "rib at Y{y0}: {why}");
    }
}

/// The same rib at the threading end (below the plate) is refused too.
#[test]
fn a_rib_on_the_threading_line_is_refused() {
    let rib = stock(Some((0.0, -0.8, 100.0, -0.6)));
    let why = wire_contour(&[], &cut_off(), &params(WireSide::Right, rib, 1.0)).expect_err("refused").to_string();
    assert!(why.contains("crosses the stock"), "{why}");
}

/// A rib that starts closer to the run's end than the kerf offset (0.1 mm
/// past the plate's edge, 0.2 mm wide) is a second body, not the wire's
/// own kerf at the end: it is refused on each side and at both ends.
#[test]
fn a_rib_closer_than_the_kerf_offset_to_the_run_end_is_refused() {
    let past_end = stock(Some((0.0, 50.1, 100.0, 50.3)));
    for side in [WireSide::Right, WireSide::Left, WireSide::Centre] {
        let why = wire_contour(&[], &cut_off(), &params(side, past_end.clone(), 1.0)).expect_err("refused").to_string();
        assert!(why.contains("crosses the stock"), "{side:?}: {why}");
    }
    let before_start = stock(Some((0.0, -0.3, 100.0, -0.1)));
    let why = wire_contour(&[], &cut_off(), &params(WireSide::Right, before_start, 1.0)).expect_err("refused").to_string();
    assert!(why.contains("crosses the stock"), "{why}");
}

/// A rib beside the run-out line (it does not reach X60) changes nothing:
/// the cut-off generates the same path as on the plain plate.
#[test]
fn a_rib_beside_the_run_out_line_still_passes() {
    let plain = wire_contour(&[], &cut_off(), &params(WireSide::Right, stock(None), 1.0)).unwrap();
    let beside = wire_contour(&[], &cut_off(), &params(WireSide::Right, stock(Some((70.0, 50.6, 100.0, 50.8))), 1.0)).unwrap();
    // The run-out's bisection reads a different distance field, so the
    // end points agree to rounding, not to the bit.
    assert_eq!(plain.moves.len(), beside.moves.len());
    for (a, b) in plain.moves.iter().zip(&beside.moves) {
        assert!((a.from.x - b.from.x).abs() < 1e-9 && (a.from.y - b.from.y).abs() < 1e-9, "{a:?} {b:?}");
        assert!((a.to.x - b.to.x).abs() < 1e-9 && (a.to.y - b.to.y).abs() < 1e-9, "{a:?} {b:?}");
    }
    // A slanted plate edge: the wire stands inside the kerf at the run's
    // end (the lead piece) and still runs out.
    let slant = Region::new(vec![Loop::new(vec![Point2::new(0.0, 0.0), Point2::new(100.0, 0.0), Point2::new(100.0, 60.0), Point2::new(0.0, 40.0)]).unwrap()]).unwrap();
    let edge_y = 40.0 + 0.2 * 60.0;
    let run = vec![vec![Point2::new(60.0, 0.0), Point2::new(60.0, edge_y)]];
    for side in [WireSide::Right, WireSide::Left] {
        wire_contour(&[], &run, &params(side, slant.clone(), 1.0)).unwrap_or_else(|e| panic!("{side:?}: {e}"));
    }
}

/// The wire centre's X on the X60 cut-off for each side (kerf offset
/// 0.125 + 0.04 = 0.165 mm; +Y travel puts Right at +X).
fn wire_x(side: WireSide) -> f64 {
    match side {
        WireSide::Right => 60.165,
        WireSide::Left => 59.835,
        _ => 60.0,
    }
}

/// A second body 5 mm wide beside the run-out line, its near face `gap`
/// from the wire centre on the +X (`plus`) or -X side, from 0.6 mm past
/// the plate's edge to Y55. The wire centre never enters it.
fn beside(side: WireSide, gap: f64, plus: bool) -> Region {
    let x = wire_x(side);
    let (x0, x1) = if plus { (x + gap, x + gap + 5.0) } else { (x - gap - 5.0, x - gap) };
    stock(Some((x0, 50.6, x1, 55.0)))
}

/// #4974: a body whose face stands 0.1 mm from the wire centre - closer
/// than the 0.165 mm kerf offset - is burnt 0.065 mm deep by the kerf.
/// Refused by name on each side, with the body on either side of the line.
#[test]
fn a_body_beside_the_run_out_within_the_kerf_offset_is_refused_by_name() {
    for side in [WireSide::Right, WireSide::Left, WireSide::Centre] {
        for plus in [true, false] {
            let why = wire_contour(&[], &cut_off(), &params(side, beside(side, 0.1, plus), 1.0))
                .expect_err("a kerf that burns a second body never generates")
                .to_string();
            assert!(
                why.contains("wire's kerf beside the run-out near") && why.contains("closer to the run-out line than the kerf offset"),
                "{side:?} plus={plus}: {why}"
            );
        }
    }
}

/// #4974: the same body beside the threading line (below the plate).
#[test]
fn a_body_beside_the_threading_line_within_the_kerf_offset_is_refused() {
    for plus in [true, false] {
        let x = wire_x(WireSide::Right);
        let (x0, x1) = if plus { (x + 0.1, x + 5.1) } else { (x - 5.1, x - 0.1) };
        let body = stock(Some((x0, -5.0, x1, -0.6)));
        let why = wire_contour(&[], &cut_off(), &params(WireSide::Right, body, 1.0)).expect_err("refused").to_string();
        assert!(why.contains("wire's kerf beside the run-out near"), "plus={plus}: {why}");
    }
}

/// #4974: a sliver thinner than the kerf offset that lies wholly inside
/// the kerf band (0.05 to 0.10 mm from the wire centre) crosses neither
/// the centre line nor the band's two rims; it is still refused.
#[test]
fn a_sliver_wholly_inside_the_kerf_band_is_refused() {
    let x = wire_x(WireSide::Centre);
    let sliver = stock(Some((x + 0.05, 50.6, x + 0.10, 50.9)));
    let why = wire_contour(&[], &cut_off(), &params(WireSide::Centre, sliver, 1.0)).expect_err("refused").to_string();
    assert!(why.contains("wire's kerf beside the run-out near"), "{why}");
}

/// #4974: a body whose near face is a saw of 600 points inside the kerf
/// band is more than the band check judges; it is refused by name, never
/// passed unjudged.
#[test]
fn more_outline_points_in_the_kerf_band_than_the_check_judges_is_refused() {
    let x = wire_x(WireSide::Centre);
    let mut saw = vec![Point2::new(x + 5.0, 55.0), Point2::new(x + 5.0, 50.6)];
    saw.extend((0..600).map(|i| Point2::new(x + if i % 2 == 0 { 0.05 } else { 0.06 }, 50.6 + 4.4 * f64::from(i) / 599.0)));
    let rect = Loop::new(vec![Point2::new(0.0, 0.0), Point2::new(100.0, 0.0), Point2::new(100.0, 50.0), Point2::new(0.0, 50.0)]).unwrap();
    let body = Region::new(vec![rect, Loop::new(saw).unwrap()]).unwrap();
    let why = wire_contour(&[], &cut_off(), &params(WireSide::Centre, body, 1.0)).expect_err("refused").to_string();
    assert!(why.contains("600 stock outline points inside its kerf band") && why.contains("too many to judge"), "{why}");
}

/// #4974: a body whose face stands exactly one kerf offset from the wire
/// centre is touched by the kerf's rim and not cut: it still generates,
/// on each side and with the body on either side of the line.
#[test]
fn a_body_exactly_one_kerf_offset_beside_the_run_out_still_passes() {
    for side in [WireSide::Right, WireSide::Left, WireSide::Centre] {
        for plus in [true, false] {
            wire_contour(&[], &cut_off(), &params(side, beside(side, 0.165, plus), 1.0)).unwrap_or_else(|e| panic!("{side:?} plus={plus}: {e}"));
        }
    }
}

/// #4974 review: a second body just past a slanted plate edge, its face
/// 0.1 mm from the Centre wire. The band line on that side starts inside
/// the second body, not in the plate that the run leaves, so its lead
/// piece is judged: the kerf burns 0.065 mm of the body. Refused by name.
#[test]
fn a_second_body_past_a_slanted_edge_inside_the_kerf_band_is_refused() {
    let edge = |x: f64| 40.0 + 0.2 * x;
    let plate = Loop::new(vec![Point2::new(0.0, 0.0), Point2::new(100.0, 0.0), Point2::new(100.0, 60.0), Point2::new(0.0, 40.0)]).unwrap();
    let body = Loop::new(vec![Point2::new(55.0, edge(55.0) + 0.01), Point2::new(59.9, edge(59.9) + 0.01), Point2::new(59.9, 55.0), Point2::new(55.0, 55.0)]).unwrap();
    let run = vec![vec![Point2::new(60.0, 0.0), Point2::new(60.0, edge(60.0))]];
    let why = wire_contour(&[], &run, &params(WireSide::Centre, Region::new(vec![plate, body]).unwrap(), 1.0)).expect_err("refused").to_string();
    assert!(why.contains("wire's kerf beside the run-out near") && why.contains("closer to the run-out line than the kerf offset"), "{why}");
}

/// #4974 review: a wall of the plate itself that starts at the run's end
/// and runs along the run-out line, its face 0.1 mm from the Centre wire.
/// The sideways step from the run's end crosses the wall's face, so the
/// band line's lead piece is judged and the burnt wall is refused.
#[test]
fn a_wall_of_the_same_stock_beside_the_run_out_inside_the_kerf_band_is_refused() {
    let plate = Loop::new(vec![
        Point2::new(0.0, 0.0),
        Point2::new(100.0, 0.0),
        Point2::new(100.0, 55.0),
        Point2::new(60.1, 55.0),
        Point2::new(60.1, 50.0),
        Point2::new(0.0, 50.0),
    ])
    .unwrap();
    let why = wire_contour(&[], &cut_off(), &params(WireSide::Centre, Region::new(vec![plate]).unwrap(), 1.0)).expect_err("refused").to_string();
    assert!(why.contains("wire's kerf beside the run-out near") && why.contains("closer to the run-out line than the kerf offset"), "{why}");
}

/// The plate with a wall over Y50..Y55 whose face stands at `face` and
/// starts at the run's end; the wall is on the +X side (`plus`) or -X side.
fn wall(face: f64, plus: bool) -> Region {
    let p = |x: f64, y: f64| Point2::new(x, y);
    let pts = if plus {
        vec![p(0.0, 0.0), p(100.0, 0.0), p(100.0, 55.0), p(face, 55.0), p(face, 50.0), p(0.0, 50.0)]
    } else {
        vec![p(0.0, 0.0), p(100.0, 0.0), p(100.0, 50.0), p(face, 50.0), p(face, 55.0), p(0.0, 55.0)]
    };
    Region::new(vec![Loop::new(pts).unwrap()]).unwrap()
}

/// #4996: a wall face on the wire centre line (X60), or within the edge
/// tolerance of it, starts at the run's end. The sideways step to the band
/// line touches the face only at its start or runs along the plate edge,
/// so the step crosses no edge; the kerf still burns 0.165 mm of the wall
/// over 5 mm. Refused by name, with the wall on either side.
#[test]
fn a_wall_face_on_the_wire_centre_line_is_refused_by_name() {
    for (face, plus) in [(60.0, true), (60.0005, true), (60.0, false), (59.9995, false)] {
        let why = wire_contour(&[], &cut_off(), &params(WireSide::Centre, wall(face, plus), 1.0))
            .expect_err("a kerf that burns the wall face never generates")
            .to_string();
        assert!(
            why.contains("wire's kerf beside the run-out near") && why.contains("closer to the run-out line than the kerf offset"),
            "face X{face}: {why}"
        );
    }
}

/// The signed depth inside `stock` (positive inside), as the run-out
/// judges it.
fn signed_depth(stock: &Region, q: Point2) -> f64 {
    let d = stock.loops().iter().map(|l| super::ring::pt_ring(q, l.points())).fold(f64::INFINITY, f64::min);
    if stock.contains(q) {
        d
    } else {
        -d
    }
}

/// Judge the run-out `from`-`to` with the 0.165 mm kerf offset directly.
fn judge(stock: &Region, from: Point2, to: Point2) -> Option<super::run_out::RunOutCut> {
    super::run_out::run_out_cut(stock, from, to, 0.165, |q| signed_depth(stock, q))
}

/// #4996 review: a run-out shorter than the edge tolerance shows no exit
/// crossing on its band line, so the band line has no exit edge. The lead
/// piece is judged, and the wall on the centre line is refused.
#[test]
fn a_band_line_with_no_exit_crossing_is_judged() {
    let cut = judge(&wall(60.0, true), Point2::new(60.0, 50.0), Point2::new(60.0, 50.0005));
    assert!(matches!(cut, Some(super::run_out::RunOutCut::Beside(_, d)) if d > 0.1), "a wall in the kerf band passed");
}

/// #4996 review: a wall face that slants 0.15 mm in X for each 1 mm in Y
/// from the run's end. The outer band rim never leaves the wall over the
/// 1 mm run-out, and its end is only 0.015 mm deep, so the chord to that
/// end is shallow. A band line that never leaves the stock has no exit
/// edge: its lead piece is judged and the burnt wall is refused.
#[test]
fn a_band_line_that_never_leaves_the_stock_is_judged() {
    let p = |x: f64, y: f64| Point2::new(x, y);
    let slant = Region::new(vec![Loop::new(vec![p(0.0, 0.0), p(100.0, 0.0), p(100.0, 55.0), p(60.75, 55.0), p(60.0, 50.0), p(0.0, 50.0)]).unwrap()]).unwrap();
    let cut = judge(&slant, p(60.0, 50.0), p(60.0, 51.0));
    assert!(matches!(cut, Some(super::run_out::RunOutCut::Beside(_, d)) if d > 0.1), "a wall in the kerf band passed");
}

/// #4996: a sliver 0.02 mm wide, 0.01 to 0.03 mm from the Centre wire, that
/// misses the band rims and the fixed lines at half the kerf offset. Only
/// the lines through its own outline points and the midline between them
/// pass through it; it is refused by name.
#[test]
fn a_sliver_between_the_fixed_band_lines_is_refused() {
    let sliver = stock(Some((60.01, 50.6, 60.03, 50.9)));
    let why = wire_contour(&[], &cut_off(), &params(WireSide::Centre, sliver, 1.0)).expect_err("refused").to_string();
    assert!(why.contains("wire's kerf beside the run-out near"), "{why}");
}
