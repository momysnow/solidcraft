//! Pins for sided-chain contact normalization and conservative bounds rejection (#4717).
//! Provenance: synthetic polylines and existing CL move vocabulary; no external geometry.

use super::*;
use crate::cl::{ArcPlane, Move};
use crate::geometry::Point3;

fn p(x: f64, y: f64) -> Point2 { Point2::new(x, y) }

fn wall(pts: Vec<Point2>, error: f64) -> SidedWall { SidedWall { label: "wall".into(), pts, error } }

fn clears(a: Point2, b: Point2, walls: &[SidedWall], distance: f64, boxes: bool) -> bool {
    blocking(a, b, walls, distance, 0.0, boxes).is_none()
}

#[test]
fn sub_contact_forward_and_returning_joins_keep_the_normalized_ride() {
    for sign in [-1.0, 1.0] {
        let run = vec![p(0.0, 0.0), p(10.0, 0.0), p(10.0 + sign * 5e-7, 0.0), p(20.0, 0.0)];
        let gap = (run[2].x - run[1].x).abs();
        assert!(gap > 1e-9 && gap < 1e-6);
        for boxes in [false, true] {
            assert_eq!(simple_with_boxes(&run, boxes).expect("joined line"), run,
                "the contact check must preserve the normalized ride and true endpoints");
        }
        assert_eq!(sided_chain_simple(&run).expect("public sided-chain door"), run);
    }
}

#[test]
fn contact_bounds_keep_retrace_and_self_touch_refusals() {
    let retrace = vec![p(0.0, 0.0), p(32.0, 0.0), p(16.0, 0.0)];
    let touch = vec![p(0.0, 0.0), p(20.0, 0.0), p(20.0, 20.0), p(10.0, 0.0), p(10.0, -10.0)];
    for (run, cause) in [(retrace, "retrace"), (touch, "touch")] {
        let plain = simple_with_boxes(&run, false).expect_err("ambiguous wall must refuse");
        let boxed = simple_with_boxes(&run, true).expect_err("bounds cannot excuse contact");
        assert!(plain.to_string().contains(cause), "expected {cause}: {plain}");
        assert!(boxed.to_string().contains(cause), "expected {cause}: {boxed}");
        assert_eq!(boxed, plain, "bounds must retain the same refusal and location");
        assert_eq!(boxed.location(), plain.location());
    }
}

fn twenty_level_path(y: f64) -> Toolpath {
    let mut moves = Vec::new();
    let mut at = Point3::new(0.0, y, 5.0);
    for level in 1..=20 {
        let entry = Point3::new(0.0, y, -(level as f64));
        let end = Point3::new(4999.0, y, entry.z);
        moves.push(Move::new(MoveKind::Plunge, at, entry, Some(100.0)));
        moves.push(Move::new(MoveKind::Feed, entry, end, Some(500.0)));
        moves.push(Move::new(MoveKind::Rapid, end, entry, None));
        at = entry;
    }
    Toolpath::new(moves)
}

#[test]
fn clearance_bounds_match_unfiltered_checks_for_five_thousand_points_and_twenty_levels() {
    let line: Vec<_> = (0..5000).map(|i| p(i as f64, 0.0)).collect();
    let simple_plain = simple_with_boxes(&line, false).expect("large straight wall is simple");
    let simple_boxed = simple_with_boxes(&line, true).expect("bounds retain the large simple wall");
    assert_eq!(simple_plain, line, "unfiltered contact check keeps the exact large ride");
    assert_eq!(simple_boxed, line, "bounds contact check keeps the exact large ride");
    assert_eq!(simple_boxed, simple_plain);
    let path = twenty_level_path(3.0);
    let distance = 2.5;
    let top = 0.0;
    let safe_walls = vec![wall(line.clone(), 0.0)];
    assert_eq!(safe_walls[0].pts.len(), 5000);
    assert_eq!(path.moves.iter().filter(|m| m.kind == MoveKind::Feed).count(), 20);
    let safe_plain = path_with_boxes(&path, &safe_walls, distance, top, false);
    let safe_boxed = path_with_boxes(&path, &safe_walls, distance, top, true);
    assert!(safe_plain.is_ok(), "the whole path clears the straight wall");
    assert_eq!(safe_boxed, safe_plain, "bounds must not change a safe answer");
    assert!(sided_chain_path_clear(&path, &safe_walls, distance, top).is_ok());

    let mut bent = line;
    bent[2500].y = 3.0;
    let unsafe_walls = vec![wall(bent, 0.0)];
    let plain = path_with_boxes(&path, &unsafe_walls, distance, top, false)
        .expect_err("the changed wall enters the cut");
    let boxed = path_with_boxes(&path, &unsafe_walls, distance, top, true)
        .expect_err("bounds cannot hide the changed wall");
    assert!(plain.to_string().contains("enters the whole selected wall"), "{plain}");
    assert!(boxed.to_string().contains("enters the whole selected wall"), "{boxed}");
    assert_eq!(boxed.to_string(), plain.to_string());
    assert_eq!(boxed.location(), plain.location());
    assert_eq!(boxed, plain, "the same refusal retains its ghost and location");
    let at = boxed.location().expect("located at the wall, not at the start of the long move");
    assert!((at.x - 2500.0).abs() < 1e-6 && (at.y - 3.0).abs() < 1e-9 && (at.z + 1.0).abs() < 1e-9, "{at:?}");
}

#[test]
fn sub_graze_clearance_rejects_crossing_and_touch_in_both_box_modes() {
    let walls = vec![wall(vec![p(0.0, 0.0), p(10.0, 0.0)], 0.0)];
    for boxes in [false, true] {
        assert!(!clears(p(5.0, -1.0), p(5.0, 1.0), &walls, 0.008, boxes), "crossing gap is zero");
        assert!(!clears(p(5.0, 0.0), p(5.0, 1.0), &walls, 0.008, boxes), "touch gap is zero");
        assert!(clears(p(0.0, 0.008), p(10.0, 0.008), &walls, 0.008, boxes), "full-radius separated control");
        // At and above 0.02 the original 0.01 allowance is unchanged.
        assert!(clears(p(0.0, 0.01), p(10.0, 0.01), &walls, 0.02, boxes));
        assert!(!clears(p(0.0, 0.009), p(10.0, 0.009), &walls, 0.02, boxes));
    }
}

#[test]
fn a_feed_that_clears_only_the_chord_of_a_capped_arc_is_blocked_in_both_box_modes() {
    // The top chord of an R10000 arc (center 0,-10000) sampled at the 1024
    // cap. The drawn arc reaches Y0 there and meets the feed near X+-1.
    let half = std::f64::consts::PI / 2048.0;
    let (x, y) = (10_000.0 * half.sin(), -20_000.0 * (half / 2.0).sin().powi(2));
    let error = -y;
    assert!((error - 0.011765).abs() < 1e-5, "{error}");
    let capped = vec![wall(vec![p(x, y), p(-x, y)], error)];
    let (a, b) = (p(-2.0, -0.00005), p(2.0, -0.00005));
    for boxes in [false, true] {
        assert!(clears(a, b, &[wall(vec![p(x, y), p(-x, y)], 0.0)], 0.008, boxes),
            "without its error the chord alone looks clear");
        assert!(!clears(a, b, &capped, 0.008, boxes), "the drawn arc crosses this feed");
        assert!(clears(p(-2.0, 0.05), p(2.0, 0.05), &capped, 0.008, boxes), "a feed clear of the drawn arc");
    }
    // Its own ride can never prove such a wall, for a tiny or a common cutter.
    assert!(!sided_wall_resolves(&capped[0], 0.008));
    assert!(!sided_wall_resolves(&capped[0], 2.0));
    // Requested and moderately capped errors stay usable; a missing bound never does.
    assert!(sided_wall_resolves(&wall(Vec::new(), WALL_CHORD), 0.008));
    assert!(sided_wall_resolves(&wall(Vec::new(), 0.0012), 2.0));
    assert!(!sided_wall_resolves(&wall(Vec::new(), f64::NAN), 2.0));
}

#[test]
fn sampling_errors_within_the_request_keep_the_existing_limit_and_larger_ones_tighten_it() {
    let pts = vec![p(0.0, 0.0), p(10.0, 0.0)];
    let feed = |y: f64| (p(0.0, y), p(10.0, y));
    for boxes in [false, true] {
        let (a, b) = feed(1.9901);
        assert!(clears(a, b, &[wall(pts.clone(), WALL_CHORD)], 2.0, boxes), "within the request: 2.0 - 0.01");
        assert!(!clears(a, b, &[wall(pts.clone(), 0.0025)], 2.0, boxes), "0.002 mm past it raises the limit");
        let (a, b) = feed(1.9921);
        assert!(clears(a, b, &[wall(pts.clone(), 0.0025)], 2.0, boxes), "clear of the raised limit");
    }
}

#[test]
fn a_refusal_marks_the_crossing_or_the_deepest_nearest_point() {
    let z = |x, y, z| Point3::new(x, y, z);
    let cross = contact(z(20.0, -10.0, 8.0), z(20.0, 10.0, 8.0), p(0.0, 0.0), p(40.0, 0.0));
    assert!((cross.x - 20.0).abs() < 1e-9 && cross.y.abs() < 1e-9 && (cross.z - 8.0).abs() < 1e-9, "{cross:?}");
    let back = contact(z(20.0, 10.0, 8.0), z(20.0, -10.0, 8.0), p(0.0, 0.0), p(40.0, 0.0));
    assert!((back.x - 20.0).abs() < 1e-9 && back.y.abs() < 1e-9, "travel direction must not move it: {back:?}");
    let plunge = contact(z(5.0, 1.0, 10.0), z(5.0, 1.0, 8.0), p(0.0, 0.0), p(40.0, 0.0));
    assert_eq!(plunge, z(5.0, 1.0, 8.0));
    let beside = contact(z(0.0, 1.0, 8.0), z(40.0, 1.0, 8.0), p(30.0, 0.0), p(30.0, -5.0));
    assert!((beside.x - 30.0).abs() < 1e-9 && (beside.y - 1.0).abs() < 1e-9, "{beside:?}");
}

// An R2 quarter arc from Z2 down to a tangent bottom at the origin, along +X
// in XZ and along +Y in YZ.
fn vertical_quarter(plane: ArcPlane) -> Move {
    let (from, ccw) = if plane == ArcPlane::Yz {
        (Point3::new(0.0, -2.0, 2.0), true)
    } else {
        (Point3::new(-2.0, 0.0, 2.0), false)
    };
    let m = Move::new(MoveKind::Feed, from, Point3::new(0.0, 0.0, 0.0), Some(100.0))
        .with_arc_in(p(0.0, 2.0), ccw, plane);
    let (radius, sweep) = m.arc.expect("arc").radius_sweep(m.from, m.to);
    assert!((radius - 2.0).abs() < 1e-9 && (sweep - std::f64::consts::FRAC_PI_2).abs() < 1e-9,
        "the fixture must be the short quarter: {radius} {sweep}");
    m
}

#[test]
fn a_vertical_arc_that_enters_below_the_top_before_its_chord_does_is_blocked() {
    // The arc is at Z0.000756 over a wall 0.055 short of its end, under a top
    // of 0.001. Its last chord only reaches that top near 0.032, clear of it.
    for plane in [ArcPlane::Xz, ArcPlane::Yz] {
        let m = vertical_quarter(plane);
        let along = |q: Point3| if plane == ArcPlane::Yz { q.y } else { q.x };
        let across = |s: f64| if plane == ArcPlane::Yz { vec![p(-1.0, s), p(1.0, s)] } else { vec![p(s, -1.0), p(s, 1.0)] };
        let (a, b) = *m.segments3(CHORD).last().expect("chords");
        let chord_entry = along(a) + (a.z - 0.001) / (a.z - b.z) * (along(b) - along(a));
        assert!(a.z > 0.001 && chord_entry > -0.045, "the chord must hide the crossing: {a:?} {chord_entry}");
        let chord_z = a.z + (-0.055 - along(a)) / (along(b) - along(a)) * (b.z - a.z);
        let path = Toolpath::new(vec![m]);
        for boxes in [false, true] {
            let check = |s: f64, top: f64| path_with_boxes(&path, &[wall(across(s), 0.0)], 0.008, top, boxes);
            let error = check(-0.055, 0.001).expect_err("the arc crosses this wall in the material");
            let at = error.location().expect("the crossing must be marked");
            assert!((along(at) + 0.055).abs() < 1e-9 && (at.z - chord_z).abs() < 1e-9, "{plane:?}: {at:?}");
            assert!(check(-1.0, 0.001).is_ok(), "{plane:?}: the arc is 0.27 mm above the material over this wall");
            assert!(check(-0.055, -0.01).is_ok(), "{plane:?}: an arc wholly in air cuts nothing");
        }
    }
}

// A spiral about the origin, R10000 to R100000 over 0.1 radians, which the
// walker samples at its 1024 cap. With it, the true curve's point and its
// first chord's point halfway through that chord's sweep.
fn capped_spiral(plane: ArcPlane) -> (Move, Point2, Point2) {
    let at = |t: f64| {
        let r = 10_000.0 + 90_000.0 * t;
        p(r * (0.1 * t).cos(), r * (0.1 * t).sin())
    };
    let lift = |q: Point2| {
        if plane.is_xy() { Point3::new(q.x, q.y, -1.0) } else { Point3::new(q.x, 0.0, q.y) }
    };
    // X toward Z turns clockwise in XZ, X toward Y counterclockwise in XY.
    let m = Move::new(MoveKind::Feed, lift(at(0.0)), lift(at(1.0)), Some(100.0))
        .with_arc_in(p(0.0, 0.0), plane.is_xy(), plane);
    let (radius, sweep) = m.arc.expect("arc").radius_sweep(m.from, m.to);
    assert!((radius - 100_000.0).abs() < 1e-6 && (sweep - 0.1).abs() < 1e-9, "{radius} {sweep}");
    let segments = m.segments3(CHORD);
    assert_eq!(segments.len(), 1024, "the chord cap must apply");
    let flat = |q: Point3| if plane.is_xy() { p(q.x, q.y) } else { p(q.x, q.z) };
    let (a, b) = (flat(segments[0].0), flat(segments[0].1));
    (m, at(0.5 / 1024.0), p(0.5 * (a.x + b.x), 0.5 * (a.y + b.y)))
}

#[test]
fn a_vertical_spiral_is_clipped_by_the_error_its_chords_really_have() {
    let (m, curve, chord) = capped_spiral(ArcPlane::Xz);
    let path = Toolpath::new(vec![m]);
    let walls = [wall(vec![p(curve.x, -1.0), p(curve.x, 1.0)], 0.0)];
    // The curve is 0.0001 under this top at the wall. Its chord there is more
    // than the requested error over it, so that error alone drops the crossing.
    let top = curve.y + 0.0001;
    let chord_z = chord.y * (curve.x - 10_000.0) / (chord.x - 10_000.0);
    assert!(chord_z > top + CHORD + 0.001, "the chord must hide the crossing: {chord_z} {top}");
    for boxes in [false, true] {
        assert!(path_with_boxes(&path, &walls, 0.008, top, boxes).is_err(),
            "the spiral crosses this wall in the material");
        assert!(path_with_boxes(&path, &walls, 0.008, curve.y - 0.01, boxes).is_ok(),
            "0.01 mm above the material it cuts nothing");
    }
}

#[test]
fn a_flat_spiral_is_kept_off_a_wall_by_the_error_its_chords_really_have() {
    let (m, curve, chord) = capped_spiral(ArcPlane::Xy);
    let (a, b) = m.segments3(CHORD)[0];
    let len = (b.x - a.x).hypot(b.y - a.y);
    let (dx, dy) = ((b.x - a.x) / len, (b.y - a.y) / len);
    let path = Toolpath::new(vec![m]);
    // A 2 mm wall beside the chord's middle, on the curve's side of it.
    let beside = |gap: f64| {
        let c = p(chord.x + dy * gap, chord.y - dx * gap);
        wall(vec![p(c.x - dx, c.y - dy), p(c.x + dx, c.y + dy)], 0.0)
    };
    let near = beside(0.0045);
    let true_gap = point_segment_distance(curve, near.pts[0], near.pts[1]);
    assert!(true_gap < 0.0025, "the curve must be closer than its chord: {true_gap}");
    for boxes in [false, true] {
        let check = |w: SidedWall| path_with_boxes(&path, &[w], 0.008, 0.0, boxes);
        assert!(check(beside(0.0045)).is_err(), "the chord keeps the 0.004 limit, the curve does not");
        assert!(check(beside(0.0055)).is_ok(), "clear with the chord's real error counted");
    }
}

#[test]
fn a_circle_keeps_its_sagitta_and_an_entry_mismatch_keeps_the_requested_error() {
    // Equal radii keep the circular sagitta, at the cap as well.
    let r = 1_000_000.0;
    let m = Move::new(MoveKind::Feed, Point3::new(r, 0.0, -1.0), Point3::new(0.0, r, -1.0), Some(100.0))
        .with_arc_in(p(0.0, 0.0), true, ArcPlane::Xy);
    let n = m.segments3(CHORD).len();
    assert_eq!(n, 1024, "the chord cap must apply");
    let step = std::f64::consts::FRAC_PI_2 / n as f64;
    let sagitta = 2.0 * r * (step / 4.0).sin().powi(2);
    assert!((arc_error(&m, m.arc.expect("arc"), n) - sagitta).abs() < 1e-9, "{sagitta}");
    // The largest end-radius mismatch a vertical entry arc may have, 0.0001 mm.
    let m = Move::new(MoveKind::Feed, Point3::new(-2.0001, 0.0, 2.0), Point3::new(0.0, 0.0, 0.0), Some(100.0))
        .with_arc_in(p(0.0, 2.0), false, ArcPlane::Xz);
    let error = arc_error(&m, m.arc.expect("arc"), m.segments3(CHORD).len());
    assert!((error - CHORD).abs() < 1e-8, "an ordinary entry keeps the requested error: {error}");
}

#[test]
fn a_straight_move_is_still_clipped_at_the_material_top_itself() {
    // It reaches Z0.001 at X-0.1 and Z0.002 at X-0.2. Only an arc needs the margin.
    let path = Toolpath::new(vec![Move::new(MoveKind::Feed,
        Point3::new(-1.0, 0.0, 0.01), Point3::new(0.0, 0.0, 0.0), Some(100.0))]);
    for boxes in [false, true] {
        let check = |x: f64| path_with_boxes(&path, &[wall(vec![p(x, -1.0), p(x, 1.0)], 0.0)], 0.008, 0.001, boxes);
        assert!(check(-0.15).is_ok(), "this wall is crossed above the material");
        assert!(check(-0.05).is_err(), "this wall is crossed in the material");
    }
}

#[test]
fn a_clipped_refusal_marks_the_true_height_and_its_ghost_stops_at_the_refused_move() {
    let z = |x, y, z| Point3::new(x, y, z);
    let feed = |from, to| Move::new(MoveKind::Feed, from, to, Some(100.0));
    let walls = [wall(vec![p(3.0, -5.0), p(3.0, 5.0)], 0.0)];
    // The same slope down into the material and up out of it.
    let down = vec![feed(z(-5.0, 0.0, 2.0), z(0.0, 0.0, 2.0)), feed(z(0.0, 0.0, 2.0), z(4.0, 0.0, -2.0)),
        feed(z(4.0, 0.0, -2.0), z(9.0, 0.0, -2.0))];
    let up = vec![feed(z(9.0, 0.0, -2.0), z(4.0, 0.0, -2.0)), feed(z(4.0, 0.0, -2.0), z(0.0, 0.0, 2.0)),
        feed(z(0.0, 0.0, 2.0), z(-5.0, 0.0, 2.0))];
    for moves in [down, up] {
        let path = Toolpath::new(moves.clone());
        for boxes in [false, true] {
            let error = path_with_boxes(&path, &walls, 0.5, 0.0, boxes).expect_err("the slope crosses the wall");
            let at = error.location().expect("marked");
            assert!((at.x - 3.0).abs() < 1e-9 && at.y.abs() < 1e-9 && (at.z + 1.0).abs() < 1e-9, "{at:?}");
            assert_eq!(error.ghost().expect("the refused moves must show").moves(), &moves[..2],
                "no move after the refused one may show");
        }
    }
}
