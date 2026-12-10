//! #5680: the skin law's geometry and its conviction, on the issue's tower.

use super::*;
use crate::cl::ArcMove;
use crate::geo2d::Point2;

fn tri(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> Triangle {
    Triangle::new(Point3::new(a[0], a[1], a[2]), Point3::new(b[0], b[1], b[2]), Point3::new(c[0], c[1], c[2]))
}

/// The issue's part: a base top at Z15 and a 60 x 40 tower to Z75.
fn tower() -> Vec<Triangle> {
    let (x0, x1, y0, y1, z0, z1) = (-30.0, 30.0, -20.0, 20.0, 15.0, 75.0);
    let quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| [tri(a, b, c), tri(a, c, d)];
    let mut f = Vec::new();
    f.extend(quad([-80.0, -80.0, z0], [80.0, -80.0, z0], [80.0, 80.0, z0], [-80.0, 80.0, z0]));
    f.extend(quad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]));
    f.extend(quad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]));
    f.extend(quad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]));
    f.extend(quad([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]));
    f.extend(quad([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]));
    f
}

fn rapid(from: [f64; 3], to: [f64; 3]) -> Move {
    Move::new(MoveKind::Rapid, Point3::new(from[0], from[1], from[2]), Point3::new(to[0], to[1], to[2]), None)
}

fn feed(from: [f64; 3], to: [f64; 3]) -> Move {
    Move::new(MoveKind::Feed, Point3::new(from[0], from[1], from[2]), Point3::new(to[0], to[1], to[2]), Some(3600.0))
}

/// A ring pass along the wall at X-55 (axis 25 from it) at `z`, ending at (-55, 0).
fn pass(z: f64) -> Move {
    feed([-55.0, -40.0, z], [-55.0, 0.0, z])
}

fn lift() -> Move {
    rapid([-55.0, 0.0, 15.001], [-55.0, 0.0, 100.0])
}

fn law(prior: f64) -> LeaveLaw {
    match LeaveLaw::of(25.0, prior, 0.0, 14.0, 0.0) {
        Some(l) => l,
        None => panic!("the skin law stands for a leave of {prior} ahead"),
    }
}

#[test]
fn the_disc_reads_the_wall_it_reaches_and_not_the_one_it_misses() {
    let f = tower();
    // The issue's axis, 25.000 from the wall at X-30: a disc of 25.3 reaches it.
    assert_eq!(part_top_in_disc(&f, -55.0, 0.0, 25.3), Some(75.0));
    // 25.4 from the wall: only the base.
    assert_eq!(part_top_in_disc(&f, -55.4, 0.0, 25.3), Some(15.0));
    // Off the part entirely.
    assert_eq!(part_top_in_disc(&f, -200.0, 0.0, 25.3), None);
}

#[test]
fn a_sloped_facet_peaks_up_its_slope_on_the_circle() {
    // z = x over a large facet: the disc about (0, 0) of radius 2 peaks at x = 2.
    let f = [tri([-50.0, -50.0, -50.0], [50.0, -50.0, 50.0], [0.0, 50.0, 0.0])];
    let top = part_top_in_disc(&f, 0.0, 0.0, 2.0).unwrap_or(f64::NAN);
    assert!((top - 2.0).abs() < 1e-9, "{top}");
}

#[test]
fn the_law_stands_only_when_a_thicker_skin_is_ahead() {
    assert!(LeaveLaw::of(25.0, 0.3, 0.0, 14.0, 0.0).is_some());
    assert!(LeaveLaw::of(25.0, 0.3, 0.3, 14.0, 0.0).is_none());
    assert!(LeaveLaw::of(25.0, 0.0, 0.0, 14.0, 0.0).is_none());
    assert!(LeaveLaw::of(f64::NAN, 0.3, 0.0, 14.0, 0.0).is_none());
}

#[test]
fn the_issue_lift_runs_through_the_skin_and_one_above_it_does_not() {
    let f = tower();
    let l = law(0.3);
    // One level at Z15.001: its flutes clear the skin to Z29.001, the skin stands to Z75.3.
    let moves = [pass(15.001), lift()];
    assert_eq!(l.skin_top(&f, &moves, 1), Some(75.3));
    let above = [pass(15.001), rapid([-55.0, 0.0, 76.3], [-55.0, 0.0, 100.0])];
    assert_eq!(l.skin_top(&f, &above, 1), None);
    // Beside the wall, but with no skin: the op keeps the leave ahead.
    let off = [feed([-55.31, -40.0, 15.001], [-55.31, 0.0, 15.001]), rapid([-55.31, 0.0, 15.001], [-55.31, 0.0, 100.0])];
    assert_eq!(l.skin_top(&f, &off, 1), None);
    // Out in the open, after a pass there: only the floor's skin, which the pass cleared.
    let open = [feed([-100.0, -40.0, 15.001], [-100.0, 0.0, 15.001]), rapid([-100.0, 0.0, 15.001], [-100.0, 0.0, 100.0])];
    assert_eq!(l.skin_top(&f, &open, 1), None);
    // Where nothing of the op cut, the floor's skin stands too.
    let floor = l.skin_top(&f, &open[1..], 0);
    assert!(floor.is_some_and(|t| (t - 15.3).abs() < 1e-9), "{floor:?}");
    // A feed is not judged.
    assert_eq!(l.skin_top(&f, &moves, 0), None);
}

#[test]
fn levels_that_rode_the_wall_without_a_gap_cleared_the_skin() {
    let f = tower();
    let l = law(2.0);
    // Stepdown 6 under 14 mm flutes from Z75 down: every band joins the next.
    let mut moves: Vec<Move> = (0..11).map(|k| pass(75.0 - 6.0 * f64::from(k))).collect();
    moves.push(pass(15.001));
    moves.push(lift());
    assert_eq!(l.skin_top(&f, &moves, moves.len() - 1), None);
}

#[test]
fn a_top_above_the_wall_with_skipped_levels_still_meets_the_skin() {
    // The pre-review's case: a Top above the tower, but only the levels at
    // Z75 and Z15.001 rode the wall (the rest mask skipped the others).
    let f = tower();
    let l = law(0.3);
    let moves = [pass(75.0), pass(15.001), lift()];
    assert_eq!(l.skin_top(&f, &moves, 2), Some(75.3));
    // A feed after the rapid, or one 1 mm off its axis, clears nothing for it.
    let late = [pass(15.001), lift(), pass(29.0)];
    assert_eq!(l.skin_top(&f, &late, 1), Some(75.3));
    let wide = [pass(15.001), feed([-56.0, -40.0, 29.0], [-56.0, 40.0, 29.0]), lift()];
    assert_eq!(l.skin_top(&f, &wide, 2), Some(75.3));
}

#[test]
fn an_arc_feed_clears_its_band_where_its_sweep_crosses_the_axis() {
    let f = tower();
    let l = law(0.3);
    // Arcs ending on the axis at Z19 .. Z61 join Z15.001 .. Z29.001 up to Z75 - under the skin top 75.3.
    let mut moves: Vec<Move> = Vec::new();
    for z in [61.0, 47.0, 33.0, 19.0] {
        let mut m = feed([-55.0, 20.0, z], [-55.0, 0.0, z]);
        m.arc = Some(ArcMove { center: Point2::new(-55.0, 10.0), ccw: true, plane: ArcPlane::Xy });
        moves.push(m);
    }
    moves.push(pass(15.001));
    moves.push(lift());
    assert_eq!(l.skin_top(&f, &moves, moves.len() - 1), Some(75.3));
    // A half circle at Z75 from (-65, 10) to (-45, 10): counter-clockwise it
    // sweeps through (-55, 0) and closes the gap; clockwise it passes (-55, 20).
    let half = |ccw: bool| {
        let mut m = feed([-65.0, 10.0, 75.0], [-45.0, 10.0, 75.0]);
        m.arc = Some(ArcMove { center: Point2::new(-55.0, 10.0), ccw, plane: ArcPlane::Xy });
        m
    };
    let mut wide = moves.clone();
    wide.insert(0, half(false));
    assert_eq!(l.skin_top(&f, &wide, wide.len() - 1), Some(75.3));
    moves.insert(0, half(true));
    assert_eq!(l.skin_top(&f, &moves, moves.len() - 1), None);
}

#[test]
fn verify_convicts_the_rapid_through_the_skin_by_name() {
    let f = tower();
    let l = law(2.0);
    let mut path = Toolpath::default();
    path.moves.push(pass(15.001));
    path.moves.push(lift());
    path.moves.push(rapid([-55.0, 0.0, 100.0], [-150.0, 0.0, 100.0]));
    path.moves.push(rapid([-150.0, 0.0, 100.0], [-150.0, 0.0, 20.0]));
    path.moves.push(feed([-56.0, 0.0, 15.001], [-56.0, 0.0, 78.0]));
    path.moves.push(rapid([-56.0, 0.0, 78.0], [-56.0, 0.0, 100.0]));
    path.moves.push(rapid([-56.0, 0.0, 100.0], [-56.0, 0.0, 20.0]));
    let mut warns = vec![Warning::RapidInStock { at: 1 }];
    convict_rapids_through_leave(&path, &f, &l, &mut warns);
    // The drop at X-56 rides down the band its fed lift cleared (Z15.001 to Z92): clear.
    assert_eq!(warns, vec![Warning::RapidInStock { at: 1 }]);
    // A drop beside the wall where nothing of the op fed: convicted.
    path.moves.push(rapid([-56.0, 0.0, 20.0], [-56.0, 0.0, 100.0]));
    path.moves.push(rapid([-56.0, 10.0, 100.0], [-56.0, 10.0, 16.0]));
    convict_rapids_through_leave(&path, &f, &l, &mut warns);
    assert_eq!(warns, vec![Warning::RapidInStock { at: 1 }, Warning::RapidInStock { at: 8 }]);
}

#[test]
fn a_rapid_that_drifts_more_than_the_vertical_tolerance_is_not_vertical() {
    assert!(is_vertical_rapid(&rapid([0.0, 0.0, 0.0], [VERTICAL_TOL * 0.5, 0.0, 10.0])));
    assert!(!is_vertical_rapid(&rapid([0.0, 0.0, 0.0], [VERTICAL_TOL * 2.0, 0.0, 10.0])));
    assert!(!is_vertical_rapid(&feed([0.0, 0.0, 0.0], [0.0, 0.0, 10.0])));
}

#[test]
fn a_bull_nose_clears_the_full_radius_only_over_its_corner() {
    // The pre-review's FP3: D50 R4, 14 mm flutes, levels 13 mm apart. On
    // paper the bands Z67..81, Z54..68, ... join; at the full radius each
    // starts 4 mm higher, so a strip of skin stands at every joint.
    let f = tower();
    let Some(bull) = LeaveLaw::of(25.0, 0.3, 0.0, 14.0, 4.0) else { panic!("law") };
    let moves = [pass(67.0), pass(54.0), pass(41.0), pass(28.0), pass(15.001), lift()];
    assert_eq!(bull.skin_top(&f, &moves, 5), Some(75.3));
    // A flat end mill's bands do join there.
    assert_eq!(law(0.3).skin_top(&f, &moves, 5), None);
    // 6 mm levels join under the corner too.
    let mut close: Vec<Move> = (0..11).map(|k| pass(75.0 - 6.0 * f64::from(k))).collect();
    close.push(pass(15.001));
    close.push(lift());
    assert_eq!(bull.skin_top(&f, &close, close.len() - 1), None);
}

#[test]
fn a_level_that_passed_farther_than_feed_near_clears_nothing() {
    // Levels from Z75 down that rode 0.06 mm off the rapid's axis: their
    // bands do not count, and the lift meets the skin.
    let f = tower();
    let off = |z: f64| feed([-55.06, -40.0, z], [-55.06, 0.0, z]);
    let mut moves: Vec<Move> = (0..11).map(|k| off(75.0 - 6.0 * f64::from(k))).collect();
    moves.push(pass(15.001));
    moves.push(lift());
    assert_eq!(law(0.3).skin_top(&f, &moves, moves.len() - 1), Some(75.3));
    // Within FEED_NEAR (0.04 mm off) they count.
    let near = |z: f64| feed([-55.04, -40.0, z], [-55.04, 0.0, z]);
    let mut moves: Vec<Move> = (0..11).map(|k| near(75.0 - 6.0 * f64::from(k))).collect();
    moves.push(pass(15.001));
    moves.push(lift());
    assert_eq!(law(0.3).skin_top(&f, &moves, moves.len() - 1), None);
}

/// #6190's low wall: a 60 x 40 block from Z0 to Z10, its wall at X-30.
fn low_block() -> Vec<Triangle> {
    let (x0, x1, y0, y1, z0, z1) = (-30.0, 30.0, -20.0, 20.0, 0.0, 10.0);
    let quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| [tri(a, b, c), tri(a, c, d)];
    let mut f = Vec::new();
    f.extend(quad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]));
    f.extend(quad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]));
    f.extend(quad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]));
    f.extend(quad([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]));
    f.extend(quad([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]));
    f
}

/// A radius-5 cutter with 20 mm flutes and `corner` over its tip, after a 2 mm leave ahead.
fn cornered(corner: f64) -> LeaveLaw {
    match LeaveLaw::of(5.0, 2.0, 0.0, 20.0, corner) {
        Some(l) => l,
        None => panic!("the skin law stands for a 2 mm leave ahead"),
    }
}

#[test]
fn a_ball_nose_rapid_down_into_its_corner_band_meets_the_skin() {
    // #6190's probe: the skin stands to Z12, 2 mm from the axis at X-34.
    // The ball's tip stops at Z8, but at Z12 its edge is 4.9 mm out: the
    // rapid drags it through the skin. No feed cut there first.
    let f = low_block();
    let drop = rapid([-34.0, 0.0, 50.0], [-34.0, 0.0, 8.0]);
    assert_eq!(cornered(5.0).skin_top(&f, &[drop], 0), Some(12.0));
    // A flat end mill met it already.
    assert_eq!(cornered(0.0).skin_top(&f, &[drop], 0), Some(12.0));
    // A feed whose tip passed the axis at Z8 swept the band with a corner as
    // wide at every height: the rapid down to Z8 runs where it cut.
    let fed = [feed([-34.0, -10.0, 8.0], [-34.0, 10.0, 8.0]), rapid([-34.0, 10.0, 8.0], [-34.0, 10.0, 50.0]), drop];
    assert_eq!(cornered(5.0).skin_top(&f, &fed, 2), None);
    // One whose tip stayed 1 mm higher did not reach the band's foot.
    let high = [feed([-34.0, -10.0, 9.0], [-34.0, 10.0, 9.0]), rapid([-34.0, 10.0, 9.0], [-34.0, 10.0, 50.0]), drop];
    assert_eq!(cornered(5.0).skin_top(&f, &high, 2), Some(12.0));
}

#[test]
fn a_bull_nose_rapid_down_into_its_corner_band_meets_the_skin() {
    // R2 corner, tip stopping at Z10.5: the skin top Z12 lies inside the
    // corner band Z10.5 .. Z12.5, which no feed cut.
    let f = low_block();
    let drop = [rapid([-34.0, 0.0, 50.0], [-34.0, 0.0, 10.5])];
    assert_eq!(cornered(2.0).skin_top(&f, &drop, 0), Some(12.0));
}

#[test]
fn verify_convicts_the_corner_band_drops_of_a_ball_and_a_bull_nose() {
    let f = low_block();
    for (corner, lo) in [(5.0, 8.0), (2.0, 10.5)] {
        let mut path = Toolpath::default();
        path.moves.push(rapid([-34.0, 0.0, 50.0], [-34.0, 0.0, lo]));
        path.moves.push(feed([-34.0, 0.0, lo], [-34.0, 10.0, lo]));
        let mut warns = Vec::new();
        convict_rapids_through_leave(&path, &f, &cornered(corner), &mut warns);
        assert_eq!(warns, vec![Warning::RapidInStock { at: 0 }], "corner {corner}");
    }
}
