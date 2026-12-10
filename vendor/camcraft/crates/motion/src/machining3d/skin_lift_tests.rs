//! #5680: the pass-end lift beside a wall with stock ahead feeds through it.

use super::*;
use camcraft_sim::verify::{Warning, convict_rapids_through_leave};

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

fn mv(kind: MoveKind, from: [f64; 3], to: [f64; 3]) -> Move {
    let feed = (kind != MoveKind::Rapid).then_some(3600.0);
    Move::new(kind, Point3::new(from[0], from[1], from[2]), Point3::new(to[0], to[1], to[2]), feed)
}

/// A pass along the tower's wall at X-55 (axis 25 from it), the lift at
/// its end, the hop, a drop at the wall again, a pass out into the open
/// and the lift there.
fn issue_path() -> Toolpath {
    let mut p = Toolpath::default();
    p.moves.push(mv(MoveKind::Feed, [-55.0, -40.0, 15.001], [-55.0, 0.0, 15.001]));
    p.moves.push(mv(MoveKind::Rapid, [-55.0, 0.0, 15.001], [-55.0, 0.0, 100.0]));
    p.moves.push(mv(MoveKind::Rapid, [-55.0, 0.0, 100.0], [-54.995, 10.0, 100.0]));
    p.moves.push(mv(MoveKind::Rapid, [-54.995, 10.0, 100.0], [-54.995, 10.0, 15.001]));
    p.moves.push(mv(MoveKind::Feed, [-54.995, 10.0, 15.001], [-120.0, 10.0, 15.001]));
    p.moves.push(mv(MoveKind::Rapid, [-120.0, 10.0, 15.001], [-120.0, 10.0, 100.0]));
    p
}

const FEEDS: SkinFeeds = SkinFeeds { up: 1500.0, down: 1200.0 };

fn law(prior: f64) -> LeaveLaw {
    match LeaveLaw::of(25.0, prior, 0.0, 14.0, 0.0) {
        Some(l) => l,
        None => panic!("the skin law stands for a leave of {prior} ahead"),
    }
}

#[test]
fn the_lift_and_the_drop_at_the_wall_feed_through_the_skin() {
    let f = tower();
    let mut p = issue_path();
    let n = feed_through_skin(&mut p, &f, &law(0.3), None, f64::NEG_INFINITY, FEEDS);
    assert_eq!(n, 2);
    let k: Vec<(MoveKind, f64, f64)> = p.moves.iter().map(|m| (m.kind, m.from.z, m.to.z)).collect();
    // The skin's top Z75.3, and the 1 mm over it: Z76.3.
    let top = 76.3;
    assert!((k[1].2 - top).abs() < 1e-9 && k[1].0 == MoveKind::Feed && k[1].1 == 15.001, "{:?}", k[1]);
    assert!((k[2].1 - top).abs() < 1e-9 && k[2].0 == MoveKind::Rapid && k[2].2 == 100.0, "{:?}", k[2]);
    assert!((k[4].2 - top).abs() < 1e-9 && k[4].0 == MoveKind::Rapid && k[4].1 == 100.0, "{:?}", k[4]);
    assert!((k[5].1 - top).abs() < 1e-9 && k[5].0 == MoveKind::Feed && k[5].2 == 15.001, "{:?}", k[5]);
    // Up at the retract feed, down at the plunge feed.
    assert_eq!((p.moves[1].feed, p.moves[5].feed), (Some(1500.0), Some(1200.0)));
    // The lift out in the open, after the pass there, is untouched.
    assert_eq!(k[7], (MoveKind::Rapid, 15.001, 100.0));
    assert_eq!(p.moves.len(), 8);
    assert!(p.notes.iter().any(|n| n == SKIN_FED));
    // The moves still chain end to start.
    for w in p.moves.windows(2) {
        assert_eq!(w[0].to, w[1].from);
    }
}

#[test]
fn stock_no_operation_faced_raises_the_feed_stretch() {
    let f = tower();
    let mut p = issue_path();
    feed_through_skin(&mut p, &f, &law(2.0), None, 80.0, FEEDS);
    // The stock top Z80, and the 1 mm over it.
    assert_eq!(p.moves[1].kind, MoveKind::Feed);
    assert!((p.moves[1].to.z - 81.0).abs() < 1e-9, "{:?}", p.moves[1]);
}

#[test]
fn the_fed_path_is_clean_under_verify_and_the_raw_one_is_convicted() {
    let f = tower();
    let l = law(2.0);
    let raw = issue_path();
    let mut warns = Vec::new();
    convict_rapids_through_leave(&raw, &f, &l, &mut warns);
    assert_eq!(warns, vec![Warning::RapidInStock { at: 1 }, Warning::RapidInStock { at: 3 }]);
    let mut fixed = issue_path();
    feed_through_skin(&mut fixed, &f, &l, None, f64::NEG_INFINITY, FEEDS);
    let mut warns = Vec::new();
    convict_rapids_through_leave(&fixed, &f, &l, &mut warns);
    assert!(warns.is_empty(), "{warns:?}");
}

#[test]
fn levels_that_cleared_the_wall_keep_the_path_byte_for_byte() {
    assert!(LeaveLaw::of(25.0, 0.3, 0.3, 14.0, 0.0).is_none());
    // Levels from Z75 down every 6 mm rode the wall under 14 mm flutes: no skin left.
    let f = tower();
    let mut p = Toolpath::default();
    for k in 0..11 {
        let z = 75.0 - 6.0 * f64::from(k);
        p.moves.push(mv(MoveKind::Feed, [-55.0, -40.0, z], [-55.0, 0.0, z]));
    }
    p.moves.extend(issue_path().moves);
    let before = p.clone();
    // The drop at (-54.995, 10) is off the passes' line: it alone is fed.
    assert_eq!(feed_through_skin(&mut p, &f, &law(0.3), None, 80.0, FEEDS), 1);
    assert_eq!(p.moves[..12], before.moves[..12]);
    assert_eq!(p.moves[12], before.moves[12]);
}

#[test]
fn a_link_without_a_usable_feed_stays_for_verify_to_refuse() {
    let f = tower();
    let mut p = issue_path();
    let n = feed_through_skin(&mut p, &f, &law(0.3), None, f64::NEG_INFINITY, SkinFeeds { up: f64::NAN, down: 1200.0 });
    // Only the drop is fed; the lift stays a rapid.
    assert_eq!(n, 1);
    assert_eq!(p.moves[1], issue_path().moves[1]);
}

#[test]
fn a_link_to_a_plane_inside_the_skin_stays_for_verify_to_refuse() {
    // A retract plane at Z20: the lift's flutes reach Z34, over the Z29.001
    // the pass cleared, and the hop at Z20 would run through the skin anyway.
    let f = tower();
    let mut p = Toolpath::default();
    p.moves.push(mv(MoveKind::Feed, [-55.0, -40.0, 15.001], [-55.0, 0.0, 15.001]));
    p.moves.push(mv(MoveKind::Rapid, [-55.0, 0.0, 15.001], [-55.0, 0.0, 20.0]));
    let before = p.clone();
    assert_eq!(feed_through_skin(&mut p, &f, &law(0.3), None, f64::NEG_INFINITY, FEEDS), 0);
    assert_eq!(p, before);
    let mut warns = Vec::new();
    convict_rapids_through_leave(&p, &f, &law(0.3), &mut warns);
    assert_eq!(warns, vec![Warning::RapidInStock { at: 1 }]);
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

#[test]
fn a_ball_or_bull_nose_drop_into_its_corner_band_feeds_through_the_skin() {
    // #6190: radius 5, 2 mm leave ahead, the skin to Z12 at 2 mm from the
    // axis at X-34. The tip stops inside the corner band under Z12: a ball
    // (corner 5) at Z8, a bull nose (corner 2) at Z10.5.
    let f = low_block();
    for (corner, lo) in [(5.0, 8.0), (2.0, 10.5)] {
        let Some(l) = LeaveLaw::of(5.0, 2.0, 0.0, 20.0, corner) else { panic!("law") };
        let mut p = Toolpath::default();
        p.moves.push(mv(MoveKind::Rapid, [-34.0, 0.0, 50.0], [-34.0, 0.0, lo]));
        p.moves.push(mv(MoveKind::Feed, [-34.0, 0.0, lo], [-34.0, 10.0, lo]));
        assert_eq!(feed_through_skin(&mut p, &f, &l, None, f64::NEG_INFINITY, FEEDS), 1, "corner {corner}");
        let k: Vec<(MoveKind, f64, f64)> = p.moves.iter().map(|m| (m.kind, m.from.z, m.to.z)).collect();
        // A rapid down to 1 mm over the skin's top Z12, then the plunge feed.
        assert!(k[0].0 == MoveKind::Rapid && (k[0].2 - 13.0).abs() < 1e-9, "corner {corner}: {:?}", k[0]);
        assert!(k[1].0 == MoveKind::Feed && (k[1].1 - 13.0).abs() < 1e-9 && k[1].2 == lo, "corner {corner}: {:?}", k[1]);
        assert_eq!(p.moves[1].feed, Some(1200.0));
        let mut warns = Vec::new();
        convict_rapids_through_leave(&p, &f, &l, &mut warns);
        assert!(warns.is_empty(), "corner {corner}: {warns:?}");
    }
}
