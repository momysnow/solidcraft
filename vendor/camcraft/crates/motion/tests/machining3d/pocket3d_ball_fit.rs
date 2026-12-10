//! #4739: 3D Pocket judges a level by the tool's true tip and names each level it skips.
//! Gate map (#4739): covers camcraft_motion::machining3d (ladder, tool_fit).
//! Provenance: made-up block 40 x 30 x 20 with a through slot along Y, round floor; expected values
//! by hand from the closed form of a sphere in a cylinder (no CamCraft output read back).
//!
//! The slot: half width `w`, a half-cylinder floor of radius `w` about the axis x = 0, z = 14 + w,
//! so the lowest point of the floor is Z14, and vertical walls x = +-w from the axis up to Z20.
//! A ball of radius 3 with its tip at z has its centre at z + 3. With w = 3.1, the ball stays clear
//! of the walls only while |x| + 3 <= 3.1, and clear of the round floor only while its centre is
//! within 3.1 - 3 = 0.1 of the axis. So the tip reaches Z14.1 with the centre on the axis (and Z14.0
//! at the limit), and at every level the centre must stay within |x| <= 0.1.

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::links::Links;
use camcraft_motion::load::DEFAULT_OPTIMAL_LOAD;
use camcraft_motion::machining2d::{GenError, PocketStrategy};
use camcraft_motion::machining3d::{Entry3D, Pocket3DParams, SKIPPED_LEVELS, pocket3d};

const FLOOR: f64 = 14.0;
const TOP: f64 = 20.0;
const BALL: f64 = 3.0;
const EPS: f64 = 1e-6;

/// The round floor in (x, z), from (-w, axis) through (0, 14) to (w, axis).
fn arc(w: f64, n: usize) -> Vec<(f64, f64)> {
    let axis = FLOOR + w;
    let mut a: Vec<(f64, f64)> = (0..=n)
        .map(|k| {
            let th = std::f64::consts::PI * (1.0 + k as f64 / n as f64);
            (w * th.cos(), axis + w * th.sin())
        })
        .collect();
    a[0] = (-w, axis);
    a[n] = (w, axis);
    a
}

/// The closed slotted block, extruded along Y over [-15, 15]. The end caps are cut in vertical
/// strips under each floor point, so no vertex lies on the edge of another triangle.
fn slot_block(w: f64, n: usize) -> Vec<Triangle> {
    let a = arc(w, n);
    let (l0, l1, r1, r0) = ((-20.0, TOP), (-w, TOP), (w, TOP), (20.0, TOP));
    let foot = |q: (f64, f64)| (q.0, 0.0);
    // The bottom chain: one vertex under each floor point, and the two block corners.
    let mut ring = vec![(-20.0, 0.0)];
    ring.extend(a.iter().map(|&q| foot(q)));
    ring.push((20.0, 0.0));
    // Then the top chain back, so the ring runs counter-clockwise in (x, z).
    ring.extend([r0, r1]);
    ring.extend(a.iter().rev().copied());
    ring.extend([l1, l0]);
    let (y0, y1) = (-15.0, 15.0);
    let at = |(x, z): (f64, f64), y: f64| Point3::new(x, y, z);
    let mut t = Vec::new();
    // Sides: each ring edge q -> r, swept along Y, faces outward.
    for k in 0..ring.len() {
        let (q, r) = (ring[k], ring[(k + 1) % ring.len()]);
        t.push(Triangle::new(at(q, y0), at(r, y1), at(r, y0)));
        t.push(Triangle::new(at(q, y0), at(q, y1), at(r, y1)));
    }
    // Caps: convex polygons, counter-clockwise in (x, z), each fanned from its first point. The
    // y0 cap faces -Y in that order, the y1 cap is reversed.
    let mut cap = |poly: &[(f64, f64)]| {
        for k in 1..poly.len() - 1 {
            let (p, q, r) = (poly[0], poly[k], poly[k + 1]);
            t.push(Triangle::new(at(p, y0), at(q, y0), at(r, y0)));
            t.push(Triangle::new(at(p, y1), at(r, y1), at(q, y1)));
        }
    };
    cap(&[a[0], l1, l0, (-20.0, 0.0), foot(a[0])]);
    for k in 0..n {
        cap(&[foot(a[k]), foot(a[k + 1]), a[k + 1], a[k]]);
    }
    cap(&[a[n], foot(a[n]), (20.0, 0.0), r0, r1]);
    t
}

fn footprint() -> Region {
    let l = Loop::new(vec![
        Point2::new(-5.0, -15.0),
        Point2::new(5.0, -15.0),
        Point2::new(5.0, 15.0),
        Point2::new(-5.0, 15.0),
    ])
    .expect("footprint loop");
    Region::new(vec![l]).expect("footprint")
}

fn params(corner: f64, leave: f64, top: f64) -> Pocket3DParams {
    let mut links = Links::ROUGH3D;
    links.approach.tool_corner = corner;
    Pocket3DParams {
        pass_start: Default::default(),
        links,
        tool_diameter: 2.0 * BALL,
        stepover: 1.0,
        stock_to_leave: leave,
        clearance_z: 30.0,
        top_z: top,
        bottom_z: FLOOR + 0.1,
        stepdown: 1.5,
        feed: 1000.0,
        plunge_feed: 300.0,
        climb: true,
        strategy: PocketStrategy::OffsetRings,
        retract_z: None,
        entry: Entry3D::Plunge,
        helix_radius: 1.0,
        optimal_load: DEFAULT_OPTIMAL_LOAD,
    }
}

/// The distinct Z of the planar feed moves (the levels that cut), high to low.
fn cut_levels(t: &Toolpath) -> Vec<f64> {
    let mut zs: Vec<f64> = t
        .moves
        .iter()
        .filter(|m| m.kind == MoveKind::Feed && (m.from.z - m.to.z).abs() < EPS)
        .map(|m| m.to.z)
        .collect();
    zs.sort_by(|a, b| b.total_cmp(a));
    zs.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    zs
}

fn skip_notes(t: &Toolpath) -> Vec<&String> {
    t.notes.iter().filter(|n| n.starts_with(SKIPPED_LEVELS)).collect()
}

/// The levels a skip note names, in its order.
fn named(note: &str) -> Vec<&str> {
    note.rsplit_once(": ").map_or(Vec::new(), |(_, list)| list.split(", ").collect())
}

#[test]
fn a_ball_reaches_the_round_floor_of_a_slot_a_little_wider_than_itself() {
    let facets = slot_block(3.1, 90);
    let t = pocket3d(&facets, &footprint(), &params(BALL, 0.0, 21.0)).expect("the ball fits the slot");
    let zs = cut_levels(&t);
    // Levels: the block top Z20 (a flat floor), then 19.5, 18, 16.5, 15 and the bottom 14.1.
    for z in [19.5, 18.0, 16.5, 15.0, 14.1] {
        assert!(zs.iter().any(|q| (q - z).abs() < 1e-6), "level Z{z} cut: {zs:?} / {:?}", t.notes);
    }
    assert!(skip_notes(&t).is_empty(), "no level skipped: {:?}", t.notes);
    // By hand: under the block top the centre stays within 0.1 of the axis at every level.
    for m in t.moves.iter().filter(|m| m.kind != MoveKind::Rapid && m.to.z < TOP - EPS) {
        assert!(m.to.x.abs() <= 0.1 + 1e-6, "centre {:?} is within 0.1 of the slot axis", m.to);
    }
}

#[test]
fn a_flat_end_in_the_same_slot_names_the_levels_too_narrow_for_it() {
    // A flat 6 mm end has its full radius at the tip: the section at Z15 is 2 x 2.28 wide and the
    // one at Z14.1 is 2 x 0.78 wide (sqrt(3.1^2 - 2.1^2), sqrt(3.1^2 - 3.0^2)), both under 6 mm.
    // Z16.5 is 2 x 3.04 wide and still holds it.
    let facets = slot_block(3.1, 90);
    let t = pocket3d(&facets, &footprint(), &params(0.0, 0.0, 21.0)).expect("the upper levels cut");
    let zs = cut_levels(&t);
    assert!(zs.iter().any(|q| (q - 16.5).abs() < 1e-6), "Z16.5 cut: {zs:?}");
    assert!(zs.iter().all(|q| *q > 16.5 - 1e-6), "nothing under Z16.5: {zs:?}");
    let notes = skip_notes(&t);
    assert_eq!(notes.len(), 1, "one note names the skipped levels: {:?}", t.notes);
    let note = notes[0];
    assert_eq!(named(note), ["Z15", "Z14.1"], "the note names each skipped level: {note}");
    assert!(note.contains("6 mm tool") && note.contains("0 mm stock to leave"), "the reason: {note}");
}

#[test]
fn a_stock_to_leave_that_closes_the_slot_names_every_level_it_skips() {
    // The ball and its 0.2 mm allowance: a sphere of radius 3.2 about the point 3 over the tip. Its
    // equator is 6.4 mm wide, the slot 6.2, so it fits only while the equator stays over the block
    // top Z20. With the tip at z >= 17, its half width at Z20 is sqrt(3.2^2 - (z - 17)^2), which is
    // at most 3.1 for z >= 17 + sqrt(3.2^2 - 3.1^2) = 17.79. So Z19.5 and Z18 cut (centre within
    // 3.1 - 2.00 = 1.10 and 3.1 - 3.04 = 0.06 of the axis) and Z16.5 and Z15 do not. Z14.1 is no
    // narrow level: with 0.2 mm axial leave it reads the material over Z13.9, and the floor's
    // lowest point is Z14, so it has no open area at all. The block top's floor level Z20.2 cuts
    // the air over the block.
    let facets = slot_block(3.1, 90);
    let t = pocket3d(&facets, &footprint(), &params(BALL, 0.2, 21.0)).expect("the upper levels cut");
    let zs = cut_levels(&t);
    for z in [20.2, 19.5, 18.0] {
        assert!(zs.iter().any(|q| (q - z).abs() < 1e-6), "level Z{z} cut: {zs:?}");
    }
    assert!(zs.iter().all(|q| *q > 18.0 - 1e-6), "nothing under Z18: {zs:?}");
    for m in t.moves.iter().filter(|m| m.kind != MoveKind::Rapid && m.to.z < TOP - EPS) {
        let half = (3.2f64 * 3.2 - (m.to.z - 17.0) * (m.to.z - 17.0)).max(0.0).sqrt();
        assert!(m.to.x.abs() <= 3.1 - half + 1e-6, "centre {:?} keeps the allowance to the walls", m.to);
    }
    let notes = skip_notes(&t);
    assert_eq!(notes.len(), 1, "one note names the skipped levels: {:?}", t.notes);
    let note = notes[0];
    assert_eq!(named(note), ["Z16.5", "Z15"], "the note names each skipped level: {note}");
    assert!(note.contains("6 mm tool") && note.contains("0.2 mm stock to leave"), "the reason: {note}");
}

#[test]
fn a_slot_narrower_than_the_ball_keeps_the_all_levels_refusal() {
    // 5.8 mm wide. Top Z17.5: the levels are Z16, Z14.5 and Z14.1, and at each one the ball's
    // equator (6 mm wide, 3 over the tip) is under the block top Z20, inside the slot walls. No
    // level fits, so the op refuses with the words it always had.
    let facets = slot_block(2.9, 90);
    match pocket3d(&facets, &footprint(), &params(BALL, 0.0, 17.5)) {
        Err(GenError::Empty(m)) => assert_eq!(
            m,
            "nothing to cut: the open area is too narrow for the 6 mm tool and 0 mm stock to leave at every level"
        ),
        other => panic!("expected the all-levels refusal, got {other:?}"),
    }
}

/// The half width of an 8 mm bull nose with corner radius 1 at Z20 (the block top), with its tip
/// at `z`: the flat 3 mm, then the quarter circle of radius 1 about the point 1 over the tip. Above
/// the point it is the full radius 4.
fn bull_half_width_at_top(z: f64) -> f64 {
    let over = (z + 1.0 - TOP).max(0.0);
    3.0 + (1.0 - over * over).max(0.0).sqrt()
}

#[test]
fn a_bull_nose_fits_by_its_flat_and_its_corner_together() {
    // An 8 mm bull nose, corner radius 1, in a slot of half width 4.1: the round floor has radius
    // 4.1 about the axis Z18.1, the walls stand from Z18.1 up to the block top Z20. In section the
    // tool is the flat 3 mm either side of the centre and a quarter circle of radius 1 about the
    // point (x +- 3, z + 1), and the full radius 4 above that point. Top Z21 and stepdown 1.3 give
    // the levels Z19.7, Z18.4, Z17.1, Z15.8, Z14.5 and the bottom Z14.1, and the block top Z20.
    // - Z20, Z19.7, Z18.4: the open area is 8.2 mm wide at the tip plane. Z18.4 and Z19.7 hold the
    //   tool with the centre within 4.1 - 4 = 0.1 and 4.1 - (3 + sqrt(1 - 0.7^2)) = 0.386 of the axis.
    // - Z17.1: the tip plane is 2 x sqrt(4.1^2 - 1^2) = 2 x 3.976 wide, under 8 mm, so the flat law
    //   refuses it. The corner centres are on the axis plane Z18.1: they are inside the floor while
    //   |x| + 3 + 1 <= 4.1. So the true tip cuts Z17.1 with the centre within 0.1 of the axis.
    // - Z15.8 and lower: the corner centres are 1.3 (or more) under the axis, so they need
    //   (|x| + 3)^2 + 1.3^2 <= (4.1 - 1)^2, that is |x| + 3 <= 2.81. No centre fits.
    // A guard that drops the flat `r - c` reads the tip as a ball of radius 1: it cuts Z15.8, Z14.5
    // and Z14.1, and at Z17.1 it moves the centre out to about 3 from the axis.
    let facets = slot_block(4.1, 180);
    let mut p = params(1.0, 0.0, 21.0);
    p.tool_diameter = 8.0;
    p.stepdown = 1.3;
    let t = pocket3d(&facets, &footprint(), &p).expect("the upper levels cut");
    let zs = cut_levels(&t);
    for z in [20.0, 19.7, 18.4, 17.1] {
        assert!(zs.iter().any(|q| (q - z).abs() < 1e-6), "level Z{z} cut: {zs:?} / {:?}", t.notes);
    }
    assert!(zs.iter().all(|q| *q > 17.1 - 1e-6), "nothing under Z17.1: {zs:?}");
    // The section check: at each tip Z under the block top the centre keeps the whole tool inside
    // the slot. From Z17.1 to Z19 that is 4.1 - 4 = 0.1; over Z19 the corner reaches the block top.
    for m in t.moves.iter().filter(|m| m.kind != MoveKind::Rapid && m.to.z < TOP - EPS) {
        assert!(m.to.z > 17.1 - 1e-6, "no move under Z17.1: {:?}", m.to);
        let room = 4.1 - bull_half_width_at_top(m.to.z);
        assert!(m.to.x.abs() <= room + 1e-6, "centre {:?} keeps the tool inside the slot ({room})", m.to);
    }
    let notes = skip_notes(&t);
    assert_eq!(notes.len(), 1, "one note names the skipped levels: {:?}", t.notes);
    let note = notes[0];
    assert_eq!(named(note), ["Z15.8", "Z14.5", "Z14.1"], "the note names each skipped level: {note}");
    assert!(note.contains("8 mm tool") && note.contains("0 mm stock to leave"), "the reason: {note}");
}
