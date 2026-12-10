//! #4976: 3D Pocket fits a level by the tip arc only up to the flute length; above it the tool is
//! judged by its full radius.
//! Gate map (#4976): covers camcraft_motion::machining3d (ladder, tool_fit, params).
//! Provenance: made-up model of two floating shelves; expected values by hand from the closed form
//! of a sphere and a box edge (no CamCraft output read back).
//!
//! The shelves: two boxes over 4 <= |x| <= 20, from Z1.05 to Z1.30, along all of Y. The gap
//! between them is 8 mm wide. The tool is a 10 mm ball (corner radius 5), no stock to leave, with
//! its tip at Z0 and its centre at Z5.
//! - A whole ball: the sphere must stay clear of the shelf edges. The top inner edge (4, 1.30) is
//!   the nearer one: (4 - |x|)^2 + 3.7^2 >= 5^2, so |x| <= 4 - 3.363 = 0.637. Level Z0 cuts.
//! - A flute of 1 mm: the arc ends 1 mm over the tip, and the body of radius 5 stands from Z1 up.
//!   It passes the shelves (Z1.05 to Z1.30) only with |x| + 5 <= 4. No centre fits: Z0 is skipped.
//!
//! Level Z1.5 has its tip over the shelves and cuts with each tool.

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::links::Links;
use camcraft_motion::load::DEFAULT_OPTIMAL_LOAD;
use camcraft_motion::machining2d::{GenError, PocketStrategy};
use camcraft_motion::machining3d::{Entry3D, Pocket3DParams, SKIPPED_LEVELS, pocket3d};

const EPS: f64 = 1e-6;

/// A closed box, outward facets.
fn cuboid(lo: (f64, f64, f64), hi: (f64, f64, f64)) -> Vec<Triangle> {
    let p = |i: usize| {
        Point3::new(
            if i & 1 == 0 { lo.0 } else { hi.0 },
            if i & 2 == 0 { lo.1 } else { hi.1 },
            if i & 4 == 0 { lo.2 } else { hi.2 },
        )
    };
    // Each face's corners, counter-clockwise seen from outside.
    let faces = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    let mut t = Vec::new();
    for [a, b, c, d] in faces {
        t.push(Triangle::new(p(a), p(b), p(c)));
        t.push(Triangle::new(p(a), p(c), p(d)));
    }
    t
}

fn shelves_at(gap_half: f64, z_lo: f64, z_hi: f64) -> Vec<Triangle> {
    let mut t = cuboid((-20.0, -20.0, z_lo), (-gap_half, 20.0, z_hi));
    t.extend(cuboid((gap_half, -20.0, z_lo), (20.0, 20.0, z_hi)));
    t
}

fn shelves() -> Vec<Triangle> {
    shelves_at(4.0, 1.05, 1.30)
}

fn footprint() -> Region {
    let l = Loop::new(vec![
        Point2::new(-10.0, -15.0),
        Point2::new(10.0, -15.0),
        Point2::new(10.0, 15.0),
        Point2::new(-10.0, 15.0),
    ])
    .expect("footprint loop");
    Region::new(vec![l]).expect("footprint")
}

fn params_with(corner: f64, flute: f64, leave: f64) -> Pocket3DParams {
    let mut links = Links::ROUGH3D;
    links.approach.tool_corner = corner;
    links.approach.tool_flute = flute;
    Pocket3DParams {
        pass_start: Default::default(),
        links,
        tool_diameter: 10.0,
        stepover: 1.0,
        stock_to_leave: leave,
        clearance_z: 10.0,
        top_z: 3.0,
        bottom_z: 0.0,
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

fn params(flute: f64) -> Pocket3DParams {
    params_with(5.0, flute, 0.0)
}

/// The planar feed moves at the level `z`.
fn feeds_at(t: &Toolpath, z: f64) -> Vec<&camcraft_motion::cl::Move> {
    t.moves
        .iter()
        .filter(|m| m.kind == MoveKind::Feed && (m.from.z - z).abs() < EPS && (m.to.z - z).abs() < EPS)
        .collect()
}

fn skip_notes(t: &Toolpath) -> Vec<&String> {
    t.notes.iter().filter(|n| n.starts_with(SKIPPED_LEVELS)).collect()
}

#[test]
fn a_whole_ball_cuts_between_the_shelves_by_its_arc() {
    for flute in [f64::INFINITY, 20.0, 5.0] {
        let t = pocket3d(&shelves(), &footprint(), &params(flute)).expect("the ball fits the gap");
        let low = feeds_at(&t, 0.0);
        assert!(!low.is_empty(), "flute {flute}: level Z0 cuts: {:?}", t.notes);
        for m in low {
            assert!(m.to.x.abs() <= 0.637 + EPS, "flute {flute}: centre {:?} keeps the ball off the shelf edge", m.to);
        }
        assert!(skip_notes(&t).is_empty(), "flute {flute}: no level skipped: {:?}", t.notes);
    }
}

#[test]
fn a_ball_with_a_flute_under_its_radius_skips_the_level_its_body_cannot_enter() {
    // A flute of 0 has no arc at all: the body stands at the tip, which is the flat law.
    for flute in [1.0, 0.0] {
        let t = pocket3d(&shelves(), &footprint(), &params(flute)).expect("the upper levels cut");
        assert!(!feeds_at(&t, 1.5).is_empty(), "flute {flute}: level Z1.5 is over the shelves and cuts: {:?}", t.notes);
        let low = feeds_at(&t, 0.0);
        assert!(low.is_empty(), "flute {flute}: level Z0 puts the body (radius 5) into the shelves: {} moves", low.len());
        for m in t.moves.iter().filter(|m| m.kind != MoveKind::Rapid) {
            assert!(m.to.z >= 1.5 - EPS, "flute {flute}: no feed goes under Z1.5: {:?}", m.to);
        }
        let notes = skip_notes(&t);
        assert_eq!(notes.len(), 1, "flute {flute}: one note names the skipped level: {:?}", t.notes);
        assert!(notes[0].ends_with(": Z0"), "flute {flute}: the note names Z0: {}", notes[0]);
    }
}

#[test]
fn a_flute_just_over_the_shelves_lets_the_arc_pass_them() {
    // A flute of 1.5 mm: the arc stands up to Z1.5, over the shelf top Z1.30. The body from Z1.5 up
    // is in the air. So the arc alone decides, as for the whole ball.
    let t = pocket3d(&shelves(), &footprint(), &params(1.5)).expect("the ball fits the gap");
    let low = feeds_at(&t, 0.0);
    assert!(!low.is_empty(), "level Z0 cuts: {:?}", t.notes);
    for m in low {
        assert!(m.to.x.abs() <= 0.637 + EPS, "centre {:?} keeps the ball off the shelf edge", m.to);
    }
}

#[test]
fn a_flute_length_that_is_no_length_is_refused_by_name() {
    for flute in [-1.0, f64::NAN] {
        match pocket3d(&shelves(), &footprint(), &params(flute)) {
            Err(GenError::Invalid(m)) => assert!(m.contains("flute length"), "{m}"),
            other => panic!("flute {flute}: expected a named refusal, got {other:?}"),
        }
    }
}

#[test]
fn a_short_flute_with_stock_to_leave_guards_from_flute_minus_leave() {
    // With flute 1.0 and stock to leave 0.1, the body and its leave reach down to Z0.9.
    // The shelves sit from Z0.905 to Z0.925 inside one sample band [0.896, 0.956] below the flute.
    // That band reads the shelves and takes the full guard (5.1 mm), which exceeds the 4 mm half-gap.
    // So level Z0 is skipped and named, and no non-rapid move goes below Z1.025 (shelf top plus leave).
    let facets = shelves_at(4.0, 0.905, 0.925);
    let t = pocket3d(&facets, &footprint(), &params_with(5.0, 1.0, 0.1)).expect("the upper levels cut");
    assert!(!feeds_at(&t, 1.5).is_empty(), "level Z1.5 is over the shelves and cuts: {:?}", t.notes);
    let low = feeds_at(&t, 0.0);
    assert!(low.is_empty(), "level Z0 puts the body plus leave into the shelves: {} moves", low.len());
    for m in t.moves.iter().filter(|m| m.kind != MoveKind::Rapid) {
        assert!(m.to.z >= 1.025 - EPS, "no move goes under shelf top plus leave: {:?}", m.to);
    }
    let notes = skip_notes(&t);
    assert_eq!(notes.len(), 1, "one note names the skipped level: {:?}", t.notes);
    assert!(notes[0].ends_with(": Z0"), "the note names Z0: {}", notes[0]);
}

#[test]
fn a_bull_nose_with_a_short_flute_uses_its_arc_only_up_to_the_flute() {
    // A 10 mm bull-nose with corner radius 2 has a 3 mm flat and a 2 mm corner arc.
    // Two shelves at |x| >= 4.9, Z0.55..Z0.75 leave a 9.8 mm gap, so the flat law finds no room.
    // At Z0.75 the corner arc has half-width 3 + sqrt(2^2 - 1.25^2) = 4.56125, leaving |x| <= 0.33875.
    // Flutes >= 1.0 keep the body over Z0.75, so Z0 cuts; flutes <= 0.5 put the 5 mm body into the shelves.
    let facets = shelves_at(4.9, 0.55, 0.75);
    let room = 4.9 - (3.0 + (4.0f64 - 1.25 * 1.25).sqrt());
    for flute in [f64::INFINITY, 2.0, 1.0] {
        let t = pocket3d(&facets, &footprint(), &params_with(2.0, flute, 0.0)).expect("the bull-nose fits the gap");
        let low = feeds_at(&t, 0.0);
        assert!(!low.is_empty(), "flute {flute}: level Z0 cuts: {:?}", t.notes);
        for m in low {
            assert!(m.to.x.abs() <= room + EPS, "flute {flute}: centre {:?} keeps the bull-nose clear ({room})", m.to);
        }
        assert!(skip_notes(&t).is_empty(), "flute {flute}: no level skipped: {:?}", t.notes);
    }
    for flute in [0.5, 0.0] {
        let t = pocket3d(&facets, &footprint(), &params_with(2.0, flute, 0.0)).expect("the upper levels cut");
        assert!(!feeds_at(&t, 1.5).is_empty(), "flute {flute}: level Z1.5 cuts: {:?}", t.notes);
        let low = feeds_at(&t, 0.0);
        assert!(low.is_empty(), "flute {flute}: level Z0 puts the body (radius 5) into the shelves: {} moves", low.len());
        for m in t.moves.iter().filter(|m| m.kind != MoveKind::Rapid) {
            assert!(m.to.z >= 1.5 - EPS, "flute {flute}: no feed goes under Z1.5: {:?}", m.to);
        }
        let notes = skip_notes(&t);
        assert_eq!(notes.len(), 1, "flute {flute}: one note names the skipped level: {:?}", t.notes);
        assert!(notes[0].ends_with(": Z0"), "flute {flute}: the note names Z0: {}", notes[0]);
    }
}
