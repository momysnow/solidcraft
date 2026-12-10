//! #4753: the rapid links and the plunges of the locus strategies
//! (Pencil, Corner, Geodesic). A link between two runs must lift on Z
//! alone to the clearance plane before it moves in XY, and a plunge or
//! a lift must not go through the model. Fixtures: two creases (or two
//! open pads) with a tall box between them, and a crease under a shelf.
//!
//! Gate map (M4.4): covers camcraft_motion::finishing3d.

use camcraft_motion::cl::{Move, MoveKind, Toolpath};
use camcraft_motion::finishing3d::{corner, geodesic, pencil, Finish3DParams, FinishPattern, GapLink};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::machining2d::GenError;

const CLEARANCE: f64 = 30.0;

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn quad(p: [Point3; 4]) -> Vec<Triangle> {
    vec![Triangle::new(p[0], p[1], p[2]), Triangle::new(p[0], p[2], p[3])]
}

/// An axis-aligned box: `lo` and `hi` are its two opposite corners.
#[derive(Clone, Copy)]
struct Block {
    lo: Point3,
    hi: Point3,
}

impl Block {
    /// The twelve facets of the closed box, normals outward.
    fn facets(&self) -> Vec<Triangle> {
        let (a, b) = (self.lo, self.hi);
        let mut f = Vec::new();
        f.extend(quad([p3(a.x, a.y, a.z), p3(a.x, b.y, a.z), p3(b.x, b.y, a.z), p3(b.x, a.y, a.z)]));
        f.extend(quad([p3(a.x, a.y, b.z), p3(b.x, a.y, b.z), p3(b.x, b.y, b.z), p3(a.x, b.y, b.z)]));
        f.extend(quad([p3(a.x, a.y, a.z), p3(b.x, a.y, a.z), p3(b.x, a.y, b.z), p3(a.x, a.y, b.z)]));
        f.extend(quad([p3(b.x, b.y, a.z), p3(a.x, b.y, a.z), p3(a.x, b.y, b.z), p3(b.x, b.y, b.z)]));
        f.extend(quad([p3(a.x, b.y, a.z), p3(a.x, a.y, a.z), p3(a.x, a.y, b.z), p3(a.x, b.y, b.z)]));
        f.extend(quad([p3(b.x, a.y, a.z), p3(b.x, b.y, a.z), p3(b.x, b.y, b.z), p3(b.x, a.y, b.z)]));
        f
    }

    /// Does the straight tip line of the move pass through the inside
    /// of the box? Sampled: the fixtures cross by many millimetres.
    fn crossed_by(&self, m: &Move) -> bool {
        const N: usize = 400;
        let skin = 1e-6;
        (0..=N).any(|i| {
            let t = i as f64 / N as f64;
            let q = p3(
                m.from.x + (m.to.x - m.from.x) * t,
                m.from.y + (m.to.y - m.from.y) * t,
                m.from.z + (m.to.z - m.from.z) * t,
            );
            q.x > self.lo.x + skin
                && q.x < self.hi.x - skin
                && q.y > self.lo.y + skin
                && q.y < self.hi.y - skin
                && q.z > self.lo.z + skin
                && q.z < self.hi.z - skin
        })
    }
}

fn params(pattern: FinishPattern, d: f64, top_z: f64) -> Finish3DParams {
    Finish3DParams {
        gap_link: GapLink::Jump,
        pattern,
        stepover: None,
        tool_diameter: d,
        tolerance: 0.05,
        // #4627: Auto - the quarter-of-cusp chord every pre-field file fit.
        chord_tolerance: None,
        clearance_z: CLEARANCE,
        retract_z: None,
        top_z,
        bottom_z: 0.0,
        feed: 500.0,
        plunge_feed: 100.0,
        climb: true,
        ramp: false,
        min_step: None,
        ramp_angle: 45.0,
        entry_ramp: false,
        steep_stepover: None,
        pencil_reference: None,
        waterlines: true,
    }
}

/// A floor (z 0, y 0..10) and a wall (y 0, z 0..10) that meet along
/// the X axis from `x0` to `x0 + 10`: one concave crease.
fn crease_along_x(x0: f64) -> Vec<Triangle> {
    let x1 = x0 + 10.0;
    let mut f = quad([p3(x0, 0.0, 0.0), p3(x1, 0.0, 0.0), p3(x1, 10.0, 0.0), p3(x0, 10.0, 0.0)]);
    f.extend(quad([p3(x1, 0.0, 0.0), p3(x0, 0.0, 0.0), p3(x0, 0.0, 10.0), p3(x1, 0.0, 10.0)]));
    f
}

/// A floor (z 0, x 0..10) and a wall (x 0, z 0..20) that meet along
/// the Y axis from 0 to 20.
fn crease_along_y() -> Vec<Triangle> {
    let mut f = quad([p3(0.0, 0.0, 0.0), p3(10.0, 0.0, 0.0), p3(10.0, 20.0, 0.0), p3(0.0, 20.0, 0.0)]);
    f.extend(quad([p3(0.0, 0.0, 0.0), p3(0.0, 20.0, 0.0), p3(0.0, 20.0, 20.0), p3(0.0, 0.0, 20.0)]));
    f
}

/// An open 10 x 10 pad at z 0 on a 1 mm grid, its low corner at `x0`.
fn pad(x0: f64) -> Vec<Triangle> {
    let mut f = Vec::new();
    for i in 0..10 {
        for j in 0..10 {
            let (x, y) = (x0 + i as f64, j as f64);
            f.extend(quad([p3(x, y, 0.0), p3(x + 1.0, y, 0.0), p3(x + 1.0, y + 1.0, 0.0), p3(x, y + 1.0, 0.0)]));
        }
    }
    f
}

/// The rapids that change XY and Z in one move.
fn diagonal_rapids(t: &Toolpath) -> Vec<Move> {
    t.moves
        .iter()
        .filter(|m| {
            m.kind == MoveKind::Rapid
                && (m.to.x - m.from.x).hypot(m.to.y - m.from.y) > 1e-9
                && (m.to.z - m.from.z).abs() > 1e-9
        })
        .copied()
        .collect()
}

/// The moves that do not cut (rapids and plunges) and go through the box.
fn links_through(t: &Toolpath, block: &Block) -> Vec<Move> {
    t.moves
        .iter()
        .filter(|m| matches!(m.kind, MoveKind::Rapid | MoveKind::Plunge) && block.crossed_by(m))
        .copied()
        .collect()
}

/// Each rapid that moves in XY does so on the clearance plane.
fn assert_links_at_clearance(t: &Toolpath) {
    for m in &t.moves {
        if m.kind == MoveKind::Rapid && (m.to.x - m.from.x).hypot(m.to.y - m.from.y) > 1e-9 {
            assert!(
                m.from.z == CLEARANCE && m.to.z == CLEARANCE,
                "a rapid link moves in XY below the clearance plane: {m:?}"
            );
        }
    }
}

#[test]
fn av_f1_corner_diagonal_rapid() {
    let block = Block { lo: p3(20.0, -2.0, 0.0), hi: p3(50.0, 10.0, 28.0) };
    let mut f = crease_along_x(0.0);
    f.extend(crease_along_x(100.0));
    f.extend(block.facets());
    for (name, t) in [
        ("corner", corner(&f, &params(FinishPattern::Corner, 6.0, 20.0)).expect("two creases")),
        ("pencil", pencil(&f, &params(FinishPattern::Pencil, 6.0, 20.0)).expect("two creases")),
    ] {
        let feeds = t.moves.iter().filter(|m| m.kind == MoveKind::Feed).count();
        assert!(feeds >= 2, "{name}: the two creases are not both cut ({feeds} feeds)");
        let diag = diagonal_rapids(&t);
        assert!(diag.is_empty(), "{name}: a rapid changes XY and Z together: {diag:?}");
        let hit = links_through(&t, &block);
        assert!(hit.is_empty(), "{name}: a link goes through the box: {hit:?}");
        assert_links_at_clearance(&t);
    }
}

#[test]
fn av_f2_geodesic_diagonal_rapid() {
    let block = Block { lo: p3(15.0, -2.0, 0.0), hi: p3(70.0, 12.0, 28.0) };
    let mut f = pad(0.0);
    f.extend(pad(100.0));
    f.extend(block.facets());
    let t = geodesic(&f, &params(FinishPattern::Geodesic, 6.0, 5.0)).expect("two pads");
    let (lo, hi) = t.moves.iter().filter(|m| m.kind == MoveKind::Feed).fold((f64::MAX, f64::MIN), |a, m| {
        (a.0.min(m.to.x), a.1.max(m.to.x))
    });
    assert!(lo < 10.0 && hi > 100.0, "the two pads are not both cut (feeds reach x {lo}..{hi})");
    let diag = diagonal_rapids(&t);
    assert!(diag.is_empty(), "{} rapids change XY and Z together, the first: {:?}", diag.len(), diag[0]);
    let hit = links_through(&t, &block);
    assert!(hit.is_empty(), "a link goes through the box: {hit:?}");
    assert_links_at_clearance(&t);
}

#[test]
fn av_f3_corner_plunge_through_shelf() {
    // The shelf covers the whole crease: no point of the run has a
    // clear column, so the run is refused by name.
    let shelf = Block { lo: p3(0.0, -2.0, 8.0), hi: p3(6.0, 22.0, 12.0) };
    let mut f = crease_along_y();
    f.extend(shelf.facets());
    for (name, r) in [
        ("corner", corner(&f, &params(FinishPattern::Corner, 4.0, 20.0))),
        ("pencil", pencil(&f, &params(FinishPattern::Pencil, 4.0, 20.0))),
    ] {
        match r {
            Ok(t) => {
                let hit = links_through(&t, &shelf);
                assert!(hit.is_empty(), "{name}: a plunge or a lift goes through the shelf: {hit:?}");
                panic!("{name}: the crease under the shelf has no clear column, but a path came out");
            }
            Err(e) => {
                assert!(matches!(e, GenError::Empty(_)), "{name}: {e:?}");
                assert!(e.to_string().contains("clear column"), "{name}: the refusal does not name the column: {e}");
            }
        }
    }
}

#[test]
fn a_half_covered_crease_is_entered_where_the_column_is_clear() {
    // The shelf covers y -2..10 only. The tool goes down in the open
    // part, and the feed takes it under the shelf as far as the lift
    // and the plunge stay clear of it.
    let shelf = Block { lo: p3(0.0, -2.0, 8.0), hi: p3(6.0, 10.0, 12.0) };
    let mut f = crease_along_y();
    f.extend(shelf.facets());
    let t = corner(&f, &params(FinishPattern::Corner, 4.0, 20.0)).expect("the open half is reachable");
    let hit = links_through(&t, &shelf);
    assert!(hit.is_empty(), "a plunge or a lift goes through the shelf: {hit:?}");
    assert!(diagonal_rapids(&t).is_empty());
    // A ball of radius 2 clears the shelf edge at y 10 from y 12 on.
    for m in t.moves.iter().filter(|m| matches!(m.kind, MoveKind::Rapid | MoveKind::Plunge) && m.to.z < CLEARANCE) {
        assert!(m.to.y >= 12.0 - 1e-6, "a vertical move stands under the shelf edge: {m:?}");
    }
    let (lo, hi) = t.moves.iter().filter(|m| m.kind == MoveKind::Feed).fold((f64::MAX, f64::MIN), |a, m| {
        (a.0.min(m.from.y).min(m.to.y), a.1.max(m.from.y).max(m.to.y))
    });
    assert!(lo < 12.01 && hi > 19.99, "the open half is not cut to the shelf edge: feeds reach y {lo}..{hi}");
    assert!(
        t.notes.iter().any(|n| n.contains("clear column")),
        "the trimmed end is not reported: {:?}",
        t.notes
    );
}
