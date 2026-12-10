//! #1449 (fifth slice): pre-drilled entry on the 3-D rough's plain
//! ladder. A 40 mm square pocket, 12 mm deep in three levels, a tool of
//! radius 3 that asks for a helix entry. With a hole the caller proved
//! open, each level is entered by a straight plunge down the hole and
//! the plan is seated on it; without one, or where a hole does not
//! serve, the asked helix stands and the path says why.
//!
//! Gate map: covers camcraft_motion::machining3d (predrilled, ladder)
//! and camcraft_motion::machining2d (predrilled: the shared re-seat).
//! Provenance: our own regression for #1449; no vendor material
//! consulted.

use camcraft_motion::cl::{Move, MoveKind, Toolpath};
use camcraft_motion::entry::Entry3D;
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::links::{Approach, Links};
use camcraft_motion::load::DEFAULT_OPTIMAL_LOAD;
use camcraft_motion::machining2d::{PassStart, PocketStrategy, PreHole};
use camcraft_motion::machining3d::{
    PREDRILLED_HSM, PREDRILLED_NOT_CENTER_CUTTING, PREDRILLED_PASS_START, Pocket3DParams, pocket3d_open_prev, pocket3d_predrilled,
};
use camcraft_motion::stock_sim::{Columns, Dexel};

const R: f64 = 3.0;
const TOP: f64 = 12.0;
/// The hole's centre: inside the cutter-centre area, off its middle.
const HX: f64 = 10.0;
const HY: f64 = 12.0;

fn square(x0: f64, y0: f64, s: f64) -> Region {
    let l = Loop::new(vec![
        Point2::new(x0, y0),
        Point2::new(x0 + s, y0),
        Point2::new(x0 + s, y0 + s),
        Point2::new(x0, y0 + s),
    ]);
    Region::new(vec![l.expect("loop")]).expect("region")
}

/// The closed box `lo..hi`, outward normals.
fn cuboid(lo: [f64; 3], hi: [f64; 3]) -> Vec<Triangle> {
    let v = |i: usize| Point3::new([lo[0], hi[0]][i & 1], [lo[1], hi[1]][(i >> 1) & 1], [lo[2], hi[2]][(i >> 2) & 1]);
    let quad = |a: usize, b: usize, c: usize, d: usize| [Triangle::new(v(a), v(b), v(c)), Triangle::new(v(a), v(c), v(d))];
    [quad(4, 5, 7, 6), quad(0, 2, 3, 1), quad(0, 1, 5, 4), quad(2, 6, 7, 3), quad(1, 3, 7, 5), quad(2, 0, 4, 6)]
        .into_iter()
        .flatten()
        .collect()
}

/// A floor plate under the pocket.
fn model() -> Vec<Triangle> {
    cuboid([-30.0, -30.0, -5.0], [70.0, 70.0, -1.0])
}

fn params(strategy: PocketStrategy, predrilled: bool, center_cutting: bool) -> Pocket3DParams {
    Pocket3DParams {
        links: Links { approach: Approach { predrilled, center_cutting, ..Links::ROUGH3D.approach }, ..Links::ROUGH3D },
        tool_diameter: 2.0 * R,
        stepover: 2.4,
        stock_to_leave: 0.0,
        clearance_z: 20.0,
        top_z: TOP,
        bottom_z: 0.0,
        stepdown: 4.0,
        feed: 500.0,
        plunge_feed: 100.0,
        climb: true,
        strategy,
        retract_z: None,
        entry: Entry3D::Helix,
        helix_radius: 1.5,
        optimal_load: DEFAULT_OPTIMAL_LOAD,
        pass_start: PassStart::Auto,
    }
}

fn hole(floor: f64) -> PreHole {
    PreHole { at: Point2::new(HX, HY), floor }
}

fn run(p: &Pocket3DParams, holes: &[PreHole]) -> Toolpath {
    pocket3d_predrilled(&model(), &square(0.0, 0.0, 40.0), None, p, None, holes).expect("3D pocket")
}

/// The moves that take the tool down while it cuts or feeds.
fn descents(t: &Toolpath) -> Vec<&Move> {
    t.moves.iter().filter(|m| m.kind != MoveKind::Rapid && m.to.z < m.from.z - 1e-9).collect()
}

fn vertical(m: &Move) -> bool {
    m.arc.is_none() && (m.to.x - m.from.x).abs() < 1e-9 && (m.to.y - m.from.y).abs() < 1e-9
}

fn down_the_hole(m: &Move) -> bool {
    vertical(m) && (m.to.x - HX).abs() < 1e-6 && (m.to.y - HY).abs() < 1e-6
}

/// Within the tool's radius of the hole's centre.
fn near_hole(m: &Move) -> bool {
    (m.to.x - HX).hypot(m.to.y - HY) < R
}

/// The planes the path cuts on, top first.
fn levels(t: &Toolpath) -> Vec<f64> {
    let mut zs: Vec<f64> = t
        .moves
        .iter()
        .filter(|m| m.kind == MoveKind::Feed && (m.to.z - m.from.z).abs() < 1e-9)
        .map(|m| m.to.z)
        .collect();
    zs.sort_by(|a, b| b.total_cmp(a));
    zs.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    zs
}

/// The first move that reaches the plane `z` while it cuts or feeds.
fn first_onto(t: &Toolpath, z: f64) -> &Move {
    t.moves
        .iter()
        .find(|m| m.kind != MoveKind::Rapid && (m.to.z - z).abs() < 1e-6)
        .expect("a move onto the level")
}

/// The length of the cuts on the planes.
fn cut_length(t: &Toolpath) -> f64 {
    t.moves
        .iter()
        .filter(|m| m.kind == MoveKind::Feed && (m.to.z - m.from.z).abs() < 1e-9)
        .map(|m| (m.to.x - m.from.x).hypot(m.to.y - m.from.y))
        .sum()
}

fn noted(t: &Toolpath, what: &str) -> bool {
    t.notes.iter().any(|n| n.contains(what))
}

fn same_moves(a: &Toolpath, b: &Toolpath) -> bool {
    format!("{:?}", a.moves) == format!("{:?}", b.moves)
}

/// Each level is entered by a straight plunge down the proved hole, and
/// the plan is seated beside it: every descent of the path is a vertical
/// plunge within the tool's radius of the hole (the hole itself, then
/// the split point of the seated pass, a column this path has cut by
/// then), no helix is left, and no cut is lost. The same pocket with no
/// hole bores its helix.
#[test]
fn a_proved_hole_is_plunged_at_every_level_and_no_helix_is_left() {
    for strategy in [PocketStrategy::Waterline, PocketStrategy::OffsetRings] {
        let p = params(strategy, true, true);
        let plain = run(&p, &[]);
        assert!(descents(&plain).iter().any(|m| !vertical(m)), "{strategy:?}: the pocket without a hole bores its own entry");
        assert_eq!(levels(&plain).len(), 3, "three levels: {:?}", levels(&plain));

        let t = run(&p, &[hole(0.0)]);
        let down = descents(&t);
        assert!(!down.is_empty() && down.iter().all(|m| vertical(m) && near_hole(m)), "{strategy:?}: each descent is a plunge at the hole: {down:?}");
        assert_eq!(levels(&t), levels(&plain));
        for z in levels(&t) {
            assert!(down_the_hole(first_onto(&t, z)), "{strategy:?}: the level at Z {z} is entered down the hole");
        }
        assert!(cut_length(&t) >= cut_length(&plain) * 0.98, "no cut is lost: {} against {}", cut_length(&t), cut_length(&plain));
        assert!(noted(&t, "entry: down the pre-drilled hole at (10.000, 12.000), open to Z 0.000 - a straight plunge"), "{:?}", t.notes);
        assert!(!noted(&t, "not used"), "{:?}", t.notes);
    }
}

/// Off, or with no proved hole, the path is the plain ladder's, move for
/// move, and says nothing about holes.
#[test]
fn off_or_with_no_hole_the_path_is_the_plain_ladder() {
    let fp = square(0.0, 0.0, 40.0);
    for strategy in [PocketStrategy::Waterline, PocketStrategy::Zigzag] {
        let off = params(strategy, false, true);
        let base = pocket3d_open_prev(&model(), &fp, None, &off, None).expect("plain");
        let with_hole = run(&off, &[hole(0.0)]);
        assert!(same_moves(&base, &with_hole), "{strategy:?}: the flag off reads no hole");
        let on = params(strategy, true, true);
        let no_hole = run(&on, &[]);
        assert!(same_moves(&base, &no_hole), "{strategy:?}: no hole changes no move");
        assert!(!noted(&with_hole, "pre-drilled") && !noted(&no_hole, "pre-drilled"));
    }
}

/// A hole open only to Z 4 serves the levels at Z 8 and Z 4. The level
/// at Z 0 keeps the asked helix and names the depth.
#[test]
fn a_shallow_hole_serves_only_the_levels_it_is_open_to() {
    let t = run(&params(PocketStrategy::Waterline, true, true), &[hole(4.0)]);
    assert!(down_the_hole(first_onto(&t, 8.0)) && down_the_hole(first_onto(&t, 4.0)));
    assert!(!down_the_hole(first_onto(&t, 0.0)), "the level under the hole's floor is not plunged");
    assert!(
        noted(&t, "pre-drilled entry not used here - the deepest proved hole is open only to Z 4.000, above this level at Z 0.000; the asked entry stands"),
        "{:?}",
        t.notes
    );
}

/// A hole whose centre is nearer the wall than the tool's radius is
/// outside the cutter-centre area: it is not used, and the path is the
/// plain one with the reason.
#[test]
fn a_hole_where_the_tool_does_not_fit_is_not_used() {
    let p = params(PocketStrategy::Waterline, true, true);
    let near_wall = PreHole { at: Point2::new(1.0, 20.0), floor: 0.0 };
    let t = run(&p, &[near_wall]);
    assert!(same_moves(&t, &run(&p, &[])), "the plan is not changed");
    assert!(noted(&t, "no hole open to Z 8.000 lies where the tool stands clear of the part"), "{:?}", t.notes);
    let bad = PreHole { at: Point2::new(f64::NAN, 20.0), floor: 0.0 };
    assert!(same_moves(&run(&p, &[bad]), &run(&p, &[])), "a hole that is not finite is no hole");
}

/// The cases this slice does not read keep the asked entry, move for
/// move, each with its named note.
#[test]
fn the_cases_not_read_keep_the_asked_entry_by_name() {
    let not_cc = params(PocketStrategy::Waterline, true, false);
    let t = run(&not_cc, &[hole(0.0)]);
    assert!(same_moves(&t, &run(&not_cc, &[])) && noted(&t, PREDRILLED_NOT_CENTER_CUTTING), "{:?}", t.notes);

    let outside = Pocket3DParams { pass_start: PassStart::Outside, ..params(PocketStrategy::Waterline, true, true) };
    let t = run(&outside, &[hole(0.0)]);
    assert!(same_moves(&t, &run(&outside, &[])) && noted(&t, PREDRILLED_PASS_START), "{:?}", t.notes);

    // One level: the HSM plan is slow in a debug build.
    let hsm = Pocket3DParams { stepdown: 50.0, ..params(PocketStrategy::Adaptive, true, true) };
    let t = run(&hsm, &[hole(0.0)]);
    assert!(same_moves(&t, &run(&hsm, &[])) && noted(&t, PREDRILLED_HSM), "{:?}", t.notes);
}

/// Zigzag rows are not closed rings: the plan takes the 2-D pocket's
/// re-seat, and each level is still entered down the hole.
#[test]
fn zigzag_levels_are_entered_down_the_hole() {
    let t = run(&params(PocketStrategy::Zigzag, true, true), &[hole(0.0)]);
    for z in levels(&t) {
        assert!(down_the_hole(first_onto(&t, z)), "the level at Z {z} is entered down the hole: {:?}", t.notes);
    }
    assert!(noted(&t, "entry: down the pre-drilled hole"), "{:?}", t.notes);
}

/// With the re-machining mask of the program ahead (the stock with the
/// drilled hole in it), the hole's own air is outside the masked area.
/// The hole is read on the area before the mask, and each level is
/// still entered down it.
#[test]
fn the_mask_of_the_drilled_stock_does_not_hide_the_hole() {
    let mut d = Dexel::block(-5.0, -5.0, 45.0, 45.0, TOP, 0.5).expect("dexel");
    for iy in 0..d.ny {
        for ix in 0..d.nx {
            let x = d.x0 + (ix as f64 + 0.5) * d.cell;
            let y = d.y0 + (iy as f64 + 0.5) * d.cell;
            if (x - HX).hypot(y - HY) <= R + 0.5 {
                d.set(iy * d.nx + ix, 0.0);
            }
        }
    }
    let p = params(PocketStrategy::Waterline, true, true);
    let fp = square(0.0, 0.0, 40.0);
    let mask = Columns::of_grid(&d);
    let t = pocket3d_predrilled(&model(), &fp, None, &p, Some(&mask), &[hole(0.0)]).expect("masked 3D pocket");
    assert_eq!(levels(&t).len(), 3, "{:?}", levels(&t));
    for z in levels(&t) {
        assert!(down_the_hole(first_onto(&t, z)), "the level at Z {z} is entered down the hole: {:?}", t.notes);
    }
    assert!(!noted(&t, "a second dive"), "the cut leaves the hole on the plane: {:?}", t.notes);
}
