//! #5445 (review of PR #5631): a ring of a 3D Pocket level that is
//! entered after a hop goes down in the air beside the stock where that
//! is proved, and through the plunge law where it is not. A 60 x 40 stock,
//! 20 mm deep in two levels, with a wall across the middle of the part:
//! each level's area is two halves, so the second half is entered after a
//! hop. The tool, of radius 5, is not centre-cutting.
//!
//! The proof reads `OpenStock::clear` (the outline that is never smaller
//! than the stock at any height), not `OpenStock::band` (the outline the
//! plan's air band was grown from).
//!
//! Gate map: covers camcraft_motion::machining3d (ladder, level_side,
//! open_side, reentry, descent).
//! Provenance: our own regression for #5445; no vendor material
//! consulted.

use camcraft_motion::approach::CENTER_CUT_REFUSAL;
use camcraft_motion::cl::{Move, MoveKind, Toolpath};
use camcraft_motion::entry::Entry3D;
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::links::{Approach, Links};
use camcraft_motion::load::DEFAULT_OPTIMAL_LOAD;
use camcraft_motion::machining2d::{GenError, PassStart, PocketStrategy};
use camcraft_motion::machining3d::{AIR_ENTRY, OpenStock, Pocket3DParams, pocket3d_open_prev, stock_band};

const R: f64 = 5.0;
const TOP: f64 = 20.0;
/// The stock's half sides.
const SX: f64 = 30.0;
const SY: f64 = 20.0;
/// The wall's half thickness: with the tool radius, no centre comes
/// within 10 mm of the middle.
const WALL: f64 = 5.0;

fn rect(hx: f64, hy: f64) -> Region {
    let l = Loop::new(vec![Point2::new(-hx, -hy), Point2::new(hx, -hy), Point2::new(hx, hy), Point2::new(-hx, hy)]);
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

/// A floor plate under the pocket and a wall across its middle, up to the
/// stock top and out past the air band on both sides.
fn model() -> Vec<Triangle> {
    let mut f = cuboid([-60.0, -60.0, -5.0], [60.0, 60.0, 0.0]);
    f.extend(cuboid([-WALL, -60.0, 0.0], [WALL, 60.0, TOP]));
    f
}

fn params(strategy: PocketStrategy) -> Pocket3DParams {
    Pocket3DParams {
        links: Links { approach: Approach { center_cutting: false, ..Links::ROUGH3D.approach }, ..Links::ROUGH3D },
        tool_diameter: 2.0 * R,
        stepover: 4.0,
        stock_to_leave: 0.0,
        clearance_z: 40.0,
        top_z: TOP,
        bottom_z: 0.0,
        stepdown: 10.0,
        feed: 500.0,
        plunge_feed: 100.0,
        climb: true,
        strategy,
        retract_z: None,
        entry: Entry3D::Helix,
        helix_radius: 1.5,
        optimal_load: DEFAULT_OPTIMAL_LOAD,
        pass_start: PassStart::Outside,
    }
}

/// The run with the air band round the stock; `clear` is the outline the
/// plunges are proved against.
fn run(strategy: PocketStrategy, clear: Option<&Region>) -> Result<Toolpath, GenError> {
    let band = rect(SX, SY);
    let reach = stock_band(R, true);
    let footprint = rect(SX + reach, SY + reach);
    pocket3d_open_prev(&model(), &footprint, Some(OpenStock { band: &band, clear }), &params(strategy), None)
}

/// The moves that take the tool down under the stock top.
fn descents(t: &Toolpath) -> Vec<&Move> {
    t.moves.iter().filter(|m| m.to.z < m.from.z - 1e-9 && m.to.z < TOP - 1e-9).collect()
}

fn axial(m: &Move) -> bool {
    m.arc.is_none() && m.from.x == m.to.x && m.from.y == m.to.y
}

/// Is the tool's disc about the move's end clear of the box `hx` x `hy`?
fn clear_of(m: &Move, hx: f64, hy: f64) -> bool {
    (m.to.x.abs() - hx).max(0.0).hypot((m.to.y.abs() - hy).max(0.0)) >= R
}

/// The straight plunges that end deeper than anything fed before them in
/// their half of the part: each one bores new depth. (A plunge back down a
/// column that the level above cut is not one.)
fn plunges_into_uncut(t: &Toolpath) -> Vec<&Move> {
    let mut floor = [TOP, TOP];
    let mut hits = Vec::new();
    for m in &t.moves {
        let half = usize::from(m.to.x > 0.0);
        if m.kind == MoveKind::Plunge && axial(m) && m.to.z < floor[half] - 1e-9 {
            hits.push(m);
        }
        if m.kind != MoveKind::Rapid {
            floor[half] = floor[half].min(m.to.z);
        }
    }
    hits
}

/// The stock is a prism: its outline is clear at every height. Each half
/// of each level is entered by a straight plunge in the air beside the
/// stock - the first as the level's entry, the second after the hop over
/// the wall - and nothing ramps or bores into the stock, though the tool
/// asks for a helix.
#[test]
fn a_ring_entered_after_a_hop_goes_down_in_the_air() {
    for strategy in [PocketStrategy::OffsetRings, PocketStrategy::Waterline] {
        let stock = rect(SX, SY);
        let path = run(strategy, Some(&stock)).unwrap_or_else(|e| panic!("{strategy:?}: {e}"));
        let down = descents(&path);
        for m in &down {
            assert!(axial(m), "{strategy:?}: a descent that is not straight down: {m:?}");
            assert!(clear_of(m, SX, SY), "{strategy:?}: a descent over the stock: {m:?}");
        }
        for z in [10.0, 0.0] {
            for side in [-1.0, 1.0] {
                let n = down.iter().filter(|m| m.kind == MoveKind::Plunge && m.to.z == z && m.to.x * side > 0.0).count();
                assert_eq!(n, 1, "{strategy:?}: one plunge into the half at X {side:+} of the level at Z {z}: {down:?}");
            }
        }
        assert!(!path.notes.iter().any(|n| n.contains("may not plunge into solid")), "{strategy:?}: {:?}", path.notes);
    }
}

/// The stock is wider than the outline of its band at some height (a
/// flange between two slices): the outline that is clear at every height
/// covers every start. No lead is proved, so no ring - the level's first,
/// or the one entered after the hop - is plunged: each goes through the
/// plunge law (a ramp or a helix, named), or the operation is refused by
/// name. With no such outline at all the same holds.
#[test]
fn a_ring_whose_lead_is_not_proved_goes_through_the_plunge_law() {
    let wide = rect(SX + 30.0, SY + 30.0);
    for clear in [Some(&wide), None] {
        for strategy in [PocketStrategy::OffsetRings, PocketStrategy::Waterline] {
            let what = format!("{strategy:?}, clear outline {}", clear.is_some());
            match run(strategy, clear) {
                Ok(path) => {
                    let down = descents(&path);
                    let plunged = plunges_into_uncut(&path);
                    assert!(plunged.is_empty(), "{what}: straight plunges into uncut stock {plunged:?}");
                    assert!(down.iter().any(|m| m.arc.is_some()), "{what}: the helix the tool asks for: {down:?}");
                    assert!(!path.notes.iter().any(|n| n == AIR_ENTRY), "{what}: {:?}", path.notes);
                    assert!(path.notes.iter().any(|n| n.contains("may not plunge into solid")), "{what}: {:?}", path.notes);
                    for side in [-1.0, 1.0] {
                        assert!(down.iter().any(|m| m.to.x * side > 0.0), "{what}: the half at X {side:+} is entered: {down:?}");
                    }
                }
                Err(e) => assert!(e.to_string().contains(CENTER_CUT_REFUSAL), "{what}: refused, but not by the plunge law: {e}"),
            }
        }
    }
}
