//! #3754 (the fix moved from #3616): the levels that the Adaptive (HSM)
//! plan hands to the Offset rings take the level's start side. The
//! fixture is a channel 14 mm wide round a round island of radius 30,
//! cut by a tool of radius 5 on two levels (Z 3 and Z 0): the
//! cutter-centre band is 4 mm wide, which the HSM plan refuses up front
//! as a channel, so the Offset rings cut each level. Auto posts the CL
//! of the head before the fix (golden recorded with the source of main
//! 0f58769fa). Outside starts each level on the wall ring, Inside on the
//! island ring. A module of `pocket3d_pass_start`.
//!
//! Regenerate a golden only for an intended output change, with
//! `WRITE_GOLDEN=1 cargo test -p camcraft-motion --test machining3d adaptive_fallback`,
//! then read the diff in crates/motion/tests/golden/.
//!
//! Gate map: covers camcraft_motion::machining3d (hsm, level_side,
//! ladder) and camcraft_motion::machining2d (level_rings, pass_start,
//! pocket_hsm).
//! Provenance: our own regression for #3754; no vendor material
//! consulted.

use super::*;
use camcraft_motion::cl::text::to_text;
use camcraft_motion::machining2d::rings_fallbacks;

/// The tool radius of this fixture.
const TR: f64 = 5.0;
/// How far (mm) a cut may stand past a ring of the band: the rings are
/// round, and the level's own area holds them as chords that stand up
/// to 5 um inside the true arc. A ring piece that is clipped to the
/// area can end on such a chord. 10 um is twice that flat; the Auto
/// rings are held to the same bound.
const ARC_FLAT: f64 = 0.01;
/// The two cut levels at a 3 mm stepdown.
const LEVELS: [f64; 2] = [3.0, 0.0];

/// The radius of the round island about the origin, and its side count.
const RI: f64 = 30.0;
const SIDES: u32 = 96;
/// The radius of the round footprint: the island, the tool and a band
/// of 4 mm.
const RF: f64 = RI + 2.0 * TR + 4.0;

fn on_circle(r: f64, k: u32, n: u32) -> Point2 {
    let a = f64::from(k) * std::f64::consts::TAU / f64::from(n);
    Point2::new(r * a.cos(), r * a.sin())
}

fn footprint() -> Region {
    let l = Loop::new((0..128).map(|k| on_circle(RF, k, 128)).collect());
    Region::new(vec![l.expect("loop")]).expect("region")
}

/// A floor plate under the channel and the island (a prism of `SIDES`
/// sides, Z -5 to 20) through each level.
fn channel_model() -> Vec<Triangle> {
    let mut f = cuboid([-70.0, -70.0, -5.0], [70.0, 70.0, -1.0]);
    let at = |q: Point2, z: f64| Point3::new(q.x, q.y, z);
    let (z0, z1) = (-5.0, 20.0);
    let mid = Point2::new(0.0, 0.0);
    for k in 0..SIDES {
        let (a, b) = (on_circle(RI, k, SIDES), on_circle(RI, (k + 1) % SIDES, SIDES));
        f.push(Triangle::new(at(a, z0), at(b, z0), at(b, z1)));
        f.push(Triangle::new(at(a, z0), at(b, z1), at(a, z1)));
        f.push(Triangle::new(at(mid, z1), at(a, z1), at(b, z1)));
        f.push(Triangle::new(at(mid, z0), at(b, z0), at(a, z0)));
    }
    f
}

fn cut(start: PassStart) -> Toolpath {
    let p = Pocket3DParams {
        tool_diameter: 2.0 * TR,
        stepover: 4.0,
        top_z: 6.0,
        stepdown: 3.0,
        ..params(PocketStrategy::Adaptive, start)
    };
    pocket3d(&channel_model(), &footprint(), &p).unwrap_or_else(|e| panic!("{start:?}: {e}"))
}

/// How far the cutter centre `q` stands inside the wall ring (the
/// footprint less the tool radius): 0 on it.
fn from_wall(q: Point3) -> f64 {
    RF - TR - q.x.hypot(q.y)
}

/// The least distance of the cutter centre `q` from the island (its
/// flats stand `RI * cos(pi / SIDES)` from the origin): `TR` or more on
/// the island ring.
fn from_island(q: Point3) -> f64 {
    q.x.hypot(q.y) - RI * (std::f64::consts::PI / f64::from(SIDES)).cos()
}

/// The end points of the cutting feeds on the plane `z`, in cut order.
fn cuts_at(t: &Toolpath, z: f64) -> Vec<Point3> {
    t.moves
        .iter()
        .filter(|m| m.kind == MoveKind::Feed && (m.to.z - z).abs() < 1e-6 && (m.from.z - z).abs() < 1e-6)
        .map(|m| m.to)
        .collect()
}

/// Compares the CL text and the notes of `t` with `tests/golden/<name>`,
/// or writes them under `WRITE_GOLDEN`.
fn golden(name: &str, t: &Toolpath) {
    let mut text = to_text(t).expect("the path has a CL text form");
    for n in &t.notes {
        text.push_str(&format!("; note: {}\n", n.replace('\n', " ")));
    }
    let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/golden").join(name);
    if std::env::var_os("WRITE_GOLDEN").is_some() {
        std::fs::write(&file, text).expect("cannot write the golden file");
        return;
    }
    let want = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("cannot read golden {}: {e}", file.display()));
    assert!(want.replace("\r\n", "\n") == text, "golden {} moved: the output of the Adaptive ring fallback changed", file.display());
}

/// Equivalence pin: with Auto, the Adaptive ring fallback posts the CL
/// and the notes of the head before #3754. Each of the two levels falls
/// back, and each counts one time.
#[test]
fn an_auto_adaptive_ring_fallback_is_unchanged() {
    let t = cut(PassStart::Auto);
    assert_eq!(rings_fallbacks(&t.notes), LEVELS.len(), "each level falls back to the rings: {:?}", t.notes);
    golden("pocket3d_adaptive_channel_auto.cl", &t);
}

/// #3616: Outside starts each fallback level on the wall ring and
/// Inside on the island ring. No cut leaves the cutter-centre band, so
/// no cut gouges the wall or the island. #3622: each level counts one
/// time in the fallback count.
#[test]
fn an_adaptive_ring_fallback_follows_the_start_side_on_each_level() {
    let auto = cut(PassStart::Auto);
    for start in [PassStart::Auto, PassStart::Outside, PassStart::Inside] {
        let t = if start == PassStart::Auto { auto.clone() } else { cut(start) };
        assert_eq!(rings_fallbacks(&t.notes), LEVELS.len(), "{start:?}: each level counts one time: {:?}", t.notes);
        for z in LEVELS {
            let cuts = cuts_at(&t, z);
            assert!(cuts.len() > 10, "{start:?} Z {z}: the level cuts: {}", cuts.len());
            for &q in &cuts {
                assert!(from_wall(q) >= -ARC_FLAT, "{start:?} Z {z}: cut {q:?} is past the wall ring");
                assert!(from_island(q) >= TR - ARC_FLAT, "{start:?} Z {z}: cut {q:?} is inside the island ring");
            }
            let first = cuts[0];
            match start {
                PassStart::Auto => continue,
                PassStart::Outside => assert!(from_wall(first) < 0.05, "Z {z}: Outside starts on the wall ring, not {} mm inside it", from_wall(first)),
                PassStart::Inside => assert!((from_island(first) - TR).abs() < 0.05, "Z {z}: Inside starts on the island ring, not {} mm from the island", from_island(first)),
            }
            let said = format!("Z {z:.3}: Pass start {}: ", start.label());
            assert!(t.notes.iter().any(|n| n.starts_with(&said)), "{start:?}: the order is said for the level at Z {z}: {:?}", t.notes);
        }
        if start != PassStart::Auto {
            assert!(t.moves != auto.moves, "{start:?}: the path is the Auto path, move for move");
            golden(&format!("pocket3d_adaptive_channel_{}.cl", start.label().to_lowercase()), &t);
        }
    }
}
