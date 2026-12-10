//! Issue #5624: a 3D Pocket's rest leg chases what its coarse ladder
//! left standing, and on a sloped wall that is a stair band at every
//! rest plane, narrower than the cutter. Before the fix the rest leg
//! eroded the REST-MASKED target by the radius, so a band narrower
//! than the tool had no cutter centre at all: no ring rode it, the
//! stairs stood at the coarse step's full height, and the rest leg's
//! note is not said (its report is the sim's verdict). The coarse
//! leg's cut is air, never a wall: the rest leg now erodes the
//! unmasked level, as the re-machining mask does (#1749), and keeps
//! the centres whose disc reaches rest still standing.
//!
//! Provenance: our own design (the M3.1 D mask law of #1749 applied to
//! the rest leg); no vendor material consulted.
//!
//! Gate map (#5624): covers camcraft_motion::machining3d (ladder, rest).

use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::machining2d::PocketStrategy;
use camcraft_motion::machining3d::{Entry3D, Pocket3DParams, pocket3d, pocket3d_with_rest};

/// The coarse stepdown; the rest leg runs at half of it.
const STEP: f64 = 5.0;

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// A round pocket (no corner a disc cannot reach), 64 sides.
fn disc(cx: f64, cy: f64, r: f64) -> Region {
    let pts = (0..64).map(|k| {
        let a = std::f64::consts::TAU * k as f64 / 64.0;
        Point2::new(cx + r * a.cos(), cy + r * a.sin())
    });
    Region::new(vec![Loop::new(pts.collect()).unwrap()]).unwrap()
}

/// A prism along Y whose cross-section in XZ is (-10, -20), (20, -20),
/// (20, -5), (5, -5): a flat top at Z-5 and a 45 degree wall falling to
/// the floor at X-10. Convex, so each face is turned to face away from
/// the middle.
fn slope_facets() -> Vec<Triangle> {
    let xs = [(-10.0, -20.0), (20.0, -20.0), (20.0, -5.0), (5.0, -5.0)];
    let v = |i: usize, y: f64| p(xs[i].0, y, xs[i].1);
    let mid = p(8.75, 0.0, -12.5);
    let mut t = Vec::new();
    let mut add = |a: Point3, b: Point3, c: Point3| {
        let n = (b - a).cross(c - a);
        let out = (a - mid).dot(n) > 0.0;
        t.push(if out {
            Triangle::new(a, b, c)
        } else {
            Triangle::new(a, c, b)
        });
    };
    for &y in &[-20.0, 20.0] {
        add(v(0, y), v(1, y), v(2, y));
        add(v(0, y), v(2, y), v(3, y));
    }
    for i in 0..4 {
        let j = (i + 1) % 4;
        add(v(i, -20.0), v(j, -20.0), v(j, 20.0));
        add(v(i, -20.0), v(j, 20.0), v(i, 20.0));
    }
    t
}

fn params() -> Pocket3DParams {
    Pocket3DParams {
        pass_start: Default::default(),
        links: camcraft_motion::links::Links::ROUGH3D,
        tool_diameter: 8.0,
        // The rest leg's lattice cell is min(r, tiling step / 2): at 1.0 it is 0.5, so a 2.5 wide band is stock,
        // not the one-cell residue `mask_center` drops (#1749).
        stepover: 1.0,
        stock_to_leave: 0.0,
        clearance_z: 5.0,
        top_z: 0.0,
        bottom_z: -20.0,
        stepdown: STEP,
        feed: 500.0,
        plunge_feed: 100.0,
        climb: true,
        strategy: PocketStrategy::OffsetRings,
        retract_z: None,
        entry: Entry3D::Plunge,
        helix_radius: 1.0,
        optimal_load: camcraft_motion::load::DEFAULT_OPTIMAL_LOAD,
    }
}

#[test]
fn the_rest_leg_rides_a_stair_band_narrower_than_the_tool() {
    let f = slope_facets();
    // Round, and wide of the slope's foot (X-10) so the tool fits at every level.
    let region = disc(-5.0, 0.0, 22.0);
    let pp = params();
    let coarse = pocket3d(&f, &region, &pp).unwrap();
    let (t, rep) = pocket3d_with_rest(&f, &region, &pp).unwrap();
    assert_eq!(
        &t.moves[..coarse.moves.len()],
        &coarse.moves[..],
        "the coarse ladder is the path's prefix, untouched"
    );
    // Every rest plane between two coarse ones has its 2.5 wide stair on
    // the slope (D8: no centre fits inside the band). The rest leg cuts
    // at each of them, on the slope's side of the pocket.
    let rest = &t.moves[coarse.moves.len()..];
    for z in [-7.5, -12.5, -17.5] {
        let on_slope = rest.iter().any(|m| {
            (m.to.z - z).abs() < 1e-6
                && (m.from.z - z).abs() < 1e-6
                && m.to.x > z + 10.0 - 4.0 - 2.6
        });
        assert!(on_slope, "no rest cut rides the stair at Z{z}");
    }
    // The stock report is the witness. Before the fix the rest leg added
    // no moves and left 1496 mm3 standing, up to 5.62 over the slope; with
    // it, 78 rest moves leave 787 mm3, up to 3.55 (the 0.5 lattice's read
    // of half-step stairs on a 45 degree wall), and nothing is gouged.
    assert!(rep.rest_volume < 1000.0, "{rep:?}");
    assert!(rep.max_rest_height < 4.5, "{rep:?}");
    assert_eq!(rep.gouge_cells, 0, "{rep:?}");
}
