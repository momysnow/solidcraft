//! #4732: the shadow of one down-facing facet is convex, so it is never
//! refused as "loop crosses itself". A facet on a hole wall that is almost
//! vertical, or one with a vertex 1e-5 mm above the plane, casts a shadow
//! narrower than the 1 nm grid; on the grid its ring became a bow-tie and
//! `Region::union_all` refused the whole section.
//! Fixtures: the two facets are read from the meshes of our own
//! `testdata/models/bar_cross_holes.step` and `hole_on_pocket_wall.step`;
//! `slice_shadow_sliver/wedge_hole.step` is the invented block of the issue
//! (sloped top, one vertical through hole). Provenance: our own fixtures
//! and tests.
//!
//! Gate map (#4732): covers camcraft_geometry::geometry::slice
//! (shadow_above, material_overhead).

#![cfg(not(target_arch = "wasm32"))]

use std::path::Path;

use camcraft_geometry::geometry::slice;
use camcraft_geometry::geometry::{Point3, Triangle};
use camcraft_geometry::step;

fn tri(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> Triangle {
    let p = |v: [f64; 3]| Point3::new(v[0], v[1], v[2]);
    Triangle::new(p(a), p(b), p(c))
}

/// The invented block of the issue, beside this file: the benches that
/// walk `testdata/models` pin a row for each STEP file there.
const WEDGE: &str = "tests/slice_shadow_sliver/wedge_hole.step";
const BAR: &str = "../../testdata/models/bar_cross_holes.step";
const POCKET_WALL: &str = "../../testdata/models/hole_on_pocket_wall.step";

fn facets(file: &str) -> Vec<Triangle> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(file);
    let mesh = step::parse_open(&std::fs::read(&path).expect("fixture"), 30_000_000, 0.005).expect("imports");
    mesh.mesh.facets.to_vec()
}

/// The first height of `lo..=hi` in `step` mm steps at which the model
/// does not section, with the refusal.
fn first_refusal(f: &[Triangle], lo: f64, hi: f64, step: f64) -> Option<String> {
    let n = ((hi - lo) / step).round() as usize;
    (0..=n).find_map(|i| {
        let z = lo + i as f64 * step;
        // The top and the bottom of a model have no section; only the shadow is read there.
        let r = if i == 0 || i == n { slice::shadow_above(f, z).map(|_| ()) } else { slice::material_overhead(f, z).map(|_| ()) };
        r.err().map(|e| format!("Z {z:.3}: {e}"))
    })
}

/// The facet of the issue: on a vertical hole wall of `bar_cross_holes.step`,
/// with normal z / |n| about -4e-7. Its shadow over Z-20 is 4e-8 mm^2.
#[test]
fn an_almost_vertical_wall_facet_casts_a_shadow_that_is_not_refused() {
    let t = tri(
        [20.32158941844944, 2.479229768686505, -22.24053433310923],
        [20.321611483613907, 2.4792269064383077, -19.604231206259445],
        [20.072380582948107, 2.4989519905776683, -19.60356841194317],
    );
    let shadow = slice::shadow_above(&[t], -20.0).expect("shadow_above refused one facet");
    assert!(shadow.area() < 1e-6, "a sliver, not a face: {} mm^2", shadow.area());
}

/// A facet of `hole_on_pocket_wall.step` with one vertex 1.3e-5 mm above
/// the plane (Z4.25 plus the 1e-6 probe): the clip leaves two points less
/// than a grid unit apart beside that vertex.
#[test]
fn a_facet_with_a_vertex_just_over_the_plane_is_not_refused() {
    let t = tri(
        [67.52593754118472, -1.6967660268525193, 4.103545096021948],
        [67.46819781576039, -1.6093407656179037, 4.324352709190673],
        [67.63219835513111, -1.8421496601949128, 4.2500142889803385],
    );
    let shadow = slice::shadow_above(&[t], 4.25).expect("shadow_above refused one facet");
    assert!(shadow.area() < 1e-2, "{} mm^2", shadow.area());
}

/// A plain down-facing facet keeps its exact shadow: the part of the
/// triangle over the plane, here the whole 3 x 4 right triangle.
#[test]
fn a_plain_overhang_facet_keeps_its_shadow() {
    let t = tri([0.0, 0.0, 5.0], [0.0, 4.0, 5.0], [3.0, 0.0, 6.0]);
    let whole = slice::shadow_above(&[t], 1.0).expect("shadow");
    assert!((whole.area() - 6.0).abs() < 1e-9, "{}", whole.area());
    // Over Z5.5 only the half-size tip stands: a quarter of the area.
    let tip = slice::shadow_above(&[t], 5.5 - 1e-6).expect("shadow");
    assert!((tip.area() - 1.5).abs() < 1e-5, "{}", tip.area());
}

/// The heights the issue names, on the whole models.
#[test]
fn the_reported_heights_section() {
    for (name, z) in [(WEDGE, 10.0), (BAR, -20.0), (POCKET_WALL, 4.25)] {
        let f = facets(name);
        if let Err(e) = slice::material_overhead(&f, z) {
            panic!("{name} at Z {z}: {e}");
        }
    }
}

/// Done-when of the issue: the block sections at each height from Z0 to
/// Z20 in 0.01 mm steps (94 of them refused before the fix).
#[test]
fn the_wedge_block_sections_at_each_hundredth() {
    let f = facets(WEDGE);
    assert_eq!(first_refusal(&f, 0.0, 20.0, 0.01), None);
}

/// The same sweep over the two public fixtures, over their full height.
#[test]
#[ignore = "heavy lane: 0.01 mm section sweeps over two STEP fixtures (about 10 000 sections); release"]
fn the_public_fixtures_section_at_each_hundredth() {
    for name in [BAR, POCKET_WALL] {
        let f = facets(name);
        let (lo, hi) = f.iter().flat_map(|t| [t.a.z, t.b.z, t.c.z]).fold((f64::MAX, f64::MIN), |(lo, hi), z| (lo.min(z), hi.max(z)));
        assert_eq!(first_refusal(&f, lo, hi, 0.01), None, "{name}");
    }
}
