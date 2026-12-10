//! Degenerate-input and seeded fuzz pins of the multi-axis Deburr kernel (#3568):
//! a zero-length edge, duplicate points and facets, parallel faces and
//! perturbed meshes give a clean result or a clean error, never a panic.
use super::{params, run};
use crate::cl::Toolpath;
use crate::geometry::{cube, Point3, Triangle};
use crate::machining2d::GenError;
use crate::multiaxis::avoid::Shank;
use crate::multiaxis::DeburrAxisMode;

fn brick() -> Vec<Triangle> {
    cube(Point3::ZERO, Point3::new(40.0, 40.0, 10.0)).facets.to_vec()
}

/// Run both modes, with and without a shank. Each result must be a
/// clean error or a path whose every point and axis is finite.
fn survives(facets: &[Triangle]) {
    for mode in [DeburrAxisMode::Axis5, DeburrAxisMode::Axis4] {
        for shank in [None, Some(Shank { flute_len: 8.0, shank_r: 3.0, shank_len: 10.0, holder_r: 8.0, holder_len: 20.0 })] {
            let mut p = params(mode, 45.0);
            p.base.top_z = 10.0;
            p.base.bottom_z = 0.5;
            p.base.clearance_z = 40.0;
            p.shank = shank;
            check(run(facets, &p));
        }
    }
}

fn check(got: Result<Toolpath, GenError>) {
    let Ok(path) = got else { return };
    for m in &path.moves {
        assert!(m.to.is_finite(), "a non-finite point: {:?}", m.to);
        if let Some(a) = m.axis {
            assert!(a.iter().all(|v| v.is_finite()), "a non-finite axis: {a:?}");
            let len = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
            assert!((len - 1.0).abs() < 1e-6, "the axis is not a unit vector: {a:?}");
        }
    }
}

#[test]
fn a_zero_length_edge_and_a_zero_area_facet_do_not_panic() {
    let mut f = brick();
    let p = Point3::new(40.0, 40.0, 10.0);
    f.push(Triangle { a: p, b: p, c: Point3::new(40.0, 0.0, 10.0) });
    f.push(Triangle { a: p, b: p, c: p });
    survives(&f);
}

#[test]
fn duplicate_points_and_duplicate_facets_do_not_panic() {
    let mut f = brick();
    let copy = f.clone();
    f.extend(copy);
    survives(&f);
}

#[test]
fn parallel_faces_and_a_zero_thickness_sheet_do_not_panic() {
    // Coplanar facets on the top face, and a sheet with two faces of
    // opposite normals at the same height (a dihedral of 360 deg).
    let mut f = brick();
    let (a, b, c) = (Point3::new(5.0, 5.0, 10.0), Point3::new(15.0, 5.0, 10.0), Point3::new(5.0, 15.0, 10.0));
    f.push(Triangle { a, b, c });
    f.push(Triangle { a, b: c, c: b });
    survives(&f);
    let (a, b, c, d) = (
        Point3::new(0.0, 0.0, 5.0),
        Point3::new(20.0, 0.0, 5.0),
        Point3::new(20.0, 20.0, 5.0),
        Point3::new(0.0, 20.0, 5.0),
    );
    survives(&[
        Triangle { a, b, c },
        Triangle { a, b: c, c: d },
        Triangle { a, b: c, c: b },
        Triangle { a, b: d, c },
    ]);
}

#[test]
fn non_finite_and_empty_input_is_refused_cleanly() {
    let mut f = brick();
    f[0].a.x = f64::NAN;
    let mut p = params(DeburrAxisMode::Axis5, 45.0);
    p.base.top_z = 10.0;
    assert!(run(&f, &p).is_err(), "a NaN vertex must be refused");
    f[0].a.x = f64::INFINITY;
    assert!(run(&f, &p).is_err(), "an infinite vertex must be refused");
    check(run(&[], &p));
}

/// A small linear congruential generator: deterministic, no new crate.
struct Lcg(u64);

impl Lcg {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[test]
fn seeded_perturbed_meshes_do_not_panic() {
    let mut rng = Lcg(3568);
    for round in 0..12 {
        let mut f = brick();
        for t in &mut f {
            for v in [&mut t.a, &mut t.b, &mut t.c] {
                // Some rounds snap a vertex onto its neighbour: zero-length edges.
                if round % 3 == 0 && rng.unit() < 0.2 {
                    *v = Point3::new(v.x.round(), v.y.round(), v.z.round());
                } else {
                    v.x += (rng.unit() - 0.5) * 0.5;
                    v.y += (rng.unit() - 0.5) * 0.5;
                    v.z += (rng.unit() - 0.5) * 0.5;
                }
            }
        }
        if round % 4 == 1 {
            let n = f.len();
            f.swap(0, n - 1);
            let dup = f[2];
            f.push(dup);
        }
        survives(&f);
    }
}
