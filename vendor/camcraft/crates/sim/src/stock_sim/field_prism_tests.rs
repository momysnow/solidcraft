//! Pins for the analytic prism stock (#4047): its distance is the shell's
//! own exact distance, a turn moves it with the shell, and a shell that
//! is not a prism is refused by name.
//! Provenance: synthetic stock meshes; the brute-force reference is the
//! codebase's exact point-triangle distance (`gouge::dist_pt_tri`).

use super::super::carry::LatticeTurn;
use super::super::gouge::dist_pt_tri;
use super::*;
use crate::stock::{stock_mesh, StockShape};

fn round(diameter: f64, height: f64) -> Vec<Triangle> {
    stock_mesh(&StockShape::Cylinder { diameter, height }).expect("the cylinder meshes")
}

/// Points on a lattice through, around and far from a 10 x 5 round.
fn probes() -> impl Iterator<Item = Point3> {
    let s = |k: i32| f64::from(k) * 0.73 + 0.011;
    (-10..=10).flat_map(move |i| (-10..=10).flat_map(move |j| (-4..=11).map(move |k| Point3::new(s(i), s(j), s(k)))))
}

#[test]
fn the_prism_distance_is_the_shells_exact_distance() {
    let shell = round(10.0, 5.0);
    let prism = AnalyticPrism::of_shell(&shell).expect("a cylinder is a prism");
    assert_eq!(prism.ring.len(), 32, "the hull is the 32-gon, not the cap centres");
    for p in probes() {
        let truth = shell.iter().map(|t| dist_pt_tri(p, t)).fold(f64::INFINITY, f64::min);
        let got = prism.distance(p);
        assert!((got - truth).abs() <= 1e-9, "at {p:?}: prism {got}, shell {truth}");
    }
}

#[test]
fn a_turned_prism_is_the_turned_shells_prism() {
    // A quarter turn with a mirror: new x = -old z, new y = old x, new z = old y.
    let map = |q: Point3| Point3::new(-q.z, q.x, q.y);
    let shell = round(10.0, 5.0);
    let moved: Vec<Triangle> = shell.iter().map(|t| Triangle::new(map(t.a), map(t.b), map(t.c))).collect();
    let turned = AnalyticPrism::of_shell(&shell).expect("prism").mapped(map);
    assert_eq!(Some(&turned), AnalyticPrism::of_shell(&moved).as_ref());
    for p in probes() {
        let truth = moved.iter().map(|t| dist_pt_tri(p, t)).fold(f64::INFINITY, f64::min);
        assert!((turned.distance(p) - truth).abs() <= 1e-9, "at {p:?}");
    }
}

#[test]
fn a_shell_that_is_no_prism_is_refused_by_name() {
    let (o, x, y, z) = (Point3::ZERO, Point3::new(1.0, 0.0, 0.0), Point3::new(0.0, 1.0, 0.0), Point3::new(0.0, 0.0, 1.0));
    let tet = vec![Triangle::new(o, y, x), Triangle::new(o, x, z), Triangle::new(o, z, y), Triangle::new(x, y, z)];
    assert!(AnalyticPrism::of_shell(&tet).is_none());
    let Err(e) = SdfField::from_prism(&tet, 0.25, 4) else { panic!("a tetrahedron is no prism") };
    assert!(e.to_string().contains("not a straight prism"), "{e}");
}

/// The field bake (`SdfField::turned`) moves the prism with the shell: a
/// Z flip puts the round below Z0, and the baked field must read the
/// moved round, not the old one (#4817 review). The two turns are a
/// plain flip and a flip with an X/Y swap.
#[test]
fn a_turned_prism_field_reads_the_turned_stock() {
    let flips = [
        [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]],
        [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
    ];
    let shell = round(10.0, 5.0);
    let f = SdfField::from_prism(&shell, 0.25, 4).expect("field");
    for r in flips {
        let turn = LatticeTurn::from_matrix(r, [0.0; 3]).expect("a rigid flip");
        assert!(turn.flips());
        let moved: Vec<Triangle> =
            shell.iter().map(|t| Triangle::new(turn.apply(t.a), turn.apply(t.b), turn.apply(t.c))).collect();
        let (g, shift) = f.turned(&turn);
        assert_eq!(shift, Point3::ZERO);
        let want = SdfField::from_prism(&moved, 0.25, 4).expect("the moved round is a prism");
        assert_eq!(g.analytic, want.analytic, "the baked prism is the moved shell's prism");
        let mut inside = 0;
        for p in probes().map(|q| turn.apply(q)) {
            let (got, truth) = (g.distance(p), want.distance(p));
            assert_eq!(got.to_bits(), truth.to_bits(), "at {p:?}: baked {got}, moved {truth}");
            inside += usize::from(got < 0.0 && got > -g.cap());
        }
        assert!(inside > 0, "the probes reach the band inside the moved round");
    }
}

/// `from_prism` runs the shell validation before it reads the prism: a
/// bad cell, a zero band and an open shell are refused by name.
#[test]
fn the_prism_field_validates_its_shell() {
    let shell = round(10.0, 5.0);
    for (cell, band, want) in [(0.0, 4, "cell size"), (f64::NAN, 4, "cell size"), (0.25, 0, "band")] {
        let Err(e) = SdfField::from_prism(&shell, cell, band) else { panic!("cell {cell} band {band} must refuse") };
        assert!(e.to_string().contains(want), "{e}");
    }
    let open = &shell[1..];
    assert!(AnalyticPrism::of_shell(open).is_some(), "the vertices alone still read as a prism");
    assert!(SdfField::from_prism(open, 0.25, 4).is_err(), "an open shell is refused");
}

/// A convex barrel: equal squares at Z0 and Z2, and a wider square at Z1.
/// Its end rings match, so only the two-plane guard refuses it.
fn barrel() -> Vec<Triangle> {
    let ring = |h: f64, z: f64| [[-h, -h], [h, -h], [h, h], [-h, h]].map(|[x, y]| Point3::new(x, y, z));
    let (lo, mid, hi) = (ring(1.0, 0.0), ring(2.0, 1.0), ring(1.0, 2.0));
    let mut tris = vec![[lo[0], lo[1], lo[2]], [lo[0], lo[2], lo[3]], [hi[0], hi[1], hi[2]], [hi[0], hi[2], hi[3]]];
    for k in 0..4 {
        let j = (k + 1) % 4;
        tris.extend([[lo[k], lo[j], mid[j]], [lo[k], mid[j], mid[k]], [mid[k], mid[j], hi[j]], [mid[k], hi[j], hi[k]]]);
    }
    let centre = Point3::new(0.0, 0.0, 1.0);
    tris.into_iter()
        .map(|[a, b, c]| {
            let out = (b - a).cross(c - a).dot(a - centre) > 0.0;
            if out { Triangle::new(a, b, c) } else { Triangle::new(a, c, b) }
        })
        .collect()
}

#[test]
fn a_shell_with_a_middle_vertex_plane_is_refused() {
    let shell = barrel();
    assert!(AnalyticPrism::of_shell(&shell).is_none(), "the Z1 ring is not on an end plane");
    let Err(e) = SdfField::from_prism(&shell, 0.25, 4) else { panic!("a barrel is no prism") };
    assert!(e.to_string().contains("not a straight prism"), "{e}");
}

#[test]
fn the_prism_field_reads_material_inside_and_air_outside() {
    let f = SdfField::from_prism(&round(10.0, 5.0), 0.25, 4).expect("field");
    assert_eq!(f.brick_count(), 0, "a closed form stores no brick");
    // Deep inside: clamped to the band, negative. On the rim: zero-ish.
    assert_eq!(f.distance(Point3::new(0.1, 0.1, 2.5)), -f.cap());
    let near = f.distance(Point3::new(0.1, 0.1, 4.9));
    assert!(near < 0.0 && near > -0.3, "{near}");
    let above = f.distance(Point3::new(0.1, 0.1, 5.2));
    assert!(above > 0.0 && above < 0.3, "{above}");
    assert_eq!(f.distance(Point3::new(9.0, 0.1, 2.5)), f.cap());
}
