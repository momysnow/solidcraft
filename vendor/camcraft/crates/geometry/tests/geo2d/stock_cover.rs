//! Conservative stock covers follow the convex-hull contract and our original fixtures.
//! Gate map: covers camcraft_geometry::geometry::stock_cover, camcraft_geometry::geo2d.

use camcraft_geometry::geo2d::Point2;
use camcraft_geometry::geometry::{Point3, Triangle, cube, stock_cover};

#[test]
fn cover_contains_every_vertex_including_subgrid_thin_flange() {
    let column = cube(Point3::new(-1.0, -1.0, 0.0), Point3::new(1.0, 1.0, 16.0));
    let flange = cube(
        Point3::new(-130.0000004, -129.9999996, 7.0),
        Point3::new(129.9999996, 130.0000004, 7.1),
    );
    let facets: Vec<_> = column
        .facets
        .iter()
        .chain(flange.facets.iter())
        .copied()
        .collect();
    let cover = stock_cover::footprint(Some(&facets), &[], Some(0.0), |f| f.to_vec())
        .expect("complete cover");
    for point in facets.iter().flat_map(|f| [f.a, f.b, f.c]) {
        assert!(
            cover.contains(Point2::new(point.x, point.y)),
            "vertex outside cover: {point:?}"
        );
    }
}

#[test]
fn invalid_or_unrepresentable_chosen_stock_fails_closed() {
    let valid = cube(Point3::new(-1.0, -1.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .facets
        .to_vec();
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for axis in 0..3 {
            let mut bad = valid.clone();
            match axis {
                0 => bad[0].a.x = value,
                1 => bad[0].a.y = value,
                _ => bad[0].a.z = value,
            }
            assert!(
                stock_cover::footprint(Some(&bad), &valid, Some(0.0), |f| f.to_vec()).is_none()
            );
        }
    }
    let beyond_grid = cube(
        Point3::new(1.0e12, 0.0, 0.0),
        Point3::new(1.0e12 + 1.0, 1.0, 1.0),
    )
    .facets
    .to_vec();
    assert!(
        stock_cover::footprint(Some(&beyond_grid), &valid, Some(0.0), |f| f.to_vec()).is_none()
    );
    let pad_crosses_limit = cube(
        Point3::new(1.0e12 - 1.0, 0.0, 0.0),
        Point3::new(1.0e12 - 0.001, 1.0, 1.0),
    )
    .facets
    .to_vec();
    assert!(
        stock_cover::footprint(Some(&pad_crosses_limit), &valid, Some(0.0), |f| f.to_vec())
            .is_none()
    );
    assert!(stock_cover::footprint(Some(&[]), &valid, Some(0.0), |f| f.to_vec()).is_none());
    let point = Point3::new(1.0, 2.0, 3.0);
    assert!(
        stock_cover::footprint(
            Some(&[Triangle::new(point, point, point)]),
            &valid,
            Some(0.0),
            |f| f.to_vec()
        )
        .is_none()
    );
}

#[test]
fn stock_is_transformed_and_invalid_transform_fails_closed() {
    let stock = cube(Point3::new(-1.0, -1.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .facets
        .to_vec();
    let transformed = cube(Point3::new(9.0, 19.0, 0.0), Point3::new(11.0, 21.0, 1.0))
        .facets
        .to_vec();
    let cover = stock_cover::footprint(Some(&stock), &[], Some(0.0), |_| transformed.clone())
        .expect("transformed cover");
    assert!(cover.contains(Point2::new(10.0, 20.0)));
    assert!(!cover.contains(Point2::new(0.0, 0.0)));
    let mut bad = transformed;
    bad[0].a.z = f64::NAN;
    assert!(stock_cover::footprint(Some(&stock), &[], Some(0.0), |_| bad).is_none());
}

#[test]
fn declared_stock_source_uses_material_without_applying_stock_transform() {
    let material = cube(Point3::new(-1.0, -1.0, 0.0), Point3::new(1.0, 1.0, 1.0))
        .facets
        .to_vec();
    let cover = stock_cover::footprint(None, &material, Some(0.0), |_| {
        panic!("no stock to transform")
    })
    .expect("material cover");
    assert!(cover.contains(Point2::new(0.0, 0.0)));
    let mut invalid = material;
    invalid[0].a.z = f64::NAN;
    assert!(
        stock_cover::footprint(None, &invalid, Some(0.0), |_| panic!(
            "no stock to transform"
        ))
        .is_none()
    );
}

#[test]
fn missing_or_invalid_mesh_allowance_cannot_prove_air_clearance() {
    let material = cube(Point3::new(-1.0, -1.0, 0.0), Point3::new(1.0, 1.0, 1.0));
    for allowance in [
        None,
        Some(-0.1),
        Some(f64::NAN),
        Some(f64::INFINITY),
        Some(1.0e12),
    ] {
        assert!(
            stock_cover::footprint(None, &material.facets, allowance, |_| {
                panic!("material is already local")
            })
            .is_none()
        );
    }
}

#[test]
fn cylinder_cover_contains_true_rim_between_mesh_chords_in_rotated_frame() {
    use camcraft_geometry::geometry::stock::{StockShape, stock_mesh};
    let shape = StockShape::Cylinder {
        diameter: 300.0,
        height: 20.0,
    };
    let facets = stock_mesh(&shape).expect("cylinder mesh");
    let allowance = stock_cover::mesh_chord_error(&shape).expect("analytic chord error");
    assert!(allowance > 0.72 && allowance < 0.73);
    fn local(p: Point3) -> Point3 {
        let (sx, cx) = 0.7_f64.sin_cos();
        let (sz, cz) = 0.3_f64.sin_cos();
        let y = cx * p.y - sx * p.z;
        Point3::new(
            cz * p.x - sz * y + 41.0,
            sz * p.x + cz * y - 27.0,
            sx * p.y + cx * p.z + 13.0,
        )
    }
    let cover = stock_cover::footprint(Some(&facets), &[], Some(allowance), |f| {
        f.iter()
            .map(|t| Triangle::new(local(t.a), local(t.b), local(t.c)))
            .collect()
    })
    .expect("conservative rotated cover");
    for z in [0.0, 20.0] {
        for i in 0..512 {
            let angle = f64::from(i) * std::f64::consts::TAU / 512.0;
            let p = local(Point3::new(150.0 * angle.cos(), 150.0 * angle.sin(), z));
            assert!(
                cover.contains(Point2::new(p.x, p.y)),
                "true stock rim outside cover: {p:?}"
            );
        }
    }
}
