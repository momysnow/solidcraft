//! Gate map (#1840): covers camcraft_motion::finishing3d::chord_budget (#4627).
//!
//! The chord tolerance split: a stated value is the fit budget read
//! exactly (the 2D tolerance's grammar); absent rides the cusp height's
//! quarter split, byte for byte. These pins hold the derivation and the
//! byte-identical default at the auto boundary.

use camcraft_motion::cl::Toolpath;
use camcraft_motion::finishing3d::{
    chord_budget, contour, flat, parallel, project, radial, Finish3DParams, FinishPattern, GapLink,
};
use camcraft_motion::geometry::{Point3, Triangle};

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn params(chord_tolerance: Option<f64>) -> Finish3DParams {
    Finish3DParams {
        pattern: FinishPattern::Parallel,
        stepover: None,
        tool_diameter: 6.0,
        tolerance: 0.05,
        chord_tolerance,
        clearance_z: 20.0,
        retract_z: None,
        gap_link: GapLink::Jump,
        top_z: 9.66,
        bottom_z: 7.0,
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

#[test]
fn an_unstated_chord_rides_a_quarter_of_the_cusp_height() {
    assert_eq!(chord_budget(&params(None)), 0.05 * 0.25);
}

#[test]
fn a_stated_chord_is_read_exactly_as_stated() {
    assert_eq!(chord_budget(&params(Some(0.003))), 0.003);
}

#[test]
fn a_garbage_stated_chord_falls_back_to_the_derived_quarter() {
    // `validate` refuses these by name first; this is the belt.
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert_eq!(chord_budget(&params(Some(bad))), 0.05 * 0.25);
    }
}

#[test]
fn a_stated_coarse_chord_is_capped_at_the_quarter_cusp_envelope() {
    // The cap lives INSIDE `chord_budget` (#5073): no caller can read
    // a stated chord coarser than the quarter-cusp envelope the ring
    // fits and the shadow march have always taken. A stated FINER
    // chord still takes effect (`a_stated_chord_is_read_exactly_as_stated`).
    for coarse in [0.04, 0.4, 10.0] {
        assert_eq!(chord_budget(&params(Some(coarse))), 0.05 * 0.25, "chord {coarse}");
    }
}

/// The convex-ridge prism (the overhang suite's lug section): fine
/// enough along the ridge that the fit, not the scan, sets the move
/// count.
fn ridge_facets() -> Vec<Triangle> {
    let r_cyl = 9.66;
    let n = 35usize;
    let mut ridge = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let th = std::f64::consts::PI * (i as f64) / (n as f64);
        ridge.push((r_cyl * th.cos(), r_cyl * th.sin()));
    }
    let mut tris = Vec::new();
    // Base slab and the ridge prism, extruded across y -1.6..1.6.
    let base: Vec<(f64, f64)> =
        vec![(-32.36, -4.0), (32.36, -4.0), (32.36, 0.0), (-32.36, 0.0)];
    for poly in [base, ridge] {
        let (y0, y1) = (-1.6, 1.6);
        let m = poly.len();
        for i in 1..(m - 1) {
            let (x0, z0) = poly[0];
            let (xa, za) = poly[i];
            let (xb, zb) = poly[i + 1];
            tris.push(Triangle::new(p3(x0, y0, z0), p3(xa, y0, za), p3(xb, y0, zb)));
            tris.push(Triangle::new(p3(x0, y1, z0), p3(xb, y1, zb), p3(xa, y1, za)));
        }
        for i in 0..m {
            let (ax, az) = poly[i];
            let (bx, bz) = poly[(i + 1) % m];
            tris.push(Triangle::new(p3(ax, y0, az), p3(ax, y1, az), p3(bx, y1, bz)));
            tris.push(Triangle::new(p3(ax, y0, az), p3(bx, y1, bz), p3(bx, y0, bz)));
        }
    }
    tris
}

#[test]
fn auto_and_a_stated_quarter_emit_the_same_moves() {
    // The byte-identical default: stating today's derived quarter is
    // the same program, move for move - the file that steps to the
    // stated form carries no new moves.
    let facets = ridge_facets();
    let auto = parallel(&facets, &params(None)).expect("auto generates");
    let stated = parallel(&facets, &params(Some(0.05 * 0.25)))
        .expect("the stated quarter generates");
    assert_eq!(auto, stated, "the stated quarter must not move a single emitted move");
}

#[test]
fn a_stated_finer_chord_adds_fit_points() {
    // The 2D tolerance's grammar: a smaller chord budget cuts the
    // same lines to more points. (The envelope verdict is the app
    // suite's pin, `chord_tolerance.rs`.)
    let facets = ridge_facets();
    let auto = parallel(&facets, &params(None)).expect("auto generates");
    let fine = parallel(&facets, &params(Some(0.002))).expect("the fine chord generates");
    assert!(
        fine.moves.len() > auto.moves.len(),
        "a finer fit budget must add moves: auto {}, fine {}",
        auto.moves.len(),
        fine.moves.len()
    );
}

fn shadow_params(chord_tolerance: Option<f64>, pattern: FinishPattern) -> Finish3DParams {
    let mut p = params(chord_tolerance);
    p.pattern = pattern;
    p.stepover = Some(1.5);
    p
}

fn shadow_run(facets: &[Triangle], p: &Finish3DParams) -> Toolpath {
    match p.pattern {
        FinishPattern::Contour => contour(facets, p).expect("contour generates"),
        FinishPattern::Project => project(facets, p).expect("project generates"),
        FinishPattern::Flat => flat(facets, p).expect("flat generates"),
        other => panic!("not a shadow pattern: {other:?}"),
    }
}

#[test]
fn shadow_march_reads_the_resolved_chord_budget() {
    // Contour, Project and Flat share the shadow march. Auto is still the
    // old quarter move for move; a stated finer chord reaches the march;
    // a coarse chord is capped at the quarter-cusp envelope.
    let facets = ridge_facets();
    for pattern in [FinishPattern::Contour, FinishPattern::Project, FinishPattern::Flat] {
        let auto = shadow_run(&facets, &shadow_params(None, pattern));
        assert!(!auto.moves.is_empty(), "{pattern:?}: fixture must cut");
        let quarter = shadow_run(&facets, &shadow_params(Some(0.0125), pattern));
        assert_eq!(auto.moves, quarter.moves, "{pattern:?}: stated quarter must not move a single emitted move");
        let coarse = shadow_run(&facets, &shadow_params(Some(10.0), pattern));
        assert_eq!(auto.moves, coarse.moves, "{pattern:?}: a coarse chord cannot bypass the envelope");
        let fine = shadow_run(&facets, &shadow_params(Some(0.002), pattern));
        assert!(
            fine.moves.len() >= auto.moves.len(),
            "{pattern:?}: a fine chord must not drop moves: auto {}, fine {}",
            auto.moves.len(),
            fine.moves.len()
        );
    }
}

#[test]
fn a_stated_finer_chord_reaches_the_shadow_march() {
    // The contour's curved shadow loops gain fit points from the stated
    // finer budget - proof that the field reaches Contour, not just the
    // raster and the rings.
    let facets = ridge_facets();
    let auto = shadow_run(&facets, &shadow_params(None, FinishPattern::Contour));
    let fine = shadow_run(&facets, &shadow_params(Some(0.002), FinishPattern::Contour));
    assert!(
        fine.moves.len() > auto.moves.len(),
        "a fine chord must add shadow fit points: auto {}, fine {}",
        auto.moves.len(),
        fine.moves.len()
    );
}

/// The march callers that once read the stated chord UNCAPPED (#5073,
/// review F1): the polar family (radial, spiral, morph spiral), the
/// flow pass, morph and the drape. The cap now lives inside
/// `chord_budget`, so a stated coarse chord rides the quarter-cusp
/// envelope: the emitted moves are the Auto moves, and with them the
/// worst ball penetration the reviewer measured on this fixture
/// (radial 0.01454, flow 0.01285 - the uncapped stated chord 0.4 let
/// the fit shortcuts stack on the tessellation sag to 0.01907).
#[test]
fn a_stated_coarse_chord_cannot_bypass_the_envelope_on_the_march_callers() {
    // The two callers the reviewer measured: the polar family's radial
    // and the flow pass. (Spiral, morph spiral, morph and the drape
    // share these callers' march and the same `chord_budget`.)
    fn case(
        name: &str,
        facets: &[Triangle],
        run: impl Fn(&[Triangle], &Finish3DParams) -> Result<Toolpath, camcraft_motion::machining2d::GenError>,
    ) {
        let auto = run(facets, &params(None)).expect("auto generates");
        assert!(!auto.moves.is_empty(), "{name}: fixture must cut");
        for coarse in [0.4, 10.0] {
            let stated = run(facets, &params(Some(coarse))).expect("the stated chord generates");
            assert_eq!(
                auto.moves, stated.moves,
                "{name}: chord {coarse} bypassed the quarter-cusp envelope and moved the program"
            );
        }
        let fine = run(facets, &params(Some(0.002))).expect("the fine chord generates");
        assert!(
            fine.moves.len() >= auto.moves.len(),
            "{name}: a fine chord must not drop moves: auto {}, fine {}",
            auto.moves.len(),
            fine.moves.len()
        );
    }
    let facets = ridge_facets();
    // Flow rides the same `build_field` door the operation runs
    // (`multiaxis::flow3d`), not the bare march.
    case("radial", &facets, radial);
    case("flow", &facets, camcraft_motion::multiaxis::flow3d);
}
