//! #5618: a requested waterline ramp must not fall back to a stock-cutting plunge.
//! Gate map: covers camcraft_motion::finishing3d (center_cut, rings).
//! Provenance: an original tessellated half-cylinder based on the issue's public synthetic dimensions.

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::finishing3d::{
    Finish3DParams, FinishPattern, GapLink, center_cut_guard, center_cut_guard_shaped, parallel,
};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::plunge_law::Solid;

fn ridge() -> Vec<Triangle> {
    let mut triangles = Vec::new();
    for i in 0..50 {
        let point = |j: usize, y: f64| {
            let angle = std::f64::consts::PI * j as f64 / 50.0;
            Point3::new(20.0 * angle.cos(), y, 20.0 + 20.0 * angle.sin())
        };
        let (a, b, c, d) = (
            point(i, -20.0),
            point(i, 20.0),
            point(i + 1, 20.0),
            point(i + 1, -20.0),
        );
        triangles.extend([Triangle::new(a, b, c), Triangle::new(a, c, d)]);
    }
    triangles
}

fn params() -> Finish3DParams {
    Finish3DParams {
        pattern: FinishPattern::Parallel,
        stepover: Some(0.5),
        tool_diameter: 12.0,
        tolerance: 0.05,
        chord_tolerance: None,
        clearance_z: 60.0,
        retract_z: Some(45.0),
        top_z: 41.0,
        bottom_z: 21.0,
        feed: 2000.0,
        plunge_feed: 600.0,
        climb: true,
        ramp: true,
        entry_ramp: true,
        min_step: None,
        ramp_angle: 15.0,
        steep_stepover: None,
        pencil_reference: None,
        gap_link: GapLink::Straight,
        waterlines: true,
    }
}

/// The original stock is the same half-cylinder with radius 22.5.
/// At a vertical entry, stock above the ball's lower surface inside
/// radius D/4 means the axial descent cuts the core of the ball.
fn core_cutting_plunges(path: &Toolpath) -> usize {
    path.moves
        .iter()
        .filter(|m| {
            if m.kind == MoveKind::Rapid
                || m.to.z >= m.from.z - 1e-8
                || (m.to.x - m.from.x).hypot(m.to.y - m.from.y) > 1e-8
            {
                return false;
            }
            [-3.0_f64, 0.0, 3.0].into_iter().any(|dx| {
                let x = m.to.x + dx;
                if m.to.y.abs() > 20.0 + 1e-8 || x.abs() >= 22.5 {
                    return false;
                }
                let stock_z = 20.0 + (22.5_f64.powi(2) - x * x).sqrt();
                let ball_z = m.to.z + 6.0 - (36.0 - dx * dx).sqrt();
                stock_z > ball_z + 0.05
            })
        })
        .count()
}

#[test]
fn requested_waterline_ramp_never_silently_becomes_a_stock_core_plunge() {
    let facets = ridge();
    let p = params();
    // The application treats centre-cutting tools as unrestricted stock.
    // This exercises the actual generator and the public generation guard.
    let result = center_cut_guard_shaped(
        "3D Finish",
        true,
        &Solid {
            top: f64::INFINITY,
            footprint: None,
        },
        true,
        &p,
        |q| parallel(&facets, q),
    );
    match result {
        Ok(path) => {
            let refused = path
                .notes
                .iter()
                .filter(|n| n.contains("ramp entry") && n.contains("refused"))
                .count();
            let unsafe_entries = core_cutting_plunges(&path);
            eprintln!(
                "ridge: {} moves, {refused} refused ramp notes, {unsafe_entries} stock-core plunges",
                path.moves.len()
            );
            assert_eq!(
                unsafe_entries, 0,
                "a requested ramp fell back to an axial feed through stock over the ball core; notes={:?}",
                path.notes
            );
        }
        Err(error) => {
            let message = error.to_string();
            assert!(
                message.contains("ramp entry") && message.contains("refused"),
                "entry must be refused by name: {message}"
            );
        }
    }
}

#[test]
fn ordinary_centre_cutting_finish_without_requested_entry_ramp_is_unchanged() {
    let facets = ridge();
    let mut p = params();
    p.entry_ramp = false;
    let direct = parallel(&facets, &p).expect("ordinary finish");
    let guarded = center_cut_guard_shaped(
        "3D Finish",
        true,
        &Solid {
            top: f64::INFINITY,
            footprint: None,
        },
        true,
        &p,
        |q| parallel(&facets, q),
    )
    .expect("ordinary centre-cutting finish");
    assert_eq!(guarded, direct);
}

#[test]
fn public_finish_guard_blocks_refused_requested_waterline_ramp() {
    let facets = ridge();
    let p = params();
    let error = center_cut_guard(
        true,
        &Solid {
            top: f64::INFINITY,
            footprint: None,
        },
        &p,
        |q| parallel(&facets, q),
    )
    .expect_err("a refused requested entry must not be postable");
    let message = error.to_string();
    assert!(
        message.contains("ramp entry") && message.contains("refused"),
        "named refusal: {message}"
    );
}

#[test]
fn requested_entry_ramp_on_a_gentle_face_remains_available() {
    let points = [
        Point3::new(-10.0, -10.0, 20.0),
        Point3::new(10.0, -10.0, 20.0),
        Point3::new(10.0, 10.0, 20.0),
        Point3::new(-10.0, 10.0, 20.0),
    ];
    let facets = [
        Triangle::new(points[0], points[1], points[2]),
        Triangle::new(points[0], points[2], points[3]),
    ];
    let mut p = params();
    p.top_z = 20.0;
    p.bottom_z = 20.0;
    let direct = parallel(&facets, &p).expect("gentle face");
    assert!(!direct.moves.is_empty(), "positive fixture cuts the face");
    assert!(
        !direct
            .notes
            .iter()
            .any(|n| n.contains("ramp entry") && n.contains("refused")),
        "{:?}",
        direct.notes
    );
    let guarded = center_cut_guard(
        true,
        &Solid {
            top: f64::INFINITY,
            footprint: None,
        },
        &p,
        |q| parallel(&facets, q),
    )
    .expect("successful requested entry");
    assert_eq!(guarded, direct, "successful entries stay byte-identical");
}

#[test]
fn a_refused_ramp_on_the_forced_retry_of_a_non_centre_cutting_tool_is_refused_by_name() {
    // The first path plunges into solid. The guard then forces the sloped entries and
    // runs the finish again; that retry records a refused ramp. The retry must be
    // judged by the same refusal as the first run (the `checked_run(&sloped)` call):
    // a path with a refused ramp never reaches the plunge audit as accepted.
    let plunge = camcraft_motion::cl::Move::new(
        MoveKind::Feed,
        Point3::new(0.0, 0.0, 20.0),
        Point3::new(0.0, 0.0, 5.0),
        Some(600.0),
    );
    let mut p = params();
    p.ramp = false;
    p.entry_ramp = false;
    let run = |q: &Finish3DParams| {
        let mut path = Toolpath::new(vec![plunge]);
        if q.ramp && q.entry_ramp {
            path.notes.push("ramp entry at z 12.000 refused: no certified clear approach".to_owned());
        }
        Ok(path)
    };
    let error = center_cut_guard(
        false,
        &Solid {
            top: 10.0,
            footprint: None,
        },
        &p,
        run,
    )
    .expect_err("a refused ramp on the forced retry must refuse the operation");
    let message = error.to_string();
    assert!(
        message.contains("ramp entry at z") && message.contains("refused") && message.contains("straight-plunge fallback"),
        "named refusal of the retry: {message}"
    );
}
