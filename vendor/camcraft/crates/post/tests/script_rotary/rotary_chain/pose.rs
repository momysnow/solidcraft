//! Poses: X/Y/Z from the angles, tool length on head chains, the branch filter with linear
//! travel, the tie-break, pole holding and C winding.

use camcraft_post::kinematics::{
    AcSolver, AcTrunnionConfig, ChainSolver, KinematicsError, PartPose, RotaryAxisConfig,
    RotarySignConvention as AcSign, SectionBoundary, Side,
};
use camcraft_post::machine::RotarySignConvention;

use super::{bc_table, chain, close3, deg_close, rot, spec, unit_from_polar, TOL};

/// B/C table with B's axis line through (0, 0, −50), C's through (10, 0, −50), and the part
/// origin at (10, 0, −20) at home.
fn bc_offset() -> camcraft_post::kinematics::ChainSpec {
    let mut s = bc_table();
    s.rotaries[0].point = [0.0, 0.0, -50.0];
    s.rotaries[1].point = [10.0, 0.0, -50.0];
    s.part_origin_home = [10.0, 0.0, -20.0];
    s
}

/// u = (1, 0, 0), tip at the part origin. Branch (B −90, C 0) costs 90, (B 90, C 180) costs 270.
/// C = 0 leaves y = (10, 0, −20). B = −90 about (0, 0, −50): y − q = (10, 0, 30),
/// `Ry(−90)(10, 0, 30) = (−30, 0, 10)`, plus q gives (−30, 0, −40).
/// At the pole u = z: B = 0, C holds 0, so X/Y/Z is the part origin (10, 0, −20).
#[test]
fn bc_table_position_with_offset_pivots() {
    let mut sv = ChainSolver::new(chain(&bc_offset()));
    let p = sv.solve_pose([0.0; 3], [1.0, 0.0, 0.0], 0.0).expect("pose");
    assert!(deg_close(p.angles[0], -90.0) && deg_close(p.angles[1], 0.0), "{p:?}");
    assert!(close3(p.xyz, [-30.0, 0.0, -40.0], TOL), "{p:?}");
    let mut sv = ChainSolver::new(chain(&bc_offset()));
    let p = sv.solve_pose([0.0; 3], [0.0, 0.0, 1.0], 0.0).expect("pose");
    assert!(p.at_pole && close3(p.xyz, [10.0, 0.0, -20.0], TOL), "{p:?}");
}

/// The other branch, (B 90, C 180): C turns y about (10, 0, −50): y − q = (0, 0, 30) is on the C
/// axis, so y stays (10, 0, −20). B = 90 about (0, 0, −50): `Ry(90)(10, 0, 30) = (30, 0, −10)`,
/// plus q gives (30, 0, −60). With X limited to [0, 100] the cheaper branch (X −30) is out, so
/// the filter takes this one. With X in [0, 10] both are out, and the refusal names X.
#[test]
fn linear_travel_is_in_the_branch_filter() {
    let mut s = bc_offset();
    s.linear_travel = [Some((0.0, 100.0)), None, None];
    let mut sv = ChainSolver::new(chain(&s));
    let p = sv.solve_pose([0.0; 3], [1.0, 0.0, 0.0], 0.0).expect("pose");
    assert!(deg_close(p.angles[0], 90.0) && deg_close(p.angles[1], 180.0), "{p:?}");
    assert!(close3(p.xyz, [30.0, 0.0, -60.0], TOL), "{p:?}");

    s.linear_travel = [Some((0.0, 10.0)), None, None];
    let mut sv = ChainSolver::new(chain(&s));
    let err = sv.solve_pose([0.0; 3], [1.0, 0.0, 0.0], 0.0);
    assert!(matches!(err, Err(KinematicsError::LinearTravel { ref axis, .. }) if axis == "X"), "{err:?}");
}

/// Head/head, A (outer) about the line through (0, 0, 100) from the gauge point, B (inner)
/// about the line through (0, 0, 60); u = (sin30, 0, cos30), tip at the origin, branch (0, 30).
/// Tool length L: the tip is at (0, 0, −L) at home. `Ry(30)` about (0, 0, 60) moves it to
/// (−(L + 60) sin30, 0, 60 − (L + 60) cos30). X/Y/Z (the gauge point) is minus that:
/// L = 40: (50, 0, 100 cos30 − 60); L = 0: (30, 0, 60 cos30 − 60).
#[test]
fn head_head_position_at_two_tool_lengths() {
    let s = spec(vec![
        rot("A", Side::Head, [1.0, 0.0, 0.0], [0.0, 0.0, 100.0], None),
        rot("B", Side::Head, [0.0, 1.0, 0.0], [0.0, 0.0, 60.0], Some((-120.0, 120.0))),
    ]);
    let c30 = 30f64.to_radians().cos();
    for (len, want) in [(40.0, [50.0, 0.0, 100.0 * c30 - 60.0]), (0.0, [30.0, 0.0, 60.0 * c30 - 60.0])] {
        let mut sv = ChainSolver::new(chain(&s));
        let p = sv.solve_pose([0.0; 3], unit_from_polar(30.0, 0.0), len).expect("pose");
        assert!(deg_close(p.angles[0], 0.0) && deg_close(p.angles[1], 30.0), "{p:?}");
        assert!(close3(p.xyz, want, TOL), "L {len}: {p:?}");
    }
}

/// Head/table, B head about the line through (0, 0, 50) from the gauge point, C table about the
/// Z line through the machine origin, part origin (5, 0, 10) at home, L = 30, u = (0, 1, 0).
/// The branches (B 90, C −90) and (B −90, C 90) both cost 180: the tie goes to the positive tilt.
/// Table: `Rz(−90)(5, 0, 10) = (0, −5, 10)`. Head: the tip (0, 0, −30) is (0, 0, −80) from the
/// pivot; `Ry(90)(0, 0, −80) = (−80, 0, 0)`, so the tip offset is (−80, 0, 50).
/// X/Y/Z = (0, −5, 10) − (−80, 0, 50) = (80, −5, −40).
#[test]
fn head_table_position_and_positive_tilt_tie_break() {
    let mut s = spec(vec![
        rot("B", Side::Head, [0.0, 1.0, 0.0], [0.0, 0.0, 50.0], Some((-120.0, 120.0))),
        rot("C", Side::Table, [0.0, 0.0, 1.0], [0.0; 3], None),
    ]);
    s.part_origin_home = [5.0, 0.0, 10.0];
    let mut sv = ChainSolver::new(chain(&s));
    let p = sv.solve_pose([0.0; 3], [0.0, 1.0, 0.0], 30.0).expect("pose");
    assert!(deg_close(p.angles[0], 90.0) && deg_close(p.angles[1], -90.0), "{p:?}");
    assert!(close3(p.xyz, [80.0, -5.0, -40.0], TOL), "{p:?}");
}

/// u = (0, 1, 0) on the B/C table: (−90, −90) and (90, 90) both cost 180. With no preference the
/// positive tilt wins; a preferred negative tilt takes the other branch.
#[test]
fn preferred_tilt_sign_breaks_a_tie() {
    let mut sv = ChainSolver::new(chain(&bc_table()));
    let p = sv.solve_pose([0.0; 3], [0.0, 1.0, 0.0], 0.0).expect("pose");
    assert!(deg_close(p.angles[0], 90.0) && deg_close(p.angles[1], 90.0), "{p:?}");
    let mut sv = ChainSolver::new(chain(&bc_table()));
    sv.set_preferred_tilt_sign(Some(-1.0));
    let p = sv.solve_pose([0.0; 3], [0.0, 1.0, 0.0], 0.0).expect("pose");
    assert!(deg_close(p.angles[0], -90.0) && deg_close(p.angles[1], -90.0), "{p:?}");
}

/// After (90, 90) the pole u = z keeps C at 90 with B = 0. Then from modal (30, 350), a tool
/// axis at polar 30, azimuth −185 has the branch (30, 180 + 185 = 365): continuous C stays
/// near 350 as 365, not 5. The other branch (−30, 185) costs 60 + 165 more.
#[test]
fn pole_holds_modal_c_and_continuous_c_unwinds_near_modal() {
    let mut sv = ChainSolver::new(chain(&bc_table()));
    sv.solve_pose([0.0; 3], [0.0, 1.0, 0.0], 0.0).expect("pose");
    let p = sv.solve_pose([0.0; 3], [0.0, 0.0, 1.0], 0.0).expect("pole");
    assert!(p.at_pole && deg_close(p.angles[0], 0.0) && (p.angles[1] - 90.0).abs() < TOL, "{p:?}");
    sv.set_modal([30.0, 350.0]);
    let p = sv.solve_pose([0.0; 3], unit_from_polar(30.0, -185.0), 0.0).expect("pose");
    assert!((p.angles[0] - 30.0).abs() < 1e-7 && (p.angles[1] - 365.0).abs() < 1e-7, "{p:?}");
}

/// ISO 841: a table rotary stated `tool_rh` turns the part by −command. The physical branch
/// (−90, 0) for u = (1, 0, 0) is then the command (B 90, C 0) when C is `table_rh`.
#[test]
fn mixed_signs_per_axis() {
    let mut s = bc_table();
    s.rotaries[0].sign = Some(RotarySignConvention::ToolRh);
    s.rotaries[1].sign = Some(RotarySignConvention::TableRh);
    let mut sv = ChainSolver::new(chain(&s));
    let p = sv.solve_pose([0.0; 3], [1.0, 0.0, 0.0], 0.0).expect("pose");
    assert!(deg_close(p.angles[0], 90.0) && deg_close(p.angles[1], 0.0), "{p:?}");
}

/// Property test (a self-check, not an oracle): the forward chain of each solved pose gives back
/// the part tip and tool axis, for each class, on a fixed grid.
#[test]
fn forward_of_inverse_is_identity_for_each_class() {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let specs = vec![
        bc_offset(),
        spec(vec![
            rot("A", Side::Table, [1.0, 0.0, 0.0], [3.0, -4.0, -40.0], Some((-120.0, 120.0))),
            rot("B", Side::Table, [0.0, 1.0, 0.0], [3.0, 6.0, -25.0], None),
        ]),
        spec(vec![
            rot("C", Side::Head, [0.0, 0.0, 1.0], [2.0, 0.0, 150.0], None),
            rot("A", Side::Head, [1.0, 0.0, 0.0], [0.0, 1.0, 80.0], Some((-110.0, 110.0))),
        ]),
        spec(vec![
            rot("B", Side::Head, [0.0, 1.0, 0.0], [0.0, 0.0, 70.0], Some((-110.0, 110.0))),
            rot("C", Side::Table, [0.0, 0.0, 1.0], [12.0, -7.0, 0.0], None),
        ]),
        spec(vec![
            rot("B", Side::Table, [0.0, -s, s], [0.0, 0.0, -30.0], Some((-180.0, 180.0))),
            rot("C", Side::Table, [0.0, 0.0, 1.0], [0.0, 5.0, -30.0], None),
        ]),
    ];
    for sp in &specs {
        for tilt in [0.0, 10.0, 35.0, 60.0, 85.0] {
            for azim in [-170.0, -60.0, 0.0, 45.0, 135.0] {
                let mut sv = ChainSolver::new(chain(sp));
                let u = unit_from_polar(tilt, azim);
                let tip = [7.5, -3.25, 12.0];
                let p = sv.solve_pose(tip, u, 42.0).expect("reachable pose");
                let (tip2, u2) = sv.forward(&p, 42.0);
                assert!(close3(tip2, tip, 1e-9), "{:?} tilt {tilt} azim {azim}: {tip2:?}", sp.rotaries[0].letter);
                assert!(close3(u2, u, 1e-9), "{:?} tilt {tilt} azim {azim}: {u2:?}", sp.rotaries[0].letter);
            }
        }
    }
}

/// Consistency with the existing A/C solver (#1965) on poses where only one branch fits A travel:
/// the A pivot, C axis point and part origin map as `a_pivot`, `a_pivot + c_offset` and
/// `a_pivot + c_offset + wcs_offset`.
#[test]
fn agrees_with_the_ac_trunnion_solver() {
    let ac = AcTrunnionConfig {
        // The default A and C axes with this travel, so a new axis field changes no line here.
        a: RotaryAxisConfig { travel: Some((-110.0, 30.0)), ..AcTrunnionConfig::default().a },
        c: RotaryAxisConfig { travel: Some((-720.0, 720.0)), ..AcTrunnionConfig::default().c },
        a_pivot: [120.0, -40.0, -150.0],
        c_offset: [0.0, 12.5, 28.0],
        wcs_offset: [-15.0, 8.0, 42.0],
        sign: AcSign::TableRightHand,
        ..AcTrunnionConfig::default()
    };
    let mut s = spec(vec![
        rot("A", Side::Table, [1.0, 0.0, 0.0], [120.0, -40.0, -150.0], Some((-110.0, 30.0))),
        rot("C", Side::Table, [0.0, 0.0, 1.0], [120.0, -27.5, -122.0], Some((-720.0, 720.0))),
    ]);
    s.part_origin_home = [105.0, -19.5, -80.0];
    for (tip, tilt, azim) in [([25.0, -18.0, 12.0], 25.0, 37.0), ([-30.0, 14.0, 8.5], 65.0, -142.0)] {
        let u = unit_from_polar(tilt, azim);
        let mut old = AcSolver::new(&ac).expect("valid");
        let want = old.solve_pose(PartPose { tip, axis: u }, SectionBoundary::Continuous).expect("old");
        let mut sv = ChainSolver::new(chain(&s));
        let got = sv.solve_pose(tip, u, 0.0).expect("new");
        assert!(deg_close(got.angles[0], want.a_deg) && deg_close(got.angles[1], want.c_deg), "{got:?} vs {want:?}");
        assert!(close3(got.xyz, want.xyz, 1e-9), "{got:?} vs {want:?}");
    }
}
