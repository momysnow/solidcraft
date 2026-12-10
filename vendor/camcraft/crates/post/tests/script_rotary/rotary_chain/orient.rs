//! Orientation: both closed-form branches for each layout class, against hand values.

use camcraft_post::kinematics::{orient_candidates, KinematicsError, Side};

use super::{bc_table, chain, deg_close, rot, spec, unit_from_polar};

/// Physical rotations of every candidate, in degrees, chain order.
fn cands(c: &camcraft_post::kinematics::RotaryChain, u: [f64; 3], hold_deg: f64) -> Vec<[f64; 2]> {
    orient_candidates(c, u, hold_deg.to_radians())
        .expect("reachable")
        .iter()
        .map(|k| [k.phi[0].to_degrees(), k.phi[1].to_degrees()])
        .collect()
}

fn same_set(got: &[[f64; 2]], want: &[[f64; 2]]) {
    assert_eq!(got.len(), want.len(), "got {got:?}, want {want:?}");
    for w in want {
        assert!(
            got.iter().any(|g| deg_close(g[0], w[0]) && deg_close(g[1], w[1])),
            "missing {w:?} in {got:?}"
        );
    }
}

/// B/C table: `Ry(B) Rz(C) u = z`. For a tool axis at polar angle t and azimuth a, `Rz(C)` must
/// bring u to azimuth 0 (then `Ry(−t)` lifts it to z) or to azimuth 180 (then `Ry(t)`):
/// (B, C) = (−t, −a) or (t, 180 − a).
#[test]
fn bc_table_both_branches_match_hand_values() {
    let c = chain(&bc_table());
    same_set(&cands(&c, [1.0, 0.0, 0.0], 0.0), &[[-90.0, 0.0], [90.0, 180.0]]);
    same_set(&cands(&c, [0.0, 1.0, 0.0], 0.0), &[[-90.0, -90.0], [90.0, 90.0]]);
    same_set(&cands(&c, unit_from_polar(30.0, 45.0), 0.0), &[[-30.0, -45.0], [30.0, 135.0]]);
    same_set(&cands(&c, unit_from_polar(60.0, -120.0), 0.0), &[[-60.0, 120.0], [60.0, 300.0]]);
}

/// At the pole (u ∥ C) C is free: it keeps the hold angle and B = 0. One candidate.
#[test]
fn bc_table_pole_holds_c() {
    let c = chain(&bc_table());
    let got = orient_candidates(&c, [0.0, 0.0, 1.0], 25f64.to_radians()).expect("pole");
    assert_eq!(got.len(), 1);
    assert!(got[0].at_pole);
    assert!(deg_close(got[0].phi[0].to_degrees(), 0.0));
    assert!(deg_close(got[0].phi[1].to_degrees(), 25.0));
}

/// A/B table: `Rx(A) Ry(B) u = z`.
/// u = (sin30, 0, cos30): `Ry(B)` keeps u in the XZ plane at polar 30 + B, so B = −30 (then
/// A = 0) or B = 150 (u goes to −z, and `Rx(180)(0, 0, −1) = z`).
/// u = (0, sin40, cos40): `Ry(B) u = (cos40 sinB, sin40, cos40 cosB)`; x = 0 needs B = 0 (then
/// `Rx(A)` gives polar 40 − A, so A = 40) or B = 180 (then A = 140).
/// Pole: u = (0, 1, 0) ∥ B, so B keeps its hold, and `Rx(90)(0, 1, 0) = z` gives A = 90.
#[test]
fn ab_table_matches_hand_values() {
    let c = chain(&spec(vec![
        rot("A", Side::Table, [1.0, 0.0, 0.0], [0.0; 3], Some((-180.0, 180.0))),
        rot("B", Side::Table, [0.0, 1.0, 0.0], [0.0; 3], None),
    ]));
    same_set(&cands(&c, unit_from_polar(30.0, 0.0), 0.0), &[[0.0, -30.0], [180.0, 150.0]]);
    same_set(&cands(&c, unit_from_polar(40.0, 90.0), 0.0), &[[40.0, 0.0], [140.0, 180.0]]);
    same_set(&cands(&c, [0.0, 1.0, 0.0], 10.0), &[[90.0, 10.0]]);
}

/// Head/head, A (outer, about X) carries B (inner, about Y):
/// `u = Rx(A) Ry(B) z = (sinB, −cosB sinA, cosB cosA)`.
/// u = (sin30, 0, cos30): (A, B) = (0, 30) or (180, 150).
/// u = (0, −sin40, cos40): sinB = 0; B = 0 gives A = 40; B = 180 gives sinA = −sin40 and
/// cosA = −cos40, so A = −140.
/// Pole: u = (1, 0, 0) ∥ A needs B = 90, with A free (it keeps its hold).
#[test]
fn head_head_a_carries_b_matches_hand_values() {
    let c = chain(&spec(vec![
        rot("A", Side::Head, [1.0, 0.0, 0.0], [0.0; 3], None),
        rot("B", Side::Head, [0.0, 1.0, 0.0], [0.0; 3], Some((-180.0, 180.0))),
    ]));
    same_set(&cands(&c, unit_from_polar(30.0, 0.0), 0.0), &[[0.0, 30.0], [180.0, 150.0]]);
    same_set(&cands(&c, unit_from_polar(40.0, -90.0), 0.0), &[[40.0, 0.0], [-140.0, 180.0]]);
    same_set(&cands(&c, [1.0, 0.0, 0.0], 15.0), &[[15.0, 90.0]]);
}

/// Head/table, B head (about Y) with C table (about Z): `Rz(C) u = Ry(B) z = (sinB, 0, cosB)`.
/// For polar t and azimuth a: (B, C) = (t, −a) or (−t, 180 − a). The angles come back in the
/// order of the spec, whichever rotary is listed first.
#[test]
fn head_table_matches_hand_values_in_either_order() {
    let b = rot("B", Side::Head, [0.0, 1.0, 0.0], [0.0; 3], Some((-120.0, 120.0)));
    let cc = rot("C", Side::Table, [0.0, 0.0, 1.0], [0.0; 3], None);
    let bc = chain(&spec(vec![b.clone(), cc.clone()]));
    same_set(&cands(&bc, [0.0, 1.0, 0.0], 0.0), &[[90.0, -90.0], [-90.0, 90.0]]);
    same_set(&cands(&bc, unit_from_polar(45.0, 30.0), 0.0), &[[45.0, -30.0], [-45.0, 150.0]]);
    same_set(&cands(&bc, [0.0, 0.0, 1.0], 33.0), &[[0.0, 33.0]]);
    let cb = chain(&spec(vec![cc, b]));
    same_set(&cands(&cb, unit_from_polar(45.0, 30.0), 0.0), &[[-30.0, 45.0], [150.0, -45.0]]);
}

/// A 45° nutating table: outer axis n = (0, −s, s), s = 1/√2, carries C about Z; spindle z.
/// `Rz(C) u = R(n, −θ1) z = w(ψ)`, ψ = −θ1, with
/// `w(ψ) = (−s sinψ, −1/2 + cosψ/2, 1/2 + cosψ/2)` (z split along n, plus n × z⊥ = (−s, 0, 0)).
/// So only tool axes with u_z ≥ 0 are reachable.
/// u at polar 60, azimuth 0: u_z = 1/2 needs cosψ = 0, so θ1 = −90 with
/// C = atan2(−1/2, −s), or θ1 = 90 with C = atan2(−1/2, s).
/// u = (1, 0, 0): cosψ = −1, one touching solution θ1 = 180 with C = atan2(−1, 0) = −90.
#[test]
fn nutating_table_matches_hand_values_and_refuses_the_far_cone() {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let c = chain(&spec(vec![
        rot("B", Side::Table, [0.0, -s, s], [0.0; 3], Some((-180.0, 180.0))),
        rot("C", Side::Table, [0.0, 0.0, 1.0], [0.0; 3], None),
    ]));
    let c1 = (-0.5f64).atan2(-s).to_degrees();
    let c2 = (-0.5f64).atan2(s).to_degrees();
    same_set(&cands(&c, unit_from_polar(60.0, 0.0), 0.0), &[[-90.0, c1], [90.0, c2]]);
    same_set(&cands(&c, [1.0, 0.0, 0.0], 0.0), &[[180.0, -90.0]]);
    let far = orient_candidates(&c, unit_from_polar(120.0, 0.0), 0.0);
    assert!(matches!(far, Err(KinematicsError::UnreachableOrientation { .. })), "{far:?}");
}
