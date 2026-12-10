//! Chain shape: each degenerate or incomplete chain is refused by name at build time.

use camcraft_post::kinematics::{KinematicsError, RotaryChain, Side};

use super::{bc_table, rot, spec};

fn refused(s: &camcraft_post::kinematics::ChainSpec) -> KinematicsError {
    RotaryChain::new(s).expect_err("chain must be refused")
}

#[test]
fn one_or_three_rotaries_are_refused() {
    let mut s = bc_table();
    s.rotaries.truncate(1);
    assert!(matches!(refused(&s), KinematicsError::ChainShape { .. }));
    let mut s = bc_table();
    s.rotaries.push(rot("A", Side::Table, [1.0, 0.0, 0.0], [0.0; 3], Some((-90.0, 90.0))));
    assert!(matches!(refused(&s), KinematicsError::ChainShape { .. }));
}

#[test]
fn parallel_axes_are_refused() {
    let s = spec(vec![
        rot("B", Side::Table, [0.0, 1.0, 0.0], [0.0; 3], Some((-90.0, 90.0))),
        rot("V", Side::Table, [0.0, -1.0, 0.0], [5.0, 0.0, 0.0], None),
    ]);
    assert!(matches!(refused(&s), KinematicsError::Degenerate { .. }));
}

/// A head rotary that carries the spindle and is parallel to it only spins the tool.
#[test]
fn a_head_axis_parallel_to_its_spindle_is_refused() {
    let s = spec(vec![
        rot("C", Side::Head, [0.0, 0.0, 1.0], [0.0; 3], None),
        rot("B", Side::Table, [0.0, 1.0, 0.0], [0.0; 3], Some((-90.0, 90.0))),
    ]);
    assert!(matches!(refused(&s), KinematicsError::Degenerate { .. }));
    // Head/head: the INNER head carries the spindle.
    let s = spec(vec![
        rot("A", Side::Head, [1.0, 0.0, 0.0], [0.0; 3], Some((-90.0, 90.0))),
        rot("C", Side::Head, [0.0, 0.0, 1.0], [0.0; 3], None),
    ]);
    assert!(matches!(refused(&s), KinematicsError::Degenerate { .. }));
}

/// A C/A head: the OUTER head axis is parallel to the spindle at home. That is the pole of the
/// layout, not a degenerate chain.
#[test]
fn an_outer_head_axis_parallel_to_the_spindle_is_legal() {
    let s = spec(vec![
        rot("C", Side::Head, [0.0, 0.0, 1.0], [0.0; 3], None),
        rot("A", Side::Head, [1.0, 0.0, 0.0], [0.0; 3], Some((-100.0, 100.0))),
    ]);
    RotaryChain::new(&s).expect("C/A head is a legal chain");
}

#[test]
fn an_outer_table_axis_parallel_to_the_spindle_is_refused() {
    let s = spec(vec![
        rot("C", Side::Table, [0.0, 0.0, 1.0], [0.0; 3], None),
        rot("A", Side::Table, [1.0, 0.0, 0.0], [0.0; 3], Some((-90.0, 90.0))),
    ]);
    assert!(matches!(refused(&s), KinematicsError::Degenerate { .. }));
}

#[test]
fn an_unstated_sign_is_refused() {
    let mut s = bc_table();
    s.rotaries[1].sign = None;
    s.machine_sign = None;
    assert!(matches!(refused(&s), KinematicsError::SignUnstated { ref axis } if axis == "C"));
    s.machine_sign = Some(camcraft_post::machine::RotarySignConvention::ToolRh);
    RotaryChain::new(&s).expect("the machine-level sign applies");
}

#[test]
fn a_tilt_axis_without_travel_is_refused() {
    let mut s = bc_table();
    s.rotaries[0].travel = None;
    assert!(matches!(refused(&s), KinematicsError::ChainShape { .. }));
}

#[test]
fn hostile_vectors_are_refused() {
    for bad in [[f64::NAN, 0.0, 1.0], [0.0, 0.0, 0.0], [f64::INFINITY, 1.0, 0.0]] {
        let mut s = bc_table();
        s.rotaries[0].axis = bad;
        assert!(matches!(refused(&s), KinematicsError::Degenerate { .. }), "{bad:?}");
        let mut s = bc_table();
        s.spindle_axis = bad;
        assert!(matches!(refused(&s), KinematicsError::Degenerate { .. }), "{bad:?}");
    }
    let mut s = bc_table();
    s.rotaries[1].point = [0.0, f64::NAN, 0.0];
    assert!(matches!(refused(&s), KinematicsError::NonFiniteInput { .. }));
}
