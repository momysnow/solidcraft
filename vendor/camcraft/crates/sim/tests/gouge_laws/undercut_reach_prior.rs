//! Pins that a reach reread preserves the undercut law.
//! Provenance: original block and cutter fixtures for #5322.

use super::*;

#[test]
fn reach_prior_never_acquits_an_undercut_neck_collision() {
    use camcraft_sim::verify::verify_bodies_with_prior;

    let path = pass(30.0, true);
    let tool = Tool {
        holder_d: 30.0,
        holder_len: 20.0,
        ..tslot()
    };
    let geom = tool.geom();
    let region = stock();
    let cx = VerifyContext {
        region: &region,
        stock: Some(&region),
        tool: &geom,
        cutter: Some(Cutter::of(&tool)),
        mode: Mode::Undercut,
        stock_top_z: TOP,
        clearance_z: CLEAR,
        gouge_tol: 0.01,
        z_tol: 1e-3,
        ..Default::default()
    };
    let prior = Dexel::block(0.0, -20.0, 60.0, 20.0, TOP, 0.25).unwrap();
    let expected = vec![
        Warning::ShankHit { at: 2, part: false },
        Warning::ShankHit { at: 3, part: false },
    ];
    let warnings = verify(&path, &cx);
    assert_eq!(
        warnings, expected,
        "the undercut law must first find the neck in raw stock"
    );
    let warnings = verify_bodies_with_prior(&path, &cx, &[], || Some(Columns::of_grid(&prior)), 1e-3);
    assert_eq!(
        warnings, expected,
        "the holder is over the prior, but the neck still meets the roof"
    );
}
