//! #4749: the 3-D level ladder under stock carried above Top Z
//! (`Approach::material_top`, #1559). Every descent starts at the plunge
//! height over the carried stock's top and feeds down through it - never
//! a rapid into it - for each entry arm; a material top at or under Top Z
//! keeps the path byte for byte.
//!
//! Provenance: our own design (the #1559 entry contract, as the 2-D
//! ladders already honour it), specced from the Prime Directive; no
//! vendor material.
//!
//! Gate map (#4749): covers camcraft_motion::machining3d (descent,
//! level_ctx, params), camcraft_motion::verify.

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::geo2d::Region;
use camcraft_motion::geometry::Triangle;
use camcraft_motion::machining2d::PocketStrategy;
use camcraft_motion::machining3d::{Entry3D, Pocket3DParams, pocket3d, pocket3d_offset};
use camcraft_motion::verify::{Mode, VerifyContext, Warning, verify};

use super::blind_floor::{block, params, tool};

/// The carried stock's top, 20 mm over Top Z (0).
const CARRIED: f64 = 20.0;
const CLEAR: f64 = 25.0;

const ARMS: [Entry3D; 4] = [Entry3D::Plunge, Entry3D::Helix, Entry3D::Ramp, Entry3D::Arc];

fn carried(entry: Entry3D, stepdown: f64, bottom: f64, material_top: Option<f64>) -> Pocket3DParams {
    let mut p = params(entry, PocketStrategy::Waterline, stepdown, bottom);
    p.clearance_z = CLEAR;
    p.links.approach.material_top = material_top;
    p.links.approach.plunge_height = 2.0;
    p
}

/// The rapids that verify convicts against a stock whose top is the
/// carried top: a rapid through material no earlier move cut.
fn rapids_in_stock(facets: &[Triangle], region: &Region, t: &Toolpath) -> Vec<Warning> {
    let tool = tool();
    let cx = VerifyContext {
        region,
        stock: None,
        model: Some(facets),
        tool: &tool,
        cutter: None,
        mode: Mode::Area,
        stock_top_z: CARRIED,
        clearance_z: CLEAR,
        stock_to_leave: 0.0,
        gouge_tol: 0.01,
        z_tol: 1e-6,
        finish_tol: None,
        fixtures: &[],
        spindle: None,
        ..Default::default()
    };
    verify(t, &cx).into_iter().filter(|w| matches!(w, Warning::RapidInStock { .. })).collect()
}

/// The issue's own reading: one level, a plunge entry. On `main` the
/// path rapids from Z 25 to Z 2 through the stock that stands at Z 20,
/// then plunges.
#[test]
fn a_3d_pocket_plunge_never_rapids_into_carried_stock() {
    let f = block(4.0);
    let region = camcraft_motion::geometry::slice::project(&f, 64).expect("silhouette");
    let p = carried(Entry3D::Plunge, 4.0, -4.0, Some(CARRIED));
    let t = pocket3d(&f, &region, &p).expect("the carried pocket generates");
    let into = t.moves.iter().any(|m| {
        m.kind == MoveKind::Rapid
            && (m.to.x - m.from.x).hypot(m.to.y - m.from.y) < 1e-6
            && m.to.z < m.from.z
            && m.to.z < CARRIED
    });
    assert!(!into, "vertical rapid ends below carried stock: {:?}", t.moves.iter().take(6).collect::<Vec<_>>());
    // The first descent starts at the plunge height over the carried top.
    let first = t.moves.iter().find(|m| m.kind != MoveKind::Rapid).expect("a cut");
    assert!(
        first.from.z >= CARRIED + 2.0 - 1e-9,
        "the first feed starts over the carried stock: {first:?}"
    );
}

/// Each entry arm, each ladder, one and several levels: verify against
/// the carried stock finds no rapid into it, and every cut (feed) move
/// that starts over Top Z started at or over the carried top.
#[test]
fn every_3d_entry_arm_feeds_through_carried_stock() {
    let f = block(4.0);
    let region = camcraft_motion::geometry::slice::project(&f, 64).expect("silhouette");
    let mut bad = Vec::new();
    for entry in ARMS {
        for (sd, name) in [(4.0, "one level"), (2.0, "two levels")] {
            for (ladder, lname) in [pocket3d, pocket3d_offset].into_iter().zip(["plain", "shell"]) {
                let p = carried(entry, sd, -4.0, Some(CARRIED));
                let what = format!("{entry:?} {name} {lname}");
                let t: Toolpath = match ladder(&f, &region, &p) {
                    Ok(t) => t,
                    Err(e) => {
                        bad.push(format!("{what}: {e:?}"));
                        continue;
                    }
                };
                let w = rapids_in_stock(&f, &region, &t);
                if !w.is_empty() {
                    bad.push(format!("{what}: {w:?}"));
                }
                let first = t.moves.iter().find(|m| m.kind != MoveKind::Rapid);
                if first.is_none_or(|m| m.from.z < CARRIED - 1e-9) {
                    bad.push(format!("{what}: first cut starts under the carried top: {first:?}"));
                }
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// A material top at or under Top Z carries nothing: the path is the
/// one with no material top, move for move (the goldens' guarantee).
#[test]
fn a_material_top_at_or_under_top_z_keeps_the_path() {
    let f = block(4.0);
    let region = camcraft_motion::geometry::slice::project(&f, 64).expect("silhouette");
    for entry in ARMS {
        let base = pocket3d(&f, &region, &carried(entry, 2.0, -4.0, None)).expect("base");
        for m in [0.0, -1.0, f64::NAN] {
            let t = pocket3d(&f, &region, &carried(entry, 2.0, -4.0, Some(m))).expect("same");
            assert_eq!(t.moves, base.moves, "{entry:?} material_top {m}");
        }
    }
}
