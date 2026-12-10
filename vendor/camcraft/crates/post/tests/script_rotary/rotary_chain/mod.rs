//! #4597: `RotaryChain` - table/table, head/table and head/head machines from one closed form.
//!
//! Every expected value is derived by hand in the test comment from the product of
//! exponentials (Murray, Li and Sastry 1994, ch. 3) and the ISO 841 rotary sign. No expected
//! value comes from the solver under test. Rotation conventions used in the derivations:
//! `Rx(θ)(x, y, z) = (x, y cosθ − z sinθ, y sinθ + z cosθ)`,
//! `Ry(θ)(x, y, z) = (x cosθ + z sinθ, y, −x sinθ + z cosθ)`,
//! `Rz(θ)(x, y, z) = (x cosθ − y sinθ, x sinθ + y cosθ, z)`.
//!
//! Gate map (#4597): covers camcraft_post::kinematics.

mod moves;
mod moves_edges;
mod orient;
mod pose;
mod shape;

use camcraft_post::kinematics::{ChainSpec, RotaryChain, RotarySpec, Side};
use camcraft_post::machine::RotarySignConvention;

pub const TOL: f64 = 1e-9;

pub fn rot(letter: &str, side: Side, axis: [f64; 3], point: [f64; 3], travel: Option<(f64, f64)>) -> RotarySpec {
    RotarySpec {
        letter: letter.to_owned(),
        side,
        axis,
        point,
        zero_offset_deg: 0.0,
        sign: None,
        travel,
    }
}

/// A spec with the given rotaries. The machine sign makes each physical rotation equal to the
/// command (TableRh on a table, ToolRh on a head) unless a test states another sign per axis.
pub fn spec(rotaries: Vec<RotarySpec>) -> ChainSpec {
    let rotaries = rotaries
        .into_iter()
        .map(|mut r| {
            if r.sign.is_none() {
                r.sign = Some(match r.side {
                    Side::Table => RotarySignConvention::TableRh,
                    Side::Head => RotarySignConvention::ToolRh,
                });
            }
            r
        })
        .collect();
    ChainSpec {
        rotaries,
        machine_sign: None,
        spindle_axis: [0.0, 0.0, 1.0],
        part_origin_home: [0.0; 3],
        work_datum: [0.0; 3],
        linear_travel: [None, None, None],
        weights: [1.0, 1.0],
        pole_sin_tol: 1e-9,
    }
}

pub fn chain(spec: &ChainSpec) -> RotaryChain {
    RotaryChain::new(spec).expect("valid chain")
}

/// B about +Y (outer) carries C about +Z (inner), both on the table.
pub fn bc_table() -> ChainSpec {
    spec(vec![
        rot("B", Side::Table, [0.0, 1.0, 0.0], [0.0; 3], Some((-120.0, 120.0))),
        rot("C", Side::Table, [0.0, 0.0, 1.0], [0.0; 3], None),
    ])
}

pub fn deg_close(a: f64, b: f64) -> bool {
    let d = (a - b).rem_euclid(360.0);
    d < 1e-7 || 360.0 - d < 1e-7
}

pub fn close3(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    (0..3).all(|k| (a[k] - b[k]).abs() <= tol)
}

pub fn unit_from_polar(tilt_deg: f64, azim_deg: f64) -> [f64; 3] {
    let (st, ct) = tilt_deg.to_radians().sin_cos();
    let (sa, ca) = azim_deg.to_radians().sin_cos();
    [st * ca, st * sa, ct]
}
