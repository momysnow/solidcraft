//! A simultaneous section's frame for the non-RTCP trunnion pass
//! (`post::trunnion_ik`): its work offset origin and its part turn, read
//! from the stream (#5223).
//! Provenance: our own reading of the HSMW-CNC stream's parameters
//! (`docs/CNC-INTERMEDIATE.md`); no vendor material consulted.

use serde_json::Value;

use super::cnc::Record;
use super::wcs_rotate::read_finite;
use super::PostError;

/// Twice the largest axis error of a milli-degree lattice angle pair.
const LATTICE_POLE_SIN: f64 = 2.5e-5;

/// A section's work offset origin and part turn: the pass reads its
/// stream in the part's own frame about that origin (#5223).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Frame {
    /// The part turn `R`, row by row, document frame to setup frame.
    turn: [[f64; 3]; 3],
    /// The work offset origin, setup frame, mm.
    origin: [f64; 3],
}

impl Frame {
    /// `R^T v`: a setup-frame vector in the part's own frame.
    fn back(&self, v: [f64; 3]) -> [f64; 3] {
        let r = &self.turn;
        [0, 1, 2].map(|j| r[0][j] * v[0] + r[1][j] * v[1] + r[2][j] * v[2])
    }

    /// A stream tip: from the origin, in the part's own frame.
    pub(super) fn tip(&self, p: [f64; 3]) -> [f64; 3] {
        self.back([0, 1, 2].map(|k| p[k] - self.origin[k]))
    }

    /// A stream tool axis, in the part's own frame.
    pub(super) fn axis(&self, a: [f64; 3]) -> [f64; 3] {
        self.back(a)
    }

    /// The pole tolerance a turned frame needs: the stream states angles on a
    /// milli-degree lattice, so a tool axis turned back into the part's frame
    /// can stand up to about 1.2e-5 rad off the platter axis when it means
    /// it; read as off the pole, the platter would turn on rounding noise.
    /// An unturned frame keeps the solver's own tolerance.
    pub(super) fn pole_tol(&self) -> f64 {
        if self.turned() { LATTICE_POLE_SIN } else { 0.0 }
    }

    /// Whether the setup turns the part at all.
    pub(super) fn turned(&self) -> bool {
        (0..3).any(|i| (0..3).any(|j| (self.turn[i][j] - f64::from(u8::from(i == j))).abs() > 1e-12))
    }
}

/// Read the chunk's frame: its work offset origin into the modal `origin`
/// (setup coordinates, mm; `OriginX/Y/Z` stay until a section states
/// them again) and its part turn (`PartTurn`, nine numbers row by row;
/// a chunk that states none is unturned). An unreadable turn is refused
/// by name, never read as unturned.
pub(super) fn frame_of(chunk: &[Record], origin: &mut [f64; 3]) -> Result<Frame, PostError> {
    let mut turn = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for r in chunk {
        let Record::Param { name, value } = r else { continue };
        match name.as_str() {
            "OriginX" => origin[0] = read_finite(value, name)?,
            "OriginY" => origin[1] = read_finite(value, name)?,
            "OriginZ" => origin[2] = read_finite(value, name)?,
            "PartTurn" => turn = read_turn(value)?,
            _ => {}
        }
    }
    Ok(Frame { turn, origin: *origin })
}

/// `PartTurn`'s nine numbers (a string of words, or an array), row by row.
fn read_turn(value: &Value) -> Result<[[f64; 3]; 3], PostError> {
    let bad = || PostError::Refused(format!("stream parameter PartTurn must be nine finite numbers, row by row: {value}"));
    let nums: Vec<f64> = match value {
        Value::String(s) => s.split_whitespace().map(|w| w.parse::<f64>().map_err(|_| bad())).collect::<Result<_, _>>()?,
        Value::Array(a) => a.iter().map(|v| v.as_f64().ok_or_else(bad)).collect::<Result<_, _>>()?,
        _ => return Err(bad()),
    };
    if nums.len() != 9 || !nums.iter().all(|x| x.is_finite()) {
        return Err(bad());
    }
    let r = [[nums[0], nums[1], nums[2]], [nums[3], nums[4], nums[5]], [nums[6], nums[7], nums[8]]];
    if !is_rotation(&r) {
        return Err(PostError::Refused(format!(
            "stream parameter PartTurn must be a rotation (orthonormal rows, determinant +1, within {TURN_TOL}); \
             a scale, shear, singular matrix or reflection would move every posted point: {value}"
        )));
    }
    Ok(r)
}

/// The largest error a rotation's `R R^T - I` entry or determinant may
/// carry: the stream writes each entry at nine decimals (about 5e-10),
/// far below any scale or shear that would move a posted point.
const TURN_TOL: f64 = 1e-6;

/// Whether `r` is a proper rotation: `R R^T = I` and `det R = +1`, each
/// within `TURN_TOL`.
fn is_rotation(r: &[[f64; 3]; 3]) -> bool {
    let dot = |a: &[f64; 3], b: &[f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let orthonormal = (0..3).all(|i| (0..3).all(|j| (dot(&r[i], &r[j]) - f64::from(u8::from(i == j))).abs() <= TURN_TOL));
    let det = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
        + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
    orthonormal && (det - 1.0).abs() <= TURN_TOL
}
