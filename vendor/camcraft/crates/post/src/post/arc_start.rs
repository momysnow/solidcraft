//! Whether the tool position before an arc is known (issue #4680).
//!
//! Provenance: original. The rule follows the `.cnc` stream format
//! (`docs/CNC-INTERMEDIATE.md`) and general probing practice: a skip
//! move stops where the stylus trips, not at its nominal point. The
//! stream writer (`cnc::serialize`) and the post engine share this one
//! rule, so a saved stream cannot post an arc that the writer refuses.

const WARNING_PREFIX: &str = "arc at record ";
const WARNING_REASON: &str = " refused: start position is unknown";

/// The counted warning for an arc omitted at `record` (1-based).
pub fn warning(record: usize) -> String {
    format!("{WARNING_PREFIX}{record}{WARNING_REASON}")
}

/// The writer or the engine omitted an arc. The standalone post must
/// refuse even when it would only report other warnings.
pub fn is_unknown_arc_start_warning(text: &str) -> bool {
    text.strip_prefix(WARNING_PREFIX)
        .and_then(|rest| rest.strip_suffix(WARNING_REASON))
        .is_some_and(|record| record.parse::<usize>().is_ok())
}

/// The known tool position, axis by axis, in stream order.
///
/// - `StartX` / `StartY` / `StartZ` declare a start axis.
/// - An absolute move or cycle endpoint establishes the axes it gives.
/// - A probe record (touch, retreat, guard) makes all axes unknown.
///   Only an absolute move or cycle that gives all three axes ends that
///   state. A start parameter after a probe moves no tool, so it cannot
///   end it (the same section or a later one).
#[derive(Debug, Default, Clone)]
pub struct ArcStart {
    pos: [Option<f64>; 3],
    probed: bool,
}

impl ArcStart {
    /// A stream parameter. Only the three start names change the state.
    pub fn param(&mut self, name: &str, value: Option<f64>) {
        let axis = match name {
            "StartX" => 0,
            "StartY" => 1,
            "StartZ" => 2,
            _ => return,
        };
        if !self.probed {
            self.pos[axis] = value.filter(|v| v.is_finite());
        }
    }

    /// An absolute endpoint that the machine reaches.
    pub fn reach(&mut self, at: [f64; 3]) {
        self.pos = at.map(|axis| axis.is_finite().then_some(axis));
        if self.pos.iter().all(Option::is_some) {
            self.probed = false;
        }
    }

    /// A probe record: the actual stop point is not in the stream.
    pub fn probe(&mut self) {
        self.pos = [None; 3];
        self.probed = true;
    }

    /// The modal Z available to a rotary move that omits its Z word.
    pub fn known_z(&self) -> Option<f64> {
        self.pos[2]
    }

    /// The start of the next motion, if all three axes are known.
    pub fn start(&self) -> Option<[f64; 3]> {
        match self.pos {
            [Some(x), Some(y), Some(z)] => Some([x, y, z]),
            _ => None,
        }
    }
}
