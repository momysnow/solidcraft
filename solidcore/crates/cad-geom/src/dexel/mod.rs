//! A tri-dexel stock that swept tool volumes cut, and the surface mesh of the cut stock: the
//! geometry of SolidCraft's stock-removal simulation. Units are millimetres, in the workpiece frame.
//!
//! Not upstream (SolidCraft's machining simulation, moved here from SolidCraft's `crates/machining`).
//!
//! Deviations: none (no upstream counterpart).

pub mod display;
pub mod mesh;
pub mod stock;
pub mod sweep;

pub use stock::Stock;

/// Why the stock refused a size or a cut. Never a panic: hostile sizes and counts come back as these.
#[derive(Debug, Clone, PartialEq)]
pub enum StockError {
    /// A size, cell or sweep that is not finite or not positive.
    BadInput(String),
    /// The stock would need more memory than its budget.
    Budget {
        /// The bytes it would need.
        need: u64,
        /// The bytes it may use.
        budget: u64,
    },
    /// A ray would hold more intervals than it may.
    SegmentCap {
        /// The most intervals one ray holds.
        max: usize,
    },
}

impl std::fmt::Display for StockError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            StockError::BadInput(why) => write!(f, "bad input: {why}"),
            StockError::Budget { need, budget } => write!(
                f,
                "stock needs about {need} bytes, over the {budget} byte budget"
            ),
            StockError::SegmentCap { max } => write!(f, "more than {max} segments on one ray"),
        }
    }
}

impl std::error::Error for StockError {}
