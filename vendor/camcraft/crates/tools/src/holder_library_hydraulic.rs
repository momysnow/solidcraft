//! The hydraulic expansion chucks of the built-in holder library
//! (#3919), on HSK-A63: the slim "short" series as a tooling maker
//! publishes it (the article rows and their source are in
//! docs/decisions/3919-standard-holders-9.md). The tool-side diameter
//! d2 and the external body diameter D are the maker's catalogue
//! values. The outline is our own conservative envelope, not any
//! vendor's model.
//!
//! The law here, on top of `holder_library.rs`'s: **never smaller than
//! the steel.** The maker's drawing is not read, so the length of the
//! slim nose is not known. The body is drawn as one straight cylinder of
//! D plus [`HYDRAULIC_MARGIN`] (radius) from the nose face up to the
//! flange's flare, wider than the real nose at every height.

use super::{Clamp, HolderEntry, HSK_A63};

/// The radius (mm) the body is drawn wider than the maker's D.
pub const HYDRAULIC_MARGIN: f64 = 2.0;

/// One bore: its label, bore, tool-side d2, body D and the default
/// gauge length A (mm), as the maker's page of that article states.
type Row = (&'static str, f64, f64, f64, f64);

/// HSK-A63 slim hydraulic chucks, short series, bores 6 to 32 mm.
const HSK_A63_ROWS: [Row; 10] = [
    ("6 mm", 6.0, 21.0, 27.0, 80.0),
    ("8 mm", 8.0, 21.0, 27.0, 80.0),
    ("10 mm", 10.0, 24.0, 32.0, 85.0),
    ("12 mm", 12.0, 24.0, 32.0, 90.0),
    ("14 mm", 14.0, 27.0, 34.0, 90.0),
    ("16 mm", 16.0, 27.0, 34.0, 95.0),
    ("18 mm", 18.0, 33.0, 42.0, 95.0),
    ("20 mm", 20.0, 33.0, 42.0, 100.0),
    ("25 mm", 25.0, 44.0, 52.5, 115.0),
    ("32 mm", 32.0, 44.0, 52.5, 120.0),
];

/// Every hydraulic entry, taper by taper.
pub(super) fn entries() -> Vec<HolderEntry> {
    HSK_A63_ROWS
        .iter()
        .map(|&(label, bore, nose_d, body_d, gauge_len)| HolderEntry {
            taper: Some(HSK_A63),
            clamp: Clamp::Hydraulic { bore, nose_d, body_d },
            gauge_len,
            label,
        })
        .collect()
}

#[cfg(test)]
#[path = "holder_library_hydraulic_tests.rs"]
mod tests;
