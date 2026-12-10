//! The CAT30 holders of the built-in holder library (#3919): the ASME
//! B5.50 size 30 V-flange taper, in ER collet chuck and Weldon side-lock
//! versions. Specced from the CAT shank table as a tooling maker
//! publishes it (the numbers and their source are in
//! docs/decisions/3919-standard-holders-5.md); the outlines are our own
//! conservative bodies, drawn by the laws of `holder_library.rs` (full
//! flange cylinder, 45-degree flare, the profile stops at the gauge
//! line), not any vendor's model.

use super::{family, HolderEntry, Taper, ER16, ER20, ER25, ER32, INCH_BORES, METRIC_BORES};

/// ASME B5.50 size 30 (CAT30, V-flange): 1.250 in gauge, 1.812 in
/// flange, 0.125 in standoff, 0.625 in flange (front face 0.750 in from
/// the gauge line) - the CAT40 standoff and flange on the 30 taper.
pub const CAT30: Taper = Taper { name: "CAT30", ring: "flange", gauge_d: 31.75, flange_d: 46.0248, standoff: 3.175, flange_t: 15.875 };

/// The default gauge length (mm, gauge line to nose face) of every
/// CAT30 entry: the library's 30-taper length (BT30, SK30).
const GAUGE: f64 = 60.0;

/// The CAT30 entries, in the editor's order: ER16-ER32 (the ER sizes the
/// library gives BT30), then the Weldon bores up to 1/2 in and 16 mm -
/// the largest a side-lock body on a Ø46 flange is built for.
pub(super) fn entries() -> Vec<HolderEntry> {
    let ers = [(ER16, GAUGE), (ER20, GAUGE), (ER25, GAUGE), (ER32, GAUGE)];
    let bores = INCH_BORES.iter().filter(|b| b.1 <= 12.7).chain(METRIC_BORES.iter().filter(|b| b.1 <= 16.0));
    family(CAT30, &ers, bores, GAUGE)
}

#[cfg(test)]
#[path = "holder_library_cat30_tests.rs"]
mod tests;
