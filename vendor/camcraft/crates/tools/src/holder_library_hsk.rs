//! The HSK hollow-taper holders of the built-in holder library (#3919):
//! HSK-A63 and HSK-E40/E32 (DIN 69893-1 / -5, ISO 12164-1), HSK-F63
//! (DIN 69893-6), HSK-A100 and HSK-A50, and HSK-A80, HSK-A125, HSK-A40
//! and HSK-E25 (DIN 69893-1 / -5). Specced from the DIN 69893 dimension
//! tables as tooling makers publish them (the numbers and their sources
//! are in docs/decisions/3919-standard-holders.md, -6.md for A100 and A50,
//! and -7.md for A80, A125, A40 and E25: Haimer's HSK-A/E table); the
//! outlines are our own conservative bodies, drawn by the laws of
//! `holder_library.rs`, not any vendor's model.
//!
//! An HSK holder seats with its flange's plane face on the spindle
//! face, so that face is the gauge line: no standoff. The collar (f1:
//! the plane face to the collar's tool-side face) is drawn as a full
//! cylinder at the flange diameter (d1) - the gripper groove, the
//! orientation notch and the drive slots in it are enveloped, never cut
//! away. The hollow taper above the gauge line is inside the spindle.

use super::{family, HolderEntry, Taper, ER11, ER16, ER20, ER25, ER32, ER40, ER50, INCH_BORES, METRIC_BORES};

/// DIN 69893-1 HSK-A63: Ø63 flange (d1), 26 collar (f1), Ø48 taper
/// gauge (d2).
pub const HSK_A63: Taper = Taper { name: "HSK-A63", ring: "flange", gauge_d: 48.0, flange_d: 63.0, standoff: 0.0, flange_t: 26.0 };
/// DIN 69893-6 HSK-F63: the Ø63 flange and 26 collar of A63 on the
/// smaller Ø38 taper (d2) of size 50.
pub const HSK_F63: Taper = Taper { name: "HSK-F63", ring: "flange", gauge_d: 38.0, flange_d: 63.0, standoff: 0.0, flange_t: 26.0 };
/// DIN 69893-5 HSK-E40: Ø40 flange (d1), 20 collar (f1), Ø30 taper
/// gauge (d2).
pub const HSK_E40: Taper = Taper { name: "HSK-E40", ring: "flange", gauge_d: 30.0, flange_d: 40.0, standoff: 0.0, flange_t: 20.0 };
/// DIN 69893-5 HSK-E32: Ø32 flange (d1), 20 collar (f1), Ø24 taper
/// gauge (d2).
pub const HSK_E32: Taper = Taper { name: "HSK-E32", ring: "flange", gauge_d: 24.0, flange_d: 32.0, standoff: 0.0, flange_t: 20.0 };
/// DIN 69893-1 HSK-A100: Ø100 flange (d1), 29 collar (f1), Ø75 taper
/// gauge (d2).
pub const HSK_A100: Taper = Taper { name: "HSK-A100", ring: "flange", gauge_d: 75.0, flange_d: 100.0, standoff: 0.0, flange_t: 29.0 };
/// DIN 69893-1 HSK-A50: Ø50 flange (d1), 26 collar (f1), Ø38 taper
/// gauge (d2).
pub const HSK_A50: Taper = Taper { name: "HSK-A50", ring: "flange", gauge_d: 38.0, flange_d: 50.0, standoff: 0.0, flange_t: 26.0 };
/// DIN 69893-1 HSK-A80: Ø80 flange (d1), 26 collar (f1), Ø60 taper
/// gauge (d2).
pub const HSK_A80: Taper = Taper { name: "HSK-A80", ring: "flange", gauge_d: 60.0, flange_d: 80.0, standoff: 0.0, flange_t: 26.0 };
/// DIN 69893-1 HSK-A125: Ø125 flange (d1), 29 collar (f1), Ø95 taper
/// gauge (d2).
pub const HSK_A125: Taper = Taper { name: "HSK-A125", ring: "flange", gauge_d: 95.0, flange_d: 125.0, standoff: 0.0, flange_t: 29.0 };
/// DIN 69893-1 HSK-A40: Ø40 flange (d1), 20 collar (f1), Ø30 taper
/// gauge (d2) - the E40 numbers on the form A shank.
pub const HSK_A40: Taper = Taper { name: "HSK-A40", ring: "flange", gauge_d: 30.0, flange_d: 40.0, standoff: 0.0, flange_t: 20.0 };
/// DIN 69893-5 HSK-E25: Ø25 flange (d1), 10 collar (f1), Ø19 taper
/// gauge (d2).
pub const HSK_E25: Taper = Taper { name: "HSK-E25", ring: "flange", gauge_d: 19.0, flange_d: 25.0, standoff: 0.0, flange_t: 10.0 };

/// The HSK entries, in the editor's order: A63, F63, E40, E32, A100,
/// A50, A80, A125, A40, E25. The ER sizes and Weldon bores are the ones each flange carries; the default
/// gauge lengths (plane face to nose face) are typical catalog lengths.
pub(super) fn entries() -> Vec<HolderEntry> {
    let sixty_three = |t: Taper| {
        let ers = [(ER16, 100.0), (ER20, 100.0), (ER25, 100.0), (ER32, 100.0), (ER40, 100.0)];
        family(t, &ers, METRIC_BORES.iter().chain(INCH_BORES.iter()), 80.0)
    };
    let mut v = sixty_three(HSK_A63);
    v.extend(sixty_three(HSK_F63));
    let ers = [(ER11, 70.0), (ER16, 70.0), (ER20, 70.0), (ER25, 70.0)];
    let bores = METRIC_BORES.iter().filter(|b| b.1 <= 12.0).chain(INCH_BORES.iter().filter(|b| b.1 <= 12.7));
    v.extend(family(HSK_E40, &ers, bores, 65.0));
    let ers = [(ER11, 60.0), (ER16, 60.0), (ER20, 60.0)];
    let bores = METRIC_BORES.iter().filter(|b| b.1 <= 8.0).chain(INCH_BORES.iter().filter(|b| b.1 <= 6.35));
    v.extend(family(HSK_E32, &ers, bores, 60.0));
    // A100: the Ø100 flange of BT50, so the BT50 cut - ER16-ER50 and
    // every Weldon bore, at 100.
    let ers = [(ER16, 100.0), (ER20, 100.0), (ER25, 100.0), (ER32, 100.0), (ER40, 100.0), (ER50, 100.0)];
    v.extend(family(HSK_A100, &ers, METRIC_BORES.iter().chain(INCH_BORES.iter()), 100.0));
    // A50: the Ø50 flange of SK30, so the SK30 cut - ER16-ER32 and the
    // bores up to 16 mm and 1/2 in.
    let ers = [(ER16, 80.0), (ER20, 80.0), (ER25, 80.0), (ER32, 80.0)];
    let bores = METRIC_BORES.iter().filter(|b| b.1 <= 16.0).chain(INCH_BORES.iter().filter(|b| b.1 <= 12.7));
    v.extend(family(HSK_A50, &ers, bores, 70.0));
    // A80: a Ø80 flange takes the Ø78 ER50 nut, so the A100 cut - ER16-
    // ER50 at 100 and every Weldon bore at 90.
    let ers = [(ER16, 100.0), (ER20, 100.0), (ER25, 100.0), (ER32, 100.0), (ER40, 100.0), (ER50, 100.0)];
    v.extend(family(HSK_A80, &ers, METRIC_BORES.iter().chain(INCH_BORES.iter()), 90.0));
    // A125: the A100 cut at 120 - the Ø125 collar needs a longer flare.
    let ers = [(ER16, 120.0), (ER20, 120.0), (ER25, 120.0), (ER32, 120.0), (ER40, 120.0), (ER50, 120.0)];
    v.extend(family(HSK_A125, &ers, METRIC_BORES.iter().chain(INCH_BORES.iter()), 120.0));
    // A40: the E40 flange and collar, so the E40 cut.
    let ers = [(ER11, 70.0), (ER16, 70.0), (ER20, 70.0), (ER25, 70.0)];
    let bores = METRIC_BORES.iter().filter(|b| b.1 <= 12.0).chain(INCH_BORES.iter().filter(|b| b.1 <= 12.7));
    v.extend(family(HSK_A40, &ers, bores, 65.0));
    // E25: ER11 and ER16, and the Ø25 bodies of the 6 mm and 1/4 in bores.
    let ers = [(ER11, 50.0), (ER16, 50.0)];
    let bores = METRIC_BORES.iter().filter(|b| b.1 <= 6.0).chain(INCH_BORES.iter().filter(|b| b.1 <= 6.35));
    v.extend(family(HSK_E25, &ers, bores, 50.0));
    v
}

#[cfg(test)]
#[path = "holder_library_hsk_tests.rs"]
mod tests;
