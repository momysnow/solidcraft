//! #2909: a sheet whose two faces run side by side, not stitched (a crack
//! inside the sheet), lands as before but with a note that names both faces.
//! Provenance: our own test design; `sheet_inner_gap.step` is hand written
//! for this repo (two squares 0.05 mm apart).
//!
//! Gate map (#2909): covers camcraft_geometry::step,
//! camcraft_kernel::machining_mesh_open.

#![cfg(not(target_arch = "wasm32"))]

use std::path::Path;

use camcraft_geometry::step;

/// The importer's facet budget and its chord cap (mm), as the app passes them.
const BUDGET: usize = 30_000_000;
const CHORD: f64 = 0.005;

#[test]
fn a_sheet_with_an_inner_crack_lands_with_a_named_note() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/models/sheet_gap/sheet_inner_gap.step");
    let bytes = std::fs::read(path).expect("read");
    let read = step::parse_open(&bytes, BUDGET, CHORD).expect("the sheet lands");
    assert!(read.open.is_none(), "a sheet is no partial solid: {:?}", read.open);
    let gap: Vec<&String> = read.notes.iter().filter(|n| n.contains("open sides inside the sheet")).collect();
    assert_eq!(gap.len(), 1, "one note for the one sheet: {:?}", read.notes);
    assert!(gap[0].starts_with("STEP sheet #16: "), "{gap:?}");
    assert!(gap[0].contains("face 1 and face 2"), "{gap:?}");
}
