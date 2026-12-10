//! #2976 at the importer: a model whose edges lie off their surfaces by
//! more than the chord, in a file that states a tolerance, is meshed at a
//! coarser tolerance (twice the stated one, never over 0.02 mm), and the
//! importer hands out that chord (reduced fidelity, #864) with a note in
//! plain words. A file that states no tolerance is refused as before, and
//! the tracked fixtures keep the chord cap.
//! Fixtures (our own, testdata/models/edge_gap/*.step, generated): a box
//! whose top is a B-spline tilted by the gap while its top edges stay flat.
//! Provenance: our own fixtures, written from ISO 10303-21/-42.
//!
//! Gate map (#2976, #4632): covers camcraft_geometry::step (the looser mesh,
//! the first pass at the chord cap, the chord cap guard).

#![cfg(not(target_arch = "wasm32"))]

use std::path::Path;

use camcraft_geometry::step::{self, StepError};

/// The importer's facet budget and its chord cap (mm), as the app passes them.
const BUDGET: usize = 30_000_000;
const CHORD: f64 = 0.005;

fn read(name: &str) -> Result<step::StepMesh, StepError> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/models").join(name);
    let data = std::fs::read(&path).expect("fixture");
    step::parse_open(&data, BUDGET, CHORD)
}

#[test]
fn a_gap_under_the_cap_meshes_coarser_with_a_plain_note() {
    let m = read("edge_gap/edge_gap_018_stated_010.step").expect("imports at reduced fidelity");
    assert!((m.chord_mm - 0.02).abs() <= 1e-12, "chord {}", m.chord_mm);
    assert!(m.deviation_mm <= m.chord_mm, "deviation {}", m.deviation_mm);
    assert!(m.open.is_none());
    assert_eq!(
        m.notes.first().map(String::as_str),
        Some(
            "This file's edges sit up to 0.018 mm off their surfaces. The file states a tolerance of 0.010 mm. \
             The model is used at reduced accuracy (0.020 mm)."
        ),
        "{:?}",
        m.notes
    );
    assert!(m.loosened);
}

#[test]
fn an_inch_file_meshes_at_twice_its_converted_tolerance() {
    let m = read("edge_gap/edge_gap_inch_014.step").expect("imports at reduced fidelity");
    assert!((m.chord_mm - 0.01524).abs() <= 1e-9, "chord {}", m.chord_mm);
    assert!(m.loosened);
    assert!(m.notes.first().is_some_and(|n| n.ends_with("reduced accuracy (0.015 mm).")), "{:?}", m.notes);
}

#[test]
fn without_a_stated_tolerance_or_a_measured_gap_there_is_no_looser_mesh() {
    // Since solidcore fa67b3f5 (#3767) edge_gap_021_stated_5mm.step is refused
    // at the read by the kernel's gap check (the second list), not at the
    // chord by the mesh: the cap stays at 0.02 mm, not at twice 5 mm.
    let file = "edge_gap/edge_gap_009_unstated.step";
    match read(file) {
        Ok(m) => panic!("{file} must be refused, meshed at {} mm", m.chord_mm),
        Err(e) => {
            let s = e.to_string();
            assert!(s.contains("capped at") && s.contains("tolerance 5e-3 mm"), "{file}: {s}");
        }
    }
    for file in [
        "edge_gap/edge_gap_021_stated_010.step",
        "edge_gap/edge_gap_021_stated_5mm.step",
        "edge_gap/edge_gap_011_unstated.step",
        "bspline_discontinuous.step",
    ] {
        let s = read(file).map(|m| m.chord_mm).expect_err(file).to_string();
        assert!(s.contains("off the face's surface, over the cap of"), "{file}: {s}");
    }
    let s = read("edge_gap/edge_gap_021_stated_5mm.step").map(|m| m.chord_mm).expect_err("5 mm").to_string();
    assert!(s.contains("over the cap of 0.02 mm; the file states a tolerance of 5 mm"), "{s}");
}

#[test]
fn the_tracked_fixtures_keep_the_chord_cap() {
    for file in ["fig8.step", "fillet_corner.step", "bar_cross_holes.step", "twisted_flank.step"] {
        let m = read(file).unwrap_or_else(|e| panic!("{file}: {e}"));
        assert!((m.chord_mm - CHORD).abs() <= 1e-12, "{file}: chord {}", m.chord_mm);
        assert!(!m.notes.iter().any(|n| n.contains("reduced accuracy")), "{file}: {:?}", m.notes);
        assert!(!m.loosened, "{file}");
    }
}

/// #4632: the first pass is always at the chord cap, and only its refusal
/// loosens the chord. The fixture's widest edge gap is 0.018 mm and it
/// states 0.010 mm, so its edge-gap chord is 0.02 mm. Under the gap the fine
/// pass is refused and the import loosens; at or over the gap the fine pass
/// meshes and keeps the cap. The chords that the mesher planned at, read
/// from its `plan made` debug lines, show the order: the cap first, then
/// the edge-gap chord. The removed early start planned at 0.02 mm first,
/// without the fine pass.
#[test]
fn the_first_pass_is_at_the_chord_cap_and_only_its_refusal_loosens() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/models/edge_gap/edge_gap_018_stated_010.step");
    let data = std::fs::read(&path).expect("fixture");
    for cap in [0.005, 0.0179] {
        let (got, planned) = planned_chords(|| step::parse_open(&data, BUDGET, cap));
        let m = got.unwrap_or_else(|e| panic!("{cap}: {e}"));
        assert!((m.chord_mm - 0.02).abs() <= 1e-12 && m.loosened, "{cap}: chord {} loosened {}", m.chord_mm, m.loosened);
        assert!(m.notes.first().is_some_and(|n| n.ends_with("reduced accuracy (0.020 mm).")), "{cap}: {:?}", m.notes);
        assert_eq!(planned.first().map(|c| c.to_bits()), Some(cap.to_bits()), "{cap}: the fine pass comes first: {planned:?}");
        assert_eq!(planned.last().map(|c| c.to_bits()), Some(0.02_f64.to_bits()), "{cap}: {planned:?}");
    }
    for cap in [0.018, 0.019, 0.02] {
        let (got, planned) = planned_chords(|| step::parse_open(&data, BUDGET, cap));
        assert!(planned.iter().all(|c| *c <= cap), "{cap}: never planned over the cap: {planned:?}");
        let m = got.unwrap_or_else(|e| panic!("{cap}: {e}"));
        assert_eq!(m.chord_mm.to_bits(), cap.to_bits(), "{cap}: chord {}", m.chord_mm);
        assert!(!m.loosened && !m.file_tolerance, "{cap}");
        assert!(m.deviation_mm <= cap, "{cap}: deviation {}", m.deviation_mm);
        assert!(!m.notes.iter().any(|n| n.contains("reduced accuracy")), "{cap}: {:?}", m.notes);
    }
}

/// #4632: a chord cap that is not a finite positive length is refused by
/// name before any pass, in each entry point. Before the guard, the early
/// loose start meshed such a request at 0.02 mm.
#[test]
fn a_chord_cap_that_is_not_a_finite_positive_length_is_refused() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/models/edge_gap/edge_gap_018_stated_010.step");
    let data = std::fs::read(&path).expect("fixture");
    for cap in [0.0, -0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for (entry, got) in [
            ("parse", step::parse(&data, BUDGET, cap)),
            ("parse_open", step::parse_open(&data, BUDGET, cap)),
            ("parse_open_assuming", step::parse_open_assuming(&data, BUDGET, cap, Some(1.0))),
        ] {
            match got {
                Ok(m) => panic!("{entry} {cap}: meshed at {} mm", m.chord_mm),
                Err(StepError::Refused(s)) => {
                    assert!(s.contains("is refused (not a finite positive length)"), "{entry} {cap}: {s}")
                }
                Err(e) => panic!("{entry} {cap}: {e}"),
            }
        }
    }
}

/// The result of `run` and the chords (mm) that the mesher planned at, in
/// order, from its `plan made` debug lines on this thread. One global
/// subscriber writes each line into a buffer of the thread that emits it:
/// a scoped subscriber missed the lines when the other tests of this binary
/// ran in parallel (the callsite interest is global).
fn planned_chords<T>(run: impl FnOnce() -> T) -> (T, Vec<f64>) {
    use std::cell::RefCell;
    use std::sync::OnceLock;
    thread_local! {
        static CAPTURE: RefCell<Option<Vec<u8>>> = const { RefCell::new(None) };
    }
    struct ThreadBuf;
    impl std::io::Write for ThreadBuf {
        fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
            CAPTURE.with(|c| {
                if let Some(v) = c.borrow_mut().as_mut() {
                    v.extend_from_slice(b);
                }
            });
            Ok(b.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    static INIT: OnceLock<()> = OnceLock::new();
    INIT.get_or_init(|| {
        let subscriber = tracing_subscriber::fmt()
            .with_max_level(tracing::Level::DEBUG)
            .with_ansi(false)
            .with_writer(|| ThreadBuf)
            .finish();
        tracing::subscriber::set_global_default(subscriber).expect("one global subscriber in this test binary");
    });
    CAPTURE.with(|c| *c.borrow_mut() = Some(Vec::new()));
    let out = run();
    let bytes = CAPTURE.with(|c| c.borrow_mut().take()).unwrap_or_default();
    let text = String::from_utf8(bytes).expect("utf-8 log");
    let chords = text
        .lines()
        .filter(|l| l.contains("plan made"))
        .filter_map(|l| l.split_once("chord ")?.1.split_once(" mm")?.0.parse::<f64>().ok())
        .collect();
    (out, chords)
}
