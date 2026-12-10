//! #3919: the HSK holders match the recorded table
//! (docs/decisions/3919-standard-holders.md), draw the collar whole at
//! the flange diameter, and top out at the plane face - the gauge line.

use super::super::{find, library, HolderEntry, WELDON_SCREW};
use super::*;
use crate::spun::SpunProfile;

fn entry(name: &str) -> HolderEntry {
    find(name).expect("a library entry")
}

fn close(a: &[(f64, f64)], b: &[(f64, f64)]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(p, q)| (p.0 - q.0).abs() < 1e-9 && (p.1 - q.1).abs() < 1e-9)
}

fn hsk() -> Vec<HolderEntry> {
    library().into_iter().filter(|e| e.taper.is_some_and(|t| t.name.starts_with("HSK-"))).collect()
}

/// The HSK ER and Weldon entries: the shrink-fit chucks are pinned in
/// holder_library_shrink_tests.rs and holder_library_shrink_hsk_tests.rs,
/// the hydraulic chucks (#3919 slice 9) in holder_library_hydraulic_tests.rs.
fn er_weldon() -> Vec<HolderEntry> {
    hsk().into_iter().filter(|e| !matches!(e.clamp, super::super::Clamp::Shrink { .. } | super::super::Clamp::Hydraulic { .. })).collect()
}

/// The dimension table, as recorded (mm): d1, f1, d2; no standoff.
#[test]
fn the_hsk_tapers_match_the_recorded_table() {
    let row = |t: Taper| (t.name, t.flange_d, t.flange_t, t.gauge_d, t.standoff, t.ring);
    assert_eq!(row(HSK_A63), ("HSK-A63", 63.0, 26.0, 48.0, 0.0, "flange"));
    assert_eq!(row(HSK_F63), ("HSK-F63", 63.0, 26.0, 38.0, 0.0, "flange"));
    assert_eq!(row(HSK_E40), ("HSK-E40", 40.0, 20.0, 30.0, 0.0, "flange"));
    assert_eq!(row(HSK_E32), ("HSK-E32", 32.0, 20.0, 24.0, 0.0, "flange"));
}

/// Each HSK size lists the ER chucks and Weldon bores its flange
/// carries, at the recorded default gauge lengths.
#[test]
fn the_hsk_entries_are_listed() {
    // The shrink-fit chucks (#3919, second slice) are counted in
    // holder_library_shrink_tests.rs, the hydraulic chucks (slice 9) in
    // holder_library_hydraulic_tests.rs.
    let count = |t: &str| er_weldon().iter().filter(|e| e.taper.is_some_and(|x| x.name == t)).count();
    assert_eq!((count("HSK-A63"), count("HSK-F63"), count("HSK-E40"), count("HSK-E32")), (5 + 11, 5 + 11, 4 + 7, 3 + 3));
    for (name, gauge) in [
        ("HSK-A63 ER32", 100.0),
        ("HSK-A63 ER40", 100.0),
        ("HSK-A63 Weldon 20 mm", 80.0),
        ("HSK-F63 ER16", 100.0),
        ("HSK-F63 Weldon 3/4 in", 80.0),
        ("HSK-E40 ER11", 70.0),
        ("HSK-E40 ER25", 70.0),
        ("HSK-E40 Weldon 12 mm", 65.0),
        ("HSK-E40 Weldon 1/2 in", 65.0),
        ("HSK-E32 ER20", 60.0),
        ("HSK-E32 Weldon 8 mm", 60.0),
        ("HSK-E32 Weldon 1/4 in", 60.0),
    ] {
        assert_eq!(entry(name).gauge_len, gauge, "{name}");
    }
    assert!(find("HSK-E32 ER25").is_err() && find("HSK-E40 ER32").is_err());
}

/// HSK-A63 ER32, point by point: nut, body, 45-degree flare to the
/// collar's front face (26 below the plane face), the Ø63 collar up to
/// the plane face - the gauge line - and nothing above it.
#[test]
fn the_hsk_a63_er32_outline_is_the_table() {
    let e = entry("HSK-A63 ER32");
    let zr: Vec<(f64, f64)> = e.points(40.0, 100.0).expect("draws").iter().map(|p| (p.z, p.r)).collect();
    let want = [
        (40.0, 0.0),
        (40.0, 25.0),   // nut face, Ø50
        (62.5, 25.0),   // nut top, 22.5 long
        (107.5, 25.0),  // body up to the flare foot: 6.5 below the collar
        (114.0, 31.5),  // the collar's front face, Ø63
        (140.0, 31.5),  // the plane face: the gauge line
        (140.0, 0.0),
    ];
    assert!(close(&zr, &want), "{zr:?}");
    assert!((e.min_gauge() - (26.0 + 22.5 + 6.5)).abs() < 1e-9);
}

/// A nut or body wider than a small HSK flange steps in to the collar,
/// never under it: HSK-E32 ER20 (Ø35 nut on a Ø32 collar) and HSK-E40
/// Weldon 12 mm (Ø42 body plus the screw allowance on a Ø40 collar).
#[test]
fn a_nose_wider_than_the_collar_steps_in_to_it() {
    let zr: Vec<(f64, f64)> = entry("HSK-E32 ER20").points(20.0, 60.0).expect("draws").iter().map(|p| (p.z, p.r)).collect();
    let want = [(20.0, 0.0), (20.0, 17.5), (39.5, 17.5), (60.0, 17.5), (60.0, 16.0), (80.0, 16.0), (80.0, 0.0)];
    assert!(close(&zr, &want), "{zr:?}");
    let r = 21.0 + WELDON_SCREW;
    let zr: Vec<(f64, f64)> = entry("HSK-E40 Weldon 12 mm").points(0.0, 65.0).expect("draws").iter().map(|p| (p.z, p.r)).collect();
    assert!(close(&zr, &[(0.0, 0.0), (0.0, r), (45.0, r), (45.0, 20.0), (65.0, 20.0), (65.0, 0.0)]), "{zr:?}");
}

/// Every HSK entry is a closed, valid spun profile whose top is the
/// plane face at the collar's radius, at its default and its shortest
/// gauge length.
#[test]
fn every_hsk_profile_tops_out_at_the_plane_face() {
    for e in hsk() {
        let t = e.taper.expect("filtered");
        for (nose, gauge) in [(25.0, e.gauge_len), (0.0, e.min_gauge())] {
            let pts = e.points(nose, gauge).unwrap_or_else(|err| panic!("{}: {err}", e.name()));
            let s = SpunProfile::new(pts.clone()).unwrap_or_else(|err| panic!("{}: {err}", e.name()));
            let collar = pts.iter().rev().nth(1).map(|p| (p.z, p.r));
            assert_eq!(collar, Some((nose + gauge, t.flange_d * 0.5)), "{}: the collar reaches the plane face", e.name());
            assert!(s.max_radius() >= t.flange_d * 0.5, "{}", e.name());
        }
    }
}

/// #3919 slice 6 (docs/decisions/3919-standard-holders-6.md): HSK-A100
/// and HSK-A50 as recorded (mm): d1, f1, d2; no standoff.
#[test]
fn the_hsk_a100_and_a50_match_the_recorded_table() {
    let row = |t: Taper| (t.name, t.flange_d, t.flange_t, t.gauge_d, t.standoff, t.ring);
    assert_eq!(row(HSK_A100), ("HSK-A100", 100.0, 29.0, 75.0, 0.0, "flange"));
    assert_eq!(row(HSK_A50), ("HSK-A50", 50.0, 26.0, 38.0, 0.0, "flange"));
}

/// HSK-A100 takes the BT50 cut (ER16-ER50 and every Weldon bore, at
/// 100); HSK-A50 the SK30 cut (ER16-ER32 at 80, the bores up to 16 mm
/// and 1/2 in at 70). Neither has a shrink-fit chuck yet.
#[test]
fn the_hsk_a100_and_a50_entries_are_listed() {
    let names = |t: &str| er_weldon().iter().filter(|e| e.taper.is_some_and(|x| x.name == t)).map(|e| e.name()).collect::<Vec<_>>();
    let a100 = [
        "ER16", "ER20", "ER25", "ER32", "ER40", "ER50", "Weldon 6 mm", "Weldon 8 mm", "Weldon 10 mm", "Weldon 12 mm", "Weldon 16 mm",
        "Weldon 20 mm", "Weldon 1/4 in", "Weldon 3/8 in", "Weldon 1/2 in", "Weldon 5/8 in", "Weldon 3/4 in",
    ];
    assert_eq!(names("HSK-A100"), a100.map(|n| format!("HSK-A100 {n}")));
    let a50 = ["ER16", "ER20", "ER25", "ER32", "Weldon 6 mm", "Weldon 8 mm", "Weldon 10 mm", "Weldon 12 mm", "Weldon 16 mm", "Weldon 1/4 in", "Weldon 3/8 in", "Weldon 1/2 in"];
    assert_eq!(names("HSK-A50"), a50.map(|n| format!("HSK-A50 {n}")));
    for e in er_weldon().iter().filter(|e| e.taper == Some(HSK_A100)) {
        assert_eq!(e.gauge_len, 100.0, "{}", e.name());
    }
    for e in er_weldon().iter().filter(|e| e.taper == Some(HSK_A50)) {
        let want = if matches!(e.clamp, super::super::Clamp::Er(_)) { 80.0 } else { 70.0 };
        assert_eq!(e.gauge_len, want, "{}", e.name());
    }
    for gone in ["HSK-A50 ER40", "HSK-A50 ER50", "HSK-A50 Weldon 20 mm", "HSK-A50 Weldon 5/8 in", "HSK-A100 ER11"] {
        assert!(find(gone).is_err(), "{gone}");
    }
}

/// HSK-A100 ER32 and HSK-A50 ER25, point by point: nut, body, 45-degree
/// flare to the collar's front face (29 / 26 below the plane face), the
/// collar at d1 up to the plane face - the gauge line.
#[test]
fn the_hsk_a100_and_a50_outlines_are_the_table() {
    let zr: Vec<(f64, f64)> = entry("HSK-A100 ER32").points(40.0, 100.0).expect("draws").iter().map(|p| (p.z, p.r)).collect();
    let want = [(40.0, 0.0), (40.0, 25.0), (62.5, 25.0), (86.0, 25.0), (111.0, 50.0), (140.0, 50.0), (140.0, 0.0)];
    assert!(close(&zr, &want), "{zr:?}");
    assert!((entry("HSK-A100 ER32").min_gauge() - (29.0 + 22.5 + 25.0)).abs() < 1e-9);
    let zr: Vec<(f64, f64)> = entry("HSK-A50 ER25").points(0.0, 80.0).expect("draws").iter().map(|p| (p.z, p.r)).collect();
    let want = [(0.0, 0.0), (0.0, 21.0), (20.0, 21.0), (50.0, 21.0), (54.0, 25.0), (80.0, 25.0), (80.0, 0.0)];
    assert!(close(&zr, &want), "{zr:?}");
}

/// #3919 slice 7 (docs/decisions/3919-standard-holders-7.md): HSK-A80,
/// HSK-A125, HSK-A40 and HSK-E25 as recorded (mm): d1, f1, d2; no
/// standoff.
#[test]
fn the_hsk_a80_a125_a40_and_e25_match_the_recorded_table() {
    let row = |t: Taper| (t.name, t.flange_d, t.flange_t, t.gauge_d, t.standoff, t.ring);
    assert_eq!(row(HSK_A80), ("HSK-A80", 80.0, 26.0, 60.0, 0.0, "flange"));
    assert_eq!(row(HSK_A125), ("HSK-A125", 125.0, 29.0, 95.0, 0.0, "flange"));
    assert_eq!(row(HSK_A40), ("HSK-A40", 40.0, 20.0, 30.0, 0.0, "flange"));
    assert_eq!(row(HSK_E25), ("HSK-E25", 25.0, 10.0, 19.0, 0.0, "flange"));
}

/// HSK-A80 and HSK-A125 take the A100 cut (ER16-ER50, every Weldon
/// bore; A80 at 100 / 90, A125 at 120); HSK-A40 the E40 cut (ER11-ER25
/// at 70, the bores up to 12 mm and 1/2 in at 65); HSK-E25 ER11, ER16
/// and the 6 mm and 1/4 in bores, at 50. None has a shrink-fit chuck yet,
/// and HSK-E50 and HSK-F80 are not in the library.
#[test]
fn the_hsk_a80_a125_a40_and_e25_entries_are_listed() {
    let names = |t: &str| er_weldon().iter().filter(|e| e.taper.is_some_and(|x| x.name == t)).map(|e| e.name()).collect::<Vec<_>>();
    let big = [
        "ER16", "ER20", "ER25", "ER32", "ER40", "ER50", "Weldon 6 mm", "Weldon 8 mm", "Weldon 10 mm", "Weldon 12 mm", "Weldon 16 mm",
        "Weldon 20 mm", "Weldon 1/4 in", "Weldon 3/8 in", "Weldon 1/2 in", "Weldon 5/8 in", "Weldon 3/4 in",
    ];
    assert_eq!(names("HSK-A80"), big.map(|n| format!("HSK-A80 {n}")));
    assert_eq!(names("HSK-A125"), big.map(|n| format!("HSK-A125 {n}")));
    let a40 = ["ER11", "ER16", "ER20", "ER25", "Weldon 6 mm", "Weldon 8 mm", "Weldon 10 mm", "Weldon 12 mm", "Weldon 1/4 in", "Weldon 3/8 in", "Weldon 1/2 in"];
    assert_eq!(names("HSK-A40"), a40.map(|n| format!("HSK-A40 {n}")));
    let e25 = ["ER11", "ER16", "Weldon 6 mm", "Weldon 1/4 in"];
    assert_eq!(names("HSK-E25"), e25.map(|n| format!("HSK-E25 {n}")));
    let er = |e: &HolderEntry| matches!(e.clamp, super::super::Clamp::Er(_));
    for (t, er_len, weldon_len) in [(HSK_A80, 100.0, 90.0), (HSK_A125, 120.0, 120.0), (HSK_A40, 70.0, 65.0), (HSK_E25, 50.0, 50.0)] {
        for e in er_weldon().iter().filter(|e| e.taper == Some(t)) {
            assert_eq!(e.gauge_len, if er(e) { er_len } else { weldon_len }, "{}", e.name());
            assert!(e.min_gauge() <= e.gauge_len, "{} draws at its default length", e.name());
        }
    }
    for gone in [
        "HSK-A80 ER11",
        "HSK-A125 ER11",
        "HSK-A40 ER32",
        "HSK-A40 Weldon 16 mm",
        "HSK-A40 Weldon 5/8 in",
        "HSK-E25 ER20",
        "HSK-E25 Weldon 8 mm",
        "HSK-E25 Weldon 3/8 in",
        "HSK-A125 Shrink 12 mm",
        "HSK-E25 Shrink 6 mm",
        "HSK-E50 ER16",
        "HSK-F80 ER32",
    ] {
        assert!(find(gone).is_err(), "{gone}");
    }
}

/// HSK-A80 ER40, HSK-A125 ER50, HSK-A40 ER20 and HSK-E25 ER11, point by
/// point: nut, body, 45-degree flare to the collar's front face (f1
/// below the plane face), the collar at d1 up to the plane face - the
/// gauge line.
#[test]
fn the_hsk_a80_a125_a40_and_e25_outlines_are_the_table() {
    let zr = |name: &str, gauge: f64| -> Vec<(f64, f64)> { entry(name).points(0.0, gauge).expect("draws").iter().map(|p| (p.z, p.r)).collect() };
    let a80 = zr("HSK-A80 ER40", 100.0);
    let want = [(0.0, 0.0), (0.0, 31.5), (29.0, 31.5), (65.5, 31.5), (74.0, 40.0), (100.0, 40.0), (100.0, 0.0)];
    assert!(close(&a80, &want), "{a80:?}");
    assert!((entry("HSK-A80 ER40").min_gauge() - (26.0 + 29.0 + 8.5)).abs() < 1e-9);
    let a125 = zr("HSK-A125 ER50", 120.0);
    let want = [(0.0, 0.0), (0.0, 39.0), (40.0, 39.0), (67.5, 39.0), (91.0, 62.5), (120.0, 62.5), (120.0, 0.0)];
    assert!(close(&a125, &want), "{a125:?}");
    let a40 = zr("HSK-A40 ER20", 70.0);
    let want = [(0.0, 0.0), (0.0, 17.5), (19.5, 17.5), (47.5, 17.5), (50.0, 20.0), (70.0, 20.0), (70.0, 0.0)];
    assert!(close(&a40, &want), "{a40:?}");
    let e25 = zr("HSK-E25 ER11", 50.0);
    let want = [(0.0, 0.0), (0.0, 11.0), (11.5, 11.0), (38.5, 11.0), (40.0, 12.5), (50.0, 12.5), (50.0, 0.0)];
    assert!(close(&e25, &want), "{e25:?}");
}
