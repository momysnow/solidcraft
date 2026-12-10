//! Issue #4695: the rest model reads a ramp or a helix by the Z that the
//! tool had along it. Over its span a sloped move proves only its
//! shallower Z, and at its deeper end point the Z of that end. A rapid
//! into the solid stock under the start of a ramp is a rapid in stock;
//! a rapid that stops above the cut floor at the deep end stays clean.
//!
//! Provenance: our own fixtures, from the audit report on #4695 and the
//! shop rule "never traverse through uncut stock"; no vendor material.
//!
//! Gate map (#4695): covers camcraft_sim::verify (rest, rapids).

use camcraft_sim::cl::{ArcMove, Move, MoveKind, Toolpath};
use camcraft_sim::geo2d::{Loop, Point2, Region};
use camcraft_sim::geometry::Point3;
use camcraft_sim::verify::{Mode, ToolGeom, VerifyContext, Warning, verify};

fn sq(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let l = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]);
    match l.and_then(|l| Region::new(vec![l])) {
        Ok(r) => r,
        Err(e) => panic!("square: {e:?}"),
    }
}

fn mv(kind: MoveKind, a: (f64, f64, f64), b: (f64, f64, f64)) -> Move {
    Move {
        rotary: None,
        kind,
        from: Point3::new(a.0, a.1, a.2),
        to: Point3::new(b.0, b.1, b.2),
        feed: if kind == MoveKind::Rapid { None } else { Some(80.0) },
        arc: None,
        axis: None,
    }
}

/// `moves` with a 12 mm flat end mill over a stock box from X -20 to 80
/// and Y -20 to 20, top Z 20, clearance Z 30 (the fixture of #4695).
fn judge(moves: Vec<Move>) -> Vec<Warning> {
    let region = sq(-20.0, -20.0, 80.0, 20.0);
    let tool = ToolGeom {
        radius: 6.0,
        nose_radius: 0.0,
        flute_len: 40.0,
        shank_radius: 6.0,
        shank_len: 20.0,
        holder_radius: 20.0,
        holder_len: 30.0,
    };
    let cx = VerifyContext {
        region: &region,
        stock: Some(&region),
        model: None,
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: 20.0,
        clearance_z: 30.0,
        gouge_tol: 0.05,
        z_tol: 0.05,
        ..Default::default()
    };
    let path = Toolpath { moves, ..Toolpath::default() };
    verify(&path, &cx)
}

fn rapid_in_stock(w: &[Warning], at: usize) -> bool {
    w.iter().any(|w| matches!(w, Warning::RapidInStock { at: a } if *a == at))
}

#[test]
fn a_rapid_into_solid_stock_under_the_start_of_a_ramp_is_a_rapid_in_stock() {
    let w = judge(vec![
        mv(MoveKind::Feed, (10.0, 0.0, 20.0), (50.0, 0.0, 0.0)),
        mv(MoveKind::Rapid, (50.0, 0.0, 0.0), (50.0, 0.0, 30.0)),
        mv(MoveKind::Rapid, (50.0, 0.0, 30.0), (10.0, 0.0, 30.0)),
        mv(MoveKind::Rapid, (10.0, 0.0, 30.0), (10.0, 0.0, 10.0)),
    ]);
    assert!(rapid_in_stock(&w, 3), "the ramp was at Z 20 at X 10, not at Z 0: {w:?}");
}

#[test]
fn the_same_rapid_with_no_ramp_before_it_is_a_rapid_in_stock() {
    let w = judge(vec![mv(MoveKind::Rapid, (10.0, 0.0, 30.0), (10.0, 0.0, 10.0))]);
    assert!(rapid_in_stock(&w, 0), "the control of #4695: {w:?}");
}

#[test]
fn a_rapid_down_over_the_deep_end_of_a_ramp_stays_clean() {
    let w = judge(vec![
        mv(MoveKind::Feed, (10.0, 0.0, 20.0), (50.0, 0.0, 0.0)),
        mv(MoveKind::Rapid, (50.0, 0.0, 0.0), (50.0, 0.0, 30.0)),
        mv(MoveKind::Rapid, (50.0, 0.0, 30.0), (50.0, 0.0, 5.0)),
    ]);
    assert!(!rapid_in_stock(&w, 2), "the tool stood at Z 0 at the deep end: {w:?}");
}

#[test]
fn a_rapid_into_solid_stock_beside_a_helix_is_a_rapid_in_stock() {
    // One helix turn of radius 10 about the origin, from Z 20 to Z 0, as
    // two half turns. At (0, 10) the first half was at Z 15, and within
    // the tool radius never lower than about Z 13. The end-Z reading
    // cleared that column to Z 10, so a rapid to Z 11.5 passed.
    let half = |a: (f64, f64, f64), b: (f64, f64, f64)| {
        let mut m = mv(MoveKind::Feed, a, b);
        m.arc = Some(ArcMove::xy(Point2::new(0.0, 0.0), true));
        m
    };
    let w = judge(vec![
        half((10.0, 0.0, 20.0), (-10.0, 0.0, 10.0)),
        half((-10.0, 0.0, 10.0), (10.0, 0.0, 0.0)),
        mv(MoveKind::Rapid, (10.0, 0.0, 0.0), (10.0, 0.0, 30.0)),
        mv(MoveKind::Rapid, (10.0, 0.0, 30.0), (0.0, 10.0, 30.0)),
        mv(MoveKind::Rapid, (0.0, 10.0, 30.0), (0.0, 10.0, 11.5)),
    ]);
    assert!(rapid_in_stock(&w, 4), "the helix was at Z 15 at (0, 10), not at Z 10: {w:?}");
}

#[test]
fn a_flat_pass_after_the_ramp_still_clears_its_columns() {
    // The ramp and then the level at its floor: the flat pass cleared
    // X 10..50 to Z 0, so the rapid to Z 5 over X 10 is clean.
    let w = judge(vec![
        mv(MoveKind::Feed, (10.0, 0.0, 20.0), (50.0, 0.0, 0.0)),
        mv(MoveKind::Feed, (50.0, 0.0, 0.0), (10.0, 0.0, 0.0)),
        mv(MoveKind::Rapid, (10.0, 0.0, 0.0), (10.0, 0.0, 30.0)),
        mv(MoveKind::Rapid, (10.0, 0.0, 30.0), (10.0, 0.0, 5.0)),
    ]);
    assert!(!rapid_in_stock(&w, 3), "the flat pass cleared X 10 to Z 0: {w:?}");
}

/// #5074's fixture: a 6 mm cutter, a 10 mm-radius shank 5 mm over the
/// tip and a 12 mm holder 15 mm over it, over a stock that is only a
/// 1 mm-wide rib on the path, top Z 100.
fn judge_ramp_run(moves: Vec<Move>) -> Vec<Warning> {
    let region = sq(-20.0, -20.0, 80.0, 20.0);
    let stock = sq(8.05, -1.0, 9.05, 1.0);
    let tool = ToolGeom {
        radius: 6.0,
        nose_radius: 0.0,
        flute_len: 5.0,
        shank_radius: 10.0,
        shank_len: 10.0,
        holder_radius: 12.0,
        holder_len: 20.0,
    };
    let cx = VerifyContext {
        region: &region,
        stock: Some(&stock),
        model: None,
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: 100.0,
        clearance_z: 110.0,
        gouge_tol: 0.05,
        z_tol: 0.05,
        ..Default::default()
    };
    let path = Toolpath { moves, ..Toolpath::default() };
    verify(&path, &cx)
}

/// #5074: the run-so-far chord of the current move read at the CURRENT
/// sample's Z (#4709) hides a ramp's own shoulder from law (c). One
/// steep ramp from the stock top, 2 mm of Z for each mm of X; the rib's
/// samples stand on the path at X 8..9, so the shank's annulus holds
/// them only behind a tip past X 15 - and there the deeper-Z reading
/// claims the rib cut to that tip's Z, while the rib's crest at a
/// station `d` behind the tip stands at the Z the tool had `d` earlier.
/// Read at the run's shallower Z, the crest stands and the shank,
/// 5 mm over the tip, meets it from X 17.5 on.
#[test]
fn a_ramp_s_run_chord_read_at_its_own_deeper_z_passes_the_shoulder_the_shallower_reading_convicts() {
    let w = judge_ramp_run(vec![mv(MoveKind::Feed, (0.0, 0.0, 100.0), (23.0, 0.0, 54.0))]);
    assert!(
        w.iter().any(|w| matches!(w, Warning::ShankHit { at: 0, part: false })),
        "the ramp's crest stands above the shank behind the tip: {w:?}"
    );
}
