//! #4696: law (c) and its overhang backstop read a straight move along
//! its whole length. They read only the end point before, so a shank
//! that passed a wall in the middle of a long move was silent.
//! #5698: an arc is read at each point's own Z too. Its points were all
//! read at the end's Z, so a rising helix passed a wall with its shank
//! under the wall's top, unnamed.
//!
//! Provenance: our own fixtures, specced from the Prime Directive and the
//! shop rule that a shank must clear the wall along the whole cut; the
//! first fixture is the audit reproduction of issue #4696. No vendor
//! material.
//!
//! Gate map (#4696): covers camcraft_sim::verify (reach, reach_points,
//! hidden).

use camcraft_sim::cl::{Move, MoveKind, Toolpath};
use camcraft_sim::geo2d::{Loop, Point2, Region};
use camcraft_sim::geometry::{Point3, Triangle, cube};
use camcraft_sim::verify::{Mode, ToolGeom, VerifyContext, Warning, verify};

fn sq(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    let pts = vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)];
    match Loop::new(pts) {
        Ok(l) => l,
        Err(e) => panic!("loop: {e:?}"),
    }
}

fn reg(loops: Vec<Loop>) -> Region {
    match Region::new(loops) {
        Ok(r) => r,
        Err(e) => panic!("region: {e:?}"),
    }
}

fn feed(a: (f64, f64, f64), b: (f64, f64, f64)) -> Move {
    Move::new(MoveKind::Feed, Point3::new(a.0, a.1, a.2), Point3::new(b.0, b.1, b.2), Some(500.0))
}

/// A 10 mm cutter with a 10 mm flute under a 24 mm shank.
fn wide_shank() -> ToolGeom {
    ToolGeom { radius: 5.0, nose_radius: 0.0, flute_len: 10.0, shank_radius: 12.0, shank_len: 40.0, holder_radius: 0.0, holder_len: 0.0 }
}

/// A 200 x 64 pocket round an island X [90, 110], Y [14, 26] that stands
/// to the stock top Z 30. No model: the island is a hole of the region.
fn judge_island(moves: Vec<Move>) -> Vec<Warning> {
    let region = reg(vec![sq(0.0, 0.0, 200.0, 64.0), sq(90.0, 14.0, 110.0, 26.0)]);
    let stock = reg(vec![sq(0.0, 0.0, 200.0, 64.0)]);
    let tool = wide_shank();
    let cx = VerifyContext {
        region: &region,
        stock: Some(&stock),
        model: None,
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: 30.0,
        clearance_z: 40.0,
        gouge_tol: 0.05,
        z_tol: 0.05,
        ..Default::default()
    };
    verify(&Toolpath { moves, ..Toolpath::default() }, &cx)
}

/// A thin stock rib lies inside the current move's future flute sweep.
fn judge_rib(moves: Vec<Move>) -> Vec<Warning> {
    let region = reg(vec![sq(0.0, 0.0, 200.0, 64.0)]);
    let stock = reg(vec![sq(100.0, 29.0, 170.0, 35.0)]);
    let tool = wide_shank();
    let cx = VerifyContext {
        region: &region,
        stock: Some(&stock),
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: 30.0,
        clearance_z: 40.0,
        gouge_tol: 0.05,
        z_tol: 0.05,
        ..Default::default()
    };
    verify(
        &Toolpath {
            moves,
            ..Toolpath::default()
        },
        &cx,
    )
}

/// The shank reaches the standing rib before its flute cuts the rib.
/// Both travel directions must convict, as their 1 mm pieces do.
#[test]
fn an_in_kerf_rib_hits_the_shank_in_both_directions() {
    for (start, sign) in [(20.0, 1.0), (180.0, -1.0)] {
        let pieces = (0..160)
            .map(|k| {
                feed(
                    (start + sign * k as f64, 32.0, 0.0),
                    (start + sign * (k + 1) as f64, 32.0, 0.0),
                )
            })
            .collect();
        let short = judge_rib(pieces);
        assert!(
            short
                .iter()
                .any(|w| matches!(w, Warning::ShankHit { part: false, .. })),
            "{short:?}"
        );
        let long = judge_rib(vec![feed(
            (start, 32.0, 0.0),
            (start + sign * 160.0, 32.0, 0.0),
        )]);
        assert_eq!(
            long,
            vec![Warning::ShankHit { at: 0, part: false }],
            "{long:?}"
        );
    }
}

/// Earlier passes can clear the rib. The current prefix must retain them.
#[test]
fn an_in_kerf_rib_cleared_by_an_earlier_move_is_clean() {
    for (start, sign) in [(20.0, 1.0), (180.0, -1.0)] {
        // At Z 25 the shank is above stock. This pass clears below the
        // next pass's shank bottom (Z 16 + 10).
        let moves = vec![
            feed((start, 32.0, 25.0), (start + sign * 160.0, 32.0, 25.0)),
            feed((start + sign * 160.0, 32.0, 16.0), (start, 32.0, 16.0)),
        ];
        let w = judge_rib(moves);
        assert!(shank_hits(&w).is_empty(), "{w:?}");
    }
}

/// The rib hangs above the flute. Its hidden stock has no cut-plane
/// boundary sample, so only the overhang backstop can see this collision.
#[test]
fn hidden_in_kerf_stock_hits_the_shank_before_the_flute_clears_it() {
    let region = reg(vec![sq(0.0, 0.0, 200.0, 64.0)]);
    let facets = cube(
        Point3::new(100.0, 29.0, 20.0),
        Point3::new(170.0, 35.0, 30.0),
    )
    .facets
    .to_vec();
    // The shank stays below the suspended part (Z 20). It can hit only
    // the hidden stock: its band occupies Z [10, 14].
    let mut tool = wide_shank();
    tool.shank_len = 4.0;
    let cx = VerifyContext {
        region: &region,
        stock: Some(&region),
        model: Some(&facets),
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: 30.0,
        clearance_z: 40.0,
        gouge_tol: 0.05,
        z_tol: 0.05,
        ..Default::default()
    };
    for (start, end) in [(20.0, 180.0), (180.0, 20.0)] {
        let moves = vec![feed((start, 32.0, 0.0), (end, 32.0, 0.0))];
        let w = verify(
            &Toolpath {
                moves,
                ..Toolpath::default()
            },
            &cx,
        );
        assert!(
            w.contains(&Warning::ShankHit { at: 0, part: false }),
            "{w:?}"
        );
    }
}

fn shank_hits(w: &[Warning]) -> Vec<&Warning> {
    w.iter().filter(|w| matches!(w, Warning::ShankHit { .. })).collect()
}

/// The audit reproduction of #4696. The cutter's rim passes 1 mm from the
/// island wall. The shank, 12 mm in radius with its bottom at Z 10, passes
/// 6 mm into the island in the middle of the move. Both ends of the move
/// are 70 mm away.
#[test]
fn audit_f3_shank_only_at_move_end() {
    let w = judge_island(vec![feed((20.0, 32.0, 0.0), (180.0, 32.0, 0.0))]);
    assert!(w.iter().any(|w| matches!(w, Warning::ShankHit { at: 0, part: true })), "{w:?}");
    // The direction of travel does not change the verdict.
    let w = judge_island(vec![feed((180.0, 32.0, 0.0), (20.0, 32.0, 0.0))]);
    assert!(w.iter().any(|w| matches!(w, Warning::ShankHit { at: 0, part: true })), "{w:?}");
}

/// The control of the audit: the move that ends beside the island was
/// always convicted, and one report for a move is all it gets.
#[test]
fn a_move_that_ends_beside_the_island_reports_once() {
    let w = judge_island(vec![feed((20.0, 32.0, 0.0), (100.0, 32.0, 0.0))]);
    assert_eq!(w, vec![Warning::ShankHit { at: 0, part: true }], "{w:?}");
    let w = judge_island(vec![feed((20.0, 32.0, 0.0), (180.0, 32.0, 0.0))]);
    assert_eq!(shank_hits(&w).len(), 1, "one move, one report: {w:?}");
}

/// The same long move at Y 45: the shank's rim stays 7 mm from the island
/// and 7 mm from the pocket wall. Sampling along the move adds no report.
#[test]
fn a_long_move_clear_of_the_island_is_clean() {
    let w = judge_island(vec![feed((20.0, 45.0, 0.0), (180.0, 45.0, 0.0))]);
    assert!(w.is_empty(), "{w:?}");
}

/// A move split into many short moves and the one long move get the same
/// verdict on the island: the long move is convicted, as some short move is.
#[test]
fn a_long_move_and_its_short_pieces_agree() {
    let pieces: Vec<Move> =
        (0..160).map(|k| feed((20.0 + k as f64, 32.0, 0.0), (21.0 + k as f64, 32.0, 0.0))).collect();
    let short = judge_island(pieces);
    assert!(short.iter().any(|w| matches!(w, Warning::ShankHit { part: true, .. })), "{short:?}");
    let long = judge_island(vec![feed((20.0, 32.0, 0.0), (180.0, 32.0, 0.0))]);
    assert!(long.iter().any(|w| matches!(w, Warning::ShankHit { part: true, .. })), "{long:?}");
}

/// A straight ramp is read at each sample's own Z, not at the Z of its
/// end. This ramp starts low beside the island and ends with the shank's
/// bottom above the stock top: its end is clean, its start is not.
#[test]
fn a_rising_ramp_that_leaves_the_island_low_is_a_shank_hit() {
    let w = judge_island(vec![feed((100.0, 32.0, 0.0), (180.0, 32.0, 25.0))]);
    assert!(w.iter().any(|w| matches!(w, Warning::ShankHit { at: 0, part: true })), "{w:?}");
}

/// The twin: this ramp passes the island with the shank's bottom above
/// the stock top (Z 28 + 10) and comes below it (Z < 20) only after
/// X 135, 25 mm past the island. Reading every sample at the end's Z 10
/// would convict it falsely.
#[test]
fn a_falling_ramp_that_passes_the_island_high_has_no_shank_hit() {
    let w = judge_island(vec![feed((100.0, 32.0, 28.0), (180.0, 32.0, 10.0))]);
    assert!(shank_hits(&w).is_empty(), "{w:?}");
}

/// An arc about (100, 80), radius 46, from 240 to 300 degrees. Its
/// middle passes 8 mm from the island's edge: the cutter is clear of the
/// island and the shank stands 4 mm into it. The shank is over the
/// island from 17 to 83 percent of the arc. The tip goes from `z0` to
/// `z1`: one arc (`n` = 0), or `n` straight chords.
fn arc_past_the_island((z0, z1): (f64, f64), n: usize) -> Vec<Move> {
    let at = |f: f64| {
        let t = (240.0 + 60.0 * f).to_radians();
        (100.0 + 46.0 * t.cos(), 80.0 + 46.0 * t.sin(), z0 + (z1 - z0) * f)
    };
    if n == 0 {
        return vec![feed(at(0.0), at(1.0)).with_arc(Point2::new(100.0, 80.0), true)];
    }
    (0..n).map(|k| feed(at(k as f64 / n as f64), at((k + 1) as f64 / n as f64))).collect()
}

/// #5698: an arc is read at each point's own Z, as a straight move is.
/// This arc starts low and ends with the shank's bottom above the stock
/// top. Read at its end's Z it was clean, while the same arc as straight
/// chords was named.
#[test]
fn a_rising_arc_that_passes_the_island_low_is_a_shank_hit() {
    let chords = judge_island(arc_past_the_island((5.0, 25.0), 64));
    assert!(chords.iter().any(|w| matches!(w, Warning::ShankHit { part: true, .. })), "{chords:?}");
    let arc = judge_island(arc_past_the_island((5.0, 25.0), 0));
    assert_eq!(arc, vec![Warning::ShankHit { at: 0, part: true }], "{arc:?}");
}

/// The twin: this arc passes the island with the shank's bottom above
/// the stock top, and comes below it only past the island. Reading every
/// point at the end's Z 15 convicted it falsely. Its chords are clean.
#[test]
fn a_falling_arc_that_passes_the_island_high_has_no_shank_hit() {
    for n in [0, 64] {
        let w = judge_island(arc_past_the_island((60.0, 15.0), n));
        assert!(shank_hits(&w).is_empty(), "{n} chords: {w:?}");
    }
}

/// A level arc reads as it always did: at Z 15 the shank's bottom stands
/// 5 mm under the island's top.
#[test]
fn a_level_arc_past_the_island_is_a_shank_hit() {
    let w = judge_island(arc_past_the_island((15.0, 15.0), 0));
    assert_eq!(w, vec![Warning::ShankHit { at: 0, part: true }], "{w:?}");
}

/// A degenerate straight move gives no panic and no hang. The non-finite
/// moves keep their own refusal, and the sample count of the absurdly long
/// move is bounded.
#[test]
fn a_degenerate_long_move_does_not_panic_or_hang() {
    let w = judge_island(vec![
        feed((20.0, 45.0, 0.0), (f64::INFINITY, 45.0, 0.0)),
        feed((f64::NAN, 45.0, 0.0), (180.0, 45.0, f64::NAN)),
        feed((20.0, 45.0, 0.0), (1.0e300, 45.0, 0.0)),
    ]);
    for at in [0, 1] {
        assert!(w.contains(&Warning::NonFinite { at }), "{w:?}");
    }
}

// --- the overhang backstop (M13.7 B) along a straight move ---

/// The post and ledge of `overhang_laws`: a post X/Y [-5, 5], Z [0, 10]
/// under a ledge X [-5, 15], Y [-5, 5], Z [10, 12]. Stock under the ledge
/// at X (5, 15] is hidden from above.
fn ledge_part(ledge: bool) -> Vec<Triangle> {
    let mut f: Vec<Triangle> = cube(Point3::new(-5.0, -5.0, 0.0), Point3::new(5.0, 5.0, 10.0)).facets.to_vec();
    if ledge {
        f.extend(cube(Point3::new(-5.0, -5.0, 10.0), Point3::new(15.0, 5.0, 12.0)).facets.iter().cloned());
    }
    f
}

/// A floor cut at height `z` along X `x` from Y -25 to Y 25: it passes
/// the ledge in the middle and ends 20 mm past it. The wide shank band
/// (radius 6, Z [cut + 4, cut + 8]) reaches X `x` - 6.
fn judge_ledge(z: f64, x: f64, ledge: bool) -> Vec<Warning> {
    let outer = reg(vec![sq(-40.0, -40.0, 60.0, 60.0)]);
    let facets = ledge_part(ledge);
    let tool = ToolGeom { radius: 3.0, nose_radius: 0.0, flute_len: 4.0, shank_radius: 6.0, shank_len: 4.0, holder_radius: 1.5, holder_len: 1.0 };
    let cx = VerifyContext {
        region: &outer,
        stock: Some(&outer),
        model: Some(&facets),
        tool: &tool,
        mode: Mode::Area,
        stock_top_z: 20.0,
        clearance_z: 30.0,
        gouge_tol: 0.01,
        z_tol: 1e-3,
        ..Default::default()
    };
    let moves = vec![feed((x, -25.0, z), (x, 25.0, z))];
    verify(&Toolpath { moves, ..Toolpath::default() }, &cx)
}

#[test]
fn a_shank_that_passes_under_the_ledge_mid_move_is_a_shank_hit() {
    let w = judge_ledge(0.0, 19.0, true);
    assert_eq!(w, vec![Warning::ShankHit { at: 0, part: false }], "{w:?}");
}

#[test]
fn the_same_pass_clear_of_the_hidden_stock_is_clean() {
    // Above the ledge.
    let w = judge_ledge(12.5, 19.0, true);
    assert!(w.is_empty(), "{w:?}");
    // X 22: the annulus reaches X 16, past the ledge's edge at X 15.
    let w = judge_ledge(0.0, 22.0, true);
    assert!(w.is_empty(), "{w:?}");
    // The bare post hides nothing.
    let w = judge_ledge(0.0, 19.0, false);
    assert!(w.is_empty(), "{w:?}");
}
