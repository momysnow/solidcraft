//! Pins for a multi-start thread on the thread mill (#4740): the lead is `starts x pitch`, each start is the same pass ladder turned by `360 / starts` degrees, and the refusals.
//!
//! Provenance: a multi-start screw thread as the public machine-tool
//! handbooks state it (Machinery's Handbook, "Screw thread systems":
//! lead = number of starts x pitch; the starts stand `360 / starts`
//! degrees apart). The fixture is a made-up 2-start M20 x 1.5 thread
//! (lead 3), every expected number worked by hand; the checks are our own.

use crate::cl::{Move, MoveKind, ThreadHand, Toolpath};
use crate::geo2d::Point2;

use super::thread_mill::{thread_mill, ThreadHole, ThreadParams, THREAD_DEPTH_PER_PITCH};
use super::thread_passes::{ThreadPasses, MAX_THREAD_STARTS};

const PITCH: f64 = 1.5;
const LEAD: f64 = 3.0;
/// M20 x 1.5 internal: the drilled wall is the minor circle.
const MINOR_R: f64 = 10.0 - THREAD_DEPTH_PER_PITCH * PITCH;
const CX: f64 = 30.0;
const CY: f64 = -10.0;
const TAU: f64 = std::f64::consts::TAU;

fn m20(rows: u32, external: bool, starts: u8) -> ThreadParams {
    ThreadParams {
        through_run: None,
        holes: vec![ThreadHole {
            xy: Point2::new(CX, CY),
            radius: if external { 10.0 } else { MINOR_R },
            top_z: 0.0,
            floor_z: -12.0,
            stepped: false,
            through: false,
        }],
        pitch: PITCH,
        tool_diameter: 12.0,
        rows,
        infeed: 0.3,
        external,
        hand: ThreadHand::Right,
        climb: true,
        passes: ThreadPasses { starts, ..ThreadPasses::default() },
        clearance_z: 30.0,
        r_z: None,
        retract_z: None,
        feed: 400.0,
        plunge_feed: 120.0,
    }
}

/// The helix's own half-arcs: XY arcs about the feature's axis that
/// travel along it.
fn orbit(path: &Toolpath) -> Vec<Move> {
    path.moves
        .iter()
        .filter(|m| m.arc.is_some_and(|a| (a.center.x - CX).abs() < 1e-9 && (a.center.y - CY).abs() < 1e-9))
        .filter(|m| (m.to.z - m.from.z).abs() > 1e-9)
        .copied()
        .collect()
}

/// Which start a helix point lies on: its height less the height the
/// start-0 helix has at the same angle, in pitches, modulo `starts`.
/// The start-0 helix passes angle zero at `z0`.
fn start_of(x: f64, y: f64, z: f64, z0: f64, rising_ccw: bool, starts: u8) -> u8 {
    let theta = (y - CY).atan2(x - CX).rem_euclid(TAU);
    let turn = if rising_ccw { theta / TAU } else { -theta / TAU };
    let pitches = (z - z0 - LEAD * turn) / PITCH;
    let k = pitches.round();
    assert!((pitches - k).abs() < 1e-5, "the point ({x}, {y}, {z}) is {pitches} pitches off start 0 - on no start");
    (k as i64).rem_euclid(i64::from(starts)) as u8
}

#[test]
fn a_two_start_m20_helix_rises_one_lead_per_turn() {
    for rows in [1, 4] {
        for external in [false, true] {
            let path = thread_mill(&m20(rows, external, 2)).expect("a 2-start thread");
            let helix = orbit(&path);
            assert!(helix.len() >= 4, "two starts post their half-turns");
            for m in &helix {
                // Lead 3: half a lead per half-turn, not half a pitch.
                assert!(((m.to.z - m.from.z).abs() - 1.5).abs() < 1e-9, "{rows} {external}: {m:?}");
                assert_eq!(ThreadHand::of_move(m), Some(ThreadHand::Right));
            }
        }
    }
}

#[test]
fn each_start_is_the_same_ladder_turned_half_a_turn() {
    // By hand, single-form, internal, right-hand climb (counter-clockwise,
    // rising): the lead arcs travel lead / 4 = 0.75, so the helix starts
    // at -12 + 0.75 = -11.25; the span 12 - 0.75 = 11.25 takes
    // ceil(11.25 / 3) = 4 turns, ending at 0.75. Start 0 enters at angle
    // zero (+X), start 1 at 180 degrees (-X), both at -11.25.
    let p = m20(1, false, 2);
    assert!(p.ccw() && p.rising());
    let path = thread_mill(&p).expect("a 2-start thread");
    let helix = orbit(&path);
    let h = THREAD_DEPTH_PER_PITCH * PITCH;
    let n = (h / 0.3).ceil() as usize;
    assert_eq!(n, 3);
    // 2 starts x 3 passes x 4 turns x 2 half-arcs.
    assert_eq!(helix.len(), 2 * n * 4 * 2);
    let mut entries: [Vec<f64>; 2] = [Vec::new(), Vec::new()];
    let mut counts = [0usize; 2];
    for m in &helix {
        let k = start_of(m.to.x, m.to.y, m.to.z, -11.25, true, 2);
        assert_eq!(k, start_of(m.from.x, m.from.y, m.from.z, -11.25, true, 2), "a half-turn stays on its start");
        counts[usize::from(k)] += 1;
        assert!(m.from.z >= -11.25 - 1e-9 && m.to.z <= 0.75 + 1e-9, "{m:?}");
        if (m.from.z + 11.25).abs() < 1e-9 {
            // Where each pass enters its helix: +X for start 0, -X for start 1.
            let want = if k == 0 { 1.0 } else { -1.0 };
            let rho = (m.from.x - CX).hypot(m.from.y - CY);
            assert!(((m.from.x - CX) - want * rho).abs() < 1e-6 && (m.from.y - CY).abs() < 1e-6, "start {k}: {m:?}");
            entries[usize::from(k)].push(rho);
        }
    }
    assert_eq!(counts, [n * 8, n * 8], "each start takes the whole ladder");
    // The same pass ladder on each start: equal steps to the major circle.
    for (k, radii) in entries.iter().enumerate() {
        assert_eq!(radii.len(), n, "start {k}: {radii:?}");
        for (i, got) in radii.iter().enumerate() {
            let want = MINOR_R - 6.0 + h * (i as f64 + 1.0) / n as f64;
            assert!((got - want).abs() < 2e-6, "start {k} pass {i}: {got} vs {want}");
        }
    }
    // The ladder of start 0 is complete before start 1 begins.
    let order: Vec<u8> = helix.iter().map(|m| start_of(m.to.x, m.to.y, m.to.z, -11.25, true, 2)).collect();
    assert!(order.windows(2).filter(|w| w[0] != w[1]).count() == 1, "{order:?}");
}

#[test]
fn a_multi_form_mill_and_a_boss_cut_both_starts() {
    for (rows, external) in [(4, false), (1, true), (4, true)] {
        let p = m20(rows, external, 2);
        let path = thread_mill(&p).expect("a 2-start thread");
        let helix = orbit(&path);
        let z0 = helix.first().map_or(0.0, |m| m.from.z);
        let first = helix.first().copied().expect("a helix");
        // Start 0 is the first ride: its entry is at angle zero.
        assert!(first.from.x > CX && (first.from.y - CY).abs() < 1e-6, "{first:?}");
        let mut counts = [0usize; 2];
        for m in &helix {
            counts[usize::from(start_of(m.to.x, m.to.y, m.to.z, z0, p.ccw() == p.rising(), 2))] += 1;
        }
        assert!(counts[0] > 0 && counts[0] == counts[1], "{rows} {external}: {counts:?}");
        // No move comes nearer the axis than the last pass's centre circle
        // beside a boss, and none leaves it inside a hole: the transfer
        // between the starts cuts nothing.
        let h = p.depth();
        for m in path.moves.iter().filter(|m| m.kind != MoveKind::Rapid && m.arc.is_none()) {
            for t in [0.0, 0.25, 0.5, 0.75, 1.0] {
                let (x, y) = (m.from.x + (m.to.x - m.from.x) * t, m.from.y + (m.to.y - m.from.y) * t);
                let rho = (x - CX).hypot(y - CY);
                if external {
                    assert!(rho >= 10.0 + 6.0 - h - 1e-6, "{rows}: a feed line cuts the boss at {rho}: {m:?}");
                } else {
                    assert!(rho <= MINOR_R - 6.0 + h + 1e-6, "{rows}: a feed line cuts the wall at {rho}: {m:?}");
                }
            }
        }
    }
}

#[test]
fn one_start_is_the_ride_every_thread_had() {
    for (rows, external) in [(1, false), (4, false), (1, true), (4, true)] {
        let one = thread_mill(&m20(rows, external, 1)).expect("a thread");
        for m in orbit(&one) {
            assert!(((m.to.z - m.from.z).abs() - 0.75).abs() < 1e-9, "half a pitch per half-turn: {m:?}");
        }
        assert_eq!(ThreadPasses::default().starts, 1);
    }
}

#[test]
fn the_start_count_is_refused_by_name() {
    let none = format!("{:?}", thread_mill(&m20(1, false, 0)).expect_err("0 starts"));
    assert!(none.contains("0 starts") && none.contains("at least 1"), "{none}");
    let many = format!("{:?}", thread_mill(&m20(1, false, MAX_THREAD_STARTS + 1)).expect_err("too many"));
    assert!(many.contains("starts") && many.contains(&MAX_THREAD_STARTS.to_string()), "{many}");
    // The door without a pitch says the same.
    assert!(ThreadPasses { starts: 0, ..ThreadPasses::default() }.refusal(None, 0.3).is_some());
    // A lead whose run-out stands above the retract plane is refused by name.
    let mut low = m20(1, false, 2);
    low.clearance_z = 0.5;
    let why = format!("{:?}", thread_mill(&low).expect_err("run-out"));
    assert!(why.contains("retract plane"), "{why}");
}
