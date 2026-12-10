//! #5671: the entry of 2D Adaptive in a plain pocket. The helix bore is cut
//! first. The lap that follows it removes the last pitch of the helix as a
//! ramp ring, in one flat pass. The planner reads the bore as cut to full
//! depth, so it does not see that lap. Fixture: the pocket of the report
//! (a smaller 50 x 34 mm pocket, corner radius 8 mm, for the debug test
//! budget) with a 12.7 mm flat tool.
//!
//! Gate map: covers camcraft_motion::machining2d (pocket_hsm, adaptive).
//! Provenance: our own measure of the contact angle (`common/law_measure`).

use camcraft_motion::cl::{Move, MoveKind, Toolpath};
use camcraft_motion::entry::Entry3D;
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::links::Links;
use camcraft_motion::machining2d::{PocketParams, PocketStrategy, pocket};

const D: f64 = 12.7;
const TOP: f64 = 0.0;
const FLOOR: f64 = -4.03;
/// A level so shallow that the cap pitch is below any minimum.
const SHALLOW: f64 = -0.05;

fn pocket_region() -> Region {
    let (w, h, r) = (50.0, 34.0, 8.0);
    let mut pts = Vec::new();
    for (cx, cy, a0) in [(w - r, r, -90.0), (w - r, h - r, 0.0), (r, h - r, 90.0), (r, r, 180.0)] {
        for k in 0..=8 {
            let a = (a0 + f64::from(k) * 10.0_f64).to_radians();
            pts.push(Point2::new(cx + r * a.cos(), cy + r * a.sin()));
        }
    }
    Region::new(vec![Loop::new(pts).expect("loop")]).expect("region")
}

fn params(load: f64, floor: f64, pitch: f64) -> PocketParams {
    let mut links = Links::PLANAR;
    links.approach.helix_pitch = pitch;
    links.helix_pitch = pitch;
    PocketParams {
        tool_diameter: D,
        stepover: 3.0,
        stock_to_leave: 0.0,
        clearance_z: 2.0,
        retract_z: Some(1.0),
        top_z: TOP,
        bottom_z: floor,
        stepdown: 25.4,
        feed: 1482.0,
        plunge_feed: 300.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        entry: Entry3D::Helix,
        helix_radius: 2.54,
        optimal_load: load,
        blend_turns: false,
        blend_radius: None,
        links,
    }
}

/// The planner's own cap: the least overload it cuts is twice the load
/// (`OVERLOAD_CAP` of the adaptive planner).
const OVERLOAD_CAP: f64 = 2.0;

/// The entry of the path: the helix down, and the flat moves that stay on
/// the circle of the helix after it (the closing lap).
fn entry_of(path: &Toolpath) -> (Toolpath, Point2, usize) {
    let helix = path.moves.iter().position(|m| m.arc.is_some() && m.to.z < m.from.z).expect("a helix entry");
    let c = path.moves[helix].arc.expect("arc").center;
    let r0 = (path.moves[helix].to.x - c.x).hypot(path.moves[helix].to.y - c.y);
    let on_circle = |m: &Move| ((m.to.x - c.x).hypot(m.to.y - c.y) - r0).abs() < 1e-3;
    let mut end = helix;
    while end + 1 < path.moves.len() {
        let m = &path.moves[end + 1];
        let helix_leg = m.arc.is_some() && m.to.z < m.from.z;
        let lap_leg = m.kind != MoveKind::Rapid && (m.to.z - m.from.z).abs() < 1e-9 && on_circle(m);
        if !(helix_leg || lap_leg) {
            break;
        }
        end += 1;
    }
    let mut cut = path.clone();
    cut.moves.truncate(end + 1);
    let last_helix = (helix..=end).rev().find(|&i| path.moves[i].arc.is_some() && path.moves[i].to.z < path.moves[i].from.z).unwrap_or(helix);
    let _ = last_helix;
    (cut, c, end + 1 - helix)
}

/// Points on a move, a quarter of a cell apart at most, with the end:
/// (x, y, z).
fn sample(m: &Move, step: f64) -> Vec<(f64, f64, f64)> {
    let (a, b) = (m.from, m.to);
    let (len, a0, sweep, c, rad) = match m.arc {
        Some(arc) => {
            let c = arc.center;
            let (a0, a1) = ((a.y - c.y).atan2(a.x - c.x), (b.y - c.y).atan2(b.x - c.x));
            let mut s = a1 - a0;
            if arc.ccw {
                while s <= 1e-12 {
                    s += std::f64::consts::TAU;
                }
            } else {
                while s >= -1e-12 {
                    s -= std::f64::consts::TAU;
                }
            }
            let rad = (a.x - c.x).hypot(a.y - c.y);
            (s.abs() * rad, a0, s, c, rad)
        }
        None => ((b.x - a.x).hypot(b.y - a.y), 0.0, 0.0, Point2::new(0.0, 0.0), 0.0),
    };
    let n = ((len / step).ceil() as usize).max(1);
    (1..=n)
        .map(|k| {
            let t = k as f64 / n as f64;
            let z = a.z + (b.z - a.z) * t;
            if m.arc.is_some() {
                (c.x + rad * (a0 + sweep * t).cos(), c.y + rad * (a0 + sweep * t).sin(), z)
            } else {
                (a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, z)
            }
        })
        .collect()
}

/// The stock volume that each flat move of the lap takes, per mm of its
/// length (mm3 per mm), on a height map of the entry (cells of 0.2 mm).
fn lap_volumes(entry: &Toolpath, centre: Point2) -> Vec<f64> {
    const CELL: f64 = 0.2;
    let reach = D + 4.0;
    let n = (2.0 * reach / CELL) as usize;
    let mut h = vec![TOP; n * n];
    let rr = D * 0.5;
    let mut out = Vec::new();
    for m in entry.moves.iter().filter(|m| m.kind != MoveKind::Rapid) {
        let flat = (m.to.z - m.from.z).abs() < 1e-9;
        let mut vol = 0.0;
        for (x, y, z) in sample(m, CELL * 0.5) {
            let (cx, cy) = (((x - centre.x + reach) / CELL) as i64, ((y - centre.y + reach) / CELL) as i64);
            let span = (rr / CELL) as i64 + 1;
            for u in (cx - span).max(0)..=(cx + span).min(n as i64 - 1) {
                for v in (cy - span).max(0)..=(cy + span).min(n as i64 - 1) {
                    let (px, py) = (centre.x - reach + (u as f64 + 0.5) * CELL, centre.y - reach + (v as f64 + 0.5) * CELL);
                    let i = u as usize * n + v as usize;
                    if (px - x).hypot(py - y) <= rr && h[i] > z + 1e-6 {
                        vol += (h[i] - z) * CELL * CELL;
                        h[i] = z;
                    }
                }
            }
        }
        let len = (m.to.x - m.from.x).hypot(m.to.y - m.from.y);
        if flat && len > 1e-6 {
            out.push(vol / len);
        }
    }
    out
}

/// The lap after the helix holds the planner's cap, or the pocket is
/// refused by name; a path never carries a lap above the cap.
fn assert_lap_held(load: f64, floor: f64, pitch: f64) {
    assert_lap_held_by(load, floor, pitch, 25.4);
}

/// The same, with a stepdown: the cap is that of the shallowest bite of the ladder.
fn assert_lap_held_by(load: f64, floor: f64, pitch: f64, stepdown: f64) {
    assert_lap_held_with(load, floor, pitch, stepdown, 0.0);
}

/// The same, with a stated helix angle (degrees; 0 for none).
fn assert_lap_held_with(load: f64, floor: f64, pitch: f64, stepdown: f64, angle: f64) {
    let region = pocket_region();
    let mut p = params(load, floor, pitch);
    p.stepdown = stepdown;
    p.links.approach.helix_angle = angle;
    let path = match pocket(&region, &p) {
        Ok(path) => path,
        Err(e) => {
            let said = e.to_string();
            assert!(said.contains("pitch"), "a refusal names the pitch: {said}");
            return;
        }
    };
    let (entry, c, _) = entry_of(&path);
    // The plan's own budget for one mm of its path: the load times the
    // diameter times the depth of the level; its cap is twice that.
    let ladder = camcraft_motion::machining2d::cut_levels(TOP, floor, stepdown).expect("ladder");
    let least = ladder.iter().fold((TOP, f64::INFINITY), |(above, m), z| (*z, m.min(above - z))).1;
    let cap = OVERLOAD_CAP * load * D * least;
    let worst = lap_volumes(&entry, c).into_iter().fold(0.0_f64, f64::max);
    assert!(
        worst <= cap * 1.1,
        "load {load}, floor {floor}, pitch {pitch}, angle {angle}: the lap after the helix takes {worst:.3} mm3 per mm; the planner's own cap is {cap:.3}"
    );
}

#[test]
fn the_closing_lap_of_the_helix_holds_the_overload_cap() {
    for load in [0.10, 0.1464] {
        assert_lap_held(load, FLOOR, 0.0);
    }
}

#[test]
fn a_level_too_shallow_for_a_minimum_pitch_holds_the_cap_or_is_refused() {
    // Cap 0.01 mm: the old minimum pitch of 0.05 mm raised the lap to 3.14 times the cap.
    assert_lap_held(0.10, SHALLOW, 0.0);
}

#[test]
fn a_stated_pitch_above_the_cap_is_held_to_the_cap() {
    // A pitch of 3 mm left a lap of 16 mm3 per mm against a cap of 10.2.
    assert_lap_held(0.10, FLOOR, 3.0);
}

#[test]
fn a_short_last_level_holds_its_own_cap() {
    // Floor -4.3 with a 2 mm step: levels at 2 mm, 2 mm and a last bite of 0.3 mm.
    // One pitch serves each helix, so it follows the shallowest bite.
    assert_lap_held_by(0.10, -4.3, 0.0, 2.0);
}

#[test]
fn a_stated_helix_angle_above_the_cap_is_held_to_the_cap() {
    // 15 degrees on a 2.54 mm helix radius is a pitch of 4.28 mm: one turn
    // takes the whole 4.03 mm level, against a cap pitch of 0.806 mm.
    assert_lap_held_with(0.10, FLOOR, 0.0, 25.4, 15.0);
}
