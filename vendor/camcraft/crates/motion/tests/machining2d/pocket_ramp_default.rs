//! #5612: a 2D Pocket with entry Ramp and no ramp angle rides the default
//! ramp angle (`links::DEFAULT_RAMP_ANGLE`, 3 deg), as the ring (#1609) and
//! Bore (#1665) ramps do - never one chord at whatever angle its length
//! gives, and never a substituted plunge into solid. Where no ramp at
//! that angle fits, a helix stands in by name, else the operation is
//! refused by name.
//! Gate map: covers camcraft_motion::machining2d (descent, levels),
//! camcraft_motion::approach (refusal).
//! Provenance: our own regression from the #5612 report (a 40 x 30 x 15
//! pocket, D10, stepdown 4.6) and its follow-up; no vendor material.

use camcraft_motion::approach::{Approach, RAMP_ENTRY_REFUSAL};
use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::entry::Entry3D;
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::links::{Links, DEFAULT_RAMP_ANGLE};
use camcraft_motion::machining2d::{pocket, PocketParams, PocketStrategy};
use camcraft_motion::verify::{verify, Mode, ToolGeom, VerifyContext, Warning};

const EPS_DEG: f64 = 1e-6;
const FLATTEN_TOL: f64 = 0.01;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let l = Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]);
    Region::new(vec![l.expect("loop")]).expect("region")
}

/// The #5612 operation: D10, stepover 4, stepdown 4.6, top 0, bottom -15,
/// entry Ramp, helix radius 2, no links (no ramp angle anywhere).
fn report(strategy: PocketStrategy) -> PocketParams {
    PocketParams {
        blend_radius: None,
        links: Links::PLANAR,
        tool_diameter: 10.0,
        stepover: 4.0,
        stock_to_leave: 0.0,
        clearance_z: 5.0,
        retract_z: None,
        top_z: 0.0,
        bottom_z: -15.0,
        stepdown: 4.6,
        feed: 600.0,
        plunge_feed: 200.0,
        climb: true,
        strategy,
        entry: Entry3D::Ramp,
        helix_radius: 2.0,
        optimal_load: camcraft_motion::load::DEFAULT_OPTIMAL_LOAD,
        blend_turns: false,
    }
}

/// The steepest feed descent (deg) onto each level plane of `planes`
/// (a descending move counts for the highest plane at or below where it
/// ends), and the number of axial feed descents into solid below Z 0.
/// An axial descent whose whole tool disc (radius 5) lands on floor an
/// earlier level cut swept at or below it - a pass link down onto cleared
/// floor - enters no solid and is not counted.
fn descents(t: &Toolpath, planes: &[f64]) -> (Vec<(f64, f64)>, usize) {
    const R: f64 = 5.0;
    let mut levels: Vec<(f64, f64)> = planes.iter().map(|&z| (z, 0.0)).collect();
    let mut axial = 0;
    let mut cut: Vec<(Point2, Point2, f64)> = Vec::new();
    for m in t.moves.iter().filter(|m| m.kind != MoveKind::Rapid) {
        let chords = m.chords(FLATTEN_TOL);
        if (m.from.z - m.to.z).abs() <= 1e-9 {
            cut.extend(chords.iter().map(|(a, b)| (Point2::new(a.x, a.y), Point2::new(b.x, b.y), m.to.z)));
            continue;
        }
        if m.from.z < m.to.z {
            continue;
        }
        let run: f64 = chords.iter().map(|(a, b)| (b.x - a.x).hypot(b.y - a.y)).sum();
        let deg = if run <= 1e-9 {
            if m.to.z >= -1e-9 || on_cut_floor(&cut, Point2::new(m.to.x, m.to.y), m.to.z, R) {
                continue;
            }
            eprintln!("#5612 axial descent into solid: {m:?}");
            axial += 1;
            90.0
        } else {
            ((m.from.z - m.to.z) / run).atan().to_degrees()
        };
        if let Some(l) = levels.iter_mut().filter(|(z, _)| *z <= m.to.z + 1e-9).max_by(|a, b| a.0.total_cmp(&b.0)) {
            l.1 = l.1.max(deg);
        }
    }
    (levels, axial)
}

/// Is the disc of radius `r` round `p` all within the swept width of the
/// level cuts `cut` at or below `z` (centre and 16 rim samples)?
fn on_cut_floor(cut: &[(Point2, Point2, f64)], p: Point2, z: f64, r: f64) -> bool {
    let near = |q: Point2| {
        cut.iter().filter(|(_, _, cz)| *cz <= z + 1e-6).any(|(a, b, _)| {
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 0.0 { (((q.x - a.x) * dx + (q.y - a.y) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
            (q.x - a.x - t * dx).hypot(q.y - a.y - t * dy) <= r + 1e-6
        })
    };
    near(p)
        && (0..16).all(|k| {
            let (sn, cs) = (f64::from(k) * std::f64::consts::PI / 8.0).sin_cos();
            near(Point2::new(p.x + 0.99 * r * cs, p.y + 0.99 * r * sn))
        })
}

/// The level planes of the report's ladder down to `bottom`.
fn planes(bottom: f64) -> Vec<f64> {
    let mut out = Vec::new();
    let mut z = 0.0;
    while z - 4.6 > bottom + 1e-9 {
        z -= 4.6;
        out.push((z * 1e3_f64).round() / 1e3);
    }
    out.push(bottom);
    out
}

fn check(t: &Toolpath, r: &Region) -> Vec<Warning> {
    let tool = ToolGeom {
        radius: 5.0,
        nose_radius: 0.0,
        flute_len: 30.0,
        shank_radius: 5.0,
        shank_len: 40.0,
        holder_radius: 20.0,
        holder_len: 60.0,
    };
    let cx = VerifyContext {
        region: r,
        stock: None,
        model: None,
        tool: &tool,
        cutter: None,
        mode: Mode::Area,
        stock_top_z: 0.0,
        clearance_z: 5.0,
        stock_to_leave: 0.0,
        gouge_tol: 0.01,
        z_tol: 1e-6,
        finish_tol: None,
        fixtures: &[],
        spindle: None,
        ..Default::default()
    };
    verify(t, &cx)
}

/// Every descent of `t` within the default angle, none axial, nothing
/// substituted, and Verify clean.
fn assert_rides_default_angle(t: &Toolpath, r: &Region, what: &str) {
    let (levels, axial) = descents(t, &planes(-15.0));
    eprintln!("#5612 {what}: steepest descent per level (Z, deg): {levels:?}, axial plunges {axial}");
    assert_eq!(axial, 0, "{what}: an axial plunge into solid; notes {:?}", t.notes);
    for (z, deg) in &levels {
        assert!(*deg <= DEFAULT_RAMP_ANGLE + EPS_DEG, "{what}: level {z} descends at {deg:.3} deg; notes {:?}", t.notes);
    }
    assert!(!t.notes.iter().any(|n| n.contains("axial dive") || n.contains("chord is blocked")), "{what}: {:?}", t.notes);
    assert_eq!(check(t, r), Vec::new(), "{what}: verify; notes {:?}", t.notes);
}

#[test]
fn a_ramp_with_no_angle_rides_the_default_angle_on_the_reported_pocket() {
    let r = rect(30.0, 15.0, 70.0, 45.0);
    for strategy in [PocketStrategy::OffsetRings, PocketStrategy::Zigzag] {
        let t = pocket(&r, &report(strategy)).expect("the ramp fits at 3 deg");
        assert_rides_default_angle(&t, &r, &format!("{strategy:?}"));
        // Every level is reached: the floor is cut.
        assert!(t.moves.iter().any(|m| m.kind == MoveKind::Feed && (m.to.z + 15.0).abs() < 1e-9), "{strategy:?}");
    }
}

#[test]
fn a_short_first_cut_still_holds_the_default_angle() {
    // A pocket only a little wider than the cutter: the first cut and
    // every chord onto it are short, so one chord would dive steeply.
    let r = rect(0.0, 0.0, 16.0, 13.0);
    let mut p = report(PocketStrategy::OffsetRings);
    p.bottom_z = -4.6;
    // Pinned to Ok: no refusal, no helix stand-in, the 3 deg ramp itself.
    let t = pocket(&r, &p).expect("the 3 deg ramp fits the short cut: no refusal");
    let (levels, axial) = descents(&t, &planes(-4.6));
    eprintln!("#5612 short cut: {levels:?}, axial {axial}, notes {:?}", t.notes);
    assert_eq!(axial, 0, "{:?}", t.notes);
    assert!(!t.notes.iter().any(|n| n.contains("helix")), "no helix stand-in: {:?}", t.notes);
    for (z, deg) in &levels {
        assert!(*deg <= DEFAULT_RAMP_ANGLE + EPS_DEG, "level {z}: {deg:.3} deg; {:?}", t.notes);
    }
}

/// The report's operation with a ramp leg limit so short that no 3 deg
/// zig-zag fits within the leg cap (64 out-and-back legs): the chord is
/// cut to the same short leg, so it is steep and stands down too.
fn no_ramp_fits() -> PocketParams {
    let mut p = report(PocketStrategy::OffsetRings);
    p.bottom_z = -4.6;
    p.links.approach = Approach { ramp_max_len: 0.1, ..p.links.approach };
    p
}

#[test]
fn where_no_ramp_at_the_default_angle_fits_a_helix_stands_in_by_name() {
    let r = rect(30.0, 15.0, 70.0, 45.0);
    let t = pocket(&r, &no_ramp_fits()).expect("the helix stands in");
    let (levels, axial) = descents(&t, &planes(-4.6));
    eprintln!("#5612 helix stand-in: {levels:?}, axial {axial}, notes {:?}", t.notes);
    assert_eq!(axial, 0, "{:?}", t.notes);
    assert!(t.notes.iter().any(|n| n.contains("default angle") && n.contains("helix entry instead")), "{:?}", t.notes);
    assert_eq!(check(&t, &r), Vec::new(), "{:?}", t.notes);
}

#[test]
fn where_neither_a_ramp_nor_a_helix_fits_the_pocket_is_refused_by_name() {
    // A pocket barely wider than the cutter: no 3 deg ramp within the leg
    // limit and no helix of radius 3 - refused by name, never a plunge.
    let r = rect(0.0, 0.0, 10.5, 10.5);
    let mut p = no_ramp_fits();
    p.helix_radius = 3.0;
    let err = pocket(&r, &p).expect_err("refused");
    assert!(format!("{err:?}").contains(RAMP_ENTRY_REFUSAL), "{err:?}");
}

#[test]
fn a_set_ramp_angle_is_unchanged() {
    // The control of the report: links.approach.ramp_angle 3 zig-zags.
    let r = rect(30.0, 15.0, 70.0, 45.0);
    let mut p = report(PocketStrategy::OffsetRings);
    p.links.approach.ramp_angle = 3.0;
    let t = pocket(&r, &p).expect("valid");
    assert_rides_default_angle(&t, &r, "angle 3 set");
}

/// Two pockets in one operation, X 0..40 and 50..90: the second is entered
/// by a pass restart (a later piece of the area), not by the level entry.
fn two_regions(second_x1: f64, second_y1: f64) -> Region {
    let sq = |x0: f64, x1: f64, y1: f64| Loop::new(vec![Point2::new(x0, 0.0), Point2::new(x1, 0.0), Point2::new(x1, y1), Point2::new(x0, y1)]).expect("loop");
    Region::new(vec![sq(0.0, 40.0, 30.0), sq(50.0, second_x1, second_y1)]).expect("region")
}

/// Review of #5742: the later region's no-angle Ramp entry (a pass restart)
/// takes the level entry's one rule - no 3 deg ramp fits the leg limit, so
/// a helix stands in by name; never a plunge into the untouched stock.
#[test]
fn a_later_region_takes_the_same_no_angle_ramp_rule_on_its_pass_restart() {
    let r = two_regions(90.0, 30.0);
    let mut p = report(PocketStrategy::OffsetRings);
    p.links.approach = Approach { ramp_max_len: 0.1, ..p.links.approach };
    let t = pocket(&r, &p).expect("a helix stands in on both regions");
    let (_, axial) = descents(&t, &planes(-15.0));
    assert_eq!(axial, 0, "a plunge into solid; notes {:?}", t.notes);
    assert!(!t.notes.iter().any(|n| n.contains("plunged into material")), "{:?}", t.notes);
    let restarts = t.notes.iter().filter(|n| n.contains("is in material and") && n.contains("helix entry instead")).count();
    assert!(restarts > 0, "the second region's restart is not a named helix: {:?}", t.notes);
    // The second region is cut, down to the floor.
    assert!(t.moves.iter().any(|m| m.kind == MoveKind::Feed && m.to.x > 50.0 && (m.to.z + 15.0).abs() < 1e-9), "{:?}", t.notes);
    assert_eq!(check(&t, &r), Vec::new(), "{:?}", t.notes);
}

/// The same with a second region too small for a helix: refused by name.
#[test]
fn a_later_region_with_no_ramp_and_no_helix_is_refused_by_name() {
    let r = two_regions(60.5, 10.5);
    let mut p = report(PocketStrategy::OffsetRings);
    p.links.approach = Approach { ramp_max_len: 0.1, ..p.links.approach };
    p.helix_radius = 3.0;
    let err = pocket(&r, &p).expect_err("refused, not plunged");
    assert!(format!("{err:?}").contains(RAMP_ENTRY_REFUSAL), "{err:?}");
}
