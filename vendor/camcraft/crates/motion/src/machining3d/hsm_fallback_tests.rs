//! Issue #983: every level the HSM planner hands to the Offset rings is
//! named in the notes - on the rotary wrap by its developed radius, on
//! the plane by its Z - with the planner's reason. Our own regression;
//! no vendor material consulted.

use super::{Seam, air_at, plan_level, rings_tag};
use crate::cl::{MoveKind, PathBuilder};
use crate::entry::Entry3D;
use crate::geo2d::{Loop, Point2, Region};
use crate::geometry::Point3;
use crate::machining2d::{PassStart, PocketStrategy, plan_passes, rings_fallbacks};
use crate::machining3d::Pocket3DParams;

/// A 4 mm channel round a 70 x 60 core (adaptive_band's user band
/// less the cutter's reach): a center area the planner refuses up front
/// as too narrow and long for one spiral.
fn channel() -> Region {
    let pt = |x: f64, y: f64| Point2::new(x, y);
    let Ok(outer) = Loop::new(vec![pt(-9.0, -9.0), pt(69.0, -9.0), pt(69.0, 59.0), pt(-9.0, 59.0)]) else { panic!("outer") };
    let Ok(hole) = Loop::new(vec![pt(-5.0, -5.0), pt(-5.0, 55.0), pt(65.0, 55.0), pt(65.0, -5.0)]) else { panic!("hole") };
    let Ok(r) = Region::new(vec![outer, hole]) else { panic!("channel") };
    r
}

fn params(z: f64) -> Pocket3DParams {
    Pocket3DParams {
        pass_start: Default::default(),
        tool_diameter: 10.0,
        stepover: 4.0,
        stock_to_leave: 0.0,
        clearance_z: z + 5.0,
        top_z: z,
        bottom_z: z,
        stepdown: 1.0,
        feed: 1000.0,
        plunge_feed: 300.0,
        climb: true,
        strategy: PocketStrategy::Adaptive,
        retract_z: None,
        entry: Entry3D::Plunge,
        helix_radius: 1.0,
        optimal_load: crate::load::DEFAULT_OPTIMAL_LOAD,
        links: crate::links::Links::ROUGH3D,
    }
}

/// The level's notes and whether the HSM plan planned it.
fn plan(z: f64, seam: Option<&Seam>) -> (Vec<String>, bool, usize) {
    let mut b = PathBuilder::new(Point3::new(0.0, 0.0, z + 5.0));
    let lp = match plan_level(&mut b, &channel(), &params(z), z, z + 1.0, false, false, seam, None) {
        Ok(lp) => lp,
        Err(e) => panic!("the level is cut: {e}"),
    };
    (b.finish().notes, lp.hsm, lp.passes.len())
}

/// A developed level (the seam far off, so only the planner decides)
/// the planner refuses is cut by rings, named by its radius and why.
#[test]
fn a_developed_level_the_planner_refuses_is_named_by_its_radius() {
    let sm = Seam { lo: -1000.0, hi: 1000.0, period: 1.0e6, reach: 0.0 };
    let (notes, hsm, passes) = plan(5.6, Some(&sm));
    assert!(!hsm && passes > 0, "rings cut the level: {notes:?}");
    let tag = rings_tag("the developed level at radius 5.600");
    assert!(notes.iter().any(|n| n.ends_with(&tag) && n.contains("channel")), "named with its reason: {notes:?}");
}

/// The planar ladder's level, refused the same way, is named by its Z.
#[test]
fn a_planar_level_the_planner_refuses_is_named_by_its_z() {
    let (notes, hsm, passes) = plan(-2.0, None);
    assert!(!hsm && passes > 0, "rings cut the level: {notes:?}");
    let tag = rings_tag("the level at Z -2.000");
    assert!(notes.iter().any(|n| n.ends_with(&tag) && n.contains("channel")), "named with its reason: {notes:?}");
}

/// Issue #3035: the refused level counts as one fallback, so the op can
/// raise its warning; a level the HSM plan keeps counts none.
#[test]
fn a_refused_level_counts_as_one_rings_fallback() {
    let (notes, hsm, _) = plan(-2.0, None);
    assert!(!hsm, "{notes:?}");
    assert_eq!(crate::machining2d::rings_fallbacks(&notes), 1, "{notes:?}");
    let kept = [super::AIR_ENTRY.to_owned()];
    assert_eq!(crate::machining2d::rings_fallbacks(&kept), 0);
}

/// A developed level the wrap's seam cuts goes through the same door.
#[test]
fn a_developed_level_the_seam_cuts_is_named_by_its_radius() {
    let sm = Seam { lo: -10.0, hi: 200.0, period: 400.0, reach: 7.0 };
    let (notes, hsm, _) = plan(6.0, Some(&sm));
    assert!(!hsm, "rings cut the level: {notes:?}");
    let tag = rings_tag("the developed level at radius 6.000");
    assert!(notes.iter().any(|n| n.starts_with(super::SEAM_RINGS) && n.ends_with(&tag)), "{notes:?}");
}

/// Issue #2468: the air-entry note must follow the tool entry law - and
/// the law lets every tool take the air entry, so every tool gets it.
#[test]
fn air_entry_note_matches_center_cutting_tool() {
    let pt = |x, y| Point2::new(x, y);
    let stock = Region::new(vec![Loop::new(vec![
        pt(-10.0, -10.0), pt(10.0, -10.0), pt(10.0, 10.0), pt(-10.0, 10.0),
    ]).expect("stock loop")]).expect("stock region");
    let center = stock.offset(5.01).expect("air band for the tool radius");
    for center_cutting in [true, false] {
        let mut p = params(-2.0);
        p.links.approach.center_cutting = center_cutting;
        let mut b = PathBuilder::approached(Point3::new(0.0, 0.0, p.clearance_z));
        let lp = plan_level(&mut b, &center, &p, -2.0, 1.0, false, false, None, Some(&stock))
            .expect("air-side HSM plan");
        assert!(lp.hsm && lp.air_entry, "fixture must plan an air entry");
        assert!(air_at(&mut b, lp.air_entry, Some(&stock), lp.passes[0][0], p.tool_diameter * 0.5), "the plan's own start is in the air");
        b.push(MoveKind::Plunge, Point3::new(0.0, 0.0, -2.0), Some(p.plunge_feed));
        let path = b.finish();
        assert_eq!(path.moves[0].kind, MoveKind::Rapid, "air-entry fixture must obey the approach law");
        assert_eq!(path.moves[0].from, Point3::new(0.0, 0.0, p.clearance_z));
        assert_eq!(path.moves[0].to, Point3::new(0.0, 0.0, p.clearance_z));
        assert!(path.is_chained());
        let notes = path.notes;
        assert!(notes.iter().any(|n| n == super::AIR_ENTRY),
            "air-entry note must match the entry law for center_cutting={center_cutting}: {notes:?}");
    }
}

/// #5173: a pick can seat the level's start off the plan's air point. The
/// air entry is proved again at the seated start, and not said when the
/// disc there meets the stock.
#[test]
fn an_air_entry_is_proved_at_the_seated_start() {
    let pt = |x, y| Point2::new(x, y);
    let stock = Region::new(vec![Loop::new(vec![
        pt(-10.0, -10.0), pt(10.0, -10.0), pt(10.0, 10.0), pt(-10.0, 10.0),
    ]).expect("stock loop")]).expect("stock region");
    let mut b = PathBuilder::approached(Point3::new(0.0, 0.0, 10.0));
    assert!(!air_at(&mut b, true, Some(&stock), pt(8.0, 0.0), 5.0), "a start whose disc meets the stock is no air entry");
    assert!(!air_at(&mut b, false, Some(&stock), pt(16.0, 0.0), 5.0), "nor is one that the plan did not make");
    assert!(b.finish().notes.iter().all(|n| n != super::AIR_ENTRY), "and the note is not said");
    let mut b = PathBuilder::approached(Point3::new(0.0, 0.0, 10.0));
    assert!(air_at(&mut b, true, Some(&stock), pt(16.0, 0.0), 5.0), "a planned start clear of the stock is");
    assert!(b.finish().notes.iter().any(|n| n == super::AIR_ENTRY));
}

/// The planar level of `channel()` under `start`: its ring passes and
/// its notes. The HSM plan refuses the channel, so the rings cut it.
fn fallen(start: PassStart) -> (Vec<Vec<Point2>>, Vec<String>) {
    let z = -2.0;
    let p = Pocket3DParams { pass_start: start, ..params(z) };
    let mut b = PathBuilder::new(Point3::new(0.0, 0.0, z + 5.0));
    let lp = match plan_level(&mut b, &channel(), &p, z, z + 1.0, false, false, None, None) {
        Ok(lp) => lp,
        Err(e) => panic!("{start:?}: the level is cut: {e}"),
    };
    assert!(!lp.hsm && !lp.air_entry, "{start:?}: the rings cut the level, with no stock outline to enter from");
    (lp.passes, b.finish().notes)
}

/// How far `q` stands inside the outer edge of `channel()`: 0 on that
/// edge, 4 on the edge of its hole.
fn depth(q: Point2) -> f64 {
    (q.x + 9.0).min(69.0 - q.x).min(q.y + 9.0).min(59.0 - q.y)
}

/// #3616 (moved to #3754): a level that the HSM plan hands to the Offset
/// rings takes the level's start side. Outside starts on the outer edge
/// and ends on the hole; Inside starts on the hole and ends on the outer
/// edge. Auto keeps the rings of the fallback byte for byte.
#[test]
fn a_fallback_level_orders_its_rings_from_the_start_side() {
    let (auto, auto_notes) = fallen(PassStart::Auto);
    let step = crate::load::load_step(10.0, crate::load::DEFAULT_OPTIMAL_LOAD);
    let Ok(old) = plan_passes(&channel(), step, true, PocketStrategy::OffsetRings) else { panic!("the Auto rings") };
    assert_eq!(auto, old, "Auto keeps the fallback's own rings");
    assert_eq!(rings_fallbacks(&auto_notes), 1, "{auto_notes:?}");
    for (start, first, last) in [(PassStart::Outside, 0.0, 4.0), (PassStart::Inside, 4.0, 0.0)] {
        let (passes, notes) = fallen(start);
        let ends = passes.first().and_then(|w| w.first()).zip(passes.last().and_then(|w| w.last()));
        let Some((&a, &b)) = ends else { panic!("{start:?}: no pass") };
        assert!((depth(a) - first).abs() < 0.05, "{start:?}: the first ring starts {} mm inside the outer edge, not {first}", depth(a));
        assert!((depth(b) - last).abs() < 0.05, "{start:?}: the last ring ends {} mm inside the outer edge, not {last}", depth(b));
        assert_ne!(passes, auto, "{start:?}: the order is not the Auto order");
        // #3622: the level fell back one time, so it counts one time.
        assert_eq!(rings_fallbacks(&notes), 1, "{start:?}: {notes:?}");
        let said = format!("Z -2.000: Pass start {}: ", start.label());
        assert!(notes.iter().any(|n| n.starts_with(&said)), "{start:?}: the order is said for its level: {notes:?}");
    }
}
