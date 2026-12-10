//! Circular's way out: with a perpendicular lead-out stated (`links.approach.lead_out`) the tool leaves the last
//! ring of a level at the cutting feed, straight toward the circle's middle, before it lifts - back along the line
//! its rings stepped out on, so it crosses no ring it has cut. Where the ring has no room for the lead the tool
//! feeds straight up out of its own cut instead, and the path says so. With no lead-out stated every path is the
//! path it was.
//!
//! Provenance: general machining practice (a cutter leaves a wall at feed before it retracts; a tool with no
//! room to leave sideways is withdrawn at feed) over RS-274 G1; our own tests, no vendor material.
//!
//! Gate map: covers camcraft_motion::machining2d (circular, circular_flat).

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::entry::Entry3D;
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::links::{Link, Links};
use camcraft_motion::machining2d::{circular, CircularParams, Lead, PassStart};

const C: Point2 = Point2 { x: 10.0, y: -4.0 };
const TOOL: f64 = 12.0;

fn region() -> Region {
    let sq = |x, y| Point2::new(C.x + x, C.y + y);
    Region::new(vec![Loop::new(vec![sq(-30.0, -30.0), sq(30.0, -30.0), sq(30.0, 30.0), sq(-30.0, 30.0)]).unwrap()]).unwrap()
}

/// A hole of `dia` opened with a 12 mm cutter, rings from the middle out, three levels to Z-12.
fn params(dia: f64, lead_out: Option<Lead>) -> CircularParams {
    let mut links = Links::PLANAR;
    links.approach.lead_out = lead_out;
    CircularParams {
        pass_start: PassStart::Inside,
        links,
        center: C,
        radius: dia / 2.0,
        vault: false,
        bottom_z: -12.0,
        top_z: 0.0,
        tool_diameter: TOOL,
        stock_to_leave: 0.0,
        stepover: 0.5,
        stepdown: 4.0,
        clearance_z: 20.0,
        retract_z: Some(5.0),
        feed: 400.0,
        plunge_feed: 150.0,
        climb: true,
        entry: Entry3D::Plunge,
        helix_radius: 1.0,
    }
}

fn path(p: &CircularParams) -> Toolpath {
    circular(&region(), p).expect("a legal hole")
}

fn off_centre(x: f64, y: f64) -> f64 {
    (x - C.x).hypot(y - C.y)
}

/// Every rapid that climbs from under the stock's top: (index, how far its place is from the wall ring).
fn lifts(t: &Toolpath, rc: f64) -> Vec<(usize, f64)> {
    t.moves
        .iter()
        .enumerate()
        .filter(|(_, m)| m.kind == MoveKind::Rapid && m.to.z > m.from.z + 1e-9 && m.from.z < -1e-9)
        .map(|(i, m)| (i, rc - off_centre(m.from.x, m.from.y)))
        .collect()
}

#[test]
fn with_no_lead_out_the_tool_lifts_from_the_wall_as_it_always_has() {
    let t = path(&params(20.0, None));
    let l = lifts(&t, 4.0);
    assert_eq!(l.len(), 3, "one lift a level");
    assert!(l.iter().all(|&(_, off)| off.abs() < 1e-6), "each from the last ring, on the wall: {l:?}");
    assert!(t.notes.iter().all(|n| !n.contains("lead out")), "{:?}", t.notes);
}

#[test]
fn a_lead_out_leaves_the_wall_before_every_lift() {
    let t = path(&params(20.0, Some(Lead::Perpendicular { length: 1.5 })));
    let l = lifts(&t, 4.0);
    assert_eq!(l.len(), 3, "one lift a level");
    for &(i, off) in &l {
        assert!((off - 1.5).abs() < 1e-6, "the lift at move {i} starts {off} from the wall ring, not the lead's 1.5");
        let lead = &t.moves[i - 1];
        assert_eq!(lead.kind, MoveKind::Feed, "the lead-out is fed");
        assert_eq!(lead.feed, Some(400.0), "at the cutting feed");
        assert!(lead.arc.is_none() && (lead.from.z - lead.to.z).abs() < 1e-12, "a straight line in the plane");
        assert!((off_centre(lead.from.x, lead.from.y) - 4.0).abs() < 1e-6, "it starts on the last ring");
        // Straight at the middle: it runs back along the ray every ring starts on, and so crosses none of them.
        assert!((lead.from.y - C.y).abs() < 1e-12 && (lead.to.y - C.y).abs() < 1e-12 && lead.to.x < lead.from.x, "{lead:?}");
    }
    // Nothing else moved: the cut before each lead-out is the cut of the path with none.
    let plain = path(&params(20.0, None));
    let cuts = |t: &Toolpath| t.moves.iter().filter(|m| m.kind == MoveKind::Feed && m.arc.is_some()).count();
    assert_eq!(cuts(&t), cuts(&plain), "the same rings");
    assert_eq!(t.moves.len(), plain.moves.len() + 3, "three moves more: one lead-out a level");
}

#[test]
fn a_lead_out_to_the_very_middle() {
    // A 14 hole under a 12 mm cutter: the wall ring is 1 in radius, and a lead-out of 1 ends on the hole's axis.
    let t = path(&params(14.0, Some(Lead::Perpendicular { length: 1.0 })));
    let l = lifts(&t, 1.0);
    assert_eq!(l.len(), 3);
    assert!(l.iter().all(|&(_, off)| (off - 1.0).abs() < 1e-6), "{l:?}");
    assert!(t.notes.iter().all(|n| !n.contains("no room")), "{:?}", t.notes);
}

#[test]
fn a_ring_with_no_room_for_the_lead_is_left_straight_up_at_feed_and_the_path_says_so() {
    // 12.6 under a 12 mm cutter: the ring is 0.3 in radius, a lead-out of 1 has nowhere to go.
    let t = path(&params(12.6, Some(Lead::Perpendicular { length: 1.0 })));
    let ups: Vec<_> = t.moves.iter().enumerate().filter(|(_, m)| m.kind == MoveKind::Feed && m.to.z > m.from.z + 1e-9).collect();
    assert_eq!(ups.len(), 3, "one fed lift a level");
    for (i, m) in &ups {
        assert!((m.from.x - m.to.x).abs() < 1e-12 && (m.from.y - m.to.y).abs() < 1e-12, "straight up");
        assert!((off_centre(m.from.x, m.from.y) - 0.3).abs() < 1e-6, "from the last ring");
        assert_eq!(m.feed, Some(150.0), "at the plunge feed");
        assert!(m.to.z >= -1e-9, "to the top of the stock or over it: {}", m.to.z);
        let next = &t.moves[i + 1];
        assert!(next.kind == MoveKind::Rapid && next.from.z >= -1e-9, "the rapid starts where the fed lift ended, out of the cut");
    }
    assert!(lifts(&t, 0.3).is_empty(), "no rapid climbs from inside the hole");
    let said: Vec<_> = t.notes.iter().filter(|n| n.contains("no room to lead out")).collect();
    assert_eq!(said.len(), 1, "said once: {:?}", t.notes);
    assert!(said[0].contains("feeds straight up"), "{}", said[0]);
}

#[test]
fn a_ring_already_off_the_wall_is_left_as_it_is() {
    // Wall first, middle last (the forced Outside order): the last ring stands 3.5 from the wall ring.
    let mut p = params(20.0, None);
    p.pass_start = PassStart::Outside;
    let plain = path(&p);
    p.links.approach.lead_out = Some(Lead::Perpendicular { length: 1.0 });
    assert_eq!(path(&p).moves, plain.moves, "nothing to lead out of: the tool is further off the wall than the lead would take it");
}

#[test]
fn levels_linked_at_depth_lead_out_in_the_plane_and_never_lift_from_the_wall() {
    let mut p = params(20.0, Some(Lead::Perpendicular { length: 1.5 }));
    p.links.level = Link::KeepDown;
    let t = path(&p);
    let l = lifts(&t, 4.0);
    assert!(!l.is_empty(), "the last lift at least");
    assert!(l.iter().all(|&(_, off)| off > 1.0), "no lift from the wall: {l:?}");
    let leads = t.moves.iter().filter(|m| {
        m.kind == MoveKind::Feed && m.arc.is_none() && (m.from.z - m.to.z).abs() < 1e-12
            && (off_centre(m.from.x, m.from.y) - 4.0).abs() < 1e-6 && (off_centre(m.to.x, m.to.y) - 2.5).abs() < 1e-6
    }).count();
    assert_eq!(leads, 3, "a lead-out a level: the link at depth starts off the wall too");
    // ... and a ring with no room is fed up once, after the last level: a link at depth starts at depth.
    let mut p = params(12.6, Some(Lead::Perpendicular { length: 1.0 }));
    p.links.level = Link::KeepDown;
    let t = path(&p);
    let ups = t.moves.iter().filter(|m| m.kind == MoveKind::Feed && m.to.z > m.from.z + 1e-9).count();
    assert!(ups <= 1, "{ups} fed lifts");
}

#[test]
fn a_lead_out_circular_cannot_ride_is_refused_by_name() {
    for lead in [Lead::Linear { length: 3.0 }, Lead::Arc { radius: 0.5 }, Lead::Tangential { radius: 0.5 }] {
        let e = circular(&region(), &params(20.0, Some(lead))).expect_err("only the perpendicular line crosses no ring");
        assert!(format!("{e:?}").contains("perpendicular"), "{e:?}");
    }
    let mut p = params(20.0, Some(Lead::Perpendicular { length: 1.0 }));
    p.vault = true;
    let e = circular(&region(), &p).expect_err("a vault has no lead-out yet");
    assert!(format!("{e:?}").contains("vault"), "{e:?}");
    let e = circular(&region(), &params(20.0, Some(Lead::Perpendicular { length: 0.0 }))).expect_err("a length");
    assert!(format!("{e:?}").contains("positive length"), "{e:?}");
}
