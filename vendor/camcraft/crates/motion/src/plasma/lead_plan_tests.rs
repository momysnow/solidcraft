//! The plasma lead plan (#4586): the lead style of each end, the corner
//! start, the edge start off the plate, the lead overrides of single
//! contours and the manual cut sequence - each with its named refusal.
//!
//! Provenance: our own tests over our own fixtures.

use super::*;
use crate::cl::{ContourRole, Toolpath};

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).unwrap()
}

fn circle(cx: f64, cy: f64, r: f64) -> Loop {
    Loop::new((0..96).map(|k| {
        let t = std::f64::consts::TAU * f64::from(k) / 96.0;
        Point2::new(cx + r * t.cos(), cy + r * t.sin())
    }).collect()).unwrap()
}

fn params(leads: LeadPlan) -> PlasmaParams {
    PlasmaParams {
        kerf: 1.5,
        control_comp: false,
        reversed: false,
        lead_in: 4.0,
        lead_out: 3.0,
        small_hole_dia: SMALL_HOLE_DIA,
        small_hole_feed: SMALL_HOLE_FEED,
        overburn: 2.0,
        thickness: 6.0,
        feed: Some(2500.0),
        clearance_z: 10.0,
        cut_z: 0.0,
        pierce_height: None,
        cut_height: None,
        pierce_delay: None,
        model_excess: 0.0,
        file_tolerance: false,
        rules: Default::default(),
        tabs: None,
        leads,
        finish: Default::default(),
    }
}

/// A 100 x 60 part with no hole.
fn slab() -> (Vec<Loop>, Region) {
    let loops = vec![rect(0.0, 0.0, 100.0, 60.0)];
    (loops.clone(), Region::new(loops).unwrap())
}

/// The slab with a Ø40 hole and a Ø10 (small) hole: contours 1, 2, 3.
fn holed() -> (Vec<Loop>, Region) {
    let loops = vec![rect(0.0, 0.0, 100.0, 60.0), circle(30.0, 30.0, 20.0), circle(75.0, 30.0, 5.0)];
    (loops.clone(), Region::new(loops).unwrap())
}

fn cut(loops: &[Loop], part: &Region, leads: LeadPlan) -> Result<Toolpath, GenError> {
    plasma_profile(loops, &[], part, &params(leads))
}

fn refusal(r: Result<Toolpath, GenError>) -> String {
    r.expect_err("the cut must be refused").to_string()
}

fn xy(p: crate::geometry::Point3) -> Point2 {
    Point2::new(p.x, p.y)
}

fn sub(a: Point2, b: Point2) -> Point2 {
    Point2::new(a.x - b.x, a.y - b.y)
}

fn dot(a: Point2, b: Point2) -> f64 {
    a.x * b.x + a.y * b.y
}

fn len(a: Point2) -> f64 {
    a.x.hypot(a.y)
}

/// How far `q` stands outside the slab (0 on or inside it).
fn off_slab(q: Point2) -> f64 {
    (-q.x).max(q.x - 100.0).max(0.0).hypot((-q.y).max(q.y - 60.0).max(0.0))
}

/// The lead-in of the torch span at `at` in cut order: the pierce, the
/// start on the ring, the unit direction of the first ride move, and
/// whether the lead-in is an arc.
fn lead_in(path: &Toolpath, at: usize) -> (Point2, Point2, Point2, bool) {
    let t = &path.plasma.as_ref().unwrap().torches[at];
    let (pierce, s) = (xy(path.moves[t.on - 1].to), xy(path.moves[t.on].to));
    let ride = sub(xy(path.moves[t.on + 1].to), s);
    let l = len(ride);
    (pierce, s, Point2::new(ride.x / l, ride.y / l), path.moves[t.on].arc.is_some())
}

#[test]
fn each_lead_style_lays_its_own_shape_in_the_scrap() {
    let (loops, part) = slab();
    let styled = |style| cut(&loops, &part, LeadPlan { style_in: style, style_out: style, ..Default::default() }).unwrap();
    // The arc: the default, tangent to the cut.
    let (pierce, _, _, arc) = lead_in(&styled(LeadStyle::Arc), 0);
    assert!(arc && off_slab(pierce) > 0.75, "the default lead-in is an arc in the scrap");
    assert_eq!(styled(LeadStyle::Arc).moves, cut(&loops, &part, LeadPlan::default()).unwrap().moves);
    // The perpendicular line: square to the cut, the stated length.
    let (pierce, s, t, arc) = lead_in(&styled(LeadStyle::Perpendicular), 0);
    let v = sub(s, pierce);
    assert!(!arc && (len(v) - 4.0).abs() < 1e-6 && dot(v, t).abs() < 1e-6, "perpendicular lead-in {v:?} against {t:?}");
    assert!((off_slab(pierce) - 4.75).abs() < 1e-6, "the pierce stands the lead off the cut, in the scrap");
    // The tangent line: along the cut, from behind the start.
    let path = styled(LeadStyle::Tangent);
    let (pierce, s, t, arc) = lead_in(&path, 0);
    let v = sub(s, pierce);
    assert!(!arc && (dot(v, t) - 4.0).abs() < 1e-6 && (len(v) - 4.0).abs() < 1e-6, "tangent lead-in {v:?} against {t:?}");
    let span = &path.plasma.as_ref().unwrap().torches[0];
    let (out, before) = (&path.moves[span.off], &path.moves[span.off - 1]);
    let (v, w) = (sub(xy(out.to), xy(out.from)), sub(xy(before.to), xy(before.from)));
    assert!(out.arc.is_none() && (len(v) - 3.0).abs() < 1e-6, "tangent lead-out {v:?}");
    assert!((dot(v, w) - len(v) * len(w)).abs() < 1e-6, "the tangent lead-out runs on along the cut");
    // The angled line: 30 degrees from the tangent, on the scrap side.
    let (pierce, s, t, arc) = lead_in(&styled(LeadStyle::Angled(30.0)), 0);
    let v = sub(s, pierce);
    assert!(!arc && (dot(v, t) - 4.0 * 30f64.to_radians().cos()).abs() < 1e-6, "angled lead-in {v:?} against {t:?}");
    assert!((off_slab(pierce) - (0.75 + 2.0)).abs() < 1e-6, "an angled lead of 4 mm at 30 degrees stands 2 mm off the cut");
}

#[test]
fn a_bad_lead_angle_and_a_short_override_under_g41_are_refused_by_name() {
    let (loops, part) = slab();
    for bad in [0.0, 180.0, f64::NAN] {
        let why = refusal(cut(&loops, &part, LeadPlan { style_in: LeadStyle::Angled(bad), ..Default::default() }));
        assert!(why.contains("the angle of an angled lead-in must lie between 0 and 180 degrees"), "{why}");
    }
    let short = LeadPlan { contours: vec![ContourLead { contour: 1, lead_in: Some(0.1), ..Default::default() }], ..Default::default() };
    let p = PlasmaParams { control_comp: true, ..params(short) };
    let why = plasma_profile(&loops, &[], &part, &p).unwrap_err().to_string();
    assert!(why.contains("the lead override of contour 1") && why.contains("kerf radius"), "{why}");
    // G41/G42 keeps its straight entry: an arc style is laid as a line.
    let p = PlasmaParams { control_comp: true, ..params(LeadPlan { style_in: LeadStyle::Tangent, ..Default::default() }) };
    let path = plasma_profile(&loops, &[], &part, &p).unwrap();
    let span = &path.plasma.as_ref().unwrap().torches[0];
    assert!(path.moves[span.on].arc.is_none() && path.moves[span.off].arc.is_none() && path.comps.len() == 1);
}

#[test]
fn a_corner_start_hides_the_pierce_beside_an_outside_corner() {
    let (loops, part) = slab();
    let corners = [(0.0, 0.0), (100.0, 0.0), (100.0, 60.0), (0.0, 60.0)];
    let nearest = |q: Point2| corners.iter().map(|c| (q.x - c.0).hypot(q.y - c.1)).fold(f64::INFINITY, f64::min);
    let (_, s, _, _) = lead_in(&cut(&loops, &part, LeadPlan::default()).unwrap(), 0);
    assert!(nearest(s) > 10.0, "the automatic start is on the middle of an edge");
    let plan = LeadPlan { corner_start: true, style_in: LeadStyle::Tangent, ..Default::default() };
    let path = cut(&loops, &part, plan).unwrap();
    let (pierce, s, _, _) = lead_in(&path, 0);
    assert!((nearest(s) - 0.75).abs() < 0.02, "the start stands the kerf radius off a corner, it is {} off", nearest(s));
    assert!(off_slab(pierce) > 3.9, "the tangent lead-in comes from past the corner, the pierce {} mm off the part", off_slab(pierce));
    assert!(path.notes.iter().any(|n| n.contains("starts at its outside corner")), "{:?}", path.notes);
    // A round part has no corner: the automatic start, said in a note.
    let disc = vec![circle(30.0, 30.0, 20.0)];
    let round = Region::new(disc.clone()).unwrap();
    let plain = cut(&disc, &round, LeadPlan::default()).unwrap();
    let asked = cut(&disc, &round, LeadPlan { corner_start: true, ..Default::default() }).unwrap();
    assert_eq!(asked.moves, plain.moves);
    assert!(asked.notes.iter().any(|n| n.contains("has no outside corner of 30 degrees or more")), "{:?}", asked.notes);
}

fn edge() -> LeadPlan {
    LeadPlan { edge_start: true, ..Default::default() }
}

fn on_plate(loops: &[Loop], part: &Region, plate: &Region) -> Result<Toolpath, GenError> {
    plasma_profile_on_plate(loops, &[], part, &params(edge()), &PathPicks::default(), Some(plate))
}

fn sheet() -> Region {
    Region::new(vec![rect(-10.0, -15.0, 150.0, 100.0)]).unwrap()
}

#[test]
fn an_edge_start_leads_in_from_a_pierce_that_stands_off_the_plate() {
    let (loops, part) = slab();
    let plate = sheet();
    let path = on_plate(&loops, &part, &plate).unwrap();
    let (pierce, s, _, arc) = lead_in(&path, 0);
    // The left edge of the part is the nearest to the plate edge: the
    // pierce stands the kerf radius off the plate, the start on the ring.
    assert!(!arc && !plate.contains(pierce), "the pierce {pierce:?} stands off the plate");
    assert!((pierce.x + 10.75).abs() < 1e-6 && (s.x + 0.75).abs() < 1e-6 && (pierce.y - s.y).abs() < 1e-6, "{pierce:?} -> {s:?}");
    assert!(path.notes.iter().any(|n| n.contains("starts off the plate edge") && n.contains("10.000 mm")), "{:?}", path.notes);
    // A 1 mm notch in the plate edge reaches to 1.25 mm from the cut. A
    // torch in it does not stand off the plate by the kerf radius: the
    // pierce is not taken there, the lead comes from the true edge.
    let notched = Loop::new(
        [(-10.0, -15.0), (150.0, -15.0), (150.0, 100.0), (-10.0, 100.0), (-10.0, 31.0), (-2.0, 31.0), (-2.0, 30.0), (-10.0, 30.0)]
            .iter()
            .map(|&(x, y)| Point2::new(x, y))
            .collect(),
    )
    .unwrap();
    let (pierce, _, _, _) = lead_in(&on_plate(&loops, &part, &Region::new(vec![notched]).unwrap()).unwrap(), 0);
    assert!((pierce.x + 10.75).abs() < 1e-6, "the pierce {pierce:?} stands off the true plate edge, not in the notch");
    // A part cut to the plate edge: its cut stands off the plate already.
    let flush = on_plate(&loops, &part, &part).unwrap();
    assert!(flush.notes.iter().any(|n| n.contains("where its cut stands off the plate")), "{:?}", flush.notes);
    assert!(!part.contains(xy(flush.moves[flush.plasma.as_ref().unwrap().torches[0].on - 1].to)));
    // No plate outline: refused, never a guessed edge.
    let why = refusal(cut(&loops, &part, edge()));
    assert!(why.contains("an edge start needs the outline of the plate"), "{why}");
    // The record says so, for the post that probes at the pierce point.
    assert!(path.plasma.as_ref().unwrap().edge_start, "the plasma record states the edge start");
    assert!(!cut(&loops, &part, LeadPlan::default()).unwrap().plasma.unwrap().edge_start);
}

#[test]
fn an_edge_start_refuses_an_open_run_that_starts_on_the_plate() {
    let (loops, part) = slab();
    let plate = sheet();
    let run_cut = |run: Vec<Point2>, plate: Option<&Region>| {
        plasma_profile_on_plate(&loops, &[run], &part, &params(edge()), &PathPicks::default(), plate)
    };
    let why = refusal(run_cut(vec![Point2::new(0.0, 80.0), Point2::new(20.0, 80.0)], Some(&plate)));
    assert!(why.contains("open run C1 starts on the plate at X0.000 Y80.000 - an edge start pierces no cut on the plate"), "{why}");
    // A run alone, with no plate outline: refused, never a guessed edge.
    let run = vec![vec![Point2::new(0.0, 80.0), Point2::new(20.0, 80.0)]];
    let why = refusal(plasma_profile_on_plate(&[], &run, &Region::empty(), &params(edge()), &PathPicks::default(), None));
    assert!(why.contains("open run C0: an edge start needs the outline of the plate"), "{why}");
    // A run that starts off the plate edge is cut from there.
    let path = run_cut(vec![Point2::new(-12.0, 80.0), Point2::new(20.0, 80.0)], Some(&plate)).unwrap();
    let rec = path.plasma.as_ref().unwrap();
    let open = rec.torches.iter().find(|t| t.role == ContourRole::Open).unwrap();
    assert!(!plate.contains(xy(path.moves[open.on - 1].to)), "the run's torch strikes off the plate");
}

#[test]
fn an_edge_start_refuses_a_hole_by_name() {
    let (loops, part) = holed();
    let why = refusal(on_plate(&loops, &part, &sheet()));
    assert!(why.contains("is a hole - an edge start cannot reach it"), "{why}");
}

#[test]
fn an_edge_start_refuses_a_contour_with_no_clear_path_from_the_plate_edge() {
    // A part inside the window of a frame: each path crosses the frame.
    let island = vec![rect(40.0, 40.0, 60.0, 60.0)];
    let framed = Region::new(vec![rect(0.0, 0.0, 100.0, 100.0), rect(20.0, 20.0, 80.0, 80.0), rect(40.0, 40.0, 60.0, 60.0)]).unwrap();
    let why = refusal(on_plate(&island, &framed, &sheet()));
    assert!(why.contains("the edge start finds no clear straight path from the plate edge"), "{why}");
}

#[test]
fn a_contour_takes_its_own_lead_and_a_blocked_one_is_refused_by_name() {
    let (loops, part) = holed();
    let own = ContourLead { contour: 2, style_in: Some(LeadStyle::Perpendicular), lead_in: Some(2.0), ..Default::default() };
    let path = cut(&loops, &part, LeadPlan { contours: vec![own.clone()], ..Default::default() }).unwrap();
    let rec = path.plasma.as_ref().unwrap();
    let hole = rec.torches.iter().position(|t| t.role == ContourRole::Inner && t.small.is_none()).unwrap();
    let outline = rec.torches.iter().position(|t| t.role == ContourRole::Outer).unwrap();
    let (pierce, s, _, arc) = lead_in(&path, hole);
    assert!(!arc && (len(sub(s, pierce)) - 2.0).abs() < 1e-6, "the hole takes its own straight 2 mm lead-in");
    assert!(lead_in(&path, outline).3, "the outline keeps the operation's arc");
    // A small hole keeps its own rule, and the path says so.
    let small = ContourLead { contour: 3, lead_in: Some(1.0), ..Default::default() };
    let path = cut(&loops, &part, LeadPlan { contours: vec![small], ..Default::default() }).unwrap();
    assert!(path.notes.iter().any(|n| n.contains("keeps the small-hole rule - its lead override is not used")), "{:?}", path.notes);
    // An override must name a closed contour of this cut.
    let why = refusal(cut(&loops, &part, LeadPlan { contours: vec![ContourLead { contour: 9, ..own.clone() }], ..Default::default() }));
    assert!(why.contains("a lead override names contour 9, but the cut has 3 contour(s)"), "{why}");
    let run = vec![vec![Point2::new(0.0, 80.0), Point2::new(50.0, 80.0)]];
    let plan = LeadPlan { contours: vec![ContourLead { contour: 4, ..own }], ..Default::default() };
    let why = plasma_profile(&loops, &run, &part, &params(plan)).unwrap_err().to_string();
    assert!(why.contains("(open run 1) - an open run is cut on its centre line and takes no lead"), "{why}");
    // A 40 x 3 mm slot: the operation's lead is shortened into it, a
    // 40 mm perpendicular lead of its own finds no room and is refused.
    let loops = vec![rect(0.0, 0.0, 100.0, 60.0), rect(30.0, 28.0, 70.0, 31.0)];
    let part = Region::new(loops.clone()).unwrap();
    let slotted = |leads| plasma_profile(&loops, &[], &part, &PlasmaParams { small_hole_dia: 0.0, thickness: 1.0, ..params(leads) });
    slotted(LeadPlan::default()).unwrap();
    let long = ContourLead { contour: 2, style_in: Some(LeadStyle::Perpendicular), lead_in: Some(40.0), ..Default::default() };
    let why = slotted(LeadPlan { contours: vec![long], ..Default::default() }).unwrap_err().to_string();
    assert!(why.contains("contour C0: the lead-in finds no room beside the part"), "{why}");
}

#[test]
fn a_manual_cut_sequence_is_taken_when_safe_and_refused_by_name_when_not() {
    // Two parts side by side: any order is safe.
    let loops = vec![rect(0.0, 0.0, 40.0, 40.0), rect(60.0, 0.0, 100.0, 40.0)];
    let part = Region::new(loops.clone()).unwrap();
    let first_x = |path: &Toolpath| lead_in(path, 0).1.x;
    assert!(first_x(&cut(&loops, &part, LeadPlan::default()).unwrap()) < 50.0, "the automatic order starts on the left part");
    let path = cut(&loops, &part, LeadPlan { order: vec![2, 1], ..Default::default() }).unwrap();
    assert!(first_x(&path) > 50.0, "the manual sequence starts on the right part");
    assert!(path.notes.iter().any(|n| n.contains("cut in the operation's own sequence")), "{:?}", path.notes);
    // A plate with holes: a safe permutation of the holes is taken.
    let (loops, part) = holed();
    let order = |order: &[usize]| cut(&loops, &part, LeadPlan { order: order.to_vec(), ..Default::default() });
    let path = order(&[3, 2, 1]).unwrap();
    let rec = path.plasma.as_ref().unwrap();
    assert!(rec.torches[0].small.is_some() && rec.torches[2].role == ContourRole::Outer, "{:?}", rec.torches);
    // The outline before a hole frees the part with the hole uncut.
    let why = refusal(order(&[1, 2, 3]));
    assert!(why.contains("the cut sequence cuts contour 1 (picked contour 1) before contour 2 (picked contour 2)"), "{why}");
    let why = refusal(order(&[2, 1, 3]));
    assert!(why.contains("before contour 3 (picked contour 3)") && why.contains("move contour 3 earlier"), "{why}");
    // Each contour one time, and only contours of this cut.
    let why = refusal(order(&[2, 3]));
    assert!(why.contains("the cut sequence leaves out contour 1 (picked contour 1)"), "{why}");
    let why = refusal(order(&[2, 2, 1]));
    assert!(why.contains("the cut sequence names contour 2 two times"), "{why}");
    let why = refusal(order(&[2, 3, 5]));
    assert!(why.contains("the cut sequence names contour 5, but the cut has 3 contour(s)"), "{why}");
}
