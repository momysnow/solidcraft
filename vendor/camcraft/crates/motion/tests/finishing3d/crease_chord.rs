//! #4754: the crease pair (Corner, Pencil) proves each kept chord, not
//! only its sample points. A facet smaller than the sample spacing that
//! stands inside the ball's sweep between two resting samples must cut
//! the run there: the kept feed never passes it nearer than `r - tol`.
//! Provenance: ball-end corner kinematics and point-to-segment distance
//! (machining handbooks, elementary geometry); our own fixtures, per
//! the Clean-Room Protocol.
//!
//! Gate map (M4.4): covers camcraft_motion::finishing3d (crease chord law).

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::finishing3d::{corner, pencil, Finish3DParams, FinishPattern};
use camcraft_motion::geometry::{Point3, Triangle};

const R: f64 = 5.0;
const TOL: f64 = 0.05;

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// A floor (z = 0, sky +z) and a wall (y = 0, sky +y) that meet in a
/// 90 degree crease along x from 0 to `len`. The R5 ball rests on the
/// center line y = 5, z = 5.
fn crease(len: f64) -> Vec<Triangle> {
    let quad = |p: [Point3; 4]| vec![Triangle::new(p[0], p[1], p[2]), Triangle::new(p[0], p[2], p[3])];
    let mut f = quad([p3(0.0, 0.0, 0.0), p3(len, 0.0, 0.0), p3(len, 20.0, 0.0), p3(0.0, 20.0, 0.0)]);
    f.extend(quad([p3(0.0, 0.0, 0.0), p3(0.0, 0.0, 20.0), p3(len, 0.0, 20.0), p3(len, 0.0, 0.0)]));
    f
}

/// The four vertices of a tetrahedron of edge `s` with its corner at `o`.
fn tet_verts(o: Point3, s: f64) -> [Point3; 4] {
    [o, p3(o.x + s, o.y, o.z), p3(o.x, o.y + s, o.z), p3(o.x, o.y, o.z + s)]
}

/// The same tetrahedron as a closed shell, wound outward.
fn tet(o: Point3, s: f64) -> Vec<Triangle> {
    let [o, a, b, c] = tet_verts(o, s);
    vec![
        Triangle::new(o, b, a),
        Triangle::new(o, a, c),
        Triangle::new(o, c, b),
        Triangle::new(a, b, c),
    ]
}

fn params(pattern: FinishPattern) -> Finish3DParams {
    Finish3DParams {
        gap_link: camcraft_motion::finishing3d::GapLink::Jump,
        pattern,
        stepover: None,
        tool_diameter: 2.0 * R,
        tolerance: TOL,
        // #4627: Auto - the quarter-of-cusp chord every pre-field file fit.
        chord_tolerance: None,
        clearance_z: 25.0,
        retract_z: None,
        top_z: 20.0,
        bottom_z: 0.0,
        feed: 500.0,
        plunge_feed: 100.0,
        climb: true,
        ramp: false,
        min_step: None,
        ramp_angle: 45.0,
        entry_ramp: false,
        steep_stepover: None,
        pencil_reference: None,
        waterlines: true,
    }
}

/// Each feed as its ball-center segment (moves speak tips: lift by r).
fn feed_centers(t: &Toolpath) -> Vec<(Point3, Point3)> {
    let mut out = Vec::new();
    let mut at: Option<Point3> = None;
    for m in &t.moves {
        if let (MoveKind::Feed, Some(from)) = (m.kind, at) {
            out.push((p3(from.x, from.y, from.z + R), p3(m.to.x, m.to.y, m.to.z + R)));
        }
        at = Some(m.to);
    }
    out
}

fn dist_pt_seg(q: Point3, a: Point3, b: Point3) -> f64 {
    let (dx, dy, dz) = (b.x - a.x, b.y - a.y, b.z - a.z);
    let len2 = dx * dx + dy * dy + dz * dz;
    let t = if len2 > 0.0 {
        (((q.x - a.x) * dx + (q.y - a.y) * dy + (q.z - a.z) * dz) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (ex, ey, ez) = (q.x - a.x - dx * t, q.y - a.y - dy * t, q.z - a.z - dz * t);
    (ex * ex + ey * ey + ez * ez).sqrt()
}

/// The smallest distance from a feed's center line to a vertex of the
/// obstacle; the ball gouges where this is under `r - tol`.
fn nearest(t: &Toolpath, verts: &[Point3]) -> f64 {
    let mut best = f64::INFINITY;
    for (a, b) in feed_centers(t) {
        for &v in verts {
            best = best.min(dist_pt_seg(v, a, b));
        }
    }
    best
}

fn with_tet(len: f64, o: Point3) -> (Vec<Triangle>, [Point3; 4]) {
    let mut f = crease(len);
    f.extend(tet(o, 0.02));
    (f, tet_verts(o, 0.02))
}

#[test]
fn av_f4_corner_sample_cap_gouge() {
    // The audit's case (#4653 F4): a 200 mm crease reads 33 samples,
    // 6.25 mm apart. The tet stands midway between the samples at x =
    // 100 and x = 106.25, 4 mm off the center line: both samples rest
    // 5.076 mm from it, and the chord between them cuts 1 mm into it.
    let (f, verts) = with_tet(200.0, p3(103.125, 5.0, 1.0));
    let t = corner(&f, &params(FinishPattern::Corner)).expect("the clean stretch still cuts");
    assert!(!feed_centers(&t).is_empty(), "no feed left");
    let d = nearest(&t, &verts);
    assert!(d >= R - TOL, "a feed passes {d} mm from the tet, inside the ball (r - tol = {})", R - TOL);
}

#[test]
fn av_f4_pencil_sample_cap_gouge() {
    let (f, verts) = with_tet(200.0, p3(103.125, 5.0, 1.0));
    let t = pencil(&f, &params(FinishPattern::Pencil)).expect("the clean stretch still cuts");
    assert!(!feed_centers(&t).is_empty(), "no feed left");
    let d = nearest(&t, &verts);
    assert!(d >= R - TOL, "a feed passes {d} mm from the tet, inside the ball (r - tol = {})", R - TOL);
}

#[test]
fn a_small_facet_between_samples_is_never_cut() {
    // The class, not the one case: any crease length (under and over
    // the sample cap), the tet at any station between two samples and
    // at several depths into the ball's sweep.
    for len in [12.0, 40.0, 200.0, 1000.0] {
        for frac in [0.013, 0.31, 0.5156, 0.77, 0.981] {
            for (y, z) in [(5.0, 1.0), (5.0, 5.0), (8.0, 6.0), (2.5, 8.9)] {
                let o = p3(len * frac, y, z);
                let (f, verts) = with_tet(len, o);
                // A crease the tet blocks end to end may refuse; a
                // path that it does emit must stay clear.
                let Ok(t) = corner(&f, &params(FinishPattern::Corner)) else { continue };
                let d = nearest(&t, &verts);
                assert!(d >= R - TOL, "len {len}, tet at {o:?}: a feed passes {d} mm from it");
            }
        }
    }
}

#[test]
fn a_clean_crease_keeps_its_whole_span() {
    // The control: the chord proof removes nothing from a crease with
    // no obstacle - one feed, end to end, on the tangent locus.
    for len in [12.0, 200.0] {
        let t = corner(&crease(len), &params(FinishPattern::Corner)).expect("crease");
        let feeds = feed_centers(&t);
        assert_eq!(feeds.len(), 1, "len {len}: {feeds:?}");
        let (a, b) = feeds[0];
        let ends = [(a.x.min(b.x), 0.0), (a.x.max(b.x), len)];
        for (got, want) in ends {
            assert!((got - want).abs() < 1e-9, "len {len}: end at x = {got}, want {want}");
        }
        for q in [a, b] {
            assert!((q.y - R).abs() < 1e-9 && (q.z - R).abs() < 1e-9, "off the locus: {q:?}");
        }
    }
}

#[test]
fn a_tet_clear_of_the_ball_changes_nothing() {
    // A facet outside the sweep (more than r from the center line) is
    // no obstacle: the whole span stays, as without it.
    let (f, _) = with_tet(200.0, p3(103.125, 12.0, 5.0));
    let t = corner(&f, &params(FinishPattern::Corner)).expect("crease");
    let clean = corner(&crease(200.0), &params(FinishPattern::Corner)).expect("crease");
    assert_eq!(t.moves, clean.moves);
}

/// #4973: the highest feed tip of a path (moves speak tips).
fn top_tip(t: &Toolpath) -> Option<f64> {
    t.moves.iter().filter(|m| m.kind == MoveKind::Feed).map(|m| m.to.z).reduce(f64::max)
}

/// #4973: a crease 0.15 mm above the programmed Top. The pass may
/// refuse; a path that it does emit keeps every feed tip under Top.
fn assert_under_top(pattern: FinishPattern) {
    let mut p = params(pattern);
    p.top_z = -0.15;
    p.bottom_z = -1.0;
    let f = crease(40.0);
    let got = match pattern {
        FinishPattern::Pencil => pencil(&f, &p),
        _ => corner(&f, &p),
    };
    let Ok(t) = got else { return };
    if let Some(z) = top_tip(&t) {
        assert!(z <= p.top_z + TOL, "{pattern:?}: a feed tip at z = {z}, above Top {} + tol", p.top_z);
    }
}

#[test]
fn corner_keeps_its_tips_under_top() {
    assert_under_top(FinishPattern::Corner);
}

#[test]
fn pencil_keeps_its_tips_under_top() {
    assert_under_top(FinishPattern::Pencil);
}
