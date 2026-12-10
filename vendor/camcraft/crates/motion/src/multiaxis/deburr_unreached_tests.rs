//! Pins of the refusal that names its true cause (#5635): a picked
//! convex crease under an overhang is kept by the edge filter, and the
//! ride that no pose reaches says so, not "no exposed edge".
use super::{params, run};
use crate::cl::{MoveKind, Toolpath};
use crate::finishing3d::{DeburrEdges, UnreachableEdges};
use crate::geometry::{cube, Point3, Triangle};
use crate::machining2d::GenError;
use crate::multiaxis::avoid::Shank;
use crate::multiaxis::deburr_axis::AxisDeburrParams;
use crate::multiaxis::multiaxis_deburr;
use crate::multiaxis::DeburrAxisMode;

/// The sill of a window: a block whose top-front edge (y = 0, z = 8) is
/// a 90-degree convex crease.
fn sill() -> Vec<Triangle> {
    cube(Point3::ZERO, Point3::new(40.0, 40.0, 8.0)).facets.to_vec()
}

/// The sill under a wide flange 12 mm above it, which overhangs the
/// sill's front face by 60 mm: the picked edge cannot be seen from +Z.
fn sill_under_a_flange() -> Vec<Triangle> {
    let mut f = sill();
    f.extend(cube(Point3::new(-150.0, -60.0, 20.0), Point3::new(190.0, 40.0, 30.0)).facets.iter().copied());
    f
}

/// A chamfer mill with a 6 mm shank and a D44 x 35 holder, 50 mm above
/// the tip.
fn with_holder(max_tilt_deg: f64) -> AxisDeburrParams {
    let mut p = params(DeburrAxisMode::Axis5, max_tilt_deg);
    p.base.top_z = 30.0;
    p.base.clearance_z = 200.0;
    p.shank = Some(Shank { flute_len: 8.0, shank_r: 3.0, shank_len: 42.0, holder_r: 22.0, holder_len: 35.0 });
    p
}

fn pick_the_sill_edge(facets: &[Triangle], p: &AxisDeburrParams) -> Result<Toolpath, GenError> {
    let chains = [vec![Point3::new(0.0, 0.0, 8.0), Point3::new(40.0, 0.0, 8.0)]];
    multiaxis_deburr(facets, p, &DeburrEdges { include: &chains, exclude: &[] })
}

#[test]
fn a_picked_edge_under_an_overhang_that_no_pose_reaches_names_the_pose_not_the_exposure() {
    for max_tilt in [30.0, 85.0] {
        let p = with_holder(max_tilt);
        // Control: without the flange the same pick cuts.
        let open = pick_the_sill_edge(&sill(), &p).expect("the open sill edge breaks");
        assert!(!open.breaks.is_empty());

        let err = pick_the_sill_edge(&sill_under_a_flange(), &p).expect_err("the shank cannot pass the flange");
        assert!(matches!(err, GenError::Empty(_)), "a refusal that cut nothing: {err:?}");
        let msg = err.to_string();
        assert!(!msg.contains("no exposed edge"), "the picked edge is exposed, max tilt {max_tilt}: {msg}");
        assert!(msg.contains("no pose reaches"), "{msg}");
        assert!(msg.contains(&format!("max tilt of {max_tilt} deg")), "{msg}");
        assert!(msg.contains("blocked by the shank or holder") && !msg.contains("; 0 blocked"), "{msg}");
        // Where: the first blocked stretch is on the picked edge.
        assert!(msg.contains("first near (") && msg.contains(", 0.000, 8.000)"), "{msg}");
    }
}

#[test]
fn a_crease_under_an_overhang_is_kept_and_cut_where_a_tilt_escapes() {
    // No exposure test drops the edge. A flange that overhangs the
    // front face by 3 mm hides the edge from +Z: the upright tool
    // cannot leave along its axis, and a tilted one can.
    let mut f = sill();
    f.extend(cube(Point3::new(-150.0, -3.0, 20.0), Point3::new(190.0, 40.0, 30.0)).facets.iter().copied());
    let slim = Shank { flute_len: 8.0, shank_r: 3.0, shank_len: 42.0, holder_r: 8.0, holder_len: 35.0 };
    for shank in [None, Some(slim)] {
        let mut p = with_holder(85.0);
        p.shank = shank;
        let path = pick_the_sill_edge(&f, &p).expect("a tilted pose reaches the edge under the flange");
        let cut: f64 = path.breaks.iter().flat_map(|b| b.edge.windows(2)).map(|w| (w[1].x - w[0].x).abs()).sum();
        assert!((cut - 40.0).abs() < 1e-6, "the whole 40 mm edge breaks, got {cut}");
        let axes: Vec<[f64; 3]> = path.moves.iter().filter(|m| m.kind == MoveKind::Feed).filter_map(|m| m.axis).collect();
        assert!(!axes.is_empty() && axes.iter().all(|a| a[2] < 0.99), "every cut leans out from under the flange: {axes:?}");

        // Inside a 30-degree cap no pose leaves: the refusal names the cap.
        p.max_tilt_deg = 30.0;
        let msg = pick_the_sill_edge(&f, &p).expect_err("no pose inside 30 deg").to_string();
        assert!(msg.contains("no pose reaches the picked edges") && msg.contains("max tilt of 30 deg"), "{msg}");
    }
}

#[test]
fn refuse_says_where_the_first_unreachable_segment_is() {
    let mut p = with_holder(30.0);
    p.base.unreachable = UnreachableEdges::Refuse;
    let msg = pick_the_sill_edge(&sill_under_a_flange(), &p).expect_err("refused").to_string();
    assert!(msg.contains("set to Refuse") && msg.contains("blocked by the shank or holder"), "{msg}");
    assert!(msg.contains("first near (") && msg.contains(", 0.000, 8.000)"), "{msg}");
}

#[test]
fn an_automatic_ride_that_no_pose_reaches_names_the_pose_too() {
    // No pick: the Z window holds only the sill's top edges, all under
    // the flange.
    let mut f = cube(Point3::ZERO, Point3::new(40.0, 40.0, 8.0)).facets.to_vec();
    f.extend(cube(Point3::new(-150.0, -150.0, 20.0), Point3::new(190.0, 190.0, 30.0)).facets.iter().copied());
    let mut p = with_holder(30.0);
    p.base.top_z = 10.0;
    p.base.bottom_z = 7.0;
    let msg = run(&f, &p).expect_err("nothing reachable").to_string();
    assert!(msg.contains("no pose reaches") && !msg.contains("no exposed edge"), "{msg}");
}

#[test]
fn a_pick_on_no_edge_still_names_the_pick() {
    // The pick-missed refusal is unchanged: no segment reached the pose
    // search.
    let chains = [vec![Point3::new(0.0, 20.0, 8.0), Point3::new(40.0, 20.0, 8.0)]];
    let err = multiaxis_deburr(&sill(), &with_holder(30.0), &DeburrEdges { include: &chains, exclude: &[] }).expect_err("no edge there");
    assert!(err.to_string().contains("the picked edges hold no exposed edge"), "{err}");
}
