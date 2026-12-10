//! #3643: a boring bar on an adapter (sleeve, adapter, bar; a round-shank
//! adapter, bar): the bar sits on the stop of the bore it is in, at every
//! level of the chain, and a bar turned half a turn in its bore is refused
//! by name also with no body. The review probes of head fbc46d96e, by name.
//! Our own tests over our own resolver.

use crate::component::ComponentKind;
use crate::component_geometry::ComponentGeometry;
use crate::connection_code::ConnectionCode;
use crate::frame::Frame;
use crate::lathe_assembly::{LatheAssemblyError, LatheNode, LatheStation};
use crate::lathe_assembly_sleeve_tests::{bar_in_sleeve, seats};
use crate::lathe_assembly_tests::{body, bx, insert, made, near, node, ok, on, refused, seat_at};
use crate::tool_assembly::{AssemblyError, Mount};

const AXIAL: LatheStation = LatheStation::AXIAL_SHANK;

/// A D20 adapter (MCS Ø25, bore Ø20 with its nose face 40 mm down) with
/// the bore frame `z`/`x` and the bore stop `stop`.
pub(crate) fn adapter(z: [f64; 3], x: [f64; 3], stop: Option<f64>) -> ComponentGeometry {
    let f = Frame::new([0.0, 0.0, -40.0], z, x).unwrap_or_else(|e| panic!("{e}"));
    let g = ComponentGeometry::new(vec![("CSW".into(), f)], None, None).unwrap_or_else(|e| panic!("{e}"));
    match stop {
        Some(d) => g.with_stop("CSW", d).unwrap_or_else(|e| panic!("{e}")),
        None => g,
    }
}

/// The S20 bar of [`bar_in_sleeve`] on the adapter `geo` in the VDI
/// sleeve (stop 50 mm in), the adapter turned `adapter_rot` and the bar
/// `bar_rot` degrees; no bodies.
pub(crate) fn on_adapter(geo: ComponentGeometry, adapter_rot: f64, bar_rot: f64) -> Vec<LatheNode> {
    let mut nodes = bar_in_sleeve(bar_rot);
    let kind =
        ComponentKind::AdaptiveItem { mcs: ConnectionCode::Cylindrical { d: 25.0 }, csw: ConnectionCode::Cylindrical { d: 20.0 } };
    let mount = Some(Mount { z_rot_deg: adapter_rot, ..on(0).unwrap_or_else(|| unreachable!()) });
    let bar = &mut nodes[1].node;
    bar.component =
        made("S20 bar", ComponentKind::ToolItem { mcs: ConnectionCode::Cylindrical { d: 20.0 }, seats: seats() });
    if let Some(m) = bar.mount.as_mut() {
        m.parent = 3;
    }
    nodes.push(node(made("D20 adapter", kind), geo, mount, None));
    nodes.iter_mut().for_each(|n| n.body = None);
    nodes
}

const ALONG: ([f64; 3], [f64; 3]) = ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);

fn seat_refusal(e: &LatheAssemblyError, child: &str, holder_name: &str, part: &str) {
    assert!(
        matches!(e, LatheAssemblyError::SleeveSeat { name, holder, port, why }
            if name == child && holder == holder_name && port == "CSW" && why.contains(part)),
        "{e}"
    );
    assert!(e.to_string().contains(&format!("'{child}'")) && e.to_string().contains(&format!("'{holder_name}'")), "{e}");
}

/// Review BLOCKER 1 of head fbc46d96e: in sleeve, adapter, bar the bar
/// sits on the stop of the adapter's bore, never on its nose face. The
/// adapter sits on the sleeve's stop (MCS at -10), its nose face is at
/// -50 and its stop 30 mm up: the bar's MCS at -20, the tip at -220.2
/// (on the nose face it was -250.2). With bodies, the sleeve's top face
/// stands 220.2 mm from the tip in the bands.
#[test]
fn a_bore_stop_on_an_adapter_seats_the_bar_in_the_adapter() {
    let (z, x) = ALONG;
    for q in [None, Some(3)] {
        let r = ok(&on_adapter(adapter(z, x, Some(30.0)), 0.0, 0.0), AXIAL, q);
        assert!(near(r.placement.tip, [16.2, 0.0, -220.2]), "{q:?}: {:?}", r.placement.tip);
        assert_eq!(r.params.orientation, 3);
    }
    let mut bodies = on_adapter(adapter(z, x, Some(30.0)), 0.0, 0.0);
    bodies[0].body = Some(body(&[bx([-30.0, -30.0, -60.0], [30.0, 30.0, 0.0])]));
    bodies[1].body = Some(body(&[bx([-10.0, -10.0, -200.0], [10.0, 10.0, 0.0])]));
    bodies[3].body = Some(body(&[bx([-12.5, -12.5, -40.0], [12.5, 12.5, 0.0])]));
    let r = ok(&bodies, AXIAL, None);
    let clear = r.clearance.unwrap_or_else(|| panic!("no clearance"));
    assert!((clear.z_hi() - 220.2).abs() < 1e-6, "{}", clear.z_hi());
}

/// The next probes of BLOCKER 1: the adapter's bore states no stop (and
/// the bar no overhang), and a stop so deep that the cutting
/// point sits in a bore - the adapter's own, or the sleeve's above it
/// (the nose face of each bore is read in the root's frame). Each is
/// refused by name, with a derived or a stated orientation.
#[test]
fn a_bar_on_an_adapter_with_no_seat_is_refused_by_name() {
    let (z, x) = ALONG;
    for q in [None, Some(3)] {
        let e = refused(&on_adapter(adapter(z, x, None), 0.0, 0.0), AXIAL, q);
        seat_refusal(&e, "S20 bar", "D20 adapter", "no bore stop");
        // The CRP is 201 mm down the bar; the adapter's nose face at -50,
        // the sleeve's at -60. Stop 201: the CRP on the adapter's nose
        // face; 195: 6 mm out of the adapter but 4 mm in the sleeve; 180:
        // 11 mm out of both.
        let deep = |stop| refused(&on_adapter(adapter(z, x, Some(stop)), 0.0, 0.0), AXIAL, q);
        seat_refusal(&deep(201.0), "S20 bar", "D20 adapter", "inside the bore");
        seat_refusal(&deep(195.0), "D20 adapter", "VDI40 sleeve", "inside the bore");
        let r = ok(&on_adapter(adapter(z, x, Some(180.0)), 0.0, 0.0), AXIAL, q);
        assert!(near(r.placement.tip, [16.2, 0.0, -70.2]), "{:?}", r.placement.tip);
    }
    // The adapter's bore with no frame: the spindle chain names it.
    let e = refused(&on_adapter(ComponentGeometry::default(), 0.0, 0.0), AXIAL, None);
    assert!(
        matches!(e, LatheAssemblyError::Assembly(AssemblyError::MissingFrame { ref name, .. }) if name == "D20 adapter"),
        "{e}"
    );
}

/// Review NIT of head fbc46d96e: a round-shank adapter as the root holds
/// its bar on the stated stop too (the bar's MCS 10 mm below the root,
/// the tip at -210.2); with no stop it is refused by name, and a bore
/// across the root's axis is refused by name.
#[test]
fn a_bar_in_a_round_shank_adapter_root_sits_on_its_stop() {
    let stack = |geo: ComponentGeometry| {
        let kind = ComponentKind::AdaptiveItem {
            mcs: ConnectionCode::Cylindrical { d: 32.0 },
            csw: ConnectionCode::Cylindrical { d: 20.0 },
        };
        let bar = ComponentKind::ToolItem { mcs: ConnectionCode::Cylindrical { d: 20.0 }, seats: seats() };
        vec![
            node(made("D32 adapter", kind), geo, None, None),
            node(made("S20 bar", bar), seat_at([17.0, 0.0, -201.0]), on(0), None),
            node(insert("CNMG120408"), ComponentGeometry::default(), on(1), None),
        ]
    };
    let (z, x) = ALONG;
    for q in [None, Some(3)] {
        let r = ok(&stack(adapter(z, x, Some(30.0))), AXIAL, q);
        assert!(near(r.placement.tip, [16.2, 0.0, -210.2]), "{:?}", r.placement.tip);
        seat_refusal(&refused(&stack(adapter(z, x, None)), AXIAL, q), "S20 bar", "D32 adapter", "no bore stop");
        let across = stack(adapter([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], Some(30.0)));
        let e = refused(&across, AXIAL, q);
        assert!(
            matches!(e, LatheAssemblyError::OffAxisBar { ref name, ref root } if name == "S20 bar" && root == "D32 adapter"),
            "{e}"
        );
    }
}

fn cut_side(e: &LatheAssemblyError, bar_name: &str, q_want: u8) {
    assert!(
        matches!(e, LatheAssemblyError::CutSide { name, bar, side, q }
            if name == "CNMG120408" && bar == bar_name && *q == q_want && (side.abs() - 17.0).abs() < 1e-3),
        "{e}"
    );
    let text = e.to_string();
    assert!(text.contains("'CNMG120408'") && text.contains(&format!("'{bar_name}'")) && text.contains("half a turn"), "{text}");
}

/// Review BLOCKER 2 of head fbc46d96e: a bar turned half a turn in its
/// bore puts the cutting point on the other side of its axis (-17 mm),
/// where orientation 3 (derived or stated) would put the nose centre
/// outside the cutting point. Refused by name with no body at all; also
/// a hair off half a turn (inside the centre-height limit), the adapter
/// turned instead of the bar, the neutral boring orientation 8, and an
/// OD orientation stated on a bar that is not turned. A turned bar with
/// the mirrored orientation (2) resolves: its nose centre is on the
/// right side, at -16.2. With bodies the body past the cutting line is
/// still named first (`a_boring_bar_in_a_sleeve_is_judged_as_one_body`).
#[test]
fn a_bar_turned_half_a_turn_is_refused_by_name_with_no_body() {
    let bare = |deg: f64| {
        let mut n = bar_in_sleeve(deg);
        n.iter_mut().for_each(|n| n.body = None);
        n
    };
    for deg in [180.0, 180.000_01, 179.999_99, -180.0] {
        cut_side(&refused(&bare(deg), AXIAL, None), "S25 bar", 3);
        cut_side(&refused(&bare(deg), AXIAL, Some(3)), "S25 bar", 3);
        cut_side(&refused(&bare(deg), AXIAL, Some(8)), "S25 bar", 8);
    }
    let (z, x) = ALONG;
    cut_side(&refused(&on_adapter(adapter(z, x, Some(30.0)), 180.0, 0.0), AXIAL, None), "S20 bar", 3);
    cut_side(&refused(&bare(0.0), AXIAL, Some(2)), "S25 bar", 2);
    let r = ok(&bare(180.0), AXIAL, Some(2));
    assert!(near(r.placement.tip, [-16.2, 0.0, -210.2]), "{:?}", r.placement.tip);
}

/// Review SHOULD-FIX of head fbc46d96e: the centre-height limit is tight.
/// A turn of 0.05 degrees takes the cutting point (17 mm off the bar
/// axis) 0.0148 mm off centre: refused; 0.03 degrees (0.0089 mm) is
/// within [`crate::lathe_assembly::CENTRE_TOL`].
#[test]
fn the_centre_height_limit_refuses_a_bar_a_little_past_it() {
    let bare = |deg: f64| {
        let mut n = bar_in_sleeve(deg);
        n.iter_mut().for_each(|n| n.body = None);
        n
    };
    let e = refused(&bare(0.05), AXIAL, Some(3));
    assert!(matches!(e, LatheAssemblyError::OffCentre { off, .. } if (off.abs() - 0.014_835).abs() < 1e-5), "{e}");
    assert!(ok(&bare(0.03), AXIAL, Some(3)).placement.tip[1].abs() < 0.009);
}
