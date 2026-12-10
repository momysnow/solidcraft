//! #3643: the stated overhang of a boring bar (and of an adapter) in a
//! bore of a lathe stack - the bar sits at that distance from the nose
//! face, the clearance bands read the sleeve at its true distance from the
//! tip, and a degenerate overhang is refused by name. Our own tests over
//! our own resolver (the overhang law of `lathe_assembly_overhang.rs`).

use crate::component::{ComponentKind, CuttingItem};
use crate::component_geometry::ComponentGeometry;
use crate::connection_code::ConnectionCode;
use crate::lathe_assembly::{BoreSeat, LatheAssemblyError, LatheNode, LatheStation, without_bar_overhangs};
use crate::lathe_assembly_chain_tests::{adapter, on_adapter};
use crate::lathe_assembly_side_tests::head_off_axis;
use crate::lathe_assembly_sleeve_tests::{bar_in_sleeve, bar_on_stop};
use crate::lathe_assembly_tests::{made, near, node, ok, on, refused};
use crate::tool_assembly::{AssemblyError, AssemblyNode, Mount};
use crate::tools::{ToolKind, catalog};

const AXIAL: LatheStation = LatheStation::AXIAL_SHANK;
const ALONG: ([f64; 3], [f64; 3]) = ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);

/// A two-level case: (bar overhang, adapter overhang, tip z, the bar's
/// [overhang, in bore], the adapter's [overhang, in bore]).
type Level = (Option<f64>, Option<f64>, f64, [f64; 2], [f64; 2]);

/// `nodes` with the overhang `p` stated on node `at`.
fn stated(mut nodes: Vec<LatheNode>, at: usize, p: f64) -> Vec<LatheNode> {
    if let Some(m) = nodes[at].node.mount.as_mut() {
        m.projection_mm = Some(p);
    }
    nodes
}

/// The S25 bar of [`bar_on_stop`] (bodies on) at the overhang `p`.
fn over(p: f64, stop: Option<f64>) -> Vec<LatheNode> {
    stated(bar_on_stop(0.0, stop), 1, p)
}

fn bare(mut nodes: Vec<LatheNode>) -> Vec<LatheNode> {
    nodes.iter_mut().for_each(|n| n.body = None);
    nodes
}

fn z_hi(nodes: &[LatheNode], q: Option<u8>) -> f64 {
    ok(nodes, AXIAL, q).clearance.unwrap_or_else(|| panic!("no clearance")).z_hi()
}

fn seat_of(seats: &[BoreSeat], child: usize) -> &BoreSeat {
    seats.iter().find(|s| s.child == child).unwrap_or_else(|| panic!("no seat for node {child}: {seats:?}"))
}

fn overhang_refusal(e: &LatheAssemblyError, child: &str, holder_name: &str, part: &str) {
    assert!(
        matches!(e, LatheAssemblyError::BarOverhang { name, holder, port, why, .. }
            if name == child && holder == holder_name && port == "CSW" && why.contains(part)),
        "{e}"
    );
    let text = e.to_string();
    assert!(
        text.contains(&format!("'{child}'")) && text.contains(&format!("'{holder_name}'")) && text.contains("'CSW'"),
        "{text}"
    );
}

/// Plan test 1: an overhang of 151 mm is where the stop of 50 mm puts
/// the bar (the CRP 201 mm down the bar, the nose face at -60); 171 mm
/// puts the tip 20 mm farther out and the sleeve 230.2 mm from the tip;
/// a sleeve with no stop takes the overhang too (a through bore).
#[test]
fn a_stated_overhang_seats_the_bar_at_that_distance_from_the_nose_face() {
    for q in [None, Some(3)] {
        let stop = ok(&bar_in_sleeve(0.0), AXIAL, q);
        let r = ok(&over(151.0, Some(50.0)), AXIAL, q);
        assert!(near(r.placement.tip, stop.placement.tip), "{:?}", r.placement.tip);
        assert_eq!((r.clearance, r.params.orientation), (stop.clearance, 3));
        assert!((z_hi(&over(151.0, Some(50.0)), q) - 210.2).abs() < 1e-6);
        let r = ok(&over(171.0, Some(50.0)), AXIAL, q);
        assert!(near(r.placement.tip, [16.2, 0.0, -230.2]), "{:?}", r.placement.tip);
        assert!((z_hi(&over(171.0, Some(50.0)), q) - 230.2).abs() < 1e-6);
        let s = seat_of(&r.seats, 1);
        assert_eq!((s.holder, s.port.as_str(), s.stated), (0, "CSW", true));
        assert!((s.overhang_mm - 171.0).abs() < 1e-9 && (s.in_bore_mm - 30.0).abs() < 1e-9, "{s:?}");
        let r = ok(&over(161.0, None), AXIAL, q);
        assert!(near(r.placement.tip, [16.2, 0.0, -220.2]), "{:?}", r.placement.tip);
        assert_eq!(r.params.orientation, 3);
        // The stop seat reports its overhang too, not stated.
        let s = seat_of(&stop.seats, 1);
        assert!(!s.stated && (s.overhang_mm - 151.0).abs() < 1e-9 && (s.in_bore_mm - 50.0).abs() < 1e-9, "{s:?}");
    }
}

/// Plan test 2, the safety pin: the CRP is at z = -(60 + p) and the tip
/// 0.8 mm nearer the sleeve (orientation 3), so the tip is at
/// -(60 + p) + 0.8 and the sleeve's top (z 0) stands 60 + p - 0.8 from
/// the tip in the bands. A silent fall back to the stop (151 mm) fails
/// every overhang but the first.
#[test]
fn a_stated_overhang_is_never_ignored() {
    for p in [151.0, 160.0, 175.0, 190.0] {
        for q in [None, Some(3)] {
            let nodes = over(p, Some(50.0));
            let r = ok(&nodes, AXIAL, q);
            let tip = -(60.0 + p) + 0.8;
            assert!(near(r.placement.tip, [16.2, 0.0, tip]), "{p}: {:?}", r.placement.tip);
            assert!((z_hi(&nodes, q) - (60.0 + p - 0.8)).abs() < 1e-6, "{p}: {}", z_hi(&nodes, q));
            assert!((seat_of(&r.seats, 1).overhang_mm - p).abs() < 1e-9);
        }
    }
}

/// Plan test 3: an overhang of 0 mm or less, one that leaves no shank in
/// the bore (the CRP is 201 mm down the bar) and one that pushes the
/// shank past the stop are refused by name, with a derived or a stated
/// orientation, with and without bodies. A non-finite overhang is the
/// chain's `NonFinite`, refused before any placement, naming the bar.
#[test]
fn a_degenerate_overhang_is_refused_by_name() {
    let cases: [(f64, Option<f64>, &str); 7] = [
        (0.0, Some(50.0), "more than 0 mm"),
        (-5.0, None, "more than 0 mm"),
        (201.0, Some(50.0), "no shank in the bore"),
        (250.0, None, "no shank in the bore"),
        (201.0, None, "no shank in the bore"),
        // 1e-12 mm of shank in the bore is no grip (the chain's 1e-6 mm).
        (201.0 - 1e-12, Some(50.0), "no shank in the bore"),
        (150.999, Some(50.0), "past the bore stop"),
    ];
    for (p, stop, part) in cases {
        for bodies in [true, false] {
            for q in [None, Some(3)] {
                let nodes = if bodies { over(p, stop) } else { bare(over(p, stop)) };
                let e = refused(&nodes, AXIAL, q);
                overhang_refusal(&e, "S25 bar", "VDI40 sleeve", part);
                assert!(e.to_string().contains(&format!("{p:.3} mm")), "{e}");
            }
        }
    }
    for p in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for q in [None, Some(3)] {
            let e = refused(&over(p, Some(50.0)), AXIAL, q);
            assert!(
                matches!(e, LatheAssemblyError::Assembly(AssemblyError::NonFinite { ref name, what: "projection_mm" }) if name == "S25 bar"),
                "{e}"
            );
            assert!(e.to_string().contains("S25 bar") && !e.to_string().contains("VDI40 sleeve"), "{e}");
        }
    }
}

/// Plan test 4: sleeve (stop 50, nose face at -60), D20 adapter (nose
/// face 40 mm down its MCS, stop 30), S20 bar (CRP 201 mm down). Each
/// level is measured on its own bore, innermost first. Bar alone at 175:
/// the adapter on the sleeve's stop (its nose face at -50), the CRP at
/// -225. Adapter alone at 170: the CRP at -230, the bar on the adapter's
/// stop 171 mm from the adapter's nose face. Both: the outer overhang
/// sets the CRP (-230), the inner one the adapter (45 mm up the sleeve).
#[test]
fn an_overhang_on_an_adapter_and_on_its_bar_is_solved_innermost_first() {
    let (z, x) = ALONG;
    let stack = || on_adapter(adapter(z, x, Some(30.0)), 0.0, 0.0);
    let cases: [Level; 3] = [
        (Some(175.0), None, -224.2, [175.0, 26.0], [165.0, 50.0]),
        (None, Some(170.0), -229.2, [171.0, 30.0], [170.0, 41.0]),
        (Some(175.0), Some(170.0), -229.2, [175.0, 26.0], [170.0, 45.0]),
    ];
    for (bar, adp, tip, want_bar, want_adp) in cases {
        let mut nodes = stack();
        if let Some(p) = bar {
            nodes = stated(nodes, 1, p);
        }
        if let Some(p) = adp {
            nodes = stated(nodes, 3, p);
        }
        for q in [None, Some(3)] {
            let r = ok(&nodes, AXIAL, q);
            assert!(near(r.placement.tip, [16.2, 0.0, tip]), "{bar:?} {adp:?}: {:?}", r.placement.tip);
            for (child, want, said) in [(1, want_bar, bar.is_some()), (3, want_adp, adp.is_some())] {
                let s = seat_of(&r.seats, child);
                assert_eq!(s.stated, said, "{s:?}");
                assert!((s.overhang_mm - want[0]).abs() < 1e-9 && (s.in_bore_mm - want[1]).abs() < 1e-9, "{s:?}");
            }
        }
    }
}

/// Plan test 5: a component that is not a solid tool with a projection on
/// a port that is no round or Weldon bore (a KM head on the bar's KM
/// port) stays refused by the spindle chain.
#[test]
fn an_overhang_on_a_coupling_that_is_no_bore_stays_refused_by_the_chain() {
    let nodes = stated(head_off_axis(0.0), 3, 10.0);
    let e = refused(&nodes, AXIAL, Some(3));
    assert!(
        matches!(e, LatheAssemblyError::Assembly(AssemblyError::Stickout { ref name, why }) if name == "KM32 head" && why.contains("solid tool")),
        "{e}"
    );
    // The KM bar itself in the sleeve's bore takes an overhang.
    let r = ok(&stated(head_off_axis(0.0), 1, 151.0), AXIAL, Some(3));
    assert!(near(r.placement.tip, ok(&head_off_axis(0.0), AXIAL, Some(3)).placement.tip));
}

/// Plan test 6: the existing checks judge the overhung bar on the final
/// transform: turned 5 degrees it is off centre; half a turn it cuts on
/// the wrong side (no bodies) or its body stands past the cutting line;
/// a sleeve with no body under a bar with one is refused.
#[test]
fn the_existing_checks_judge_the_overhung_bar() {
    let turned = |deg: f64| stated(bar_on_stop(deg, Some(50.0)), 1, 175.0);
    for q in [None, Some(3)] {
        let e = refused(&turned(5.0), AXIAL, q);
        assert!(matches!(e, LatheAssemblyError::OffCentre { ref name, .. } if name == "CNMG120408"), "{e}");
        let e = refused(&bare(turned(180.0)), AXIAL, q);
        assert!(matches!(e, LatheAssemblyError::CutSide { ref bar, .. } if bar == "S25 bar"), "{e}");
        let e = refused(&turned(180.0), AXIAL, q);
        assert!(matches!(e, LatheAssemblyError::BodyPastEdge { ref name, .. } if name == "S25 bar"), "{e}");
        let mut no_sleeve = turned(0.0);
        no_sleeve[0].body = None;
        let e = refused(&no_sleeve, AXIAL, q);
        assert!(matches!(e, LatheAssemblyError::NoBody { ref name } if name == "VDI40 sleeve"), "{e}");
    }
}

/// Plan test 7: a solid tool in the sleeve's bore keeps the spindle
/// chain's stickout (judged there, past the stop refused by its name),
/// and the loader's helper leaves its projection alone.
#[test]
fn a_solid_tool_in_the_bore_keeps_the_spindle_stickout() {
    let mill = catalog()
        .into_iter()
        .map(|(_, t)| t)
        .find(|t| t.kind == ToolKind::EndMill)
        .unwrap_or_else(|| panic!("the catalog has no end mill"));
    let tool = crate::tools::Tool { diameter: 25.0, shank_d: 25.0, shank_len: 120.0, ..mill };
    let len = tool.flute_len + tool.shank_len;
    let solid = made(
        "end mill",
        ComponentKind::CuttingItem(CuttingItem::Solid { tool: Box::new(tool), mcs: ConnectionCode::Cylindrical { d: 25.0 } }),
    );
    let sleeve = bar_in_sleeve(0.0).swap_remove(0);
    let stack = |p: f64| {
        let mount = Some(Mount { projection_mm: Some(p), ..on(0).unwrap_or_else(|| unreachable!()) });
        vec![LatheNode { body: None, ..sleeve.clone() }, node(solid.clone(), ComponentGeometry::default(), mount, None)]
    };
    // 10 mm of shank in the bore: the chain places it, the lathe resolver
    // then names the cutting item that is no insert.
    let e = refused(&stack(len - 10.0), AXIAL, Some(3));
    assert!(matches!(e, LatheAssemblyError::NotInsert { ref name } if name == "end mill"), "{e}");
    let e = refused(&stack(len - 60.0), AXIAL, Some(3));
    assert!(
        matches!(e, LatheAssemblyError::Assembly(AssemblyError::Stickout { ref name, why }) if name == "end mill" && why.contains("past the bore stop")),
        "{e}"
    );
    let plain: Vec<AssemblyNode> = stack(len - 10.0).into_iter().map(|n| n.node).collect();
    let (kept, cleared) = without_bar_overhangs(&plain);
    assert!(!cleared && kept == plain);
    let bar: Vec<AssemblyNode> = over(160.0, Some(50.0)).into_iter().map(|n| n.node).collect();
    let (out, cleared) = without_bar_overhangs(&bar);
    assert!(cleared && out[1].mount.as_ref().is_some_and(|m| m.projection_mm.is_none()));
}

/// Plan test 15, as the code allows it: a stack cannot branch (a coupling
/// sits only on the one port of an adaptive item, and a seat takes only an
/// insert), so every bore seat lies on the cutter's path. A component put
/// in the bar's insert seat is refused by the chain's fit check before any
/// overhang is judged, so the "does not carry" refusal stays a guard.
#[test]
fn a_stack_cannot_branch_so_every_bore_seat_is_on_the_cutters_path() {
    let mut nodes = stated(bare(bar_in_sleeve(0.0)), 1, 160.0);
    let kind = ComponentKind::AdaptiveItem { mcs: ConnectionCode::Cylindrical { d: 20.0 }, csw: ConnectionCode::Cylindrical { d: 16.0 } };
    nodes.push(node(made("D16 adapter", kind), ComponentGeometry::default(), on(1), None));
    let e = refused(&stated(nodes, 3, 20.0), AXIAL, Some(3));
    assert!(matches!(e, LatheAssemblyError::Assembly(AssemblyError::Fit(_))), "{e}");
    // The stop seats of a chain all resolve and all report.
    let (z, x) = ALONG;
    let r = ok(&on_adapter(adapter(z, x, Some(30.0)), 0.0, 0.0), AXIAL, None);
    assert_eq!(r.seats.len(), 2);
    assert!(r.seats.iter().all(|s| !s.stated));
}
