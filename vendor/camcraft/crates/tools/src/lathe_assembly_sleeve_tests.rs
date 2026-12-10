//! #3643: a boring bar in a VDI sleeve - the axial station, the bar's
//! own orientation and the clearance bands read on the sleeve and the bar
//! together - and the sleeve refusals by name: a bore off the sleeve's
//! axis, a VDI block, and a component with no body in a stack that states
//! bodies. Our own tests over our own resolver.

use crate::component::{ComponentKind, InsertSeat};
use crate::component_geometry::ComponentGeometry;
use crate::connection_code::ConnectionCode;
use crate::frame::Frame;
use crate::insert_codes::Hand;
use crate::insert_seat::{Clamping, HolderStyle, InsertSeatSpec};
use crate::lathe_assembly::{CENTRE_TOL, LatheAssemblyError, LatheNode, LatheShank, LatheStation, shank_of};
use crate::lathe_assembly_tests::{body, bx, insert, made, near, node, ok, on, refused, seat_at, turning};
use crate::lathe_holder::{LatheBodyError, LatheClearance};
use crate::tool_assembly::{AssemblyError, AssemblyNode, Mount};

/// A VDI sleeve (a body 60 mm deep, 30 mm about its axis, its bore stop
/// 50 mm in) with a 25 mm boring bar 200 mm long and its insert 17 mm
/// off the bar axis.
pub(crate) fn bar_in_sleeve(z_rot_deg: f64) -> Vec<LatheNode> {
    bar_on_stop(z_rot_deg, Some(50.0))
}

/// The bar's one seat: a right-hand CNMG seat, `CSW1`.
pub(crate) fn seats() -> Vec<InsertSeat> {
    let spec = InsertSeatSpec {
        clamping: Clamping::P,
        shape: crate::insert_codes::InsertShape::C,
        style: HolderStyle::from_letter('L').unwrap_or_else(|| panic!("style")),
        clearance: crate::insert_codes::Clearance::N,
        hand: Hand::R,
        size: 12,
        thickness: None,
    };
    vec![InsertSeat { port: "CSW1".into(), spec }]
}

/// [`bar_in_sleeve`] with the bore stop `stop` (`None`: no stop stated).
pub(crate) fn bar_on_stop(z_rot_deg: f64, stop: Option<f64>) -> Vec<LatheNode> {
    let sleeve = made(
        "VDI40 sleeve",
        ComponentKind::AdaptiveItem {
            mcs: ConnectionCode::Vdi { d: 40 },
            csw: ConnectionCode::Cylindrical { d: 25.0 },
        },
    );
    let bar = made("S25 bar", ComponentKind::ToolItem { mcs: ConnectionCode::Cylindrical { d: 25.0 }, seats: seats() });
    let axial = ComponentGeometry::axial("CSW", 60.0, None).unwrap_or_else(|e| panic!("{e}"));
    let sleeve_geo = match stop {
        Some(d) => axial.with_stop("CSW", d).unwrap_or_else(|e| panic!("{e}")),
        None => axial,
    };
    let mount = Some(Mount { z_rot_deg, ..on(0).unwrap_or_else(|| unreachable!()) });
    vec![
        node(sleeve, sleeve_geo, None, Some(body(&[bx([-30.0, -30.0, -60.0], [30.0, 30.0, 0.0])]))),
        node(bar, seat_at([17.0, 0.0, -201.0]), mount, Some(body(&[bx([-12.5, -12.5, -200.0], [12.5, 12.5, 0.0])]))),
        node(insert("CNMG120408"), ComponentGeometry::default(), on(1), None),
    ]
}

#[test]
fn a_boring_bar_in_a_sleeve_is_judged_as_one_body() {
    let nodes = bar_in_sleeve(0.0);
    // #3643: a VDI sleeve with a round bore along its axis holds a boring
    // bar: the station is axial and the orientation derives as the bar's
    // own (3, a right-hand bar), the same as when it is stated.
    let plain: Vec<AssemblyNode> = nodes.iter().map(|n| n.node.clone()).collect();
    assert_eq!(shank_of(&plain), Ok(LatheShank { station: LatheStation::AXIAL_SHANK, outside: false }));
    let derived = ok(&nodes, LatheStation::AXIAL_SHANK, None);
    assert_eq!((derived.params.orientation, derived.params.stated), (3, false));
    let r = ok(&nodes, LatheStation::AXIAL_SHANK, Some(3));
    assert_eq!((derived.placement, &derived.clearance), (r.placement, &r.clearance));
    // The bar's MCS sits on the bore stop, 10 mm down the sleeve;
    // orientation 3 puts the nose centre 0.8 mm in from the CRP and 0.8 mm
    // away from the chuck.
    assert!(near(r.placement.tip, [16.2, 0.0, -210.2]), "{:?}", r.placement.tip);
    let clear = r.clearance.unwrap_or_else(|| panic!("no clearance"));
    assert!((clear.z_hi() - 210.2).abs() < 1e-6, "the sleeve is in the bands: {}", clear.z_hi());
    // The sleeve alone stands 150 mm from the tip: the tip gap is read
    // on the whole stack, never on the sleeve by itself.
    let sleeve = body(&[bx([-30.0, -30.0, -60.0], [30.0, 30.0, 0.0])]);
    let alone = r.placement.place(sleeve.facets()).unwrap_or_else(|e| panic!("{e}"));
    assert_eq!(LatheClearance::of(&alone), Err(LatheBodyError::TipAway));
    // Turned half a turn, the insert stands behind the bar.
    assert!(matches!(
        refused(&bar_in_sleeve(180.0), LatheStation::AXIAL_SHANK, Some(3)),
        LatheAssemblyError::BodyPastEdge { ref name, axis: 'X', .. } if name == "S25 bar"
    ));
}

/// #3643: a sleeve bore across the sleeve or pointing back, and a VDI
/// block (a rectangular pocket: radial or axial is not stated), give no
/// derived station; each is refused by name, the bore also with a stated
/// orientation.
#[test]
fn a_sleeve_bore_off_its_axis_and_a_vdi_block_are_refused_by_name() {
    let frame = |z: [f64; 3], x: [f64; 3]| Frame::new([0.0, 0.0, -60.0], z, x).unwrap_or_else(|e| panic!("{e}"));
    for f in [frame([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]), frame([0.0, 0.0, -1.0], [1.0, 0.0, 0.0])] {
        let mut nodes = bar_in_sleeve(0.0);
        nodes[0].node.geometry = ComponentGeometry::new(vec![("CSW".into(), f)], None, None)
            .and_then(|g| g.with_stop("CSW", 50.0))
            .unwrap_or_else(|e| panic!("{e}"));
        for q in [None, Some(3)] {
            let e = refused(&nodes, LatheStation::AXIAL_SHANK, q);
            assert!(
                matches!(e, LatheAssemblyError::OffAxisBore { ref name, ref port } if name == "VDI40 sleeve" && port == "CSW"),
                "{e}"
            );
            assert!(e.to_string().contains("VDI40 sleeve") && e.to_string().contains("'CSW'"), "{e}");
        }
    }
    let mut nodes = bar_in_sleeve(0.0);
    let block = ComponentKind::AdaptiveItem {
        mcs: ConnectionCode::Vdi { d: 40 },
        csw: ConnectionCode::RectShank { h: 25, b: 25 },
    };
    nodes[0].node.component = made("VDI40 block", block);
    let plain: Vec<AssemblyNode> = nodes.iter().map(|n| n.node.clone()).collect();
    assert!(matches!(
        shank_of(&plain),
        Err(LatheAssemblyError::NeedOrientation { ref name, .. }) if name == "VDI40 block"
    ));
}

/// #3643: the bands are read on every body of the stack or on none. A
/// sleeve with no body under a bar with one (or the other way round) is
/// refused by name: the sleeve is the widest obstacle, and bands from the
/// bar alone would pass a tool that the sleeve collides with. A stack
/// where no component states a body has no bands, as before, and a
/// holder whose insert has no body is unchanged (the insert plate is
/// judged by its cut model, never by the bands).
#[test]
fn a_component_with_no_body_in_a_stack_with_bodies_is_refused_by_name() {
    for (gone, name) in [(0, "VDI40 sleeve"), (1, "S25 bar")] {
        let mut nodes = bar_in_sleeve(0.0);
        nodes[gone].body = None;
        for q in [None, Some(3)] {
            let e = refused(&nodes, LatheStation::AXIAL_SHANK, q);
            assert!(matches!(e, LatheAssemblyError::NoBody { name: ref n } if n == name), "{e}");
            assert!(e.to_string().contains(name) && e.to_string().contains("no lathe body"), "{e}");
        }
    }
    let mut bare = bar_in_sleeve(0.0);
    for n in &mut bare {
        n.body = None;
    }
    let r = ok(&bare, LatheStation::AXIAL_SHANK, None);
    assert!(r.clearance.is_none() && r.placed.is_empty(), "no body states no bands");
    assert!(near(r.placement.tip, [16.2, 0.0, -210.2]), "{:?}", r.placement.tip);
    let holder = turning("PCLNR2525M12", "CNMG120408");
    assert!(holder[1].body.is_none());
    assert!(ok(&holder, LatheStation::RADIAL_SHANK, None).clearance.is_some(), "a holder with a bodyless insert");
}

/// #3643: a sleeve whose bore port has no frame passes [`shank_of`] (it
/// does not judge that mount) and is refused by name by the spindle
/// chain in [`crate::lathe_assembly::resolve_lathe`].
#[test]
fn a_sleeve_bore_with_no_frame_is_refused_by_the_spindle_chain() {
    let mut nodes = bar_in_sleeve(0.0);
    nodes[0].node.geometry = ComponentGeometry::default();
    let plain: Vec<AssemblyNode> = nodes.iter().map(|n| n.node.clone()).collect();
    assert!(shank_of(&plain).is_ok());
    let e = refused(&nodes, LatheStation::AXIAL_SHANK, None);
    assert!(
        matches!(e, LatheAssemblyError::Assembly(AssemblyError::MissingFrame { ref name, .. }) if name == "VDI40 sleeve"),
        "{e}"
    );
}

/// #3643 (review probe 1 of head a274e98e2): the bar sits on the bore
/// stop that the sleeve states, never on the nose face. A stop 50 mm in
/// puts the tip 50 mm nearer the sleeve than a bar hanging out of the
/// bore, and the sleeve 150 mm from the tip in the bands, not 200 mm.
#[test]
fn a_stated_bore_stop_seats_the_bar_in_the_sleeve() {
    for (stop, z) in [(50.0, -210.2), (10.0, -250.2)] {
        let r = ok(&bar_on_stop(0.0, Some(stop)), LatheStation::AXIAL_SHANK, Some(3));
        assert!(near(r.placement.tip, [16.2, 0.0, z]), "stop {stop}: {:?}", r.placement.tip);
        let clear = r.clearance.unwrap_or_else(|| panic!("no clearance"));
        assert!((clear.z_hi() + z).abs() < 1e-6, "stop {stop}: {}", clear.z_hi());
    }
}

/// #3643: a bar in a sleeve with no seat is refused by name: no stated
/// bore stop (it would hang fully out of the bore), a stated overhang
/// (not supported yet), and a stop so deep that the cutting point sits
/// in the sleeve.
#[test]
fn a_bar_in_a_sleeve_with_no_seat_is_refused_by_name() {
    let seat = |e: &LatheAssemblyError, part: &str| {
        assert!(
            matches!(e, LatheAssemblyError::SleeveSeat { name, holder, port, why }
                if name == "S25 bar" && holder == "VDI40 sleeve" && port == "CSW" && why.contains(part)),
            "{e}"
        );
        assert!(e.to_string().contains("'S25 bar'") && e.to_string().contains("'VDI40 sleeve'"), "{e}");
    };
    for q in [None, Some(3)] {
        seat(&refused(&bar_on_stop(0.0, None), LatheStation::AXIAL_SHANK, q), "no bore stop");
        // The CRP is 201 mm down the bar: a stop 201 mm in puts it on the
        // nose face, inside the bore; one 200 mm in leaves it 1 mm out (no
        // bodies here: the sleeve's body would stand past the cutting line).
        seat(&refused(&bar_on_stop(0.0, Some(201.0)), LatheStation::AXIAL_SHANK, q), "inside the bore");
        let mut out = bar_on_stop(0.0, Some(200.0));
        out.iter_mut().for_each(|n| n.body = None);
        assert!(near(ok(&out, LatheStation::AXIAL_SHANK, q).placement.tip, [16.2, 0.0, -60.2]));
    }
}

/// #3643 (review probe 2 of head a274e98e2): a bar turned in its bore
/// takes its cutting point off centre height; past [`CENTRE_TOL`] it is
/// refused by name, with or without bodies. 5 degrees with the insert
/// 17 mm off the bar axis is 1.48 mm off; 0.01 degrees is 0.003 mm.
#[test]
fn a_bar_turned_off_centre_in_its_bore_is_refused_by_name() {
    for bodies in [true, false] {
        for q in [None, Some(3)] {
            let mut nodes = bar_in_sleeve(5.0);
            if !bodies {
                nodes.iter_mut().for_each(|n| n.body = None);
            }
            let e = refused(&nodes, LatheStation::AXIAL_SHANK, q);
            assert!(
                matches!(e, LatheAssemblyError::OffCentre { ref name, off } if name == "CNMG120408" && (off.abs() - 1.482).abs() < 1e-3),
                "{e}"
            );
            assert!(e.to_string().contains("CNMG120408") && e.to_string().contains("1.482 mm off centre"), "{e}");
        }
    }
    let r = ok(&bar_in_sleeve(0.01), LatheStation::AXIAL_SHANK, Some(3));
    assert!(r.placement.tip[1].abs() < CENTRE_TOL, "{:?}", r.placement.tip);
}

/// #3643 (review SHOULD-FIX of head a274e98e2): in sleeve - adapter -
/// bar, the bar runs along the sleeve's axis; an adapter whose bore runs
/// across it is refused by name, also with no bodies (nothing else judges
/// it then). The same adapter with its bore along the axis resolves.
#[test]
fn a_bar_across_the_sleeve_axis_on_an_adapter_is_refused_by_name() {
    let stack = |z: [f64; 3], x: [f64; 3]| {
        let mut nodes = bar_in_sleeve(0.0);
        let kind = ComponentKind::AdaptiveItem {
            mcs: ConnectionCode::Cylindrical { d: 25.0 },
            csw: ConnectionCode::Cylindrical { d: 20.0 },
        };
        let f = Frame::new([0.0, 0.0, -40.0], z, x).unwrap_or_else(|e| panic!("{e}"));
        let geo = ComponentGeometry::new(vec![("CSW".into(), f)], None, None)
            .and_then(|g| g.with_stop("CSW", 30.0))
            .unwrap_or_else(|e| panic!("{e}"));
        let adapter = node(made("D20 adapter", kind), geo, on(0), None);
        let bar = &mut nodes[1].node;
        bar.component = made(
            "S20 bar",
            ComponentKind::ToolItem { mcs: ConnectionCode::Cylindrical { d: 20.0 }, seats: seats() },
        );
        bar.mount = on(3);
        nodes.push(adapter);
        nodes.iter_mut().for_each(|n| n.body = None);
        nodes
    };
    let across = stack([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
    for q in [None, Some(3)] {
        let e = refused(&across, LatheStation::AXIAL_SHANK, q);
        assert!(
            matches!(e, LatheAssemblyError::OffAxisBar { ref name, ref root } if name == "S20 bar" && root == "VDI40 sleeve"),
            "{e}"
        );
        assert!(e.to_string().contains("'S20 bar'") && e.to_string().contains("along the axis"), "{e}");
    }
    // On the adapter's stop (30 mm up its bore, which is 40 mm deep): the
    // bar's MCS is 10 mm below the sleeve's stop, the tip 220.2 mm down.
    let along = ok(&stack([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]), LatheStation::AXIAL_SHANK, Some(3));
    assert!(near(along.placement.tip, [16.2, 0.0, -220.2]), "{:?}", along.placement.tip);
}
