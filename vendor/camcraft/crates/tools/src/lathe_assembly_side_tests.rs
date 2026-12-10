//! #3643: the side of the cut and the axis of the bar, judged on the one
//! composed transform of the whole chain in the root's frame. The review
//! probes of head 3a5e73f88 by name. Our own tests over our own resolver.

use crate::component::ComponentKind;
use crate::component_geometry::ComponentGeometry;
use crate::connection_code::ConnectionCode;
use crate::frame::Frame;
use crate::lathe_assembly::{LatheAssemblyError, LatheNode, LatheStation};
use crate::lathe_assembly_sleeve_tests::{bar_in_sleeve, seats};
use crate::lathe_assembly_tests::{made, near, node, ok, refused, seat_at};

const AXIAL: LatheStation = LatheStation::AXIAL_SHANK;

/// One port `CSW` at `origin` with its +Z along `z` and +X along `x`.
pub(crate) fn port(origin: [f64; 3], z: [f64; 3], x: [f64; 3]) -> ComponentGeometry {
    let f = Frame::new(origin, z, x).unwrap_or_else(|e| panic!("{e}"));
    ComponentGeometry::new(vec![("CSW".into(), f)], None, None).unwrap_or_else(|e| panic!("{e}"))
}

/// The KM32 head of the review probe: its seat 3 mm back toward the bar
/// axis from its MCS.
pub(crate) fn km_head() -> crate::component::ToolComponent {
    made("KM32 head", ComponentKind::ToolItem { mcs: ConnectionCode::Km { size: 32 }, seats: seats() })
}

/// Review BLOCKER probe of head 3a5e73f88: the VDI sleeve (stop 50 mm),
/// a Ø25 bar turned `deg` in its bore with a KM32 port 20 mm off its
/// axis, and a KM32 head whose seat is 3 mm back toward the axis: the
/// cutting point stands 17 mm off the bar axis. No bodies.
pub(crate) fn head_off_axis(deg: f64) -> Vec<LatheNode> {
    let mut nodes = bar_in_sleeve(deg);
    let bar = &mut nodes[1].node;
    bar.component = made(
        "S25 bar",
        ComponentKind::AdaptiveItem {
            mcs: ConnectionCode::Cylindrical { d: 25.0 },
            csw: ConnectionCode::Km { size: 32 },
        },
    );
    bar.geometry = port([20.0, 0.0, -201.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    nodes[2].node.mount = crate::lathe_assembly_tests::on(3);
    nodes.push(node(km_head(), seat_at([-3.0, 0.0, 0.0]), crate::lathe_assembly_tests::on(1), None));
    nodes.iter_mut().for_each(|n| n.body = None);
    nodes
}

/// The BLOCKER of head 3a5e73f88: the side is judged from the axis of
/// the bar in its bore, not from the origin of the insert's parent. The
/// turned bar (cutting point at -17 mm) is refused by name, the valid one
/// (+17 mm) resolves with its tip at [16.2, 0, -210.2].
#[test]
fn the_side_is_judged_from_the_bar_axis_not_from_the_head_origin() {
    for q in [None, Some(3)] {
        let e = refused(&head_off_axis(180.0), AXIAL, q);
        assert!(
            matches!(e, LatheAssemblyError::CutSide { ref bar, side, q: 3, .. } if bar == "S25 bar" && (side + 17.0).abs() < 1e-6),
            "{e}"
        );
        let r = ok(&head_off_axis(0.0), AXIAL, q);
        assert!(near(r.placement.tip, [16.2, 0.0, -210.2]), "{:?}", r.placement.tip);
        assert_eq!(r.params.orientation, 3);
    }
}

/// Review SHOULD-FIX of head 3a5e73f88: a round-shank adapter root with a
/// KM32 face coupling across its axis (+Z along +X) puts the bar across
/// the spindle. A round shank is a boring bar station: the bar must run
/// along the root's axis, so it is refused by name (`OffAxisBar`), with a
/// derived or a stated orientation. The same coupling along the axis
/// resolves.
#[test]
fn a_bar_across_the_spindle_on_a_round_shank_face_coupling_is_refused_by_name() {
    let stack = |z: [f64; 3], x: [f64; 3]| {
        let root = made(
            "D32 KM adapter",
            ComponentKind::AdaptiveItem {
                mcs: ConnectionCode::Cylindrical { d: 32.0 },
                csw: ConnectionCode::Km { size: 32 },
            },
        );
        let bar = made("KM32 bar", ComponentKind::ToolItem { mcs: ConnectionCode::Km { size: 32 }, seats: seats() });
        vec![
            node(root, port([0.0, 0.0, -10.0], z, x), None, None),
            node(bar, seat_at([17.0, 0.0, -201.0]), crate::lathe_assembly_tests::on(0), None),
            node(
                crate::lathe_assembly_tests::insert("CNMG120408"),
                ComponentGeometry::default(),
                crate::lathe_assembly_tests::on(1),
                None,
            ),
        ]
    };
    let across = stack([1.0, 0.0, 0.0], [0.0, 0.0, -1.0]);
    for q in [None, Some(3)] {
        let e = refused(&across, AXIAL, q);
        assert!(
            matches!(e, LatheAssemblyError::OffAxisBar { ref name, ref root } if name == "KM32 bar" && root == "D32 KM adapter"),
            "{e}"
        );
        let r = ok(&stack([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]), AXIAL, q);
        assert!(near(r.placement.tip, [16.2, 0.0, -210.2]), "{:?}", r.placement.tip);
    }
}

// ---- The sweep: chains x bar turns x orientations x bodies ----

/// The LinuxCNC lathe chart written out by hand (the X and Z sign of the
/// control point from the nose centre), independent of
/// `orientation::tip_offset`.
const CHART: [(u8, f64, f64); 8] = [
    (1, -1.0, 1.0),
    (2, -1.0, -1.0),
    (3, 1.0, -1.0),
    (4, 1.0, 1.0),
    (5, 0.0, 1.0),
    (6, -1.0, 0.0),
    (7, 0.0, -1.0),
    (8, 1.0, 0.0),
];

/// The nose radius of a CNMG120408 (mm) and the centre-height limit, as
/// plain numbers.
const R: f64 = 0.8;
const CENTRE: f64 = 0.01;

/// One chain of the sweep, built for a bar turn `deg`: the nodes, the
/// name of the component in the innermost bore (or the root bar), the
/// half-width of that bar's body box (mm), and the CRP's Z in the root's
/// frame. Every chain puts the CRP 17 mm off the bar axis, turned with it.
struct Chain {
    nodes: Vec<LatheNode>,
    bar: &'static str,
    half: f64,
    crp_z: f64,
}

fn boxed(lo: [f64; 3], hi: [f64; 3]) -> Option<crate::lathe_assembly::LatheBody> {
    Some(crate::lathe_assembly_tests::body(&[crate::lathe_assembly_tests::bx(lo, hi)]))
}

fn strip(mut nodes: Vec<LatheNode>, bodies: bool) -> Vec<LatheNode> {
    if !bodies {
        nodes.iter_mut().for_each(|n| n.body = None);
    }
    nodes
}

/// A round bore `CSW` `depth` deep along +Z with its stop `stop` in.
fn bore(depth: f64, stop: f64) -> ComponentGeometry {
    port([0.0, 0.0, -depth], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]).with_stop("CSW", stop).unwrap_or_else(|e| panic!("{e}"))
}

fn round(name: &str, d: f64) -> crate::component::ToolComponent {
    made(name, ComponentKind::ToolItem { mcs: ConnectionCode::Cylindrical { d }, seats: seats() })
}

fn adaptive(name: &str, d: f64, bore_d: f64) -> crate::component::ToolComponent {
    made(
        name,
        ComponentKind::AdaptiveItem {
            mcs: ConnectionCode::Cylindrical { d },
            csw: ConnectionCode::Cylindrical { d: bore_d },
        },
    )
}

fn turned(parent: usize, deg: f64) -> Option<crate::tool_assembly::Mount> {
    crate::lathe_assembly_tests::on(parent).map(|m| crate::tool_assembly::Mount { z_rot_deg: deg, ..m })
}

fn cnmg(parent: usize) -> LatheNode {
    node(
        crate::lathe_assembly_tests::insert("CNMG120408"),
        ComponentGeometry::default(),
        crate::lathe_assembly_tests::on(parent),
        None,
    )
}

const BAR25: ([f64; 3], [f64; 3]) = ([-12.5, -12.5, -200.0], [12.5, 12.5, 0.0]);
const BAR20: ([f64; 3], [f64; 3]) = ([-10.0, -10.0, -200.0], [10.0, 10.0, 0.0]);

/// The chains of the sweep, by name, for a bar turn `deg` (`None`: the
/// chain has no body variant).
fn chain(which: &str, deg: f64, bodies: bool) -> Option<Chain> {
    let (s, c) = (deg.to_radians().sin(), deg.to_radians().cos());
    let sleeve = || {
        let k = ComponentKind::AdaptiveItem {
            mcs: ConnectionCode::Vdi { d: 40 },
            csw: ConnectionCode::Cylindrical { d: 25.0 },
        };
        node(made("VDI40 sleeve", k), bore(60.0, 50.0), None, boxed([-30.0, -30.0, -60.0], [30.0, 30.0, 0.0]))
    };
    let out = match which {
        // The bar is the root: its seat frame is turned instead of a mount.
        "bar direct" => {
            let f = Frame::new([17.0 * c, 17.0 * s, -201.0], [0.0, 0.0, 1.0], [c, s, 0.0])
                .unwrap_or_else(|e| panic!("{e}"));
            let geo = ComponentGeometry::new(vec![("CSW1".into(), f)], None, None).unwrap_or_else(|e| panic!("{e}"));
            Chain {
                nodes: vec![node(round("S25 bar", 25.0), geo, None, boxed(BAR25.0, BAR25.1)), cnmg(0)],
                bar: "S25 bar",
                half: 12.5,
                crp_z: -201.0,
            }
        }
        "bar in sleeve" => Chain {
            nodes: vec![
                sleeve(),
                node(round("S25 bar", 25.0), seat_at([17.0, 0.0, -201.0]), turned(0, deg), boxed(BAR25.0, BAR25.1)),
                cnmg(1),
            ],
            bar: "S25 bar",
            half: 12.5,
            crp_z: -211.0,
        },
        // Sleeve stop 50 (adapter MCS at -10), adapter bore 40 deep with
        // its stop 30 in (bar MCS at -20): the CRP at -221.
        "bar in adapter in sleeve" | "adapter turned in sleeve" => {
            let (a, b) = if which == "bar in adapter in sleeve" { (0.0, deg) } else { (deg, 0.0) };
            Chain {
                nodes: vec![
                    sleeve(),
                    node(
                        adaptive("D20 adapter", 25.0, 20.0),
                        bore(40.0, 30.0),
                        turned(0, a),
                        boxed([-12.5, -12.5, -40.0], [12.5, 12.5, 0.0]),
                    ),
                    node(round("S20 bar", 20.0), seat_at([17.0, 0.0, -201.0]), turned(1, b), boxed(BAR20.0, BAR20.1)),
                    cnmg(2),
                ],
                bar: "S20 bar",
                half: 10.0,
                crp_z: -221.0,
            }
        }
        "round-shank adapter root" => Chain {
            nodes: vec![
                node(
                    adaptive("D32 adapter", 32.0, 20.0),
                    bore(40.0, 30.0),
                    None,
                    boxed([-16.0, -16.0, -40.0], [16.0, 16.0, 0.0]),
                ),
                node(round("S20 bar", 20.0), seat_at([17.0, 0.0, -201.0]), turned(0, deg), boxed(BAR20.0, BAR20.1)),
                cnmg(1),
            ],
            bar: "S20 bar",
            half: 10.0,
            crp_z: -211.0,
        },
        "head off the bar axis" if !bodies => {
            Chain { nodes: head_off_axis(deg), bar: "S25 bar", half: 12.5, crp_z: -211.0 }
        }
        _ => return None,
    };
    Some(Chain { nodes: strip(out.nodes, bodies), ..out })
}

/// What the resolver must answer, by hand from the chain's geometry: the
/// CRP stands 17 mm off the bar axis at the bar's turn, in the root's
/// frame (X radial, Y centre height). The checks in the resolver's order:
/// centre height, then (with bodies) the bar body past a cutting line of
/// the nose centre, then the side of the bar axis that the orientation
/// states.
#[derive(Debug, PartialEq)]
enum Want {
    Tip([f64; 3]),
    OffCentre,
    PastEdge(Vec<char>),
    CutSide,
}

fn want(ch: &Chain, deg: f64, q: u8, bodies: bool) -> Want {
    let (x, y) = (17.0 * deg.to_radians().cos(), 17.0 * deg.to_radians().sin());
    let (_, ox, oz) = CHART[usize::from(q - 1)];
    if y.abs() > CENTRE {
        return Want::OffCentre;
    }
    let tip = [x - R * ox, 0.0, ch.crp_z - R * oz];
    if bodies {
        let mut axes = Vec::new();
        // The bar's body spans -half..half about the bar axis (X = 0) and
        // starts 1 mm above the CRP; it runs far past the near-tip window.
        if ox != 0.0 && ch.half - ox * tip[0] > R {
            axes.push('X');
        }
        if oz > 0.0 {
            axes.push('Z');
        }
        if !axes.is_empty() {
            return Want::PastEdge(axes);
        }
    }
    if ox != 0.0 && x * ox <= 0.0 {
        return Want::CutSide;
    }
    Want::Tip(tip)
}

const CHAINS: [&str; 6] = [
    "bar direct",
    "bar in sleeve",
    "bar in adapter in sleeve",
    "adapter turned in sleeve",
    "round-shank adapter root",
    "head off the bar axis",
];

/// The task of the review of head 3a5e73f88: every chain, every quarter
/// turn of the bar about its axis, every orientation (derived as 3, and
/// stated 1-8: the mirrored ones 2 and 6 on a bar turned half a turn
/// resolve), with and without bodies, against [`want`]. A refusal is
/// checked by its name and the component it names.
#[test]
fn the_sweep_of_chains_turns_and_orientations_matches_the_geometry() {
    let mut seen = 0;
    for which in CHAINS {
        for bodies in [false, true] {
            for deg in [0.0, 90.0, 180.0, 270.0, -180.0] {
                let Some(ch) = chain(which, deg, bodies) else { continue };
                for stated in [None, Some(1), Some(2), Some(3), Some(4), Some(5), Some(6), Some(7), Some(8)] {
                    let q = stated.unwrap_or(3); // a right-hand seat on a bar derives 3
                    let case = format!("{which}, {deg} deg, q {stated:?}, bodies {bodies}");
                    let got = crate::lathe_assembly::resolve_lathe(&ch.nodes, AXIAL, stated);
                    match (want(&ch, deg, q, bodies), got) {
                        (Want::Tip(t), Ok(r)) => {
                            assert!(near(r.placement.tip, t), "{case}: tip {:?}, want {t:?}", r.placement.tip);
                            assert_eq!(r.params.orientation, q, "{case}");
                        }
                        (Want::OffCentre, Err(LatheAssemblyError::OffCentre { ref name, off })) => {
                            assert!(name == "CNMG120408" && (off.abs() - 17.0).abs() < 1e-6, "{case}: {name} {off}");
                        }
                        (Want::PastEdge(axes), Err(LatheAssemblyError::BodyPastEdge { ref name, axis, .. })) => {
                            assert!(name == ch.bar && axes.contains(&axis), "{case}: {name} {axis}, want {axes:?}");
                        }
                        (Want::CutSide, Err(LatheAssemblyError::CutSide { ref name, ref bar, side, q: got_q })) => {
                            assert!(
                                name == "CNMG120408" && bar == ch.bar && got_q == q,
                                "{case}: {name} {bar} {got_q}"
                            );
                            assert!((side.abs() - 17.0).abs() < 1e-6, "{case}: side {side}");
                        }
                        (w, g) => panic!("{case}: want {w:?}, got {g:?}"),
                    }
                    seen += 1;
                }
            }
        }
    }
    // 5 chains with bodies and without, 1 without: 11 x 5 turns x 9.
    assert_eq!(seen, 11 * 5 * 9);
}
