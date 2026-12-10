//! #3643: the shank of a lathe stack, read from its root, and a boring
//! bar in a bore (a VDI sleeve, an adapter in it, a round-shank adapter):
//! the bar sits on the bore's stated stop, runs along the root's axis and
//! cuts on the side that its orientation states. Our own design over the
//! public ISO 13399 roles (MCS, CSW), the DIN 69880 (VDI) shank and the
//! LinuxCNC lathe orientation chart; no vendor source or file consulted.
//!
//! ## The law
//!
//! - A bar or an adapter (any component that is not a solid tool) in a
//!   round or Weldon bore sits at its stated overhang, else on the bore
//!   stop that the component with the bore states, at every level of the
//!   chain (sleeve, adapter, bar). The overhang
//!   ([`crate::tool_assembly::Mount::projection_mm`]) is the distance along
//!   the bore's axis from its nose face to the cutting point; a stated stop
//!   then only bounds it (`lathe_assembly_overhang.rs`). On the stop the
//!   MCS moves the stop depth up the bore. On the nose face the whole bar
//!   would hang out of the bore, and the sleeve or the adapter would be
//!   modelled too far from the tip. A bar with neither an overhang nor a
//!   stop is refused by name, and so is a seat so deep that the cutting
//!   point sits in the bore. A solid tool in the bore is seated by the
//!   spindle chain.
//! - The insert's parent (the bar) runs along the root's axis when the
//!   root is a sleeve or has a round or Weldon shank (also through a face
//!   coupling such as KM), or the bar sits in a bore, also when an adapter
//!   stands between them; else it is refused by name.
//! - One invariant judges the side, on the one composed transform of the
//!   whole chain in the root's (turret) frame: the cutting point stands
//!   on the X side that the orientation states of every turning axis of
//!   the chain along the spindle - each bore it descends from and the
//!   root's own axis (`check_side`). No origin of a single link is read:
//!   a head or a port off the bar axis does not move the reference. A bar
//!   turned half a turn in its bore is refused by name, also when no
//!   component has a body. Centre height (`OffCentre`) is read on the
//!   same composed cutting point, in `resolve_lathe`.

use super::{LatheAssemblyError, LatheStation};
use crate::component::{ComponentKind, CuttingItem, ToolComponent};
use crate::connection_code::ConnectionCode;
use crate::frame::Frame;
use crate::tool_assembly::{AssemblyError, AssemblyNode, Mount};

#[path = "lathe_assembly_overhang.rs"]
mod overhang;
pub use overhang::{BoreSeat, without_bar_overhangs};
pub(super) use overhang::{applied, report};

/// Where a turning stack sits on the lathe and which side it cuts: the
/// station of its root frame, and whether it is an OD holder (else a
/// boring bar).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LatheShank {
    pub station: LatheStation,
    pub outside: bool,
}

/// How far (cosine) a sleeve's bore, or the bar in it, may lean off the
/// sleeve's axis: float dust only.
const BORE_AXIS_TOL: f64 = 1e-9;

/// Why a bar has no seat in its bore.
const NO_STOP: &str = "no bore stop and no overhang is stated, so the bar would hang fully out of the bore - state the bore stop or the overhang";
const TOO_DEEP: &str = "the bore stop is so deep that the cutting point sits inside the bore";

/// A VDI sleeve with a round or Weldon bore: it holds a boring bar.
fn is_sleeve(c: &ToolComponent) -> bool {
    matches!(
        c.kind(),
        ComponentKind::AdaptiveItem {
            mcs: ConnectionCode::Vdi { .. },
            csw: ConnectionCode::Cylindrical { .. } | ConnectionCode::Weldon { .. },
        }
    )
}

/// The port of `parent` that `m` names (else its first one).
fn port_of(parent: &AssemblyNode, m: &Mount) -> String {
    match &m.port {
        Some(p) => p.clone(),
        None => parent.component.ports().first().map(|p| (*p).to_owned()).unwrap_or_default(),
    }
}

/// The shank of the stack `nodes`, read from its root: a rectangular
/// shank is an OD holder across the spindle, a round or Weldon shank a
/// boring bar along it, and a VDI sleeve with a round or Weldon bore
/// holds a boring bar along the spindle - when each port that a child
/// sits on runs along the sleeve's own +Z. Refused by name: no root, any
/// other root coupling (a VDI block states nothing of radial or axial),
/// and a sleeve bore that leans off the sleeve's axis or points back.
pub fn shank_of(nodes: &[AssemblyNode]) -> Result<LatheShank, LatheAssemblyError> {
    let Some((at, root)) = nodes.iter().enumerate().find(|(_, n)| n.mount.is_none()) else {
        return Err(LatheAssemblyError::Assembly(AssemblyError::NoRoot));
    };
    let name = || root.component.name().to_owned();
    let bar = LatheShank { station: LatheStation::AXIAL_SHANK, outside: false };
    if is_sleeve(&root.component) {
        let ports = root.geometry.ports();
        for m in nodes.iter().filter_map(|n| n.mount.as_ref()).filter(|m| m.parent == at) {
            let port = port_of(root, m);
            // A port with no frame is not judged here: the spindle chain
            // (`placed`, in `resolve_lathe`) refuses that mount by name
            // (`AssemblyError::MissingFrame`).
            let Some((_, f)) = ports.iter().find(|(p, _)| *p == port) else { continue };
            if f.z()[2] < 1.0 - BORE_AXIS_TOL {
                return Err(LatheAssemblyError::OffAxisBore { name: name(), port });
            }
        }
        return Ok(bar);
    }
    match root.component.mcs() {
        Some(ConnectionCode::RectShank { .. }) => Ok(LatheShank { station: LatheStation::RADIAL_SHANK, outside: true }),
        Some(ConnectionCode::Cylindrical { .. } | ConnectionCode::Weldon { .. }) => Ok(bar),
        other => {
            let coupling = other.map_or_else(|| "none".to_owned(), ToString::to_string);
            Err(LatheAssemblyError::NeedOrientation { name: name(), coupling })
        }
    }
}

/// A component with a round or Weldon bore (a VDI sleeve, a reduction
/// sleeve, a round-shank adapter): a bar or an adapter sits in it.
fn has_bore(c: &ToolComponent) -> bool {
    matches!(
        c.kind(),
        ComponentKind::AdaptiveItem { csw: ConnectionCode::Cylindrical { .. } | ConnectionCode::Weldon { .. }, .. }
    )
}

/// A component on a round or Weldon shank (a boring bar, a round-shank
/// adapter): as the root it is a boring-bar station along the spindle.
fn has_round_shank(c: &ToolComponent) -> bool {
    matches!(c.mcs(), Some(ConnectionCode::Cylindrical { .. } | ConnectionCode::Weldon { .. }))
}

/// A bar or an adapter seated in a bore: its index, the index of the
/// component with the bore, the bore's frame on the nose face (in that
/// component's own frame), and its stated overhang (`None`: on the stop).
pub(super) struct Seat {
    child: usize,
    parent: usize,
    port: String,
    nose: Frame,
    overhang: Option<f64>,
}

/// `nodes` with each bore that holds a bar or an adapter with no stated
/// overhang moved to its stated stop (the module's law), at every level
/// of the chain (sleeve, adapter, bar), and the seats; a stated overhang
/// is only recorded here ([`applied`] solves it). A non-finite overhang
/// and one of 0 mm or less are refused by name before any placement. A
/// bore of a sleeve root off the
/// sleeve's axis is refused by name here too, also when the orientation
/// is stated (then [`shank_of`] does not run). A stack with no bore
/// comes back as it is.
pub(super) fn seated(nodes: &[AssemblyNode]) -> Result<(Vec<AssemblyNode>, Vec<Seat>), LatheAssemblyError> {
    let mut out = nodes.to_vec();
    let mut seats: Vec<Seat> = Vec::new();
    for (child, n) in nodes.iter().enumerate() {
        let Some(m) = n.mount.as_ref() else { continue };
        // A bad parent index: the spindle chain refuses it by name.
        let Some(holder) = nodes.get(m.parent) else { continue };
        if !has_bore(&holder.component)
            || matches!(n.component.kind(), ComponentKind::CuttingItem(CuttingItem::Solid { .. }))
        {
            continue; // no bore, or a solid shank: the spindle chain seats it on the stop
        }
        let port = port_of(holder, m);
        let refuse = |why: &'static str| LatheAssemblyError::SleeveSeat {
            name: n.component.name().to_owned(),
            holder: holder.component.name().to_owned(),
            port: port.clone(),
            why,
        };
        if let Some(p) = m.projection_mm
            && !p.is_finite()
        {
            let name = n.component.name().to_owned();
            return Err(LatheAssemblyError::Assembly(AssemblyError::NonFinite { name, what: "projection_mm" }));
        }
        // A port with no frame: the spindle chain refuses it by name.
        let Some(nose) = holder.geometry.port(&port).copied() else { continue };
        if holder.mount.is_none() && is_sleeve(&holder.component) && nose.z()[2] < 1.0 - BORE_AXIS_TOL {
            return Err(LatheAssemblyError::OffAxisBore { name: holder.component.name().to_owned(), port });
        }
        if let Some(p) = m.projection_mm {
            if p <= 0.0 {
                return Err(overhang::refused(nodes, child, m.parent, &port, p, overhang::NOT_POSITIVE));
            }
            seats.push(Seat { child, parent: m.parent, port, nose, overhang: Some(p) });
            continue;
        }
        let Some(stop) = holder.geometry.stop(&port) else { return Err(refuse(NO_STOP)) };
        if !seats.iter().any(|s| s.parent == m.parent && s.port == port) {
            let moved = out[m.parent].geometry.port_moved(&port, stop).map_err(|err| {
                LatheAssemblyError::Assembly(AssemblyError::BadFrame { name: holder.component.name().to_owned(), err })
            })?;
            out[m.parent].geometry = moved;
        }
        seats.push(Seat { child, parent: m.parent, port, nose, overhang: None });
    }
    Ok((out, seats))
}

/// The bar's axis and the seats judged on the placed stack (`frames`,
/// the cutting item `cut` and its cutting point `cip`, all in the root's
/// frame): the insert's parent runs along the root's axis when the root
/// is a sleeve or has a round or Weldon shank (a boring-bar station), or
/// the insert's parent sits in a bore, and the cutting
/// point stands out of each bore it descends from.
pub(super) fn check_seated(
    nodes: &[AssemblyNode],
    seats: &[Seat],
    frames: &[Frame],
    cut: usize,
    cip: &Frame,
) -> Result<(), LatheAssemblyError> {
    let Some(at) = nodes.iter().position(|n| n.mount.is_none()) else { return Ok(()) };
    let root = || nodes[at].component.name().to_owned();
    if let Some(m) = &nodes[cut].mount
        && (is_sleeve(&nodes[at].component)
            || has_round_shank(&nodes[at].component)
            || seats.iter().any(|s| s.child == m.parent))
        && let Some(f) = frames.get(m.parent)
        && f.z()[2] < 1.0 - BORE_AXIS_TOL
    {
        return Err(LatheAssemblyError::OffAxisBar { name: nodes[m.parent].component.name().to_owned(), root: root() });
    }
    for s in seats.iter().filter(|s| descends(nodes, cut, s.child)) {
        let Some(pf) = frames.get(s.parent) else { continue };
        let (o, z, c) = (pf.map_point(s.nose.origin()), pf.map_dir(s.nose.z()), cip.origin());
        if (0..3).map(|k| (c[k] - o[k]) * z[k]).sum::<f64>() >= 0.0 {
            let name = nodes[s.child].component.name().to_owned();
            let holder = nodes[s.parent].component.name().to_owned();
            return Err(LatheAssemblyError::SleeveSeat { name, holder, port: s.port.clone(), why: TOO_DEEP });
        }
    }
    Ok(())
}

/// The side of the cut, read on the one composed transform of the chain
/// (the module's law): the cutting point `cip` (in the root's frame)
/// stands off every turning axis of the chain that runs along the spindle
/// (`along`) on the side (`radial`, sign `ox`) that the orientation `q`
/// cuts toward. The turning axes are the axis of each bore that the
/// cutting item descends from (the line about which the bar or the
/// adapter in it can turn), innermost first, named by the component in
/// the bore, and last the root's own axis (its origin and +Z), named by
/// the root. Never the origin of the insert's parent: a head or a port
/// off the bar axis would move the reference. A bar turned half a turn
/// puts the cutting point on the other side: refused by name, also with no
/// body. An orientation that states no X side (5, 7) and an axis across
/// the spindle (an OD holder's shank) are not judged here.
pub(super) fn check_side(
    nodes: &[AssemblyNode],
    seats: &[Seat],
    frames: &[Frame],
    (cut, cip): (usize, &Frame),
    (radial, along): ([f64; 3], [f64; 3]),
    q: u8,
) -> Result<(), LatheAssemblyError> {
    let Some((ox, _)) = crate::orientation::tip_offset(q) else { return Err(LatheAssemblyError::Orientation { q }) };
    if ox == 0.0 {
        return Ok(());
    }
    let dot = |a: [f64; 3], b: [f64; 3]| (0..3).map(|k| a[k] * b[k]).sum::<f64>();
    // The turning axes, innermost first: (a point, the direction, the name).
    let mut axes: Vec<([f64; 3], [f64; 3], usize)> = Vec::new();
    let mut k = cut;
    for _ in 0..=nodes.len() {
        let Some(m) = nodes.get(k).and_then(|n| n.mount.as_ref()) else { break };
        if let Some(s) = seats.iter().find(|s| s.child == k)
            && let Some(pf) = frames.get(s.parent)
        {
            axes.push((pf.map_point(s.nose.origin()), pf.map_dir(s.nose.z()), k));
        }
        k = m.parent;
    }
    if let Some(rf) = frames.get(k) {
        axes.push((rf.origin(), rf.z(), k));
    }
    let c = cip.origin();
    for (p, z, owner) in axes {
        if dot(z, along).abs() < 1.0 - BORE_AXIS_TOL {
            continue; // across the spindle: no side of a bar to judge
        }
        let side = dot(core::array::from_fn(|i| c[i] - p[i]), radial);
        if !(side.is_finite() && side * ox > 0.0) {
            return Err(LatheAssemblyError::CutSide {
                name: nodes[cut].component.name().to_owned(),
                bar: nodes[owner].component.name().to_owned(),
                side,
                q,
            });
        }
    }
    Ok(())
}

/// Is `k` the node `anc` or one of its descendants? The links are
/// cycle-free when this runs (the spindle chain checked them).
fn descends(nodes: &[AssemblyNode], mut k: usize, anc: usize) -> bool {
    for _ in 0..=nodes.len() {
        if k == anc {
            return true;
        }
        match nodes.get(k).and_then(|n| n.mount.as_ref()) {
            Some(m) => k = m.parent,
            None => return false,
        }
    }
    false
}
