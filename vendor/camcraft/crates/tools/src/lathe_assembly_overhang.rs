//! #3643: the stated overhang of a bar or an adapter in a bore of a
//! lathe stack (nose face to cutting point along the bore's axis). Our own
//! design over the public ISO 13399 roles (MCS, CSW, the cutting reference
//! point); overhang as nose face to cutting edge is general shop usage and
//! public tooling handbooks. No vendor source or file consulted.
//!
//! ## The law
//!
//! - The overhang of a component in a round or Weldon bore is the distance
//!   (mm) along the bore's axis from the bore's nose face (the port frame's
//!   origin) to the composed cutting point of the stack: the same measure
//!   as a solid tool's stickout. Any component that is not a solid tool
//!   may state it ([`crate::tool_assembly::Mount::projection_mm`]).
//! - A stated overhang wins over the bore stop; a stated stop only bounds
//!   it (the shank may not go past it). With no stated stop the bar sits at
//!   its overhang (a through bore).
//! - Every level is measured on its own bore, innermost first: a shift at
//!   an inner bore moves the cutting point rigidly with everything below it.
//! - The postcondition: after the final placement the measured distance
//!   from each stated bore's nose face to the cutting point equals the
//!   stated value within [`POST_TOL`] mm, or the stack is refused by name.

use super::{Seat, descends, has_bore};
use crate::component::{ComponentKind, CuttingItem};
use crate::frame::Frame;
use crate::lathe_assembly::LatheAssemblyError;
use crate::tool_assembly::{AssemblyError, AssemblyNode, placed};

/// How far (mm) the shank may go past a stated stop, and how much of it
/// must stay in the bore: the spindle chain's stickout tolerance.
const STOP_TOL: f64 = crate::tool_assembly::AXIS_TOL;

/// How far (mm) the measured overhang may differ from the stated one
/// after the final placement: float dust on lengths up to 2000 mm.
pub(crate) const POST_TOL: f64 = 1e-9;

pub(super) const NOT_POSITIVE: &str = "the overhang must be more than 0 mm";
const NO_SHANK: &str = "the overhang leaves no shank in the bore";
const PAST_STOP: &str = "the overhang pushes the shank past the bore stop";
const OFF_PATH: &str = "an overhang is measured to the cutting point, which this component does not carry";
const UNMEASURED: &str = "the overhang cannot be measured along this bore";

/// One bar or adapter in a bore, as resolved.
#[derive(Clone, Debug, PartialEq)]
pub struct BoreSeat {
    /// The index of the component in the bore.
    pub child: usize,
    /// The index of the component with the bore.
    pub holder: usize,
    pub port: String,
    /// Nose face to the cutting point, along the bore axis (mm).
    pub overhang_mm: f64,
    /// How far the child's MCS sits up the bore from the nose face (mm).
    pub in_bore_mm: f64,
    /// Whether the mount stated the overhang (else the bore stop seats it).
    pub stated: bool,
}

/// The refusal of the overhang `p` of node `child` in the bore `port` of
/// node `holder`.
pub(super) fn refused(
    nodes: &[AssemblyNode],
    child: usize,
    holder: usize,
    port: &str,
    p: f64,
    why: &'static str,
) -> LatheAssemblyError {
    let name = |i: usize| nodes.get(i).map_or_else(String::new, |n| n.component.name().to_owned());
    LatheAssemblyError::BarOverhang { name: name(child), holder: name(holder), port: port.to_owned(), overhang: p, why }
}

/// The seat `s` read on the placed `frames` (root frame) and the cutting
/// point `cip`: (nose face to the cutting point, nose face up to the
/// child's MCS), both along the bore's axis.
fn along(s: &Seat, frames: &[Frame], cip: [f64; 3]) -> Option<(f64, f64)> {
    let pf = frames.get(s.parent)?;
    let (o, z) = (pf.map_point(s.nose.origin()), pf.map_dir(s.nose.z()));
    let up = |a: [f64; 3]| (0..3).map(|k| (a[k] - o[k]) * z[k]).sum::<f64>();
    let child = frames.get(s.child)?;
    Some((-up(cip), up(child.origin())))
}

/// How many links node `k` stands below the root (cycle-free here).
fn depth(nodes: &[AssemblyNode], mut k: usize) -> usize {
    let mut d = 0;
    while let Some(m) = nodes.get(k).and_then(|n| n.mount.as_ref()) {
        if d > nodes.len() {
            break;
        }
        d += 1;
        k = m.parent;
    }
    d
}

/// `nodes` with each stated overhang of `seats` turned into a moved bore
/// port and the mount's projection cleared (the module's law). With no
/// stated overhang the nodes come back as they are, and nothing is
/// placed. Refused by name: an overhang on a component that the cutting
/// item does not descend from, one that leaves no shank in the bore, and
/// one that pushes the shank past a stated stop. A broken chain is
/// refused by the spindle chain first, under its own name.
pub(crate) fn applied(nodes: Vec<AssemblyNode>, seats: &[Seat]) -> Result<Vec<AssemblyNode>, LatheAssemblyError> {
    let mut stated: Vec<(&Seat, f64)> = seats.iter().filter_map(|s| s.overhang.map(|p| (s, p))).collect();
    if stated.is_empty() {
        return Ok(nodes);
    }
    let mut work = nodes;
    // All levels at once: the spindle chain refuses a projection on any
    // component that is not a solid tool.
    for (s, _) in &stated {
        if let Some(m) = work.get_mut(s.child).and_then(|n| n.mount.as_mut()) {
            m.projection_mm = None;
        }
    }
    let (_, cut, _) = placed(&work)?;
    if let Some((s, p)) = stated.iter().find(|(s, _)| !descends(&work, cut, s.child)) {
        return Err(refused(&work, s.child, s.parent, &s.port, *p, OFF_PATH));
    }
    stated.sort_by_key(|(s, _)| core::cmp::Reverse(depth(&work, s.child)));
    for (s, p) in stated {
        let (frames, _, cip) = placed(&work)?;
        let no = |why| refused(&work, s.child, s.parent, &s.port, p, why);
        let Some((len, _)) = along(s, &frames, cip.origin()) else { return Err(no(UNMEASURED)) };
        let shift = len - p;
        if !shift.is_finite() {
            return Err(no(UNMEASURED));
        }
        if shift <= STOP_TOL {
            return Err(no(NO_SHANK));
        }
        if let Some(stop) = work[s.parent].geometry.stop(&s.port)
            && shift > stop + STOP_TOL
        {
            return Err(no(PAST_STOP));
        }
        let holder = &work[s.parent];
        let moved = holder.geometry.port_moved(&s.port, shift).map_err(|err| {
            LatheAssemblyError::Assembly(AssemblyError::BadFrame { name: holder.component.name().to_owned(), err })
        })?;
        work[s.parent].geometry = moved;
    }
    Ok(work)
}

/// Every seat read back from the final placement (`frames` in the root
/// frame, the cutting item `cut` and its cutting point `cip`), and the
/// postcondition for each stated overhang on the cutter's path. A stop
/// seat and a seat off the cutter's path are reported, never refused.
pub(crate) fn report(
    nodes: &[AssemblyNode],
    seats: &[Seat],
    frames: &[Frame],
    (cut, cip): (usize, &Frame),
) -> Result<Vec<BoreSeat>, LatheAssemblyError> {
    let mut out = Vec::with_capacity(seats.len());
    for s in seats {
        let read = along(s, frames, cip.origin());
        if let Some(p) = s.overhang
            && descends(nodes, cut, s.child)
            && !read.is_some_and(|(len, _)| (len - p).abs() <= POST_TOL)
        {
            return Err(refused(nodes, s.child, s.parent, &s.port, p, UNMEASURED));
        }
        let Some((overhang_mm, in_bore_mm)) = read else { continue };
        out.push(BoreSeat {
            child: s.child,
            holder: s.parent,
            port: s.port.clone(),
            overhang_mm,
            in_bore_mm,
            stated: s.overhang.is_some(),
        });
    }
    Ok(out)
}

/// `nodes` with the projection of each component that is not a solid
/// tool in a round or Weldon bore cleared, and whether one was: the
/// stack as the spindle chain may judge it (it refuses a projection on
/// anything but a solid tool). The project loader reads a lathe stack
/// through this, so a bar overhang does not refuse the file there.
#[must_use]
pub fn without_bar_overhangs(nodes: &[AssemblyNode]) -> (Vec<AssemblyNode>, bool) {
    let mut out = nodes.to_vec();
    let mut any = false;
    for n in &mut out {
        let solid = matches!(n.component.kind(), ComponentKind::CuttingItem(CuttingItem::Solid { .. }));
        let Some(m) = n.mount.as_mut() else { continue };
        if !solid && nodes.get(m.parent).is_some_and(|h| has_bore(&h.component)) && m.projection_mm.take().is_some() {
            any = true;
        }
    }
    (out, any)
}
