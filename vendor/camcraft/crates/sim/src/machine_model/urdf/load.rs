//! The URDF loader (#3640): a [`MachineModel`] from a [`UrdfLoadSpec`].
//! One part for each link in parent-first order; the part origin is the
//! joint `<origin>` (metres to mm, radians to degrees), the root's is the
//! `root_frame`; the part joint is the URDF joint about or along its
//! `<axis>` in the joint frame.
//!
//! Provenance: the public URDF XML specification (joint frames, SI
//! units) and the forward kinematics of a serial chain (J. J. Craig,
//! "Introduction to Robotics"); the loading contract of research #2593.

use std::path::Path;

use super::doc::{read_urdf, UrdfDoc, UrdfJointType};
use super::tree::Node;
use super::{body, check, map, tree, UrdfLoadSpec, UrdfSource, MAX_URDF_BYTES, MM_PER_M};
use crate::machine_model::check::links as checked_links;
use crate::machine_model::{JointKind, MachineModel, MachineSpec, PartSpec};

fn err(why: String) -> String {
    format!("machine model: URDF {why}")
}

/// The URDF text of `spec`; a file over [`MAX_URDF_BYTES`] refuses.
fn text(spec: &UrdfLoadSpec) -> Result<String, String> {
    let path = match &spec.source {
        UrdfSource::Text(t) => return Ok(t.clone()),
        UrdfSource::File(p) => spec.base_dir.join(p),
    };
    let shown = path.display();
    let size = std::fs::metadata(&path).map_err(|e| err(format!("file {shown} cannot be read ({e})")))?.len();
    if size > MAX_URDF_BYTES {
        return Err(err(format!("file {shown} has {size} bytes, over {MAX_URDF_BYTES}")));
    }
    std::fs::read_to_string(&path).map_err(|e| err(format!("file {shown} cannot be read ({e})")))
}

/// The part of the link at `node`.
fn part(spec: &UrdfLoadSpec, doc: &UrdfDoc, node: &Node) -> Result<PartSpec, String> {
    let link = doc.links.get(node.link).map_or("", |l| l.name.as_str());
    let Some(joint) = node.joint.and_then(|j| doc.joints.get(j)) else {
        let root = spec.root_frame.unwrap_or_default();
        return Ok(PartSpec { offset: root.offset, rpy: root.rpy, ..PartSpec::new(link, None, JointKind::Fixed) });
    };
    let kind = match joint.kind {
        UrdfJointType::Fixed => JointKind::Fixed,
        UrdfJointType::Prismatic => JointKind::Linear,
        UrdfJointType::Revolute | UrdfJointType::Continuous => JointKind::Rotary,
        ref other => {
            return Err(err(format!(
                "joint {}: the joint type {} is not supported (supported: revolute, continuous, prismatic, fixed)",
                joint.name,
                other.word()
            )))
        }
    };
    Ok(PartSpec {
        axis: (kind != JointKind::Fixed).then_some(joint.axis),
        offset: joint.origin.xyz.map(|v| v * MM_PER_M),
        rpy: joint.origin.rpy.map(f64::to_degrees),
        ..PartSpec::new(link, node.parent, kind)
    })
}

/// The part index of the link named in `key` (`tool_link`, `table_link`).
fn role(key: &str, name: Option<&str>, doc: &UrdfDoc, nodes: &[Node]) -> Result<Option<usize>, String> {
    let Some(name) = name else { return Ok(None) };
    nodes
        .iter()
        .position(|n| doc.links.get(n.link).is_some_and(|l| l.name == name))
        .map(Some)
        .ok_or_else(|| err(format!("{key} {name}: the link is not a <link> of the file")))
}

/// Make the machine model of a URDF file. See the module doc of
/// [`super`] for the laws; each refusal names the axis, joint, link or
/// file.
pub fn load(spec: &UrdfLoadSpec) -> Result<MachineModel, String> {
    let doc = read_urdf(&text(spec)?)?;
    let nodes = tree::order(&doc)?;
    doc.joints.iter().try_for_each(check::joint)?;
    if let Some(f) = &spec.root_frame {
        check::root_frame(f)?;
    }
    let joints = map::joints(spec, &doc)?;
    let parts = nodes.iter().map(|n| part(spec, &doc, n)).collect::<Result<Vec<_>, _>>()?;
    let links = checked_links(&MachineSpec { parts })?;
    let mut notes = Vec::new();
    let mut bodies = Vec::new();
    let base: &Path = &spec.base_dir;
    for (i, node) in nodes.iter().enumerate() {
        if let Some(link) = doc.links.get(node.link) {
            bodies.extend(body::bodies(link, i, base, &mut notes)?);
        }
    }
    let (drives, limits) = map::drives(spec, &doc, &joints, &nodes, &mut notes)?;
    let tool_part = role("tool_link", spec.tool_link.as_deref(), &doc, &nodes)?;
    let table_part = role("table_link", spec.table_link.as_deref(), &doc, &nodes)?;
    Ok(MachineModel { bodies, notes, links, drives, limits, tool_part, table_part })
}
