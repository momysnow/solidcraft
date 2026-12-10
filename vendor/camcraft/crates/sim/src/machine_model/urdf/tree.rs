//! The link tree of a URDF document (#3640): the links in parent-first
//! order, each with the joint that joins it to its parent. A link set
//! that is not one tree refuses by name: more than `MAX_PARTS` links, a
//! name stated two times, an unknown link, a self-parent joint, a link
//! with two parent joints, zero or several root links, or a cycle.
//!
//! Provenance: the tree rule of the public URDF XML specification (one
//! root link; each other link is the child of one joint); a breadth-first
//! walk (any algorithms text).

use std::collections::HashMap;

use super::doc::UrdfDoc;
use crate::machine_model::MAX_PARTS;

/// One link in parent-first order.
#[derive(Clone, Copy, Debug)]
pub(super) struct Node {
    /// The index of the link in [`UrdfDoc::links`].
    pub link: usize,
    /// The index in [`UrdfDoc::joints`] of the joint to its parent;
    /// `None` on the root.
    pub joint: Option<usize>,
    /// The position of the parent in the order; `None` on the root.
    pub parent: Option<usize>,
}

fn err(why: String) -> String {
    format!("machine model: URDF {why}")
}

/// Each name of `names` once, or the refusal of the first one stated two
/// times (`what` is `link` or `joint`).
fn unique<'a>(what: &str, names: impl Iterator<Item = &'a str>) -> Result<HashMap<&'a str, usize>, String> {
    let mut out = HashMap::new();
    for (i, n) in names.enumerate() {
        if out.insert(n, i).is_some() {
            return Err(err(format!("{what} {n}: the name is stated by two <{what}> elements")));
        }
    }
    Ok(out)
}

/// The links of `doc` in parent-first order.
pub(super) fn order(doc: &UrdfDoc) -> Result<Vec<Node>, String> {
    let n = doc.links.len();
    if n == 0 {
        return Err(err("file: no <link> is stated".to_owned()));
    }
    if n > MAX_PARTS {
        return Err(err(format!("file: {n} links is over {MAX_PARTS} links")));
    }
    let by_name = unique("link", doc.links.iter().map(|l| l.name.as_str()))?;
    unique("joint", doc.joints.iter().map(|j| j.name.as_str()))?;
    // The (parent, child) link of each joint, and the parent joint of each link.
    let mut ends = Vec::with_capacity(doc.joints.len());
    let mut parent_joint: Vec<Option<usize>> = vec![None; n];
    for (ji, j) in doc.joints.iter().enumerate() {
        let find = |name: &str, which: &str| {
            by_name
                .get(name)
                .copied()
                .ok_or_else(|| err(format!("joint {}: the {which} link {name} is not a <link> of the file", j.name)))
        };
        let (p, c) = (find(&j.parent, "parent")?, find(&j.child, "child")?);
        if p == c {
            return Err(err(format!("joint {}: link {} is its own parent", j.name, j.child)));
        }
        if let Some(first) = parent_joint[c].replace(ji) {
            let first = doc.joints.get(first).map_or("", |f| f.name.as_str());
            return Err(err(format!(
                "link {}: the child of two joints ({first} and {}): a closed kinematic chain",
                j.child, j.name
            )));
        }
        ends.push((p, c));
    }
    let roots: Vec<usize> = (0..n).filter(|&i| parent_joint[i].is_none()).collect();
    let root = match roots.as_slice() {
        [] => {
            return Err(err("file: no root link (each link is the child of a joint): a closed kinematic chain".to_owned()))
        }
        [one] => *one,
        many => {
            let names: Vec<&str> = many.iter().filter_map(|&i| doc.links.get(i)).map(|l| l.name.as_str()).collect();
            return Err(err(format!(
                "file: {} root links ({}); a machine has one root link and each other link is the child of a joint",
                many.len(),
                names.join(", ")
            )));
        }
    };
    let mut out = vec![Node { link: root, joint: None, parent: None }];
    let mut seen = vec![false; n];
    seen[root] = true;
    let mut at = 0;
    while let Some(node) = out.get(at).copied() {
        for (j, &(p, c)) in ends.iter().enumerate() {
            if p == node.link && !seen[c] {
                seen[c] = true;
                out.push(Node { link: c, joint: Some(j), parent: Some(at) });
            }
        }
        at += 1;
    }
    // Each link has one parent and one link is the root, so a link that
    // the walk does not reach is on a cycle.
    if let Some(lost) = seen.iter().position(|s| !s) {
        let name = doc.links.get(lost).map_or("", |l| l.name.as_str());
        let root = doc.links.get(root).map_or("", |l| l.name.as_str());
        return Err(err(format!("link {name}: not reached from the root link {root}: a closed kinematic chain")));
    }
    Ok(out)
}
