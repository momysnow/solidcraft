//! The URDF document as plain data (#3640): links with their collision
//! and visual geometry, and joints, with the numbers as the file states
//! them (SI: metres and radians). No unit is changed and no tree is
//! checked here; the loader does that.
//!
//! Provenance: the public URDF XML specification (the `robot`, `link`,
//! `joint`, `origin`, `axis`, `limit`, `collision`, `visual` and
//! `geometry` elements and their defaults); read with the shared XML 1.0
//! reader of `camcraft-tools`.

use camcraft_tools::xml::{parse_xml, XmlNode};

/// A rigid placement as the file states it: `xyz` in metres, `rpy` in
/// radians (fixed-axis X-Y-Z). Unstated: zero.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct UrdfOrigin {
    pub xyz: [f64; 3],
    pub rpy: [f64; 3],
}

/// One geometry shape, sizes in metres.
#[derive(Clone, Debug, PartialEq)]
pub enum UrdfShape {
    /// `<box size="x y z">`: the full side lengths, centred on the origin.
    Box { size: [f64; 3] },
    /// `<cylinder radius length>`: along z, centred on the origin.
    Cylinder { radius: f64, length: f64 },
    /// `<sphere radius>`.
    Sphere { radius: f64 },
    /// `<mesh filename scale>`: `scale` unstated is `1 1 1`.
    Mesh { filename: String, scale: [f64; 3] },
}

/// One `<collision>` or `<visual>` element of a link.
#[derive(Clone, Debug, PartialEq)]
pub struct UrdfGeometry {
    pub origin: UrdfOrigin,
    pub shape: UrdfShape,
}

/// One `<link>`.
#[derive(Clone, Debug, PartialEq)]
pub struct UrdfLink {
    pub name: String,
    pub collisions: Vec<UrdfGeometry>,
    pub visuals: Vec<UrdfGeometry>,
}

/// The `type` of a `<joint>`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum UrdfJointType {
    Revolute,
    Continuous,
    Prismatic,
    Fixed,
    Floating,
    Planar,
    /// Any other word, as stated.
    Unknown(String),
}

impl UrdfJointType {
    fn from_word(word: &str) -> Self {
        match word {
            "revolute" => Self::Revolute,
            "continuous" => Self::Continuous,
            "prismatic" => Self::Prismatic,
            "fixed" => Self::Fixed,
            "floating" => Self::Floating,
            "planar" => Self::Planar,
            other => Self::Unknown(other.to_owned()),
        }
    }

    /// The word of the file.
    #[must_use]
    pub fn word(&self) -> &str {
        match self {
            Self::Revolute => "revolute",
            Self::Continuous => "continuous",
            Self::Prismatic => "prismatic",
            Self::Fixed => "fixed",
            Self::Floating => "floating",
            Self::Planar => "planar",
            Self::Unknown(w) => w,
        }
    }
}

/// `<limit lower upper>`: metres on a prismatic joint, radians on a
/// revolute joint. An unstated bound is zero (the specification's default).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UrdfLimit {
    pub lower: f64,
    pub upper: f64,
}

/// One `<joint>`.
#[derive(Clone, Debug, PartialEq)]
pub struct UrdfJoint {
    pub name: String,
    pub kind: UrdfJointType,
    pub parent: String,
    pub child: String,
    pub origin: UrdfOrigin,
    /// `<axis xyz>` in the joint frame; unstated: `1 0 0`.
    pub axis: [f64; 3],
    pub limit: Option<UrdfLimit>,
}

/// A URDF file as plain data, in file order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct UrdfDoc {
    /// The `name` of `<robot>` (empty when unstated).
    pub name: String,
    pub links: Vec<UrdfLink>,
    pub joints: Vec<UrdfJoint>,
}

fn err(owner: &str, why: &str) -> String {
    if owner.is_empty() {
        format!("machine model: URDF: {why}")
    } else {
        format!("machine model: URDF {owner}: {why}")
    }
}

/// `N` finite numbers from the text of attribute `key` of `<elem>`.
fn numbers<const N: usize>(owner: &str, elem: &str, key: &str, raw: &str) -> Result<[f64; N], String> {
    let bad = || err(owner, &format!("<{elem} {key}> must be {N} finite numbers (got \"{raw}\")"));
    let mut out = [0.0; N];
    let mut words = raw.split_whitespace();
    for slot in &mut out {
        let v: f64 = words.next().and_then(|w| w.parse().ok()).ok_or_else(bad)?;
        if !v.is_finite() {
            return Err(bad());
        }
        *slot = v;
    }
    if words.next().is_some() {
        return Err(bad());
    }
    Ok(out)
}

/// Attribute `key` of `node` as `N` numbers; `default` when unstated.
fn attr_numbers<const N: usize>(owner: &str, node: &XmlNode, key: &str, default: [f64; N]) -> Result<[f64; N], String> {
    node.attr(key).map_or(Ok(default), |raw| numbers(owner, &node.tag, key, raw))
}

/// Attribute `key` of `node` as one number, which must be stated.
fn required_number(owner: &str, node: &XmlNode, key: &str) -> Result<f64, String> {
    let raw = node.attr(key).ok_or_else(|| err(owner, &format!("<{}> states no {key}", node.tag)))?;
    numbers::<1>(owner, &node.tag, key, raw).map(|[v]| v)
}

fn name_of(node: &XmlNode) -> Result<String, String> {
    match node.attr("name").map(str::trim) {
        Some(n) if !n.is_empty() => Ok(n.to_owned()),
        _ => Err(err("", &format!("a <{}> states no name", node.tag))),
    }
}

fn origin(owner: &str, node: Option<&XmlNode>) -> Result<UrdfOrigin, String> {
    let Some(o) = node else { return Ok(UrdfOrigin::default()) };
    Ok(UrdfOrigin { xyz: attr_numbers(owner, o, "xyz", [0.0; 3])?, rpy: attr_numbers(owner, o, "rpy", [0.0; 3])? })
}

fn geometry(owner: &str, node: &XmlNode) -> Result<UrdfGeometry, String> {
    let tag = &node.tag;
    let geom = node.child("geometry").ok_or_else(|| err(owner, &format!("a <{tag}> states no <geometry>")))?;
    let shape = match geom.children.as_slice() {
        [] => return Err(err(owner, &format!("the <geometry> of a <{tag}> states no shape"))),
        [one] => one,
        _ => return Err(err(owner, &format!("the <geometry> of a <{tag}> states more than one shape"))),
    };
    let shape = match shape.tag.as_str() {
        "box" => UrdfShape::Box {
            size: numbers(owner, "box", "size", shape.attr("size").unwrap_or_default())?,
        },
        "cylinder" => UrdfShape::Cylinder {
            radius: required_number(owner, shape, "radius")?,
            length: required_number(owner, shape, "length")?,
        },
        "sphere" => UrdfShape::Sphere { radius: required_number(owner, shape, "radius")? },
        "mesh" => UrdfShape::Mesh {
            filename: shape
                .attr("filename")
                .filter(|f| !f.trim().is_empty())
                .ok_or_else(|| err(owner, "a <mesh> states no filename"))?
                .trim()
                .to_owned(),
            scale: attr_numbers(owner, shape, "scale", [1.0; 3])?,
        },
        other => {
            return Err(err(
                owner,
                &format!("<{other}> is not a supported geometry (supported: <box>, <cylinder>, <sphere>, <mesh>)"),
            ))
        }
    };
    Ok(UrdfGeometry { origin: origin(owner, node.child("origin"))?, shape })
}

fn link(node: &XmlNode) -> Result<UrdfLink, String> {
    let name = name_of(node)?;
    let owner = format!("link {name}");
    let mut out = UrdfLink { name, collisions: Vec::new(), visuals: Vec::new() };
    for c in &node.children {
        match c.tag.as_str() {
            "collision" => out.collisions.push(geometry(&owner, c)?),
            "visual" => out.visuals.push(geometry(&owner, c)?),
            _ => {}
        }
    }
    Ok(out)
}

/// The `link` attribute of the `<parent>` or `<child>` of a joint.
fn end(owner: &str, node: &XmlNode, which: &str) -> Result<String, String> {
    match node.child(which).and_then(|c| c.attr("link")).map(str::trim) {
        Some(l) if !l.is_empty() => Ok(l.to_owned()),
        _ => Err(err(owner, &format!("states no <{which} link>"))),
    }
}

fn joint(node: &XmlNode) -> Result<UrdfJoint, String> {
    let name = name_of(node)?;
    let owner = format!("joint {name}");
    let kind = node.attr("type").ok_or_else(|| err(&owner, "states no type"))?;
    let limit = match node.child("limit") {
        Some(l) => Some(UrdfLimit {
            lower: attr_numbers(&owner, l, "lower", [0.0])?[0],
            upper: attr_numbers(&owner, l, "upper", [0.0])?[0],
        }),
        None => None,
    };
    Ok(UrdfJoint {
        kind: UrdfJointType::from_word(kind.trim()),
        parent: end(&owner, node, "parent")?,
        child: end(&owner, node, "child")?,
        origin: origin(&owner, node.child("origin"))?,
        axis: node.child("axis").map_or(Ok([1.0, 0.0, 0.0]), |a| attr_numbers(&owner, a, "xyz", [1.0, 0.0, 0.0]))?,
        limit,
        name,
    })
}

/// Read a URDF document. Unsafe or malformed XML, a root that is not
/// `<robot>`, an unnamed link or joint, a missing required attribute and
/// a number that is not finite refuse by name. Elements that a machine
/// model does not use (`<inertial>`, `<material>`, `<transmission>`, ...)
/// are skipped.
pub fn read_urdf(xml: &str) -> Result<UrdfDoc, String> {
    let root = parse_xml(xml).map_err(|e| err("", &format!("not readable XML ({e})")))?;
    if root.tag != "robot" {
        return Err(err("", &format!("the root element is <{}>, not <robot>", root.tag)));
    }
    let mut doc = UrdfDoc { name: root.attr("name").unwrap_or_default().to_owned(), ..UrdfDoc::default() };
    for c in &root.children {
        match c.tag.as_str() {
            "link" => doc.links.push(link(c)?),
            "joint" => doc.joints.push(joint(c)?),
            _ => {}
        }
    }
    Ok(doc)
}
