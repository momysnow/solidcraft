//! A machine model from a URDF file (#3640): the plain-data input of the
//! loader ([`UrdfLoadSpec`]) and the URDF document reader ([`read_urdf`]).
//!
//! Provenance: the public URDF XML specification (links, joints, origins
//! in metres and radians, fixed-axis X-Y-Z `rpy`) and the joint-map
//! contract of research #2593; the pose is the forward kinematics of a
//! serial chain (J. J. Craig, "Introduction to Robotics").
//!
//! ## The input
//!
//! This crate has no edge to the machine-file reader: the caller maps
//! the `kinematics.default.urdf` block of its machine file into a
//! [`UrdfLoadSpec`]. Each driven axis of the machine file is one
//! [`UrdfAxis`], with the URDF joint that it drives (or none: a refusal).
//! The joint value for an axis value `v` is `zero + sign * v`: mm on a
//! linear axis, degrees on a rotary axis.
//!
//! ## The laws
//!
//! - Units: URDF is SI. Each length (`<origin xyz>`, primitive sizes, a
//!   prismatic `<limit>`, mesh vertices after `<mesh scale>`) is
//!   multiplied by [`MM_PER_M`]; each angle (`<origin rpy>`, a revolute
//!   `<limit>`) goes from radians to degrees.
//! - Each part is one link, in parent-first order; the root part sits at
//!   `root_frame`. A pose names axis letters ([`MachineModel::pose`]).
//! - A link's bodies are its `<collision>` shapes. With none, its
//!   `<visual>` shapes are its bodies and a named note says so; with
//!   neither, it has no body and a named note. Each body is
//!   [`BodySource::Urdf`] and [`BodyKind::Link`]. A mesh (`.stl`, `.obj`)
//!   must be one closed 2-manifold surface, as for `FixtureMesh::build`.
//! - The machine-file travel stays the program limit. A URDF `<limit>`
//!   that disagrees with it is a named note, never a change of travel.
//!   [`MachineModel::limit_findings`] reports each joint past its URDF
//!   stop; nothing is clamped.
//! - Everything else that is wrong refuses by the axis letter, the joint,
//!   the link or the file name. Nothing falls back to a generated body.
//!
//! [`MachineModel::pose`]: super::MachineModel::pose
//! [`MachineModel::limit_findings`]: super::MachineModel::limit_findings
//! [`BodySource::Urdf`]: super::BodySource::Urdf
//! [`BodyKind::Link`]: super::BodyKind::Link

mod body;
mod check;
mod doc;
mod load;
mod map;
mod tree;

use std::path::PathBuf;

pub use doc::{read_urdf, UrdfDoc, UrdfGeometry, UrdfJoint, UrdfJointType, UrdfLimit, UrdfLink, UrdfOrigin, UrdfShape};
pub use load::load;

/// URDF lengths are metres; the machine model is in mm.
pub const MM_PER_M: f64 = 1000.0;
/// The largest URDF file read (bytes): a machine has a few dozen links.
pub const MAX_URDF_BYTES: u64 = 16 << 20;
/// A URDF `<limit>` and a machine-file travel that differ by at most
/// this much (mm or degrees) agree: the rounding of a value in radians.
pub const LIMIT_TOLERANCE: f64 = 1e-3;

/// Where the URDF text comes from.
#[derive(Clone, Debug, PartialEq)]
pub enum UrdfSource {
    /// The XML text itself.
    Text(String),
    /// A URDF file. A relative path is read from [`UrdfLoadSpec::base_dir`].
    File(PathBuf),
}

/// The kind of a driven axis of the machine file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AxisKind {
    /// mm; drives a `prismatic` joint.
    Linear,
    /// Degrees; drives a `revolute` or `continuous` joint.
    Rotary,
}

/// One driven axis of the machine file and the URDF joint it drives.
#[derive(Clone, Debug, PartialEq)]
pub struct UrdfAxis {
    /// The axis letter (`X`, `A`, ...).
    pub letter: String,
    pub kind: AxisKind,
    /// The URDF joint name; `None` refuses (a driven axis with no joint).
    pub joint: Option<String>,
    /// `1.0` or `-1.0`: the joint moves with or against the axis.
    pub sign: f64,
    /// The joint value at axis zero: mm (linear) or degrees (rotary).
    pub zero: f64,
    /// The machine-file `travel` `(min, max)` of the axis: mm or degrees.
    /// It stays the program limit; the loader only notes a URDF `<limit>`
    /// that disagrees with it.
    pub travel: Option<(f64, f64)>,
}

impl UrdfAxis {
    /// Axis `letter` of `kind` driving `joint`, with sign 1, zero 0 and no
    /// travel.
    #[must_use]
    pub fn new(letter: &str, kind: AxisKind, joint: &str) -> Self {
        Self { letter: letter.to_owned(), kind, joint: Some(joint.to_owned()), sign: 1.0, zero: 0.0, travel: None }
    }
}

/// Where the URDF root link is in the machine frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct UrdfRootFrame {
    /// mm.
    pub offset: [f64; 3],
    /// Fixed-axis X-Y-Z roll, pitch and yaw, in degrees.
    pub rpy: [f64; 3],
}

/// The input of the URDF loader.
#[derive(Clone, Debug, PartialEq)]
pub struct UrdfLoadSpec {
    /// The directory that relative mesh paths (and a relative
    /// [`UrdfSource::File`]) are read from.
    pub base_dir: PathBuf,
    pub source: UrdfSource,
    /// One entry for each driven axis of the machine file.
    pub axes: Vec<UrdfAxis>,
    /// Unstated: the root link frame is the machine frame.
    pub root_frame: Option<UrdfRootFrame>,
    /// The link that carries the spindle.
    pub tool_link: Option<String>,
    /// The link that carries the workpiece.
    pub table_link: Option<String>,
}
