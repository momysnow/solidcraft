//! The bodies of one URDF link (#3640): each `<collision>` shape (or, when
//! the link states none, each `<visual>` shape, with a named note) as
//! closed outward triangles in the link frame, in mm.
//!
//! Provenance: the `<geometry>` shapes of the public URDF XML
//! specification (box, cylinder along z, sphere, mesh with scale, each
//! centred on its `<origin>`); meshes read with the STL and OBJ readers of
//! `camcraft-geometry`; the closed-mesh law of `crate::fixture_mesh`
//! (Botsch et al., "Polygon Mesh Processing", 2010).

use std::path::Path;

use camcraft_geometry::mesh_read::{obj, stl};

use super::doc::{UrdfGeometry, UrdfLink, UrdfShape};
use super::MM_PER_M;
use crate::fixture_mesh::{FixtureMesh, MAX_MESH_TRIS};
use crate::geometry::{Point3, Triangle};
use crate::machine_model::pose::Frame;
use crate::machine_model::shape;
use crate::machine_model::{Body, BodyKind, BodySource, MAX_DIM};

fn err(link: &str, why: String) -> String {
    format!("machine model: URDF link {link}: {why}")
}

/// A mesh `filename` that is not a plain relative file path refuses: a
/// URI (`package://`, `https://`, `file://`, any `scheme:`) or an
/// absolute path on any system (`/`, `\`, a drive letter).
fn relative(link: &str, filename: &str) -> Result<(), String> {
    let scheme = filename.split_once(':').map(|(s, _)| s);
    let is_scheme = |s: &str| {
        s.len() > 1 && s.chars().next().is_some_and(|c| c.is_ascii_alphabetic())
            && s.chars().all(|c| c.is_ascii_alphanumeric() || matches!(c, '+' | '-' | '.'))
    };
    if filename.contains("://") || scheme.is_some_and(is_scheme) {
        return Err(err(link, format!("mesh {filename}: a remote or package URI is refused; state a file path relative to the URDF base directory")));
    }
    let drive = scheme.is_some_and(|s| s.len() == 1 && s.chars().all(|c| c.is_ascii_alphabetic()));
    if filename.starts_with('/') || filename.starts_with('\\') || drive || Path::new(filename).is_absolute() {
        return Err(err(link, format!("mesh {filename}: an absolute path is refused; state a file path relative to the URDF base directory")));
    }
    Ok(())
}

/// The facet count that a binary STL states in its header, when the file
/// is binary (it does not start with `solid`, or its size is the binary
/// size of the count). `None` for an ASCII STL or a short file.
fn binary_stl_count(path: &Path) -> Option<u64> {
    use std::io::Read;
    let mut head = [0u8; 84];
    let mut file = std::fs::File::open(path).ok()?;
    file.read_exact(&mut head).ok()?;
    let count = u64::from(u32::from_le_bytes([head[80], head[81], head[82], head[83]]));
    let size = file.metadata().ok()?.len();
    let ascii = head.get(..5).is_some_and(|h| h.eq_ignore_ascii_case(b"solid"));
    (!ascii || size == 84 + 50 * count).then_some(count)
}

/// The triangles of a mesh file, vertices scaled by `scale` and by
/// [`MM_PER_M`]. A path that is not relative, a missing file, an
/// unsupported format, a corrupt file, a mesh over [`MAX_MESH_TRIS`] and
/// a mesh that is not one closed 2-manifold surface refuse by the link
/// and the file name.
fn mesh(link: &str, filename: &str, scale: [f64; 3], base_dir: &Path) -> Result<Vec<Triangle>, String> {
    relative(link, filename)?;
    if scale.iter().any(|v| *v <= 0.0) {
        return Err(err(link, format!("mesh {filename}: <mesh scale> must be three numbers more than zero (got {scale:?})")));
    }
    let ext = Path::new(filename).extension().and_then(|e| e.to_str()).map(str::to_ascii_lowercase);
    if !matches!(ext.as_deref(), Some("stl" | "obj")) {
        return Err(err(
            link,
            format!("mesh {filename}: the format is not supported (supported: .stl, .obj, or an inline <box>, <cylinder> or <sphere>)"),
        ));
    }
    let path = base_dir.join(filename);
    if !path.is_file() {
        return Err(err(link, format!("mesh {filename}: the file is missing (looked for {})", path.display())));
    }
    let too_many = |n: u64| err(link, format!("mesh {filename} has {n} facets, over {MAX_MESH_TRIS}"));
    let read = if ext.as_deref() == Some("stl") {
        if let Some(n) = binary_stl_count(&path).filter(|&n| n > MAX_MESH_TRIS as u64) {
            return Err(too_many(n));
        }
        stl::parse_file(&path)
    } else {
        std::fs::read(&path).map_err(Into::into).and_then(|bytes| obj::parse(&bytes))
    };
    let mesh = read.map_err(|e| err(link, format!("mesh {filename} is corrupt or cannot be read ({e})")))?;
    if mesh.facets.len() > MAX_MESH_TRIS {
        return Err(too_many(mesh.facets.len() as u64));
    }
    FixtureMesh::build(&mesh.facets).map_err(|e| err(link, format!("mesh {filename} is refused: {e}")))?;
    let at = |p: Point3| {
        Point3::new(p.x * scale[0] * MM_PER_M, p.y * scale[1] * MM_PER_M, p.z * scale[2] * MM_PER_M)
    };
    Ok(mesh.facets.iter().map(|t| Triangle::new(at(t.a), at(t.b), at(t.c))).collect())
}

/// A primitive size in metres, as mm: more than zero and at most [`MAX_DIM`].
fn size(link: &str, key: &str, metres: f64) -> Result<f64, String> {
    let mm = metres * MM_PER_M;
    if mm <= 0.0 {
        return Err(err(link, format!("{key} must be more than zero (got {metres} m)")));
    }
    if mm > MAX_DIM {
        return Err(err(link, format!("{key} {metres} m is over {MAX_DIM} mm")));
    }
    Ok(mm)
}

/// The triangles of one shape, in the frame of its `<origin>` (mm).
fn shape_triangles(link: &str, s: &UrdfShape, base_dir: &Path) -> Result<Vec<Triangle>, String> {
    Ok(match s {
        UrdfShape::Box { size: [x, y, z] } => {
            let dirs = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
            let k = "<box size>";
            let half = [0.5 * size(link, k, *x)?, 0.5 * size(link, k, *y)?, 0.5 * size(link, k, *z)?];
            shape::block([0.0; 3], dirs, half)
        }
        UrdfShape::Cylinder { radius, length } => {
            let r = size(link, "<cylinder radius>", *radius)?;
            let half = 0.5 * size(link, "<cylinder length>", *length)?;
            shape::cylinder(r, -half, half)
        }
        UrdfShape::Sphere { radius } => shape::sphere(size(link, "<sphere radius>", *radius)?),
        UrdfShape::Mesh { filename, scale } => mesh(link, filename, *scale, base_dir)?,
    })
}

/// One body: the shape placed at its `<origin>` in the link frame.
fn body(link: &UrdfLink, part: usize, g: &UrdfGeometry, base_dir: &Path) -> Result<Body, String> {
    let rpy = g.origin.rpy.map(f64::to_degrees);
    let xyz = g.origin.xyz.map(|v| v * MM_PER_M);
    // Review of #5092: the origin and every corner past it are finite and
    // within MAX_DIM, or the body is refused by its link's name.
    if let Some(v) = xyz.iter().find(|v| !v.is_finite() || v.abs() > MAX_DIM) {
        return Err(err(&link.name, format!("<origin xyz> reaches {v} mm, over {MAX_DIM} mm")));
    }
    let frame = Frame::origin(xyz, rpy);
    let at = |p: Point3| {
        let [x, y, z] = frame.apply([p.x, p.y, p.z]);
        Point3::new(x, y, z)
    };
    let triangles: Vec<Triangle> = shape_triangles(&link.name, &g.shape, base_dir)?
        .iter()
        .map(|t| Triangle::new(at(t.a), at(t.b), at(t.c)))
        .collect();
    let far = triangles
        .iter()
        .flat_map(|t| [t.a, t.b, t.c])
        .flat_map(|p| [p.x, p.y, p.z])
        .find(|v| !v.is_finite() || v.abs() > MAX_DIM);
    if let Some(v) = far {
        return Err(err(&link.name, format!("the body reaches {v} mm after its <mesh scale> and <origin>, over {MAX_DIM} mm")));
    }
    Ok(Body { part, part_id: link.name.clone(), kind: BodyKind::Link, source: BodySource::Urdf, triangles })
}

/// The bodies of `link` (part `part`): its `<collision>` shapes first;
/// with none, its `<visual>` shapes and a named note; with neither, no
/// body and a named note.
pub(super) fn bodies(link: &UrdfLink, part: usize, base_dir: &Path, notes: &mut Vec<String>) -> Result<Vec<Body>, String> {
    let name = &link.name;
    let shapes = if !link.collisions.is_empty() {
        &link.collisions
    } else if !link.visuals.is_empty() {
        notes.push(format!(
            "machine model: URDF link {name}: no <collision> is stated; the <visual> geometry is its body"
        ));
        &link.visuals
    } else {
        notes.push(format!("machine model: URDF link {name}: no <collision> or <visual> is stated; no body is made"));
        return Ok(Vec::new());
    };
    shapes.iter().map(|g| body(link, part, g, base_dir)).collect()
}
