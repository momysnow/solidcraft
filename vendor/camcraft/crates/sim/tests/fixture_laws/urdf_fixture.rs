//! Shared fixtures of the URDF machine-model tests (#3640): a temp
//! directory that removes itself, tiny closed box meshes written as
//! ASCII STL, binary STL and OBJ, a load spec builder and a box reader.
//! Every fixture is invented and hand-written here; no external model.
//!
//! Provenance: the public STL (binary and ASCII) and OBJ layouts.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

use camcraft_sim::geometry::Triangle;
use camcraft_sim::machine_model::urdf::{AxisKind, UrdfAxis, UrdfLoadSpec, UrdfSource};
use camcraft_sim::machine_model::Body;

/// A fresh directory under the system temp directory, removed on drop.
pub struct TempDir(pub PathBuf);

impl TempDir {
    pub fn new(tag: &str) -> Self {
        static NEXT: AtomicUsize = AtomicUsize::new(0);
        let n = NEXT.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("camcraft-urdf-{tag}-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("the temp dir is made");
        Self(dir)
    }

    pub fn path(&self) -> &Path {
        &self.0
    }

    /// Write `bytes` at `rel`, making its folders.
    pub fn write(&self, rel: &str, bytes: &[u8]) {
        let path = self.0.join(rel);
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).expect("the mesh folder is made");
        }
        std::fs::write(path, bytes).expect("the fixture is written");
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

pub type Tri = [[f64; 3]; 3];

/// The 12 outward triangles of the axis-aligned box `lo..hi`.
pub fn box_tris(lo: [f64; 3], hi: [f64; 3]) -> Vec<Tri> {
    let c = |i: usize| -> [f64; 3] {
        [if i & 1 == 1 { hi[0] } else { lo[0] }, if i & 2 == 2 { hi[1] } else { lo[1] }, if i & 4 == 4 { hi[2] } else { lo[2] }]
    };
    let quads = [[0, 4, 6, 2], [1, 3, 7, 5], [0, 1, 5, 4], [2, 6, 7, 3], [0, 2, 3, 1], [4, 5, 7, 6]];
    quads.iter().flat_map(|q| [[c(q[0]), c(q[1]), c(q[2])], [c(q[0]), c(q[2]), c(q[3])]]).collect()
}

pub fn ascii_stl(tris: &[Tri]) -> String {
    let mut s = String::from("solid fixture\n");
    for t in tris {
        s.push_str("  facet normal 0 0 0\n    outer loop\n");
        for v in t {
            s.push_str(&format!("      vertex {} {} {}\n", v[0], v[1], v[2]));
        }
        s.push_str("    endloop\n  endfacet\n");
    }
    s.push_str("endsolid fixture\n");
    s
}

pub fn binary_stl(tris: &[Tri]) -> Vec<u8> {
    let mut out = vec![b'b'; 80];
    out.extend_from_slice(&u32::try_from(tris.len()).expect("few facets").to_le_bytes());
    for t in tris {
        for _ in 0..3 {
            out.extend_from_slice(&0.0f32.to_le_bytes());
        }
        for v in t {
            for x in v {
                out.extend_from_slice(&(*x as f32).to_le_bytes());
            }
        }
        out.extend_from_slice(&0u16.to_le_bytes());
    }
    out
}

pub fn obj(tris: &[Tri]) -> String {
    let mut s = String::from("# fixture\no fixture\n");
    for t in tris {
        for v in t {
            s.push_str(&format!("v {} {} {}\n", v[0], v[1], v[2]));
        }
    }
    for i in 0..tris.len() {
        s.push_str(&format!("f {} {} {}\n", 3 * i + 1, 3 * i + 2, 3 * i + 3));
    }
    s
}

/// A load spec of URDF `text`, meshes read from `dir`.
pub fn spec(dir: &Path, text: &str, axes: Vec<UrdfAxis>) -> UrdfLoadSpec {
    UrdfLoadSpec {
        base_dir: dir.to_path_buf(),
        source: UrdfSource::Text(text.to_owned()),
        axes,
        root_frame: None,
        tool_link: None,
        table_link: None,
    }
}

/// Axis `letter` driving `joint` with `sign`.
pub fn axis(letter: &str, kind: AxisKind, joint: &str, sign: f64) -> UrdfAxis {
    UrdfAxis { sign, ..UrdfAxis::new(letter, kind, joint) }
}

pub fn bbox(tris: &[Triangle]) -> ([f64; 3], [f64; 3]) {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for t in tris {
        for p in [t.a, t.b, t.c] {
            for (k, v) in [p.x, p.y, p.z].into_iter().enumerate() {
                lo[k] = lo[k].min(v);
                hi[k] = hi[k].max(v);
            }
        }
    }
    (lo, hi)
}

/// The bodies of link `id`, in order.
pub fn of<'a>(bodies: &'a [Body], id: &str) -> Vec<&'a Body> {
    bodies.iter().filter(|b| b.part_id == id).collect()
}

/// The one body of link `id` spans `lo..hi` within `tol` mm.
#[track_caller]
pub fn assert_span(bodies: &[Body], id: &str, lo: [f64; 3], hi: [f64; 3], tol: f64) {
    let found = of(bodies, id);
    assert_eq!(found.len(), 1, "link {id} has {} bodies", found.len());
    let (got_lo, got_hi) = bbox(&found[0].triangles);
    for k in 0..3 {
        assert!((got_lo[k] - lo[k]).abs() <= tol && (got_hi[k] - hi[k]).abs() <= tol,
            "link {id}: got {got_lo:?}..{got_hi:?}, want {lo:?}..{hi:?}");
    }
}

/// The centre of the bounding box of a body.
pub fn centre(body: &Body) -> [f64; 3] {
    let (lo, hi) = bbox(&body.triangles);
    [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1]), 0.5 * (lo[2] + hi[2])]
}

/// The valid machine that each refusal test breaks in one place: a base,
/// a slide on prismatic `x_way` (an ASCII STL), an arm on revolute
/// `a_turn`, and a tip on fixed `tip_mount`. Axes: X -> x_way, A -> a_turn.
pub const REFUSAL_BASE: &str = r#"<robot name="r">
  <link name="base"><collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
  <link name="slide"><collision><geometry><mesh filename="m/slide.stl"/></geometry></collision></link>
  <link name="arm"><collision><geometry><cylinder radius="0.01" length="0.1"/></geometry></collision></link>
  <link name="tip"><collision><geometry><sphere radius="0.01"/></geometry></collision></link>
  <joint name="x_way" type="prismatic"><parent link="base"/><child link="slide"/><axis xyz="1 0 0"/>
    <limit lower="-0.1" upper="0.1"/></joint>
  <joint name="a_turn" type="revolute"><parent link="slide"/><child link="arm"/><axis xyz="1 0 0"/>
    <limit lower="-1" upper="1"/></joint>
  <joint name="tip_mount" type="fixed"><parent link="arm"/><child link="tip"/></joint>
</robot>"#;

/// One refusal case: [`REFUSAL_BASE`] with its mesh in a temp dir.
pub struct Case {
    pub dir: TempDir,
    pub spec: UrdfLoadSpec,
}

impl Case {
    pub fn new() -> Self {
        let dir = TempDir::new("refuse");
        dir.write("m/slide.stl", ascii_stl(&box_tris([-0.02; 3], [0.02; 3])).as_bytes());
        let axes = vec![axis("X", AxisKind::Linear, "x_way", 1.0), axis("A", AxisKind::Rotary, "a_turn", 1.0)];
        let spec = spec(dir.path(), REFUSAL_BASE, axes);
        Self { dir, spec }
    }

    /// The URDF text with `from` (which must be in it) replaced by `to`.
    pub fn text(mut self, from: &str, to: &str) -> Self {
        let UrdfSource::Text(t) = &self.spec.source else { panic!("a text source") };
        assert!(t.contains(from), "the base URDF has no {from:?}");
        self.spec.source = UrdfSource::Text(t.replacen(from, to, 1));
        self
    }

    /// The load refuses, naming each of `words`.
    #[track_caller]
    pub fn refuses(&self, words: &[&str]) {
        let why = camcraft_sim::machine_model::urdf::load(&self.spec).expect_err("the load must refuse");
        assert!(why.starts_with("machine model: "), "{why}");
        for w in words {
            assert!(why.contains(w), "the refusal does not name {w:?}: {why}");
        }
    }
}
