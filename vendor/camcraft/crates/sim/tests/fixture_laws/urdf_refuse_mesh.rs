//! The URDF loader refuses a bad mesh by the link and the file name
//! (#3640): a missing file, an absolute path, a remote or `package://`
//! URI, an unsupported format, a corrupt STL or OBJ, a mesh over
//! `MAX_MESH_TRIS`, and an open or non-manifold mesh. None falls back to
//! a generated body.
//!
//! Provenance: our own tests of the refusal list of research #2593 over
//! invented, hand-written URDF and mesh fixtures (the public STL and OBJ
//! layouts). No external model.
//!
//! Gate map (M4.4): covers camcraft_sim::machine_model.

use camcraft_sim::fixture_mesh::MAX_MESH_TRIS;

use crate::urdf_fixture::{ascii_stl, box_tris, obj, Case};

const MESH: &str = "filename=\"m/slide.stl\"";

fn with_mesh(name: &str) -> Case {
    Case::new().text(MESH, &format!("filename=\"{name}\""))
}

#[test]
fn a_missing_mesh_file_refuses_by_link_and_file() {
    with_mesh("m/none.stl").refuses(&["link slide", "m/none.stl", "missing"]);
}

#[test]
fn an_absolute_mesh_path_refuses_even_when_the_file_is_there() {
    let case = Case::new();
    let real = case.dir.path().join("m").join("slide.stl");
    let real = real.to_string_lossy().into_owned();
    let case = case.text(MESH, &format!("filename=\"{real}\""));
    case.refuses(&["link slide", "absolute"]);
    for name in ["/meshes/slide.stl", "\\meshes\\slide.stl", "C:\\meshes\\slide.stl", "c:/meshes/slide.stl"] {
        with_mesh(name).refuses(&["link slide", name, "absolute"]);
    }
}

#[test]
fn a_remote_or_package_uri_refuses_by_link_and_file() {
    for name in ["package://mill/m/slide.stl", "https://example.com/slide.stl", "file:///m/slide.stl", "model://m/slide.stl"] {
        with_mesh(name).refuses(&["link slide", name, "URI"]);
    }
}

#[test]
fn an_unsupported_mesh_format_refuses_with_the_supported_list() {
    for name in ["m/slide.glb", "m/slide.gltf", "m/slide.dae", "m/slide.ply", "m/slide"] {
        let case = with_mesh(name);
        case.dir.write(name, b"not a mesh");
        case.refuses(&["link slide", name, "not supported", ".stl", ".obj", "<box>"]);
    }
}

#[test]
fn a_corrupt_stl_or_obj_refuses_by_link_and_file() {
    for (name, bytes) in [
        ("m/bad.stl", "solid x\n facet normal 0 0 0\n  outer loop\n   vertex 1 2\n".as_bytes()),
        ("m/empty.stl", b"".as_slice()),
        ("m/bad.obj", b"v 0 0 0\nf 1 2 3\n".as_slice()),
    ] {
        let case = with_mesh(name);
        case.dir.write(name, bytes);
        case.refuses(&["link slide", name, "corrupt"]);
    }
}

#[test]
fn a_mesh_over_max_mesh_tris_refuses_by_link_and_file() {
    // A binary STL that states one facet more than the cap: refused from
    // its header, before any facet is read.
    let mut bytes = vec![b'b'; 80];
    let count = u32::try_from(MAX_MESH_TRIS + 1).expect("the cap fits");
    bytes.extend_from_slice(&count.to_le_bytes());
    let case = with_mesh("m/huge.stl");
    case.dir.write("m/huge.stl", &bytes);
    case.refuses(&["link slide", "m/huge.stl", &(MAX_MESH_TRIS + 1).to_string(), "over"]);
}

#[test]
fn an_open_or_non_manifold_mesh_refuses_by_link_and_file() {
    let mut open = box_tris([-0.02; 3], [0.02; 3]);
    open.pop();
    let case = with_mesh("m/open.stl");
    case.dir.write("m/open.stl", ascii_stl(&open).as_bytes());
    case.refuses(&["link slide", "m/open.stl", "not closed"]);
    // A facet turned inside out: each edge still has a partner, but two
    // run the same way (not an oriented 2-manifold).
    let mut flipped = box_tris([-0.02; 3], [0.02; 3]);
    flipped[0].swap(1, 2);
    let case = with_mesh("m/flipped.obj");
    case.dir.write("m/flipped.obj", obj(&flipped).as_bytes());
    case.refuses(&["link slide", "m/flipped.obj", "not closed"]);
    // A <visual> mesh that stands in for a missing <collision> is a body
    // too, and must be closed as well.
    let case = Case::new().text(
        "<collision><geometry><mesh filename=\"m/slide.stl\"/></geometry></collision>",
        "<visual><geometry><mesh filename=\"m/open.stl\"/></geometry></visual>",
    );
    case.dir.write("m/open.stl", ascii_stl(&open).as_bytes());
    case.refuses(&["link slide", "m/open.stl", "not closed"]);
}
