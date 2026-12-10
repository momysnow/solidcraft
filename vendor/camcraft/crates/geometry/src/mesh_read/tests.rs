//! #3639: the STL and OBJ readers in `camcraft-geometry` keep the caps and
//! the refusals that they had in `camcraft-app`.

use std::io::Write;

use super::{obj, stl, MeshReadError, MAX_FACETS, MAX_VERTICES};
use crate::geometry::{cube, Mesh, Point3};

fn unit_cube() -> Mesh {
    cube(Point3::ZERO, Point3::new(1.0, 1.0, 1.0))
}

/// A binary STL of `mesh`. `header` fills the start of the 80-byte header.
fn binary_stl(mesh: &Mesh, header: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; 80];
    out[..header.len()].copy_from_slice(header);
    out.extend_from_slice(&(mesh.len() as u32).to_le_bytes());
    for t in mesh.facets.iter() {
        out.extend_from_slice(&[0u8; 12]);
        for p in [t.a, t.b, t.c] {
            for v in [p.x, p.y, p.z] {
                out.extend_from_slice(&(v as f32).to_le_bytes());
            }
        }
        out.extend_from_slice(&[0u8; 2]);
    }
    out
}

fn ascii_stl(mesh: &Mesh) -> String {
    let mut out = String::from("solid cube\n");
    for t in mesh.facets.iter() {
        out.push_str("facet normal 0 0 0\nouter loop\n");
        for p in [t.a, t.b, t.c] {
            out.push_str(&format!("vertex {} {} {}\n", p.x, p.y, p.z));
        }
        out.push_str("endloop\nendfacet\n");
    }
    out.push_str("endsolid cube\n");
    out
}

/// One facet as ASCII STL, with the given three vertex lines.
fn ascii_facet(vertices: &str) -> String {
    format!("solid s\nfacet normal 0 0 1\nouter loop\n{vertices}endloop\nendfacet\nendsolid s\n")
}

/// The verdict of the slice reader and of the file reader for the same bytes.
fn both(data: &[u8], name: &str) -> (Result<Mesh, MeshReadError>, Result<Mesh, MeshReadError>) {
    let path = std::env::temp_dir().join(format!("camcraft-3639-{}-{name}.stl", std::process::id()));
    std::fs::File::create(&path).and_then(|mut f| f.write_all(data)).expect("write the fixture");
    let from_file = stl::parse_file(&path);
    let _ = std::fs::remove_file(&path);
    (stl::parse(data), from_file)
}

fn message(result: Result<Mesh, MeshReadError>) -> String {
    match result {
        Ok(mesh) => format!("accepted {} facets", mesh.len()),
        Err(error) => error.to_string(),
    }
}

#[test]
fn the_caps_keep_their_values() {
    assert_eq!(MAX_FACETS, 30_000_000);
    assert_eq!(MAX_VERTICES, 5_000_000);
}

#[test]
fn binary_and_ascii_stl_read_the_same_cube_from_a_slice_and_from_a_file() {
    let cube = unit_cube();
    for (name, data) in [
        ("binary", binary_stl(&cube, b"")),
        // A binary header can start with `solid`: the byte size decides.
        ("binary-solid", binary_stl(&cube, b"solid")),
        ("ascii", ascii_stl(&cube).into_bytes()),
    ] {
        let (slice, file) = both(&data, name);
        assert_eq!(slice.expect("slice"), cube, "{name}: slice");
        assert_eq!(file.expect("file"), cube, "{name}: file");
    }
}

#[test]
fn stl_refusals_keep_their_text_on_the_slice_and_the_file_path() {
    let mut huge = vec![0u8; 80];
    huge.extend_from_slice(&u32::MAX.to_le_bytes());
    let mut flat = binary_stl(&unit_cube(), b"");
    // Facet 0: copy vertex a over vertex b, so that the facet has no area.
    let (a, b) = (84 + 12, 84 + 24);
    flat.copy_within(a..a + 12, b);
    let mut nan = binary_stl(&unit_cube(), b"");
    nan[a..a + 4].copy_from_slice(&f32::NAN.to_le_bytes());
    let mut short = binary_stl(&unit_cube(), b"");
    short.truncate(short.len() - 7);
    let cases: [(&str, Vec<u8>, String); 9] = [
        ("empty", Vec::new(), "file is empty".into()),
        ("head", vec![0u8; 40], "corrupt STL: truncated header".into()),
        ("huge", huge, "model exceeds the import limit".into()),
        ("flat", flat, "corrupt STL: facet 0 is degenerate".into()),
        ("nan", nan, "corrupt STL: facet 0: non-finite vertex".into()),
        ("short", short.clone(), format!("corrupt STL: size {} does not match declared 12 facets (expected 684 bytes)", short.len())),
        (
            "ascii-flat",
            ascii_facet("vertex 0 0 0\nvertex 0 0 0\nvertex 1 0 0\n").into_bytes(),
            "corrupt STL: line 8: facet is degenerate".into(),
        ),
        (
            "ascii-nan",
            ascii_facet("vertex 0 0 0\nvertex NaN 0 0\nvertex 1 0 0\n").into_bytes(),
            "corrupt STL: line 5: non-finite vertex".into(),
        ),
        ("ascii-none", b"solid s\nendsolid s\n".to_vec(), "file is empty".into()),
    ];
    for (name, data, want) in cases {
        let (slice, file) = both(&data, name);
        assert_eq!(message(slice), want, "{name}: slice");
        assert_eq!(message(file), want, "{name}: file");
    }
}

#[test]
fn obj_reads_a_quad_cube_and_shares_repeated_vertices() {
    let text = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 0 0 1\nv 1 0 1\nv 1 1 1\nv 0 1 1\n\
                f 1 4 3 2\nf 5 6 7 8\nf 1 2 6 5\nf 2 3 7 6\nf 3 4 8 7\nf 4 1 5 8\n";
    let mesh = obj::parse(text.as_bytes()).expect("a legal OBJ");
    assert_eq!(mesh.len(), 12);
    assert!(mesh.all_finite());
    // #3298: a face reference counts `v` records, repeated ones included.
    let repeated = "v 0 0 0\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 2 3 4\n";
    assert_eq!(obj::parse(repeated.as_bytes()).expect("repeated records").len(), 1);
}

#[test]
fn obj_refusals_keep_their_text() {
    let cases = [
        ("", "file is empty"),
        ("v 0 0 0\nv 1 0 0\nv 0 1 0\n", "file is empty"),
        ("v 0 0 0\nv 1 0 0\nv 2 0 0\nf 1 2 3\n", "corrupt OBJ: line 4: degenerate triangle"),
        ("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 4\n", "corrupt OBJ: line 4: vertex reference '4' out of range"),
        ("v 0 0 inf\n", "corrupt OBJ: line 1: non-finite vertex coordinate"),
        ("v 0 0 0\nv 1 0 0\nf 1 2\n", "corrupt OBJ: line 3: face has 2 vertices"),
        ("l 1 2\n", "corrupt OBJ: line 1: unsupported directive 'l'"),
    ];
    for (text, want) in cases {
        assert_eq!(message(obj::parse(text.as_bytes())), want, "{text:?}");
    }
    assert_eq!(message(obj::parse(&[0xff, 0xfe])), "corrupt OBJ: not valid UTF-8");
}

#[test]
fn obj_refuses_more_vertex_records_than_the_cap() {
    let text = "v 0 0 0\n".repeat(MAX_VERTICES + 1);
    assert!(matches!(obj::parse(text.as_bytes()), Err(MeshReadError::TooLarge)));
}
