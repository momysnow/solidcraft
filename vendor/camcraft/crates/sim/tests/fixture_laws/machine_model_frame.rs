//! The 6-DOF part frame of the machine model (#3640): a part sits at its
//! `offset` turned by its fixed-axis X-Y-Z `rpy` (roll about X, then
//! pitch about Y, then yaw about Z, each about the fixed axes), and then
//! its own joint moves it. A part that states no `rpy` keeps the identity
//! turn. Also pins the closed, outward, circumscribed sphere shell
//! (`shape::sphere`) that the URDF loader uses for `<sphere>`.
//!
//! Provenance: our own tests over the composition of rigid transforms
//! along a serial chain (J. J. Craig, "Introduction to Robotics", ch. 2)
//! and the fixed-axis roll-pitch-yaw convention of the public URDF XML
//! specification.
//!
//! Gate map (M4.4): covers camcraft_sim::machine_model.

use std::collections::HashMap;
use std::f64::consts::PI;

use camcraft_sim::fixture_mesh::FixtureMesh;
use camcraft_sim::geometry::{Point3, Triangle};
use camcraft_sim::machine_model::{self, shape, Body, BodyKind, JointKind, MachineSpec, PartSpec, SpindleSpec, SIDES};

const EPS: f64 = 1e-9;

/// A table that X and Y size, a Z slide, and `head` on the slide.
fn spec(head: PartSpec) -> MachineSpec {
    let linear = |id: &str, axis: [f64; 3]| PartSpec {
        axis: Some(axis),
        travel: Some((-100.0, 100.0)),
        ..PartSpec::new(id, Some(0), JointKind::Linear)
    };
    MachineSpec {
        parts: vec![
            PartSpec::new("base", None, JointKind::Fixed),
            linear("x", [1.0, 0.0, 0.0]),
            linear("y", [0.0, 1.0, 0.0]),
            linear("z", [0.0, 0.0, 1.0]),
            head,
        ],
    }
}

fn head(parent: usize, joint: JointKind) -> PartSpec {
    PartSpec {
        spindle: Some(SpindleSpec { diameter: Some(100.0), length: Some(150.0) }),
        ..PartSpec::new("head", Some(parent), joint)
    }
}

fn spindle(bodies: &[Body]) -> &Body {
    bodies
        .iter()
        .find(|b| b.part_id == "head" && b.kind == BodyKind::Spindle)
        .unwrap_or_else(|| panic!("no spindle body"))
}

fn bbox(tris: &[Triangle]) -> ([f64; 3], [f64; 3]) {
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

/// The spindle (radius 50, length 150) runs along world axis `along`
/// (sign `dir`) from the point `nose`.
#[track_caller]
fn assert_spindle(body: &Body, along: usize, dir: f64, nose: [f64; 3]) {
    let (lo, hi) = bbox(&body.triangles);
    let allow = 50.0 / (PI / SIDES as f64).cos() + EPS;
    for k in 0..3 {
        if k == along {
            let (from, to) = if dir > 0.0 { (nose[k], nose[k] + 150.0) } else { (nose[k] - 150.0, nose[k]) };
            assert!((lo[k] - from).abs() < EPS && (hi[k] - to).abs() < EPS,
                "spindle axis {k} spans {}..{}, want {from}..{to}", lo[k], hi[k]);
        } else {
            for reach in [nose[k] - lo[k], hi[k] - nose[k]] {
                assert!(reach >= 50.0 - EPS && reach <= allow, "spindle axis {k} reaches {reach} from {nose:?}");
            }
        }
    }
}

#[test]
fn a_part_with_no_rpy_keeps_the_identity_turn() {
    let model = machine_model::generate(&spec(head(3, JointKind::Fixed))).expect("generates");
    let posed = model.pose(&[("x", 0.0), ("y", 0.0), ("z", 20.0)]).expect("pose");
    assert_spindle(spindle(&posed), 2, 1.0, [0.0, 0.0, 20.0]);
    assert_eq!(PartSpec::new("p", None, JointKind::Fixed).rpy, [0.0; 3]);
}

#[test]
fn pitch_90_turns_the_part_frame_z_onto_world_x_at_its_offset() {
    let h = PartSpec { offset: [10.0, 20.0, 30.0], rpy: [0.0, 90.0, 0.0], ..head(3, JointKind::Fixed) };
    let model = machine_model::generate(&spec(h)).expect("generates");
    let posed = model.pose(&[("x", 0.0), ("y", 0.0), ("z", -5.0)]).expect("pose");
    // Ry(+90) takes +z to +x; the offset is in the parent (Z slide) frame.
    assert_spindle(spindle(&posed), 0, 1.0, [10.0, 20.0, 25.0]);
}

#[test]
fn roll_then_yaw_are_about_the_fixed_axes() {
    // R = Rz(90) * Rx(90): +z -> -y (roll) -> +x (yaw). The other order
    // (Rx * Rz) would lay the spindle along -y.
    let h = PartSpec { rpy: [90.0, 0.0, 90.0], ..head(3, JointKind::Fixed) };
    let model = machine_model::generate(&spec(h)).expect("generates");
    let posed = model.pose(&[("x", 0.0), ("y", 0.0), ("z", 0.0)]).expect("pose");
    assert_spindle(spindle(&posed), 0, 1.0, [0.0; 3]);
    // Roll alone: +z -> -y. Yaw alone keeps +z.
    for (rpy, along, dir) in [([90.0, 0.0, 0.0], 1, -1.0), ([0.0, 0.0, 90.0], 2, 1.0), ([0.0, -90.0, 0.0], 0, -1.0)] {
        let model = machine_model::generate(&spec(PartSpec { rpy, ..head(3, JointKind::Fixed) })).expect("generates");
        let posed = model.pose(&[("x", 0.0), ("y", 0.0), ("z", 0.0)]).expect("pose");
        assert_spindle(spindle(&posed), along, dir, [0.0; 3]);
    }
}

#[test]
fn a_joint_moves_in_its_turned_frame_after_the_origin() {
    // A rotary part at (0, 0, 100), pitched 90: its joint axis, local +z,
    // is world +x. The head sits 50 along its local +x (world -z).
    let mut s = spec(PartSpec { offset: [50.0, 0.0, 0.0], ..head(4, JointKind::Fixed) });
    let c = PartSpec {
        axis: Some([0.0, 0.0, 1.0]),
        offset: [0.0, 0.0, 100.0],
        rpy: [0.0, 90.0, 0.0],
        ..PartSpec::new("c", Some(3), JointKind::Rotary)
    };
    s.parts.insert(4, c);
    let model = machine_model::generate(&s).expect("generates");
    let at = |deg: f64| model.pose(&[("x", 0.0), ("y", 0.0), ("z", 0.0), ("c", deg)]).expect("pose");
    assert_spindle(spindle(&at(0.0)), 0, 1.0, [0.0, 0.0, 50.0]);
    // +90 about world +x takes the head point (0, 0, -50) about the pivot
    // to (0, +50, 0); the spindle still runs along +x.
    assert_spindle(spindle(&at(90.0)), 0, 1.0, [0.0, 50.0, 100.0]);
    // A linear joint in a turned frame: Z, rolled 90, slides along -y.
    let mut s = spec(head(3, JointKind::Fixed));
    s.parts[3].rpy = [90.0, 0.0, 0.0];
    let model = machine_model::generate(&s).expect("generates");
    let posed = model.pose(&[("x", 0.0), ("y", 0.0), ("z", 30.0)]).expect("pose");
    assert_spindle(spindle(&posed), 1, -1.0, [0.0, -30.0, 0.0]);
}

#[test]
fn rpy_must_be_three_finite_angles() {
    for bad in [[f64::NAN, 0.0, 0.0], [0.0, f64::INFINITY, 0.0]] {
        let why = machine_model::generate(&spec(PartSpec { rpy: bad, ..head(3, JointKind::Fixed) }))
            .expect_err("a non-finite rpy must refuse");
        assert!(why.contains("part head") && why.contains("rpy") && why.contains("finite"), "{why}");
    }
}

#[test]
fn the_sphere_is_closed_outward_and_never_inside_the_stated_radius() {
    let r = 25.0;
    let tris = shape::sphere(r);
    assert!(!tris.is_empty(), "the sphere has no triangle");
    let key = |p: Point3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
    let mut edges: HashMap<([u64; 3], [u64; 3]), i32> = HashMap::new();
    let mut six_v = 0.0;
    for t in &tris {
        for (p, q) in [(t.a, t.b), (t.b, t.c), (t.c, t.a)] {
            *edges.entry((key(p), key(q))).or_default() += 1;
        }
        six_v += t.a.dot(t.b.cross(t.c));
        // Outward: each face's normal points away from the centre, and
        // its plane is never closer than r (circumscribed).
        let n = t.normal();
        let len = n.dot(n).sqrt();
        assert!(len > 0.0, "a collapsed facet");
        let d = n.dot(t.a) / len;
        assert!(d >= r - 1e-9, "a facet plane is {d} from the centre, inside r = {r}");
        assert!(d <= r * 1.05, "a facet plane is {d} from the centre, far past r = {r}");
    }
    for ((p, q), n) in &edges {
        assert_eq!(*n, 1, "an edge is used {n} times one way");
        assert_eq!(edges.get(&(*q, *p)), Some(&1), "an open edge");
    }
    let volume = six_v / 6.0;
    let ball = 4.0 / 3.0 * PI * r * r * r;
    assert!(volume >= ball && volume <= 1.1 * ball, "volume {volume}, ball {ball}");
    FixtureMesh::build(&tris).expect("the sphere passes the closed-mesh check");
}
