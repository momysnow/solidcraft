//! The lateral shift laws (#6037): the ball centre stands `d` beside
//! the part axis along `axis x radial`, the tool axis parallel to the
//! station radial, so the contact lands on the side of the ball. The
//! pins: the off-axis contact on a prism cylinder, read against the
//! mesh's own facet planes (`r·d/(R+r)` off the tool axis line); the
//! refusal by name of a shift past the band's reach; the swept-ball
//! guard on a gouging plunge with the shift on; and the valleys of the
//! lobe fixtures still reached.
//!
//! Provenance: our own fixtures and plane geometry; nothing of vendor
//! binaries.

use camcraft_motion::cl::MoveKind;
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::multiaxis::{rotary_flow, AxisControl, RotaryLinkStyle};

use crate::fixture::*;
use crate::lobes::{oval_arcs, oval_strip, rim_pair, touches};

/// The prism's side count: fine enough that a facet normal stands
/// within `PI / SIDES` of the true radial.
const SIDES: usize = 720;

/// The prism band of the seam laws: a 24 degree strip of a fine
/// prism of radius 20, its two corner lines picked.
fn prism_band() -> (Vec<Triangle>, Vec<Vec<Point3>>) {
    let facets = prism(SIDES, 20.0, 0.0, 20.0);
    let th = 48.0 * (TAU / SIDES as f64);
    let a = vec![gp(20.0, 0.0, 0.0), gp(20.0, 0.0, 20.0)];
    let b = vec![gp(20.0, th, 20.0), gp(20.0, th, 0.0)];
    (facets, vec![a, b])
}

/// The closest point of the 180-gon's own facet plane under `c` (the
/// facet that holds `c`'s azimuth): the mesh contact, read without the
/// kernel.
fn prism_contact(c: Point3, n: usize, rr: f64) -> Point3 {
    let step = TAU / n as f64;
    let k = (c.y.atan2(c.x).rem_euclid(TAU) / step).floor();
    let a = gp(rr, k * step, 0.0);
    let mid = (k + 0.5) * step;
    let nrm = p3(mid.cos(), mid.sin(), 0.0);
    let off = (c - a).dot(nrm);
    p3(c.x - nrm.x * off, c.y - nrm.y * off, c.z)
}

#[test]
fn a_shifted_ball_touches_the_prism_on_its_side_off_the_tip() {
    let (facets, chains) = prism_band();
    let tool = ball(6.0);
    let (r, rr, d) = (3.0, 20.0, 5.0);
    let mut q = params(&tool, Some(2.0));
    q.clearance = 30.0;
    q.lateral_shift = d;
    let path = rotary_flow(&chains, &facets, &stated_axis(), &q, &AxisControl::default()).unwrap();
    no_gouge(&path, &facets, r);
    no_swept_gouge(&path, &facets, r);
    assert!(path.notes.iter().any(|n| n.contains("lateral shift")), "{:?}", path.notes);
    let want = r * d / (rr + r);
    // A facet's normal stands up to PI / SIDES off the true radial: the
    // contact moves up to r·sin(PI / SIDES) on the flat, plus the chord
    // allowance.
    let slack = r * (std::f64::consts::PI / SIDES as f64).sin() + 0.01;
    let mut cuts = 0;
    for m in path.moves.iter().filter(|m| m.kind == MoveKind::Feed) {
        let (Some(c), Some(a)) = (center_of(m, r), m.axis) else { continue };
        if cyl(c).1 > q.clearance - 2.0 {
            continue; // a retract onto the link cylinder
        }
        // The tool axis stands parallel to the station radial (square
        // to the part axis), and the centre stands `d` beside it along
        // axis x radial: +d is +Y at azimuth 0 about +Z.
        assert!(a[2].abs() < 1e-9, "the pose leans off the radial plane: {a:?}");
        let lateral = c.x * -a[1] + c.y * a[0];
        assert!((lateral - d).abs() < 1e-6, "the centre stands {lateral} beside the axis, not {d}");
        // The ball rests on the facet plane, and the contact lands on
        // the ball's side: r·d/(R+r) off the tool axis line through the
        // tip (the facet sag and the chord allowance in the slack).
        let k = prism_contact(c, SIDES, rr);
        let dc = ((c.x - k.x).powi(2) + (c.y - k.y).powi(2)).sqrt();
        assert!((dc - r).abs() < 0.02, "the ball stands {dc} off the facet, not {r}");
        let off = ((k.x - m.to.x) * -a[1] + (k.y - m.to.y) * a[0]).abs();
        assert!((off - want).abs() < slack, "the contact stands {off} off the tip line, not {want}");
        cuts += 1;
    }
    // Straight passes along the prism: one chord or so each.
    assert!(cuts >= 8, "the pin judged only {cuts} cut stations");
}

#[test]
fn the_shift_does_not_move_an_unshifted_program() {
    // d = 0 is the unshifted frame, expression for expression: the
    // default and an explicit 0 emit the same records (the Lift digest
    // of the unit suite pins the bytes).
    let (facets, chains) = prism_band();
    let tool = ball(6.0);
    let mut q = params(&tool, Some(2.0));
    q.clearance = 30.0;
    let a = rotary_flow(&chains, &facets, &stated_axis(), &q, &AxisControl::default()).unwrap();
    q.lateral_shift = -0.0;
    let b = rotary_flow(&chains, &facets, &stated_axis(), &q, &AxisControl::default()).unwrap();
    assert_eq!(a.moves.len(), b.moves.len());
    for (x, y) in a.moves.iter().zip(&b.moves) {
        assert_eq!((x.to.x.to_bits(), x.to.y.to_bits(), x.to.z.to_bits()), (y.to.x.to_bits(), y.to.y.to_bits(), y.to.z.to_bits()));
    }
}

#[test]
fn a_shift_past_the_work_is_refused_by_name() {
    let (facets, chains) = prism_band();
    let tool = ball(6.0);
    let mut q = params(&tool, Some(2.0));
    q.clearance = 30.0;
    q.lateral_shift = -24.0; // past the work's 20 mm radius plus the 3 mm ball
    let e = rotary_flow(&chains, &facets, &stated_axis(), &q, &AxisControl::default()).unwrap_err();
    let msg = format!("{e}");
    assert!(msg.contains("lateral shift") && msg.contains("out of reach"), "{msg}");
}

#[test]
fn a_shift_past_the_band_at_its_stations_is_refused_by_name() {
    // The groove's rims stand at 10, so the shift reaches the work; its
    // floor guides stand at 8, so a 9.5 mm shift passes the 8 mm band
    // plus the 1 mm ball at every station - refused at the station.
    let facets = groove(N_CIRC, TURNS, 0.0);
    let chains = root_pair(N_CIRC, TURNS, 0.0);
    let tool = ball(2.0);
    let mut q = params(&tool, Some(0.9));
    q.lateral_shift = 9.5;
    let e = rotary_flow(&chains, &facets, &stated_axis(), &q, &AxisControl::default()).unwrap_err();
    let msg = format!("{e}");
    assert!(msg.contains("lateral shift") && msg.contains("beside the band at the flow station"), "{msg}");
    assert!(e.location().is_some(), "the refusal names no station");
}

#[test]
fn the_guard_still_refuses_a_plunge_through_an_overhang_with_a_shift() {
    // The sweep suite's overhang over the first flow station, with the
    // ball 0.2 mm to the front: the plunge still runs through it, and
    // the swept-ball guard still refuses it by name.
    let mut facets = groove(N_CIRC, TURNS, 0.0);
    facets.push(Triangle::new(p3(13.5, -0.5, -0.5), p3(13.5, 0.5, -0.5), p3(13.5, 0.0, 0.5)));
    let chains = root_pair(N_CIRC, TURNS, 0.0);
    let tool = ball(2.0);
    let mut q = params(&tool, Some(0.9));
    q.clearance = 16.0;
    q.lateral_shift = 0.2;
    let e = match rotary_flow(&chains, &facets, &stated_axis(), &q, &AxisControl::default()) {
        Ok(path) => panic!("the kernel posted a path through the overhang: {} moves", path.moves.len()),
        Err(e) => e,
    };
    let msg = format!("{e}");
    assert!(msg.contains("sweeps the ball") && msg.contains("plunge"), "{msg}");
    let at = e.location().expect("the refusal names its spot");
    assert!(at.x > 8.0 && at.x < 13.5 && at.y.abs() < 1.0, "the refusal stands at {at:?}");
}

#[test]
fn the_ovals_valley_is_reached_with_a_shift_on_both_links() {
    let facets = oval_strip();
    let chains = oval_arcs();
    let tool = ball(1.5);
    for style in [RotaryLinkStyle::Lift, RotaryLinkStyle::Spiral] {
        let mut q = params(&tool, Some(1.0));
        q.link_style = style;
        q.lateral_shift = 0.5;
        let path = rotary_flow(&chains, &facets, &stated_axis(), &q, &AxisControl::default()).unwrap();
        no_gouge(&path, &facets, 0.75);
        no_swept_gouge(&path, &facets, 0.75);
        touches(&path, &facets, 0.75, 14.0);
    }
}

#[test]
fn the_grooves_floor_is_reached_with_a_shift_to_the_back() {
    let facets = groove(N_CIRC, TURNS, 0.0);
    let chains = rim_pair(N_CIRC, TURNS, 0.0);
    let tool = ball(2.0);
    let mut q = params(&tool, Some(0.9));
    q.lateral_shift = -0.4;
    let path = rotary_flow(&chains, &facets, &stated_axis(), &q, &AxisControl::default()).unwrap();
    no_gouge(&path, &facets, 1.0);
    no_swept_gouge(&path, &facets, 1.0);
    touches(&path, &facets, 1.0, 14.0);
}
