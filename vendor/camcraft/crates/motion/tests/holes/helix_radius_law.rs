//! #4704: the one helix-radius law. A helix entry of radius 0 is an
//! axial plunge in disguise: Circular accepted it, and Bore checked the
//! radius only for a helix level transition, never for a helix entry.
//! Both fed a tool that is not centre-cutting straight down into solid,
//! with no refusal. Every operation that can enter on a helix now asks
//! `camcraft_motion::entry::helix_radius_refusal` and refuses by name.
//! Provenance: our own law, from the Prime Directive.
//!
//! Gate map (#4704): covers camcraft_motion::entry,
//! camcraft_motion::machining2d (circular, bore, pocket, slots,
//! contour_params), camcraft_motion::machining3d (params).

use camcraft_motion::approach::Approach;
use camcraft_motion::entry::{Entry3D, helix_radius_refusal};
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::links::Links;
use camcraft_motion::machining2d::{BoreHole, BoreParams, CircularParams, bore, circular};

const REFUSAL: &str = "helix radius must be positive";

fn not_cc() -> Links {
    Links { approach: Approach { center_cutting: false, ..Links::PLANAR.approach }, ..Links::PLANAR }
}

fn round(r: f64) -> Region {
    let pts = (0..256)
        .map(|k| {
            let t = std::f64::consts::TAU * f64::from(k) / 256.0;
            Point2::new(r * t.cos(), r * t.sin())
        })
        .collect();
    Region::new(vec![Loop::new(pts).unwrap()]).unwrap()
}

fn cp(entry: Entry3D, links: Links, helix_radius: f64) -> CircularParams {
    CircularParams {
        pass_start: Default::default(),
        links,
        center: Point2::new(0.0, 0.0),
        radius: 20.0,
        vault: false,
        bottom_z: 0.0,
        top_z: 10.0,
        tool_diameter: 10.0,
        stock_to_leave: 0.0,
        stepover: 4.0,
        stepdown: 10.0,
        clearance_z: 15.0,
        retract_z: None,
        feed: 800.0,
        plunge_feed: 200.0,
        climb: true,
        entry,
        helix_radius,
    }
}

fn bp(entry: Entry3D, links: Links, helix_radius: f64) -> BoreParams {
    BoreParams {
        holes: vec![BoreHole {
            xy: Point2::new(0.0, 0.0),
            radius: 15.0,
            top_z: 0.0,
            floor_z: -10.0,
            through: false,
            stepped: false,
        }],
        tool_diameter: 10.0,
        corner_radius: 0.0,
        stock_to_leave: 0.0,
        stepdown: 5.0,
        through_allowance: 0.5,
        clearance_z: 10.0,
        retract_z: None,
        feed: 500.0,
        plunge_feed: 100.0,
        climb: true,
        tolerance: 0.01,
        entry,
        helix_radius,
        strategy: Default::default(),
        links,
    }
}

fn helix_transition() -> Links {
    Links { transition: Some(Entry3D::Helix), ..not_cc() }
}

#[test]
fn a_circular_helix_entry_of_radius_zero_is_refused_by_name() {
    for links in [not_cc(), helix_transition()] {
        let err = circular(&round(20.0), &cp(Entry3D::Helix, links, 0.0))
            .expect_err("a helix of radius 0 is an axial plunge into solid");
        assert!(format!("{err:?}").contains(REFUSAL), "refused, but not by the helix law: {err:?}");
    }
    // The law is not vacuous: a positive radius within the tool radius generates.
    circular(&round(20.0), &cp(Entry3D::Helix, not_cc(), 1.0)).expect("a 1 mm helix is legal");
}

#[test]
fn a_bore_helix_entry_of_radius_zero_is_refused_by_name() {
    // The entry alone (the old check read only the transition), and the transition.
    for links in [not_cc(), helix_transition()] {
        let err = bore(&bp(Entry3D::Helix, links, 0.0)).expect_err("a helix of radius 0 is an axial plunge into solid");
        assert!(format!("{err:?}").contains(REFUSAL), "refused, but not by the helix law: {err:?}");
    }
    bore(&bp(Entry3D::Helix, not_cc(), 1.0)).expect("a 1 mm helix is legal");
    // A plunge entry never reads the radius: 0 stays legal there.
    bore(&bp(Entry3D::Plunge, Links::PLANAR, 0.0)).expect("a plunge does not read the helix radius");
}

#[test]
fn the_helix_law_reads_the_entry_and_the_transition_and_the_cap() {
    let planar = Links::PLANAR;
    // No helix anywhere: the radius is not read.
    assert_eq!(helix_radius_refusal(Entry3D::Plunge, &planar, 0.0, Some(3.0)), None);
    assert_eq!(helix_radius_refusal(Entry3D::Ramp, &planar, f64::NAN, None), None);
    // A helix entry or a helix transition: zero, negative and non-finite are refused.
    for r in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        for cap in [Some(3.0), None] {
            let why = helix_radius_refusal(Entry3D::Helix, &planar, r, cap).expect("refused");
            assert!(why.contains(REFUSAL), "{why}");
            assert!(helix_radius_refusal(Entry3D::Plunge, &helix_transition(), r, cap).is_some());
        }
    }
    // The cap is inclusive: exactly the tool radius is legal, past it is refused.
    assert_eq!(helix_radius_refusal(Entry3D::Helix, &planar, 3.0, Some(3.0)), None);
    assert!(helix_radius_refusal(Entry3D::Helix, &planar, 3.01, Some(3.0)).is_some());
    // No cap: any positive radius passes the door (the fit is per level).
    assert_eq!(helix_radius_refusal(Entry3D::Helix, &planar, 50.0, None), None);
}
