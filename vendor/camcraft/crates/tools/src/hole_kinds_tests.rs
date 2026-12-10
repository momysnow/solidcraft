//! #3573: the reamer's lead chamfer and the counterbore's pilot - their
//! outline, their rules, and the fields the other kinds keep inert.
//! Provenance: our own tests over our own numbers.

use super::*;
use crate::tools::catalog;

fn base(kind: ToolKind) -> Tool {
    let mut t = catalog().into_iter().find(|(n, _)| *n == "EM-1000-4FL").map(|(_, t)| t).expect("catalog");
    t.kind = kind;
    t.diameter = 10.0;
    t.corner_r = 0.0;
    t.flute_len = 22.0;
    t
}

fn reamer(angle: f64, front: f64) -> Tool {
    Tool { tip_angle: angle, tip_diameter: front, ..base(ToolKind::Reamer) }
}

fn counterbore(pilot_d: f64, pilot_len: f64) -> Tool {
    Tool { tip_diameter: pilot_d, width: pilot_len, ..base(ToolKind::Counterbore) }
}

#[test]
fn a_reamer_draws_its_lead_chamfer_and_a_square_front_draws_the_rim() {
    let t = reamer(90.0, 9.0);
    assert_eq!(t.why_not_sane(), None);
    let p = t.profile();
    assert_eq!((p[0], p[1], p[3]), ((0.0, 0.0), (0.0, 4.5), (22.0, 5.0)), "{p:?}");
    // The 45 degree lead climbs 0.5 mm to the body.
    assert!((p[2].0 - 0.5).abs() < 1e-12 && p[2].1 == 5.0, "{p:?}");
    let square = reamer(0.0, 0.0);
    assert_eq!(square.why_not_sane(), None);
    assert_eq!(&square.profile()[..3], &[(0.0, 0.0), (0.0, 5.0), (22.0, 5.0)]);
}

#[test]
fn a_counterbore_draws_its_pilot_below_the_cutting_face() {
    let t = counterbore(6.0, 4.0);
    assert_eq!(t.why_not_sane(), None);
    let p = t.profile();
    assert_eq!(&p[..5], &[(0.0, 0.0), (0.0, 3.0), (4.0, 3.0), (4.0, 5.0), (22.0, 5.0)], "{p:?}");
    let plain = counterbore(0.0, 0.0);
    assert_eq!(plain.why_not_sane(), None);
    assert_eq!(&plain.profile()[..3], &[(0.0, 0.0), (0.0, 5.0), (22.0, 5.0)]);
    assert_eq!(cycle_refusal(&plain), None);
    assert!(cycle_refusal(&t).is_some_and(|w| w.contains("pilot")));
}

#[test]
fn the_outline_never_leaves_the_body_cylinder() {
    for t in [reamer(90.0, 9.0), reamer(30.0, 2.0), counterbore(6.0, 4.0), counterbore(9.9, 21.0)] {
        assert_eq!(t.why_not_sane(), None, "{t:?}");
        let (r, top) = (t.diameter * 0.5, t.flute_len + t.shank_len + t.holder_len);
        let p = t.profile();
        assert!(p.windows(2).all(|w| w[1].0 >= w[0].0), "z never runs back: {p:?}");
        assert!(p.iter().filter(|(z, _)| *z < t.flute_len).all(|(_, pr)| *pr <= r + 1e-12), "{p:?}");
        assert_eq!(p.last().copied(), Some((top, 0.0)));
    }
}

#[test]
fn numbers_that_make_no_tool_are_refused_by_name() {
    let cases = [
        (reamer(90.0, 10.0), "front diameter"),
        (reamer(90.0, 12.0), "front diameter"),
        (reamer(0.0, 9.0), "lead angle"),
        (reamer(-5.0, 9.0), "lead angle"),
        (reamer(90.0, 0.0), "front diameter"),
        // A 2 degree lead from a 1 mm front is longer than the flute.
        (reamer(2.0, 1.0), "flute length"),
        (counterbore(10.0, 4.0), "pilot diameter"),
        (counterbore(6.0, 0.0), "pilot length"),
        (counterbore(6.0, 22.0), "pilot length"),
        (counterbore(0.0, 4.0), "pilot length"),
    ];
    for (t, word) in cases {
        let why = t.why_not_sane().unwrap_or_default();
        assert!(why.contains(word), "{:?} tip {} width {}: {why:?} names the {word}", t.kind, t.tip_diameter, t.width);
    }
    for bad in [f64::NAN, f64::INFINITY, -1.0] {
        assert!(reamer(90.0, bad).why_not_sane().is_some());
        assert!(counterbore(bad, 4.0).why_not_sane().is_some());
        assert!(counterbore(6.0, bad).why_not_sane().is_some());
    }
}

#[test]
fn a_tip_diameter_stays_refused_on_every_other_kind() {
    let t = Tool { tip_diameter: 3.0, ..base(ToolKind::EndMill) };
    assert!(t.why_not_sane().is_some_and(|w| w.contains("only a chamfer mill")), "{:?}", t.why_not_sane());
    // A reamer and a counterbore read the diameter, never a tip form.
    let flat = Tool { tip_form: crate::taper::TaperTip::Flat, ..reamer(90.0, 9.0) };
    assert!(flat.why_not_sane().is_some());
}

#[test]
fn the_hole_kinds_are_no_mill_meridian() {
    for t in [reamer(90.0, 9.0), counterbore(6.0, 4.0)] {
        assert!(t.meridian().is_err(), "{:?} is cut by a hole cycle, not a mill sweep", t.kind);
    }
}

#[test]
fn simulation_refuses_a_lead_chamfer_but_keeps_square_front_tools() {
    let chamfered = reamer(90.0, 9.0);
    assert!(simulation_refusal(&chamfered).is_some_and(|why| why.contains("lead chamfer")));
    assert_eq!(cycle_refusal(&chamfered), None, "generation keeps its reaming cycle");
    for t in [reamer(0.0, 0.0), counterbore(0.0, 0.0), base(ToolKind::EndMill)] {
        assert_eq!(simulation_refusal(&t), None);
    }
}
