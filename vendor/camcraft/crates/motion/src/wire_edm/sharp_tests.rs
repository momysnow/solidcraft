//! Sharp inside corners at the wire radius (#3207): a sharp square die
//! is refused by default, and cut when the operation states that its
//! inside corners may keep the wire's own radius - the leftover said
//! as a note. A rest past the wire's radius stays refused.
//!
//! The wire and gap are SYNTHETIC: the 0.25 mm wire of the report and
//! a 0.037 mm gap, so the kerf offset is the report's 0.162 mm.

use super::*;

const K: f64 = 0.162;

fn params(side: WireSide, start: (f64, f64), sharp: bool) -> WireParams {
    WireParams {
        wire_diameter: 0.25,
        gap: 0.037,
        condition: "C1".into(),
        side,
        start: Some(Point2::new(start.0, start.1)),
        plane_z: 0.0,
        tabs: None,
        stock: None,
        clearance: 1.0,
        sharp_corners: sharp,
        overlap: 0.0,
    }
}

fn square(h: f64) -> Loop {
    Loop::new(vec![Point2::new(-h, -h), Point2::new(h, -h), Point2::new(h, h), Point2::new(-h, h)]).unwrap()
}

/// The report's part: a sharp 10 mm square die opening.
#[test]
fn a_sharp_square_die_is_cut_when_sharp_inside_corners_are_stated() {
    let die = square(5.0);
    // The default stays as it was: refused by name.
    let why = wire_contour(std::slice::from_ref(&die), &[], &params(WireSide::Die, (0.0, 0.0), false)).expect_err("refused").to_string();
    assert!(why.contains("inside corner") && why.contains("0.1620") && why.contains("0.0671"), "{why}");
    // Stated: cut, and the leftover in each corner said by its size.
    let path = wire_contour(&[die], &[], &params(WireSide::Die, (0.0, 0.0), true)).expect("a sharp die is cut");
    let rest = (2.0_f64.sqrt() - 1.0) * K;
    let note = path.notes.iter().find(|n| n.contains("sharp inside corners")).unwrap_or_else(|| panic!("{:?}", path.notes));
    assert!(note.contains(&format!("{K:.4}")) && note.contains(&format!("{rest:.4}")), "{note}");
    // The wire still stands the kerf offset off every side: the corner
    // of its path is the square's corner moved in by K on both axes.
    let corner = path.moves.iter().any(|m| (m.to.x - (5.0 - K)).abs() < 1e-9 && (m.to.y - (5.0 - K)).abs() < 1e-9);
    assert!(corner, "the wire's corner at X{:.3} Y{:.3}", 5.0 - K, 5.0 - K);
    // A punch with the option set has no inside corner: no note.
    let punch = wire_contour(&[square(5.0)], &[], &params(WireSide::Punch, (-10.0, 0.0), true)).expect("a punch");
    assert!(!punch.notes.iter().any(|n| n.contains("sharp inside corners")), "{:?}", punch.notes);
}

/// A tapered cut keeps the corner-rest note (#3232 review): the cover
/// law runs on the top-plane path, and the taper writes its own notes,
/// so the rest must be carried over or the verify line loses it.
#[test]
fn a_tapered_sharp_square_die_keeps_its_corner_rest_note() {
    for corner in [WireCorner::Mitre, WireCorner::Cone] {
        let t = WireTaper { angle_deg: 1.0, top_z: 12.0, max_deg: Some(15.0), machine: "M".into(), corner };
        let p = params(WireSide::Die, (0.0, 0.0), true);
        let path = match wire_contour_tapered(&[square(5.0)], &[], &p, &t) {
            Ok(path) => path,
            // The cone rule may refuse a lead-in that meets a corner;
            // the mitre rule is the case that must cut.
            Err(e) if corner == WireCorner::Cone => {
                assert!(!e.to_string().contains("sharp inside corners"), "{e}");
                continue;
            }
            Err(e) => panic!("a tapered sharp die is cut: {e}"),
        };
        let note = path.notes.iter().find(|n| n.starts_with(SHARP_NOTE)).unwrap_or_else(|| panic!("{:?}", path.notes));
        assert!(note.contains("worst uncut rest") && note.contains("top plane Z12.000"), "{note}");
        // The kerf on the top plane is measured across the leaning wire.
        let k = K / 1.0_f64.to_radians().cos();
        assert!(note.contains(&format!("{k:.4}")), "{note}");
    }
}

/// A corner so acute that the rest stands past the wire's own radius
/// is still refused with the option set: a 30-degree inside corner
/// leaves K / sin(15 deg) - K, about 2.9 K.
#[test]
fn an_inside_corner_past_the_wire_radius_stays_refused() {
    let tri = Loop::new(vec![Point2::new(0.0, 0.0), Point2::new(20.0, -5.358_983_848), Point2::new(20.0, 5.358_983_848)]).unwrap();
    let why = wire_contour(&[tri], &[], &params(WireSide::Die, (15.0, 0.0), true)).expect_err("refused").to_string();
    assert!(why.contains("sharp inside corners") && why.contains("wire's own corner radius"), "{why}");
}

/// #3366: a shallow notch narrower than two kerf offsets passes the
/// sharp law and stays fully uncut. It is then the worst rest, so the
/// note names a notch, not only a corner.
#[test]
fn a_shallow_narrow_notch_is_named_by_the_sharp_note() {
    let pts = [(-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (0.1, 5.0), (0.1, 5.1), (-0.1, 5.1), (-0.1, 5.0), (-5.0, 5.0)];
    let die = Loop::new(pts.iter().map(|&(x, y)| Point2::new(x, y)).collect()).unwrap();
    let path = wire_contour(&[die], &[], &params(WireSide::Die, (0.0, 0.0), true)).expect("the notch is shallow");
    let note = path.notes.iter().find(|n| n.starts_with(SHARP_NOTE)).unwrap_or_else(|| panic!("{:?}", path.notes));
    let named = format!("a notch or slot narrower than {:.4} mm stays uncut", 2.0 * K);
    assert!(note.contains(&named) && note.contains("worst uncut rest 0.1000 mm") && note.contains("Y5.100"), "{note}");
    // The wire rides straight past the notch: no move rises into it.
    assert!(path.moves.iter().all(|m| m.to.y <= 5.0 - K + 1e-9), "{:?}", path.moves);
}

/// #3366: with skim passes the part keeps the rest of the last pass, so
/// the path says that one note, at the finishing offset.
#[test]
fn skims_say_the_corner_rest_of_the_last_pass() {
    let skim = |id: &str, gap: f64| WirePass { condition: id.into(), wire_diameter: 0.25, gap, reverse: false };
    let rough = params(WireSide::Die, (0.0, 0.0), true);
    let path = wire_passes(&[square(5.0)], &[], &rough, &[skim("S1", 0.025), skim("S2", 0.02)]).expect("three passes");
    let said: Vec<&String> = path.notes.iter().filter(|n| n.starts_with(SHARP_NOTE)).collect();
    assert_eq!(said.len(), 1, "{:?}", path.notes);
    let last: f64 = 0.145;
    let rest = format!("worst uncut rest {:.4} mm", (2.0_f64.sqrt() - 1.0) * last);
    let radius = format!("own radius {last:.4} mm");
    assert!(said[0].contains(&rest) && said[0].contains(&radius), "{}", said[0]);
    assert!(said[0].ends_with("(after the last pass, skim 2)"), "{}", said[0]);
}
