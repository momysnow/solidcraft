//! #3607: the inner bound of a concave arc that touches the tool axis, a
//! corner flat shorter than a segment, and tool numbers refused by field.
//! Provenance: elementary plane geometry, our own cases.

use super::{Bound, Meridian, MeridianAtom, MeridianError, MIN_LEN};
use crate::spun::SpunPoint;
use crate::tools::{Tool, ToolKind};
use crate::undercut::cutter;

fn mill(kind: ToolKind, d: f64, corner_r: f64, tip_angle: f64, fl: f64) -> Tool {
    Tool {
        corner_r,
        ..cutter(kind, d, fl, d * 0.5, 30.0, tip_angle)
    }
}

fn union_rho(atoms: &[MeridianAtom], z: f64) -> f64 {
    atoms
        .iter()
        .filter(|a| a.z0 - 1e-12 <= z && z <= a.z1 + 1e-12)
        .fold(0.0, |m, a| m.max(a.rho(z)))
}

/// Concave arcs of radius 5 about (z 5, r 5), so each touches the axis at
/// z = 5: the symmetric 120 degree arc, and the two quarters that start
/// or end on the touch point.
#[test]
fn inner_bound_of_an_arc_that_touches_the_axis_stays_inside() {
    let h = 5.0 * 3.0_f64.sqrt() / 2.0;
    let arcs = [
        ((5.0 - h, 2.5), (5.0 + h, 2.5)),
        ((5.0, 0.0), (10.0, 5.0)),
        ((0.0, 5.0), (5.0, 0.0)),
    ];
    for (a, b) in arcs {
        let start = SpunPoint { z: a.0, r: a.1, arc: -5.0 };
        let m = Meridian::new(vec![start, SpunPoint::line(b.0, b.1)], vec![true])
            .expect("the arc touches the axis, it does not cross it");
        for sag in [10.0, 2.0, 0.5, 0.1, 0.01] {
            let atoms = m.atoms(Bound::Inner, sag).expect("inner");
            assert!(atoms.iter().all(|t| t.rho(t.z0) >= 0.0 && t.rho(t.z1) >= 0.0));
            for i in 0..=2000 {
                let z = a.0 + (b.0 - a.0) * f64::from(i) / 2000.0;
                let arc = 5.0 - (25.0 - (z - 5.0) * (z - 5.0)).max(0.0).sqrt();
                let got = union_rho(&atoms, z);
                assert!(got <= arc + 1e-9, "arc {a:?}, sag {sag}: {got} over {arc} at z {z}");
            }
            // The atoms still span the whole arc, bottom-up. A tangent at
            // a right angle to the axis is a face, so allow float dust.
            let (z0, z1) = (atoms.first().map(|t| t.z0), atoms.last().map(|t| t.z1));
            assert!(z0.is_some_and(|z| (z - a.0).abs() <= 1e-8), "arc {a:?}, sag {sag}: from {z0:?}");
            assert!(z1.is_some_and(|z| (z - b.0).abs() <= 1e-8), "arc {a:?}, sag {sag}: to {z1:?}");
            for w in atoms.windows(2) {
                assert!((w[1].z0 - w[0].z1).abs() <= 1e-8, "a gap at z {}", w[0].z1);
            }
        }
    }
}

#[test]
fn a_corner_flat_shorter_than_a_segment_still_makes_a_bull_nose() {
    for cr in [5.0 - MIN_LEN * 0.5, 5.0 - 1e-12, 5.0 - MIN_LEN * 2.0] {
        for fl in [20.0, 3.0] {
            let t = mill(ToolKind::BullNose, 10.0, cr, 0.0, fl);
            let m = t.meridian().unwrap_or_else(|e| panic!("cr {cr}, fl {fl}: {e}"));
            let atoms = m.atoms(Bound::Outer, 1e-3).expect("atoms");
            // The tip's radius is the flat, and the corner is exact.
            assert!((union_rho(&atoms, 0.0) - (5.0 - cr)).abs() <= 1e-9, "cr {cr}, fl {fl}");
            let e = cr - fl.min(cr);
            let top = 5.0 - cr + (cr * cr - e * e).sqrt();
            assert!((union_rho(&atoms, fl.min(cr)) - top).abs() <= 1e-9, "cr {cr}, fl {fl}");
            assert_eq!(m.points().last().map(|p| p.z), Some(fl));
        }
    }
}

#[test]
fn a_bad_tool_number_is_refused_by_the_name_of_its_field() {
    let refusal = |t: Tool| t.meridian().expect_err("refused");
    let bull = |d, cr, fl| mill(ToolKind::BullNose, d, cr, 0.0, fl);
    let cases = [
        (bull(f64::NAN, 1.0, 20.0), "the tool's diameter is not a finite number"),
        (bull(-10.0, 1.0, 20.0), "the tool's diameter is negative"),
        (bull(0.0, 1.0, 20.0), "the tool's diameter is 0"),
        (bull(10.0, 1.0, f64::INFINITY), "the tool's flute length is not a finite number"),
        (bull(10.0, 1.0, -1.0), "the tool's flute length is negative"),
        (bull(10.0, 1.0, 0.0), "the tool's flute length is 0"),
        (bull(10.0, f64::NAN, 20.0), "the tool's corner radius is not a finite number"),
        (bull(10.0, -1.0, 20.0), "the tool's corner radius is negative"),
        (
            mill(ToolKind::Drill, 8.0, 0.0, f64::NAN, 30.0),
            "the tool's tip angle is not a finite number",
        ),
    ];
    for (t, want) in cases {
        assert_eq!(refusal(t).to_string(), want);
    }
    assert_eq!(
        refusal(bull(10.0, -1.0, 20.0)),
        MeridianError::FieldNegative("corner radius")
    );
}
