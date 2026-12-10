//! The one rule for an arc that a stock engine reads by chords (#4702):
//! the chords stand at most [`ARC_SAG`] inside the true arc, whatever
//! the engine's own chord tolerance is.
//! Provenance: plane geometry (the sagitta of a circle's chord,
//! `r (1 - cos(step / 2))`) and RS-274/NGC G17 / G18 / G19 circular
//! interpolation; our own design, per the Clean-Room Protocol.
//!
//! The engines chord at a tolerance of their lattice: a quarter of a
//! cell in the columns and the field, a quarter of the scan tolerance
//! in the envelope scan. That is a law for what a lattice can show,
//! not for where the tool goes. An XZ / YZ arc read at it stood its
//! floor a sagitta above the arc's true bottom, so a gouge of that
//! size (0.2 mm on a 1 mm cell) was not cut and not measured. An XY
//! arc of an upright mill tool has its exact sweep (`dexel_arc`,
//! `scan_arc`, `field_arc`) and does not come here.
//!
//! The limit: `Move::segments3` keeps at most `MAX_ARC_CHORDS` (1024)
//! pieces for one arc. An arc that needs more for [`ARC_SAG`] (a full
//! turn of more than about 210 mm radius) keeps the cap's sagitta,
//! `r (1 - cos(sweep / 2048))`.

use crate::cl::Move;
use crate::geometry::Point3;

/// The largest distance, in mm, that a chord of a stock engine stands
/// inside the true arc: 1 um, two decades below the finish gouge gates
/// and at the resolution of a posted coordinate.
pub(super) const ARC_SAG: f64 = 0.001;

/// The chord tolerance for an arc: the engine's own when it is finer
/// than [`ARC_SAG`], else [`ARC_SAG`]. A tolerance that is not a
/// positive finite number answers [`ARC_SAG`].
pub(super) fn arc_sag(chord_tol: f64) -> f64 {
    if chord_tol.is_finite() && chord_tol > 0.0 {
        chord_tol.min(ARC_SAG)
    } else {
        ARC_SAG
    }
}

/// The 3-D chords of `m` for a stock engine: the move itself when it
/// is straight, the chords of `Move::segments3` at [`arc_sag`] when it
/// is an arc (both ends exact; an XY arc's Z and an XZ / YZ arc's
/// normal coordinate linear in the sweep).
pub(super) fn arc_chords3(m: &Move, chord_tol: f64) -> Vec<(Point3, Point3)> {
    m.segments3(arc_sag(chord_tol))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cl::{ArcPlane, MoveKind};
    use crate::geo2d::Point2;

    #[test]
    fn a_coarse_tolerance_is_cut_to_the_arc_bound_and_a_fine_one_is_kept() {
        assert_eq!(arc_sag(0.25), ARC_SAG);
        assert_eq!(arc_sag(1e-5), 1e-5);
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert_eq!(arc_sag(bad), ARC_SAG, "tolerance {bad}");
        }
    }

    #[test]
    fn the_chords_of_a_plane_arc_stand_within_the_bound_of_the_circle() {
        // Half a turn in XZ and in YZ, radius 10, through the bottom.
        for plane in [ArcPlane::Xz, ArcPlane::Yz] {
            let (from, to, ccw) = match plane {
                ArcPlane::Yz => (Point3::new(0.0, -10.0, 10.0), Point3::new(0.0, 10.0, 10.0), true),
                _ => (Point3::new(-10.0, 0.0, 10.0), Point3::new(10.0, 0.0, 10.0), false),
            };
            let m = Move::new(MoveKind::Feed, from, to, Some(100.0)).with_arc_in(Point2::new(0.0, 10.0), ccw, plane);
            let cs = arc_chords3(&m, 0.25);
            assert!(cs.len() > 100, "{} chords", cs.len());
            assert_eq!((cs[0].0, cs[cs.len() - 1].1), (from, to), "the ends are exact");
            let mut low = f64::INFINITY;
            for (a, b) in cs {
                let mid = Point3::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y), 0.5 * (a.z + b.z));
                let rad = mid.x.hypot(mid.y).hypot(mid.z - 10.0);
                assert!((10.0 - ARC_SAG - 1e-9..=10.0 + 1e-9).contains(&rad), "a chord midpoint at radius {rad}");
                low = low.min(a.z).min(b.z);
            }
            assert!(low < ARC_SAG, "the lowest chord end is at Z{low}, the arc reaches Z0");
        }
    }

    #[test]
    fn a_straight_move_is_itself() {
        let (a, b) = (Point3::new(0.0, 0.0, 0.0), Point3::new(3.0, 4.0, 5.0));
        assert_eq!(arc_chords3(&Move::new(MoveKind::Feed, a, b, Some(100.0)), 0.25), vec![(a, b)]);
    }
}
