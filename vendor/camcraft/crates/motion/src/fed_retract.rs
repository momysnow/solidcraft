//! Fed vertical retract helper for 2D Pocket (#4719).
//!
//! Provenance: RS-274 / ISO 6983 linear feed (G1) up to the level's rapid-to-feed
//! switch height followed by rapid positioning (G0) to the retract or clearance
//! height; our own model, no vendor parameters, text or code.

use crate::approach::Approach;
use crate::cl::{MoveKind, PathBuilder};
use crate::geometry::Point3;

/// Refusal message when an explicit `retract_feed` is zero, negative, non-finite,
/// or past the feed cap.
pub const RETRACT_FEED_REFUSAL: &str =
    "retract feed must be a finite positive feed rate in mm/min (at most 1e6)";

/// Refuse an invalid `retract_feed` by name; `None` means valid (`None` = rapid).
#[must_use]
pub fn retract_feed_refusal(v: Option<f64>) -> Option<&'static str> {
    match v {
        None => None,
        Some(f) if f.is_finite() && f > 0.0 && f <= 1.0e6 => None,
        Some(_) => Some(RETRACT_FEED_REFUSAL),
    }
}

/// The level's existing rapid-to-feed switch height `hz`, matching
/// [`crate::feed_start::FeedStart::rapid_stop`]:
/// - stated [`crate::feed_start::FeedStart`] height when finite;
/// - `min(mat_top + plunge_height, max(hop_z, mat_top))` when `plunge_height > 0`;
/// - `max(hop_z, mat_top)` when `plunge_height == 0` (descent feeds the whole way from `hop_z`).
#[must_use]
pub fn switch_z(a: &Approach, mat_top: f64, hop_z: f64) -> f64 {
    let h = if a.plunge_height.is_finite() && a.plunge_height > 0.0 {
        a.plunge_height
    } else {
        0.0
    };
    match a.feed_start.rapid_stop(h, mat_top, hop_z) {
        Ok(Some(z)) if z.is_finite() => z,
        Ok(Some(_) | None) => hop_z.max(mat_top),
        Err(_) => a
            .feed_start
            .stated(mat_top)
            .filter(|z| z.is_finite())
            .unwrap_or_else(|| hop_z.max(mat_top)),
    }
}

/// Straight-up vertical lift from `b.at()` to `target_z`.
///
/// - When `retract_feed` is `None`: exact single vertical `MoveKind::Rapid` to `target_z`.
/// - When `Some(f)` (`f > 0`) and `target_z > cur.z`:
///   - If `hz > cur.z`: feeds straight up at `f` to `min(hz, target_z)`, then
///     rapids straight up to `target_z` when `target_z > hz`.
///   - Otherwise (`cur.z >= hz`): rapids straight up to `target_z`.
/// - Never emits a downward or diagonal feed.
pub fn lift_up(b: &mut PathBuilder, target_z: f64, hz: f64, retract_feed: Option<f64>) {
    let cur = b.at();
    let Some(feed) = retract_feed.filter(|&f| f.is_finite() && f > 0.0) else {
        b.push(MoveKind::Rapid, Point3::new(cur.x, cur.y, target_z), None);
        return;
    };
    const EPS: f64 = 1e-9;
    if !(target_z.is_finite() && cur.z.is_finite() && target_z > cur.z + EPS) {
        b.push(MoveKind::Rapid, Point3::new(cur.x, cur.y, target_z), None);
        return;
    }
    if hz.is_finite() && hz > cur.z + EPS {
        if target_z > hz + EPS {
            b.push(MoveKind::Feed, Point3::new(cur.x, cur.y, hz), Some(feed));
            b.push(MoveKind::Rapid, Point3::new(cur.x, cur.y, target_z), None);
        } else {
            b.push(MoveKind::Feed, Point3::new(cur.x, cur.y, target_z), Some(feed));
        }
    } else {
        b.push(MoveKind::Rapid, Point3::new(cur.x, cur.y, target_z), None);
    }
}

/// Straight-up vertical lift reading switch height and `retract_feed` from [`Approach`].
pub fn lift_approach(b: &mut PathBuilder, target_z: f64, mat_top: f64, hop_z: f64, a: &Approach) {
    let hz = switch_z(a, mat_top, hop_z);
    lift_up(b, target_z, hz, a.retract_feed);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::feed_start::FeedStart;

    #[test]
    fn unset_retract_feed_is_single_rapid() {
        let mut b = PathBuilder::new(Point3::new(10.0, 20.0, -2.5));
        let a = Approach { plunge_height: 1.0, retract_feed: None, ..Approach::DEFAULT };
        lift_approach(&mut b, 5.0, 0.0, 5.0, &a);
        assert_eq!(b.moves().len(), 1);
        assert_eq!(b.moves()[0].kind, MoveKind::Rapid);
        assert_eq!(b.moves()[0].to, Point3::new(10.0, 20.0, 5.0));
    }

    #[test]
    fn positive_retract_feed_splits_at_switch_height() {
        let mut b = PathBuilder::new(Point3::new(10.0, 20.0, -2.5));
        let a = Approach { plunge_height: 1.0, retract_feed: Some(2540.0), ..Approach::DEFAULT };
        lift_approach(&mut b, 5.0, 0.0, 5.0, &a);
        assert_eq!(b.moves().len(), 2);
        assert_eq!(b.moves()[0].kind, MoveKind::Feed);
        assert_eq!(b.moves()[0].feed, Some(2540.0));
        assert_eq!(b.moves()[0].to, Point3::new(10.0, 20.0, 1.0));
        assert_eq!(b.moves()[1].kind, MoveKind::Rapid);
        assert_eq!(b.moves()[1].to, Point3::new(10.0, 20.0, 5.0));
    }

    #[test]
    fn lift_ending_below_switch_height_feeds_entire_length() {
        let mut b = PathBuilder::new(Point3::new(1.0, 2.0, -5.0));
        lift_up(&mut b, -2.0, -1.5, Some(2540.0));
        assert_eq!(b.moves().len(), 1);
        assert_eq!(b.moves()[0].kind, MoveKind::Feed);
        assert_eq!(b.moves()[0].feed, Some(2540.0));
        assert_eq!(b.moves()[0].to, Point3::new(1.0, 2.0, -2.0));
    }

    #[test]
    fn lift_within_eps_above_switch_height_reaches_exact_target_z() {
        let target_z = 1.0;
        let hz = target_z - 0.5e-9;
        let mut b = PathBuilder::new(Point3::new(2.0, 3.0, -2.5));
        lift_up(&mut b, target_z, hz, Some(2540.0));
        assert_eq!(b.moves().len(), 1);
        assert_eq!(b.moves()[0].kind, MoveKind::Feed);
        assert_eq!(b.moves()[0].feed, Some(2540.0));
        assert_eq!(b.moves()[0].to.z, target_z);
    }

    #[test]
    fn stated_feed_start_sets_switch_height() {
        let a_mat = Approach { feed_start: FeedStart::AboveMaterial(0.5), ..Approach::DEFAULT };
        assert!((switch_z(&a_mat, -2.5, 5.0) - (-2.0)).abs() < 1e-9);
        let a_abs = Approach { feed_start: FeedStart::AbsoluteZ(1.5), ..Approach::DEFAULT };
        assert!((switch_z(&a_abs, -2.5, 5.0) - 1.5).abs() < 1e-9);
    }

    #[test]
    fn never_emits_downward_feed() {
        let mut b = PathBuilder::new(Point3::new(3.0, 4.0, 10.0));
        lift_up(&mut b, 5.0, 8.0, Some(2540.0));
        assert_eq!(b.moves().len(), 1);
        assert_eq!(b.moves()[0].kind, MoveKind::Rapid);
        assert_eq!(b.moves()[0].to, Point3::new(3.0, 4.0, 5.0));
    }

    /// A tool already above the switch height rapids straight up; the
    /// `hz > cur.z` guard keeps it from feeding back down to `hz`.
    #[test]
    fn start_above_switch_height_rapids_up_without_feed() {
        let mut b = PathBuilder::new(Point3::new(3.0, 4.0, 3.0));
        lift_up(&mut b, 5.0, 1.0, Some(2540.0));
        assert_eq!(b.moves().len(), 1);
        assert_eq!(b.moves()[0].kind, MoveKind::Rapid);
        assert_eq!(b.moves()[0].to, Point3::new(3.0, 4.0, 5.0));
        assert!(b.moves().iter().all(|m| m.kind != MoveKind::Feed));
    }

    #[test]
    fn zero_plunge_height_uses_hop_z_as_switch_height() {
        let a = Approach { plunge_height: 0.0, retract_feed: Some(2540.0), ..Approach::DEFAULT };
        assert!((switch_z(&a, 0.0, 5.0) - 5.0).abs() < 1e-9);
        let mut b = PathBuilder::new(Point3::new(0.0, 0.0, -2.5));
        lift_approach(&mut b, 10.0, 0.0, 5.0, &a);
        assert_eq!(b.moves().len(), 2);
        assert_eq!((b.moves()[0].kind, b.moves()[0].to.z, b.moves()[0].feed), (MoveKind::Feed, 5.0, Some(2540.0)));
        assert_eq!((b.moves()[1].kind, b.moves()[1].to.z), (MoveKind::Rapid, 10.0));
    }

    #[test]
    fn refuses_zero_negative_and_non_finite_by_name() {
        assert!(retract_feed_refusal(None).is_none());
        assert!(retract_feed_refusal(Some(2540.0)).is_none());
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 2.0e6] {
            let msg = retract_feed_refusal(Some(bad)).expect("invalid retract_feed must refuse");
            assert!(msg.contains("retract feed"), "refusal must name retract feed: {msg}");
        }
    }
}
