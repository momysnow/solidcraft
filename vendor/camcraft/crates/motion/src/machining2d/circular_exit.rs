//! The flat Circular's way out: with a perpendicular lead-out stated
//! (`links.approach.lead_out`) the tool leaves the last ring of a level at
//! the cutting feed, straight toward the circle's own middle, before it
//! lifts - back along the line its rings stepped out on, so it crosses no
//! ring it has cut. A ring too small for the lead has nowhere to go
//! sideways: there the tool feeds straight up out of its own cut, to the
//! level's rapid-to-feed switch height, and the path says so. No lead-out
//! stated is every earlier path, to the move.
//!
//! Provenance: general machining practice (a cutter leaves a wall at feed
//! before it retracts; a tool with no room to leave sideways is withdrawn
//! at feed) over RS-274 G1; our own model, no vendor material.

use crate::cl::{MoveKind, PathBuilder};
use crate::geometry::Point3;

use super::super::Lead;
use super::super::levels::Motion;
use super::CircularParams;

/// Lengths this near are the same length (mm).
const TOL: f64 = 1e-9;

/// The by-name refusal of a lead-out this kernel cannot ride.
pub(super) fn refusal(p: &CircularParams) -> Option<String> {
    let length = match p.links.approach.lead_out? {
        Lead::None => return None,
        Lead::Perpendicular { length } => length,
        Lead::Linear { .. } | Lead::Arc { .. } | Lead::Tangential { .. } => {
            return Some(
                "a Circular's lead-out is a perpendicular line, back along the line its rings step out on - an arc would cross the rings inside it and a ring has no straight overrun"
                    .into(),
            );
        }
    };
    if p.vault {
        return Some("a vault Circular takes no lead-out yet - its rings are cut one by one".into());
    }
    (!(length.is_finite() && length > 0.0)).then(|| "a Circular's lead-out must have a finite, positive length".into())
}

/// The level's rapid-to-feed switch height, as its way down reads it
/// (`FeedStart::rapid_stop`): the plunge height over the stock's top, held
/// under the hop plane, or a stated feed start. The fed lift ends where
/// the way down began to feed.
fn switch_z(m: &Motion) -> f64 {
    let a = &m.links.approach;
    let h = if a.plunge_height.is_finite() && a.plunge_height > 0.0 { a.plunge_height } else { 0.0 };
    match a.feed_start.rapid_stop(h, m.top_z, m.hop_z) {
        Ok(Some(z)) if z.is_finite() => z,
        _ => m.hop_z.max(m.top_z),
    }
}

/// Leave the ring the tool stands on, at plane `z`: `length` straight
/// toward the circle's middle, or straight up at the plunge feed where the
/// ring has no room for it (`lift`: false keeps a level that is linked to
/// the next at depth in its plane). `rc` is the wall ring's radius: a tool
/// already further off it than the lead would take it stays where it is.
pub(super) fn leave(b: &mut PathBuilder, p: &CircularParams, length: f64, rc: f64, z: f64, m: &Motion, lift: bool) {
    let at = b.at();
    let (dx, dy) = (at.x - p.center.x, at.y - p.center.y);
    let rho = dx.hypot(dy);
    if rc - rho >= length - TOL {
        return;
    }
    if length > rho + TOL || rho <= TOL {
        b.note_once(&format!(
            "Circular: no room to lead out of the ring of radius {rho:.3} (the lead-out is {length:.3} long) - the tool feeds straight up out of its cut"
        ));
        let hz = switch_z(m);
        if lift && hz.is_finite() && hz > at.z + TOL {
            b.push(MoveKind::Feed, Point3::new(at.x, at.y, hz), Some(m.links.approach.plunge(m.plunge_feed)));
        }
        return;
    }
    b.push(MoveKind::Feed, Point3::new(at.x - dx / rho * length, at.y - dy / rho * length, z), Some(m.feed));
}
