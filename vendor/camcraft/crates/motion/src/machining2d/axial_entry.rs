//! Shared axial rapid stop for planar plunges. Provenance: the rapid to
//! the R plane before feed in public RS-274 / ISO 6983 canned cycles.

use crate::cl::{MoveKind, PathBuilder};
use crate::entry::Entry3D;
use crate::feed_start::{FEED_START_REFUSAL, FeedStart};
use crate::geo2d::Point2;
use crate::geometry::Point3;
use crate::links::Links;

use super::contour_params::ContourParams;
use super::levels::Motion;

/// Descend by rapid only if the stop lies between the tool and the cut.
/// Record a refusal once and leave the ghost descent to feed from here.
pub(super) fn rapid_to_feed_start(
    b: &mut PathBuilder,
    xy: Point2,
    z: f64,
    stop: Result<Option<f64>, String>,
) {
    match stop {
        Ok(Some(hz)) if hz.is_finite() && hz < b.at().z && hz > z => {
            b.push(MoveKind::Rapid, Point3::new(xy.x, xy.y, hz), None);
        }
        Err(why) if !b.notes().iter().any(|n| n.starts_with(FEED_START_REFUSAL)) => b.note(why),
        _ => {}
    }
}

/// A contour plunge with no added rapid in Auto. The caller supplies any
/// Auto approach moves and checks that the cutter can plunge at this site.
pub(super) fn plunge_contour(
    b: &mut PathBuilder,
    p: &ContourParams,
    xy: Point2,
    z: f64,
    feed: f64,
) {
    let a = &p.links.approach;
    rapid_to_feed_start(
        b,
        xy,
        z,
        a.feed_start
            .rapid_stop(0.0, p.entry_top(), p.retract_z.min(p.clearance_z)),
    );
    b.push(MoveKind::Plunge, Point3::new(xy.x, xy.y, z), Some(feed));
}

impl Motion {
    /// Level transitions and links for ladders outside 2D Contour and Pocket.
    pub(super) fn with_links(self, mut links: Links, helix_radius: f64) -> Self {
        links.approach.feed_start = FeedStart::Auto;
        links.approach.retract_feed = None;
        self.with_links_and_feed_start(links, helix_radius)
    }

    /// Level transitions and links for 2D Contour (#4720 feed start, no fed retract).
    pub(super) fn with_links_and_feed_start(self, mut links: Links, helix_radius: f64) -> Self {
        links.approach.retract_feed = None;
        self.with_pocket_links(links, helix_radius)
    }

    /// Level transitions and links for 2D Pocket (#4720 feed start + #4719 fed retract).
    pub(super) fn with_pocket_links(mut self, links: Links, helix_radius: f64) -> Self {
        self.links = links;
        if links.transition == Some(Entry3D::Helix) {
            self.helix_radius = helix_radius;
        }
        self
    }
}
