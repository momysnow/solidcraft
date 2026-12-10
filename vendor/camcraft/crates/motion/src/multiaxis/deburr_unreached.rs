//! The multi-axis Deburr's tally of edge segments that no pose reaches,
//! and the refusals that name that cause (#5635): how many segments
//! have no admitted pose, how many have every admitted pose blocked,
//! and where the first of each stands. It judges nothing: the pose
//! search (`deburr_pose`) and the clearance test (`deburr_clear`) give
//! the verdicts, and this module only counts and words them.
//!
//! Provenance: our own design notes (diagnostic wording); no vendor
//! material consulted.

use crate::geometry::Point3;
use crate::machining2d::GenError;

/// The segments the pose search gave up on, by cause.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Unreached {
    /// Segments with no candidate pose inside the max tilt, the rotary
    /// plane or the cone's flank.
    pub(super) no_pose: usize,
    /// Segments where every candidate pose fails the clearance test.
    pub(super) blocked: usize,
    first_no_pose: Option<Point3>,
    first_blocked: Option<Point3>,
}

impl Unreached {
    /// Count one unreachable segment that starts at `at`.
    /// `no_candidates` says the pose search admitted no pose at all;
    /// otherwise every admitted pose failed the clearance test.
    pub(super) fn add(&mut self, no_candidates: bool, at: Point3) {
        let (n, first) = if no_candidates {
            (&mut self.no_pose, &mut self.first_no_pose)
        } else {
            (&mut self.blocked, &mut self.first_blocked)
        };
        *n = n.saturating_add(1);
        first.get_or_insert(at);
    }

    pub(super) fn total(&self) -> usize {
        self.no_pose.saturating_add(self.blocked)
    }

    /// The two causes with their counts and first places.
    fn causes(&self, tilt: &str) -> String {
        format!(
            "{} outside {tilt}, the rotary plane or the cone's flank{}; {} blocked by the shank or holder, cone, bottom window or entry/exit sweep{}",
            self.no_pose,
            near(self.first_no_pose),
            self.blocked,
            near(self.first_blocked)
        )
    }

    /// The refusal of the Refuse policy: one unreachable segment stops
    /// the ride.
    pub(super) fn refuse(&self) -> GenError {
        GenError::Invalid(format!(
            "multi-axis deburr: {} edge segments have no clear pose ({}), and Unreachable edges is set to Refuse; raise Max tilt, use Axis5, or set it to Skip with note",
            self.total(),
            self.causes("the max tilt")
        ))
    }

    /// The refusal of a ride where the filter kept edges and the pose
    /// search reached none of them. `picked` says the edges were picked
    /// by hand.
    pub(super) fn nothing_reached(&self, picked: bool, max_tilt_deg: f64) -> GenError {
        let which = if picked { "the picked edges" } else { "the exposed edges inside the programmed window" };
        GenError::Empty(format!(
            "multi-axis deburr: no pose reaches {which} - {} edge segments are exposed and have no clear pose ({}); raise Max tilt, use Axis5, use a tool that reaches further from its holder, or break these edges in another setup",
            self.total(),
            self.causes(&format!("the max tilt of {max_tilt_deg} deg"))
        ))
    }
}

fn near(at: Option<Point3>) -> String {
    at.map_or_else(String::new, |p| format!(", first near ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z))
}
