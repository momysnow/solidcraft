//! Where a vertical descent changes from rapid to feed (#4720): the
//! automatic plunge height, an offset above the current material top
//! (zero included), or an absolute Z. Provenance: the rapid-to-R-plane
//! then feed convention of public G-code manuals (RS-274 / ISO 6983
//! canned-cycle R plane) applied to the 2-D plunge; our own model.

/// The operator's feed-start choice for a vertical descent.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum FeedStart {
    /// The approach's plunge height over the material (every earlier
    /// path).
    #[default]
    Auto,
    /// This many mm above the material top at the descent (0 or more).
    AboveMaterial(f64),
    /// This absolute Z in the operation's frame.
    AbsoluteZ(f64),
}

/// The prefix of the refusal of a feed-start height under the material.
pub const FEED_START_REFUSAL: &str = "entry refused: the feed-start height";

/// The door refusal of a feed-start value that is not a usable number.
pub const FEED_START_VALUE_REFUSAL: &str =
    "the feed-start height must be a finite offset of zero or more above the material, or a finite absolute Z";

/// The largest offset or absolute Z magnitude (mm) the door takes.
const LIMIT: f64 = 100_000.0;

impl FeedStart {
    /// Door sanity: a finite, non-negative offset or a finite Z.
    pub fn validate(self) -> Result<(), &'static str> {
        let ok = match self {
            FeedStart::Auto => true,
            FeedStart::AboveMaterial(h) => h.is_finite() && (0.0..=LIMIT).contains(&h),
            FeedStart::AbsoluteZ(z) => z.is_finite() && z.abs() <= LIMIT,
        };
        if ok { Ok(()) } else { Err(FEED_START_VALUE_REFUSAL) }
    }

    /// The stated height over `mat_top`, or `None` for [`FeedStart::Auto`].
    #[must_use]
    pub fn stated(self, mat_top: f64) -> Option<f64> {
        match self {
            FeedStart::Auto => None,
            FeedStart::AboveMaterial(h) => Some(mat_top + h),
            FeedStart::AbsoluteZ(z) => Some(z),
        }
    }

    /// Where a vertical plunge's rapid stops over the material top
    /// `mat_top`. `Ok(None)` feeds from where the tool stands. `Auto` is
    /// the plunge height, held under the retract plane `hop_z` (every
    /// earlier path); a stated height is taken as stated - above the tool,
    /// the caller feeds the whole descent. `Err` refuses a stated height
    /// under the material.
    pub fn rapid_stop(self, plunge_height: f64, mat_top: f64, hop_z: f64) -> Result<Option<f64>, String> {
        match self.stated(mat_top) {
            Some(z) => Self::under_material(z, mat_top).map_or(Ok(Some(z)), Err),
            None => Ok((plunge_height > 0.0).then(|| (mat_top + plunge_height).min(hop_z.max(mat_top)))),
        }
    }

    /// The refusal of a stated height `hz` that would end a rapid inside
    /// the material whose top is `mat_top`; `None` when it is in air.
    #[must_use]
    pub fn under_material(hz: f64, mat_top: f64) -> Option<String> {
        (hz < mat_top - 1e-6).then(|| {
            format!(
                "{FEED_START_REFUSAL} Z {hz:.3} is under the material top Z {mat_top:.3} - the rapid down to it \
                 would run into the material; raise the feed-start height to Z {mat_top:.3} or above"
            )
        })
    }
}
