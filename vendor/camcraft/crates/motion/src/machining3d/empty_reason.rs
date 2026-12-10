//! The reason a masked 3-D pocket gives when it has nothing to cut (#4738).
//! Provenance: our own refusal law for re-machining (M3.1 D); no vendor material consulted.

use crate::machining2d::GenError;

/// The reason when the program ahead already machined the whole area.
pub const MACHINED_AHEAD: &str =
    "nothing left to cut - the operations ahead in the program already machined this area";

/// The words by which the ladder names a tool that does not fit the open
/// area (`ladder`'s own refusal; `pocket_refusal` pins that the two agree).
const TOO_NARROW: &str = "the open area is too narrow for the";

/// The refusal that a 3-D pocket shows for the ladder's error `e`.
///
/// `masked` says that operations ahead in the program cut before this
/// one. Then an empty result usually means that they already machined
/// the area, and [`MACHINED_AHEAD`] is the truer sentence than "the
/// model fills the pocket". A tool that does not fit is a different
/// cause: the mask did not make the area empty, so the ladder's own
/// reason stays. Each other error passes unchanged.
pub fn masked_empty(e: GenError, masked: bool) -> GenError {
    match e {
        GenError::Empty(why) if masked && !why.contains(TOO_NARROW) => GenError::Empty(MACHINED_AHEAD.into()),
        e => e,
    }
}
