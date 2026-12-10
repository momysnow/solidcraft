//! The `grbl-laser.cps` script suite (#926, #4081): the post binary on
//! every recorded edge-case stream (`recorded/streams/*.cnc`), its
//! program or its named refusal compared with the golden in
//! `recorded/golden/grbl-laser/`. No recorded stream is a laser cut, so
//! each is refused by name.
//!
//! Regenerate after an intentional change, then read the diff:
//! `WRITE_GOLDEN=1 cargo test -p camcraft-post --test script_goldens script_grbl_laser::`
//!
//! Provenance: our own harness over our own recorded streams.
//!
//! Gate map (M4.4): covers assets/posts/grbl-laser.cps, camcraft_post::post::engine,
//! camcraft_post::post::cnc, the post binary.

use crate::recorded;

post_suite!("grbl-laser.cps");
