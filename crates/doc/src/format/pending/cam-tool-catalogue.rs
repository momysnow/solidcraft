//! A CAM tool can carry catalogue data: `shoulder_length`, `overall_length`, `tip_angle`,
//! `vendor`, `product_id`, `product_url`, a schematic `holder` id and named cutting `presets`
//! (spindle speed, feeds and coolant). Older designs need no transformation: absent fields mean
//! none, and the tool's own speed and feeds stay what operations start from. The last release
//! opens a design that has them with a warning and keeps what it cannot read.
