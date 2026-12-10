//! The `script_rotary` suite of `camcraft-post` (#3188): rotary and trunnion output: inverse kinematics, path safety, poses and inverse-time feed.
//! Provenance: our own test layout (AGENTS.md "New tests join a directory suite", #919); each
//! module keeps its own provenance and Gate map.

#[path = "../ac_trunnion_support/mod.rs"]
mod ac_trunnion_support;

mod ab_trunnion_frame; // a turned or shifted setup's section through that pass
mod ab_trunnion_opening_cut; // a solved section that opens with its plunge
mod ab_trunnion_line_map; // a program line names its own record after the pass
mod ab_trunnion_pass; // a Haas TR's A carrying B, through the AC trunnion pass and haas.cps
mod ab_trunnion_sections; // a solved section after another section, and a platter turned at the pole
mod ac_trunnion_ik;
mod ac_trunnion_pass;
mod ac_trunnion_pass_entry;
mod ac_trunnion_pass_gates;
mod ac_trunnion_path_safety;
mod doosan_lone_x_sign;
mod g93_feed;
mod mach4_trunnion;
mod opening_rotary_pose;
mod rotary_chain;
mod rotary_sign;
mod setup_trunnion_mount;
mod tilt_chain_held;
mod tilt_chain_joints;
mod tormach_no_a_word;
mod tormach_rotary_travel;
mod tormach_turning_a_refusals;
mod trunnion_schema;
mod upright_after_tilt;
