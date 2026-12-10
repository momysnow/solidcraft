//! The setup's trunnion mount in the record stream (#3592): where the AC
//! trunnion's `A` pivot stands on the table for this setup, and which
//! point the work offset (G54) is set on.
//! Provenance: public XYZAC table-table trunnion geometry (the chain of
//! `kinematics::math`: `P_mach = a_pivot + R_A(c_offset + R_C(tip +
//! wcs_offset))`, `xyz = P_mach - work_datum`); the manifest-flag refusal
//! pattern of this repo; the stream vocabulary of `trunnion_config`
//! (#3590). No vendor post read.
//!
//! The laws:
//! - **The setup wins.** The effective pivot is the setup's stated pivot,
//!   else the machine file's `A.pivot`. Neither stated, or one that is
//!   not finite: refused by name ([`mount_of`]).
//! - **The datum is a reference, resolved here.** [`WorkDatum`] names the
//!   point the operator sets G54 on; [`mount_of`] gives its machine
//!   coordinates from the effective pivot, the machine's `C.offset` and
//!   the part offset.
//! - **One vocabulary.** [`insert`] writes the three PARAMs that the
//!   non-RTCP IK pass reads (`TrunnionAPivot`, `TrunnionWcsOffset`,
//!   `TrunnionWorkDatum`, each `X Y Z` in mm) ahead of the section. A
//!   value that is not three finite numbers is refused by name.
//! - **No pivot, no tilt.** A 3+2 or simultaneous section on a non-RTCP
//!   AC trunnion with no finite `A` pivot in the stream or the machine
//!   file is refused by name, for each script.
//! - **Only a reader posts them.** A section that states one is posted
//!   by a script that declares `trunnionDatum = true`, or by the IK pass
//!   (a simultaneous section on a script that declares
//!   `trunnionInverseKinematics = true`). Any other script would post
//!   the section on the machine file's datum, so the engine refuses it
//!   by name.

use serde::{Deserialize, Serialize};
use serde_json::json;

use super::cnc::Record;
use super::js::{is_true, Script};
use super::section_mode::read_section_mode;
use super::trunnion_config::{machine_of, TrunnionOverrides, A_PIVOT_PARAM, WCS_OFFSET_PARAM, WORK_DATUM_PARAM};
use super::wcs_rotate::chunk_bounds;
use super::PostError;
use crate::machine::Machine;

/// No stated pivot or datum coordinate past this, mm (100 m): a typo.
pub const MAX_COORD_MM: f64 = 100_000.0;

/// The three stream PARAMs (#3590's vocabulary), in stream order.
pub const PARAMS: [&str; 3] = [A_PIVOT_PARAM, WCS_OFFSET_PARAM, WORK_DATUM_PARAM];

/// The script manifest flag of a script that reads the PARAMs.
pub const MANIFEST: &str = "trunnionDatum";

/// The point the work offset (G54) is set on.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WorkDatum {
    /// The `C` platter centre at `A = 0, C = 0` (what a setup that
    /// states none posts).
    CPlatter,
    /// The `A` pivot.
    APivot,
    /// The part WCS origin at `A = 0, C = 0`.
    PartWcs,
    /// A stated point in machine coordinates, mm.
    Machine([f64; 3]),
}

impl WorkDatum {
    /// The mode's file and tool word.
    #[must_use]
    pub fn word(&self) -> &'static str {
        match self {
            Self::CPlatter => "c_platter",
            Self::APivot => "a_pivot",
            Self::PartWcs => "part_wcs",
            Self::Machine(_) => "machine",
        }
    }
}

/// The resolved mount of one setup, machine coordinates, mm.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mount {
    /// The effective `A` pivot.
    pub a_pivot: [f64; 3],
    /// The part WCS origin from the `C` centre at `A = 0, C = 0`.
    pub wcs_offset: [f64; 3],
    /// The point G54 is set on.
    pub work_datum: [f64; 3],
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

/// Why `v` is no stated coordinate triple, or `None`.
#[must_use]
pub fn invalid(what: &str, v: [f64; 3]) -> Option<String> {
    if v.iter().all(|c| c.is_finite() && c.abs() <= MAX_COORD_MM) {
        None
    } else {
        Some(format!(
            "the {what} must be three finite coordinates within {MAX_COORD_MM} mm (got [{}, {}, {}])",
            v[0], v[1], v[2]
        ))
    }
}

/// The mount of a setup on `machine`: `setup_pivot` wins over the machine
/// file's `A.pivot`; `mode` is resolved with the machine's `C.offset` and
/// `wcs_offset`.
///
/// # Errors
/// By name: a machine that is no AC trunnion (an `A` rotary carrying a
/// `C` rotary), no finite pivot in the setup or the machine file, no
/// finite `C.offset`, or a stated value that is not finite.
pub fn mount_of(
    machine: &Machine,
    setup_pivot: Option<[f64; 3]>,
    mode: WorkDatum,
    wcs_offset: [f64; 3],
) -> Result<Mount, String> {
    let name = &machine.model;
    let rotary = |letter: &str| machine.axes.iter().find(|a| a.rotary && a.name == letter);
    let (Some(a), Some(c)) = (rotary("A"), rotary("C")) else {
        return Err(format!(
            "machine '{name}' is no AC trunnion (it needs an A rotary that carries a C rotary), so a setup trunnion pivot or work datum has no meaning on it"
        ));
    };
    if c.parent.as_deref() != Some("A") {
        return Err(format!(
            "machine '{name}' is no AC trunnion (its C rotary is not carried by A), so a setup trunnion pivot or work datum has no meaning on it"
        ));
    }
    let Some(a_pivot) = setup_pivot.or(a.pivot) else {
        return Err(format!(
            "neither the setup nor machine '{name}' states the trunnion A pivot - state it in the setup, or as A.pivot in the machine file"
        ));
    };
    if let Some(why) = invalid("trunnion A pivot", a_pivot) {
        return Err(why);
    }
    let Some(c_offset) = c.offset else {
        return Err(format!("machine '{name}' states no C.offset, so the trunnion work datum cannot be placed"));
    };
    for (what, v) in [("machine C.offset", c_offset), ("part WCS offset", wcs_offset)] {
        if let Some(why) = invalid(what, v) {
            return Err(why);
        }
    }
    let platter = add(a_pivot, c_offset);
    let work_datum = match mode {
        WorkDatum::CPlatter => platter,
        WorkDatum::APivot => a_pivot,
        WorkDatum::PartWcs => add(platter, wcs_offset),
        WorkDatum::Machine(v) => {
            if let Some(why) = invalid("stated work datum", v) {
                return Err(why);
            }
            v
        }
    };
    Ok(Mount { a_pivot, wcs_offset, work_datum })
}

/// Write the three PARAMs ahead of the stream's first section (at the end
/// of a stream that opens none).
pub fn insert(records: &mut Vec<Record>, m: &Mount) {
    let at = records.iter().position(|r| matches!(r, Record::Section { begin: true })).unwrap_or(records.len());
    let params: Vec<Record> = PARAMS
        .iter()
        .zip([m.a_pivot, m.wcs_offset, m.work_datum])
        .map(|(name, v)| Record::Param { name: (*name).to_owned(), value: json!(v) })
        .collect();
    records.splice(at..at, params);
}

/// Whether the script declares the manifest flag `flag = true`.
fn declared(s: &mut Script, flag: &str) -> Result<bool, PostError> {
    Ok(is_true(&s.eval_src(&format!("typeof {flag} !== 'undefined' && {flag} === true"))?))
}

/// The refusal text for a stream that states a trunnion mount that is
/// malformed, or that no reader posts, or `None`. `mch` is the machine
/// the engine posts with (the IK pass runs only on `controller.rtcp:
/// false`).
///
/// # Errors
/// A script that cannot evaluate its manifest is a clean refusal.
pub(super) fn refusal(s: &mut Script, mch: &serde_json::Value, records: &[Record]) -> Result<Option<String>, PostError> {
    if let Some(why) = malformed(records).or_else(|| unstated_pivot(mch, records)) {
        return Ok(Some(why));
    }
    let states =|chunk: &[Record]| chunk.iter().any(|r| matches!(r, Record::Param { name, .. } if PARAMS.contains(&name.as_str())));
    if !states(records) || declared(s, MANIFEST)? {
        return Ok(None);
    }
    // The IK pass (#3590) reads the PARAMs of the sections it posts.
    let ik = mch.pointer("/controller/rtcp") == Some(&serde_json::Value::Bool(false))
        && declared(s, super::trunnion_ik::MANIFEST)?;
    for (a, b) in chunk_bounds(records) {
        let chunk = records.get(a..b).unwrap_or(&[]);
        if !states(chunk) {
            continue;
        }
        let simultaneous = matches!(read_section_mode(chunk), Ok(Some(m)) if m.is_simultaneous());
        if !(ik && simultaneous) {
            return Ok(Some(
                "a setup states its trunnion pivot or work datum (PARAM TrunnionAPivot / TrunnionWorkDatum), but this post script does not declare trunnionDatum = true - it would post the section on the machine file's datum, in the wrong place; post with a script that reads the setup's trunnion mount (mach4), or clear the setup's trunnion pivot and work datum".to_owned(),
            ));
        }
    }
    Ok(None)
}

/// The pure law over the stream (no script): each mount PARAM is three
/// finite numbers.
fn malformed(records: &[Record]) -> Option<String> {
    records.iter().find_map(|r| match r {
        Record::Param { name, value } => TrunnionOverrides::default().read(name, value).err(),
        _ => None,
    })
}

/// The pure law over the stream and the machine (no script): a tilted
/// section (3+2 or simultaneous) on a non-RTCP AC trunnion needs the `A`
/// pivot, from the section's `TrunnionAPivot` or from the machine file.
/// Neither: refused by name. Any other machine is not judged here.
fn unstated_pivot(mch: &serde_json::Value, records: &[Record]) -> Option<String> {
    if mch.pointer("/controller/rtcp") != Some(&serde_json::Value::Bool(false)) {
        return None;
    }
    let machine = machine_of(mch).ok()?;
    let rotary = |letter: &str| machine.axes.iter().find(|a| a.rotary && a.name == letter);
    let (a, c) = (rotary("A")?, rotary("C")?);
    if c.parent.as_deref() != Some("A") || a.pivot.is_some_and(|p| invalid("trunnion A pivot", p).is_none()) {
        return None;
    }
    chunk_bounds(records).into_iter().find_map(|(from, to)| {
        let chunk = records.get(from..to).unwrap_or(&[]);
        let tilted = matches!(read_section_mode(chunk), Ok(Some(m)) if m.is_3_plus_2() || m.is_simultaneous());
        let stated = chunk.iter().any(|r| matches!(r, Record::Param { name, .. } if name == A_PIVOT_PARAM));
        if !tilted || stated {
            return None;
        }
        let op = chunk.iter().find_map(|r| match r {
            Record::Param { name, value } if name == "OperationName" => value.as_str(),
            _ => None,
        });
        Some(format!(
            "operation {}: a multi-axis section on the non-RTCP AC trunnion '{}' needs the trunnion A pivot, and neither the setup (PARAM {A_PIVOT_PARAM}) nor the machine file (A.pivot) states a finite one - state it on the setup's Machine page, or as A.pivot in the machine file",
            op.unwrap_or("(unnamed)"),
            machine.model
        ))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn param(name: &str, value: serde_json::Value) -> Record {
        Record::Param { name: name.into(), value }
    }

    #[test]
    fn a_mount_value_that_is_not_three_finite_numbers_is_refused_by_name() {
        let mut records = vec![Record::Section { begin: true }];
        insert(&mut records, &Mount { a_pivot: [1.0, 2.0, 3.0], wcs_offset: [0.0; 3], work_datum: [4.0, 5.0, 6.0] });
        assert_eq!(malformed(&records), None);
        assert_eq!(records.len(), 4, "three PARAMs");
        assert!(matches!(records.last(), Some(Record::Section { begin: true })), "the PARAMs precede the section");
        // One PARAM alone is legal (#3590): the others keep their defaults.
        assert_eq!(malformed(&[param("TrunnionWorkDatum", json!("0 0 0"))]), None);
        for bad in [json!("far"), json!([1.0, 2.0]), json!(7.0)] {
            let why = malformed(&[param("TrunnionAPivot", bad)]).expect("refused");
            assert!(why.contains("TrunnionAPivot") && why.contains("three finite numbers"), "{why}");
        }
    }

    #[test]
    fn only_a_reader_posts_a_stated_mount() {
        let rtcp_off = json!({ "controller": { "rtcp": false } });
        let mut records = vec![param("SectionMode", json!("3+2 indexed")), Record::Section { begin: true }];
        insert(&mut records, &Mount { a_pivot: [0.0; 3], wcs_offset: [0.0; 3], work_datum: [0.0; 3] });
        let mut plain = Script::load("description = \"plain\";").expect("loads");
        let why = refusal(&mut plain, &rtcp_off, &records).expect("reads").expect("refused");
        assert!(why.contains("trunnionDatum = true") && why.contains("work datum"), "{why}");
        assert_eq!(refusal(&mut plain, &rtcp_off, &[]).expect("reads"), None, "a stream that states none is untouched");
        let mut reads = Script::load("trunnionDatum = true;").expect("loads");
        assert_eq!(refusal(&mut reads, &rtcp_off, &records).expect("reads"), None);
        // The IK pass reads the PARAMs of a simultaneous section only.
        let mut ik = Script::load("trunnionInverseKinematics = true;").expect("loads");
        assert!(refusal(&mut ik, &rtcp_off, &records).expect("reads").is_some(), "a 3+2 section is not the pass's");
        let mut sim = vec![param("SectionMode", json!("simultaneous 5-axis")), Record::Section { begin: true }];
        insert(&mut sim, &Mount { a_pivot: [0.0; 3], wcs_offset: [0.0; 3], work_datum: [0.0; 3] });
        assert_eq!(refusal(&mut ik, &rtcp_off, &sim).expect("reads"), None);
        assert!(refusal(&mut ik, &json!({}), &sim).expect("reads").is_some(), "no pass on an RTCP machine");
        assert!(refusal(&mut plain, &rtcp_off, &sim).expect("reads").is_some());
    }
}
