//! The machine's tool table limit (#5614): a `TOOL n` above the machine
//! file's `tooling.max_tool_number` (#4087) is refused by the engine, for
//! every post, before any script hook writes a word.
//!
//! Provenance: our own design (issues #4087, #5614), on the pattern of the
//! work offset limit (#4088, `work_offset::machine_refusal`).
//!
//! A control's tool table has a fixed number of lines, and a T word above
//! it either raises an alarm or calls a different tool. The check was a
//! copy in the two Heidenhain scripts only; the Haas post and the others
//! wrote the number. A machine that states no limit keeps the post's own
//! behaviour.

use super::cnc::Record;
use super::PostError;
use serde_json::Value;

/// Refuses the first `TOOL n` above the machine's `tooling.max_tool_number`
/// by tool number and limit. A malformed limit is refused too. No limit
/// stated, or every tool within it, passes.
pub(super) fn machine_refusal(records: &[Record], mch: &Value) -> Result<(), PostError> {
    let Some(max) = crate::machine::installation::max_tool_number(mch).map_err(PostError::Refused)? else {
        return Ok(());
    };
    let over = records.iter().find_map(|record| match record {
        Record::Tool { number, name } if *number > max => Some((*number, name.trim())),
        _ => None,
    });
    let Some((number, name)) = over else {
        return Ok(());
    };
    let named = if name.is_empty() { String::new() } else { format!(" ({name})") };
    Err(PostError::Refused(format!(
        "tool number {number}{named} is above the machine tool table maximum {max} (tooling.max_tool_number in the machine file) - renumber the tool to 1-{max}, or state the control's real limit in the machine file"
    )))
}
