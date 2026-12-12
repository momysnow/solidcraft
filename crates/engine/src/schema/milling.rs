//! Contract and result types for the commands in `cmd/cam.rs`.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Post a setup's operations to machine code.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PostParams {
    /// The setup whose operations are posted.
    pub setup: String,
    /// A built-in post (`linuxcnc` or `rs274`, `grbl`, `fanuc`, `haas`) or
    /// the name of a post saved on the design. Default: `linuxcnc`.
    #[serde(default)]
    pub post: Option<String>,
    /// The program's name. Default: the setup's name.
    #[serde(default)]
    pub program: Option<String>,
}

/// What `cam.post` returns: the machine code, how it is tagged, and what
/// CamCraft's verifier and the post script said about it.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PostResult {
    /// The machine code language, lower-case (`"gcode"` today).
    pub format: String,
    /// File extension for the code, without the dot.
    pub extension: String,
    /// The machine code text.
    pub code: String,
    /// The post processor that wrote it.
    pub post: String,
    /// How many operations were posted.
    pub operations: u64,
    /// The work coordinate system the program runs in, 1 to 6.
    pub work_offset: u8,
    /// Distance at feed over every operation (mm).
    pub cut_length: f64,
    /// The verifier's advisory findings on each toolpath and the post
    /// script's warnings, as sentences. A finding that holds the post (a
    /// gouge, a rapid through stock) is an error instead.
    pub warnings: Vec<String>,
}

/// Read the toolpaths of a setup's operations, in model coordinates. The design does not change.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct ToolpathParams {
    /// The setup, by name.
    pub setup: String,
    /// One operation of the setup, by name. Default: every operation of the setup, in order.
    #[serde(default)]
    pub operation: Option<String>,
    /// The chord tolerance in mm for cutting arcs as straight points (default 0.01; 0 < t ≤ 1).
    #[serde(default)]
    pub tolerance: Option<f64>,
}

/// How a move reaches its point: `rapid` at the machine's rapid rate, `feed` along a cut (an arc
/// is cut as short straight segments), or `plunge` straight down at the plunge rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PathKind {
    Rapid,
    Feed,
    Plunge,
}

/// One operation's toolpath.
#[derive(Debug, Serialize, JsonSchema)]
pub struct ToolpathOperation {
    pub name: String,
    /// The tool's number.
    pub tool: u32,
    /// Why the operation has no path, when it does not build. The other fields are then empty.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
    /// The length travelled, rapid and feed together (mm).
    pub length_mm: f64,
    /// The path's points in model coordinates (mm), in order. The first is where the first move ends.
    pub points: Vec<[f64; 3]>,
    /// `kinds[i]` is the kind of the move that ends at `points[i]`: one kind per point.
    pub kinds: Vec<PathKind>,
}

/// What `cam.toolpath` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct ToolpathResult {
    /// The setup, by name.
    pub setup: String,
    /// The operations asked for, in the setup's order.
    pub operations: Vec<ToolpathOperation>,
}

#[cfg(test)]
#[path = "milling_tests.rs"]
mod tests;

/// What a command that opens a Manufacture window answers.
#[derive(Debug, Serialize, JsonSchema)]
pub struct Opened {
    /// Always true: the window is open.
    pub opened: bool,
}
