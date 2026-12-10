//! Provenance: clean-room test of the Mach4 safe-start block (issue #4522), specced from the
//! public Mach4 Mill G-code Programming Guide (safe-start block with G80, at the program start
//! and at each tool change) and the Mach4 Lathe guide (G80 in its own modal group 16).
//!
//! Gate map: covers assets/posts/mach4.cps (onOpen start block, startPreamble), post::post (engine).

use camcraft_post::post::engine;
use std::path::{Path, PathBuf};

fn repo(rel: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../").join(rel)
}

fn read(rel: &str) -> String {
    std::fs::read_to_string(repo(rel)).unwrap_or_else(|e| panic!("{rel}: {e}"))
}

/// Two tools, a drill cycle in the first section, then a tool change and a contour.
const TWO_TOOLS: &str = "\
PARAM ClearancePlane 25
PARAM RetractPlane 5
TOOL 1 \"6MM DRILL\"
PARAM SpindleSpeed 1500
SECTION Drill
PARAM WorkOffset 1
Rapid X 10000 Y 10000 Z 5000
CYCLE DRILL X 10000 Y 10000 R 2000 Z -5000 F 60000
Rapid X 10000 Y 10000 Z 2000
Plunge X 10000 Y 10000 Z -5000 F 60000
Rapid X 10000 Y 10000 Z 2000
Rapid X 10000 Y 10000 Z 25000
ENDSECTION
SECTION Contour
PARAM WorkOffset 2
PARAM ClearancePlane 25
PARAM RetractPlane 5
TOOL 2 \"10MM EM\"
PARAM SpindleSpeed 8000
Rapid X 0 Y 0 Z 25000
Plunge X 0 Y 0 Z -2000 F 300000
Feed X 20000 Y 0 Z -2000 F 800000
Rapid X 20000 Y 0 Z 25000
ENDSECTION
";

/// The exact preamble lines of the two-tool program (an inline golden of the words that
/// #4522 changes), from the start block to the second tool's spindle start.
#[test]
fn mach4_two_tools_state_g80_at_start_and_safe_start_at_each_tool_change() {
    let cps = read("assets/posts/mach4.cps");
    let mch: serde_json::Value =
        serde_json::from_str(&read("assets/machines/3axis-vmc.mch")).expect("vmc machine json");
    let out = engine::run(&cps, &mch, TWO_TOOLS).expect("mach4 two-tool program posts");
    assert!(out.warnings.is_empty(), "warnings: {:?}", out.warnings);
    let lines: Vec<&str> = out.program.lines().collect();
    let p = &out.program;

    // The start block states G80 (Mach4 keeps the cycles in their own modal group).
    assert!(
        lines.contains(&"G90 G94 G91.1 G40 G49 G80 G17 G64"),
        "start block must state G80:\n{p}"
    );

    // One safe-start block for each section, with the section's own offset, before its T M6.
    let at = |want: &str| {
        lines
            .iter()
            .position(|l| *l == want)
            .unwrap_or_else(|| panic!("missing line {want:?}:\n{p}"))
    };
    let safe1 = at("G17 G90 G54 G40 G80");
    let t1 = at("T1 M6");
    let safe2 = at("G17 G90 G55 G40 G80");
    let t2 = at("T2 M6");
    assert!(safe1 < t1 && t1 < safe2 && safe2 < t2, "safe-start must come before each T M6:\n{p}");
    assert_eq!(lines[t1 + 1], "G43 H1", "{p}");
    assert_eq!(lines[t2 + 1], "G43 H2", "{p}");

    // The second safe-start comes after the first section's last move, and no motion
    // stands between it and the second tool change except the safe retract.
    let last_move_1 = lines[..safe2]
        .iter()
        .rposition(|l| l.starts_with("G00") || l.starts_with("G01") || l.starts_with("G81"))
        .unwrap_or_else(|| panic!("no move in section 1:\n{p}"));
    assert!(last_move_1 < safe2, "{p}");
    for l in &lines[safe2 + 1..t2] {
        assert!(
            !(l.starts_with("G00") || l.starts_with("G01")),
            "no move between the safe-start and T2 M6, found {l:?}:\n{p}"
        );
    }

    // The offset is not stated twice in a section: the old `G90 G5x` after G43 is gone.
    assert!(!lines.contains(&"G90 G54") && !lines.contains(&"G90 G55"), "{p}");
}
