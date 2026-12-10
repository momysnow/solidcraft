//! #4656 (#4353, #4517): the centre words of an arc block are increments
//! from the start point that the program wrote. The control adds them to
//! that written start, then checks that the start radius and the end
//! radius agree. These tests read each posted arc block as a control does
//! and check the two radii against the control's limit.
//!
//! Provenance: our own invariants. The radius check of a centre-format
//! arc is the published behaviour of the LinuxCNC interpreter (G2/G3,
//! "center format arcs") and of the PathPilot and wire ISO programming
//! manuals named in the issues (behaviour only).
//!
//! Gate map (M4.4): covers assets/posts/linuxcnc.cps,
//! assets/posts/tormach.cps, assets/posts/tormach-lathe.cps,
//! assets/posts/wire-iso.cps, camcraft_post::post::arc_fit,
//! camcraft_post::post::engine.

use camcraft_post::post::engine;
use serde_json::{json, Value};
use std::path::Path;

mod reader;
use reader::{arcs, worst_gap};

fn read(rel: &str) -> String {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../").join(rel);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{rel}: {e}")).replace("\r\n", "\n")
}

/// The program and its warnings.
fn post(stem: &str, machine: &Value, stream: &str, unit: &str) -> (String, Vec<String>) {
    let cps = read(&format!("assets/posts/{stem}.cps"));
    let out = engine::run_with(&cps, machine, stream, &json!({ "Units": unit })).unwrap_or_else(|e| panic!("{stem}: {e}"));
    (out.program, out.warnings)
}

/// A small deterministic generator (a linear congruential one): the
/// witnesses are the same on each run and each machine.
struct Lcg(u64);
impl Lcg {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }
}

/// One arc on the stream's lattice (whole micrometres): the start, the
/// end, the centre and the direction.
struct Arc {
    start: (i64, i64),
    end: (i64, i64),
    centre: (i64, i64),
    ccw: bool,
}

/// `n` small arcs about centres near (`cu`, `cv`) mm. Each point is on
/// the micrometre lattice, as the stream writer leaves it.
fn witnesses(seed: u64, n: usize, cu: f64, cv: f64) -> Vec<Arc> {
    let mut g = Lcg(seed);
    let um = |v: f64| (v * 1000.0).round() as i64;
    (0..n)
        .map(|_| {
            let (x, y) = (cu + g.range(-4.0, 4.0), cv + g.range(-4.0, 4.0));
            let r = g.range(0.05, 3.0);
            let a0 = g.range(0.0, std::f64::consts::TAU);
            let ccw = g.unit() < 0.5;
            let a1 = a0 + g.range(2.4, 3.9) * if ccw { 1.0 } else { -1.0 };
            Arc {
                start: (um(x + r * a0.cos()), um(y + r * a0.sin())),
                end: (um(x + r * a1.cos()), um(y + r * a1.sin())),
                centre: (um(x), um(y)),
                ccw,
            }
        })
        .collect()
}

fn dir(a: &Arc) -> &'static str {
    if a.ccw { "CCW" } else { "CW" }
}

/// A mill section: a plunge, then a feed to each arc's start and the arc.
fn mill_stream(arcs: &[Arc]) -> String {
    let mut s = String::from(
        "; HSMW-CNC v1\nPARAM OperationName Small arcs\nPARAM SpindleSpeed 6000\nPARAM WorkOffset 1\n\
         PARAM OriginX 0\nPARAM OriginY 0\nPARAM OriginZ 0\nPARAM ToolKind Flat end mill\nPARAM ToolDiameter 4\n\
         PARAM ClearancePlane 18\nPARAM RetractPlane 18\nPARAM TopOfStock 6\nPARAM StockXYLeft -20\nPARAM StockXYRight 40\n\
         PARAM StockXYFront -20\nPARAM StockXYBack 40\nPARAM StockZTop 6\nPARAM StockZBottom -10\n\
         TOOL 1 EM-0400-2FL\nSECTION Small arcs\nRapid X 10000 Y 5000 Z 18000\nPlunge X 10000 Y 5000 Z 5500 F 45000\n",
    );
    for a in arcs {
        s.push_str(&format!("Feed X {} Y {} Z 5500 F 180000\n", a.start.0, a.start.1));
        s.push_str(&format!(
            "Arc {} X {} Y {} Z 5500 F 180000 I {} J {}\n",
            dir(a),
            a.end.0,
            a.end.1,
            a.centre.0,
            a.centre.1
        ));
    }
    s.push_str("Rapid X 10000 Y 5000 Z 18000\nENDSECTION\n");
    s
}

/// A turning section: each arc is in the meridian (Z, radius) plane. The
/// witness frame is (u, v) = (Z, X radius).
fn lathe_stream(arcs: &[Arc]) -> String {
    let mut s = String::from(
        "; HSMW-CNC v1\nPARAM StockXYLeft -30\nPARAM StockXYRight 30\nPARAM StockXYFront -30\nPARAM StockXYBack 30\n\
         PARAM StockZTop 0\nPARAM StockTurnRadius 30\nPARAM ClearancePlane 5\nPARAM SpindleSpeed 1500\nPARAM WorkOffset 1\n\
         TOOL 1 TURN\nSECTION\nRapid X 28000 Y 0 Z 2000\n",
    );
    for a in arcs {
        s.push_str(&format!("Feed X {} Y 0 Z {} F 300000\n", a.start.1, a.start.0));
        // The lathe's view-from-+Y law: the witness's CCW in (Z, X) is the stream's CW.
        s.push_str(&format!(
            "Arc {} X {} Y 0 Z {} F 300000 I {} K {}\n",
            if a.ccw { "CW" } else { "CCW" },
            a.end.1,
            a.end.0,
            a.centre.1,
            a.centre.0
        ));
    }
    s.push_str("Rapid X 28000 Y 0 Z 2000\nENDSECTION\n");
    s
}

/// A wire section over the synthetic fixture: a rapid to the first start,
/// then a feed to each arc's start and the arc.
fn wire_stream(arcs: &[Arc]) -> String {
    let mut s = String::from("; HSMW-CNC v1\nPARAM OperationName Punch1\nPARAM EdmCondition C110\nPARAM WireSide punch\nSECTION\n");
    s.push_str(&format!("Rapid X {} Y {} Z 0\n", arcs[0].start.0, arcs[0].start.1));
    for a in arcs {
        s.push_str(&format!("Feed X {} Y {} Z 0 F 2000\n", a.start.0, a.start.1));
        s.push_str(&format!(
            "Arc {} X {} Y {} Z 0 F 2000 I {} J {}\n",
            dir(a),
            a.end.0,
            a.end.1,
            a.centre.0,
            a.centre.1
        ));
    }
    s.push_str("ENDSECTION\n");
    s
}

const N: usize = 1500;

/// Posts the witnesses and gives a failure text when a written arc's two
/// radii differ by more than `tol` (program units), when the post warns,
/// or when most witnesses did not post as arc blocks.
fn check(stem: &str, machine: &Value, stream: &str, unit: &str, lathe: bool, tol: f64) -> Option<String> {
    let (program, warnings) = post(stem, machine, stream, unit);
    let found = arcs(&program, lathe);
    if !warnings.is_empty() {
        return Some(format!("{stem} {unit}: the post warns: {warnings:?}"));
    }
    if found.len() < N * 9 / 10 {
        return Some(format!("{stem} {unit}: only {} of {N} witnesses are arc blocks", found.len()));
    }
    // A zero written radius is no arc, whatever the gap (PR #4850 review).
    if let Some(a) = found.iter().find(|a| a.r_start <= 1e-7 || a.r_end <= 1e-7) {
        return Some(format!("{stem} {unit}: a zero written radius in `{}`", a.line));
    }
    let (gap, line) = worst_gap(&found);
    (gap > tol + 1e-9).then(|| {
        format!("{stem} {unit}: the written radii differ by {gap:.6} (limit {tol:.6}) in `{line}`, start {:?}", found.iter().find(|a| a.line == line).map(|a| a.start))
    })
}

/// #4517: PathPilot and LinuxCNC refuse a centre-format arc whose two
/// radii differ by more than 0.002 mm (G21) or 0.0002 in (G20).
#[test]
fn tormach_and_linuxcnc_arc_radii_agree_within_the_control_tolerance() {
    let mill = json!({"name": "ARC MILL", "spindleMax": 12000, "safeRetractZ": 0});
    let stream = mill_stream(&witnesses(4517, N, 10.0, 5.0));
    let mut failures = Vec::new();
    for stem in ["tormach", "linuxcnc"] {
        for (unit, tol) in [("mm", 0.002), ("inch", 0.0002)] {
            failures.extend(check(stem, &mill, &stream, unit, false, tol));
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

/// #4517: the same limit on the lathe post's G18 arcs (I a radius under a
/// diameter X).
#[test]
fn tormach_lathe_arc_radii_agree_within_the_control_tolerance() {
    let lathe = json!({"name": "ARC LATHE", "spindleMax": 4000});
    let stream = lathe_stream(&witnesses(4518, N, -8.0, 14.0));
    let mut failures = Vec::new();
    for (unit, tol) in [("mm", 0.002), ("inch", 0.0002)] {
        failures.extend(check("tormach-lathe", &lathe, &stream, unit, true, tol));
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

/// #4353: the wire ISO control stops above 0.002 mm, in each unit.
#[test]
fn wire_iso_arc_radii_agree_within_2_um_in_mm_and_inch() {
    let wire: Value = serde_json::from_str(&read("crates/app/tests/edm/wire-iso-fixture.mch")).expect("fixture json");
    let stream = wire_stream(&witnesses(4353, N, 10.0, 5.0));
    let mut failures = Vec::new();
    for (unit, tol) in [("mm", 0.002), ("inch", 0.002 / 25.4)] {
        failures.extend(check("wire-iso", &wire, &stream, unit, false, tol));
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

/// #4353: inch output has 5 decimals, as the control's inch input permits.
#[test]
fn wire_iso_writes_inch_words_at_five_decimals() {
    let wire: Value = serde_json::from_str(&read("crates/app/tests/edm/wire-iso-fixture.mch")).expect("fixture json");
    let arc = Arc { start: (10333, 5000), end: (10000, 5333), centre: (10000, 5000), ccw: true };
    let (program, warnings) = post("wire-iso", &wire, &wire_stream(&[arc]), "inch");
    assert!(warnings.is_empty(), "{warnings:?}");
    // 10.333 mm is 0.406811 in, 5.333 mm is 0.209961 in, 0.333 mm is 0.013110 in.
    assert!(program.lines().any(|l| l.contains("G3 X0.3937 Y0.20996 I-0.01311 J0.")), "{program}");
}

/// The rule itself (`arcCentreFit`, the prelude): the increments are
/// taken from the written start; a centre that leaves the two written
/// radii apart moves by whole output steps until they agree; an arc that
/// no near centre closes is not ok.
#[test]
fn arc_centre_fit_reads_the_written_start_and_closes_the_radii() {
    let cps = r#"
        function w(k, v) { return k + v.toFixed(3); }
        function f(d) { return d.toFixed(3); }
        function fit(s, e, c) {
          var r = arcCentreFit({ plane: "XY", ccw: true, rotary: false,
            start: { X: s[0], Y: s[1], Z: 0 }, end: { X: e[0], Y: e[1], Z: 0 },
            center: { X: c[0], Y: c[1], Z: 0 } },
            { word: w, fmt: f, rel: function (k, v) { return v; }, unit: 1, step: 0.001, tol: 0.002 });
          return r === null ? "none" : (r.ok ? "ok" : "apart") + " I" + r.text.X + " J" + r.text.Y;
        }
        function onOpen() {
          // The start X1.0004 is written X1.000. The centre X0.0007 is 0.9993 from
          // it: I-0.999. The increment from the unrounded start is I-1.000.
          writeln("written-start " + fit([1.0004, 0], [0.0007, 1], [0.0007, 0]));
          // The stream's centre leaves the written radii 2.4 um apart: one step closes them.
          writeln("moved " + fit([1, 0], [0, 1.0024], [0, 0]));
          // No centre within two steps closes radii that the stream states 94 um apart.
          writeln("apart " + fit([1, 0], [0.9, 0.1], [0, 0]));
          writeln("no-centre " + fit([1, 0], [0, 1], [NaN, 0]));
          // The centre is 0.4 um from the start on each axis: the increments round
          // to I0 J0. A zero start radius is no arc, though the gap (1.4 um) is
          // inside the limit. The centre moves one step (PR #4850 review).
          writeln("zero-start " + fit([1, 0], [1.001, 0.001], [1.0004, 0.0004]));
        }
    "#;
    let out = engine::run(cps, &Value::Null, "").expect("the rule script runs");
    assert_eq!(
        out.program,
        "written-start ok I-0.999 J0.000\nmoved ok I-1.000 J0.001\napart apart I-0.998 J-0.002\nno-centre none\nzero-start ok I0.001 J0.000\n"
    );
}

/// PR #4850 review: in G20, a major arc smaller than one output step put
/// its centre words at `I0 J0`. That is a zero start radius with a gap
/// inside the limit. Each written radius of the block must be above zero.
#[test]
fn a_sub_step_inch_arc_never_writes_a_zero_radius() {
    let mill = json!({"name": "ARC MILL", "spindleMax": 12000, "safeRetractZ": 0});
    let tiny = [Arc { start: (10000, 5000), end: (10002, 5005), centre: (10001, 5002), ccw: true }];
    for stem in ["tormach", "linuxcnc"] {
        let (program, warnings) = post(stem, &mill, &mill_stream(&tiny), "inch");
        assert!(warnings.is_empty(), "{stem}: {warnings:?}\n{program}");
        let found = arcs(&program, false);
        assert_eq!(found.len(), 1, "{stem}: one arc block:\n{program}");
        let a = &found[0];
        assert!(a.r_start > 1e-7 && a.r_end > 1e-7, "{stem}: a zero radius in `{}`", a.line);
        assert!((a.r_start - a.r_end).abs() <= 0.0002 + 1e-9, "{stem}: radii apart in `{}`", a.line);
    }
}

/// An arc that the stream states with radii 50 um apart: no near centre
/// closes it. Each post refuses it by name and writes no arc block.
#[test]
fn an_arc_whose_written_radii_stay_apart_is_refused_by_name() {
    let mill = json!({"name": "ARC MILL", "spindleMax": 12000, "safeRetractZ": 0});
    let lathe = json!({"name": "ARC LATHE", "spindleMax": 4000});
    let wire: Value = serde_json::from_str(&read("crates/app/tests/edm/wire-iso-fixture.mch")).expect("fixture json");
    let flat = [Arc { start: (11000, 5000), end: (10000, 5950), centre: (10000, 5000), ccw: true }];
    let turned = [Arc { start: (-7000, 14000), end: (-8000, 14950), centre: (-8000, 14000), ccw: true }];
    for (stem, machine, stream, is_lathe) in [
        ("tormach", &mill, mill_stream(&flat), false),
        ("linuxcnc", &mill, mill_stream(&flat), false),
        ("tormach-lathe", &lathe, lathe_stream(&turned), true),
        ("wire-iso", &wire, wire_stream(&flat), false),
    ] {
        for unit in ["mm", "inch"] {
            let (program, warnings) = post(stem, machine, &stream, unit);
            assert!(arcs(&program, is_lathe).is_empty(), "{stem} {unit}: an arc block:\n{program}");
            assert!(
                warnings.iter().any(|w| w.contains("start radius and end radius differ by more than")),
                "{stem} {unit}: no refusal by name: {warnings:?}\n{program}"
            );
        }
    }
}
