//! The setup's trunnion mount (#3592): a setup states where the AC
//! trunnion's A pivot stands and which point G54 is set on; the stream
//! carries the effective pivot, the part offset and the work datum, and
//! the Mach4 3+2 post writes each block from that datum. Each posted feed
//! point is read back through `kinematics::forward_part` with the same
//! mount, so the script and the Rust chain agree.
//!
//! Provenance: public XYZAC table-table trunnion geometry; our own stream
//! vocabulary and fixture values. No vendor post or output consulted.
//!
//! Gate map (M4.4): covers camcraft_post::post::trunnion_mount,
//! camcraft_post::post::engine, assets/posts/mach4.cps, post::kinematics.

use crate::ac_trunnion_support::{trunnion_mch_json, TrunnionSpec};
use camcraft_post::kinematics::{forward_part, AcTrunnionConfig, MachinePose, RotaryAxisConfig, RotarySignConvention};
use camcraft_post::machine::{parse_mch, Machine};
use camcraft_post::post::trunnion_mount::{self, mount_of, Mount, WorkDatum};
use camcraft_post::post::{cnc, engine, machine};
use serde_json::Value;
use std::path::Path;

const MACHINE_PIVOT: [f64; 3] = [120.0, -40.0, -150.0];
const SETUP_PIVOT: [f64; 3] = [310.0, 75.0, -162.5];
const OFFSET: [f64; 3] = [0.0, 12.5, 28.0];

const HEAD: &str = "\
PARAM WorkOffset G54
PARAM ClearancePlane 50
PARAM RetractPlane 10
PARAM OriginX 0
PARAM OriginY 0
PARAM OriginZ 0
TOOL 2 \"8MM BALL\"
PARAM SpindleSpeed 9000
";
const UPRIGHT: &str = "\
PARAM OperationName Top
SECTION Top
Rapid X 10000 Y 5000 Z 15000
Feed X 10000 Y 5000 Z 0 F 400000
Feed X 20000 Y 5000 Z 0 F 400000
ENDSECTION
";
const TILTED: &str = "\
PARAM OperationName Side
PARAM ClearancePlane 50
PARAM RetractPlane 10
SECTION Side
Rapid X 0 Y 20000 Z 30000 A -45000 B 0 C 0
Feed X 10000 Y 20000 Z 25000 F 500000 A -45000 B 0 C 0
Feed X 20000 Y 20000 Z 25000 F 500000 A -45000 B 0 C 0
ENDSECTION
";

fn mach4() -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/posts/mach4.cps");
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

/// The trunnion as parsed; `with_pivot: false` drops the file's A.pivot.
fn trunnion(with_pivot: bool) -> Machine {
    let spec = TrunnionSpec {
        unit: "mm",
        rtcp: Some(false),
        sign_conv: "table_rh",
        a_zero: 0.0,
        c_zero: 0.0,
        c_rollover: false,
        pivot: MACHINE_PIVOT,
        offset: OFFSET,
    };
    let mut v: Value = serde_json::from_str(&trunnion_mch_json(&spec)).expect("fixture json");
    if !with_pivot {
        v["kinematics"]["default"]["parts"][0]["parts"][0].as_object_mut().expect("the A part").remove("pivot");
    }
    parse_mch(&v.to_string()).expect("trunnion parses")
}

/// One operation's text, with the mount's PARAMs ahead of its section.
fn op(text: &str, mount: Option<&Mount>) -> String {
    let mut records = cnc::parse(text).expect("fixture stream parses");
    if let Some(m) = mount {
        trunnion_mount::insert(&mut records, m);
    }
    cnc::serialize(&records)
}

fn program(mount: Option<&Mount>) -> String {
    format!("{HEAD}{}{}", op(UPRIGHT, mount), op(TILTED, mount))
}

fn word(line: &str, letter: char) -> Option<f64> {
    line.split('(').next().unwrap_or("").split_whitespace().find_map(|t| t.strip_prefix(letter)?.parse().ok())
}

/// Each G01 point of the program as (xyz, A, C), words modal.
fn feed_points(program: &str) -> Vec<([f64; 3], f64, f64)> {
    let (mut xyz, mut a, mut c) = ([0.0; 3], 0.0, 0.0);
    let mut out = Vec::new();
    for line in program.lines() {
        a = word(line, 'A').unwrap_or(a);
        c = word(line, 'C').unwrap_or(c);
        for (i, l) in ['X', 'Y', 'Z'].into_iter().enumerate() {
            xyz[i] = word(line, l).unwrap_or(xyz[i]);
        }
        if line.starts_with("G01 ") {
            out.push((xyz, a, c));
        }
    }
    out
}

fn chain(m: &Mount) -> AcTrunnionConfig {
    AcTrunnionConfig {
        a: RotaryAxisConfig { travel: Some((-110.0, 30.0)), ..AcTrunnionConfig::default().a },
        c: RotaryAxisConfig { travel: Some((-720.0, 720.0)), ..AcTrunnionConfig::default().c },
        a_pivot: m.a_pivot,
        c_offset: OFFSET,
        wcs_offset: m.wcs_offset,
        work_datum: m.work_datum,
        sign: RotarySignConvention::TableRightHand,
        ..AcTrunnionConfig::default()
    }
}

const TIPS: [[f64; 3]; 4] = [[10.0, 5.0, 0.0], [20.0, 5.0, 0.0], [10.0, 20.0, 25.0], [20.0, 20.0, 25.0]];

#[test]
fn each_work_datum_mode_posts_blocks_the_kinematic_chain_reads_back() {
    let cps = mach4();
    let m = trunnion(true);
    let mch = machine::mirror(&m);
    let plain = engine::run(&cps, &mch, &program(None)).expect("the plain program posts");
    assert!(plain.warnings.is_empty(), "{:?}", plain.warnings);
    let explicit = [25.0, -310.0, -400.0];
    for mode in [WorkDatum::CPlatter, WorkDatum::APivot, WorkDatum::PartWcs, WorkDatum::Machine(explicit)] {
        let mount = mount_of(&m, Some(SETUP_PIVOT), mode, [0.0; 3]).expect("the mount resolves");
        assert_eq!(mount.a_pivot, SETUP_PIVOT, "{mode:?}: the setup's pivot wins over the machine file's");
        let out = engine::run(&cps, &mch, &program(Some(&mount))).unwrap_or_else(|e| panic!("{mode:?}: {e}"));
        assert!(out.warnings.is_empty(), "{mode:?}: {:?}", out.warnings);
        let points = feed_points(&out.program);
        assert_eq!(points.len(), TIPS.len(), "{mode:?}:\n{}", out.program);
        let cfg = chain(&mount);
        for (i, ((xyz, a, c), want)) in points.iter().zip(TIPS).enumerate() {
            let part = forward_part(&cfg, MachinePose { xyz: *xyz, a_deg: *a, c_deg: *c }).expect("forward_part");
            let off = (0..3).map(|k| (part.tip[k] - want[k]).abs()).fold(0.0, f64::max);
            assert!(off <= 2e-3, "{mode:?} point {i}: block {xyz:?} A{a} C{c} reads back {:?}, wanted {want:?}", part.tip);
        }
        match mode {
            // G54 on the C platter centre (or the part WCS on it): the
            // program a setup that states no mount posts, block for block.
            WorkDatum::CPlatter | WorkDatum::PartWcs => assert_eq!(out.program, plain.program, "{mode:?}"),
            // G54 elsewhere: every block moves, the upright ones too.
            _ => {
                assert_ne!(out.program, plain.program, "{mode:?}");
                let shift: Vec<f64> = (0..3).map(|k| SETUP_PIVOT[k] + OFFSET[k] - mount.work_datum[k]).collect();
                for k in 0..3 {
                    assert!((points[0].0[k] - (TIPS[0][k] + shift[k])).abs() <= 1e-3, "{mode:?} upright axis {k}: {points:?}");
                }
            }
        }
    }
}

#[test]
fn a_moved_trunnion_moves_the_blocks_of_a_datum_fixed_on_the_table() {
    // G54 stays where it was set on the table; the trunnion is bolted
    // 190 mm further along X. Each block moves by that much.
    let cps = mach4();
    let m = trunnion(true);
    let mch = machine::mirror(&m);
    let datum = WorkDatum::Machine([100.0, 0.0, -100.0]);
    let post = |pivot: Option<[f64; 3]>| {
        let mount = mount_of(&m, pivot, datum, [0.0; 3]).expect("resolves");
        let out = engine::run(&cps, &mch, &program(Some(&mount))).expect("posts");
        assert!(out.warnings.is_empty(), "{:?}", out.warnings);
        feed_points(&out.program)
    };
    let (file, moved) = (post(None), post(Some(SETUP_PIVOT)));
    assert_eq!(file.len(), moved.len());
    for (f, s) in file.iter().zip(&moved) {
        for k in 0..3 {
            let d = s.0[k] - f.0[k];
            assert!((d - (SETUP_PIVOT[k] - MACHINE_PIVOT[k])).abs() <= 2e-3, "axis {k}: {f:?} -> {s:?}");
        }
    }
}

#[test]
fn one_stated_param_keeps_the_defaults_of_the_others() {
    // The stream's text form, the work datum alone (#3590's vocabulary):
    // the machine file's pivot, a zero part offset.
    let cps = mach4();
    let m = trunnion(true);
    let mch = machine::mirror(&m);
    let datum = [100.0, 0.0, -100.0];
    let alone = "PARAM TrunnionWorkDatum 100 0 -100\n";
    let text = format!("{HEAD}{alone}{UPRIGHT}{alone}{TILTED}");
    let out = engine::run(&cps, &mch, &text).expect("posts");
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let full = mount_of(&m, None, WorkDatum::Machine(datum), [0.0; 3]).expect("resolves");
    let want = engine::run(&cps, &mch, &program(Some(&full))).expect("posts");
    assert_eq!(out.program, want.program);
    assert_ne!(out.program, engine::run(&cps, &mch, &program(None)).expect("posts").program);
    // A value that is not three finite numbers is refused by name.
    let bad = format!("{HEAD}PARAM TrunnionAPivot 1 2\n{UPRIGHT}");
    let refused = match engine::run(&cps, &mch, &bad) {
        Ok(out) => out.warnings.join("; "),
        Err(e) => e.to_string(),
    };
    assert!(refused.contains("TrunnionAPivot") && refused.contains("three finite numbers"), "{refused}");
}

#[test]
fn no_pivot_in_the_setup_or_the_machine_file_is_refused_by_name() {
    let cps = mach4();
    let bare = trunnion(false);
    let why = mount_of(&bare, None, WorkDatum::CPlatter, [0.0; 3]).expect_err("no pivot anywhere");
    assert!(why.contains("neither the setup nor machine") && why.contains("A pivot"), "{why}");
    let mch = machine::mirror(&bare);
    // The stream of a setup that states none: the script refuses the tilt.
    let out = engine::run(&cps, &mch, &program(None)).expect("runs");
    assert!(
        out.warnings.iter().any(|w| w.contains("missing trunnion A.pivot") && w.contains("neither the setup nor the machine file")),
        "{:?}",
        out.warnings
    );
    // The setup states it: the same machine file posts.
    let mount = mount_of(&bare, Some(SETUP_PIVOT), WorkDatum::APivot, [0.0; 3]).expect("the setup's pivot serves");
    let out = engine::run(&cps, &mch, &program(Some(&mount))).expect("posts");
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert_eq!(feed_points(&out.program).len(), TIPS.len());

    // The engine's own law, for each script: a section that states a
    // tilted mode on this machine is refused by name with no pivot.
    let moded = |mount: Option<&Mount>| {
        let tilted = TILTED.replace("SECTION Side", "PARAM SectionMode 3+2 indexed\nSECTION Side");
        format!("{HEAD}{}{}", op(UPRIGHT, mount), op(&tilted, mount))
    };
    let fanuc = std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/posts/fanuc.cps")).expect("fanuc");
    for script in [&cps, &fanuc] {
        let refused = match engine::run(script, &mch, &moded(None)) {
            Ok(out) => out.warnings.join("; "),
            Err(e) => e.to_string(),
        };
        assert!(
            refused.contains("operation Side") && refused.contains("needs the trunnion A pivot") && refused.contains("neither the setup"),
            "{refused}"
        );
    }
    let out = engine::run(&cps, &mch, &moded(Some(&mount))).expect("posts");
    assert!(out.warnings.is_empty(), "the setup's pivot serves: {:?}", out.warnings);
    // A machine file that states the pivot is not judged.
    let with = machine::mirror(&trunnion(true));
    let out = engine::run(&cps, &with, &moded(None)).expect("posts");
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
}

#[test]
fn a_mount_that_is_not_finite_or_not_on_a_trunnion_is_refused_by_name() {
    let m = trunnion(true);
    for bad in [[f64::NAN, 0.0, 0.0], [0.0, f64::INFINITY, 0.0], [0.0, 0.0, 1.0e9]] {
        let why = mount_of(&m, Some(bad), WorkDatum::CPlatter, [0.0; 3]).expect_err("bad pivot");
        assert!(why.contains("trunnion A pivot") && why.contains("finite"), "{why}");
        let why = mount_of(&m, None, WorkDatum::Machine(bad), [0.0; 3]).expect_err("bad datum");
        assert!(why.contains("stated work datum"), "{why}");
    }
    let vmc_text = std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/machines/3axis-vmc.mch")).expect("vmc");
    let vmc = parse_mch(&vmc_text).expect("vmc parses");
    let why = mount_of(&vmc, Some(SETUP_PIVOT), WorkDatum::CPlatter, [0.0; 3]).expect_err("no trunnion");
    assert!(why.contains("is no AC trunnion"), "{why}");
}

#[test]
fn a_script_that_does_not_read_the_mount_refuses_the_stream() {
    let m = trunnion(true);
    let mch = machine::mirror(&m);
    let mount = mount_of(&m, Some(SETUP_PIVOT), WorkDatum::APivot, [0.0; 3]).expect("resolves");
    let deaf: String = mach4().lines().filter(|l| !l.starts_with("trunnionDatum")).collect::<Vec<_>>().join("\n");
    let out = engine::run(&deaf, &mch, &program(Some(&mount))).expect("runs");
    assert!(out.warnings.iter().any(|w| w.contains("trunnionDatum = true")), "{:?}", out.warnings);
    // The shipped RTCP post reads no mount either.
    let fanuc = std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/posts/fanuc.cps")).expect("fanuc");
    let refused = match engine::run(&fanuc, &mch, &program(Some(&mount))) {
        Ok(out) => out.warnings.join("; "),
        Err(e) => e.to_string(),
    };
    assert!(refused.contains("trunnionDatum = true"), "{refused}");
}

#[test]
fn a_probe_under_a_shifted_work_datum_is_refused_by_name() {
    let cps = mach4();
    let m = trunnion(true);
    let mch = machine::mirror(&m);
    let probe = "\
PARAM OperationName ProbeZ
PARAM ToolKind Touch Probe
SECTION ProbeZ
GUARD 0 0 10000 F 1200000
TOUCH 0 0 -5000 EXPECT 0 0 0 F 100000 M 0
RETREAT 0 0 5000 EXPECT 0 0 5000 F 1200000
ENDSECTION
";
    let head = HEAD.replace("PARAM SpindleSpeed 9000", "PARAM SpindleSpeed 0");
    let run = |mode| {
        let mount = mount_of(&m, Some(SETUP_PIVOT), mode, [0.0; 3]).expect("resolves");
        engine::run(&cps, &mch, &format!("{head}{}", op(probe, Some(&mount)))).expect("runs")
    };
    let shifted = run(WorkDatum::APivot);
    assert!(shifted.warnings.iter().any(|w| w.contains("probing with the setup's work datum off the part WCS")), "{:?}", shifted.warnings);
    assert!(!shifted.program.contains("G31"), "no probe block under the refusal:\n{}", shifted.program);
    let on_wcs = run(WorkDatum::CPlatter);
    assert!(on_wcs.warnings.is_empty(), "{:?}", on_wcs.warnings);
    assert!(on_wcs.program.contains("G31"), "{}", on_wcs.program);
}
