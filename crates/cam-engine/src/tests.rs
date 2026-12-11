use super::*;
use cad_values::Loop2;
use solidcraft_machining::gcode::{CodeTable, parse};
use solidcraft_machining::toolpath::Severity;

/// A 100 × 60 plate with its corner at the origin.
fn plate() -> Vec<Region2> {
    let pts = [Vec2::new(0.0, 0.0), Vec2::new(100.0, 0.0), Vec2::new(100.0, 60.0), Vec2::new(0.0, 60.0)];
    vec![Region2 { outer: Loop2::polygon(&pts), holes: Vec::new() }]
}

/// A Ø6 flat end mill.
fn mill() -> ToolShape {
    ToolShape { diameter: 6.0, flute_length: 20.0, ball: false, shank_diameter: None, stick_out: None }
}

/// Top 0, through to −10 in 5 mm steps.
fn cut() -> Cut {
    Cut { heights: Heights { clearance: 15.0, retract: 5.0, top: 0.0, bottom: -10.0 }, feeds: Feeds { cut: 600.0, plunge: 200.0 }, stepdown: 5.0 }
}

/// The bounds of the cutting points: [xmin, xmax, ymin, ymax, zmin].
fn cut_bounds(path: &Toolpath) -> [f64; 5] {
    let mut b = [f64::MAX, f64::MIN, f64::MAX, f64::MIN, f64::MAX];
    for (p, kind) in path.points(0.01) {
        if kind != MoveKind::Rapid && p[2] < cut().heights.top - 1e-6 {
            b = [b[0].min(p[0]), b[1].max(p[0]), b[2].min(p[1]), b[3].max(p[1]), b[4].min(p[2])];
        }
    }
    b
}

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

#[test]
fn an_outside_contour_runs_a_radius_off_the_plate_down_to_the_bottom() {
    let p = ContourParams { side: Side::Outside, climb: true, stock_to_leave: 0.0, tolerance: 0.01 };
    let path = contour(&plate(), &mill(), &p, &cut()).expect("contour");
    // The tool centre stays 3 mm (its radius) outside every edge; the deepest pass is at the bottom.
    let [x0, x1, y0, y1, z] = cut_bounds(&path);
    assert!(near(x0, -3.0, 0.02) && near(x1, 103.0, 0.02) && near(y0, -3.0, 0.02) && near(y1, 63.0, 0.02), "{x0} {x1} {y0} {y1}");
    assert!(near(z, -10.0, 1e-6), "{z}");
}

#[test]
fn a_pocket_and_an_adaptive_clear_inside_the_plate() {
    let p = PocketParams { stepover: 2.5, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp: false };
    for (name, path) in [("pocket", pocket(&plate(), &mill(), &p, &cut())), ("adaptive", adaptive(&plate(), &mill(), &p, &cut()))] {
        let path = path.unwrap_or_else(|e| panic!("{name}: {e}"));
        // Every cut stays a radius inside the walls.
        let [x0, x1, y0, y1, z] = cut_bounds(&path);
        assert!(x0 >= 3.0 - 0.02 && x1 <= 97.0 + 0.02 && y0 >= 3.0 - 0.02 && y1 <= 57.0 + 0.02, "{name}: {x0} {x1} {y0} {y1}");
        assert!(near(z, -10.0, 1e-6), "{name}: {z}");
    }
}

#[test]
fn bad_input_is_refused_by_name() {
    let p = ContourParams { side: Side::Outside, climb: true, stock_to_leave: 0.0, tolerance: 0.01 };
    let mut upside_down = cut();
    upside_down.heights.bottom = 5.0;
    assert!(contour(&plate(), &mill(), &p, &upside_down).is_err_and(|e| e.contains("not in order")));
    let mut flat = cut();
    flat.stepdown = 0.0;
    assert!(contour(&plate(), &mill(), &p, &flat).is_err_and(|e| e.contains("stepdown")));
    let nan = ToolShape { diameter: f64::NAN, ..mill() };
    assert!(contour(&plate(), &nan, &p, &cut()).is_err());
    assert!(contour(&[], &mill(), &p, &cut()).is_err());
    let coarse = ContourParams { tolerance: 5.0, ..p };
    assert!(contour(&plate(), &mill(), &coarse, &cut()).is_err_and(|e| e.contains("tolerance")));
    let wide = PocketParams { stepover: 7.0, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp: false };
    assert!(pocket(&plate(), &mill(), &wide, &cut()).is_err_and(|e| e.contains("stepover")));
}

#[test]
fn a_blocking_finding_holds_the_post() {
    let p = ContourParams { side: Side::Outside, climb: true, stock_to_leave: 0.0, tolerance: 0.01 };
    let mut path = contour(&plate(), &mill(), &p, &cut()).expect("contour");
    assert!(path.blocking.is_empty(), "{:?}", path.blocking);
    path.blocking.push("a gouge".into());
    let section = Section {
        name: "Outside",
        tool_number: 1,
        tool_diameter: 6.0,
        tool_kind: "flat end mill",
        spindle_rpm: 8000.0,
        coolant: false,
        path: &path,
        cut: cut(),
    };
    assert!(post("linuxcnc", "Setup1", 1, &[section]).is_err_and(|e| e.contains("cannot be posted")));
    path.blocking.clear();
    for rpm in [-6000.0, f64::NAN, 0.0] {
        let section = Section {
            name: "Outside",
            tool_number: 1,
            tool_diameter: 6.0,
            tool_kind: "flat end mill",
            spindle_rpm: rpm,
            coolant: false,
            path: &path,
            cut: cut(),
        };
        assert!(post("linuxcnc", "Setup1", 1, &[section]).is_err_and(|e| e.contains("spindle speed")), "{rpm}");
    }
}

#[test]
fn every_post_reads_back_in_the_simulator_with_one_section_per_operation() {
    let p = ContourParams { side: Side::Outside, climb: true, stock_to_leave: 0.0, tolerance: 0.01 };
    let path = contour(&plate(), &mill(), &p, &cut()).expect("contour");
    let section = |name| Section {
        name,
        tool_number: 1,
        tool_diameter: 6.0,
        tool_kind: "flat end mill",
        spindle_rpm: 8000.0,
        coolant: true,
        path: &path,
        cut: cut(),
    };
    for post_name in POSTS {
        let posted = post(post_name, "Setup1", 1, &[section("Outside"), section("Again")]).unwrap_or_else(|e| panic!("{post_name}: {e}"));
        let program = parse(&posted.text, &CodeTable::default());
        let errors: Vec<_> = program.diags.iter().filter(|d| d.severity == Severity::Error).collect();
        assert!(errors.is_empty(), "{post_name}: {errors:?}");
        // The simulator sees the same cut as the path: the deepest tip is the bottom.
        let low = program.moves.iter().map(|m| m.tip[2]).fold(f64::MAX, f64::min);
        assert!(near(low, -10.0, 1e-3), "{post_name}: lowest tip {low}");
        let marks: Vec<_> = posted.text.lines().filter(|l| l.contains(": T1 D6")).collect();
        assert_eq!(marks, ["(Outside: T1 D6)", "(Again: T1 D6)"], "{post_name}");
    }
}

#[test]
fn a_name_cannot_write_code_into_the_program() {
    let p = ContourParams { side: Side::Outside, climb: true, stock_to_leave: 0.0, tolerance: 0.01 };
    let path = contour(&plate(), &mill(), &p, &cut()).expect("contour");
    let evil = "Op)\nG0 Z-50\n(";
    let s = Section {
        name: evil,
        tool_number: 1,
        tool_diameter: 6.0,
        tool_kind: "flat end mill",
        spindle_rpm: 8000.0,
        coolant: false,
        path: &path,
        cut: cut(),
    };
    let posted = post("linuxcnc", "Set;up%", 1, &[s]).expect("post");
    assert!(!posted.text.lines().any(|l| l.trim() == "G0 Z-50"), "{}", posted.text);
    assert!(posted.text.contains("(Op__G0 Z-50__: T1 D6)"), "{}", posted.text);
}

#[test]
fn an_unknown_post_is_refused_and_rs274_is_linuxcnc() {
    assert!(is_post("rs274") && is_post("LinuxCNC") && !is_post("nope"));
    assert!(post("nope", "Setup1", 1, &[]).is_err_and(|e| e.contains("unknown post")));
}
