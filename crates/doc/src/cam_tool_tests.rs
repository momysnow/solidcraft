use super::*;

fn close(got: f64, want: f64, tol: f64) {
    assert!((got - want).abs() <= tol, "got {got}, want {want} ± {tol}");
}

#[test]
fn carbide_end_mill_stiffness_matches_the_stock_integrity_example() {
    // 10 mm carbide, 30 mm stick-out, 8 mm core: k ≈ 13.4 N/µm (#1621).
    let k = cantilever_stiffness_n_per_um(600.0, 8.0, 30.0);
    close(k, 13.4, 0.1);
    let mut tool = Tool::new(1, ToolKind::FlatEndmill, 10.0, 20.0);
    tool.material = Some("carbide".into());
    tool.stick_out = Some(30.0);
    tool.shaft_diameter = Some(8.0);
    close(tool.stiffness_n_per_um(), 13.4, 0.1);
}

#[test]
fn aluminium_wall_stiffness_matches_the_stock_integrity_example() {
    // 30 mm high, 4 mm thick, 100 mm long, 6061: k ≈ 4.1 N/µm. Halving thickness cubes the drop.
    close(wall_stiffness_n_per_um(69.0, 4.0, 30.0, 100.0), 4.1, 0.15);
    close(wall_stiffness_n_per_um(69.0, 2.0, 30.0, 100.0), 0.51, 0.05);
}

#[test]
fn tooth_passing_frequency_is_rpm_times_flutes_over_sixty() {
    close(tooth_passing_hz(12_000.0, 4), 800.0, 1e-9);
    assert_eq!(tooth_passing_hz(0.0, 4), 0.0);
}

#[test]
fn base_tools_are_valid_with_unique_numbers_and_round_trip() {
    let tools = base_tools();
    assert_eq!(tools.len(), 28);
    let mut numbers: Vec<u32> = tools.iter().map(|t| t.number).collect();
    numbers.dedup();
    assert_eq!(numbers.len(), tools.len());
    for t in &tools {
        t.validate().unwrap();
        let back: Tool = serde_json::from_value(serde_json::to_value(t).unwrap()).unwrap();
        assert_eq!(&back, t);
    }
    let mut bad = tools[0].clone();
    bad.holder = Some("nope".into());
    assert!(bad.validate().is_err());
    bad.holder = None;
    bad.presets[0].feed = f64::NAN;
    assert!(bad.validate().is_err());
}
