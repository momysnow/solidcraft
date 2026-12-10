//! `camcraft-tools` - headless tool-catalog CLI (M13.3): lists and
//! sanity-checks the built-in catalog, and computes speeds and feeds
//! from the cutting table. Provenance: n = Vc*1000/(pi*D) and
//! vf = fz*z*n are the public machining-handbook formulas the
//! `cutting` module already states; the CLI shape is ours.

use camcraft_tools::cutting::{feed_for, rpm_for};
use camcraft_tools::tools::{catalog, ToolMaterial, WorkMaterial};
use std::process::ExitCode;

const USAGE: &str = "\
camcraft-tools - CamCraft tool catalog (headless)

USAGE:
    camcraft-tools list
    camcraft-tools speeds <work-material> <tool-material> <diameter-mm> <flutes>

COMMANDS:
    list      print the built-in catalog; exits non-zero if any tool
              fails its sanity check
    speeds    spindle speed and feed window from the cutting table

    work materials: aluminium_6061 mild_steel stainless_304
                    grey_cast_iron brass plastics_pom
                    softwood hardwood mdf plywood acrylic hdpe
                    copper
    tool materials: hss carbide

OPTIONS:
    -h, --help        print this text
    --version         print the version
";

fn main() -> ExitCode {
    log_init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        None => die("expected a command (try --help)".into()),
        Some("-h" | "--help") => {
            print!("{USAGE}");
            ExitCode::SUCCESS
        }
        Some("--version") => {
            println!("camcraft-tools {}", env!("CARGO_PKG_VERSION"));
            ExitCode::SUCCESS
        }
        Some("list") if args.len() == 1 => list(),
        Some("speeds") if args.len() == 5 => speeds(&args[1], &args[2], &args[3], &args[4]),
        Some("list" | "speeds") => die("wrong number of arguments (try --help)".into()),
        Some(other) => die(format!("unknown command {other:?} (try --help)")),
    }
}

fn die(msg: String) -> ExitCode {
    eprintln!("camcraft-tools: {msg}");
    ExitCode::FAILURE
}

fn list() -> ExitCode {
    let mut bad = 0usize;
    for (name, t) in catalog() {
        let ok = t.is_sane();
        bad += usize::from(!ok);
        println!(
            "{name:<28} {:<10} D{:<8.3} flute {:<8.3} {}",
            format!("{:?}", t.kind),
            t.diameter,
            t.flute_len,
            if ok { "ok" } else { "INSANE" }
        );
    }
    if bad > 0 {
        return die(format!("{bad} catalog tool(s) fail the sanity check"));
    }
    ExitCode::SUCCESS
}

fn format_speeds(work: &str, tool: &str, d: &str, z: &str) -> Result<String, String> {
    let Some(wm) = WorkMaterial::from_word(work) else {
        return Err(format!("unknown work material {work:?} (try --help)"));
    };
    let Some(tm) = ToolMaterial::from_word(tool) else {
        return Err(format!("unknown tool material {tool:?} (try --help)"));
    };
    let d_val = match d.parse::<f64>() {
        Ok(v) if v.is_finite() && v > 0.0 && v <= 1000.0 => v,
        _ => {
            return Err(format!(
                "{} tool diameter must be positive and finite in (0, 1000] mm, got {d:?}",
                tm.label()
            ));
        }
    };
    let z = match z.parse::<u32>() {
        Ok(v) if (1..=64).contains(&v) => v,
        _ => return Err(format!("flutes must be an integer in 1..=64, got {z:?}")),
    };
    let w = wm.window(tm);
    let s = wm.chip_scale(d_val);
    let (fz0, fz1) = (w.fz10.0 * s, w.fz10.1 * s);
    let (n0, n1) = (rpm_for(w.vc.0, d_val), rpm_for(w.vc.1, d_val));
    let (f0, f1) = (feed_for(fz0, z, n0), feed_for(fz1, z, n1));
    if !(n0.is_finite() && n1.is_finite() && f0.is_finite() && f1.is_finite()) {
        return Err(format!(
            "{} tool diameter {d:?} mm gives a non-finite spindle speed or feed",
            tm.label()
        ));
    }
    Ok(format!(
        "material: {} / {}\nvc: {:.0}..{:.0} m/min\nfz: {fz0:.4}..{fz1:.4} mm/tooth\nrpm: {n0:.0}..{n1:.0}\nfeed: {f0:.0}..{f1:.0} mm/min\n",
        wm.word(),
        tm.label(),
        w.vc.0,
        w.vc.1
    ))
}

fn speeds(work: &str, tool: &str, d: &str, z: &str) -> ExitCode {
    match format_speeds(work, tool, d, z) {
        Ok(out) => {
            print!("{out}");
            ExitCode::SUCCESS
        }
        Err(msg) => die(msg),
    }
}

/// #163: the library's diagnostics are `tracing` events; print them on
/// stderr, filtered by `CAMCRAFT_LOG`, else `RUST_LOG`, else `info` - the
/// app binaries' rule. A second init is a no-op, never a panic.
fn log_init() {
    let filter = tracing_subscriber::EnvFilter::try_from_env("CAMCRAFT_LOG")
        .or_else(|_| tracing_subscriber::EnvFilter::try_from_default_env())
        .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info"));
    let _ = tracing_subscriber::fmt().with_env_filter(filter).with_writer(std::io::stderr).try_init();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn speeds_refuses_non_positive_or_non_finite_diameter() {
        for (tool, label) in [("hss", "HSS"), ("carbide", "Carbide")] {
            for bad in ["0", "-0", "-4", "NaN", "inf", "-inf", "1e-320"] {
                let err = format_speeds("brass", tool, bad, "3")
                    .expect_err("non-positive or non-finite diameter must be refused");
                assert!(err.contains(label), "{tool}/{bad}: missing tool label: {err}");
                assert!(err.contains("diameter"), "{tool}/{bad}: missing diameter word: {err}");
                assert!(err.contains(bad), "{tool}/{bad}: missing diameter value: {err}");
            }
        }
    }

    #[test]
    fn speeds_keeps_valid_diameter_unchanged() {
        let out = format_speeds("aluminium_6061", "carbide", "10", "3").expect("valid diameter");
        assert!(out.contains("material: aluminium_6061 / Carbide\n"), "{out}");
        assert!(out.contains("rpm: 7958.."), "{out}");
    }
}
