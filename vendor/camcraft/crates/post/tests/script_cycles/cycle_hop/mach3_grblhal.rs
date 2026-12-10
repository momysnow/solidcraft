//! #4692: Mach3 and grblHAL cycle clearance and per-hole feed.
//! Provenance: the recorded `drill_retract` stream and the #994 hop law.

use super::{drill_retract, post_in_units};

const POSTS: [&str; 2] = ["mach3.cps", "grblhal.cps"];

#[test]
fn inch_peck_posts_the_hop_before_the_traverse_and_descent() {
    let stream = drill_retract();
    let expected = [
        "G99",
        "G73 X0.3937 Y0.3937 Z-0.7874 R0.0394 Q0.1575 F2.36",
        "G80",
        "G0 X0.3937 Y0.3937 Z0.1181",
        "G0 X1.1811 Y0.3937 Z0.1181",
        "G0 X1.1811 Y0.3937 Z0.0394",
        "G99",
        "G73 X1.1811 Y0.3937 Z-0.5906 R0.0394 Q0.1575 F2.36",
        "G80",
        "G0 X1.1811 Y0.3937 Z0.1181",
        "G0 X1.1811 Y0.3937 Z0.3937",
    ];
    for script in POSTS {
        let program = post_in_units(script, &stream, "inch_peck", "inch").unwrap();
        let lines: Vec<_> = program.lines().collect();
        assert!(
            lines.iter().any(|line| line.starts_with("G20 ")),
            "{script}:\n{program}"
        );
        assert!(
            lines
                .windows(expected.len())
                .any(|lines| lines == expected.as_slice()),
            "{script}:\n{program}"
        );
    }
}

#[test]
fn feed_change_reopens_a_cycle_at_the_same_hole() {
    let recorded = drill_retract();
    let (prefix, _) = recorded.split_once("CYCLE PECK").unwrap();
    let stream = format!(
        "{prefix}CYCLE DRILL X 10000 Y 10000 Z -5000 R 1000 P 0 F 60000 AT 1\n\
         CYCLE DRILL X 10000 Y 10000 Z -5000 R 1000 P 0 F 90000 AT 1\n\
         Rapid X 10000 Y 10000 Z 10000\nENDSECTION\n"
    );
    for script in POSTS {
        let program = super::post(script, &stream, "feed_change").unwrap();
        assert!(
            program.contains("G81 X10 Y10 Z-5 R1 F60\nG80\nG99\nG81 X10 Y10 Z-5 R1 F90\n"),
            "{script}:\n{program}"
        );
    }
}
