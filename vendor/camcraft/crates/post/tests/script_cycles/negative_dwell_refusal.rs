//! A negative cycle dwell `P` is refused when the stream is parsed (#4682).
//! Provenance: our own stream format. Gate map: `camcraft_post::post::cnc`.

use camcraft_post::post::cnc;

fn stream(p: &str) -> String {
    format!(
        "PARAM SpindleSpeed 1000\nSECTION\nTOOL 1 drill\nCYCLE DRILL X 0 Y 0 Z -10000 R 5000 ENTRY 5000 Q 0 P {p} F 200000 AT 0\n"
    )
}

#[test]
fn negative_cycle_dwell_is_refused_with_its_line() {
    let err = cnc::parse(&stream("-500")).expect_err("negative dwell must be refused");
    let msg = err.to_string();
    assert!(msg.contains("negative"), "{msg}");
    assert!(msg.contains("line 4"), "{msg}");
}

fn dwell_of(p: &str) -> f64 {
    let recs = cnc::parse(&stream(p)).expect("non-negative dwell parses");
    recs.iter()
        .find_map(|r| match r {
            cnc::Record::Cycle(c) => Some(c.dwell),
            _ => None,
        })
        .expect("a cycle record")
}

#[test]
fn zero_and_positive_cycle_dwell_still_parse() {
    assert_eq!(dwell_of("0"), 0.0);
    assert_eq!(dwell_of("500"), 0.5);
}
