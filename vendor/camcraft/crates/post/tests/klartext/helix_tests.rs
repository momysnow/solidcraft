//! #4095: the Klartext post writes a helix (an XY arc whose Z changes) as
//! `CC` + `CP IPA.. IZ.. DR.. F..`, the polar helix of the iTNC 530 Klartext
//! manual 533 190-22 (helical interpolation). IPA is the incremental total
//! angle, with the sign of DR. IZ is the incremental height. The post
//! refuses a helix whose end point, as the control computes it from IPA,
//! differs from the path end by more than the arc tolerance (MP 7431).

use super::*;

const ARCS: &str = "Plunge X 110000 Y 25000 Z 9000 F 120000\n\
Arc CCW X 100000 Y 35000 Z 9000 F 350000 I 100000 J 25000\n\
Arc CW X 110000 Y 25000 Z 9000 F 350000 I 100000 J 25000\n";

/// The contour stream with `body` in place of its plunge and arcs.
fn with_arcs(body: &str) -> String {
    let out = STREAM.replacen(ARCS, body, 1);
    assert_ne!(out, STREAM, "the variant must change the stream");
    out
}

/// A helical entry: one full turn from Z11 to Z10 (world), then a CCW and a
/// CW quarter turn down to Z9, then the contour's own exit.
const HELIX_ENTRY: &str = "Plunge X 110000 Y 25000 Z 11000 F 120000\n\
Arc CCW X 110000 Y 25000 Z 10000 F 350000 I 100000 J 25000\n\
Arc CCW X 100000 Y 35000 Z 9500 F 350000 I 100000 J 25000\n\
Arc CW X 110000 Y 25000 Z 9000 F 350000 I 100000 J 25000\n";

/// The blocks of `nc` without their block numbers.
fn blocks(nc: &str) -> Vec<String> {
    nc.lines()
        .map(|l| match l.split_once(' ') {
            Some((n, rest)) if n.parse::<u32>().is_ok() => rest.to_string(),
            _ => l.trim().to_string(),
        })
        .collect()
}

#[test]
fn klartext_helix_posts_on_the_picomax_golden() {
    let nc = post(MCH, &with_arcs(HELIX_ENTRY), &Value::Null).expect("a helix posts on the Picomax");
    recorded::compare(SCRIPT, "picomax_helix", "nc", &nc);
}

#[test]
fn a_helix_writes_the_pole_then_cp_with_ipa_iz_and_dr_of_one_sign() {
    let b = blocks(&post(MCH, &with_arcs(HELIX_ENTRY), &Value::Null).unwrap());
    let cps: Vec<usize> = b.iter().enumerate().filter(|(_, l)| l.starts_with("CP ")).map(|(i, _)| i).collect();
    assert_eq!(cps.len(), 3, "{b:#?}");
    // Ends equal in the stream: one full turn. Origin Z is 5: Z11 -> Z10 is IZ-1.
    assert_eq!(b[cps[0]], "CP IPA+360 IZ-1 DR+ F350");
    assert_eq!(b[cps[1]], "CP IPA+90 IZ-0.5 DR+ F350");
    // CW: IPA and DR are negative together.
    assert_eq!(b[cps[2]], "CP IPA-90 IZ-0.5 DR- F350");
    for i in cps {
        // The pole is the arc centre, in the preset frame, in the block before.
        assert_eq!(b[i - 1], "CC X+0 Y+0", "{b:#?}");
    }
    // The plunge ends at Z+6 (world 11) and the exit feeds at Z+4 (world 9).
    assert!(b.iter().any(|l| l == "L X+10 Y+0 Z+6 R0 F120"), "{b:#?}");
    assert!(b.iter().any(|l| l == "L X+15 Y+0 Z+4 R0 F220"), "{b:#?}");
    // No C block: each arc of this stream is a helix.
    assert!(!b.iter().any(|l| l.starts_with("C ")), "{b:#?}");
}

/// The contour's first arc ending 1 mm lower: before #4095 this was refused.
#[test]
fn a_helix_from_the_contour_stream_posts() {
    let stream = STREAM.replace("Z 9000 F 350000 I", "Z 8000 F 350000 I");
    let b = blocks(&post(MCH, &stream, &Value::Null).expect("the helix posts"));
    let cp = b.iter().position(|l| l.starts_with("CP ")).expect("a CP block");
    assert_eq!(b[cp], "CP IPA+90 IZ-1 DR+ F350");
    assert_eq!(b[cp - 1], "CC X+0 Y+0");
    // The second arc stays at Z+3: a C block.
    assert_eq!(b[cp + 1], "CC X+0 Y+0");
    assert_eq!(b[cp + 2], "C X+10 Y+0 DR- F350");
}

/// Radius 100 mm, from (100, 0) to (28, 96) in the preset frame: the sweep is
/// 73.7397953... degrees, so IPA+73.7398 ends 8.2e-6 mm off the path end.
/// At the Picomax tolerance (0.016 mm) it posts; at 0.000001 mm it is refused.
#[test]
fn a_helix_whose_computed_end_leaves_the_path_end_is_refused_by_name() {
    let stream = with_arcs(
        "Rapid X 200000 Y 25000 Z 15000\n\
Plunge X 200000 Y 25000 Z 9000 F 120000\n\
Arc CCW X 128000 Y 121000 Z 8000 F 350000 I 100000 J 25000\n",
    )
    .replacen("Rapid X 110000 Y 25000 Z 15000\n", "", 1)
    .replace("PARAM StartX 110", "PARAM StartX 200")
    .replace("Feed X 115000 Y 25000 Z 9000", "Feed X 128000 Y 121000 Z 9000")
    .replace("Rapid X 115000 Y 25000 Z 15000", "Rapid X 128000 Y 121000 Z 15000");
    let b = blocks(&post(MCH, &stream, &Value::Null).expect("posts at 0.016 mm"));
    assert!(b.iter().any(|l| l == "CP IPA+73.7398 IZ-1 DR+ F350"), "{b:#?}");
    let mut machine: Value = serde_json::from_str(MCH).unwrap();
    machine["arcTolerance"] = serde_json::json!(0.000001);
    let why = post(&machine.to_string(), &stream, &Value::Null).expect_err("refused at 1e-6 mm");
    assert!(why.contains("helix end point: CP IPA+73.7398 ends 0.000008 mm from the path end X28 Y96, limit 0.000001 mm"), "{why}");
}
