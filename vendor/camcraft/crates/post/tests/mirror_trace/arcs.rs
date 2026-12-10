//! The arc forms of the mirror reader (#2475, #4095): RS-274 I/J/K and R
//! arcs sampled as dense polylines, and the Heidenhain DIN/ISO polar
//! helix `G12/G13 G91 H.. Z..` about the pole of an `I J` block.
//!
//! Provenance: RS-274 / NIST RS274NGC (NISTIR 6300) arc semantics; the
//! polar helix from HEIDENHAIN TNC 640 ISO Programming User's Manual
//! 892909-25 (9/2016) pp. 269-274 (public user documentation, behaviour
//! only). Original test code.

/// The largest chord sagitta of a sampled arc, mm.
const SAG: f64 = 0.0002;

fn axes(plane: u8) -> (usize, usize, usize) {
    match plane {
        18 => (2, 0, 1), // G18: Z X about +Y
        19 => (1, 2, 0), // G19: Y Z about +X
        _ => (0, 1, 2),
    }
}

/// Points along an arc (a helix when the normal coordinate travels) from
/// `s` to `e` about the in-plane centre `c`, the end last. CCW is a
/// positive rotation about the plane normal (the RS-274 sense).
pub fn arc_dense(s: [f64; 3], e: [f64; 3], c: [f64; 3], plane: u8, ccw: bool) -> Vec<[f64; 3]> {
    let (u, v, h) = axes(plane);
    let r = ((s[u] - c[u]).powi(2) + (s[v] - c[v]).powi(2)).sqrt();
    let a0 = (s[v] - c[v]).atan2(s[u] - c[u]);
    let a1 = (e[v] - c[v]).atan2(e[u] - c[u]);
    let tau = std::f64::consts::TAU;
    let mut sweep = if ccw { a1 - a0 } else { a0 - a1 };
    if sweep <= 1e-12 {
        sweep += tau;
    }
    let step = 2.0 * (1.0 - (SAG / r.max(1e-9)).min(1.0)).acos();
    let n = ((sweep / step.max(1e-6)).ceil() as usize).clamp(2, 100_000);
    let mut out = Vec::with_capacity(n);
    for k in 1..n {
        let t = k as f64 / n as f64;
        let a = a0 + if ccw { sweep * t } else { -sweep * t };
        let mut p = [0.0; 3];
        p[u] = c[u] + r * a.cos();
        p[v] = c[v] + r * a.sin();
        p[h] = s[h] + (e[h] - s[h]) * t;
        out.push(p);
    }
    out.push(e);
    out
}

/// The centre of an R-word arc (RS-274: a positive R is the arc of 180
/// degrees or less, a negative R the larger one).
pub fn radius_centre(s: [f64; 3], e: [f64; 3], r: f64, plane: u8, ccw: bool) -> [f64; 3] {
    let (u, v, _) = axes(plane);
    let (du, dv) = (e[u] - s[u], e[v] - s[v]);
    let chord = (du * du + dv * dv).sqrt();
    assert!(chord > 1e-9 && chord <= 2.0 * r.abs() + 2e-3, "an R arc that cannot reach its end: chord {chord}, R {r}");
    let h = (r * r - chord * chord / 4.0).max(0.0).sqrt();
    // The centre is left of the chord for a CCW minor arc.
    let side = if ccw == (r > 0.0) { 1.0 } else { -1.0 };
    let mut c = s;
    c[u] = (s[u] + e[u]) / 2.0 - side * h * dv / chord;
    c[v] = (s[v] + e[v]) / 2.0 + side * h * du / chord;
    c
}

/// Points along the polar helix that a TNC runs for `G12` (CW) / `G13`
/// (CCW) `G91 H<h> Z<dz>` from `s` about `pole`: the radius is the start's
/// distance from the pole, `h` the incremental total angle in degrees and
/// `dz` the incremental height. The control's end point is last. The
/// manual requires the sign of `h` to be the direction's (p. 272): a
/// program that breaks it panics (test-only).
pub fn polar_helix(s: [f64; 3], pole: (f64, f64), h: f64, dz: f64, ccw: bool) -> Vec<[f64; 3]> {
    assert!(h != 0.0 && (h > 0.0) == ccw, "G91 H{h} must have the sign of G{}", if ccw { 13 } else { 12 });
    let r = ((s[0] - pole.0).powi(2) + (s[1] - pole.1).powi(2)).sqrt();
    let a0 = (s[1] - pole.1).atan2(s[0] - pole.0);
    let sweep = h.to_radians();
    let step = 2.0 * (1.0 - (SAG / r.max(1e-9)).min(1.0)).acos();
    let n = ((sweep.abs() / step.max(1e-6)).ceil() as usize).clamp(2, 100_000);
    (1..=n)
        .map(|k| {
            let t = k as f64 / n as f64;
            let a = a0 + sweep * t;
            [pole.0 + r * a.cos(), pole.1 + r * a.sin(), s[2] + dz * t]
        })
        .collect()
}
