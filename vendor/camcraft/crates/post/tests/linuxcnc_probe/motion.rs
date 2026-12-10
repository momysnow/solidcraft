//! Sweep, probe-contact, and coordinate-frame helpers for the test-only LinuxCNC evaluator.
//!
//! Provenance: RS-274 / LinuxCNC G38.2/G38.3 straight-probe, G10 L2 XY rotation,
//! and O-code block-skipping semantics; our own test code.

use super::expr::Cursor;
use super::Pt;

pub const STEP: f64 = 0.005;

pub enum ProbeHit {
    AlreadyTripped,
    Tripped(Pt),
    NoContact,
}

pub fn split_comment(line: &str) -> (String, String) {
    let (mut code, mut note, mut depth) = (String::new(), String::new(), 0);
    for ch in line.chars() {
        match ch {
            '(' => depth += 1,
            ')' if depth > 0 => depth -= 1,
            _ if depth > 0 => note.push(ch),
            _ => code.push(ch),
        }
    }
    (code, note)
}

pub fn parse_o_endif(line: &str) -> Option<u32> {
    let (code, _) = split_comment(line);
    let mut cur = Cursor::new(&code);
    if !cur.kw("O") {
        return None;
    }
    let n = cur.u32_digits().ok()?;
    (cur.kw("ENDIF") && cur.done()).then_some(n)
}

pub fn rot_xy(p: [f64; 2], deg: f64) -> [f64; 2] {
    if deg == 0.0 {
        return p;
    }
    let (s, c) = deg.to_radians().sin_cos();
    [p[0] * c - p[1] * s, p[0] * s + p[1] * c]
}

pub fn wcs_to_machine(w: Pt, org: Pt, g92: Pt, tlo: f64, rot_deg: f64) -> Pt {
    let xy = rot_xy([w[0] + g92[0], w[1] + g92[1]], rot_deg);
    [org[0] + xy[0], org[1] + xy[1], org[2] + g92[2] + tlo + w[2]]
}

pub fn machine_to_wcs(m: Pt, org: Pt, g92: Pt, tlo: f64, rot_deg: f64) -> Pt {
    let xy = rot_xy([m[0] - org[0], m[1] - org[1]], -rot_deg);
    [xy[0] - g92[0], xy[1] - g92[1], m[2] - tlo - g92[2] - org[2]]
}

pub fn lerp(a: Pt, b: Pt, t: f64) -> Pt {
    [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * t)
}

pub fn samples(a: Pt, b: Pt) -> usize {
    let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
    ((len / STEP).ceil() as usize).max(1)
}

pub fn dist(a: Pt, b: Pt) -> f64 {
    ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt()
}

pub fn sweep(material: &dyn Fn(Pt) -> bool, tlo: f64, from: Option<Pt>, to: Pt) -> Option<Pt> {
    let tip = |m: Pt| [m[0], m[1], m[2] - tlo];
    let Some(a) = from else {
        let p = tip(to);
        return material(p).then_some(p);
    };
    let n = samples(a, to);
    (1..=n).map(|k| tip(lerp(a, to, k as f64 / n as f64))).find(|p| material(*p))
}

pub fn probe_to(material: &dyn Fn(Pt) -> bool, tlo: f64, a: Pt, b: Pt) -> ProbeHit {
    let tip = |m: Pt| [m[0], m[1], m[2] - tlo];
    if material(tip(a)) {
        return ProbeHit::AlreadyTripped;
    }
    let n = samples(a, b);
    let inside = |t: f64| material(tip(lerp(a, b, t)));
    let Some(k) = (1..=n).find(|k| inside(*k as f64 / n as f64)) else {
        return ProbeHit::NoContact;
    };
    let (mut lo, mut hi) = ((k - 1) as f64 / n as f64, k as f64 / n as f64);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if inside(mid) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    ProbeHit::Tripped(lerp(a, b, lo))
}
