//! The guide laws (review of PR #3630): a closed guide keeps its
//! closing span, the band's width is read at every knot of both
//! guides, and finite but extreme coordinates end in a refusal, never
//! a hang.

use std::sync::mpsc;
use std::thread;
use std::time::Duration;

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::multiaxis::axis::Axis;
use camcraft_motion::multiaxis::{rotary_flow, AxisControl};

use crate::fixture::*;

#[test]
fn a_closed_guide_pair_flows_the_whole_lap() {
    // The review's reproduction: two closed 12-sided rings on an R8
    // tube at Z0 and Z4. The closing span was dropped: the first pass
    // covered 330 degrees and left the last 30-degree strip uncut.
    let facets = prism(12, R_ROOT, 0.0, 4.0);
    let chains = vec![ring(12, R_ROOT, 0.0), ring(12, R_ROOT, 4.0)];
    let tool = ball(2.0);
    let path = rotary_flow(
        &chains,
        &facets,
        &stated_axis(),
        &params(&tool, Some(0.9)),
        &AxisControl::default(),
    )
    .unwrap();
    no_gouge(&path, &facets, 1.0);
    no_swept_gouge(&path, &facets, 1.0);
    let centers = first_pass_centers(&path, 14.0, 1.0);
    let span = wound(&centers).abs();
    assert!(
        (span - TAU).abs() < 0.05,
        "the first pass winds {:.1} degrees, not the closed guide's full lap",
        span.to_degrees()
    );
}

#[test]
fn the_lap_spiral_rides_the_closed_lap_without_a_hop() {
    // #5084 on the closed-ring pair, kept selectable as `SpiralLap`
    // (#5584): the lap seam closes on itself, so the lap+link ramp
    // takes the short tail ramp - one continuous cut, no retract, no
    // plunge, no index inside the band. The pass count is the Lift
    // band's own, and the pitch - the cross advance each seam rides -
    // is the stepover division's own: width/(count - 1), never past
    // the stepover. (The continuous spiral on this band is pinned in
    // `spiral_band.rs`.)
    let facets = prism(12, R_ROOT, 0.0, 4.0);
    let chains = vec![ring(12, R_ROOT, 0.0), ring(12, R_ROOT, 4.0)];
    let tool = ball(2.0);
    let mut q = params(&tool, Some(0.9));
    q.link_style = camcraft_motion::multiaxis::RotaryLinkStyle::SpiralLap;
    let path = rotary_flow(&chains, &facets, &stated_axis(), &q, &AxisControl::default()).unwrap();
    no_gouge(&path, &facets, 1.0);
    no_swept_gouge(&path, &facets, 1.0);
    let plunges = path.moves.iter().filter(|m| m.kind == MoveKind::Plunge).count();
    assert_eq!(plunges, 1, "the spiral lap hopped between passes: {:?}", path.notes);
    let rapids = path.moves.iter().filter(|m| m.kind == MoveKind::Rapid).count();
    assert_eq!(rapids, 2, "the spiral lap indexed between passes: {:?}", path.notes);
    // The control: the same band with Lift hops at every pass.
    let lifted = rotary_flow(&chains, &facets, &stated_axis(), &params(&tool, Some(0.9)), &AxisControl::default())
        .unwrap();
    let lifted_plunges = lifted.moves.iter().filter(|m| m.kind == MoveKind::Plunge).count();
    assert!(lifted_plunges > 1, "the Lift control did not hop: {:?}", lifted.notes);
    // The pitch: the cross advance each seam rides is the band's own
    // division - the 4.0 mm width over the Lift pass count's spans,
    // at most the 0.9 mm stepover - read on the centers' axial
    // advance (the closed pair's cross runs purely in station).
    let centers: Vec<Point3> = path
        .moves
        .iter()
        .filter(|m| m.kind != MoveKind::Rapid)
        .filter_map(|m| center_of(m, 1.0))
        .collect();
    let spans = lifted_plunges - 1;
    let pitch = 4.0 / spans as f64;
    assert!(pitch <= 0.9 + 1e-9, "the division overshoots the stepover: {pitch}");
    let mut seams = 0;
    let mut run = 0.0f64;
    for w in centers.windows(2) {
        let dv = w[1].z - w[0].z;
        if dv.abs() <= 1e-9 {
            if run.abs() > 1e-9 {
                seams += 1;
                assert!(
                    (run.abs() - pitch).abs() < 1e-3,
                    "a seam advanced {run:.4}, not the {pitch:.4} pitch"
                );
                run = 0.0;
            }
        } else {
            run += dv;
        }
    }
    if run.abs() > 1e-9 {
        seams += 1;
        assert!(
            (run.abs() - pitch).abs() < 1e-3,
            "a seam advanced {run:.4}, not the {pitch:.4} pitch"
        );
    }
    assert_eq!(seams, spans, "the lap rode {seams} seams, not {spans}");
    // The #5090 review's winding pin: NO seam winds against the pass
    // direction. The closed pair takes the short tail ramp - the place
    // held at the lap seam - so the azimuth only rides forward (the
    // passes' own laps) or holds still (the ramps). A closed read that
    // held a surface station against a pushed-out ball center stands
    // about `r` apart always and read every pair open: each seam then
    // walked the diagonal from the x=1 end back to x=0, one full
    // revolution against the pass direction per seam (5 seams x 2 pi
    // backwards, feed 616.3 mm against Lift's 385.6 on b142ae7).
    let mut wind_pos = 0.0f64;
    let mut wind_neg = 0.0f64;
    for w in centers.windows(2) {
        let d = cyl(w[1]).0 - cyl(w[0]).0;
        let d = if d.abs() > std::f64::consts::PI { d - d.signum() * TAU } else { d };
        if d > 0.0 {
            wind_pos += d;
        } else {
            wind_neg += d;
        }
    }
    assert!(
        wind_neg > -0.05,
        "a seam wound {wind_neg:.3} rad against the pass direction: {:?}",
        path.notes
    );
    assert!(
        wind_pos > spans as f64 * TAU - 0.1,
        "the passes wound only {wind_pos:.3} rad forward over {spans} passes"
    );
    // The feed stays near the Lift control's: the ramps only add their
    // own short rides on top of the passes - never a diagonal back
    // walk (1.6x Lift on b142ae7), never a collapsed band (0.2x Lift,
    // the lens band's F1 defect).
    let feed_len = |p: &Toolpath| -> f64 {
        p.moves
            .iter()
            .filter(|m| m.kind == MoveKind::Feed)
            .map(|m| {
                let d = m.to - m.from;
                (d.x * d.x + d.y * d.y + d.z * d.z).sqrt()
            })
            .sum()
    };
    let ratio = feed_len(&path) / feed_len(&lifted);
    assert!(
        (0.7..=1.25).contains(&ratio),
        "the spiral lap's feed is {ratio:.2} of Lift's ({:.1} against {:.1}): {:?}",
        feed_len(&path),
        feed_len(&lifted),
        path.notes
    );
    // Lap continuity: the whole path is one chain (is_chained in
    // no_gouge), so the tail ramp's end and the next pass's start are
    // one move apart - no teleport anywhere.
}

#[test]
fn the_band_width_is_read_at_every_guide_knot() {
    // The review's reproduction: guide A runs straight up an R8 prism
    // at azimuth 0; guide B steps out to 5 * d at a knot that falls
    // between two of the 33 fixed samples. The width there alone is
    // 8 * 5 * d = 3.49 mm: at a 0.9 mm stepover, 5 passes at least.
    let d = TAU / 72.0;
    let z = [0.0, 156.25, 312.5, 10_000.0];
    let facets = prism(72, R_ROOT, 0.0, 10_000.0);
    let a: Vec<Point3> = z.iter().map(|&v| gp(R_ROOT, 0.0, v)).collect();
    let b: Vec<Point3> = z
        .iter()
        .zip([d, 5.0 * d, d, d])
        .map(|(&v, th)| gp(R_ROOT, th, v))
        .collect();
    let tool = ball(2.0);
    let path = rotary_flow(
        &[a, b],
        &facets,
        &stated_axis(),
        &params(&tool, Some(0.9)),
        &AxisControl::default(),
    )
    .unwrap();
    let peak = R_ROOT * 5.0 * d;
    let want = (peak / 0.9).ceil() as usize + 1;
    let plunges = path.moves.iter().filter(|m| m.kind == MoveKind::Plunge).count();
    assert!(
        plunges >= want,
        "the band divided into {plunges} passes; its {peak:.3} mm peak needs {want}: {:?}",
        path.notes
    );
}

#[test]
fn extreme_finite_coordinates_end_in_a_refusal_not_a_hang() {
    // The review's reproduction: at a radius of 1e16 a quarter-radius
    // march step is lost in the float spacing, so the push-out
    // repeated forever. Every input is finite.
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        let x = 1e16;
        let facets = vec![Triangle::new(p3(x, -1.0, 0.0), p3(x, 1.0, 0.0), p3(x, 0.0, 1.0))];
        let chains = vec![
            vec![p3(x, -0.5, 0.0), p3(x, 0.0, 0.5)],
            vec![p3(x, 0.5, 0.0), p3(x, 0.0, 0.6)],
        ];
        let axis = Axis {
            origin: Point3::ZERO,
            dir: p3(0.0, 0.0, 1.0),
        };
        let tool = ball(2.0);
        let mut q = params(&tool, Some(0.9));
        q.clearance = x + 20.0;
        let got = rotary_flow(&chains, &facets, &axis, &q, &AxisControl::default());
        let _ = tx.send(got.map(|p| p.moves.len()).map_err(|e| format!("{e}")));
    });
    match rx.recv_timeout(Duration::from_secs(60)) {
        Err(_) => panic!("the kernel did not end within 60 s on finite, extreme coordinates"),
        Ok(Ok(n)) => panic!("the kernel posted {n} moves at a 1e16 mm radius"),
        Ok(Err(msg)) => assert!(
            msg.contains("float spacing"),
            "the refusal does not name the precision limit: {msg}"
        ),
    }
}
