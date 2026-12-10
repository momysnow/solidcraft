//! A multi-start turned thread (#4740): the lead is `starts x pitch`,
//! each start is the same pass ladder begun one pitch further along the
//! axis, each start carries its own cycle record at that lead, and the
//! refusals name their number. The fixture is a made-up 2-start
//! M20 x 1.5 thread (lead 3); every expected number is worked by hand.
//!
//! Provenance: a multi-start screw thread as the public machine-tool
//! handbooks state it (Machinery's Handbook, "Screw thread systems":
//! lead = number of starts x pitch), and the start-point shift of one
//! pitch per start that public lathe programming references give for a
//! multi-start thread (Smid, "CNC Programming Handbook", multi-start
//! threads). The checks are our own.
//!
//! Gate map (M4.4): covers camcraft_motion::turning (thread kernel,
//! ThreadInfeed::starts, attach_cycle, thread_warnings).
//! Lane shape (M4.4): all tests here run in seconds.

use camcraft_motion::cl::{MoveKind, ThreadHand, Toolpath};
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::machining2d::MAX_THREAD_STARTS;
use camcraft_motion::turning::{thread_planned_in, thread_warnings, ThreadDips, ThreadInfeed, ThreadParams};

const TAU: f64 = std::f64::consts::TAU;
const TOL: f64 = 0.05;
/// M20 x 1.5 external: crest radius 10, ISO 965-1 depth 0.6134 x pitch.
const MAJOR: f64 = 10.0;
const PITCH: f64 = 1.5;
const DEPTH: f64 = 0.6134 * PITCH;
const LEAD: f64 = 3.0;

fn half() -> f64 {
    DEPTH * (30.0_f64).to_radians().tan()
}

/// The bar: a 60-degree V every 1.5 from z 8 to z 20 (nine valleys) on
/// a wall of r 10, 16 ways round, long enough to read as a revolve.
fn m20() -> Vec<Triangle> {
    let h = half();
    let mut m = vec![(0.0, -40.0), (MAJOR, -40.0), (MAJOR, 8.0 - h)];
    for k in 0..9 {
        let c = 8.0 + PITCH * f64::from(k);
        m.push((MAJOR - DEPTH, c));
        m.push((MAJOR, c + h));
        if k < 8 {
            m.push((MAJOR, c + PITCH - h));
        }
    }
    m.extend([(MAJOR, 70.0), (0.0, 70.0)]);
    let v = |j: usize, r: f64, z: f64| {
        let th = TAU * j as f64 / 16.0;
        Point3::new(r * th.cos(), r * th.sin(), z)
    };
    let mut t = Vec::new();
    for seg in m.windows(2) {
        let ((ra, za), (rb, zb)) = (seg[0], seg[1]);
        for j in 0..16 {
            let (a1, a2, b1, b2) = (v(j, ra, za), v(j + 1, ra, za), v(j, rb, zb), v(j + 1, rb, zb));
            if ra <= 1e-12 {
                t.push(Triangle::new(a1, b2, b1));
            } else if rb <= 1e-12 {
                t.push(Triangle::new(a1, a2, b2));
            } else {
                t.push(Triangle::new(a1, a2, b2));
                t.push(Triangle::new(a1, b2, b1));
            }
        }
    }
    t
}

fn params(top_z: f64, bottom_z: f64) -> ThreadParams {
    ThreadParams {
        tolerance: TOL,
        clearance_z: 30.0,
        top_z,
        bottom_z,
        pitch: PITCH,
        depth: DEPTH,
        infeed: 0.4,
        feed: 0.0,
        plunge_feed: 40.0,
        insert_width: 2.0 * half(),
        form_angle: 60.0,
        hand: ThreadHand::Right,
    }
}

fn plan(starts: u8) -> ThreadInfeed {
    ThreadInfeed { starts, ..ThreadInfeed::default() }
}

fn run(starts: u8) -> Toolpath {
    thread_planned_in(&m20(), &params(20.3, 7.7), &plan(starts), None).expect("the thread cuts")
}

fn refusal(p: &ThreadParams, plan: &ThreadInfeed) -> String {
    format!("{:?}", thread_planned_in(&m20(), p, plan, None).expect_err("refused"))
}

/// Every pass as (start station, end station, tip radius): a plunge and
/// the half-turns that follow it.
fn passes(path: &Toolpath) -> Vec<(f64, f64, f64)> {
    let mut out: Vec<(f64, f64, f64)> = Vec::new();
    for m in &path.moves {
        if m.kind == MoveKind::Rapid {
            continue;
        }
        if m.arc.is_none() {
            out.push((m.to.z, m.to.z, m.to.x.hypot(m.to.y)));
        } else if let Some(last) = out.last_mut() {
            last.1 = m.to.z;
        }
    }
    out
}

#[test]
fn a_two_start_m20_falls_one_lead_per_turn_from_two_start_points() {
    let path = run(2);
    let arcs: Vec<_> = path.moves.iter().filter(|m| m.arc.is_some()).collect();
    assert!(!arcs.is_empty());
    for m in &arcs {
        // Lead 3: half a lead of station per half-turn, toward the chuck.
        assert!((m.to.z - m.from.z + LEAD * 0.5).abs() < 1e-9, "{m:?}");
        assert_eq!(ThreadHand::of_move(m), Some(ThreadHand::Right));
    }
    // By hand: nine valleys, 8 to 20. Start 0 enters at 20 and returns
    // to its meridian at 17, 14, 11 and 8. Start 1 enters one pitch
    // further along, at 18.5, and returns at 15.5, 12.5 and 9.5. The
    // ladder is 0.4, 0.8 and the root at 0.9201: three passes a start.
    let got = passes(&path);
    assert_eq!(got.len(), 6, "{got:?}");
    let tips = [MAJOR - 0.4, MAJOR - 0.8, MAJOR - DEPTH];
    for (i, (s0, s1, tip)) in got.iter().enumerate() {
        let (want0, want1) = if i < 3 { (20.0, 8.0) } else { (18.5, 9.5) };
        assert!((s0 - want0).abs() < 1e-6 && (s1 - want1).abs() < 1e-6, "pass {i}: {s0} to {s1}");
        assert!((tip - tips[i % 3]).abs() < 1e-6, "pass {i}: the same ladder on each start: {tip}");
    }
    // 3 passes x (4 + 3) turns x 2 half-turns.
    assert_eq!(arcs.len(), 3 * 7 * 2);
}

#[test]
fn every_groove_of_both_starts_is_cut_and_the_judge_is_silent() {
    let path = run(2);
    let warns = thread_warnings(&m20(), &path, 2.0 * half(), 60.0, TOL);
    assert!(warns.is_empty(), "a flush 2-start thread reported: {warns:?}");
    // One start alone at the 2-start lead leaves every second groove
    // uncut: the judge must say so, or the silence above proves nothing.
    let rec = path.threads[0];
    let mut one = path.clone();
    one.moves.truncate(rec.last + 1);
    assert!(!thread_warnings(&m20(), &one, 2.0 * half(), 60.0, TOL).is_empty(), "half a thread judged whole");
}

#[test]
fn each_start_carries_its_own_cycle_record_at_the_lead() {
    let path = run(2);
    assert_eq!(path.threads.len(), 2, "one record a start: {:?}", path.notes);
    let (a, b) = (path.threads[0], path.threads[1]);
    for t in [a, b] {
        assert!(t.is_sane(&path.moves), "{t:?}");
        assert!((t.lead - LEAD).abs() < 1e-12, "the lead is starts x pitch: {t:?}");
        assert!((t.height - DEPTH).abs() < 1e-9 && (t.first_depth - 0.4).abs() < 1e-9);
        assert!(t.toward_minus_z() && t.hand == ThreadHand::Right);
        assert_eq!(path.moves[t.first].kind, MoveKind::Rapid);
        assert_eq!(path.moves[t.last].kind, MoveKind::Rapid);
    }
    assert!((a.start.z - 20.0).abs() < 1e-9 && (a.end.z - 8.0).abs() < 1e-9, "{a:?}");
    assert!((b.start.z - 18.5).abs() < 1e-9 && (b.end.z - 9.5).abs() < 1e-9, "{b:?}");
    assert!(a.last < b.first, "the spans do not overlap");
    let arcs_in = |t: &camcraft_motion::cl::ThreadCycle| path.moves[t.first..=t.last].iter().filter(|m| m.arc.is_some()).count();
    assert_eq!(arcs_in(&a) + arcs_in(&b), path.arc_count(), "every half-turn inside a span");
}

#[test]
fn one_start_is_the_thread_every_file_had() {
    let path = run(1);
    assert_eq!(path.threads.len(), 1);
    assert!((path.threads[0].lead - PITCH).abs() < 1e-12);
    for m in path.moves.iter().filter(|m| m.arc.is_some()) {
        assert!((m.to.z - m.from.z + PITCH * 0.5).abs() < 1e-9, "{m:?}");
    }
    assert_eq!(ThreadInfeed::default().starts, 1);
}

#[test]
fn the_start_count_is_refused_by_name() {
    let p = params(20.3, 7.7);
    let none = refusal(&p, &plan(0));
    assert!(none.contains("0 starts") && none.contains("at least 1"), "{none}");
    let many = refusal(&p, &plan(MAX_THREAD_STARTS + 1));
    assert!(many.contains("starts") && many.contains(&MAX_THREAD_STARTS.to_string()), "{many}");
    assert!(!plan(0).is_sane() && !plan(MAX_THREAD_STARTS + 1).is_sane() && plan(2).is_sane());
    // A window with fewer grooves than starts gives a start no turn.
    let short = refusal(&params(9.8, 7.7), &plan(4));
    assert!(short.contains("4 starts") && short.contains("lead"), "{short}");
    // Chip-break dips are timed against a single-start lead.
    let dips = ThreadInfeed { dips: ThreadDips { interval: 4.0, height: 0.3, length: 0.0 }, ..plan(2) };
    let why = refusal(&p, &dips);
    assert!(why.contains("chip-break dips") && why.contains("2 starts"), "{why}");
}
