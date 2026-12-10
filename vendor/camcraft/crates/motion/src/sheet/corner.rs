//! Corner loops and the contour overcut of the sheet cuts (#4584): at a
//! sharp outside corner the cut runs on straight past the corner into
//! the scrap, turns there (a triangle or an arc) and comes back onto the
//! next edge straight, so a lagging arc or jet does not round the
//! corner off; and a closed contour's cut runs on past its start, so no
//! nub is left where it closes.
//!
//! Provenance: plain 2D geometry of our own (two offset lines, their
//! meeting point, a circle that touches both). The behaviour - a loop
//! in the scrap at a sharp outside corner, a closed path cut on past
//! its start - is general plasma, waterjet and laser practice as the
//! public SheetCam TNG plasma manual and the LightBurn documentation
//! describe it; no vendor implementation or output was read.

use crate::cl::ContourRole;
use crate::geo2d::{Point2, Region};
use crate::machining2d::GenError;

use super::corner_room::{run_clear, sample_line, MAX_SAMPLES, STEP};
use super::laws::FIT_TOL;
use super::lead::{cross, ride, Piece, LEAD_TRIES};
use super::nest::Contour;
use super::ring::{along, dist, unit};
use super::rules_apply::piece_len;
use super::Voice;

pub use super::corner_finish::{ContourFinish, CornerLoops, LoopShape};

/// How far (mm) a kerf ring may stand from a corner's round join and
/// still be read as that join.
const ON_RING: f64 = 0.02;
/// The sharpest turn (degrees) that takes a loop: past it the two
/// offset edges meet too far out to trust.
pub const MAX_TURN: f64 = 170.0;

/// Where a closed contour's ride is laid: the contour, the kerf radius,
/// the travel direction, the region the kerf must stay out of, and who
/// speaks.
#[derive(Clone, Copy)]
pub struct Seat<'a> {
    pub c: &'a Contour,
    pub r: f64,
    pub ccw: bool,
    pub forbidden: Option<&'a Region>,
    pub voice: Voice,
    pub label: &'a str,
}

/// One loop, seated on the walk: it replaces the round join between
/// walk positions `a` and `b`; the ride reaches `x` (where the two
/// offset edges meet), rides `pieces` and stands on `x` again.
pub(super) struct Cut {
    pub(super) a: f64,
    pub(super) b: f64,
    pub(super) x: Point2,
    pub(super) pieces: Vec<Piece>,
}

fn add(p: Point2, d: Point2, k: f64) -> Point2 {
    Point2::new(p.x + d.x * k, p.y + d.y * k)
}

fn finite(p: Point2) -> bool {
    p.x.is_finite() && p.y.is_finite()
}

/// The loop's geometry is all finite numbers: each test point, each
/// piece end and arc centre, and each piece's length from `x` on. A
/// huge but finite size can overflow there (#5068).
fn finite_loop(x: Point2, pieces: &[Piece], samples: &[Point2]) -> bool {
    let mut at = x;
    samples.iter().all(|q| finite(*q))
        && pieces.iter().all(|piece| {
            let centre_ok = match piece {
                Piece::Arc { center, .. } => finite(*center),
                Piece::Line(_) => true,
            };
            let to = piece.to();
            let ok = centre_ok && finite(to) && dist(at, to).is_finite();
            at = to;
            ok
        })
}

/// The loops in walk order, less each one whose join starts before the
/// join of the loop laid before it ends: two loops never share a stretch
/// of the walk. A kerf ring of the offset never seats two joins so; the
/// guard holds for a walk that does.
pub(super) fn disjoint(mut cuts: Vec<Cut>, notes: &mut Vec<String>, short: &str, label: &str) -> Vec<Cut> {
    cuts.sort_by(|p, q| p.a.total_cmp(&q.a));
    let mut reached = 0.0f64;
    let mut kept = Vec::with_capacity(cuts.len());
    for cut in cuts {
        if cut.a < reached {
            notes.push(format!(
                "{short}: {label} takes no corner loop at X{:.3} Y{:.3} - it would overlap the loop before it",
                cut.x.x, cut.x.y
            ));
            continue;
        }
        reached = cut.b;
        kept.push(cut);
    }
    kept
}

/// The walk position (segment index + fraction) of the point of `walk`
/// nearest `p`, when it stands on the walk.
fn locate(walk: &[Point2], p: Point2) -> Option<f64> {
    let mut best = (f64::INFINITY, 0.0);
    for (i, w) in walk.windows(2).enumerate() {
        let (dx, dy) = (w[1].x - w[0].x, w[1].y - w[0].y);
        let dd = dx * dx + dy * dy;
        let t = if dd > 0.0 { (((p.x - w[0].x) * dx + (p.y - w[0].y) * dy) / dd).clamp(0.0, 1.0) } else { 0.0 };
        let d = dist(p, Point2::new(w[0].x + t * dx, w[0].y + t * dy));
        if d < best.0 {
            best = (d, i as f64 + t);
        }
    }
    (best.0 <= ON_RING).then_some(best.1)
}

/// One corner of the travel: the travel into and out of it, the waste
/// normal of the edge into it and the turn (radians).
#[derive(Clone, Copy)]
struct Corner {
    e1: Point2,
    e2: Point2,
    n1: Point2,
    turn: f64,
}

/// The loop of size `l` at a corner whose offset edges meet at `x`: its
/// pieces from `x` back to `x`, the points its room is tested by, and
/// whether each piece was sampled at [`STEP`] or closer (`false`: too
/// long to test, never clear).
fn shape(k: Corner, x: Point2, l: f64, shape: LoopShape) -> (Vec<Piece>, Vec<Point2>, bool) {
    let (p1, p2) = (add(x, k.e1, l), add(x, k.e2, -l));
    let mut samples = Vec::new();
    let mut dense = sample_line(x, p1, &mut samples);
    let mut pieces = vec![Piece::Line(p1)];
    // The circle that touches both offset edges `l` from `x`; a turn
    // too flat for one (never reached past the minimum angle's door)
    // takes the triangle.
    let rho = l / (k.turn * 0.5).tan();
    if shape == LoopShape::Arc && rho.is_finite() && rho > 1e-9 {
        let c = add(p1, k.n1, rho);
        let mid = add(c, unit(x, c), rho);
        // The loop turns against the corner, the long way round.
        let ccw = cross(k.e1, k.e2) < 0.0;
        let sweep = (std::f64::consts::TAU - k.turn) * if ccw { 1.0 } else { -1.0 };
        let a0 = (p1.y - c.y).atan2(p1.x - c.x);
        // Chords at STEP or closer, and close enough that the arc
        // stands no more than FIT_TOL off them (#5450: the room test
        // runs on the chords, as the kerf law does).
        let by_len = (rho * sweep.abs()) / STEP;
        let by_sag = if rho > FIT_TOL { sweep.abs() / (2.0 * (1.0 - FIT_TOL / rho).acos()) } else { 0.0 };
        let need = by_len.max(by_sag).ceil();
        dense &= need <= MAX_SAMPLES;
        let n = need.clamp(8.0, MAX_SAMPLES) as u32;
        samples.extend((0..=n).map(|j| {
            let t = a0 + sweep * f64::from(j) / f64::from(n);
            Point2::new(c.x + rho * t.cos(), c.y + rho * t.sin())
        }));
        pieces.push(Piece::Arc { to: mid, center: c, ccw });
        pieces.push(Piece::Arc { to: p2, center: c, ccw });
    } else {
        dense &= sample_line(p1, p2, &mut samples);
        pieces.push(Piece::Line(p2));
    }
    dense &= sample_line(p2, x, &mut samples);
    pieces.push(Piece::Line(x));
    (pieces, samples, dense)
}

/// One corner loop laid on a ride, by arc length from the start of the
/// walk: the ride leaves the kerf ring at `from` (where the round join
/// that the loop replaces starts) and is back on it at `to`. `extra` is
/// how much longer that is than the join. The path rules read it
/// (#4583): a corner rule holds over the whole loop, and a pass of the
/// overcut over the same corner stands `extra` nearer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Detour {
    pub from: f64,
    pub to: f64,
    pub extra: f64,
}

/// The point of `walk` at position `pos` (segment index + fraction), and
/// the walk's length up to it.
fn on_walk(walk: &[Point2], pos: f64) -> (Point2, f64) {
    let i = (pos.floor().max(0.0) as usize).min(walk.len().saturating_sub(2));
    let t = (pos - i as f64).clamp(0.0, 1.0);
    let upto: f64 = walk.windows(2).take(i).map(|w| dist(w[0], w[1])).sum();
    let (Some(&p), Some(&q)) = (walk.get(i), walk.get(i + 1)) else {
        return (walk.first().copied().unwrap_or(Point2::new(0.0, 0.0)), 0.0);
    };
    (add(p, Point2::new(q.x - p.x, q.y - p.y), t), upto + dist(p, q) * t)
}

/// The arc length of `pieces` laid on from `at`; `at` moves to their end.
fn laid_len(at: &mut Point2, pieces: &[Piece]) -> f64 {
    pieces
        .iter()
        .map(|q| {
            let l = piece_len(*at, *q);
            *at = q.to();
            l
        })
        .sum()
}

/// The ride of the closed `walk` of a contour's kerf ring as pieces,
/// with a loop at each sharp outside corner. A loop that finds no room
/// in the scrap is halved, said in the notes, and refused by name when
/// even the shortest try would carry the kerf onto the part or a
/// neighbour part. With no loops asked this is the plain ride.
pub fn ride_looped(walk: &[Point2], loops: Option<&CornerLoops>, seat: Seat<'_>, notes: &mut Vec<String>) -> Result<Vec<Piece>, GenError> {
    ride_looped_spans(walk, loops, seat, notes).map(|(pieces, _)| pieces)
}

/// [`ride_looped`], and the [`Detour`] of each loop laid, in ride order.
pub fn ride_looped_spans(
    walk: &[Point2],
    loops: Option<&CornerLoops>,
    seat: Seat<'_>,
    notes: &mut Vec<String>,
) -> Result<(Vec<Piece>, Vec<Detour>), GenError> {
    let Some(loops) = loops else {
        return Ok((ride(walk), Vec::new()));
    };
    let Seat { c, r, ccw, forbidden, voice, label } = seat;
    let short = voice.short;
    let inner = c.role == ContourRole::Inner;
    let n = c.pts.len();
    let nom = |i: usize| if ccw { c.pts[i % n] } else { c.pts[(2 * n - 1 - i % n) % n] };
    let mut cuts: Vec<Cut> = Vec::new();
    for i in 0..n {
        let (u, v, w) = (nom(i + n - 1), nom(i), nom(i + 1));
        if dist(u, v) < 1e-9 || dist(v, w) < 1e-9 {
            continue;
        }
        let (e1, e2) = (unit(u, v), unit(v, w));
        // The waste side: a hole's waste is its interior, an outline's
        // its exterior; a CCW walk has its ring's interior on the left.
        let waste = |t: Point2| if inner == ccw { Point2::new(-t.y, t.x) } else { Point2::new(t.y, -t.x) };
        let (n1, n2) = (waste(e1), waste(e2));
        let turn = (e1.x * e2.x + e1.y * e2.y).clamp(-1.0, 1.0).acos();
        // An outside corner turns the travel away from the waste.
        if e2.x * n1.x + e2.y * n1.y >= 0.0 || turn.to_degrees() + 1e-9 < loops.min_angle {
            continue;
        }
        let at = format!("X{:.3} Y{:.3}", v.x, v.y);
        if turn.to_degrees() > MAX_TURN {
            notes.push(format!(
                "{short}: {label} takes no corner loop at {at} - the corner turns {:.1} degrees, past the {MAX_TURN:.0} degrees a loop is laid at",
                turn.to_degrees()
            ));
            continue;
        }
        let (a, b) = (add(v, n1, r), add(v, n2, r));
        // The round join the loop replaces: on the walk from `a` to
        // `b`, every vertex between them a kerf radius from the corner.
        let seated = locate(walk, a).zip(locate(walk, b)).filter(|(pa, pb)| {
            pa < pb && walk.iter().enumerate().all(|(j, q)| (j as f64) <= *pa || (j as f64) >= *pb || (dist(*q, v) - r).abs() <= ON_RING)
        });
        let Some((pa, pb)) = seated else {
            notes.push(format!(
                "{short}: {label} takes no corner loop at {at} - the cut starts on that corner, or the kerf offset does not round it"
            ));
            continue;
        };
        let x = add(a, e1, r * (turn * 0.5).tan());
        let k = Corner { e1, e2, n1, turn };
        let mut l = loops.size;
        let mut fit = None;
        let (mut untested, mut stated_untested) = (false, false);
        for try_no in 0..LEAD_TRIES {
            let (pieces, samples, mut dense) = shape(k, x, l, loops.shape);
            // The ride onto the loop and off it: a run of its own, so
            // no chord joins the loop's end to `a` (#5450).
            let mut onto = Vec::new();
            dense &= sample_line(a, x, &mut onto);
            dense &= sample_line(x, b, &mut onto);
            // A loop with no finite geometry has no room test either:
            // refuse it by name, never cut it or call it clear.
            if !finite_loop(x, &pieces, &samples) || !onto.iter().all(|q| finite(*q)) {
                return Err(voice.invalid(format!(
                    "{label}: the corner loop at {at} gives no finite geometry at {l:e} mm - the numbers overflow; lower the corner loop size"
                )));
            }
            // A loop too long to sample at STEP is never called clear.
            untested = !dense;
            stated_untested |= try_no == 0 && untested;
            if dense && run_clear(forbidden, &samples) && run_clear(forbidden, &onto) {
                fit = Some(pieces);
                break;
            }
            l *= 0.5;
        }
        let Some(pieces) = fit else {
            if untested {
                return Err(voice.invalid(format!(
                    "{label}: the corner loop at {at} is too long to test for room, even shortened to {:.3} mm - lower the corner loop size or raise the minimum corner angle",
                    l * 2.0
                )));
            }
            return Err(voice.invalid(format!(
                "{label}: the corner loop at {at} finds no room in the scrap, even shortened to {:.3} mm - the kerf would reach the part or a neighbour part; lower the corner loop size, raise the minimum corner angle, or turn the corner loops off",
                l * 2.0
            )));
        };
        if l < loops.size {
            let why = if stated_untested { "is too long to test for room" } else { "found no room in the scrap" };
            notes.push(format!("{short}: {label} corner loop at {at} shortened to {l:.3} mm - the stated {:.3} mm {why}", loops.size));
        }
        cuts.push(Cut { a: pa, b: pb, x, pieces });
    }
    let mut out: Vec<Piece> = Vec::new();
    let mut detours: Vec<Detour> = Vec::new();
    // The arc length of `out`, from the start of the walk, and its end.
    let (mut arc, mut end) = (0.0f64, walk.first().copied().unwrap_or(Point2::new(0.0, 0.0)));
    let mut laid = 0usize;
    let mut reach = 0.0f64;
    // The ride so far stands on `cur`; `next` is the first walk vertex
    // not yet ridden.
    let (mut cur, mut next) = (walk.first().copied(), 1usize);
    let push = |p: Point2, sub: &mut Vec<Point2>| {
        if sub.last().is_none_or(|q| dist(*q, p) > 1e-9) {
            sub.push(p);
        }
    };
    for cut in disjoint(cuts, notes, short, label) {
        let mut sub: Vec<Point2> = cur.into_iter().collect();
        let last = cut.a.floor() as usize;
        for q in walk.iter().take(last + 1).skip(next) {
            push(*q, &mut sub);
        }
        push(cut.x, &mut sub);
        let to_x = ride(&sub);
        arc += laid_len(&mut end, &to_x);
        out.extend(to_x);
        // The join that the loop replaces runs from `ja` to `jb` on the
        // ring; the ride reaches `x` straight from `ja` and leaves it
        // straight to `jb`.
        let ((ja, wa), (jb, wb)) = (on_walk(walk, cut.a), on_walk(walk, cut.b));
        let from = arc - dist(ja, cut.x);
        // The arc midpoint is its farthest point from the intersection.
        // It is an explicit endpoint; triangle extrema are endpoints too.
        for piece in &cut.pieces {
            reach = reach.max(dist(cut.x, piece.to()));
        }
        arc += laid_len(&mut end, &cut.pieces);
        let to = arc + dist(cut.x, jb);
        detours.push(Detour { from, to, extra: (to - from) - (wb - wa) });
        out.extend(cut.pieces);
        cur = Some(cut.x);
        next = cut.b.floor() as usize + 1;
        laid += 1;
    }
    let mut sub: Vec<Point2> = cur.into_iter().collect();
    for q in walk.iter().skip(next) {
        push(*q, &mut sub);
    }
    out.extend(ride(&sub));
    if laid > 0 {
        notes.push(format!(
            "{short}: {label} takes {laid} corner loop(s) in the scrap ({}, maximum reach {:.3} mm from the offset-edge intersection) at its outside corners of {:.1} degrees and more",
            loops.shape.word(),
            reach,
            loops.min_angle
        ));
    }
    Ok((out, detours))
}

/// The overcut of a closed `walk`: the first `overcut` mm of it again,
/// as the points after its start (empty for no overcut). An overcut
/// longer than the lap is refused by name - it would be cut short with
/// no word.
pub fn overcut_tail(walk: &[Point2], overcut: f64, v: Voice, label: &str) -> Result<Vec<Point2>, GenError> {
    if overcut <= 0.0 {
        return Ok(Vec::new());
    }
    let lap: f64 = walk.windows(2).map(|w| dist(w[0], w[1])).sum();
    if overcut > lap + 1e-9 {
        return Err(v.invalid(format!(
            "{label} walks {lap:.3} mm all round, shorter than its {overcut:.3} mm overcut - shorten the overcut"
        )));
    }
    Ok(along(walk, overcut))
}
