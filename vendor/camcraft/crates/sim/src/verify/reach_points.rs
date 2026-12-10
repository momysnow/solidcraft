//! Law (c) sample points along one move (#4696): a straight move is read along its whole length, not only at its end - the shop practice that a shank must clear the wall along the whole cut (machine-tool handbooks), on our own disc-spacing bound.

use super::rest::Cut;
use crate::cl::Move;
use crate::geo2d::Point2;
use crate::geometry::Point3;

/// The most points one straight move is read at. A move longer than
/// this many spacings is read at a wider spacing: an absurd length must
/// not hang the verifier, and no machine travels that far (at the
/// smallest spacing a 0.1 mm cutter gives, the cap is tens of metres).
const MAX_SAMPLES: usize = 1 << 20;

/// The spacing of law (c)'s points along a straight move, from the
/// narrowest disc the law can stand on the path: the cutter's radius
/// `r` or the narrowest band of `bands` `(above, radius, length)`.
/// Discs of radius R at spacing s cover the swept band but for a sliver
/// R - sqrt(R^2 - s^2/4) at its outer edge; s = 2 sqrt(R tol) keeps that
/// sliver within tol / 2, inside the `chord_tol` budget the arc chords
/// of [`super::laws::law_points`] already have. Infinite (the end point alone, as
/// ever) when there is no positive radius to tie it to.
pub(super) fn reach_step(r: f64, bands: &[(f64, f64, f64)], chord_tol: f64) -> f64 {
    let tol = if chord_tol.is_finite() && chord_tol > 0.0 { chord_tol } else { 0.01 };
    let narrow = bands
        .iter()
        .filter(|b| b.1 > 0.0 && b.2 > 0.0)
        .map(|b| b.1)
        .chain((r > 0.0).then_some(r))
        .fold(f64::INFINITY, f64::min);
    if !narrow.is_finite() {
        return f64::INFINITY;
    }
    (2.0 * (narrow * tol).sqrt()).min(narrow)
}

/// The points law (c) and its overhang backstop hold at for one move:
/// (the tip's XY, the tip's Z there).
///
/// A straight move gives points no further apart than `step` along its
/// XY length, each at its own Z on the move, the last one exactly `to`.
/// A wall the shank passes in the middle of a long move is met there,
/// and a ramp's band stands at the height it has beside that wall. The
/// start is not a point: it is the end of the move before, or of the
/// rapid the rapid laws judge. A move no longer than `step` is its end
/// alone - byte for byte the reading every short move always had.
///
/// An arc gives its start and its chord joints - the points of
/// [`super::laws::law_points`] - each at its own Z on the arc
/// ([`Move::segments3`], #5698). A helix is not level: read at its
/// end's Z, a rising one passed a wall with its band taken at the high
/// end. A level arc reads as it always did.
/// A straight length or Z that is not finite gives the end alone; the
/// NonFinite law names that move.
pub(super) fn reach_points(m: &Move, chord_tol: f64, step: f64) -> Vec<(Point2, f64)> {
    if m.arc.is_some() {
        let at = |p: Point3| (Point2::new(p.x, p.y), p.z);
        let chords = m.segments3(chord_tol);
        return chords.first().map(|&(a, _)| at(a)).into_iter().chain(chords.iter().map(|&(_, b)| at(b))).collect();
    }
    let end = (Point2::new(m.to.x, m.to.y), m.to.z);
    let (dx, dy, dz) = (m.to.x - m.from.x, m.to.y - m.from.y, m.to.z - m.from.z);
    let spans = dx.hypot(dy) / step;
    if !(spans.is_finite() && spans > 1.0 && dz.is_finite()) {
        return vec![end];
    }
    // `spans` is finite and above 1; the cast saturates and the clamp
    // bounds it, so the index math below cannot overflow.
    let n = (spans.ceil() as usize).clamp(2, MAX_SAMPLES);
    let mut pts = Vec::with_capacity(n);
    for k in 1..n {
        let t = k as f64 / n as f64;
        pts.push((Point2::new(m.from.x + dx * t, m.from.y + dy * t), m.from.z + dz * t));
    }
    pts.push(end);
    pts
}

/// The completed moves and the current straight prefix at one reach sample.
/// End points and arcs retain their existing whole-move clearing.
///
/// The prefix proves what [`super::rest`]'s `move_cuts` proves for a
/// whole move (#4695, mirrored here for the run-so-far chord #5074): a
/// ramp's span clears only at its shallower Z - on a descending move
/// that is `m.from.z`, not the sample's deeper Z, which the prefix's
/// far end never reached - and the tip's own position proves that
/// position's own Z. The two cuts are ordered shallow chord first, the
/// same reading `move_cuts` gives the span and the deep end point.
pub(super) fn reach_cut(m: &Move, i: usize, p: Point2, z: f64) -> (usize, Option<[Cut; 2]>) {
    if m.arc.is_some() || (p == Point2::new(m.to.x, m.to.y) && z == m.to.z) {
        (i + 1, None)
    } else {
        let span = m.from.z.max(z);
        (
            i,
            Some([
                (Point2::new(m.from.x, m.from.y), p, span, i),
                (p, p, z, i),
            ]),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cl::MoveKind;
    use crate::geometry::Point3;

    fn feed(a: (f64, f64, f64), b: (f64, f64, f64)) -> Move {
        Move::new(MoveKind::Feed, Point3::new(a.0, a.1, a.2), Point3::new(b.0, b.1, b.2), Some(500.0))
    }

    #[test]
    fn a_short_move_is_its_end_alone() {
        let m = feed((0.0, 0.0, 0.0), (1.0, 0.0, -1.0));
        assert_eq!(reach_points(&m, 0.01, 1.0), vec![(Point2::new(1.0, 0.0), -1.0)]);
        assert_eq!(reach_points(&m, 0.01, f64::INFINITY), vec![(Point2::new(1.0, 0.0), -1.0)]);
        // A plunge has no XY length.
        let plunge = feed((0.0, 0.0, 5.0), (0.0, 0.0, -5.0));
        assert_eq!(reach_points(&plunge, 0.01, 0.1), vec![(Point2::new(0.0, 0.0), -5.0)]);
    }

    #[test]
    fn a_long_move_is_read_within_the_step_at_its_own_z_and_ends_exactly() {
        let m = feed((0.0, 0.0, 0.0), (3.0, 4.0, 10.0));
        let pts = reach_points(&m, 0.01, 0.7);
        assert_eq!(pts.len(), 8, "{pts:?}");
        assert_eq!(pts.last(), Some(&(Point2::new(3.0, 4.0), 10.0)));
        let mut prev = (Point2::new(0.0, 0.0), 0.0);
        for &(p, z) in &pts {
            let gap = (p.x - prev.0.x).hypot(p.y - prev.0.y);
            assert!(gap <= 0.7 + 1e-12, "{gap}");
            // Z rides the move: 2 mm of Z for each mm of XY.
            assert!((z - 2.0 * p.x.hypot(p.y)).abs() < 1e-9, "{p:?} {z}");
            prev = (p, z);
        }
    }

    #[test]
    fn degenerate_moves_give_the_end_alone_and_a_bounded_count() {
        let end = |m: &Move| vec![(Point2::new(m.to.x, m.to.y), m.to.z)];
        for m in [
            feed((0.0, 0.0, 0.0), (f64::INFINITY, 0.0, 0.0)),
            feed((f64::NAN, 0.0, 0.0), (9.0, 0.0, 0.0)),
            feed((0.0, 0.0, f64::NAN), (9.0, 0.0, 0.0)),
        ] {
            let pts = reach_points(&m, 0.01, 1.0);
            assert_eq!(pts.len(), 1, "{pts:?}");
            assert_eq!(pts[0].0, end(&m)[0].0);
        }
        let m = feed((0.0, 0.0, 0.0), (9.0, 0.0, 0.0));
        for step in [0.0, -1.0, f64::NAN] {
            assert_eq!(reach_points(&m, 0.01, step), end(&m), "step {step}");
        }
        let far = feed((0.0, 0.0, 0.0), (1.0e300, 0.0, 0.0));
        assert_eq!(reach_points(&far, 0.01, 1.0).len(), MAX_SAMPLES);
    }

    #[test]
    fn an_arc_is_read_at_its_own_z_from_its_start_to_its_end() {
        use super::super::laws::law_points;
        let helix = |z0: f64, z1: f64| feed((10.0, 0.0, z0), (-10.0, 0.0, z1)).with_arc(Point2::new(0.0, 0.0), true);
        // A half-turn of radius 10 that climbs 6: its points are the law points, and Z rides the sweep.
        let m = helix(2.0, 8.0);
        let pts = reach_points(&m, 0.01, 1.0);
        let xy: Vec<Point2> = pts.iter().map(|p| p.0).collect();
        assert_eq!(xy, law_points(&m, 0.01));
        assert_eq!(pts.first(), Some(&(Point2::new(10.0, 0.0), 2.0)));
        assert_eq!(pts.last(), Some(&(Point2::new(-10.0, 0.0), 8.0)));
        for &(p, z) in &pts {
            let swept = p.y.atan2(p.x) / std::f64::consts::PI;
            assert!((z - (2.0 + 6.0 * swept)).abs() < 1e-9, "{p:?} {z}");
        }
        // A level arc: the same points, every one at the arc's Z.
        let level = helix(5.0, 5.0);
        let pts = reach_points(&level, 0.01, 1.0);
        assert_eq!(pts.len(), law_points(&level, 0.01).len());
        assert!(pts.iter().all(|&(_, z)| z == 5.0), "{pts:?}");
    }

    #[test]
    fn the_step_follows_the_narrowest_disc_and_the_tolerance() {
        // 2 sqrt(5 x 0.05) = 1.
        assert!((reach_step(5.0, &[(10.0, 12.0, 40.0)], 0.05) - 1.0).abs() < 1e-12);
        // A band narrower than the cutter (a leaning neck) sets it.
        assert!((reach_step(5.0, &[(10.0, 1.25, 40.0)], 0.05) - 0.5).abs() < 1e-12);
        // A band of no length is no band; a bad tolerance reads 0.01.
        assert!((reach_step(4.0, &[(10.0, 1.0, 0.0)], f64::NAN) - 0.4).abs() < 1e-12);
        // Never wider than the disc itself.
        assert_eq!(reach_step(0.5, &[], 10.0), 0.5);
        // Nothing to tie it to: the end point alone.
        assert_eq!(reach_step(0.0, &[], 0.01), f64::INFINITY);
        assert_eq!(reach_step(f64::NAN, &[(1.0, f64::NAN, 1.0)], 0.01), f64::INFINITY);
    }
}
