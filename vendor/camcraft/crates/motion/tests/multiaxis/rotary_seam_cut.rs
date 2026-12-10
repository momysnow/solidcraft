//! Issue #5794: the rotary wrap on an UNSTRUCTURED mesh - a CAD kernel's
//! triangulation of a trimmed cylinder, where no two meridian columns are
//! alike and the turned-seam law (#54, #226, #228) passes at no azimuth.
//! Specced from the wrap/development construction in
//! `multiaxis::rotary_offset` and `multiaxis::rotary_seam_cut` (a closed
//! mesh split on one meridian half-plane develops to a sheet whose seam
//! is one straight column); no vendor material consulted.
//!
//! Read here: the issue's drum (D50 x 80 along X, a pocket 3 deep over
//! X-15..15 and 80 degrees round), imported from an invented STEP file
//! through the importer's own mesher, was refused "at every angle the
//! seam could take"; it now roughs, the pocket cut where it is and no
//! tip inside the part. The same on this suite's own twisted prisms (a
//! plain bar, a bar with a closed D-flat in every placement), against
//! the TRUE cross-section of each station. A groove all the way round an
//! unstructured bar - where every section crosses the groove's floor -
//! is still refused by name.
//!
//! Gate map (M4.4): covers camcraft_motion::multiaxis (rotary_seam_cut,
//! rotary_offset, rotary_seam, rotary_sheet), on
//! testdata/models/drum_pocket.step (meshed by camcraft_geometry::step)
//! and the D-flat suite's prism builders.
//! Lane shape (M4.4): every wrap here is Offset rings or a refusal; the
//! suite runs in well under a minute in debug.

use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::machining2d::PocketStrategy;
use camcraft_motion::machining3d::Pocket3DParams;
use camcraft_motion::multiaxis::{axis, rotary_offset_in, rotary_offset_stated, RadialHeights};

use super::rotary_dflat::{control, deep_inside, feeds, params, prism, ring, stock, turned, RAD, SEAM_REFUSAL};

const TAU: f64 = std::f64::consts::TAU;

/// The importer's chord (`camcraft_app`'s `CHORD_CAP`) and facet budget.
const CHORD: f64 = 0.005;
const BUDGET: usize = 30_000_000;

/// The issue's drum, meshed as the app's STEP import meshes it.
fn drum() -> Vec<Triangle> {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/models/drum_pocket.step");
    let data = std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let read = camcraft_geometry::step::parse(&data, BUDGET, CHORD).unwrap_or_else(|e| panic!("the drum does not import: {e}"));
    assert!((read.chord_mm - CHORD).abs() < 1e-12, "the drum was meshed at {} mm", read.chord_mm);
    read.mesh.facets.to_vec()
}

/// The issue's operation: a D6 ball, 1.0 down, 1.2 over, nothing left.
/// The drum lies along X, so the window fields are stations (#4687).
fn drum_params() -> Pocket3DParams {
    Pocket3DParams { stepover: 1.2, stock_to_leave: 0.0, stepdown: 1.0, feed: 1200.0, plunge_feed: 300.0, helix_radius: 1.5, ..params(PocketStrategy::OffsetRings, 6.0, 100.0) }
}

/// A drum point's (azimuth from +Y toward +Z in degrees, radius).
fn round(q: Point3) -> (f64, f64) {
    (q.z.atan2(q.y).to_degrees().rem_euclid(360.0), q.y.hypot(q.z))
}

/// Is `q` in the drum's pocket, grown `by` on every side?
fn in_pocket(q: Point3, by: f64) -> bool {
    let (u, r) = round(q);
    let du = (by / r.max(1.0)).to_degrees();
    q.x.abs() < 15.0 + by && u > 50.0 - du && u < 130.0 + du && r > 22.0 - by
}

/// Is `q` inside the TRUE drum by more than `margin`: inside the D50 x 80
/// cylinder and outside the pocket, each by the margin?
fn in_drum(q: Point3, margin: f64) -> bool {
    q.x.abs() < 40.0 - margin && round(q).1 < 25.0 - margin && !in_pocket(q, margin)
}

/// #5794: the STEP drum's skin is unstructured (thousands of vertex
/// azimuths, every seam straddled by facets on dozens of columns), so no
/// seam angle passed the turned-seam law and the drum was refused though
/// 280 degrees of it are plain. The seam is now cut straight through the
/// plain band: the pocket is roughed to its floor, every tip under the
/// skin stands in the pocket, and no tip stands inside the part - about
/// the axis the wrap fits (microns off the drum's own, so the axis passes
/// through a cap facet beside the cap's centre vertex) and about the
/// drum's own axis stated, as a machine's rotary line states it.
#[test]
fn the_step_drum_with_a_wrapped_pocket_roughs_with_no_tip_in_the_part() {
    let f = drum();
    let columns = {
        let mut az: Vec<f64> = f.iter().flat_map(|t| [t.a, t.b, t.c]).filter(|q| round(*q).1 > 1e-6).map(|q| round(q).0).collect();
        az.sort_by(f64::total_cmp);
        az.dedup_by(|a, b| (*a - *b).abs() < 1e-4);
        az.len()
    };
    assert!(columns > 1000, "the fixture's mesh is structured ({columns} vertex azimuths): it no longer pins an unstructured seam");
    let own = axis::Axis { origin: Point3::new(0.0, 0.0, 0.0), dir: Point3::new(1.0, 0.0, 0.0) };
    for (name, wrap) in [
        ("fitted axis", rotary_offset_in(&f, None, &drum_params(), &control())),
        ("stated axis", rotary_offset_stated(&f, None, own, &drum_params(), &control(), RadialHeights::NONE)),
    ] {
        let t = wrap.unwrap_or_else(|e| panic!("{name}: the drum is refused: {e}"));
        assert!(t.all_finite(), "{name}: a non-finite move");
        let cuts = feeds(&t).count();
        assert!(cuts > 200, "{name}: only {cuts} cut moves");
        let inside = feeds(&t).filter(|m| in_drum(m.to, 0.05)).count();
        let low = feeds(&t).map(|m| round(m.to).1).fold(f64::INFINITY, f64::min);
        let astray = feeds(&t).filter(|m| round(m.to).1 < 24.9 && !in_pocket(m.to, 0.05)).count();
        println!("drum, {name}: {} facets, {columns} vertex azimuths, {cuts} cut moves, lowest tip r{low:.3}, {inside} tips inside, {astray} astray", f.len());
        assert_eq!(inside, 0, "{name}: cut tips inside the part");
        assert!(low < 22.3, "{name}: the pocket is not roughed to its floor (lowest tip r{low:.3})");
        assert_eq!(astray, 0, "{name}: tips under the skin outside the pocket");
    }
}

/// A bar of `n` columns whose rings are turned half a column against
/// each other, so every side facet leans across two columns and no seam
/// stands on two alike ones: rings at `z0` and `z1`, and with `flat` a
/// D-flat at depth `d` along `phi` over the stations `-8..8`.
fn twisted_bar(n: usize, z0: f64, z1: f64, flat: Option<(f64, f64)>) -> Vec<Triangle> {
    prism(&twisted_rings(n, z0, z1, flat, None))
}

/// [`twisted_bar`]'s rings; with `at`, the one cross-section at that
/// station instead (two neighbouring rings blended along their rungs).
fn twisted_rings(n: usize, z0: f64, z1: f64, flat: Option<(f64, f64)>, at: Option<f64>) -> Vec<Vec<Point3>> {
    let half = -std::f64::consts::PI / n as f64;
    let plain = |z: f64, tw: f64| turned(ring(n, z, None), tw);
    let rings = match flat {
        None => vec![plain(z0, 0.0), plain(z1, half)],
        Some((phi, d)) => {
            let fl = |z: f64| turned(ring(n, z, Some((phi - half, d))), half);
            // Each twisted band turns the same half column on: its section
            // is a convex polygon at every station.
            vec![plain(z0, 0.0), plain(-8.0, half), fl(-8.0), fl(8.0), plain(8.0, half), plain(z1, 2.0 * half)]
        }
    };
    let Some(z) = at else { return rings };
    // The band of rings the station lies in (a shoulder's two rings at
    // one station are no band).
    let pair = rings.windows(2).rfind(|w| w[0][0].z < w[1][0].z && z >= w[0][0].z && z <= w[1][0].z);
    let Some(w) = pair else { return Vec::new() };
    let k = (z - w[0][0].z) / (w[1][0].z - w[0][0].z);
    let mix = |a: Point3, b: Point3| Point3::new(a.x + (b.x - a.x) * k, a.y + (b.y - a.y) * k, z);
    // The section crosses each rung a[j]-b[j] and each diagonal a[j]-b[j+1].
    vec![(0..n).flat_map(|j| [mix(w[0][j], w[1][j]), mix(w[0][j], w[1][(j + 1) % n])]).collect()]
}

/// Is `q` inside the twisted bar by more than `margin`, read against the
/// true section of its station?
fn in_twisted(q: Point3, n: usize, z0: f64, z1: f64, flat: Option<(f64, f64)>, margin: f64) -> bool {
    let over_flat = flat.is_some() && q.z.abs() < 8.0;
    let sect = if over_flat { twisted_rings(n, z0, z1, flat, None).swap_remove(2) } else { twisted_rings(n, z0, z1, flat, Some(q.z)).pop().unwrap_or_default() };
    q.z > z0 && q.z < z1 && !sect.is_empty() && deep_inside(&sect, q, margin)
}

/// #5794 on a plain bar: twisted rings put four columns on every seam,
/// so the bar was refused naming a feature it does not have. It wraps,
/// with no tip inside the true section.
#[test]
fn a_plain_twisted_bar_wraps_with_no_tip_in_the_part() {
    let st = stock(6.5, -20.0, 20.0);
    let p = params(PocketStrategy::OffsetRings, 2.0, 12.0);
    for n in [16usize, 64] {
        let f = twisted_bar(n, -20.0, 20.0, None);
        let t = rotary_offset_in(&f, Some(&st), &p, &control()).unwrap_or_else(|e| panic!("n {n}: {e}"));
        assert!(t.all_finite(), "n {n}: a non-finite move");
        assert!(feeds(&t).count() > 50, "n {n}: too few cuts");
        let inside = feeds(&t).filter(|m| in_twisted(m.to, n, -20.0, 20.0, None, 0.05)).count();
        assert_eq!(inside, 0, "n {n}: cut tips inside the part");
    }
}

/// #5794 with a feature: a closed D-flat on a twisted bar, in the
/// placements PR #210's review gouged at (the flat on, beside and off the
/// default seam). The seam is cut in the round band away from the flat:
/// the flat's channel is roughed at the flat's own azimuth and no tip
/// stands inside the true section of its station.
#[test]
fn a_twisted_bar_with_a_flat_never_puts_a_tip_in_the_part() {
    let st = stock(6.5, -40.0, 40.0);
    let half = std::f64::consts::FRAC_PI_2;
    let mut wrapped = 0usize;
    for n in [16usize, 64] {
        for tool in [2.0, 0.8] {
            let p = params(PocketStrategy::OffsetRings, tool, 12.0);
            for phi in [-half - 0.4, -half + 0.4, -half, -half + std::f64::consts::PI / n as f64, 0.0, half, 2.3] {
                let flat = Some((phi, 3.5));
                let f = twisted_bar(n, -40.0, 40.0, flat);
                let t = rotary_offset_in(&f, Some(&st), &p, &control()).unwrap_or_else(|e| panic!("n {n} D{tool} phi {phi:.3}: {e}"));
                let inside = feeds(&t).filter(|m| in_twisted(m.to, n, -40.0, 40.0, flat, 0.05)).count();
                let low = feeds(&t).map(|m| m.to.x.hypot(m.to.y)).fold(f64::INFINITY, f64::min);
                println!("n {n} D{tool} phi {phi:.3}: {} cut moves, lowest tip r{low:.3}, {inside} tips inside", feeds(&t).count());
                assert_eq!(inside, 0, "n {n} D{tool} phi {phi:.3}: cut tips inside the part");
                assert!(low < 4.5, "n {n} D{tool} phi {phi:.3}: the flat's channel is not roughed (lowest tip r{low:.3})");
                let reach = (3.5 / RAD).acos();
                for m in feeds(&t).filter(|m| m.to.x.hypot(m.to.y) < 5.5) {
                    let off = (m.to.y.atan2(m.to.x) - phi).rem_euclid(TAU);
                    assert!(off.min(TAU - off) < reach, "n {n} D{tool} phi {phi:.3}: a channel tip at {:?} stands off the flat", m.to);
                }
                wrapped += 1;
            }
        }
    }
    assert_eq!(wrapped, 28, "every placement, either tool, either column count, roughs");
}

/// A groove all the way round a twisted bar: every meridian section
/// crosses the groove's floor, which is neither the outer skin nor a
/// face at one station, so no seam is cut and the wrap refuses by name -
/// a curtain under a section through the groove is not pinned safe.
#[test]
fn a_groove_all_the_way_round_a_twisted_bar_is_still_refused_by_name() {
    let n = 64;
    let half = -std::f64::consts::PI / n as f64;
    let at = |z: f64, rho: f64, tw: f64| turned(ring(n, z, None), tw).into_iter().map(|q| Point3::new(q.x * rho / RAD, q.y * rho / RAD, z)).collect::<Vec<_>>();
    let f = prism(&[at(-20.0, RAD, 0.0), at(-6.0, RAD, half), at(-6.0, 4.5, half), at(6.0, 4.5, 0.0), at(6.0, RAD, 0.0), at(20.0, RAD, half)]);
    let p = params(PocketStrategy::OffsetRings, 2.0, 12.0);
    match rotary_offset_in(&f, Some(&stock(6.5, -20.0, 20.0)), &p, &control()) {
        Ok(_) => panic!("a bar grooved all the way round wrapped: pin what it cuts before accepting that"),
        Err(e) => {
            let msg = e.to_string();
            assert!(msg.contains(SEAM_REFUSAL) && msg.contains("all the way round"), "refused, but not by name: {msg}");
        }
    }
}
