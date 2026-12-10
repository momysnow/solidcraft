//! #1196: the land model - a 3D finish over a plate with bolt holes,
//! planned on a drive surface whose closed openings are lidded, flies
//! over the holes instead of diving down their walls, and is still
//! judged against the REAL plate.
//!
//! Gate map (#1196): covers camcraft_motion::finishing3d (fill).

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::finishing3d::{
    fill_openings, parallel, waterline, Finish3DParams, FinishPattern,
};
use camcraft_motion::geometry::{Point3, Triangle};

const R: f64 = 1.5; // a 3 mm ball, as in the report
const TOL: f64 = 0.05;
const TOP: f64 = 8.0;

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn quad(out: &mut Vec<Triangle>, p: [Point3; 4]) {
    out.push(Triangle::new(p[0], p[1], p[2]));
    out.push(Triangle::new(p[0], p[2], p[3]));
}

/// A stepped block on an XY grid of cells: each cell stands to its
/// height (`None` = through), with top, bottom and every wall where a
/// neighbour (or the outside) stands lower.
fn block(xs: &[f64], ys: &[f64], h: &dyn Fn(usize, usize) -> Option<f64>) -> Vec<Triangle> {
    let (nx, ny) = (xs.len() - 1, ys.len() - 1);
    let at = |i: isize, j: isize| {
        if i < 0 || j < 0 || i >= nx as isize || j >= ny as isize {
            None
        } else {
            h(i as usize, j as usize)
        }
    };
    let mut f = Vec::new();
    for j in 0..ny {
        for i in 0..nx {
            let Some(z) = h(i, j) else { continue };
            let (x0, x1, y0, y1) = (xs[i], xs[i + 1], ys[j], ys[j + 1]);
            quad(&mut f, [p3(x0, y0, z), p3(x1, y0, z), p3(x1, y1, z), p3(x0, y1, z)]);
            quad(&mut f, [p3(x0, y0, 0.0), p3(x0, y1, 0.0), p3(x1, y1, 0.0), p3(x1, y0, 0.0)]);
            let (ii, jj) = (i as isize, j as isize);
            let sides = [
                (at(ii - 1, jj), [p3(x0, y1, 0.0), p3(x0, y0, 0.0)]),
                (at(ii + 1, jj), [p3(x1, y0, 0.0), p3(x1, y1, 0.0)]),
                (at(ii, jj - 1), [p3(x0, y0, 0.0), p3(x1, y0, 0.0)]),
                (at(ii, jj + 1), [p3(x1, y1, 0.0), p3(x0, y1, 0.0)]),
            ];
            for (n, [a, b]) in sides {
                let lo = n.unwrap_or(0.0);
                if lo < z {
                    let (a0, b0) = (p3(a.x, a.y, lo), p3(b.x, b.y, lo));
                    quad(&mut f, [a0, b0, p3(b.x, b.y, z), p3(a.x, a.y, z)]);
                }
            }
        }
    }
    f
}

/// 40 x 20 x 8 plate, two 3.4 mm square through holes centred at
/// (10, 10) and (30, 10) - a 3 mm ball fits inside each.
fn holed_plate() -> Vec<Triangle> {
    let xs = [0.0, 8.3, 11.7, 28.3, 31.7, 40.0];
    let ys = [0.0, 8.3, 11.7, 20.0];
    block(&xs, &ys, &|i, j| (!(j == 1 && (i == 1 || i == 3))).then_some(TOP))
}

/// Same plate with one 3.4 mm blind pocket (floor at z 4) at (10, 10).
fn pocketed_plate() -> Vec<Triangle> {
    let xs = [0.0, 8.3, 11.7, 40.0];
    let ys = [0.0, 8.3, 11.7, 20.0];
    block(&xs, &ys, &|i, j| Some(if i == 1 && j == 1 { 4.0 } else { TOP }))
}

/// A 3.4 mm slot running the plate's full width: open to the edge.
fn slotted_plate() -> Vec<Triangle> {
    let xs = [0.0, 18.3, 21.7, 40.0];
    let ys = [0.0, 20.0];
    block(&xs, &ys, &|i, _| Some(if i == 1 { 4.0 } else { TOP }))
}

/// A 40 x 20 plate whose roof is ONE plane falling 0.182 mm per mm in
/// x, with a rectangular pocket (floor z 4) from (10, 9) to (20, 11).
/// The rim's sampled heights span about 1.9 mm - just under the
/// smooth lid's 2 mm reach, so this fixture exercises the smooth fit
/// at its span gate, and the plane's own continuation past the last
/// sampled anchor stands above the rim's highest anchor unless the
/// upper clamp holds it.
fn tilted_roof_plate() -> Vec<Triangle> {
    let roof = |x: f64| 8.4 - 0.182 * x;
    let mut f = Vec::new();
    // The roof: four strips around the pocket, all on the one plane.
    for (x0, x1, y0, y1) in
        [(0.0, 10.0, 0.0, 20.0), (20.0, 40.0, 0.0, 20.0), (10.0, 20.0, 0.0, 9.0), (10.0, 20.0, 11.0, 20.0)]
    {
        quad(
            &mut f,
            [
                p3(x0, y0, roof(x0)),
                p3(x1, y0, roof(x1)),
                p3(x1, y1, roof(x1)),
                p3(x0, y1, roof(x0)),
            ],
        );
    }
    // The pocket's floor and its four walls, up to the roof's edge.
    quad(&mut f, [p3(10.0, 9.0, 4.0), p3(20.0, 9.0, 4.0), p3(20.0, 11.0, 4.0), p3(10.0, 11.0, 4.0)]);
    quad(&mut f, [p3(10.0, 9.0, 4.0), p3(10.0, 11.0, 4.0), p3(10.0, 11.0, roof(10.0)), p3(10.0, 9.0, roof(10.0))]);
    quad(&mut f, [p3(20.0, 9.0, 4.0), p3(20.0, 11.0, 4.0), p3(20.0, 11.0, roof(20.0)), p3(20.0, 9.0, roof(20.0))]);
    quad(&mut f, [p3(10.0, 9.0, 4.0), p3(20.0, 9.0, 4.0), p3(20.0, 9.0, roof(20.0)), p3(10.0, 9.0, roof(10.0))]);
    quad(&mut f, [p3(10.0, 11.0, 4.0), p3(20.0, 11.0, 4.0), p3(20.0, 11.0, roof(20.0)), p3(10.0, 11.0, roof(10.0))]);
    // The underside and the four side walls (their top edges on the
    // roof's own plane).
    quad(&mut f, [p3(0.0, 0.0, 0.0), p3(40.0, 0.0, 0.0), p3(40.0, 20.0, 0.0), p3(0.0, 20.0, 0.0)]);
    quad(&mut f, [p3(0.0, 0.0, 0.0), p3(0.0, 20.0, 0.0), p3(0.0, 20.0, roof(0.0)), p3(0.0, 0.0, roof(0.0))]);
    quad(&mut f, [p3(40.0, 0.0, 0.0), p3(40.0, 20.0, 0.0), p3(40.0, 20.0, roof(40.0)), p3(40.0, 0.0, roof(40.0))]);
    quad(&mut f, [p3(0.0, 0.0, 0.0), p3(40.0, 0.0, 0.0), p3(40.0, 0.0, roof(40.0)), p3(0.0, 0.0, roof(0.0))]);
    quad(&mut f, [p3(0.0, 20.0, 0.0), p3(40.0, 20.0, 0.0), p3(40.0, 20.0, roof(40.0)), p3(0.0, 20.0, roof(0.0))]);
    f
}

fn fp(pattern: FinishPattern) -> Finish3DParams {
    Finish3DParams {
        gap_link: camcraft_motion::finishing3d::GapLink::Jump,
        pattern,
        stepover: None,
        tool_diameter: 2.0 * R,
        tolerance: TOL,
        chord_tolerance: None,
        clearance_z: 20.0,
        retract_z: None,
        top_z: TOP,
        bottom_z: 0.0,
        feed: 500.0,
        plunge_feed: 100.0,
        climb: true,
        ramp: false,
        min_step: None,
        ramp_angle: 45.0,
        entry_ramp: false,
        steep_stepover: None,
        pencil_reference: None,
        waterlines: true,
    }
}

/// Within half a millimetre of a hole's axis: no ball resting on the
/// rim reaches here at the top's height.
fn centre(q: Point3) -> bool {
    [10.0, 30.0].iter().any(|cx| (q.x - cx).abs() < 0.5 && (q.y - 10.0).abs() < 0.5)
}

fn in_hole(q: Point3) -> bool {
    [10.0, 30.0].iter().any(|cx| (q.x - cx).abs() < 1.7 && (q.y - 10.0).abs() < 1.7)
}

/// Feed endpoints and midpoints - every place the tip is promised.
fn tips(t: &Toolpath) -> Vec<Point3> {
    t.moves
        .iter()
        .filter(|m| matches!(m.kind, MoveKind::Feed))
        .flat_map(|m| {
            let mid = p3(0.5 * (m.from.x + m.to.x), 0.5 * (m.from.y + m.to.y), 0.5 * (m.from.z + m.to.z));
            [m.from, m.to].into_iter().chain(m.arc.is_none().then_some(mid))
        })
        .collect()
}

/// Ericson's closest point on a triangle, distance only.
fn pt_tri(p: Point3, t: &Triangle) -> f64 {
    let (ab, ac, ap) = (t.b - t.a, t.c - t.a, p - t.a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    let n = |u: Point3| u.dot(u).sqrt();
    let ax = |o: Point3, u: Point3, s: f64| p3(o.x + u.x * s, o.y + u.y * s, o.z + u.z * s);
    if d1 <= 0.0 && d2 <= 0.0 {
        return n(ap);
    }
    let bp = p - t.b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return n(bp);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return n(p - ax(t.a, ab, d1 / (d1 - d3)));
    }
    let cp = p - t.c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return n(cp);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return n(p - ax(t.a, ac, d2 / (d2 - d6)));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return n(p - ax(t.b, t.c - t.b, (d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    let den = 1.0 / (va + vb + vc);
    n(p - ax(ax(t.a, ab, vb * den), ac, vc * den))
}

/// The deepest bite of the ball into `model` over the path's tips.
fn deepest_bite(t: &Toolpath, model: &[Triangle]) -> f64 {
    tips(t)
        .into_iter()
        .map(|q| {
            let c = p3(q.x, q.y, q.z + R);
            let d = model.iter().map(|f| pt_tri(c, f)).fold(f64::INFINITY, f64::min);
            R - d
        })
        .fold(f64::NEG_INFINITY, f64::max)
}

fn sink(t: &Toolpath, dz: f64) -> Toolpath {
    let mut s = t.clone();
    for m in &mut s.moves {
        m.from.z -= dz;
        m.to.z -= dz;
    }
    s
}

#[test]
fn land_finish_flies_over_the_bolt_holes_and_verifies_on_the_real_plate() {
    let plate = holed_plate();
    let filled = fill_openings(&plate, 5.0, TOL).expect("fill");
    assert_eq!(filled.openings, 2, "both bolt holes are closed openings");
    assert_eq!(&filled.facets[..plate.len()], &plate[..], "the model is kept, untouched and first");
    assert!(filled.note(5.0).starts_with("land: 2 closed opening(s)"), "{}", filled.note(5.0));
    for pattern in [FinishPattern::Waterline, FinishPattern::Parallel] {
        let make = |f: &[Triangle]| match pattern {
            FinishPattern::Waterline => waterline(f, &fp(pattern)),
            _ => parallel(f, &fp(pattern)),
        };
        let land = make(&filled.facets).expect("land path");
        let dive = tips(&land).into_iter().filter(|q| in_hole(*q) && q.z < TOP - TOL).count();
        assert_eq!(dive, 0, "{pattern:?}: no wall dive with the fill on");
        // The verdict reads the real plate, not the lids.
        let bite = deepest_bite(&land, &plate);
        assert!(bite <= TOL, "{pattern:?}: the land path bites the real plate by {bite}");
        // And a real gouge under the land is still convicted on it.
        let sunk = deepest_bite(&sink(&land, 0.5), &plate);
        assert!(sunk > 0.4, "{pattern:?}: a sunk land path must be convicted, bite {sunk}");
    }
    // The raster crosses each mouth uninterrupted at the land, where
    // the plain finish breaks its lines over the holes.
    let over = |t: &Toolpath| {
        tips(t).into_iter().filter(|q| centre(*q) && (q.z - TOP).abs() <= TOL).count()
    };
    let on = parallel(&filled.facets, &fp(FinishPattern::Parallel)).expect("land path");
    let off = parallel(&plate, &fp(FinishPattern::Parallel)).expect("plain path");
    assert!(over(&on) > 0, "the land raster must fly over the mouths");
    assert_eq!(over(&off), 0, "the plain finish is the model's own surface");
}

#[test]
fn a_blind_pocket_is_lidded_and_a_gouge_into_its_floor_is_convicted() {
    let plate = pocketed_plate();
    let filled = fill_openings(&plate, 5.0, TOL).expect("fill");
    assert_eq!(filled.openings, 1);
    let land = parallel(&filled.facets, &fp(FinishPattern::Parallel)).expect("land path");
    assert!(deepest_bite(&land, &plate) <= TOL);
    // Off, the ball goes down to the pocket floor; on, it never does.
    let deep = |t: &Toolpath| tips(t).into_iter().any(|q| in_hole(q) && q.z < TOP - 1.0);
    let off = parallel(&plate, &fp(FinishPattern::Parallel)).expect("plain path");
    assert!(deep(&off), "the plain finish dives to the pocket floor");
    assert!(!deep(&land), "the land finish never descends into the pocket");
    // A plunge planted over the pocket down past its floor: the lid
    // would hide it from a drive-surface judge; the real one sees it.
    let mut planted = land.clone();
    let at = p3(10.0, 10.0, TOP);
    planted.moves.push(camcraft_motion::cl::Move::new(MoveKind::Feed, at, p3(10.0, 10.0, 3.0), Some(100.0)));
    assert!(deepest_bite(&planted, &plate) > 0.9, "the floor gouge must be convicted");
}

#[test]
fn an_opening_wider_than_the_width_or_open_to_the_edge_is_not_filled() {
    let plate = holed_plate();
    let narrow = fill_openings(&plate, 3.0, TOL).expect("fill");
    assert_eq!(narrow.openings, 0, "a 3 mm disk enters a 3.4 mm hole");
    assert_eq!(narrow.facets, plate, "nothing filled means the model alone");
    let slot = slotted_plate();
    let open = fill_openings(&slot, 10.0, TOL).expect("fill");
    assert_eq!(open.openings, 0, "a slot running out to the edge is open");
}

#[test]
fn nonsense_widths_are_refused_by_name() {
    let plate = holed_plate();
    for w in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let e = fill_openings(&plate, w, TOL).expect_err("refused");
        assert!(format!("{e:?}").contains("fill-openings width"), "{e:?}");
    }
    let e = fill_openings(&plate, 1e-4, TOL).expect_err("too fine");
    assert!(format!("{e:?}").contains("too fine"), "{e:?}");
    assert!(fill_openings(&[], 5.0, TOL).is_err());
}


/// #1196 review: Flow honours the lids. Its seeds and march ground
/// every column on the same ball support as Parallel (`plunge_support`
/// over every facet it is given) and its flanks ride the waterline
/// rings, so on the land drive it never descends into a lidded pocket,
/// unlike Pencil/Corner, whose crease walk the app refuses with the
/// fill on. Off, the same pass reaches the pocket floor. The pocket is
/// 8 mm square (floor z 4), wide enough for flow's lines to land on
/// its floor; the 10 mm width lids it.
#[test]
fn flow_honours_the_lids_and_never_descends_into_a_lidded_pocket() {
    use camcraft_motion::multiaxis::flow3d;
    let xs = [0.0, 6.0, 14.0, 40.0];
    let ys = [0.0, 6.0, 14.0, 20.0];
    let plate = block(&xs, &ys, &|i, j| Some(if i == 1 && j == 1 { 4.0 } else { TOP }));
    let filled = fill_openings(&plate, 10.0, TOL).expect("fill");
    assert_eq!(filled.openings, 1);
    let deep = |t: &Toolpath| {
        tips(t).into_iter().any(|q| (q.x - 10.0).abs() < 4.0 && (q.y - 10.0).abs() < 4.0 && q.z < TOP - 1.0)
    };
    let off = flow3d(&plate, &fp(FinishPattern::Flow)).expect("plain flow");
    assert!(deep(&off), "the plain flow reaches the pocket floor");
    let land = flow3d(&filled.facets, &fp(FinishPattern::Flow)).expect("land flow");
    assert!(!deep(&land), "the land flow never descends into the lidded pocket");
    assert!(deepest_bite(&land, &plate) <= TOL, "the land flow verifies on the real plate");
}

#[test]
fn the_note_says_so_when_nothing_was_filled() {
    let plate = holed_plate();
    let narrow = fill_openings(&plate, 3.0, TOL).expect("fill");
    assert_eq!(narrow.openings, 0);
    let n = narrow.note(3.0);
    assert!(n.contains("no closed opening narrower than 3 mm found") && !n.contains("flown over"), "{n}");
}

/// FNV-1a over the moves at a 1e-6 lattice: the program, portable
/// across platforms' libm (rotary_adaptive's scheme). The #5587 digests
/// are recorded in the PR body, not pinned here: the smooth lid's
/// program is a behaviour change by design.
fn digest(t: &Toolpath) -> (usize, u64) {
    let q = |v: f64| (v * 1e6).round() as i64;
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for m in &t.moves {
        let s = format!(
            "{:?}{:?}{:?}{:?}{:?}",
            m.kind,
            [q(m.from.x), q(m.from.y), q(m.from.z)],
            [q(m.to.x), q(m.to.y), q(m.to.z)],
            m.feed.map(q),
            m.arc.is_some()
        );
        for b in s.bytes() {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    }
    (t.moves.len(), h)
}

/// The lid's height at `(x, y)`: barycentric over the lid triangle
/// whose XY shadow holds the point.
fn lid_z_at(lid: &[Triangle], x: f64, y: f64) -> f64 {
    for f in lid {
        let det = (f.b.x - f.a.x) * (f.c.y - f.a.y) - (f.c.x - f.a.x) * (f.b.y - f.a.y);
        if det.abs() < 1e-12 {
            continue;
        }
        let u = ((f.b.x - x) * (f.c.y - y) - (f.c.x - x) * (f.b.y - y)) / det;
        let v = ((f.c.x - x) * (f.a.y - y) - (f.a.x - x) * (f.c.y - y)) / det;
        let w = 1.0 - u - v;
        if u >= -1e-9 && v >= -1e-9 && w >= -1e-9 {
            return u * f.a.z + v * f.b.z + w * f.c.z;
        }
    }
    f64::NAN
}

/// The land model's churn (#1286) and its #5587 answer: the roof is
/// not flat - it falls 0.01 mm per mm over every opening - so the
/// closing's lid levels are not equal across one lid. The old answer
/// flattened the lid to ONE plane (the highest closing), which planes
/// OFF the roof's own descent; the per-cell levels before it tiled the
/// lid as steps, and a ball crossing a step edge seats on neither
/// plane: support goes None there and every step costs a retract and
/// a plunge. The smooth lid answers the churn with a fit: the lid over
/// a pocket under the descending roof must RIDE the roof - not one
/// plane, never below the rim's lowest sampled height, and back on the
/// sampled surface where the rim is sampled (C0 to the sampling).
#[test]
fn a_pocket_under_a_descending_roof_gets_a_lid_smooth_with_the_roof() {
    let xs: Vec<f64> = (0..=20).map(|i| 2.0 * i as f64).collect();
    let ys = [0.0, 9.0, 11.0, 20.0];
    let plate = block(&xs, &ys, &|i, j| {
        Some(if i == 5 && j == 1 {
            4.0
        } else {
            8.0 - 0.01 * 2.0 * i as f64
        })
    });
    let roof = |x: f64| 8.0 - 0.01 * x;
    let filled = fill_openings(&plate, 5.0, TOL).expect("fill");
    assert_eq!(filled.openings, 1, "the pocket is closed under its roof, stepped or not");
    assert_eq!(filled.flat_lids, 0, "the rim's height span fits the smooth lid's reach");
    let lid = &filled.facets[plate.len()..];
    let (lo, hi) = lid.iter().flat_map(|f| [f.a.z, f.b.z, f.c.z]).fold(
        (f64::INFINITY, f64::NEG_INFINITY),
        |(lo, hi), z| (lo.min(z), hi.max(z)),
    );
    assert!(
        hi - lo > 0.005,
        "the lid must ride the roof's descent, not one plane: {lo}..{hi}"
    );
    // The rim's sampled envelope (the upper clamp): the rim walk
    // samples the cells one ring out of the footprint - here the block
    // cells at Chebyshev distance 1 from the pocket - and the lid may
    // not stand above the highest of them either: a lid above the rim
    // sends the ball through air above the part.
    let h =
        |i: usize, j: usize| if i == 5 && j == 1 { 4.0 } else { 8.0 - 0.01 * 2.0 * i as f64 };
    let envelope = (4..=6)
        .flat_map(|i| (0..=2).map(move |j| (i, j)))
        .fold(f64::NEG_INFINITY, |m, (i, j)| {
            if (i, j) == (5, 1) { m } else { m.max(h(i, j)) }
        });
    for z in lid.iter().flat_map(|f| [f.a.z, f.b.z, f.c.z]) {
        assert!(
            z >= 7.88 - 1e-9,
            "the lid never dips below the rim's lowest sampled height, at {z}"
        );
        assert!(
            z <= envelope + 1e-9,
            "the lid never stands above the rim's sampled envelope {envelope}, at {z}"
        );
    }
    // The roof IS the plane 8 - 0.01 x, stepped 0.02 at the model
    // cells' edges; the fit interpolates the rim samples on it, so the
    // lid holds the plane (and the rim's sampled heights - C0 to the
    // sampling) within the step and the rim floor's own reach.
    for f in lid {
        for q in [f.a, f.b, f.c] {
            assert!(
                (q.z - roof(q.x)).abs() <= 0.03,
                "the lid departs the roof it continues: at x {} the lid stands {} against {}",
                q.x,
                q.z,
                roof(q.x)
            );
        }
    }
    let land = parallel(&filled.facets, &fp(FinishPattern::Parallel)).expect("land path");
    assert!(
        !tips(&land).into_iter().any(|q| (q.x - 11.0).abs() < 1.0 && (q.y - 10.0).abs() < 1.0 && q.z < TOP - 1.0),
        "the land never descends into the pocket"
    );
    assert!(deepest_bite(&land, &plate) <= TOL, "the land verifies on the real roof");
    // #2431's law, now over a curved lid: no retract or plunge inside
    // the opening's span.
    let picks = land
        .moves
        .iter()
        .filter(|m| matches!(m.kind, MoveKind::Rapid | MoveKind::Plunge))
        .filter(|m| (m.to.x - 11.0).abs() < 1.0 && (m.to.y - 10.0).abs() < 1.0)
        .count();
    assert_eq!(picks, 0, "no pick over the pocket's span on the smooth lid");
    // C0 at the rim: over a sampled rim cell's centre the lid surface
    // re-reads the sampled height. The samples sit on the roof (the
    // model cell containing x stands at its height there), so the lid
    // must come back to them across the mesh.
    for x in [10.0, 11.0, 12.0] {
        let z = 8.0 - 0.01 * (x / 2.0_f64).floor() * 2.0;
        let zl = lid_z_at(lid, x, 10.0);
        assert!((zl - z).abs() <= 0.03, "C0 at ({x}, 10): lid {zl} against the sampled {z}");
    }
    println!("AFTER(5587) parallel-over-smooth-lid digest {:?}", digest(&land));
}

/// #5587's stated fallback: a rim whose sampled heights span past the
/// smooth lid's stated reach (2 mm - here a pocket at the foot of a
/// 3 mm cliff) keeps the flat lid at the opening's highest closed
/// level, exactly as the fill always lidded, and the note names it.
#[test]
fn a_rim_taller_than_the_smooth_lids_reach_keeps_the_flat_lid() {
    let xs: Vec<f64> = (0..=8).map(|i| 4.0 * i as f64).collect();
    let ys = [0.0, 9.0, 11.0, 20.0];
    let plate = block(&xs, &ys, &|i, j| {
        Some(match (i, j) {
            (4, 1) => 2.0,
            _ if i >= 4 => 5.0,
            _ => 8.0,
        })
    });
    let filled = fill_openings(&plate, 5.0, TOL).expect("fill");
    assert_eq!(filled.openings, 1, "the pocket at the cliff's foot is a closed opening");
    assert_eq!(filled.flat_lids, 1, "the rim spans the 3 mm cliff: past the fit's reach");
    let mut zs: Vec<f64> = filled.facets[plate.len()..]
        .iter()
        .flat_map(|f| [f.a.z, f.b.z, f.c.z])
        .collect();
    zs.sort_by(|a, b| a.total_cmp(b));
    zs.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    assert_eq!(zs.len(), 1, "one lid, one plane - the fallback is the fill's old lid: {zs:?}");
    assert!((zs[0] - 8.0).abs() < 1e-9, "the plane rides the rim's highest closed level: {}", zs[0]);
    assert!(filled.note(5.0).contains("kept the flat lid"), "{}", filled.note(5.0));
    let land = parallel(&filled.facets, &fp(FinishPattern::Parallel)).expect("land path");
    assert!(
        !tips(&land).into_iter().any(|q| (q.x - 18.0).abs() < 1.0 && (q.y - 10.0).abs() < 1.0 && q.z < 5.0),
        "the flat fallback still lids the pocket"
    );
    assert!(deepest_bite(&land, &plate) <= TOL, "the fallback verifies on the real part");
}

/// #5587's reach, at its edge: a rim whose sampled heights span just
/// under the 2 mm fallback line (about 1.9 mm here) keeps the smooth
/// lid, not the flat fallback, and the smooth lid stays inside the
/// rim's sampled envelope at BOTH ends. The upper bound is the pin:
/// the fitted plane's own continuation past the last sampled anchor
/// would stand above the rim's high anchor at the lid's outer
/// vertices - the ball would ride in air above the part - and only the
/// envelope clamp holds it down.
#[test]
fn a_rim_span_just_under_the_smooth_lids_reach_keeps_the_smooth_lid() {
    let plate = tilted_roof_plate();
    let roof = |x: f64| 8.4 - 0.182 * x;
    let filled = fill_openings(&plate, 5.0, TOL).expect("fill");
    assert_eq!(filled.openings, 1, "the pocket under the tilted roof is a closed opening");
    assert_eq!(
        filled.flat_lids, 0,
        "the rim's 1.9 mm span stays inside the 2 mm reach: the smooth lid, not the fallback"
    );
    let lid = &filled.facets[plate.len()..];
    // The rim's sampled envelope. The land grid's cell is half the
    // fill width over 6 cells per radius (5/12 mm here), and the lid
    // covers the footprint plus its one-cell ring, so the ring's
    // outermost sampled anchors sit half a cell inside the lid's own
    // XY bounds; on this falling plane those two anchors carry the
    // rim's whole sampled envelope.
    let s = 2.5 / 6.0;
    let (lx0, lx1) = lid.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), f| {
        (
            a.min(f.a.x).min(f.b.x).min(f.c.x),
            b.max(f.a.x).max(f.b.x).max(f.c.x),
        )
    });
    let cols = ((lx1 - lx0) / s).round();
    assert!(
        (lx1 - lx0 - cols * s).abs() < 1e-9 && cols >= 2.0,
        "the lid spans whole grid cells: {} against cell {s}",
        lx1 - lx0
    );
    let (lo_env, hi_env) = (roof(lx1 - 0.5 * s), roof(lx0 + 0.5 * s));
    assert!(
        hi_env - lo_env > 1.5 && hi_env - lo_env < 2.0,
        "the rim spans just under the fallback line, not at it: {:.3}",
        hi_env - lo_env
    );
    let (mut lo_lid, mut hi_lid) = (f64::INFINITY, f64::NEG_INFINITY);
    for f in lid {
        for q in [f.a, f.b, f.c] {
            assert!(
                q.z >= lo_env - 1e-9,
                "the lid never dips below the rim's lowest sampled height {lo_env}, at {}",
                q.z
            );
            assert!(
                q.z <= hi_env + 1e-9,
                "the lid never stands above the rim's sampled envelope {hi_env}, at {}",
                q.z
            );
            lo_lid = lo_lid.min(q.z);
            hi_lid = hi_lid.max(q.z);
            // The roof IS the plane 8.4 - 0.182 x; the fit reproduces
            // it exactly at the sampled anchors (and everywhere: an
            // interpolating TPS reproduces affine data). The band
            // clamp's own hold at the envelope is the largest allowed
            // departure: the lid's outer vertices sit half a grid cell
            // past the last sampled anchor, where the raw plane would
            // stand about 0.04 above the rim's high anchor.
            assert!(
                (q.z - roof(q.x)).abs() <= 0.05,
                "the lid departs the roof plane it continues: at x {} the lid stands {} against {}",
                q.x,
                q.z,
                roof(q.x)
            );
        }
    }
    // The smoothness pin (#5694 review, SHOULD-FIX at `lid.rs:257`):
    // near the rim's LOW edge the lid must not sag below the roof
    // plane. The dropped near-rim clamp pulled interior vertices up to
    // 1.5 cells inside the low edge down to the low anchor's level -
    // about 0.11 mm below the plane here - and jumped back to the fit
    // past two cells; the band clamp holds nothing down in the
    // interior, so the fit shows everywhere.
    for cells in [1.5, 2.5] {
        let x = 20.0 - cells * s;
        let z = lid_z_at(lid, x, 10.0);
        assert!(z.is_finite(), "the lid covers the opening's interior at x {x}");
        assert!(
            z >= roof(x) - 0.05,
            "the lid sags below the roof plane near the low edge: {z} against {} at x {x}",
            roof(x)
        );
    }
    assert!(
        hi_lid - lo_lid > 1.0,
        "the lid rides the roof's descent, not one plane: {lo_lid}..{hi_lid}"
    );
    let land = parallel(&filled.facets, &fp(FinishPattern::Parallel)).expect("land path");
    assert!(
        !tips(&land).into_iter().any(|q| (q.x - 15.0).abs() < 1.0 && (q.y - 10.0).abs() < 1.0 && q.z < 4.5),
        "the land never descends into the pocket"
    );
    assert!(deepest_bite(&land, &plate) <= TOL, "the land verifies on the real tilted roof");
    println!(
        "AFTER(5587) parallel-over-tilted-roof-lid digest {:?}",
        digest(&land)
    );
}

/// The overshoot pin (#5694 review): between two rim anchors of
/// DIFFERENT heights the lid may not stand above the higher anchor's
/// height along the span between them. The rim here reads two wide
/// terraces - 8.0 left of the step, 6.3 right of it (1.7 mm span,
/// inside the smooth lid's reach) - with the pocket straddling the
/// step, so the ring's anchors step 8.0 -> 6.3 across the rim's front
/// edge, and the envelope clamp holds every lid vertex at or under the
/// rim while the lid still reaches the rim's high level where the fit
/// itself does.
#[test]
fn between_two_rim_anchors_of_different_heights_the_lid_stays_under_the_higher() {
    let xs: Vec<f64> = (0..=20).map(|i| 2.0 * i as f64).collect();
    let ys = [0.0, 9.0, 11.0, 20.0];
    // Two wide terraces - 8.0 left of x = 20, 6.3 right of it - with a
    // 4 mm pocket (floor z 4) straddling the step, from (18, 9) to
    // (22, 11). The terraces are far wider than the closing's disk, so
    // neither reads as an opening of its own.
    let plate = block(&xs, &ys, &|i, j| {
        Some(if (9..=10).contains(&i) && j == 1 {
            4.0
        } else if i < 10 {
            8.0
        } else {
            6.3
        })
    });
    let filled = fill_openings(&plate, 5.0, TOL).expect("fill");
    assert_eq!(filled.openings, 1, "the pocket at the step's foot is the one closed opening");
    assert_eq!(
        filled.flat_lids, 0,
        "the rim's 1.7 mm span keeps the smooth lid, not the fallback"
    );
    let lid = &filled.facets[plate.len()..];
    // The rim's sampled envelope: the samples read only 8.0 and 6.3.
    for z in lid.iter().flat_map(|f| [f.a.z, f.b.z, f.c.z]) {
        assert!(
            ((6.3 - 1e-9)..=(8.0 + 1e-9)).contains(&z),
            "the lid stays inside the rim's sampled envelope 6.3..8.0, at {z}"
        );
    }
    // The span between the high anchor and its low neighbour, along
    // the boundary-parallel line they share: the ring row one cell out
    // below the pocket's front edge, and the two anchors either side
    // of the terrace step at x = 20 - half a grid cell each way.
    let s = 2.5 / 6.0;
    let ly0 = lid.iter().fold(f64::INFINITY, |a, f| {
        a.min(f.a.y).min(f.b.y).min(f.c.y)
    });
    let y_line = ly0 + 0.5 * s; // the front ring row's centre
    let (xa, xb) = (20.0 - 0.5 * s, 20.0 + 0.5 * s); // the two anchors' centres
    let mut samples = 0;
    let mut x = xa;
    while x <= xb + 1e-9 {
        let z = lid_z_at(lid, x, y_line);
        assert!(z.is_finite(), "the lid covers the rim line at x {x}");
        assert!(
            z <= 8.0 + 1e-9,
            "the lid overshoots the higher anchor between rim anchors: {z} at x {x}"
        );
        x += 0.01;
        samples += 1;
    }
    assert!(samples >= 10, "the pin sampled the span, {samples} points");
    let land = parallel(&filled.facets, &fp(FinishPattern::Parallel)).expect("land path");
    assert!(
        !tips(&land)
            .into_iter()
            .any(|q| (q.x - 20.0).abs() < 1.0 && (q.y - 10.0).abs() < 1.0 && q.z < 4.5),
        "the land never descends into the pocket"
    );
    assert!(deepest_bite(&land, &plate) <= TOL, "the land verifies on the real stepped roof");
}


/// #5587's hard law, pinned mutation-style: pull the smooth lid down
/// past the rim it must never cross, and the ride across the opening
/// at the lid's own height becomes a gouge at the edge - the verdict
/// against the real plate must convict it, never pass it silently.
/// The planner itself never takes the invite: its own path on the
/// sunk drive still verifies on the real plate.
#[test]
fn a_lid_pulled_below_the_rim_is_convicted() {
    let plate = pocketed_plate();
    let filled = fill_openings(&plate, 5.0, TOL).expect("fill");
    assert_eq!(filled.openings, 1);
    // The mutation: the lid, 2 mm under the rim.
    let mut sunk = filled.facets.clone();
    for f in &mut sunk[plate.len()..] {
        for q in [&mut f.a, &mut f.b, &mut f.c] {
            q.z -= 2.0;
        }
    }
    let land = parallel(&sunk, &fp(FinishPattern::Parallel)).expect("path on the sunk lid");
    assert!(
        deepest_bite(&land, &plate) <= TOL,
        "the planner never rides a seat that would bite the real plate"
    );
    // A feed planted across the opening at the sunk lid's height - the
    // move a follower of a below-rim lid would take: a judge reading
    // the drive surface alone would pass it; the real one convicts.
    let mut ride = land.clone();
    ride.moves.push(camcraft_motion::cl::Move::new(
        MoveKind::Feed,
        p3(8.0, 10.0, 6.0),
        p3(12.0, 10.0, 6.0),
        Some(100.0),
    ));
    let bite = deepest_bite(&ride, &plate);
    assert!(bite > 0.9, "a lid below the rim must be convicted, bite {bite}");
}
