//! Pins of the chain follow (#4215) on meshes built here, with records of
//! our own: a box at two widths, a profile with one round corner (the
//! shape of the bracket the baseline used) at two widths, a panel with
//! four round corners, and faceted cylinders. A new revision lists its
//! names in the reverse order, so a follow that read the record index
//! instead of the name fails.

use super::*;
use crate::geometry::feature::{chain_points, features_of_facets, resolve_chain};
use crate::geometry::{Point3, Triangle, cube, cylinder};

/// Facets and the label of the record face of each facet.
struct Model {
    tris: Vec<Triangle>,
    labels: Vec<String>,
}

fn named(n: &str, verified: bool, former: Option<&str>) -> FaceName {
    FaceName {
        name: n.into(),
        verified,
        former: former.map(str::to_owned),
    }
}

fn plain(label: &str) -> FaceName {
    named(label, true, None)
}

/// The record of `m`: one record face for each label, in the order the
/// labels first appear (reversed when `reverse`), named by `name_of`.
fn record(m: &Model, reverse: bool, name_of: impl Fn(&str) -> FaceName) -> SourceFaces {
    let mut faces: Vec<&str> = Vec::new();
    for l in &m.labels {
        if !faces.contains(&l.as_str()) {
            faces.push(l);
        }
    }
    if reverse {
        faces.reverse();
    }
    let tri_face: Vec<u32> = m
        .labels
        .iter()
        .map(|l| {
            let i = faces.iter().position(|f| f == l).expect("a listed label");
            u32::try_from(i).expect("a small index")
        })
        .collect();
    let names = faces.iter().map(|l| name_of(l)).collect();
    SourceFaces::from_tri_face(&tri_face, names).expect("every face is listed")
}

/// The box `0..w` x `0..20` x `0..10`, labelled as `cube()` orders its
/// faces (two facets each).
fn boxed(w: f64) -> Model {
    let tris = cube(Point3::ZERO, Point3::new(w, 20.0, 10.0))
        .facets
        .to_vec();
    let faces = ["bottom", "top", "front", "back", "right", "left"];
    let labels = (0..tris.len()).map(|t| faces[t / 2].to_owned()).collect();
    Model { tris, labels }
}

/// A plate `l` x `d` in plan, `h` high, whose corner `k` (counter-
/// clockwise from the origin) is rounded with radius `r[k]` in `n`
/// chords; 0 is a sharp corner. Labels: `top`, `bottom`, the sides `s0`
/// (y = 0) to `s3` (x = 0), and `blend<k>` for the round of corner `k`.
fn panel(l: f64, d: f64, h: f64, r: [f64; 4], n: usize) -> Model {
    // Each corner, the way to its round's centre, and the start angle.
    let corners = [
        ((0.0, 0.0), (1.0, 1.0), 180.0),
        ((l, 0.0), (-1.0, 1.0), 270.0),
        ((l, d), (-1.0, -1.0), 0.0),
        ((0.0, d), (1.0, -1.0), 90.0),
    ];
    let mut pts: Vec<(f64, f64)> = Vec::new();
    let mut side: Vec<String> = Vec::new(); // the label from pts[i] to pts[i + 1]
    for (k, &((cx, cy), (ix, iy), a0)) in corners.iter().enumerate() {
        let rk = r[k];
        if rk <= 0.0 {
            pts.push((cx, cy));
            side.push(format!("s{k}"));
            continue;
        }
        let (ox, oy) = (cx + ix * rk, cy + iy * rk);
        for j in 0..=n {
            let a = (a0 + 90.0 * j as f64 / n as f64).to_radians();
            pts.push((ox + rk * a.cos(), oy + rk * a.sin()));
            side.push(if j < n {
                format!("blend{k}")
            } else {
                format!("s{k}")
            });
        }
    }
    let m = pts.len();
    let at = |i: usize, z: f64| Point3::new(pts[i].0, pts[i].1, z);
    let mut tris = Vec::new();
    let mut labels = Vec::new();
    for i in 1..m - 1 {
        tris.push(Triangle::new(at(0, h), at(i, h), at(i + 1, h)));
        labels.push("top".to_owned());
        tris.push(Triangle::new(at(0, 0.0), at(i + 1, 0.0), at(i, 0.0)));
        labels.push("bottom".to_owned());
    }
    for (i, label) in side.iter().enumerate() {
        let j = (i + 1) % m;
        tris.push(Triangle::new(at(i, 0.0), at(j, 0.0), at(j, h)));
        tris.push(Triangle::new(at(i, 0.0), at(j, h), at(i, h)));
        labels.push(label.clone());
        labels.push(label.clone());
    }
    Model { tris, labels }
}

/// The bracket's profile: one round corner (radius 5, 6 chords), 60 x 40
/// in plan, `h` high (the width the design changes).
fn bracket(h: f64) -> Model {
    panel(60.0, 40.0, h, [0.0, 0.0, 0.0, 5.0], 6)
}

/// A cylinder of `segments` strips, labelled `wall`, `top` and `bottom`.
fn cyl(segments: u32, h: f64) -> Model {
    let tris = cylinder(30.0, h, segments).facets.to_vec();
    let labels = (0..tris.len())
        .map(|t| ["wall", "wall", "top", "bottom"][t % 4].to_owned())
        .collect();
    Model { tris, labels }
}

/// The edges a click can land on, by the pick graph's rule for these
/// clean meshes: an edge between two smooth patches. A seam inside one
/// smooth wall is never pickable.
fn pickable(f: &Features) -> Vec<u32> {
    (0..f.edges.len())
        .filter(|&i| {
            let e = &f.edges[i];
            let root = |t: u32| f.facet_patch.get(t as usize).copied();
            e.n_facets != 2 || root(e.facets[0]) != root(e.facets[1])
        })
        .map(|i| u32::try_from(i).expect("a small index"))
        .collect()
}

/// Two revisions of one model, with their records.
struct Pair {
    fa: Features,
    fb: Features,
    ra: SourceFaces,
    rb: SourceFaces,
}

impl Pair {
    fn new(a: &Model, ra: SourceFaces, b: &Model, rb: SourceFaces) -> Self {
        Pair {
            fa: features_of_facets(&a.tris),
            fb: features_of_facets(&b.tris),
            ra,
            rb,
        }
    }

    /// `a` and `b`, each with its own labels as names; `b`'s record
    /// lists them in the reverse order.
    fn plain(a: &Model, b: &Model) -> Self {
        Pair::new(a, record(a, false, plain), b, record(b, true, plain))
    }

    fn old(&self) -> ChainRevision<'_> {
        ChainRevision::new(&self.fa, &self.ra, &pickable(&self.fa)).expect("the old record tiles")
    }

    fn new_rev(&self) -> ChainRevision<'_> {
        ChainRevision::new(&self.fb, &self.rb, &pickable(&self.fb)).expect("the new record tiles")
    }

    fn follow(&self, id: ChainId) -> Option<ChainVerdict> {
        follow(&self.old(), &self.new_rev(), id)
    }

    /// The id of the old pickable chain of `unit` whose names are
    /// exactly `pairs` (each as `a | b`), and that is the only one.
    fn old_id(&self, unit: Unit, pairs: &[&str]) -> ChainId {
        id_of(&self.old(), unit, pairs)
    }

    fn new_id(&self, unit: Unit, pairs: &[&str]) -> ChainId {
        id_of(&self.new_rev(), unit, pairs)
    }
}

/// The pickable chains of `unit` in `rev` with the names `pairs`.
fn ids_of(rev: &ChainRevision, unit: Unit, pairs: &[&str], closed: Option<bool>) -> Vec<ChainId> {
    let mut want: Vec<String> = pairs.iter().map(|p| (*p).to_owned()).collect();
    want.sort();
    rev.entries(unit)
        .iter()
        .filter(|e| e.pickable && closed.is_none_or(|c| e.closed == c))
        .filter(|e| {
            e.pairs
                .as_deref()
                .ok()
                .and_then(|p| rev.key(p))
                .is_some_and(|k| shown(&k) == want)
        })
        .map(|e| e.id)
        .collect()
}

fn id_of(rev: &ChainRevision, unit: Unit, pairs: &[&str]) -> ChainId {
    let ids = ids_of(rev, unit, pairs, None);
    assert_eq!(ids.len(), 1, "one {unit:?} named {pairs:?}: {ids:?}");
    ids[0]
}

/// The points of chain `id`, sorted, rounded to the micrometre.
fn points(f: &Features, id: ChainId) -> Vec<[i64; 3]> {
    let c = resolve_chain(f, id).expect("the chain resolves");
    let mut p: Vec<[i64; 3]> = chain_points(f, &c)
        .iter()
        .map(|q| q.map(|v| (v * 1000.0).round() as i64))
        .collect();
    p.sort_unstable();
    p.dedup();
    p
}

#[test]
fn each_box_edge_has_its_own_pair_of_names() {
    let m = boxed(60.0);
    let f = features_of_facets(&m.tris);
    let r = record(&m, false, plain);
    let rev = ChainRevision::new(&f, &r, &pickable(&f)).expect("the record tiles");
    let mut keys: Vec<Vec<String>> = rev
        .chains
        .iter()
        .filter(|e| e.pickable)
        .map(|e| {
            shown(
                &rev.key(e.pairs.as_deref().expect("named"))
                    .expect("in range"),
            )
        })
        .collect();
    assert_eq!(keys.len(), 12, "{keys:?}");
    assert!(keys.iter().all(|k| k.len() == 1), "{keys:?}");
    keys.sort();
    keys.dedup();
    assert_eq!(keys.len(), 12, "twelve different pairs");
    assert!(keys.contains(&vec!["front | top".to_owned()]), "{keys:?}");
}

#[test]
fn the_box_edges_follow_their_names_into_the_wider_box() {
    let p = Pair::plain(&boxed(60.0), &boxed(80.0));
    let (old, new) = (p.old(), p.new_rev());
    let (mut followed, mut carried) = (0, 0);
    for e in old.chains.iter().filter(|e| e.pickable) {
        let Some(v) = follow(&old, &new, e.id) else {
            carried += 1;
            assert!(new.find(e.id).is_some(), "only a carried edge is untouched");
            continue;
        };
        let to = v.to.expect("each moved edge follows");
        followed += 1;
        // The new edge is the old one stretched from x = 60 to x = 80.
        let want: Vec<[i64; 3]> = {
            let mut w: Vec<[i64; 3]> = points(&p.fa, e.id)
                .into_iter()
                .map(|[x, y, z]| [if x == 60_000 { 80_000 } else { x }, y, z])
                .collect();
            w.sort_unstable();
            w
        };
        assert_eq!(points(&p.fb, to), want, "{:?}", v.names);
    }
    assert_eq!((followed, carried), (8, 4));
}

/// The Done-means pin: on the bracket's profile at 10 and 20 high, the
/// end edge of the top face (one pair, op10 of the baseline) and the edge
/// across the round corner (three faces, Edge 12 of the baseline) follow
/// by their names; the edges of the face that did not move are untouched.
#[test]
fn the_bracket_edges_follow_their_names_and_the_still_ones_stay() {
    let p = Pair::plain(&bracket(10.0), &bracket(20.0));
    let end = p.old_id(Unit::Chain, &["s0 | top"]);
    let v = p.follow(end).expect("the end edge moved");
    assert_eq!(v.names, vec!["s0 | top".to_owned()]);
    assert_eq!(v.to, Ok(p.new_id(Unit::Chain, &["s0 | top"])));

    let across = ["blend3 | top", "s2 | top", "s3 | top"];
    let v = p
        .follow(p.old_id(Unit::Chain, &across))
        .expect("the round edge moved");
    assert_eq!(v.names, across.map(str::to_owned).to_vec());
    let to = v.to.expect("an edge across three faces follows");
    assert_eq!(to, p.new_id(Unit::Chain, &across));
    assert!(
        points(&p.fb, to).iter().all(|q| q[2] == 20_000),
        "to the top of the new profile"
    );

    let (old, new) = (p.old(), p.new_rev());
    let mut moved = 0;
    for e in old.chains.iter().filter(|e| e.pickable) {
        match follow(&old, &new, e.id) {
            Some(v) => {
                assert!(v.to.is_ok(), "{:?}: {:?}", v.names, v.to);
                moved += 1;
            }
            None => assert!(
                points(&p.fa, e.id).iter().all(|q| q[2] == 0),
                "only the bottom's edges are carried"
            ),
        }
    }
    assert_eq!(moved, 6, "three top edges and three upright edges");
}

#[test]
fn an_edge_across_several_faces_follows_whatever_its_chord_count() {
    let a = bracket(10.0);
    let b = panel(60.0, 40.0, 10.0, [0.0, 0.0, 0.0, 6.0], 10);
    let p = Pair::plain(&a, &b);
    let across = ["blend3 | top", "s2 | top", "s3 | top"];
    let id = p.old_id(Unit::Chain, &across);
    let v = p.follow(id).expect("the round grew");
    assert_eq!(v.to, Ok(p.new_id(Unit::Chain, &across)));
}

#[test]
fn runs_follow_as_runs_and_one_chord_of_a_round_does_not() {
    let p = Pair::plain(&bracket(10.0), &bracket(20.0));
    let arc = p.old_id(Unit::Run, &["blend3 | top"]);
    assert!(
        p.old().chains.iter().all(|c| c.id != arc),
        "the round is a run of a longer chain"
    );
    let v = p.follow(arc).expect("the round moved");
    assert_eq!(v.to, Ok(p.new_id(Unit::Run, &["blend3 | top"])));

    let chords = ids_of(&p.old(), Unit::Edge, &["blend3 | top"], None);
    assert_eq!(chords.len(), 6, "six chords share one pair");
    let v = p.follow(chords[2]).expect("the chord moved");
    assert_eq!(
        v.to,
        Err(ChainLost::TwinNames),
        "a chord ties with the others"
    );
}

#[test]
fn a_closed_outline_and_its_runs_follow_and_a_rim_keeps_its_end() {
    let round = [5.0; 4];
    let p = Pair::plain(
        &panel(60.0, 40.0, 10.0, round, 6),
        &panel(80.0, 40.0, 10.0, round, 6),
    );
    let old = p.old();
    let outlines: Vec<&Entry> = old
        .chains
        .iter()
        .filter(|e| e.pickable && e.closed)
        .collect();
    assert_eq!(outlines.len(), 2, "the top and the bottom outline");
    for e in outlines {
        let z = points(&p.fa, e.id)[0][2];
        let v = p.follow(e.id).expect("the outline grew");
        assert_eq!(
            v.names.len(),
            8,
            "four sides and four rounds: {:?}",
            v.names
        );
        let to = v.to.expect("a closed outline follows");
        assert!(
            points(&p.fb, to).iter().all(|q| q[2] == z),
            "the top to the top, the bottom to the bottom"
        );
    }
    // "Extend to loop" stores the outline as its runs: each follows.
    let new = p.new_rev();
    let (mut followed, mut carried) = (0, 0);
    for e in old.runs.iter().filter(|e| e.pickable) {
        match follow(&old, &new, e.id) {
            Some(v) => {
                let to = v.to.expect("each moved run follows");
                assert!(new.runs.iter().any(|r| r.id == to));
                followed += 1;
            }
            None => carried += 1,
        }
    }
    assert_eq!(
        (followed, carried),
        (10, 6),
        "the x = 0 side and its two rounds stay, top and bottom"
    );
}

#[test]
fn a_removed_or_doubled_name_does_not_follow() {
    let (a, b) = (boxed(60.0), boxed(80.0));
    let ra = || record(&a, false, plain);
    let renamed = |from: &'static str, to: &'static str| {
        record(&b, true, move |l| plain(if l == from { to } else { l }))
    };
    let pick = |p: &Pair| p.old_id(Unit::Chain, &["front | top"]);

    let p = Pair::new(&a, ra(), &b, renamed("front", "lid"));
    assert_eq!(
        p.follow(pick(&p)).map(|v| v.to),
        Some(Err(ChainLost::NoMatch))
    );

    let p = Pair::new(&a, ra(), &b, renamed("back", "front"));
    assert_eq!(
        p.follow(pick(&p)).map(|v| v.to),
        Some(Err(ChainLost::Many(2)))
    );

    let doubled = record(&a, false, |l| plain(if l == "back" { "front" } else { l }));
    let p = Pair::new(&a, doubled, &b, record(&b, true, plain));
    let id = ids_of(&p.old(), Unit::Chain, &["front | top"], None)[0];
    assert_eq!(p.follow(id).map(|v| v.to), Some(Err(ChainLost::TwinNames)));
}

#[test]
fn an_unverified_name_old_or_new_does_not_follow() {
    let (a, b) = (boxed(60.0), boxed(80.0));
    let doubt = |l: &str| named(l, l != "front", None);
    let p = Pair::new(&a, record(&a, false, doubt), &b, record(&b, true, plain));
    let v = p
        .follow(p.old_id(Unit::Chain, &["front | top"]))
        .expect("moved");
    assert_eq!(v.to, Err(ChainLost::Unverified("front".into())));

    let p = Pair::new(&a, record(&a, false, plain), &b, record(&b, true, doubt));
    let v = p
        .follow(p.old_id(Unit::Chain, &["front | top"]))
        .expect("moved");
    assert_eq!(v.to, Err(ChainLost::NewUnverified));
}

#[test]
fn a_name_on_a_carried_edge_or_shared_through_a_former_name_does_not_follow() {
    let (a, b) = (boxed(60.0), boxed(80.0));
    let ra = || record(&a, false, plain);
    // The x = 0 face (carried) now carries the name of the x = 60 face.
    let swapped = record(&b, true, |l| {
        plain(match l {
            "left" => "right",
            "right" => "left",
            other => other,
        })
    });
    let p = Pair::new(&a, ra(), &b, swapped);
    let v = p
        .follow(p.old_id(Unit::Chain, &["right | top"]))
        .expect("moved");
    assert_eq!(v.to, Err(ChainLost::NotNew));

    // The new front face was "back" before as well: two old edges would
    // meet on the new front edge.
    let former = record(&b, true, |l| {
        if l == "front" {
            named("front", true, Some("back"))
        } else {
            plain(l)
        }
    });
    let p = Pair::new(&a, ra(), &b, former);
    let v = p
        .follow(p.old_id(Unit::Chain, &["front | top"]))
        .expect("moved");
    assert_eq!(v.to, Err(ChainLost::Shared));
}

/// Two record faces with one name blur a chain's names: the pick does
/// not follow, and a new chain like that is never a candidate.
#[test]
fn a_chain_across_two_faces_with_one_name_does_not_follow() {
    let (a, b) = (bracket(10.0), bracket(20.0));
    let blur = |l: &str| plain(if l == "s3" { "s2" } else { l });
    let p = Pair::new(&a, record(&a, false, blur), &b, record(&b, true, plain));
    let across = p.old_id(Unit::Chain, &["blend3 | top", "s2 | top"]);
    let v = p.follow(across).expect("the round edge moved");
    assert_eq!(v.to, Err(ChainLost::NameTwice));

    let p = Pair::new(&a, record(&a, false, plain), &b, record(&b, true, blur));
    let new = p.new_rev();
    let key = [("blend3", "top"), ("s2", "top")];
    let blurred = new
        .chains
        .iter()
        .find(|e| {
            e.pairs
                .as_deref()
                .is_ok_and(|q| q.len() == 3 && new.answers(&key, q))
        })
        .expect("the new edge across the round");
    let pairs = blurred.pairs.as_deref().expect("named");
    assert!(new.answers(&key, pairs), "its names alone would match");
    assert!(!new.names_apart(pairs));
    assert!(new.candidates(Unit::Chain, &key, Some(false)).is_empty());
}

#[test]
fn a_former_name_alone_follows() {
    let (a, b) = (boxed(60.0), boxed(80.0));
    let split = record(&b, true, |l| {
        if l == "front" {
            named("front:1", true, Some("front"))
        } else {
            plain(l)
        }
    });
    let p = Pair::new(&a, record(&a, false, plain), &b, split);
    let v = p
        .follow(p.old_id(Unit::Chain, &["front | top"]))
        .expect("moved");
    assert_eq!(v.to, Ok(p.new_id(Unit::Chain, &["front:1 | top"])));
}

#[test]
fn a_rim_that_opens_a_crease_inside_one_face_and_a_unit_change_do_not_follow() {
    // A round rim (24 strips) becomes a hexagon: the six edges with its
    // names are open.
    let p = Pair::plain(&cyl(24, 10.0), &cyl(6, 10.0));
    let rim = ids_of(&p.old(), Unit::Chain, &["top | wall"], Some(true));
    assert_eq!(rim.len(), 1, "one closed rim");
    let v = p.follow(rim[0]).expect("the rim changed");
    assert_eq!(v.to, Err(ChainLost::ClosedChanged));

    // An upright crease of a hexagon lies inside the one face `wall`.
    let p = Pair::plain(&cyl(6, 10.0), &cyl(6, 20.0));
    let old = p.old();
    let crease = old
        .chains
        .iter()
        .find(|e| e.pickable && e.pairs == Err(ChainLost::InsideFace))
        .expect("an upright crease");
    let v = p.follow(crease.id).expect("the crease grew");
    assert_eq!(v.to, Err(ChainLost::InsideFace));
    assert!(v.names.is_empty());

    // A sharp corner becomes round: the back edge is now a run of the
    // edge across the round, not an edge of its own.
    let p = Pair::plain(
        &panel(60.0, 40.0, 10.0, [0.0; 4], 6),
        &panel(60.0, 40.0, 10.0, [0.0, 0.0, 0.0, 5.0], 6),
    );
    let v = p
        .follow(p.old_id(Unit::Chain, &["s2 | top"]))
        .expect("shortened");
    assert_eq!(v.to, Err(ChainLost::UnitChanged));
}

#[test]
fn carried_unknown_and_unreadable_picks_have_nothing_to_follow() {
    let p = Pair::plain(&boxed(60.0), &boxed(80.0));
    let still = p.old_id(Unit::Chain, &["left | top"]);
    assert_eq!(p.follow(still), None, "a carried edge is untouched");
    assert_eq!(p.follow(0xdead_beef), None, "an id lost before this import");

    // A record that does not tile its facets is never read.
    let m = boxed(60.0);
    let f = features_of_facets(&m.tris);
    let short = SourceFaces {
        names: vec![plain("all")],
        ranges: vec![crate::source_faces::FacetRange {
            start: 0,
            end: 5,
            face: 0,
        }],
    };
    assert!(ChainRevision::new(&f, &short, &pickable(&f)).is_none());
    let past = SourceFaces {
        names: Vec::new(),
        ranges: vec![crate::source_faces::FacetRange {
            start: 0,
            end: m.tris.len(),
            face: 3,
        }],
    };
    assert!(ChainRevision::new(&f, &past, &pickable(&f)).is_none());

    // No facets, no record, odd edge lists: no verdict and no panic.
    let empty = features_of_facets(&[]);
    let none = SourceFaces {
        names: Vec::new(),
        ranges: Vec::new(),
    };
    let rev = ChainRevision::new(&empty, &none, &[7, 3, 3]).expect("an empty record tiles nothing");
    assert_eq!(follow(&rev, &rev, 1), None);
    let r = record(&m, false, plain);
    let rev = ChainRevision::new(&f, &r, &[u32::MAX]).expect("tiles");
    assert!(rev.chains.iter().all(|e| !e.pickable));
    assert_eq!(rev.pairs_of(&[u32::MAX]), Err(ChainLost::Unnamed));
    assert_eq!(rev.pairs_of(&[]), Err(ChainLost::Unnamed));
}

#[test]
fn a_chain_that_was_never_pickable_is_reported() {
    let p = Pair::plain(&boxed(60.0), &boxed(80.0));
    let old = ChainRevision::new(&p.fa, &p.ra, &[]).expect("tiles");
    let id = p.old_id(Unit::Chain, &["front | top"]);
    let v = follow(&old, &p.new_rev(), id).expect("moved");
    assert_eq!(v.to, Err(ChainLost::NotPickable));
}

#[test]
fn every_reason_has_words() {
    let all = [
        ChainLost::NotPickable,
        ChainLost::Unnamed,
        ChainLost::InsideFace,
        ChainLost::Unverified("F2:side:a".into()),
        ChainLost::NameTwice,
        ChainLost::TwinNames,
        ChainLost::NoMatch,
        ChainLost::Many(3),
        ChainLost::ClosedChanged,
        ChainLost::UnitChanged,
        ChainLost::NotNew,
        ChainLost::Shared,
        ChainLost::NewUnverified,
    ];
    let mut said: Vec<String> = all.iter().map(ChainLost::reason).collect();
    assert!(said.iter().all(|s| !s.trim().is_empty()));
    assert!(said[3].contains("F2:side:a") && said[7].contains('3'));
    said.sort();
    said.dedup();
    assert_eq!(said.len(), all.len(), "each reason has its own words");
}
