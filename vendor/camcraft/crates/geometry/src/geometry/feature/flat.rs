//! Which faces of a smooth weld stand alone, and so what a plain click
//! picks (#5890). Provenance: own rule,
//! general size-ratio reasoning on the mesh; no outside source.
//!
//! The weld joins every facet pair under the crease angle, so a flat top
//! meeting its fillets (each seam a few degrees) welds into one band with
//! the fillet strips and the walls, and a click on the flat selected all
//! of it. A genuine curved wall is many equally narrow strips; a flat
//! face is far wider than the strips around it. A face whose width
//! (2 x area / perimeter) is at least [`FLAT_WIDTH_RATIO`] times the
//! median width of its weld group stands alone and leaves the group; the
//! curved strips left join by connection (`face_patches`). The whole band
//! stays one `tangent_patches` entry: the double-click pick.

use std::collections::HashMap;

use super::{Face, FaceKind, Features, Loop, LoopKind};

/// A face this many times wider than the median face of its weld group is a
/// flat of its own. A tessellated cylinder or a coarse dome has near-equal
/// strips (ratio near 1); a flat top beside fillets reaches 10 and more.
pub const FLAT_WIDTH_RATIO: f64 = 4.0;

fn ring_length(verts: &[[f64; 3]], l: &Loop) -> f64 {
    let at = |v: &u32| verts.get(*v as usize).copied();
    let pts: Vec<[f64; 3]> = l.verts.iter().filter_map(at).collect();
    let d = |a: [f64; 3], b: [f64; 3]| ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
    let mut len: f64 = pts.windows(2).map(|w| d(w[0], w[1])).sum();
    if l.kind != LoopKind::Open
        && let (Some(&a), Some(&b)) = (pts.first(), pts.last())
    {
        len += d(a, b);
    }
    len
}

/// 2 x area / perimeter in mm: the narrow side of a long strip, the
/// half-side of a square. Zero for anything but a measurable planar face.
fn width(features: &Features, f: &Face) -> f64 {
    if f.kind != FaceKind::Planar {
        return 0.0;
    }
    let per: f64 = f.loops.iter().map(|l| ring_length(&features.verts, l)).sum();
    let w = 2.0 * f.area / per;
    if per > 0.0 && w.is_finite() { w } else { 0.0 }
}

fn find(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

fn root_of(features: &Features, f: &Face) -> Option<u32> {
    f.facets.first().and_then(|&t| features.facet_patch.get(t as usize)).copied()
}

/// Per face index: does it stand alone at width ratio `ratio`? Faces of a
/// weld group other than a lone face are compared with the group's median.
fn standing(features: &Features, ratio: f64) -> Vec<bool> {
    let mut groups: HashMap<u32, Vec<usize>> = HashMap::new();
    for (i, f) in features.faces.iter().enumerate() {
        if let Some(r) = root_of(features, f) {
            groups.entry(r).or_default().push(i);
        }
    }
    let mut flat = vec![false; features.faces.len()];
    for g in groups.values().filter(|g| g.len() > 1) {
        let mut ws: Vec<f64> = g.iter().map(|&i| width(features, &features.faces[i])).collect();
        ws.sort_by(f64::total_cmp);
        let median = ws[(ws.len() - 1) / 2];
        for &i in g {
            flat[i] = median > 0.0 && width(features, &features.faces[i]) >= ratio * median;
        }
    }
    flat
}

/// Per face index: the representative (lowest) face index of its weld
/// component. A flat that stands alone, and a face no other joins, is its
/// own representative. Total on any input: no panic, no float comparison
/// that a NaN could break (a NaN width is 0).
#[must_use]
pub fn weld_keys(features: &Features) -> Vec<u32> {
    weld_keys_at(features, FLAT_WIDTH_RATIO)
}

fn weld_keys_at(features: &Features, ratio: f64) -> Vec<u32> {
    let n = features.faces.len();
    let root = |f: &Face| root_of(features, f);
    let flat = standing(features, ratio);
    let mut parent: Vec<usize> = (0..n).collect();
    for e in &features.edges {
        let fs: Vec<usize> = e.facets[..(e.n_facets as usize).min(3)]
            .iter()
            .filter_map(|&t| features.facet_face.get(t as usize).map(|&f| f as usize))
            .collect();
        for w in fs.windows(2) {
            let (a, b) = (w[0], w[1]);
            let (Some(fa), Some(fb)) = (features.faces.get(a), features.faces.get(b)) else { continue };
            let same = root(fa) == root(fb);
            let free = !flat.get(a).copied().unwrap_or(true) && !flat.get(b).copied().unwrap_or(true);
            if a != b && same && free {
                let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
                parent[ra.max(rb)] = ra.min(rb);
            }
        }
    }
    (0..n).map(|i| find(&mut parent, i) as u32).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::feature::features_of_facets;
    use crate::geometry::{Point3, Triangle};

    /// A profile in (x, z) extruded 40 along +y, outward winding, flat caps.
    fn extrude(p: &[[f64; 2]]) -> Features {
        let n = p.len();
        let v = |i: usize, y: f64| Point3::new(p[i % n][0], y, p[i % n][1]);
        let mut t = Vec::new();
        for i in 0..n {
            t.push(Triangle::new(v(i, 0.0), v(i, 40.0), v(i + 1, 40.0)));
            t.push(Triangle::new(v(i, 0.0), v(i + 1, 40.0), v(i + 1, 0.0)));
        }
        for k in 1..n - 1 {
            t.push(Triangle::new(v(0, 0.0), v(k, 0.0), v(k + 1, 0.0)));
            t.push(Triangle::new(v(0, 40.0), v(k + 1, 40.0), v(k, 40.0)));
        }
        features_of_facets(&t)
    }

    /// The 40 x 10 plate, top corners rounded r 3 in 6 chords each.
    fn plate() -> Features {
        let step = std::f64::consts::FRAC_PI_2 / 6.0;
        let mut p = vec![[0.0, 0.0], [40.0, 0.0]];
        for k in 0..=6 {
            let a = f64::from(k) * step;
            p.push([37.0 + 3.0 * a.cos(), 7.0 + 3.0 * a.sin()]);
        }
        for k in (0..=6).rev() {
            let a = f64::from(k) * step;
            p.push([3.0 - 3.0 * a.cos(), 7.0 + 3.0 * a.sin()]);
        }
        extrude(&p)
    }

    fn top_of(f: &Features) -> usize {
        f.faces.iter().position(|x| x.normal[2] > 0.99 && (x.offset - 10.0).abs() < 1e-9).expect("the top")
    }

    #[test]
    fn the_flat_stands_alone_at_exactly_its_width_ratio_and_not_above() {
        let f = plate();
        let top = top_of(&f);
        let w_top = width(&f, &f.faces[top]);
        let in_group: Vec<usize> =
            (0..f.faces.len()).filter(|&i| root_of(&f, &f.faces[i]) == root_of(&f, &f.faces[top])).collect();
        let mut gw: Vec<f64> = in_group.iter().map(|&i| width(&f, &f.faces[i])).collect();
        gw.sort_by(f64::total_cmp);
        let ratio = w_top / gw[(gw.len() - 1) / 2];
        assert!(ratio > FLAT_WIDTH_RATIO, "the plate's flat is well over the default: {ratio}");
        assert!(standing(&f, ratio)[top], "at its own ratio it stands (>=)");
        assert!(standing(&f, ratio * (1.0 - 1e-9))[top], "just under it stands");
        assert!(!standing(&f, ratio * (1.0 + 1e-9))[top], "just over it does not");
    }

    #[test]
    fn the_default_ratio_is_four_and_the_flat_keys_apart_from_the_fillets() {
        assert!((FLAT_WIDTH_RATIO - 4.0).abs() < f64::EPSILON);
        let f = plate();
        let top = top_of(&f);
        let keys = weld_keys(&f);
        assert_eq!(keys[top] as usize, top, "the flat is its own key");
        let others = keys.iter().enumerate().filter(|(i, k)| *i != top && **k as usize == top).count();
        assert_eq!(others, 0, "no strip joins the flat");
    }

    #[test]
    fn a_two_face_group_compares_against_its_smaller_face() {
        // A 40 x 10 block whose top edge ramps 20 degrees down over 2 mm: the
        // flat top and the narrow ramp are one smooth group of two.
        let r = 2.0;
        let rise = r * 20.0_f64.to_radians().tan();
        let f = extrude(&[[0.0, 0.0], [40.0, 0.0], [40.0, 10.0 - rise], [38.0, 10.0], [0.0, 10.0]]);
        let top = top_of(&f);
        let keys = weld_keys(&f);
        let ramp = (0..f.faces.len()).find(|&i| f.faces[i].normal[0] > 0.2 && f.faces[i].normal[2] > 0.2).expect("ramp");
        assert_ne!(keys[top], keys[ramp], "the wide flat is not joined to the narrow ramp");
        assert_eq!(keys[ramp] as usize, ramp, "the ramp is a face of its own");
    }
}
