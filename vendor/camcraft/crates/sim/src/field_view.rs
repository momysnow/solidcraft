//! The stock as the eye sees it, as plain data (M7.2 B3; moved from
//! app's `stock_view`, #2268): the view the sphere-traced viewport
//! draws, its packed lattice, and the display field built from world
//! facets. The world walk that gathers the facets and the plan stays in
//! app (`stock_view`). Provenance: the M7.1 field engine; the
//! subdivision is plain midpoint refinement. Nothing from vendor
//! binaries.

use std::sync::Arc;

use crate::geometry::{Point3, Triangle};
use crate::stock_sim::preview::pack::MAX_TEXELS;
use crate::stock_sim::preview::{pack_field, pack_target, CutPatch, DistanceLattice, LatticeMeta};
use crate::stock_sim::{Backend, Stock, FIELD_BAND};

/// The texels the stock's display cell is sized for by default: a
/// thirty-second of the dense pack budget. Finer cells cost the field
/// subtraction cubically (the flat tool's spanning flank sweeps the
/// whole stock height per move), and the first fixture run showed a
/// quarter of the budget taking minutes per program - the per-brick
/// cost law that would buy it back is M7.3's.
pub const DEFAULT_TEXELS: f64 = (MAX_TEXELS / 32) as f64;

/// A facet's longest edge after subdivision, in cells: well inside the
/// field builder's per-facet candidate limit with the band dilated in.
const EDGE_CELLS: f64 = 32.0;

/// The subdivision floor: no edge splits below the model's longest
/// edge over 2^6 (what six uniform rounds, 4096 children a facet, once
/// reached).
const MAX_ROUNDS: u32 = 6;

/// What the viewport traces: the stock after the program, and the
/// model it is judged against when the model can be signed.
#[derive(Debug)]
pub struct FieldView {
    pub stock: Stock,
    /// Shared, never re-cloned: the model does not move while a
    /// program plays.
    pub target: Option<Arc<Stock>>,
    /// Why `target` is empty, said so the status line can repeat it.
    pub target_note: Option<String>,
    pub cell: f64,
    /// The verdict tolerance the eye's colours are gated at (#1056): the
    /// program sim's own (`model_fidelity::program_tol`), so a reduced-
    /// fidelity model's picture is tightened as its verdict is.
    pub tol: f64,
    /// The GPU lattice already packed off the UI thread (playback):
    /// `None` and the eye packs `stock` itself.
    pub packed: Option<Packed>,
}

/// A view's lattice, packed where the cutting ran: the session's
/// constant layers behind one `Arc` (an eye holding the same `base`
/// re-sends only `cut`), and this frame's cut layer - whole, or as a
/// patch over an earlier frame of the session (M13.1).
#[derive(Clone, Debug)]
pub struct Packed {
    pub base: Arc<PackedBase>,
    /// This frame's number in its session (ascending, from 1).
    pub seq: u64,
    pub cut: CutLayer,
}

/// A frame's cut layer over `base.meta`'s extent.
#[derive(Clone, Debug)]
pub enum CutLayer {
    /// The whole layer.
    Full(Arc<Vec<f32>>),
    /// Only what changed since frame `from`: valid on top of ANY frame
    /// `m` of the session with `from <= m < seq` (cuts only grow, and
    /// the patch covers every brick that moved from `from` to here).
    /// An eye holding anything else repacks the layer whole.
    Patch { from: u64, patch: Arc<CutPatch> },
}

impl Packed {
    /// Bytes this frame sends to the GPU as a cut-layer rewrite.
    #[must_use]
    pub fn cut_bytes(&self) -> usize {
        match &self.cut {
            CutLayer::Full(c) => c.len().saturating_mul(4),
            CutLayer::Patch { patch, .. } => patch.bytes(),
        }
    }

    /// True when the patch applies over a resident frame `held`.
    #[must_use]
    pub fn patches(&self, held: u64) -> bool {
        matches!(&self.cut, CutLayer::Patch { from, .. } if *from <= held && held < self.seq)
    }
}

/// What a playback session never re-packs: the stock's mesh layer
/// (parity-signed) and the model's distance lattice.
#[derive(Debug)]
pub struct PackedBase {
    pub meta: LatticeMeta,
    pub mesh: Vec<f32>,
    pub target: Option<DistanceLattice>,
}

impl PackedBase {
    /// Pack the session's constant layers; `None` when the stock is
    /// not a field or will not pack (the eye then packs, or marches
    /// on the CPU, as before).
    #[must_use]
    pub fn of(stock: &Stock, target: Option<&Stock>) -> Option<(Self, Vec<f32>)> {
        let mut lat = stock.field().and_then(pack_field)?;
        // #22: one eikonal sweep re-normalizes the band before the
        // render pass (display only; sign and zero set kept, and later
        // playback cut layers only lift cells over it). A refusal keeps
        // the packed lattice as it was - a picture, never a verdict.
        if let Err(e) = lat.renormalize() {
            tracing::warn!("stock view kept the un-normalized band: {e}");
        }
        let target = target.and_then(Stock::field).and_then(pack_target);
        Some((PackedBase { meta: lat.meta, mesh: lat.mesh, target }, lat.cut))
    }
}

/// The uncut display field from the stock's world facets (no world).
pub fn build_stock(stock_facets: &[Triangle], cell: f64) -> Result<Stock, String> {
    let backend = Backend::Field { band: FIELD_BAND };
    Stock::from_facets(backend, &subdivide(stock_facets, cell), cell)
        .map_err(|e| format!("the field view could not build the stock: {e}"))
}

/// The model as a field at `cell` from its world facets, or why it
/// cannot be one.
pub fn build_target(part: &[Triangle], cell: f64) -> (Option<Stock>, Option<String>) {
    if part.is_empty() {
        return (None, Some("no model to judge against".to_string()));
    }
    match Stock::from_facets(Backend::Field { band: FIELD_BAND }, &subdivide(part, cell), cell) {
        Ok(t) => (Some(t), None),
        Err(e) => (None, Some(format!("the model cannot be signed as a field: {e}"))),
    }
}

/// Midpoint subdivision decided per EDGE (#5967) until no edge spans
/// more than `EDGE_CELLS` cells, and never below the longest edge over
/// `2^MAX_ROUNDS` (the old round cap). An edge splits when it is too
/// long, judged from its two ends alone, at a midpoint that does not
/// depend on the edge's direction - so both facets that share it split
/// it the same way, and a watertight shell stays watertight (the
/// field's parity law needs exactly that). A facet with one, two or
/// three long edges becomes two, three or four facets of the same
/// winding, judged again; facets with no long edge pass whole. Input it
/// cannot refine (a cell that is not a positive number, a run past the
/// output budget) passes through unchanged, never half split.
pub fn subdivide(facets: &[Triangle], cell: f64) -> Vec<Triangle> {
    let longest = facets
        .iter()
        .flat_map(|t| [(t.a, t.b), (t.b, t.c), (t.c, t.a)])
        .map(|(p, q)| dist(p, q))
        .filter(|d| d.is_finite())
        .fold(0.0f64, f64::max);
    let limit = (EDGE_CELLS * cell).max(longest / f64::from(1u32 << MAX_ROUNDS));
    if !(cell.is_finite() && cell > 0.0 && limit.is_finite() && limit > 0.0) {
        return facets.to_vec();
    }
    // Uniform rounds made at most 4^MAX_ROUNDS facets of each; the per-edge
    // split stays well inside four times that unless the input is
    // pathological, and then it is better left alone than half split.
    let budget = facets.len().saturating_mul(4usize.pow(MAX_ROUNDS + 1));
    let long = |p: Point3, q: Point3| {
        let d = dist(p, q);
        d.is_finite() && d > limit
    };
    let mut out = Vec::with_capacity(facets.len());
    let mut work: Vec<Triangle> = facets.iter().rev().cloned().collect();
    while let Some(t) = work.pop() {
        if out.len().saturating_add(work.len()) > budget {
            tracing::warn!("stock view left {} facets unsplit: subdivision ran past its budget", facets.len());
            return facets.to_vec();
        }
        let (a, b, c) = (t.a, t.b, t.c);
        match (long(a, b), long(b, c), long(c, a)) {
            (false, false, false) => out.push(t),
            (true, true, true) => {
                let (ab, bc, ca) = (mid(a, b), mid(b, c), mid(c, a));
                work.extend([
                    Triangle::new(a, ab, ca),
                    Triangle::new(ab, b, bc),
                    Triangle::new(ca, bc, c),
                    Triangle::new(ab, bc, ca),
                ]);
            }
            // One long edge, rotated to (p, q).
            (true, false, false) => work.extend(split_one(a, b, c)),
            (false, true, false) => work.extend(split_one(b, c, a)),
            (false, false, true) => work.extend(split_one(c, a, b)),
            // Two long edges, rotated to (p, q) and (q, r).
            (true, true, false) => work.extend(split_two(a, b, c)),
            (false, true, true) => work.extend(split_two(b, c, a)),
            (true, false, true) => work.extend(split_two(c, a, b)),
        }
    }
    out
}

/// Facet (p, q, r) with only (p, q) long: two facets, same winding.
fn split_one(p: Point3, q: Point3, r: Point3) -> [Triangle; 2] {
    let m = mid(p, q);
    [Triangle::new(p, m, r), Triangle::new(m, q, r)]
}

/// Facet (p, q, r) with (p, q) and (q, r) long: the corner at q, and
/// the quad (p, m1, m2, r) cut along its shorter diagonal (the new edge
/// is inside the facet, so either cut keeps the shell closed).
fn split_two(p: Point3, q: Point3, r: Point3) -> [Triangle; 3] {
    let (m1, m2) = (mid(p, q), mid(q, r));
    let corner = Triangle::new(m1, q, m2);
    if dist(p, m2) <= dist(m1, r) {
        [corner, Triangle::new(p, m1, m2), Triangle::new(p, m2, r)]
    } else {
        [corner, Triangle::new(p, m1, r), Triangle::new(m1, m2, r)]
    }
}

/// Bit-identical for (p, q) and (q, p): addition commutes.
fn mid(p: Point3, q: Point3) -> Point3 {
    Point3::new((p.x + q.x) * 0.5, (p.y + q.y) * 0.5, (p.z + q.z) * 0.5)
}

/// Bit-identical for (p, q) and (q, p): a negated difference squares
/// to the same value.
fn dist(p: Point3, q: Point3) -> f64 {
    ((p.x - q.x).powi(2) + (p.y - q.y).powi(2) + (p.z - q.z).powi(2)).sqrt()
}
