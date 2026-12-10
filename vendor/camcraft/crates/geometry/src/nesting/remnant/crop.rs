//! The crop cut (#4588): a straight or stepped parting line beside the placed parts.
//! Provenance: plate cropping as the public Hypertherm ProNest and SigmaNEST documentation describe it (behaviour only); our own band scan over the geo2d region model.

use super::{CropSpec, CropStyle, RemnantSide, invalid, rect};
use crate::geo2d::{Loop, Point2, Region};
use crate::nesting::types::{NestError, SheetInput};

/// The crop cut's centre lines and the scrap side that they bound.
pub(super) struct Crop {
    /// Open polylines, each from sheet edge to sheet edge.
    pub pieces: Vec<Vec<Point2>>,
    /// The part side of the cut, up to its centre line.
    pub scrap: Region,
}

/// Sheet axes for one remnant side: `u` grows toward the remnant, `v`
/// runs along the cut.
#[derive(Clone, Copy)]
struct Axes {
    top: bool,
}

impl Axes {
    fn pt(self, u: f64, v: f64) -> Point2 {
        if self.top { Point2::new(v, u) } else { Point2::new(u, v) }
    }

    fn u_of(self, p: Point2) -> f64 {
        if self.top { p.y } else { p.x }
    }

    fn rect(self, u0: f64, v0: f64, u1: f64, v1: f64) -> Result<Loop, NestError> {
        if self.top { rect(v0, u0, v1, u1) } else { rect(u0, v0, u1, v1) }
    }
}

/// Lay the crop line beside `guard`: the placed parts grown by the
/// clearance, the kerf radius and the guard. In each band the line
/// stands at the farthest reach of the guard inside that band, so no
/// point of the line is inside the guard.
pub(super) fn plan(spec: &CropSpec, sheet: &SheetInput, guard: &Region, kerf: f64) -> Result<Crop, NestError> {
    let ax = Axes { top: spec.side == RemnantSide::Top };
    let (u_max, v_max) = if ax.top { (sheet.height, sheet.width) } else { (sheet.width, sheet.height) };
    let steps = match spec.style {
        CropStyle::Straight => 1,
        CropStyle::Stepped { steps } => steps,
    };
    let Some((lo, hi)) = guard.bounds() else {
        return Err(invalid("no placed part stands on the sheet - there is nothing to crop beside".into()));
    };
    // The band reaches past the guard on each side.
    let (u_lo, u_hi) = (ax.u_of(lo).min(0.0) - 1.0, ax.u_of(hi).max(u_max) + 1.0);
    let mut stops: Vec<(f64, f64, Option<f64>)> = Vec::with_capacity(steps);
    for i in 0..steps {
        let v0 = v_max * i as f64 / steps as f64;
        let v1 = v_max * (i + 1) as f64 / steps as f64;
        let band = Region::new(vec![ax.rect(u_lo, v0, u_hi, v1)?])?;
        let reach = guard.intersect(&band)?.bounds().map(|(_, hi)| ax.u_of(hi));
        stops.push((v0, v1, reach));
    }
    // A step smaller than the kerf is no step: the two bands take the
    // farther stop. A stop only ever moves away from the parts.
    for _ in 0..steps {
        let mut moved = false;
        for i in 1..stops.len() {
            if let (Some(a), Some(b)) = (stops[i - 1].2, stops[i].2)
                && a != b
                && (a - b).abs() < kerf
            {
                stops[i - 1].2 = Some(a.max(b));
                stops[i].2 = Some(a.max(b));
                moved = true;
            }
        }
        if !moved {
            break;
        }
    }
    for (i, &(_, _, reach)) in stops.iter().enumerate() {
        let Some(u) = reach else { continue };
        let width = u_max - (u + kerf * 0.5);
        if !(width > 0.0 && width >= spec.min_width) {
            return Err(invalid(format!(
                "the remnant would be {:.3} mm wide in band {} of {steps}, less than the minimum of {:.3} mm - the parts reach too near that sheet end",
                width.max(0.0),
                i + 1,
                spec.min_width
            )));
        }
    }

    let mut pieces: Vec<Vec<Point2>> = Vec::new();
    let mut shells: Vec<Loop> = Vec::new();
    let mut run: Vec<(f64, f64)> = Vec::new();
    for (i, &(v0, v1, reach)) in stops.iter().enumerate() {
        match reach {
            Some(u) => {
                shells.push(ax.rect(0.0, v0, u, v1)?);
                match run.last().copied() {
                    // A band with no part came before: enter from the sheet edge.
                    None if i > 0 => run.extend([(0.0, v0), (u, v0)]),
                    None => run.push((u, v0)),
                    // The same stop as the band before: one longer segment.
                    Some((last_u, _)) if last_u == u && run.len() >= 2 => {
                        run.pop();
                    }
                    Some((last_u, _)) if last_u == u => {}
                    Some(_) => run.push((u, v0)),
                }
                run.push((u, v1));
            }
            None => {
                // No part in this band: the line leaves by the sheet edge.
                if !run.is_empty() {
                    run.push((0.0, v0));
                    pieces.push(std::mem::take(&mut run).into_iter().map(|(u, v)| ax.pt(u, v)).collect());
                }
            }
        }
    }
    if !run.is_empty() {
        pieces.push(run.into_iter().map(|(u, v)| ax.pt(u, v)).collect());
    }
    if pieces.is_empty() || shells.is_empty() {
        return Err(invalid("no placed part stands on the sheet - there is nothing to crop beside".into()));
    }
    Ok(Crop { pieces, scrap: Region::union_all(shells)? })
}
