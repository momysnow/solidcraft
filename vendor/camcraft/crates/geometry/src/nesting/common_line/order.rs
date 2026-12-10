//! Cut order of common-line cutting (#1447): the hold law and a greedy planner that the law checks.
//! Provenance: the precedence rule of sheet cutting (Dewil, Vansteenwegen & Cattrysse 2016, see `common_line.rs`) as a connectivity test on the part graph; our own code.
//!
//! The hold law. An uncut unit holds its part: a unit of one part holds it
//! to the sheet, and a shared unit holds its two parts to each other. A part
//! is free when no chain of uncut units joins it to the sheet. A part must
//! not be free while one of its units is not cut. Thus no pass runs on a
//! free part or starts from one, and each part is free at its last pass.

use super::{CommonLineError, CommonLineLayout, invalid};

/// One pass: units of one part, in outline order, each the neighbour of the
/// one before it. `part` and `units` are indices into the layout.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CutPass {
    pub part: usize,
    pub units: Vec<usize>,
}

/// What a legal cut order does. A step is one unit, counted from zero
/// through all the passes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CutReport {
    /// For each part of the layout: the step that frees it.
    pub release_step: Vec<usize>,
    /// For each part of the layout: the step of the last unit that bounds it.
    pub last_step: Vec<usize>,
    /// Passes that start in uncut material: each needs a pierce.
    pub pierces: usize,
    /// Passes that start at the end of a unit that is already cut.
    pub kerf_starts: usize,
    pub steps: usize,
}

/// The other side of a shared unit, checked against the layout.
fn twin(
    layout: &CommonLineLayout,
    part: usize,
    unit: usize,
) -> Result<Option<(usize, usize)>, CommonLineError> {
    let bad = || invalid("the layout does not agree with itself");
    let own = layout.parts.get(part).and_then(|p| p.units.get(unit)).ok_or_else(bad)?;
    let Some(index) = own.line else {
        return Ok(None);
    };
    let line = layout.lines.get(index).ok_or_else(bad)?;
    let (a, b) = ((line.a.part, line.a.unit), (line.b.part, line.b.unit));
    let other = if a == (part, unit) {
        b
    } else if b == (part, unit) {
        a
    } else {
        return Err(bad());
    };
    let back = layout.parts.get(other.0).and_then(|p| p.units.get(other.1)).ok_or_else(bad)?;
    if back.line != Some(index) || other.0 == part {
        return Err(bad());
    }
    Ok(Some(other))
}

/// For each part: is it still joined to the sheet through uncut units?
fn held(layout: &CommonLineLayout, cut: &[Vec<bool>]) -> Result<Vec<bool>, CommonLineError> {
    let mut held = vec![false; layout.parts.len()];
    let mut links = vec![Vec::new(); layout.parts.len()];
    let mut stack = Vec::new();
    for (p, (part, done)) in layout.parts.iter().zip(cut).enumerate() {
        for (u, _) in part.units.iter().enumerate().filter(|(u, _)| done.get(*u) == Some(&false)) {
            match twin(layout, p, u)? {
                Some((other, _)) => links[p].push(other),
                None if !held[p] => {
                    held[p] = true;
                    stack.push(p);
                }
                None => {}
            }
        }
    }
    while let Some(p) = stack.pop() {
        for &other in &links[p] {
            if let Some(flag) = held.get_mut(other).filter(|flag| !**flag) {
                *flag = true;
                stack.push(other);
            }
        }
    }
    Ok(held)
}

/// Check a cut order against the hold law. Each unit is cut one time (a
/// shared unit: on one of its two sides), each pass is one continuous run,
/// and no part is free before its last pass.
pub fn validate_common_cut(
    layout: &CommonLineLayout,
    passes: &[CutPass],
) -> Result<CutReport, CommonLineError> {
    let count = layout.parts.len();
    let mut cut: Vec<Vec<bool>> = layout.parts.iter().map(|p| vec![false; p.units.len()]).collect();
    let mut free = vec![false; count];
    let mut report = CutReport {
        release_step: vec![0; count],
        last_step: vec![0; count],
        pierces: 0,
        kerf_starts: 0,
        steps: 0,
    };
    for pass in passes {
        let part = layout
            .parts
            .get(pass.part)
            .ok_or_else(|| invalid(format!("a pass names part index {}", pass.part)))?;
        let n = part.units.len();
        let Some(&first) = pass.units.first() else {
            return Err(invalid(format!("a pass of part {} has no unit", part.id)));
        };
        if pass.units.iter().any(|&u| u >= n) {
            return Err(invalid(format!("a pass of part {} names a unit out of range", part.id)));
        }
        if pass.units.windows(2).any(|w| w[1] != (w[0] + 1) % n) {
            return Err(invalid(format!("a pass of part {} is not one continuous run", part.id)));
        }
        let before = (first + n - 1) % n;
        if cut[pass.part][before] {
            report.kerf_starts += 1;
        } else {
            report.pierces += 1;
        }
        for &unit in &pass.units {
            if cut[pass.part][unit] {
                return Err(CommonLineError::CutTwice { part: part.id, unit });
            }
            cut[pass.part][unit] = true;
            report.last_step[pass.part] = report.steps;
            let mut bounded = vec![pass.part];
            if let Some((other, other_unit)) = twin(layout, pass.part, unit)? {
                cut[other][other_unit] = true;
                report.last_step[other] = report.steps;
                bounded.push(other);
            }
            // A cut can free only a group that has one of its own parts. While
            // each of them has a unit to the sheet, the full search is not necessary.
            let on_sheet = |p: &usize| {
                layout.parts[*p].units.iter().zip(&cut[*p]).any(|(u, done)| !done && u.line.is_none())
            };
            if bounded.iter().all(on_sheet) {
                report.steps += 1;
                continue;
            }
            let held = held(layout, &cut)?;
            for (p, free) in free.iter_mut().enumerate() {
                if *free || held.get(p) != Some(&false) {
                    continue;
                }
                *free = true;
                report.release_step[p] = report.steps;
                // The hold law: a free part has no unit left to cut.
                if cut[p].contains(&false) {
                    let id = layout.parts[p].id;
                    return Err(CommonLineError::FreedEarly { part: id, step: report.steps });
                }
            }
            report.steps += 1;
        }
    }
    for (part, done) in layout.parts.iter().zip(&cut) {
        if let Some(unit) = done.iter().position(|d| !d) {
            return Err(CommonLineError::Incomplete { part: part.id, unit });
        }
    }
    Ok(report)
}

/// Plan the passes of a layout: the parts from the lowest, then the
/// leftmost; for each part, each run of its units that are not cut. The
/// first part of a group is one closed pass with one pierce. Each later run
/// starts and ends in a kerf that is already cut. The plan is not optimal.
/// It is checked against the hold law, and refused by name if it fails.
pub fn plan_common_cut(
    layout: &CommonLineLayout,
) -> Result<(Vec<CutPass>, CutReport), CommonLineError> {
    let mut order: Vec<usize> = (0..layout.parts.len()).collect();
    order.sort_by(|&l, &r| {
        let (a, b) = (&layout.parts[l], &layout.parts[r]);
        (a.low_left.y.total_cmp(&b.low_left.y))
            .then(a.low_left.x.total_cmp(&b.low_left.x))
            .then(a.id.cmp(&b.id))
    });
    let mut cut: Vec<Vec<bool>> = layout.parts.iter().map(|p| vec![false; p.units.len()]).collect();
    let mut passes = Vec::new();
    for p in order {
        let n = cut[p].len();
        // A run starts at a unit that is not cut, after one that is cut.
        let starts: Vec<usize> = match cut[p].iter().position(|done| *done) {
            None if n > 0 => vec![0],
            None => Vec::new(),
            Some(_) => (0..n).filter(|&u| !cut[p][u] && cut[p][(u + n - 1) % n]).collect(),
        };
        for start in starts {
            let mut units = Vec::new();
            let mut unit = start;
            while units.len() < n && !cut[p][unit] {
                cut[p][unit] = true;
                if let Some((other, other_unit)) = twin(layout, p, unit)? {
                    cut[other][other_unit] = true;
                }
                units.push(unit);
                unit = (unit + 1) % n;
            }
            passes.push(CutPass { part: p, units });
        }
    }
    let report = validate_common_cut(layout, &passes)?;
    Ok((passes, report))
}
