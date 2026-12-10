//! The generated ("loose") bodies of the machine model (#2584): one
//! closed block or cylinder for each part that states a number to size
//! it, and a named note for each part that does not. The laws are in the
//! module doc of `machine_model`.
//!
//! Provenance: our own construction (moved from `machine_model/mod.rs`,
//! #3640); the structure of a mill is from the machine-tool handbooks.

use super::check::{self, Joint};
use super::shape;
use super::vec::{cross, unit, V3};
use super::{Body, BodyKind, BodySource, MachineModel, MachineSpec, PartSpec, BED_RATIO, SECTION_RATIO};
use crate::geometry::Triangle;

fn note(id: &str, why: &str) -> String {
    format!("machine model: part {id}: {why}; no body is generated")
}

/// The block of a slide with `span` of travel along the unit `axis`, and
/// its height along z. A part that carries the head stands on `reach`
/// (`up`); each other part hangs under `-reach`.
fn slide(axis: V3, span: f64, up: bool, reach: f64) -> (Vec<Triangle>, f64) {
    // The world axis least along the travel gives the section its square.
    let least = (0..3).fold(0, |best, k| if axis[k].abs() < axis[best].abs() { k } else { best });
    let mut world = [0.0; 3];
    world[least] = 1.0;
    let u = unit(cross(world, axis)).unwrap_or(world);
    let v = cross(axis, u);
    let side = span * SECTION_RATIO;
    let height = span * axis[2].abs() + side * (u[2].abs() + v[2].abs());
    let centre = if up { reach + 0.5 * height } else { -reach - 0.5 * height };
    (shape::block([0.0, 0.0, centre], [axis, u, v], [0.5 * span, 0.5 * side, 0.5 * side]), height)
}

/// The bodies of a head: the spindle cylinder and the tool envelope, with
/// a note for each that the numbers do not size. Gives the spindle length
/// that the parts above stand on (zero with no spindle body).
fn head(p: &PartSpec, made: &mut Vec<(BodyKind, Vec<Triangle>)>, notes: &mut Vec<String>) -> f64 {
    let missing = |pairs: [(&str, Option<f64>); 2]| -> String {
        let names: Vec<String> = pairs.iter().filter(|(_, v)| v.is_none()).map(|(n, _)| format!("no {n}")).collect();
        names.join(" and ")
    };
    let spindle = p.spindle.unwrap_or_default();
    let mut length = 0.0;
    if let (Some(d), Some(len)) = (spindle.diameter, spindle.length) {
        made.push((BodyKind::Spindle, shape::cylinder(0.5 * d, 0.0, len)));
        length = len;
    } else {
        let what = missing([("spindle diameter", spindle.diameter), ("spindle length", spindle.length)]);
        notes.push(format!("machine model: part {}: {what} is stated; no body is generated for the spindle", p.id));
    }
    let station = p.tool_station.unwrap_or_default();
    if let (Some(len), Some(d)) = (station.max_tool_length, station.max_tool_diameter) {
        made.push((BodyKind::ToolEnvelope, shape::cylinder(0.5 * d, -len, 0.0)));
    } else {
        let what = missing([("max tool length", station.max_tool_length), ("max tool diameter", station.max_tool_diameter)]);
        notes.push(format!(
            "machine model: part {}: the tool station states {what}; no body is generated for the tool envelope",
            p.id
        ));
    }
    length
}

/// Make the model of `spec`. Degenerate input refuses by the part id and
/// the key. A part with no number to size it is not an error: it gets no
/// body and a note.
pub fn generate(spec: &MachineSpec) -> Result<MachineModel, String> {
    let links = check::links(spec)?;
    let n = links.len();
    // `check::links` proved that each parent index is lower than its
    // part's, so one pass from the last part up reads each child first.
    let mut carries = vec![false; n];
    // The linear travel of the machine along X and Y: the table's sizes.
    let mut plan = [0.0_f64; 2];
    for (i, (p, link)) in spec.parts.iter().zip(&links).enumerate().rev() {
        carries[i] |= p.is_head();
        if let (true, Some(parent)) = (carries[i], link.parent) {
            carries[parent] = true;
        }
        if let (Joint::Linear { axis }, Some((lo, hi))) = (link.joint, p.travel) {
            plan[0] += (hi - lo) * axis[0].abs();
            plan[1] += (hi - lo) * axis[1].abs();
        }
    }
    // How far the bodies that a part carries reach: over the nose plane
    // for a part that carries the head (`up`), under z = 0 for the others.
    let (mut up, mut down) = (vec![0.0_f64; n], vec![0.0_f64; n]);
    let mut bodies = Vec::new();
    let mut notes: Vec<(usize, String)> = Vec::new();
    for (i, (p, link)) in spec.parts.iter().zip(&links).enumerate().rev() {
        let mut made = Vec::new();
        let mut said = Vec::new();
        let mut height = if p.is_head() { head(p, &mut made, &mut said) } else { 0.0 };
        match (link.joint, p.travel) {
            (Joint::Linear { axis }, Some((lo, hi))) => {
                let reach = if carries[i] { up[i] + height } else { down[i] };
                let (triangles, h) = slide(axis, hi - lo, carries[i], reach);
                made.push((BodyKind::Block, triangles));
                height += h;
            }
            (Joint::Linear { .. }, None) => said.push(note(&p.id, "no travel is stated to size it")),
            (Joint::Rotary { .. } | Joint::Fixed, _) if p.is_head() => {}
            (Joint::Rotary { .. }, _) => said.push(note(&p.id, "a rotary part states an angle and no length")),
            (Joint::Fixed, _) if link.parent.is_none() || !carries[i] => {
                if plan[0] > 0.0 && plan[1] > 0.0 {
                    height = BED_RATIO * plan[0].max(plan[1]);
                    let centre = [0.0, 0.0, -down[i] - 0.5 * height];
                    let dirs = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
                    made.push((BodyKind::Block, shape::block(centre, dirs, [0.5 * plan[0], 0.5 * plan[1], 0.5 * height])));
                } else {
                    said.push(note(&p.id, "no linear travel along both X and Y is stated to size it"));
                }
            }
            (Joint::Fixed, _) => said.push(note(&p.id, "a fixed part between an axis and the head states no size")),
        }
        if let Some(parent) = link.parent {
            let reach = if carries[i] { &mut up } else { &mut down };
            reach[parent] = reach[parent].max(reach[i] + height);
        }
        notes.extend(said.into_iter().map(|s| (i, s)));
        bodies.extend(made.into_iter().map(|(kind, triangles)| Body {
            part: i,
            part_id: p.id.clone(),
            kind,
            source: BodySource::Generated,
            triangles,
        }));
    }
    // The pass ran from the last part up: give the output in part order.
    bodies.sort_by_key(|b| b.part);
    notes.sort_by_key(|(i, _)| *i);
    let notes = notes.into_iter().map(|(_, s)| s).collect();
    Ok(MachineModel { bodies, notes, links, drives: Vec::new(), limits: Vec::new(), tool_part: None, table_part: None })
}
