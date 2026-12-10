//! The Manufacture workspace's toolpath engine: CamCraft's libraries (`vendor/camcraft`) behind
//! SolidCraft's own types. Everything is in a setup's work coordinates: millimetres, tool axis
//! along +Z, feeds in mm/min. The engine hands this crate exact regions; it hands back toolpaths,
//! CamCraft's verification findings and posted machine code.
#![forbid(unsafe_code)]

use cad_values::{Region2, Seg2, Vec2};
use camcraft_motion::cl::{MoveKind, Toolpath as ClPath};
use camcraft_motion::entry::Entry3D;
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::links::Links;
use camcraft_motion::load::DEFAULT_OPTIMAL_LOAD;
use camcraft_motion::machining2d::{self as m2d, CornerRelief, Lead, PocketStrategy, StartSide};
use camcraft_motion::path_picks::PathPicks;
use camcraft_motion::verify::{Mode, ToolGeom, VerifyContext, verify};
use camcraft_post::post::{self as cpost, CoolantMode, Dump, cnc};

pub type Result<T> = std::result::Result<T, String>;

/// The planes of one operation, top down: clearance ≥ retract ≥ top > bottom.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Heights {
    pub clearance: f64,
    pub retract: f64,
    pub top: f64,
    pub bottom: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Feeds {
    pub cut: f64,
    pub plunge: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cut {
    pub heights: Heights,
    pub feeds: Feeds,
    pub stepdown: f64,
}

impl Cut {
    fn check(&self) -> Result<()> {
        let h = self.heights;
        if ![h.clearance, h.retract, h.top, h.bottom, self.feeds.cut, self.feeds.plunge, self.stepdown].iter().all(|v| v.is_finite()) {
            return Err("the heights, feeds and stepdown must be numbers".into());
        }
        if !(h.clearance >= h.retract && h.retract >= h.top && h.top > h.bottom) {
            return Err(format!(
                "the heights are not in order: clearance {} ≥ retract {} ≥ top {} > bottom {} mm",
                h.clearance, h.retract, h.top, h.bottom
            ));
        }
        if !(self.stepdown > 0.0) {
            return Err("the stepdown must be above 0".into());
        }
        if !(self.feeds.cut > 0.0 && self.feeds.plunge > 0.0) {
            return Err("the feeds must be above 0".into());
        }
        Ok(())
    }
}

/// What the engine needs of a cutter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ToolShape {
    pub diameter: f64,
    pub flute_length: f64,
    /// A ball end mill (corner radius = radius); otherwise a flat end mill.
    pub ball: bool,
    pub shank_diameter: Option<f64>,
    pub stick_out: Option<f64>,
}

impl ToolShape {
    fn check(&self) -> Result<()> {
        if !(self.diameter > 0.0 && self.diameter.is_finite() && self.flute_length > 0.0 && self.flute_length.is_finite()) {
            return Err("the tool's diameter and flute length must be above 0".into());
        }
        Ok(())
    }

    fn geom(&self) -> ToolGeom {
        let radius = self.diameter * 0.5;
        let shank_radius = self.shank_diameter.filter(|d| *d > 0.0).map_or(radius, |d| d * 0.5);
        let reach = self.stick_out.filter(|l| *l > self.flute_length).unwrap_or(self.flute_length);
        // shortcut: the holder is unknown here, so it stands in as the shank's own size above the reach; give it the real holder when the tool library carries one.
        ToolGeom {
            radius,
            nose_radius: if self.ball { radius } else { 0.0 },
            flute_len: self.flute_length,
            shank_radius,
            shank_len: reach - self.flute_length,
            holder_radius: shank_radius,
            holder_len: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    Outside,
    Inside,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContourParams {
    pub side: Side,
    pub climb: bool,
    pub stock_to_leave: f64,
    /// Chord tolerance (mm) for arcs of the profile and of the path.
    pub tolerance: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PocketParams {
    pub stepover: f64,
    pub climb: bool,
    pub stock_to_leave: f64,
    pub tolerance: f64,
    /// Enter each level on a ramp instead of a straight plunge.
    pub ramp: bool,
}

/// A generated path and what CamCraft's generator and verifier said about it.
#[derive(Clone, Debug)]
pub struct Toolpath {
    pub path: ClPath,
    /// The generator's notes and the verifier's advisory findings, as sentences.
    pub warnings: Vec<String>,
    /// The verifier's findings that hold the post (a gouge, a rapid through stock, a shank hit…).
    pub blocking: Vec<String>,
}

impl Toolpath {
    /// The path's points with whether the move ending there cuts, arcs cut into chords within `tol`.
    pub fn points(&self, tol: f64) -> Vec<([f64; 3], bool)> {
        let mut out = Vec::new();
        for m in &self.path.moves {
            let cutting = m.kind != MoveKind::Rapid;
            if m.arc.is_none() {
                out.push(([m.to.x, m.to.y, m.to.z], cutting));
                continue;
            }
            let chords = m.chords(tol);
            let total: f64 = chords.iter().map(|(a, b)| (b.x - a.x).hypot(b.y - a.y)).sum();
            let mut run = 0.0;
            for (a, b) in &chords {
                run += (b.x - a.x).hypot(b.y - a.y);
                let t = if total > 0.0 { run / total } else { 1.0 };
                out.push(([b.x, b.y, m.from.z + (m.to.z - m.from.z) * t], cutting));
            }
        }
        out
    }

    /// Lengths at feed and at rapid (mm), arcs measured on their chords.
    pub fn lengths(&self) -> (f64, f64) {
        let (mut cut, mut rapid) = (0.0, 0.0);
        let mut prev = self.path.start().map(|p| [p.x, p.y, p.z]);
        for (p, cutting) in self.points(0.01) {
            if let Some(q) = prev {
                let d = ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt();
                if cutting { cut += d } else { rapid += d }
            }
            prev = Some(p);
        }
        (cut, rapid)
    }
}

/// The largest chord count one arc of a profile may become.
const MAX_ARC_CHORDS: f64 = 4096.0;

// shortcut: lines and circular arcs only; splines and conics are refused until solidcore offers a flattening of its profiles.
fn flatten(regions: &[Region2], tol: f64) -> Result<Region> {
    if !(tol > 0.0 && tol.is_finite()) {
        return Err("the tolerance must be above 0".into());
    }
    let mut loops = Vec::new();
    for region in regions {
        for lp in region.loops() {
            let mut pts = Vec::new();
            for seg in &lp.segs {
                match *seg {
                    Seg2::Line { a, .. } => pts.push(Point2::new(a.x, a.y)),
                    Seg2::Arc { center, radius, start, sweep } => {
                        if !(radius > 0.0 && radius.is_finite() && sweep.is_finite()) {
                            return Err("a profile has an arc without a radius".into());
                        }
                        let step = 2.0 * (1.0 - (tol / radius).min(1.0)).acos();
                        let n = (sweep.abs() / step.max(1e-6)).ceil().clamp(1.0, MAX_ARC_CHORDS) as usize;
                        for i in 0..n {
                            let a = start + sweep * i as f64 / n as f64;
                            pts.push(point(center, radius, a));
                        }
                    }
                    _ => return Err("a profile with a spline or conic edge cannot be machined yet".into()),
                }
            }
            loops.push(Loop::new(pts).map_err(|e| format!("a profile: {e}"))?);
        }
    }
    if loops.is_empty() {
        return Err("there is no profile to machine".into());
    }
    Region::new(loops).map_err(|e| format!("the profiles: {e}"))
}

/// Stock to leave may be negative (a tool smaller than drawn) but not past the tool's radius.
fn check_finish(stock_to_leave: f64, tolerance: f64, tool: &ToolShape) -> Result<()> {
    if !(stock_to_leave.is_finite() && stock_to_leave > -tool.diameter * 0.5) {
        return Err("the stock to leave must be a number above minus the tool radius".into());
    }
    if !(1e-4..=1.0).contains(&tolerance) {
        return Err("the tolerance must be between 0.0001 and 1 mm".into());
    }
    Ok(())
}

fn point(center: Vec2, radius: f64, angle: f64) -> Point2 {
    Point2::new(center.x + radius * angle.cos(), center.y + radius * angle.sin())
}

pub fn contour(regions: &[Region2], tool: &ToolShape, p: &ContourParams, cut: &Cut) -> Result<Toolpath> {
    cut.check()?;
    tool.check()?;
    check_finish(p.stock_to_leave, p.tolerance, tool)?;
    let region = flatten(regions, p.tolerance)?;
    let h = cut.heights;
    let params = m2d::ContourParams {
        tool_diameter: tool.diameter,
        stock_to_leave: p.stock_to_leave,
        clearance_z: h.clearance,
        retract_z: h.retract,
        top_z: h.top,
        bottom_z: h.bottom,
        stepdown: cut.stepdown,
        feed: cut.feeds.cut,
        plunge_feed: cut.feeds.plunge,
        climb: p.climb,
        side: match p.side {
            Side::Outside => m2d::Side::Outside,
            Side::Inside => m2d::Side::Inside,
        },
        lead: Lead::None,
        tolerance: p.tolerance,
        tab_count: 0,
        tab_width: 0.0,
        tab_height: 0.0,
        entry: Entry3D::Plunge,
        helix_radius: tool.diameter * 0.25,
        blend_turns: false,
        blend_radius: None,
        links: Links::PLANAR,
        picks: PathPicks::default(),
        stock_footprint: None,
    };
    let path = m2d::contour(&region, &params).map_err(|e| e.to_string())?;
    Ok(checked(path, &region, Mode::Boundary, tool, p.stock_to_leave, cut))
}

pub fn pocket(regions: &[Region2], tool: &ToolShape, p: &PocketParams, cut: &Cut) -> Result<Toolpath> {
    let entry = if p.ramp { Entry3D::Ramp } else { Entry3D::Plunge };
    clear(regions, tool, p, cut, PocketStrategy::Waterline, entry)
}

pub fn adaptive(regions: &[Region2], tool: &ToolShape, p: &PocketParams, cut: &Cut) -> Result<Toolpath> {
    clear(regions, tool, p, cut, PocketStrategy::Adaptive, Entry3D::Helix)
}

fn clear(regions: &[Region2], tool: &ToolShape, p: &PocketParams, cut: &Cut, strategy: PocketStrategy, entry: Entry3D) -> Result<Toolpath> {
    cut.check()?;
    tool.check()?;
    check_finish(p.stock_to_leave, p.tolerance, tool)?;
    if !(p.stepover > 0.0 && p.stepover <= tool.diameter) {
        return Err(format!("the stepover must be above 0 and at most the tool diameter ({} mm)", tool.diameter));
    }
    let region = flatten(regions, p.tolerance)?;
    let h = cut.heights;
    let params = m2d::PocketParams {
        tool_diameter: tool.diameter,
        stepover: p.stepover,
        stock_to_leave: p.stock_to_leave,
        clearance_z: h.clearance,
        top_z: h.top,
        bottom_z: h.bottom,
        stepdown: cut.stepdown,
        feed: cut.feeds.cut,
        plunge_feed: cut.feeds.plunge,
        climb: p.climb,
        strategy,
        retract_z: Some(h.retract),
        entry,
        helix_radius: tool.diameter * 0.25,
        optimal_load: DEFAULT_OPTIMAL_LOAD,
        blend_turns: false,
        blend_radius: None,
        links: Links::PLANAR,
    };
    params.validate().map_err(|e| e.to_string())?;
    let path = m2d::pocket_started_on(&region, &params, &[], &CornerRelief::default(), &StartSide::default()).map_err(|e| e.to_string())?;
    Ok(checked(path, &region, Mode::Area, tool, p.stock_to_leave, cut))
}

/// CamCraft's verifier on a fresh path; its findings ride along with the generator's notes.
fn checked(path: ClPath, region: &Region, mode: Mode, tool: &ToolShape, stock_to_leave: f64, cut: &Cut) -> Toolpath {
    let geom = tool.geom();
    let cx = VerifyContext {
        region,
        stock: None,
        model: None,
        tool: &geom,
        cutter: None,
        mode,
        stock_top_z: cut.heights.top,
        clearance_z: cut.heights.clearance,
        stock_to_leave,
        gouge_tol: 0.01,
        z_tol: 1e-3,
        finish_tol: None,
        fixtures: &[],
        spindle: None,
        model_excess: 0.0,
        file_tolerance: false,
        rims: &[],
        rim_top_z: None,
        lathe_axis: None,
        corner_reliefs: &[],
        plunge_stepdown: Some(cut.stepdown),
        thin_stock: None,
    };
    let mut warnings = path.notes.clone();
    let mut blocking = Vec::new();
    for w in verify(&path, &cx) {
        if w.blocks_post() { blocking.push(w.to_string()) } else { warnings.push(w.to_string()) }
    }
    Toolpath { path, warnings, blocking }
}

/// One operation of a program to post.
pub struct Section<'a> {
    pub name: &'a str,
    pub tool_number: u32,
    pub tool_diameter: f64,
    pub tool_kind: &'a str,
    pub spindle_rpm: f64,
    pub coolant: bool,
    pub path: &'a Toolpath,
    pub cut: Cut,
}

pub struct Posted {
    pub text: String,
    pub extension: &'static str,
    /// The post that wrote it.
    pub post: &'static str,
    /// The post script's own warnings.
    pub warnings: Vec<String>,
}

/// The posts built in, by name. `rs274` is the old name of the LinuxCNC post.
pub const POSTS: &[&str] = &["linuxcnc", "grbl", "fanuc", "haas"];

fn script(name: &str) -> Option<(&'static str, &'static str, &'static str)> {
    Some(match name.trim().to_ascii_lowercase().as_str() {
        "linuxcnc" | "rs274" => ("linuxcnc", include_str!("../../../vendor/camcraft/assets/posts/linuxcnc.cps"), "ngc"),
        "grbl" => ("grbl", include_str!("../../../vendor/camcraft/assets/posts/grbl.cps"), "nc"),
        "fanuc" => ("fanuc", include_str!("../../../vendor/camcraft/assets/posts/fanuc.cps"), "nc"),
        "haas" => ("haas", include_str!("../../../vendor/camcraft/assets/posts/haas.cps"), "nc"),
        _ => return None,
    })
}

pub fn is_post(name: &str) -> bool {
    script(name).is_some()
}

/// Posts the sections in order on CamCraft's default 3-axis machine. Each operation's first line
/// is preceded by a comment `name: T<n> D<d>`, which the simulation reads to split the program.
pub fn post(post_name: &str, setup_name: &str, work_offset: u8, sections: &[Section]) -> Result<Posted> {
    let (post, cps, extension) = script(post_name).ok_or_else(|| format!("unknown post `{post_name}` (built-in: {})", POSTS.join(", ")))?;
    if sections.is_empty() {
        return Err("there is nothing to post".into());
    }
    if let Some(s) = sections.iter().find(|s| !(s.spindle_rpm.is_finite() && s.spindle_rpm > 0.0 && s.spindle_rpm <= 200_000.0)) {
        return Err(format!("`{}`: the spindle speed must be above 0 and at most 200000 rpm", plain(s.name)));
    }
    if let Some(s) = sections.iter().find(|s| !s.path.blocking.is_empty()) {
        return Err(format!("`{}` cannot be posted: {}", plain(s.name), s.path.blocking.join("; ")));
    }
    let names: Vec<String> = sections.iter().map(|s| plain(s.name)).collect();
    let setup_name = plain(setup_name);
    let mut records = Vec::new();
    let mut starts = Vec::new();
    for (s, name) in sections.iter().zip(&names) {
        let h = s.cut.heights;
        let dump = Dump {
            op_name: name,
            tool_number: s.tool_number,
            tool_name: s.tool_kind,
            tool_diameter: s.tool_diameter,
            op_kind: "milling",
            setup_name: &setup_name,
            tool_kind: s.tool_kind,
            rpm: s.spindle_rpm,
            clearance_z: h.clearance,
            retract_z: h.retract,
            top_z: h.top,
            wcs: u32::from(work_offset.max(1)),
            stock_top_z: h.top,
            coolant: if s.coolant { CoolantMode::Flood } else { CoolantMode::Off },
            ..Dump::default()
        };
        starts.push(records.len());
        records.extend(cpost::dump(&s.path.path, &dump));
    }
    let machine: serde_json::Value = serde_json::from_str(cpost::preview::DEFAULT_VMC_JSON).map_err(|e| format!("the default machine: {e}"))?;
    let out = cpost::post(cps, &machine, &cnc::serialize(&records)).map_err(|e| e.to_string())?;
    Ok(Posted { text: with_sections(&out.program, &out.line_map, &starts, sections, &names), extension, post, warnings: out.warnings })
}

/// A name as a machine comment can carry it: no brackets, semicolons, percent signs or line
/// breaks, which a control would read as the comment's end or as code.
fn plain(text: &str) -> String {
    text.chars().map(|c| if c.is_alphanumeric() || " ._-+/=,#".contains(c) { c } else { '_' }).take(80).collect::<String>().trim().to_string()
}

/// The program with a section comment before the first line each section's records wrote.
fn with_sections(program: &str, map: &[cpost::engine::LineInfo], starts: &[usize], sections: &[Section], names: &[String]) -> String {
    let mut first_line = vec![None; sections.len()];
    for info in map {
        let Some(record) = info.record else { continue };
        let section = starts.iter().rposition(|s| *s <= record);
        if let Some(i) = section
            && let Some(slot) = first_line.get_mut(i)
        {
            let line = slot.get_or_insert(info.line);
            *line = (*line).min(info.line);
        }
    }
    let mut out = String::with_capacity(program.len() + 64 * sections.len());
    for (n, line) in program.lines().enumerate() {
        for (i, (s, name)) in sections.iter().zip(names).enumerate() {
            if first_line.get(i).copied().flatten() == Some(n) {
                out.push_str(&format!("({name}: T{} D{})\n", s.tool_number, s.tool_diameter));
            }
        }
        out.push_str(line);
        out.push('\n');
    }
    out
}

#[cfg(test)]
mod tests;
