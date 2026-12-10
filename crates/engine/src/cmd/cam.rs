//! CAM commands: tools, setups, 2D contour/pocket operations, and G-code posting through
//! `solidcraft-cam-engine` (CamCraft's libraries). Toolpaths are computed at post time and never stored on the design.
//! Geometry is a sketch profile or planar face (or explicit polylines); depths and feeds are
//! expressions evaluated when posting.

use cad_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use serde_json::{Value, json};
use solidcraft_cam_engine::{ContourParams, Cut, Feeds, Heights, POSTS, PocketParams, Section, Side, ToolShape, Toolpath, adaptive, contour, pocket};
use solidcraft_doc::cam::{
    CamAdaptiveParams, CamContourParams, CamCut, CamFaceRef, CamGeometry, CamOperation, CamPocketParams, CamSettings, CamSetup, CamSide, MAX_OPS,
    MAX_PRESETS, MAX_SETUPS, MAX_TOOLS, PolygonRegion, StockBox, Tool, ToolKind, WcsOriginMode, default_adaptive_params, default_contour_params,
    default_cut, default_pocket_params,
};
use solidcraft_doc::expr::Kind;
use solidcraft_doc::project::resolve_face_indices;
use solidcraft_doc::{Expr, FeatureKind, select_profiles};
use solidcraft_geom::prelude::*;
use solidcraft_sketch::{LinkGeom, LinkKind};

use super::CommandSpec;
use crate::params::{bad, bool_, expr, num, req_expr, str_, string_list, vec2, vec2_list, vec3};
use crate::schema::milling::{PathKind, PostParams, PostResult, ToolpathOperation, ToolpathParams, ToolpathResult};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const POST_CONTRACT: TypedContract<PostParams> = TypedContract::new();
const TOOLPATH_CONTRACT: TypedContract<ToolpathParams> = TypedContract::new();

/// Chord tolerance (mm) for the points of an arc in a reported toolpath.
const PATH_TOLERANCE: f64 = 0.01;

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("cam.tool.define", "Define Tool", tool_cmd).icon("hole").params(
        "number (1…9999); kind?: flat_endmill|ball_endmill|drill (default flat_endmill); diameter (mm); flute_length (mm); \
         description?; flutes?; spindle_rpm?; feed?; plunge_feed?; stepdown?; stepover?; \
         stick_out?; shaft_diameter?; material?: carbide|hss|cobalt|ceramic|diamond; holder_gauge?; holder_stiffness?; \
         shoulder_length?; overall_length?; tip_angle?: deg; vendor?; product_id?; product_url?; holder?: er16-sk40|er25-sk40|er32-sk40|shrink6-hsk63|shrink12-hsk63; \
         presets?: [{name, spindle_rpm, ramp_spindle_rpm?, feed, lead_in_feed?, lead_out_feed?, transition_feed?, ramp_feed?, plunge_feed, \
         coolant?: off|flood|mist|air|through_tool}] (the first one also sets spindle_rpm, feed and plunge_feed)",
    ),
    CommandSpec::new("cam.tool.remove", "Remove Tool", tool_remove).icon("delete").params("number"),
    CommandSpec::new("cam.setup", "CAM Setup", setup_cmd).icon("settings").params(
        "name?: Setup 1, Setup 2, … when omitted; work_offset?: 1…6 (G54…G59, default 1); \
         tool_axis?: [x,y,z] (programmed +Z, default [0,0,1]); \
         x_axis?: [x,y,z] (programmed +X, square to the tool axis; omitted, derived); \
         work_origin?: [x,y,z] mm part zero in the model (default [0,0,0]); \
         stock?: {min:[x,y,z], max:[x,y,z]}; stock_integrity?: {how_made, stress_relieved, alloy, plate_thickness_mm}; delete?: bool",
    ),
    CommandSpec::new("cam.op.contour", "2D Contour", contour_cmd).icon("cut").params(
        "setup; name; tool (number); sketch?: id or name, with profiles?: as solid.extrude; faces?: [{body, name, at?}]; \
         or outer: [[x,y],…] (or regions: [{outer, holes?}]); holes?: [[[x,y],…]]; \
         side?: outside|inside|on (default outside); climb?: bool (default true); stock_to_leave?; tolerance?; \
         ramp_angle?: deg (default 0); clearance?; retract?; top?; bottom (required unless cut given); stepdown?; \
         feed?; plunge_feed?; spindle_rpm?; coolant?",
    ),
    CommandSpec::new("cam.op.pocket", "2D Pocket", pocket_cmd).icon("hole").params(
        "setup; name; tool (number); sketch?: id or name, with profiles?; faces?; or outer/regions; holes?; \
         stepover? (default half the tool diameter); climb? (default true); stock_to_leave?; tolerance?; ramp_angle?: deg; \
         clearance?; retract?; top?; bottom; stepdown?; feed?; plunge_feed?; spindle_rpm?; coolant?",
    ),
    CommandSpec::new("cam.op.adaptive", "Adaptive Clear", adaptive_cmd).icon("hole").params(
        "setup; name; tool (number); sketch?: id or name, with profiles?; faces?; or outer/regions; holes?; \
         stepover? (default half the tool diameter); climb?; stock_to_leave?; tolerance?; \
         clearance?; retract?; top?; bottom; stepdown?; feed?; plunge_feed?; spindle_rpm?; coolant? \
         → constant-engagement clearing; narrow slots are crossed, not cleared",
    ),
    CommandSpec::new("cam.op.remove", "Remove CAM Operation", delete_op).icon("delete").params("setup; name"),
    CommandSpec::new("cam.post", "Post Process", crate::checked!("cam.post", post_cmd))
        .icon("export")
        .noundo()
        .contract(&POST_CONTRACT)
        .output(output_schema_for::<PostResult>)
        .params(
            "setup; post?: linuxcnc (also rs274) | grbl | fanuc | haas | name of a post saved on the design (default \
             linuxcnc); program?: name (default the setup's) → {format, extension, code, post, operations, work_offset, \
             cut_length, warnings}. Every toolpath is checked by CamCraft's verifier; its findings are in `warnings`.",
        ),
    CommandSpec::new("cam.toolpath", "Toolpaths", crate::checked!("cam.toolpath", toolpath_cmd))
        .icon("list")
        .noundo()
        .contract(&TOOLPATH_CONTRACT)
        .output(output_schema_for::<ToolpathResult>)
        .params(
            "setup; operation?: name (default every operation, in order); tolerance?: arc chord tolerance in mm (default 0.01, 0 < t ≤ 1) → {setup, operations: [{name, tool, error?, length_mm, \
             points: [[x,y,z]…] in model coordinates (mm), kinds: [rapid|feed|plunge…] with kinds[i] the move that ends at points[i]}]}. \
             An operation that does not build reports its error and the others still return. Read only: the design is not changed.",
        ),
    CommandSpec::new("cam.list", "List CAM", list_cmd).icon("list").noundo().params("→ tools, setups (with operations) and saved posts"),
];

fn tool_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.tool.define";
    let number = num(p, "number")
        .filter(|n| *n >= 1.0 && *n <= 9999.0 && n.fract() == 0.0)
        .map(|n| n as u32)
        .ok_or_else(|| bad(cmd, "`number` must be an integer 1…9999"))?;
    let kind = match str_(p, "kind").unwrap_or("flat_endmill") {
        "flat_endmill" => ToolKind::FlatEndmill,
        "ball_endmill" => ToolKind::BallEndmill,
        "drill" => ToolKind::Drill,
        other => return Err(bad(cmd, format!("unknown tool kind `{other}` (flat_endmill, ball_endmill, drill)"))),
    };
    let diameter = num(p, "diameter").ok_or_else(|| bad(cmd, "`diameter` is required (mm)"))?;
    let flute_length = num(p, "flute_length").ok_or_else(|| bad(cmd, "`flute_length` is required (mm)"))?;
    let mut tool = Tool::new(number, kind, diameter, flute_length);
    if let Some(d) = str_(p, "description") {
        tool.description = d.chars().take(256).collect();
    }
    if let Some(f) = num(p, "flutes").filter(|n| *n >= 1.0 && *n <= 100.0 && n.fract() == 0.0) {
        tool.flutes = f as u32;
    }
    tool.spindle_rpm = num(p, "spindle_rpm").or(tool.spindle_rpm);
    tool.feed = num(p, "feed").or(tool.feed);
    tool.plunge_feed = num(p, "plunge_feed").or(tool.plunge_feed);
    tool.stepdown = num(p, "stepdown").or(tool.stepdown);
    tool.stepover = num(p, "stepover").or(tool.stepover);
    tool.stick_out = num(p, "stick_out").or(tool.stick_out);
    tool.shaft_diameter = num(p, "shaft_diameter").or(tool.shaft_diameter);
    if let Some(m) = str_(p, "material") {
        tool.material = Some(m.chars().take(32).collect());
    }
    tool.holder_gauge = num(p, "holder_gauge").or(tool.holder_gauge);
    tool.holder_stiffness = num(p, "holder_stiffness").or(tool.holder_stiffness);
    tool.shoulder_length = num(p, "shoulder_length");
    tool.overall_length = num(p, "overall_length");
    tool.tip_angle = num(p, "tip_angle");
    for (key, field, max) in
        [("vendor", &mut tool.vendor, 120), ("product_id", &mut tool.product_id, 120), ("product_url", &mut tool.product_url, 512)]
    {
        if let Some(v) = str_(p, key) {
            *field = v.chars().take(max).collect();
        }
    }
    tool.holder = str_(p, "holder").map(str::to_string);
    if let Some(list) = p.get("presets") {
        if list.as_array().is_some_and(|a| a.len() > MAX_PRESETS) {
            return Err(bad(cmd, format!("a tool has at most {} cutting presets", MAX_PRESETS)));
        }
        let presets: Vec<solidcraft_doc::cam::CuttingPreset> =
            serde_json::from_value(list.clone()).map_err(|e| bad(cmd, format!("`presets`: {e}")))?;
        if let Some(first) = presets.first() {
            tool.spindle_rpm = Some(first.spindle_rpm);
            tool.feed = Some(first.feed);
            tool.plunge_feed = Some(first.plunge_feed);
        }
        tool.presets = presets;
    }
    tool.validate().map_err(|e| bad(cmd, e.to_string()))?;
    let doc = s.doc_mut();
    if doc.cam.tools.len() >= MAX_TOOLS && !doc.cam.tools.iter().any(|t| t.number == number) {
        return Err(bad(cmd, format!("a design has at most {MAX_TOOLS} tools")));
    }
    match doc.cam.tools.iter_mut().find(|t| t.number == number) {
        Some(slot) => *slot = tool.clone(),
        None => doc.cam.tools.push(tool.clone()),
    }
    doc.cam.tools.sort_by_key(|t| t.number);
    Ok(json!({"tool": tool}))
}

fn tool_remove(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.tool.remove";
    let number = num(p, "number")
        .filter(|n| *n >= 1.0 && *n <= 9999.0 && n.fract() == 0.0)
        .map(|n| n as u32)
        .ok_or_else(|| bad(cmd, "`number` must be an integer 1…9999"))?;
    let doc = s.doc_mut();
    if doc.cam.setups.iter().any(|setup| setup.operations.iter().any(|op| op.tool() == number)) {
        return Err(bad(cmd, format!("tool {number} is used by an operation")));
    }
    let before = doc.cam.tools.len();
    doc.cam.tools.retain(|t| t.number != number);
    if doc.cam.tools.len() == before {
        return Err(bad(cmd, format!("no tool {number}")));
    }
    Ok(json!({"deleted": number}))
}

fn setup_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.setup";
    let named = str_(p, "name").map(str::trim).filter(|n| !n.is_empty() && n.len() <= 128).map(str::to_string);
    if bool_(p, "delete").unwrap_or(false) {
        let name = named.ok_or_else(|| bad(cmd, "`name` is required to delete a setup"))?;
        let doc = s.doc_mut();
        let before = doc.cam.setups.len();
        doc.cam.setups.retain(|x| x.name != name);
        if doc.cam.setups.len() == before {
            return Err(bad(cmd, format!("no setup `{name}`")));
        }
        return Ok(json!({"deleted": name}));
    }
    let name = named.unwrap_or_else(|| s.doc.cam.unused_setup_name());
    let existing = s.doc.cam.setup(&name).cloned();
    let work_offset = num(p, "work_offset").map_or(existing.as_ref().map(|e| e.work_offset).unwrap_or(1), |n| n as u8);
    let tool_axis = match p.get("tool_axis") {
        Some(v) => {
            let a = vec3(v).ok_or_else(|| bad(cmd, "`tool_axis` must be [x, y, z]"))?;
            [a.x, a.y, a.z]
        }
        None => existing.as_ref().map(|e| e.tool_axis).unwrap_or([0.0, 0.0, 1.0]),
    };
    let work_origin = match p.get("work_origin") {
        Some(v) => {
            let a = vec3(v).ok_or_else(|| bad(cmd, "`work_origin` must be [x, y, z]"))?;
            [a.x, a.y, a.z]
        }
        None => existing.as_ref().map(|e| e.work_origin).unwrap_or([0.0, 0.0, 0.0]),
    };
    let x_axis = match p.get("x_axis") {
        Some(v) => {
            let a = vec3(v).ok_or_else(|| bad(cmd, "`x_axis` must be [x, y, z]"))?;
            Some([a.x, a.y, a.z])
        }
        None => existing.as_ref().and_then(|e| e.x_axis),
    };
    let stock = match p.get("stock") {
        None => existing.as_ref().and_then(|e| e.stock),
        Some(v) if v.get("min").is_some() => Some(stock_box(cmd, v)?),
        Some(_) => existing.as_ref().and_then(|e| e.stock),
    };
    let mut setup = CamSetup::new(&name);
    setup.work_offset = work_offset;
    setup.tool_axis = tool_axis;
    setup.x_axis = x_axis;
    setup.work_origin = work_origin;
    setup.stock = stock;
    setup.stock_spec = parse_value(cmd, p, "stock_spec", existing.as_ref().map(|e| e.stock_spec.clone()).unwrap_or_default())?;
    setup.wcs = parse_value(cmd, p, "wcs", existing.as_ref().map(|e| e.wcs.clone()).unwrap_or_default())?;
    setup.wcs_orientation = parse_value(cmd, p, "wcs_orientation", existing.as_ref().map(|e| e.wcs_orientation).unwrap_or_default())?;
    setup.wcs_origin_mode =
        parse_value(cmd, p, "wcs_origin_mode", existing.as_ref().map(|e| e.wcs_origin_mode).unwrap_or(WcsOriginMode::SelectedPoint))?;
    setup.box_point = parse_value(cmd, p, "box_point", existing.as_ref().map(|e| e.box_point).unwrap_or_default())?;
    setup.flip_z = bool_(p, "flip_z").unwrap_or(existing.as_ref().map(|e| e.flip_z).unwrap_or(false));
    setup.flip_x = bool_(p, "flip_x").unwrap_or(existing.as_ref().map(|e| e.flip_x).unwrap_or(false));
    setup.model_bodies = if p.get("model_bodies").is_some() {
        string_list(cmd, p, "model_bodies")?
    } else {
        existing.as_ref().map(|e| e.model_bodies.clone()).unwrap_or_default()
    };
    setup.operation_type = parse_value(cmd, p, "operation_type", existing.as_ref().map(|e| e.operation_type).unwrap_or_default())?;
    setup.post_opts = parse_value(cmd, p, "post_opts", existing.as_ref().map(|e| e.post_opts.clone()).unwrap_or_default())?;
    setup.machine = match p.get("machine") {
        Some(Value::String(s)) if !s.is_empty() => Some(s.clone()),
        Some(Value::Null) => None,
        Some(_) => return Err(bad(cmd, "`machine` must be a name or null")),
        None => existing.as_ref().and_then(|e| e.machine.clone()),
    };
    setup.post = match p.get("post") {
        Some(Value::String(s)) if !s.is_empty() => Some(s.clone()),
        Some(Value::Null) => None,
        Some(_) => return Err(bad(cmd, "`post` must be a name or null")),
        None => existing.as_ref().and_then(|e| e.post.clone()),
    };
    setup.stock_integrity = parse_value(cmd, p, "stock_integrity", existing.as_ref().map(|e| e.stock_integrity.clone()).unwrap_or_default())?;
    if p.get("wcs").is_some() {
        setup.work_origin = setup.wcs.origin;
        setup.tool_axis = setup.wcs.z_axis();
        setup.x_axis = Some(setup.wcs.x_axis);
    } else if existing.is_none() {
        setup.wcs.origin = setup.work_origin;
    }
    if (1..=6).contains(&setup.post_opts.wcs_offset) && p.get("post_opts").is_some() && p.get("work_offset").is_none() {
        setup.work_offset = setup.post_opts.wcs_offset as u8;
    }
    if let Some(existing) = &existing {
        setup.operations = existing.operations.clone();
    }
    setup.validate().map_err(|e| bad(cmd, e.to_string()))?;
    let doc = s.doc_mut();
    if doc.cam.setups.len() >= MAX_SETUPS && !doc.cam.setups.iter().any(|x| x.name == name) {
        return Err(bad(cmd, format!("a design has at most {MAX_SETUPS} setups")));
    }
    match doc.cam.setups.iter_mut().find(|x| x.name == name) {
        Some(slot) => {
            let operations = std::mem::take(&mut slot.operations);
            *slot = setup.clone();
            slot.operations = operations;
        }
        None => doc.cam.setups.push(setup.clone()),
    }
    Ok(json!({"setup": setup_json(s.doc.cam.setup(&name).unwrap_or(&setup))}))
}

fn parse_value<T: serde::de::DeserializeOwned>(cmd: &str, p: &Value, k: &str, fallback: T) -> Result<T> {
    match p.get(k) {
        None => Ok(fallback),
        Some(v) => serde_json::from_value(v.clone()).map_err(|e| bad(cmd, format!("`{k}`: {e}"))),
    }
}

fn stock_box(cmd: &str, v: &Value) -> Result<StockBox> {
    let min = v.get("min").and_then(Value::as_array).filter(|a| a.len() == 3);
    let max = v.get("max").and_then(Value::as_array).filter(|a| a.len() == 3);
    let (Some(min), Some(max)) = (min, max) else {
        return Err(bad(cmd, "`stock` must be {min:[x,y,z], max:[x,y,z]}"));
    };
    let parse = |a: &[Value]| -> Result<[f64; 3]> {
        Ok([
            a[0].as_f64().filter(|x| x.is_finite()).ok_or_else(|| bad(cmd, "stock coordinates must be finite"))?,
            a[1].as_f64().filter(|x| x.is_finite()).ok_or_else(|| bad(cmd, "stock coordinates must be finite"))?,
            a[2].as_f64().filter(|x| x.is_finite()).ok_or_else(|| bad(cmd, "stock coordinates must be finite"))?,
        ])
    };
    let box_ = StockBox { min: parse(min)?, max: parse(max)? };
    box_.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(box_)
}

fn contour_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "cam.op.contour", OpKind::Contour)
}

fn pocket_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "cam.op.pocket", OpKind::Pocket)
}

fn adaptive_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "cam.op.adaptive", OpKind::Adaptive)
}

/// Which operation `op_cmd` builds.
#[derive(Clone, Copy, PartialEq)]
enum OpKind {
    Contour,
    Pocket,
    Adaptive,
}

fn op_cmd(s: &mut Session, p: &Value, cmd: &str, kind: OpKind) -> Result<Value> {
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`setup` is required"))?.to_string();
    let name = str_(p, "name").map(str::trim).filter(|n| !n.is_empty() && n.len() <= 128).ok_or_else(|| bad(cmd, "`name` is required"))?.to_string();
    let tool_n =
        num(p, "tool").filter(|n| *n >= 1.0 && n.fract() == 0.0).map(|n| n as u32).ok_or_else(|| bad(cmd, "`tool` must be a tool number"))?;
    let tool = s.doc.cam.tool(tool_n).cloned().ok_or_else(|| bad(cmd, format!("no tool {tool_n} (cam.tool.define first)")))?;
    let geometry = geometry_param(s, cmd, p)?;
    let cut = cut_param(cmd, p, &tool)?;
    let spindle_rpm = num(p, "spindle_rpm").or(tool.spindle_rpm);
    let coolant = bool_(p, "coolant").unwrap_or(false);
    let op = match kind {
        OpKind::Contour => {
            let mut params = default_contour_params();
            if let Some(side) = str_(p, "side") {
                params.side = parse_side(cmd, side)?;
            }
            if let Some(c) = bool_(p, "climb") {
                params.climb = c;
            }
            if let Some(v) = expr(p, "stock_to_leave") {
                params.stock_to_leave = v;
            }
            if let Some(v) = expr(p, "tolerance") {
                params.tolerance = v;
            }
            if let Some(v) = expr(p, "ramp_angle") {
                params.ramp_angle = v;
            }
            CamOperation::Contour { name: name.clone(), tool: tool_n, geometry, params, cut, spindle_rpm, coolant }
        }
        OpKind::Pocket | OpKind::Adaptive => {
            let stepover = match expr(p, "stepover") {
                Some(e) => e,
                None => match tool.stepover {
                    Some(v) => Expr::new(format!("{v} mm")),
                    None => Expr::new(format!("{} mm", tool.diameter * 0.5)),
                },
            };

            if kind == OpKind::Pocket {
                let mut params = default_pocket_params(stepover);
                if let Some(c) = bool_(p, "climb") {
                    params.climb = c;
                }
                if let Some(v) = expr(p, "stock_to_leave") {
                    params.stock_to_leave = v;
                }
                if let Some(v) = expr(p, "tolerance") {
                    params.tolerance = v;
                }
                if let Some(v) = expr(p, "ramp_angle") {
                    params.ramp_angle = v;
                }
                CamOperation::Pocket { name: name.clone(), tool: tool_n, geometry, params, cut, spindle_rpm, coolant }
            } else {
                let mut params = default_adaptive_params(stepover);
                if let Some(c) = bool_(p, "climb") {
                    params.climb = c;
                }
                if let Some(v) = expr(p, "stock_to_leave") {
                    params.stock_to_leave = v;
                }
                if let Some(v) = expr(p, "tolerance") {
                    params.tolerance = v;
                }
                CamOperation::Adaptive { name: name.clone(), tool: tool_n, geometry, params, cut, spindle_rpm, coolant }
            }
        }
    };
    op.validate().map_err(|e| bad(cmd, e.to_string()))?;
    let setup = s.doc.cam.setup(&setup_name).cloned().ok_or_else(|| bad(cmd, format!("no setup `{setup_name}` (cam.setup first)")))?;
    build_path(s, &setup, &op).map_err(|e| bad(cmd, e))?;
    let doc = s.doc_mut();
    let setup = doc.cam.setup_mut(&setup_name).ok_or_else(|| bad(cmd, format!("no setup `{setup_name}` (cam.setup first)")))?;
    if let Some(slot) = setup.operations.iter_mut().find(|o| o.name() == name) {
        *slot = op;
    } else {
        if setup.operations.len() >= MAX_OPS {
            return Err(bad(cmd, format!("a setup has at most {MAX_OPS} operations")));
        }
        setup.operations.push(op);
    }
    Ok(json!({"setup": setup_name, "operation": name}))
}

fn parse_side(cmd: &str, side: &str) -> Result<CamSide> {
    match side {
        "outside" => Ok(CamSide::Outside),
        "inside" => Ok(CamSide::Inside),
        "on" => Ok(CamSide::On),
        other => Err(bad(cmd, format!("`side` must be outside, inside or on (not `{other}`)"))),
    }
}

fn geometry_param(s: &Session, cmd: &str, p: &Value) -> Result<CamGeometry> {
    if p.get("sketch").is_some() {
        let key = super::sketch_key(p.get("sketch")).ok_or_else(|| bad(cmd, "`sketch` must be a sketch id or name"))?;
        let sketch = match s.doc.find_feature(&key) {
            Some(f) if matches!(f.kind, FeatureKind::Sketch { .. }) => f.id,
            _ => return Err(bad(cmd, format!("no sketch `{key}`"))),
        };
        let profiles = super::feature_profiles(p, cmd)?;
        return Ok(CamGeometry::Sketch { sketch, profiles });
    }
    if let Some(arr) = p.get("faces").and_then(Value::as_array) {
        if arr.is_empty() {
            return Err(bad(cmd, "`faces` is empty"));
        }
        let mut faces = Vec::new();
        for v in arr {
            let body = v.get("body").and_then(Value::as_str).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "each face needs `body`"))?;
            let name = v.get("name").and_then(Value::as_str).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "each face needs `name`"))?;
            let at = match v.get("at") {
                None => [0.0, 0.0, 0.0],
                Some(a) => {
                    let p = vec3(a).ok_or_else(|| bad(cmd, "`at` must be [x, y, z]"))?;
                    [p.x, p.y, p.z]
                }
            };
            faces.push(CamFaceRef { body: body.to_string(), name: name.to_string(), at });
        }
        return Ok(CamGeometry::Faces { faces });
    }
    Ok(CamGeometry::Polygons { regions: regions_param(cmd, p)? })
}

fn regions_param(cmd: &str, p: &Value) -> Result<Vec<PolygonRegion>> {
    if let Some(arr) = p.get("regions").and_then(Value::as_array) {
        return arr.iter().map(|v| polygon_region(cmd, v)).collect();
    }
    let outer = vec2_list(cmd, p, "outer", solidcraft_doc::cam::MAX_LOOP_POINTS)?;
    if outer.len() < 3 {
        return Err(bad(cmd, "`outer` needs at least 3 points (or pass `sketch`, `faces`, or `regions`)"));
    }
    let holes = match p.get("holes") {
        None => Vec::new(),
        Some(Value::Array(hs)) => hs
            .iter()
            .map(|h| {
                let pts = h.as_array().ok_or_else(|| bad(cmd, "`holes` must be a list of point lists"))?;
                if pts.len() < 3 || pts.len() > solidcraft_doc::cam::MAX_LOOP_POINTS {
                    return Err(bad(cmd, "each hole needs 3 to 10000 points"));
                }
                pts.iter().map(|v| vec2(v).map(|p| [p.x, p.y]).ok_or_else(|| bad(cmd, "hole points must be [x, y]"))).collect::<Result<Vec<_>>>()
            })
            .collect::<Result<Vec<_>>>()?,
        _ => return Err(bad(cmd, "`holes` must be a list of point lists")),
    };
    let region = PolygonRegion { outer: outer.into_iter().map(|p| [p.x, p.y]).collect(), holes };
    region.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(vec![region])
}

fn polygon_region(cmd: &str, v: &Value) -> Result<PolygonRegion> {
    let outer = v
        .get("outer")
        .and_then(Value::as_array)
        .ok_or_else(|| bad(cmd, "each region needs `outer`: [[x,y],…]"))?
        .iter()
        .map(|p| vec2(p).map(|p| [p.x, p.y]).ok_or_else(|| bad(cmd, "region points must be [x, y]")))
        .collect::<Result<Vec<_>>>()?;
    let holes = match v.get("holes") {
        None => Vec::new(),
        Some(Value::Array(hs)) => hs
            .iter()
            .map(|h| {
                h.as_array()
                    .ok_or_else(|| bad(cmd, "holes must be point lists"))?
                    .iter()
                    .map(|p| vec2(p).map(|p| [p.x, p.y]).ok_or_else(|| bad(cmd, "hole points must be [x, y]")))
                    .collect::<Result<Vec<_>>>()
            })
            .collect::<Result<Vec<_>>>()?,
        _ => return Err(bad(cmd, "`holes` must be a list of point lists")),
    };
    let region = PolygonRegion { outer, holes };
    region.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(region)
}

fn cut_param(cmd: &str, p: &Value, tool: &Tool) -> Result<CamCut> {
    let src = p.get("cut").unwrap_or(p);
    let bottom = req_expr(cmd, src, "bottom")?;
    let top = expr(src, "top").unwrap_or_else(|| Expr::new("0 mm"));
    let retract = expr(src, "retract").unwrap_or_else(|| Expr::new("2 mm"));
    let clearance = expr(src, "clearance").unwrap_or_else(|| Expr::new("10 mm"));
    let stepdown = match expr(src, "stepdown") {
        Some(e) => e,
        None => match tool.stepdown {
            Some(v) => Expr::new(format!("{v} mm")),
            None => Expr::new(format!("{} mm", tool.diameter * 0.5)),
        },
    };
    let feed = match expr(src, "feed") {
        Some(e) => e,
        None => match tool.feed {
            Some(v) => Expr::new(format!("{v} mm")),
            None => Expr::new("600 mm"),
        },
    };
    let plunge_feed = match expr(src, "plunge_feed") {
        Some(e) => e,
        None => match tool.plunge_feed {
            Some(v) => Expr::new(format!("{v} mm")),
            None => Expr::new("200 mm"),
        },
    };
    let mut cut = default_cut(bottom, stepdown);
    cut.top = top;
    cut.retract = retract;
    cut.clearance = clearance;
    cut.feed = feed;
    cut.plunge_feed = plunge_feed;
    Ok(cut)
}

fn delete_op(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.op.remove";
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`setup` is required"))?.to_string();
    let name = str_(p, "name").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`name` is required"))?.to_string();
    let doc = s.doc_mut();
    let setup = doc.cam.setup_mut(&setup_name).ok_or_else(|| bad(cmd, format!("no setup `{setup_name}`")))?;
    let before = setup.operations.len();
    setup.operations.retain(|o| o.name() != name);
    if setup.operations.len() == before {
        return Err(bad(cmd, format!("no operation `{name}` in setup `{setup_name}`")));
    }
    Ok(json!({"deleted": name, "setup": setup_name}))
}

fn post_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.post";
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`setup` is required"))?.to_string();
    let setup = s.doc.cam.setup(&setup_name).cloned().ok_or_else(|| bad(cmd, format!("no setup `{setup_name}`")))?;
    if setup.operations.is_empty() {
        return Err(bad(cmd, format!("setup `{setup_name}` has no operations")));
    }
    let post_name = resolve_post(&s.doc.cam, str_(p, "post").or(setup.post.as_deref()).unwrap_or("linuxcnc")).map_err(|e| bad(cmd, e))?;
    let mut paths = Vec::new();
    for op in &setup.operations {
        let tool = s.doc.cam.tool(op.tool()).cloned().ok_or_else(|| bad(cmd, format!("operation `{}` needs tool {}", op.name(), op.tool())))?;
        let path = build_path(s, &setup, op).map_err(|e| bad(cmd, format!("{}: {e}", op.name())))?;
        let cut = engine_cut(s, op.cut()).map_err(|e| bad(cmd, e))?;
        let (spindle_rpm, coolant) = match op {
            CamOperation::Contour { spindle_rpm, coolant, .. }
            | CamOperation::Pocket { spindle_rpm, coolant, .. }
            | CamOperation::Adaptive { spindle_rpm, coolant, .. } => (spindle_rpm.or(tool.spindle_rpm).unwrap_or(6000.0), *coolant),
        };
        paths.push((op.name().to_string(), tool, spindle_rpm, coolant, path, cut));
    }
    let sections: Vec<Section> = paths
        .iter()
        .map(|(name, tool, spindle_rpm, coolant, path, cut)| Section {
            name,
            tool_number: tool.number,
            tool_diameter: tool.diameter,
            tool_kind: tool.kind.label(),
            spindle_rpm: *spindle_rpm,
            coolant: *coolant,
            path,
            cut: *cut,
        })
        .collect();
    let code = solidcraft_cam_engine::post(&post_name, str_(p, "program").unwrap_or(setup.name.as_str()), setup.work_offset, &sections)
        .map_err(|e| bad(cmd, e))?;
    let mut warnings = Vec::new();
    for (name, .., path, _) in &paths {
        warnings.extend(path.warnings.iter().map(|w| format!("{name}: {w}")));
    }
    warnings.extend(code.warnings);
    let result = PostResult {
        format: "gcode".into(),
        extension: code.extension.into(),
        code: code.text,
        post: code.post.into(),
        operations: paths.len() as u64,
        work_offset: setup.work_offset,
        cut_length: paths.iter().map(|(.., path, _)| path.lengths().0).sum(),
        warnings,
    };
    serde_json::to_value(result).map_err(|e| bad(cmd, e.to_string()))
}

/// A post saved on the design is chosen by its name; the engine posts with the built-in script of that name.
fn resolve_post(cam: &CamSettings, name: &str) -> std::result::Result<String, String> {
    let name = cam.post(name).map_or(name, |p| p.name.as_str());
    if solidcraft_cam_engine::is_post(name) { Ok(name.to_string()) } else { Err(format!("unknown post `{name}` (built-in: {})", POSTS.join(", "))) }
}

pub(super) struct WorkFrame {
    o: Vec3,
    x: Vec3,
    y: Vec3,
    z: Vec3,
}

impl WorkFrame {
    pub(super) fn local(&self, p: Vec3) -> Vec3 {
        let d = p - self.o;
        Vec3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z))
    }

    /// The inverse of `local`: a work point in model coordinates.
    pub(super) fn model(&self, w: Vec3) -> Vec3 {
        self.o + self.x * w.x + self.y * w.y + self.z * w.z
    }
}

fn toolpath_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.toolpath";
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`setup` is required"))?.to_string();
    let only = match p.get("operation") {
        None | Some(Value::Null) => None,
        Some(Value::String(n)) => Some(n.trim().to_string()),
        Some(_) => return Err(bad(cmd, "`operation` must be an operation's name")),
    };
    let setup = s.doc.cam.setup(&setup_name).cloned().ok_or_else(|| bad(cmd, format!("no setup `{setup_name}`")))?;
    if let Some(name) = &only
        && !setup.operations.iter().any(|o| o.name() == name)
    {
        return Err(bad(cmd, format!("no operation `{name}` in setup `{setup_name}`")));
    }
    let tolerance = match p.get("tolerance") {
        None | Some(Value::Null) => PATH_TOLERANCE,
        Some(v) => v
            .as_f64()
            .filter(|t| t.is_finite() && *t > 0.0 && *t <= 1.0)
            .ok_or_else(|| bad(cmd, "`tolerance` must be a chord tolerance in mm, 0 < t ≤ 1"))?,
    };
    let frame = work_frame(&setup).map_err(|e| bad(cmd, e))?;
    let mut operations = Vec::new();
    for op in setup.operations.iter().filter(|o| only.as_deref().is_none_or(|n| o.name() == n)) {
        let mut out =
            ToolpathOperation { name: op.name().to_string(), tool: op.tool(), error: None, length_mm: 0.0, points: Vec::new(), kinds: Vec::new() };
        match build_path(s, &setup, op) {
            Ok(path) => fill_path(&mut out, &path, &frame, tolerance),
            Err(e) => out.error = Some(e),
        }
        operations.push(out);
    }
    serde_json::to_value(ToolpathResult { setup: setup_name, operations }).map_err(|e| bad(cmd, e.to_string()))
}

/// The path's points in model coordinates, each with the kind of the move that ends there.
fn fill_path(out: &mut ToolpathOperation, path: &Toolpath, frame: &WorkFrame, tolerance: f64) {
    let (cut, rapid) = path.lengths();
    out.length_mm = cut + rapid;
    let mut prev: Option<Vec3> = None;
    for (w, cutting) in path.points(tolerance) {
        let w = Vec3::new(w[0], w[1], w[2]);
        let kind = match prev {
            _ if !cutting => PathKind::Rapid,
            // A feed that only goes down (no XY motion) is a plunge.
            Some(p) if (w.x - p.x).hypot(w.y - p.y) <= 1e-9 && w.z < p.z - 1e-9 => PathKind::Plunge,
            _ => PathKind::Feed,
        };
        prev = Some(w);
        let m = frame.model(w);
        out.points.push([m.x, m.y, m.z]);
        out.kinds.push(kind);
    }
}

/// Work X and Y for a tool axis. Along a world axis they are world axes too.
fn axes(axis: Vec3) -> Option<(Vec3, Vec3, Vec3)> {
    let z = axis.normalized().filter(|z| z.is_finite())?;
    let x = if z.z.abs() > 1.0 - 1e-9 || z.y.abs() > 1.0 - 1e-9 {
        Vec3::new(1.0, 0.0, 0.0)
    } else if z.x.abs() > 1.0 - 1e-9 {
        Vec3::new(0.0, z.x.signum(), 0.0)
    } else {
        Vec3::new(0.0, 0.0, 1.0).cross(z).normalized()?
    };
    // The snapped axes above are only nearly square to a nearly vertical tool axis.
    let x = (x - z * x.dot(z)).normalized()?;
    Some((x, z.cross(x), z))
}

pub(super) fn work_frame(setup: &CamSetup) -> std::result::Result<WorkFrame, String> {
    let z = setup.tool_axis_vec().normalized().filter(|z| z.is_finite()).ok_or("the setup's tool axis is not a direction")?;
    let x = match setup.x_axis {
        Some(a) => {
            let x = Vec3::new(a[0], a[1], a[2]).normalized().filter(|x| x.is_finite()).ok_or("the setup's X axis is not a direction")?;
            if x.dot(z).abs() > 1e-6 {
                return Err("the setup's X axis must be square to the tool axis".into());
            }
            x
        }
        None => axes(z).ok_or("the setup's tool axis is not a direction")?.0,
    };
    let y = z.cross(x);
    let y = y.normalized().filter(|y| y.is_finite()).ok_or("the setup's axes do not form a frame")?;
    Ok(WorkFrame { o: setup.work_origin_vec(), x, y, z })
}

/// Sketch-plane regions in a setup's XY. The sketch plane must face along the tool axis.
fn to_setup(plane: &Plane, frame: &WorkFrame, regions: &[Region2]) -> std::result::Result<Vec<Region2>, String> {
    let facing = plane.normal().dot(frame.z);
    if !(facing.abs() > 1.0 - 1e-9) {
        return Err("not supported yet: operations on a sketch or face that is not square to the setup's tool axis".into());
    }
    let mirrored = facing < 0.0;
    let x_axis = plane.dir_to_world(Vec2::new(1.0, 0.0));
    let turn = x_axis.dot(frame.y).atan2(x_axis.dot(frame.x));
    let point = |p: Vec2| {
        let w = frame.local(plane.to_world(p));
        Vec2::new(w.x, w.y)
    };
    let seg = |s: &Seg2| match *s {
        Seg2::Line { a, b } => Seg2::Line { a: point(a), b: point(b) },
        Seg2::Arc { center, radius, start, sweep } => Seg2::Arc {
            center: point(center),
            radius,
            start: if mirrored { turn - start } else { turn + start },
            sweep: if mirrored { -sweep } else { sweep },
        },
        Seg2::Cubic { p0, p1, p2, p3 } => Seg2::Cubic { p0: point(p0), p1: point(p1), p2: point(p2), p3: point(p3) },
        Seg2::Conic { a, apex, b, w } => Seg2::Conic { a: point(a), apex: point(apex), b: point(b), w },
        Seg2::Bezier { n, p } => Seg2::Bezier { n, p: p.map(point) },
    };
    let lp = |l: &Loop2| Loop2 { segs: l.segs.iter().map(seg).collect() };
    Ok(regions.iter().map(|r| Region2 { outer: lp(&r.outer), holes: r.holes.iter().map(lp).collect() }).collect())
}

fn outline(geom: &[LinkGeom]) -> std::result::Result<Region2, String> {
    let mut loops: Vec<Loop2> = Vec::new();
    let mut open: Vec<Seg2> = Vec::new();
    for g in geom {
        match *g {
            LinkGeom::Point(_) => {}
            LinkGeom::Line(a, b) => open.push(Seg2::Line { a, b }),
            LinkGeom::Circle(c, r) => loops.push(Loop2::circle(c, r)),
            LinkGeom::Arc { c, a, b } => {
                let (start, end) = ((a - c).angle(), (b - c).angle());
                let sweep = (end - start).rem_euclid(std::f64::consts::TAU);
                open.push(Seg2::Arc { center: c, radius: a.dist(c), start, sweep: if sweep > 1e-12 { sweep } else { std::f64::consts::TAU } });
            }
            LinkGeom::Conic { a, apex, b, rho } if rho > 1e-6 && rho < 1.0 - 1e-6 => open.push(Seg2::Conic { a, apex, b, w: rho / (1.0 - rho) }),
            _ => return Err("not supported yet: faces with elliptical or spline edges".into()),
        }
    }
    if open.len() > 20_000 {
        return Err("the face has too many edges".into());
    }
    const JOIN: f64 = 1e-3;
    let mut used = vec![false; open.len()];
    for first in 0..open.len() {
        if used.get(first).copied().unwrap_or(true) {
            continue;
        }
        let Some(seed) = open.get(first).copied() else { continue };
        if let Some(flag) = used.get_mut(first) {
            *flag = true;
        }
        let mut chain = vec![seed];
        let origin = seed.start();
        let mut end = seed.end();
        while end.dist(origin) > JOIN {
            let next = open.iter().zip(&used).enumerate().filter(|(_, (_, taken))| !**taken).find_map(|(i, (seg, _))| {
                if seg.start().dist(end) <= JOIN {
                    Some((i, *seg))
                } else if seg.end().dist(end) <= JOIN {
                    Some((i, seg.reversed()))
                } else {
                    None
                }
            });
            let Some((i, seg)) = next else { return Err("the face's edges do not form closed loops".into()) };
            if let Some(flag) = used.get_mut(i) {
                *flag = true;
            }
            end = seg.end();
            chain.push(seg);
        }
        loops.push(Loop2 { segs: chain });
    }
    let outer = loops
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.signed_area().abs().total_cmp(&b.1.signed_area().abs()))
        .map(|(i, _)| i)
        .ok_or("the face has no outline")?;
    let outer = loops.remove(outer);
    Ok(Region2 { outer, holes: loops })
}

fn resolve_geometry(s: &Session, setup: &CamSetup, source: &CamGeometry) -> std::result::Result<Vec<Region2>, String> {
    let frame = work_frame(setup)?;
    let state = s.model.state();
    match source {
        CamGeometry::Polygons { regions } => regions.iter().map(|r| r.to_region().map_err(|e| e.to_string())).collect(),
        CamGeometry::Sketch { sketch, profiles } => {
            let sketch = state.sketch(*sketch).ok_or("its sketch is not built (deleted, rolled back, suppressed or failed)")?;
            let regions = select_profiles(sketch, profiles).map_err(|e| e.to_string())?;
            to_setup(&sketch.plane, &frame, &regions)
        }
        CamGeometry::Faces { faces } => {
            let mut regions = Vec::new();
            for face in faces {
                let body = state.body(&face.body).ok_or_else(|| format!("body `{}` is gone", face.body))?;
                let (index, ..) = solidcraft_doc::naming::face_on_body(body, &face.name, face.at_vec())
                    .ok_or_else(|| format!("its face on `{}` is gone", face.body))?;
                let plane = body.body.planar_face(index).ok_or("a picked face is not planar")?;
                let resolved = resolve_face_indices(&state, &plane, LinkKind::Project, &face.body, &[index], &Default::default(), None, false)
                    .map_err(|e| e.to_string())?;
                let region = outline(&resolved.geom)?;
                regions.extend(to_setup(&plane, &frame, &[region])?);
            }
            Ok(regions)
        }
    }
}

fn eval_len(s: &Session, e: &Expr, key: &str) -> std::result::Result<f64, String> {
    s.doc.eval(e.as_str(), Kind::Length).map_err(|err| format!("{key}: {err}"))
}

fn eval_ang(s: &Session, e: &Expr, key: &str) -> std::result::Result<f64, String> {
    s.doc.eval(e.as_str(), Kind::Angle).map_err(|err| format!("{key}: {err}"))
}

fn engine_cut(s: &Session, cut: &CamCut) -> std::result::Result<Cut, String> {
    let heights = Heights {
        clearance: eval_len(s, &cut.clearance, "clearance")?,
        retract: eval_len(s, &cut.retract, "retract")?,
        top: eval_len(s, &cut.top, "top")?,
        bottom: eval_len(s, &cut.bottom, "bottom")?,
    };
    let feeds = Feeds { cut: eval_len(s, &cut.feed, "feed")?, plunge: eval_len(s, &cut.plunge_feed, "plunge_feed")? };
    let stepdown = eval_len(s, &cut.stepdown, "stepdown")?;
    Ok(Cut { heights, feeds, stepdown })
}

fn engine_contour(s: &Session, p: &CamContourParams) -> std::result::Result<ContourParams, String> {
    Ok(ContourParams {
        side: match p.side {
            CamSide::Outside => Side::Outside,
            CamSide::Inside => Side::Inside,
            CamSide::On => return Err("a contour on the line is not available with the CamCraft engine; pick outside or inside".into()),
        },
        climb: p.climb,
        stock_to_leave: eval_len(s, &p.stock_to_leave, "stock_to_leave")?,
        tolerance: eval_len(s, &p.tolerance, "tolerance")?,
    })
}

fn engine_pocket(s: &Session, p: &CamPocketParams) -> std::result::Result<PocketParams, String> {
    Ok(PocketParams {
        stepover: eval_len(s, &p.stepover, "stepover")?,
        climb: p.climb,
        stock_to_leave: eval_len(s, &p.stock_to_leave, "stock_to_leave")?,
        tolerance: eval_len(s, &p.tolerance, "tolerance")?,
        // CamCraft's ramp takes its own angle; any angle the design sets asks for a ramp.
        ramp: eval_ang(s, &p.ramp_angle, "ramp_angle")? > 0.0,
    })
}

fn engine_adaptive(s: &Session, p: &CamAdaptiveParams) -> std::result::Result<PocketParams, String> {
    Ok(PocketParams {
        stepover: eval_len(s, &p.stepover, "stepover")?,
        climb: p.climb,
        stock_to_leave: eval_len(s, &p.stock_to_leave, "stock_to_leave")?,
        tolerance: eval_len(s, &p.tolerance, "tolerance")?,
        ramp: false,
    })
}

fn tool_shape(tool: &Tool) -> ToolShape {
    ToolShape {
        diameter: tool.diameter,
        flute_length: tool.flute_length,
        ball: tool.kind == ToolKind::BallEndmill,
        shank_diameter: tool.shaft_diameter,
        stick_out: tool.stick_out,
    }
}

fn build_path(s: &Session, setup: &CamSetup, op: &CamOperation) -> std::result::Result<Toolpath, String> {
    let regions = resolve_geometry(s, setup, op.geometry())?;
    let cut = engine_cut(s, op.cut())?;
    let tool = s.doc.cam.tool(op.tool()).ok_or_else(|| format!("there is no tool {}", op.tool()))?;
    if tool.kind == ToolKind::Drill {
        return Err(format!("tool {} is a drill; contour, pocket and adaptive need an end mill", tool.number));
    }
    let tool = tool_shape(tool);
    match op {
        CamOperation::Contour { params, .. } => contour(&regions, &tool, &engine_contour(s, params)?, &cut),
        CamOperation::Pocket { params, .. } => pocket(&regions, &tool, &engine_pocket(s, params)?, &cut),
        CamOperation::Adaptive { params, .. } => adaptive(&regions, &tool, &engine_adaptive(s, params)?, &cut),
    }
}

fn list_cmd(s: &mut Session, _p: &Value) -> Result<Value> {
    Ok(json!({
        "tools": s.doc.cam.tools,
        "setups": s.doc.cam.setups.iter().map(setup_json).collect::<Vec<_>>(),
        "posts": s.doc.cam.posts.iter().map(|p| p.name.clone()).collect::<Vec<_>>(),
        "builtin_posts": POSTS,
    }))
}

fn setup_json(setup: &CamSetup) -> Value {
    json!({
        "name": setup.name,
        "work_offset": setup.work_offset,
        "tool_axis": setup.tool_axis,
        "x_axis": setup.x_axis,
        "work_origin": setup.work_origin,
        "stock": setup.stock,
        "stock_spec": setup.stock_spec,
        "stock_integrity": setup.stock_integrity,
        "wcs": setup.wcs,
        "model_bodies": setup.model_bodies,
        "operations": setup.operations.iter().map(|op| match op {
            CamOperation::Contour { name, tool, geometry, params, cut, spindle_rpm, coolant } => json!({
                "type": "contour", "name": name, "tool": tool, "geometry": geometry,
                "params": params, "cut": cut, "spindle_rpm": spindle_rpm, "coolant": coolant,
            }),
            CamOperation::Pocket { name, tool, geometry, params, cut, spindle_rpm, coolant } => json!({
                "type": "pocket", "name": name, "tool": tool, "geometry": geometry,
                "params": params, "cut": cut, "spindle_rpm": spindle_rpm, "coolant": coolant,
            }),
            CamOperation::Adaptive { name, tool, geometry, params, cut, spindle_rpm, coolant } => json!({
                "type": "adaptive", "name": name, "tool": tool, "geometry": geometry,
                "params": params, "cut": cut, "spindle_rpm": spindle_rpm, "coolant": coolant,
            }),
        }).collect::<Vec<_>>(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn run(s: &mut Session, id: &str, p: Value) -> Value {
        match s.execute(id, &p) {
            Ok(v) => v,
            Err(e) => panic!("{id} {p}: {e}"),
        }
    }

    #[test]
    fn contour_and_pocket_post_to_verified_gcode() {
        let mut s = Session::default();
        run(
            &mut s,
            "cam.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 3}),
        );
        run(&mut s, "cam.setup", json!({"name": "Top", "work_offset": 1, "stock": {"min": [0, 0, -10], "max": [40, 30, 0]}}));
        run(
            &mut s,
            "cam.op.contour",
            json!({
                "setup": "Top", "name": "Outside", "tool": 1,
                "outer": [[0,0],[40,0],[40,30],[0,30]],
                "side": "outside", "bottom": -6, "stepdown": 3,
            }),
        );
        run(
            &mut s,
            "cam.op.pocket",
            json!({
                "setup": "Top", "name": "Pocket", "tool": 1,
                "outer": [[5,5],[35,5],[35,25],[5,25]],
                "stepover": 2.5, "bottom": -3, "stepdown": 3,
            }),
        );
        let posted = run(&mut s, "cam.post", json!({"setup": "Top"}));
        let gcode = posted["code"].as_str().unwrap();
        assert!(gcode.contains("G21"));
        assert!(gcode.contains("G54"));
        assert!(gcode.contains("M30"));
        assert!(posted["cut_length"].as_f64().unwrap() > 0.0, "{posted}");
        assert_eq!(posted["operations"], 2);

        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert_eq!(cold.doc.cam.tools.len(), 1);
        assert_eq!(cold.doc.cam.setups[0].operations.len(), 2);
        assert!(cold.doc.format_pending.iter().any(|n| n == "cam-milling"));
        let again = run(&mut Session::new(cold.doc.as_ref().clone()), "cam.post", json!({"setup": "Top"}));
        assert!(again["cut_length"].as_f64().unwrap() > 0.0, "{again}");
    }

    #[test]
    fn adaptive_clears_and_posts_to_verified_gcode() {
        let mut s = Session::default();
        run(
            &mut s,
            "cam.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 3}),
        );
        run(&mut s, "cam.setup", json!({"name": "Top", "work_offset": 1, "stock": {"min": [0, 0, -10], "max": [40, 30, 0]}}));
        run(
            &mut s,
            "cam.op.adaptive",
            json!({
                "setup": "Top", "name": "Clear", "tool": 1,
                "outer": [[0,0],[40,0],[40,30],[0,30]],
                "holes": [[[15,10],[25,10],[25,20],[15,20]]],
                "stepover": 2.0, "bottom": -4, "stepdown": 4,
            }),
        );
        let posted = run(&mut s, "cam.post", json!({"setup": "Top"}));
        let gcode = posted["code"].as_str().unwrap();
        assert!(gcode.contains("G54"));
        assert!(gcode.contains("M30"));
        assert!(posted["cut_length"].as_f64().unwrap() > 0.0, "{posted}");

        // The island survives a save, a reload and a fresh post.
        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert_eq!(cold.doc.cam.setups[0].operations.len(), 1);
        assert!(matches!(cold.doc.cam.setups[0].operations[0], CamOperation::Adaptive { .. }));
        let again = run(&mut Session::new(cold.doc.as_ref().clone()), "cam.post", json!({"setup": "Top"}));
        assert!(again["cut_length"].as_f64().unwrap() > 0.0, "{again}");
    }

    #[test]
    fn setup_stores_model_bodies_and_wcs() {
        let mut s = Session::default();
        run(
            &mut s,
            "cam.setup",
            json!({
                "name": "Bodies",
                "model_bodies": ["Part"],
                "wcs": {"origin": [1.0, 2.0, 3.0], "x_axis": [1.0, 0.0, 0.0], "y_axis": [0.0, 1.0, 0.0]}
            }),
        );
        assert_eq!(s.doc.cam.setups[0].model_bodies, ["Part"]);
        assert_eq!(s.doc.cam.setups[0].work_origin, [1.0, 2.0, 3.0]);
        assert_eq!(s.doc.cam.setups[0].wcs.origin, [1.0, 2.0, 3.0]);
    }

    #[test]
    fn setup_keeps_room_for_tool_axis_and_work_origin() {
        let mut s = Session::default();
        run(&mut s, "cam.setup", json!({"name": "Side", "tool_axis": [1, 0, 0], "x_axis": [0, 1, 0], "work_origin": [10, 20, 30]}));
        assert_eq!(s.doc.cam.setups[0].tool_axis, [1.0, 0.0, 0.0]);
        assert_eq!(s.doc.cam.setups[0].x_axis, Some([0.0, 1.0, 0.0]));
        assert_eq!(s.doc.cam.setups[0].work_origin, [10.0, 20.0, 30.0]);
        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert_eq!(cold.doc.cam.setups[0].tool_axis, [1.0, 0.0, 0.0]);
        assert_eq!(cold.doc.cam.setups[0].x_axis, Some([0.0, 1.0, 0.0]));
        assert_eq!(cold.doc.cam.setups[0].work_origin, [10.0, 20.0, 30.0]);
        assert!(s.execute("cam.setup", &json!({"name": "Bad", "tool_axis": [0, 0, 0]})).is_err());
        assert!(s.execute("cam.setup", &json!({"name": "Skew", "x_axis": [0, 0, 1]})).is_err());
    }

    fn gcode_x_words(gcode: &str) -> Vec<i64> {
        gcode
            .split_whitespace()
            .filter_map(|w| w.strip_prefix('X'))
            .filter_map(|n| n.parse::<f64>().ok())
            .map(|x| (x * 100.0).round() as i64)
            .collect()
    }

    fn sketch_outside_gcode(s: &mut Session, setup: Value) -> String {
        run(s, "sketch.create", json!({"plane": "XY"}));
        run(s, "sketch.rectangle.two_point", json!({"p0": [0, 0], "p1": [40, 30]}));
        let sketch = s.active_sketch.expect("sketch");
        run(s, "sketch.finish", json!({}));
        run(s, "cam.tool.define", json!({"number": 1, "diameter": 6, "flute_length": 20, "feed": 600, "plunge_feed": 200, "stepdown": 3}));
        run(s, "cam.setup", setup);
        run(
            s,
            "cam.op.contour",
            json!({
                "setup": "Top", "name": "Outside", "tool": 1,
                "sketch": sketch, "side": "outside", "bottom": -3, "stepdown": 3,
            }),
        );
        run(s, "cam.post", json!({"setup": "Top"}))["code"].as_str().unwrap().to_string()
    }

    #[test]
    fn work_origin_shifts_sketch_xy_and_offset_writes_g55() {
        let g0 = sketch_outside_gcode(&mut Session::default(), json!({"name": "Top"}));
        let g10 = sketch_outside_gcode(&mut Session::default(), json!({"name": "Top", "work_origin": [10, 0, 0]}));
        let g55 = sketch_outside_gcode(&mut Session::default(), json!({"name": "Top", "work_offset": 2}));
        assert!(g0.contains("G54"), "{g0}");
        assert!(g55.contains("G55"), "{g55}");
        assert!(!g55.contains("G54"), "{g55}");
        let x0 = gcode_x_words(&g0);
        let x10 = gcode_x_words(&g10);
        assert!(!x0.is_empty(), "{g0}");
        assert_ne!(x0, x10, "origin must move posted X\n{g0}\n{g10}");
        let shifted: Vec<i64> = x0.iter().map(|x| x - 1000).collect();
        // The origin shift is exact in geometry, but the posted strings are
        // decimals: a coordinate on a half-hundredth boundary (an arc chord
        // at X-1.005) parses back with the two runs' products rounding on
        // opposite sides of .5, so the comparison carries the post's own
        // one-hundredth precision.
        for (i, (a, b)) in shifted.iter().zip(x10.iter()).enumerate() {
            assert!((a - b).abs() <= 1, "word {i}: X(origin 10) should be X(origin 0) minus 10 mm within a hundredth: {a} vs {b}\n{g0}\n{g10}");
        }
    }

    #[test]
    fn x_axis_rotates_work_xy() {
        let g = sketch_outside_gcode(&mut Session::default(), json!({"name": "Top"}));
        let r = sketch_outside_gcode(&mut Session::default(), json!({"name": "Top", "x_axis": [0, 1, 0]}));
        assert_ne!(gcode_x_words(&g), gcode_x_words(&r), "a work X along model Y must change posted X\n{g}\n{r}");
        assert!(r.contains("G54"), "{r}");
    }

    #[test]
    fn refuses_unknown_tool_and_empty_post() {
        let mut s = Session::default();
        assert!(s.execute("cam.op.contour", &json!({"setup": "A", "name": "C", "tool": 1, "outer": [[0,0],[10,0],[10,10]], "bottom": -1})).is_err());
        run(&mut s, "cam.tool.define", json!({"number": 1, "diameter": 6, "flute_length": 20}));
        run(&mut s, "cam.setup", json!({"name": "A"}));
        assert!(s.execute("cam.post", &json!({"setup": "A"})).is_err());
        assert!(s.execute("cam.op.remove", &json!({"setup": "A", "name": "missing"})).is_err());
    }

    #[test]
    fn setup_without_name_uses_setup_n() {
        let mut s = Session::default();
        assert_eq!(run(&mut s, "cam.setup", json!({}))["setup"]["name"], "Setup 1");
        assert_eq!(run(&mut s, "cam.setup", json!({}))["setup"]["name"], "Setup 2");
        assert_eq!(s.doc.cam.setups.len(), 2);
        assert!(s.execute("cam.setup", &json!({"delete": true})).is_err());
    }

    #[test]
    fn tool_define_keeps_stick_out_and_material() {
        let mut s = Session::default();
        run(
            &mut s,
            "cam.tool.define",
            json!({
                "number": 1, "diameter": 10, "flute_length": 20,
                "stick_out": 30, "shaft_diameter": 8, "material": "carbide"
            }),
        );
        let tool = s.doc.cam.tool(1).unwrap();
        assert_eq!(tool.stick_out, Some(30.0));
        assert_eq!(tool.shaft_diameter, Some(8.0));
        assert_eq!(tool.material.as_deref(), Some("carbide"));
        let k = tool.stiffness_n_per_um();
        assert!((k - 13.4).abs() < 0.1, "{k}");
    }

    #[test]
    fn setup_keeps_stock_integrity() {
        let mut s = Session::default();
        run(
            &mut s,
            "cam.setup",
            json!({
                "name": "Top",
                "stock_integrity": {
                    "how_made": "hot_rolled",
                    "stress_relieved": true,
                    "alloy": "7050-T7451",
                    "plate_thickness_mm": 90.5
                }
            }),
        );
        let setup = s.doc.cam.setup("Top").unwrap();
        assert_eq!(setup.stock_integrity.how_made, solidcraft_doc::cam::StockHowMade::HotRolled);
        assert!(setup.stock_integrity.stress_relieved);
        assert_eq!(setup.stock_integrity.alloy, "7050-T7451");
        assert_eq!(setup.stock_integrity.plate_thickness_mm, 90.5);
    }

    #[test]
    fn list_and_delete() {
        let mut s = Session::default();
        run(&mut s, "cam.tool.define", json!({"number": 2, "diameter": 3, "flute_length": 12, "kind": "ball_endmill"}));
        run(&mut s, "cam.setup", json!({"name": "S"}));
        run(&mut s, "cam.op.contour", json!({"setup": "S", "name": "C", "tool": 2, "outer": [[0,0],[20,0],[20,10],[0,10]], "bottom": -2}));
        let list = run(&mut s, "cam.list", json!({}));
        assert_eq!(list["tools"].as_array().unwrap().len(), 1);
        assert_eq!(list["setups"][0]["operations"].as_array().unwrap().len(), 1);
        run(&mut s, "cam.op.remove", json!({"setup": "S", "name": "C"}));
        run(&mut s, "cam.setup", json!({"name": "S", "delete": true}));
        run(&mut s, "cam.tool.remove", json!({"number": 2}));
        assert!(s.doc.cam.is_empty());
    }

    #[test]
    fn sketch_profile_follows_the_design_and_exprs_eval() {
        let mut s = Session::default();
        run(&mut s, "parameters.add", json!({"name": "depth", "expression": "6 mm"}));
        run(&mut s, "sketch.create", json!({"plane": "XY"}));
        run(&mut s, "sketch.rectangle.two_point", json!({"p0": [0, 0], "p1": [40, 30]}));
        let sketch = s.active_sketch.expect("sketch");
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "cam.tool.define", json!({"number": 1, "diameter": 6, "flute_length": 20, "feed": 600, "plunge_feed": 200, "stepdown": 3}));
        run(&mut s, "cam.setup", json!({"name": "Top"}));
        run(
            &mut s,
            "cam.op.contour",
            json!({
                "setup": "Top", "name": "Outside", "tool": 1,
                "sketch": sketch, "side": "outside", "bottom": "-depth", "stepdown": 3,
            }),
        );
        match &s.doc.cam.setups[0].operations[0] {
            CamOperation::Contour { geometry: CamGeometry::Sketch { .. }, cut, .. } => {
                assert_eq!(cut.bottom.as_str(), "-depth");
            }
            other => panic!("{other:?}"),
        }
        let posted = run(&mut s, "cam.post", json!({"setup": "Top"}));
        let gcode = posted["code"].as_str().unwrap();
        assert!(gcode.contains("Z-6") && !gcode.contains("Z-8"), "{gcode}");
        assert!(posted["cut_length"].as_f64().unwrap() > 0.0, "{posted}");

        run(&mut s, "parameters.change", json!({"name": "depth", "expression": "8 mm"}));
        let again = run(&mut s, "cam.post", json!({"setup": "Top"}));
        let g2 = again["code"].as_str().unwrap();
        // Steps of 3 mm down to 8: -3, -6, then the floor at -8.
        assert!(g2.contains("Z-8"), "{g2}");
    }

    #[test]
    fn circle_sketch_posts_g2_or_g3() {
        // The wall of a circle sketch is true arcs: the planner offsets the
        // curve-true boundary exactly, so the post writes G2/G3.
        let mut s = Session::default();
        run(&mut s, "sketch.create", json!({"plane": "XY"}));
        run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "radius": 10}));
        let sketch = s.active_sketch.expect("sketch");
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "cam.tool.define", json!({"number": 1, "diameter": 4, "flute_length": 16, "feed": 400, "plunge_feed": 100, "stepdown": 2}));
        run(&mut s, "cam.setup", json!({"name": "Top"}));
        run(
            &mut s,
            "cam.op.contour",
            json!({
                "setup": "Top", "name": "Boss", "tool": 1,
                "sketch": sketch, "side": "outside", "bottom": -2, "stepdown": 2,
            }),
        );
        let posted = run(&mut s, "cam.post", json!({"setup": "Top"}));
        let gcode = posted["code"].as_str().unwrap();
        assert!(gcode.contains("G2 ") || gcode.contains("G3 "), "{gcode}");
        assert!(posted["cut_length"].as_f64().unwrap() > 0.0, "{posted}");
    }

    /// A toolpath comes back in model coordinates. A polygon `outer` is already in the setup's
    /// work coordinates (only sketch and face geometry is mapped), so with the work origin
    /// [10, 20, 5] the pocket's region x 15..45, y 25..45 sits at model x 25..55, y 45..65. The
    /// floor is the origin's Z plus the bottom, and rapids are marked.
    #[test]
    fn toolpath_is_in_model_coordinates_and_marks_rapids() {
        let mut s = Session::default();
        run(&mut s, "cam.tool.define", json!({"number": 1, "diameter": 6, "flute_length": 20, "feed": 600, "plunge_feed": 200, "stepdown": 3}));
        run(&mut s, "cam.setup", json!({"name": "Top", "work_origin": [10, 20, 5]}));
        run(
            &mut s,
            "cam.op.pocket",
            json!({
                "setup": "Top", "name": "Pocket", "tool": 1,
                "outer": [[15, 25], [45, 25], [45, 45], [15, 45]],
                "stepover": 2, "bottom": -3, "stepdown": 3,
            }),
        );
        let undo = s.undo.len();
        let r = run(&mut s, "cam.toolpath", json!({"setup": "Top"}));
        assert_eq!(s.undo.len(), undo, "a read changes nothing");
        let op = &r["operations"][0];
        assert_eq!(op["name"], "Pocket");
        assert_eq!(op["tool"], 1);
        assert!(op.get("error").is_none(), "{op}");
        let points = op["points"].as_array().unwrap();
        let kinds = op["kinds"].as_array().unwrap();
        assert_eq!(points.len(), kinds.len());
        assert!(kinds.iter().any(|k| k.as_str() == Some("rapid")), "{op}");
        assert!(kinds.iter().any(|k| k.as_str() == Some("feed")), "{op}");
        let mut lowest = f64::MAX;
        for (p, k) in points.iter().zip(kinds) {
            if k.as_str() == Some("rapid") {
                continue;
            }
            let (x, y, z) = (p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap());
            assert!(
                (25.0 - 1e-6..=55.0 + 1e-6).contains(&x) && (45.0 - 1e-6..=65.0 + 1e-6).contains(&y),
                "a cut at ({x}, {y}, {z}) leaves the pocket's model region"
            );
            lowest = lowest.min(z);
        }
        assert!((lowest - 2.0).abs() < 1e-6, "the floor is the origin's Z (5) plus the bottom (-3), got {lowest}");
        assert!(op["length_mm"].as_f64().unwrap() > 0.0);
    }

    /// A sketch is in model coordinates, so its path sits over the sketch whatever the work
    /// origin: the outside contour of a 40 × 30 rectangle runs one tool radius (3 mm) beyond its
    /// edges. A shifted work frame, mapped wrongly, would move it by the origin's 10 and 20 mm.
    #[test]
    fn toolpath_of_a_sketch_sits_over_the_sketch_with_a_work_origin() {
        let mut s = Session::default();
        run(&mut s, "sketch.create", json!({"plane": "XY"}));
        run(&mut s, "sketch.rectangle.two_point", json!({"p0": [0, 0], "p1": [40, 30]}));
        let sketch = s.active_sketch.expect("sketch");
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "cam.tool.define", json!({"number": 1, "diameter": 6, "flute_length": 20, "feed": 600, "plunge_feed": 200, "stepdown": 3}));
        run(&mut s, "cam.setup", json!({"name": "Top", "work_origin": [10, 20, 5]}));
        run(
            &mut s,
            "cam.op.contour",
            json!({"setup": "Top", "name": "Outside", "tool": 1, "sketch": sketch, "side": "outside", "bottom": -3, "stepdown": 3}),
        );
        let r = run(&mut s, "cam.toolpath", json!({"setup": "Top"}));
        let op = &r["operations"][0];
        assert!(op.get("error").is_none(), "{op}");
        let mut min = [f64::MAX; 2];
        let mut max = [f64::MIN; 2];
        let mut lowest = f64::MAX;
        for (p, k) in op["points"].as_array().unwrap().iter().zip(op["kinds"].as_array().unwrap()) {
            if k.as_str() == Some("rapid") {
                continue;
            }
            let (x, y, z) = (p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap());
            min = [min[0].min(x), min[1].min(y)];
            max = [max[0].max(x), max[1].max(y)];
            lowest = lowest.min(z);
        }
        assert!((min[0] + 3.0).abs() < 0.05 && (max[0] - 43.0).abs() < 0.05, "x runs {min:?}..{max:?}, not -3..43");
        assert!((min[1] + 3.0).abs() < 0.05 && (max[1] - 33.0).abs() < 0.05, "y runs {min:?}..{max:?}, not -3..33");
        assert!((lowest - 2.0).abs() < 1e-6, "the floor is the origin's Z (5) plus the bottom (-3), got {lowest}");
    }

    /// A broken operation reports its error, the others still return, and a named operation or
    /// an unknown setup is refused.
    #[test]
    fn a_broken_operation_reports_its_error_and_the_others_still_return() {
        let mut s = Session::default();
        run(&mut s, "cam.tool.define", json!({"number": 1, "diameter": 6, "flute_length": 20, "feed": 600, "plunge_feed": 200, "stepdown": 3}));
        run(&mut s, "cam.setup", json!({"name": "Top"}));
        run(
            &mut s,
            "cam.op.contour",
            json!({"setup": "Top", "name": "Outside", "tool": 1, "outer": [[0, 0], [40, 0], [40, 30], [0, 30]], "side": "outside", "bottom": -3, "stepdown": 3}),
        );
        run(
            &mut s,
            "cam.op.pocket",
            json!({"setup": "Top", "name": "Pocket", "tool": 1, "outer": [[5, 5], [35, 5], [35, 25], [5, 25]], "stepover": 2, "bottom": -3, "stepdown": 3}),
        );
        // The pocket's floor stops evaluating after it was accepted.
        if let Some(CamOperation::Pocket { cut, .. }) = s.doc_mut().cam.setup_mut("Top").and_then(|st| st.operations.get_mut(1)) {
            cut.bottom = Expr::new("nosuch mm");
        }
        let r = run(&mut s, "cam.toolpath", json!({"setup": "Top"}));
        let ops = r["operations"].as_array().unwrap();
        assert_eq!(ops.len(), 2);
        assert!(ops[0].get("error").is_none(), "{}", ops[0]);
        assert!(!ops[0]["points"].as_array().unwrap().is_empty());
        assert!(ops[1]["error"].as_str().is_some_and(|e| !e.is_empty()), "{}", ops[1]);
        assert!(ops[1]["points"].as_array().unwrap().is_empty());
        let one = run(&mut s, "cam.toolpath", json!({"setup": "Top", "operation": "Outside"}));
        assert_eq!(one["operations"].as_array().unwrap().len(), 1);
        assert!(s.execute("cam.toolpath", &json!({"setup": "Top", "operation": "Nope"})).is_err());
        assert!(s.execute("cam.toolpath", &json!({"setup": "Nope"})).is_err());
    }

    /// A tilted tool axis (nearly vertical, or leaning) keeps the work frame square, so a model
    /// point survives the round trip through the work frame.
    #[test]
    fn work_frame_round_trips_with_tilted_tool_axes() {
        for axis in [[0.0, 1.0, 1.0], [3e-5, 3e-5, 1.0]] {
            let mut setup = CamSetup::new("Tilt");
            setup.tool_axis = axis;
            setup.work_origin = [10.0, 20.0, 5.0];
            let frame = work_frame(&setup).unwrap_or_else(|e| panic!("{e}"));
            for w in [Vec3::new(1.0, 2.0, 3.0), Vec3::new(-7.5, 0.25, 4.0)] {
                let back = frame.local(frame.model(w));
                assert!(back.dist(w) < 1e-9, "{axis:?}: {back:?} is not {w:?}");
            }
        }
    }

    /// A coarser chord tolerance gives fewer points along an arc, and a bad one is refused.
    #[test]
    fn toolpath_tolerance_sets_how_finely_arcs_are_cut() {
        let mut s = Session::default();
        run(&mut s, "sketch.create", json!({"plane": "XY"}));
        run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "radius": 10}));
        let sketch = s.active_sketch.expect("sketch");
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "cam.tool.define", json!({"number": 1, "diameter": 4, "flute_length": 16, "feed": 400, "plunge_feed": 100, "stepdown": 2}));
        run(&mut s, "cam.setup", json!({"name": "Top"}));
        run(
            &mut s,
            "cam.op.contour",
            json!({"setup": "Top", "name": "Boss", "tool": 1, "sketch": sketch, "side": "outside", "bottom": -2, "stepdown": 2}),
        );
        fn points(s: &mut Session, tolerance: Option<f64>) -> usize {
            let mut p = json!({"setup": "Top"});
            if let Some(t) = tolerance {
                p["tolerance"] = json!(t);
            }
            run(s, "cam.toolpath", p)["operations"][0]["points"].as_array().map_or(0, Vec::len)
        }
        let fine = points(&mut s, None);
        let coarse = points(&mut s, Some(0.05));
        // The planner already cuts a circle in arcs finer than 0.05 mm, so the counts can tie here;
        // a long arc shows the chord effect (see `a_coarser_chord_cuts_a_long_arc_in_fewer_points`).
        assert!(coarse <= fine, "a coarser chord gives no more points: {coarse} vs {fine}");
        assert!(s.execute("cam.toolpath", &json!({"setup": "Top", "tolerance": 0})).is_err());
        assert!(s.execute("cam.toolpath", &json!({"setup": "Top", "tolerance": "fine"})).is_err());
    }
}
