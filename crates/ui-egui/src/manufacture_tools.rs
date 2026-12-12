//! The Tool Library window and the tool editor.
//!
//! Three sources: the design's tools (changed only through `cam.tool.define` and
//! `cam.tool.remove`), the read-only base library (`solidcraft_engine::doc::cam::base_tools`) and the
//! person's own libraries, which the host keeps between runs under [`STORAGE_KEY`].
//! shortcut: personal libraries are UI state, not commands, so scripts and agents cannot edit
//! them yet; move them into the session behind `cam.library.*` commands when that is needed.

use serde::{Deserialize, Serialize};
use serde_json::json;
use solidcraft_engine::doc::cam::{Coolant, CuttingPreset, HOLDERS, Tool, ToolKind};
use solidcraft_theme::Tokens;

use crate::ui_kit::BackingTooltipExt;
use crate::{SolveApp, ui_kit};

/// The host's storage key for [`MyTools`] (next to `prefs::STORAGE_KEY`).
pub const STORAGE_KEY: &str = "cam_tool_libraries";
const MAX_LIBRARIES: usize = 100;
const MAX_LIBRARY_TOOLS: usize = 2000;
const MAX_NAME: usize = 120;
const KINDS: [ToolKind; 3] = [ToolKind::FlatEndmill, ToolKind::BallEndmill, ToolKind::Drill];
const MATERIALS: [&str; 5] = ["carbide", "hss", "cobalt", "ceramic", "diamond"];

// ── Personal libraries ───────────────────────────────────────────────────────

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MyLibrary {
    /// Empty: the first library, shown as "My tools" in the person's language.
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub tools: Vec<Tool>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MyTools {
    pub libraries: Vec<MyLibrary>,
}

impl Default for MyTools {
    fn default() -> Self {
        MyTools { libraries: vec![MyLibrary::default()] }
    }
}

impl MyTools {
    /// What the host stored; unreadable or invalid entries are dropped, never trusted.
    pub fn from_stored(stored: Option<&str>) -> Self {
        let mut out: MyTools = stored.and_then(|s| serde_json::from_str(s).ok()).unwrap_or_default();
        out.libraries.truncate(MAX_LIBRARIES);
        for lib in &mut out.libraries {
            lib.name = lib.name.chars().take(MAX_NAME).collect();
            lib.tools.retain(|t| t.validate().is_ok());
            lib.tools.truncate(MAX_LIBRARY_TOOLS);
        }
        if out.libraries.is_empty() {
            out = MyTools::default();
        }
        out
    }

    pub fn to_stored(&self) -> String {
        serde_json::to_string(self).unwrap_or_default()
    }

    fn name(&self, i: usize) -> String {
        match self.libraries.get(i) {
            Some(l) if !l.name.is_empty() => l.name.clone(),
            _ => tr!("manufacture.tools.my_tools").to_string(),
        }
    }
}

// ── State ────────────────────────────────────────────────────────────────────

/// What the library window lists.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum View {
    Design,
    Mills,
    Drills,
    Mine(usize),
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Pending {
    DeleteTool,
    DeleteLibrary(usize),
    /// New library (`None`) or rename, with the name being typed.
    NameLibrary(Option<usize>, String),
}

#[derive(Clone, Debug)]
pub struct ToolLibraryState {
    view: View,
    /// Index into the view's own list (the design's tools, the base list or the library).
    selected: Option<usize>,
    search: String,
    info_tab: usize,
    kinds: [bool; 3],
    min: f64,
    max: f64,
    descending: bool,
    /// Picking a library tool for this design tool number.
    assign_to: Option<u32>,
    pending: Option<Pending>,
    notice: String,
}

impl Default for ToolLibraryState {
    fn default() -> Self {
        Self {
            view: View::Mills,
            selected: None,
            search: String::new(),
            info_tab: 0,
            kinds: [false; 3],
            min: 0.0,
            max: 0.0,
            descending: false,
            assign_to: None,
            pending: None,
            notice: String::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Target {
    /// A design tool; `was` is its number before editing (`None`: a new one).
    Design {
        was: Option<u32>,
    },
    Mine {
        library: usize,
        index: Option<usize>,
    },
}

#[derive(Clone, Debug)]
pub struct EditToolState {
    target: Target,
    draft: Tool,
    tab: usize,
    preset: usize,
    error: String,
}

// ── Open ─────────────────────────────────────────────────────────────────────

pub fn open_tool_library(app: &mut SolveApp) {
    crate::manufacture_workspace::enter(app);
    let design = !app.session.doc.cam.tools.is_empty();
    let st = ToolLibraryState {
        view: if design { View::Design } else { View::Mills },
        selected: if design { app.manufacture_workspace.selected_tool } else { None },
        ..ToolLibraryState::default()
    };
    app.manufacture_workspace.tool_library_dialog = Some(st);
    app.set_status(tr!("manufacture.ribbon.tools").to_string(), false);
}

/// The editor for a design tool (`Some(index)`) or a new design tool (`None`).
pub fn open_edit_tool(app: &mut SolveApp, tool_index: Option<usize>) {
    crate::manufacture_workspace::enter(app);
    let tools = &app.session.doc.cam.tools;
    let (draft, was) = match tool_index.and_then(|i| tools.get(i)) {
        Some(t) => (t.clone(), Some(t.number)),
        None => (new_tool(next_number(tools)), None),
    };
    open_editor(app, Target::Design { was }, draft);
}

fn open_editor(app: &mut SolveApp, target: Target, mut draft: Tool) {
    let shaft = draft.shaft_diameter.unwrap_or(draft.diameter);
    draft.shaft_diameter = Some(shaft);
    draft.shoulder_length = Some(draft.shoulder_length.unwrap_or(draft.flute_length + 5.0));
    draft.overall_length = Some(draft.overall_length.unwrap_or(draft.flute_length + 30.0));
    draft.stick_out = Some(draft.stick_out.unwrap_or(draft.flute_length + 10.0));
    if draft.presets.is_empty() {
        let d = CuttingPreset::default();
        draft.presets.push(CuttingPreset {
            spindle_rpm: draft.spindle_rpm.unwrap_or(d.spindle_rpm),
            feed: draft.feed.unwrap_or(d.feed),
            plunge_feed: draft.plunge_feed.unwrap_or(d.plunge_feed),
            ..d
        });
    }
    app.manufacture_workspace.edit_tool_dialog = Some(EditToolState { target, draft, tab: 0, preset: 0, error: String::new() });
}

fn new_tool(number: u32) -> Tool {
    let mut t = Tool::new(number, ToolKind::FlatEndmill, 6.0, 20.0);
    t.flutes = 2;
    t.shaft_diameter = Some(6.0);
    t.shoulder_length = Some(25.0);
    t.overall_length = Some(60.0);
    t.stick_out = Some(35.0);
    t.holder = Some("er16-sk40".into());
    t.presets = vec![CuttingPreset::default()];
    t
}

fn next_number(tools: &[Tool]) -> u32 {
    tools.iter().map(|t| t.number).max().unwrap_or(0).saturating_add(1).clamp(1, solidcraft_engine::doc::cam::MAX_TOOL_NUMBER)
}

pub fn show_dialogs(app: &mut SolveApp, ui: &mut egui::Ui) {
    show_tool_library(app, ui);
    show_edit_tool(app, ui);
    show_manage_stub(app, ui);
}

// ── Names and numbers ────────────────────────────────────────────────────────

fn kind_label(kind: ToolKind) -> &'static str {
    match kind {
        ToolKind::FlatEndmill => tr!("manufacture.tools.kind.flat_endmill"),
        ToolKind::BallEndmill => tr!("manufacture.tools.kind.ball_endmill"),
        ToolKind::Drill => tr!("manufacture.tools.kind.drill"),
    }
}

fn coolant_label(c: Coolant) -> &'static str {
    match c {
        Coolant::Off => tr!("manufacture.tools.coolant.off"),
        Coolant::Flood => tr!("manufacture.tools.coolant.flood"),
        Coolant::Mist => tr!("manufacture.tools.coolant.mist"),
        Coolant::Air => tr!("manufacture.tools.coolant.air"),
        Coolant::ThroughTool => tr!("manufacture.tools.coolant.through_tool"),
    }
}

/// A length or speed without trailing zeros: `6`, `6.8`, `0.025`.
fn n(v: f64) -> String {
    let s = format!("{v:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-0" { "0".into() } else { s.into() }
}

fn mm(v: f64) -> String {
    format!("{} mm", n(v))
}

fn tool_name(t: &Tool) -> String {
    if !t.description.trim().is_empty() {
        return t.description.clone();
    }
    match t.tip_angle {
        Some(a) if t.kind == ToolKind::Drill => format!("{} Ø{} mm · {}°", kind_label(t.kind), n(t.diameter), n(a)),
        _ => format!("{} Ø{} mm", kind_label(t.kind), n(t.diameter)),
    }
}

fn corner_radius(t: &Tool) -> f64 {
    if t.kind == ToolKind::BallEndmill { t.diameter / 2.0 } else { 0.0 }
}

fn holder_label(id: Option<&str>) -> &'static str {
    id.and_then(solidcraft_engine::doc::cam::holder).map_or_else(|| tr!("manufacture.tools.no_holder"), |h| h.name)
}

/// Surface speed (m/min) and feed per tooth (mm) of a preset.
fn metrics(t: &Tool, p: &CuttingPreset) -> (f64, f64) {
    let vc = std::f64::consts::PI * t.diameter * p.spindle_rpm / 1000.0;
    let fz = if p.spindle_rpm > 0.0 && t.flutes > 0 { p.feed / (p.spindle_rpm * f64::from(t.flutes)) } else { 0.0 };
    (vc, fz)
}

// ── Library window ───────────────────────────────────────────────────────────

enum Act {
    Go(View),
    Select(usize),
    Open(usize),
    New,
    Edit,
    Copy,
    Delete,
    Assign,
    ChooseFromLibrary,
    SaveToMine,
    NewLibrary,
    RenameLibrary,
    DeleteLibrary,
    ToggleSort,
}

/// The tools a view lists, with their index in that view's own list.
fn view_tools(app: &SolveApp, view: View, base: &[Tool]) -> Vec<(usize, Tool)> {
    let src: Vec<Tool> = match view {
        View::Design => app.session.doc.cam.tools.clone(),
        View::Mills => base.iter().filter(|t| t.kind != ToolKind::Drill).cloned().collect(),
        View::Drills => base.iter().filter(|t| t.kind == ToolKind::Drill).cloned().collect(),
        View::Mine(i) => app.manufacture_workspace.my_tools.libraries.get(i).map(|l| l.tools.clone()).unwrap_or_default(),
    };
    src.into_iter().enumerate().collect()
}

fn matches(st: &ToolLibraryState, t: &Tool) -> bool {
    let any_kind = st.kinds.iter().any(|k| *k);
    if any_kind && !KINDS.iter().zip(st.kinds).any(|(k, on)| on && *k == t.kind) {
        return false;
    }
    if (st.min > 0.0 && t.diameter < st.min) || (st.max > 0.0 && t.diameter > st.max) {
        return false;
    }
    let q = st.search.trim().to_lowercase();
    q.is_empty() || [tool_name(t), t.vendor.clone(), t.product_id.clone(), kind_label(t.kind).to_string()].join(" ").to_lowercase().contains(&q)
}

fn show_tool_library(app: &mut SolveApp, ui: &mut egui::Ui) {
    let Some(mut st) = app.manufacture_workspace.tool_library_dialog.clone() else {
        return;
    };
    let base = solidcraft_engine::doc::cam::base_tools();
    let mine = app.manufacture_workspace.my_tools.clone();
    let design_count = app.session.doc.cam.tools.len();
    let mut rows: Vec<(usize, Tool)> = view_tools(app, st.view, &base).into_iter().filter(|(_, t)| matches(&st, t)).collect();
    if st.view != View::Design {
        rows.sort_by(|a, b| ui_kit::natural_cmp(&tool_name(&a.1), &tool_name(&b.1)).then(a.1.number.cmp(&b.1.number)));
        if st.descending {
            rows.reverse();
        }
    }
    let all = view_tools(app, st.view, &base);
    let shown: Option<Tool> = st.selected.and_then(|i| all.get(i)).map(|(_, t)| t.clone());
    let read_only = matches!(st.view, View::Mills | View::Drills);
    let mut acts: Vec<Act> = Vec::new();
    let t = Tokens::get();

    let status = if st.notice.is_empty() {
        solidcraft_ui_text::format(
            "manufacture.tools.status",
            &[("base", &base.len().to_string()), ("mine", &mine.libraries.iter().map(|l| l.tools.len()).sum::<usize>().to_string())],
        )
    } else {
        st.notice.clone()
    };
    let (closed, action) = ui_kit::Window::new(egui::Id::unique("mfg_tool_library"), "library", tr!("manufacture.tools.library"))
        .fields()
        .actions("", "ui.close", None)
        .cards(3.0)
        .show(ui.ctx(), true, |ui| {
            ui.horizontal_top(|ui| {
                let side = t.form_label_width * 1.6;
                let inspector = t.form_card_width * 0.95;
                ui.vertical(|ui| {
                    ui.set_width(side);
                    sidebar(ui, &mut st.search, st.view, &mine, design_count, &base, &mut acts);
                });
                let center = (ui.available_width() - inspector - t.space_16).max(t.form_card_width);
                ui.vertical(|ui| {
                    ui.set_width(center);
                    center_column(ui, &st, &rows, shown.as_ref(), read_only, &mine, &mut acts);
                });
                ui.vertical(|ui| {
                    ui.set_width(inspector);
                    inspector_column(ui, &mut st, shown.as_ref());
                });
            });
            ui_kit::text(ui, &status, ui_kit::Text::Hint("mfg_tools_status"));
        });
    if closed || action == ui_kit::Action::Cancel {
        app.manufacture_workspace.tool_library_dialog = None;
        return;
    }
    show_pending(app, ui, &mut st);
    for act in acts {
        apply(app, &mut st, act, &all, read_only);
    }
    if st.view == View::Design {
        app.manufacture_workspace.selected_tool = st.selected;
    }
    if app.manufacture_workspace.tool_library_dialog.is_some() {
        app.manufacture_workspace.tool_library_dialog = Some(st);
    }
}

fn nav(ui: &mut egui::Ui, label: &str, count: usize, on: bool, view: View, acts: &mut Vec<Act>) {
    let text = format!("{label}  ·  {count}");
    if ui_kit::button(ui, text, if on { ui_kit::Button::SmallSelected } else { ui_kit::Button::Small }).clicked() {
        acts.push(Act::Go(view));
    }
}

fn sidebar(ui: &mut egui::Ui, search: &mut String, view: View, mine: &MyTools, design: usize, base: &[Tool], acts: &mut Vec<Act>) {
    ui_kit::search_field(ui, egui::Id::unique("mfg_tools_search"), search, tr!("manufacture.tools.search"));
    let st_view = view;
    ui_kit::text(ui, tr!("manufacture.tools.design"), ui_kit::Text::Heading("mfg_tools_design"));
    nav(ui, tr!("manufacture.tools.design_tools"), design, st_view == View::Design, View::Design, acts);
    ui_kit::text(ui, tr!("manufacture.tools.base_library"), ui_kit::Text::Heading("mfg_tools_base"));
    let drills = base.iter().filter(|t| t.kind == ToolKind::Drill).count();
    nav(ui, tr!("manufacture.tools.mills"), base.len() - drills, st_view == View::Mills, View::Mills, acts);
    nav(ui, tr!("manufacture.tools.drills"), drills, st_view == View::Drills, View::Drills, acts);
    ui.horizontal(|ui| {
        ui_kit::text(ui, tr!("manufacture.tools.my_libraries"), ui_kit::Text::Heading("mfg_tools_mine"));
        if ui_kit::compact_icon_label_button(ui, "", "plus", mine.libraries.len() < MAX_LIBRARIES)
            .backing_on_hover_text(tr!("manufacture.tools.new_library"))
            .clicked()
        {
            acts.push(Act::NewLibrary);
        }
    });
    for (i, lib) in mine.libraries.iter().enumerate() {
        nav(ui, &mine.name(i), lib.tools.len(), st_view == View::Mine(i), View::Mine(i), acts);
    }
    if let View::Mine(i) = st_view {
        ui.add_space(Tokens::get().space_8);
        ui.horizontal(|ui| {
            if ui_kit::button(ui, tr!("manufacture.tools.rename"), ui_kit::Button::Small).clicked() {
                acts.push(Act::RenameLibrary);
            }
            let empty = mine.libraries.get(i).is_some_and(|l| l.tools.is_empty());
            let del = ui_kit::button(ui, tr!("manufacture.tools.delete"), ui_kit::Button::Enabled(empty));
            let del = if empty { del } else { del.backing_on_hover_text(tr!("manufacture.tools.only_empty")) };
            if del.clicked() && empty {
                acts.push(Act::DeleteLibrary);
            }
        });
    }
}

fn center_column(
    ui: &mut egui::Ui,
    st: &ToolLibraryState,
    rows: &[(usize, Tool)],
    shown: Option<&Tool>,
    read_only: bool,
    mine: &MyTools,
    acts: &mut Vec<Act>,
) {
    let t = Tokens::get();
    let has = shown.is_some();
    if let Some(n) = st.assign_to {
        ui_kit::text(
            ui,
            &solidcraft_ui_text::format("manufacture.tools.assign_hint", &[("number", &n.to_string())]),
            ui_kit::Text::Note("mfg_assign"),
        );
    }
    ui.horizontal(|ui| {
        if st.view == View::Design {
            if ui_kit::compact_icon_label_button(ui, tr!("manufacture.tools.choose_from_library"), "library", has).clicked() {
                acts.push(Act::ChooseFromLibrary);
            }
            if ui_kit::icon_action(ui, tr!("manufacture.tools.new_tool"), "plus", true, false).clicked() {
                acts.push(Act::New);
            }
            if ui_kit::icon_action(ui, tr!("manufacture.tools.edit"), "edit", has, false).clicked() {
                acts.push(Act::Edit);
            }
            if ui_kit::icon_action(ui, tr!("manufacture.tools.save_to_mine"), "import", has, false).clicked() {
                acts.push(Act::SaveToMine);
            }
            if ui_kit::icon_action(ui, tr!("manufacture.tools.delete"), "delete", has, true).clicked() {
                acts.push(Act::Delete);
            }
        } else {
            if ui_kit::icon_action(ui, tr!("manufacture.tools.new_tool"), "plus", true, false).clicked() {
                acts.push(Act::New);
            }
            if ui_kit::icon_action(ui, tr!("manufacture.tools.edit"), "edit", has && !read_only, false).clicked() {
                acts.push(Act::Edit);
            }
            let copy = if read_only { tr!("manufacture.tools.copy_to_mine") } else { tr!("manufacture.tools.duplicate") };
            if ui_kit::icon_action(ui, copy, "copy", has, false).clicked() {
                acts.push(Act::Copy);
            }
            if ui_kit::icon_action(ui, tr!("manufacture.tools.delete"), "delete", has && !read_only, true).clicked() {
                acts.push(Act::Delete);
            }
            if let Some(n) = st.assign_to {
                let label = solidcraft_ui_text::format("manufacture.tools.assign", &[("number", &n.to_string())]);
                if ui_kit::button(ui, label, if has { ui_kit::Button::Primary } else { ui_kit::Button::Enabled(false) }).clicked() && has {
                    acts.push(Act::Assign);
                }
            }
        }
    });
    let title = match st.view {
        View::Design => tr!("manufacture.tools.design_tools").to_string(),
        View::Mills => format!("{} · {}", tr!("manufacture.tools.mills"), tr!("manufacture.tools.base_library")),
        View::Drills => format!("{} · {}", tr!("manufacture.tools.drills"), tr!("manufacture.tools.base_library")),
        View::Mine(i) => mine.name(i),
    };
    ui_kit::text(ui, &format!("{title}  ·  {}", rows.len()), ui_kit::Text::Heading("mfg_tools_title"));
    let empty = match st.view {
        View::Design => tr!("manufacture.tools.empty_design"),
        View::Mine(_) => tr!("manufacture.tools.empty_mine"),
        _ => tr!("manufacture.tools.no_results"),
    };
    let columns = [
        ui_kit::Column::new(tr!("manufacture.tools.number"), 0.0),
        ui_kit::Column::new(tr!("manufacture.tools.name"), 1.0).flex(),
        ui_kit::Column::new(tr!("manufacture.tools.radius"), 0.0),
        ui_kit::Column::new(tr!("manufacture.tools.diameter"), 0.0),
        ui_kit::Column::new(tr!("manufacture.tools.flute_length"), 0.0),
    ];
    egui::ScrollArea::vertical().id_salt("mfg_tools_rows").max_height(t.control_height * 11.0).show(ui, |ui| {
        ui_kit::table_fitted(ui, "mfg_tools", &columns, empty, |ui, table| {
            let mut descending = st.descending;
            table.headers(ui, |ui, col| {
                if col == 1 && st.view != View::Design {
                    let mut sort = if descending { ui_kit::Sort::Descending } else { ui_kit::Sort::Ascending };
                    if ui_kit::sort_header(ui, tr!("manufacture.tools.name"), &mut sort).clicked() {
                        descending = !descending;
                    }
                    return true;
                }
                false
            });
            if descending != st.descending {
                acts.push(Act::ToggleSort);
            }
            for (i, tool) in rows {
                let picked = st.selected == Some(*i);
                let r = table.row(ui, &format!("{i}"), picked, |cells| {
                    cells.cell(|ui| ui_kit::text(ui, &format!("T{}", tool.number), ui_kit::Text::Cell));
                    cells.cell(|ui| ui_kit::text(ui, &tool_name(tool), ui_kit::Text::NameCell(picked)));
                    cells.cell(|ui| ui_kit::text(ui, &mm(corner_radius(tool)), ui_kit::Text::Cell));
                    cells.cell(|ui| ui_kit::text(ui, &mm(tool.diameter), ui_kit::Text::Cell));
                    cells.cell(|ui| ui_kit::text(ui, &mm(tool.flute_length), ui_kit::Text::Cell));
                });
                if r.double_clicked() {
                    acts.push(Act::Open(*i));
                } else if r.clicked() {
                    acts.push(Act::Select(*i));
                }
            }
        });
    });
    ui.add_space(t.space_8);
    ui_kit::text(ui, tr!("manufacture.tools.cutting_data"), ui_kit::Text::Heading("mfg_tools_cutting"));
    let columns = [
        ui_kit::Column::new(tr!("manufacture.tools.preset"), 1.0).flex(),
        ui_kit::Column::new(tr!("manufacture.tools.spindle"), 0.0),
        ui_kit::Column::new(tr!("manufacture.tools.surface_speed"), 0.0),
        ui_kit::Column::new(tr!("manufacture.tools.feed"), 0.0),
        ui_kit::Column::new(tr!("manufacture.tools.feed_per_tooth"), 0.0),
        ui_kit::Column::new(tr!("manufacture.tools.coolant"), 0.0),
    ];
    let presets = shown.map(|t| t.presets.clone()).unwrap_or_default();
    let empty = if shown.is_some() { tr!("manufacture.tools.no_presets") } else { tr!("manufacture.tools.select_tool") };
    ui_kit::table_fitted(ui, "mfg_tools_presets", &columns, empty, |ui, table| {
        table.compact();
        table.headers(ui, |_, _| false);
        for (i, p) in presets.iter().enumerate() {
            let (vc, fz) = shown.map(|t| metrics(t, p)).unwrap_or_default();
            table.row(ui, &format!("{i}"), false, |cells| {
                cells.cell(|ui| ui_kit::text(ui, &p.name, ui_kit::Text::Cell));
                cells.cell(|ui| ui_kit::text(ui, &format!("{} rpm", n(p.spindle_rpm.round())), ui_kit::Text::Cell));
                cells.cell(|ui| ui_kit::text(ui, &format!("{} m/min", n((vc * 10.0).round() / 10.0)), ui_kit::Text::Cell));
                cells.cell(|ui| ui_kit::text(ui, &format!("{} mm/min", n(p.feed)), ui_kit::Text::Cell));
                cells.cell(|ui| ui_kit::text(ui, &format!("{} mm", n((fz * 10_000.0).round() / 10_000.0)), ui_kit::Text::Cell));
                cells.cell(|ui| ui_kit::text(ui, coolant_label(p.coolant), ui_kit::Text::Cell));
            });
        }
    });
}

fn inspector_column(ui: &mut egui::Ui, st: &mut ToolLibraryState, shown: Option<&Tool>) {
    ui_kit::segmented(ui, &mut st.info_tab, &[tr!("manufacture.tools.info"), tr!("manufacture.tools.filters")], ui_kit::Segments::default());
    if st.info_tab == 0 {
        let Some(tool) = shown else {
            ui_kit::text(ui, tr!("manufacture.tools.select_tool"), ui_kit::Text::Hint("mfg_tools_info_empty"));
            return;
        };
        ui_kit::text(ui, &format!("T{} · {}", tool.number, tool_name(tool)), ui_kit::Text::Heading("mfg_tools_info_title"));
        profile(ui, tool, Tokens::get().form_card_width * 0.62);
        let mut rows: Vec<(&str, String)> = vec![
            (tr!("manufacture.tools.kind"), kind_label(tool.kind).to_string()),
            (tr!("manufacture.tools.diameter"), mm(tool.diameter)),
            (tr!("manufacture.tools.radius"), mm(corner_radius(tool))),
        ];
        if let Some(a) = tool.tip_angle {
            rows.push((tr!("manufacture.tools.tip_angle"), format!("{}°", n(a))));
        }
        let opt = |v: Option<f64>| v.map_or_else(|| "—".to_string(), mm);
        let text = |s: &str| if s.is_empty() { "—".to_string() } else { s.to_string() };
        rows.extend([
            (tr!("manufacture.tools.shank_diameter"), opt(tool.shaft_diameter)),
            (tr!("manufacture.tools.flute_length"), mm(tool.flute_length)),
            (tr!("manufacture.tools.shoulder_length"), opt(tool.shoulder_length)),
            (tr!("manufacture.tools.overall_length"), opt(tool.overall_length)),
            (tr!("manufacture.tools.stick_out"), opt(tool.stick_out)),
            (tr!("manufacture.tools.holder"), holder_label(tool.holder.as_deref()).to_string()),
            (tr!("manufacture.tools.flutes"), tool.flutes.to_string()),
            (tr!("manufacture.tools.vendor"), text(&tool.vendor)),
            (tr!("manufacture.tools.product_id"), text(&tool.product_id)),
        ]);
        for (label, value) in rows {
            ui_kit::value_row(ui, label, &value);
        }
        ui_kit::text(ui, tr!("manufacture.tools.profile_note"), ui_kit::Text::Hint("mfg_tools_profile_note"));
    } else {
        ui_kit::text(ui, tr!("manufacture.tools.kind"), ui_kit::Text::Heading("mfg_tools_filter_kind"));
        for (i, kind) in KINDS.iter().enumerate() {
            ui_kit::checkbox(ui, kind_label(*kind), &mut st.kinds[i]);
        }
        ui_kit::row(ui, tr!("manufacture.tools.min_diameter"), |ui| ui_kit::number_field(ui, &mut st.min, 0.0..=1000.0, 0.1, " mm"));
        ui_kit::row(ui, tr!("manufacture.tools.max_diameter"), |ui| ui_kit::number_field(ui, &mut st.max, 0.0..=1000.0, 0.1, " mm"));
        let any = st.kinds.iter().any(|k| *k) || st.min > 0.0 || st.max > 0.0 || !st.search.is_empty();
        if ui_kit::button(ui, tr!("manufacture.tools.clear_filters"), ui_kit::Button::Enabled(any)).clicked() && any {
            st.kinds = [false; 3];
            st.min = 0.0;
            st.max = 0.0;
            st.search.clear();
        }
        ui_kit::text(ui, tr!("manufacture.tools.filters_note"), ui_kit::Text::Hint("mfg_tools_filters_note"));
    }
}

fn apply(app: &mut SolveApp, st: &mut ToolLibraryState, act: Act, all: &[(usize, Tool)], read_only: bool) {
    let picked = st.selected.and_then(|i| all.get(i)).map(|(_, t)| t.clone());
    match act {
        Act::Go(view) => {
            if view != st.view {
                st.view = view;
                st.selected = None;
            }
        }
        Act::ToggleSort => st.descending = !st.descending,
        Act::Select(i) => {
            st.selected = Some(i);
            st.info_tab = 0;
        }
        Act::Open(i) => {
            st.selected = Some(i);
            if st.assign_to.is_some() && st.view != View::Design {
                apply(app, st, Act::Assign, all, read_only);
            } else if read_only {
                apply(app, st, Act::Copy, all, read_only);
            } else {
                apply(app, st, Act::Edit, all, read_only);
            }
        }
        Act::New => match st.view {
            View::Design => open_edit_tool(app, None),
            View::Mine(library) => {
                let tools = app.manufacture_workspace.my_tools.libraries.get(library).map(|l| l.tools.clone()).unwrap_or_default();
                open_editor(app, Target::Mine { library, index: None }, new_tool(next_number(&tools)));
            }
            View::Mills | View::Drills => {
                let tools = app.manufacture_workspace.my_tools.libraries.first().map(|l| l.tools.clone()).unwrap_or_default();
                open_editor(app, Target::Mine { library: 0, index: None }, new_tool(next_number(&tools)));
            }
        },
        Act::Edit => match (st.view, st.selected, picked) {
            (View::Design, Some(i), _) => open_edit_tool(app, Some(i)),
            (View::Mine(library), Some(index), Some(tool)) => open_editor(app, Target::Mine { library, index: Some(index) }, tool),
            _ => {}
        },
        Act::Copy | Act::SaveToMine => {
            let Some(mut tool) = picked else { return };
            let library = match st.view {
                View::Mine(i) => i,
                _ => 0,
            };
            let tools = app.manufacture_workspace.my_tools.libraries.get(library).map(|l| l.tools.clone()).unwrap_or_default();
            if matches!(st.view, View::Mine(_)) {
                let name = format!("{} · {}", tool_name(&tool), tr!("manufacture.tools.copy_suffix"));
                tool.description = name.chars().take(256).collect();
            }
            tool.number = next_number(&tools);
            open_editor(app, Target::Mine { library, index: None }, tool);
        }
        Act::Delete => st.pending = Some(Pending::DeleteTool),
        Act::ChooseFromLibrary => {
            if let Some(tool) = picked {
                st.assign_to = Some(tool.number);
                st.view = if app.manufacture_workspace.my_tools.libraries.iter().any(|l| !l.tools.is_empty()) { View::Mine(0) } else { View::Mills };
                st.selected = None;
            }
        }
        Act::Assign => {
            let (Some(number), Some(mut tool)) = (st.assign_to, picked) else { return };
            tool.number = number;
            if define(app, &tool) {
                st.notice = solidcraft_ui_text::format("manufacture.tools.assigned", &[("number", &number.to_string()), ("name", &tool_name(&tool))]);
                st.assign_to = None;
                st.view = View::Design;
                st.selected = app.session.doc.cam.tools.iter().position(|t| t.number == number);
            }
        }
        Act::NewLibrary => st.pending = Some(Pending::NameLibrary(None, String::new())),
        Act::RenameLibrary => {
            if let View::Mine(i) = st.view {
                let name = app.manufacture_workspace.my_tools.name(i);
                st.pending = Some(Pending::NameLibrary(Some(i), name));
            }
        }
        Act::DeleteLibrary => {
            if let View::Mine(i) = st.view {
                st.pending = Some(Pending::DeleteLibrary(i));
            }
        }
    }
}

/// Run `cam.tool.define` with the whole tool; `false` puts the error in the status bar.
fn define(app: &mut SolveApp, tool: &Tool) -> bool {
    let params = serde_json::to_value(tool).unwrap_or_else(|_| json!({}));
    match app.run("cam.tool.define", params) {
        Ok(_) => true,
        Err(e) => {
            app.set_status(e, true);
            false
        }
    }
}

/// The library's confirmations: delete a tool, delete an empty library, name a library.
fn show_pending(app: &mut SolveApp, ui: &mut egui::Ui, st: &mut ToolLibraryState) {
    let Some(pending) = st.pending.clone() else { return };
    let ctx = ui.ctx().clone();
    match pending {
        Pending::DeleteTool => {
            let base = solidcraft_engine::doc::cam::base_tools();
            let Some((_, tool)) = st.selected.and_then(|i| view_tools(app, st.view, &base).into_iter().nth(i)) else {
                st.pending = None;
                return;
            };
            let message = solidcraft_ui_text::format("manufacture.tools.delete_tool_question", &[("name", &tool_name(&tool))]);
            let (closed, action) =
                ui_kit::Confirm::new(egui::Id::unique("mfg_tools_delete"), "delete", tr!("manufacture.tools.delete_tool")).show(&ctx, true, |ui| {
                    ui_kit::text(ui, &message, ui_kit::Text::Note("mfg_tools_delete_msg"));
                });
            if action == ui_kit::Action::Ok {
                match st.view {
                    View::Design => match app.run("cam.tool.remove", json!({"number": tool.number})) {
                        Ok(_) => st.selected = None,
                        Err(e) => app.set_status(e, true),
                    },
                    View::Mine(l) => {
                        if let (Some(lib), Some(i)) = (app.manufacture_workspace.my_tools.libraries.get_mut(l), st.selected)
                            && i < lib.tools.len()
                        {
                            lib.tools.remove(i);
                            st.selected = None;
                        }
                    }
                    _ => {}
                }
            }
            if closed || action != ui_kit::Action::None {
                st.pending = None;
            }
        }
        Pending::DeleteLibrary(i) => {
            let message =
                solidcraft_ui_text::format("manufacture.tools.delete_library_question", &[("name", &app.manufacture_workspace.my_tools.name(i))]);
            let (closed, action) = ui_kit::Confirm::new(egui::Id::unique("mfg_tools_delete_lib"), "delete", tr!("manufacture.tools.delete_library"))
                .show(&ctx, true, |ui| {
                    ui_kit::text(ui, &message, ui_kit::Text::Note("mfg_tools_delete_lib_msg"));
                });
            if action == ui_kit::Action::Ok {
                let libs = &mut app.manufacture_workspace.my_tools.libraries;
                if libs.get(i).is_some_and(|l| l.tools.is_empty()) {
                    libs.remove(i);
                    if libs.is_empty() {
                        libs.push(MyLibrary::default());
                    }
                    st.view = View::Mills;
                    st.selected = None;
                }
            }
            if closed || action != ui_kit::Action::None {
                st.pending = None;
            }
        }
        Pending::NameLibrary(which, mut name) => {
            let title = if which.is_some() { tr!("manufacture.tools.rename_library") } else { tr!("manufacture.tools.new_library") };
            let others: Vec<String> = (0..app.manufacture_workspace.my_tools.libraries.len())
                .filter(|j| Some(*j) != which)
                .map(|j| app.manufacture_workspace.my_tools.name(j))
                .collect();
            let trimmed = name.trim().to_string();
            let valid = !trimmed.is_empty() && trimmed.chars().count() <= MAX_NAME && !others.contains(&trimmed);
            let (closed, action) = ui_kit::Window::new(egui::Id::unique("mfg_tools_name_lib"), "folder", title)
                .actions("manufacture.tools.save_library", "ui.cancel", None)
                .show(&ctx, valid, |ui| {
                    ui_kit::text_row(ui, tr!("manufacture.tools.name"), &mut name, tr!("manufacture.tools.library_hint"));
                });
            if action == ui_kit::Action::Ok && valid {
                let libs = &mut app.manufacture_workspace.my_tools.libraries;
                match which {
                    Some(i) => {
                        if let Some(l) = libs.get_mut(i) {
                            l.name = trimmed;
                        }
                    }
                    None => {
                        libs.push(MyLibrary { name: trimmed, tools: Vec::new() });
                        st.view = View::Mine(libs.len() - 1);
                        st.selected = None;
                    }
                }
                st.pending = None;
            } else if closed || action == ui_kit::Action::Cancel {
                st.pending = None;
            } else {
                st.pending = Some(Pending::NameLibrary(which, name));
            }
        }
    }
}

// ── Editor ───────────────────────────────────────────────────────────────────

fn show_edit_tool(app: &mut SolveApp, ui: &mut egui::Ui) {
    let Some(mut st) = app.manufacture_workspace.edit_tool_dialog.clone() else {
        return;
    };
    let libraries: Vec<String> =
        (0..app.manufacture_workspace.my_tools.libraries.len()).map(|i| app.manufacture_workspace.my_tools.name(i)).collect();
    let title = match &st.target {
        Target::Design { was: Some(n) } => solidcraft_ui_text::format("manufacture.tools.edit_design_tool", &[("number", &n.to_string())]),
        Target::Mine { index: Some(_), .. } => tr!("manufacture.tools.edit_tool").to_string(),
        _ => tr!("manufacture.tools.new_tool").to_string(),
    };
    let t = Tokens::get();
    let (closed, action) = ui_kit::Window::new(egui::Id::unique("mfg_edit_tool"), "edit", &title)
        .fields()
        .actions("manufacture.tools.save_tool", "ui.cancel", None)
        .cards(2.2)
        .show(ui.ctx(), true, |ui| {
            ui.horizontal_top(|ui| {
                let preview = t.form_card_width * 0.75;
                ui.vertical(|ui| {
                    ui.set_width((ui.available_width() - preview - t.space_16).max(t.form_card_width));
                    let tabs = [tr!("manufacture.tools.tab_tool"), tr!("manufacture.tools.tab_holder"), tr!("manufacture.tools.tab_cutting")];
                    ui_kit::segmented(ui, &mut st.tab, &tabs, ui_kit::Segments::default());
                    egui::ScrollArea::vertical().id_salt("mfg_edit_tool_body").max_height(t.control_height * 16.0).show(ui, |ui| match st.tab {
                        0 => tab_tool(ui, &mut st, &libraries),
                        1 => tab_holder(ui, &mut st.draft),
                        _ => tab_cutting(ui, &mut st),
                    });
                    if !st.error.is_empty() {
                        ui_kit::text(ui, &st.error, ui_kit::Text::Error("mfg_edit_tool_error"));
                    }
                });
                ui.vertical(|ui| {
                    ui.set_width(preview);
                    profile(ui, &st.draft, t.form_card_width * 0.9);
                    let line = format!(
                        "{} · Ø{} · {} {}",
                        kind_label(st.draft.kind),
                        n(st.draft.diameter),
                        tr!("manufacture.tools.stick_out"),
                        mm(st.draft.stick_out.unwrap_or(0.0))
                    );
                    ui_kit::text(ui, &line, ui_kit::Text::Hint("mfg_edit_tool_line"));
                });
            });
        });
    if closed || action == ui_kit::Action::Cancel {
        app.manufacture_workspace.edit_tool_dialog = None;
        return;
    }
    if action == ui_kit::Action::Ok {
        match save_edit(app, &st) {
            Ok(()) => {
                app.manufacture_workspace.edit_tool_dialog = None;
                return;
            }
            Err(e) => st.error = e,
        }
    }
    app.manufacture_workspace.edit_tool_dialog = Some(st);
}

fn len_row(ui: &mut egui::Ui, label: &str, v: &mut f64) {
    ui_kit::row(ui, label, |ui| ui_kit::number_field(ui, v, 0.01..=10_000.0, 0.1, " mm"));
}

fn opt_len_row(ui: &mut egui::Ui, label: &str, v: &mut Option<f64>) {
    let mut x = v.unwrap_or(1.0);
    if ui_kit::row(ui, label, |ui| ui_kit::number_field(ui, &mut x, 0.01..=10_000.0, 0.1, " mm")).changed() {
        *v = Some(x);
    }
}

fn tab_tool(ui: &mut egui::Ui, st: &mut EditToolState, libraries: &[String]) {
    if let Target::Mine { library, .. } = &mut st.target {
        let labels: Vec<&str> = libraries.iter().map(String::as_str).collect();
        ui_kit::choice_row(ui, tr!("manufacture.tools.library_field"), "mfg_tool_library_choice", library, &labels);
    }
    let hint = tool_name(&Tool { description: String::new(), ..st.draft.clone() });
    let d = &mut st.draft;
    ui_kit::text_row(ui, tr!("manufacture.tools.name"), &mut d.description, &hint);
    ui_kit::row(ui, tr!("manufacture.tools.number"), |ui| {
        ui_kit::number_field(ui, &mut d.number, 1..=solidcraft_engine::doc::cam::MAX_TOOL_NUMBER, 1.0, "")
    });
    let mut kind = KINDS.iter().position(|k| *k == d.kind).unwrap_or(0);
    let kinds: Vec<&str> = KINDS.iter().map(|k| kind_label(*k)).collect();
    if ui_kit::choice_row(ui, tr!("manufacture.tools.kind"), "mfg_tool_kind_choice", &mut kind, &kinds).changed() {
        d.kind = KINDS.get(kind).copied().unwrap_or(ToolKind::FlatEndmill);
        d.tip_angle = (d.kind == ToolKind::Drill).then_some(d.tip_angle.unwrap_or(118.0));
    }
    len_row(ui, tr!("manufacture.tools.diameter"), &mut d.diameter);
    if d.kind == ToolKind::Drill {
        let mut a = d.tip_angle.unwrap_or(118.0);
        if ui_kit::row(ui, tr!("manufacture.tools.tip_angle"), |ui| ui_kit::number_field(ui, &mut a, 1.0..=180.0, 0.5, "°")).changed() {
            d.tip_angle = Some(a);
        }
    }
    opt_len_row(ui, tr!("manufacture.tools.shank_diameter"), &mut d.shaft_diameter);
    len_row(ui, tr!("manufacture.tools.flute_length"), &mut d.flute_length);
    opt_len_row(ui, tr!("manufacture.tools.shoulder_length"), &mut d.shoulder_length);
    opt_len_row(ui, tr!("manufacture.tools.overall_length"), &mut d.overall_length);
    ui_kit::row(ui, tr!("manufacture.tools.flutes"), |ui| ui_kit::number_field(ui, &mut d.flutes, 1..=100, 1.0, ""));
    let mut material = d.material.as_deref().and_then(|m| MATERIALS.iter().position(|x| *x == m)).unwrap_or(0);
    let materials = [
        tr!("manufacture.tools.material.carbide"),
        tr!("manufacture.tools.material.hss"),
        tr!("manufacture.tools.material.cobalt"),
        tr!("manufacture.tools.material.ceramic"),
        tr!("manufacture.tools.material.diamond"),
    ];
    if ui_kit::choice_row(ui, tr!("manufacture.tools.material"), "mfg_tool_material_choice", &mut material, &materials).changed() {
        d.material = MATERIALS.get(material).map(|m| (*m).to_string());
    }
    ui_kit::text_row(ui, tr!("manufacture.tools.vendor"), &mut d.vendor, "");
    ui_kit::text_row(ui, tr!("manufacture.tools.product_id"), &mut d.product_id, "");
    ui_kit::text_row(ui, tr!("manufacture.tools.product_url"), &mut d.product_url, "https://…");
}

fn tab_holder(ui: &mut egui::Ui, d: &mut Tool) {
    let mut names: Vec<&str> = vec![tr!("manufacture.tools.no_holder")];
    names.extend(HOLDERS.iter().map(|h| h.name));
    let mut i = d.holder.as_deref().and_then(|id| HOLDERS.iter().position(|h| h.id == id)).map_or(0, |i| i + 1);
    if ui_kit::choice_row(ui, tr!("manufacture.tools.holder"), "mfg_tool_holder_choice", &mut i, &names).changed() {
        d.holder = i.checked_sub(1).and_then(|i| HOLDERS.get(i)).map(|h| h.id.to_string());
    }
    opt_len_row(ui, tr!("manufacture.tools.stick_out"), &mut d.stick_out);
    ui_kit::text(ui, tr!("manufacture.tools.stick_out_note"), ui_kit::Text::Hint("mfg_tool_stick_out_note"));
    if let Some(h) = d.holder.as_deref().and_then(solidcraft_engine::doc::cam::holder) {
        for (k, (lower, upper, height)) in h.segments.iter().enumerate() {
            let label = solidcraft_ui_text::format("manufacture.tools.segment", &[("index", &(k + 1).to_string())]);
            ui_kit::value_row(ui, &label, &format!("Ø{} → Ø{} · h {}", n(*lower), n(*upper), mm(*height)));
        }
    }
    ui_kit::text(ui, tr!("manufacture.tools.holder_note"), ui_kit::Text::Hint("mfg_tool_holder_note"));
}

fn rate_row(ui: &mut egui::Ui, label: &str, v: &mut f64, unit: &str) {
    ui_kit::row(ui, label, |ui| ui_kit::number_field(ui, v, 0.001..=1.0e6, 10.0, unit));
}

/// An optional feed or speed: 0 means "not set" (it follows the cutting feed or the spindle speed).
fn opt_rate_row(ui: &mut egui::Ui, label: &str, v: &mut Option<f64>, unit: &str) {
    let mut x = v.unwrap_or(0.0);
    if ui_kit::row(ui, label, |ui| ui_kit::number_field(ui, &mut x, 0.0..=1.0e6, 10.0, unit)).changed() {
        *v = (x > 0.0).then_some(x);
    }
}

fn tab_cutting(ui: &mut egui::Ui, st: &mut EditToolState) {
    let count = st.draft.presets.len();
    st.preset = st.preset.min(count.saturating_sub(1));
    let names: Vec<String> = st.draft.presets.iter().map(|p| p.name.clone()).collect();
    let labels: Vec<&str> = names.iter().map(String::as_str).collect();
    ui.horizontal(|ui| {
        ui_kit::dropdown(ui, "mfg_tool_preset_choice", &mut st.preset, &labels);
        if ui_kit::button(ui, tr!("manufacture.tools.add_preset"), ui_kit::Button::Enabled(count < solidcraft_engine::doc::cam::MAX_PRESETS))
            .clicked()
            && count < solidcraft_engine::doc::cam::MAX_PRESETS
        {
            let mut p = st.draft.presets.get(st.preset).cloned().unwrap_or_default();
            p.name = solidcraft_ui_text::format("manufacture.tools.preset_n", &[("index", &(count + 1).to_string())]);
            st.draft.presets.push(p);
            st.preset = count;
        }
        if ui_kit::button(ui, tr!("manufacture.tools.delete"), ui_kit::Button::Enabled(count > 1)).clicked() && count > 1 {
            st.draft.presets.remove(st.preset);
            st.preset = st.preset.saturating_sub(1);
        }
    });
    let flutes = st.draft.flutes;
    let diameter = st.draft.diameter;
    let Some(p) = st.draft.presets.get_mut(st.preset) else { return };
    ui_kit::text_row(ui, tr!("manufacture.tools.preset_name"), &mut p.name, "");
    rate_row(ui, tr!("manufacture.tools.spindle"), &mut p.spindle_rpm, " rpm");
    opt_rate_row(ui, tr!("manufacture.tools.ramp_spindle"), &mut p.ramp_spindle_rpm, " rpm");
    rate_row(ui, tr!("manufacture.tools.feed"), &mut p.feed, " mm/min");
    opt_rate_row(ui, tr!("manufacture.tools.lead_in_feed"), &mut p.lead_in_feed, " mm/min");
    opt_rate_row(ui, tr!("manufacture.tools.lead_out_feed"), &mut p.lead_out_feed, " mm/min");
    opt_rate_row(ui, tr!("manufacture.tools.transition_feed"), &mut p.transition_feed, " mm/min");
    opt_rate_row(ui, tr!("manufacture.tools.ramp_feed"), &mut p.ramp_feed, " mm/min");
    rate_row(ui, tr!("manufacture.tools.plunge_feed"), &mut p.plunge_feed, " mm/min");
    let mut c = Coolant::ALL.iter().position(|c| *c == p.coolant).unwrap_or(0);
    let coolants: Vec<&str> = Coolant::ALL.iter().map(|c| coolant_label(*c)).collect();
    if ui_kit::choice_row(ui, tr!("manufacture.tools.coolant"), "mfg_tool_coolant_choice", &mut c, &coolants).changed() {
        p.coolant = Coolant::ALL.get(c).copied().unwrap_or_default();
    }
    let probe = Tool { flutes, diameter, ..Tool::new(1, ToolKind::FlatEndmill, diameter.max(0.01), 1.0) };
    let (vc, fz) = metrics(&probe, p);
    let note = solidcraft_ui_text::format(
        "manufacture.tools.metrics",
        &[("surface", &n((vc * 10.0).round() / 10.0)), ("per_tooth", &n((fz * 10_000.0).round() / 10_000.0))],
    );
    ui_kit::text(ui, &note, ui_kit::Text::Hint("mfg_tool_metrics"));
    ui_kit::text(ui, tr!("manufacture.tools.unset_note"), ui_kit::Text::Hint("mfg_tool_unset_note"));
}

fn save_edit(app: &mut SolveApp, st: &EditToolState) -> Result<(), String> {
    let mut tool = st.draft.clone();
    tool.description = tool.description.trim().chars().take(256).collect();
    if let Some(first) = tool.presets.first() {
        (tool.spindle_rpm, tool.feed, tool.plunge_feed) = (Some(first.spindle_rpm), Some(first.feed), Some(first.plunge_feed));
    }
    tool.validate().map_err(|e| e.to_string())?;
    match st.target.clone() {
        Target::Design { was } => {
            let cam = &app.session.doc.cam;
            let taken = cam.tools.iter().any(|t| t.number == tool.number) && was != Some(tool.number);
            if taken {
                return Err(solidcraft_ui_text::format("manufacture.tools.number_taken", &[("number", &tool.number.to_string())]));
            }
            if let Some(old) = was.filter(|old| *old != tool.number)
                && cam.setups.iter().any(|s| s.operations.iter().any(|op| op.tool() == old))
            {
                return Err(solidcraft_ui_text::format("manufacture.tools.number_in_use", &[("number", &old.to_string())]));
            }
            app.run("cam.tool.define", serde_json::to_value(&tool).map_err(|e| e.to_string())?)?;
            if let Some(old) = was.filter(|old| *old != tool.number) {
                app.run("cam.tool.remove", json!({"number": old}))?;
            }
            let number = tool.number;
            app.manufacture_workspace.selected_tool = app.session.doc.cam.tools.iter().position(|t| t.number == number);
            if let Some(lib) = app.manufacture_workspace.tool_library_dialog.as_mut() {
                lib.view = View::Design;
                lib.selected = app.manufacture_workspace.selected_tool;
            }
        }
        Target::Mine { library, index } => {
            let Some(lib) = app.manufacture_workspace.my_tools.libraries.get_mut(library) else {
                return Err(tr!("manufacture.tools.no_library").to_string());
            };
            if lib.tools.iter().enumerate().any(|(i, t)| t.number == tool.number && Some(i) != index) {
                return Err(solidcraft_ui_text::format("manufacture.tools.number_taken", &[("number", &tool.number.to_string())]));
            }
            let at = match index {
                Some(i) if i < lib.tools.len() => {
                    lib.tools[i] = tool;
                    i
                }
                _ => {
                    if lib.tools.len() >= MAX_LIBRARY_TOOLS {
                        return Err(tr!("manufacture.tools.library_full").to_string());
                    }
                    lib.tools.push(tool);
                    lib.tools.len() - 1
                }
            };
            if let Some(view) = app.manufacture_workspace.tool_library_dialog.as_mut() {
                view.view = View::Mine(library);
                view.selected = Some(at);
            }
        }
    }
    Ok(())
}

// ── Profile ──────────────────────────────────────────────────────────────────

/// A dimensioned side view of the tool in its holder: flutes, neck and shank up to the
/// stick-out, then the holder's segments. Schematic, for checking the numbers.
fn profile(ui: &mut egui::Ui, tool: &Tool, height: f32) {
    let t = Tokens::get();
    let (rect, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), height), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, f32::from(t.control_radius), t.control_fill);
    let holder = tool.holder.as_deref().and_then(solidcraft_engine::doc::cam::holder);
    let d = tool.diameter.max(0.01);
    let shank = tool.shaft_diameter.unwrap_or(d).max(0.01);
    let flutes = tool.flute_length.max(0.01);
    let shoulder = tool.shoulder_length.unwrap_or(flutes).max(flutes);
    let stick = tool.stick_out.unwrap_or(shoulder).max(0.01);
    let holder_h: f64 = holder.map_or(0.0, |h| h.segments.iter().map(|s| s.2).sum());
    let widest = holder.map_or(0.0, |h| h.segments.iter().map(|s| s.0.max(s.1)).fold(0.0, f64::max)).max(d).max(shank);
    let inner = rect.shrink(t.space_12);
    let scale = (f64::from(inner.height()) / (stick + holder_h)).min(f64::from(inner.width()) / widest).max(0.0) as f32;
    let cx = inner.center().x;
    let tip = inner.bottom();
    let y = |mm: f64| tip - mm as f32 * scale;
    let half = |mm: f64| mm as f32 * scale * 0.5;
    let band = |from: f64, to: f64, w_low: f64, w_high: f64, fill: egui::Color32| {
        let pts = vec![
            egui::pos2(cx - half(w_low), y(from)),
            egui::pos2(cx + half(w_low), y(from)),
            egui::pos2(cx + half(w_high), y(to)),
            egui::pos2(cx - half(w_high), y(to)),
        ];
        painter.add(egui::Shape::convex_polygon(pts, fill, egui::Stroke::NONE));
    };
    // Shank and neck from the shoulder up to the holder nose.
    let neck = shank.min(d);
    band(flutes, shoulder, neck, neck, t.form_dim);
    if stick > shoulder {
        band(shoulder, stick, shank, shank, t.form_dim);
    }
    // Flutes, with the tip the tool kind has.
    match tool.kind {
        ToolKind::BallEndmill => {
            let r = d / 2.0;
            band(r.min(flutes), flutes, d, d, t.accent);
            painter.circle_filled(egui::pos2(cx, y(r)), half(d), t.accent);
        }
        ToolKind::Drill => {
            let angle = tool.tip_angle.unwrap_or(118.0).to_radians() / 2.0;
            let point = (d / 2.0 / angle.tan()).min(flutes);
            band(point, flutes, d, d, t.accent);
            let pts = vec![egui::pos2(cx, y(0.0)), egui::pos2(cx + half(d), y(point)), egui::pos2(cx - half(d), y(point))];
            painter.add(egui::Shape::convex_polygon(pts, t.accent, egui::Stroke::NONE));
        }
        ToolKind::FlatEndmill => band(0.0, flutes, d, d, t.accent),
    }
    if let Some(h) = holder {
        let mut at = stick;
        for (lower, upper, height) in h.segments {
            band(at, at + height, *lower, *upper, t.control_border);
            at += height;
        }
    }
    let ruler = format!("{} {}", tr!("manufacture.tools.stick_out"), mm(stick));
    painter.text(
        rect.left_top() + egui::vec2(t.space_6, t.space_6),
        egui::Align2::LEFT_TOP,
        ruler,
        egui::FontId::proportional(t.font_small),
        t.form_dim,
    );
}

// ── MANAGE stubs ──────────────────────────────────────────────────────────────

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ManageStubKind {
    FormMill,
    SolidHolder,
    MachineLibrary,
    PostLibrary,
    TemplateLibrary,
    TaskManager,
    ExportDefaults,
    ImportDefaults,
    ResetDefaults,
}

impl ManageStubKind {
    fn title(self) -> &'static str {
        match self {
            ManageStubKind::FormMill => "Form Mill",
            ManageStubKind::SolidHolder => "Solid Holder",
            ManageStubKind::MachineLibrary => "Machine Library",
            ManageStubKind::PostLibrary => "Post Library",
            ManageStubKind::TemplateLibrary => "Template Library",
            ManageStubKind::TaskManager => "Task Manager",
            ManageStubKind::ExportDefaults => "Export Defaults",
            ManageStubKind::ImportDefaults => "Import Defaults",
            ManageStubKind::ResetDefaults => "Reset Defaults",
        }
    }

    fn body(self) -> &'static str {
        match self {
            ManageStubKind::FormMill => "Define a custom form-mill profile from model geometry. Coming in a later slice.",
            ManageStubKind::SolidHolder => "Create a tool holder from solid body geometry. Coming in a later slice.",
            ManageStubKind::MachineLibrary => "Browse and assign CNC machines. Use the Setup panel Machine field for now.",
            ManageStubKind::PostLibrary => "Browse post processors. Use Post Process (ACTIONS) or Setup → Post for now.",
            ManageStubKind::TemplateLibrary => "Save and reuse operation templates. Coming in a later slice.",
            ManageStubKind::TaskManager => "Background CAM generation tasks appear here. Use Generate status for now.",
            ManageStubKind::ExportDefaults => "Export default CAM parameters to a file. Coming soon.",
            ManageStubKind::ImportDefaults => "Import default CAM parameters from a file. Coming soon.",
            ManageStubKind::ResetDefaults => "Reset CAM defaults to factory values. Coming soon.",
        }
    }
}

#[derive(Clone, Debug)]
pub struct ManageStubState {
    pub kind: ManageStubKind,
}

pub fn open_manage_stub(app: &mut SolveApp, kind: ManageStubKind) {
    app.manufacture_workspace.manage_stub_dialog = Some(ManageStubState { kind });
}

fn show_manage_stub(app: &mut SolveApp, ui: &mut egui::Ui) {
    let Some(st) = app.manufacture_workspace.manage_stub_dialog.clone() else {
        return;
    };
    let title = st.kind.title().to_string();
    let (closed, action) = crate::ui_kit::Window::new(egui::Id::unique("mfg_manage_stub"), "settings", &title)
        .fields()
        .actions("", "Close", None)
        .cards(1.0)
        .show(ui.ctx(), true, |ui| {
            ui.label(st.kind.body());
        });
    if closed || action == crate::ui_kit::Action::Cancel {
        app.manufacture_workspace.manage_stub_dialog = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stored_libraries_drop_what_is_invalid_and_round_trip() {
        assert_eq!(MyTools::from_stored(None), MyTools::default());
        assert_eq!(MyTools::from_stored(Some("not json")), MyTools::default());
        assert_eq!(MyTools::from_stored(Some(r#"{"libraries": []}"#)), MyTools::default());
        let mut good = new_tool(3);
        good.vendor = "Acme".into();
        let mut bad = new_tool(4);
        bad.diameter = -1.0;
        let stored = MyTools { libraries: vec![MyLibrary { name: "Aluminium".into(), tools: vec![good.clone(), bad] }] }.to_stored();
        let back = MyTools::from_stored(Some(&stored));
        assert_eq!(back.libraries[0].name, "Aluminium");
        assert_eq!(back.libraries[0].tools, vec![good]);
    }

    #[test]
    fn numbers_print_without_trailing_zeros() {
        assert_eq!((n(6.0), n(6.8), n(0.025), n(-0.0)), ("6".into(), "6.8".into(), "0.025".into(), "0".into()));
    }
}
