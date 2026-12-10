//! Cutting tools as a design saves them: the CAM tool library's records, read by the engine's
//! `cam.*` commands and handed to the toolpath engine (`solidcraft-cam-engine`) as a shape.

use serde::{Deserialize, Serialize};

type Result<T> = std::result::Result<T, String>;

fn invalid<T>(why: impl Into<String>) -> Result<T> {
    Err(why.into())
}

/// Young's modulus (GPa) for a catalogue material name (`carbide`, `hss`, …).
/// Carbide is 600 GPa as in the #1621 stock-integrity research (cantilever example).
pub fn youngs_modulus_gpa(material: &str) -> f64 {
    match material {
        "carbide" => 600.0,
        "ceramic" => 300.0,
        "diamond" => 1050.0,
        "hss" | "cobalt" => 210.0,
        _ => 210.0,
    }
}

/// Cantilever stiffness `k = 3EI/L³` in N/µm. Diameter and stick-out are millimetres.
/// Used for the tool assembly and for a wall treated as a round bar; walls use [`wall_stiffness_n_per_um`].
pub fn cantilever_stiffness_n_per_um(youngs_gpa: f64, diameter_mm: f64, stick_out_mm: f64) -> f64 {
    let l = stick_out_mm.max(0.1);
    let d = diameter_mm.max(0.1);
    let e = youngs_gpa * 1_000.0; // N/mm²
    let i = std::f64::consts::PI / 64.0 * d.powi(4);
    (3.0 * e * i / l.powi(3)) / 1_000.0
}

/// Wall as a rectangular cantilever: height `L`, thickness `t`, loaded length `b`, `I = b t³ / 12`.
/// Matches the #1621 first-estimate formula (`δ = F c³ / (3 E I)`).
pub fn wall_stiffness_n_per_um(youngs_gpa: f64, thickness_mm: f64, height_mm: f64, length_mm: f64) -> f64 {
    let l = height_mm.max(0.1);
    let t = thickness_mm.max(0.01);
    let b = length_mm.max(0.1);
    let e = youngs_gpa * 1_000.0;
    let i = b * t.powi(3) / 12.0;
    (3.0 * e * i / l.powi(3)) / 1_000.0
}

/// Tooth-passing frequency `f_tp = n · z / 60` (Hz).
pub fn tooth_passing_hz(spindle_rpm: f64, flutes: u32) -> f64 {
    if spindle_rpm <= 0.0 || flutes == 0 { 0.0 } else { spindle_rpm * f64::from(flutes) / 60.0 }
}

/// Largest tool number a post processor is asked to write.
pub const MAX_TOOL_NUMBER: u32 = 9999;
/// Largest tool diameter (mm).
pub const MAX_TOOL_DIAMETER: f64 = 1000.0;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolKind {
    FlatEndmill,
    BallEndmill,
    Drill,
}

impl ToolKind {
    pub fn label(self) -> &'static str {
        match self {
            ToolKind::FlatEndmill => "flat end mill",
            ToolKind::BallEndmill => "ball end mill",
            ToolKind::Drill => "drill",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Tool {
    /// The pocket the machine holds it in (`T` word).
    pub number: u32,
    pub kind: ToolKind,
    /// Cutting diameter (mm).
    pub diameter: f64,
    /// Length of the cutting edges (mm).
    pub flute_length: f64,
    #[serde(default)]
    pub description: String,
    /// Number of cutting edges.
    #[serde(default = "two")]
    pub flutes: u32,
    /// The cutting data operations start from: spindle speed (rev/min) and feeds (mm/min).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle_rpm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plunge_feed: Option<f64>,
    /// The depth per pass and the distance between passes operations start from (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stepdown: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stepover: Option<f64>,
    /// Stick-out from the holder face (mm). Drives assembly stiffness.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stick_out: Option<f64>,
    /// Shaft / core diameter used for the cantilever (mm). Omitted, the cutting diameter.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shaft_diameter: Option<f64>,
    /// Catalogue material: `carbide`, `hss`, `cobalt`, `ceramic`, `diamond`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    /// Holder gauge length (mm), when an assembly is recorded.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder_gauge: Option<f64>,
    /// Holder stiffness at the gauge face (N/µm). Omitted until measured.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder_stiffness: Option<f64>,
    /// Length from the tip to the end of the neck (mm), at least the flute length.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shoulder_length: Option<f64>,
    /// Length from the tip to the end of the shank (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub overall_length: Option<f64>,
    /// Included point angle of a drill (degrees).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_angle: Option<f64>,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub vendor: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub product_id: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub product_url: String,
    /// One of [`HOLDERS`] by id; omitted, no holder.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder: Option<String>,
    /// Named cutting data. The first one is also written to `spindle_rpm`, `feed` and `plunge_feed`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub presets: Vec<CuttingPreset>,
}

fn two() -> u32 {
    2
}

/// Most cutting presets on one tool.
pub const MAX_PRESETS: usize = 50;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Coolant {
    #[default]
    Off,
    Flood,
    Mist,
    Air,
    ThroughTool,
}

impl Coolant {
    pub const ALL: [Coolant; 5] = [Coolant::Off, Coolant::Flood, Coolant::Mist, Coolant::Air, Coolant::ThroughTool];
}

/// Spindle speed (rev/min) and feeds (mm/min) for one use of a tool. Unset feeds fall back to `feed`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CuttingPreset {
    pub name: String,
    pub spindle_rpm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ramp_spindle_rpm: Option<f64>,
    pub feed: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_in_feed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_out_feed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub transition_feed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ramp_feed: Option<f64>,
    pub plunge_feed: f64,
    #[serde(default)]
    pub coolant: Coolant,
}

impl Default for CuttingPreset {
    fn default() -> Self {
        CuttingPreset {
            name: "Default".into(),
            spindle_rpm: 8000.0,
            ramp_spindle_rpm: None,
            feed: 400.0,
            lead_in_feed: None,
            lead_out_feed: None,
            transition_feed: None,
            ramp_feed: None,
            plunge_feed: 100.0,
            coolant: Coolant::Off,
        }
    }
}

/// A schematic tool holder: stacked cone frusta from the nose up, `(lower Ø, upper Ø, height)` in mm.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Holder {
    pub id: &'static str,
    pub name: &'static str,
    pub segments: &'static [(f64, f64, f64)],
}

/// The holders a tool can name. Dimensions are schematic, for the preview and clearance checks.
pub const HOLDERS: &[Holder] = &[
    Holder { id: "er16-sk40", name: "ER16 collet · SK40", segments: &[(22.0, 28.0, 30.0), (44.0, 44.0, 18.0), (63.0, 63.0, 16.0)] },
    Holder { id: "er25-sk40", name: "ER25 collet · SK40", segments: &[(35.0, 42.0, 32.0), (50.0, 50.0, 18.0), (63.0, 63.0, 16.0)] },
    Holder { id: "er32-sk40", name: "ER32 collet · SK40", segments: &[(42.0, 50.0, 35.0), (50.0, 50.0, 15.0), (63.0, 63.0, 16.0)] },
    Holder { id: "shrink6-hsk63", name: "Shrink fit Ø6 · HSK63", segments: &[(21.0, 27.0, 60.0), (27.0, 40.0, 25.0), (63.0, 63.0, 20.0)] },
    Holder { id: "shrink12-hsk63", name: "Shrink fit Ø12 · HSK63", segments: &[(24.0, 32.0, 70.0), (32.0, 44.0, 20.0), (63.0, 63.0, 20.0)] },
];

pub fn holder(id: &str) -> Option<&'static Holder> {
    HOLDERS.iter().find(|h| h.id == id)
}

/// The read-only starting library: generic metric end mills, ball end mills and twist drills.
/// Names are left empty so the interface names them in its own language.
pub fn base_tools() -> Vec<Tool> {
    let mills = [1.0_f64, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0].map(|d| (ToolKind::FlatEndmill, d));
    let balls = [2.0_f64, 3.0, 4.0, 6.0, 8.0, 10.0, 12.0].map(|d| (ToolKind::BallEndmill, d));
    let drills = [3.3_f64, 4.2, 5.0, 6.0, 6.8, 8.0, 8.5, 10.0, 10.2, 12.0].map(|d| (ToolKind::Drill, d));
    mills
        .into_iter()
        .chain(balls)
        .chain(drills)
        .enumerate()
        .map(|(i, (kind, d))| {
            let drill = kind == ToolKind::Drill;
            let flutes_len = if drill { (d * 9.0).round() } else { (d * 2.5).clamp(6.0, 50.0) };
            let mut t = Tool::new(i as u32 + 1, kind, d, flutes_len);
            t.shaft_diameter = Some(if drill { d } else { d.max(3.0) });
            t.shoulder_length = Some(flutes_len + if drill { 2.0 } else { 5.0 });
            t.overall_length = Some(if drill { (d * 9.0 + 40.0).round() } else { (flutes_len + 30.0).max(40.0) });
            t.stick_out = Some(flutes_len + 10.0);
            t.tip_angle = drill.then_some(118.0);
            t.holder = Some(if d <= 10.0 { "er16-sk40" } else { "er25-sk40" }.into());
            let rpm = if drill { (25_000.0 / d).round() } else { (48_000.0 / d).clamp(2_000.0, 24_000.0).round() };
            t.presets =
                vec![CuttingPreset { spindle_rpm: rpm, feed: (rpm * 0.1).round(), plunge_feed: (rpm * 0.05).round(), ..CuttingPreset::default() }];
            t
        })
        .collect()
}

impl Tool {
    pub fn new(number: u32, kind: ToolKind, diameter: f64, flute_length: f64) -> Tool {
        Tool {
            number,
            kind,
            diameter,
            flute_length,
            description: String::new(),
            flutes: 2,
            spindle_rpm: None,
            feed: None,
            plunge_feed: None,
            stepdown: None,
            stepover: None,
            stick_out: None,
            shaft_diameter: None,
            material: None,
            holder_gauge: None,
            holder_stiffness: None,
            shoulder_length: None,
            overall_length: None,
            tip_angle: None,
            vendor: String::new(),
            product_id: String::new(),
            product_url: String::new(),
            holder: None,
            presets: Vec::new(),
        }
    }
    pub fn radius(&self) -> f64 {
        self.diameter * 0.5
    }

    /// Effective core diameter for the cantilever: shaft when set, else 80 % of the cutting diameter.
    pub fn core_diameter(&self) -> f64 {
        self.shaft_diameter.filter(|d| *d > 0.0).unwrap_or(self.diameter * 0.8)
    }

    /// Stick-out used for stiffness. Falls back to flute length when unset.
    pub fn stick_out_mm(&self) -> f64 {
        self.stick_out.filter(|l| *l > 0.0).unwrap_or(self.flute_length)
    }

    /// Estimated tool-assembly stiffness (N/µm) from `3EI/L³`.
    pub fn stiffness_n_per_um(&self) -> f64 {
        let mat = self.material.as_deref().unwrap_or("carbide");
        cantilever_stiffness_n_per_um(youngs_modulus_gpa(mat), self.core_diameter(), self.stick_out_mm())
    }

    /// Series combination of tool and holder stiffness when a holder value is present.
    pub fn assembly_stiffness_n_per_um(&self) -> f64 {
        let k_tool = self.stiffness_n_per_um();
        match self.holder_stiffness.filter(|k| *k > 0.0) {
            Some(k_holder) => {
                let sum = 1.0 / k_tool.max(1e-9) + 1.0 / k_holder;
                1.0 / sum
            }
            None => k_tool,
        }
    }

    pub fn tooth_passing_hz(&self, spindle_rpm: f64) -> f64 {
        tooth_passing_hz(spindle_rpm, self.flutes)
    }
    pub fn validate(&self) -> Result<()> {
        if self.number > MAX_TOOL_NUMBER {
            return invalid(format!("tool number {} is above {MAX_TOOL_NUMBER}", self.number));
        }
        if !(self.diameter > 0.0) || !(self.diameter <= MAX_TOOL_DIAMETER) {
            return invalid("the tool diameter must be above 0 and at most 1000 mm");
        }
        if !(self.flute_length > 0.0) || !self.flute_length.is_finite() {
            return invalid("the tool's flute length must be above 0");
        }
        if !(1..=100).contains(&self.flutes) {
            return invalid("a tool has 1 to 100 flutes");
        }
        if [self.spindle_rpm, self.feed, self.plunge_feed, self.stepdown, self.stepover].iter().flatten().any(|v| !(*v > 0.0) || !(*v <= 1.0e6)) {
            return invalid("a tool's spindle speed, feeds, stepdown and stepover must be above 0");
        }
        if [self.shoulder_length, self.overall_length, self.stick_out, self.shaft_diameter].iter().flatten().any(|v| !(*v > 0.0) || !(*v <= 10_000.0))
        {
            return invalid("a tool's lengths and shank diameter must be above 0 and at most 10000 mm");
        }
        if self.tip_angle.is_some_and(|a| !(a > 0.0) || !(a <= 180.0)) {
            return invalid("a tip angle is above 0° and at most 180°");
        }
        if [&self.vendor, &self.product_id].iter().any(|s| s.chars().count() > 120) || self.product_url.chars().count() > 512 {
            return invalid("a tool's vendor and product id have at most 120 characters, its link 512");
        }
        if self.holder.as_deref().is_some_and(|id| holder(id).is_none()) {
            return invalid("unknown tool holder");
        }
        if self.presets.len() > MAX_PRESETS {
            return invalid(format!("a tool has at most {MAX_PRESETS} cutting presets"));
        }
        for p in &self.presets {
            let optional = [p.ramp_spindle_rpm, p.lead_in_feed, p.lead_out_feed, p.transition_feed, p.ramp_feed];
            if p.name.chars().count() > 120
                || [p.spindle_rpm, p.feed, p.plunge_feed].into_iter().chain(optional.into_iter().flatten()).any(|v| !(v > 0.0) || !(v <= 1.0e6))
            {
                return invalid("a cutting preset has a name of at most 120 characters and speeds and feeds above 0");
            }
        }
        Ok(())
    }
}

#[cfg(test)]
#[path = "cam_tool_tests.rs"]
mod tests;
