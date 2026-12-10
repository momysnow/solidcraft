//! Provenance: CamCraft drawing types from the public Autodesk DXF and W3C SVG references.
use super::Units;
use crate::geo2d::Point2;
use std::collections::BTreeMap;

/// Limits are checked before collecting records or vertices. No input count is a capacity.
#[derive(Clone, Copy, Debug)]
pub struct ImportLimits {
    pub max_bytes: usize,
    pub max_entities: usize,
    pub max_vertices: usize,
}

impl Default for ImportLimits {
    fn default() -> Self {
        Self {
            max_bytes: 16 * 1024 * 1024,
            max_entities: 100_000,
            max_vertices: 1_000_000,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Entity2D {
    Line {
        start: Point2,
        end: Point2,
    },
    /// Radians, counterclockwise positive. A full circle uses `Circle`.
    Arc {
        center: Point2,
        radius: f64,
        start_angle: f64,
        sweep_angle: f64,
    },
    Circle {
        center: Point2,
        radius: f64,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub struct LayeredEntity {
    pub layer: String,
    /// The entity. The field keeps its original spelling for DXF callers.
    pub primitive: Entity2D,
}

impl LayeredEntity {
    pub fn entity(&self) -> &Entity2D {
        &self.primitive
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Layer {
    pub name: String,
    pub flags: i32,
    pub color: i32,
    pub line_type: String,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TextAnnotation {
    pub layer: String,
    pub text: String,
    pub pos: Point2,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ImportSummary {
    /// Includes skipped entities and any vertex or end records counted by the reader.
    pub entities: usize,
    pub vertices: usize,
    pub skipped: BTreeMap<String, usize>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Drawing {
    pub units: Units,
    pub layers: Vec<Layer>,
    pub primitives: Vec<LayeredEntity>,
    /// Text annotations in drawing units (#744).
    pub annotations: Vec<TextAnnotation>,
    /// Common Z of the extracted geometry, in drawing units.
    pub elevation: Option<f64>,
    pub summary: ImportSummary,
    /// The largest distance between a SPLINE or ELLIPSE and the arcs it was read as, in
    /// drawing units (#1865). `None` when the drawing has no such curve.
    pub curve_tolerance: Option<f64>,
}
