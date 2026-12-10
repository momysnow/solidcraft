//! Shared 2D drawing data for import readers.
//! Provenance: CamCraft import types based on the public Autodesk DXF and W3C SVG references.

mod types;
mod units;

pub use types::{
    Drawing, Entity2D, ImportLimits, ImportSummary, Layer, LayeredEntity, TextAnnotation,
};
pub use units::{Unit, Units};
