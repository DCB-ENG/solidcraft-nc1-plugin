//! L3 NC1 record reader. No model, engine, UI, filesystem or kernel dependencies.
//! This is the local transferred writer's subset, not a complete DSTV validator.
#![forbid(unsafe_code)]
#![deny(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::unimplemented,
    clippy::todo,
    clippy::unreachable
)]

mod reader;
#[cfg(test)]
mod tests;

use schemars::JsonSchema;
use serde::Serialize;

pub use reader::{read_nc1, read_nc1_for_import};
pub const MAX_NC1_BYTES: usize = 8 * 1024 * 1024;
pub const MAX_RECORDS: usize = 100_000;

/// An error with the original one-based file line (zero for a whole-file error).
#[derive(Debug, PartialEq, Eq)]
pub struct Nc1Error {
    pub line: usize,
    pub message: String,
}
impl std::fmt::Display for Nc1Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "NC1 line {}: {}", self.line, self.message)
    }
}
impl std::error::Error for Nc1Error {}
pub type Result<T> = std::result::Result<T, Nc1Error>;

#[derive(Debug, Serialize, JsonSchema, PartialEq)]
pub struct Header {
    pub order: String,
    pub drawing: String,
    pub phase: String,
    pub piece: String,
    pub material: String,
    pub quantity: u32,
    pub profile: String,
    /// M = RHS/SHS, U = channel, L = angle, B = plate, I = I-section.
    pub shape: Shape,
    pub length_mm: f64,
    pub height_mm: f64,
    pub width_mm: f64,
    pub flange_thickness_mm: f64,
    pub web_thickness_mm: f64,
    /// M: outside radius; U/L: root radius. Explicit tube metadata is required.
    pub radius_mm: f64,
    pub kg_per_m: f64,
    pub surface_m2_per_m: f64,
    pub outside_radius_mm: Option<f64>,
    /// DSTV web start/end followed by flange start/end.
    #[serde(skip_serializing_if = "all_zero")]
    pub cut_angles_deg: [f64; 4],
}
#[derive(Clone, Copy, Debug, Serialize, JsonSchema, PartialEq, Eq)]
pub enum Shape {
    M,
    U,
    L,
    B,
    I,
}
#[derive(Clone, Copy, Debug, Serialize, JsonSchema, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Face {
    V,
    H,
    O,
    U,
}
/// DSTV's transverse dimension reference. This is not a physical working face.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum DimensionReference {
    O,
    U,
    S,
}
#[derive(Debug, Serialize, JsonSchema, PartialEq)]
pub struct Point {
    /// Raw DSTV piece coordinate; record inspection does not remap geometry.
    pub x_mm: f64,
    pub y_mm: f64,
    /// Signed outgoing arc radius; preserved without reordering or stroking.
    pub radius_mm: f64,
    /// Transverse reference carried after X; it does not rebase the coordinate.
    pub reference: Option<DimensionReference>,
    /// Raw outgoing edge preparation pairs: angle, depth, angle, depth.
    #[serde(skip_serializing_if = "all_zero")]
    pub edge_preparation: [f64; 4],
}
fn all_zero(values: &[f64; 4]) -> bool {
    values.iter().all(|value| *value == 0.0)
}
#[derive(Debug, Serialize, JsonSchema, PartialEq)]
#[serde(tag = "block")]
pub enum Machining {
    AK {
        line: usize,
        face: Face,
        points: Vec<Point>,
    },
    IK {
        line: usize,
        face: Face,
        points: Vec<Point>,
    },
    BO {
        line: usize,
        face: Face,
        x_mm: f64,
        y_mm: f64,
        diameter_mm: f64,
        reference: Option<DimensionReference>,
    },
}
#[derive(Debug, Serialize, JsonSchema, PartialEq)]
pub struct Comment {
    pub line: usize,
    /// Includes **; comments are retained, not interpreted as machining commands.
    pub text: String,
}
#[derive(Debug, Serialize, JsonSchema, PartialEq)]
pub struct SkippedSi {
    pub line: usize,
    pub row: String,
}
#[derive(Debug, Serialize, JsonSchema, PartialEq)]
pub struct SkippedLayoutMarking {
    pub block: String,
    pub line: usize,
    pub rows: Vec<String>,
}
#[derive(Debug, Serialize, JsonSchema, PartialEq)]
pub struct Inspection {
    pub header: Header,
    /// In source order, including every supported machining row.
    pub machining: Vec<Machining>,
    pub comments: Vec<Comment>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub skipped_si: Vec<SkippedSi>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub skipped_layout_marking: Vec<SkippedLayoutMarking>,
    /// Always false: record inspection does not verify or reconstruct a solid.
    pub geometry_verified: bool,
}
