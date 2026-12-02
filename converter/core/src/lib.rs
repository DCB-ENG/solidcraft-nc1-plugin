//! Local STEP → DSTV prototype. Only SolidCraft's public kernel API is used.
//! Unsupported imports/geometry fail closed; an NC1 is never made from a display mesh.
#![forbid(unsafe_code)]
#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

mod angle_mitres;
mod angle_slots;
pub mod assembly;
mod check_timing;
mod coordinate_mapping;
mod cope_output;
mod end_copes;
mod face_geometry;
mod i_profiles;
pub mod marking;
mod mitre_geometry;
mod open_profiles;
pub mod plate;
pub mod plate_batch;
mod plate_dxf;
mod plate_writer;
mod recognize;
mod section_cuts;
pub mod section_sampling;
mod spline_roots;
pub mod step_preview;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_compound;
#[cfg(test)]
mod tests_coordinates;
#[cfg(test)]
mod tests_copes;
#[cfg(test)]
mod tests_i;
#[cfg(test)]
mod tests_machining;
#[cfg(test)]
mod tests_mitre;
#[cfg(test)]
mod tests_plate;
#[cfg(test)]
mod tests_recognition;
#[cfg(test)]
mod tests_sections;
#[cfg(test)]
mod tests_tubes;
mod through_holes;
mod tube_profiles;
mod verify;
mod writer;

use serde::{Deserialize, Serialize};
use solidcraft_geom::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use solidcraft_kernel as kernel;
#[cfg(feature = "browser")]
use wasm_bindgen::prelude::*;

pub use end_copes::{CopeEnd, EndCope};
pub use mitre_geometry::{EndPlane, MAX_ANGLE_DEG, MitreInfo};
pub use tube_profiles::{StockFrame, TubeProfiles};
pub use writer::{ExportOptions, Mode};
pub type Result<T> = std::result::Result<T, String>;
pub(crate) fn err(e: impl std::fmt::Display) -> String {
    e.to_string()
}
pub(crate) fn region2(outer: Loop2) -> Region2 {
    Region2 { outer, holes: vec![] }
}

/// Comparison settings travel with the imported solid through recognition and
/// rounded-output verification. They never change section/schema recognition.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct VerificationOptions {
    pub mitre_tolerance_mm: f64,
}
impl Default for VerificationOptions {
    fn default() -> Self {
        Self { mitre_tolerance_mm: mitre_geometry::TOL }
    }
}
impl VerificationOptions {
    pub fn new(mitre_tolerance_mm: f64) -> Result<Self> {
        if !mitre_tolerance_mm.is_finite() || !(0.002..=1.0).contains(&mitre_tolerance_mm) {
            return Err("Mitre comparison tolerance must be a finite number from 0.002 to 1.000 mm (default 0.020 mm).".into());
        }
        Ok(Self { mitre_tolerance_mm })
    }
    fn validated(self) -> Result<Self> {
        Self::new(self.mitre_tolerance_mm)
    }
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Orientation {
    /// Signed source axis aligned to preview +X; DSTV piece X may be reversed.
    pub length_axis: Axis,
    /// Signed source axis aligned to preview +Z, perpendicular to length.
    pub up_axis: Axis,
}
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub enum Axis {
    #[serde(rename = "x")]
    X,
    #[serde(rename = "-x")]
    NegX,
    #[serde(rename = "y")]
    Y,
    #[serde(rename = "-y")]
    NegY,
    #[serde(rename = "z")]
    Z,
    #[serde(rename = "-z")]
    NegZ,
}
impl Axis {
    fn vector(self) -> Vec3 {
        match self {
            Self::X => Vec3::X,
            Self::NegX => -Vec3::X,
            Self::Y => Vec3::Y,
            Self::NegY => -Vec3::Y,
            Self::Z => Vec3::Z,
            Self::NegZ => -Vec3::Z,
        }
    }
}
impl Default for Orientation {
    fn default() -> Self {
        Self { length_axis: Axis::X, up_axis: Axis::Z }
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct Hole {
    pub face: char,
    pub x_mm: f64,
    pub y_mm: f64,
    pub diameter_mm: f64,
}
#[derive(Clone, Debug, Serialize)]
pub struct Analysis {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub section_sampling: Option<section_sampling::Sampling>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub section_cuts: Option<section_cuts::Cuts>,
    pub coordinate_system: Option<coordinate_mapping::PieceFrame>,
    pub source_name: String,
    pub orientation: Orientation,
    pub source_frame: Option<StockFrame>,
    pub tube_end_profiles: Option<TubeProfiles>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mitres: Option<MitreInfo>,
    pub family: String,
    pub suggested_profile: String,
    pub length_mm: f64,
    pub height_mm: f64,
    pub width_mm: f64,
    pub wall_mm: f64,
    pub web_mm: f64,
    pub toe_radius_mm: f64,
    pub outer_radius_mm: f64,
    pub inner_radius_mm: f64,
    pub area_mm2: f64,
    pub kg_per_m: f64,
    pub holes: Vec<Hole>,
    pub edge_slots: Vec<angle_slots::EdgeSlot>,
    pub end_copes: Vec<EndCope>,
    pub ak_contours: Vec<angle_slots::Contour>,
    pub verification: String,
    pub working_faces: Vec<FaceGuide>,
}

#[derive(Clone, Debug, Serialize)]
pub struct FaceGuide {
    pub face: char,
    pub point: Vec3,
    pub origin: Vec3,
    pub view: char,
    pub x_reversed: bool,
    pub q_direction: Vec3,
    pub machining: bool,
}

/// Every attempted section frame, including its complete verification failure.
#[derive(Clone, Debug, Serialize)]
pub struct RecognitionCheck {
    pub orientation: Orientation,
    pub error: Option<String>,
}

/// Retains the actual imported B-rep. Export re-runs recognition against this body;
/// callers cannot substitute an edited analysis/metadata object for geometry.
pub struct Conversion {
    body: kernel::Body,
    name: String,
    orientation: Orientation,
    verification: VerificationOptions,
    source_frame: Option<StockFrame>,
    sampling: std::sync::OnceLock<Result<Option<section_sampling::Sampling>>>,
    sampled_splines: bool,
}

/// One freshly recognized STEP solid and its verified machining geometry.
/// Only the converter constructs this pair, and neither member is mutable.
pub struct RecognizedSection {
    conversion: Conversion,
    analysis: Analysis,
}

impl RecognizedSection {
    pub fn analysis(&self) -> &Analysis {
        &self.analysis
    }

    pub fn export(&self, options: &ExportOptions) -> Result<String> {
        self.conversion.write_verified(&self.analysis, options, &marking::ExportFeatures::default())
    }

    pub fn export_tube_header_mitres(&self, options: &ExportOptions) -> Result<String> {
        tube_profiles::write_header_mitres(&self.analysis, options)
    }
}

impl Conversion {
    /// Suggest world axes only when the complete current solid verifies. The UI
    /// still requires the operator to confirm working faces before NC1 export.
    /// Unsupported geometry retains its original frame and diagnostic/preview.
    pub fn from_step_detected(text: &str) -> Result<Self> {
        Self::from_step_detected_with_verification(text, VerificationOptions::default())
    }
    pub fn from_step_detected_with_verification(text: &str, verification: VerificationOptions) -> Result<Self> {
        let original = Self::from_step_with_verification(text, Orientation::default(), verification)?;
        Self::detect_axes(original)
    }
    /// Complete verification of a fresh STEP snapshot for review or immediate export.
    pub fn recognized_step(text: &str) -> Result<RecognizedSection> {
        let (conversion, analysis) = Self::from_step(text, Orientation::default())?.recognized()?;
        Ok(RecognizedSection { conversion, analysis })
    }
    fn recognized(self) -> Result<(Self, Analysis)> {
        let (conversion, checks, analysis) = Self::detect_axes_with_analysis(self)?;
        let analysis = analysis.ok_or_else(|| {
            checks.into_iter().find_map(|c| c.error).unwrap_or_else(|| "No supported steel section verified.".into())
        })?;
        Ok((conversion, analysis))
    }
    pub(crate) fn detect_axes(original: Self) -> Result<Self> {
        Self::detect_axes_with_diagnostics(original).map(|(conversion, _)| conversion)
    }
    fn detect_axes_with_diagnostics(original: Self) -> Result<(Self, Vec<RecognitionCheck>)> {
        Self::detect_axes_with_analysis(original).map(|(conversion, checks, _)| (conversion, checks))
    }
    fn detect_axes_with_analysis(original: Self) -> Result<(Self, Vec<RecognitionCheck>, Option<Analysis>)> {
        let analysis = original.analyze();
        let error = analysis.as_ref().err().cloned();
        let verified = error.is_none();
        let mut checks = vec![RecognitionCheck { orientation: original.orientation, error }];
        if verified || original.source_frame.is_some() {
            if !verified && original.sampled_splines {
                return Err(checks[0].error.clone().unwrap_or_else(|| "Spline stock did not verify.".into()));
            }
            return Ok((original, checks, analysis.ok()));
        }
        for (length_axis, up_axis) in
            [(Axis::X, Axis::Y), (Axis::Y, Axis::Z), (Axis::Y, Axis::X), (Axis::Z, Axis::Y), (Axis::Z, Axis::X)]
        {
            let orientation = Orientation { length_axis, up_axis };
            let x = length_axis.vector();
            let z = up_axis.vector();
            let y = z.cross(x);
            let matrix = [[x.x, y.x, z.x, 0.0], [x.y, y.y, z.y, 0.0], [x.z, y.z, z.z, 0.0], [0.0, 0.0, 0.0, 1.0]];
            let candidate = Self {
                body: kernel::transform_matrix(&original.body, matrix).map_err(err)?,
                name: original.name.clone(),
                orientation,
                verification: original.verification,
                source_frame: None,
                sampling: Default::default(),
                sampled_splines: original.sampled_splines,
            };
            let analysis = candidate.analyze();
            let error = analysis.as_ref().err().cloned();
            let verified = error.is_none();
            checks.push(RecognitionCheck { orientation, error });
            if verified {
                return Ok((candidate, checks, analysis.ok()));
            }
        }
        if original.sampled_splines {
            return Err(checks.iter().find_map(|c| c.error.clone()).unwrap_or_else(|| "Spline stock did not verify.".into()));
        }
        Ok((original, checks, None))
    }

    pub fn from_step(text: &str, orientation: Orientation) -> Result<Self> {
        Self::from_step_with_verification(text, orientation, VerificationOptions::default())
    }
    pub fn from_step_with_verification(text: &str, orientation: Orientation, verification: VerificationOptions) -> Result<Self> {
        Self::import_step(text, orientation, verification, true)
    }
    fn import_step(text: &str, orientation: Orientation, verification: VerificationOptions, align_tube: bool) -> Result<Self> {
        let _timing = check_timing::stage("section.import");
        let verification = verification.validated()?;
        if text.len() > 10 * 1024 * 1024 {
            return Err("This prototype accepts STEP files up to 10 MiB.".into());
        }
        let source_upper = text.to_ascii_uppercase();
        if let Some(kind) = ["BEZIER_SURFACE", "SURFACE_OF_REVOLUTION", "OFFSET_SURFACE", "RECTANGULAR_TRIMMED_SURFACE"]
            .iter()
            .find(|kind| source_upper.contains(**kind))
        {
            return Err(format!(
                "This STEP contains {kind} records, which this converter cannot verify for NC1. Even a rectangular tube can encode its corners as spline surfaces. Use an analytic plane/cylinder STEP export where possible; otherwise this surface representation needs additional support. No NC1 was generated."
            ));
        }
        let x = orientation.length_axis.vector();
        let z = orientation.up_axis.vector();
        if x.dot(z).abs() > 1e-8 {
            return Err("Length and up axes must be perpendicular.".into());
        }
        let imported = kernel::step_import(text).map_err(err)?;
        if !imported.warnings.is_empty() {
            return Err(format!("STEP import reported warnings; export blocked: {}", imported.warnings.join("; ")));
        }
        if imported.bodies.len() != 1 {
            return Err(format!(
                "This STEP contains {} bodies ({}). Export one member at a time from CAD; body selection and assembly conversion are not supported yet. No NC1 was generated.",
                imported.bodies.len(),
                imported.bodies.iter().map(|body| body.name.as_str()).collect::<Vec<_>>().join(", ")
            ));
        }
        let item = imported.bodies.into_iter().next().ok_or("No solid in the STEP file.")?;
        if !item.closed {
            return Err("The imported body is open; export is blocked.".into());
        }
        let spline_certificate = spline_roots::certify(text, &item.body);
        let sampled_splines = if let Err(original) = spline_certificate {
            if !align_tube {
                return Err(original);
            }
            spline_roots::prismatic_stock(text, &item.body).map_err(|extra| format!("{original} Section sampling: {extra}"))?;
            true
        } else {
            false
        };
        let mut c = Self::from_body(&item.body, item.name, orientation, verification, align_tube)?;
        c.sampled_splines = sampled_splines;
        if sampled_splines {
            let mut yp: Vec<_> = (0..c.body.face_count())
                .filter_map(|f| match kernel::face_surface(&c.body, f) {
                    Some(kernel::FaceSurface::Plane { normal, point }) if normal.y.abs() > 1. - 1e-9 => Some(point.y),
                    _ => None,
                })
                .collect();
            yp.sort_by(f64::total_cmp);
            yp.dedup_by(|a, b| (*a - *b).abs() < 0.002);
            if yp.len() == 4 && i_profiles::candidate(&c.body, &yp) {
                return Err("I spline roots still require their original whole-surface certificate.".into());
            }
        }
        if source_upper.contains("B_SPLINE_SURFACE") && !sampled_splines && mitre_geometry::detect(&c.body)?.is_none() {
            return Err(
                "Certified spline-root imports currently use the I-mitre path; other spline stock remains unsupported.".into()
            );
        }
        Ok(c)
    }
    pub(crate) fn from_body(
        source: &kernel::Body,
        name: String,
        orientation: Orientation,
        verification: VerificationOptions,
        align_tube: bool,
    ) -> Result<Self> {
        let verification = verification.validated()?;
        let x = orientation.length_axis.vector();
        let z = orientation.up_axis.vector();
        if x.dot(z).abs() > 1e-8 {
            return Err("Length and up axes must be perpendicular.".into());
        }
        let y = z.cross(x);
        let matrix = [[x.x, y.x, z.x, 0.0], [x.y, y.y, z.y, 0.0], [x.z, y.z, z.z, 0.0], [0.0, 0.0, 0.0, 1.0]];
        let mut body = kernel::transform_matrix(source, matrix).map_err(err)?;
        let source_frame = if align_tube { tube_profiles::alignment(&body)? } else { None };
        if let Some(frame) = &source_frame {
            body = kernel::transform_matrix(&body, frame.matrix()).map_err(err)?;
        }
        if body.size() > 10_000.0 {
            return Err("The first prototype limits the body's diagonal to 10 m so the kernel's whole-curve projection bound stays within 0.01 mm.".into());
        }
        if body.face_count() > 512 {
            return Err("More than 512 faces; outside the prototype's geometry budget.".into());
        }
        let issues = body.validity();
        if !issues.is_empty() {
            return Err(format!("Invalid imported solid: {}", issues.join("; ")));
        }
        let source_frame = source_frame.map(|f| {
            let world = |p: Vec3| x * p.x + y * p.y + z * p.z;
            StockFrame { length: world(f.length), transverse: world(f.transverse), up: world(f.up) }
        });
        Ok(Self { body, name, orientation, verification, source_frame, sampling: Default::default(), sampled_splines: false })
    }
    fn sampled_candidate(&self) -> Result<Option<section_sampling::Sampling>> {
        let sampled = self.sampling.get_or_init(|| section_sampling::propose(&self.body)).clone();
        if self.sampled_splines {
            match &sampled{
                Ok(Some(s)) if s.family!="I"=>{},
                _=>return Err("Repeated sections could not establish supported spline-encoded stock. Existing I-root certification remains required for I sections.".into()),
            }
        }
        Ok(sampled.ok().flatten())
    }
    fn with_sampling(&self, mut analysis: Analysis) -> Result<Analysis> {
        // Established analytical readers already verify stock and every cut
        // against the original solid. Do not repeat costly Boolean sampling
        // just to decorate a result that has already fully verified.
        // New spline stock (or an explicitly requested candidate) still checks.
        if !self.sampled_splines && self.sampling.get().is_none() {
            return Ok(analysis);
        }
        if let Some(s) = self.sampled_candidate()? {
            if !s.agrees(&analysis) {
                return Err("Sampled stock disagrees with the current whole-solid recognition; NC1 blocked.".into());
            }
            analysis.section_sampling = Some(s);
        }
        Ok(analysis)
    }
    pub fn analyze(&self) -> Result<Analysis> {
        let _timing = check_timing::stage("section.analyze");
        // A new spline route requires an established stock candidate even when
        // a later machining recognizer uses the intact-end reconstruction path.
        if self.sampled_splines {
            self.sampled_candidate()?;
        }
        let analysis = match self.analyze_workshop().and_then(coordinate_mapping::standard) {
            Ok(a) => Ok(a),
            Err(original) => section_cuts::analyze(&self.body, &self.name, self.orientation)
                .map_err(|extra| format!("{original} Flat-wall opening check: {extra}")),
        }?;
        self.with_sampling(analysis)
    }
    /// Frozen Fusion coordinate convention, explicitly separate from DSTV.
    pub fn analyze_workshop(&self) -> Result<Analysis> {
        if self.sampled_splines {
            self.sampled_candidate()?;
        }
        let mut analysis = recognize::analyze(&self.body, &self.name, self.orientation, self.verification.mitre_tolerance_mm)?;
        analysis.source_frame = self.source_frame.clone();
        self.with_sampling(analysis)
    }
    /// Choose the physical origin/V face on a verified profiled tube. Rotate the
    /// retained solid as a rigid frame, then recognize it again; never relabel or
    /// mirror serialized contours independently of their current geometry.
    pub fn reorient_tube(&mut self, reverse_length: bool, reverse_up: bool) -> Result<()> {
        if self.analyze()?.tube_end_profiles.is_none() {
            return Err("Stock face/end selection requires a verified profiled RHS/SHS solid.".into());
        }
        if !reverse_length && !reverse_up {
            return Ok(());
        }
        let sx = if reverse_length { -1.0 } else { 1.0 };
        let sz = if reverse_up { -1.0 } else { 1.0 };
        let sy = sx * sz;
        let x = self.orientation.length_axis.vector();
        let z = self.orientation.up_axis.vector();
        let frame = self.source_frame.clone().unwrap_or(StockFrame { length: x, transverse: z.cross(x), up: z });
        let candidate = Self {
            body: kernel::transform_matrix(
                &self.body,
                [[sx, 0.0, 0.0, 0.0], [0.0, sy, 0.0, 0.0], [0.0, 0.0, sz, 0.0], [0.0, 0.0, 0.0, 1.0]],
            )
            .map_err(err)?,
            name: self.name.clone(),
            orientation: self.orientation,
            verification: self.verification,
            sampling: Default::default(),
            sampled_splines: self.sampled_splines,
            source_frame: Some(StockFrame { length: frame.length * sx, transverse: frame.transverse * sy, up: frame.up * sz }),
        };
        if candidate.analyze()?.tube_end_profiles.is_none() {
            return Err("The selected tube frame could not be verified; no orientation change applied.".into());
        }
        *self = candidate;
        Ok(())
    }
    pub fn export(&self, options: &ExportOptions) -> Result<String> {
        self.export_with_features(options, &marking::ExportFeatures::default())
    }
    /// Opt-in rectangular stock contours and planar tube mitres in the header.
    pub fn export_tube_header_mitres(&self, options: &ExportOptions) -> Result<String> {
        tube_profiles::write_header_mitres(&self.analyze()?, options)
    }
    pub fn export_with_features(&self, options: &ExportOptions, features: &marking::ExportFeatures) -> Result<String> {
        self.write_verified(&self.analyze()?, options, features)
    }
    fn write_verified(&self, current: &Analysis, options: &ExportOptions, features: &marking::ExportFeatures) -> Result<String> {
        if current.section_cuts.is_some() {
            let text = section_cuts::write(&self.body, current, options)?;
            return marking::append(text, &self.body, &current.working_faces, &features.markings);
        }
        if angle_mitres::is_angle_mitre(current) {
            let text = angle_mitres::write(current, options)?;
            return marking::append(text, &self.body, &current.working_faces, &features.markings);
        }
        let text = if current.tube_end_profiles.is_some() {
            tube_profiles::write_standard(current, options)?
        } else {
            coordinate_mapping::write(current, options)?
        };
        if current.mitres.is_some() {
            mitre_geometry::verify_output(&self.body, current, &text)?;
        }
        if !current.end_copes.is_empty() {
            end_copes::verify_output(&self.body, current, &text)?;
        }
        marking::append(text, &self.body, &current.working_faces, &features.markings)
    }
    /// Internal migration oracle. Not exposed by the browser as strict DSTV.
    pub fn export_writer_parity(&self, options: &ExportOptions) -> Result<String> {
        let current = self.analyze_workshop()?;
        let text = writer::write(&current, options)?;
        if current.mitres.is_some() {
            mitre_geometry::verify_output(&self.body, &current, &text)?;
        }
        if !current.end_copes.is_empty() {
            end_copes::verify_output(&self.body, &current, &text)?;
        }
        if current.tube_end_profiles.is_some() {
            tube_profiles::verify_output(&current, &text)?;
        }
        Ok(text)
    }
    pub fn preview(&self) -> Result<serde_json::Value> {
        let mesh = self.body.tessellate(0.15).map_err(err)?;
        if mesh.positions.len() > 250_000 {
            return Err("Preview exceeds the prototype mesh budget.".into());
        }
        Ok(serde_json::json!({"positions":mesh.positions,"triangles":mesh.triangles,"bounds":mesh.bounds()}))
    }
}

/// Exact rounded rectangle, centred on the origin. No faceting of section radii.
fn rectangle(w: f64, h: f64, r: f64) -> Loop2 {
    if r == 0.0 {
        return Loop2::polygon(&[
            Vec2::new(-w / 2.0, -h / 2.0),
            Vec2::new(w / 2.0, -h / 2.0),
            Vec2::new(w / 2.0, h / 2.0),
            Vec2::new(-w / 2.0, h / 2.0),
        ]);
    }
    let mut segs = Vec::new();
    for (cx, cy, start) in [
        (w / 2.0 - r, -h / 2.0 + r, -std::f64::consts::FRAC_PI_2),
        (w / 2.0 - r, h / 2.0 - r, 0.0),
        (-w / 2.0 + r, h / 2.0 - r, std::f64::consts::FRAC_PI_2),
        (-w / 2.0 + r, -h / 2.0 + r, std::f64::consts::PI),
    ] {
        let arc = Seg2::Arc { center: Vec2::new(cx, cy), radius: r, start, sweep: std::f64::consts::FRAC_PI_2 };
        if let Some(last) = segs.last().copied() {
            let last: Seg2 = last;
            segs.push(Seg2::Line { a: last.end(), b: arc.start() });
        }
        segs.push(arc);
    }
    if let Some((first, last)) = segs.first().zip(segs.last()) {
        segs.push(Seg2::Line { a: last.end(), b: first.start() });
    }
    Loop2 { segs }
}
pub(crate) fn stock(w: f64, h: f64, t: f64, r: f64, l: f64, x0: f64, cy: f64, cz: f64) -> Result<kernel::Body> {
    let region =
        Region2 { outer: rectangle(w, h, r), holes: vec![rectangle(w - 2.0 * t, h - 2.0 * t, (r - t).max(0.0)).reversed()] };
    let plane = Plane::new(Vec3::new(x0, cy, cz), Vec3::Y, Vec3::Z).ok_or("Invalid stock plane.")?;
    kernel::extrude(&plane, &[region], 0.0, l)
        .map_err(err)?
        .into_iter()
        .next()
        .ok_or_else(|| "Stock construction returned no body.".into())
}

/// Synthetic, analytically dimensioned fixture; no commercial CAD data/catalogue.
pub fn sample_step(with_holes: bool) -> Result<String> {
    sample_step_for("RHS", with_holes)
}
pub fn sample_step_for(family: &str, with_holes: bool) -> Result<String> {
    if let Some(family) = family.strip_prefix("CUT_") {
        return section_cuts::sample(family);
    }
    if family.starts_with("COPE_") {
        return end_copes::sample(family, with_holes);
    }
    if matches!(family, "MITRE_WEB" | "MITRE_FLANGE" | "MITRE_SHORT" | "MITRE_COMPOUND_START" | "MITRE_COMPOUND_BOTH") {
        let end = |x, y, z| EndPlane { x_at_zero_mm: x, dx_dy: y, dx_dz: z };
        let ends = match family {
            "MITRE_FLANGE" => [end(20.0, 0.25, 0.0), end(445.0, -0.4, 0.0)],
            "MITRE_SHORT" => [end(0.0, 0.0, 0.5), end(80.0, 0.0, 0.5)],
            "MITRE_COMPOUND_START" => [end(80.0, 0.25, -0.2), end(540.0, 0.0, 0.0)],
            "MITRE_COMPOUND_BOTH" => [end(80.0, 0.25, -0.2), end(540.0, -0.15, 0.3)],
            _ => [end(55.0, 0.0, -0.25), end(440.0, 0.0, 0.1)],
        };
        if family == "MITRE_SHORT" && with_holes {
            return Err("The short mitre inspection sample is plain stock.".into());
        }
        let mut body = mitre_geometry::stock(120.0, 220.0, 12.0, 8.0, 0.0, -60.0, 0.0, ends)?;
        if with_holes {
            for (base, axis, radius, depth) in [
                (Vec3::new(120.0, -5.0, 85.0), Vec3::Y, 7.0, 10.0),
                (Vec3::new(220.0, 39.0, -1.0), Vec3::Z, 6.0, 14.0),
                (Vec3::new(330.0, -38.0, 207.0), Vec3::Z, 5.0, 14.0),
            ] {
                let tool = kernel::cylinder(base, axis, radius, depth).map_err(err)?;
                body = kernel::boolean(&body, &tool, kernel::BoolOp::Cut)
                    .map_err(err)?
                    .ok_or("Mitre sample drill removed the stock.")?;
            }
        }
        return kernel::step_export(&[&body], "Synthetic I mitres; not a catalogue section").map_err(err);
    }
    if matches!(family, "UB" | "UC") {
        let (w, h) = if family == "UB" { (120.0, 220.0) } else { (180.0, 180.0) };
        let mut body = i_profiles::stock(w, h, 12.0, 8.0, 10.0, 450.0, Vec3::new(0.0, -w / 2.0, 0.0))?;
        if with_holes {
            for (base, axis, radius, depth) in [
                (Vec3::new(75.0, -5.0, 85.0), Vec3::Y, 7.0, 10.0),
                (Vec3::new(170.0, 39.0, -1.0), Vec3::Z, 6.0, 14.0),
                (Vec3::new(290.0, -38.0, h - 13.0), Vec3::Z, 5.0, 14.0),
            ] {
                let tool = kernel::cylinder(base, axis, radius, depth).map_err(err)?;
                body = kernel::boolean(&body, &tool, kernel::BoolOp::Cut).map_err(err)?.ok_or("I sample drill removed stock.")?;
            }
        }
        return kernel::step_export(&[&body], "Independent synthetic I-section; dimensions are not a catalogue designation")
            .map_err(err);
    }
    if family == "EA_HALF_TOE" {
        let mut body =
            open_profiles::make_stock("EA", 150.0, 150.0, 10.0, 10.0, &[0.0, 0.0, 5.0, 10.0, 5.0, 0.0], 100.0, Vec3::ZERO)?;
        if with_holes {
            for (base, axis) in [(Vec3::new(50.0, -1.0, 100.0), Vec3::Y), (Vec3::new(50.0, 100.0, -1.0), Vec3::Z)] {
                let tool = kernel::cylinder(base, axis, 20.0, 12.0).map_err(err)?;
                body = kernel::boolean(&body, &tool, kernel::BoolOp::Cut).map_err(err)?.ok_or("Sample drill removed stock.")?;
            }
        }
        // Deliberately put length along world Y to exercise automatic frame selection.
        body = kernel::transform_matrix(
            &body,
            [[0.0, 1.0, 0.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [375.0, 0.0, -75.0, 1.0]],
        )
        .map_err(err)?;
        return kernel::step_export(&[&body], "Synthetic equal angle with half-thickness toes").map_err(err);
    }
    if family == "UA_SLOTS" {
        let mut body =
            open_profiles::make_stock("UA", 90.0, 150.0, 10.0, 10.0, &[0.0, 0.0, 4.0, 12.0, 4.0, 0.0], 450.0, Vec3::ZERO)?;
        // Independent single-semicircle cutters on asymmetric positions of both legs.
        for (x, y, r, top, across, depth) in
            [(110.0, 55.0, 6.0, 100.0, Vec3::Y, (-1.0, 11.0)), (270.0, 100.0, 7.0, 160.0, Vec3::Z, (-11.0, 1.0))]
        {
            let a = Vec2::new(x - r, top);
            let b = Vec2::new(x - r, y);
            let c = Vec2::new(x + r, y);
            let d = Vec2::new(x + r, top);
            let outline = Loop2 {
                segs: vec![
                    Seg2::Line { a, b },
                    Seg2::Arc { center: Vec2::new(x, y), radius: r, start: std::f64::consts::PI, sweep: std::f64::consts::PI },
                    Seg2::Line { a: c, b: d },
                    Seg2::Line { a: d, b: a },
                ],
            };
            let plane = Plane::new(Vec3::ZERO, Vec3::X, across).ok_or("Invalid sample plane")?;
            let tool =
                kernel::extrude(&plane, &[Region2 { outer: outline, holes: vec![] }], depth.0, depth.1).map_err(err)?.remove(0);
            body = kernel::boolean(&body, &tool, kernel::BoolOp::Cut).map_err(err)?.ok_or("Sample cuts removed all stock.")?;
        }
        return kernel::step_export(&[&body], "Independent angle edge slots").map_err(err);
    }
    if matches!(family, "PFC" | "EA" | "UA") {
        let (w, h, tf, tw, l, radii) = match family {
            "PFC" => (80.0, 160.0, 10.0, 7.0, 450.0, vec![0.0, 0.0, 3.0, 12.0, 12.0, 3.0, 0.0, 0.0]),
            "EA" => (90.0, 90.0, 8.0, 8.0, 400.0, vec![0.0, 0.0, 3.0, 10.0, 3.0, 0.0]),
            _ => (90.0, 150.0, 10.0, 10.0, 450.0, vec![0.0, 0.0, 4.0, 12.0, 4.0, 0.0]),
        };
        let mut body = open_profiles::make_stock(family, w, h, tf, tw, &radii, l, Vec3::ZERO)?;
        if with_holes {
            let mut tools = vec![
                kernel::cylinder(Vec3::new(90.0, -1.0, h * 0.6), Vec3::Y, 6.0, tw + 2.0).map_err(err)?,
                kernel::cylinder(Vec3::new(170.0, w * 0.6, -1.0), Vec3::Z, 6.0, tf + 2.0).map_err(err)?,
            ];
            if family == "PFC" {
                tools.push(kernel::cylinder(Vec3::new(270.0, w * 0.6, h - tf - 1.0), Vec3::Z, 6.0, tf + 2.0).map_err(err)?);
            }
            for tool in tools {
                body =
                    kernel::boolean(&body, &tool, kernel::BoolOp::Cut).map_err(err)?.ok_or("Sample drill removed all stock.")?;
            }
        }
        return kernel::step_export(&[&body], "SolidCraftDSTV independent analytic open-profile sample").map_err(err);
    }
    if !matches!(family, "RHS" | "RHS_MAPPING") {
        return Err("Sample family must be RHS, PFC, EA, UA, UB or UC.".into());
    }
    let mut body = stock(100.0, 150.0, 6.0, 12.0, 350.0, 0.0, 0.0, 0.0)?;
    if with_holes {
        let drills = if family == "RHS_MAPPING" {
            vec![
                kernel::cylinder(Vec3::new(100.0, -51.0, -20.0), Vec3::Y, 6.0, 8.0).map_err(err)?,
                kernel::cylinder(Vec3::new(180.0, 43.0, 15.0), Vec3::Y, 6.0, 8.0).map_err(err)?,
                kernel::cylinder(Vec3::new(140.0, -17.0, -76.0), Vec3::Z, 6.0, 8.0).map_err(err)?,
                kernel::cylinder(Vec3::new(210.0, 23.0, 68.0), Vec3::Z, 6.0, 8.0).map_err(err)?,
            ]
        } else {
            vec![kernel::cylinder(Vec3::new(100.0, -51.0, 15.0), Vec3::Y, 9.0, 102.0).map_err(err)?]
        };
        for drill in drills {
            body = kernel::boolean(&body, &drill, kernel::BoolOp::Cut)
                .map_err(err)?
                .ok_or("Sample drill removed the entire solid.")?;
        }
    }
    kernel::step_export(&[&body], "SolidCraftDSTV independent analytic sample").map_err(err)
}

#[cfg(feature = "browser")]
#[wasm_bindgen]
pub struct BrowserConversion {
    inner: Conversion,
    recognition_checks: Vec<RecognitionCheck>,
    // Immutable-solid display result only. Export always rechecks current geometry.
    display_analysis: Option<Analysis>,
}
#[cfg(feature = "browser")]
#[wasm_bindgen]
impl BrowserConversion {
    pub fn reorient_tube(&mut self, reverse_length: bool, reverse_up: bool) -> std::result::Result<(), JsValue> {
        self.display_analysis = None;
        self.inner.reorient_tube(reverse_length, reverse_up).map_err(|e| JsValue::from_str(&e))
    }
    pub fn detected_with_verification(step: &str, verification_json: &str) -> std::result::Result<BrowserConversion, JsValue> {
        let verification = serde_json::from_str(verification_json).map_err(|e| JsValue::from_str(&e.to_string()))?;
        Conversion::from_step_with_verification(step, Orientation::default(), verification)
            .and_then(Conversion::detect_axes_with_analysis)
            .map(|(inner, recognition_checks, display_analysis)| Self { inner, recognition_checks, display_analysis })
            .map_err(|e| JsValue::from_str(&e))
    }
    pub fn with_verification(
        step: &str,
        orientation_json: &str,
        verification_json: &str,
    ) -> std::result::Result<BrowserConversion, JsValue> {
        let orientation = serde_json::from_str(orientation_json).map_err(|e| JsValue::from_str(&e.to_string()))?;
        let verification = serde_json::from_str(verification_json).map_err(|e| JsValue::from_str(&e.to_string()))?;
        Conversion::from_step_with_verification(step, orientation, verification)
            .map(|inner| Self { inner, recognition_checks: vec![], display_analysis: None })
            .map_err(|e| JsValue::from_str(&e))
    }
    pub fn detected(step: &str) -> std::result::Result<BrowserConversion, JsValue> {
        Self::detected_with_verification(step, "{}")
    }
    #[wasm_bindgen(constructor)]
    pub fn new(step: &str, orientation_json: &str) -> std::result::Result<BrowserConversion, JsValue> {
        let orientation = serde_json::from_str(orientation_json).map_err(|e| JsValue::from_str(&e.to_string()))?;
        Conversion::from_step(step, orientation)
            .map(|inner| Self { inner, recognition_checks: vec![], display_analysis: None })
            .map_err(|e| JsValue::from_str(&e))
    }
    pub fn recognition_diagnostics(&self) -> std::result::Result<String, JsValue> {
        serde_json::to_string(&self.recognition_checks).map_err(|e| JsValue::from_str(&e.to_string()))
    }
    pub fn analyze(&self) -> std::result::Result<String, JsValue> {
        match &self.display_analysis {
            Some(analysis) => serde_json::to_string(analysis).map_err(|e| JsValue::from_str(&e.to_string())),
            None => self.inner.analyze().and_then(|a| serde_json::to_string(&a).map_err(err)).map_err(|e| JsValue::from_str(&e)),
        }
    }
    pub fn preview(&self) -> std::result::Result<String, JsValue> {
        self.inner.preview().and_then(|a| serde_json::to_string(&a).map_err(err)).map_err(|e| JsValue::from_str(&e))
    }
    pub fn export_nc1(&self, options_json: &str) -> std::result::Result<String, JsValue> {
        let (options, features) = marking::parse_export_request(options_json).map_err(|e| JsValue::from_str(&e))?;
        self.inner.export_with_features(&options, &features).map_err(|e| JsValue::from_str(&e))
    }
}
#[cfg(feature = "browser")]
#[wasm_bindgen]
pub fn browser_sample(with_holes: bool) -> std::result::Result<String, JsValue> {
    sample_step(with_holes).map_err(|e| JsValue::from_str(&e))
}
#[cfg(feature = "browser")]
#[wasm_bindgen]
pub fn browser_profile_sample(family: &str, with_holes: bool) -> std::result::Result<String, JsValue> {
    sample_step_for(family, with_holes).map_err(|e| JsValue::from_str(&e))
}
