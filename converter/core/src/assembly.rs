//! Per-occurrence STEP conversion. Geometry stays in the kernel; no mesh or
//! re-exported STEP substitutes for the imported solid.
use super::*;

type Matrix = [[f64; 4]; 4];
const IDENTITY: Matrix = [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]];
const FRAMES: [(Axis, Axis); 6] =
    [(Axis::X, Axis::Z), (Axis::X, Axis::Y), (Axis::Y, Axis::Z), (Axis::Y, Axis::X), (Axis::Z, Axis::Y), (Axis::Z, Axis::X)];

fn multiply(a: Matrix, b: Matrix) -> Matrix {
    let mut out = [[0.; 4]; 4];
    for c in 0..4 {
        for r in 0..4 {
            out[c][r] = (0..4).map(|k| a[k][r] * b[c][k]).sum();
        }
    }
    out
}
fn inverse_rigid(m: Matrix) -> Result<Matrix> {
    if m.iter().flatten().any(|n| !n.is_finite()) || (0..3).any(|c| m[c][3].abs() > 1e-9) || (m[3][3] - 1.).abs() > 1e-9 {
        return Err("Invalid assembly placement.".into());
    }
    let axes = [Vec3::new(m[0][0], m[0][1], m[0][2]), Vec3::new(m[1][0], m[1][1], m[1][2]), Vec3::new(m[2][0], m[2][1], m[2][2])];
    if (0..3).any(|i| (0..3).any(|j| (axes[i].dot(axes[j]) - if i == j { 1. } else { 0. }).abs() > 1e-8))
        || axes[0].cross(axes[1]).dot(axes[2]) < 1. - 1e-8
    {
        return Err("Scaled, sheared or mirrored assembly placements need separate support.".into());
    }
    let mut out = IDENTITY;
    for c in 0..3 {
        for r in 0..3 {
            out[c][r] = m[r][c];
        }
    }
    let t = Vec3::new(m[3][0], m[3][1], m[3][2]);
    for r in 0..3 {
        out[3][r] = -axes[r].dot(t);
    }
    Ok(out)
}
fn placements(nodes: &[kernel::StepNode], parent: Matrix, out: &mut [Option<Matrix>], depth: usize) -> Result<()> {
    if depth > 32 {
        return Err("Assembly nesting exceeds 32 levels.".into());
    }
    for node in nodes {
        let world = multiply(parent, node.transform);
        inverse_rigid(world)?;
        for index in &node.bodies {
            let slot = out.get_mut(*index).ok_or("Assembly tree refers to a missing body.")?;
            if slot.replace(world).is_some() {
                return Err("Assembly occurrence is referenced more than once in the import tree.".into());
            }
        }
        placements(&node.children, world, out, depth + 1)?;
    }
    Ok(())
}

enum Member {
    Section(Conversion),
    Plate(plate::PlateConversion),
}
impl Member {
    fn preview(&self) -> Result<serde_json::Value> {
        match self {
            Self::Section(c) => c.preview(),
            Self::Plate(c) => c.preview(),
        }
    }
    fn export(&self, options: &ExportOptions, features: &marking::ExportFeatures) -> Result<String> {
        match self {
            Self::Section(c) => c.export_with_features(options, features),
            Self::Plate(c) => c.export_with_features(options, features),
        }
    }
}
fn classify(body: &kernel::Body, name: &str, verification: VerificationOptions) -> Result<(Member, serde_json::Value)> {
    let section =
        Conversion::from_body(body, name.into(), Orientation::default(), verification, true).and_then(Conversion::recognized);
    let mut plate = None;
    let mut plate_errors = Vec::new();
    for (length_axis, up_axis) in FRAMES {
        match plate::PlateConversion::from_body(body, Orientation { length_axis, up_axis }) {
            Ok(c) => {
                let length = c.plate()?.length_mm;
                if plate.as_ref().map_or(true, |(old, _)| length > *old + 0.002) {
                    plate = Some((length, c));
                }
            }
            Err(e) => plate_errors.push(e),
        }
    }
    match (section, plate) {
        (Ok(_), Some(_)) => Err("Ambiguous member: verifies as both a section and a plate. NC1 blocked.".into()),
        (Ok((c, a)), None) => Ok((Member::Section(c), serde_json::to_value(a).map_err(err)?)),
        (Err(_), Some((_, c))) => {
            let a = c.analyze()?;
            Ok((Member::Plate(c), a))
        }
        (Err(e), None) => Err(format!(
            "Section: {e} Plate: {}",
            plate_errors.first().map(String::as_str).unwrap_or("No supported plate frame.")
        )),
    }
}

struct Part {
    metadata: serde_json::Value,
    member: Result<Member>,
}
pub struct StepAssembly {
    parts: Vec<Part>,
}

/// Independent analytic demonstration: reused drilled RHS in nested, rotated
/// occurrences, a separate drilled plate, and optionally an unsupported pin.
pub fn sample(blocked: bool) -> Result<String> {
    let tube_text = sample_step(true)?;
    let tube = kernel::step_import(&tube_text).map_err(err)?.bodies.into_iter().next().ok_or("Missing sample tube.")?.body;
    let plate = kernel::box_solid(Vec3::ZERO, Vec3::new(180., 8., 100.)).map_err(err)?;
    let drill = kernel::cylinder(Vec3::new(45., -1., 35.), Vec3::Y, 9., 10.).map_err(err)?;
    let plate = kernel::boolean(&plate, &drill, kernel::BoolOp::Cut).map_err(err)?.ok_or("Missing sample plate.")?;
    let pin = kernel::cylinder(Vec3::ZERO, Vec3::Z, 12., 70.).map_err(err)?;
    let angle = 37_f64.to_radians();
    let (s, c) = angle.sin_cos();
    let rotate = [[c, s, 0., 0.], [-s, c, 0., 0.], [0., 0., 1., 0.], [520., 150., 80., 1.]];
    let angle = 23_f64.to_radians();
    let (s, c) = angle.sin_cos();
    let nested = [[1., 0., 0., 0.], [0., c, s, 0.], [0., -s, c, 0.], [120., 200., 300., 1.]];
    let mut shift = IDENTITY;
    shift[3] = [0., 400., 0., 1.];
    let mut children = vec![(1, IDENTITY, "RHS:1".into()), (2, rotate, "Subframe:1".into()), (3, shift, "Plate:1".into())];
    if blocked {
        children.push((4, IDENTITY, "Unsupported pin:1".into()));
    }
    let products = vec![
        kernel::ExportProduct { name: "Assembly demo".into(), bodies: vec![], children },
        kernel::ExportProduct {
            name: "Drilled RHS".into(),
            bodies: vec![kernel::ExportBody { name: "RHS member".into(), body: &tube, color: None }],
            children: vec![],
        },
        kernel::ExportProduct { name: "Nested subframe".into(), bodies: vec![], children: vec![(1, nested, "RHS:2".into())] },
        kernel::ExportProduct {
            name: "Plate".into(),
            bodies: vec![kernel::ExportBody { name: "Drilled plate".into(), body: &plate, color: None }],
            children: vec![],
        },
        kernel::ExportProduct {
            name: "Pin".into(),
            bodies: vec![kernel::ExportBody { name: "Unsupported CHS/round pin".into(), body: &pin, color: None }],
            children: vec![],
        },
    ];
    kernel::step_export_products(&products, 0, &kernel::StepHeader::default()).map_err(err)
}

#[cfg(feature = "browser")]
#[wasm_bindgen]
pub fn browser_assembly_sample(blocked: bool) -> std::result::Result<String, JsValue> {
    sample(blocked).map_err(|e| JsValue::from_str(&e))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    fn options(profile: &str, mode: Mode) -> ExportOptions {
        ExportOptions {
            part_mark: "ASSEMBLY_TEST".into(),
            grade: "TEST_ONLY".into(),
            quantity: 1,
            profile: profile.into(),
            mode,
            orientation_confirmed: true,
        }
    }
    #[test]
    fn assembly_nested_rotated_occurrences_preserve_local_nc1_and_drills() {
        let assembly = StepAssembly::from_step(&sample(false).unwrap(), VerificationOptions::default()).unwrap();
        let parts = assembly.parts();
        let parts = parts.as_array().unwrap();
        assert_eq!(parts.len(), 3);
        assert!(parts.iter().all(|p| p["error"].is_null()), "{parts:?}");
        assert_eq!(parts[0]["source_item"], parts[1]["source_item"]);
        assert_ne!(parts[0]["placement"], parts[1]["placement"]);
        assert_eq!(parts[1]["path"].as_array().unwrap().len(), 3);
        let original = Conversion::from_step_detected(&sample_step(true).unwrap()).unwrap();
        for mode in [Mode::Strict, Mode::Procam] {
            let o = options(parts[0]["analysis"]["suggested_profile"].as_str().unwrap(), mode);
            let expected = original.export(&o).unwrap();
            for index in 0..2 {
                assert_eq!(assembly.export_part(index, &o, &marking::ExportFeatures::default()).unwrap(), expected);
            }
            let a = assembly.analyze_part(2).unwrap();
            assert_eq!(a["family"], "PLATE");
            assert_eq!(a["holes"].as_array().unwrap().len(), 1);
            let o = options(a["suggested_profile"].as_str().unwrap(), mode);
            assert!(assembly.export_part(2, &o, &marking::ExportFeatures::default()).unwrap().contains("\r\nBO\r\n"));
        }
        assert!(assembly.analyze_part(3).is_err());
    }
    #[test]
    fn assembly_unsupported_member_remains_visible_and_cannot_export() {
        let a = StepAssembly::from_step(&sample(true).unwrap(), VerificationOptions::default()).unwrap();
        let parts = a.parts();
        assert_eq!(parts.as_array().unwrap().len(), 4);
        assert!(parts[3]["error"].is_string());
        assert!(a.export_part(3, &options("CHS24", Mode::Strict), &marking::ExportFeatures::default()).is_err());
        assert!(a.analyze_part(0).is_ok());
    }
    #[test]
    fn assembly_flat_multibody_does_not_merge_coincident_occurrences_and_refuses_overflow() {
        let b = kernel::box_solid(Vec3::ZERO, Vec3::new(180., 8., 100.)).unwrap();
        let text = kernel::step_export(&[&b, &b], "Two coincident bodies").unwrap();
        let a = StepAssembly::from_step(&text, VerificationOptions::default()).unwrap();
        assert_eq!(a.parts().as_array().unwrap().len(), 2);
        let many = vec![&b; 17];
        let text = kernel::step_export(&many, "Over budget").unwrap();
        assert!(StepAssembly::from_step(&text, VerificationOptions::default()).is_err());
    }
    #[test]
    fn assembly_placement_validation_rejects_mirror_shear_scale_and_missing_indices() {
        for m in [
            [[2., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]],
            [[-1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]],
            [[1., 0., 0., 0.], [0.1, 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]],
        ] {
            assert!(inverse_rigid(m).is_err());
        }
        let node = kernel::StepNode { name: "Bad".into(), transform: IDENTITY, bodies: vec![1], children: vec![] };
        assert!(placements(&[node], IDENTITY, &mut [None], 0).is_err());
        assert!(StepAssembly::from_step("not STEP", VerificationOptions::default()).is_err());
    }
}
impl StepAssembly {
    /// Single solids use the section and plate readers, including their spline checks.
    pub fn if_multiple(text: &str, verification: VerificationOptions) -> Result<Option<Self>> {
        let verification = verification.validated()?;
        if text.len() > 10 * 1024 * 1024 {
            return Err("STEP assemblies are limited to 10 MiB.".into());
        }
        let imported = kernel::step_import(text).map_err(err)?;
        if imported.bodies.len() == 1 {
            return Ok(None);
        }
        Self::from_imported(text, verification, imported).map(Some)
    }

    pub fn from_step(text: &str, verification: VerificationOptions) -> Result<Self> {
        let verification = verification.validated()?;
        if text.len() > 10 * 1024 * 1024 {
            return Err("STEP assemblies are limited to 10 MiB.".into());
        }
        let imported = kernel::step_import(text).map_err(err)?;
        Self::from_imported(text, verification, imported)
    }
    fn from_imported(text: &str, verification: VerificationOptions, imported: kernel::StepImport) -> Result<Self> {
        if !imported.warnings.is_empty() {
            return Err(format!("STEP import warnings block the complete assembly: {}", imported.warnings.join("; ")));
        }
        if imported.bodies.is_empty() || imported.bodies.len() > 16 {
            return Err("STEP assembly conversion supports 1–16 solid occurrences. Nothing was omitted.".into());
        }
        let upper = text.to_ascii_uppercase();
        let unsupported =
            ["B_SPLINE_SURFACE", "BEZIER_SURFACE", "SURFACE_OF_REVOLUTION", "OFFSET_SURFACE", "RECTANGULAR_TRIMMED_SURFACE"]
                .iter()
                .find(|k| upper.contains(**k));
        let mut frames = vec![None; imported.bodies.len()];
        placements(&imported.tree, IDENTITY, &mut frames, 0)?;
        let mut parts = Vec::new();
        for (index, item) in imported.bodies.into_iter().enumerate() {
            let name = format!(
                "Part {:02} · {}{}",
                index + 1,
                item.name,
                item.instance.as_ref().map(|n| format!(" · {n}")).unwrap_or_default()
            );
            let frame = frames[index].unwrap_or(IDENTITY);
            let member = (|| {
                if let Some(kind) = unsupported {
                    return Err(format!(
                        "Assembly {kind} evidence needs per-member certification; this first assembly slice accepts analytic plane/cylinder geometry."
                    ));
                }
                if !item.closed {
                    return Err("Open assembly body; NC1 blocked.".into());
                }
                if !item.path.is_empty() && frames[index].is_none() {
                    return Err("Missing product placement; NC1 blocked.".into());
                }
                if item.body.face_count() > 512 || item.body.edge_count() > 2048 {
                    return Err("Assembly member exceeds 512 faces / 2048 edges.".into());
                }
                let local = kernel::transform_matrix(&item.body, inverse_rigid(frame)?).map_err(err)?;
                classify(&local, &item.name, verification)
            })();
            let (member, analysis, error) = match member {
                Ok((c, a)) => (Ok(c), Some(a), None),
                Err(e) => (Err(e.clone()), None, Some(e)),
            };
            let kind = match &member {
                Ok(Member::Section(_)) => "section",
                Ok(Member::Plate(_)) => "plate",
                Err(_) => "unsupported",
            };
            let metadata = serde_json::json!({"index":index,"name":name,"source_name":item.name,"source_item":item.source_item,"instance":item.instance,"path":item.path,"placement":frame,"kind":kind,"analysis":analysis,"error":error,"source_type":"step-assembly"});
            parts.push(Part { metadata, member });
        }
        Ok(Self { parts })
    }
    pub fn parts(&self) -> serde_json::Value {
        serde_json::json!(self.parts.iter().map(|p| &p.metadata).collect::<Vec<_>>())
    }
    fn member(&self, index: usize) -> Result<&Member> {
        self.parts.get(index).ok_or("Invalid assembly member index.")?.member.as_ref().map_err(Clone::clone)
    }
    pub fn analyze_part(&self, index: usize) -> Result<serde_json::Value> {
        self.member(index)?;
        // Display cache belongs to an immutable retained solid. Export always
        // reruns the geometry recognizer and rounded-NC1 checks on that solid.
        Ok(self.parts[index].metadata["analysis"].clone())
    }
    pub fn preview_part(&self, index: usize) -> Result<serde_json::Value> {
        self.member(index)?.preview()
    }
    pub fn export_part(&self, index: usize, options: &ExportOptions, features: &marking::ExportFeatures) -> Result<String> {
        self.member(index)?.export(options, features)
    }

    pub fn export_part_tube_header_mitres(&self, index: usize, options: &ExportOptions) -> Result<String> {
        match self.member(index)? {
            Member::Section(section) => section.export_tube_header_mitres(options),
            Member::Plate(_) => Err("The selected assembly member is not a tube.".into()),
        }
    }
}

#[cfg(feature = "browser")]
#[wasm_bindgen]
pub struct BrowserStepAssembly {
    inner: StepAssembly,
}
#[cfg(feature = "browser")]
fn js(result: Result<impl Serialize>) -> std::result::Result<String, JsValue> {
    result.and_then(|v| serde_json::to_string(&v).map_err(err)).map_err(|e| JsValue::from_str(&e))
}
#[cfg(feature = "browser")]
#[wasm_bindgen]
impl BrowserStepAssembly {
    pub fn step(text: &str, verification_json: &str) -> std::result::Result<Option<BrowserStepAssembly>, JsValue> {
        let work = || -> Result<Option<BrowserStepAssembly>> {
            let options: VerificationOptions = serde_json::from_str(verification_json).map_err(err)?;
            Ok(StepAssembly::if_multiple(text, options)?.map(|inner| Self { inner }))
        };
        work().map_err(|e| JsValue::from_str(&e))
    }
    pub fn parts(&self) -> std::result::Result<String, JsValue> {
        js(Ok(self.inner.parts()))
    }
    pub fn analyze_part(&self, index: usize) -> std::result::Result<String, JsValue> {
        js(self.inner.analyze_part(index))
    }
    pub fn preview_part(&self, index: usize) -> std::result::Result<String, JsValue> {
        js(self.inner.preview_part(index))
    }
    pub fn export_part(&self, index: usize, options_json: &str) -> std::result::Result<String, JsValue> {
        let (options, features) = marking::parse_export_request(options_json).map_err(|e| JsValue::from_str(&e))?;
        self.inner.export_part(index, &options, &features).map_err(|e| JsValue::from_str(&e))
    }
}
