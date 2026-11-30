//! Display-only STEP preview, before recognition, stock reconstruction or NC1.
//! This function cannot create a conversion or approve any geometry.
use super::*;

pub fn preview_step(text: &str) -> Result<serde_json::Value> {
    if text.len() > 10 * 1024 * 1024 {
        return Err("STEP preview is limited to 10 MiB.".into());
    }
    let imported = kernel::step_import(text).map_err(err)?;
    if imported.bodies.is_empty() || imported.bodies.len() > 16 {
        return Err("STEP preview supports 1–16 occurrences; nothing was omitted.".into());
    }
    let mut combined = solidcraft_geom::Mesh::default();
    for item in &imported.bodies {
        if item.body.face_count() > 512 || item.body.edge_count() > 2048 || item.body.size() > 10_000.0 {
            return Err("A STEP preview member exceeds the display geometry budget; nothing was omitted.".into());
        }
        let mesh = item.body.tessellate(0.15).map_err(err)?;
        if combined.positions.len() + mesh.positions.len() > 250_000 || combined.triangles.len() + mesh.triangles.len() > 500_000
        {
            return Err("STEP preview exceeds the total mesh budget; nothing was omitted.".into());
        }
        if mesh.positions.iter().any(|p| !p.is_finite())
            || mesh.triangles.iter().flatten().any(|i| *i as usize >= mesh.positions.len())
        {
            return Err("Invalid STEP display mesh.".into());
        }
        let offset = combined.positions.len() as u32;
        combined.positions.extend(mesh.positions);
        combined.triangles.extend(mesh.triangles.into_iter().map(|t| t.map(|i| i + offset)));
    }
    if combined.triangles.is_empty() {
        return Err("No STEP faces could be previewed.".into());
    }
    Ok(serde_json::json!({
        "geometry_verified":false,"member_count":imported.bodies.len(),"warnings":imported.warnings,
        "mesh":{"bounds":combined.bounds(),"positions":combined.positions,"triangles":combined.triangles}
    }))
}
#[cfg(feature = "browser")]
#[wasm_bindgen]
pub fn browser_step_preview(text: &str) -> std::result::Result<String, JsValue> {
    preview_step(text).and_then(|v| serde_json::to_string(&v).map_err(err)).map_err(|e| JsValue::from_str(&e))
}
#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
    use super::*;
    #[test]
    fn step_preview_includes_all_occurrences_without_geometry_approval() {
        let source = assembly::sample(true).unwrap();
        let preview = preview_step(&source).unwrap();
        assert_eq!(preview["geometry_verified"], false);
        assert_eq!(preview["member_count"], 4);
        assert!(preview["mesh"]["positions"].as_array().unwrap().len() > 30);
        assert!(preview.get("analysis").is_none());
        assert!(assembly::StepAssembly::from_step(&source, VerificationOptions::default()).unwrap().analyze_part(3).is_err());
    }
    #[test]
    fn step_preview_refuses_missing_or_oversized_sources() {
        assert!(preview_step("not STEP").is_err());
        assert!(preview_step(&" ".repeat(10 * 1024 * 1024 + 1)).is_err());
        let source = sample_step(false).unwrap();
        let preview = preview_step(&source).unwrap();
        assert_eq!(preview["member_count"], 1);
        assert_eq!(preview["geometry_verified"], false);
    }
}
