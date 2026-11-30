//! DXF-only partitioning. Each retained solid uses the existing plate writer
//! and independently reconstructs its rounded NC1 on every export.
use super::{plate::*, *};

pub struct DxfBatch {
    parts: Vec<PlateConversion>,
    drawing_bounds: Vec<[f64; 4]>,
}
impl DxfBatch {
    pub fn from_dxf(text: &str, options: &DxfOptions) -> Result<Self> {
        let regions = super::plate_dxf::read_parts(text, options)?;
        let mut parts = Vec::new();
        let mut drawing_bounds = Vec::new();
        for (i, region) in regions.into_iter().enumerate() {
            let (min, max) = bounds(&region.outer)?;
            drawing_bounds.push([min.x, min.y, max.x, max.y]);
            // Localise each part to avoid layout offsets consuming the kernel's
            // precision budget. The original millimetre bounds remain explicit.
            let translate = |lp: Loop2| -> Result<Loop2> {
                Ok(Loop2 {
                    segs: lp
                        .segs
                        .into_iter()
                        .map(|s| match s {
                            Seg2::Line { a, b } => Ok(Seg2::Line { a: a - min, b: b - min }),
                            Seg2::Arc { center, radius, start, sweep } => {
                                Ok(Seg2::Arc { center: center - min, radius, start, sweep })
                            }
                            _ => Err("Unsupported batch boundary.".to_string()),
                        })
                        .collect::<Result<_>>()?,
                })
            };
            let local = Region2 {
                outer: translate(region.outer)?,
                holes: region.holes.into_iter().map(translate).collect::<Result<_>>()?,
            };
            parts.push(PlateConversion::from_region(&local, options.thickness_mm).map_err(|e| format!("Part {}: {e}", i + 1))?);
        }
        Ok(Self { parts, drawing_bounds })
    }
    pub fn part(&self, index: usize) -> Result<&PlateConversion> {
        self.parts.get(index).ok_or_else(|| "Invalid DXF part index.".into())
    }
    pub fn part_count(&self) -> usize {
        self.parts.len()
    }
    pub fn analyses(&self) -> Result<serde_json::Value> {
        self.parts
            .iter()
            .enumerate()
            .map(|(index, part)| {
                Ok(serde_json::json!({
                    "index": index, "name": format!("Part {:02}", index + 1),
                    "drawing_bounds_mm": self.drawing_bounds[index], "analysis": part.analyze()?
                }))
            })
            .collect::<Result<Vec<_>>>()
            .map(|v| serde_json::json!(v))
    }
}

#[cfg(feature = "browser")]
#[wasm_bindgen]
pub struct BrowserPlateBatch {
    inner: DxfBatch,
}
#[cfg(feature = "browser")]
#[wasm_bindgen]
impl BrowserPlateBatch {
    pub fn dxf(text: &str, options_json: &str) -> std::result::Result<Self, JsValue> {
        let options = serde_json::from_str(options_json).map_err(|e| JsValue::from_str(&e.to_string()))?;
        DxfBatch::from_dxf(text, &options).map(|inner| Self { inner }).map_err(|e| JsValue::from_str(&e))
    }
    pub fn parts(&self) -> std::result::Result<String, JsValue> {
        self.inner.analyses().and_then(|a| serde_json::to_string(&a).map_err(err)).map_err(|e| JsValue::from_str(&e))
    }
    pub fn analyze_part(&self, index: usize) -> std::result::Result<String, JsValue> {
        self.inner
            .part(index)
            .and_then(|p| p.analyze())
            .and_then(|a| serde_json::to_string(&a).map_err(err))
            .map_err(|e| JsValue::from_str(&e))
    }
    pub fn preview_part(&self, index: usize) -> std::result::Result<String, JsValue> {
        self.inner
            .part(index)
            .and_then(|p| p.preview())
            .and_then(|a| serde_json::to_string(&a).map_err(err))
            .map_err(|e| JsValue::from_str(&e))
    }
    pub fn export_part(&self, index: usize, options_json: &str) -> std::result::Result<String, JsValue> {
        let (options, features) = marking::parse_export_request(options_json).map_err(|e| JsValue::from_str(&e))?;
        self.inner.part(index).and_then(|p| p.export_with_features(&options, &features)).map_err(|e| JsValue::from_str(&e))
    }
}
