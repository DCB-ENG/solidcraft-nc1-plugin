//! Strict text DXF cutting reader. The pinned display reader loses layers,
//! defaults unknown units and ignores entities, so it cannot certify machining.
use super::{plate::*, *};
use std::f64::consts::TAU;
type Pairs = Vec<(i32, String)>;
fn one(e: &[(i32, String)], code: i32) -> Result<Option<&str>> {
    let v = e.iter().filter(|p| p.0 == code).map(|p| p.1.as_str()).collect::<Vec<_>>();
    if v.len() > 1 {
        return Err(format!("Duplicate DXF group {code}."));
    }
    Ok(v.first().copied())
}
fn num(e: &[(i32, String)], code: i32, default: Option<f64>) -> Result<f64> {
    let v = one(e, code)?
        .map(|v| v.parse::<f64>().map_err(err))
        .transpose()?
        .or(default)
        .ok_or_else(|| format!("Missing DXF group {code}."))?;
    if !v.is_finite() {
        return Err("Nonfinite DXF number.".into());
    }
    Ok(v)
}
fn pt(e: &[(i32, String)], x: i32, y: i32, k: f64) -> Result<Vec2> {
    Ok(Vec2::new(num(e, x, None)? * k, num(e, y, None)? * k))
}
pub(super) fn read(text: &str, o: &DxfOptions) -> Result<Region2> {
    classify(read_loops(text, o)?)
}
pub(super) fn read_parts(text: &str, o: &DxfOptions) -> Result<Vec<Region2>> {
    classify_parts(read_loops(text, o)?)
}
fn read_loops(text: &str, o: &DxfOptions) -> Result<Vec<Loop2>> {
    if text.len() > 2 * 1024 * 1024 {
        return Err("Plate DXF text limit is 2 MiB.".into());
    }
    if text.starts_with("AutoCAD Binary DXF") {
        return Err("Binary plate DXF is unsupported; use text DXF.".into());
    }
    // Text values may contain Unicode (for example Ø in an unselected TEXT
    // annotation). Numeric groups and all selected entities still pass the
    // strict parser below; accepting text never makes annotations machining.
    let layers = o.layers()?;
    if !o.thickness_mm.is_finite() || !(0.1..=200.0).contains(&o.thickness_mm) {
        return Err("Choose a cutting layer and explicit positive plate thickness (0.1–200 mm).".into());
    }
    let (k, unit) = match o.units.as_str() {
        "mm" => (1.0, 4),
        "inch" => (25.4, 1),
        _ => return Err("Confirm DXF units explicitly: mm or inch.".into()),
    };
    let lines = text.lines().collect::<Vec<_>>();
    if lines.len() % 2 != 0 {
        return Err("Malformed DXF group/value pair.".into());
    }
    let p: Pairs = lines
        .chunks_exact(2)
        .map(|l| Ok((l[0].trim().parse::<i32>().map_err(err)?, l[1].trim().to_string())))
        .collect::<Result<_>>()?;
    let mut section = None;
    let mut entities = Vec::new();
    let mut units = None;
    let mut i = 0;
    let mut seen = false;
    let mut eof = false;
    while i < p.len() {
        let (code, value) = &p[i];
        if *code == 0 && value == "SECTION" {
            if section.is_some() || p.get(i + 1).is_none_or(|p| p.0 != 2) {
                return Err("Malformed DXF section.".into());
            }
            section = Some(p[i + 1].1.clone());
            i += 2;
            continue;
        }
        if *code == 0 && value == "ENDSEC" {
            if section.take().is_none() {
                return Err("Unexpected DXF ENDSEC.".into());
            }
            i += 1;
            continue;
        }
        if *code == 0 && value == "EOF" {
            if section.is_some() || i + 1 != p.len() {
                return Err("Malformed DXF EOF.".into());
            }
            eof = true;
            i += 1;
            continue;
        }
        if section.as_deref() == Some("HEADER") && *code == 9 && value == "$INSUNITS" {
            if units.is_some() {
                return Err("Duplicate DXF units.".into());
            }
            let next = p.get(i + 1).ok_or("Missing DXF units")?;
            if next.0 != 70 {
                return Err("Malformed DXF units.".into());
            }
            units = Some(next.1.parse::<i32>().map_err(err)?);
        }
        if section.as_deref() == Some("ENTITIES") {
            if !seen {
                seen = true;
            }
            if *code != 0 {
                return Err("Malformed DXF entity.".into());
            }
            let start = i;
            i += 1;
            while i < p.len() && p[i].0 != 0 {
                i += 1;
            }
            entities.push((value.clone(), p[start + 1..i].to_vec()));
            continue;
        }
        i += 1;
    }
    if !eof || !seen || section.is_some() {
        return Err("Incomplete DXF; ENTITIES/ENDSEC/EOF required.".into());
    }
    if units.is_some_and(|u| u != 0 && u != unit) {
        return Err("Confirmed units disagree with DXF $INSUNITS (or unsupported units).".into());
    }
    let mut segs = Vec::new();
    let mut count = 0;
    let mut layer_counts = vec![0_usize; layers.len()];
    for (kind, e) in entities {
        let layer = one(&e, 8)?.unwrap_or("0");
        let Some(selected) = layers.iter().position(|s| *s == layer) else {
            continue;
        };
        layer_counts[selected] += 1;
        count += 1;
        if count > 256 {
            return Err("Plate DXF exceeds 256 selected entities.".into());
        }
        let geometry_codes: &[i32] = match kind.as_str() {
            "LINE" => &[10, 20, 30, 11, 21, 31, 39, 210, 220, 230],
            "ARC" => &[10, 20, 30, 40, 50, 51, 39, 210, 220, 230],
            "CIRCLE" => &[10, 20, 30, 40, 39, 210, 220, 230],
            "LWPOLYLINE" => &[90, 70, 43, 38, 39, 10, 20, 40, 41, 42, 91, 210, 220, 230],
            _ => &[],
        };
        for (code, _) in &e {
            if ![5, 6, 8, 62, 67, 100, 330, 370, 420].contains(code) && !geometry_codes.contains(code) {
                return Err(format!("Unsupported DXF group {code} on selected cutting entity {kind}."));
            }
        }
        if num(&e, 67, Some(0.0))? != 0.0 {
            return Err("Paper-space cutting geometry is unsupported.".into());
        }
        for code in [30, 31, 38, 39, 210, 220] {
            if num(&e, code, Some(0.0))?.abs() > 1e-10 {
                return Err("Nonplanar/elevated DXF or nondefault OCS is unsupported.".into());
            }
        }
        if num(&e, 230, Some(1.0))? != 1.0 {
            return Err("Nondefault DXF extrusion direction is unsupported.".into());
        }
        match kind.as_str() {
            "LINE" => segs.push(Seg2::Line { a: pt(&e, 10, 20, k)?, b: pt(&e, 11, 21, k)? }),
            "CIRCLE" => {
                let c = pt(&e, 10, 20, k)?;
                let r = num(&e, 40, None)? * k;
                if r <= 0.0 {
                    return Err("Invalid DXF circle radius.".into());
                }
                segs.extend(Loop2::circle(c, r).segs);
            }
            "ARC" => {
                let center = pt(&e, 10, 20, k)?;
                let radius = num(&e, 40, None)? * k;
                let start = num(&e, 50, None)?.to_radians();
                let end = num(&e, 51, None)?.to_radians();
                let sweep = (end - start).rem_euclid(TAU);
                segs.extend(split(Seg2::Arc { center, radius, start, sweep })?);
            }
            "LWPOLYLINE" => {
                if e.iter().filter(|p| [40, 41, 43].contains(&p.0)).any(|p| p.1.parse::<f64>().map_or(true, |v| v != 0.0)) {
                    return Err("Wide cutting polylines are ambiguous.".into());
                }
                if ![1.0, 129.0].contains(&num(&e, 70, Some(0.0))?) {
                    return Err("Cutting LWPOLYLINE must be explicitly closed and 2D.".into());
                }
                let mut verts: Vec<(Vec2, f64)> = Vec::new();
                if let Some(first) = e.iter().position(|p| p.0 == 10) {
                    if e[..first].iter().any(|p| [20, 42].contains(&p.0)) {
                        return Err("Orphan DXF polyline coordinate/bulge before first vertex.".into());
                    }
                }
                let mut cursor = 0;
                while cursor < e.len() {
                    if e[cursor].0 != 10 {
                        cursor += 1;
                        continue;
                    }
                    let start = cursor;
                    cursor += 1;
                    while cursor < e.len() && e[cursor].0 != 10 {
                        cursor += 1;
                    }
                    let v = &e[start..cursor];
                    for code in [40, 41] {
                        if num(v, code, Some(0.0))? != 0.0 {
                            return Err("Wide cutting polylines are ambiguous.".into());
                        }
                    }
                    verts.push((pt(v, 10, 20, k)?, num(v, 42, Some(0.0))?));
                }
                if verts.len() < 2 || num(&e, 90, None)? != verts.len() as f64 {
                    return Err("DXF polyline vertex count mismatch.".into());
                }
                if e.iter().filter(|p| p.0 == 20).count() != verts.len() || e.iter().filter(|p| p.0 == 42).count() > verts.len() {
                    return Err("Orphan DXF polyline coordinate/bulge.".into());
                }
                for i in 0..verts.len() {
                    let (a, bg) = verts[i];
                    let b = verts[(i + 1) % verts.len()].0;
                    if bg == 0.0 {
                        segs.push(Seg2::Line { a, b });
                    } else {
                        let chord = b - a;
                        if chord.len() < 1e-7 {
                            return Err("Degenerate bulged polyline.".into());
                        }
                        let sweep = 4.0 * bg.atan();
                        if sweep.abs() > TAU - 1e-8 {
                            return Err("Degenerate bulge.".into());
                        }
                        let center = (a + b) / 2.0 + chord.perp() * ((1.0 - bg * bg) / (4.0 * bg));
                        let delta = a - center;
                        segs.extend(split(Seg2::Arc { center, radius: delta.len(), start: delta.y.atan2(delta.x), sweep })?);
                    }
                }
            }
            _ => {
                return Err(format!(
                    "Unsupported cutting entity {kind} on layer {layer}; no geometry discarded. Use LINE/ARC/CIRCLE/closed LWPOLYLINE."
                ));
            }
        }
    }
    if let Some(i) = layer_counts.iter().position(|n| *n == 0) {
        return Err(format!("No cutting entities on selected layer {}. Every selected layer must exist.", layers[i]));
    }
    chain(segs)
}
