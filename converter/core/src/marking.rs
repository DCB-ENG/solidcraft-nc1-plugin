//! Operator-authored SI/PU annotations, separately checked against current faces.
use super::*;
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Marking {
    Text { face: char, x_mm: f64, q_mm: f64, angle_deg: f64, height_mm: u32, reserved_width_mm: f64, text: String },
    Powder { face: char, points_mm: Vec<[f64; 2]>, radii_mm: Vec<f64>, stroke_mm: f64 },
}
#[derive(Clone, Debug, Default)]
pub struct ExportFeatures {
    pub markings: Vec<Marking>,
    pub shaped_holes: bool,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Request {
    part_mark: String,
    grade: String,
    quantity: u32,
    profile: String,
    mode: Mode,
    orientation_confirmed: bool,
    #[serde(default)]
    markings: Vec<Marking>,
    #[serde(default)]
    shaped_holes: bool,
}
pub fn parse_export_request(text: &str) -> Result<(ExportOptions, ExportFeatures)> {
    let r: Request = serde_json::from_str(text).map_err(err)?;
    Ok((
        ExportOptions {
            part_mark: r.part_mark,
            grade: r.grade,
            quantity: r.quantity,
            profile: r.profile,
            mode: r.mode,
            orientation_confirmed: r.orientation_confirmed,
        },
        ExportFeatures { markings: r.markings, shaped_holes: r.shaped_holes },
    ))
}
fn face(mark: &Marking) -> char {
    match mark {
        Marking::Text { face, .. } | Marking::Powder { face, .. } => *face,
    }
}
fn inside(region: &Region2, lp: &Loop2, clearance: f64) -> Result<()> {
    if !lp.is_closed(1e-8) || lp.segs.len() > 128 {
        return Err("Marking requires a bounded closed contour.".into());
    }
    // Validate exact intersections, repeated points and loop topology first.
    plate::classify_section(vec![lp.clone()])?;
    for s in &lp.segs {
        if !region.outer.contains(s.start()) || region.holes.iter().any(|h| h.contains(s.start())) {
            return Err("Marking falls outside material or over a cut.".into());
        }
        for edge in region.outer.segs.iter().chain(region.holes.iter().flat_map(|h| &h.segs)) {
            if plate::separation(*s, *edge) < clearance {
                return Err("Marking touches a cut, edge, root or corner clearance.".into());
            }
        }
    }
    if region.holes.iter().any(|h| lp.contains(h.segs[0].start())) {
        return Err("Text/marking envelope encloses an opening.".into());
    }
    Ok(())
}
fn validated(mark: &Marking, body: &kernel::Body, guides: &[FaceGuide]) -> Result<Vec<String>> {
    let g = guides.iter().find(|g| g.face == face(mark) && g.machining).ok_or("Marking face is unavailable for this member")?;
    let p = face_geometry::plane(g)?;
    let region = face_geometry::region(body, &p)?;
    match mark {
        Marking::Text { face, x_mm, q_mm, angle_deg, height_mm, reserved_width_mm, text } => {
            if [*x_mm, *q_mm, *angle_deg, *reserved_width_mm].iter().any(|v| !v.is_finite())
                || !(-180.0..=180.0).contains(angle_deg)
                || !(1..=99).contains(height_mm)
                || !(0.1..=1000.0).contains(reserved_width_mm)
                || text.trim().is_empty()
                || text.len() > 40
                || !text.bytes().all(|c| (32..=126).contains(&c))
            {
                return Err("SI needs 1–40 printable ASCII characters, integer height 1–99 mm, a finite angle and explicit reserved width.".into());
            }
            let angle = angle_deg.to_radians();
            let u = Vec2::new(angle.cos(), angle.sin()) * *reserved_width_mm;
            let v = Vec2::new(-angle.sin(), angle.cos()) * f64::from(*height_mm);
            let o = Vec2::new(*x_mm, *q_mm);
            inside(&region, &Loop2::polygon(&[o, o + u, o + u + v, o + v]), 0.05 + body.size() * 1e-6)?;
            // SI text's actual font/advance is a machine setting. The operator
            // supplies a reserved width; no guessed font metric becomes geometry.
            let row = format!("  {face} {:9.3}u {:9.3} {:7.2} {:3}r{}", x_mm, q_mm, angle_deg, height_mm, text);
            if row.len() > 80 || row.len() != 37 + text.len() {
                return Err("SI exceeds its fixed columns.".into());
            }
            let value = |a, b| row.get(a..b).ok_or("Truncated SI")?.trim().parse::<f64>().map_err(err);
            let o = Vec2::new(value(4, 13)?, value(15, 24)?);
            let angle = value(25, 32)?.to_radians();
            let u = Vec2::new(angle.cos(), angle.sin()) * *reserved_width_mm;
            let v = Vec2::new(-angle.sin(), angle.cos()) * f64::from(*height_mm);
            inside(&region, &Loop2::polygon(&[o, o + u, o + u + v, o + v]), 0.05 + body.size() * 1e-6)?;
            Ok(vec!["SI".into(), row])
        }
        Marking::Powder { face, points_mm, radii_mm, stroke_mm } => {
            if points_mm.len() != radii_mm.len()
                || points_mm.len() > 129
                || !stroke_mm.is_finite()
                || !(0.1..=10.0).contains(stroke_mm)
                || radii_mm.last() != Some(&0.0)
            {
                return Err("PU needs a closed point/radius list and stroke reserve 0.1–10 mm.".into());
            }
            let rows = points_mm.iter().zip(radii_mm).map(|(p, r)| (Vec2::new(p[0], p[1]), *r)).collect::<Vec<_>>();
            if rows.iter().any(|(p, r)| !p.is_finite() || !r.is_finite()) {
                return Err("PU coordinates and radii must be finite.".into());
            }
            let lp = section_cuts::loop_from_rows(&rows)?;
            inside(&region, &lp, stroke_mm / 2.0 + 0.01 + body.size() * 1e-6)?;
            let lp = lp.ccw().reversed();
            let mut result = vec!["PU".into()];
            let mut rounded = Vec::new();
            for (i, s) in lp.segs.iter().enumerate() {
                let c = s.start();
                let r = match s {
                    Seg2::Arc { radius, sweep, .. } => radius * sweep.signum(),
                    _ => 0.0,
                };
                let prefix = if i == 0 { format!("  {face} ") } else { "    ".into() };
                let row = format!("{prefix}{:9.4}{} {:9.4} {:9.4}", c.x, if i == 0 { 'u' } else { ' ' }, c.y, r);
                if row.len() != 34 {
                    return Err("PU exceeds fixed coordinate fields.".into());
                }
                let value = |a, b| row.get(a..b).ok_or("Truncated PU")?.trim().parse::<f64>().map_err(err);
                rounded.push((Vec2::new(value(4, 13)?, value(15, 24)?), value(25, 34)?));
                result.push(row);
            }
            let first = rounded.first().ok_or("Empty PU")?.0;
            rounded.push((first, 0.0));
            result.push(format!("    {:9.4}  {:9.4} {:9.4}", first.x, first.y, 0.0));
            inside(&region, &section_cuts::loop_from_rows(&rounded)?, stroke_mm / 2.0 + 0.01 + body.size() * 1e-6)?;
            Ok(result)
        }
    }
}
pub(crate) fn append(text: String, body: &kernel::Body, guides: &[FaceGuide], marks: &[Marking]) -> Result<String> {
    if marks.is_empty() {
        return Ok(text);
    }
    if marks.len() > 8 {
        return Err("At most eight explicit SI/PU markings are supported.".into());
    }
    let mut rows = Vec::new();
    for m in marks {
        rows.extend(validated(m, body, guides)?);
    }
    let prefix = text.strip_suffix("\r\nEN").ok_or("Marking requires a verified NC1 ending")?;
    Ok(format!("{prefix}\r\n{}\r\nEN", rows.join("\r\n")))
}
