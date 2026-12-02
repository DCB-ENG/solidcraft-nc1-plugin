//! Separate restricted writer port. The protected Python writer is unchanged.
//! DSTV 7th edition (July 1998), plus explicitly separate local ProCAM conventions.
use super::*;

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    Strict,
    Procam,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ExportOptions {
    pub part_mark: String,
    pub grade: String,
    pub quantity: u32,
    pub profile: String,
    pub mode: Mode,
    /// User confirms the preview axes/face labels before any machine file is offered.
    pub orientation_confirmed: bool,
}
fn text(s: &str, label: &str) -> Result<()> {
    if s.trim().is_empty() || s.len() > 80 || !s.bytes().all(|b| (32..=126).contains(&b)) {
        return Err(format!("{label} must contain 1–80 printable ASCII characters."));
    }
    Ok(())
}
fn link(family: &str, face: char) -> char {
    if family == "I" {
        return if face == 'v' { 'u' } else { 's' };
    }
    if family == "PFC" {
        return match face {
            'v' => 'u',
            'o' | 'u' => 'o',
            _ => 'v',
        };
    }
    if matches!(family, "EA" | "UA") {
        return if face == 'v' { 'u' } else { 'o' };
    }
    match face {
        'h' => 'v',
        'u' => 'o',
        'v' => 'u',
        _ => 'h',
    }
}
fn clean(x: f64) -> f64 {
    if x.abs() < 0.0005 { 0.0 } else { x }
}
fn row(family: &str, face: char, x: f64, y: f64, first: bool) -> String {
    arc_row(family, face, x, y, first, 0.0)
}
fn arc_row(family: &str, face: char, x: f64, y: f64, first: bool, radius: f64) -> String {
    prepared_arc_row(family, face, x, y, first, radius, [0.0; 2])
}

fn prepared_arc_row(family: &str, face: char, x: f64, y: f64, first: bool, radius: f64, [angle, level]: [f64; 2]) -> String {
    let prefix = if first { format!("  {face} ") } else { "    ".into() };
    let suffix = if first { link(family, face) } else { ' ' };
    format!(
        "{prefix}{:9.2}{suffix} {:9.2} {:9.2} {:9.2} {:9.2}      0.00      0.00",
        clean(x),
        clean(y),
        clean(radius),
        clean(angle),
        level
    )
}
pub(super) fn write(a: &Analysis, o: &ExportOptions) -> Result<String> {
    if angle_mitres::is_angle_mitre(a) {
        return Err("Use the verified angle mitre preview for this member.".into());
    }
    write_with_angles(a, o, a.mitres.as_ref().map_or([0.0; 4], |m| m.angles_deg), None)
}

pub(super) fn write_with_angles(
    a: &Analysis,
    o: &ExportOptions,
    cuts: [f64; 4],
    edge_bevels: Option<&[[[f64; 2]; 5]]>,
) -> Result<String> {
    if a.tube_end_profiles.is_some() && !matches!(o.mode, Mode::Procam) {
        return Err("These RHS/SHS junction cuts require the confirmed ProCAM four-face contract. Strict M output cannot discard the non-V external cuts.".into());
    }
    if !o.orientation_confirmed {
        return Err("Confirm the member origin, direction and working faces in the preview before downloading NC1.".into());
    }
    text(&o.part_mark, "Part mark")?;
    text(&o.grade, "Steel grade")?;
    text(&o.profile, "Section designation")?;
    let designation = o.profile.to_ascii_uppercase();
    let named_i = a.family == "I" && super::i_profiles::check_designation(a, &designation)?;
    if !named_i {
        let dimensions = designation
            .strip_prefix(&a.family)
            .or_else(|| if a.family == "UA" { designation.strip_prefix("EA") } else { None })
            .ok_or("Section designation must use the detected profile family (EA is also allowed for an unequal angle).")?;
        let values: Vec<f64> = dimensions
            .split(['X', '*'])
            .map(|s| s.parse::<f64>().map_err(|_| "Use FAMILYheightxwidthxthickness, with an extra web thickness for PFC or I."))
            .collect::<std::result::Result<_, _>>()?;
        let expected = if matches!(a.family.as_str(), "PFC" | "I") {
            vec![a.height_mm, a.width_mm, a.wall_mm, a.web_mm]
        } else {
            vec![a.height_mm, a.width_mm, a.wall_mm]
        };
        if values.len() != expected.len()
            || values.iter().zip(expected).any(|(given, measured)| !given.is_finite() || (given - measured).abs() > 0.002)
        {
            return Err("The section designation must match the dimensions measured from this solid. Catalogue/nominal-size overrides are not supported yet.".into());
        }
    }
    if !o.part_mark.bytes().all(|b| b.is_ascii_alphanumeric() || b"_-".contains(&b)) {
        return Err("Part mark may contain letters, digits, underscore and hyphen only.".into());
    }
    if !(1..=9999).contains(&o.quantity) {
        return Err("Quantity must be 1–9999.".into());
    }
    let strict = matches!(o.mode, Mode::Strict);
    let mut lines = vec![
        "ST".to_string(),
        format!("** {}.nc1", o.part_mark),
        "  ".into(),
        "  ".into(),
        if strict { "  ".into() } else { format!("  {}", o.part_mark) },
        format!("  {}", o.part_mark),
        format!("  {}", o.grade),
        format!("  {}", o.quantity),
        format!("  {}", o.profile),
        if a.family == "I" {
            "  I".into()
        } else if a.family == "PFC" {
            "  U".into()
        } else if matches!(a.family.as_str(), "EA" | "UA") {
            "  L".into()
        } else {
            "  M".into()
        },
    ];
    for (i, value) in [
        a.length_mm,
        a.height_mm,
        a.width_mm,
        a.wall_mm,
        a.web_mm,
        if matches!(a.family.as_str(), "RHS" | "SHS") { a.outer_radius_mm } else { a.inner_radius_mm },
        a.kg_per_m,
        0.0,
        cuts[0],
        cuts[1],
        cuts[2],
        cuts[3],
    ]
    .into_iter()
    .enumerate()
    {
        if !value.is_finite()
            || (i < 8 && value < 0.0)
            || (i >= 8 && value.abs() > mitre_geometry::MAX_ANGLE_DEG + 1e-8)
            || value > 100_000.0
        {
            return Err("A header dimension is outside the supported numeric range.".into());
        }
        let value = if i >= 8 { clean(value) } else { value };
        lines.push(if i < 6 { format!("{value:11.2}") } else { format!("{value:11.3}") });
    }
    let radius = format!("**DSTV-NC-VERSION-8-AUSSENRADIUS={:.2}", a.outer_radius_mm);
    if !strict && a.outer_radius_mm > 0.0005 {
        lines.push(radius.clone());
    }
    lines.extend(std::iter::repeat_n(if strict { "  ".into() } else { String::new() }, 4));
    if strict && a.outer_radius_mm > 0.0005 {
        lines.push(radius);
    }
    if let Some(info) = &a.mitres {
        VerificationOptions::new(info.comparison_mm)?;
        if info.comparison_mm != mitre_geometry::TOL {
            lines.push(format!("**MITRE-COMPARISON-TOLERANCE-MM={}", info.comparison_mm));
        }
        if let Some(root) = &info.root_trim {
            lines.push(format!("**I-ROOT-TRIM-ALLOWANCE-MM={}", root.allowance_mm));
        }
    }
    if a.tube_end_profiles.is_some() {
        lines.push("**TUBE-EXTERIOR-PROFILE-TOLERANCE-MM=0.250".into());
        lines.push("**END-WALL-BEVEL-ANGLES-NOT-ENCODED".into());
    }
    let faces: Vec<(char, f64)> = if a.mitres.is_some() && a.family == "I" {
        vec![]
    } else if matches!(a.family.as_str(), "PFC" | "I") {
        vec![('v', a.height_mm), ('o', a.width_mm), ('u', a.width_mm)]
    } else if matches!(a.family.as_str(), "EA" | "UA") {
        vec![('v', a.height_mm), ('u', a.width_mm)]
    } else if strict {
        vec![('v', a.height_mm)]
    } else {
        vec![('h', a.height_mm), ('u', a.width_mm), ('v', a.height_mm), ('o', a.width_mm)]
    };
    for (face_index, (face, width)) in faces.into_iter().enumerate() {
        lines.push("AK".into());
        if let Some(c) = a.ak_contours.iter().find(|c| c.face == face) {
            let mut p = c.points_mm.clone();
            let mut r = c.radii_mm.clone();
            let n = p.len() - 1;
            let area: f64 = p.windows(2).map(|w| w[0][0] * w[1][1] - w[1][0] * w[0][1]).sum();
            if strict && area < 0.0 {
                p = std::iter::once(p[0]).chain(p[1..n].iter().rev().copied()).chain(std::iter::once(p[0])).collect();
                r = (0..n).map(|i| -r[(n - 1 - i) % n]).chain(std::iter::once(0.0)).collect();
            }
            for (i, p) in p.iter().enumerate() {
                let prep = match edge_bevels {
                    None => [0.0; 2],
                    Some(bevels) => *bevels.get(face_index).and_then(|rows| rows.get(i)).ok_or("Missing AK edge preparation.")?,
                };
                lines.push(prepared_arc_row(&a.family, face, p[0], p[1], i == 0, r[i], prep));
            }
            continue;
        }
        for (i, (x, y)) in
            [(0.0, 0.0), (a.length_mm, 0.0), (a.length_mm, width), (0.0, width), (0.0, 0.0)].into_iter().enumerate()
        {
            lines.push(row(&a.family, face, x, y, i == 0));
        }
    }
    if !a.holes.is_empty() {
        lines.push("BO".into());
        let mut holes: Vec<_> = a.holes.iter().collect();
        let rank = |c| {
            if matches!(a.family.as_str(), "PFC" | "I") {
                match c {
                    'v' => 0,
                    'o' => 1,
                    'u' => 2,
                    _ => 3,
                }
            } else if matches!(a.family.as_str(), "EA" | "UA") {
                if c == 'v' { 0 } else { 1 }
            } else {
                match c {
                    'h' => 0,
                    'u' => 1,
                    'v' => 2,
                    _ => 3,
                }
            }
        };
        holes.sort_by(|a, b| rank(a.face).cmp(&rank(b.face)).then(a.x_mm.total_cmp(&b.x_mm)).then(a.y_mm.total_cmp(&b.y_mm)));
        for h in holes {
            lines.push(format!(
                "  {} {:9.2}{} {:9.2} {:9.2}",
                h.face,
                clean(h.x_mm),
                if strict || a.family == "I" { link(&a.family, h.face) } else { ' ' },
                clean(h.y_mm),
                clean(h.diameter_mm)
            ));
        }
    }
    lines.push("EN".into());
    Ok(lines.join("\r\n"))
}
