//! Single-axis planar mitres for verified EA and UA stock.
use super::*;
use tube_profiles::HeaderFace;

pub(super) fn is_angle_mitre(a: &Analysis) -> bool {
    matches!(a.family.as_str(), "EA" | "UA") && a.mitres.is_some()
}

fn piece_ends(a: &Analysis) -> Result<[EndPlane; 2]> {
    let cuts = a.mitres.as_ref().ok_or("Missing verified angle mitres.")?;
    let f = a.coordinate_system.as_ref().ok_or("Missing audited DSTV piece frame.")?;
    let mut ends = [cuts.start, cuts.end].map(|end| {
        let slope = Vec3::new(0.0, end.dx_dy, end.dx_dz);
        EndPlane {
            x_at_zero_mm: f.x.x * (end.x(f.origin.y, f.origin.z) - f.origin.x),
            dx_dy: f.x.x * slope.dot(f.y),
            dx_dz: f.x.x * slope.dot(f.z),
        }
    });
    if f.x.x < 0.0 {
        ends.swap(0, 1);
    }
    Ok(ends)
}

pub(super) fn angles(a: &Analysis) -> Result<[f64; 4]> {
    let [start, end] = piece_ends(a)?;
    // Positive Q on V is piece Y (front view); positive Q on U is
    // piece Z (bottom view). Both use the same piece X.
    Ok([-start.dx_dy, -end.dx_dy, -start.dx_dz, -end.dx_dz].map(|slope| slope.atan().to_degrees()))
}

fn contours(ends: [EndPlane; 2], height: f64, width: f64, wall: f64) -> [HeaderFace; 2] {
    // V references the internal surface of the long leg. U references
    // the external surface of the short leg. These are the audited angle
    // face guides in coordinate_mapping::standard, expressed in piece axes.
    [('v', height, [0.0, wall], [1.0, 0.0], [0.0, -wall]), ('u', width, [0.0, 0.0], [0.0, 1.0], [wall, 0.0])].map(
        |(name, span, [y, z], [qy, qz], [dy, dz])| {
            let positions = |y, z| {
                [(0, 0.0), (1, 0.0), (1, span), (0, span), (0, 0.0)].map(|(end, q)| [ends[end].x(y + q * qy, z + q * qz), q])
            };
            HeaderFace { name, outside: positions(y, z), inside_x: positions(y + dy, z + dz).map(|p| p[0]) }
        },
    )
}

fn edge_bevels(faces: &[HeaderFace; 2], wall: f64) -> [[[f64; 2]; 5]; 2] {
    std::array::from_fn(|face| {
        let f = &faces[face];
        let bevel = |row: usize, direction: f64| {
            let angle = ((f.inside_x[row] - f.outside[row][0]) / wall * direction).atan().to_degrees();
            [angle, if angle < -0.005 { wall } else { 0.0 }]
        };
        [[0.0; 2], bevel(1, 1.0), [0.0; 2], bevel(3, -1.0), [0.0; 2]]
    })
}

pub(super) fn write(a: &Analysis, options: &ExportOptions) -> Result<String> {
    if !matches!(options.mode, Mode::Procam) {
        return Err("Angle mitres with explicit AK through-leg bevels require compatibility preview mode.".into());
    }
    let ends = piece_ends(a)?;
    let faces = contours(ends, a.height_mm, a.width_mm, a.wall_mm);
    let bevels = edge_bevels(&faces, a.wall_mm);
    let mut cut = a.clone();
    cut.ak_contours = faces
        .iter()
        .map(|face| angle_slots::Contour {
            face: face.name,
            points_mm: face.outside.iter().enumerate().map(|(i, &[_, q])| [face.long_x(i), q]).collect(),
            radii_mm: vec![0.0; 5],
        })
        .collect();
    let text = coordinate_mapping::write_with_edge_bevels(&cut, options, angles(a)?, &bevels)?;
    verify_output(a, &text, &faces, &bevels, ends)?;
    Ok(text)
}

fn verify_output(
    a: &Analysis,
    text: &str,
    faces: &[HeaderFace; 2],
    bevels: &[[[f64; 2]; 5]; 2],
    ends: [EndPlane; 2],
) -> Result<()> {
    let lines: Vec<_> = text.split("\r\n").collect();
    let field = |i: usize| -> Result<f64> {
        let v = lines.get(i).ok_or("Incomplete angle mitre header.")?.trim().parse::<f64>().map_err(err)?;
        if !v.is_finite() {
            return Err("Non-finite angle mitre header value.".into());
        }
        Ok(v)
    };
    if lines.get(9) != Some(&"  L") {
        return Err("Angle mitre must use DSTV profile code L.".into());
    }
    let (length, height, width, wall) = (field(10)?, field(11)?, field(12)?, field(13)?);
    for (actual, expected) in [
        (length, a.length_mm),
        (height, a.height_mm),
        (width, a.width_mm),
        (wall, a.wall_mm),
        (field(14)?, a.web_mm),
        (field(15)?, a.inner_radius_mm),
    ] {
        if (actual - expected).abs() > 0.0051 {
            return Err("Rounded angle mitre header changes a verified stock dimension.".into());
        }
    }
    for (i, end) in ends.iter().enumerate() {
        let dy = -field(18 + i)?.to_radians().tan();
        let dz = -field(20 + i)?.to_radians().tan();
        if (dy - end.dx_dy).abs() * height + (dz - end.dx_dz).abs() * width > mitre_geometry::TOL {
            return Err("Rounded ST skew angles change the verified angle end cut.".into());
        }
    }
    let start = lines.iter().position(|line| *line == "AK").ok_or("Missing angle AK contours.")?;
    tube_profiles::verify_header_faces(&lines, faces, bevels, start, length, wall)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rounded_angle(width: f64, at_start: bool, side: f64) -> Conversion {
        let family = if width == 150.0 { "EA" } else { "UA" };
        let vertices = open_profiles::vertices(family, width, 150.0, 5.0, 5.0).unwrap();
        let mut loop2 = open_profiles::rounded(&vertices, &[0.0, 0.0, 2.5, 5.0, 2.5, 0.0]).unwrap();
        if side < 0.0 {
            loop2 = loop2.reversed();
        }
        let mut ends =
            [EndPlane { x_at_zero_mm: 0.0, dx_dy: 0.0, dx_dz: 0.0 }, EndPlane { x_at_zero_mm: 1275.0, dx_dy: 0.0, dx_dz: 0.0 }];
        ends[usize::from(!at_start)].dx_dz = if at_start { 1.0 } else { -1.0 };
        let body = mitre_geometry::loft_outline(&loop2, ends, |p| (side * p.x, p.y)).unwrap();
        Conversion {
            body,
            name: "synthetic angle".into(),
            orientation: Orientation::default(),
            verification: VerificationOptions::default(),
            source_frame: None,
            sampling: Default::default(),
            sampled_splines: false,
        }
    }

    #[test]
    fn angle_mitre_preview_retains_a_five_mm_offset_on_both_ends() {
        for (width, at_start, side) in [(50.0, false, -1.0), (50.0, true, -1.0), (150.0, true, 1.0)] {
            let member = rounded_angle(width, at_start, side);
            let analysis = member.analyze().unwrap();
            assert_eq!(analysis.family, if width == 150.0 { "EA" } else { "UA" });
            let opts = ExportOptions {
                part_mark: "ANGLE_TEST".into(),
                grade: "TEST_ONLY".into(),
                quantity: 1,
                profile: analysis.suggested_profile.clone(),
                mode: Mode::Procam,
                orientation_confirmed: true,
            };
            let nc1 = member.export(&opts).unwrap();
            let rows: Vec<_> = nc1.lines().collect();
            let skew: Vec<_> = rows[18..22].iter().filter(|s| s.trim() != "0.000").map(|s| s.trim()).collect();
            assert!(matches!(skew.as_slice(), ["45.000"] | ["-45.000"]));
            let blocks: Vec<_> = rows.iter().enumerate().filter_map(|(i, row)| (*row == "AK").then_some(i)).collect();
            assert_eq!(blocks.len(), 2);
            let u = blocks[1];
            assert!(rows[u + 1].starts_with("  u"));
            let bevels: Vec<f64> = rows[u + 1..u + 6]
                .iter()
                .map(|r| r[35..44].trim().parse::<f64>().unwrap())
                .filter(|angle| angle.abs() > 0.0)
                .collect();
            assert_eq!(bevels.len(), 1);
            assert!((5.0 * bevels[0].to_radians().tan().abs() - 5.0).abs() < 1e-9);
            let strict = ExportOptions { mode: Mode::Strict, ..opts };
            assert!(member.export(&strict).unwrap_err().contains("compatibility preview"));
        }
    }
}
