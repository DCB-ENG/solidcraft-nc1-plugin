//! DSTV 7th edition, pp. 7-8,10,13. The frozen Fusion writer/recognizer
//! coordinates remain a compatibility oracle; this is a separately tested map
//! from that verified geometry into the standard's right-handed piece frame.
use super::*;

#[derive(Clone, Debug, Serialize)]
pub struct PieceFrame {
    pub convention: &'static str,
    pub origin: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

pub(crate) fn ccw(c: &mut angle_slots::Contour) -> Result<()> {
    if c.points_mm.len() < 4 || c.points_mm.len() != c.radii_mm.len() || c.points_mm.first() != c.points_mm.last() {
        return Err("Invalid mapped external contour.".into());
    }
    let area: f64 = c.points_mm.windows(2).map(|p| p[0][0] * p[1][1] - p[1][0] * p[0][1]).sum();
    if area < 0.0 {
        let n = c.points_mm.len() - 1;
        c.points_mm = std::iter::once(c.points_mm[0])
            .chain(c.points_mm[1..n].iter().rev().copied())
            .chain(std::iter::once(c.points_mm[0]))
            .collect();
        c.radii_mm = (0..n).map(|i| -c.radii_mm[n - 1 - i]).chain(std::iter::once(0.0)).collect();
    }
    Ok(())
}

pub(crate) fn standard(mut a: Analysis) -> Result<Analysis> {
    let v = a.working_faces.iter().find(|g| g.face == 'v').ok_or("Missing V frame")?.clone();
    let u = a.working_faces.iter().find(|g| g.face == 'u').ok_or("Missing U frame")?.clone();
    let x0 = v.origin.x;
    let l = a.length_mm;
    let tube = matches!(a.family.as_str(), "RHS" | "SHS");
    let angle = matches!(a.family.as_str(), "EA" | "UA");
    let channel = a.family == "PFC";
    let sy = if v.view == 'h' { 1.0 } else { -1.0 };
    let sz = if u.view == 'o' { 1.0 } else { -1.0 };
    let reverse_x = if channel {
        sy > 0.0
    } else if angle {
        sy * sz > 0.0
    } else {
        false
    };
    let frame = if tube || a.family == "I" {
        let yh = if tube { v.origin.y + a.width_mm } else { u.origin.y };
        PieceFrame { convention: "dstv_7", origin: Vec3::new(x0, yh, v.origin.z), x: Vec3::X, y: Vec3::Z, z: -Vec3::Y }
    } else if channel || angle {
        let heel_y = v.origin.y - sy * a.web_mm;
        let heel_z = if angle { u.origin.z - sz * a.wall_mm } else { v.origin.z };
        PieceFrame {
            convention: "dstv_7",
            origin: Vec3::new(if reverse_x { x0 + l } else { x0 }, heel_y, heel_z),
            x: Vec3::X * if reverse_x { -1.0 } else { 1.0 },
            y: Vec3::Z * if angle { sz } else { 1.0 },
            z: Vec3::Y * sy,
        }
    } else {
        return Err("No audited DSTV coordinate mapping for this profile family.".into());
    };
    if frame.x.cross(frame.y).dot(frame.z) < 1.0 - 1e-9 {
        return Err("The DSTV piece frame is not right-handed.".into());
    }
    for face in &mut a.working_faces {
        let old_reversed = face.x_reversed;
        let flip_x = old_reversed != reverse_x;
        let flip_q = tube && matches!(face.face, 'o' | 'u');
        for hole in a.holes.iter_mut().filter(|h| h.face == face.face) {
            if flip_x {
                hole.x_mm = l - hole.x_mm;
            }
            if flip_q {
                hole.y_mm = a.width_mm - hole.y_mm;
            }
        }
        for contour in a.ak_contours.iter_mut().filter(|c| c.face == face.face) {
            for p in &mut contour.points_mm {
                if flip_x {
                    p[0] = l - p[0];
                }
                if flip_q {
                    p[1] = a.width_mm - p[1];
                }
            }
            if flip_x != flip_q {
                for radius in &mut contour.radii_mm {
                    *radius = -*radius;
                }
            }
            ccw(contour)?;
        }
        face.origin.x = if reverse_x { x0 + l } else { x0 };
        face.x_reversed = reverse_x;
        if flip_q {
            face.origin.y += a.width_mm;
            face.q_direction = -Vec3::Y;
        }
        if angle && face.face == 'u' {
            // Standard U is the *outside* of the second leg. The legacy
            // workshop selects its inside and reverses only that leg's X.
            face.origin.z -= sz * a.wall_mm;
            face.point.z = face.origin.z;
            face.view = if sz > 0.0 { 'u' } else { 'o' };
        }
    }
    if angle {
        a.verification=a.verification.replace("V is the vertical leg; U cut X = length minus model X, with mirrored arc signs.","V is the inside of the first leg; U is the outside of the second leg. Both use the same DSTV piece X direction, with signed arcs mapped into that frame.");
    }
    a.verification.push_str(" DSTV 7 coordinate frame: one right-handed piece X/Y/Z frame; V/H use piece Y, O/U use piece Z. Preview camera movement does not change these coordinates.");
    a.coordinate_system = Some(frame);
    if angle_mitres::is_angle_mitre(&a) {
        let angles = angle_mitres::angles(&a)?;
        if let Some(info) = a.mitres.as_mut() {
            info.angles_deg = angles;
        }
    }
    Ok(a)
}

pub(crate) fn write(a: &Analysis, o: &ExportOptions) -> Result<String> {
    if a.tube_end_profiles.is_some() && matches!(o.mode, Mode::Strict) {
        return Err("These profiled RHS/SHS ends require the user-selected ProCAM four-face route. Strict M output cannot discard the non-V external cuts.".into());
    }
    standard_rows(a, &writer::write(a, o)?)
}

pub(crate) fn write_tube_with_angles(
    a: &Analysis,
    o: &ExportOptions,
    angles: [f64; 4],
    bevels: &tube_profiles::TubeBevels,
) -> Result<String> {
    write_with_edge_bevels(a, o, angles, bevels)
}

pub(super) fn write_with_edge_bevels(
    a: &Analysis,
    o: &ExportOptions,
    angles: [f64; 4],
    bevels: &[[[f64; 2]; 5]],
) -> Result<String> {
    standard_rows(a, &writer::write_with_angles(a, o, angles, Some(bevels))?)
}

fn standard_rows(a: &Analysis, text: &str) -> Result<String> {
    let mut block = "";
    let mut lines = Vec::new();
    for row in text.split("\r\n") {
        if matches!(row, "AK" | "IK" | "BO" | "EN") {
            block = row;
        }
        let mut bytes = row.as_bytes().to_vec();
        if matches!(block, "AK" | "IK" | "BO") && bytes.len() > 24 && bytes[..2] == *b"  " && b"vhou".contains(&bytes[2]) {
            // I's axis reference is explicitly supported and used by its rounded
            // output reconstruction. Others use the minimum-q edge reference.
            if a.family != "I" && bytes[13] != b' ' {
                bytes[13] = b'u';
            }
        }
        lines.push(String::from_utf8(bytes).map_err(err)?);
    }
    Ok(lines.join("\r\n"))
}
