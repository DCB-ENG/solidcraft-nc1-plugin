use super::*;
use kernel::{Body, FaceSurface};

const TOL: f64 = 0.002;
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < TOL
}
fn axis(v: Vec3) -> Option<usize> {
    [v.x, v.y, v.z].iter().position(|value| value.abs() > 1.0 - 1e-9)
}
fn coord(p: Vec3, i: usize) -> f64 {
    match i {
        0 => p.x,
        1 => p.y,
        _ => p.z,
    }
}
fn unique(values: &mut Vec<f64>) {
    values.sort_by(f64::total_cmp);
    values.dedup_by(|a, b| near(*a, *b));
}
#[derive(Clone)]
struct Drill {
    hole: Hole,
    tool: Body,
    radius: f64,
}

pub(super) fn analyze(body: &Body, name: &str, orientation: Orientation, mitre_tolerance_mm: f64) -> Result<Analysis> {
    if let Some(a) = super::tube_profiles::analyze(body, name, orientation)? {
        return Ok(a);
    }
    if let Some(a) = super::end_copes::analyze(body, name, orientation)? {
        return Ok(a);
    }
    if let Some(d) = super::mitre_geometry::detect(body)? {
        if d.yp.len() == 3 && d.zp.len() == 3 {
            return super::open_profiles::analyze_angle_mitre(body, name, orientation, &d, mitre_tolerance_mm);
        }
        return super::i_profiles::analyze_mitre(body, name, orientation, &d.yp, &d.zp, &d.cylinders, d.ends, mitre_tolerance_mm);
    }
    let mut planes = [Vec::new(), Vec::new(), Vec::new()];
    let mut cylinders = Vec::new();
    for index in 0..body.face_count() {
        match kernel::face_surface(body, index) {
            Some(FaceSurface::Plane { normal, point }) => {
                let i=axis(normal.into()).ok_or("This member has planar faces away from the world axes. Rotated stock, mitres and oblique cuts need additional geometry support; the world-axis selectors cannot align an arbitrary rotation. No NC1 was generated.")?;
                if let Some(values) = planes.get_mut(i) {
                    values.push(coord(point, i));
                }
            }
            Some(FaceSurface::Cylinder { axis: a, .. }) => {
                let i = axis(a.into()).ok_or("A cylinder axis is away from the world axes. This can be rotated stock, a circular section or an angled drill. Arbitrary rotations, CHS and angled drilling are not supported yet. No NC1 was generated.")?;
                cylinders.push((index, i));
            }
            _ => {
                return Err(format!(
                    "Face {index} has unsupported surface geometry. Bevels, freeform cuts and unrecognised surfaces block export."
                ));
            }
        }
    }
    for values in &mut planes {
        unique(values);
    }
    let [xp, yp, zp] = planes;
    if yp.len() == 3 && matches!(zp.len(), 3 | 4) {
        return super::open_profiles::analyze(body, name, orientation, &xp, &yp, &zp, &cylinders);
    }
    if xp.len() == 2 && yp.len() == 4 && zp.len() == 4 && super::i_profiles::candidate(body, &yp) {
        return super::i_profiles::analyze(body, name, orientation, &xp, &yp, &zp, &cylinders);
    }
    if xp.len() != 2 || yp.len() != 4 || zp.len() != 4 {
        return Err("Expected square-cut RHS/SHS, PFC, I-section or angle stock. Other profiles, blind holes and extra cuts are refused; check the chosen length/up axes.".into());
    }
    let at = |values: &[f64], i: usize| -> Result<f64> { values.get(i).copied().ok_or_else(|| "Missing stock plane.".into()) };
    let (x0, x1) = (at(&xp, 0)?, at(&xp, 1)?);
    let (yl, yi, yj, yh) = (at(&yp, 0)?, at(&yp, 1)?, at(&yp, 2)?, at(&yp, 3)?);
    let (zl, zi, zj, zh) = (at(&zp, 0)?, at(&zp, 1)?, at(&zp, 2)?, at(&zp, 3)?);
    let (l, w, h, t) = (x1 - x0, yh - yl, zh - zl, yi - yl);
    if ![l, w, h, t].iter().all(|v| v.is_finite() && *v > 0.0)
        || l > 100_000.0
        || w > 3000.0
        || h > 3000.0
        || t * 2.0 >= w.min(h)
        || [yh - yj, zi - zl, zh - zj].iter().any(|v| !near(*v, t))
    {
        return Err("Wall thickness is inconsistent, or dimensions exceed the prototype's limits.".into());
    }
    let mesh = body.tessellate(0.02).map_err(err)?;
    let mut ro = Vec::new();
    let mut ri = Vec::new();
    let mut transverse = Vec::new();
    for (face, i) in cylinders {
        let c = kernel::cylinder_face(body, &mesh, face).ok_or("Could not measure a cylindrical face.")?;
        if i == 0 {
            if c.internal { ri.push(c.radius) } else { ro.push(c.radius) }
        } else {
            transverse.push((c, i));
        }
    }
    unique(&mut ro);
    unique(&mut ri);
    if ro.len() > 1 || ri.len() > 1 {
        return Err("Inconsistent longitudinal corner radii.".into());
    }
    let r = ro.first().copied().unwrap_or(0.0);
    let inner = ri.first().copied().unwrap_or(0.0);
    if !near(inner, (r - t).max(0.0)) || r >= w.min(h) / 2.0 {
        return Err("Corner radii do not match a constant-wall rectangular tube.".into());
    }
    let stock = stock(w, h, t, r, l, x0, (yl + yh) / 2.0, (zl + zh) / 2.0)?;
    let mut drills: Vec<Drill> = Vec::new();
    for (c, i) in transverse {
        if !c.internal {
            return Err("An external transverse cylinder is not a drilled hole.".into());
        }
        let start = c.axis_point + c.axis * c.start;
        let end = c.axis_point + c.axis * c.end;
        let lo = coord(start, i).min(coord(end, i));
        let hi = coord(start, i).max(coord(end, i));
        let (face, a, b, across, span) = if i == 1 {
            if near(lo, yl) && near(hi, yi) {
                ('v', yl, yi, c.axis_point.z - zl, h)
            } else if near(lo, yj) && near(hi, yh) {
                ('h', yj, yh, c.axis_point.z - zl, h)
            } else {
                return Err("A drill does not pass through exactly one full tube wall.".into());
            }
        } else if near(lo, zl) && near(hi, zi) {
            ('u', zl, zi, c.axis_point.y - yl, w)
        } else if near(lo, zj) && near(hi, zh) {
            ('o', zj, zh, c.axis_point.y - yl, w)
        } else {
            return Err("A drill does not pass through exactly one full tube wall.".into());
        };
        let x = c.axis_point.x - x0;
        let radius = c.radius;
        if radius < 0.25
            || radius > 100.0
            || x - radius <= TOL
            || x + radius >= l - TOL
            || across - radius <= r + TOL
            || across + radius >= span - r - TOL
        {
            return Err("A drill touches an end/corner, or is outside the supported diameter range (0.5–200 mm).".into());
        }
        if drills
            .iter()
            .any(|d| d.hole.face == face && near(d.hole.x_mm, x) && near(d.hole.y_mm, across) && near(d.radius, radius))
        {
            continue;
        }
        if drills.iter().any(|d| {
            d.hole.face == face && ((d.hole.x_mm - x).powi(2) + (d.hole.y_mm - across).powi(2)).sqrt() <= d.radius + radius + TOL
        }) {
            return Err("Intersecting or touching holes are not supported.".into());
        }
        let margin = 0.25_f64.min(t * 0.25).min((if i == 1 { w } else { h } - 2.0 * t) * 0.25);
        let base = if i == 1 {
            Vec3::new(c.axis_point.x, a - margin, c.axis_point.z)
        } else {
            Vec3::new(c.axis_point.x, c.axis_point.y, a - margin)
        };
        let tool = kernel::cylinder(base, if i == 1 { Vec3::Y } else { Vec3::Z }, radius, b - a + 2.0 * margin).map_err(err)?;
        drills.push(Drill { hole: Hole { face, x_mm: x, y_mm: across, diameter_mm: radius * 2.0 }, tool, radius });
    }
    if drills.len() > 16 {
        return Err("This first prototype supports at most 16 wall holes.".into());
    }
    let mut reconstructed = stock;
    for drill in &drills {
        reconstructed = kernel::boolean(&reconstructed, &drill.tool, kernel::BoolOp::Cut)
            .map_err(err)?
            .ok_or("A reconstructed drill removed the entire stock.")?;
    }
    super::verify::equivalent(body, &reconstructed)?;
    let area = w * h - (4.0 - std::f64::consts::PI) * r * r - (w - 2.0 * t) * (h - 2.0 * t)
        + (4.0 - std::f64::consts::PI) * inner * inner;
    let family = if near(w, h) { "SHS" } else { "RHS" };
    Ok(Analysis {
        section_sampling: None,
        section_cuts: None,
        coordinate_system: None,
        source_frame: None,
        tube_end_profiles: None,
        mitres: None,
        source_name: name.into(),
        orientation,
        family: family.into(),
        suggested_profile: format!("{family}{h:.2}x{w:.2}x{t:.2}"),
        length_mm: l,
        height_mm: h,
        width_mm: w,
        wall_mm: t,
        web_mm: t,
        toe_radius_mm: 0.0,
        outer_radius_mm: r,
        inner_radius_mm: inner,
        area_mm2: area,
        kg_per_m: area * 0.00785,
        holes: drills.into_iter().map(|d| d.hole).collect(),
        edge_slots: vec![],
        end_copes: vec![],
        ak_contours: vec![],
        verification: format!(
            "Every current analytic surface and complete trim boundary matched against reconstructed stock and drills. Comparison: 0.002 mm; whole-curve projection bound: {:.6} mm.",
            body.size() * 1e-6
        ),
        working_faces: vec![
            FaceGuide {
                face: 'v',
                q_direction: Vec3::Z,
                point: Vec3::new((x0 + x1) / 2.0, yl, (zl + zh) / 2.0),
                origin: Vec3::new(x0, yl, zl),
                view: 'v',
                x_reversed: false,
                machining: true,
            },
            FaceGuide {
                face: 'h',
                q_direction: Vec3::Z,
                point: Vec3::new((x0 + x1) / 2.0, yh, (zl + zh) / 2.0),
                origin: Vec3::new(x0, yh, zl),
                view: 'h',
                x_reversed: false,
                machining: true,
            },
            FaceGuide {
                face: 'o',
                q_direction: Vec3::Y,
                point: Vec3::new((x0 + x1) / 2.0, (yl + yh) / 2.0, zh),
                origin: Vec3::new(x0, yl, zh),
                view: 'o',
                x_reversed: false,
                machining: true,
            },
            FaceGuide {
                face: 'u',
                q_direction: Vec3::Y,
                point: Vec3::new((x0 + x1) / 2.0, (yl + yh) / 2.0, zl),
                origin: Vec3::new(x0, yl, zl),
                view: 'u',
                x_reversed: false,
                machining: true,
            },
        ],
    })
}
