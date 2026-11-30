//! Symmetric parallel-flange I stock, reconstructed and checked from current B-rep.
use super::*;
use kernel::{Body, FaceSurface};
const EPS: f64 = 0.002;
const SQUARE_END_HOLE_LIMIT: usize = 32;
const MACHINED_END_HOLE_LIMIT: usize = 16;
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < EPS
}

#[derive(Deserialize)]
struct Catalogue {
    sections: Vec<Section>,
}
#[derive(Deserialize)]
struct Section {
    designation: String,
    h: f64,
    w: f64,
    tf: f64,
    tw: f64,
    r: f64,
}

pub(super) fn designations(h: f64, w: f64, tf: f64, tw: f64, r: f64) -> Result<Vec<String>> {
    let catalogue: Catalogue = serde_json::from_str(include_str!("i_sections.json")).map_err(err)?;
    Ok(catalogue
        .sections
        .into_iter()
        .filter(|s| near(s.h, h) && near(s.w, w) && near(s.tf, tf) && near(s.tw, tw) && near(s.r, r))
        .map(|s| s.designation)
        .collect())
}
fn identity(name: &str) -> Option<(String, f64, f64)> {
    let upper = name.to_ascii_uppercase();
    for family in ["UB", "UC"] {
        if let Some((depth, mass)) = upper.split_once(family) {
            let (depth, mass) =
                if depth.is_empty() { mass.split_once('*').or_else(|| mass.split_once('X'))? } else { (depth, mass) };
            return Some((family.into(), depth.parse().ok()?, mass.parse().ok()?));
        }
    }
    None
}
pub(super) fn check_designation(a: &Analysis, name: &str) -> Result<bool> {
    let Some(given) = identity(name) else { return Ok(false) };
    for verified in designations(a.height_mm, a.width_mm, a.wall_mm, a.web_mm, a.inner_radius_mm)? {
        if let Some(candidate) = identity(&verified)
            && given == candidate
        {
            return Ok(true);
        }
    }
    Err("UB/UC designation does not match the measured section dimensions and root radius.".into())
}

pub(super) fn candidate(body: &Body, yp: &[f64]) -> bool {
    // Hollow stock's inner-wall normals face the opposite way. Plane counts alone
    // cannot distinguish a tube from a centred web; final equivalence is mandatory.
    let (Some(left), Some(right)) = (yp.get(1), yp.get(2)) else { return false };
    let mut found = [false; 2];
    for f in 0..body.face_count() {
        if let Some(FaceSurface::Plane { normal, point }) = kernel::face_surface(body, f) {
            let n: Vec3 = normal.into();
            if near(point.y, *left) && n.y < -0.999999 {
                found[0] = true;
            }
            if near(point.y, *right) && n.y > 0.999999 {
                found[1] = true;
            }
        }
    }
    found.iter().all(|v| *v)
}

pub(crate) fn outline(w: f64, h: f64, tf: f64, tw: f64, r: f64) -> Result<Loop2> {
    if ![w, h, tf, tw, r].iter().all(|v| v.is_finite())
        || w <= 0.0
        || h <= 0.0
        || tf <= 0.0
        || tw <= 0.0
        || r < 0.0
        || 2.0 * tf >= h
        || tw >= w
        || r * 2.0 >= h - 2.0 * tf
        || r >= (w - tw) / 2.0
    {
        return Err("Invalid I-section dimensions/root radius.".into());
    }
    let a = (w - tw) / 2.0;
    let b = (w + tw) / 2.0;
    let vertices: Vec<Vec2> = [
        (0.0, 0.0),
        (w, 0.0),
        (w, tf),
        (b, tf),
        (b, h - tf),
        (w, h - tf),
        (w, h),
        (0.0, h),
        (0.0, h - tf),
        (a, h - tf),
        (a, tf),
        (0.0, tf),
    ]
    .into_iter()
    .map(|(y, z)| Vec2::new(y, z))
    .collect();
    let mut radii = vec![0.0; 12];
    for i in [3, 4, 9, 10] {
        if let Some(radius) = radii.get_mut(i) {
            *radius = r;
        }
    }
    super::open_profiles::rounded(&vertices, &radii)
}
pub(crate) fn stock(w: f64, h: f64, tf: f64, tw: f64, r: f64, l: f64, origin: Vec3) -> Result<Body> {
    let shape = outline(w, h, tf, tw, r)?;
    let plane = Plane::new(origin, Vec3::Y, Vec3::Z).ok_or("Invalid I-section plane.")?;
    kernel::extrude(&plane, &[Region2 { outer: shape, holes: vec![] }], 0.0, l)
        .map_err(err)?
        .into_iter()
        .next()
        .ok_or("No I-section body.".into())
}

pub(super) fn analyze(
    body: &Body,
    name: &str,
    orientation: Orientation,
    xp: &[f64],
    yp: &[f64],
    zp: &[f64],
    cylinders: &[(usize, usize)],
) -> Result<Analysis> {
    analyze_inner(body, name, orientation, xp, yp, zp, cylinders, None, mitre_geometry::TOL, &[])
}
pub(super) fn analyze_copes(
    body: &Body,
    name: &str,
    orientation: Orientation,
    xp: &[f64],
    yp: &[f64],
    zp: &[f64],
    cylinders: &[(usize, usize)],
    copes: &[EndCope],
) -> Result<Analysis> {
    analyze_inner(body, name, orientation, xp, yp, zp, cylinders, None, mitre_geometry::TOL, copes)
}
pub(super) fn analyze_mitre(
    body: &Body,
    name: &str,
    orientation: Orientation,
    yp: &[f64],
    zp: &[f64],
    cylinders: &[(usize, usize)],
    ends: [EndPlane; 2],
    mitre_tolerance_mm: f64,
) -> Result<Analysis> {
    let (&[yl, _, _, yh], &[zl, _, _, zh]) = (yp, zp) else {
        return Err("Mitred I stock needs four longitudinal support planes on each section axis.".into());
    };
    if !candidate(body, yp) {
        return Err("Planar mitre recognition currently supports centred parallel-flange I stock only.".into());
    }
    let points = [(yl, zl), (yl, zh), (yh, zl), (yh, zh)];
    let x0 = points.iter().map(|(y, z)| ends[0].x(*y, *z)).fold(f64::INFINITY, f64::min);
    let x1 = points.iter().map(|(y, z)| ends[1].x(*y, *z)).fold(f64::NEG_INFINITY, f64::max);
    analyze_inner(body, name, orientation, &[x0, x1], yp, zp, cylinders, Some(ends), mitre_tolerance_mm, &[])
}
fn analyze_inner(
    body: &Body,
    name: &str,
    orientation: Orientation,
    xp: &[f64],
    yp: &[f64],
    zp: &[f64],
    cylinders: &[(usize, usize)],
    cut_ends: Option<[EndPlane; 2]>,
    mitre_tolerance_mm: f64,
    copes: &[EndCope],
) -> Result<Analysis> {
    let (&[x0, x1], &[yl, yi, yj, yh], &[zl, zi, zj, zh]) = (xp, yp, zp) else {
        return Err("I-section needs two square ends and four section support planes on each axis.".into());
    };
    let (w, h, l, tf, tw) = (yh - yl, zh - zl, x1 - x0, zi - zl, yj - yi);
    if !near(yi - yl, yh - yj) || !near(tf, zh - zj) || l <= 0.0 || w > 3000.0 || h > 3000.0 {
        return Err("Only centred, symmetric, constant-thickness parallel-flange I stock is supported.".into());
    }
    let mesh = body.tessellate(0.02).map_err(err)?;
    let mut roots = Vec::new();
    let mut transverse = Vec::new();
    for (f, axis) in cylinders {
        let c = kernel::cylinder_face(body, &mesh, *f).ok_or("Unmeasured I-section cylindrical surface.")?;
        if *axis == 0 {
            roots.push(c);
        } else {
            transverse.push((c, *axis));
        }
    }
    let r = roots.first().map_or(0.0, |c| c.radius);
    let shape = outline(w, h, tf, tw, r)?;
    let centers = [(yj + r, zi + r), (yj + r, zj - r), (yi - r, zj - r), (yi - r, zi + r)];
    let mut found = [false; 4];
    for c in roots {
        if !c.internal || !near(c.radius, r) {
            return Err("I-section roots must share one internal radius; toes and axial bores are unsupported.".into());
        }
        let ends = [c.axis_point + c.axis * c.start, c.axis_point + c.axis * c.end];
        if cut_ends.is_none() && copes.is_empty() && (!near(ends[0].x.min(ends[1].x), x0) || !near(ends[0].x.max(ends[1].x), x1))
        {
            return Err("I-section root is not continuous between square ends.".into());
        }
        let i = centers
            .iter()
            .position(|(y, z)| near(c.axis_point.y, *y) && near(c.axis_point.z, *z))
            .ok_or("Unaccounted I-section longitudinal cylinder.")?;
        if let Some(value) = found.get_mut(i) {
            *value = true;
        }
    }
    if r > 0.0 && !found.iter().all(|v| *v) {
        return Err("All four I-section roots must match.".into());
    }
    let mut rebuilt = if let Some(ends) = cut_ends {
        super::mitre_geometry::stock(w, h, tf, tw, r, yl, zl, ends)?
    } else {
        stock(w, h, tf, tw, r, l, Vec3::new(x0, yl, zl))?
    };
    let mut drills: Vec<(Hole, Body, f64)> = Vec::new();
    for (c, axis) in transverse {
        if !c.internal || !(0.25..=100.0).contains(&c.radius) {
            return Err("Unsupported I-section cylinder/hole radius.".into());
        }
        let ends = [c.axis_point + c.axis * c.start, c.axis_point + c.axis * c.end];
        let component = |v: Vec3| if axis == 1 { v.y } else { v.z };
        let lo = component(ends[0]).min(component(ends[1]));
        let hi = component(ends[0]).max(component(ends[1]));
        let (face, start, end, across, limit) = if axis == 1 && near(lo, yi) && near(hi, yj) {
            ('v', yi, yj, c.axis_point.z - zl, h)
        } else if axis == 2 && near(lo, zl) && near(hi, zi) {
            ('u', zl, zi, yh - c.axis_point.y, w)
        } else if axis == 2 && near(lo, zj) && near(hi, zh) {
            ('o', zj, zh, yh - c.axis_point.y, w)
        } else {
            return Err(
                "I-section hole must pass through exactly one complete web or flange; blind/angled drilling is unsupported."
                    .into(),
            );
        };
        let x = c.axis_point.x - x0;
        let radius = c.radius;
        if copes.iter().any(|c| match c.end {
            CopeEnd::Start => x - radius <= c.length_mm + 1.0,
            CopeEnd::End => x + radius >= l - c.length_mm - 1.0,
        }) {
            return Err("The first cope slice requires drills to clear every end-cope X interval by 1 mm.".into());
        }
        if let Some(ends) = cut_ends {
            let mut center = c.axis_point;
            if axis == 1 {
                center.y = (start + end) / 2.0;
            } else {
                center.z = (start + end) / 2.0;
            }
            for (i, plane) in ends.into_iter().enumerate() {
                let n = Vec3::new(1.0, -plane.dx_dy, -plane.dx_dz);
                let axial = if axis == 1 { n.y } else { n.z };
                let extent = axial.abs() * (end - start) / 2.0 + radius * (n.len2() - axial * axial).max(0.0).sqrt();
                let signed = n.dot(center) - plane.x_at_zero_mm;
                let clear = if i == 0 { signed - extent } else { -signed - extent };
                if clear <= super::mitre_geometry::TOL * n.len() {
                    return Err("A drill intersects or touches a mitred end through its wall thickness.".into());
                }
            }
        }
        if x - radius <= EPS || x + radius >= l - EPS || across - radius <= EPS || across + radius >= limit - EPS {
            return Err("I-section hole touches an end or section edge.".into());
        }
        if (face == 'v' && (across - radius <= tf + r + EPS || across + radius >= h - tf - r - EPS))
            || (face != 'v' && (c.axis_point.y - (yl + yh) / 2.0).abs() - radius <= tw / 2.0 + r + EPS)
        {
            return Err("I-section drill touches a flange/web root; export blocked.".into());
        }
        if drills.iter().any(|(d, _, rad)| d.face == face && near(d.x_mm, x) && near(d.y_mm, across) && near(*rad, radius)) {
            continue;
        }
        if drills
            .iter()
            .any(|(d, _, rad)| d.face == face && ((d.x_mm - x).powi(2) + (d.y_mm - across).powi(2)).sqrt() <= rad + radius + EPS)
        {
            return Err("Touching/overlapping I-section drills are unsupported.".into());
        }
        let margin = 0.25_f64.min((end - start) * 0.25);
        let base = if axis == 1 {
            Vec3::new(c.axis_point.x, start - margin, c.axis_point.z)
        } else {
            Vec3::new(c.axis_point.x, c.axis_point.y, start - margin)
        };
        let tool =
            kernel::cylinder(base, if axis == 1 { Vec3::Y } else { Vec3::Z }, radius, end - start + 2.0 * margin).map_err(err)?;
        drills.push((Hole { face, x_mm: x, y_mm: across, diameter_mm: 2.0 * radius }, tool, radius));
    }
    let hole_limit = if cut_ends.is_none() && copes.is_empty() { SQUARE_END_HOLE_LIMIT } else { MACHINED_END_HOLE_LIMIT };
    if drills.len() > hole_limit {
        return Err(format!("This I-section geometry supports at most {hole_limit} round through-holes."));
    }
    if !copes.is_empty() {
        rebuilt = super::end_copes::rebuild(
            w,
            h,
            tf,
            tw,
            r,
            l,
            Vec3::new(x0, yl, zl),
            copes,
            &drills.iter().map(|p| p.0.clone()).collect::<Vec<_>>(),
        )?;
    } else if cut_ends.is_none() && l > 1000.0 && !drills.is_empty() {
        // As with angle slots, drill short sections before joining the member.
        // The kernel scales Boolean tracing with body size; cutting a long stock
        // directly can move circular trim boundaries beyond our comparison EPS.
        let mut intervals: Vec<_> =
            drills.iter().map(|(d, _, rad)| ((d.x_mm - rad - 1.0).max(0.0), (d.x_mm + rad + 1.0).min(l))).collect();
        intervals.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut windows: Vec<(f64, f64)> = Vec::new();
        for (lo, hi) in intervals {
            if let Some(last) = windows.last_mut().filter(|last| lo <= last.1 + EPS) {
                last.1 = last.1.max(hi);
            } else {
                windows.push((lo, hi));
            }
        }
        let mut chunks = Vec::new();
        let mut previous = 0.0;
        for (lo, hi) in windows {
            if lo - previous > EPS {
                chunks.push(stock(w, h, tf, tw, r, lo - previous, Vec3::new(x0 + previous, yl, zl))?);
            }
            let mut chunk = stock(w, h, tf, tw, r, hi - lo, Vec3::new(x0 + lo, yl, zl))?;
            for (d, tool, _) in &drills {
                if d.x_mm >= lo && d.x_mm <= hi {
                    chunk =
                        kernel::boolean(&chunk, tool, kernel::BoolOp::Cut).map_err(err)?.ok_or("Drill removed an I section.")?;
                }
            }
            chunks.push(chunk);
            previous = hi;
        }
        if l - previous > EPS {
            chunks.push(stock(w, h, tf, tw, r, l - previous, Vec3::new(x0 + previous, yl, zl))?);
        }
        let mut chunks = chunks.into_iter();
        rebuilt = chunks.next().ok_or("No I reconstruction sections.")?;
        for chunk in chunks {
            rebuilt =
                kernel::boolean(&rebuilt, &chunk, kernel::BoolOp::Union).map_err(err)?.ok_or("Failed to join I sections.")?;
        }
    } else {
        for (_, tool, _) in &drills {
            rebuilt = kernel::boolean(&rebuilt, tool, kernel::BoolOp::Cut)
                .map_err(err)?
                .ok_or("A drill removed the entire I section.")?;
        }
    }
    let root_trim = if let Some(ends) = cut_ends {
        super::verify::equivalent_i_mitre(body, &rebuilt, mitre_tolerance_mm, ends, centers.map(|(y, z)| [y, z, r]))
            .map_err(|e| format!("I-mitre verification failed at {mitre_tolerance_mm} mm comparison tolerance: {e}"))?
    } else {
        super::verify::equivalent(body, &rebuilt)?;
        None
    };
    let matches = designations(h, w, tf, tw, r)?;
    let suggested = if matches.len() == 1 {
        matches.first().cloned().ok_or("Missing verified I designation.")?
    } else {
        format!("I{h:.2}x{w:.2}x{tf:.2}x{tw:.2}")
    };
    let mid = (x0 + x1) / 2.0;
    Ok(Analysis {
        section_sampling: None,
        section_cuts: None,
        coordinate_system: None,
        source_frame: None,
        tube_end_profiles: None,
        mitres: cut_ends.map(|ends| {
            let mut info = MitreInfo::new(ends, Vec3::new(x0, yl, zl), w, h);
            info.comparison_mm = mitre_tolerance_mm;
            info.root_trim = root_trim.clone();
            info
        }),
        source_name: name.into(),
        orientation,
        family: "I".into(),
        suggested_profile: suggested,
        length_mm: l,
        height_mm: h,
        width_mm: w,
        wall_mm: tf,
        web_mm: tw,
        toe_radius_mm: 0.0,
        outer_radius_mm: 0.0,
        inner_radius_mm: r,
        area_mm2: shape.signed_area(),
        kg_per_m: shape.signed_area() * 0.00785,
        holes: drills.into_iter().map(|(h, _, _)| h).collect(),
        edge_slots: vec![],
        end_copes: copes.to_vec(),
        ak_contours: if copes.is_empty() { vec![] } else { super::end_copes::contours(copes, l, h, w)? },
        verification: if cut_ends.is_some() {
            let root_note = root_trim.as_ref().map(|info| format!(
                " {} imported root/end trim edges use the nominal cylinder/plane intersection after a whole-curve correction bound of {:.6} mm (limit {} mm). Root surfaces and endpoints retain the selected comparison tolerance.",
                info.edge_count, info.maximum_bound_mm, info.allowance_mm
            )).unwrap_or_default();
            format!(
                "Current I stock, both end planes, holes and normalized trim boundaries match within the selected {mitre_tolerance_mm} mm tolerance, including projection uncertainty and the spline-surface reserve.{root_note} Export also verifies the rounded NC1 at this same setting. No kerf or machining allowance added."
            )
        } else if !copes.is_empty() {
            format!(
                "Current I stock, all end copes, roots and drills match every analytic support and complete trim boundary at 0.002 mm comparison. Inherited whole-curve projection bound is reported separately ({:.6} mm). Export also reconstructs actual rounded V/O/U AK and BO records. ProCAM/machine acceptance outstanding.",
                super::mitre_geometry::projection_error(body.size())
            )
        } else {
            format!(
                "Every current I-section analytic surface and full trim boundary matched reconstructed stock and drills. Comparison 0.002 mm; curve bound {:.6} mm. Square ends only; no marking recovery from STEP.",
                body.size() * 1e-6
            )
        },
        working_faces: vec![
            FaceGuide {
                face: 'v',
                q_direction: Vec3::Z,
                point: Vec3::new(mid, yi, (zl + zh) / 2.0),
                origin: Vec3::new(x0, yi, zl),
                view: 'v',
                x_reversed: false,
                machining: true,
            },
            FaceGuide {
                face: 'h',
                q_direction: Vec3::Z,
                point: Vec3::new(mid, yj, (zl + zh) / 2.0),
                origin: Vec3::new(x0, yj, zl),
                view: 'h',
                x_reversed: false,
                machining: false,
            },
            FaceGuide {
                face: 'o',
                q_direction: -Vec3::Y,
                point: Vec3::new(mid, (yl + yh) / 2.0, zh),
                origin: Vec3::new(x0, yh, zh),
                view: 'o',
                x_reversed: false,
                machining: true,
            },
            FaceGuide {
                face: 'u',
                q_direction: -Vec3::Y,
                point: Vec3::new(mid, (yl + yh) / 2.0, zl),
                origin: Vec3::new(x0, yh, zl),
                view: 'u',
                x_reversed: false,
                machining: true,
            },
        ],
    })
}
