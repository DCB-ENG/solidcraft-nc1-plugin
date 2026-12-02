//! PFC and equal/unequal angles from current planes and longitudinal cylinders.
//! Every rounded corner is inferred and reconstructed, including toe/heel radii.
//! Final acceptance still requires complete current surface/boundary agreement.
use super::*;
use kernel::Body;
const EPS: f64 = 0.002;
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < EPS
}
fn value(v: &[f64], i: usize) -> Result<f64> {
    v.get(i).copied().ok_or_else(|| "Missing open-profile plane.".into())
}
fn directions(vertices: &[Vec2], i: usize) -> Result<(Vec2, Vec2)> {
    let n = vertices.len();
    let p = *vertices.get(i).ok_or("Missing profile corner.")?;
    let prev = *vertices.get((i + n - 1) % n).ok_or("Missing preceding corner.")?;
    let next = *vertices.get((i + 1) % n).ok_or("Missing following corner.")?;
    let u = (p - prev).normalized().ok_or("Degenerate profile side.")?;
    let v = (next - p).normalized().ok_or("Degenerate profile side.")?;
    if u.dot(v).abs() > 1e-8 {
        return Err("Only orthogonal, parallel-flange open profiles are supported.".into());
    }
    Ok((u, v))
}
/// Resolve coincident corner circles using their complete projected boundary.
/// A quarter-circle occupies the intersection of two radial half-planes. The
/// positive rational control hull bounds whole curves, not mesh samples.
fn occupies_corner(
    body: &Body,
    mesh: &solidcraft_geom::Mesh,
    face: usize,
    vertex: Vec2,
    u: Vec2,
    v: Vec2,
    center: Vec2,
    radius: f64,
    heel_y: f64,
    heel_z: f64,
    sy: f64,
    sz: f64,
    cap_planes: &[Plane],
) -> Result<bool> {
    let edges: Vec<_> =
        mesh.edge_faces.iter().enumerate().filter_map(|(e, fs)| fs.contains(&(face as u32)).then_some(e)).collect();
    if edges.is_empty() {
        return Err("Rounded corner has no complete boundary topology.".into());
    }
    let radial_a = (vertex - u * radius - center) / radius;
    let radial_b = (vertex + v * radius - center) / radius;
    let allowance = EPS + mitre_geometry::projection_error(body.size());
    let mut spans = 0;
    let section_plane = Plane::YZ;
    for edge in edges {
        let projection = std::iter::once(&section_plane)
            .chain(cap_planes)
            .find_map(|plane| body.planar_edges(plane, &[edge]).into_iter().next().flatten().map(|segments| (plane, segments)));
        if let Some((plane, segments)) = projection {
            for segment in segments {
                let to_section = |p| {
                    let w = plane.to_world(p);
                    Vec2::new((w.y - heel_y) * sy, (w.z - heel_z) * sz)
                };
                if to_section(segment.start()).dist(to_section(segment.end())) > allowance {
                    spans += 1;
                }
                let local = |p| to_section(p) - center;
                for controls in mitre_geometry::controls(segment, local)? {
                    for h in controls {
                        let q = Vec2::new(h[0] / h[2], h[1] / h[2]);
                        if q.dot(radial_a) < -allowance || q.dot(radial_b) < -allowance {
                            return Ok(false);
                        }
                    }
                }
            }
        } else {
            // Axial rails do not lie in a plane parallel to YZ. Certify both
            // radial coordinates from their exact XY and XZ projections instead.
            // Each quarter-circle half-plane is axis-aligned in section space.
            for (plane, vertical) in [(Plane::XY, false), (Plane::XZ, true)] {
                let projected = body
                    .planar_edges(&plane, &[edge])
                    .into_iter()
                    .next()
                    .flatten()
                    .ok_or("Rounded corner has an unsupported boundary projection.")?;
                let local = |p: Vec2| {
                    if vertical {
                        Vec2::new(0.0, (-p.y - heel_z) * sz - center.y)
                    } else {
                        Vec2::new((p.y - heel_y) * sy - center.x, 0.0)
                    }
                };
                for segment in projected {
                    for controls in mitre_geometry::controls(segment, local)? {
                        for h in controls {
                            let q = Vec2::new(h[0] / h[2], h[1] / h[2]);
                            if q.dot(radial_a) < -allowance || q.dot(radial_b) < -allowance {
                                return Ok(false);
                            }
                        }
                    }
                }
            }
        }
    }
    if spans == 0 {
        return Err("Rounded corner has no measurable cross-section boundary span.".into());
    }
    Ok(true)
}
pub(crate) fn vertices(family: &str, w: f64, h: f64, tf: f64, tw: f64) -> Result<Vec<Vec2>> {
    if ![w, h, tf, tw].iter().all(|v| v.is_finite() && *v > 0.0) || tf >= h / 2.0 || tw >= w / 2.0 {
        return Err("Invalid open-profile dimensions.".into());
    }
    let points: Vec<(f64, f64)> = match family {
        "EA" | "UA" => vec![(0.0, 0.0), (w, 0.0), (w, tf), (tw, tf), (tw, h), (0.0, h)],
        "PFC" => vec![(0.0, 0.0), (w, 0.0), (w, tf), (tw, tf), (tw, h - tf), (w, h - tf), (w, h), (0.0, h)],
        _ => return Err("Unsupported open profile family.".into()),
    };
    Ok(points.into_iter().map(|(y, z)| Vec2::new(y, z)).collect())
}
pub(crate) fn rounded(vertices: &[Vec2], radii: &[f64]) -> Result<Loop2> {
    if vertices.len() != radii.len() || vertices.len() < 3 {
        return Err("Invalid profile corner/radius count.".into());
    }
    let mut corners = Vec::new();
    for (i, p) in vertices.iter().enumerate() {
        let (u, v) = directions(vertices, i)?;
        let r = *radii.get(i).ok_or("Missing corner radius.")?;
        if !r.is_finite() || r < 0.0 {
            return Err("Invalid corner radius.".into());
        }
        let a = *p - u * r;
        let b = *p + v * r;
        corners.push((
            a,
            b,
            if r > EPS {
                let center = *p - u * r + v * r;
                Some(Seg2::Arc {
                    center,
                    radius: r,
                    start: (a.y - center.y).atan2(a.x - center.x),
                    sweep: u.cross(v).signum() * std::f64::consts::FRAC_PI_2,
                })
            } else {
                None
            },
        ));
    }
    let mut segs = Vec::new();
    for i in 0..vertices.len() {
        let (_, b, arc) = *corners.get(i).ok_or("Missing rounded corner.")?;
        if let Some(arc) = arc {
            segs.push(arc);
        }
        let next = (i + 1) % vertices.len();
        let end = corners.get(next).ok_or("Missing next corner.")?.0;
        let edge = *vertices.get(next).ok_or("Missing next vertex.")? - *vertices.get(i).ok_or("Missing vertex.")?;
        if (end - b).dot(edge) <= EPS * edge.len() {
            return Err("Corner radii overlap or remove an entire flat side; section refused.".into());
        }
        segs.push(Seg2::Line { a: b, b: end });
    }
    Ok(Loop2 { segs })
}
pub(crate) fn make_stock(
    family: &str,
    w: f64,
    h: f64,
    tf: f64,
    tw: f64,
    radii: &[f64],
    length: f64,
    origin: Vec3,
) -> Result<Body> {
    make_oriented_stock(family, w, h, tf, tw, radii, length, origin, 1.0, 1.0)
}
fn make_oriented_stock(
    family: &str,
    w: f64,
    h: f64,
    tf: f64,
    tw: f64,
    radii: &[f64],
    length: f64,
    origin: Vec3,
    sy: f64,
    sz: f64,
) -> Result<Body> {
    let outline = rounded(&vertices(family, w, h, tf, tw)?, radii)?;
    let plane = Plane::new(origin, Vec3::Y * sy, Vec3::Z * sz).ok_or("Invalid section plane.")?;
    kernel::extrude(&plane, &[Region2 { outer: outline, holes: vec![] }], 0.0, length * sy * sz)
        .map_err(err)?
        .into_iter()
        .next()
        .ok_or_else(|| "No open-profile solid was built.".into())
}
struct Drill {
    hole: Hole,
    tool: Body,
    radius: f64,
    model_x: f64,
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
    analyze_inner(body, name, orientation, xp, yp, zp, cylinders, None)
}

pub(super) fn analyze_angle_mitre(
    body: &Body,
    name: &str,
    orientation: Orientation,
    detected: &mitre_geometry::Detected,
    tolerance: f64,
) -> Result<Analysis> {
    let ends = detected.ends;
    if !detected.aliases.is_empty()
        || ends.iter().any(|e| e.dx_dy != 0.0 && e.dx_dz != 0.0)
        || detected.cylinders.iter().any(|&(_, axis)| axis != 0)
    {
        return Err("Angle mitre preview requires single-axis planar ends and no additional machining.".into());
    }
    let corners = [detected.yp[0], detected.yp[2]]
        .into_iter()
        .flat_map(|y| [detected.zp[0], detected.zp[2]].into_iter().map(move |z| (y, z)));
    let mut x0 = f64::INFINITY;
    let mut x1 = f64::NEG_INFINITY;
    for (y, z) in corners {
        let (start, end) = (ends[0].x(y, z), ends[1].x(y, z));
        if end - start <= mitre_geometry::TOL {
            return Err("Angle mitre planes cross or leave insufficient stock length.".into());
        }
        x0 = x0.min(start);
        x1 = x1.max(end);
    }
    analyze_inner(body, name, orientation, &[x0, x1], &detected.yp, &detected.zp, &detected.cylinders, Some((ends, tolerance)))
}

fn analyze_inner(
    body: &Body,
    name: &str,
    orientation: Orientation,
    xp: &[f64],
    yp: &[f64],
    zp: &[f64],
    cylinders: &[(usize, usize)],
    mitre: Option<([EndPlane; 2], f64)>,
) -> Result<Analysis> {
    let _timing = check_timing::stage("open_profile.analyze");
    if xp.len() < 2 || (zp.len() == 4 && xp.len() != 2) {
        return Err(format!(
            "Detected an open profile with {} distinct planes along its length; this converter only accounts for the two square ends and round holes. Slots, notches, mitres or other extra faces need contour support. No NC1 was generated.",
            xp.len()
        ));
    }
    let (x0, x1) = (value(xp, 0)?, *xp.last().ok_or("Missing end plane.")?);
    let (yl, ym, yh) = (value(yp, 0)?, value(yp, 1)?, value(yp, 2)?);
    let zl = value(zp, 0)?;
    let zm = value(zp, 1)?;
    let zh = *zp.last().ok_or("Missing top face.")?;
    let (w, h, l) = (yh - yl, zh - zl, x1 - x0);
    let family = if zp.len() == 4 {
        "PFC"
    } else if near(w, h) {
        "EA"
    } else {
        "UA"
    };
    let sy = if ym - yl < yh - ym { 1.0 } else { -1.0 };
    let heel_y = if sy > 0.0 { yl } else { yh };
    let tw = (ym - heel_y).abs();
    let sz = if family == "PFC" || zm - zl < zh - zm { 1.0 } else { -1.0 };
    let heel_z = if sz > 0.0 { zl } else { zh };
    let tf = if family == "PFC" { zm - zl } else { (zm - heel_z).abs() };
    let yi = heel_y + sy * tw;
    let zi = heel_z + sz * tf;
    if l <= 0.0
        || w > 3000.0
        || h > 3000.0
        || (family == "PFC" && !near(zh - value(zp, 2)?, tf))
        || (family != "PFC" && !near(tf, tw))
    {
        return Err("Open-profile flange/web thicknesses are inconsistent.".into());
    }
    if family == "UA" && h < w {
        return Err(
            "For unequal angles choose the longer leg as the vertical V leg. Reorient length/up axes and review the preview."
                .into(),
        );
    }
    let vertices = vertices(family, w, h, tf, tw)?;
    let mesh = body.tessellate(0.02).map_err(err)?;
    let cap_planes = match mitre {
        Some((ends, _)) => vec![ends[0].plane()?, ends[1].plane()?],
        None => Vec::new(),
    };
    let mut radii = vec![0.0; vertices.len()];
    let mut transverse = Vec::new();
    for (face, axis) in cylinders {
        let c = kernel::cylinder_face(body, &mesh, *face).ok_or("Unmeasured open-profile cylinder.")?;
        if *axis != 0 {
            transverse.push((c, *axis));
            continue;
        }
        let center = Vec2::new((c.axis_point.y - heel_y) * sy, (c.axis_point.z - heel_z) * sz);
        let mut candidates = Vec::new();
        for (i, p) in vertices.iter().enumerate() {
            let (u, v) = directions(&vertices, i)?;
            if (*p - u * c.radius + v * c.radius).dist(center) < EPS && c.internal == (u.cross(v) < 0.0) {
                candidates.push(i);
            }
        }
        if candidates.len() > 1 {
            let mut bounded = Vec::new();
            for i in candidates {
                let (u, v) = directions(&vertices, i)?;
                if occupies_corner(body, &mesh, *face, vertices[i], u, v, center, c.radius, heel_y, heel_z, sy, sz, &cap_planes)?
                {
                    bounded.push(i);
                }
            }
            candidates = bounded;
        }
        let i=match candidates.as_slice() {
            [i]=>*i,
            []=>return Err("A longitudinal cylinder does not match a supported corner and its actual arc quadrant; axial holes and unknown section geometry are refused.".into()),
            _=>return Err("Ambiguous longitudinal corner after checking its complete boundary; NC1 blocked.".into()),
        };
        let r = radii.get_mut(i).ok_or("Missing radius slot.")?;
        if *r > 0.0 && !near(*r, c.radius) {
            return Err("Inconsistent section corner radii.".into());
        }
        *r = c.radius;
    }
    let root = *radii.get(3).ok_or("Missing root radius.")?;
    if family == "PFC" && !near(root, *radii.get(4).ok_or("Missing upper root radius.")?) {
        return Err("Channel root radii differ; nonstandard stock refused.".into());
    }
    let toe_a = *radii.get(2).ok_or("Missing lower toe.")?;
    let toe_b = *radii.get(if family == "PFC" { 5 } else { 4 }).ok_or("Missing upper toe.")?;
    if !near(toe_a, toe_b) {
        return Err("Open-profile toe radii differ; nonstandard stock refused.".into());
    }
    let outline = rounded(&vertices, &radii)?;
    let mitres = if let Some((ends, tolerance)) = mitre {
        let loft_outline = if sy * sz < 0.0 { outline.reversed() } else { outline.clone() };
        let rebuilt = mitre_geometry::loft_outline(&loft_outline, ends, |p| (heel_y + sy * p.x, heel_z + sz * p.y))?;
        verify::equivalent_mitre_with_tolerance(body, &rebuilt, tolerance)?;
        let mut info = MitreInfo::new(ends, Vec3::new(x0, yl, zl), w, h);
        info.comparison_mm = tolerance;
        Some(info)
    } else {
        None
    };
    let mut rebuilt = if mitres.is_some() {
        None
    } else {
        Some(make_oriented_stock(family, w, h, tf, tw, &radii, l, Vec3::new(x0, heel_y, heel_z), sy, sz)?)
    };
    let mut drills: Vec<Drill> = Vec::new();
    let mut slots: Vec<super::angle_slots::EdgeSlot> = Vec::new();
    for (c, axis) in transverse {
        if !c.internal {
            return Err("An external transverse cylinder is not a round hole.".into());
        }
        let a = c.axis_point + c.axis * c.start;
        let b = c.axis_point + c.axis * c.end;
        let component = |v: Vec3| if axis == 1 { v.y } else { v.z };
        let (lo, hi) = (component(a).min(component(b)), component(a).max(component(b)));
        let model_x = c.axis_point.x - x0;
        let (face, start, end, across, min, max) = if axis == 1 && near(lo, heel_y.min(yi)) && near(hi, heel_y.max(yi)) {
            ('v', lo, hi, (c.axis_point.z - heel_z) * sz, tf + root, if family == "PFC" { h - tf - root } else { h - toe_b })
        } else if axis == 2 && near(lo, heel_z.min(zi)) && near(hi, heel_z.max(zi)) {
            ('u', lo, hi, (c.axis_point.y - heel_y) * sy, tw + root, w - toe_a)
        } else if axis == 2 && family == "PFC" && near(lo, value(zp, 2)?) && near(hi, zh) {
            ('o', value(zp, 2)?, zh, (c.axis_point.y - heel_y) * sy, tw + root, w - toe_b)
        } else {
            return Err("A hole is angled, blind or not through one full supported web/flange/leg.".into());
        };
        let r = c.radius;
        // A rounded edge slot has two measured side planes at cylinder tangencies.
        // Merely finding those planes does not authorise export: the resulting cut
        // must pass the complete solid/boundary comparison below.
        let left = xp.iter().copied().find(|x| near(*x, c.axis_point.x - r) && *x > x0 + EPS);
        let right = xp.iter().copied().find(|x| near(*x, c.axis_point.x + r) && *x < x1 - EPS);
        if family != "PFC"
            && let (Some(left), Some(right)) = (left, right)
        {
            let gap = right - left - 2.0 * r;
            if gap < -1e-7 || gap > EPS || across - r <= min + EPS || across >= max - EPS || !(0.25..=100.0).contains(&r) {
                return Err("Unsupported slot dimensions or root/edge clearance.".into());
            }
            if !slots.iter().any(|s| {
                s.face == face
                    && near(s.left_mm, left - x0)
                    && near(s.right_mm, right - x0)
                    && near(s.center_y_mm, across)
                    && near(s.radius_mm, r)
            }) {
                slots.push(super::angle_slots::EdgeSlot {
                    face,
                    left_mm: left - x0,
                    right_mm: right - x0,
                    center_y_mm: across,
                    radius_mm: r,
                });
            }
            continue;
        }
        if !r.is_finite()
            || !(0.25..=100.0).contains(&r)
            || model_x - r <= EPS
            || model_x + r >= l - EPS
            || across - r <= min + EPS
            || across + r >= max - EPS
        {
            return Err("Open-profile hole touches an end, root, toe or flange edge; export blocked.".into());
        }
        if drills
            .iter()
            .any(|d| d.hole.face == face && near(d.model_x, model_x) && near(d.hole.y_mm, across) && near(d.radius, r))
        {
            continue;
        }
        if drills.iter().any(|d| {
            d.hole.face == face && ((d.model_x - model_x).powi(2) + (d.hole.y_mm - across).powi(2)).sqrt() <= d.radius + r + EPS
        }) {
            return Err("Touching/intersecting open-profile holes are refused.".into());
        }
        let margin = 0.25_f64.min((end - start) * 0.25);
        let base = if axis == 1 {
            Vec3::new(c.axis_point.x, start - margin, c.axis_point.z)
        } else {
            Vec3::new(c.axis_point.x, c.axis_point.y, start - margin)
        };
        let tool =
            kernel::cylinder(base, if axis == 1 { Vec3::Y } else { Vec3::Z }, r, end - start + 2.0 * margin).map_err(err)?;
        let x = if family != "PFC" && face == 'u' { l - model_x } else { model_x };
        drills.push(Drill { hole: Hole { face, x_mm: x, y_mm: across, diameter_mm: r * 2.0 }, tool, radius: r, model_x });
    }
    if drills.len() > 16 {
        return Err("At most 16 round web/flange/leg holes are supported.".into());
    }
    if slots.len() > 16 {
        return Err("At most 16 rounded edge slots are supported.".into());
    }
    for (i, s) in slots.iter().enumerate() {
        if slots.iter().skip(i + 1).any(|b| b.face == s.face && b.left_mm < s.right_mm + EPS && s.left_mm < b.right_mm + EPS) {
            return Err("Touching/intersecting edge slots are refused.".into());
        }
        if drills
            .iter()
            .any(|d| d.hole.face == s.face && d.model_x + d.radius >= s.left_mm - EPS && d.model_x - d.radius <= s.right_mm + EPS)
        {
            return Err("Holes overlapping an edge-slot interval are refused.".into());
        }
    }
    if !slots.is_empty() {
        let _timing = check_timing::stage("slots.reconstruction");
        // Local chunks prevent overall member length coarsening Boolean tracing.
        let mut ordered = slots.clone();
        ordered.sort_by(|a, b| a.left_mm.total_cmp(&b.left_mm));
        let mut chunks = Vec::new();
        let mut previous = 0.0;
        for s in &ordered {
            let lo = s.left_mm - 0.5;
            let hi = s.right_mm + 0.5;
            if lo <= previous + EPS || hi >= l - EPS {
                return Err("Slot intervals need clearance for local reconstruction.".into());
            }
            chunks.push(make_oriented_stock(
                family,
                w,
                h,
                tf,
                tw,
                &radii,
                lo - previous,
                Vec3::new(x0 + previous, heel_y, heel_z),
                sy,
                sz,
            )?);
            let chunk = make_oriented_stock(family, w, h, tf, tw, &radii, hi - lo, Vec3::new(x0 + lo, heel_y, heel_z), sy, sz)?;
            let tool = s.cutter(
                if s.face == 'u' { w } else { h },
                if s.face == 'u' { tf } else { tw },
                Vec3::new(x0, heel_y, heel_z),
                sy,
                sz,
            )?;
            chunks.push({
                let _timing = check_timing::stage("slots.local_cut");
                kernel::boolean(&chunk, &tool, kernel::BoolOp::Cut).map_err(err)?.ok_or("Slot removed its entire section.")?
            });
            previous = hi;
        }
        chunks.push(make_oriented_stock(
            family,
            w,
            h,
            tf,
            tw,
            &radii,
            l - previous,
            Vec3::new(x0 + previous, heel_y, heel_z),
            sy,
            sz,
        )?);
        // Merge adjacent pieces in balanced rounds. Appending every piece to
        // the growing whole repeatedly traces all earlier slots. Local cuts,
        // solid validity and the final complete boundary comparison stay the
        // same; no source surface or boundary is omitted from verification.
        while chunks.len() > 1 {
            let mut next = Vec::with_capacity(chunks.len().div_ceil(2));
            let mut pairs = chunks.into_iter();
            while let Some(left) = pairs.next() {
                let joined = if let Some(right) = pairs.next() {
                    let _timing = check_timing::stage("slots.join");
                    kernel::boolean(&left, &right, kernel::BoolOp::Union).map_err(err)?.ok_or("Failed to join angle sections.")?
                } else {
                    left
                };
                next.push(joined);
            }
            chunks = next;
        }
        rebuilt = chunks.pop();
    }
    for d in &drills {
        let stock = rebuilt.as_ref().ok_or("Drills require supported open-profile stock.")?;
        rebuilt = Some(
            kernel::boolean(stock, &d.tool, kernel::BoolOp::Cut).map_err(err)?.ok_or("A drill removed the full open profile.")?,
        );
    }
    if let Some(rebuilt) = rebuilt {
        super::verify::equivalent(body, &rebuilt)?;
    }
    let mid = (x0 + x1) / 2.0;
    let mut guides = vec![FaceGuide {
        face: 'v',
        q_direction: Vec3::Z * sz,
        point: Vec3::new(mid, yi, (zl + zh) / 2.0),
        origin: Vec3::new(x0, yi, heel_z),
        view: if sy > 0.0 { 'h' } else { 'v' },
        x_reversed: false,
        machining: true,
    }];
    if family == "PFC" {
        guides.push(FaceGuide {
            face: 'h',
            q_direction: Vec3::Z,
            point: Vec3::new(mid, heel_y, (zl + zh) / 2.0),
            origin: Vec3::new(x0, heel_y, zl),
            view: if sy > 0.0 { 'v' } else { 'h' },
            x_reversed: false,
            machining: false,
        });
        guides.push(FaceGuide {
            face: 'o',
            q_direction: Vec3::Y * sy,
            point: Vec3::new(mid, heel_y + sy * (tw + w) / 2.0, zh),
            origin: Vec3::new(x0, heel_y, zh),
            view: 'o',
            x_reversed: false,
            machining: true,
        });
    }
    guides.push(FaceGuide {
        face: 'u',
        q_direction: Vec3::Y * sy,
        point: Vec3::new(mid, heel_y + sy * (tw + w) / 2.0, if family == "PFC" { zl } else { zi }),
        origin: Vec3::new(if family == "PFC" { x0 } else { x1 }, heel_y, if family == "PFC" { zl } else { zi }),
        view: if family == "PFC" || sz < 0.0 { 'u' } else { 'o' },
        x_reversed: family != "PFC",
        machining: true,
    });
    let area = outline.signed_area();
    Ok(Analysis {
        section_sampling: None,
        section_cuts: None,
        coordinate_system: None,
        source_frame: None,
        tube_end_profiles: None,
        mitres,
        source_name: name.into(),
        orientation,
        family: family.into(),
        suggested_profile: if family == "PFC" {
            format!("PFC{h:.2}x{w:.2}x{tf:.2}x{tw:.2}")
        } else {
            format!("{family}{h:.2}x{w:.2}x{tf:.2}")
        },
        length_mm: l,
        height_mm: h,
        width_mm: w,
        wall_mm: tf,
        web_mm: tw,
        toe_radius_mm: toe_a,
        outer_radius_mm: 0.0,
        inner_radius_mm: root,
        area_mm2: area,
        kg_per_m: area * 0.00785,
        holes: drills.into_iter().map(|d| d.hole).collect(),
        ak_contours: super::angle_slots::contours(&slots, l, h, w),
        edge_slots: slots,
        end_copes: vec![],
        verification: if let Some((_, tolerance)) = mitre {
            format!(
                "Current analytic angle stock and both planar trim boundaries matched reconstructed geometry within {tolerance:.3} mm."
            )
        } else {
            format!(
                "Every current analytic surface and full trim boundary matched reconstructed {family} stock, drills and edge-slot contours, including all rounded corners. Comparison 0.002 mm; curve bound {:.6} mm. {}",
                body.size() * 1e-6,
                if family == "PFC" {
                    "V is the inside web; O/U are the flanges."
                } else {
                    "V is the vertical leg; U cut X = length minus model X, with mirrored arc signs."
                }
            )
        },
        working_faces: guides,
    })
}
