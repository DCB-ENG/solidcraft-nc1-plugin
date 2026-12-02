//! Bounded analytic mitre construction and curve certificates. No machine offsets.
use super::*;

/// Default comparison deviation for the new mitre path (mm).
/// Existing square-end recognition and writer parity keep their own tolerances.
pub(crate) const TOL: f64 = 0.02;
/// Software geometry envelope; machine/saw limits remain route-specific.
pub const MAX_ANGLE_DEG: f64 = 65.0;
/// Bounded STEP trim approximation at a verified I-root/end-plane intersection.
pub(crate) const ROOT_TRIM_ALLOWANCE_MM: f64 = 0.5;

#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct RootTrimInfo {
    pub allowance_mm: f64,
    pub maximum_bound_mm: f64,
    pub edge_count: usize,
}

#[derive(Clone, Debug, Serialize)]
pub struct MitreInfo {
    pub start: EndPlane,
    pub end: EndPlane,
    /// web start/end, flange start/end, in DSTV front/bottom views.
    pub angles_deg: [f64; 4],
    /// Meaningful tilt in both standard views, separately for start/end.
    pub compound_ends: [bool; 2],
    /// Actual 3D inclination from a square end, not either projected angle.
    pub inclinations_deg: [f64; 2],
    pub datum: Vec3,
    pub minimum_generator_length_mm: f64,
    pub comparison_mm: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub root_trim: Option<RootTrimInfo>,
}
impl MitreInfo {
    pub(crate) fn new(ends: [EndPlane; 2], datum: Vec3, w: f64, h: f64) -> Self {
        let angles_deg = [
            -ends[0].dx_dz.atan().to_degrees(),
            -ends[1].dx_dz.atan().to_degrees(),
            ends[0].dx_dy.atan().to_degrees(),
            ends[1].dx_dy.atan().to_degrees(),
        ];
        let minimum_generator_length_mm =
            [(datum.y, datum.z), (datum.y + w, datum.z), (datum.y, datum.z + h), (datum.y + w, datum.z + h)]
                .into_iter()
                .map(|(y, z)| ends[1].x(y, z) - ends[0].x(y, z))
                .fold(f64::INFINITY, f64::min);
        Self {
            start: ends[0],
            end: ends[1],
            angles_deg,
            compound_ends: ends.map(|p| p.dx_dy.abs() > 1e-8 && p.dx_dz.abs() > 1e-8),
            inclinations_deg: ends.map(|p| p.dx_dy.hypot(p.dx_dz).atan().to_degrees()),
            datum,
            minimum_generator_length_mm,
            comparison_mm: TOL,
            root_trim: None,
        }
    }
}
pub(crate) struct Detected {
    pub ends: [EndPlane; 2],
    pub yp: Vec<f64>,
    pub zp: Vec<f64>,
    pub cylinders: Vec<(usize, usize)>,
    pub aliases: Vec<(usize, usize)>,
}
pub(crate) fn detect(body: &kernel::Body) -> Result<Option<Detected>> {
    let mut caps: [Vec<(usize, EndPlane)>; 2] = [Vec::new(), Vec::new()];
    let mut yp = Vec::new();
    let mut zp = Vec::new();
    let mut cylinders = Vec::new();
    let mut oblique = false;
    for f in 0..body.face_count() {
        match kernel::face_surface(body, f) {
            Some(kernel::FaceSurface::Plane { normal, point }) => {
                let n: Vec3 = normal.into();
                if n.x.abs() > 1e-7 {
                    let end = EndPlane { x_at_zero_mm: n.dot(point) / n.x, dx_dy: -n.y / n.x, dx_dz: -n.z / n.x };
                    oblique |= end.dx_dy.abs() > 1e-8 || end.dx_dz.abs() > 1e-8;
                    let i = usize::from(n.x > 0.0);
                    if !caps[i].iter().any(|(_, p)| {
                        (p.x_at_zero_mm - end.x_at_zero_mm).abs() < 0.002
                            && (p.dx_dy - end.dx_dy).abs() < 1e-8
                            && (p.dx_dz - end.dx_dz).abs() < 1e-8
                    }) {
                        caps[i].push((f, end));
                    }
                } else if n.y.abs() > 1.0 - 1e-9 {
                    yp.push(point.y);
                } else if n.z.abs() > 1.0 - 1e-9 {
                    zp.push(point.z);
                } else {
                    return Ok(None);
                }
            }
            Some(kernel::FaceSurface::Cylinder { axis, .. }) => {
                let n: Vec3 = axis.into();
                let i = [n.x, n.y, n.z].iter().position(|v| v.abs() > 1.0 - 1e-9);
                if let Some(i) = i {
                    cylinders.push((f, i));
                } else {
                    return Ok(None);
                }
            }
            _ => return Ok(None),
        }
    }
    if !oblique {
        return Ok(None);
    }
    let mut ends = Vec::new();
    let mut aliases = Vec::new();
    for cap in caps {
        if cap.is_empty() || cap.len() > 2 {
            return Err("A mitred member needs one dominant planar cut at each end; multi-plane cuts remain unsupported.".into());
        }
        let sheets: Vec<_> = cap.iter().map(|(f, _)| face_sheet(body, *f)).collect::<Result<_>>()?;
        let span = |i: usize| {
            let bb = sheets[i].outline_bounds();
            (bb.max.y - bb.min.y) * (bb.max.z - bb.min.z)
        };
        let main = if cap.len() == 2 && span(1) > span(0) { 1 } else { 0 };
        let mut end = cap[main].1;
        let bb = body.outline_bounds();
        // Suppress only numerical cross-view tilt with a section-wide distance
        // bound. The final current-solid/rounded-output comparison still applies.
        let minor_y = end.dx_dy.abs() <= end.dx_dz.abs();
        let (slope, extent, centre) = if minor_y {
            (end.dx_dy, bb.max.y - bb.min.y, (bb.max.y + bb.min.y) / 2.0)
        } else {
            (end.dx_dz, bb.max.z - bb.min.z, (bb.max.z + bb.min.z) / 2.0)
        };
        if slope.abs() * extent / 2.0 <= TOL * 0.01 {
            end.x_at_zero_mm += slope * centre;
            if minor_y {
                end.dx_dy = 0.0;
            } else {
                end.dx_dz = 0.0;
            }
        }
        if cap.len() == 2 {
            let tiny = 1 - main;
            let residual = cap[tiny].1;
            if residual.dx_dy.abs() > 1e-8 || residual.dx_dz.abs() > 1e-8 {
                return Err("Only a bounded square residual facet beside a planar mitre is supported.".into());
            }
            let rb = sheets[tiny].outline_bounds();
            if (rb.max.y - rb.min.y).min(rb.max.z - rb.min.z) > TOL {
                return Err("Residual end facet exceeds 0.02 mm in section thickness.".into());
            }
            // Bisect the dominant cut and the cut anchored at the remnant's X
            // extreme. The final bidirectional boundary check bounds both the
            // extrapolated corner and the displacement along the root trims.
            let section = body.outline_bounds();
            let extremes = [section.min.y, section.max.y]
                .into_iter()
                .flat_map(|y| [section.min.z, section.max.z].into_iter().map(move |z| end.x(y, z)));
            // Outward X sign identifies start vs end without face order.
            let extreme = match kernel::face_surface(body, cap[main].0) {
                Some(kernel::FaceSurface::Plane { normal, .. }) if normal.x < 0.0 => extremes.fold(f64::INFINITY, f64::min),
                _ => extremes.fold(f64::NEG_INFINITY, f64::max),
            };
            end.x_at_zero_mm += (residual.x_at_zero_mm - extreme) * 0.5;
            let plane = end.plane()?;
            // A planar patch lies in its boundary's convex hull. Certify every
            // whole boundary curve, rather than accepting area or mesh samples.
            for i in [main, tiny] {
                certify_face_near_plane(&sheets[i], &plane, TOL * 0.8)?;
            }
            let mesh = body.tessellate(0.02).map_err(err)?;
            if !mesh.edge_faces.iter().any(|fs| fs.contains(&(cap[main].0 as u32)) && fs.contains(&(cap[tiny].0 as u32))) {
                return Err("Residual facet must share a boundary with its dominant cut.".into());
            }
            aliases.push((cap[tiny].0, cap[main].0));
        }
        end.plane()?;
        ends.push(end);
    }
    for values in [&mut yp, &mut zp] {
        values.sort_by(f64::total_cmp);
        values.dedup_by(|a, b| (*a - *b).abs() < 0.002);
    }
    Ok(Some(Detected { ends: [ends[0], ends[1]], yp, zp, cylinders, aliases }))
}

/// Public topology operation, retaining the selected face's exact curves. This
/// gives planar_edges a local size/precision budget without modifying the solid.
pub(crate) fn face_sheet(body: &kernel::Body, face: usize) -> Result<kernel::Body> {
    if face >= body.face_count() {
        return Err("Invalid face index.".into());
    }
    let remove: Vec<_> = (0..body.face_count()).filter(|f| *f != face).collect();
    if remove.is_empty() {
        return Ok(body.clone());
    }
    kernel::remove_faces(body, &remove).map_err(err)
}

fn certify_face_near_plane(sheet: &kernel::Body, target: &Plane, tol: f64) -> Result<()> {
    let plane = sheet.planar_face(0).ok_or("Residual verification needs an exact planar patch.")?;
    let error = projection_error(sheet.size());
    let edges: Vec<_> = (0..sheet.edge_count()).collect();
    for spans in sheet.planar_edges(&plane, &edges) {
        for s in spans.ok_or("Residual patch has an unbounded boundary curve.")? {
            for span in controls(s, |p| Vec2::new(target.height(plane.to_world(p)), 0.0))? {
                for h in span {
                    if (h[0] / h[2]).abs() + error >= tol {
                        return Err(format!("The complete residual patch is not within its {tol} mm verification allowance."));
                    }
                }
            }
        }
    }
    Ok(())
}

pub(crate) fn projection_error(size: f64) -> f64 {
    2.0 * (size * 1e-7).max(1e-9) * 10.0 + 1e-8
}

/// Recheck every aliased patch against the actual comparison target, including
/// rounded NC1 output. Shared interior seams cannot hide a ridge beyond tolerance.
pub(crate) fn verify_residual_target(body: &kernel::Body, target: &kernel::Body, tol: f64) -> Result<()> {
    let Some(d) = detect(body)? else {
        return Ok(());
    };
    for (facet, main) in d.aliases {
        let Some(kernel::FaceSurface::Plane { normal, .. }) = kernel::face_surface(body, main) else {
            return Err("Residual dominant support is missing.".into());
        };
        let normal: Vec3 = normal.into();
        let candidates: Vec<_> = (0..target.face_count())
            .filter_map(|f| {
                let plane = target.planar_face(f)?;
                (plane.normal().dot(normal) > 0.99).then_some(plane)
            })
            .collect();
        if candidates.len() != 1 {
            return Err("Residual patch has no unique exact target end plane.".into());
        }
        for f in [facet, main] {
            certify_face_near_plane(&face_sheet(body, f)?, &candidates[0], tol)?;
        }
    }
    Ok(())
}

/// Decode this writer's restricted header-only I output, rebuild the rounded
/// geometry, and compare it to the original B-rep before returning any NC1.
pub(crate) fn verify_output(body: &kernel::Body, a: &Analysis, text: &str) -> Result<()> {
    let info = a.mitres.as_ref().ok_or("No verified end planes.")?;
    VerificationOptions::new(info.comparison_mm)?;
    let lines: Vec<_> = text.split("\r\n").collect();
    let comments: Vec<_> = lines.iter().copied().filter(|s| s.starts_with("**MITRE-COMPARISON-TOLERANCE-MM=")).collect();
    let expected =
        if info.comparison_mm == TOL { vec![] } else { vec![format!("**MITRE-COMPARISON-TOLERANCE-MM={}", info.comparison_mm)] };
    if comments != expected {
        return Err("NC1 comparison-tolerance comment does not match this solid's verification setting.".into());
    }
    let comments: Vec<_> = lines.iter().copied().filter(|s| s.starts_with("**I-ROOT-TRIM-ALLOWANCE-MM=")).collect();
    let expected: Vec<_> =
        info.root_trim.as_ref().map(|_| format!("**I-ROOT-TRIM-ALLOWANCE-MM={ROOT_TRIM_ALLOWANCE_MM}")).into_iter().collect();
    if comments != expected || info.root_trim.as_ref().is_some_and(|r| r.allowance_mm != ROOT_TRIM_ALLOWANCE_MM) {
        return Err("NC1 root-trim allowance comment does not match this solid's verification.".into());
    }
    let field = |i: usize| -> Result<f64> {
        let v = lines.get(i).ok_or("Incomplete mitre NC1 header.")?.trim().parse::<f64>().map_err(err)?;
        if !v.is_finite() {
            return Err("Non-finite NC1 value.".into());
        }
        Ok(v)
    };
    if lines.get(9) != Some(&"  I") || lines.iter().any(|s| *s == "AK" || *s == "IK") {
        return Err("Mitre output must use the verified header-only I representation.".into());
    }
    let (l, h, w, tf, tw, r) = (field(10)?, field(11)?, field(12)?, field(13)?, field(14)?, field(15)?);
    for i in 18..22 {
        if field(i)?.abs() > MAX_ANGLE_DEG + 1e-8 {
            return Err("Rounded NC1 cut angle exceeds the verified 65-degree range.".into());
        }
    }
    let (mut ends, datum) = (
        [
            EndPlane { x_at_zero_mm: 0.0, dx_dy: field(20)?.to_radians().tan(), dx_dz: -field(18)?.to_radians().tan() },
            EndPlane { x_at_zero_mm: 0.0, dx_dy: field(21)?.to_radians().tan(), dx_dz: -field(19)?.to_radians().tan() },
        ],
        info.datum,
    );
    let corners = [(datum.y, datum.z), (datum.y + w, datum.z), (datum.y, datum.z + h), (datum.y + w, datum.z + h)];
    ends[0].x_at_zero_mm = datum.x - corners.iter().map(|(y, z)| ends[0].x(*y, *z)).fold(f64::INFINITY, f64::min);
    ends[1].x_at_zero_mm = datum.x + l - corners.iter().map(|(y, z)| ends[1].x(*y, *z)).fold(f64::NEG_INFINITY, f64::max);
    let mut rebuilt = stock(w, h, tf, tw, r, datum.y, datum.z, ends)?;
    let mut count = 0;
    if let Some(bo) = lines.iter().position(|s| *s == "BO") {
        for row in lines.iter().skip(bo + 1).take_while(|s| **s != "EN") {
            if row.len() != 34 || !row.is_ascii() {
                return Err("Invalid fixed-width mitre BO row.".into());
            }
            let parse = |start: usize, end: usize| -> Result<f64> {
                let n = row.get(start..end).ok_or("Incomplete BO field.")?.trim().parse::<f64>().map_err(err)?;
                if !n.is_finite() {
                    return Err("Non-finite BO field.".into());
                }
                Ok(n)
            };
            let (x, q, d) = (datum.x + parse(4, 13)?, parse(15, 24)?, parse(25, 34)?);
            let (base, axis, depth) = match row.as_bytes().get(2) {
                Some(b'v') => (Vec3::new(x, datum.y + (w - tw) / 2.0 - 0.25, datum.z + q), Vec3::Y, tw + 0.5),
                Some(b'u') => (Vec3::new(x, datum.y + w - q, datum.z - 0.25), Vec3::Z, tf + 0.5),
                Some(b'o') => (Vec3::new(x, datum.y + w - q, datum.z + h - tf - 0.25), Vec3::Z, tf + 0.5),
                _ => return Err("Unsupported mitre BO face.".into()),
            };
            if !(0.5..=200.0).contains(&d) {
                return Err("Unsupported rounded hole diameter.".into());
            }
            let tool = kernel::cylinder(base, axis, d / 2.0, depth).map_err(err)?;
            rebuilt =
                kernel::boolean(&rebuilt, &tool, kernel::BoolOp::Cut).map_err(err)?.ok_or("NC1 drill removed the member.")?;
            count += 1;
        }
    }
    if count != a.holes.len() {
        return Err("Emitted mitre drill count disagrees with the current solid.".into());
    }
    let yi = datum.y + (w - tw) / 2.0;
    let yj = datum.y + (w + tw) / 2.0;
    let zi = datum.z + tf;
    let zj = datum.z + h - tf;
    let roots = [[yj + r, zi + r, r], [yj + r, zj - r, r], [yi - r, zj - r, r], [yi - r, zi + r, r]];
    let report = super::verify::equivalent_i_mitre(body, &rebuilt, info.comparison_mm, [info.start, info.end], roots)
        .map_err(|e| format!("Rounded NC1 geometry does not match the current solid within {} mm: {e}", info.comparison_mm))?;
    if report.is_some() && report != info.root_trim {
        return Err("Current root-trim verification changed since analysis.".into());
    }
    Ok(())
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EndPlane {
    pub x_at_zero_mm: f64,
    pub dx_dy: f64,
    pub dx_dz: f64,
}
impl EndPlane {
    pub fn x(self, y: f64, z: f64) -> f64 {
        self.x_at_zero_mm + self.dx_dy * y + self.dx_dz * z
    }
    pub(crate) fn plane(self) -> Result<Plane> {
        if ![self.x_at_zero_mm, self.dx_dy, self.dx_dz].iter().all(|v| v.is_finite())
            || self.dx_dy.hypot(self.dx_dz) > MAX_ANGLE_DEG.to_radians().tan() + 1e-9
        {
            return Err("Mitre planes must be finite and at most 65 degrees total inclination from square (including both compound slopes).".into());
        }
        Plane::from_normal(Vec3::new(self.x_at_zero_mm, 0.0, 0.0), Vec3::new(1.0, -self.dx_dy, -self.dx_dz))
            .ok_or("Invalid end plane.".into())
    }
}

pub(crate) fn stock(w: f64, h: f64, tf: f64, tw: f64, r: f64, yl: f64, zl: f64, ends: [EndPlane; 2]) -> Result<kernel::Body> {
    let outline = super::i_profiles::outline(w, h, tf, tw, r)?;
    // Linear end planes have extrema at the section rectangle corners. All four
    // corners are material on I stock. A positive separation excludes crossings.
    for y in [yl, yl + w] {
        for z in [zl, zl + h] {
            if ends[1].x(y, z) - ends[0].x(y, z) <= TOL {
                return Err("Mitre planes cross or leave insufficient stock length.".into());
            }
        }
    }
    loft_outline(&outline, ends, |p| (p.x + yl, p.y + zl))
}

pub(super) fn loft_outline(
    outline: &Loop2,
    ends: [EndPlane; 2],
    section_coordinates: impl Fn(Vec2) -> (f64, f64),
) -> Result<kernel::Body> {
    let mut sections = Vec::new();
    for end in ends {
        let plane = end.plane()?;
        let local = |p: Vec2| {
            let (y, z) = section_coordinates(p);
            plane.to_local(Vec3::new(end.x(y, z), y, z))
        };
        let mut segs = Vec::new();
        for s in &outline.segs {
            match *s {
                Seg2::Line { a, b } => segs.push(Seg2::Line { a: local(a), b: local(b) }),
                Seg2::Arc { center, radius, start, sweep } => {
                    let count = (sweep.abs() / std::f64::consts::FRAC_PI_2).ceil().max(1.0) as usize;
                    for k in 0..count {
                        let t = start + sweep * k as f64 / count as f64;
                        let step = sweep / count as f64;
                        let weight = (step / 2.0).cos();
                        let at = |a: f64| Vec2::new(a.cos(), a.sin());
                        segs.push(Seg2::Conic {
                            a: local(center + at(t) * radius),
                            b: local(center + at(t + step) * radius),
                            apex: local(center + at(t + step / 2.0) * (radius / weight)),
                            w: weight,
                        });
                    }
                }
                _ => return Err("Unsupported stock outline for mitre loft.".into()),
            }
        }
        sections.push((plane, Loop2 { segs }));
    }
    kernel::loft(&sections).map_err(err)
}

pub(crate) type H = [f64; 3];

/// Exact homogeneous controls in a cylinder's perpendicular coordinates. Arc
/// conversion is analytic rational quadratic subdivision, never chord stroking.
pub(crate) fn controls(s: Seg2, map: impl Fn(Vec2) -> Vec2) -> Result<Vec<Vec<H>>> {
    let weighted = |points: Vec<Vec2>, weights: Vec<f64>| -> Result<Vec<H>> {
        points
            .into_iter()
            .zip(weights)
            .map(|(p, w)| {
                let p = map(p);
                if !p.is_finite() || !w.is_finite() || w <= 1e-12 {
                    return Err("Non-finite or non-positive rational curve control.".into());
                }
                Ok([p.x * w, p.y * w, w])
            })
            .collect()
    };
    Ok(match s {
        Seg2::Line { a, b } => vec![weighted(vec![a, b], vec![1.0; 2])?],
        Seg2::Conic { a, apex, b, w } => vec![weighted(vec![a, apex, b], vec![1.0, w, 1.0])?],
        Seg2::Cubic { p0, p1, p2, p3 } => vec![weighted(vec![p0, p1, p2, p3], vec![1.0; 4])?],
        Seg2::Bezier { n, p } => {
            let n = usize::from(n);
            if !(4..=9).contains(&n) {
                return Err("Unsupported curve degree.".into());
            }
            vec![weighted(p[..=n].to_vec(), vec![1.0; n + 1])?]
        }
        Seg2::Arc { center, radius, start, sweep } => {
            if ![center.x, center.y, radius, start, sweep].iter().all(|v| v.is_finite())
                || radius <= 0.0
                || sweep.abs() > std::f64::consts::TAU + 1e-9
            {
                return Err("Invalid circular trim.".into());
            }
            let n = (sweep.abs() / std::f64::consts::FRAC_PI_2).ceil().max(1.0) as usize;
            let mut out = Vec::new();
            for k in 0..n {
                let a = start + sweep * k as f64 / n as f64;
                let step = sweep / n as f64;
                let w = (step / 2.0).cos();
                let at = |t: f64| Vec2::new(t.cos(), t.sin());
                out.push(weighted(
                    vec![center + at(a) * radius, center + at(a + step / 2.0) * (radius / w), center + at(a + step) * radius],
                    vec![1.0, w, 1.0],
                )?);
            }
            out
        }
    })
}
fn choose(n: usize) -> Vec<f64> {
    let mut b = vec![1.0; n + 1];
    for k in 1..=n {
        b[k] = b[k - 1] * (n + 1 - k) as f64 / k as f64;
    }
    b
}
fn product(a: &[f64], b: &[f64]) -> Vec<f64> {
    let (m, n) = (a.len() - 1, b.len() - 1);
    let (am, bn, sum) = (choose(m), choose(n), choose(m + n));
    let mut out = vec![0.0; m + n + 1];
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            out[i + j] += x * y * am[i] * bn[j] / sum[i + j];
        }
    }
    out
}
fn split(c: &[H]) -> (Vec<H>, Vec<H>) {
    let mut row = c.to_vec();
    let mut left = vec![row[0]];
    let mut right = vec![row[row.len() - 1]];
    while row.len() > 1 {
        row = row.windows(2).map(|p| [(p[0][0] + p[1][0]) / 2.0, (p[0][1] + p[1][1]) / 2.0, (p[0][2] + p[1][2]) / 2.0]).collect();
        left.push(row[0]);
        right.push(row[row.len() - 1]);
    }
    right.reverse();
    (left, right)
}
pub(crate) fn point(p: H) -> Vec2 {
    Vec2::new(p[0] / p[2], p[1] / p[2])
}

/// Return monotone angular spans only after whole-span radial Bernstein bounds.
/// Subdivision proves the certificate; it does not replace the curve by points.
pub(crate) fn circle(c: &[H], radius: f64, budget: f64, work: &mut usize) -> Result<Vec<(f64, f64, f64)>> {
    fn check(c: &[H], r: f64, tol: f64, depth: usize, work: &mut usize, out: &mut Vec<(f64, f64, f64)>) -> Result<()> {
        *work = work.checked_sub(c.len() * c.len() * 8).ok_or("Mitre curve certificate exceeded its work budget.")?;
        let (x, y, w): (Vec<_>, Vec<_>, Vec<_>) =
            (c.iter().map(|p| p[0]).collect(), c.iter().map(|p| p[1]).collect(), c.iter().map(|p| p[2]).collect());
        let minw = w.iter().copied().fold(f64::INFINITY, f64::min);
        if minw <= 1e-12 || !minw.is_finite() {
            return Err("Invalid rational weights.".into());
        }
        let (xx, yy, ww) = (product(&x, &x), product(&y, &y), product(&w, &w));
        let residual = xx.iter().zip(&yy).zip(&ww).map(|((a, b), v)| (a + b - r * r * v).abs()).fold(0.0, f64::max);
        let scale = c.iter().map(|p| p[0].abs() + p[1].abs() + r * p[2].abs()).fold(0.0, f64::max).powi(2);
        let roundoff = scale * f64::EPSILON * 1024.0 * (c.len() * c.len()) as f64;
        // |rho²-r²| <= M implies |rho-r| <= M/(r+sqrt(r²-M)).
        // This avoids the older unnecessarily doubled small-error bound.
        let squared = (residual + roundoff) / (minw * minw);
        let radial = if squared < r * r { squared / (r + (r * r - squared).sqrt()) } else { f64::INFINITY };
        let n = (c.len() - 1) as f64;
        let dx: Vec<_> = x.windows(2).map(|v| n * (v[1] - v[0])).collect();
        let dy: Vec<_> = y.windows(2).map(|v| n * (v[1] - v[0])).collect();
        let cross: Vec<_> = product(&x, &dy).iter().zip(product(&y, &dx)).map(|(a, b)| a - b).collect();
        let positive = cross.iter().all(|v| *v > roundoff);
        let negative = cross.iter().all(|v| *v < -roundoff);
        let (a, b) = (point(c[0]), point(c[c.len() - 1]));
        let middle = a + b;
        let half = middle.len() > r * 1e-9 && c.iter().all(|p| point(*p).dot(middle) > roundoff.sqrt());
        let sweep = (a.x * b.y - a.y * b.x).atan2(a.dot(b));
        if radial <= tol && half && ((positive && sweep > 0.0) || (negative && sweep < 0.0)) {
            out.push((a.y.atan2(a.x), sweep, radial));
            return Ok(());
        }
        if depth >= 14 {
            return Err(format!(
                "Trim curve cannot be certified against its cylinder within {tol:.6} mm (radial bound {radial:.6})."
            ));
        }
        let (l, rr) = split(c);
        check(&l, r, tol, depth + 1, work, out)?;
        check(&rr, r, tol, depth + 1, work, out)
    }
    if !radius.is_finite() || radius <= 0.0 || !budget.is_finite() || budget <= 0.0 || !(2..=10).contains(&c.len()) {
        return Err("Invalid curve certificate request.".into());
    }
    let mut out = Vec::new();
    check(c, radius, budget, 0, work, &mut out)?;
    Ok(out)
}
