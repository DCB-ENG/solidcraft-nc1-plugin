//! Bounded analytic plate slice. X/Z are cutting coordinates; thickness is Y.
//! Display meshes select topology only. Export always reads the retained solid.
use super::*;
pub use solidcraft_geom::Seg2 as PlateSegment;
use std::f64::consts::{PI, TAU};
const JOIN: f64 = 1e-7;
pub(crate) const TOL: f64 = 0.002;
const MAX_DIAGONAL_MM: f64 = 3400.0;
const MAX_FACES: usize = 512;
const MAX_EDGES: usize = 2048;

pub(super) fn projection_tolerance(size: f64) -> f64 {
    // Retain the inherited precision for small plates, cap it for sheet sizes.
    ((size * 1e-7).max(1e-9) * 10.0).min(0.0004)
}

pub(super) fn projection_error(size: f64) -> f64 {
    2.0 * projection_tolerance(size) + 1e-8
}

#[derive(Clone, Debug, Serialize)]
pub struct Plate {
    pub region: Region2,
    pub thickness_mm: f64,
    pub origin: Vec3,
    pub length_mm: f64,
    pub width_mm: f64,
}

/// Validate raw NC1 AK/IK rows (X, Q, outgoing radius) and BO rows (X, Q, diameter)
/// in the same analytic plate frame used by export. The returned region keeps
/// the AK/IK curves, while the area accounts for the separately editable BOs.
pub fn nc1_plate_geometry(
    ak: &[[f64; 3]],
    ik: &[(Vec<[f64; 3]>, bool)],
    bo: &[[f64; 3]],
    length: f64,
    width: f64,
) -> Result<(Region2, f64)> {
    if ik.len() + bo.len() > 32 || ak.len() + ik.iter().map(|(rows, _)| rows.len()).sum::<usize>() > 512 {
        return Err("Plate import supports up to 512 contour rows and 32 cut-outs or round holes.".into());
    }
    if !ak.iter().chain(ik.iter().flat_map(|(rows, _)| rows)).chain(bo).flatten().all(|n| n.is_finite())
        || bo.iter().any(|hole| hole[2] <= 0.0)
    {
        return Err("Invalid plate contour coordinates or drill diameter.".into());
    }
    let outer = plate_writer::loop_from_rows(ak)?;
    if outer.signed_area() <= 0.0 {
        return Err("The plate AK outline must be counter-clockwise.".into());
    }
    let holes = ik
        .iter()
        .map(|(rows, strict)| {
            let lp = plate_writer::loop_from_rows(rows)?;
            if *strict && lp.signed_area() >= 0.0 {
                return Err("A plate IK with an explicit u reference must be clockwise.".into());
            }
            Ok(lp.ccw().reversed())
        })
        .collect::<Result<Vec<_>>>()?;
    let mut loops = vec![outer.clone()];
    loops.extend(holes.iter().cloned());
    loops.extend(bo.iter().map(|&[x, q, d]| Loop2::circle(Vec2::new(x, q), d / 2.0)));
    let verified = classify(loops)?;
    if verified.outer.signed_area() != outer.signed_area() {
        return Err("The plate AK must enclose all cut-outs and round holes.".into());
    }
    let (min, max) = bounds(&outer)?;
    if min.len() > TOL || (max.x - min.x - length).abs() > TOL || (max.y - min.y - width).abs() > TOL {
        return Err("Plate header length/width and V-face outline bounds disagree.".into());
    }
    Ok((Region2 { outer, holes }, verified.area()))
}
pub struct PlateConversion {
    body: kernel::Body,
    orientation: Orientation,
}
impl PlateConversion {
    /// Check the same six world frames as the standalone STEP detector. Analytic
    /// solids can share one import; spline certification also checks the frame.
    pub fn detected_step(text: &str) -> Result<Self> {
        let base = if text.to_ascii_uppercase().contains("B_SPLINE_SURFACE") {
            None
        } else {
            Some(Conversion::import_step(text, Orientation::default(), VerificationOptions::default(), false)?.body)
        };
        let mut best = None;
        let mut longest = 0.0;
        let mut errors = Vec::new();
        use Axis::{X, Y, Z};
        for (length_axis, up_axis) in [(X, Z), (X, Y), (Y, Z), (Y, X), (Z, Y), (Z, X)] {
            let orientation = Orientation { length_axis, up_axis };
            let candidate = match &base {
                Some(body) => Self::from_body(body, orientation),
                None => Self::from_step(text, orientation),
            };
            match candidate {
                Ok(plate) => {
                    let length = plate.plate()?.length_mm;
                    if best.is_none() || length > longest + TOL {
                        best = Some(plate);
                        longest = length;
                    }
                }
                Err(e) => errors.push(e),
            }
        }
        best.ok_or_else(|| errors.into_iter().next().unwrap_or_else(|| "No plate frame verified.".into()))
    }
    pub fn from_step(text: &str, orientation: Orientation) -> Result<Self> {
        let c = Conversion::import_step(text, orientation, VerificationOptions::default(), false)?;
        let this = Self { body: c.body, orientation };
        this.plate()?;
        Ok(this)
    }
    pub(crate) fn from_body(body: &kernel::Body, orientation: Orientation) -> Result<Self> {
        let c = Conversion::from_body(body, "Assembly plate".into(), orientation, VerificationOptions::default(), false)?;
        let this = Self { body: c.body, orientation };
        this.plate()?;
        Ok(this)
    }
    pub fn from_dxf(text: &str, options: &DxfOptions) -> Result<Self> {
        let region = super::plate_dxf::read(text, options)?;
        Self::from_region(&region, options.thickness_mm)
    }
    pub(crate) fn from_region(region: &Region2, thickness_mm: f64) -> Result<Self> {
        let body = build(region, thickness_mm, 0.0)?;
        let this = Self { body, orientation: Orientation::default() };
        let measured = this.plate()?;
        // The constructed solid must preserve every selected drawing contour.
        verify::equivalent_plate_regions(&measured.region, &region, projection_error(this.body.size()))?;
        if (measured.region.area() - region.area()).abs() > TOL {
            return Err("DXF construction changed the cutting region.".into());
        }
        Ok(this)
    }
    pub fn plate(&self) -> Result<Plate> {
        extract(&self.body)
    }
    pub fn analyze(&self) -> Result<serde_json::Value> {
        let p = self.plate()?;
        let designation_number = |v: f64| format!("{v:.5}").trim_end_matches('0').trim_end_matches('.').to_string();
        let holes = p
            .region
            .holes
            .iter()
            .filter_map(|h| {
                circle(h).map(|(c, r)| Hole { face: 'v', x_mm: c.x - p.origin.x, y_mm: c.y - p.origin.z, diameter_mm: 2.0 * r })
            })
            .collect::<Vec<_>>();
        Ok(serde_json::json!({
            "family":"PLATE", "orientation":self.orientation, "suggested_profile":format!("PL{}*{}",designation_number(p.thickness_mm),designation_number(p.width_mm)),
            "length_mm":p.length_mm,"height_mm":p.width_mm,"width_mm":p.thickness_mm,
            "wall_mm":p.thickness_mm,"web_mm":p.thickness_mm,"outer_radius_mm":0.0,"inner_radius_mm":0.0,"toe_radius_mm":0.0,
            "holes":holes,"edge_slots":[],"plate":p,
            "projection_bound_mm":projection_error(self.body.size()),
            "internal_contours":p.region.holes.iter().filter(|h|circle(h).is_none()).count(),
            "working_faces":[FaceGuide{face:'v', q_direction:Vec3::Z, point:Vec3::new(p.origin.x+p.length_mm/2.0,p.origin.y,p.origin.z+p.width_mm/2.0),origin:p.origin,view:'v',x_reversed:false,machining:true}],
            "verification":"Plate: every analytic surface and complete line/arc trim boundary compared in both directions at 0.002 mm. NC1 uses 2–5 decimal places as needed in fixed columns, then verifies actual rounded geometry within the same budget. ProCAM plate acceptance outstanding."
        }))
    }
    pub fn preview(&self) -> Result<serde_json::Value> {
        let mesh = self.body.tessellate(0.1).map_err(err)?;
        if mesh.positions.len() > 250_000 {
            return Err("Plate preview exceeds mesh budget.".into());
        }
        Ok(serde_json::json!({"positions":mesh.positions,"triangles":mesh.triangles,"bounds":mesh.bounds()}))
    }
    pub fn export(&self, options: &ExportOptions) -> Result<String> {
        self.export_with_features(options, &marking::ExportFeatures::default())
    }
    pub fn export_with_features(&self, options: &ExportOptions, features: &marking::ExportFeatures) -> Result<String> {
        let p = self.plate()?;
        let mut last_error = String::new();
        // Decimal numbers are free-format in DSTV 7. Keep the workshop field
        // boundaries and legacy bytes where two decimals suffice. Increase only
        // numeric precision; never relax the total 0.002 mm comparison budget.
        for precision in 2..=5 {
            let text = if features.shaped_holes {
                super::plate_writer::write_precision_features(&p, options, precision, true)?
            } else if precision == 2 {
                super::plate_writer::write(&p, options)?
            } else {
                super::plate_writer::write_precision(&p, options, precision)?
            };
            match self.verify_output(&p, &text) {
                Ok(()) => {
                    let guide = FaceGuide {
                        face: 'v',
                        origin: p.origin,
                        point: p.origin,
                        view: 'v',
                        x_reversed: false,
                        q_direction: Vec3::Z,
                        machining: true,
                    };
                    return marking::append(text, &self.body, &[guide], &features.markings);
                }
                Err(error) => last_error = error,
            }
        }
        Err(format!("Plate NC1 cannot preserve this geometry at 2–5 decimal places: {last_error}"))
    }
    pub(super) fn verify_output(&self, p: &Plate, text: &str) -> Result<()> {
        // Decode the actual rounded records, not a parallel unrounded metadata copy.
        let decoded_plate = super::plate_writer::decode(text)?;
        let decoded = build(&decoded_plate.region, decoded_plate.thickness_mm, 0.0)?;
        let source = kernel::transform(&self.body, -p.origin, Vec3::ZERO, Vec3::Z, 0.0).map_err(err)?;
        if self.body.size() > 400.0 || self.body.face_count() > 256 || self.body.edge_count() > 1024 {
            return verify_prism_output(&source, &decoded, &decoded_plate, p.thickness_mm);
        }
        // Canonical extrusion is toward +Y; v starts at the minimum Y.
        verify::equivalent_plate(&source, &decoded).map_err(|e| format!("Rounded NC1 plate verification failed: {e}"))?;
        Ok(())
    }
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct DxfOptions {
    /// Explicit operator confirmation; must agree with $INSUNITS if present.
    pub units: String,
    /// Legacy single-layer input, mutually exclusive with cutting_layers.
    #[serde(default)]
    pub cutting_layer: String,
    /// Exact, explicitly selected layer names. Every selected layer must exist.
    #[serde(default)]
    pub cutting_layers: Vec<String>,
    pub thickness_mm: f64,
}
impl DxfOptions {
    pub(crate) fn layers(&self) -> Result<Vec<&str>> {
        let layers = if self.cutting_layers.is_empty() {
            vec![self.cutting_layer.as_str()]
        } else {
            if !self.cutting_layer.is_empty() {
                return Err("Specify cutting_layer or cutting_layers, not both.".into());
            }
            self.cutting_layers.iter().map(String::as_str).collect()
        };
        if layers.len() > 16 || layers.iter().any(|s| s.trim().is_empty() || s.len() > 255 || !s.is_ascii()) {
            return Err("Select 1–16 exact, nonempty ASCII cutting layer names.".into());
        }
        if layers.iter().enumerate().any(|(i, s)| layers[..i].contains(s)) {
            return Err("Duplicate selected DXF cutting layer.".into());
        }
        Ok(layers)
    }
}
pub(crate) fn build(region: &Region2, t: f64, y0: f64) -> Result<kernel::Body> {
    if !t.is_finite() || !(0.1..=200.0).contains(&t) {
        return Err("Plate thickness must be 0.1–200 mm.".into());
    }
    let plane = Plane::new(Vec3::new(0.0, y0, 0.0), Vec3::X, Vec3::Z).ok_or("Invalid plate plane")?;
    let mut bodies = kernel::extrude(&plane, &[region.clone()], -t, 0.0).map_err(err)?;
    if bodies.len() != 1 {
        return Err("Plate construction must make exactly one solid.".into());
    }
    Ok(bodies.remove(0))
}
fn extract(body: &kernel::Body) -> Result<Plate> {
    let bb = body.outline_bounds();
    let t = bb.max.y - bb.min.y;
    if body.size() > MAX_DIAGONAL_MM {
        return Err(format!("Plate diagonal {:.3} mm exceeds the {MAX_DIAGONAL_MM} mm limit.", body.size()));
    }
    if body.face_count() > MAX_FACES || body.edge_count() > MAX_EDGES {
        return Err(format!(
            "Plate complexity is {} faces / {} edges; limits are {MAX_FACES} faces / {MAX_EDGES} edges.",
            body.face_count(),
            body.edge_count()
        ));
    }
    let issues = body.validity();
    if !issues.is_empty() {
        return Err(format!("Invalid plate solid: {}", issues.join("; ")));
    }
    if !(0.1..=200.0).contains(&t) || t >= (bb.max.x - bb.min.x).min(bb.max.z - bb.min.z) {
        return Err(
            "Select plate X and up axes in its broad face; thickness must be 0.1–200 mm and smaller than both face spans.".into(),
        );
    }
    let mut caps = Vec::new();
    for f in 0..body.face_count() {
        match kernel::face_surface(body, f) {
            Some(kernel::FaceSurface::Plane { normal, point }) => {
                let n = Vec3::from(normal);
                if n.y.abs() > 1.0 - 1e-9 {
                    if (point.y - bb.min.y).abs() < JOIN || (point.y - bb.max.y).abs() < JOIN {
                        caps.push((f, point.y));
                    } else {
                        return Err("Intermediate planar face: blind pocket or nonconstant plate thickness.".into());
                    }
                } else if n.y.abs() > 1e-9 {
                    return Err("Bevel or oblique plate machining is unsupported.".into());
                }
            }
            Some(kernel::FaceSurface::Cylinder { axis, .. }) if Vec3::from(axis).y.abs() > 1.0 - 1e-9 => {}
            _ => return Err("Plate accepts only square planar sides and thickness-axis cylinders; unsupported surface.".into()),
        }
    }
    // Split coplanar caps are deliberately refused in this bounded first slice.
    if caps.len() != 2 || (caps[0].1 - caps[1].1).abs() < TOL {
        return Err("Plate needs exactly two unsplit parallel broad faces.".into());
    }
    let face = caps.iter().min_by(|a, b| a.1.total_cmp(&b.1)).ok_or("Missing plate face")?.0;
    let region = cap_region(body, face)?;
    let reconstructed = build(&region, t, bb.min.y)?;
    verify::equivalent_plate(body, &reconstructed)?;
    // Analytic extrema, never tessellation bounds, set the NC1 rectangle.
    let (min, max) = bounds(&region.outer)?;
    Ok(Plate {
        region,
        thickness_mm: t,
        origin: Vec3::new(min.x, bb.min.y, min.y),
        length_mm: max.x - min.x,
        width_mm: max.y - min.y,
    })
}
fn cap_region(body: &kernel::Body, face: usize) -> Result<Region2> {
    let mesh = body.tessellate(0.02).map_err(err)?;
    let indices =
        mesh.edge_faces.iter().enumerate().filter(|(_, fs)| fs.contains(&(face as u32))).map(|(i, _)| i).collect::<Vec<_>>();
    if indices.is_empty() {
        return Err("Plate has no cap boundary.".into());
    }
    let mut segments = Vec::new();
    let cutting_plane = Plane::new(Vec3::ZERO, Vec3::X, Vec3::Z).ok_or("Invalid cutting plane")?;
    for edge in body.planar_edges_with_tolerance(&cutting_plane, &indices, projection_tolerance(body.size())) {
        segments.extend(edge.ok_or("Plate cap edge has no whole-curve analytic projection.")?);
    }
    classify(chain(segments)?)
}
/// On large or dense plates, quantisation can change an extended side plane
/// far outside its finite patch without changing the cutting curve.
/// Certify a strict prism, then compare BOTH original cap boundaries directly
/// with the actual decoded NC1. Every side support must span the thickness;
/// the import/current-solid reconstruction check remains mandatory in plate().
fn verify_prism_output(source: &kernel::Body, decoded: &kernel::Body, nc1: &Plate, thickness: f64) -> Result<()> {
    const AXIAL_ERROR: f64 = 1e-7;
    let bb = source.outline_bounds();
    let mut caps = Vec::new();
    for f in 0..source.face_count() {
        match kernel::face_surface(source, f) {
            Some(kernel::FaceSurface::Plane { normal, point }) => {
                let n = Vec3::from(normal);
                if n.x.abs() < 1e-12 && n.z.abs() < 1e-12 && (n.y.abs() - 1.0).abs() < 1e-12 {
                    if point.y.abs() > AXIAL_ERROR && (point.y - thickness).abs() > AXIAL_ERROR {
                        return Err("Plate has an intermediate cap; NC1 blocked.".into());
                    }
                    caps.push((f, point.y));
                } else if n.y.abs() >= 1e-12 {
                    return Err("Plate requires strictly square through-thickness sides.".into());
                }
            }
            Some(kernel::FaceSurface::Cylinder { axis, .. }) => {
                let a = Vec3::from(axis);
                if a.x.abs() >= 1e-12 || a.z.abs() >= 1e-12 || (a.y.abs() - 1.0).abs() >= 1e-12 {
                    return Err("Plate requires thickness-axis cylindrical cuts.".into());
                }
            }
            _ => return Err("Unsupported plate surface; NC1 blocked.".into()),
        }
    }
    if caps.len() != 2
        || (caps[0].1 - caps[1].1).abs() < thickness - AXIAL_ERROR
        || bb.min.y.abs() > AXIAL_ERROR
        || (bb.max.y - thickness).abs() > AXIAL_ERROR
    {
        return Err("Plate requires exactly two opposing full-thickness caps.".into());
    }
    if !source.validity().is_empty() || !decoded.validity().is_empty() {
        return Err("Plate comparison requires valid closed solids.".into());
    }
    // One total budget: both whole-curve projection bounds, axial certificate,
    // thickness rounding, then additive centre/radius/endpoint curve errors.
    let projection =
        projection_error(source.size()) + projection_error(decoded.size()) + AXIAL_ERROR + (nc1.thickness_mm - thickness).abs();
    for (f, _) in caps {
        verify::equivalent_plate_regions(&cap_region(source, f)?, &nc1.region, projection)
            .map_err(|e| format!("Rounded plate cap comparison failed: {e}"))?;
    }
    // The decoded solid must itself pass complete support/trim reconstruction.
    let measured = extract(decoded)?;
    verify::equivalent_plate_regions(&measured.region, &nc1.region, projection_error(decoded.size()))?;
    Ok(())
}
pub(crate) fn split(s: Seg2) -> Result<Vec<Seg2>> {
    if [s.start(), s.end()].iter().any(|p| !p.is_finite() || p.x.abs() > 100_000.0 || p.y.abs() > 100_000.0) {
        return Err("Plate cutting coordinates must be finite and within 100 m of the origin.".into());
    }
    match s {
        Seg2::Line { a, b } if a.is_finite() && b.is_finite() && a.dist(b) > JOIN => Ok(vec![s]),
        Seg2::Arc { center, radius, start, sweep }
            if center.is_finite()
                && radius.is_finite()
                && radius > JOIN
                && start.is_finite()
                && sweep.is_finite()
                && sweep.abs() > 1e-10
                && sweep.abs() <= TAU + 1e-8 =>
        {
            let n = (sweep.abs() / PI - 1e-10).ceil().max(1.0) as usize;
            Ok((0..n)
                .map(|i| Seg2::Arc { center, radius, start: start + sweep * i as f64 / n as f64, sweep: sweep / n as f64 })
                .collect())
        }
        _ => Err("Degenerate, nonfinite or unsupported plate curve (only lines and circular arcs).".into()),
    }
}
pub(crate) fn chain(segments: Vec<Seg2>) -> Result<Vec<Loop2>> {
    let mut remaining = Vec::new();
    for s in segments {
        remaining.extend(split(s)?);
    }
    if remaining.len() > 512 {
        return Err("Plate exceeds 512 line/arc spans.".into());
    }
    let mut loops = Vec::new();
    while let Some(first) = remaining.pop() {
        let mut segs = vec![first];
        loop {
            let end = segs.last().ok_or("Empty loop")?.end();
            if end.dist(first.start()) < JOIN {
                break;
            }
            let candidates = remaining
                .iter()
                .enumerate()
                .filter_map(|(i, s)| {
                    if s.start().dist(end) < JOIN {
                        Some((i, false))
                    } else if s.end().dist(end) < JOIN {
                        Some((i, true))
                    } else {
                        None
                    }
                })
                .collect::<Vec<_>>();
            if candidates.len() != 1 {
                return Err("Gap, branch or ambiguous plate boundary; no automatic gap closing.".into());
            }
            let (i, reverse) = candidates[0];
            let s = remaining.remove(i);
            segs.push(if reverse { s.reversed() } else { s });
        }
        loops.push(Loop2 { segs });
    }
    Ok(loops)
}
pub(crate) fn bounds(lp: &Loop2) -> Result<(Vec2, Vec2)> {
    let mut pts = Vec::new();
    for s in &lp.segs {
        pts.extend([s.start(), s.end()]);
        if let Seg2::Arc { center, radius, .. } = *s {
            for a in [0.0, PI / 2.0, PI, 3.0 * PI / 2.0] {
                let p = center + Vec2::from_angle(a) * radius;
                if on(*s, p, JOIN) {
                    pts.push(p);
                }
            }
        }
    }
    let min =
        Vec2::new(pts.iter().map(|p| p.x).fold(f64::INFINITY, f64::min), pts.iter().map(|p| p.y).fold(f64::INFINITY, f64::min));
    let max = Vec2::new(
        pts.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max),
        pts.iter().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max),
    );
    if !min.is_finite() || !max.is_finite() {
        return Err("Empty plate bounds".into());
    }
    Ok((min, max))
}
pub(crate) fn circle(lp: &Loop2) -> Option<(Vec2, f64)> {
    let Seg2::Arc { center, radius, .. } = *lp.segs.first()? else {
        return None;
    };
    let mut total = 0.0;
    for s in &lp.segs {
        match *s {
            Seg2::Arc { center: c, radius: r, sweep, .. } if c.dist(center) < JOIN && (r - radius).abs() < JOIN => total += sweep,
            _ => return None,
        }
    }
    ((total.abs() - TAU).abs() < 1e-7).then_some((center, radius))
}
fn on(s: Seg2, p: Vec2, tol: f64) -> bool {
    match s {
        Seg2::Line { a, b } => {
            let d = b - a;
            let u = (p - a).dot(d) / d.dot(d);
            u >= -tol / d.len() && u <= 1.0 + tol / d.len() && (p - a - d * u).len() <= tol
        }
        Seg2::Arc { center, radius, start, sweep } => {
            let v = p - center;
            let a = v.y.atan2(v.x);
            let d = if sweep > 0.0 { (a - start).rem_euclid(TAU) } else { (start - a).rem_euclid(TAU) };
            (v.len() - radius).abs() <= tol && (d <= sweep.abs() + tol / radius || TAU - d < tol / radius)
        }
        _ => false,
    }
}
fn intersections(a: Seg2, b: Seg2) -> Vec<Vec2> {
    let mut pts = Vec::new();
    match (a, b) {
        (Seg2::Line { a: p, b: q }, Seg2::Line { a: r, b: s }) => {
            let d = q - p;
            let e = s - r;
            let k = d.cross(e);
            if k.abs() > 1e-12 {
                pts.push(p + d * ((r - p).cross(e) / k));
            } else if (r - p).cross(d).abs() < JOIN * d.len() {
                pts.extend([p, q, r, s, (p + q) / 2.0, (r + s) / 2.0]);
            }
        }
        (Seg2::Line { a: p, b: q }, Seg2::Arc { center, radius, .. }) => {
            let d = q - p;
            let v = p - center;
            let aa = d.dot(d);
            let bb = 2.0 * v.dot(d);
            let disc = bb * bb - 4.0 * aa * (v.dot(v) - radius * radius);
            if disc >= -1e-9 {
                for s in [-1.0, 1.0] {
                    pts.push(p + d * ((-bb + s * disc.max(0.0).sqrt()) / (2.0 * aa)));
                }
            }
        }
        (Seg2::Arc { .. }, Seg2::Line { .. }) => return intersections(b, a),
        (Seg2::Arc { center: c, radius: r, .. }, Seg2::Arc { center: d, radius: s, .. }) => {
            let delta = d - c;
            let len = delta.len();
            if len < JOIN && (r - s).abs() < JOIN {
                pts.extend([a.start(), a.end(), b.start(), b.end(), a.point_at(0.5), b.point_at(0.5)]);
            } else if len > JOIN && len <= r + s + JOIN && len >= (r - s).abs() - JOIN {
                let x = (r * r - s * s + len * len) / (2.0 * len);
                let h = (r * r - x * x).max(0.0).sqrt();
                let v = delta / len;
                pts.extend([c + v * x + v.perp() * h, c + v * x - v.perp() * h]);
            }
        }
        _ => {}
    }
    pts.into_iter().filter(|p| on(a, *p, JOIN) && on(b, *p, JOIN)).collect()
}
fn point_distance(s: Seg2, p: Vec2) -> f64 {
    let mut d = p.dist(s.start()).min(p.dist(s.end()));
    match s {
        Seg2::Line { a, b } => {
            let v = b - a;
            let u = ((p - a).dot(v) / v.dot(v)).clamp(0.0, 1.0);
            d = d.min(p.dist(a + v * u));
        }
        Seg2::Arc { center, radius, .. } => {
            let v = p - center;
            if v.len() > 1e-12 {
                let q = center + v / v.len() * radius;
                if on(s, q, 1e-7) {
                    d = d.min((v.len() - radius).abs());
                }
            }
        }
        _ => {}
    }
    d
}
pub(crate) fn separation(a: Seg2, b: Seg2) -> f64 {
    if !intersections(a, b).is_empty() {
        return 0.0;
    }
    let mut d = point_distance(a, b.start())
        .min(point_distance(a, b.end()))
        .min(point_distance(b, a.start()))
        .min(point_distance(b, a.end()));
    match (a, b) {
        (Seg2::Line { a: p, b: q }, Seg2::Arc { center, radius, .. }) => {
            let v = (q - p) / (q - p).len();
            for sign in [-1.0, 1.0] {
                let x = center + v.perp() * radius * sign;
                if on(b, x, 1e-7) {
                    d = d.min(point_distance(a, x));
                }
            }
        }
        (Seg2::Arc { .. }, Seg2::Line { .. }) => return separation(b, a),
        (Seg2::Arc { center: c, radius: r, .. }, Seg2::Arc { center: e, radius: s, .. }) => {
            let v = e - c;
            if v.len() > 1e-12 {
                let v = v / v.len();
                for u in [-1.0, 1.0] {
                    for w in [-1.0, 1.0] {
                        let p = c + v * r * u;
                        let q = e + v * s * w;
                        if on(a, p, 1e-7) && on(b, q, 1e-7) {
                            d = d.min(p.dist(q));
                        }
                    }
                }
            } else {
                d = d.min((r - s).abs());
            }
        }
        _ => {}
    }
    d
}
pub(crate) fn classify(mut loops: Vec<Loop2>) -> Result<Region2> {
    classify_bounded(&mut loops, MAX_DIAGONAL_MM)
}
pub(crate) fn classify_section(mut loops: Vec<Loop2>) -> Result<Region2> {
    classify_bounded(&mut loops, 10000.0)
}
fn validate_loops(loops: &[Loop2], max_loops: usize) -> Result<()> {
    if loops.is_empty() || loops.len() > max_loops {
        return Err(format!("Plate drawing needs 1–{max_loops} closed loops."));
    }
    // Exact analytic intersections. No approximation is used to produce NC1 curves.
    for (i, lp) in loops.iter().enumerate() {
        if !lp.is_closed(JOIN) || lp.signed_area().abs() < 0.01 {
            return Err("Open or zero-area plate loop.".into());
        }
        for (j, a) in lp.segs.iter().enumerate() {
            for (k, b) in lp.segs.iter().enumerate().skip(j + 1) {
                let adjacent = k == j + 1 || (j == 0 && k == lp.segs.len() - 1);
                for p in intersections(*a, *b) {
                    if !adjacent
                        || ![a.start(), a.end()].iter().any(|q| q.dist(p) < JOIN)
                        || ![b.start(), b.end()].iter().any(|q| q.dist(p) < JOIN)
                    {
                        return Err("Self-intersecting or overlapping plate loop.".into());
                    }
                }
            }
        }
        for other in loops.iter().skip(i + 1) {
            for a in &lp.segs {
                for b in &other.segs {
                    if separation(*a, *b) < 0.01 {
                        return Err("Touching/intersecting plate loops or less than 0.01 mm clearance.".into());
                    }
                }
            }
        }
    }
    Ok(())
}
fn classify_bounded(loops: &mut Vec<Loop2>, limit: f64) -> Result<Region2> {
    validate_loops(loops, 33)?;
    loops.sort_by(|a, b| b.signed_area().abs().total_cmp(&a.signed_area().abs()));
    let outer = loops.remove(0).ccw();
    for (i, h) in loops.iter().enumerate() {
        if !outer.contains(h.segs[0].start()) {
            return Err("Multiple external plate outlines are unsupported.".into());
        }
        for o in loops.iter().skip(i + 1) {
            if h.contains(o.segs[0].start()) || o.contains(h.segs[0].start()) {
                return Err("Nested plate contours/islands are ambiguous and unsupported.".into());
            }
        }
    }
    let region = Region2 { outer, holes: loops.drain(..).map(|h| h.ccw().reversed()).collect() };
    let (min, max) = bounds(&region.outer)?;
    if (max - min).len() > limit {
        return Err(format!("Outline exceeds the {limit} mm outline budget."));
    }
    Ok(region)
}

// Partition only after the same analytic intersection/clearance checks used by
// a single plate. Containment depth greater than one is never guessed as stock.
pub(crate) fn classify_parts(loops: Vec<Loop2>) -> Result<Vec<Region2>> {
    validate_loops(&loops, 128)?;
    let parents = loops
        .iter()
        .enumerate()
        .map(|(i, lp)| {
            loops
                .iter()
                .enumerate()
                .filter_map(|(j, other)| (i != j && other.contains(lp.segs[0].start())).then_some(j))
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    if parents.iter().any(|p| p.len() > 1) {
        return Err("Nested plate contours/islands are ambiguous and unsupported.".into());
    }
    let mut roots = parents.iter().enumerate().filter_map(|(i, p)| p.is_empty().then_some(i)).collect::<Vec<_>>();
    if roots.is_empty() || roots.len() > 16 {
        return Err("DXF batch requires 1–16 separate outer profiles.".into());
    }
    let boxes = loops.iter().map(bounds).collect::<Result<Vec<_>>>()?;
    roots.sort_by(|a, b| {
        boxes[*a]
            .0
            .x
            .total_cmp(&boxes[*b].0.x)
            .then(boxes[*a].0.y.total_cmp(&boxes[*b].0.y))
            .then(boxes[*a].1.x.total_cmp(&boxes[*b].1.x))
    });
    roots
        .iter()
        .enumerate()
        .map(|(ordinal, root)| {
            let mut part = vec![loops[*root].clone()];
            for (i, p) in parents.iter().enumerate() {
                if p.as_slice() == [*root] {
                    part.push(loops[i].clone());
                }
            }
            classify(part).map_err(|e| format!("Part {}: {e}", ordinal + 1))
        })
        .collect()
}

#[cfg(feature = "browser")]
#[wasm_bindgen]
pub struct BrowserPlate {
    inner: PlateConversion,
}
/// Independent analytic preview fixtures, also available to the native probe.
pub fn sample(kind: &str, dxf: bool) -> Result<String> {
    let outer = if kind == "PLATE_ARC" {
        Loop2 {
            segs: vec![
                Seg2::Line { a: Vec2::ZERO, b: Vec2::new(150.0, 0.0) },
                Seg2::Arc { center: Vec2::new(150.0, 50.0), radius: 50.0, start: -PI / 2.0, sweep: PI },
                Seg2::Line { a: Vec2::new(150.0, 100.0), b: Vec2::new(0.0, 100.0) },
                Seg2::Line { a: Vec2::new(0.0, 100.0), b: Vec2::ZERO },
            ],
        }
    } else {
        Loop2::polygon(&[Vec2::ZERO, Vec2::new(200.0, 0.0), Vec2::new(200.0, 100.0), Vec2::new(0.0, 100.0)])
    };
    let holes = if kind == "PLATE_CUTOUT" {
        vec![
            Loop2::polygon(&[Vec2::new(40.0, 30.0), Vec2::new(90.0, 30.0), Vec2::new(90.0, 65.0), Vec2::new(40.0, 65.0)])
                .reversed(),
        ]
    } else {
        vec![Loop2::circle(Vec2::new(40.0, 30.0), 8.0).reversed()]
    };
    let region = Region2 { outer, holes };
    if !dxf {
        return kernel::step_export(&[&build(&region, 10.0, 0.0)?], "Independent analytic plate; TEST ONLY").map_err(err);
    }
    let mut text = "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n".to_string();
    for lp in std::iter::once(&region.outer).chain(&region.holes) {
        if let Some((c, r)) = circle(lp) {
            text += &format!("0\nCIRCLE\n8\nCUT\n10\n{}\n20\n{}\n40\n{r}\n", c.x, c.y);
            continue;
        }
        for s in &lp.segs {
            match *s {
                Seg2::Line { a, b } => text += &format!("0\nLINE\n8\nCUT\n10\n{}\n20\n{}\n11\n{}\n21\n{}\n", a.x, a.y, b.x, b.y),
                Seg2::Arc { center, radius, start, sweep } => {
                    let (a, b) = if sweep > 0.0 { (start, start + sweep) } else { (start + sweep, start) };
                    text += &format!(
                        "0\nARC\n8\nCUT\n10\n{}\n20\n{}\n40\n{radius}\n50\n{}\n51\n{}\n",
                        center.x,
                        center.y,
                        a.to_degrees(),
                        b.to_degrees()
                    );
                }
                _ => return Err("Unsupported sample curve".into()),
            }
        }
    }
    text += "0\nENDSEC\n0\nEOF\n";
    Ok(text)
}
#[cfg(feature = "browser")]
#[wasm_bindgen]
pub fn browser_plate_sample(kind: &str, dxf: bool) -> std::result::Result<String, JsValue> {
    sample(kind, dxf).map_err(|e| JsValue::from_str(&e))
}
#[cfg(feature = "browser")]
#[wasm_bindgen]
impl BrowserPlate {
    pub fn step(text: &str, orientation_json: &str) -> std::result::Result<BrowserPlate, JsValue> {
        let orientation = serde_json::from_str(orientation_json).map_err(|e| JsValue::from_str(&e.to_string()))?;
        PlateConversion::from_step(text, orientation).map(|inner| Self { inner }).map_err(|e| JsValue::from_str(&e))
    }
    pub fn dxf(text: &str, options_json: &str) -> std::result::Result<BrowserPlate, JsValue> {
        let options = serde_json::from_str(options_json).map_err(|e| JsValue::from_str(&e.to_string()))?;
        PlateConversion::from_dxf(text, &options).map(|inner| Self { inner }).map_err(|e| JsValue::from_str(&e))
    }
    pub fn analyze(&self) -> std::result::Result<String, JsValue> {
        self.inner.analyze().and_then(|v| serde_json::to_string(&v).map_err(err)).map_err(|e| JsValue::from_str(&e))
    }
    pub fn preview(&self) -> std::result::Result<String, JsValue> {
        self.inner.preview().and_then(|v| serde_json::to_string(&v).map_err(err)).map_err(|e| JsValue::from_str(&e))
    }
    pub fn export_nc1(&self, options_json: &str) -> std::result::Result<String, JsValue> {
        let (options, features) = marking::parse_export_request(options_json).map_err(|e| JsValue::from_str(&e))?;
        self.inner.export_with_features(&options, &features).map_err(|e| JsValue::from_str(&e))
    }
}
