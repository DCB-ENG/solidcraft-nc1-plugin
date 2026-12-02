//! Bounded four-face RHS/SHS external-profile contract for the confirmed
//! Fusion/ProCAM route. This describes projected exterior cutting envelopes;
//! it is not a bevel-aware reconstruction of the machined end-wall solid.
use super::*;
use kernel::{Body, FaceSurface};
use mitre_geometry::{EndPlane, MitreInfo};
const STOCK: f64 = 0.002;
const STROKE: f64 = 0.025;
const PLANAR_END_COMPACTION: f64 = 0.15;
const JOIN: f64 = 0.002;
const ROUND: f64 = 0.008;
pub const PROFILE_TOLERANCE: f64 = 0.25;
pub(crate) type TubeBevels = [[[f64; 2]; 5]; 4];

#[derive(Clone, Debug, Serialize)]
pub struct StockFrame {
    pub length: Vec3,
    pub transverse: Vec3,
    pub up: Vec3,
}
impl StockFrame {
    pub(crate) fn matrix(&self) -> [[f64; 4]; 4] {
        let (x, y, z) = (self.length, self.transverse, self.up);
        [[x.x, y.x, z.x, 0.0], [x.y, y.y, z.y, 0.0], [x.z, y.z, z.z, 0.0], [0.0, 0.0, 0.0, 1.0]]
    }
}
#[derive(Clone, Debug, Serialize)]
pub struct TubeProfiles {
    pub datum: Vec3,
    pub tolerance_mm: f64,
    pub projection_bound_mm: f64,
    pub carrier_bound_mm: f64,
    pub stroke_bound_mm: f64,
    pub rounding_bound_mm: f64,
    pub end_face_count: usize,
    pub contract: String,
    #[serde(skip)]
    simple_planar_ends: bool,
    #[serde(skip)]
    header_ends: Option<[EndPlane; 2]>,
}
fn principal(n: Vec3, i: usize) -> bool {
    at(n, i).abs() > 1.0 - 1e-9
}
fn at(p: Vec3, i: usize) -> f64 {
    match i {
        0 => p.x,
        1 => p.y,
        _ => p.z,
    }
}
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < STOCK
}
fn unique(v: &mut Vec<f64>) {
    v.sort_by(f64::total_cmp);
    v.dedup_by(|a, b| near(*a, *b));
}
fn positive(v: Vec3) -> Vec3 {
    let sign = [v.z, v.y, v.x].into_iter().find(|v| v.abs() > 1e-6).unwrap_or(1.0).signum();
    v * sign
}

/// Directions only propose a frame. Eight constant-wall stock supports, complete
/// projected trims and end topology must still pass analyze before any export.
pub(crate) fn alignment(body: &Body) -> Result<Option<StockFrame>> {
    if body.face_count() > 128 {
        return Ok(None);
    }
    let nonprincipal = (0..body.face_count()).any(|f| match kernel::face_surface(body, f) {
        Some(FaceSurface::Cylinder { axis, .. }) => ![0, 1, 2].into_iter().any(|i| principal(axis.into(), i)),
        Some(FaceSurface::Plane { normal, .. }) => ![0, 1, 2].into_iter().any(|i| principal(normal.into(), i)),
        _ => false,
    });
    if !nonprincipal {
        return Ok(None);
    }
    let mut groups: Vec<(Vec3, usize)> = vec![];
    for f in 0..body.face_count() {
        if let Some(FaceSurface::Cylinder { axis, .. }) = kernel::face_surface(body, f) {
            let a: Vec3 = axis.into();
            if let Some(g) = groups.iter_mut().find(|g| g.0.dot(a).abs() > 1.0 - 1e-9) {
                g.1 += 1;
            } else {
                groups.push((a, 1));
            }
        }
    }
    let mut candidates = vec![];
    for (mut x, count) in groups {
        if count < 8 {
            continue;
        }
        if [x.x, x.y, x.z].into_iter().find(|v| v.abs() > 1e-6).unwrap_or(1.0) < 0.0 {
            x = -x;
        }
        let mut sides: Vec<(Vec3, Vec<f64>)> = vec![];
        for f in 0..body.face_count() {
            if let Some(FaceSurface::Plane { normal, point }) = kernel::face_surface(body, f) {
                let n: Vec3 = normal.into();
                if n.dot(x).abs() > 1e-8 {
                    continue;
                }
                let n = positive(n);
                if let Some(g) = sides.iter_mut().find(|g| g.0.dot(n) > 1.0 - 1e-9) {
                    g.1.push(point.dot(n));
                } else {
                    sides.push((n, vec![point.dot(n)]));
                }
            }
        }
        for g in &mut sides {
            unique(&mut g.1);
        }
        sides.retain(|(_, p)| p.len() == 4 && near(p[1] - p[0], p[3] - p[2]) && p[1] - p[0] > 0.1);
        for (i, (a, p)) in sides.iter().enumerate() {
            for (b, q) in sides.iter().skip(i + 1) {
                if a.dot(*b).abs() > 1e-8 || !near(p[1] - p[0], q[1] - q[0]) {
                    continue;
                }
                let z = if p[3] - p[0] >= q[3] - q[0] { *a } else { *b };
                candidates.push(StockFrame { length: x, transverse: z.cross(x), up: z });
            }
        }
    }
    if candidates.len() > 1 {
        return Err("Ambiguous rectangular-tube stock frame; no NC1 generated.".into());
    }
    Ok(candidates.pop())
}

struct Section {
    w: f64,
    h: f64,
    t: f64,
    r: f64,
    yl: f64,
    zl: f64,
    outer: Vec<(usize, Vec<char>)>,
    inner: Vec<usize>,
    cuts: Vec<usize>,
}
fn section(body: &Body) -> Result<Option<Section>> {
    let mut levels = [vec![], vec![]];
    for f in 0..body.face_count() {
        if let Some(FaceSurface::Plane { normal, point }) = kernel::face_surface(body, f) {
            for i in 1..=2 {
                if principal(normal.into(), i) {
                    levels[i - 1].push(at(point, i));
                }
            }
        }
    }
    for p in &mut levels {
        unique(p);
    }
    let (yp, zp) = (&levels[0], &levels[1]);
    if yp.len() != 4 || zp.len() != 4 {
        return Ok(None);
    }
    let (yl, yh, zl, zh) = (yp[0], yp[3], zp[0], zp[3]);
    let (w, h, t) = (yh - yl, zh - zl, yp[1] - yl);
    if !(0.1..=100.0).contains(&t)
        || w > 3000.0
        || h > 3000.0
        || w.min(h) <= 2.0 * t
        || ![yh - yp[2], zp[1] - zl, zh - zp[2]].into_iter().all(|v| near(v, t))
    {
        return Ok(None);
    }
    let mesh = body.tessellate(0.02).map_err(err)?;
    let mut cylinders = vec![];
    for f in 0..body.face_count() {
        if let Some(FaceSurface::Cylinder { axis, .. }) = kernel::face_surface(body, f) {
            if principal(axis.into(), 0) {
                cylinders.push(kernel::cylinder_face(body, &mesh, f).ok_or("Cannot measure tube support.")?);
            }
        }
    }
    let mut radii: Vec<_> = cylinders.iter().filter(|c| !c.internal).map(|c| c.radius).collect();
    unique(&mut radii);
    if radii.len() != 1 || cylinders.iter().filter(|c| c.internal).count() < 4 || cylinders.len() < 8 {
        return Ok(None);
    }
    let r = radii[0];
    let ri = r - t;
    if ri <= 0.0 || r >= w.min(h) / 2.0 {
        return Err("Tube profiling requires matched positive inner/outer corner radii.".into());
    }
    let mut outer = vec![];
    let mut inner = vec![];
    let mut cuts = vec![];
    let mut corners = [[false; 4]; 2];
    let mut flats = [[false; 4]; 2];
    for f in 0..body.face_count() {
        match kernel::face_surface(body, f) {
            Some(FaceSurface::Plane { normal, point }) => {
                let n: Vec3 = normal.into();
                let mut found = false;
                for (i, planes, faces) in
                    [(1, [yl, yp[1], yp[2], yh], ['v', 'v', 'h', 'h']), (2, [zl, zp[1], zp[2], zh], ['u', 'u', 'o', 'o'])]
                {
                    if !principal(n, i) {
                        continue;
                    }
                    if let Some(k) = planes.iter().position(|v| near(*v, at(point, i))) {
                        let inside = k == 1 || k == 2;
                        let expected = if k == 0 || k == 2 { -1.0 } else { 1.0 };
                        if at(n, i) * expected < 0.99 {
                            return Err("Inverted or ambiguous tube wall support.".into());
                        }
                        let slot = if i == 1 { usize::from(k >= 2) } else { 2 + usize::from(k >= 2) };
                        flats[usize::from(inside)][slot] = true;
                        if inside {
                            inner.push(f);
                        } else {
                            outer.push((f, vec![faces[k]]));
                        }
                        found = true;
                        break;
                    }
                }
                if !found {
                    cuts.push(f);
                }
            }
            Some(FaceSurface::Cylinder { axis, origin, radius }) => {
                if principal(axis.into(), 0) && (near(radius, r) || near(radius, ri)) {
                    let iy = [yl + r, yh - r].iter().position(|y| near(*y, origin.y));
                    let iz = [zl + r, zh - r].iter().position(|z| near(*z, origin.z));
                    if let (Some(iy), Some(iz)) = (iy, iz) {
                        let c = kernel::cylinder_face(body, &mesh, f).ok_or("Unmeasured corner support.")?;
                        let inside = near(radius, ri);
                        if c.internal != inside {
                            return Err("Tube corner material side disagrees with its radius pair.".into());
                        }
                        corners[usize::from(inside)][iy * 2 + iz] = true;
                        if inside {
                            inner.push(f);
                        } else {
                            outer.push((f, vec![if iy == 0 { 'v' } else { 'h' }, if iz == 0 { 'u' } else { 'o' }]));
                        }
                        continue;
                    }
                }
                if !radius.is_finite() || radius < 0.25 || radius > 3000.0 {
                    return Err("Unsupported end-machining cylinder radius.".into());
                }
                cuts.push(f);
            }
            _ => return Err("Unknown surface on a tube end profile; export blocked.".into()),
        }
    }
    if corners.iter().flatten().chain(flats.iter().flatten()).any(|v| !*v) {
        return Ok(None);
    }
    Ok(Some(Section { w, h, t, r, yl, zl, outer, inner, cuts }))
}

fn dist(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    let d = b - a;
    let t = if d.dot(d) > 1e-20 { ((p - a).dot(d) / d.dot(d)).clamp(0.0, 1.0) } else { 0.0 };
    p.dist(a + d * t)
}
// Rounding a nearly tangent curve can turn two short spans into a collinear
// reversal. Remove a vertex only when the complete original intervening chain
// is within ROUND of the replacement chord. Original indices prevent successive
// removals from accumulating an unaccounted simplification error.
fn stabilize_rounding(points: &mut Vec<Vec2>) -> Result<f64> {
    let original = points[..points.len() - 1].to_vec();
    let mut kept: Vec<usize> = (0..original.len()).collect();
    let round = |p: Vec2| Vec2::new((p.x * 100.).round() / 100., (p.y * 100.).round() / 100.);
    for repairs in 0..=64 {
        let n = kept.len();
        let bad = (0..n).find(|i| {
            let a = round(original[kept[(i + n - 1) % n]]);
            let b = round(original[kept[*i]]);
            let c = round(original[kept[(i + 1) % n]]);
            let (u, v) = (b - a, c - b);
            u.len() < 1e-9 || v.len() < 1e-9 || (u.cross(v).abs() < 1e-9 && u.dot(v) < 0.)
        });
        let Some(i) = bad else {
            *points = kept.iter().map(|i| original[*i]).collect();
            points.push(points[0]);
            return Ok(if repairs > 0 { ROUND } else { 0. });
        };
        if n <= 3 || repairs == 64 {
            return Err("Tube tangent rounding exceeds its repair budget.".into());
        }
        let remove = [i, (i + 1) % n, (i + n - 1) % n].into_iter().find(|j| {
            let (a, b) = (kept[(j + n - 1) % n], kept[(j + 1) % n]);
            let mut k = (a + 1) % original.len();
            while k != b {
                if dist(original[k], original[a], original[b]) > ROUND {
                    return false;
                }
                k = (k + 1) % original.len();
            }
            true
        });
        let Some(remove) = remove else { return Err("Tube tangent cannot be rounded within its contour allowance.".into()) };
        kept.remove(remove);
    }
    Err("Tube tangent rounding exceeded its work budget.".into())
}
fn stroke(c: &[mitre_geometry::H], depth: usize, out: &mut Vec<(Vec2, Vec2)>) -> Result<()> {
    if out.len() > 4096 || depth > 20 {
        return Err("Tube projection exceeds its rational-curve work budget.".into());
    }
    let a = mitre_geometry::point(c[0]);
    let b = mitre_geometry::point(c[c.len() - 1]);
    if c.iter().all(|p| dist(mitre_geometry::point(*p), a, b) <= STROKE) {
        if a.dist(b) > 1e-9 {
            out.push((a, b));
        }
        return Ok(());
    }
    let mut row = c.to_vec();
    let mut left = vec![row[0]];
    let mut right = vec![row[row.len() - 1]];
    while row.len() > 1 {
        row = row.windows(2).map(|p| [(p[0][0] + p[1][0]) / 2.0, (p[0][1] + p[1][1]) / 2.0, (p[0][2] + p[1][2]) / 2.0]).collect();
        left.push(row[0]);
        right.push(row[row.len() - 1]);
    }
    right.reverse();
    stroke(&left, depth + 1, out)?;
    stroke(&right, depth + 1, out)
}
fn outline(body: &Body, mesh: &solidcraft_geom::Mesh, selected: &[usize], face: char) -> Result<(Vec<Vec2>, f64)> {
    let plane = if matches!(face, 'v' | 'h') {
        Plane::new(Vec3::ZERO, Vec3::X, Vec3::Z)
    } else {
        Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y)
    }
    .ok_or("Invalid tube projection")?;
    let edges: Vec<_> = mesh
        .edge_faces
        .iter()
        .enumerate()
        .filter(|(_, fs)| fs.iter().filter(|f| selected.contains(&(**f as usize))).count() == 1)
        .map(|(i, _)| i)
        .collect();
    let mut segments = vec![];
    for edge in edges {
        let adjacent = mesh.edge_faces.get(edge).ok_or("Missing tube edge topology")?;
        let mut carriers = vec![plane];
        for f in adjacent {
            if let Some(p) = body.planar_face(*f as usize) {
                carriers.push(p);
            }
        }
        // Equal-radius intersecting cylinders meet in the two analytic angular
        // bisector planes. The API must still certify the *whole* edge planar.
        // This supports the rounded RHS-to-RHS junctions without inventing a
        // sampled 3D curve or changing the pinned projection API.
        if adjacent.len() == 2 {
            if let (
                Some(FaceSurface::Cylinder { origin: a, axis: ax, radius: r }),
                Some(FaceSurface::Cylinder { origin: b, axis: bx, radius: s }),
            ) = (kernel::face_surface(body, adjacent[0] as usize), kernel::face_surface(body, adjacent[1] as usize))
            {
                let (u, v): (Vec3, Vec3) = (ax.into(), bx.into());
                let d = b - a;
                let dot = u.dot(v);
                let den = 1.0 - dot * dot;
                if (r - s).abs() < STOCK && dot.abs() > 1. - 1e-9 && (d - u * d.dot(u)).len() < STOCK {
                    // A stock corner may be split into coaxial patches. Their
                    // shared cross-section is a candidate planar carrier; the
                    // complete original curve still has to certify it below.
                    if let (Some(ca), Some(cb)) = (
                        kernel::cylinder_face(body, mesh, adjacent[0] as usize),
                        kernel::cylinder_face(body, mesh, adjacent[1] as usize),
                    ) {
                        for pa in [ca.axis_point + ca.axis * ca.start, ca.axis_point + ca.axis * ca.end] {
                            for pb in [cb.axis_point + cb.axis * cb.start, cb.axis_point + cb.axis * cb.end] {
                                if (pa - pb).dot(u).abs() < STOCK {
                                    if let Some(p) = Plane::from_normal((pa + pb) * 0.5, u) {
                                        carriers.push(p);
                                    }
                                }
                            }
                        }
                    }
                }
                if (r - s).abs() < 1e-7 && den > 0.01 {
                    let t = (d.dot(u) - dot * d.dot(v)) / den;
                    let q = (dot * d.dot(u) - d.dot(v)) / den;
                    let (p1, p2) = (a + u * t, b + v * q);
                    if p1.dist(p2) < 1e-6 {
                        for n in [u + v, u - v] {
                            if let Some(p) = Plane::from_normal((p1 + p2) / 2.0, n) {
                                carriers.push(p);
                            }
                        }
                    }
                }
            }
        }
        let found = carriers
            .into_iter()
            .find_map(|carrier| body.planar_edges(&carrier, &[edge]).into_iter().next().flatten().map(|s| (carrier, s)));
        let (carrier,spans)=found.ok_or_else(||format!("Tube edge {edge}, incident faces {adjacent:?}, has no certified planar carrier; nonplanar cylinder intersections remain unsupported."))?;
        for s in spans {
            for c in mitre_geometry::controls(s, |p| plane.to_local(carrier.to_world(p)))? {
                stroke(&c, 0, &mut segments)?;
            }
        }
    }
    chain_profile(segments, face)
}
fn chain_profile(mut segments: Vec<(Vec2, Vec2)>, face: char) -> Result<(Vec<Vec2>, f64)> {
    if segments.len() > 4096 {
        return Err("Too many tube projection segments".into());
    }
    // Degenerate projected chords can arise at a tangent. Even at the 4096
    // segment budget, their total length stays below the existing join reserve.
    let dropped_bound: f64 = segments.iter().filter(|(a, b)| a.dist(*b) <= 1e-7).map(|(a, b)| a.dist(*b)).sum();
    segments.retain(|(a, b)| a.dist(*b) > 1e-7);
    let (a, b) = segments.pop().ok_or("Empty tube outline")?;
    let mut pts = vec![a, b];
    while !segments.is_empty() {
        let end = *pts.last().ok_or("Empty boundary chain")?;
        let mut matches: Vec<_> = segments
            .iter()
            .enumerate()
            .filter_map(|(i, (a, b))| {
                if end.dist(*a) < JOIN {
                    Some((i, false))
                } else if end.dist(*b) < JOIN {
                    Some((i, true))
                } else {
                    None
                }
            })
            .collect();
        if matches.len() > 1 {
            let distance = |(i, reverse): &(usize, bool)| {
                let (a, b) = segments[*i];
                end.dist(if *reverse { b } else { a })
            };
            matches.sort_by(|a, b| distance(a).total_cmp(&distance(b)));
            // An exact shared vertex takes precedence over a nearby vertex on
            // a short curved span. A genuine branch still has tied endpoints.
            if distance(&matches[0]) <= 1e-7 && distance(&matches[1]) > (distance(&matches[0]) * 100.).max(1e-8) {
                matches.truncate(1);
            }
        }
        if matches.len() != 1 {
            return Err(format!("Tube face {face}: gap, branch or multiple exterior loops ({} joins).", matches.len()));
        }
        let (i, reverse) = matches[0];
        let (a, b) = segments.remove(i);
        let (a, b) = if reverse { (b, a) } else { (a, b) };
        // Numeric endpoint reconciliation is bounded independently of stroking.
        if end.dist(a) > JOIN {
            return Err("Tube boundary endpoint mismatch.".into());
        }
        pts.push(b);
    }
    if pts[0].dist(*pts.last().ok_or("Open tube contour")?) > JOIN {
        return Err("Open projected tube boundary.".into());
    }
    let n = pts.len() - 1;
    pts[n] = pts[0];
    if pts.len() > 4096 {
        return Err("Too many projected tube points.".into());
    }
    // Remove near-coincident vertices with an explicit additional error bound.
    // Every removed vertex stays within JOIN of a retained anchor; both the
    // old and replacement polylines remain within that distance of each other.
    let mut clean = vec![pts[0]];
    let mut simplified = false;
    for p in &pts[1..n] {
        if clean.last().ok_or("Empty simplified contour")?.dist(*p) < JOIN {
            simplified = true;
        } else {
            clean.push(*p);
        }
    }
    if clean.len() > 1 && clean[0].dist(*clean.last().ok_or("Empty simplified contour")?) < JOIN {
        clean.pop();
        simplified = true;
    }
    if clean.len() < 3 {
        return Err("Degenerate simplified tube contour".into());
    }
    clean.push(clean[0]);
    pts = clean;
    let rounding_cleanup = stabilize_rounding(&mut pts)?;
    let n = pts.len() - 1;
    let simplification_bound = dropped_bound + if simplified { JOIN } else { 0. } + rounding_cleanup;
    let lp = Loop2::polygon(&pts[..n]);
    if lp.signed_area().abs() < 0.1 {
        return Err("Degenerate tube profile.".into());
    }
    // The strict plate classifier supplies exact line-line simplicity checking;
    // tube dimensions use their own budgets and do not use plate size limits.
    // Only reuse its line-intersection check, in a dimensionless validation
    // chart. The plate conversion size limit is unrelated to tube profiles.
    let base = pts[0];
    let extent = pts.iter().map(|p| p.dist(base)).fold(1.0, f64::max);
    let validation: Vec<_> = pts[..n].iter().map(|p| (*p - base) * (100.0 / extent)).collect();
    super::plate::classify(vec![Loop2::polygon(&validation)]).map_err(|e| format!("Tube profile view {face}: {e}"))?;
    if lp.signed_area() < 0.0 {
        pts.reverse();
    }
    Ok((pts, simplification_bound))
}

// Curved stock patches can have a folded 2D projection even with one valid
// 3D boundary. Mesh edge endpoints are used only to recover boundary topology;
// they never supply stock dimensions, cutting geometry or NC1 coordinates.
fn single_boundary(mut edges: Vec<(Vec3, Vec3)>) -> Result<()> {
    let (start, mut end) = edges.pop().ok_or("Empty inner corner boundary")?;
    while !edges.is_empty() {
        let mut matches: Vec<_> = edges
            .iter()
            .enumerate()
            .filter_map(|(i, (a, b))| {
                if end.dist(*a) < JOIN {
                    Some((i, false, end.dist(*a)))
                } else if end.dist(*b) < JOIN {
                    Some((i, true, end.dist(*b)))
                } else {
                    None
                }
            })
            .collect();
        matches.sort_by(|a, b| a.2.total_cmp(&b.2));
        if matches.len() > 1 && matches[0].2 <= 1e-7 && matches[1].2 > (matches[0].2 * 100.).max(1e-8) {
            matches.truncate(1);
        }
        if matches.len() != 1 {
            return Err("Inner stock corner has an open, branched or multiple-loop boundary.".into());
        }
        let (i, reverse, _) = matches[0];
        let (a, b) = edges.remove(i);
        end = if reverse { a } else { b };
    }
    if end.dist(start) > JOIN {
        return Err("Open inner stock corner boundary.".into());
    }
    Ok(())
}
fn inner_corner_boundary(mesh: &solidcraft_geom::Mesh, face: usize) -> Result<()> {
    let edges = mesh
        .edge_faces
        .iter()
        .enumerate()
        .filter(|(_, fs)| fs.contains(&(face as u32)))
        .map(|(edge, _)| {
            let points = mesh.edges.get(edge).ok_or("Missing stock corner edge")?;
            Ok((*points.first().ok_or("Empty stock edge")?, *points.last().ok_or("Empty stock edge")?))
        })
        .collect::<Result<Vec<_>>>()?;
    single_boundary(edges)
}

pub(crate) fn analyze(body: &Body, name: &str, orientation: Orientation) -> Result<Option<Analysis>> {
    if !(0..body.face_count()).any(|f| match kernel::face_surface(body, f) {
        Some(FaceSurface::Plane { normal, .. }) => ![0, 1, 2].into_iter().any(|i| principal(normal.into(), i)),
        Some(FaceSurface::Cylinder { axis, .. }) => ![0, 1, 2].into_iter().any(|i| principal(axis.into(), i)),
        _ => false,
    }) {
        return Ok(None);
    }
    let Some(s) = section(body)? else { return Ok(None) };
    // Preserve the original square-stock/drill route and its exact writer bytes.
    let special = s.cuts.iter().any(|f| match kernel::face_surface(body, *f) {
        Some(FaceSurface::Plane { normal, .. }) => !principal(normal.into(), 0),
        _ => true,
    });
    if !special {
        return Ok(None);
    }
    // Limit export compaction to two planar end cuts. Copes and other
    // multi-face machining keep the full verified outline.
    let ends = planar_ends(body, &s.cuts);
    let header_ends = ends.filter(|ends| {
        s.outer.len() == 8
            && s.inner.len() == 8
            && ends.iter().all(|p| p.plane().is_ok() && (p.dx_dy.abs() < 1e-8 || p.dx_dz.abs() < 1e-8))
    });
    let mesh = body.tessellate(0.02).map_err(err)?;
    let projection = mitre_geometry::projection_error(body.size());
    if projection > 0.01 || body.face_count() > 128 || body.edge_count() > 512 {
        return Err("Tube end profiling exceeds its bounded size/topology budget.".into());
    }
    // Every machining support must be represented on the exterior boundary,
    // or be its coaxial constant-wall radius partner. A hidden pocket cannot
    // disappear merely because its component connects to an existing end cap.
    let visible: Vec<_> = s
        .cuts
        .iter()
        .copied()
        .filter(|f| {
            mesh.edge_faces
                .iter()
                .any(|fs| fs.contains(&(*f as u32)) && fs.iter().any(|g| s.outer.iter().any(|(outer, _)| *outer == *g as usize)))
        })
        .collect();
    for f in &s.cuts {
        let represented = visible.iter().any(|g| match (kernel::face_surface(body, *f), kernel::face_surface(body, *g)) {
            (Some(FaceSurface::Plane { normal: a, point: p }), Some(FaceSurface::Plane { normal: b, point: q })) => {
                let (a, b): (Vec3, Vec3) = (a.into(), b.into());
                let gap = (p - q).dot(a).abs();
                a.dot(b).abs() > 1.0 - 1e-10 && (gap < STOCK || near(gap, s.t))
            }
            (Some(FaceSurface::Plane { normal, point }), Some(FaceSurface::Cylinder { origin, axis, radius })) => {
                let (n, u): (Vec3, Vec3) = (normal.into(), axis.into());
                let gap = (point - origin).dot(n).abs();
                // A flat side of the same rounded rectangular cutter is tangent
                // to its visible corner cylinder (or its wall-radius partner).
                n.dot(u).abs() < 1e-9 && (near(gap, radius) || near((gap - radius).abs(), s.t))
            }
            (
                Some(FaceSurface::Cylinder { origin: a, axis: u, radius: r }),
                Some(FaceSurface::Cylinder { origin: b, axis: v, radius: q }),
            ) => {
                let (u, v): (Vec3, Vec3) = (u.into(), v.into());
                let d = b - a;
                u.dot(v).abs() > 1.0 - 1e-10 && (d - u * d.dot(u)).len() < STOCK && (near(r, q) || near((r - q).abs(), s.t))
            }
            _ => false,
        });
        if !represented {
            return Err(format!(
                "End face {f} has no exterior machining support or matched wall-radius partner; hidden/end-wall pockets are refused."
            ));
        }
    }
    let mut projected = vec![];
    let mut simplification_bound: f64 = 0.;
    for face in ['h', 'u', 'v', 'o'] {
        let selected: Vec<_> = s.outer.iter().filter(|(_, faces)| faces.contains(&face)).map(|(f, _)| *f).collect();
        let (points, bound) = outline(body, &mesh, &selected, face)?;
        simplification_bound = simplification_bound.max(bound);
        projected.push((face, points));
    }
    let x0 = projected.iter().flat_map(|(_, p)| p).map(|p| p.x).fold(f64::INFINITY, f64::min);
    let x1 = projected.iter().flat_map(|(_, p)| p).map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
    let l = x1 - x0;
    if !l.is_finite() || !(10.0..=5000.0).contains(&l) {
        return Err("Tube end-profile length must be 10–5000 mm.".into());
    }
    // Each inner stock wall must also have one simple, hole-free boundary. This
    // rejects blind/internal pockets and separate wall bores in this first slice.
    for f in &s.inner {
        if matches!(kernel::face_surface(body, *f), Some(FaceSurface::Cylinder { .. })) {
            inner_corner_boundary(&mesh, *f).map_err(|e| format!("Inner stock patch {f}: {e}"))?;
        } else {
            outline(
                body,
                &mesh,
                &[*f],
                if matches!(kernel::face_surface(body,*f),Some(FaceSurface::Plane{normal,..}) if principal(normal.into(),1)) {
                    'v'
                } else {
                    'o'
                },
            )
            .map_err(|e| format!("Inner stock patch {f}: {e}"))?;
        }
    }
    // All remaining faces are supported end machining, outside the intact middle
    // band, with every connected machining component reaching both stock skins.
    for f in &s.cuts {
        let sheet = mitre_geometry::face_sheet(body, *f)?;
        let b = sheet.outline_bounds();
        if !(b.max.x < x0 + l * 0.35 || b.min.x > x1 - l * 0.35) {
            return Err(format!(
                "Machining face {f} enters the intact middle band; side pockets/compound mid-member cuts are unsupported."
            ));
        }
    }
    let mut left = s.cuts.clone();
    while let Some(first) = left.pop() {
        let mut stack = vec![first];
        let mut outer = false;
        let mut inner = false;
        while let Some(f) = stack.pop() {
            for fs in &mesh.edge_faces {
                if !fs.contains(&(f as u32)) {
                    continue;
                }
                for g in fs.iter().map(|g| *g as usize).filter(|g| *g != f) {
                    outer |= s.outer.iter().any(|(f, _)| *f == g);
                    inner |= s.inner.contains(&g);
                    if let Some(i) = left.iter().position(|v| *v == g) {
                        stack.push(left.remove(i));
                    }
                }
            }
        }
        if !outer || !inner {
            return Err("An end-machining component does not reach both tube skins; blind cuts are refused.".into());
        }
    }
    let contours = projected
        .into_iter()
        .map(|(face, p)| angle_slots::Contour {
            face,
            radii_mm: vec![0.0; p.len()],
            points_mm: p.into_iter().map(|p| [p.x - x0, p.y - if matches!(face, 'v' | 'h') { s.zl } else { s.yl }]).collect(),
        })
        .collect();
    let area = s.w * s.h - (4.0 - std::f64::consts::PI) * s.r * s.r - (s.w - 2.0 * s.t) * (s.h - 2.0 * s.t)
        + (4.0 - std::f64::consts::PI) * (s.r - s.t).powi(2);
    let family = if near(s.w, s.h) { "SHS" } else { "RHS" };
    let datum = Vec3::new(x0, s.yl, s.zl);
    let working_faces = ['v', 'h', 'o', 'u']
        .into_iter()
        .map(|face| {
            let p = match face {
                'v' => Vec3::new(x0, s.yl, s.zl),
                'h' => Vec3::new(x0, s.yl + s.w, s.zl),
                'u' => Vec3::new(x0, s.yl, s.zl),
                _ => Vec3::new(x0, s.yl, s.zl + s.h),
            };
            let across = if matches!(face, 'v' | 'h') { Vec3::Z * (s.h / 2.0) } else { Vec3::Y * (s.w / 2.0) };
            FaceGuide {
                face,
                q_direction: if matches!(face, 'v' | 'h') { Vec3::Z } else { Vec3::Y },
                point: p + Vec3::X * (l / 2.0) + across,
                origin: p,
                view: face,
                x_reversed: false,
                machining: true,
            }
        })
        .collect();
    Ok(Some(Analysis {
        section_sampling: None,
        section_cuts: None,
        coordinate_system: None,
        source_name: name.into(),
        orientation,
        source_frame: None,
        tube_end_profiles: Some(TubeProfiles {
            datum,
            tolerance_mm: PROFILE_TOLERANCE,
            projection_bound_mm: projection,
            carrier_bound_mm: STOCK,
            stroke_bound_mm: STROKE + JOIN + simplification_bound,
            rounding_bound_mm: ROUND,
            end_face_count: s.cuts.len(),
            contract: "ProCAM projected exterior envelopes; end-wall bevels are not encoded".into(),
            simple_planar_ends: ends.is_some(),
            header_ends,
        }),
        mitres: None,
        family: family.into(),
        suggested_profile: format!("{family}{:.2}x{:.2}x{:.2}", s.h, s.w, s.t),
        length_mm: l,
        height_mm: s.h,
        width_mm: s.w,
        wall_mm: s.t,
        web_mm: s.t,
        toe_radius_mm: 0.0,
        outer_radius_mm: s.r,
        inner_radius_mm: s.r - s.t,
        area_mm2: area,
        kg_per_m: area * 0.00785,
        holes: vec![],
        edge_slots: vec![],
        end_copes: vec![],
        ak_contours: contours,
        verification: format!(
            "Four-face ProCAM external-profile contract: all outer flat/corner trims projected from the current B-rep. Whole-curve bound {projection:.6} mm + carrier {STOCK:.3} mm + stroke/join {:.3} mm + rounding {ROUND:.3} mm, within the bounded 0.25 mm projection allowance. Supported end-machining faces and both skins checked. End-wall bevel angles are not encoded; this is not a full 3D cut-solid certificate. ProCAM/machine acceptance outstanding.",
            STROKE + JOIN + simplification_bound
        ),
        working_faces,
    }))
}

fn planar_ends(body: &Body, faces: &[usize]) -> Option<[EndPlane; 2]> {
    let &[first, last] = faces else { return None };
    let read = |face| {
        let Some(FaceSurface::Plane { normal, point }) = kernel::face_surface(body, face) else {
            return None;
        };
        let n: Vec3 = normal.into();
        (n.x.abs() > 1e-4).then(|| (n.x, EndPlane { x_at_zero_mm: point.dot(n) / n.x, dx_dy: -n.y / n.x, dx_dz: -n.z / n.x }))
    };
    let ((a, p), (b, q)) = (read(first)?, read(last)?);
    (a * b < 0.0).then_some(if a < 0.0 { [p, q] } else { [q, p] })
}

pub(crate) fn write_header_mitres(a: &Analysis, options: &ExportOptions) -> Result<String> {
    let info = a.tube_end_profiles.as_ref().ok_or("Header-angle export requires a verified mitred RHS or SHS.")?;
    let ends =
        info.header_ends.ok_or("Preserving the tube bevel requires single-axis planar end cuts and continuous tube walls.")?;
    if !matches!(options.mode, Mode::Procam) || !a.holes.is_empty() || !a.edge_slots.is_empty() || !a.end_copes.is_empty() {
        return Err("Tube header-angle export requires ProCAM and a part with planar ends only.".into());
    }
    let angles = MitreInfo::new(ends, info.datum, a.width_mm, a.height_mm).angles_deg;
    let mut cut = a.clone();
    cut.ak_contours = header_faces(ends, info.datum, a.width_mm, a.height_mm, a.wall_mm)
        .into_iter()
        .map(|face| angle_slots::Contour {
            face: face.name,
            points_mm: face.outside.iter().enumerate().map(|(i, &[_, q])| [face.long_x(i), q]).collect(),
            radii_mm: vec![0.0; 5],
        })
        .collect();
    cut.tube_end_profiles = None;
    let text = coordinate_mapping::write_tube_with_angles(&cut, options, angles, &header_face_bevels(ends, a.wall_mm))?;
    let lines: Vec<_> = text.split("\r\n").collect();
    let field = |i: usize| -> Result<f64> {
        let value = lines.get(i).ok_or("Incomplete tube mitre header.")?.trim().parse::<f64>().map_err(err)?;
        if !value.is_finite() {
            return Err("Non-finite tube mitre header.".into());
        }
        Ok(value)
    };
    let (length, height, width, wall, radius) = (field(10)?, field(11)?, field(12)?, field(13)?, field(15)?);
    for (value, expected) in [
        (length, a.length_mm),
        (height, a.height_mm),
        (width, a.width_mm),
        (wall, a.wall_mm),
        (field(14)?, a.wall_mm),
        (radius, a.outer_radius_mm),
    ] {
        if (value - expected).abs() > 0.0051 {
            return Err("Rounded tube stock differs from the measured section.".into());
        }
    }
    if lines.get(9) != Some(&"  M")
        || radius <= wall
        || radius >= width.min(height) / 2.0
        || lines.get(22).copied() != Some(format!("**DSTV-NC-VERSION-8-AUSSENRADIUS={radius:.2}").as_str())
    {
        return Err("Invalid tube profile or stock radius in header-angle output.".into());
    }

    let d = info.datum;
    let corners = [(d.y, d.z), (d.y, d.z + height), (d.y + width, d.z), (d.y + width, d.z + height)];
    // The single-axis plane reaches its X extreme on a flat wall, even for
    // round-corner stock. Anchor start and end to the measured outer length.
    let mut decoded_ends = ends;
    for (i, source) in ends.iter().enumerate() {
        let mut rounded =
            EndPlane { x_at_zero_mm: 0.0, dx_dy: field(20 + i)?.to_radians().tan(), dx_dz: -field(18 + i)?.to_radians().tan() };
        rounded.plane()?;
        let xs = corners.iter().map(|&(y, z)| rounded.x(y, z));
        rounded.x_at_zero_mm =
            if i == 0 { d.x - xs.fold(f64::INFINITY, f64::min) } else { d.x + length - xs.fold(f64::NEG_INFINITY, f64::max) };
        if corners.iter().any(|&(y, z)| (source.x(y, z) - rounded.x(y, z)).abs() > mitre_geometry::TOL) {
            return Err("Rounded header angles or stock length change an end plane by more than 0.02 mm.".into());
        }
        decoded_ends[i] = rounded;
    }
    verify_header_faces(
        &lines,
        &header_faces(decoded_ends, d, width, height, wall),
        &header_face_bevels(ends, wall),
        27,
        length,
        wall,
    )?;
    Ok(text)
}

pub(super) struct HeaderFace {
    pub name: char,
    pub outside: [[f64; 2]; 5],
    pub inside_x: [f64; 5],
}

impl HeaderFace {
    pub(super) fn long_x(&self, i: usize) -> f64 {
        let outside = self.outside[i][0];
        if matches!(i, 1 | 2) { outside.max(self.inside_x[i]) } else { outside.min(self.inside_x[i]) }
    }
}

fn header_faces(ends: [EndPlane; 2], d: Vec3, width: f64, height: f64, wall: f64) -> [HeaderFace; 4] {
    let (front, back, bottom, top) = (d.y, d.y + width, d.z, d.z + height);
    // Q runs upwards on the vertical faces and from the back wall to the front
    // on the horizontal faces. Intersect the two end planes at the theoretical
    // stock corners. The actual corner arcs are represented by the header radius.
    [
        ('h', [(back, bottom), (back, top)], height, -wall, 0.0),
        ('u', [(back, bottom), (front, bottom)], width, 0.0, wall),
        ('v', [(front, bottom), (front, top)], height, wall, 0.0),
        ('o', [(back, top), (front, top)], width, 0.0, -wall),
    ]
    .map(|(name, [(y0, z0), (y1, z1)], q, dy, dz)| {
        let positions = |y0, z0, y1, z1| {
            let x = |end: EndPlane, y, z| end.x(y, z) - d.x;
            let first = x(ends[0], y0, z0);
            [first, x(ends[1], y0, z0), x(ends[1], y1, z1), x(ends[0], y1, z1), first]
        };
        let outside_x = positions(y0, z0, y1, z1);
        HeaderFace {
            name,
            outside: std::array::from_fn(|i| [outside_x[i], [0.0, 0.0, q, q, 0.0][i]]),
            inside_x: positions(y0 + dy, z0 + dz, y1 + dy, z1 + dz),
        }
    })
}

fn header_face_bevels(ends: [EndPlane; 2], wall: f64) -> TubeBevels {
    let normals = ends.map(|end| {
        let n = Vec3::new(1.0, -end.dx_dy, -end.dx_dz);
        n / n.len()
    });
    // Faces follow the same order as the contours. Only the outgoing right
    // edge (row 2) and left edge (row 4) cross an end plane.
    [Vec3::Y, -Vec3::Z, -Vec3::Y, Vec3::Z].map(|outside| {
        let prepare = |normal: Vec3| {
            let angle = normal.dot(outside).clamp(-1.0, 1.0).asin().to_degrees();
            if angle.abs() <= 0.005 {
                return [0.0; 2];
            }
            // DSTV Y measures the transition above the inner surface. A full
            // top bevel reaches the inside at zero. A full bottom bevel reaches
            // the outside at the wall thickness.
            [angle, if angle < 0.0 { wall } else { 0.0 }]
        };
        [[0.0; 2], prepare(normals[1]), [0.0; 2], prepare(-normals[0]), [0.0; 2]]
    })
}

pub(super) fn verify_header_faces(
    lines: &[&str],
    faces: &[HeaderFace],
    bevels: &[[[f64; 2]; 5]],
    mut index: usize,
    length: f64,
    wall: f64,
) -> Result<()> {
    let invalid = || "AK blocks must match the long edges of the verified bevels.".to_string();
    if faces.len() != bevels.len() {
        return Err(invalid());
    }
    for (face, preparations) in faces.iter().zip(bevels) {
        if lines.get(index) != Some(&"AK") {
            return Err(invalid());
        }
        index += 1;
        let mut decoded = [[0.0; 2]; 5];
        let mut decoded_angles = [0.0; 5];
        for (i, (&[_, q], &[angle, level])) in face.outside.iter().zip(preparations).enumerate() {
            let row = lines.get(index).ok_or_else(invalid)?;
            if row.len() != 74
                || !row.is_ascii()
                || (i == 0 && (row.as_bytes()[2] != face.name as u8 || row.as_bytes()[13] != b'u'))
                || (i > 0 && (!row.starts_with("    ") || row.as_bytes()[13] != b' '))
                || &row[24..34] != "      0.00"
                || &row[54..] != "      0.00      0.00"
            {
                return Err(invalid());
            }
            let actual_x = row[4..13].trim().parse::<f64>().map_err(err)?;
            let actual_q = row[15..24].trim().parse::<f64>().map_err(err)?;
            let actual_angle = row[35..44].trim().parse::<f64>().map_err(err)?;
            let actual_level = row[45..54].trim().parse::<f64>().map_err(err)?;
            if !(0.0..=length).contains(&actual_x)
                || (actual_x - face.long_x(i)).abs() > mitre_geometry::TOL
                || !actual_q.is_finite()
                || (actual_q - q).abs() > 0.0051
            {
                return Err(invalid());
            }
            if !actual_angle.is_finite()
                || (actual_angle - angle).abs() > 0.0051
                || !actual_level.is_finite()
                || (actual_level - level).abs() > 0.0051
            {
                return Err("Rounded AK bevel fields differ from the verified through-wall end cut.".into());
            }
            decoded[i] = [actual_x, actual_q];
            decoded_angles[i] = actual_angle;
            index += 1;
        }
        if decoded[0] != decoded[4] || decoded[0][0] >= decoded[1][0] || decoded[3][0] >= decoded[2][0] {
            return Err(invalid());
        }
        // ProCAM anchors the bevel at the longest edge. Recover both physical
        // wall intersections from the emitted X coordinates and bevel angle.
        for (i, [long_x, _]) in decoded.into_iter().enumerate() {
            let end = matches!(i, 1 | 2);
            let angle = decoded_angles[if end { 1 } else { 3 }];
            let shift = wall * angle.to_radians().tan() * if end { 1.0 } else { -1.0 };
            let (outside, inside) = if angle > 0.0 { (long_x - shift, long_x) } else { (long_x, long_x + shift) };
            if (outside - face.outside[i][0]).abs() > mitre_geometry::TOL
                || (inside - face.inside_x[i]).abs() > mitre_geometry::TOL
            {
                return Err("Rounded AK bevel does not reproduce both wall intersections.".into());
            }
        }
    }
    if lines.get(index..) != Some(&["EN"][..]) {
        return Err(invalid());
    }
    Ok(())
}

pub(crate) fn compact_planar_ends(analysis: &Analysis) -> Option<Analysis> {
    let info = analysis.tube_end_profiles.as_ref()?;
    if !info.simple_planar_ends {
        return None;
    }
    let remaining =
        PROFILE_TOLERANCE - info.projection_bound_mm - info.carrier_bound_mm - info.stroke_bound_mm - info.rounding_bound_mm;
    let tolerance = PLANAR_END_COMPACTION.min(remaining - 1e-6);
    if tolerance <= 0.0 {
        return None;
    }
    let mut compact = analysis.clone();
    let mut removed = false;
    let mut deviation: f64 = 0.0;
    for contour in &mut compact.ak_contours {
        let (points, bound) = compact_outline(&contour.points_mm, tolerance)?;
        removed |= points.len() < contour.points_mm.len();
        deviation = deviation.max(bound);
        contour.radii_mm = vec![0.0; points.len()];
        contour.points_mm = points;
    }
    compact.tube_end_profiles.as_mut()?.stroke_bound_mm += deviation;
    removed.then_some(compact)
}

fn compact_outline(points: &[[f64; 2]], tolerance: f64) -> Option<(Vec<[f64; 2]>, f64)> {
    let last = points.len().checked_sub(1)?;
    if last < 3 || points.first() != points.last() {
        return None;
    }
    let mut anchors = vec![0, last];
    for axis in 0..2 {
        let compare = |a: &usize, b: &usize| points[*a][axis].total_cmp(&points[*b][axis]);
        anchors.push((0..last).min_by(compare)?);
        anchors.push((0..last).max_by(compare)?);
    }
    anchors.sort_unstable();
    anchors.dedup();
    let mut keep = vec![false; points.len()];
    for &index in &anchors {
        keep[index] = true;
    }
    let point = |index: usize| Vec2::new(points[index][0], points[index][1]);
    let mut spans: Vec<_> = anchors.windows(2).map(|pair| (pair[0], pair[1])).collect();
    let mut bound: f64 = 0.0;
    while let Some((first, last)) = spans.pop() {
        let (a, b) = (point(first), point(last));
        let furthest = (first + 1..last).map(|i| (i, dist(point(i), a, b))).max_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((index, deviation)) = furthest {
            if deviation > tolerance {
                keep[index] = true;
                spans.extend([(first, index), (index, last)]);
            } else {
                // The capsule around a chord is convex, so every original span
                // between these vertices fits it. Continuous projection from
                // the two shared endpoints also bounds the reverse distance.
                bound = bound.max(deviation);
            }
        }
    }
    let compact: Vec<_> = points.iter().zip(keep).filter_map(|(&point, keep)| keep.then_some(point)).collect();
    (compact.len() >= 4).then_some((compact, bound))
}

pub(crate) fn write_standard(a: &Analysis, options: &ExportOptions) -> Result<String> {
    if let Some(compact) = compact_planar_ends(a) {
        let text = coordinate_mapping::write(&compact, options)?;
        if verify_standard_output(&compact, &text).is_ok() {
            return Ok(text);
        }
    }
    let text = coordinate_mapping::write(a, options)?;
    verify_standard_output(a, &text)?;
    Ok(text)
}

pub(crate) fn verify_output(a: &Analysis, text: &str) -> Result<()> {
    verify_mapped_output(a, text, false)
}
pub(crate) fn verify_standard_output(a: &Analysis, text: &str) -> Result<()> {
    verify_mapped_output(a, text, true)
}
fn verify_mapped_output(a: &Analysis, text: &str, standard: bool) -> Result<()> {
    let info = a.tube_end_profiles.as_ref().ok_or("Missing current tube profiles")?;
    if info.projection_bound_mm + info.stroke_bound_mm + info.rounding_bound_mm + info.carrier_bound_mm >= PROFILE_TOLERANCE {
        return Err("Tube profile error budget exceeded.".into());
    }
    let lines: Vec<_> = text.split("\r\n").collect();
    let field = |i: usize| -> Result<f64> {
        let n = lines.get(i).ok_or("Incomplete tube NC1")?.trim().parse::<f64>().map_err(err)?;
        if !n.is_finite() {
            return Err("Nonfinite tube header.".into());
        }
        Ok(n)
    };
    if lines.get(9) != Some(&"  M") || lines.last() != Some(&"EN") {
        return Err("Tube end profiles require M/EN records.".into());
    }
    if lines.iter().filter(|l| **l == "**TUBE-EXTERIOR-PROFILE-TOLERANCE-MM=0.250").count() != 1
        || lines.iter().filter(|l| **l == "**END-WALL-BEVEL-ANGLES-NOT-ENCODED").count() != 1
    {
        return Err("Missing tube external-profile contract comments.".into());
    }
    for (i, v) in
        [(10, a.length_mm), (11, a.height_mm), (12, a.width_mm), (13, a.wall_mm), (14, a.wall_mm), (15, a.outer_radius_mm)]
    {
        if (field(i)? - v).abs() > 0.0051 {
            return Err("Tube NC1 header differs from measured stock.".into());
        }
    }
    let radius = format!("**DSTV-NC-VERSION-8-AUSSENRADIUS={:.2}", a.outer_radius_mm);
    let header =
        [radius.as_str(), "", "", "", "", "**TUBE-EXTERIOR-PROFILE-TOLERANCE-MM=0.250", "**END-WALL-BEVEL-ANGLES-NOT-ENCODED"];
    if lines.get(22..29) != Some(header.as_slice()) {
        return Err("Tube radius/contract header records differ from the verified writer contract.".into());
    }
    let mut i = 29;
    if a.ak_contours.iter().map(|c| c.face).collect::<Vec<_>>() != vec!['h', 'u', 'v', 'o'] {
        return Err("Tube output requires exactly four physical face profiles.".into());
    }
    for c in &a.ak_contours {
        if lines.get(i) != Some(&"AK") {
            return Err("Missing or unknown tube machining record.".into());
        }
        i += 1;
        let mut decoded = vec![];
        for (k, p) in c.points_mm.iter().enumerate() {
            let row = lines.get(i).ok_or("Truncated tube AK")?;
            if row.len() != 74
                || !row.is_ascii()
                || (k == 0 && row.as_bytes()[2] != c.face as u8)
                || (k > 0 && !row.starts_with("    "))
            {
                return Err("Invalid tube AK fixed columns/face.".into());
            }
            let link = if standard {
                b'u'
            } else {
                match c.face {
                    'h' => b'v',
                    'u' => b'o',
                    'v' => b'u',
                    _ => b'h',
                }
            };
            if row.as_bytes()[13] != if k == 0 { link } else { b' ' } {
                return Err("Changed tube dimension reference.".into());
            }
            let number = |b: usize, e: usize| -> Result<f64> { row[b..e].trim().parse::<f64>().map_err(err) };
            let q = Vec2::new(number(4, 13)?, number(15, 24)?);
            decoded.push(q);
            if !q.is_finite() || q.dist(Vec2::new(p[0], p[1])) > ROUND {
                return Err("Rounded tube AK differs from its certified current exterior.".into());
            }
            for start in [25, 35, 45, 55, 65] {
                if number(start, start + 9)? != 0.0 {
                    return Err("Unexpected tube arc/edge preparation.".into());
                }
            }
            i += 1;
        }
        if decoded.len() < 4 || decoded[0].dist(decoded[decoded.len() - 1]) != 0.0 {
            return Err("Rounded tube AK is not closed.".into());
        }
        for (k, p) in decoded[..decoded.len() - 1].iter().enumerate() {
            if decoded[..k].iter().any(|q| p.dist(*q) < 1e-9) {
                return Err("Repeated rounded tube AK point; this contour cannot be emitted safely.".into());
            }
        }
        let origin = decoded[0];
        let extent = decoded.iter().map(|p| p.dist(origin)).fold(1.0, f64::max);
        let validation: Vec<_> = decoded[..decoded.len() - 1].iter().map(|p| (*p - origin) * (100.0 / extent)).collect();
        super::plate::classify(vec![Loop2::polygon(&validation)])
            .map_err(|e| format!("Rounded tube AK is not a simple cutting loop: {e}"))?;
    }
    if lines.get(i) != Some(&"EN") || i + 1 != lines.len() {
        return Err("Extra or omitted tube machining records.".into());
    }
    Ok(())
}

#[cfg(test)]
mod chain_tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
    use super::*;
    #[test]
    fn tube_tangent_rounding_keeps_the_complete_original_chain_within_its_bound() {
        let mut p = vec![
            Vec2::new(0., 0.),
            Vec2::new(985.9706321541604, 0.),
            Vec2::new(985.9292201606648, 0.00014291503655528),
            Vec2::new(985.3123297228367, 0.03622299996593625),
            Vec2::new(980., 6.),
            Vec2::new(980., 40.),
            Vec2::new(0., 40.),
            Vec2::new(0., 0.),
        ];
        let original = p.clone();
        assert_eq!(stabilize_rounding(&mut p).unwrap(), ROUND);
        assert_eq!(p.len(), original.len() - 1);
        for point in original {
            assert!(p.windows(2).map(|s| dist(point, s[0], s[1])).fold(f64::INFINITY, f64::min) <= ROUND);
        }
        let rounded: Vec<_> =
            p[..p.len() - 1].iter().map(|p| Vec2::new((p.x * 100.).round() / 100., (p.y * 100.).round() / 100.)).collect();
        let scaled: Vec<_> = rounded.iter().map(|p| *p * 0.1).collect();
        super::plate::classify(vec![Loop2::polygon(&scaled)]).unwrap();
    }
    #[test]
    fn tube_projected_short_span_prefers_its_actual_shared_vertex() {
        for small in [0.00005, 0.00000001] {
            let pts = [Vec2::new(0., 0.), Vec2::new(1., 0.), Vec2::new(1., small), Vec2::new(1., 1.), Vec2::new(0., 1.)];
            let segs = (0..pts.len()).map(|i| (pts[i], pts[(i + 1) % pts.len()])).collect();
            let result = chain_profile(segs, 'v').unwrap();
            assert!(result.0.len() >= 5);
            assert!(result.1 <= JOIN + 0.000001);
        }
    }
    #[test]
    fn tube_projected_true_branch_remains_refused() {
        let pts = [Vec2::new(0., 0.), Vec2::new(1., 0.), Vec2::new(1., 1.), Vec2::new(0., 1.)];
        let mut segs: Vec<_> = (0..pts.len()).map(|i| (pts[i], pts[(i + 1) % pts.len()])).collect();
        segs.insert(1, (pts[1], Vec2::new(2., 0.)));
        assert!(chain_profile(segs, 'v').is_err());
    }
}

#[cfg(test)]
mod inner_boundary_tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
    use super::*;
    #[test]
    fn inner_stock_boundary_can_fold_in_a_projection() {
        let p = [Vec3::new(0., 0., 0.), Vec3::new(1., 1., 0.), Vec3::new(0., 1., 1.), Vec3::new(1., 0., 1.)];
        single_boundary((0..4).map(|i| (p[i], p[(i + 1) % 4])).collect()).unwrap();
    }
    #[test]
    fn inner_stock_boundary_rejects_a_separate_pocket_loop() {
        let p = [Vec3::new(0., 0., 0.), Vec3::new(1., 0., 0.), Vec3::new(1., 1., 0.), Vec3::new(0., 1., 0.)];
        let edges = (0..4)
            .map(|i| (p[i], p[(i + 1) % 4]))
            .chain((0..4).map(|i| (p[i] + Vec3::X * 3., p[(i + 1) % 4] + Vec3::X * 3.)))
            .collect();
        assert!(single_boundary(edges).is_err());
    }
}
