//! Compare current analytic surfaces and complete trim-boundary coverage with the
//! reconstructed member. Meshes supply topology indices only; all compared curves
//! come from the kernel's bounded, whole-curve planar projection API.
use super::*;
use kernel::{Body, FaceSurface};
const EPS: f64 = 0.002;
#[derive(Clone, Debug)]
struct Surface {
    kind: (u8, usize, bool),
    values: Vec<f64>,
    bounds: Option<[Vec3; 2]>,
}
impl Surface {
    fn same(&self, b: &Self, eps: f64) -> bool {
        if self.kind == (0, 3, false) && b.kind == self.kind {
            let (Some(a), Some(bb)) = (self.values.get(..4), b.values.get(..4)) else {
                return false;
            };
            let (Some(bounds), Some(bounds2)) = (self.bounds, b.bounds) else {
                return false;
            };
            return a[..3].iter().zip(&bb[..3]).map(|(x, y)| x * y).sum::<f64>() > 0.99
                && [bounds, bounds2].into_iter().all(|bs| {
                    corners(bs).into_iter().all(|p| {
                        ((a[0] - bb[0]) * p.x + (a[1] - bb[1]) * p.y + (a[2] - bb[2]) * p.z - (a[3] - bb[3])).abs() < eps
                    })
                });
        }
        self.kind == b.kind
            && self.values.len() == b.values.len()
            && self
                .values
                .iter()
                .zip(&b.values)
                .enumerate()
                .all(|(i, (a, b))| (a - b).abs() < if self.kind.0 == 0 && self.kind.1 == 3 && i < 3 { 1e-8 } else { eps })
    }
}
#[derive(Clone, Debug)]
enum Piece {
    Line(Vec3, Vec3),
    BoundedLine(Vec3, Vec3, f64),
    Arc { plane: usize, center: Vec3, r: f64, start: f64, sweep: f64 },
    CylinderArc { axis: usize, center: Vec2, r: f64, plane: [f64; 4], bounds: [Vec3; 2], error: f64, start: f64, sweep: f64 },
}
fn corners(b: [Vec3; 2]) -> Vec<Vec3> {
    let mut p = Vec::new();
    for x in [b[0].x, b[1].x] {
        for y in [b[0].y, b[1].y] {
            for z in [b[0].z, b[1].z] {
                p.push(Vec3::new(x, y, z));
            }
        }
    }
    p
}
fn axial_plane_difference(a: [f64; 4], b: [f64; 4], axis: usize, bounds: [Vec3; 2]) -> f64 {
    if a[axis].abs() < 1e-5 || b[axis].abs() < 1e-5 {
        return f64::INFINITY;
    }
    corners(bounds)
        .into_iter()
        .map(|p| {
            let value = |n: [f64; 4]| (n[3] - (0..3).filter(|i| *i != axis).map(|i| n[i] * at(p, i)).sum::<f64>()) / n[axis];
            (value(a) - value(b)).abs()
        })
        .fold(0.0, f64::max)
}
struct Group {
    surface: Surface,
    edges: Vec<Piece>,
}
#[derive(Clone, Copy)]
struct RootPolicy {
    ends: [EndPlane; 2],
    roots: [[f64; 3]; 4],
    source: bool,
}
fn root_trim_spans(
    curves: &[Vec<[f64; 3]>],
    r: f64,
    factor: f64,
    projection: f64,
    eps: f64,
    allowance: f64,
) -> Result<Vec<(f64, f64, f64)>> {
    let endpoint = |h: &[f64; 3]| (h[0].hypot(h[1]) / h[2] - r).abs();
    let endpoints = curves.first().and_then(|c| c.first()).zip(curves.last().and_then(|c| c.last()));
    if !endpoints.is_some_and(|(a, b)| endpoint(a).max(endpoint(b)) + projection < eps * factor * 0.5) {
        return Err("Root trim endpoints do not join the longitudinal stock within the tight comparison limit.".into());
    }
    let mut work = 262_144usize;
    let mut spans = Vec::new();
    for c in curves {
        spans.extend(mitre_geometry::circle(c, r, allowance * factor - projection, &mut work)?);
    }
    Ok(spans)
}
fn axis(v: Vec3) -> Result<usize> {
    [v.x, v.y, v.z].iter().position(|n| n.abs() > 1.0 - 1e-9).ok_or_else(|| "Non-principal surface axis.".into())
}
fn at(v: Vec3, i: usize) -> f64 {
    match i {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

struct LocalFace {
    body: Body,
    edges: Vec<Vec<Vec3>>,
}
fn local_projection(
    body: &Body,
    cache: &mut [Option<LocalFace>],
    adjacent: &[u32],
    original: &[Vec3],
    plane: &Plane,
) -> Result<(Vec<Seg2>, f64)> {
    let mut candidates = Vec::new();
    for f in adjacent {
        let f = *f as usize;
        let slot = cache.get_mut(f).ok_or("Invalid local face index.")?;
        if slot.is_none() {
            let sheet = super::mitre_geometry::face_sheet(body, f)?;
            let mesh = sheet.tessellate(0.02).map_err(err)?;
            *slot = Some(LocalFace { body: sheet, edges: mesh.edges });
        }
        let sheet = slot.as_ref().ok_or("Missing local face.")?;
        // remove_faces preserves exact edge curves. Match the retained topology
        // to its original index, reject ambiguous matches. Meshes select indices;
        // only the public whole-curve representation is compared below.
        let same = |a: &[Vec3], b: &[Vec3]| a.len() == b.len() && a.iter().zip(b).all(|(a, b)| a.dist(*b) < 1e-7);
        let reversed: Vec<_> = original.iter().copied().rev().collect();
        let found: Vec<_> =
            sheet.edges.iter().enumerate().filter(|(_, e)| same(e, original) || same(e, &reversed)).map(|(i, _)| i).collect();
        if found.len() == 1 {
            candidates.push((sheet.body.size(), f, found[0]));
        }
    }
    candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (size, f, edge) in candidates {
        let sheet = cache[f].as_ref().ok_or("Missing local curve carrier.")?;
        let tolerance = 0.00001_f64.min((size * 1e-7).max(1e-9) * 10.0);
        if let Some(Some(spans)) = sheet.body.planar_edges_with_tolerance(plane, &[edge], tolerance).into_iter().next() {
            return Ok((spans, 2.0 * tolerance + 1e-8));
        }
    }
    Err("No unambiguous local whole-curve projection; a caller-controlled kernel projection tolerance is required.".into())
}
fn groups(
    body: &Body,
    mitre_tolerance: Option<f64>,
    plate: bool,
    eps: f64,
    root_policy: Option<RootPolicy>,
    report: &mut Option<mitre_geometry::RootTrimInfo>,
) -> Result<Vec<Group>> {
    let _timing = check_timing::stage("boundaries.groups");
    let mitre = mitre_tolerance.is_some();
    if mitre && body.edge_count() > 4096 {
        return Err("Mitre boundary topology exceeds its 4096-edge work budget.".into());
    }
    let mesh = body.tessellate(0.02).map_err(err)?;
    let bb = body.outline_bounds();
    let bounds = [bb.min, bb.max];
    if mesh.edge_faces.len() != body.edge_count() {
        return Err("Incomplete boundary topology; export blocked.".into());
    }
    let mut groups: Vec<Group> = Vec::new();
    let mut face_groups = Vec::new();
    let mut face_planes = Vec::new();
    let aliases = if mitre { super::mitre_geometry::detect(body)?.map(|d| d.aliases).unwrap_or_default() } else { vec![] };
    let mut local_faces: Vec<Option<LocalFace>> = (0..body.face_count()).map(|_| None).collect();
    for f in 0..body.face_count() {
        let surface = match kernel::face_surface(body, f) {
            Some(FaceSurface::Plane { normal, point }) => {
                let n: Vec3 = normal.into();
                face_planes.push(Plane::from_normal(point, n));
                if mitre || plate {
                    let (n, point) = if let Some((_, main)) = aliases.iter().find(|(facet, _)| *facet == f) {
                        match kernel::face_surface(body, *main) {
                            Some(FaceSurface::Plane { normal, point }) => (Vec3::from(normal), point),
                            _ => return Err("Residual alias has no verified planar cut.".into()),
                        }
                    } else {
                        (n, point)
                    };
                    Surface { kind: (0, 3, false), values: vec![n.x, n.y, n.z, n.dot(point)], bounds: Some(bounds) }
                } else {
                    let i = axis(n)?;
                    Surface { kind: (0, i, at(n, i) > 0.0), values: vec![at(point, i)], bounds: None }
                }
            }
            Some(FaceSurface::Cylinder { origin, axis: a, radius }) => {
                face_planes.push(None);
                let i = axis(a.into())?;
                let c = kernel::cylinder_face(body, &mesh, f).ok_or("Unmeasured cylinder surface.")?;
                let mut values: Vec<f64> = [origin.x, origin.y, origin.z]
                    .into_iter()
                    .enumerate()
                    .filter_map(|(j, v)| (i != j).then_some(v))
                    .chain([radius])
                    .collect();
                if let Some(policy) = root_policy.filter(|p| !p.source && i == 0 && c.internal) {
                    // A loft may fit a slightly displaced cylinder to the exact
                    // rational ellipse. The target is the requested NC1 stock:
                    // require a unique fit within the ordinary 0.002 mm stock
                    // limit, then certify its complete trims against that stock.
                    let matching: Vec<_> =
                        policy.roots.iter().filter(|root| root.iter().zip(&values).all(|(a, b)| (a - b).abs() < EPS)).collect();
                    if matching.len() != 1 {
                        return Err("Reconstructed I root does not match its nominal stock support within 0.002 mm.".into());
                    }
                    values = matching.first().ok_or("Missing nominal I root.")?.to_vec();
                }
                Surface { kind: (1, i, c.internal), values, bounds: None }
            }
            _ => return Err("Unknown analytic surface in the current solid.".into()),
        };
        let group = groups.iter().position(|g| g.surface.same(&surface, eps)).unwrap_or_else(|| {
            groups.push(Group { surface, edges: Vec::new() });
            groups.len() - 1
        });
        face_groups.push(group);
    }
    let indices: Vec<_> = (0..body.edge_count()).collect();
    let planes = [Plane::XY, Plane::XZ, Plane::YZ];
    let projection_tolerance = plate::projection_tolerance(body.size());
    let projected: Vec<_> = planes
        .iter()
        .map(|p| {
            if plate {
                body.planar_edges_with_tolerance(p, &indices, projection_tolerance)
            } else {
                body.planar_edges(p, &indices)
            }
        })
        .collect();
    let mut piece_count = 0usize;
    for (edge, adjacent) in mesh.edge_faces.iter().enumerate() {
        if adjacent.len() == 1 {
            // A periodic cylindrical face can use the same axial edge twice;
            // edge_faces deliberately lists its face only once. A valid closed
            // shell plus an exact axial line identifies this internal seam.
            let group = adjacent.first().and_then(|f| face_groups.get(*f as usize)).and_then(|g| groups.get(*g));
            if let Some(group) = group.filter(|g| g.surface.kind.0 == 1) {
                let axis = match group.surface.kind.1 {
                    0 => Vec3::X,
                    1 => Vec3::Y,
                    _ => Vec3::Z,
                };
                let axial = planes.iter().enumerate().any(|(p, plane)| {
                    projected.get(p).and_then(|v| v.get(edge)).and_then(Option::as_ref).is_some_and(|segs| {
                        !segs.is_empty()
                            && segs.iter().all(|s| match s {
                                Seg2::Line { a, b } => {
                                    let d = plane.dir_to_world(*b - *a);
                                    d.len() > EPS && d.cross(axis).len() < EPS
                                }
                                _ => false,
                            })
                    })
                });
                if axial {
                    continue;
                }
            }
        }
        if adjacent.len() != 2 {
            return Err(format!(
                "Boundary edge {edge} has incident faces {adjacent:?}; expected two or a closed cylinder's axial seam."
            ));
        }
        let owners: Vec<_> = adjacent
            .iter()
            .map(|f| face_groups.get(*f as usize).copied().ok_or("Invalid boundary face index."))
            .collect::<std::result::Result<_, _>>()?;
        let first = owners.first().copied().ok_or("Unowned boundary edge.")?;
        if owners.iter().all(|o| *o == first) {
            continue;
        } // An internal seam of one analytic support.
        let mut pieces = None;
        if mitre {
            let plane = adjacent
                .iter()
                .find_map(|f| face_planes.get(*f as usize).copied().flatten())
                .ok_or("A mitre boundary has no planar owner.")?;
            let height =
                mesh.edges.get(edge).and_then(|e| e.first()).map(|v| plane.height(*v)).ok_or("Missing mitre edge point.")?;
            let world = |p: Vec2| plane.to_world(p) + plane.normal() * height;
            let original = mesh.edges.get(edge).ok_or("Missing source edge topology.")?;
            let (segments, projection_error) = local_projection(body, &mut local_faces, adjacent, original, &plane)?;
            let cylinder = owners.iter().filter_map(|i| groups.get(*i)).find(|g| g.surface.kind.0 == 1);
            let mut out = Vec::new();
            if let Some(cyl) = cylinder.filter(|g| at(plane.normal(), g.surface.kind.1).abs() > 1e-5) {
                let axis = cyl.surface.kind.1;
                let v = &cyl.surface.values;
                let (&cx, &cy, &r) = (
                    v.first().ok_or("Cylinder centre missing.")?,
                    v.get(1).ok_or("Cylinder centre missing.")?,
                    v.get(2).ok_or("Cylinder radius missing.")?,
                );
                let center = Vec2::new(cx, cy);
                let mut n = plane.normal();
                let mut d = n.dot(plane.origin) + height;
                let largest = [n.x.abs(), n.y.abs(), n.z.abs()]
                    .into_iter()
                    .enumerate()
                    .max_by(|a, b| a.1.total_cmp(&b.1))
                    .map(|v| v.0)
                    .ok_or("Invalid plane normal.")?;
                if at(n, largest) < 0.0 {
                    n = -n;
                    d = -d;
                }
                let key = [n.x, n.y, n.z, d];
                // Reserve the rest of the 3D comparison budget for both curve
                // representations, their projection bounds and support changes.
                let budget = eps * 0.125 * at(n, axis).abs();
                let factor = at(n, axis).abs();
                let mut curves = Vec::new();
                for s in segments {
                    let map = |p: Vec2| {
                        let p = world(p);
                        (match axis {
                            0 => Vec2::new(p.y, p.z),
                            1 => Vec2::new(p.x, p.z),
                            _ => Vec2::new(p.x, p.y),
                        }) - center
                    };
                    curves.extend(super::mitre_geometry::controls(s, map)?);
                }
                let certify = |budget: f64| -> Result<Vec<(f64, f64, f64)>> {
                    let mut work = 262_144usize;
                    let mut spans = Vec::new();
                    for controls in &curves {
                        spans.extend(super::mitre_geometry::circle(controls, r, budget, &mut work)?);
                    }
                    Ok(spans)
                };
                let mut certified = certify(budget);
                // Keep the tight certificate first. An explicitly larger
                // total tolerance may fund a larger source-curve error;
                // final bidirectional coverage still charges both errors,
                // support changes and projection uncertainty in full.
                if certified.is_err() && mitre_tolerance.is_some_and(|tol| tol > mitre_geometry::TOL) {
                    certified = certify(eps * 0.95 * factor);
                }
                let imported = body.face_sources().is_some_and(|sources| {
                    adjacent.iter().all(|f| matches!(sources.get(*f as usize), Some(Some(kernel::FaceSource::Imported { .. }))))
                });
                let eligible = axis == 0
                    && cyl.surface.kind.2
                    && root_policy.is_some_and(|policy| {
                        if !policy.source || !imported {
                            return false;
                        }
                        policy.ends.into_iter().any(|end| {
                            let p = [1.0, -end.dx_dy, -end.dx_dz, end.x_at_zero_mm];
                            axial_plane_difference(key, p, 0, bounds) < eps
                        })
                    });
                let mut normalized = false;
                if eligible {
                    // Endpoints must still join the unchanged longitudinal roots
                    // and walls tightly. Interior control points may approximate
                    // the ellipse, but every point and its angular ordering are
                    // certified before using the nominal intersection.
                    certified =
                        root_trim_spans(&curves, r, factor, projection_error, eps, mitre_geometry::ROOT_TRIM_ALLOWANCE_MM);
                    if let Ok(spans) = &certified {
                        let bound = spans.iter().map(|(_, _, radial)| (radial + projection_error) / factor).fold(0.0, f64::max);
                        let info = report.get_or_insert(mitre_geometry::RootTrimInfo {
                            allowance_mm: mitre_geometry::ROOT_TRIM_ALLOWANCE_MM,
                            maximum_bound_mm: 0.0,
                            edge_count: 0,
                        });
                        info.maximum_bound_mm = info.maximum_bound_mm.max(bound);
                        info.edge_count += 1;
                        normalized = true;
                    }
                }
                for (start, sweep, radial) in
                    certified.map_err(|e| format!("Edge {edge}, cylinder axis {axis}, carrier {key:?}: {e}"))?
                {
                    let error = (if normalized { 0.0 } else { radial } + projection_error) / factor;
                    out.push(Piece::CylinderArc { axis, center, r, plane: key, bounds, error, start, sweep });
                }
            } else {
                for s in segments {
                    if let Seg2::Line { a, b } = s {
                        out.push(Piece::BoundedLine(world(a), world(b), projection_error));
                    } else {
                        return Err("Non-linear trim between longitudinal planar supports is unsupported.".into());
                    }
                }
            }
            pieces = Some(out);
        }
        if !mitre {
            for (p, plane) in planes.iter().enumerate() {
                let Some(Some(segments)) = projected.get(p).and_then(|v| v.get(edge)) else { continue };
                if segments.iter().any(|s| !matches!(s, Seg2::Line { .. } | Seg2::Arc { .. })) {
                    continue;
                }
                let height =
                    mesh.edges.get(edge).and_then(|e| e.first()).map(|v| plane.height(*v)).ok_or("Missing boundary point.")?;
                let normal = plane.normal();
                let mut out = Vec::new();
                for s in segments {
                    out.push(match *s {
                        Seg2::Line { a, b } => {
                            Piece::Line(plane.to_world(a) + normal * height, plane.to_world(b) + normal * height)
                        }
                        Seg2::Arc { center, radius, start, sweep } => {
                            Piece::Arc { plane: p, center: plane.to_world(center) + normal * height, r: radius, start, sweep }
                        }
                        _ => return Err("Unsupported boundary curve.".into()),
                    });
                }
                pieces = Some(out);
                break;
            }
        }
        let pieces=pieces.ok_or_else(||format!("Boundary edge {edge} has no bounded principal-plane line/circular arc: projections {:?}; endpoints {:?}. Export blocked.",projected.iter().map(|v|v.get(edge)).collect::<Vec<_>>(),mesh.edges.get(edge)))?;
        piece_count = piece_count.checked_add(pieces.len()).ok_or("Boundary count overflow.")?;
        if mitre && piece_count > 32768 {
            return Err("Mitre curve comparison exceeds its piece budget.".into());
        }
        for owner in owners {
            let group = groups.get_mut(owner).ok_or("Invalid support group.")?;
            group.edges.extend(pieces.clone());
        }
    }
    if groups.iter().any(|g| g.edges.is_empty()) {
        return Err("An analytic surface has no accounted trim boundary.".into());
    }
    Ok(groups)
}
fn cover(lo: f64, hi: f64, mut pieces: Vec<(f64, f64)>, eps: f64) -> bool {
    pieces.retain(|(a, b)| b - a > eps * 0.01 && *b > lo && *a < hi);
    for p in &mut pieces {
        p.0 = p.0.max(lo);
        p.1 = p.1.min(hi);
    }
    pieces.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut end = lo;
    for (a, b) in pieces {
        if a > end + eps || b.min(end) - a > eps {
            return false;
        }
        end = end.max(b);
    }
    end >= hi - eps
}
fn angles(start: f64, sweep: f64) -> Vec<(f64, f64)> {
    let tau = std::f64::consts::TAU;
    let a = (if sweep < 0.0 { start + sweep } else { start }).rem_euclid(tau);
    let b = a + sweep.abs();
    if b <= tau { vec![(a, b)] } else { vec![(a, tau), (0.0, b - tau)] }
}
fn accounted(source: &Piece, targets: &[Piece], eps: f64) -> bool {
    match source {
        Piece::BoundedLine(a, b, error) => {
            let Some(dir) = (*b - *a).normalized() else { return false };
            let length = a.dist(*b);
            let mut intervals = Vec::new();
            for target in targets {
                let Piece::BoundedLine(c, d, other_error) = target else { continue };
                let Some(u) = (*d - *c).normalized() else { continue };
                let radius = eps - error - other_error - 1e-8;
                if radius <= 0.0 {
                    continue;
                }
                let (alpha, beta, limit) = ((*a - *c).dot(u), dir.dot(u), c.dist(*d));
                let mut breaks = vec![0.0, length];
                if beta.abs() > 1e-12 {
                    for s in [0.0, limit] {
                        let t = (s - alpha) / beta;
                        if t > 0.0 && t < length {
                            breaks.push(t);
                        }
                    }
                }
                breaks.sort_by(f64::total_cmp);
                for span in breaks.windows(2) {
                    let (lo, hi) = (span[0], span[1]);
                    let s = alpha + beta * (lo + hi) * 0.5;
                    let (v, offset) = if s < 0.0 {
                        (dir, *a - *c)
                    } else if s > limit {
                        (dir, *a - *d)
                    } else {
                        (dir - u * beta, *a - *c - u * alpha)
                    };
                    // Solve the exact line/segment capsule inequality on each
                    // nearest-feature interval. This also covers a short facet
                    // edge near a longer oblique edge without dropping it.
                    let offset = offset + v * lo;
                    let aa = v.len2();
                    if aa < 1e-24 {
                        if offset.len() <= radius {
                            intervals.push((lo, hi));
                        }
                    } else {
                        let centre = -offset.dot(v) / aa;
                        let nearest = offset + v * centre;
                        let remaining = radius * radius - nearest.len2();
                        if remaining >= 0.0 {
                            let half = (remaining / aa).sqrt();
                            let low = lo.max(lo + centre - half);
                            let high = hi.min(lo + centre + half);
                            if high >= low {
                                intervals.push((low, high));
                            }
                        }
                    }
                }
            }
            intervals.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut covered: f64 = 0.0;
            for (lo, hi) in intervals {
                if lo > covered + 1e-9 {
                    return false;
                }
                covered = covered.max(hi);
            }
            covered >= length - 1e-9
        }
        Piece::Line(a, b) => {
            let Some(dir) = (*b - *a).normalized() else { return false };
            let intervals = targets
                .iter()
                .filter_map(|target| {
                    let Piece::Line(c, d) = target else { return None };
                    if (*c - *a).cross(dir).len() > eps || (*d - *a).cross(dir).len() > eps {
                        return None;
                    }
                    let (c, d) = ((*c - *a).dot(dir), (*d - *a).dot(dir));
                    Some((c.min(d), c.max(d)))
                })
                .collect();
            cover(0.0, a.dist(*b), intervals, eps)
        }
        Piece::Arc { plane, center, r, start, sweep } => {
            let targets: Vec<_> = targets
                .iter()
                .filter_map(|target| {
                    let Piece::Arc { plane: p, center: c, r: q, start: a, sweep: b } = target else { return None };
                    (*p == *plane && c.dist(*center) < eps && (r - q).abs() < eps).then(|| angles(*a, *b))
                })
                .flatten()
                .collect();
            angles(*start, *sweep).into_iter().all(|(a, b)| cover(a, b, targets.clone(), eps / r))
        }
        Piece::CylinderArc { axis, center, r, plane, bounds, error, start, sweep } => {
            let factor = plane.get(*axis).copied().unwrap_or(0.0).abs();
            let mut remaining = eps;
            let targets: Vec<_> = targets
                .iter()
                .filter_map(|target| {
                    let Piece::CylinderArc {
                        axis: i,
                        center: c,
                        r: q,
                        plane: p,
                        bounds: bb,
                        error: other_error,
                        start: a,
                        sweep: b,
                    } = target
                    else {
                        return None;
                    };
                    let cond = factor.min(p[*axis].abs());
                    let delta = axial_plane_difference(*plane, *p, *axis, *bounds)
                        .max(axial_plane_difference(*plane, *p, *axis, *bb))
                        + (center.dist(*c) + (r - q).abs()) / cond
                        + error
                        + other_error;
                    if *axis == *i && delta < eps {
                        remaining = remaining.min(eps - delta);
                        Some(angles(*a, *b))
                    } else {
                        None
                    }
                })
                .flatten()
                .collect();
            angles(*start, *sweep).into_iter().all(|(a, b)| cover(a, b, targets.clone(), remaining * factor / r))
        }
    }
}
pub(super) fn equivalent(current: &Body, expected: &Body) -> Result<()> {
    compare(current, expected, None, false)
}
/// Plate-only general planar supports. Existing section recognition stays axial.
pub(super) fn equivalent_plate(current: &Body, expected: &Body) -> Result<()> {
    compare(current, expected, None, true)
}
/// Compare the original selected DXF curves directly with extracted cap curves.
/// This checks input preservation independently of the extrusion implementation.
pub(super) fn equivalent_plate_regions(current: &Region2, expected: &Region2, projection: f64) -> Result<()> {
    let eps = (EPS - projection) / 3.0;
    if eps <= 0.0 || current.holes.len() != expected.holes.len() {
        return Err("DXF plate boundary count/precision mismatch.".into());
    }
    let pieces = |lp: &Loop2| -> Result<Vec<Piece>> {
        lp.segs
            .iter()
            .map(|s| match *s {
                Seg2::Line { a, b } => Ok(Piece::Line(Vec3::new(a.x, a.y, 0.0), Vec3::new(b.x, b.y, 0.0))),
                Seg2::Arc { center, radius, start, sweep } => {
                    Ok(Piece::Arc { plane: 0, center: Vec3::new(center.x, center.y, 0.0), r: radius, start, sweep })
                }
                _ => Err("Unsupported selected DXF curve.".into()),
            })
            .collect()
    };
    let matches = |a: &Loop2, b: &Loop2| -> Result<bool> {
        let a = pieces(a)?;
        let b = pieces(b)?;
        Ok(a.iter().all(|s| accounted(s, &b, eps)) && b.iter().all(|s| accounted(s, &a, eps)))
    };
    if !matches(&current.outer, &expected.outer)? {
        return Err("DXF outer boundary changed during solid construction.".into());
    }
    let mut used = vec![false; expected.holes.len()];
    for h in &current.holes {
        let mut candidates = Vec::new();
        for (i, e) in expected.holes.iter().enumerate() {
            if !used[i] && matches(h, e)? {
                candidates.push(i);
            }
        }
        if candidates.len() != 1 {
            return Err("DXF internal cutting boundary changed or is ambiguous after construction.".into());
        }
        used[candidates[0]] = true;
    }
    Ok(())
}
#[cfg(test)]
pub(super) fn equivalent_mitre(current: &Body, expected: &Body) -> Result<()> {
    equivalent_mitre_with_tolerance(current, expected, mitre_geometry::TOL)
}
#[cfg(test)]
pub(super) fn equivalent_mitre_with_tolerance(current: &Body, expected: &Body, tolerance: f64) -> Result<()> {
    let options = VerificationOptions::new(tolerance)?;
    compare(current, expected, Some(options.mitre_tolerance_mm), false)
}
fn compare(current: &Body, expected: &Body, mitre_tolerance: Option<f64>, plate: bool) -> Result<()> {
    compare_with_roots(current, expected, mitre_tolerance, plate, None).map(|_| ())
}
/// Called only after the I recognizer has established the four stock roots.
pub(super) fn equivalent_i_mitre(
    current: &Body,
    expected: &Body,
    tolerance: f64,
    ends: [EndPlane; 2],
    roots: [[f64; 3]; 4],
) -> Result<Option<mitre_geometry::RootTrimInfo>> {
    VerificationOptions::new(tolerance)?;
    if compare(current, expected, Some(tolerance), false).is_ok() {
        return Ok(None);
    }
    compare_with_roots(current, expected, Some(tolerance), false, Some(RootPolicy { ends, roots, source: true }))
}
fn compare_with_roots(
    current: &Body,
    expected: &Body,
    mitre_tolerance: Option<f64>,
    plate: bool,
    root_policy: Option<RootPolicy>,
) -> Result<Option<mitre_geometry::RootTrimInfo>> {
    let _timing = check_timing::stage("boundaries.compare");
    let mitre = mitre_tolerance.is_some();
    let eps = if plate {
        // Arc coverage compares centre, radius and angular endpoint coverage.
        // Reserve their additive worst case, as well as both projection bounds.
        let projection = plate::projection_error(current.size()) + plate::projection_error(expected.size());
        (EPS - projection) / 3.0
    } else {
        mitre_tolerance.map(|tol| tol - super::spline_roots::SURFACE_BUDGET).unwrap_or(EPS)
    };
    if eps <= 0.0 {
        return Err("Plate whole-curve projection bounds exhaust the 0.002 mm comparison budget.".into());
    }
    if !current.validity().is_empty() || !expected.validity().is_empty() {
        return Err("Only valid closed reconstructed and current solids can be compared.".into());
    }
    if mitre {
        super::mitre_geometry::verify_residual_target(current, expected, eps)?;
    }
    let mut report = None;
    let a = groups(current, mitre_tolerance, plate, eps, root_policy, &mut report).map_err(|e| format!("Current solid: {e}"))?;
    if root_policy.is_some() && report.is_none() {
        return Err("No eligible imported I-root/end trim was certified for the separate STEP allowance.".into());
    }
    let b = groups(expected, mitre_tolerance, plate, eps, root_policy.map(|p| RootPolicy { source: false, ..p }), &mut None)
        .map_err(|e| format!("Reconstructed member: {e}"))?;
    if a.len() != b.len() {
        return Err(format!(
            "Current solid has {} analytic surface groups; the reconstructed member has {}. Export blocked.",
            a.len(),
            b.len()
        ));
    }
    let mut used = vec![false; b.len()];
    for from in &a {
        let candidates: Vec<_> = b
            .iter()
            .enumerate()
            .filter(|(i, to)| !used.get(*i).copied().unwrap_or(true) && from.surface.same(&to.surface, eps))
            .collect();
        if candidates.len() != 1 {
            return Err("An analytic face support is missing, ambiguous or unrecognised.".into());
        }
        let (i, to) = candidates.first().copied().ok_or("Missing face support.")?;
        if !from.edges.iter().all(|e| accounted(e, &to.edges, eps)) || !to.edges.iter().all(|e| accounted(e, &from.edges, eps)) {
            return Err(format!(
                "Trim boundary mismatch on {:?}: current {:?}; reconstructed {:?}. Export blocked.",
                from.surface,
                from.edges.iter().find(|e| !accounted(e, &to.edges, eps)),
                to.edges.iter().find(|e| !accounted(e, &from.edges, eps))
            ));
        }
        if let Some(u) = used.get_mut(i) {
            *u = true;
        }
    }
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn root_trim_allowance_bounds_the_interior_but_keeps_endpoints_tight() {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let mut c = vec![[10.0, 0.0, 1.0], [10.0 * w + 0.2, 10.0 * w, w], [0.0, 10.0, 1.0]];
        // At 60 degrees, a radial error is doubled on the cut plane.
        assert!(mitre_geometry::circle(&c, 10.0, 0.02 * 0.5, &mut 262_144).is_err());
        let spans = root_trim_spans(&[c.clone()], 10.0, 0.5, 0.00001, 0.0199, 0.5).unwrap();
        assert!(spans.iter().all(|(_, _, radial)| (radial + 0.00001) / 0.5 <= 0.5));
        c.reverse();
        assert!(root_trim_spans(&[c.clone()], 10.0, 0.5, 0.00001, 0.0199, 0.5).unwrap().iter().all(|(_, s, _)| *s < 0.0));
        c[1][0] += 2.0;
        assert!(root_trim_spans(&[c], 10.0, 0.5, 0.00001, 0.0199, 0.5).is_err());
        let displaced_endpoint = vec![[10.02, 0.0, 1.0], [10.0 * w, 10.0 * w, w], [0.0, 10.0, 1.0]];
        assert!(root_trim_spans(&[displaced_endpoint], 10.0, 0.5, 0.00001, 0.0199, 0.5).is_err());
        let invalid_weights = vec![[10.0, 0.0, 1.0], [1.0, 1.0, -0.5], [0.0, 10.0, 1.0]];
        assert!(root_trim_spans(&[invalid_weights], 10.0, 0.5, 0.00001, 0.0199, 0.5).is_err());
    }
    #[test]
    fn boundary_coverage_handles_arc_seams_and_rejects_gaps_or_duplicates() {
        let circle = Piece::Arc { plane: 0, center: Vec3::ZERO, r: 10.0, start: 0.0, sweep: std::f64::consts::TAU };
        let half = |start| Piece::Arc { plane: 0, center: Vec3::ZERO, r: 10.0, start, sweep: -std::f64::consts::PI };
        assert!(accounted(&circle, &[half(1.0), half(1.0 + std::f64::consts::PI)], EPS));
        assert!(!accounted(&circle, &[half(1.0)], EPS));
        assert!(!accounted(&circle, &[half(1.0), half(1.0)], EPS));
        assert!(!cover(0.0, 100.0, vec![(0.0, 49.0), (50.0, 100.0)], EPS));
        assert!(cover(0.0, 100.0, vec![(0.0, 100.0), (-20.0, 0.0001)], EPS));
        assert!(!cover(0.0, 100.0, vec![(0.0, 100.0), (-20.0, 0.1)], EPS));
    }
}
