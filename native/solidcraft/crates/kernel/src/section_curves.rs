//! A conservative section reader for intact prismatic wall intervals. It carries
//! actual parallel end curves, never a fitted cylinder or a display polyline.
use mt::{BoundedCurve, ParametricCurve};
use solidcraft_geom::{Plane, Seg2, Vec2, Vec3};
use truck_modeling as mt;

use crate::body::from_p3;
use crate::{Body, Result, guard};

const TOL: f64 = 1e-7;
const MAX_CONTROLS: usize = 4096;

fn points(curve: &mt::Curve, work: &mut usize) -> Option<Vec<Vec3>> {
    let count = match curve {
        mt::Curve::Line(_) => 2,
        mt::Curve::BSplineCurve(b) => b.control_points().len(),
        mt::Curve::NurbsCurve(b) => b.control_points().len(),
        _ => return None,
    };
    if count > MAX_CONTROLS {
        return None;
    }
    *work = work.checked_sub(count)?;
    let p = match curve {
        mt::Curve::Line(l) => vec![from_p3(l.0), from_p3(l.1)],
        mt::Curve::BSplineCurve(b) if b.control_points().len() <= MAX_CONTROLS => b.control_points().iter().copied().map(from_p3).collect(),
        mt::Curve::NurbsCurve(b) if b.control_points().len() <= MAX_CONTROLS => {
            let max = b.control_points().iter().map(|p| p.w).fold(0.0, f64::max);
            if !max.is_finite() || max <= 0.0 {
                return None;
            }
            b.control_points().iter().map(|p| (p.w / max >= 1e-12).then(|| Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w))).collect::<Option<Vec<_>>>()?
        }
        _ => return None,
    };
    p.iter().all(|p| p.is_finite()).then_some(p)
}

// A two-control, degree-one parameter with the same translation and weight
// ratio at every transverse control. Together with wall_along this rules out
// mixed rational weights, axial folds, tapers and curved longitudinal rails.
fn linear_wall(surface: &mt::Surface, d: Vec3, work: &mut usize) -> bool {
    if !crate::prism::wall_along(surface, d, TOL, work) {
        return false;
    }
    let (degree, rows): ((usize, usize), Vec<Vec<(Vec3, f64)>>) = match surface {
        mt::Surface::RevolutedCurve(_) => return true,
        mt::Surface::BSplineSurface(b) => (b.degrees(), b.control_points().iter().map(|r| r.iter().map(|p| (from_p3(*p), 1.0)).collect()).collect()),
        mt::Surface::NurbsSurface(b) => (
            (b.udegree(), b.vdegree()),
            b.control_points().iter().map(|r| r.iter().map(|p| (Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w), p.w)).collect()).collect(),
        ),
        _ => return false,
    };
    let (nu, nv) = (rows.len(), rows.first().map_or(0, Vec::len));
    for transpose in [false, true] {
        let (groups, count, deg) = if transpose { (nv, nu, degree.0) } else { (nu, nv, degree.1) };
        if count != 2 || deg != 1 || groups == 0 {
            continue;
        }
        let at = |i: usize, j: usize| if transpose { rows[j][i] } else { rows[i][j] };
        let delta = at(0, 1).0 - at(0, 0).0;
        let ratio = at(0, 1).1 / at(0, 0).1;
        if delta.dot(d).abs() <= TOL || delta.cross(d).len() > TOL * 1e-3 {
            continue;
        }
        if (0..groups).all(|i| {
            let (a, b) = (at(i, 0), at(i, 1));
            (b.0 - a.0 - delta).len() < TOL * 1e-3 && (b.1 / a.1 - ratio).abs() <= ratio.abs() * 1e-12
        }) {
            return true;
        }
    }
    false
}

fn path(mut edges: Vec<Seg2>, start: Vec2, end: Vec2) -> Option<Vec<Seg2>> {
    let mut at = start;
    let mut ordered = Vec::new();
    while !edges.is_empty() {
        let found: Vec<_> = edges
            .iter()
            .enumerate()
            .filter_map(|(i, s)| {
                let a = s.start().dist(at) <= TOL * 4.0;
                let b = s.end().dist(at) <= TOL * 4.0;
                (a != b).then_some((i, b))
            })
            .collect();
        let [(i, reverse)] = found.as_slice() else {
            return None;
        };
        let s = edges.remove(*i);
        let s = if *reverse { s.reversed() } else { s };
        at = s.end();
        ordered.push(s);
    }
    (at.dist(end) <= TOL * 4.0).then_some(ordered)
}

fn read(body: &Body, plane: &Plane) -> Option<Vec<Seg2>> {
    if body.is_mesh() || body.is_surface() || body.face_count() > 512 || body.edge_count() > 4096 {
        return None;
    }
    let d = plane.normal();
    let mut out = Vec::new();
    let mut wall_work = 262_144;
    let mut curve_work = 2_000_000;
    for face in body.solid.face_iter() {
        let surface = face.surface();
        let planar = if let mt::Surface::Plane(p) = &surface {
            let n = p.normal();
            Some(Vec3::new(n.x, n.y, n.z))
        } else {
            None
        };
        if planar.is_none() && !linear_wall(&surface, d, &mut wall_work) {
            return None;
        }
        let mut sides = Vec::new();
        let mut rails = Vec::new();
        for edge in face.edge_iter() {
            let c = edge.oriented_curve();
            let controls = points(&c, &mut curve_work)?;
            let (lo, hi) = controls.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                let h = plane.height(*p);
                let uncertainty = (p.len() + plane.origin.len()) * f64::EPSILON * 256.0;
                (lo.min(h - uncertainty), hi.max(h + uncertainty))
            });
            let side = if lo > TOL {
                1
            } else if hi < -TOL {
                -1
            } else {
                let mt::Curve::Line(_) = c else {
                    return None;
                };
                let (ta, tb) = c.range_tuple();
                let (a, b) = (from_p3(c.subs(ta)), from_p3(c.subs(tb)));
                let (ha, hb) = (plane.height(a), plane.height(b));
                let uncertainty = (a.len() + b.len() + plane.origin.len()) * f64::EPSILON * 256.0;
                if !ta.is_finite()
                    || !tb.is_finite()
                    || ha.abs() <= TOL + uncertainty
                    || hb.abs() <= TOL + uncertainty
                    || ha * hb >= -TOL * TOL
                    || (b - a).cross(d).len() > TOL * 1e-3
                    || a.dist(from_p3(edge.front().point())) > TOL
                    || b.dist(from_p3(edge.back().point())) > TOL
                {
                    return None;
                }
                rails.push(plane.to_local(a + (b - a) * (ha / (ha - hb))));
                0
            };
            sides.push((edge, side));
        }
        if sides.is_empty() {
            return None;
        }
        if sides.iter().all(|(_, s)| *s == 1) || sides.iter().all(|(_, s)| *s == -1) {
            continue;
        }
        if rails.len() != 2 || face.absolute_boundaries().len() != 1 || planar.is_some_and(|n| n.dot(d).abs() > 1e-10) {
            return None;
        }
        let mut section = None;
        for side in [-1, 1] {
            let projected: Option<Vec<_>> =
                sides.iter().filter(|(_, s)| *s == side).map(|(e, _)| crate::prism_curve::projected(e, plane, TOL, &mut curve_work)).collect();
            if let Some(parts) = projected {
                let parts: Vec<_> = parts.into_iter().flatten().collect();
                if !parts.is_empty() {
                    section = path(parts, rails[0], rails[1]);
                }
            }
            if section.is_some() {
                break;
            }
        }
        out.extend(section?);
    }
    (!out.is_empty()).then_some(out)
}

/// Actual section boundary curves in `plane` coordinates for an intact interval
/// of linearly swept walls. Every crossed face must have exactly two straight
/// axial rails and a complete, parallel end path. Whole positive control hulls
/// classify the other trims. Holes, nonaxial rails, coplanar/tangent stations,
/// unsupported curves/surfaces or work limits return `None` for the caller's
/// general section operation. No nominal profile or display mesh is used.
/// This is a boundary-derived stock candidate, not a replacement for verifying
/// the current solid's surfaces and cuts before manufacturing output.
pub fn prismatic_section_edges(body: &Body, plane: &Plane) -> Result<Option<Vec<Seg2>>> {
    guard("prismatic section curves", || Ok(read(body, plane)))
}
