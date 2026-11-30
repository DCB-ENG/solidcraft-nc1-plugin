//! Bounded full-width I-section end copes. Finished geometry is measured from
//! analytic supports; every inferred cut must survive complete B-rep comparison.
use super::*;
use kernel::{Body, FaceSurface};
use std::f64::consts::FRAC_PI_2;
const EPS: f64 = 0.002;
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < EPS
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum CopeEnd {
    Start,
    End,
}
#[derive(Clone, Debug, Serialize)]
pub struct EndCope {
    pub end: CopeEnd,
    /// O is the top flange, U is the bottom flange. No angle U mirror.
    pub face: char,
    pub length_mm: f64,
    pub depth_mm: f64,
    pub relief_radius_mm: f64,
}
fn position(p: Vec3, i: usize) -> f64 {
    [p.x, p.y, p.z][i]
}
fn axis(n: Vec3) -> Option<usize> {
    [n.x, n.y, n.z].iter().position(|v| v.abs() > 1.0 - 1e-9)
}
fn distinct(v: &mut Vec<f64>) {
    v.sort_by(f64::total_cmp);
    v.dedup_by(|a, b| near(*a, *b));
}

/// Floor-face bounds come from complete analytic curves in a small local face
/// carrier, not from mesh chords or a bounding box of the original stock.
fn floor_bounds(body: &Body, f: usize) -> Result<(Vec2, Vec2)> {
    let sheet = mitre_geometry::face_sheet(body, f)?;
    let plane = Plane::XY;
    let edges = (0..sheet.edge_count()).collect::<Vec<_>>();
    let mut segs = Vec::new();
    for spans in sheet.planar_edges(&plane, &edges) {
        segs.extend(spans.ok_or("Cope floor has an unsupported whole-curve boundary.")?);
    }
    if segs.iter().any(|s| !matches!(s, Seg2::Line { .. })) {
        return Err("Cope floor must have a straight rectangular boundary.".into());
    }
    let loops = plate::chain(segs)?;
    if loops.len() != 1 || !loops[0].is_closed(1e-7) {
        return Err("Cope floor is split, open or contains an unsupported pocket.".into());
    }
    let (lo, hi) = plate::bounds(&loops[0])?;
    let expected = Loop2::polygon(&[lo, Vec2::new(hi.x, lo.y), hi, Vec2::new(lo.x, hi.y)]);
    verify::equivalent_plate_regions(
        &Region2 { outer: loops[0].clone(), holes: vec![] },
        &Region2 { outer: expected, holes: vec![] },
        mitre_geometry::projection_error(sheet.size()),
    )?;
    Ok((lo, hi))
}

pub(super) fn analyze(body: &Body, name: &str, orientation: Orientation) -> Result<Option<Analysis>> {
    let mut planes = [Vec::new(), Vec::new(), Vec::new()];
    let mut faces = Vec::new();
    let mut cylinders = Vec::new();
    for f in 0..body.face_count() {
        match kernel::face_surface(body, f) {
            Some(FaceSurface::Plane { normal, point }) => {
                let n = Vec3::from(normal);
                let Some(i) = axis(n) else {
                    return Ok(None);
                };
                let p = position(point, i);
                planes[i].push(p);
                faces.push((f, i, p, position(n, i)));
            }
            Some(FaceSurface::Cylinder { axis: a, .. }) => {
                let Some(i) = axis(a.into()) else {
                    return Ok(None);
                };
                cylinders.push((f, i));
            }
            _ => return Ok(None),
        }
    }
    for p in &mut planes {
        distinct(p);
    }
    let [xp, yp, zp] = planes;
    // Preserve all existing square/mitre paths and their diagnostics.
    if xp.len() <= 2 || yp.len() != 4 || !i_profiles::candidate(body, &yp) {
        return Ok(None);
    }
    let bb = body.outline_bounds();
    let origin = bb.min;
    let (l, w, h) = (bb.max.x - origin.x, yp[3] - yp[0], bb.max.z - origin.z);
    let (yi, yj) = (yp[1], yp[2]);
    let zi = faces
        .iter()
        .filter(|(_, i, z, n)| *i == 2 && *n > 0.0 && *z > origin.z + EPS && *z < bb.max.z - EPS)
        .map(|p| p.2)
        .min_by(f64::total_cmp)
        .ok_or("Missing intact lower flange support for end copes.")?;
    let zj = faces
        .iter()
        .filter(|(_, i, z, n)| *i == 2 && *n < 0.0 && *z > origin.z + EPS && *z < bb.max.z - EPS)
        .map(|p| p.2)
        .max_by(f64::total_cmp)
        .ok_or("Missing intact upper flange support for end copes.")?;
    let tf = zi - origin.z;
    if !near(bb.max.z - zj, tf) || !near(yi - yp[0], yp[3] - yj) {
        return Err("End copes require symmetric parallel-flange I stock with an intact middle section.".into());
    }
    let mesh = body.tessellate(0.02).map_err(err)?;
    let measured = cylinders
        .iter()
        .map(|(f, i)| Ok((*f, *i, kernel::cylinder_face(body, &mesh, *f).ok_or("Unmeasured cope cylinder")?)))
        .collect::<Result<Vec<_>>>()?;
    let root = measured.iter().find(|(_, i, _)| *i == 0).map_or(0.0, |(_, _, c)| c.radius);
    let mut copes = Vec::new();
    for (f, i, z, n) in &faces {
        if *i != 2 || *z <= zi + root + 0.5 || *z >= zj - root - 0.5 {
            continue;
        }
        let (lo, hi) = floor_bounds(body, *f)?;
        if !near(lo.y, yi) || !near(hi.y, yj) {
            return Err(
                "End-cope floors must pass through the complete web thickness; partial-width notches are unsupported.".into()
            );
        }
        let start = near(lo.x, origin.x);
        let end = near(hi.x, bb.max.x);
        if start == end {
            return Err("An internal/grazing floor is not an unambiguous end cope.".into());
        }
        let which = if start { CopeEnd::Start } else { CopeEnd::End };
        let face = if *n > 0.0 { 'o' } else { 'u' };
        let inner = if start { hi.x } else { lo.x };
        let s = if face == 'o' { 1.0 } else { -1.0 };
        let mut radii = vec![0.0];
        for (_, a, c) in &measured {
            if *a == 1 && c.internal && near(c.axis_point.x, inner) && near(c.axis_point.z, *z + s * c.radius) {
                radii.push(c.radius);
            }
        }
        radii.sort_by(f64::total_cmp);
        radii.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
        let mut candidates = Vec::new();
        for r in radii {
            let wall = inner + if start { r } else { -r };
            if faces.iter().any(|(_, i, p, n)| *i == 0 && near(*p, wall) && if start { *n < 0.0 } else { *n > 0.0 }) {
                candidates.push(EndCope {
                    end: which,
                    face,
                    length_mm: if start { wall - origin.x } else { bb.max.x - wall },
                    depth_mm: if face == 'o' { bb.max.z - *z } else { *z - origin.z },
                    relief_radius_mm: r,
                });
            }
        }
        if candidates.len() != 1 {
            return Err("Cope relief/wall geometry has no unique square-end explanation.".into());
        }
        copes.push(candidates.remove(0));
    }
    validate(&copes, l, h, tf, root)?;
    let mut stock_cylinders = Vec::new();
    for (f, i, c) in &measured {
        let relief = *i == 1
            && copes.iter().any(|p| {
                let cx = origin.x
                    + if p.end == CopeEnd::Start {
                        p.length_mm - p.relief_radius_mm
                    } else {
                        l - p.length_mm + p.relief_radius_mm
                    };
                let cz =
                    origin.z + if p.face == 'o' { h - p.depth_mm + p.relief_radius_mm } else { p.depth_mm - p.relief_radius_mm };
                c.internal && near(c.radius, p.relief_radius_mm) && near(c.axis_point.x, cx) && near(c.axis_point.z, cz)
            });
        if relief {
            let a = c.axis_point + c.axis * c.start;
            let b = c.axis_point + c.axis * c.end;
            if !near(a.y.min(b.y), yi) || !near(a.y.max(b.y), yj) {
                return Err("Cope relief must cross the complete web and clear the section roots.".into());
            }
        } else {
            stock_cylinders.push((*f, *i));
        }
    }
    copes.sort_by(|a, b| (a.end == CopeEnd::End).cmp(&(b.end == CopeEnd::End)).then(a.face.cmp(&b.face)));
    let analysis = i_profiles::analyze_copes(
        body,
        name,
        orientation,
        &[origin.x, bb.max.x],
        &yp,
        &[origin.z, zi, zj, bb.max.z],
        &stock_cylinders,
        &copes,
    )?;
    // Extra planes/reliefs/cuts have to match the final reconstructed solid;
    // the floor proposals above never authorise export on their own.
    let _ = (w, zp);
    Ok(Some(analysis))
}
pub(crate) fn validate(copes: &[EndCope], l: f64, h: f64, tf: f64, root: f64) -> Result<()> {
    if copes.is_empty() || copes.len() > 4 {
        return Err("Expected one to four full-width I-section end copes.".into());
    }
    for (i, c) in copes.iter().enumerate() {
        if !matches!(c.face, 'o' | 'u')
            || ![c.length_mm, c.depth_mm, c.relief_radius_mm].iter().all(|v| v.is_finite())
            || c.relief_radius_mm < 0.0
            || (c.relief_radius_mm > 0.0 && c.relief_radius_mm < 0.5)
            || c.length_mm <= c.relief_radius_mm + 1.0
            || c.length_mm >= l - 2.0
            || c.depth_mm <= tf + root + c.relief_radius_mm + 0.5
            || c.depth_mm >= h - tf - root - 0.5
        {
            return Err("Cope must remove one full flange, clear its roots/relief by 0.5 mm and leave a supported web/end. Bevels and shallow flange-only notches are unsupported.".into());
        }
        if copes[..i].iter().any(|p| p.end == c.end && p.face == c.face) {
            return Err("Duplicate or stepped cope on one end/flange is unsupported.".into());
        }
        if let Some(other) = copes.iter().find(|p| p.end == c.end && p.face != c.face) {
            if c.depth_mm + other.depth_mm >= h - 1.0 {
                return Err("Top/bottom copes must leave at least 1 mm of web at the end.".into());
            }
        }
    }
    let start = copes.iter().filter(|p| p.end == CopeEnd::Start).map(|p| p.length_mm).fold(0.0, f64::max);
    let end = copes.iter().filter(|p| p.end == CopeEnd::End).map(|p| p.length_mm).fold(0.0, f64::max);
    if start + end >= l - 2.0 {
        return Err("End copes need an intact common middle section at least 2 mm long.".into());
    }
    Ok(())
}
fn map(s: Seg2, end: CopeEnd, face: char, l: f64, h: f64) -> Seg2 {
    let sx = if end == CopeEnd::Start { 1.0 } else { -1.0 };
    let sz = if face == 'o' { 1.0 } else { -1.0 };
    let p = |a: Vec2| Vec2::new(if sx > 0.0 { a.x } else { l - a.x }, if sz > 0.0 { a.y } else { h - a.y });
    match s {
        Seg2::Line { a, b } => Seg2::Line { a: p(a), b: p(b) },
        Seg2::Arc { center, radius, start, sweep } => {
            let v = Vec2::from_angle(start);
            let start = (v.y * sz).atan2(v.x * sx);
            Seg2::Arc { center: p(center), radius, start, sweep: sweep * sx * sz }
        }
        _ => s,
    }
}
fn patch(c: &EndCope, l: f64, h: f64) -> Vec<Seg2> {
    let (d, z, r) = (c.length_mm, h - c.depth_mm, c.relief_radius_mm);
    let mut out = vec![Seg2::Line { a: Vec2::new(d, h), b: Vec2::new(d, z + r) }];
    if r > 0.0 {
        out.push(Seg2::Arc { center: Vec2::new(d - r, z + r), radius: r, start: 0.0, sweep: -FRAC_PI_2 });
    }
    out.push(Seg2::Line { a: Vec2::new(d - r, z), b: Vec2::new(0.0, z) });
    out = out.into_iter().map(|s| map(s, c.end, c.face, l, h)).collect();
    if (c.end == CopeEnd::End) != (c.face == 'u') {
        out = out.into_iter().rev().map(|s| s.reversed()).collect();
    }
    out
}
pub(crate) fn web_outline(copes: &[EndCope], l: f64, h: f64) -> Result<Loop2> {
    let mut segs: Vec<Seg2> = Vec::new();
    for (end, face, corner) in [
        (CopeEnd::Start, 'u', Vec2::ZERO),
        (CopeEnd::End, 'u', Vec2::new(l, 0.0)),
        (CopeEnd::End, 'o', Vec2::new(l, h)),
        (CopeEnd::Start, 'o', Vec2::new(0.0, h)),
    ] {
        let part = copes.iter().find(|p| p.end == end && p.face == face).map(|p| patch(p, l, h));
        let start = part.as_ref().and_then(|p| p.first()).map_or(corner, Seg2::start);
        if let Some(last) = segs.last() {
            if last.end().dist(start) > 1e-7 {
                segs.push(Seg2::Line { a: last.end(), b: start });
            }
        } else if part.is_none() {
            segs.push(Seg2::Line { a: corner, b: corner });
        }
        if let Some(part) = part {
            segs.extend(part);
        } else if segs.last().is_none_or(|s| s.end().dist(corner) > 1e-7) {
            return Err("Missing cope corner.".into());
        }
    }
    let first = segs.first().ok_or("No web outline")?.start();
    let last = segs.last().ok_or("No web outline")?.end();
    if last.dist(first) > 1e-7 {
        segs.push(Seg2::Line { a: last, b: first });
    }
    segs.retain(|s| s.start().dist(s.end()) > 1e-7);
    let lp = Loop2 { segs };
    if !lp.is_closed(1e-7) || !lp.is_ccw() {
        return Err("Invalid end-cope web contour.".into());
    }
    Ok(lp)
}
pub(crate) fn face_loops(copes: &[EndCope], l: f64, h: f64, w: f64) -> Result<Vec<(char, Loop2)>> {
    let mut loops = vec![('v', web_outline(copes, l, h)?)];
    for face in ['o', 'u'] {
        let a = copes.iter().find(|p| p.end == CopeEnd::Start && p.face == face).map_or(0.0, |p| p.length_mm);
        let b = l - copes.iter().find(|p| p.end == CopeEnd::End && p.face == face).map_or(0.0, |p| p.length_mm);
        loops.push((face, Loop2::polygon(&[Vec2::new(a, 0.0), Vec2::new(b, 0.0), Vec2::new(b, w), Vec2::new(a, w)])));
    }
    Ok(loops)
}
pub(crate) fn contours(copes: &[EndCope], l: f64, h: f64, w: f64) -> Result<Vec<angle_slots::Contour>> {
    face_loops(copes, l, h, w)?
        .into_iter()
        .map(|(face, lp)| {
            let mut points = Vec::new();
            let mut radii = Vec::new();
            for s in &lp.segs {
                let p = s.start();
                points.push([p.x, p.y]);
                radii.push(match *s {
                    Seg2::Line { .. } => 0.0,
                    Seg2::Arc { radius, sweep, .. } => radius * sweep.signum(),
                    _ => return Err("Unsupported cope span".into()),
                });
            }
            points.push(*points.first().ok_or("Empty cope contour")?);
            radii.push(0.0);
            Ok(angle_slots::Contour { face, points_mm: points, radii_mm: radii })
        })
        .collect()
}
pub(crate) fn cutter(c: &EndCope, l: f64, h: f64, w: f64, origin: Vec3) -> Result<Body> {
    let (d, z, r) = (c.length_mm, h - c.depth_mm, c.relief_radius_mm);
    let a = Vec2::new(-1.0, z);
    let b = Vec2::new(d - r, z);
    let e = Vec2::new(d, z + r);
    let top = h + 1.0;
    let mut segs = vec![Seg2::Line { a, b }];
    if r > 0.0 {
        segs.push(Seg2::Arc { center: Vec2::new(d - r, z + r), radius: r, start: -FRAC_PI_2, sweep: FRAC_PI_2 });
    }
    segs.extend([
        Seg2::Line { a: e, b: Vec2::new(d, top) },
        Seg2::Line { a: Vec2::new(d, top), b: Vec2::new(-1.0, top) },
        Seg2::Line { a: Vec2::new(-1.0, top), b: a },
    ]);
    let lp = Loop2 { segs: segs.into_iter().map(|s| map(s, c.end, c.face, l, h)).collect() }.ccw();
    let plane = Plane::new(origin - Vec3::Y, Vec3::X, Vec3::Z).ok_or("Invalid cope cutter plane")?;
    let mut out = kernel::extrude(&plane, &[Region2 { outer: lp, holes: vec![] }], -(w + 2.0), 0.0).map_err(err)?;
    if out.len() != 1 {
        return Err("Cope cutter must be one closed solid.".into());
    }
    Ok(out.remove(0))
}
pub(crate) fn cut(mut body: Body, copes: &[EndCope], l: f64, h: f64, w: f64, origin: Vec3) -> Result<Body> {
    for c in copes {
        body = kernel::boolean(&body, &cutter(c, l, h, w, origin)?, kernel::BoolOp::Cut)
            .map_err(err)?
            .ok_or("Cope removed the entire member.")?;
    }
    Ok(body)
}

pub(crate) fn sample(kind: &str, drilled: bool) -> Result<String> {
    let (w, h, tf, tw, root, l) = (120.0, 220.0, 12.0, 8.0, 10.0, 600.0);
    let make = |end, face, length_mm, depth_mm, relief_radius_mm| EndCope { end, face, length_mm, depth_mm, relief_radius_mm };
    let copes = match kind {
        "COPE_SINGLE" => vec![make(CopeEnd::Start, 'o', 75.0, 50.0, 0.0)],
        "COPE_ROUND" => vec![make(CopeEnd::End, 'o', 85.0, 55.0, 8.0)],
        "COPE_DOUBLE" => vec![
            make(CopeEnd::Start, 'o', 75.0, 50.0, 6.0),
            make(CopeEnd::Start, 'u', 55.0, 45.0, 5.0),
            make(CopeEnd::End, 'o', 85.0, 55.0, 8.0),
            make(CopeEnd::End, 'u', 65.0, 40.0, 0.0),
        ],
        _ => return Err("Unknown cope sample family.".into()),
    };
    let origin = Vec3::new(0.0, -w / 2.0, 0.0);
    let mut body = i_profiles::stock(w, h, tf, tw, root, l, origin)?;
    body = cut(body, &copes, l, h, w, origin)?;
    if drilled {
        for (p, axis, r, depth) in [
            (Vec3::new(230.0, -5.0, 95.0), Vec3::Y, 7.0, 10.0),
            (Vec3::new(320.0, 38.0, -1.0), Vec3::Z, 6.0, 14.0),
            (Vec3::new(400.0, -38.0, 207.0), Vec3::Z, 5.0, 14.0),
        ] {
            let tool = kernel::cylinder(p, axis, r, depth).map_err(err)?;
            body = kernel::boolean(&body, &tool, kernel::BoolOp::Cut).map_err(err)?.ok_or("Sample drill removed stock")?;
        }
    }
    kernel::step_export(&[&body], "Independent analytic end-cope I; TEST ONLY").map_err(err)
}

pub(crate) fn verify_output(body: &Body, a: &Analysis, text: &str) -> Result<()> {
    super::cope_output::verify_output(body, a, text)
}

/// Construct local machining windows, then join intact stock between them. This
/// avoids body-length-dependent Boolean tracing of small reliefs and drills.
pub(crate) fn rebuild(
    w: f64,
    h: f64,
    tf: f64,
    tw: f64,
    root: f64,
    l: f64,
    origin: Vec3,
    copes: &[EndCope],
    holes: &[Hole],
) -> Result<Body> {
    validate(copes, l, h, tf, root)?;
    let mut intervals = copes
        .iter()
        .map(|c| match c.end {
            CopeEnd::Start => (0.0, c.length_mm + 1.0),
            CopeEnd::End => (l - c.length_mm - 1.0, l),
        })
        .collect::<Vec<_>>();
    intervals.extend(
        holes.iter().map(|p| ((p.x_mm - p.diameter_mm / 2.0 - 1.0).max(0.0), (p.x_mm + p.diameter_mm / 2.0 + 1.0).min(l))),
    );
    intervals.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut windows: Vec<(f64, f64)> = Vec::new();
    for (lo, hi) in intervals {
        if let Some(last) = windows.last_mut().filter(|p| lo <= p.1 + EPS) {
            last.1 = last.1.max(hi);
        } else {
            windows.push((lo, hi));
        }
    }
    let mut chunks = Vec::new();
    let mut prev = 0.0;
    for (lo, hi) in windows {
        if lo - prev > EPS {
            chunks.push(i_profiles::stock(w, h, tf, tw, root, lo - prev, origin + Vec3::X * prev)?);
        }
        let mut b = i_profiles::stock(w, h, tf, tw, root, hi - lo, origin + Vec3::X * lo)?;
        let selected = copes
            .iter()
            .filter(|c| match c.end {
                CopeEnd::Start => lo < c.length_mm,
                CopeEnd::End => hi > l - c.length_mm,
            })
            .cloned()
            .collect::<Vec<_>>();
        b = cut(b, &selected, l, h, w, origin)?;
        for p in holes.iter().filter(|p| p.x_mm >= lo && p.x_mm <= hi) {
            let (base, axis, depth) = match p.face {
                'v' => (Vec3::new(origin.x + p.x_mm, origin.y + (w - tw) / 2.0 - 0.25, origin.z + p.y_mm), Vec3::Y, tw + 0.5),
                'o' => (Vec3::new(origin.x + p.x_mm, origin.y + w - p.y_mm, origin.z + h - tf - 0.25), Vec3::Z, tf + 0.5),
                'u' => (Vec3::new(origin.x + p.x_mm, origin.y + w - p.y_mm, origin.z - 0.25), Vec3::Z, tf + 0.5),
                _ => return Err("Unknown cope drill face.".into()),
            };
            let tool = kernel::cylinder(base, axis, p.diameter_mm / 2.0, depth).map_err(err)?;
            b = kernel::boolean(&b, &tool, kernel::BoolOp::Cut).map_err(err)?.ok_or("Cope drill removed stock")?;
        }
        chunks.push(b);
        prev = hi;
    }
    if l - prev > EPS {
        chunks.push(i_profiles::stock(w, h, tf, tw, root, l - prev, origin + Vec3::X * prev)?);
    }
    let mut chunks = chunks.into_iter();
    let mut b = chunks.next().ok_or("No coped member chunks")?;
    for other in chunks {
        b = kernel::boolean(&b, &other, kernel::BoolOp::Union).map_err(err)?.ok_or("Failed to join coped member")?;
    }
    Ok(b)
}
