//! Whole-curve planar faces in the audited DSTV X/q frame; no mesh geometry.
use super::*;
pub(crate) fn plane(g: &FaceGuide) -> Result<Plane> {
    Plane::new(g.origin, Vec3::X * if g.x_reversed { -1.0 } else { 1.0 }, g.q_direction).ok_or("Invalid face frame".into())
}
pub(crate) fn region(body: &kernel::Body, p: &Plane) -> Result<Region2> {
    let faces=(0..body.face_count()).filter(|&i| matches!(kernel::face_surface(body,i),Some(kernel::FaceSurface::Plane{normal,point}) if Vec3::from(normal).dot(p.normal()).abs()>1.0-1e-9 && p.height(point).abs()<0.0005)).collect::<Vec<_>>();
    if faces.len() != 1 {
        return Err("Machining/marking requires one unsplit planar working face.".into());
    }
    let mesh = body.tessellate(0.02).map_err(err)?;
    let edges =
        mesh.edge_faces.iter().enumerate().filter(|(_, fs)| fs.contains(&(faces[0] as u32))).map(|(i, _)| i).collect::<Vec<_>>();
    let mut segments = Vec::new();
    for e in body.planar_edges(p, &edges) {
        segments.extend(e.ok_or("Working face has a nonanalytic boundary.")?);
    }
    plate::classify_section(plate::chain(segments)?)
}
pub(crate) fn inward(g: &FaceGuide) -> Vec3 {
    match g.view {
        'v' => Vec3::Y,
        'h' => -Vec3::Y,
        'o' => -Vec3::Z,
        _ => Vec3::Z,
    }
}
pub(crate) fn tool(g: &FaceGuide, lp: &Loop2, depth: f64) -> Result<kernel::Body> {
    let p = plane(g)?;
    let d = inward(g);
    let p = Plane::new(p.origin - d * 0.1, p.x, p.y).ok_or("Invalid tool plane")?;
    let mut b = kernel::extrude(&p, &[region2(lp.clone())], (depth + 0.2) * p.normal().dot(d), 0.0).map_err(err)?;
    if b.len() != 1 {
        return Err("Opening cutter did not make one solid.".into());
    }
    Ok(b.remove(0))
}
