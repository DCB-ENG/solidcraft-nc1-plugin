//! Adaptive, exact-plane section candidates. A majority identifies stock only;
//! the original solid and every machining feature still control NC1 acceptance.
use super::*;

fn region_at(body: &kernel::Body, x: f64) -> Result<Region2> {
    let plane = Plane::new(Vec3::new(x, 0., 0.), Vec3::Y, Vec3::Z).ok_or("Invalid section plane")?;
    let direct = {
        let _timing = check_timing::stage("sampling.direct_curves");
        kernel::prismatic_section_edges(body, &plane).map_err(err)?
    };
    if let Some(segments) = direct
        && let Ok(region) = plate::chain(segments).and_then(plate::classify_section)
    {
        return Ok(region);
    }
    // Either retained half has the same physical cross-section. A remote hole
    // can make one boolean's cap unreadable; the opposite half is an independent
    // exact cut at this station, not a nominal substitute for its boundary.
    cut_region(body, x, false)
        .or_else(|first| cut_region(body, x, true).map_err(|second| format!("Section cap: {first}; opposite half: {second}")))
}
fn cut_region(body: &kernel::Body, x: f64, positive: bool) -> Result<Region2> {
    let _timing = check_timing::stage("sampling.cut_region");
    let plane = Plane::new(Vec3::new(x, 0., 0.), Vec3::Y, Vec3::Z).ok_or("Invalid section plane")?;
    let cut = kernel::half_space(body, &plane, positive).map_err(err)?.0.ok_or("Empty section")?;
    // Boolean cuts may retain several coplanar cap patches, or place their
    // cap a few microns from the requested station. Sampling only proposes stock.
    let mut caps: Vec<_> = (0..cut.face_count())
        .filter_map(|i| {
            let p = cut.planar_face(i)?;
            (p.normal().dot(Vec3::X).abs() > 1. - 1e-8 && (p.origin.x - x).abs() < 0.02).then_some((i, p))
        })
        .collect();
    caps.sort_by(|a, b| (a.1.origin.x - x).abs().total_cmp(&(b.1.origin.x - x).abs()));
    let (_, p) = caps.first().ok_or_else(|| format!("Section cut has no nearby planar cap ({} faces)", cut.face_count()))?;
    let selected: Vec<_> = caps.iter().filter(|(_, q)| p.height(q.origin).abs() < 0.00001).map(|(i, _)| *i as u32).collect();
    let mesh = cut.tessellate(0.02).map_err(err)?;
    let edges: Vec<_> = mesh
        .edge_faces
        .iter()
        .enumerate()
        .filter(|(_, fs)| fs.iter().filter(|f| selected.contains(f)).count() == 1)
        .map(|(i, _)| i)
        .collect();
    let cap = Plane::new(Vec3::new(p.origin.x, 0., 0.), Vec3::Y, Vec3::Z).ok_or("Invalid sampled cap")?;
    let mut segments = vec![];
    for e in cut.planar_edges(&cap, &edges) {
        segments.extend(e.ok_or("Sampled cap has unsupported boundary")?);
    }
    plate::classify_section(plate::chain(segments)?)
}
fn describe(region: &Region2) -> Result<Analysis> {
    let _timing = check_timing::stage("sampling.describe");
    let mut bodies = kernel::extrude(&Plane::YZ, std::slice::from_ref(region), 0., 20.).map_err(err)?;
    if bodies.len() != 1 {
        return Err("Section does not form one stock solid".into());
    }
    recognize::analyze(&bodies.remove(0), "Sampled section", Orientation::default(), 0.02)
}

#[derive(Clone, Debug, Serialize)]
pub struct Station {
    pub x_mm: f64,
    pub family: Option<String>,
    pub error: Option<String>,
}
#[derive(Clone, Debug, Serialize)]
pub struct Sampling {
    pub family: String,
    pub width_mm: f64,
    pub height_mm: f64,
    pub wall_mm: f64,
    pub web_mm: f64,
    pub outer_radius_mm: f64,
    pub inner_radius_mm: f64,
    pub toe_radius_mm: f64,
    pub divisions: usize,
    pub matching: usize,
    pub stations: Vec<Station>,
}
impl Sampling {
    pub(crate) fn agrees(&self, a: &Analysis) -> bool {
        self.family == a.family
            && [
                (self.width_mm, a.width_mm),
                (self.height_mm, a.height_mm),
                (self.wall_mm, a.wall_mm),
                (self.web_mm, a.web_mm),
                (self.outer_radius_mm, a.outer_radius_mm),
                (self.inner_radius_mm, a.inner_radius_mm),
                (self.toe_radius_mm, a.toe_radius_mm),
            ]
            .iter()
            .all(|(a, b)| (a - b).abs() < 0.002)
    }
    fn from_analysis(a: &Analysis) -> Self {
        Self {
            family: a.family.clone(),
            width_mm: a.width_mm,
            height_mm: a.height_mm,
            wall_mm: a.wall_mm,
            web_mm: a.web_mm,
            outer_radius_mm: a.outer_radius_mm,
            inner_radius_mm: a.inner_radius_mm,
            toe_radius_mm: a.toe_radius_mm,
            divisions: 0,
            matching: 0,
            stations: vec![],
        }
    }
}
fn plausible(body: &kernel::Body) -> bool {
    if body.face_count() > 128 || body.edge_count() > 512 {
        return false;
    }
    let mut levels = [Vec::<f64>::new(), Vec::new()];
    for f in 0..body.face_count() {
        if let Some(kernel::FaceSurface::Plane { normal, point }) = kernel::face_surface(body, f) {
            let n: Vec3 = normal.into();
            for (i, value) in [point.y, point.z].into_iter().enumerate() {
                if [n.y, n.z][i].abs() > 1. - 1e-9 && !levels[i].iter().any(|v| (*v - value).abs() < 0.002) {
                    levels[i].push(value);
                }
            }
        }
    }
    levels.iter().all(|v| v.len() >= 3)
}
fn undisturbed_stock(body: &kernel::Body) -> bool {
    let mut ends = 0;
    for f in 0..body.face_count() {
        match kernel::face_surface(body, f) {
            Some(kernel::FaceSurface::Plane { normal, .. }) => {
                ends += usize::from(normal.x.abs() > 1e-8);
            }
            Some(kernel::FaceSurface::Cylinder { axis, .. }) if axis.x.abs() > 1. - 1e-9 => {}
            _ => return false,
        }
    }
    ends == 2
}
pub(crate) fn propose(body: &kernel::Body) -> Result<Option<Sampling>> {
    let _timing = check_timing::stage("sampling.propose");
    if !plausible(body) {
        return Ok(None);
    }
    let bb = body.outline_bounds();
    let length = bb.max.x - bb.min.x;
    if !length.is_finite() || length < 0.1 {
        return Ok(None);
    }
    // Classification is a pure function of the complete section region. Read
    // every station, but do not extrude and verify the same exact 2D curves
    // repeatedly. Equality includes every segment/control/weight and hole;
    // this cache lives only for this one immutable-body sampling operation.
    let mut descriptions: Vec<(Region2, Analysis)> = Vec::new();
    for divisions in [4, 8, 16] {
        let mut rows = vec![];
        let mut groups: Vec<(Sampling, usize)> = vec![];
        for i in 0..divisions {
            let x = bb.min.x + length * (i as f64 + 0.5) / divisions as f64;
            match region_at(body, x).and_then(|region| {
                if let Some((_, a)) = descriptions.iter().find(|(r, _)| *r == region) {
                    return Ok(a.clone());
                }
                let a = describe(&region)?;
                descriptions.push((region, a.clone()));
                Ok(a)
            }) {
                Ok(a) => {
                    if let Some((_, count)) = groups.iter_mut().find(|(s, _)| s.agrees(&a)) {
                        *count += 1;
                    } else {
                        groups.push((Sampling::from_analysis(&a), 1));
                    }
                    rows.push(Station { x_mm: x, family: Some(a.family), error: None });
                }
                Err(error) => rows.push(Station { x_mm: x, family: None, error: Some(error) }),
            }
        }
        groups.sort_by_key(|(_, count)| std::cmp::Reverse(*count));
        // With only longitudinal supports and two end planes, an intact stock
        // interval is contiguous. If none of four midpoints identifies stock,
        // it cannot cover 75% of the length. Actual windows/drills disable this
        // shortcut and still receive the complete 4/8/16 refinement sequence.
        if divisions == 4 && groups.is_empty() && undisturbed_stock(body) {
            return Ok(None);
        }
        if let Some((mut selected, count)) = groups.into_iter().next()
            && count * 4 >= divisions * 3
        {
            selected.divisions = divisions;
            selected.matching = count;
            selected.stations = rows;
            return Ok(Some(selected));
        }
    }
    Ok(None)
}
pub fn inspect(body: &kernel::Body) -> Result<serde_json::Value> {
    let bb = body.outline_bounds();
    let first_grid: Vec<_> = (0..4)
        .map(|i| {
            let x = bb.min.x + (bb.max.x - bb.min.x) * (i as f64 + 0.5) / 4.;
            match region_at(body, x).and_then(|r| describe(&r)) {
                Ok(a) => Station { x_mm: x, family: Some(a.family), error: None },
                Err(error) => Station { x_mm: x, family: None, error: Some(error) },
            }
        })
        .collect();
    Ok(serde_json::json!({"geometry_verified":false,"candidate":propose(body)?,"first_grid":first_grid}))
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
    use super::*;
    #[test]
    fn direct_sections_match_general_half_solid_sections_for_rounded_stock() {
        for family in ["RHS", "EA"] {
            let c = Conversion::from_step(&sample_step_for(family, false).unwrap(), Orientation::default()).unwrap();
            let bb = c.body.outline_bounds();
            for fraction in [0.125, 0.5, 0.875] {
                let x = bb.min.x + (bb.max.x - bb.min.x) * fraction;
                let p = Plane::new(Vec3::new(x, 0., 0.), Vec3::Y, Vec3::Z).unwrap();
                let direct =
                    kernel::prismatic_section_edges(&c.body, &p).unwrap().expect("intact rounded stock takes direct reader");
                let direct = plate::classify_section(plate::chain(direct).unwrap()).unwrap();
                let general = cut_region(&c.body, x, false).unwrap();
                let a = describe(&direct).unwrap();
                let b = describe(&general).unwrap();
                assert!(Sampling::from_analysis(&a).agrees(&b), "{family} at {fraction}");
                assert!((direct.area() - general.area()).abs() < 0.002);
            }
        }
    }
    fn conversion(body: kernel::Body) -> Conversion {
        Conversion {
            body,
            name: "Independent sampled stock".into(),
            orientation: Orientation::default(),
            verification: VerificationOptions::default(),
            source_frame: None,
            sampling: Default::default(),
            sampled_splines: false,
        }
    }
    #[test]
    fn sampled_stock_shared_across_all_existing_section_families() {
        for family in ["RHS", "PFC", "EA", "UA", "UB", "UC"] {
            let text = sample_step_for(family, false).unwrap();
            let c = Conversion::from_step_detected(&text).unwrap();
            c.sampled_candidate().unwrap().unwrap();
            let a = c.analyze().unwrap();
            let s = a.section_sampling.as_ref().unwrap_or_else(|| panic!("{family} has no sampled candidate"));
            assert!(s.matching * 4 >= s.divisions * 3);
            assert_eq!(s.family, a.family);
        }
        let plate = plate::sample("PLATE_RECT", false).unwrap();
        let imported = kernel::step_import(&plate).unwrap();
        assert!(propose(&imported.bodies[0].body).unwrap().is_none());
    }
    #[test]
    fn sampled_stock_reads_sections_on_both_sides_of_a_remote_drill() {
        let text = sample_step_for("RHS", true).unwrap();
        let c = Conversion::from_step_detected(&text).unwrap();
        c.sampled_candidate().unwrap().unwrap();
        let a = c.analyze().unwrap();
        let s = a.section_sampling.unwrap();
        assert_eq!(s.divisions, 4);
        assert_eq!(s.matching, 4);
        assert_eq!(a.holes.len(), 2);
    }
    #[test]
    fn sampled_stock_refines_to_eight_and_retains_the_two_actual_windows() {
        let mut b = stock(100., 150., 6., 12., 320., 0., 0., 0.).unwrap();
        for x in [40., 120.] {
            let tool = kernel::box_solid(Vec3::new(x - 4., -51., -10.), Vec3::new(x + 4., -43., 10.)).unwrap();
            b = kernel::boolean(&b, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
        }
        let c = conversion(b);
        c.sampled_candidate().unwrap().unwrap();
        let a = c.analyze().unwrap();
        let s = a.section_sampling.as_ref().unwrap();
        assert!(s.divisions >= 8);
        assert!(s.matching * 4 >= s.divisions * 3);
        let cuts = a.section_cuts.unwrap();
        assert_eq!(cuts.faces.iter().map(|f| f.region.holes.len()).sum::<usize>(), 2);
    }
    #[test]
    fn sampled_stock_cache_does_not_replace_changed_sections_with_equal_bounds() {
        let mut body = stock(100., 150., 6., 12., 320., 0., 0., 0.).unwrap();
        // The first two stations establish intact stock. The later stations
        // have windows with the same overall dimensions: cached dimensions or
        // profile names would incorrectly turn this into four matching samples.
        for x in [200., 280.] {
            let tool = kernel::box_solid(Vec3::new(x - 4., -51., -10.), Vec3::new(x + 4., -43., 10.)).unwrap();
            body = kernel::boolean(&body, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
        }
        let sampling = propose(&body).unwrap().unwrap();
        assert!(sampling.divisions >= 8, "different full regions must force refinement");
        assert!(sampling.matching * 4 >= sampling.divisions * 3);
    }
    #[test]
    fn sampled_stock_majority_cannot_approve_a_blind_pocket_between_stations() {
        let b = stock(100., 150., 6., 12., 160., 0., 0., 0.).unwrap();
        let tool = kernel::box_solid(Vec3::new(78., -51., -5.), Vec3::new(82., -47., 5.)).unwrap();
        let b = kernel::boolean(&b, &tool, kernel::BoolOp::Cut).unwrap().unwrap();
        let c = conversion(b);
        let s = c.sampled_candidate().unwrap().unwrap();
        assert_eq!(s.matching, 4);
        for mode in [Mode::Strict, Mode::Procam] {
            let options = ExportOptions {
                part_mark: "SAMPLING_TEST".into(),
                grade: "TEST_ONLY".into(),
                quantity: 1,
                profile: "RHS150x100x6".into(),
                mode,
                orientation_confirmed: true,
            };
            assert!(c.export(&options).is_err());
        }
    }
}
