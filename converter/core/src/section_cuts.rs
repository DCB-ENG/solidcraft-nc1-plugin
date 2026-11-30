//! First general section-opening slice: square stock, intact end, flat-wall cuts.
use super::*;
#[derive(Clone, Debug, Serialize)]
pub struct CutFace {
    pub face: char,
    pub region: Region2,
    pub external_changed: bool,
}
#[derive(Clone, Debug, Serialize)]
pub struct Cuts {
    pub faces: Vec<CutFace>,
}

fn span(a: &Analysis, face: char) -> f64 {
    if matches!(face, 'v' | 'h') { a.height_mm } else { a.width_mm }
}
pub(crate) fn sample(family: &str) -> Result<String> {
    let mut body = match family {
        "RHS" => stock(100.0, 150.0, 6.0, 12.0, 280.0, 0.0, 0.0, 0.0)?,
        "PFC" => open_profiles::make_stock(
            "PFC",
            80.0,
            160.0,
            10.0,
            7.0,
            &[0.0, 0.0, 3.0, 12.0, 12.0, 3.0, 0.0, 0.0],
            280.0,
            Vec3::ZERO,
        )?,
        "UA" => open_profiles::make_stock("UA", 90.0, 150.0, 10.0, 10.0, &[0.0, 0.0, 4.0, 12.0, 4.0, 0.0], 280.0, Vec3::ZERO)?,
        "I" => i_profiles::stock(100.0, 160.0, 10.0, 6.0, 10.0, 280.0, Vec3::new(0.0, -50.0, 0.0))?,
        _ => return Err("Machining sample family must be RHS/PFC/UA/I".into()),
    };
    let a = coordinate_mapping::standard(recognize::analyze(&body, "sample", Orientation::default(), 0.02)?)?;
    let g = a.working_faces.iter().find(|g| g.face == 'v').ok_or("No sample V")?;
    let depth = a.web_mm;
    let shape = through_holes::ShapedHole { x_mm: 90.0, q_mm: 60.0, diameter_mm: 12.0, b_mm: 24.0, h_mm: 0.0, angle_deg: 25.0 };
    body = subtract(body, &face_geometry::tool(g, &shape.outline()?, depth)?)?;
    let rect =
        Loop2::polygon(&[Vec2::new(170.0, 80.0), Vec2::new(195.0, 80.0), Vec2::new(195.0, 100.0), Vec2::new(170.0, 100.0)]);
    body = subtract(body, &face_geometry::tool(g, &rect, depth)?)?;
    let notch = Loop2::polygon(&[Vec2::new(-1.0, 35.0), Vec2::new(24.0, 35.0), Vec2::new(24.0, 48.0), Vec2::new(-1.0, 48.0)]);
    body = subtract(body, &face_geometry::tool(g, &notch, depth)?)?;
    if family == "RHS" {
        let triangle = Loop2::polygon(&[Vec2::new(225.0, 80.0), Vec2::new(245.0, 80.0), Vec2::new(232.0, 100.0)]);
        body = subtract(body, &face_geometry::tool(g, &triangle, depth)?)?;
    }
    kernel::step_export(&[&body], "Independent flat-wall openings and end notch").map_err(err)
}
fn rectangle_at(l: f64, w: f64) -> Loop2 {
    Loop2::polygon(&[Vec2::ZERO, Vec2::new(l, 0.0), Vec2::new(l, w), Vec2::new(0.0, w)])
}
fn subtract(body: kernel::Body, tool: &kernel::Body) -> Result<kernel::Body> {
    kernel::boolean(&body, tool, kernel::BoolOp::Cut).map_err(err)?.ok_or("Machining removed the entire stock.".into())
}
fn rebuilt(stock: &kernel::Body, a: &Analysis, cuts: &Cuts) -> Result<kernel::Body> {
    let mut result = stock.clone();
    for f in &cuts.faces {
        let g = a.working_faces.iter().find(|g| g.face == f.face && g.machining).ok_or("Unknown machining face")?;
        let depth = if matches!(f.face, 'v' | 'h') { a.web_mm } else { a.wall_mm };
        if f.external_changed {
            let width = span(a, f.face);
            let outer = Loop2::polygon(&[
                Vec2::new(-1.0, -1.0),
                Vec2::new(a.length_mm + 1.0, -1.0),
                Vec2::new(a.length_mm + 1.0, width + 1.0),
                Vec2::new(-1.0, width + 1.0),
            ]);
            let p = face_geometry::plane(g)?;
            let d = face_geometry::inward(g);
            let p = Plane::new(p.origin - d * 0.1, p.x, p.y).ok_or("Invalid notch plane")?;
            let mut tools = kernel::extrude(
                &p,
                &[Region2 { outer, holes: vec![f.region.outer.clone().ccw().reversed()] }],
                (depth + 0.2) * p.normal().dot(d),
                0.0,
            )
            .map_err(err)?;
            if tools.len() != 1 {
                return Err("Notch mask must form one tool.".into());
            }
            result = subtract(result, &tools.remove(0))?;
        }
        for h in &f.region.holes {
            result = subtract(result, &face_geometry::tool(g, h, depth)?)?;
        }
    }
    Ok(result)
}
fn from_stock(body: &kernel::Body, stock: &kernel::Body, name: &str, orientation: Orientation) -> Result<Analysis> {
    let mut a = coordinate_mapping::standard(recognize::analyze(stock, name, orientation, 0.02)?)?;
    let mut faces = Vec::new();
    for g in a.working_faces.iter().filter(|g| g.machining) {
        let p = face_geometry::plane(g)?;
        let full = face_geometry::region(stock, &p)?;
        let mut region = face_geometry::region(body, &p)?;
        let changed =
            verify::equivalent_plate_regions(&region2(full.outer.clone()), &region2(region.outer.clone()), 0.0015).is_err();
        if changed && region.outer.segs.iter().any(|s| !matches!(s, Seg2::Line { .. })) {
            return Err(
                "First section notches require straight square edges; curved notches use the existing specific routes.".into()
            );
        }
        let (lo, hi) = plate::bounds(&full.outer)?;
        // Extend unmachined flat-strip boundaries back over nominal root/corner
        // zones. Full B-rep reconstruction must prove those zones unchanged.
        let extend = |p: Vec2| {
            Vec2::new(
                p.x,
                if (p.y - lo.y).abs() < 0.0005 {
                    0.0
                } else if (p.y - hi.y).abs() < 0.0005 {
                    span(&a, g.face)
                } else {
                    p.y
                },
            )
        };
        region.outer = if changed {
            Loop2 {
                segs: region
                    .outer
                    .segs
                    .iter()
                    .map(|s| match *s {
                        Seg2::Line { a, b } => Seg2::Line { a: extend(a), b: extend(b) },
                        other => other,
                    })
                    .collect(),
            }
        } else {
            rectangle_at(a.length_mm, span(&a, g.face))
        };
        plate::classify_section(std::iter::once(region.outer.clone()).chain(region.holes.clone()).collect())?;
        faces.push(CutFace { face: g.face, region, external_changed: changed });
    }
    let cuts = Cuts { faces };
    if cuts.faces.iter().all(|f| !f.external_changed && f.region.holes.is_empty()) {
        return Err("No new section machining was identified.".into());
    }
    verify::equivalent_plate(body, &rebuilt(stock, &a, &cuts)?)?;
    a.holes = cuts
        .faces
        .iter()
        .flat_map(|f| {
            f.region.holes.iter().filter_map(move |h| {
                plate::circle(h).map(|(c, r)| Hole { face: f.face, x_mm: c.x, y_mm: c.y, diameter_mm: 2.0 * r })
            })
        })
        .collect();
    a.verification="Flat-wall section machining: intact end establishes stock; every current surface and full boundary matches reconstructed square stock and through-cuts at 0.002 mm. Export decodes actual rounded AK/IK/BO records and repeats the complete 3D comparison. Curved edge notches, bevels, blind pockets and cuts through roots/corners remain refused.".into();
    a.section_cuts = Some(cuts);
    Ok(a)
}
pub(crate) fn analyze(body: &kernel::Body, name: &str, orientation: Orientation) -> Result<Analysis> {
    if body.size() > 400.0 {
        return Err("First flat-wall section-cut slice limits the body diagonal to 400 mm.".into());
    }
    let bounds = body.outline_bounds();
    let length = bounds.max.x - bounds.min.x;
    let mut diagnostics = Vec::new();
    let mut found: Option<(kernel::Body, Analysis)> = None;
    for i in 0..body.face_count() {
        if !matches!(kernel::face_surface(body,i),Some(kernel::FaceSurface::Plane{normal,point}) if Vec3::from(normal).x.abs()>1.0-1e-9 && ((point.x-bounds.min.x).abs()<0.0005||(point.x-bounds.max.x).abs()<0.0005))
        {
            continue;
        }
        let Some(kernel::FaceSurface::Plane { point, .. }) = kernel::face_surface(body, i) else {
            continue;
        };
        let cap = Plane::new(Vec3::new(point.x, 0.0, 0.0), Vec3::Y, Vec3::Z).ok_or("Invalid end plane")?;
        let region = match face_geometry::region(body, &cap) {
            Ok(r) => r,
            Err(e) => {
                diagnostics.push(format!("cap {}: {e}", point.x));
                continue;
            }
        };
        let base = Plane::new(Vec3::new(bounds.min.x, 0.0, 0.0), Vec3::Y, Vec3::Z).ok_or("Invalid stock plane")?;
        let Ok(mut candidates) = kernel::extrude(&base, &[region], length, 0.0).map_err(err) else {
            continue;
        };
        if candidates.len() != 1 {
            continue;
        }
        let stock = candidates.remove(0);
        match from_stock(body, &stock, name, orientation) {
            Ok(a) => {
                if let Some((old, _)) = &found {
                    verify::equivalent(old, &stock).map_err(|_| "Ambiguous intact-end stock candidates")?;
                } else {
                    found = Some((stock, a));
                }
            }
            Err(e) => diagnostics.push(format!("stock from cap {}: {e}", point.x)),
        }
    }
    found.map(|(_, a)| a).ok_or_else(|| {
        format!(
            "No unique intact end and fully verified flat-wall cut reconstruction. Blind/bevelled/corner cuts are refused. {}",
            diagnostics.join("; ")
        )
    })
}
pub(crate) fn contour(lines: &mut Vec<String>, code: &str, face: char, lp: &Loop2, p: usize) -> Result<()> {
    lines.push(code.into());
    let lp = if code == "AK" { lp.ccw() } else { lp.ccw().reversed() };
    let mut values = Vec::new();
    for s in lp.segs {
        for s in plate::split(s)? {
            let radius = match s {
                Seg2::Arc { radius, sweep, .. } => radius * sweep.signum(),
                _ => 0.0,
            };
            values.push((s.start(), radius));
        }
    }
    let scale = 10_f64.powi(p as i32);
    let key = |(c, r): (Vec2, f64)| ((c.x * scale).round() as i64, (c.y * scale).round() as i64, (r * scale).round() as i64);
    let first = values.iter().enumerate().min_by_key(|(_, v)| key(**v)).map(|(i, _)| i).ok_or("Empty contour")?;
    values.rotate_left(first);
    values.push((values.first().ok_or("Empty contour")?.0, 0.0));
    let clean = |v: f64| if v.abs() < 0.5 / scale { 0.0 } else { v };
    for (i, (c, r)) in values.iter().enumerate() {
        let prefix = if i == 0 { format!("  {face} ") } else { "    ".into() };
        let line = format!(
            "{prefix}{:9.p$}{} {:9.p$} {:9.p$}{}",
            clean(c.x),
            if i == 0 { 'u' } else { ' ' },
            clean(c.y),
            clean(*r),
            format!(" {:9.p$}", 0.0).repeat(4)
        );
        if line.len() != 74 {
            return Err("Section contour exceeds numeric field width.".into());
        }
        lines.push(line);
    }
    Ok(())
}
pub(crate) fn write(body: &kernel::Body, a: &Analysis, o: &ExportOptions) -> Result<String> {
    let cuts = a.section_cuts.as_ref().ok_or("No section cuts")?;
    let tube = matches!(a.family.as_str(), "RHS" | "SHS");
    if tube && matches!(o.mode, Mode::Strict) && cuts.faces.iter().any(|f| f.face != 'v' && f.external_changed) {
        return Err("Strict M output cannot represent a non-V external notch; use the explicit ProCAM route.".into());
    }
    let mut bare = a.clone();
    bare.section_cuts = None;
    bare.holes.clear();
    bare.ak_contours.clear();
    let base = coordinate_mapping::write(&bare, o)?;
    let header =
        base.split("\r\n").take_while(|s| !matches!(*s, "AK" | "IK" | "BO" | "EN")).map(str::to_string).collect::<Vec<_>>();
    let mut last = String::new();
    for precision in 3..=5 {
        let mut lines = header.clone();
        let mut bo = Vec::new();
        for f in &cuts.faces {
            if !tube || matches!(o.mode, Mode::Procam) || f.face == 'v' {
                contour(&mut lines, "AK", f.face, &f.region.outer, precision)?;
            }
            let mut holes =
                f.region.holes.iter().map(|h| plate::bounds(h).map(|(lo, hi)| (lo, hi, h))).collect::<Result<Vec<_>>>()?;
            holes.sort_by(|a, b| {
                a.0.x.total_cmp(&b.0.x).then(a.0.y.total_cmp(&b.0.y)).then(a.1.x.total_cmp(&b.1.x)).then(a.1.y.total_cmp(&b.1.y))
            });
            for (_, _, h) in holes {
                if let Some((c, r)) = plate::circle(h) {
                    bo.push(format!("  {} {:9.precision$}u {:9.precision$} {:9.precision$}", f.face, c.x, c.y, 2.0 * r));
                } else if let Some(shape) = through_holes::identify(h) {
                    bo.push(through_holes::row(f.face, &shape, precision)?);
                } else {
                    contour(&mut lines, "IK", f.face, h, precision)?;
                }
            }
        }
        if !bo.is_empty() {
            lines.push("BO".into());
            lines.extend(bo);
        }
        lines.push("EN".into());
        let text = lines.join("\r\n");
        if lines.iter().any(|l| l.len() > 80) {
            return Err("Section output exceeds 80 columns.".into());
        }
        match verify_output(body, a, &text) {
            Ok(()) => return Ok(text),
            Err(e) => last = e,
        }
    }
    Err(format!("Rounded section machining cannot meet 0.002 mm: {last}"))
}
pub(crate) fn loop_from_rows(rows: &[(Vec2, f64)]) -> Result<Loop2> {
    if rows.len() < 3 || rows[0].0.dist(rows[rows.len() - 1].0) > 1e-8 {
        return Err("Contour must be closed.".into());
    }
    let mut segs = Vec::new();
    for w in rows.windows(2) {
        let (a, r) = w[0];
        let b = w[1].0;
        let d = b - a;
        if d.len() < 1e-8 {
            return Err("Repeated/degenerate contour point.".into());
        }
        if r == 0.0 {
            segs.push(Seg2::Line { a, b });
        } else {
            let h2 = r * r - d.dot(d) / 4.0;
            if h2 < -1e-8 {
                return Err("Radius cannot span rounded chord.".into());
            }
            let c = (a + b) / 2.0 + d.perp() / d.len() * (h2.max(0.0).sqrt() * r.signum());
            let v = a - c;
            segs.push(Seg2::Arc {
                center: c,
                radius: r.abs(),
                start: v.y.atan2(v.x),
                sweep: 2.0 * (d.len() / (2.0 * r.abs())).min(1.0).asin() * r.signum(),
            });
        }
    }
    Ok(Loop2 { segs })
}
fn verify_output(body: &kernel::Body, a: &Analysis, text: &str) -> Result<()> {
    let expected = a.section_cuts.as_ref().ok_or("Missing cut contract")?;
    let mut decoded = Cuts {
        faces: expected
            .faces
            .iter()
            .map(|f| CutFace {
                face: f.face,
                region: region2(rectangle_at(a.length_mm, span(a, f.face))),
                external_changed: f.external_changed,
            })
            .collect(),
    };
    let lines = text.split("\r\n").collect::<Vec<_>>();
    let mut i = lines.iter().position(|s| matches!(*s, "AK" | "IK" | "BO" | "EN")).ok_or("No geometry")?;
    while i < lines.len() {
        let block = lines[i];
        i += 1;
        if block == "EN" {
            if i != lines.len() {
                return Err("Data after EN".into());
            }
            break;
        }
        if !matches!(block, "AK" | "IK" | "BO") {
            return Err("Unknown machining record".into());
        }
        let mut rows = Vec::new();
        let mut face = None;
        while i < lines.len() && lines[i].starts_with("  ") {
            let line = lines[i];
            i += 1;
            let number = |a, b| line.get(a..b).ok_or("Truncated machining")?.trim().parse::<f64>().map_err(err);
            if block == "BO" {
                let f = decoded.faces.iter_mut().find(|f| Some(f.face) == line.chars().nth(2)).ok_or("Unknown BO face")?;
                f.region.holes.push(if line.len() == 72 {
                    through_holes::decode(line)?
                } else if line.len() == 34 {
                    Loop2::circle(Vec2::new(number(4, 13)?, number(15, 24)?), number(25, 34)? / 2.0)
                } else {
                    return Err("Invalid BO width".into());
                });
            } else {
                if line.len() != 74 {
                    return Err("Invalid contour width".into());
                }
                if face.is_none() {
                    face = line.chars().nth(2);
                }
                rows.push((Vec2::new(number(4, 13)?, number(15, 24)?), number(25, 34)?));
            }
        }
        if block != "BO" {
            let lp = loop_from_rows(&rows)?;
            if (block == "AK" && lp.signed_area() <= 0.0) || (block == "IK" && lp.signed_area() >= 0.0) {
                return Err("Incorrect contour winding".into());
            }
            let f = decoded.faces.iter_mut().find(|f| Some(f.face) == face).ok_or("Unknown contour face")?;
            if block == "AK" {
                f.region.outer = lp;
            } else {
                f.region.holes.push(lp);
            }
        }
    }
    for f in &decoded.faces {
        plate::classify_section(std::iter::once(f.region.outer.clone()).chain(f.region.holes.clone()).collect())?;
    }
    // Recreate stock afresh from an intact source end. Never trust display data.
    let source = a.clone();
    let bb = body.outline_bounds();
    for x in [bb.min.x, bb.max.x] {
        let cap = Plane::new(Vec3::new(x, 0.0, 0.0), Vec3::Y, Vec3::Z).ok_or("Invalid cap")?;
        let Ok(region) = face_geometry::region(body, &cap) else {
            continue;
        };
        let p = Plane::new(Vec3::new(bb.min.x, 0.0, 0.0), Vec3::Y, Vec3::Z).ok_or("Invalid cap")?;
        let Ok(mut stock) = kernel::extrude(&p, &[region], a.length_mm, 0.0) else {
            continue;
        };
        if stock.len() != 1 {
            continue;
        }
        let stock = stock.remove(0);
        if from_stock(body, &stock, &a.source_name, a.orientation).is_ok() {
            return verify::equivalent_plate(body, &rebuilt(&stock, &source, &decoded)?);
        }
    }
    Err("Could not reconstruct rounded section output.".into())
}
