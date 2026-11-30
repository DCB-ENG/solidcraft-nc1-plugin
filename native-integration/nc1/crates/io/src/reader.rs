use crate::*;

const RADIUS: &str = "**DSTV-NC-VERSION-8-AUSSENRADIUS=";
const MAX_DIM: f64 = 1_000_000.0;

fn error(line: usize, message: impl Into<String>) -> Nc1Error {
    Nc1Error {
        line,
        message: message.into(),
    }
}
fn field(row: &str, start: usize, end: usize, line: usize) -> Result<&str> {
    row.get(start..end)
        .ok_or_else(|| error(line, "incomplete fixed-width record"))
}
fn number(text: &str, line: usize) -> Result<f64> {
    let n = text
        .trim()
        .parse::<f64>()
        .map_err(|_| error(line, "invalid numeric field"))?;
    if !n.is_finite() || n.abs() > MAX_DIM {
        return Err(error(
            line,
            "numeric field must be finite and within +/-1000000",
        ));
    }
    Ok(n)
}
fn face(text: &str, line: usize) -> Result<Face> {
    match text {
        "v" => Ok(Face::V),
        "h" => Ok(Face::H),
        "o" => Ok(Face::O),
        "u" => Ok(Face::U),
        _ => Err(error(line, "unsupported face code")),
    }
}
fn check_face(shape: Shape, face: Face, block: &str, line: usize) -> Result<()> {
    if (shape == Shape::L && !matches!(face, Face::V | Face::U))
        || (shape == Shape::U && block == "AK" && face == Face::H)
        || (shape == Shape::B && face != Face::V)
    {
        return Err(error(line, "face is unsupported for this shape/block"));
    }
    Ok(())
}
fn point(
    row: &str,
    line: usize,
    shape: Shape,
    allow_edge_preparation: bool,
    first: bool,
    contour: bool,
) -> Result<Point> {
    let legacy_end = if contour { 74 } else { 34 };
    let wide_end = if contour { 80 } else { 36 };
    // The production Tekla I-section rows use a wider X, radius/diameter and
    // edge-preparation field. Only recognise that exact fixed-width layout.
    let wide = shape == Shape::I
        && row.len() == wide_end
        && row.get(legacy_end..).is_some_and(|s| !s.trim().is_empty());
    let (reference_column, q_end, value_end, bevel_stride, end) = if wide {
        (14, 25, 36, 11, wide_end)
    } else {
        (13, 24, 34, 10, legacy_end)
    };
    if row.len() < end || !row.get(end..).is_some_and(|s| s.trim().is_empty()) {
        return Err(error(
            line,
            "unsupported record width or extra machining fields",
        ));
    }
    for (start, end) in [
        (0, 2),
        (3, 4),
        (reference_column + 1, reference_column + 2),
        (q_end, q_end + 1),
    ] {
        if !field(row, start, end, line)?.chars().all(|c| c == ' ') {
            return Err(error(line, "nonblank reserved column"));
        }
    }
    if !first && field(row, 2, 4, line)? != "  " {
        return Err(error(line, "unexpected face in contour continuation"));
    }
    let suffix = field(row, reference_column, reference_column + 1, line)?;
    let reference = if suffix == " " {
        None
    } else {
        Some(match suffix {
            "u" => DimensionReference::U,
            "o" => DimensionReference::O,
            "s" => DimensionReference::S,
            _ => {
                return Err(error(
                    line,
                    "unsupported dimension reference; DSTV uses u/o/s, not a face link",
                ));
            }
        })
    };
    if reference.is_some() && !first {
        return Err(error(line, "unsupported dimension reference"));
    }
    let mut edge_preparation = [0.0; 4];
    if contour {
        for (value, start) in edge_preparation
            .iter_mut()
            .zip((value_end..end).step_by(bevel_stride))
        {
            *value = number(field(row, start + 1, start + bevel_stride, line)?, line)?;
            if field(row, start, start + 1, line)? != " "
                || (!allow_edge_preparation && *value != 0.0)
            {
                return Err(error(line, "bevelled contour fields are unsupported"));
            }
        }
    }
    Ok(Point {
        x_mm: number(field(row, 4, reference_column, line)?, line)?,
        y_mm: number(field(row, reference_column + 2, q_end, line)?, line)?,
        radius_mm: number(field(row, q_end + 1, value_end, line)?, line)?,
        reference,
        edge_preparation,
    })
}

/// Inspect the conservative local ST/AK/IK/BO dialect. All machining blocks must
/// be understood; no unknown block, bevel, slot or angled drill is discarded.
/// Coordinates and winding are preserved in the source DSTV frame in both modes.
pub fn read_nc1(bytes: &[u8]) -> Result<Inspection> {
    read_nc1_for_import(bytes, false, false)
}

fn check_si(row: &str, at: usize, shape: Shape) -> Result<()> {
    // The supplied Tekla I-section files use a compact DSTV numbering row.
    let (x, q, angle, height, flag, text) =
        if shape == Shape::I && matches!(row.as_bytes().get(11), Some(b'u' | b'o' | b's')) {
            (11, 20, 28, 32, 32, 34)
        } else {
            (13, 24, 32, 36, 36, 37)
        };
    for (start, end) in [
        (0, 2),
        (3, 4),
        (x + 1, x + 2),
        (q, q + 1),
        (angle, angle + 1),
    ] {
        if !field(row, start, end, at)?.bytes().all(|b| b == b' ') {
            return Err(error(at, "nonblank reserved SI column"));
        }
    }
    check_face(shape, face(field(row, 2, 3, at)?, at)?, "SI", at)?;
    let reference = field(row, x, x + 1, at)?;
    if !matches!(reference, " " | "u" | "o" | "s")
        || (shape == Shape::B && !matches!(reference, " " | "u"))
    {
        return Err(error(at, "unsupported SI dimension reference"));
    }
    for (start, end) in [(4, x), (x + 2, q), (q + 1, angle)] {
        number(field(row, start, end, at)?, at)?;
    }
    let height = field(row, angle + 1, height, at)?
        .trim()
        .parse::<u32>()
        .ok();
    if !height.is_some_and(|n| (1..=99).contains(&n))
        || !matches!(field(row, flag, flag + 1, at)?, "r" | " " | "z")
        || (text == 34 && field(row, 33, 34, at)? != " ")
        || !row
            .get(37..)
            .is_some_and(|text| !text.trim().is_empty() && text.len() <= 40)
    {
        return Err(error(at, "unsupported SI text marking format"));
    }
    Ok(())
}

/// Retain explicitly skipped DSTV marking records for inspection.
/// Unknown blocks and unsupported cuts or holes still fail closed.
pub fn read_nc1_for_import(bytes: &[u8], skip_si: bool, skip_layout: bool) -> Result<Inspection> {
    if bytes.len() > MAX_NC1_BYTES {
        return Err(error(0, "input exceeds 8 MiB"));
    }
    let text = std::str::from_utf8(bytes).map_err(|_| error(0, "ASCII input required"))?;
    let mut records = Vec::new();
    let mut comments = Vec::new();
    let mut outside = None;
    for (index, row) in text.lines().enumerate() {
        let line = index + 1;
        if line > MAX_RECORDS {
            return Err(error(line, "input exceeds 100000 records"));
        }
        if row.len() > 80 || !row.bytes().all(|b| (32..=126).contains(&b)) {
            return Err(error(
                line,
                "records must be printable ASCII and at most 80 columns",
            ));
        }
        if let Some(radius) = row.strip_prefix(RADIUS) {
            if outside.is_some() {
                return Err(error(line, "duplicate AUSSENRADIUS metadata"));
            }
            outside = Some(number(radius, line)?);
        } else if row.starts_with("**DSTV-") {
            return Err(error(line, "unsupported structured DSTV metadata"));
        }
        if row.starts_with("**") {
            comments.push(Comment {
                line,
                text: row.into(),
            });
        } else {
            records.push((line, row));
        }
    }
    let mut records = records.into_iter().peekable();
    if records.next().map(|(_, row)| row.trim()) != Some("ST") {
        return Err(error(1, "expected ST header"));
    }
    let mut next = || {
        records
            .next()
            .ok_or_else(|| error(0, "incomplete ST header (24 data records required)"))
    };
    let mut text_field = || next().map(|(_, row)| row.trim().to_owned());
    let order = text_field()?;
    let drawing = text_field()?;
    let phase = text_field()?;
    let piece = text_field()?;
    let material = text_field()?;
    let quantity = text_field()?
        .parse::<u32>()
        .map_err(|_| error(0, "quantity must be a positive integer"))?;
    if !(1..=1_000_000).contains(&quantity) {
        return Err(error(0, "quantity must be between 1 and 1000000"));
    }
    let profile = text_field()?;
    let shape = match text_field()?.as_str() {
        "M" => Shape::M,
        "U" => Shape::U,
        "L" => Shape::L,
        "B" => Shape::B,
        "I" => Shape::I,
        code => {
            return Err(error(
                0,
                format!("profile code {code:?} is unsupported; use M, U, L, B or I"),
            ));
        }
    };
    let mut dimension = || {
        let (line, row) = next()?;
        number(row, line)
    };
    let length_mm = dimension()?;
    let height_mm = dimension()?;
    let width_mm = dimension()?;
    let flange_thickness_mm = dimension()?;
    let web_thickness_mm = dimension()?;
    let radius_mm = dimension()?;
    let kg_per_m = dimension()?;
    let surface_m2_per_m = dimension()?;
    let mut cut_angles_deg = [0.0; 4];
    for angle in &mut cut_angles_deg {
        let (line, row) = next()?;
        *angle = number(row, line)?;
        if *angle != 0.0 && shape != Shape::I {
            return Err(error(
                line,
                "ST end angle is unsupported; only square-cut stock can be imported",
            ));
        }
    }
    for _ in 0..4 {
        let (line, row) = next()?;
        if !row.trim().is_empty() {
            return Err(error(line, "ST text-information records are unsupported"));
        }
    }
    let section_valid = if shape == Shape::B {
        width_mm == 0.0 && flange_thickness_mm == 0.0 && radius_mm == 0.0
    } else {
        width_mm > 0.0 && flange_thickness_mm > 0.0
    };
    if !section_valid
        || [length_mm, height_mm, web_thickness_mm]
            .iter()
            .any(|n| *n <= 0.0)
        || [radius_mm, kg_per_m, surface_m2_per_m]
            .iter()
            .any(|n| *n < 0.0)
    {
        return Err(error(0, "invalid stock dimensions or properties"));
    }
    if shape == Shape::M {
        let ro = outside.ok_or_else(|| {
            error(
                0,
                "M shape requires explicit AUSSENRADIUS metadata; radius convention is ambiguous",
            )
        })?;
        if ro < flange_thickness_mm
            || ro * 2.0 > height_mm.min(width_mm)
            || (ro - radius_mm).abs() > 0.011
            || (flange_thickness_mm - web_thickness_mm).abs() > 0.001
            || 2.0 * flange_thickness_mm >= height_mm.min(width_mm)
        {
            return Err(error(0, "inconsistent tube wall/outside radius"));
        }
    } else if outside.is_some() {
        return Err(error(0, "AUSSENRADIUS applies only to M shapes"));
    }
    let header = Header {
        order,
        drawing,
        phase,
        piece,
        material,
        quantity,
        profile,
        shape,
        length_mm,
        height_mm,
        width_mm,
        flange_thickness_mm,
        web_thickness_mm,
        radius_mm,
        kg_per_m,
        surface_m2_per_m,
        outside_radius_mm: outside,
        cut_angles_deg,
    };
    let mut machining = Vec::new();
    let mut skipped_si = Vec::new();
    let mut skipped_layout_marking = Vec::new();
    let mut ended = false;
    while let Some((line, block)) = records.next() {
        let block = block.trim();
        if block.is_empty() {
            continue;
        }
        if block == "EN" {
            if records.any(|(_, row)| !row.trim().is_empty()) {
                return Err(error(
                    line,
                    "data after EN or multiple parts are unsupported",
                ));
            }
            ended = true;
            break;
        }
        if block == "SI" && !skip_si {
            return Err(error(
                line,
                "unsupported block \"SI\" (text marking); enable Skip SI text marking to import the geometry without it",
            ));
        }
        let is_layout_mark = matches!(block, "KO" | "PU");
        if is_layout_mark && !skip_layout {
            return Err(error(
                line,
                format!(
                    "unsupported block {block:?} (layout marking); enable Skip KO/PU layout marking to import the geometry without it"
                ),
            ));
        }
        if !matches!(block, "AK" | "IK" | "BO" | "SI" | "KO" | "PU") {
            return Err(error(
                line,
                format!("unsupported block {block:?}; no machining discarded"),
            ));
        }
        let mut points = Vec::new();
        let mut marking_rows = Vec::new();
        let mut working = None;
        let mut row_count = 0;
        while let Some(&(at, row)) = records.peek() {
            let trimmed = row.trim();
            if trimmed.len() == 2 && trimmed.bytes().all(|b| b.is_ascii_uppercase()) {
                break;
            }
            records.next();
            if trimmed.is_empty() {
                continue;
            }
            if block == "SI" {
                check_si(row, at, shape)?;
                skipped_si.push(SkippedSi {
                    line: at,
                    row: row.into(),
                });
                row_count += 1;
                continue;
            }
            let first = working.is_none()
                || block == "BO"
                || (is_layout_mark && field(row, 2, 3, at)? != " ");
            let current = if first {
                face(field(row, 2, 3, at)?, at)?
            } else {
                working.ok_or_else(|| error(at, "missing contour face"))?
            };
            check_face(shape, current, block, at)?;
            let p = point(
                row,
                at,
                shape,
                shape == Shape::I && block == "AK",
                first,
                matches!(block, "AK" | "IK"),
            )?;
            if shape == Shape::B && !matches!(p.reference, None | Some(DimensionReference::U)) {
                return Err(error(at, "plate V-face references must be blank or u"));
            }
            if is_layout_mark {
                if working.is_some_and(|previous| previous != current) {
                    return Err(error(at, "layout marking mixes working faces in one block"));
                }
                marking_rows.push(row.to_owned());
            } else if block == "BO" {
                if p.radius_mm <= 0.0 {
                    return Err(error(at, "BO diameter must be positive"));
                }
                machining.push(Machining::BO {
                    line: at,
                    face: current,
                    x_mm: p.x_mm,
                    y_mm: p.y_mm,
                    diameter_mm: p.radius_mm,
                    reference: p.reference,
                });
            } else {
                points.push(p);
            }
            working = Some(current);
            row_count += 1;
        }
        if block == "SI" {
            if row_count == 0 {
                return Err(error(line, "empty SI text marking block"));
            }
            continue;
        }
        if is_layout_mark {
            if marking_rows.len() < 2 {
                return Err(error(line, "layout marking requires at least two records"));
            }
            skipped_layout_marking.push(SkippedLayoutMarking {
                block: block.into(),
                line,
                rows: marking_rows,
            });
            continue;
        }
        let face = working.ok_or_else(|| error(line, "empty machining block"))?;
        if block != "BO" {
            if row_count < 3 {
                return Err(error(line, "contour needs at least three records"));
            }
            machining.push(if block == "AK" {
                Machining::AK { line, face, points }
            } else {
                Machining::IK { line, face, points }
            });
        }
    }
    if !ended {
        return Err(error(0, "missing EN record"));
    }
    Ok(Inspection {
        header,
        machining,
        comments,
        skipped_si,
        skipped_layout_marking,
        geometry_verified: false,
    })
}
