//! Separate B-profile contract, DSTV 7th ed. pp. 6–10,13. Not Python parity.
use super::{plate::*, *};
use std::f64::consts::PI;
fn field(s: &str) -> Result<()> {
    if s.trim().is_empty() || s.len() > 70 || !s.bytes().all(|c| (32..=126).contains(&c)) {
        return Err("Plate job fields require 1–70 printable ASCII characters.".into());
    }
    Ok(())
}
fn row(p: Vec2, r: f64, first: bool, suffix: bool, precision: usize) -> String {
    let prefix = if first { "  v " } else { "    " };
    let sf = if first && suffix { 'u' } else { ' ' };
    let clean = |v: f64| if v.abs() < 0.5 * 10_f64.powi(-(precision as i32)) { 0.0 } else { v };
    format!(
        "{prefix}{:9.precision$}{sf} {:9.precision$} {:9.precision$}{}",
        clean(p.x),
        clean(p.y),
        clean(r),
        format!(" {:9.precision$}", 0.0).repeat(4)
    )
}
pub(super) fn write(p: &Plate, o: &ExportOptions) -> Result<String> {
    write_precision(p, o, 2)
}
pub(super) fn write_precision(p: &Plate, o: &ExportOptions, precision: usize) -> Result<String> {
    write_precision_features(p, o, precision, false)
}
pub(super) fn write_precision_features(p: &Plate, o: &ExportOptions, precision: usize, shaped: bool) -> Result<String> {
    if !(2..=5).contains(&precision) {
        return Err("Plate output supports 2–5 decimal places in the existing fixed columns.".into());
    }
    if !o.orientation_confirmed {
        return Err("Confirm plate origin, X direction and V face before NC1 export.".into());
    }
    for s in [&o.part_mark, &o.grade, &o.profile] {
        field(s)?;
    }
    if !o.part_mark.bytes().all(|b| b.is_ascii_alphanumeric() || b"_-".contains(&b)) || !(1..=9999).contains(&o.quantity) {
        return Err("Invalid plate mark or quantity.".into());
    }
    let profile = o.profile.to_ascii_uppercase();
    let dims = profile
        .strip_prefix("PL")
        .ok_or("Plate designation must be PLthickness*width.")?
        .split(['X', '*'])
        .map(|v| v.parse::<f64>().map_err(err))
        .collect::<Result<Vec<_>>>()?;
    if dims.len() != 2 || dims.iter().zip([p.thickness_mm, p.width_mm]).any(|(a, b)| !a.is_finite() || (a - b).abs() > TOL) {
        return Err("Plate designation must match measured thickness and bounding width.".into());
    }
    let strict = matches!(o.mode, Mode::Strict);
    let mut lines = vec![
        "ST".into(),
        format!("** {}.nc1", o.part_mark),
        "  ".into(),
        "  ".into(),
        if strict { "  ".into() } else { format!("  {}", o.part_mark) },
        format!("  {}", o.part_mark),
        format!("  {}", o.grade),
        format!("  {}", o.quantity),
        format!("  {}", o.profile),
        "  B".into(),
    ];
    // Sheet mapping: height=width, flange width/thickness=0, web=thickness.
    for (i, v) in [p.length_mm, p.width_mm, 0.0, 0.0, p.thickness_mm, 0.0, 7.85 * p.thickness_mm, 2.0, 0.0, 0.0, 0.0, 0.0]
        .into_iter()
        .enumerate()
    {
        lines.push(if i < 6 { format!("{v:11.precision$}") } else { format!("{v:11.3}") });
    }
    lines.extend(std::iter::repeat_n(if strict { "  ".into() } else { String::new() }, 4));
    let offset = Vec2::new(p.origin.x, p.origin.z);
    let mut contour = |code: &str, lp: &Loop2| -> Result<()> {
        lines.push(code.into());
        let mut lp = if code == "AK" { lp.ccw() } else { lp.ccw().reversed() };
        if precision > 2 {
            // Endpoint/radius rounding is ill-conditioned at a semicircle:
            // even tiny chord error can move the inferred centre by sqrt(error).
            // Preserve exact circular geometry using at most quarter-circle
            // spans on the higher-precision path. Legacy two-decimal bytes stay
            // unchanged when they already pass whole-geometry verification.
            lp.segs = lp
                .segs
                .iter()
                .flat_map(|s| match *s {
                    Seg2::Arc { center, radius, start, sweep } => {
                        let count = (sweep.abs() / (PI / 2.0) - 1e-10).ceil().max(1.0) as usize;
                        (0..count)
                            .map(|i| Seg2::Arc {
                                center,
                                radius,
                                start: start + sweep * i as f64 / count as f64,
                                sweep: sweep / count as f64,
                            })
                            .collect::<Vec<_>>()
                    }
                    _ => vec![*s],
                })
                .collect();
        }
        for (i, s) in lp.segs.iter().enumerate() {
            let r = match *s {
                Seg2::Line { .. } => 0.0,
                Seg2::Arc { radius, sweep, .. } if sweep.abs() <= PI + 1e-8 => radius * sweep.signum(),
                _ => return Err("Unsupported plate NC1 span.".into()),
            };
            let line = row(s.start() - offset, r, i == 0, code == "AK" || strict, precision);
            if line.len() != 74 {
                return Err("Plate coordinate exceeds its fixed-width numeric field.".into());
            }
            lines.push(line);
        }
        lines.push(row(lp.segs.first().ok_or("Empty NC1 contour")?.start() - offset, 0.0, false, false, precision));
        Ok(())
    };
    contour("AK", &p.region.outer)?;
    for h in &p.region.holes {
        if circle(h).is_none() && !(shaped && through_holes::identify(h).is_some()) {
            contour("IK", h)?;
        }
    }
    let mut holes = p.region.holes.iter().filter_map(circle).collect::<Vec<_>>();
    holes.sort_by(|a, b| a.0.x.total_cmp(&b.0.x).then(a.0.y.total_cmp(&b.0.y)));
    let shaped_holes =
        if shaped { p.region.holes.iter().filter_map(through_holes::identify).collect::<Vec<_>>() } else { vec![] };
    if !holes.is_empty() || !shaped_holes.is_empty() {
        lines.push("BO".into());
        for (c, r) in holes {
            lines.push(format!(
                "  v {:9.precision$}{} {:9.precision$} {:9.precision$}",
                c.x - offset.x,
                if strict { 'u' } else { ' ' },
                c.y - offset.y,
                2.0 * r
            ));
        }
        for mut shape in shaped_holes {
            shape.x_mm -= offset.x;
            shape.q_mm -= offset.y;
            lines.push(through_holes::row('v', &shape, precision)?);
        }
    }
    lines.push("EN".into());
    if lines.iter().any(|l| l.len() > 80) {
        return Err("Plate NC1 record exceeds 80 columns.".into());
    }
    Ok(lines.join("\r\n"))
}
/// Decode the signed outgoing spans shared by plate import and rounded output verification.
pub(super) fn loop_from_rows(rows: &[[f64; 3]]) -> Result<Loop2> {
    let at = |row: &[f64; 3]| Vec2::new(row[0], row[1]);
    let Some((last, _)) = rows.split_last() else { return Err("Empty NC1 plate contour.".into()) };
    if rows.len() < 3 || at(&rows[0]).dist(at(last)) > 1e-8 || last[2] != 0.0 {
        return Err("NC1 plate contour must close with a zero-radius closing row.".into());
    }
    let mut segs = Vec::with_capacity(rows.len() - 1);
    for pair in rows.windows(2) {
        let (a, b, r) = (at(&pair[0]), at(&pair[1]), pair[0][2]);
        let d = b - a;
        let chord = d.len();
        if chord <= 1e-8 {
            return Err("NC1 plate contour has a zero-length span.".into());
        }
        if r == 0.0 {
            segs.push(Seg2::Line { a, b });
        } else {
            let h2 = r * r - d.dot(d) / 4.0;
            if h2 < -1e-8 {
                return Err("NC1 plate radius cannot span its chord.".into());
            }
            let center = (a + b) / 2.0 + d.perp() / chord * (h2.max(0.0).sqrt() * r.signum());
            let v = a - center;
            let sweep = 2.0 * (chord / (2.0 * r.abs())).min(1.0).asin() * r.signum();
            segs.push(Seg2::Arc { center, radius: r.abs(), start: v.y.atan2(v.x), sweep });
        }
    }
    Ok(Loop2 { segs })
}

pub(super) fn decode(text: &str) -> Result<Plate> {
    let lines = text.split("\r\n").collect::<Vec<_>>();
    if lines.get(9) != Some(&"  B") {
        return Err("NC1 plate header is not B.".into());
    }
    let value = |i: usize| -> Result<f64> { lines.get(i).ok_or("Truncated plate header")?.trim().parse::<f64>().map_err(err) };
    let t = value(14)?;
    let length = value(10)?;
    let width = value(11)?;
    for n in [12, 13, 15, 18, 19, 20, 21] {
        if value(n)? != 0.0 {
            return Err("Unsupported plate header geometry.".into());
        }
    }
    if lines.last() != Some(&"EN") {
        return Err("Plate NC1 must finish with EN.".into());
    }
    let mut loops = Vec::new();
    let mut i = 26;
    let mut seen_ak = false;
    let mut seen_bo = false;
    while i < lines.len() {
        match lines[i] {
            "AK" | "IK" => {
                let external = lines[i] == "AK";
                if seen_bo || (external && seen_ak) || (!external && !seen_ak) {
                    return Err("Invalid plate contour block order.".into());
                }
                seen_ak = seen_ak || external;
                i += 1;
                let mut rows = Vec::new();
                while i < lines.len() && lines[i].starts_with("  ") {
                    let l = lines[i];
                    if l.len() != 74 {
                        return Err(format!("Malformed plate contour width {}", l.len()));
                    }
                    let f = |a, b| l.get(a..b).ok_or("Truncated plate row")?.trim().parse::<f64>().map_err(err);
                    if (rows.is_empty() && !l.starts_with("  v "))
                        || (!rows.is_empty() && !l.starts_with("    "))
                        || ![b' ', b'u'].contains(&l.as_bytes()[13])
                    {
                        return Err("Unsupported plate face/reference columns.".into());
                    }
                    for a in [35, 45, 55, 65] {
                        if f(a, a + 9)? != 0.0 {
                            return Err("Plate edge preparations are unsupported.".into());
                        }
                    }
                    rows.push([f(4, 13)?, f(15, 24)?, f(25, 34)?]);
                    i += 1;
                }
                let lp = loop_from_rows(&rows)?;
                if (external && lp.signed_area() <= 0.0) || (!external && lp.signed_area() >= 0.0) {
                    return Err("DSTV requires external contours counter-clockwise and internal contours clockwise.".into());
                }
                loops.push(lp);
            }
            "BO" => {
                if !seen_ak || seen_bo {
                    return Err("Invalid plate BO order.".into());
                }
                seen_bo = true;
                i += 1;
                while i < lines.len() && lines[i].starts_with("  ") {
                    let l = lines[i];
                    if ![34, 72].contains(&l.len()) || !l.starts_with("  v ") || ![b' ', b'u'].contains(&l.as_bytes()[13]) {
                        return Err("Unsupported plate BO columns.".into());
                    }
                    let f = |a, b| l.get(a..b).ok_or("Truncated BO")?.trim().parse::<f64>().map_err(err);
                    loops.push(if l.len() == 72 {
                        through_holes::decode(l)?
                    } else {
                        Loop2::circle(Vec2::new(f(4, 13)?, f(15, 24)?), f(25, 34)? / 2.0)
                    });
                    i += 1;
                }
            }
            "EN" => {
                i += 1;
                if i != lines.len() {
                    return Err("Data after NC1 EN".into());
                }
            }
            _ => return Err("Unknown plate NC1 record.".into()),
        }
    }
    let region = classify(loops)?;
    let (min, max) = bounds(&region.outer)?;
    if min.len() > TOL || ((max.x - min.x) - length).abs() > TOL || ((max.y - min.y) - width).abs() > TOL {
        return Err("Rounded plate header/contour bounds disagree.".into());
    }
    Ok(Plate { region, thickness_mm: t, origin: Vec3::ZERO, length_mm: length, width_mm: width })
}
