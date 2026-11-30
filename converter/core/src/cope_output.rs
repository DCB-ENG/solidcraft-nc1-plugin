//! Decode actual fixed-width NC1 end-cope records and reconstruct their solid.
//! Analysis dimensions/cut metadata never substitute for the emitted geometry.
use super::*;
use end_copes::{face_loops, rebuild, validate};
use std::f64::consts::FRAC_PI_2;
const EPS: f64 = 0.002;
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-7
}
fn number(s: &str) -> Result<f64> {
    let v = s.trim().parse::<f64>().map_err(err)?;
    if !v.is_finite() || v.abs() > 100_000.0 {
        return Err("Nonfinite/out-of-range cope NC1 number.".into());
    }
    Ok(v)
}
fn field(s: &str, a: usize, b: usize) -> Result<f64> {
    number(s.get(a..b).ok_or("Truncated cope NC1 field")?)
}
fn contour(rows: &[&str], face: char) -> Result<Loop2> {
    if rows.len() < 5 || rows.len() > 64 {
        return Err("Cope AK row count is outside the bounded contract.".into());
    }
    let mut p = Vec::new();
    let mut radii = Vec::new();
    for (i, row) in rows.iter().enumerate() {
        if !row.is_ascii() || row.len() != 74 {
            return Err("Cope AK requires exactly 74 ASCII columns.".into());
        }
        if i == 0 {
            if row.get(..4) != Some(format!("  {face} ").as_str()) || row.as_bytes()[13] != if face == 'v' { b'u' } else { b's' }
            {
                return Err("Incorrect I-cope face/reference columns.".into());
            }
        } else if row.get(..4) != Some("    ") || row.as_bytes()[13] != b' ' {
            return Err("Invalid cope continuation columns.".into());
        }
        for a in [35, 45, 55, 65] {
            if field(row, a, a + 9)? != 0.0 {
                return Err("Cope edge preparations/tool commands are unsupported.".into());
            }
        }
        p.push(Vec2::new(field(row, 4, 13)?, field(row, 15, 24)?));
        radii.push(field(row, 25, 34)?);
    }
    if p[0].dist(p[p.len() - 1]) > 1e-8 || radii[radii.len() - 1] != 0.0 {
        return Err("Cope AK must close with a repeated point and zero radius.".into());
    }
    let mut segs = Vec::new();
    for (i, ab) in p.windows(2).enumerate() {
        let (a, b, r) = (ab[0], ab[1], radii[i]);
        let d = b - a;
        if d.len() < 1e-7 {
            return Err("Duplicate/degenerate cope AK vertex.".into());
        }
        segs.push(if r == 0.0 {
            Seg2::Line { a, b }
        } else {
            let h2 = r * r - d.dot(d) / 4.0;
            if h2 < -1e-8 {
                return Err("Rounded cope radius cannot span its chord.".into());
            }
            let center = (a + b) / 2.0 + d.perp() / d.len() * (h2.max(0.0).sqrt() * r.signum());
            let v = a - center;
            let sweep = 2.0 * (d.len() / (2.0 * r.abs())).min(1.0).asin() * r.signum();
            Seg2::Arc { center, radius: r.abs(), start: v.y.atan2(v.x), sweep }
        });
    }
    Ok(Loop2 { segs }.ccw())
}
/// Read end-connected horizontal floors and tangential quarter reliefs from the
/// actual V wire. Full V/O/U equivalence below rejects every unaccounted span.
fn cuts(lp: &Loop2, l: f64, h: f64, tf: f64, root: f64) -> Result<Vec<EndCope>> {
    let mut out = Vec::new();
    for s in &lp.segs {
        let Seg2::Line { a, b } = *s else {
            continue;
        };
        if !near(a.y, b.y) || a.y <= EPS || a.y >= h - EPS {
            continue;
        }
        let start = near(a.x.min(b.x), 0.0);
        let end = near(a.x.max(b.x), l);
        if start == end {
            return Err("Rounded V AK contains an unsupported internal/through floor.".into());
        }
        // Floor direction in a CCW material outline distinguishes top/bottom.
        let face = if b.x < a.x { 'o' } else { 'u' };
        let inner = if start { a.x.max(b.x) } else { a.x.min(b.x) };
        let q = a.y;
        let mut radii = Vec::new();
        if lp.segs.iter().any(|s|matches!(*s,Seg2::Line{a,b} if near(a.x,inner)&&near(b.x,inner)&&if face=='o'{a.y.max(b.y)>q+EPS}else{a.y.min(b.y)<q-EPS})){radii.push(0.0);}
        for s in &lp.segs {
            if let Seg2::Arc { center, radius, sweep, .. } = *s {
                if near(center.x, inner)
                    && near(center.y, q + if face == 'o' { radius } else { -radius })
                    && near(sweep, -FRAC_PI_2)
                {
                    radii.push(radius);
                }
            }
        }
        radii.sort_by(f64::total_cmp);
        radii.dedup_by(|a, b| near(*a, *b));
        if radii.len() != 1 {
            return Err("Rounded V AK has ambiguous/non-quarter cope relief.".into());
        }
        out.push(EndCope {
            end: if start { CopeEnd::Start } else { CopeEnd::End },
            face,
            length_mm: if start { inner + radii[0] } else { l - inner + radii[0] },
            depth_mm: if face == 'o' { h - q } else { q },
            relief_radius_mm: radii[0],
        });
    }
    validate(&out, l, h, tf, root)?;
    Ok(out)
}
pub(super) fn verify_output(body: &kernel::Body, a: &Analysis, text: &str) -> Result<()> {
    if !text.is_ascii() || text.replace("\r\n", "").contains(['\r', '\n']) {
        return Err("Cope NC1 requires ASCII and CRLF.".into());
    }
    let lines = text.split("\r\n").collect::<Vec<_>>();
    if lines.len() < 27
        || lines[0] != "ST"
        || lines[9] != "  I"
        || lines.last() != Some(&"EN")
        || lines.iter().any(|s| s.len() > 80)
    {
        return Err("Invalid I-cope NC1 header/record framing.".into());
    }
    let n = |i| number(lines[i]);
    let (l, h, w, tf, tw, r) = (n(10)?, n(11)?, n(12)?, n(13)?, n(14)?, n(15)?);
    for i in 18..22 {
        if n(i)? != 0.0 {
            return Err("End-cope slice requires square ends and zero header mitres.".into());
        }
    }
    let mut i = 26;
    let mut loops = Vec::new();
    let mut holes = Vec::new();
    for face in ['v', 'o', 'u'] {
        if lines.get(i) != Some(&"AK") {
            return Err("End-cope output requires exactly V/O/U AK blocks.".into());
        }
        i += 1;
        let start = i;
        while lines.get(i).is_some_and(|s| s.starts_with("  ")) {
            i += 1;
        }
        loops.push((face, contour(&lines[start..i], face)?));
    }
    if lines.get(i) == Some(&"BO") {
        i += 1;
        while lines.get(i).is_some_and(|s| s.starts_with("  ")) {
            let row = lines[i];
            if row.len() != 34 {
                return Err("Invalid cope BO width.".into());
            }
            let face = *row.as_bytes().get(2).ok_or("Missing cope BO face")? as char;
            if !matches!(face, 'v' | 'o' | 'u')
                || row.get(..4) != Some(format!("  {face} ").as_str())
                || row.as_bytes()[13] != if face == 'v' { b'u' } else { b's' }
            {
                return Err("Unsupported cope BO face/reference.".into());
            }
            let hole = Hole { face, x_mm: field(row, 4, 13)?, y_mm: field(row, 15, 24)?, diameter_mm: field(row, 25, 34)? };
            if !(0.5..=200.0).contains(&hole.diameter_mm) || hole.x_mm <= 0.0 || hole.x_mm >= l || holes.len() >= 16 {
                return Err("Unsupported cope drill coordinate/range.".into());
            }
            holes.push(hole);
            i += 1;
        }
    }
    if lines.get(i) != Some(&"EN") || i + 1 != lines.len() {
        return Err("Unknown/extra cope NC1 record.".into());
    }
    let copes = cuts(&loops[0].1, l, h, tf, r)?;
    if copes.len() != a.end_copes.len() || holes.len() != a.holes.len() {
        return Err("Actual NC1 cope/drill count disagrees with the current solid.".into());
    }
    for ((face, actual), (ef, expected)) in loops.into_iter().zip(face_loops(&copes, l, h, w)?) {
        if face != ef {
            return Err("Cope face mismatch".into());
        }
        verify::equivalent_plate_regions(
            &Region2 { outer: actual, holes: vec![] },
            &Region2 { outer: expected, holes: vec![] },
            0.0,
        )
        .map_err(|e| format!("Rounded {face} AK is not the complete coped face: {e}"))?;
    }
    let rebuilt = rebuild(w, h, tf, tw, r, l, body.outline_bounds().min, &copes, &holes)?;
    verify::equivalent(body, &rebuilt)
        .map_err(|e| format!("Actual rounded NC1 cope geometry does not match the current solid at 0.002 mm comparison: {e}"))
}
