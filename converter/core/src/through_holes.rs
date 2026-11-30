//! DSTV 7 p10: b/h are distances between corner centres, not overall sizes.
use super::*;
use std::f64::consts::{FRAC_PI_2, PI};

#[derive(Clone, Debug, Serialize)]
pub struct ShapedHole {
    pub x_mm: f64,
    pub q_mm: f64,
    pub diameter_mm: f64,
    pub b_mm: f64,
    pub h_mm: f64,
    pub angle_deg: f64,
}
impl ShapedHole {
    pub(crate) fn outline(&self) -> Result<Loop2> {
        let r = self.diameter_mm / 2.0;
        if [self.x_mm, self.q_mm, r, self.b_mm, self.h_mm, self.angle_deg].iter().any(|v| !v.is_finite())
            || r < 0.0
            || self.b_mm < 0.0
            || self.h_mm < 0.0
            || self.b_mm.max(self.h_mm) <= 0.002
            || (r == 0.0 && self.b_mm.min(self.h_mm) <= 0.002)
        {
            return Err("Invalid slotted/rectangular BO dimensions.".into());
        }
        let w = self.b_mm + 2.0 * r;
        let h = self.h_mm + 2.0 * r;
        let angle = self.angle_deg.to_radians();
        let u = Vec2::new(angle.cos(), angle.sin());
        let v = u.perp();
        let c = Vec2::new(self.x_mm, self.q_mm) + u * (self.b_mm / 2.0) + v * (self.h_mm / 2.0);
        let lp = rectangle(w, h, r);
        Ok(Loop2 {
            segs: lp
                .segs
                .into_iter()
                .filter(|s| !matches!(s,Seg2::Line{a,b} if a.dist(*b)<1e-9))
                .map(|s| match s {
                    Seg2::Line { a, b } => Seg2::Line { a: c + u * a.x + v * a.y, b: c + u * b.x + v * b.y },
                    Seg2::Arc { center, radius, start, sweep } => {
                        Seg2::Arc { center: c + u * center.x + v * center.y, radius, start: start + angle, sweep }
                    }
                    other => other,
                })
                .collect(),
        })
    }
}
pub(crate) fn identify(lp: &Loop2) -> Option<ShapedHole> {
    if plate::circle(lp).is_some() {
        return None;
    }
    let direction = lp.segs.iter().find_map(|s| match *s {
        Seg2::Line { a, b } if a.dist(b) > 0.002 => (b - a).normalized(),
        _ => None,
    })?;
    let angle = direction.y.atan2(direction.x).rem_euclid(FRAC_PI_2);
    let angle = if (FRAC_PI_2 - angle).abs() < 1e-7 { 0.0 } else { angle };
    let u = Vec2::new(angle.cos(), angle.sin());
    let v = u.perp();
    let mut radius = None;
    let mut segs = Vec::new();
    for s in &lp.segs {
        segs.push(match *s {
            Seg2::Line { a, b } => Seg2::Line { a: Vec2::new(a.dot(u), a.dot(v)), b: Vec2::new(b.dot(u), b.dot(v)) },
            Seg2::Arc { center, radius: r, start, sweep } => {
                if radius.is_some_and(|old: f64| (old - r).abs() > 1e-7) {
                    return None;
                }
                radius = Some(r);
                Seg2::Arc { center: Vec2::new(center.dot(u), center.dot(v)), radius: r, start: start - angle, sweep }
            }
            _ => return None,
        });
    }
    let (lo, hi) = plate::bounds(&Loop2 { segs }).ok()?;
    let r = radius.unwrap_or(0.0);
    let anchor = u * (lo.x + r) + v * (lo.y + r);
    let shape = ShapedHole {
        x_mm: anchor.x,
        q_mm: anchor.y,
        diameter_mm: 2.0 * r,
        b_mm: (hi.x - lo.x - 2.0 * r).max(0.0),
        h_mm: (hi.y - lo.y - 2.0 * r).max(0.0),
        angle_deg: angle * 180.0 / PI,
    };
    let expected = region2(shape.outline().ok()?);
    // A small fitting budget, followed by independent rounded-output 3D checks.
    verify::equivalent_plate_regions(&region2(lp.clone()), &expected, 0.0015).ok()?;
    Some(shape)
}
pub(crate) fn row(face: char, shape: &ShapedHole, precision: usize) -> Result<String> {
    let s = format!(
        "  {face} {:9.precision$}u {:9.precision$} {:9.precision$} {:7.precision$}l {:9.precision$} {:9.precision$} {:8.3}",
        shape.x_mm, shape.q_mm, shape.diameter_mm, 0.0, shape.b_mm, shape.h_mm, shape.angle_deg
    );
    if s.len() != 72 || !s.is_ascii() {
        return Err("Shaped BO exceeds its fixed numeric columns.".into());
    }
    Ok(s)
}
pub(crate) fn decode(row: &str) -> Result<Loop2> {
    let f = |a, b| row.get(a..b).ok_or("Truncated shaped BO")?.trim().parse::<f64>().map_err(err);
    if row.len() != 72 || row.as_bytes()[13] != b'u' || row.as_bytes()[42] != b'l' || f(35, 42)? != 0.0 {
        return Err("Unsupported shaped BO columns or depth.".into());
    }
    ShapedHole {
        x_mm: f(4, 13)?,
        q_mm: f(15, 24)?,
        diameter_mm: f(25, 34)?,
        b_mm: f(44, 53)?,
        h_mm: f(54, 63)?,
        angle_deg: f(64, 72)?,
    }
    .outline()
}
