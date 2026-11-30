//! Rounded edge-opening slots on angle legs. Acceptance always requires the
//! complete reconstructed solid to match current surfaces and trim boundaries.
use super::*;

#[derive(Clone, Debug, Serialize)]
pub struct EdgeSlot {
    pub face: char,
    /// Model-frame X positions, before the angle U mirror.
    pub left_mm: f64,
    pub right_mm: f64,
    pub center_y_mm: f64,
    pub radius_mm: f64,
}
#[derive(Clone, Debug, Serialize)]
pub struct Contour {
    pub face: char,
    pub points_mm: Vec<[f64; 2]>,
    /// Signed radius for the outgoing segment; positive is CCW.
    pub radii_mm: Vec<f64>,
}

impl EdgeSlot {
    pub(crate) fn outline(&self, top: f64) -> Loop2 {
        let r = self.radius_mm;
        let y = self.center_y_mm;
        let cl = self.left_mm + r;
        let cr = self.right_mm - r;
        let a = Vec2::new(self.left_mm, top);
        let b = Vec2::new(self.left_mm, y);
        let e = Vec2::new(self.right_mm, y);
        let f = Vec2::new(self.right_mm, top);
        // Imported split cylindrical roots can have slightly distinct centres.
        // Join their measured circles at the analytic intersection, retaining
        // both supports rather than introducing a tiny flat bottom face.
        let delta = ((cr - cl) / (2.0 * r)).asin();
        let mut segs = vec![
            Seg2::Line { a, b },
            Seg2::Arc {
                center: Vec2::new(cl, y),
                radius: r,
                start: std::f64::consts::PI,
                sweep: std::f64::consts::FRAC_PI_2 + delta,
            },
        ];
        segs.extend([
            Seg2::Arc {
                center: Vec2::new(cr, y),
                radius: r,
                start: -std::f64::consts::FRAC_PI_2 - delta,
                sweep: std::f64::consts::FRAC_PI_2 + delta,
            },
            Seg2::Line { a: e, b: f },
            Seg2::Line { a: f, b: a },
        ]);
        Loop2 { segs }
    }
    pub(crate) fn cutter(&self, width: f64, thickness: f64, origin: Vec3, sy: f64, sz: f64) -> Result<kernel::Body> {
        let across = if self.face == 'u' { Vec3::Y * sy } else { Vec3::Z * sz };
        let inward = if self.face == 'u' { Vec3::Z * sz } else { Vec3::Y * sy };
        let plane = Plane::new(origin, Vec3::X, across).ok_or("Invalid slot plane.")?;
        let sign = plane.normal().dot(inward);
        let (a, b) = (-0.25 * sign, (thickness + 0.25) * sign);
        kernel::extrude(&plane, &[Region2 { outer: self.outline(width + 1.0), holes: vec![] }], a.min(b), a.max(b))
            .map_err(err)?
            .into_iter()
            .next()
            .ok_or_else(|| "No slot cutter was built.".into())
    }
}

pub(crate) fn contours(slots: &[EdgeSlot], length: f64, height: f64, width: f64) -> Vec<Contour> {
    ['v', 'u']
        .into_iter()
        .filter_map(|face| {
            let mut selected: Vec<_> = slots.iter().filter(|s| s.face == face).collect();
            if selected.is_empty() {
                return None;
            }
            selected.sort_by(|a, b| b.right_mm.total_cmp(&a.right_mm));
            let w = if face == 'v' { height } else { width };
            let mut points = vec![[0.0, 0.0], [length, 0.0], [length, w]];
            let mut radii = vec![0.0; 3];
            for s in selected {
                let r = s.radius_mm;
                let y = s.center_y_mm;
                let half_gap = (s.right_mm - s.left_mm - 2.0 * r) / 2.0;
                points.extend([
                    [s.right_mm, w],
                    [s.right_mm, y],
                    [(s.left_mm + s.right_mm) / 2.0, y - (r * r - half_gap * half_gap).sqrt()],
                ]);
                radii.extend([0.0, -r, -r]);
                points.push([s.left_mm, y]);
                radii.push(0.0);
                points.push([s.left_mm, w]);
                radii.push(0.0);
            }
            points.extend([[0.0, w], [0.0, 0.0]]);
            radii.extend([0.0, 0.0]);
            if face == 'u' {
                for p in &mut points {
                    p[0] = length - p[0];
                }
                for r in &mut radii {
                    *r = -*r;
                }
            }
            Some(Contour { face, points_mm: points, radii_mm: radii })
        })
        .collect()
}
