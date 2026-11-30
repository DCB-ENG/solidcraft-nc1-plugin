//! Reconstruct bounded planar I-section end cuts from the DSTV piece frame.
use super::{PluginError, Value, json, unsupported};
use solidcraft_nc1_io::{Face, Header, Inspection, Machining, Point, Shape};
use step_dstv_core::{EndPlane, MAX_ANGLE_DEG};

const TOL: f64 = 0.02;

pub(super) struct EndCuts {
    pub(super) planes: [EndPlane; 2],
    angles: [f64; 4],
    pub(super) flange_bevels: usize,
}

impl EndCuts {
    pub(super) fn read(source: &Inspection) -> Result<Option<Self>, PluginError> {
        let h = &source.header;
        let angles = h.cut_angles_deg;
        if h.shape != Shape::I || angles.iter().all(|angle| *angle == 0.0) {
            return Ok(None);
        }
        let planes = std::array::from_fn(|i| {
            let dx_dy = angles[i + 2].to_radians().tan();
            let dx_dz = -angles[i].to_radians().tan();
            let offset = (h.width_mm * dx_dy.abs() + h.height_mm * dx_dz.abs()) / 2.0;
            let x_at_zero_mm = if i == 0 { offset } else { h.length_mm - offset };
            EndPlane {
                x_at_zero_mm,
                dx_dy,
                dx_dz,
            }
        });
        for i in 0..2 {
            if angles[i].abs() > MAX_ANGLE_DEG || angles[i + 2].abs() > MAX_ANGLE_DEG {
                return Err(unsupported(format!(
                    "I-section mitres allow up to {MAX_ANGLE_DEG}° from square."
                )));
            }
            if angles[i] != 0.0 && angles[i + 2] != 0.0 {
                return Err(unsupported(
                    "Compound I-section mitres are unsupported. Each end can tilt in the web or flange view.",
                ));
            }
        }
        for y in [-h.width_mm / 2.0, h.width_mm / 2.0] {
            for z in [-h.height_mm / 2.0, h.height_mm / 2.0] {
                if planes[1].x(y, z) - planes[0].x(y, z) <= TOL {
                    return Err(unsupported(
                        "Mitre planes cross or leave insufficient stock length.",
                    ));
                }
            }
        }
        let ak = source
            .machining
            .iter()
            .filter_map(|record| match record {
                Machining::AK { line, face, points } => Some((*line, *face, points.as_slice())),
                _ => None,
            })
            .collect::<Vec<_>>();
        let flange_bevels = if ak.is_empty() {
            0
        } else {
            Self::validate_tekla(h, planes[1], &ak)?;
            2
        };
        Ok(Some(Self {
            planes,
            angles,
            flange_bevels,
        }))
    }

    fn validate_tekla(
        h: &Header,
        end: EndPlane,
        contours: &[(usize, Face, &[Point])],
    ) -> Result<(), PluginError> {
        // Bounded Tekla representation: one positive web end angle, with
        // the other end square and a matching full-width prep on both flanges.
        let [start, angle, flange_start, flange_end] = h.cut_angles_deg;
        if start != 0.0
            || angle <= 0.0
            || flange_start != 0.0
            || flange_end != 0.0
            || contours.len() != 3
        {
            return Err(unsupported(
                "Mitred AK contours require the supported Tekla V/O/U end-cut and bevel pattern.",
            ));
        }
        for face in [Face::V, Face::O, Face::U] {
            let Some(&(line, _, points)) = contours.iter().find(|(_, working, _)| *working == face)
            else {
                return Err(unsupported(
                    "Mitred AK contours require exactly one V, O and U face.",
                ));
            };
            let half = h.height_mm / 2.0;
            let top = end.x(0.0, half);
            let bottom = end.x(0.0, -half);
            let (q, low, high, prep) = match face {
                Face::V => (h.height_mm, bottom, top, [0.0; 4]),
                // The outer contour follows the long lip in each flange.
                Face::O => {
                    let lip = end.x(0.0, half - h.flange_thickness_mm);
                    (h.width_mm, lip, lip, [angle, 0.0, 0.0, 0.0])
                }
                Face::U => (
                    h.width_mm,
                    bottom,
                    bottom,
                    [-angle, h.flange_thickness_mm, 0.0, 0.0],
                ),
                Face::H => return Err(unsupported("Rear-web AK is unsupported for mitres.")),
            };
            let corners = [(0.0, 0.0), (low, 0.0), (high, q), (0.0, q)];
            let order = if face == Face::O {
                [0, 3, 2, 1]
            } else {
                [0, 1, 2, 3]
            };
            let matches_corner = |p: &Point, index: usize| {
                let (x, q) = corners[index];
                (p.x_mm - x).abs() <= TOL && (p.y_mm - q).abs() <= TOL && p.radius_mm == 0.0
            };
            if points.len() != 5
                || points[4].edge_preparation != [0.0; 4]
                || (points[4].x_mm - points[0].x_mm).abs() > 1e-7
                || (points[4].y_mm - points[0].y_mm).abs() > 1e-7
                || !(0..4).any(|offset| {
                    (0..4).all(|i| {
                        let corner = order[(i + offset) % 4];
                        let next = order[(i + offset + 1) % 4];
                        let target = if matches!((corner, next), (1, 2) | (2, 1)) {
                            prep
                        } else {
                            [0.0; 4]
                        };
                        matches_corner(&points[i], corner)
                            && points[i]
                                .edge_preparation
                                .iter()
                                .zip(target)
                                .enumerate()
                                .all(|(j, (actual, expected))| {
                                    let tolerance = if expected == 0.0 {
                                        1e-8
                                    } else if j == 0 {
                                        0.005
                                    } else {
                                        TOL
                                    };
                                    (actual - expected).abs() <= tolerance
                                })
                    })
                })
            {
                return Err(unsupported(format!(
                    "NC1 line {line}: AK outline or flange bevel disagrees with the header mitre plane."
                )));
            }
        }
        Ok(())
    }

    pub(super) fn clears_drill(&self, h: &Header, face: Face, x: f64, q: f64, radius: f64) -> bool {
        self.planes.iter().enumerate().all(|(i, plane)| {
            let (y, z, axis, across, thickness) = if face == Face::V {
                (
                    0.0,
                    q - h.height_mm / 2.0,
                    plane.dx_dy,
                    plane.dx_dz,
                    h.web_thickness_mm,
                )
            } else {
                let z = (h.height_mm - h.flange_thickness_mm) / 2.0
                    * if face == Face::O { 1.0 } else { -1.0 };
                (
                    h.width_mm / 2.0 - q,
                    z,
                    plane.dx_dz,
                    plane.dx_dy,
                    h.flange_thickness_mm,
                )
            };
            let distance = x - plane.x(y, z);
            let clearance = if i == 0 { distance } else { -distance };
            clearance > axis.abs() * thickness / 2.0 + radius * across.hypot(1.0) + TOL
        })
    }

    pub(super) fn recipe(&self, prefix: &str) -> Vec<Value> {
        let mut steps = Vec::new();
        let mut step = |command, params| steps.push(json!({"command":command,"params":params}));
        let length = format!("{prefix}Length");
        let depth = format!("{prefix}Depth");
        let width = format!("{prefix}Width");
        for i in 0..2 {
            let web = self.angles[i] != 0.0;
            let angle = if web {
                self.angles[i]
            } else {
                self.angles[i + 2]
            };
            if angle == 0.0 {
                continue;
            }
            let end = if i == 0 { "Start" } else { "End" };
            let parameter = format!("{prefix}{end}Mitre");
            step(
                "parameters.change",
                json!({"name":parameter,"expression":format!("{angle} deg")}),
            );
            let (across, through, origin, y_dir, direction) = if web {
                (
                    &depth,
                    &width,
                    json!([0, format!("-{width} / 2 - 1 mm"), 0]),
                    [0, 0, 1],
                    "negative",
                )
            } else {
                (
                    &width,
                    &depth,
                    json!([0, 0, format!("-{depth} / 2 - 1 mm")]),
                    [0, 1, 0],
                    "positive",
                )
            };
            let slope = format!("{}tan({parameter})", if web { "-" } else { "" });
            let extent = format!("abs({slope}) * {across} / 2");
            let center = if i == 0 {
                extent
            } else {
                format!("{length} - {extent}")
            };
            let low = format!("-{across} / 2 - 1 mm");
            let high = format!("{across} / 2 + 1 mm");
            let at = |q: &str| format!("({center}) + ({slope}) * ({q})");
            let far = if i == 0 {
                format!("-{across} - 5 mm")
            } else {
                format!("{length} + {across} + 5 mm")
            };
            step(
                "sketch.create",
                json!({"name":format!("{prefix}{end}MitreProfile"),
                "plane":{"origin":origin,"x_dir":[1,0,0],"y_dir":y_dir}}),
            );
            step(
                "sketch.line",
                json!({"points":[[at(&low),low],[at(&high),high],[far,high],[far,low]],
                "closed":true,"infer":false}),
            );
            step("sketch.finish", json!({}));
            step(
                "solid.extrude",
                json!({"name":format!("{prefix}{end}MitreCut"),
                "distance":format!("{through} + 2 mm"),"direction":direction,
                "operation":"cut","targets":[format!("{prefix}Steel")]}),
            );
        }
        steps
    }

    pub(super) fn verify_faces(&self, data: &Value) -> Result<(), PluginError> {
        let faces = data["faces"]
            .as_array()
            .ok_or_else(|| unsupported("Host did not return the imported end faces."))?;
        for (i, plane) in self.planes.iter().enumerate() {
            let direction = if i == 0 { -1.0 } else { 1.0 };
            let scale = direction / plane.dx_dy.hypot(plane.dx_dz).hypot(1.0);
            let normal = [scale, -plane.dx_dy * scale, -plane.dx_dz * scale];
            if !faces.iter().any(|face| {
                let n = &face["plane_normal"];
                let p = &face["centroid"];
                normal
                    .iter()
                    .enumerate()
                    .all(|(j, value)| n[j].as_f64().is_some_and(|v| (v - value).abs() < 1e-6))
                    && (p[0].as_f64().unwrap_or(f64::NAN)
                        - plane.x(
                            p[1].as_f64().unwrap_or(f64::NAN),
                            p[2].as_f64().unwrap_or(f64::NAN),
                        ))
                    .abs()
                        < TOL
            }) {
                return Err(unsupported(
                    "Imported end face disagrees with the verified mitre plane.",
                ));
            }
        }
        Ok(())
    }
}
