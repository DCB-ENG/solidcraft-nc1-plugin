//! Native plate recipe in the audited V-face X/Q frame.
use super::{PluginError, Value, json, unsupported};
use solidcraft_nc1_io::{Inspection, Machining, Point};
use step_dstv_core::plate::{PlateSegment, nc1_plate_geometry};

pub(super) struct PlatePlan {
    pub(super) loops: Vec<Vec<PlateSegment>>,
    pub(super) drills: Vec<[f64; 3]>,
}

impl PlatePlan {
    pub(super) fn read(source: &Inspection) -> Result<(Self, f64), PluginError> {
        let mut outer = None;
        let mut inner = Vec::new();
        let mut drills = Vec::new();
        let rows = |points: &[Point]| {
            points
                .iter()
                .map(|p| [p.x_mm, p.y_mm, p.radius_mm])
                .collect::<Vec<_>>()
        };
        for record in &source.machining {
            match record {
                Machining::AK { points, .. }
                    if outer.is_none() && inner.is_empty() && drills.is_empty() =>
                {
                    outer = Some(rows(points));
                }
                Machining::IK { points, .. } if outer.is_some() && drills.is_empty() => {
                    let strict = points.first().is_some_and(|p| p.reference.is_some());
                    inner.push((rows(points), strict));
                }
                Machining::BO {
                    x_mm,
                    y_mm,
                    diameter_mm,
                    ..
                } if outer.is_some() => {
                    drills.push([*x_mm, *y_mm, *diameter_mm]);
                }
                Machining::AK { line, .. }
                | Machining::IK { line, .. }
                | Machining::BO { line, .. } => {
                    return Err(unsupported(format!(
                        "NC1 line {line}: plate machining requires one AK, then IK cut-outs, then BO holes."
                    )));
                }
            }
        }
        let outer =
            outer.ok_or_else(|| unsupported("Plate import requires one V-face AK outline."))?;
        let h = &source.header;
        let (region, area) = nc1_plate_geometry(&outer, &inner, &drills, h.length_mm, h.height_mm)
            .map_err(unsupported)?;
        if !area.is_finite() || area <= 0.0 {
            return Err(unsupported("Plate machining consumes the entire outline."));
        }
        let loops = std::iter::once(region.outer.segs)
            .chain(region.holes.into_iter().map(|lp| lp.segs))
            .collect();
        Ok((Self { loops, drills }, area))
    }

    pub(super) fn recipe(&self, prefix: &str, thickness: f64) -> Result<Vec<Value>, PluginError> {
        let step = |command: &str, params: Value| json!({"command":command,"params":params});
        let t = format!("{prefix}Thickness");
        let mut steps = vec![step(
            "parameters.change",
            json!({"name":t,"expression":format!("{thickness} mm")}),
        )];
        for (i, &[x, q, diameter]) in self.drills.iter().enumerate() {
            let base = format!("{prefix}BO{}", i + 1);
            for (suffix, value) in [("X", x), ("Q", q), ("Diameter", diameter)] {
                steps.push(step(
                    "parameters.change",
                    json!({"name":format!("{base}_{suffix}"),"expression":format!("{value} mm")}),
                ));
            }
        }
        // +X / +Z on the V face, normal -Y. Extrude into the plate along +Y.
        steps.push(step(
            "sketch.create",
            json!({"name":format!("{prefix}Plate"),
            "plane":{"origin":[0,0,0],"x_dir":[1,0,0],"y_dir":[0,0,1]}}),
        ));
        for lp in &self.loops {
            if lp.iter().all(|s| matches!(s, PlateSegment::Line { .. })) {
                let points: Vec<_> = lp
                    .iter()
                    .map(|span| {
                        let p = span.start();
                        [p.x, p.y]
                    })
                    .collect();
                steps.push(step(
                    "sketch.line",
                    json!({"points":points,"closed":true,"infer":false}),
                ));
                continue;
            }
            for span in lp {
                let a = span.start();
                let b = span.end();
                match *span {
                    PlateSegment::Line { .. } => steps.push(step("sketch.line",
                        json!({"points":[[a.x,a.y],[b.x,b.y]],"infer":false}))),
                    PlateSegment::Arc { center, sweep, .. } => steps.push(step("sketch.arc.center_point",
                        json!({"center":[center.x,center.y],"start":[a.x,a.y],"end":[b.x,b.y],"clockwise":sweep<0.0}))),
                    _ => return Err(unsupported("NC1 plate sketches require straight or circular spans.")),
                }
            }
        }
        for i in 0..self.drills.len() {
            let base = format!("{prefix}BO{}", i + 1);
            steps.push(step("sketch.circle.center",
                json!({"center":[format!("{base}_X"),format!("{base}_Q")],"diameter":format!("{base}_Diameter")})));
        }
        steps.push(step("sketch.finish", json!({})));
        steps.push(step("solid.extrude", json!({"distance":t,"direction":"negative",
            "operation":"new_body","name":format!("{prefix}PlateStock"),"body_names":[format!("{prefix}Steel")]})));
        Ok(steps)
    }
}
