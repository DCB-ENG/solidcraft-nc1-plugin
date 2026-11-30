//! Bounded NC1 reconstruction through the host's native modelling commands.
//! Section recipes come from the companion; coordinates follow the DSTV audit.
use crate::{
    craft::plugin::{commands, control, files, types::PluginError},
    invalid,
};
use serde::Deserialize;
use serde_json::{Value, json};
use solidcraft_nc1_io::{Face, Header, Inspection, Machining, Shape, read_nc1_for_import};
use std::f64::consts::PI;

#[path = "plate_import.rs"]
mod plate_import;
use plate_import::PlatePlan;
#[path = "end_cuts.rs"]
mod end_cuts;
use end_cuts::EndCuts;

const MAX_HOLES: usize = 64;
const EPS: f64 = 1e-6;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Input {
    file: String,
    selected_file: Option<SelectedFile>,
    #[serde(default)]
    skip_si: bool,
    #[serde(default)]
    skip_layout_marking: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SelectedFile {
    name: String,
    text: String,
}

struct Hole {
    face: Face,
    x: f64,
    q: f64,
    diameter: f64,
}
struct Plan {
    source: Inspection,
    holes: Vec<Hole>,
    volume: f64,
    stock: Stock,
    end_cuts: Option<EndCuts>,
}
enum Stock {
    Member(String),
    Plate(PlatePlan),
}

fn unsupported(message: impl ToString) -> PluginError {
    PluginError::Unsupported(message.to_string())
}

fn run(command: &str, params: Value) -> Result<Value, PluginError> {
    if control::cancelled() {
        return Err(PluginError::Cancelled);
    }
    let reply = commands::run(command, &params.to_string())?;
    let value: Value = serde_json::from_str(&reply).map_err(|e| invalid(command, e))?;
    if let Some(error) = value.get("error") {
        if !error.is_null() {
            return Err(unsupported(error));
        }
    }
    if value["errors"]
        .as_array()
        .is_some_and(|errors| !errors.is_empty())
    {
        return Err(unsupported(format!("{command}: {}", value["errors"])));
    }
    Ok(value)
}

impl Plan {
    fn read(bytes: &[u8], skip_si: bool, skip_layout_marking: bool) -> Result<Self, PluginError> {
        let source =
            read_nc1_for_import(bytes, skip_si, skip_layout_marking).map_err(unsupported)?;
        let h = &source.header;
        if h.shape == Shape::B {
            let (plate, area) = PlatePlan::read(&source)?;
            let volume = area * h.web_thickness_mm;
            return Ok(Self {
                source,
                holes: Vec::new(),
                volume,
                stock: Stock::Plate(plate),
                end_cuts: None,
            });
        }
        let (w, d, t, tw, r) = (
            h.width_mm,
            h.height_mm,
            h.flange_thickness_mm,
            h.web_thickness_mm,
            h.radius_mm,
        );
        if h.length_mm > 100_000.0 {
            return Err(unsupported("Member length exceeds 100000 mm."));
        }
        let tube = h.shape == Shape::M;
        if !tube
            && (tw >= w
                || t >= d
                || r >= w - tw
                || (h.shape == Shape::U && (2.0 * t >= d || r >= (d - 2.0 * t) / 2.0))
                || (h.shape == Shape::L && (r >= d - t || (t - tw).abs() > 0.001)))
        {
            return Err(unsupported(
                "Invalid open section thickness or root radius.",
            ));
        }
        if h.shape == Shape::I && (2.0 * (t + r) >= d || 2.0 * r >= w - tw) {
            return Err(unsupported(
                "I-section roots do not fit between its flanges and web.",
            ));
        }
        let area = match h.shape {
            Shape::M => {
                let ro = h
                    .outside_radius_mm
                    .ok_or_else(|| unsupported("Missing outside radius."))?;
                if 2.0 * ro >= w.min(d) {
                    return Err(unsupported(
                        "Tube import requires flat walls between corner radii.",
                    ));
                }
                w * d
                    - (4.0 - PI) * ro * ro
                    - ((w - 2.0 * t) * (d - 2.0 * t) - (4.0 - PI) * (ro - t).powi(2))
            }
            Shape::U => tw * d + 2.0 * (w - tw) * t + 2.0 * (1.0 - PI / 4.0) * r * r,
            Shape::I => 2.0 * w * t + (d - 2.0 * t) * tw + (4.0 - PI) * r * r,
            Shape::L => tw * d + (w - tw) * t + (1.0 - PI / 4.0) * r * r,
            Shape::B => return Err(unsupported("Expected a member section.")),
        };
        let mut holes: Vec<Hole> = Vec::new();
        let mut faces = Vec::new();
        let end_cuts = EndCuts::read(&source)?;
        let mut volume = area
            * end_cuts.as_ref().map_or(h.length_mm, |cut| {
                cut.planes[1].x_at_zero_mm - cut.planes[0].x_at_zero_mm
            });
        for record in &source.machining {
            let face = match record {
                Machining::AK { face, .. }
                | Machining::IK { face, .. }
                | Machining::BO { face, .. } => *face,
            };
            if h.shape == Shape::U && face == Face::H {
                return Err(unsupported(
                    "Channel H-face machining is unsupported; use V/O/U working faces.",
                ));
            }
            let width = if matches!(face, Face::V | Face::H) {
                d
            } else {
                w
            };
            match record {
                Machining::IK { line, .. } => {
                    return Err(unsupported(format!(
                        "NC1 line {line}: IK reconstruction is unsupported."
                    )));
                }
                Machining::AK { line, points, .. } => {
                    if end_cuts.is_some() {
                        // The end-cut reader has already checked all the AK blocks.
                        continue;
                    }
                    if points
                        .iter()
                        .any(|point| point.edge_preparation != [0.0; 4])
                    {
                        return Err(unsupported(format!(
                            "NC1 line {line}: independent weld-prep bevels are unsupported."
                        )));
                    }
                    let l = h.length_mm;
                    let corners = [(0.0, 0.0), (l, 0.0), (l, width), (0.0, width)];
                    let at_corner = |p: &solidcraft_nc1_io::Point, c: &(f64, f64)| {
                        (p.x_mm - c.0).abs() <= EPS && (p.y_mm - c.1).abs() <= EPS
                    };
                    let valid = points.len() == 5
                        && points.iter().all(|p| p.radius_mm == 0.0)
                        && corners
                            .iter()
                            .all(|c| points[..4].iter().filter(|p| at_corner(p, c)).count() == 1)
                        && (points[0].x_mm - points[4].x_mm).abs() <= EPS
                        && (points[0].y_mm - points[4].y_mm).abs() <= EPS
                        && points.windows(2).all(|p| {
                            (p[0].x_mm - p[1].x_mm).abs() <= EPS
                                || (p[0].y_mm - p[1].y_mm).abs() <= EPS
                        });
                    if !valid || faces.contains(&face) {
                        return Err(unsupported(format!(
                            "NC1 line {line}: only one complete square-stock rectangular AK per face is supported; shaped ends, arcs and notches are refused."
                        )));
                    }
                    faces.push(face);
                }
                Machining::BO {
                    line,
                    x_mm,
                    y_mm,
                    diameter_mm,
                    ..
                } => {
                    if h.shape == Shape::I && face == Face::H {
                        return Err(unsupported(format!(
                            "NC1 line {line}: I-section web drills must use the V working face."
                        )));
                    }
                    let radius = diameter_mm / 2.0;
                    if *x_mm - radius <= EPS
                        || *x_mm + radius >= h.length_mm - EPS
                        || *y_mm - radius <= EPS
                        || *y_mm + radius >= width - EPS
                    {
                        return Err(unsupported(format!(
                            "NC1 line {line}: round hole must be enclosed in its working face."
                        )));
                    }
                    let (low, high) = if h.shape == Shape::I {
                        if face == Face::V {
                            (t + r + radius, d - t - r - radius)
                        } else if *y_mm < width / 2.0 {
                            (radius, (width - tw) / 2.0 - r - radius)
                        } else {
                            ((width + tw) / 2.0 + r + radius, width - radius)
                        }
                    } else if tube {
                        let ro = h
                            .outside_radius_mm
                            .ok_or_else(|| unsupported("Missing outside radius."))?;
                        (ro + radius, width - ro - radius)
                    } else {
                        let low = if face == Face::V { t } else { tw };
                        let high = if h.shape == Shape::U && face == Face::V {
                            width - t - r
                        } else {
                            width
                        };
                        (low + r + radius, high - radius)
                    };
                    if (h.shape == Shape::I && (*y_mm <= low + EPS || *y_mm >= high - EPS))
                        || *y_mm < low - EPS
                        || *y_mm > high + EPS
                    {
                        return Err(unsupported(format!(
                            "NC1 line {line}: hole overlaps a section root, corner radius or flange edge."
                        )));
                    }
                    if end_cuts
                        .as_ref()
                        .is_some_and(|cuts| !cuts.clears_drill(h, face, *x_mm, *y_mm, radius))
                    {
                        return Err(unsupported(format!(
                            "NC1 line {line}: the drill intersects or touches a mitred end."
                        )));
                    }
                    for other in &holes {
                        if face == other.face
                            && (x_mm - other.x).hypot(y_mm - other.q)
                                <= radius + other.diameter / 2.0 + EPS
                        {
                            return Err(unsupported(format!(
                                "NC1 line {line}: touching, overlapping or duplicate round holes are unsupported."
                            )));
                        }
                    }
                    if holes.len() >= MAX_HOLES {
                        return Err(unsupported(
                            "Import supports at most 64 separate round holes.",
                        ));
                    }
                    let thickness = if tube || matches!(face, Face::O | Face::U) {
                        t
                    } else {
                        tw
                    };
                    volume -= PI * radius * radius * thickness;
                    holes.push(Hole {
                        face,
                        x: *x_mm,
                        q: *y_mm,
                        diameter: *diameter_mm,
                    });
                }
            }
        }
        if volume <= 0.0 {
            return Err(unsupported("Machining consumes the member's stock volume."));
        }
        let curved = if tube {
            h.outside_radius_mm.unwrap_or(0.0) - t > 1e-8
        } else {
            r > 1e-8
        };
        let shape = match h.shape {
            Shape::M => "M",
            Shape::U => "U",
            Shape::L => "L",
            Shape::I => "I",
            Shape::B => return Err(unsupported("Expected a member section.")),
        };
        let recipe = format!("{shape}_{}", if curved { "curved" } else { "sharp" });
        Ok(Self {
            source,
            holes,
            volume,
            stock: Stock::Member(recipe),
            end_cuts,
        })
    }

    fn recipe(&self, prefix: &str) -> Result<Vec<Value>, PluginError> {
        let recipe = match &self.stock {
            Stock::Member(recipe) => recipe,
            Stock::Plate(plate) => {
                return plate.recipe(prefix, self.source.header.web_thickness_mm);
            }
        };
        let templates: Value = serde_json::from_str(include_str!("member-recipes.json"))
            .map_err(|e| invalid("recipe", e))?;
        let template = templates
            .get(recipe)
            .ok_or_else(|| unsupported("Missing section recipe."))?;
        let mut steps: Vec<Value> =
            serde_json::from_str(&template.to_string().replace("NC1_TEMPLATE_", prefix))
                .map_err(|e| invalid("recipe", e))?;
        let h = &self.source.header;
        for step in &mut steps {
            if step["command"] == "parameters.change" {
                let name = step["params"]["name"].as_str().unwrap_or("").to_owned();
                let field = name.strip_prefix(prefix).unwrap_or("");
                let n = match field {
                    "Length" => Some(h.length_mm),
                    "Width" => Some(h.width_mm),
                    "Depth" => Some(h.height_mm),
                    "Thickness" => Some(h.flange_thickness_mm),
                    "WebThickness" => Some(h.web_thickness_mm),
                    "OutsideRadius" => Some(h.outside_radius_mm.unwrap_or(0.0)),
                    "RootRadius" => Some(if h.shape == Shape::M {
                        0.0
                    } else {
                        h.radius_mm
                    }),
                    _ => None,
                };
                if let Some(value) = n {
                    step["params"]["expression"] = json!(format!("{value} mm"));
                }
                if field == "Profile" {
                    step["params"]["expression"] = json!(h.profile);
                }
                if field == "Family" {
                    step["params"]["expression"] = json!(family(h));
                }
            }
        }
        if let Some(cuts) = &self.end_cuts {
            steps.extend(cuts.recipe(prefix));
        }
        Ok(steps)
    }
}

fn family(h: &Header) -> &'static str {
    match h.shape {
        Shape::M => {
            if (h.width_mm - h.height_mm).abs() < 0.001 {
                "SHS"
            } else {
                "RHS"
            }
        }
        Shape::U => "PFC",
        Shape::B => "PLATE",
        Shape::I => {
            let profile = h.profile.to_ascii_uppercase();
            let family = profile.trim_start_matches(|c: char| c.is_ascii_digit() || c == ' ');
            if family.starts_with("UB") {
                "UB"
            } else if family.starts_with("UC") {
                "UC"
            } else {
                "I"
            }
        }
        Shape::L => {
            if (h.width_mm - h.height_mm).abs() < 0.001 {
                "EA"
            } else {
                "UA"
            }
        }
    }
}

fn retain_source(prefix: &str, source: &Inspection) -> Result<(), PluginError> {
    let data = serde_json::to_string(source).map_err(|e| invalid("file", e))?;
    if data.len() <= 4096 {
        run(
            "parameters.change",
            json!({"name":format!("{prefix}Source"),"unit":"text","expression":data}),
        )?;
        return Ok(());
    }
    // SolidCraft limits each expression to 4096 bytes. Each quoted chunk
    // stays below that limit even if apostrophes double in the expression.
    let mut remaining = data.as_str();
    let mut index = 1;
    while !remaining.is_empty() {
        let (chunk, rest) = remaining.split_at(remaining.floor_char_boundary(2047));
        let suffix = if index == 1 {
            String::new()
        } else {
            index.to_string()
        };
        run(
            "parameters.change",
            json!({"name":format!("{prefix}Source{suffix}"),"unit":"text",
            "expression":format!("'{}'",chunk.replace('\'', "''")),
            "comment":format!("NC1 source JSON, chunk {index}. Join Source, Source2 and later chunks in order.")}),
        )?;
        remaining = rest;
        index += 1;
    }
    Ok(())
}

pub(super) fn import(params: &str) -> Result<String, PluginError> {
    let input: Input = serde_json::from_str(params).map_err(|e| invalid("params", e))?;
    if !input.file.to_ascii_lowercase().ends_with(".nc1") {
        return Err(invalid(
            "file",
            "Enter an NC1 filename relative to the drawings folder.",
        ));
    }
    control::progress(0.0, "Checking NC1 records and part geometry");
    let bytes = if let Some(selected) = input.selected_file {
        if selected.name != input.file
            || selected.name.contains(['/', '\\'])
            || selected.text.len() > 128 * 1024
        {
            return Err(invalid(
                "file",
                "This form is bound to the file chosen with Browse NC1. Browse again to choose another file (128 KiB maximum).",
            ));
        }
        selected.text.into_bytes()
    } else {
        files::read_file("drawings", &input.file)?
    };
    let plan = Plan::read(&bytes, input.skip_si, input.skip_layout_marking)?;
    let h = &plan.source.header;
    let state = run(
        "document.inspect",
        json!({"bodies":"names", "timeline":"summary"}),
    )?;
    if !state["active_sketch"].is_null() {
        return Err(invalid(
            "design",
            "Finish the active sketch before importing an NC1 part.",
        ));
    }
    if state["timeline"]
        .as_array()
        .is_some_and(|rows| rows.iter().any(|r| r["rolled_back"] == true))
    {
        return Err(invalid(
            "design",
            "Move the timeline marker to the end before importing an NC1 part.",
        ));
    }
    let components = run("component.list", json!({"compact":true}))?;
    let active = components["active"]
        .as_u64()
        .ok_or_else(|| invalid("design", "Missing active component."))?;
    let path = components["active_path"]
        .as_array()
        .ok_or_else(|| invalid("design", "Missing active placement path."))?;
    let existing = state.to_string() + &components.to_string();
    let prefix = (1..=10000)
        .map(|i| format!("NC1_{i}_"))
        .find(|p| !existing.contains(p))
        .ok_or_else(|| invalid("design", "No free member parameter prefix."))?;
    // Resolve the entire recipe before the first edit. The host runs this edit
    // entry as one undoable transaction and rolls it back on any error/trap.
    let steps = plan.recipe(&prefix)?;
    let name = format!(
        "{prefix}{}",
        if h.piece.is_empty() {
            &h.profile
        } else {
            &h.piece
        }
    );
    let created = run(
        "component.create",
        json!({"name":name,"parent":0,"activate":true}),
    )?;
    let component = created["component"]
        .as_u64()
        .ok_or_else(|| invalid("design", "Host did not create the member component."))?;
    let skipped_si = plan.source.skipped_si.len();
    let skipped_layout = plan.source.skipped_layout_marking.len();
    let mut properties = json!({"NC1 quantity":h.quantity.to_string(),"NC1 order":h.order,
        "NC1 drawing":h.drawing,"NC1 phase":h.phase,"NC1 coordinates":"Audited DSTV piece frame"});
    if skipped_si > 0 {
        properties["NC1 SI text marking"] = json!(format!(
            "{skipped_si} skipped on import; source retained in {prefix}Source"
        ));
    }
    if skipped_layout > 0 {
        properties["NC1 KO/PU layout marking"] = json!(format!(
            "{skipped_layout} blocks skipped on import; source retained in {prefix}Source"
        ));
    }
    run(
        "component.metadata.set",
        json!({"component":component,"part_number":h.piece,
        "description":format!("{} · {} mm · imported from {}",h.profile,h.length_mm,input.file),
        "material":h.material,"properties":properties}),
    )?;
    // Save source data before creating features. Export still verifies the solid.
    retain_source(&prefix, &plan.source)?;
    for step in steps {
        let command = step["command"]
            .as_str()
            .ok_or_else(|| unsupported("Invalid member recipe command."))?;
        run(command, step["params"].clone())?;
    }
    for (i, hole) in plan.holes.iter().enumerate() {
        let base = format!("{prefix}BO{}", i + 1);
        for (suffix, value) in [("X", hole.x), ("Q", hole.q), ("Diameter", hole.diameter)] {
            run(
                "parameters.change",
                json!({"name":format!("{base}_{suffix}"),"expression":format!("{value} mm")}),
            )?;
        }
    }
    let tube = h.shape == Shape::M;
    let beam = h.shape == Shape::I;
    let mut completed = 0;
    // Holes on one face share a sketch plane and cut depth. Each BO record
    // still owns its position and diameter, even when the holes repeat.
    for face in [Face::V, Face::H, Face::O, Face::U] {
        let holes: Vec<_> = plan
            .holes
            .iter()
            .enumerate()
            .filter(|(_, hole)| hole.face == face)
            .collect();
        if holes.is_empty() {
            continue;
        }
        control::progress(
            0.25 + 0.6 * completed as f32 / plan.holes.len() as f32,
            "Cutting round holes by face",
        );
        completed += holes.len();
        let (origin, x_dir, y_dir, direction) = if matches!(face, Face::V | Face::H) {
            let y = if tube {
                format!(
                    "{}{prefix}Width / 2",
                    if face == Face::V { "-" } else { "" }
                )
            } else if beam {
                format!("-{prefix}WebThickness / 2")
            } else {
                format!("-{prefix}Width / 2 + {prefix}WebThickness")
            };
            (
                json!([0, y, format!("-{prefix}Depth / 2")]),
                [1, 0, 0],
                [0, 0, 1],
                if (tube || beam) && face == Face::V {
                    "negative"
                } else {
                    "positive"
                },
            )
        } else {
            let z = format!(
                "{}{prefix}Depth / 2",
                if face == Face::O { "" } else { "-" }
            );
            (
                json!([0, format!("-{prefix}Width / 2"), z]),
                [1, 0, 0],
                [0, 1, 0],
                if face == Face::O {
                    "negative"
                } else {
                    "positive"
                },
            )
        };
        run(
            "sketch.create",
            json!({"name":format!("{prefix}Holes_{}",face_name(face)),"plane":{"origin":origin,"x_dir":x_dir,"y_dir":y_dir}}),
        )?;
        for (i, _) in holes {
            let base = format!("{prefix}BO{}", i + 1);
            let x = if tube || beam {
                format!("{base}_X")
            } else {
                format!("{prefix}Length - {base}_X")
            };
            let q = if (tube || beam) && matches!(face, Face::O | Face::U) {
                format!("{prefix}Width - {base}_Q")
            } else {
                format!("{base}_Q")
            };
            run(
                "sketch.circle.center",
                json!({"center":[x,q],"diameter":format!("{base}_Diameter")}),
            )?;
        }
        run("sketch.finish", json!({}))?;
        run(
            "solid.extrude",
            json!({"distance":format!("{prefix}{} + 0.01 mm", if tube || matches!(face,Face::O|Face::U) {"Thickness"} else {"WebThickness"}),"direction":direction,
            "operation":"cut","targets":[format!("{prefix}Steel")]}),
        )?;
    }
    let measure = run(
        "inspect.measure",
        json!({"bodies":[format!("{prefix}Steel")]}),
    )?;
    let bodies = measure["bodies"]
        .as_array()
        .ok_or_else(|| unsupported("Host did not measure the imported member."))?;
    let body = bodies
        .first()
        .filter(|_| bodies.len() == 1)
        .ok_or_else(|| unsupported("Import must produce exactly one member body."))?;
    let volume = body["volume_mm3"]
        .as_f64()
        .ok_or_else(|| unsupported("Imported member has no closed volume."))?;
    if body["closed"] != true || (volume - plan.volume).abs() > (plan.volume * 1e-4).max(0.01) {
        return Err(unsupported(format!(
            "Imported geometry volume check failed: expected {}, measured {volume} mm³.",
            plan.volume
        )));
    }
    let bounds = match &plan.stock {
        Stock::Plate(_) => [[0.0; 3], [h.length_mm, h.web_thickness_mm, h.height_mm]],
        Stock::Member(_) => [
            [0.0, -h.width_mm / 2.0, -h.height_mm / 2.0],
            [h.length_mm, h.width_mm / 2.0, h.height_mm / 2.0],
        ],
    };
    for (key, expected) in ["min", "max"].into_iter().zip(bounds) {
        for (index, value) in expected.iter().enumerate() {
            if !body["bbox"][key][index]
                .as_f64()
                .is_some_and(|n| (n - value).abs() <= 0.02)
            {
                return Err(unsupported(
                    "Imported member failed its stock bounds check.",
                ));
            }
        }
    }
    if let Some(cuts) = &plan.end_cuts {
        cuts.verify_faces(&run(
            "model.faces",
            json!({"body":format!("{prefix}Steel")}),
        )?)?;
    }
    let mut restore = json!({"component":active});
    if let Some(occurrence) = path.last() {
        restore["occurrence"] = occurrence.clone();
        restore["path"] = json!(path);
    }
    run("component.activate", restore)?;
    let (hole_count, cut_outs, dimension) = match &plan.stock {
        Stock::Plate(plate) => (plate.drills.len(), plate.loops.len() - 1, "Thickness"),
        Stock::Member(_) => (plan.holes.len(), 0, "Length"),
    };
    let mut message = format!(
        "Imported one editable NC1 part. Edit {prefix}{dimension} and any {prefix}BO parameters in SolidCraft."
    );
    if skipped_si > 0 {
        message.push_str(&format!(" Skipped {skipped_si} SI text marking record(s)."));
    }
    if skipped_layout > 0 {
        message.push_str(&format!(
            " Skipped {skipped_layout} KO/PU layout marking block(s)."
        ));
    }
    if let Some(cuts) = &plan.end_cuts {
        message.push_str(" Rebuilt the verified planar mitre cuts.");
        if cuts.flange_bevels > 0 {
            message.push_str(" The flange bevels are included in the end plane.");
        }
    }
    control::progress(1.0, &message);
    Ok(json!({"component":component,"name":name,"body":format!("{prefix}Steel"),"prefix":prefix,
        "profile":h.profile,"family":family(h),"length_mm":h.length_mm,"holes":hole_count,"cut_outs":cut_outs,
        "volume_mm3":volume,"source_quantity":h.quantity,"coordinate_system":"Audited DSTV piece frame",
        "skipped_si_count":skipped_si,"skipped_layout_marking_count":skipped_layout,
        "flange_bevels":plan.end_cuts.as_ref().map_or(0,|cuts| cuts.flange_bevels),"message":message}).to_string())
}

fn face_name(face: Face) -> &'static str {
    match face {
        Face::V => "v",
        Face::H => "h",
        Face::O => "o",
        Face::U => "u",
    }
}
