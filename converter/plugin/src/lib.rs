wit_bindgen::generate!({ path: "wit", world: "command-dialog-plugin" });

mod dialog;
mod member;
mod selection;

use craft::plugin::{
    commands, files,
    types::{FieldFailure, PluginError},
};
use exports::craft::plugin::entry::Guest;
use serde::Deserialize;
use serde_json::{Value, json};
use step_dstv_core::{
    Conversion, ExportOptions, Mode, RecognizedSection, VerificationOptions,
    assembly::StepAssembly,
    marking::ExportFeatures,
    plate::{DxfOptions, PlateConversion},
    plate_batch::DxfBatch,
};

struct Plugin;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Input {
    file: Option<String>,
    units: Option<String>,
    cutting_layers: Option<String>,
    thickness_mm: Option<f64>,
    part: Option<usize>,
    job_number: Option<String>,
    part_mark: Option<String>,
    grade: Option<String>,
    quantity: Option<u32>,
    orientation_confirmed: Option<bool>,
}

enum Drawing {
    Assembly(StepAssembly),
    Section(RecognizedSection),
    Plate(PlateConversion),
    Layout(DxfBatch),
}

fn has_angle_mitre(analysis: &Value) -> bool {
    matches!(analysis["family"].as_str(), Some("EA" | "UA")) && analysis["mitres"].is_object()
}

impl Drawing {
    fn read(step: bool, input: &Input) -> Result<Self, PluginError> {
        let file = input
            .file
            .as_deref()
            .ok_or_else(|| invalid("file", "Enter a filename from the drawings folder."))?;
        let ext = file.rsplit_once('.').map(|(_, e)| e.to_ascii_lowercase());
        let valid = if step {
            matches!(ext.as_deref(), Some("step" | "stp"))
        } else {
            ext.as_deref() == Some("dxf")
        };
        if !valid {
            return Err(invalid(
                "file",
                "Choose a file with the extension for this command.",
            ));
        }
        let bytes = files::read_file("drawings", file)?;
        let text = std::str::from_utf8(&bytes)
            .map_err(|_| invalid("file", "Expected UTF-8 text STEP or DXF."))?;
        if step {
            return Self::step(text).map_err(PluginError::Unsupported);
        }
        let layers = input
            .cutting_layers
            .as_deref()
            .ok_or_else(|| invalid("cutting_layers", "Enter the cutting layer name."))?;
        let cutting_layers = if layers.trim_start().starts_with('[') {
            serde_json::from_str(layers)
                .map_err(|_| invalid("cutting_layers", "Use a JSON list of exact layer names."))?
        } else {
            vec![layers.to_owned()]
        };
        let options = DxfOptions {
            units: input
                .units
                .clone()
                .ok_or_else(|| invalid("units", "Confirm mm or inch."))?,
            thickness_mm: input.thickness_mm.ok_or_else(|| {
                invalid("thickness_mm", "Enter the plate thickness in millimetres.")
            })?,
            cutting_layer: String::new(),
            cutting_layers,
        };
        let layout = DxfBatch::from_dxf(text, &options).map_err(PluginError::Unsupported)?;
        if layout.part_count() == 1 {
            return PlateConversion::from_dxf(text, &options)
                .map(Self::Plate)
                .map_err(PluginError::Unsupported);
        }
        Ok(Self::Layout(layout))
    }

    fn step(text: &str) -> Result<Self, String> {
        if let Some(assembly) = StepAssembly::if_multiple(text, VerificationOptions::default())? {
            return Ok(Self::Assembly(assembly));
        }
        Self::single_step(text)
    }

    fn single_step(text: &str) -> Result<Self, String> {
        let section = Conversion::recognized_step(text);
        match (section, PlateConversion::detected_step(text)) {
            (Ok(_), Ok(_)) => {
                Err("Ambiguous STEP geometry verifies as both a section and a plate.".into())
            }
            (Ok(section), Err(_)) => Ok(Self::Section(section)),
            (Err(_), Ok(p)) => Ok(Self::Plate(p)),
            (Err(e), Err(p)) => Err(format!("Section: {e}. Plate: {p}")),
        }
    }

    fn parts(&self) -> Result<Vec<Value>, String> {
        let records = match self {
            Self::Assembly(assembly) => assembly.parts(),
            Self::Layout(layout) => layout.analyses()?,
            _ => return Ok(vec![json!({"part": 1})]),
        };
        Ok(records
            .as_array()
            .ok_or("Invalid converter part list.")?
            .iter()
            .enumerate()
            .map(|(i, p)| {
                json!({
                    "part": i+1, "name": p["name"], "profile": p["analysis"]["suggested_profile"],
                    "drawing_bounds_mm": p["drawing_bounds_mm"], "error": p["error"]
                })
            })
            .collect())
    }

    fn analyze(&self, part: usize) -> Result<Value, String> {
        match self {
            Self::Assembly(step) => step.analyze_part(part),
            Self::Section(section) if part == 0 => {
                serde_json::to_value(section.analysis()).map_err(|e| e.to_string())
            }
            Self::Plate(plate) if part == 0 => plate.analyze(),
            Self::Layout(layout) => layout.part(part)?.analyze(),
            _ => Err("This drawing has one part.".into()),
        }
    }

    fn export(
        &self,
        part: usize,
        mut options: ExportOptions,
        analysis: &Value,
    ) -> Result<String, String> {
        // The desktop uses one rule for all inputs. Select the representation
        // from the verified geometry, never by retrying a failed export in a
        // more permissive format.
        if analysis["tube_end_profiles"].is_object() {
            options.mode = Mode::Procam;
            return match self {
                Self::Section(section) if part == 0 => section.export_tube_header_mitres(&options),
                Self::Assembly(step) => step.export_part_tube_header_mitres(part, &options),
                _ => Err("The profiled tube did not resolve to a verified steel member.".into()),
            };
        }
        if has_angle_mitre(analysis) {
            options.mode = Mode::Procam;
        }
        match self {
            Self::Assembly(step) => step.export_part(part, &options, &ExportFeatures::default()),
            Self::Section(section) if part == 0 => section.export(&options),
            Self::Plate(plate) if part == 0 => plate.export(&options),
            Self::Layout(layout) => layout.part(part)?.export(&options),
            _ => Err("This drawing has one part.".into()),
        }
    }
}

fn invalid(field: &str, message: impl ToString) -> PluginError {
    PluginError::InvalidInput(FieldFailure {
        field: field.into(),
        reason: message.to_string(),
    })
}

fn set_job_number(mut text: String, job_number: &str) -> Result<String, PluginError> {
    if job_number.is_empty() {
        return Ok(text);
    }
    let mut records = text.split_inclusive("\r\n");
    let first = records.next();
    let filename = records.next();
    let order = records.next();
    if first != Some("ST\r\n")
        || !filename.is_some_and(|line| line.starts_with("** "))
        || order != Some("  \r\n")
    {
        return Err(PluginError::Unsupported(
            "The generated NC1 lacks a blank order identification field.".into(),
        ));
    }
    let position = "ST\r\n".len() + filename.unwrap_or_default().len() + 2;
    text.insert_str(position, job_number);
    Ok(text)
}

impl Guest for Plugin {
    fn execute(entry: String, params: String) -> Result<String, PluginError> {
        if matches!(
            entry.as_str(),
            "nc1" | "export-selection" | "export-step" | "export-dxf"
        ) {
            let status = commands::run("plugin.preview", "{}")?;
            let status: Value = serde_json::from_str(&status).map_err(|e| invalid("preview", e))?;
            match status["preview"].as_bool() {
                Some(true) => return Ok(json!({"preview": true}).to_string()),
                Some(false) => {}
                None => {
                    return Err(invalid(
                        "preview",
                        "SolidCraft did not confirm the run mode.",
                    ));
                }
            }
        }
        let (entry, params) = if entry == "nc1" {
            let mut values: serde_json::Map<String, Value> =
                serde_json::from_str(&params).map_err(|e| invalid("params", e))?;
            let action = values
                .remove("action")
                .and_then(|v| v.as_str().map(str::to_owned))
                .ok_or_else(|| invalid("action", "Choose an NC1 task from the list."))?;
            if ![
                "import-nc1",
                "review-selection",
                "export-selection",
                "review-step",
                "export-step",
                "review-dxf",
                "export-dxf",
            ]
            .contains(&action.as_str())
            {
                return Err(invalid("action", "Choose an NC1 task from the list."));
            }
            // The host hides and removes fields not used by this task before
            // dispatch, using the same declarative rules as the desktop form.
            if action.starts_with("review-") {
                // Read results belong in the host's read form. The task panel
                // is an edit entry (imports/exports), whose result would close.
                craft::plugin::forms::open(&action, &Value::Object(values).to_string())?;
                return Ok(json!({"message":"Review form opened."}).to_string());
            }
            (action, Value::Object(values).to_string())
        } else {
            (entry, params)
        };
        if entry == "import-nc1" {
            return member::import(&params);
        }
        let (step, export, live) = match entry.as_str() {
            "review-selection" => (true, false, true),
            "export-selection" => (true, true, true),
            "review-step" => (true, false, false),
            "export-step" => (true, true, false),
            "review-dxf" => (false, false, false),
            "export-dxf" => (false, true, false),
            _ => return Err(invalid("entry", "Unknown converter command.")),
        };
        let input: Input = serde_json::from_str(&params).map_err(|e| invalid("params", e))?;
        let job_number = input.job_number.as_deref().unwrap_or("");
        if job_number.len() > 70 || !job_number.bytes().all(|byte| (32..=126).contains(&byte)) {
            return Err(invalid(
                "job_number",
                "Job number must be at most 70 printable ASCII characters.",
            ));
        }
        if export && !input.orientation_confirmed.unwrap_or(false) {
            return Err(invalid(
                "orientation_confirmed",
                "Confirm the part, origin and face directions before exporting.",
            ));
        }
        let selected_body;
        let drawing = if live {
            let (body, geometry) = selection::snapshot()?;
            selected_body = Some(body);
            Drawing::single_step(&geometry).map_err(PluginError::Unsupported)?
        } else {
            selected_body = None;
            Drawing::read(step, &input)?
        };
        let parts = drawing.parts().map_err(PluginError::Unsupported)?;
        let selected = if live { 0 } else { input.part.unwrap_or(0) };
        if parts.len() > 1 && selected == 0 {
            if export {
                return Err(invalid(
                    "part",
                    "Review the drawing and choose a part number to export.",
                ));
            }
            return Ok(json!({"parts": parts}).to_string());
        }
        let index = selected.saturating_sub(1);
        let analysis = drawing.analyze(index).map_err(PluginError::Unsupported)?;
        let profile = analysis["suggested_profile"]
            .as_str()
            .ok_or_else(|| invalid("profile", "No verified designation."))?;
        let mut result = json!({"part": index + 1, "part_count": parts.len(), "profile": profile, "length_mm": analysis["length_mm"],
            "orientation": analysis["orientation"], "source_frame": analysis["source_frame"], "piece_frame": analysis["coordinate_system"],
            "drawing_bounds_mm": parts[index]["drawing_bounds_mm"], "working_faces": analysis["working_faces"], "holes": analysis["holes"]});
        if let Some(body) = selected_body {
            result["selected_body"] = json!(body);
        }
        if has_angle_mitre(&analysis) {
            result["mitres"] = analysis["mitres"].clone();
        }
        if export {
            let options = ExportOptions {
                part_mark: input
                    .part_mark
                    .ok_or_else(|| invalid("part_mark", "Enter the NC1 part mark."))?,
                grade: input
                    .grade
                    .ok_or_else(|| invalid("grade", "Enter the material grade."))?,
                quantity: input
                    .quantity
                    .ok_or_else(|| invalid("quantity", "Enter the quantity."))?,
                profile: profile.into(),
                mode: Mode::Strict,
                orientation_confirmed: input.orientation_confirmed.unwrap_or(false),
            };
            let name = format!("{}.nc1", options.part_mark);
            let text = drawing
                .export(index, options, &analysis)
                .map_err(PluginError::Unsupported)?;
            let text = set_job_number(text, job_number.trim())?;
            files::write_file("nc1", &name, text.as_bytes())?;
            result["output"] = json!(name);
        }
        Ok(result.to_string())
    }
}

export!(Plugin);
