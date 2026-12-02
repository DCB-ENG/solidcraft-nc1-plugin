use crate::{
    craft::plugin::{commands, files, types::PluginError},
    invalid,
};
use serde_json::{Value, json};

const WORK: &str = "step-cache";

pub(super) fn body_for_dialog() -> Result<String, PluginError> {
    let design = run(
        "document.inspect",
        json!({"bodies": false, "measure": false, "timeline": false, "sketch_counts": false}),
    )?;
    selected_body(&design["selection"])
}

pub(super) fn snapshot() -> Result<(String, String), PluginError> {
    let body = selected_body(&run("selection.get", json!({"detail": true}))?["items"])?;
    let folder = working_folder()?;
    let design = run("document.revision", json!({}))?;
    let id = design["document_id"]
        .as_str()
        .filter(|id| {
            !id.is_empty()
                && id.len() <= 128
                && id.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'-')
        })
        .ok_or_else(|| invalid("selection", "The host did not identify the active design."))?;
    let revision = design["revision"].as_u64().ok_or_else(|| {
        invalid(
            "selection",
            "The host did not report the active design revision.",
        )
    })?;

    // The host serializes runs on an open design. Separate sessions have distinct IDs.
    // Use a fresh filename each time and never export over an existing drawing.
    let name = available_snapshot_name(id, revision)?;
    let path = format!("{}/{name}", folder.trim_end_matches(['/', '\\']));
    let exported = run("file.export_step", json!({"path": path, "bodies": [body]}))?;
    let bytes = files::read_file(WORK, &name)?;
    if exported["format"] != "Step"
        || exported["bytes"].as_u64() != Some(bytes.len() as u64)
        || exported["skipped"]
            .as_array()
            .is_some_and(|items| !items.is_empty())
    {
        return Err(invalid(
            "selection",
            "SolidCraft did not export the complete selected body.",
        ));
    }
    let text = String::from_utf8(bytes)
        .map_err(|_| invalid("selection", "SolidCraft did not return a text STEP solid."))?;
    Ok((body, text))
}

fn selected_body(items: &Value) -> Result<String, PluginError> {
    let Some([item]) = items.as_array().map(Vec::as_slice) else {
        return Err(invalid(
            "selection",
            "Select one body, a face on it, or a component with one body.",
        ));
    };
    let name = match item["type"].as_str() {
        Some("body") => item["name"].as_str(),
        Some("face" | "edge" | "vertex") => item["body"].as_str(),
        Some("occurrence") => return occurrence_body(item),
        _ => None,
    };
    name.filter(|name| !name.is_empty())
        .map(str::to_owned)
        .ok_or_else(|| invalid("selection", "Select one solid body or a face on it."))
}

fn occurrence_body(item: &Value) -> Result<String, PluginError> {
    let single_body = || {
        invalid(
            "selection",
            "This component does not resolve to one body. Select the body inside it.",
        )
    };
    let Some([body]) = item["bodies"].as_array().map(Vec::as_slice) else {
        return Err(single_body());
    };
    let id = item["component"]["id"].as_u64().ok_or_else(single_body)?;
    let components = run("component.list", json!({"compact": true}))?;
    let component = components["components"]
        .as_array()
        .and_then(|components| components.iter().find(|component| component["id"] == id))
        .ok_or_else(single_body)?;
    if !component["children"].as_array().is_some_and(Vec::is_empty) {
        return Err(single_body());
    }
    body.as_str()
        .filter(|name| !name.is_empty())
        .map(str::to_owned)
        .ok_or_else(single_body)
}

fn working_folder() -> Result<String, PluginError> {
    let grants = run("plugin.grants", json!({}))?;
    let folder = grants["grants"]
        .as_array()
        .and_then(|grants| grants.iter().find(|grant| grant["id"] == "solidcraft-dstv"))
        .and_then(|grant| grant["folders"].as_array())
        .and_then(|folders| {
            folders.iter().find(|folder| {
                folder["name"] == WORK && folder["read"] == true && folder["write"] == true
            })
        })
        .and_then(|folder| folder["folder"].as_str());
    folder
        .filter(|path| !path.is_empty())
        .map(str::to_owned)
        .ok_or_else(|| {
            invalid(
                "step-cache",
                "Approve a read/write STEP snapshot folder when installing the plugin.",
            )
        })
}

fn available_snapshot_name(id: &str, revision: u64) -> Result<String, PluginError> {
    for index in 1..=1000 {
        let name = format!("steel-nc1-{id}-{revision}-{index}.step");
        match files::read_file(WORK, &name) {
            Err(PluginError::InvalidInput(error))
                if error.field == "path" && error.reason == "no such file" =>
            {
                return Ok(name);
            }
            Err(error) => return Err(error),
            Ok(_) => continue,
        }
    }
    Err(invalid(
        WORK,
        "Clear old STEP snapshots from the working folder and try again.",
    ))
}

fn run(command: &str, params: Value) -> Result<Value, PluginError> {
    let reply = commands::run(command, &params.to_string())?;
    serde_json::from_str(&reply).map_err(|error| invalid(command, error))
}
