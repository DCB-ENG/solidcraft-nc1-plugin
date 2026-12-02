use crate::exports::craft::plugin::dialog_provider::Guest;
use crate::{Plugin, craft::plugin::types::PluginError, invalid, selection};
use serde_json::{Value, json};

fn filename_character(c: char) -> bool {
    c.is_ascii_alphanumeric() || matches!(c, '-' | '_')
}

fn filename_suggestion(name: &str) -> Option<String> {
    let mut mark = String::new();
    for c in name.chars() {
        if filename_character(c) {
            mark.push(c);
        } else if !mark.is_empty() && !mark.ends_with('_') {
            mark.push('_');
        }
        if mark.len() > 80 {
            return None;
        }
    }
    let mark = mark.trim_end_matches('_');
    if !mark.chars().any(|c| c.is_ascii_alphanumeric()) {
        return None;
    }
    let upper = mark.to_ascii_uppercase();
    let device = matches!(upper.as_str(), "CON" | "PRN" | "AUX" | "NUL")
        || ["COM", "LPT"].iter().any(|prefix| {
            upper.strip_prefix(prefix).is_some_and(|suffix| {
                suffix.len() == 1 && matches!(suffix.as_bytes()[0], b'1'..=b'9')
            })
        });
    if device {
        return Some(format!("PART_{mark}"));
    }
    Some(mark.to_owned())
}

impl Guest for Plugin {
    fn update_fields(entry: String, values: String) -> Result<String, PluginError> {
        let values: Value = serde_json::from_str(&values).map_err(|e| invalid("params", e))?;
        if entry != "export-selection"
            && (entry != "nc1" || values["action"].as_str() != Some("export-selection"))
        {
            return Ok("{}".into());
        }

        // The host applies defaults only to unedited fields. The read-only hook
        // never exports geometry or depends on access to a STEP cache folder.
        let mut field = json!({});
        if let Some(mark) = selection::body_for_dialog()
            .ok()
            .and_then(|name| filename_suggestion(&name))
        {
            field["default"] = json!(mark);
        }
        if let Some(mark) = values["part_mark"].as_str()
            && !mark.is_empty()
            && !mark.chars().all(filename_character)
        {
            field["hint"] = json!(filename_suggestion(mark).map_or_else(
                || "Use letters, numbers, underscores or hyphens.".to_owned(),
                |suggestion| format!(
                    "Use letters, numbers, underscores or hyphens. Try {suggestion}."
                ),
            ));
        }
        Ok(json!({"part_mark":field}).to_string())
    }
}
