//! A Loft or Surface Loft with an end angle that solidcore saved from format 101 (0.72.0) on keeps
//! that release's rule for the angle, and is saved with `angle_by_normals`: on an end of arcs,
//! ellipses or other weighted curves, a control point off the curve turns by the control vector of
//! the normal and not by the unit normal. scx builds it since join 1329 (`LeaveRule::ControlNormals`,
//! PF13599). Without the field, and without `angle_along_end`, a loft holds the angle by the older
//! rule, as 0.71.0 and before, and every build on scx before `loft-angle-along-end`, made it.
//!
//! This step tells them apart: the last save decides, as solidcore builds every loft by its rule of the
//! day. It marks a loft that asks an end angle and has no `angle_along_end`, in a design of format 101
//! or above last saved on solidcore. Without an angle the rules make the same loft, so such a loft gets
//! nothing. The last release warns about the newer format number, opens the design, builds the loft by
//! this same rule and keeps the field it cannot read.
use crate::design_text::DesignText;
use serde_json::Value;

/// The first format whose designs solidcore built by this rule (0.72.0).
const FIRST: u32 = 101;

/// Only a loft with an end angle is changed, and that says `leave`.
pub const TEXT_WORDS: &[&str] = &["leave"];

pub fn text_step(text: &str, _applied: Option<&[String]>) -> crate::Result<Option<String>> {
    if crate::former_names::saved_format() < FIRST || crate::former_names::saved_on_scx(text) {
        return Ok(None);
    }
    let Some(mut design) = DesignText::read(text) else { return Ok(None) };
    let lofts: Vec<usize> =
        design.features.iter().enumerate().filter(|(_, part)| part.contains("leave") || part.contains("\\u")).map(|(i, _)| i).collect();
    for index in lofts {
        design.edit(index, |feature| {
            if asks_an_angle(feature)
                && let Value::Object(feature) = feature
            {
                feature.entry("angle_by_normals").or_insert(Value::Bool(true));
            }
        })?;
    }
    if design.changed { design.text("").map(Some) } else { Ok(None) }
}

/// Whether `feature` is a loft with an angle at an end that it doesn't hold all along the end.
fn asks_an_angle(feature: &Value) -> bool {
    matches!(feature.get("type").and_then(Value::as_str), Some("loft" | "surface_loft"))
        && feature.get("angle_along_end") != Some(&Value::Bool(true))
        && feature
            .get("leave")
            .and_then(Value::as_array)
            .is_some_and(|ends| ends.iter().any(|end| end.get("angle").and_then(Value::as_f64).is_some_and(|angle| angle != 0.0)))
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    /// Which lofts of a design get the mark, by the format and the kernel it was last saved with: one
    /// with an end angle and no mark of its own, from format 101 on, on solidcore. A save on scx keeps
    /// what was told, and marks no loft that had none.
    #[test]
    fn a_loft_solidcore_saved_with_an_end_angle_is_told_by_its_format() {
        let loft = |id: u64, change: Value| {
            let mut f = json!({"id": id, "name": format!("Loft{id}"), "suppressed": false, "type": "loft", "operation": "new_body",
                "sections": [{"sketch": 1, "profiles": {"type": "all"}}, {"sketch": 2, "profiles": {"type": "all"}}]});
            f.as_object_mut().unwrap().extend(change.as_object().unwrap().clone());
            f
        };
        let angle = json!([null, {"angle": 30.0, "strength": 1.0}]);
        let sheet = json!({"id": 15, "name": "Sheet", "suppressed": false, "type": "surface_loft", "leave": angle,
            "sections": [{"sketch": 1, "curves": ["s1"]}, {"sketch": 2, "curves": ["s1"]}]});
        let features = json!([
            loft(11, json!({"leave": angle})),
            loft(12, json!({})),
            loft(13, json!({"leave": [{"angle": 0.0, "strength": 2.0}, null]})),
            loft(14, json!({"leave": angle, "angle_along_end": true})),
            sheet
        ]);
        let marks = |d: &crate::Document| -> Vec<bool> {
            d.features
                .iter()
                .filter_map(|f| match f.kind {
                    crate::FeatureKind::Loft { angle_by_normals, .. } | crate::FeatureKind::SurfaceLoft { angle_by_normals, .. } => {
                        Some(angle_by_normals)
                    }
                    _ => None,
                })
                .collect()
        };
        let (told, none) = ([true, false, false, false, true], [false; 5]);
        for (format, kernel, want) in
            [(101, None, told), (100, None, none), (107, None, told), (107, Some("solidcore"), told), (107, Some("scx"), none)]
        {
            let mut file: Value = serde_json::from_str(&crate::Document::new("A").to_json()).unwrap();
            file["features"] = features.clone();
            file["format"] = json!(format!("solidcraft/{format}"));
            let fields = file.as_object_mut().unwrap();
            fields.remove("format_pending");
            fields.remove("kernel");
            if let Some(kernel) = kernel {
                file["kernel"] = json!({"route": {"*": kernel}});
            }
            let mut opened = crate::format::read(&file.to_string()).unwrap();
            assert_eq!(marks(&opened), want, "format {format}, {kernel:?}");
            opened.kernel = serde_json::from_value(json!({"route": {"*": "scx"}})).unwrap();
            assert_eq!(marks(&crate::format::read(&opened.to_json()).unwrap()), want, "format {format}, {kernel:?}, saved again");
        }
    }
}
