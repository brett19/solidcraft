//! A Loft or Surface Loft saves `skin_rules`: the rules its walls curve by between its sections
//! (scx D213, behaviour decision 299), each named by itself and left out where it is off. A loft
//! made from now on has solidcore's two (`curve_spacing`, `cubic_ends`) and `whole_curves`, which reads a
//! side drawn in parts as the whole one (behaviour decision 307), and `own_walls`, which leaves a loft whose
//! rails lie on its own walls as it is without them (behaviour decision 309). An older design has none,
//! and each kernel built its lofts its own way, so a loft without them keeps the shape it had: in a
//! design last saved on solidcore it gets those solidcore made it by as the design opens
//! (`curve_spacing` with the mark `measured_spacing`, `weighted_spacing` without it, and
//! `cubic_ends`), and in one last saved by a build on scx it gets none, whatever `measured_spacing`
//! says there: those builds wrote that mark and spaced by the control points all the same. The last
//! release warns about the newer format number, opens what it can read and keeps the rest: it does
//! not know `skin_rules` and builds the loft by `measured_spacing`.
use crate::design_text::DesignText;
use serde_json::{Value, json};

/// Every loft says it is one, a surface loft too.
pub const TEXT_WORDS: &[&str] = &["loft", "surface_loft"];

pub fn text_step(text: &str, _applied: Option<&[String]>) -> crate::Result<Option<String>> {
    if crate::former_names::saved_on_scx(text) {
        return Ok(None);
    }
    let Some(mut design) = DesignText::read(text) else { return Ok(None) };
    let lofts: Vec<usize> =
        design.features.iter().enumerate().filter(|(_, part)| part.contains("loft") || part.contains("\\u")).map(|(i, _)| i).collect();
    for index in lofts {
        design.edit(index, |feature| {
            if let Value::Object(feature) = feature
                && matches!(feature.get("type").and_then(Value::as_str), Some("loft" | "surface_loft"))
            {
                let measured = feature.get("measured_spacing").and_then(Value::as_bool).unwrap_or(false);
                let spacing = if measured { "curve_spacing" } else { "weighted_spacing" };
                feature.entry("skin_rules").or_insert(json!({spacing: true, "cubic_ends": true}));
            }
        })?;
    }
    if design.changed { design.text("").map(Some) } else { Ok(None) }
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};
    use solidcraft_kernel::LoftSkinRules;

    /// The rules of each loft of a design saved without them, on scx or on solidcore, with and
    /// without `measured_spacing`, and of one that names its own. A save keeps them, and it opens
    /// again the same.
    #[test]
    fn a_loft_saved_before_the_rules_keeps_those_its_kernel_made_it_by() {
        let loft = |id: u64, measured: bool, says: Option<Value>| {
            let mut f = json!({"id": id, "name": format!("Loft{id}"), "suppressed": false, "type": "loft",
                "sections": [{"sketch": 1, "profiles": {"type": "all"}}, {"sketch": 2, "profiles": {"type": "all"}}], "operation": "new_body", "targets": [], "param_names": []});
            if measured {
                f["measured_spacing"] = json!(true);
            }
            if let Some(says) = says {
                f["skin_rules"] = says;
            }
            f
        };
        let rules = |d: &crate::Document| -> Vec<LoftSkinRules> {
            d.features.iter().filter_map(|f| if let crate::FeatureKind::Loft { skin_rules, .. } = f.kind { Some(skin_rules) } else { None }).collect()
        };
        let cubic = LoftSkinRules { cubic_ends: true, ..LoftSkinRules::default() };
        let by_solidcore = [LoftSkinRules { curve_spacing: true, ..cubic }, LoftSkinRules { weighted_spacing: true, ..cubic }];
        for (kernel, want) in [
            (Some(json!({"route": {"*": "scx"}})), [LoftSkinRules::default(); 2]),
            (Some(json!({"route": {"*": "solidcore"}})), by_solidcore),
            (None, by_solidcore),
        ] {
            let mut file: Value = serde_json::from_str(&crate::Document::new("A").to_json()).unwrap();
            file["features"] = json!([loft(1, true, None), loft(2, false, None), loft(3, true, Some(json!({"cubic_ends": true})))]);
            let pending: Vec<String> = crate::format::pending_names().into_iter().filter(|n| n != "loft-skin-rules").collect();
            file["format_pending"] = json!(pending);
            file.as_object_mut().unwrap().remove("kernel");
            if let Some(kernel) = &kernel {
                file["kernel"] = kernel.clone();
            }
            let opened = crate::format::read(&file.to_string()).unwrap();
            assert_eq!(rules(&opened), [want[0], want[1], cubic], "{kernel:?}");
            assert_eq!(rules(&crate::format::read(&opened.to_json()).unwrap()), [want[0], want[1], cubic], "{kernel:?}, saved again");
        }
    }
}
