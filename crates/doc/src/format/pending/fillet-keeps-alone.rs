//! A Fillet with `overflow: keep_edges` saves `keeps_alone: true` where it is from before a round of
//! several edges could keep the far edge of a face it is wider than (scx PF7336, behaviour decision
//! 214): it keeps such an edge only where the blend is of one edge, as it was built. This step sets it on
//! every such fillet of an older design, so none changes shape. A new fillet, and one whose
//! `overflow` someone sets, saves nothing and keeps the edge whatever else is picked. The last release
//! warns about the newer format number, opens what it can read and keeps the rest: it ignores
//! `keeps_alone` and builds every fillet by the older rule.
//!
//! A design of the formats 109 and 110 (0.79.0's and 0.80.0's) without a list may have been saved again by
//! our round 60, which kept the release's number: its kernel stamp names scx. That build made every fillet
//! by the newer rule and nothing tells its own from the release's, so none is marked: each keeps the shape
//! that was last shown and saved.
use crate::design_text::DesignText;
use serde_json::Value;

pub const TEXT_WORDS: &[&str] = &["keep_edges"];

pub fn text_step(text: &str, _applied: Option<&[String]>) -> crate::Result<Option<String>> {
    if saved_by_round_60(text) {
        return Ok(None);
    }
    let Some(mut design) = DesignText::read(text) else { return Ok(None) };
    let fillets: Vec<usize> =
        design.features.iter().enumerate().filter(|(_, part)| part.contains("keep_edges") || part.contains("\\u")).map(|(i, _)| i).collect();
    for index in fillets {
        design.edit(index, |feature| {
            if let Value::Object(feature) = feature
                && feature.get("type").and_then(Value::as_str) == Some("fillet")
                && feature.get("overflow").and_then(Value::as_str) == Some("keep_edges")
            {
                feature.insert("keeps_alone".into(), Value::Bool(true));
            }
        })?;
    }
    if design.changed { design.text("").map(Some) } else { Ok(None) }
}

/// Whether a build on scx saved the design under the number of a release it didn't know.
fn saved_by_round_60(text: &str) -> bool {
    #[derive(serde::Deserialize)]
    struct Says {
        format: Option<String>,
    }
    let says = serde_json::from_str::<Says>(text).ok().and_then(|says| crate::format::DESIGN.version_of(&says.format?));
    matches!(says, Some(109 | 110)) && crate::former_names::saved_on_scx(text)
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    fn stepped(v: &Value) -> Value {
        super::text_step(&v.to_string(), None).unwrap().map_or_else(|| v.clone(), |text| serde_json::from_str(&text).unwrap())
    }

    #[test]
    fn only_older_fillets_that_keep_edges_are_marked() {
        let v = json!({"features": [
            {"type": "fillet", "edges": [[1, 0, 0]], "radius": "2", "overflow": "keep_edges"},
            {"type": "fillet", "edges": [[1, 0, 0]], "radius": "2", "overflow": "roll_past"},
            {"type": "fillet", "edges": [[1, 0, 0]], "radius": "2"},
            {"type": "chamfer", "edges": [[1, 0, 0]], "distance": "1", "overflow": "keep_edges"},
            {"type": "surface_fair", "keep_edges": true}
        ]});
        let v = stepped(&v);
        let marked: Vec<_> = v["features"].as_array().unwrap().iter().map(|f| f.get("keeps_alone").cloned()).collect();
        assert_eq!(marked, [Some(json!(true)), None, None, None, None]);
        assert_eq!(stepped(&v), v);
        assert_eq!(stepped(&json!({"name": "Untitled"})), json!({"name": "Untitled"}));
    }

    /// Round 60 saved a release's file under the release's number: its fillets stay as it built them. A
    /// release's own file is marked, and so is one of an earlier build on scx.
    #[test]
    fn a_releases_file_saved_again_by_round_60_keeps_its_fillets() {
        let of = |format: u32, kernel: &str| {
            let v = json!({"format": format!("solidcraft/{format}"), "kernel": {"route": {"*": kernel}}, "features": [
                {"type": "fillet", "edges": [[1, 0, 0]], "radius": "2", "overflow": "keep_edges"}]});
            stepped(&v)["features"][0].get("keeps_alone").is_some()
        };
        for (format, kernel, marked) in
            [(110, "scx", false), (109, "scx", false), (110, "solidcore", true), (109, "solidcore", true), (107, "scx", true)]
        {
            assert_eq!(of(format, kernel), marked, "{format} {kernel}");
        }
    }
}
