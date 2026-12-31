//! An offset curve's saved side (`"side": {"side": "left", "at": […]}` of a `face_offset` link) is told by
//! the face's front, as solidcore tells it (behaviour decision 297). The builds on scx before this change
//! told it by the normal of the face's surface, which on a hole's wall is the other way round. Each side in
//! a design last saved by one of them (its kernel stamp names scx) gets `by_surface: true` here as it opens:
//! on such a face the point it was picked by (`at`) then says the side, until the offset curve is edited,
//! which saves it anew. On every other face, and in a design last saved on solidcore, the side stands as it
//! is. The last release warns about the newer format number, opens what it can read and keeps the rest: it
//! ignores `by_surface` and reads the side by the face's front.
use crate::design_text::DesignText;
use serde_json::Value;

/// Every such link says it is one.
pub const TEXT_WORDS: &[&str] = &["face_offset"];

pub fn text_step(text: &str, _applied: Option<&[String]>) -> crate::Result<Option<String>> {
    if !crate::former_names::saved_on_scx(text) {
        return Ok(None);
    }
    let Some(mut design) = DesignText::read(text) else { return Ok(None) };
    let sketches: Vec<usize> =
        design.features.iter().enumerate().filter(|(_, part)| part.contains("face_offset") || part.contains("\\u")).map(|(i, _)| i).collect();
    for index in sketches {
        design.edit(index, |feature| {
            let links = feature.get_mut("sketch").and_then(|s| s.get_mut("links")).and_then(Value::as_array_mut);
            for source in links.into_iter().flatten().filter_map(|link| link.get_mut("source")) {
                if source.get("type").and_then(Value::as_str) == Some("face_offset")
                    && let Some(side) = source.get_mut("side").and_then(Value::as_object_mut)
                {
                    side.entry("by_surface").or_insert(Value::Bool(true));
                }
            }
        })?;
    }
    if design.changed { design.text("").map(Some) } else { Ok(None) }
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    /// The mark on the side of each offset curve of a design saved without it, on scx or on solidcore, and
    /// of one that has no side. A save keeps it, and the scx stamp that save gets marks no other.
    #[test]
    fn a_side_saved_on_scx_before_the_mark_gets_it() {
        for (kernel, want) in [(Some(json!({"route": {"*": "scx"}})), true), (Some(json!({"route": {"*": "solidcore"}})), false), (None, false)] {
            let mut sketch = solidcraft_sketch::Sketch::new();
            for (n, side) in [(1, Some(json!({"side": "left", "at": [1, 0, 0]}))), (2, None)] {
                let mut source = json!({"type": "face_offset", "body": "B", "at": [1, 0, 0], "distance": 4,
                    "from": {"type": "sketch_curve", "sketch": 1, "curve": "l1"}});
                if let Some(side) = side {
                    source["side"] = side;
                }
                let link = json!({"id": format!("k{n}"), "kind": "project", "source": source});
                sketch.links.push(serde_json::from_value(link).unwrap());
            }
            let mut design = crate::Document::new("A");
            design.add_feature(crate::FeatureKind::Sketch { plane: crate::PlaneRef::Origin { name: "XY".into() }, sketch }, None).unwrap();
            let mut file: Value = serde_json::from_str(&design.to_json()).unwrap();
            let pending: Vec<String> = crate::format::pending_names().into_iter().filter(|n| n != "offset-side-by-face-front").collect();
            file["format_pending"] = json!(pending);
            file.as_object_mut().unwrap().remove("kernel");
            if let Some(kernel) = &kernel {
                file["kernel"] = kernel.clone();
            }
            let marks = |d: &crate::Document| -> Vec<Value> {
                let v: Value = serde_json::from_str(&d.to_json()).unwrap();
                v["features"][0]["sketch"]["links"].as_array().unwrap().iter().map(|l| l["source"]["side"]["by_surface"].clone()).collect()
            };
            let want = [if want { json!(true) } else { Value::Null }, Value::Null];
            let mut opened = crate::format::read(&file.to_string()).unwrap();
            assert_eq!(marks(&opened), want, "{kernel:?}");
            opened.kernel = serde_json::from_value(json!({"route": {"*": "scx"}})).unwrap();
            assert_eq!(marks(&crate::format::read(&opened.to_json()).unwrap()), want, "{kernel:?}, saved again");
        }
    }
}
