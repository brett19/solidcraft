//! An offset curve's saved side (`"side": {"side": "left", "at": […]}` of a `face_offset` link) is told by
//! the face's front (behaviour decision 297). Older designs say another thing on some faces, so each side in
//! one gets the kernel that saved it as it opens, by the design's kernel stamp, and is read on the body:
//!
//! - `told_by: "early_scx"`: the builds on scx before this change told every side by the normal of the
//!   face's surface, which on a hole's wall is the other way round. On such a face the point it was picked by
//!   (`at`) says the side.
//! - `told_by: "solidcore"`: solidcore goes by the front, but by the surface's normal on a face that closes on
//!   itself, a whole ball or ring. There the side is swapped where the front is against that normal, and
//!   the point says it on a sheet that looks inward.
//!
//! An edit of the offset curve saves its side anew, without the mark. The last release warns about the newer
//! format number, opens what it can read and keeps the rest: it ignores `told_by` and reads each side its
//! own way, so one saved here on a whole ball or ring that looks against its surface is the other side there.
use crate::design_text::DesignText;
use serde_json::Value;

/// Every such link says it is one.
pub const TEXT_WORDS: &[&str] = &["face_offset"];

pub fn text_step(text: &str, _applied: Option<&[String]>) -> crate::Result<Option<String>> {
    let told_by = if crate::former_names::saved_on_scx(text) { "early_scx" } else { "solidcore" };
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
                    side.entry("told_by").or_insert_with(|| told_by.into());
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
    /// none for one that has no side. A save keeps it, and the scx stamp that save gets changes none.
    #[test]
    fn a_side_saved_before_the_mark_says_which_kernel_told_it() {
        for (kernel, want) in
            [(Some(json!({"route": {"*": "scx"}})), "early_scx"), (Some(json!({"route": {"*": "solidcore"}})), "solidcore"), (None, "solidcore")]
        {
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
                v["features"][0]["sketch"]["links"].as_array().unwrap().iter().map(|l| l["source"]["side"]["told_by"].clone()).collect()
            };
            let want = [json!(want), Value::Null];
            let mut opened = crate::format::read(&file.to_string()).unwrap();
            assert_eq!(marks(&opened), want, "{kernel:?}");
            opened.kernel = serde_json::from_value(json!({"route": {"*": "scx"}})).unwrap();
            assert_eq!(marks(&crate::format::read(&opened.to_json()).unwrap()), want, "{kernel:?}, saved again");
        }
    }
}
