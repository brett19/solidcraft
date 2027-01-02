//! A Delete Face saves `closed_in: true` where it takes the faces its pick closes in also when the pick
//! heals without them (decision 286). With a blind hole's wall picked under a chamfer, solidcore took
//! the hole's floor along; scx lets the chamfer's cone stop on the floor, and leaves it. A new step never
//! has the mark, and an edit of what is picked takes it off.
//!
//! An older design gets it here where the model saved with it shows it without doubt: the walls picked
//! and every wall they closed in are gone from the body, all the others are there, and nothing was said.
//! Any other step, and one of a file without such a model, is built as a new one, and the open says where
//! that is another shape.
//!
//! The last release warns about the newer format number, opens the design and ignores the field: its
//! kernel takes such faces anyway.
use crate::design_text::DesignText;
use serde_json::Value;

/// Only a Delete Face can get the mark.
pub const TEXT_WORDS: &[&str] = &["delete_face"];

pub fn text_step(text: &str, _applied: Option<&[String]>) -> crate::Result<Option<String>> {
    #[derive(serde::Deserialize)]
    struct Step {
        id: Option<u64>,
        #[serde(rename = "type")]
        kind: Option<String>,
        #[serde(default)]
        body: Option<String>,
        #[serde(default)]
        faces: Vec<serde::de::IgnoredAny>,
        #[serde(default)]
        face_names: Vec<String>,
        #[serde(default)]
        grow: bool,
    }
    let Some(saved) = crate::render_resources::container_model_names() else { return Ok(None) };
    let Some(mut design) = DesignText::read(text) else { return Ok(None) };
    for index in 0..design.features.len() {
        let Some(part) = design.features.get(index) else { break };
        let Ok(Step { id: Some(id), kind: Some(kind), body, faces, face_names, grow: true }) = serde_json::from_str::<Step>(part) else { continue };
        // A pick without a name may be of any face.
        let named = faces.len() == face_names.len() && face_names.iter().all(|name| !name.is_empty());
        if kind != "delete_face" || !named || !saved.took_closed_in(id, body.as_deref(), &face_names) {
            continue;
        }
        design.edit(index, |feature| {
            if let Value::Object(feature) = feature {
                feature.insert("closed_in".into(), Value::Bool(true));
            }
        })?;
    }
    if design.changed { design.text("").map(Some) } else { Ok(None) }
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    /// Each face of a body with those round it.
    fn names(faces: &[(&str, &[&str])]) -> Value {
        let info: Vec<Value> = faces.iter().map(|(_, round)| json!([[], round, true, []])).collect();
        json!({"faces": faces.iter().map(|f| f.0).collect::<Vec<_>>(), "info": info})
    }

    /// Whether the wall `w` of a hole picked alone gets the mark, from the body before the step and after it.
    fn marked(before: &[(&str, &[&str])], after: &[(&str, &[&str])], warning: Option<&str>) -> bool {
        let model = json!({
            "features": [{"id": 1, "state": 0, "skipped": false}, {"id": 2, "state": 1, "skipped": false, "warning": warning}],
            "states": [{"bodies": [[0, 1]]}, {"bodies": [[1, 1]]}],
            "model_bodies": [{"name": "Plate", "names": 0, "key": "a"}, {"name": "Plate", "names": 1, "key": "b"}],
            "names": [names(before), names(after)]
        });
        let step = json!({"id": 2, "type": "delete_face", "body": "Plate", "faces": [[0, 0, 0]], "face_names": ["w"], "grow": true});
        let text = json!({"format": "solidcraft-design/1", "features": [{"id": 1, "type": "box"}, step]}).to_string();
        let model = std::sync::Arc::new(crate::saved_pieces::SavedPieces::read(model).expect("a model is read"));
        let parts = crate::render_resources::ContainerParts { model_names: Some(model), ..Default::default() };
        let (given, _) = crate::render_resources::with_container_parts(parts, || super::text_step(&text, None).unwrap());
        given.is_some_and(|text| serde_json::from_str::<Value>(&text).unwrap()["features"][1]["closed_in"] == json!(true))
    }

    /// The mark is given for the floor gone with the wall, a wall in two halves too, and for nothing else: the
    /// floor left, another face gone as well, a new face, a floor that met a face not picked, or a warning.
    #[test]
    fn a_delete_face_is_marked_only_where_just_the_face_it_closed_in_went_too() {
        let (top, cone, floor) = (("top", &["side", "cone"][..]), ("cone", &["top", "w"][..]), ("floor", &["w"][..]));
        let (wall, side) = (("w", &["cone", "floor"][..]), ("side", &["top"][..]));
        let before = [top, side, cone, wall, floor];
        let taken = [top, side, ("cone", &["top"][..])];
        assert!(marked(&before, &taken, None));
        assert!(marked(&[top, side, cone, ("w#0", wall.1), ("w#1", wall.1), ("floor", &["w#0", "w#1"])], &taken, None));
        assert!(!marked(&before, &[top, side, cone, floor], None), "the floor stayed");
        assert!(!marked(&before, &[top, side], None), "the cone went as well");
        assert!(!marked(&before, &[top, side, cone, ("new", &["cone"])], None), "a new face");
        assert!(!marked(&[top, side, cone, wall, ("floor", &["w", "side"])], &taken, None), "a floor open to the side");
        assert!(!marked(&before, &taken, Some("one pick is lost")), "a warning");
    }
}
