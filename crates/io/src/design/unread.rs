//! The saved shapes a design carries that this version could not read
//! ([`solidcraft_doc::unread_body`]), as two optional parts beside the model cache:
//! `cache/unread.json` says whose they are, `cache/unread.bin` holds their bytes one after another.
//! Every release opens a file with them and takes no notice of parts it does not know there.
//!
//! `"steps": "unchanged"` says of a shape that the design still has the steps it was saved with, and
//! `"record"` what the saved model said of the body: a version that reads the shape then takes it for
//! the saved one ([`solidcraft_doc::SavedModel::put_back`]). Without them it only compares.

use super::*;
use solidcraft_doc::unread_body::UnreadBody;

const MANIFEST: &str = "cache/unread.json";
const PAYLOAD: &str = "cache/unread.bin";
const FORMAT: &str = "solidcraft-unread-bodies/1";
const MAX_MANIFEST: usize = 4 << 20;
const UNCHANGED: &str = "unchanged";
const MAX_BODIES: usize = 10_000;

/// Write those `doc` carries, `model` being the model saved with it. One whose steps were changed since
/// is left out where the model has the body: the shape is of another design by now. Never a failed save:
/// ones the file has no room for are left out.
pub(super) fn write(writer: &mut PackageWriter, doc: &Document, model: Option<&solidcraft_doc::SavedModel>, budget: usize) -> Result<()> {
    let kept: Vec<(&UnreadBody, bool)> = doc
        .unread_bodies
        .iter()
        .map(|body| (body, doc.unread_body_stands(body)))
        .filter(|(body, stands)| *stands || body.opened.is_none() || !model.is_some_and(|m| m.shows(&body.name)))
        .collect();
    if kept.is_empty() {
        return Ok(());
    }
    let mut data = Vec::new();
    let mut bodies = Vec::new();
    for (body, stands) in kept {
        let mut said = json!({"name": body.name, "features": body.features, "app": body.app, "kernel": body.kernel, "length": body.bytes.len()});
        if stands {
            said["steps"] = json!(UNCHANGED);
            if let Some(record) = &body.record {
                said["record"] = json!(**record);
            }
        }
        bodies.push(said);
        data.extend_from_slice(&body.bytes);
    }
    let manifest = |bodies: &[Value]| serde_json::to_vec(&json!({"format": FORMAT, "bodies": bodies, "payload": digest(&data)})).map_err(invalid);
    let mut written = manifest(&bodies)?;
    // The shapes matter more than what is said of them.
    if written.len() > MAX_MANIFEST {
        for body in bodies.iter_mut().filter_map(Value::as_object_mut) {
            body.remove("record");
        }
        written = manifest(&bodies)?;
    }
    let manifest = written;
    if bodies.len() > MAX_BODIES || manifest.len() > MAX_MANIFEST || !writer.room(2, manifest.len().saturating_add(data.len()), budget) {
        log::warn!("the design file has no room for the saved shapes of {} bodies this version could not read: they are left out", bodies.len());
        return Ok(());
    }
    writer.part(MANIFEST, &manifest, true)?;
    writer.part(PAYLOAD, &data, true)?;
    Ok(())
}

/// Read those the container holds into `doc`. Parts that do not read are left out: the design
/// opens all the same.
pub(super) fn hydrate<R: Read + Seek>(doc: &mut Document, reader: &mut PackageReader<R>) {
    if !reader.has_part(MANIFEST) {
        return;
    }
    match read(reader) {
        Some(bodies) => {
            let unchanged: Vec<UnreadBody> = bodies.iter().filter(|(_, unchanged)| *unchanged).map(|(body, _)| body.clone()).collect();
            let bodies: Vec<UnreadBody> = bodies.into_iter().map(|(body, _)| body).collect();
            solidcraft_doc::unread_body::add(&mut doc.unread_bodies, &bodies);
            doc.note_unread_opened(&unchanged);
        }
        None => log::warn!("the saved shapes an earlier version could not read, kept in this file, are damaged: they are left out"),
    }
}

/// Those the container holds whose design has the steps they were saved with, with what the saved model
/// said of them.
pub(super) fn unchanged<R: Read + Seek>(reader: &mut PackageReader<R>) -> Vec<UnreadBody> {
    if !reader.has_part(MANIFEST) {
        return Vec::new();
    }
    let bodies = read(reader).unwrap_or_default();
    bodies.into_iter().filter(|(body, unchanged)| *unchanged && body.record.is_some()).map(|(body, _)| body).collect()
}

/// Those the container holds, each with whether its steps are unchanged.
fn read<R: Read + Seek>(reader: &mut PackageReader<R>) -> Option<Vec<(UnreadBody, bool)>> {
    let manifest: Value = serde_json::from_slice(&reader.limited_part(MANIFEST, MAX_MANIFEST).ok()?).ok()?;
    if manifest.get("format").and_then(Value::as_str) != Some(FORMAT) {
        return None;
    }
    let list = manifest.get("bodies")?.as_array().filter(|l| l.len() <= MAX_BODIES)?;
    let data = reader.limited_part(PAYLOAD, max_design()).ok()?;
    if manifest.get("payload").and_then(Value::as_str) != Some(digest(&data).as_str()) {
        return None;
    }
    let mut at = 0usize;
    let mut out = Vec::with_capacity(list.len());
    for body in list {
        let text = |key: &str| body.get(key).and_then(Value::as_str).map(str::to_string);
        let end = at.checked_add(usize::try_from(body.get("length")?.as_u64()?).ok()?)?;
        let unchanged = body.get("steps").and_then(Value::as_str) == Some(UNCHANGED);
        let kept = UnreadBody {
            name: text("name")?,
            features: body.get("features")?.as_array()?.iter().map(Value::as_u64).collect::<Option<_>>()?,
            app: text("app")?,
            kernel: text("kernel")?,
            bytes: data.get(at..end)?.into(),
            record: body.get("record").cloned().map(std::sync::Arc::new),
            opened: None,
        };
        out.push((kept, unchanged));
        at = end;
    }
    (at == data.len()).then_some(out)
}
