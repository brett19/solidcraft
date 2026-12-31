//! What an open says of a body whose saved shape this version cannot read: the design shows what
//! its timeline rebuilds, which may differ, and the saved shape stays in the file
//! ([`solidcraft_doc::unread_body`]).

use std::sync::Arc;

use solidcraft_doc::unread_body::UnreadBody;

use crate::Session;

/// The bodies the open of the design in `s` tells of: `found`, whose saved shape this open could not
/// read, and those an earlier save kept for that reason which are missing still ([`missing`]). One
/// that is rebuilt is told of once.
pub(super) fn to_tell(s: &Session, found: &[UnreadBody]) -> Vec<UnreadBody> {
    let mut told = found.to_vec();
    let kept = s.doc.unread_bodies.iter().filter(|body| !found.contains(body));
    told.extend(kept.filter(|body| missing(s, body) && !solidcraft_io::reads_saved_body(&body.bytes)).cloned());
    told
}

/// Whether the design in `s` lacks `body` because a step of it did not build it, and not because
/// the user took it off, renamed it or joined it to another.
fn missing(s: &Session, body: &UnreadBody) -> bool {
    let left_out = |id: &u64| s.model.result(*id).is_some_and(|r| !r.skipped && r.warning.is_some() && r.state.body(&body.name).is_none());
    s.model.state().body(&body.name).is_none() && (!failing(s, body).is_empty() || body.features.iter().any(left_out))
}

/// One line for each of `unread`, the bodies of the design just opened in `s` whose saved shape
/// could not be read.
pub(super) fn notices(s: &Session, unread: &[UnreadBody]) -> Vec<String> {
    let state = s.model.state();
    let mut said: Vec<String> = Vec::new();
    for body in unread {
        let name = &body.name;
        let failing = failing(s, body);
        let line = if !failing.is_empty() {
            format!(
                "{name}: its shape was saved, but this version of SolidCraft could not read it, and rebuilding it failed at {}. The file still holds the saved shape, and saving the design keeps it there",
                failing.join(", ")
            )
        } else if state.body(name).is_none() {
            format!(
                "{name}: its shape was saved, but this version of SolidCraft could not read it, and the design no longer builds this body. The file still holds the saved shape, and saving the design keeps it there"
            )
        } else {
            format!("{name}: its saved shape could not be read, so what is shown is rebuilt and may differ from it")
        };
        if !said.contains(&line) {
            said.push(line);
        }
    }
    said
}

/// One line for each body of the design just opened in `s` that the version which saved it could not
/// store ([`solidcraft_doc::SavedModel::not_stored`]).
pub(super) fn not_stored(s: &Session, saved: Option<&solidcraft_doc::SavedModel>) -> Vec<String> {
    let state = s.model.state();
    let names = saved.map(solidcraft_doc::SavedModel::not_stored).unwrap_or_default();
    names
        .iter()
        .map(|name| {
            if state.body(name).is_some() {
                format!("{name}: its shape could not be saved with the design, so what is shown is rebuilt and may differ from it")
            } else {
                format!("{name}: its shape could not be saved with the design, and this version of SolidCraft does not build this body")
            }
        })
        .collect()
}

/// The names of the features that fail on `body`: those that made and changed it when it was
/// saved, and those that name it.
fn failing(s: &Session, body: &UnreadBody) -> Vec<String> {
    let fails = |id: u64| s.model.result(id).is_some_and(|r| !r.skipped && r.error.is_some());
    s.doc
        .features
        .iter()
        .filter(|f| fails(f.id) && (body.features.contains(&f.id) || f.kind.input_bodies().contains(&body.name)))
        .map(|f| f.name.clone())
        .collect()
}

impl Session {
    /// Have the design just opened carry `unread` ([`solidcraft_doc::Document::unread_bodies`]).
    /// Nothing it is changes, so it stays as saved.
    /// Those that went back into `stale`, the saved model read with them, are left out.
    pub(super) fn keep_unread_bodies(&mut self, unread: &[UnreadBody], stale: Option<&solidcraft_doc::SavedModel>) {
        if unread.is_empty() && self.doc.unread_bodies.is_empty() {
            return;
        }
        let as_saved = Arc::ptr_eq(&self.doc, &self.saved);
        let mut doc = (*self.doc).clone();
        super::file::leave_out_put_back(&mut doc.unread_bodies, stale);
        solidcraft_doc::unread_body::add(&mut doc.unread_bodies, unread);
        self.set_doc(doc);
        if as_saved {
            self.saved = self.doc.clone();
            self.forget_dirty_answer();
        }
    }
}

/// Settle the design's names, so that settling them later is no change of it, then `note` it as it was
/// opened. A design as it was saved stays so.
fn with_names_settled(s: &mut Session, note: impl FnOnce(&mut Session)) {
    let as_saved = Arc::ptr_eq(&s.doc, &s.saved) || !s.document_differs();
    s.pin_body_names();
    s.pin_dropped_link_names();
    s.settle_cap_names();
    note(s);
    if as_saved {
        s.saved = s.doc.clone();
        s.forget_dirty_answer();
    }
}

/// Settle the shapes the design just opened in `s` keeps, `found` being those this open could not read.
/// One an earlier version kept and this one reads, which did not go back into the saved model (nothing
/// says that its steps are unchanged), is compared with what is shown: a difference is said, once, and
/// the design keeps the shape no longer. One whose body is missing stays, and is said.
pub(super) fn settle_kept(s: &mut Session, found: &[UnreadBody]) -> Vec<String> {
    if s.doc.unread_bodies.is_empty() {
        return Vec::new();
    }
    let (mut said, mut done) = (Vec::new(), Vec::new());
    for body in &s.doc.unread_bodies {
        let Some(shape) = solidcraft_io::read_saved_body(&body.bytes) else { continue };
        let (name, by) = (&body.name, if body.app.is_empty() { "another version".into() } else { format!("version {}", body.app) });
        if missing(s, body) {
            said.push(format!(
                "{name}: the design no longer builds this body, but the file still holds the shape SolidCraft {by} saved for it, and saving the design keeps it there"
            ));
            continue;
        }
        done.push(body.clone());
        let state = s.model.state();
        let Some(shown) = state.body(name) else { continue };
        let saved = solidcraft_doc::ModelBody::new(name.clone(), shape, shown.feature);
        if super::open_saved_model::difference(&saved, Some(shown)).is_some() {
            said.push(format!(
                "{name}: the file also holds another shape of it, saved by SolidCraft {by}, that the version which saved the design last could not read. What is shown is rebuilt from the design's steps, which may have been changed since; saving the design leaves the other shape out"
            ));
        }
    }
    with_names_settled(s, |s| {
        let mut doc = s.design().into_owned();
        doc.unread_bodies.retain(|body| !done.contains(body));
        doc.note_unread_opened(found);
        s.doc_mut().unread_bodies = doc.unread_bodies;
    });
    said
}

/// What the open says, once for the design just opened in `s`, when a newer version saved its shapes
/// in a form this one can't read ([`solidcraft_doc::newer_model`]). The design's names are settled
/// first, so that settling them later is no change of it.
pub(super) fn newer_model_opened(s: &mut Session) -> Option<String> {
    let model = s.doc.newer_model.clone()?;
    with_names_settled(s, |s| {
        let opened = s.design().into_owned();
        s.doc_mut().keep_newer_model(&model, opened);
    });
    let failed: Vec<&str> =
        s.model.results.iter().filter(|r| !r.skipped && r.error.is_some()).filter_map(|r| s.doc.feature(r.id)).map(|f| f.name.as_str()).collect();
    let by = if model.app.is_empty() { String::new() } else { format!(" ({})", model.app) };
    let failed = match failed.as_slice() {
        [] => String::new(),
        [one] => format!(" {one} could not be rebuilt."),
        many => {
            let shown = many.iter().take(NAMED).copied().collect::<Vec<_>>().join(", ");
            let more = if many.len() > NAMED { format!(" and {} more", many.len() - NAMED) } else { String::new() };
            format!(" These could not be rebuilt: {shown}{more}.")
        }
    };
    Some(format!(
        "This design was saved by a newer version of SolidCraft{by}, and this version can't read the shapes saved with it. What you see is rebuilt from its steps and may look different.{failed} Saving keeps the saved shapes in the file as long as you don't change the design's steps, parameters or placements"
    ))
}

/// The most failed steps the open names.
const NAMED: usize = 10;

/// What a save of `s` that left the newer version's shapes out says, `path` being the design's
/// own file when the save replaced it, whose previous version is beside it. Said once: the design
/// no longer carries them, but undoing the change brings them back.
pub(super) fn newer_model_not_kept(s: &mut Session, path: Option<&str>) -> Option<String> {
    s.doc.newer_model.as_ref()?;
    s.doc_mut().newer_model = None;
    let previous = path.map(|path| format!("{path}.bak")).filter(|backup| solidcraft_io::vfs::len(backup).is_ok());
    let previous = previous.map(|backup| format!(" The previous file, `{backup}`, still has them.")).unwrap_or_default();
    Some(format!(
        "The shapes a newer version of SolidCraft saved with this design are not in the file any more, because they don't fit the design as it is now.{previous}"
    ))
}
