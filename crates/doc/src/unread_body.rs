//! Saved shapes of bodies this version could not read, kept as the bytes they are.
//!
//! A design file keeps each body's shape beside its timeline. One in a form this version cannot
//! read is rebuilt from the timeline, which may come out differently or fail, so the bytes are not
//! thrown away when the design is saved again: a version that can read them still finds the shape.
//! They are no part of what the design is (no feature reads them, and keeping them is no edit).
//!
//! That version takes the shape for the saved one again ([`crate::SavedModel::put_back`]) only while
//! the design's steps are those the shape was saved with ([`Document::unread_body_stands`]).

use std::sync::Arc;

use crate::Document;
use crate::blob::Blob;

/// One body's saved shape that could not be read.
#[derive(Clone, Debug)]
pub struct UnreadBody {
    pub name: String,
    /// The features that made and changed it, in order, as far as the file told.
    pub features: Vec<u64>,
    /// The version of SolidCraft that saved it, as the file says it.
    pub app: String,
    /// The kernel whose form it is in, as the file says it.
    pub kernel: String,
    pub bytes: Blob,
    /// What the saved model said of it, with the names of its faces ([`crate::UnreadName::record`]).
    /// `None` where an earlier version kept the shape without.
    pub record: Option<Arc<serde_json::Value>>,
    /// The design as it was opened, where its steps were still those the shape was saved with;
    /// `None` where nothing says so.
    pub opened: Option<Arc<Document>>,
}

/// The same shape of the same body, whatever is known beside it.
impl PartialEq for UnreadBody {
    fn eq(&self, other: &Self) -> bool {
        self.name == other.name
            && self.features == other.features
            && self.app == other.app
            && self.kernel == other.kernel
            && self.bytes == other.bytes
    }
}

impl Eq for UnreadBody {}

impl UnreadBody {
    /// Whether a version that reads it can put it back into the design's saved model.
    pub fn goes_back(&self) -> bool {
        self.record.is_some() && self.opened.is_some()
    }
}

/// Add to `kept` those of `more` it does not hold yet.
pub fn add(kept: &mut Vec<UnreadBody>, more: &[UnreadBody]) {
    for body in more {
        if !kept.contains(body) {
            kept.push(body.clone());
        }
    }
}

impl Document {
    /// Note this design as the one that was opened with the shapes it keeps, for those of `found`,
    /// which the open could not read, and those whose steps were unchanged till then.
    pub fn note_unread_opened(&mut self, found: &[UnreadBody]) {
        let as_saved = |body: &UnreadBody| body.opened.is_some() || found.contains(body);
        if !self.unread_bodies.iter().any(as_saved) {
            return;
        }
        let mut opened = self.clone();
        opened.unread_bodies = Vec::new();
        opened.newer_model = None;
        let opened = Arc::new(opened);
        for body in self.unread_bodies.iter_mut().filter(|body| as_saved(body)) {
            body.opened = Some(opened.clone());
        }
    }

    /// Whether the design still builds what it built when `body`, a shape it keeps, was saved: no
    /// step, parameter or placement was changed since. An edit that was undone counts as none.
    pub fn unread_body_stands(&self, body: &UnreadBody) -> bool {
        body.opened.as_ref().is_some_and(|opened| crate::eval::same_built_shapes(self, opened))
    }
}
