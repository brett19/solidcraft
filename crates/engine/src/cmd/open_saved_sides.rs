//! Which face has the first distance of a two-sided Chamfer, when an open compares its rebuild with the
//! model another build saved ([`super::open_saved_model`], behaviour decision 288). Where neither face
//! of an edge looks up most the kernel chooses, and rounds 46 to 56 of this app chose otherwise than
//! SolidCraft before and after them. A Chamfer saved without its choice
//! ([`solidcraft_doc::Feature::first_sides`]) gets the one that builds the saved body again, and none
//! where no other choice does: then the rebuild and the saved body differ, and the open says so.

use std::collections::BTreeSet;
use std::sync::Arc;

use solidcraft_doc::{Document, ModelState, SavedModel, first_sides};

use super::open_saved_model::difference;
use crate::Session;

/// In the design `s` just opened and rebuilt, give each Chamfer whose file doesn't say its first sides
/// ([`first_sides::unsaid`] in `design`, as it opened) those of the model `saved` with it, and rebuild. Returns the Chamfers changed.
pub(super) fn keep_first_sides(s: &mut Session, saved: &SavedModel, design: &Document) -> Vec<u64> {
    let bare = |id: &u64| design.feature(*id).is_some_and(|f| !f.suppressed && first_sides::unsaid(design, f));
    let chamfers: Vec<u64> = s.doc.features.iter().map(|f| f.id).filter(bare).collect();
    if chamfers.is_empty() {
        return Vec::new();
    }
    let (Ok(after), Ok(last)) = (saved.states_kept_after(&chamfers), saved.final_state()) else { return Vec::new() };
    let mut changed = Vec::new();
    for id in chamfers {
        // As the Chamfer left its bodies, where the file kept that; else as the design ends.
        let was = after.get(&id);
        if as_saved(s, id, was, &last) {
            continue;
        }
        let Some(f) = s.doc.feature(id) else { continue };
        let mut others = first_sides::other_first_sides(&s.doc, &s.model.state_before(id), f);
        if was.is_none() {
            // Each try rebuilds all that follows: only the one the port's rounds had.
            others.truncate(1);
        }
        let opened = s.doc.clone();
        let found = others.into_iter().any(|sides| {
            let mut doc = (*opened).clone();
            if let Some(f) = doc.feature_mut(id) {
                f.first_sides = sides;
            }
            s.set_doc(doc);
            s.refresh();
            as_saved(s, id, was, &last)
        });
        if found {
            changed.push(id);
        } else if !Arc::ptr_eq(&opened, &s.doc) {
            s.set_doc((*opened).clone());
            s.refresh();
        }
    }
    changed
}

/// Whether the bodies Chamfer `id` blended are now as they were in the state `was` after it, or as in the
/// `last` one where the file doesn't have that.
fn as_saved(s: &Session, id: u64, was: Option<&Arc<ModelState>>, last: &ModelState) -> bool {
    let Some(result) = s.model.result(id).filter(|r| r.error.is_none()) else { return false };
    let before = s.model.state_before(id);
    let (then, now) = match was {
        Some(was) => (&**was, result.state.clone()),
        None => (last, s.model.state()),
    };
    // What the Chamfer changed; at the design's end, whatever is there.
    let made: BTreeSet<&str> = result
        .state
        .bodies
        .iter()
        .filter(|b| before.body(&b.name).is_none_or(|old| !old.body.same_shape(&b.body)))
        .map(|b| b.name.as_str())
        .collect();
    then.bodies.iter().filter(|b| was.is_none() || made.contains(b.name.as_str())).all(|b| difference(b, now.body(&b.name)).is_none())
}
