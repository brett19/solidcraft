//! Which way an older design's Boundary Surfaces face (behaviour decision 287). One saved before its
//! step kept the side says nothing of it itself, and another kernel builds half of them facing the
//! other way. The model in the file shows the side: it goes into the step as the design opens, and
//! where the rebuild turned the sheet over, it is built again with the steps after it, before the
//! design is compared with the saved model. Later rebuilds and edits then keep it. No unsaved change
//! and no undo step, like the names an open settles after this ([`super::piece_names`]): the design
//! opens as it was saved, so nothing is said.
//!
//! The two sheets are compared all over ([`solidcraft_kernel::sheets_face`]), not taken for the same
//! shape: two kernels fit a curved one a little differently. A file may show the sheet only as the
//! design ends: then it is compared where no later step changed it, as one reversed or moved since
//! says nothing of how the step left it. Where the file has no model, or the sheets can't be
//! compared, the side is the one it is built with now, and the open says so when a later step goes
//! by it.

use solidcraft_doc::{Document, ModelState, NetworkSide, SavedModel, network_side_mut, network_side_of};
use solidcraft_kernel::{SheetsFace, sheets_face};

use super::open_saved_facing::first_dependent;
use crate::Session;

/// Whether `doc` has a Boundary Surface saved without its side.
pub(crate) fn unsettled(doc: &Document) -> bool {
    doc.features.iter().any(|f| matches!(network_side_of(&f.kind), Some(None)))
}

/// Save the side in each Boundary Surface of `s`, just opened, that has none: the one `saved`, the
/// model in the design's file, shows it with. Returns what to say.
pub(super) fn settle(s: &mut Session, saved: Option<&SavedModel>) -> Vec<String> {
    if !unsettled(&s.doc) || s.model.is_stale() || s.model.is_shown_only() {
        return Vec::new();
    }
    let clean = !s.document_differs();
    let unsaid: Vec<u64> = s.doc.features.iter().filter(|f| matches!(network_side_of(&f.kind), Some(None))).map(|f| f.id).collect();
    let after = saved.and_then(|m| m.states_kept_after(&unsaid).ok()).unwrap_or_default();
    let last = saved.and_then(|m| m.final_state().ok());
    let mut said = Vec::new();
    for id in unsaid {
        let built = s.model.result(id).filter(|r| r.error.is_none() && !r.skipped && !r.stale && !r.is_unkept()).and_then(|r| {
            let side = r.state.network_side_built(id)?;
            Some((side, r.state.clone()))
        });
        let Some((side, now)) = built else {
            // Suppressed, after the history marker or failing: saved as it is first built.
            write(s, id, NetworkSide::Open);
            continue;
        };
        let as_it_ends = || last.as_ref().filter(|_| unchanged_since(id, &now, &s.model.state()));
        let faces = after.get(&id).or_else(as_it_ends).map_or(SheetsFace::Unclear, |was| compared(id, was, &now));
        match faces {
            SheetsFace::Alike => s.save_network_sides(vec![(id, side)]),
            SheetsFace::Opposite => {
                write(s, id, NetworkSide::Said(side.turned()));
                s.refresh();
            }
            SheetsFace::Unclear => {
                s.save_network_sides(vec![(id, side)]);
                let sheets = now.bodies.iter().filter(|b| b.feature == id).map(|b| b.name.clone()).collect();
                if let Some(dependent) = first_dependent(&s.doc, &s.model, id, sheets) {
                    said.push(format!(
                        "{}: its sheet may face another way than when the design was saved, by an older version of SolidCraft, and {} goes by the side it faces. Check that it, and every offset or thicken after it, is on the side you want",
                        name(s, id),
                        name(s, dependent)
                    ));
                }
            }
        }
    }
    if clean {
        s.saved = s.doc.clone();
        s.forget_dirty_answer();
    }
    said
}

/// Take into `doc` the sides saved in `from`, the same design as it was settled beside the window.
pub(super) fn take(doc: &mut Document, from: &Document) -> bool {
    let mut taken = false;
    for f in &from.features {
        if let Some(side @ Some(_)) = network_side_of(&f.kind)
            && let Some(mine) = doc.feature_mut(f.id).and_then(|f| network_side_mut(&mut f.kind)).filter(|mine| mine.is_none())
        {
            mine.clone_from(side);
            taken = true;
        }
    }
    taken
}

fn write(s: &mut Session, id: u64, side: NetworkSide) {
    if let Some(mine) = s.doc_mut().feature_mut(id).and_then(|f| network_side_mut(&mut f.kind)) {
        *mine = Some(side);
    }
}

fn name(s: &Session, id: u64) -> String {
    s.doc.feature(id).map_or_else(|| format!("F{id}"), |f| f.name.clone())
}

/// Whether the sheet Boundary Surface `id` made in `made` is there in `end`, the design's last
/// state, as the step left it.
fn unchanged_since(id: u64, made: &ModelState, end: &ModelState) -> bool {
    let sheet = made.bodies.iter().find(|b| b.feature == id && b.is_surface());
    sheet.is_some_and(|made| end.body(&made.name).is_some_and(|b| b.body.same(&made.body)))
}

/// How the sheet Boundary Surface `id` made faces in `now` against `was`.
fn compared(id: u64, was: &ModelState, now: &ModelState) -> SheetsFace {
    let sheet = |state: &ModelState| state.bodies.iter().find(|b| b.feature == id && b.is_surface()).cloned();
    let (Some(was), Some(now)) = (sheet(was), sheet(now)) else { return SheetsFace::Unclear };
    sheets_face(&was.body, &now.body).unwrap_or(SheetsFace::Unclear)
}

#[cfg(test)]
#[path = "open_network_sides_tests.rs"]
mod tests;
