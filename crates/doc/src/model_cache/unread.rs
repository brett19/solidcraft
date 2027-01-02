//! A saved model some of whose bodies could not be read, or were read with other faces than were
//! saved (another version's saved form): what can be kept of it is kept.
//!
//! - A body whose faces are not the saved ones one for one keeps its shape. What the records say
//!   of its faces by number is left out, so its faces are named by place, never by a guess.
//! - A body that cannot be read takes no other with it. Where only earlier steps held it, those
//!   steps' states are left out, as in a thinned file. Where the final state held it, the others
//!   of that state are kept to compare a rebuild with ([`SavedModel::is_partial`]).

use super::{Json, MAX_HELD, SavedModel, json, runs};
use crate::unread_body::UnreadBody;
use solidcraft_kernel::Body;

/// A kernel body of a saved model as it was read.
#[derive(Clone, Debug)]
pub struct ReadBody {
    pub body: Body,
    /// Its faces are the saved ones, in the saved order.
    pub same_faces: bool,
    /// Its history came with it.
    pub whole: bool,
    /// The version that saved it showed it at another size than it has ([`solidcraft_kernel::SavedBody`]).
    pub shown_wrong: bool,
    /// How far (mm) its saved shape leaves an edge short of its corner ([`solidcraft_kernel::SavedBody`]).
    pub open_corner: Option<f64>,
}

/// A body of the final state whose saved shape could not be read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UnreadName {
    pub name: String,
    /// The features that made and changed it, in order, as far as the saved states tell.
    pub features: Vec<u64>,
    /// Which of the model's kernel bodies is its shape.
    pub body: usize,
    /// What the model says of it (`body`), and of its faces (`faces`), for [`SavedModel::put_back`].
    pub record: Json,
}

fn index(v: Option<&Json>, len: usize) -> Option<usize> {
    v.and_then(Json::as_u64).and_then(|i| usize::try_from(i).ok()).filter(|i| *i < len)
}

fn list<'a>(records: &'a Json, key: &str) -> Option<&'a Vec<Json>> {
    records.get(key).and_then(Json::as_array)
}

/// The model bodies the state record `s` lists, by its runs of consecutive ones.
fn bodies_of(s: &Json, len: usize) -> Option<Vec<usize>> {
    let mut out = Vec::new();
    for run in s.get("bodies")?.as_array()? {
        let first = index(run.get(0), len)?;
        let count = index(run.get(1), len.saturating_add(1))?;
        out.extend(first..first.checked_add(count).filter(|end| *end <= len)?);
    }
    Some(out)
}

impl SavedModel {
    /// The model `records` describe with the kernel bodies that could be read (`None`: could not),
    /// and the bodies of its final state that could not. `None` for the model when no body was
    /// read; `None` for all of it when the records are not well formed.
    pub fn of_read(mut records: Json, read: Vec<Option<ReadBody>>) -> Option<(Option<SavedModel>, Vec<UnreadName>)> {
        let whole = |k: usize| matches!(read.get(k), Some(Some(b)) if b.whole);
        // Rounds name edges by number, and need the history of the body they made.
        if let Some(rounds) = records.get_mut("rounds").and_then(Json::as_array_mut) {
            rounds.retain(|r| match (index(r.get("body"), read.len()), index(r.get("before"), read.len())) {
                (Some(body), Some(before)) => whole(body) && whole(before),
                // Not well formed: refused where the records are read.
                _ => true,
            });
        }
        for r in records.get_mut("model_bodies").and_then(Json::as_array_mut)? {
            let own = index(r.get("body"), read.len()).and_then(|k| read.get(k)?.as_ref());
            let (changed, shown_wrong) = own.map_or((false, false), |b| (!b.same_faces, b.shown_wrong));
            if let (Some(r), Some(gap)) = (r.as_object_mut(), own.and_then(|b| b.open_corner)) {
                r.insert("open_corner".into(), json!(gap));
            }
            if let Some(r) = r.as_object_mut().filter(|_| shown_wrong) {
                r.insert("shown_wrong".into(), json!(true));
            }
            if let Some(r) = r.as_object_mut().filter(|_| changed) {
                r.insert("faces_by_place".into(), json!(true));
                for by_number in ["sketch_frames", "unchecked_faces"] {
                    r.remove(by_number);
                }
            }
        }
        let unread: Vec<bool> = read.iter().map(Option::is_none).collect();
        if !unread.contains(&true) {
            let bodies = read.into_iter().flatten().map(|b| b.body).collect();
            return Some((Some(SavedModel { records, bodies }), Vec::new()));
        }
        // Every state lists its bodies: a hostile file must not make that list longer than one
        // that is read may be.
        let counts = list(&records, "states")?.iter().filter_map(|s| s.get("bodies")?.as_array()).flatten().filter_map(|r| r.get(1)?.as_u64());
        if counts.fold(0u64, u64::saturating_add) > u64::try_from(MAX_HELD).unwrap_or(u64::MAX) {
            return None;
        }
        let names = unread_names(&records, &unread)?;
        // An unread body has no place of its own in the list: nothing kept refers to it.
        let Some(stand_in) = read.iter().flatten().next().map(|b| b.body.clone()) else { return Some((None, names)) };
        let bodies: Vec<Body> = read.into_iter().map(|b| b.map_or_else(|| stand_in.clone(), |b| b.body)).collect();
        let pieces = vec![Vec::new(); bodies.len()];
        if names.is_empty() {
            let model = SavedModel { records, bodies }.thinned_without(&pieces, usize::MAX, &unread)?.0;
            return Some((Some(model), names));
        }
        without_bodies(&mut records, &unread)?;
        let mut model = SavedModel { records, bodies }.thinned_without(&pieces, usize::MAX, &unread)?.0;
        model.records.as_object_mut()?.insert("partial".into(), json!(true));
        Some((Some(model), names))
    }

    /// Put the shapes `kept` ([`super::unread_body`]) back into the final state of the model `records`
    /// describe, whose kernel bodies are `read`: a version that could not read them saved what it
    /// rebuilt in their place, or nothing. The earliest saved of one name is the design's. A model
    /// saved while its checks ran is compared with nothing, so none goes into it.
    pub fn put_back(records: &mut Json, read: &mut Vec<Option<ReadBody>>, kept: Vec<(ReadBody, &UnreadBody)>) -> Option<()> {
        if records.get("unchecked").and_then(Json::as_bool) == Some(true) {
            return None;
        }
        let states = list(records, "states")?;
        let last = final_state_index(records)?;
        let mut state = states.get(last)?.clone();
        let added = states.len();
        let (model_bodies, names) = (list(records, "model_bodies")?, list(records, "names")?);
        let mut shown = bodies_of(&state, model_bodies.len())?;
        let (mut new_bodies, mut new_names, mut new_read) = (Vec::new(), Vec::new(), Vec::new());
        let mut done = std::collections::BTreeSet::new();
        for (shape, body) in kept {
            let Some(record) = body.record.as_deref() else { continue };
            let (Some(mut r), Some(faces)) = (record.get("body").and_then(Json::as_object).cloned(), record.get("faces").filter(|f| f.is_object()))
            else {
                continue;
            };
            if r.get("name").and_then(Json::as_str) != Some(body.name.as_str()) || !done.insert(body.name.as_str()) {
                continue;
            }
            r.insert("body".into(), json!(read.len().checked_add(new_read.len())?));
            r.insert("names".into(), json!(names.len().checked_add(new_names.len())?));
            let place = model_bodies.len().checked_add(new_bodies.len())?;
            let called = |m: &usize| model_bodies.get(*m).and_then(|r| r.get("name")).and_then(Json::as_str) == Some(body.name.as_str());
            match shown.iter_mut().find(|m| called(m)) {
                Some(m) => *m = place,
                None => shown.push(place),
            }
            new_bodies.push(Json::Object(r));
            new_names.push(faces.clone());
            new_read.push(Some(shape));
        }
        if new_bodies.is_empty() {
            return None;
        }
        state.as_object_mut()?.insert("bodies".into(), json!(runs(&shown)));
        // The states of the steps before keep what they had; those that share the last one do not.
        let built = |f: &Json| f.get("skipped").and_then(Json::as_bool) == Some(false) && f.get("errored").and_then(Json::as_bool) != Some(true);
        let from = list(records, "features")?.iter().rposition(built)?;
        for f in records.get_mut("features")?.as_array_mut()?.iter_mut().skip(from).filter_map(Json::as_object_mut) {
            if index(f.get("state"), added) == Some(last) {
                f.insert("state".into(), json!(added));
            }
        }
        records.get_mut("states")?.as_array_mut()?.push(state);
        records.get_mut("model_bodies")?.as_array_mut()?.extend(new_bodies);
        records.get_mut("names")?.as_array_mut()?.extend(new_names);
        read.extend(new_read);
        Some(())
    }

    /// Whether bodies are missing from it that could not be read ([`SavedModel::of_read`]) or stored
    /// ([`SavedModel::without_unstored`]): what it has may be compared with and kept body by body,
    /// but it is never a design's model.
    pub fn is_partial(&self) -> bool {
        self.records.get("partial").and_then(Json::as_bool) == Some(true) || self.records.get("not_stored").is_some()
    }

    /// This model for a file, when kernel bodies its final state shows can't be stored (`unusable`, by
    /// index): that state without those bodies, with their names beside it ([`SavedModel::not_stored`]).
    /// The records' form says so too, so that no reader takes the state for the design's. A body whose
    /// rounds were made on one that can't be stored goes with it. `None` when the final state shows
    /// none of them.
    pub fn without_unstored(&self, unusable: &[bool]) -> Option<SavedModel> {
        let mut gone = unusable.to_vec();
        gone.resize(self.bodies.len(), false);
        let rounds = list(&self.records, "rounds")?;
        // Each pass goes one round further up; a body has at most as many as there are.
        for _ in rounds {
            let before = gone.clone();
            for r in rounds {
                let (body, made_on) = (index(r.get("body"), gone.len())?, index(r.get("before"), gone.len())?);
                if gone.get(made_on) == Some(&true) {
                    *gone.get_mut(body)? = true;
                }
            }
            if gone == before {
                break;
            }
        }
        let names = unread_names(&self.records, &gone)?;
        if names.is_empty() {
            return None;
        }
        let model_bodies = list(&self.records, "model_bodies")?;
        let shape = |m: usize| index(model_bodies.get(m)?.get("body"), gone.len());
        let kept: Vec<usize> =
            final_bodies(&self.records, model_bodies.len())?.into_iter().filter(|m| shape(*m).is_some_and(|k| gone.get(k) == Some(&false))).collect();
        let last = final_state_index(&self.records)?;
        let mut records = self.records.clone();
        records.get_mut("states")?.as_array_mut()?.get_mut(last)?.as_object_mut()?.insert("bodies".into(), json!(runs(&kept)));
        let out = records.as_object_mut()?;
        out.insert("not_stored".into(), json!(names.iter().map(|n| json!({"name": n.name, "features": n.features})).collect::<Vec<_>>()));
        Some(SavedModel { records, bodies: self.bodies.clone() })
    }

    /// Whether its final state has a body called `name`.
    pub fn shows(&self, name: &str) -> bool {
        let Some(model_bodies) = list(&self.records, "model_bodies") else { return false };
        let shown = final_bodies(&self.records, model_bodies.len()).unwrap_or_default();
        shown.iter().any(|m| model_bodies.get(*m).and_then(|r| r.get("name")).and_then(Json::as_str) == Some(name))
    }

    /// The names of the bodies its final state had that the file was saved without.
    pub fn not_stored(&self) -> Vec<String> {
        let bodies = list(&self.records, "not_stored").map_or(&[][..], Vec::as_slice);
        bodies.iter().filter_map(|b| b.get("name")?.as_str().map(str::to_string)).collect()
    }

    /// This model without the final state it has only part of ([`SavedModel::without_unstored`]), for
    /// the build that saved it: the other states are whole, and [`crate::Model::adopt`] evaluates the
    /// features without one again.
    pub fn with_whole_states_only(mut self) -> SavedModel {
        if !self.is_partial() {
            return self;
        }
        let last = final_state_index(&self.records);
        if let Some(features) = self.records.get_mut("features").and_then(Json::as_array_mut) {
            for f in features.iter_mut().filter_map(Json::as_object_mut) {
                if f.get("state").and_then(Json::as_u64) == last.and_then(|last| u64::try_from(last).ok()) {
                    f.remove("state");
                }
            }
        }
        if let Some(records) = self.records.as_object_mut() {
            records.remove("not_stored");
            records.remove("partial");
        }
        self
    }

    /// How many of its features have the state after them, whole.
    pub fn whole_states(&self) -> usize {
        let last = if self.is_partial() { final_state_index(&self.records) } else { None };
        let features = list(&self.records, "features").map_or(&[][..], Vec::as_slice);
        let state = |f: &Json| f.get("state").and_then(Json::as_u64).and_then(|s| usize::try_from(s).ok());
        features.iter().filter_map(state).filter(|s| Some(*s) != last).count()
    }

    /// The bodies of its final state that the version that saved it showed at another size than they
    /// have ([`ReadBody::shown_wrong`]).
    pub fn shown_wrong(&self) -> Vec<String> {
        let model_bodies = list(&self.records, "model_bodies");
        let last = model_bodies.and_then(|all| final_bodies(&self.records, all.len())).unwrap_or_default();
        last.into_iter()
            .filter_map(|m| model_bodies?.get(m))
            .filter(|r| r.get("shown_wrong").and_then(Json::as_bool) == Some(true))
            .filter_map(|r| r.get("name")?.as_str().map(str::to_string))
            .collect()
    }

    /// The bodies of its final state whose saved shape leaves an edge short of its corner, each with
    /// how far (mm, [`ReadBody::open_corner`]).
    pub fn open_corners(&self) -> std::collections::BTreeMap<String, f64> {
        let model_bodies = list(&self.records, "model_bodies");
        let last = model_bodies.and_then(|all| final_bodies(&self.records, all.len())).unwrap_or_default();
        let open = |m: usize| {
            let r = model_bodies?.get(m)?;
            Some((r.get("name")?.as_str()?.to_string(), r.get("open_corner")?.as_f64()?))
        };
        last.into_iter().filter_map(open).collect()
    }
}

/// The last feature that was evaluated and did not fail: the state after it is the final one.
fn final_feature(records: &Json) -> Option<&Json> {
    list(records, "features")?
        .iter()
        .rev()
        .find(|f| f.get("skipped").and_then(Json::as_bool) == Some(false) && f.get("errored").and_then(Json::as_bool) != Some(true))
}

fn final_state_index(records: &Json) -> Option<usize> {
    index(final_feature(records)?.get("state"), list(records, "states")?.len())
}

/// The model bodies of the final state, of `len` in all; none where no feature was evaluated.
fn final_bodies(records: &Json, len: usize) -> Option<Vec<usize>> {
    let states = list(records, "states")?;
    list(records, "features")?;
    if final_feature(records).is_none() {
        return Some(Vec::new());
    }
    bodies_of(states.get(final_state_index(records)?)?, len)
}

/// The bodies of the final state whose kernel bodies are `unread`.
fn unread_names(records: &Json, unread: &[bool]) -> Option<Vec<UnreadName>> {
    let model_bodies = list(records, "model_bodies")?;
    let mut out = Vec::new();
    for m in final_bodies(records, model_bodies.len())? {
        let r = model_bodies.get(m)?;
        let body = index(r.get("body"), unread.len())?;
        if unread.get(body) == Some(&true) {
            let name = r.get("name")?.as_str()?.to_string();
            let features = features_of(records, &name, r.get("feature")?.as_u64()?)?;
            let faces = index(r.get("names"), list(records, "names")?.len()).and_then(|n| list(records, "names")?.get(n));
            let record = json!({"body": r, "faces": faces});
            out.push(UnreadName { name, features, body, record });
        }
    }
    Some(out)
}

/// The feature that made body `name` (`maker`), then those after whose state has another shape for
/// it than the state before.
fn features_of(records: &Json, name: &str, maker: u64) -> Option<Vec<u64>> {
    let (states, model_bodies) = (list(records, "states")?, list(records, "model_bodies")?);
    let called: Vec<usize> =
        model_bodies.iter().enumerate().filter(|(_, r)| r.get("name").and_then(Json::as_str) == Some(name)).map(|(m, _)| m).collect();
    let mut out = vec![maker];
    let mut shape = None;
    for f in list(records, "features")? {
        // A feature whose state was left out of the file says nothing.
        let Some(state) = index(f.get("state"), states.len()).and_then(|s| states.get(s)) else { continue };
        let now = state.get("bodies")?.as_array()?.iter().find_map(|run| {
            let first = index(run.get(0), model_bodies.len())?;
            let end = first.checked_add(index(run.get(1), model_bodies.len().saturating_add(1))?)?;
            let m = *called.get(called.partition_point(|m| *m < first))?;
            (m < end).then(|| model_bodies.get(m)?.get("body")?.as_u64()).flatten()
        });
        let id = f.get("id").and_then(Json::as_u64)?;
        if now.is_some() && now != shape && !out.contains(&id) {
            out.push(id);
        }
        shape = now;
    }
    Some(out)
}

/// Take the model bodies whose kernel bodies are `unread` out of every state.
fn without_bodies(records: &mut Json, unread: &[bool]) -> Option<()> {
    let model_bodies = list(records, "model_bodies")?;
    let gone = model_bodies.iter().map(|r| unread.get(index(r.get("body"), unread.len())?).copied()).collect::<Option<Vec<bool>>>()?;
    let len = model_bodies.len();
    for s in records.get_mut("states")?.as_array_mut()? {
        let kept: Vec<usize> = bodies_of(s, len)?.into_iter().filter(|m| gone.get(*m) == Some(&false)).collect();
        s.as_object_mut()?.insert("bodies".into(), json!(runs(&kept)));
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Document, FeatureKind, Model, Operation};

    fn block(doc: &mut Document, corner: [&str; 3], size: [&str; 3]) -> u64 {
        let kind = FeatureKind::Box {
            corner: corner.map(crate::Expr::from),
            length: size[0].into(),
            width: size[1].into(),
            height: size[2].into(),
            centred: false,
            operation: Operation::NewBody,
            turn: None,
        };
        doc.add_feature(kind, None).unwrap()
    }

    /// Two blocks, 10 x 10 x 10 and 20 x 10 x 5, and their saved model as it is read, each body as
    /// `how` says (by its volume).
    fn two_blocks(how: impl Fn(f64) -> Option<(bool, bool)>) -> (Document, Option<SavedModel>, Vec<UnreadName>) {
        let mut doc = Document::new("two blocks");
        block(&mut doc, ["0", "0", "0"], ["10", "10", "10"]);
        block(&mut doc, ["50", "0", "0"], ["20", "10", "5.5"]);
        let mut model = Model::default();
        model.evaluate(&doc);
        let saved = model.saved(&doc).unwrap();
        let read = saved
            .bodies
            .iter()
            .map(|b| {
                how(solidcraft_kernel::measure(b).unwrap().volume).map(|(same_faces, whole)| ReadBody {
                    body: b.clone(),
                    same_faces,
                    whole,
                    shown_wrong: false,
                    open_corner: None,
                })
            })
            .collect();
        let (model, unread) = SavedModel::of_read(saved.records, read).unwrap();
        (doc, model, unread)
    }

    /// Everything read as it was saved: the model is taken as it is.
    #[test]
    fn a_model_read_whole_is_the_saved_one() {
        let (doc, model, unread) = two_blocks(|_| Some((true, true)));
        let model = model.unwrap();
        assert!(unread.is_empty() && !model.is_partial());
        assert_eq!(Model::adopt(&doc, &model).unwrap().state().bodies.len(), 2);
    }

    /// One body of the final state unreadable: the other is still there to compare a rebuild
    /// with, and the model is no design's.
    #[test]
    fn a_body_that_cannot_be_read_takes_no_other_with_it() {
        let (doc, model, unread) = two_blocks(|v| (v < 1050.0).then_some((true, true)));
        let model = model.unwrap();
        assert!(model.is_partial());
        let state = model.final_state().unwrap();
        assert_eq!(state.bodies.iter().map(|b| solidcraft_kernel::measure(&b.body).unwrap().volume.round()).collect::<Vec<_>>(), [1000.0]);
        assert_eq!(unread.iter().map(|u| u.features.clone()).collect::<Vec<_>>(), [vec![doc.features[1].id]]);
        assert_ne!(unread[0].name, state.bodies[0].name);
        assert!(Model::adopt(&doc, &model).is_err());
        assert!(Model::adopt_from_another_build(&doc, &model).is_err());
    }

    /// One body of the final state can't be stored: the file's records have the other and say which one
    /// is missing, no reader takes them for the design's model, and the build that saved them takes the
    /// states that are whole and evaluates the rest.
    #[test]
    fn a_body_that_cannot_be_stored_takes_no_other_with_it_and_is_named() {
        let (doc, model, _) = two_blocks(|_| Some((true, true)));
        let model = model.unwrap();
        let unusable: Vec<bool> = model.bodies.iter().map(|b| solidcraft_kernel::measure(b).unwrap().volume > 1050.0).collect();
        assert!(model.without_unstored(&[false, false]).is_none(), "nothing to leave out");
        let pieces = vec![Vec::new(); model.bodies.len()];
        assert!(model.thinned_without(&pieces, usize::MAX, &unusable).is_none(), "its final state is not whole");

        let kept = model.without_unstored(&unusable).unwrap().thinned_without(&pieces, usize::MAX, &unusable).unwrap().0;
        assert_eq!((kept.bodies.len(), kept.whole_states(), model.whole_states()), (1, 1, 2));
        let shown = model.final_state().unwrap();
        assert_eq!(kept.not_stored(), [shown.bodies[1].name.clone()]);
        assert_eq!(kept.final_state().unwrap().bodies.iter().map(|b| &b.name).collect::<Vec<_>>(), [&shown.bodies[0].name]);
        assert!(kept.is_partial() && Model::adopt(&doc, &kept).is_err() && Model::adopt_from_another_build(&doc, &kept).is_err());

        let own = kept.with_whole_states_only();
        assert!(!own.is_partial() && own.final_state().is_err(), "a state it has only part of is none");
        let again = Model::adopt(&doc, &own).unwrap();
        let volumes: Vec<f64> = again.state().bodies.iter().map(|b| solidcraft_kernel::measure(&b.body).unwrap().volume.round()).collect();
        assert_eq!((volumes, again.last_recomputed), (vec![1000.0, 1100.0], 1));
    }

    /// None readable: no model, and both named.
    #[test]
    fn a_model_with_no_readable_body_names_them_all() {
        let (_, model, unread) = two_blocks(|_| None);
        assert!(model.is_none());
        assert_eq!(unread.len(), 2);
    }

    /// A body opened with other faces is there, its faces named by place: the saved names, by the
    /// number each face had, are not taken for it. The other body's are.
    #[test]
    fn faces_that_are_not_the_saved_ones_are_named_by_place() {
        let (_, model, unread) = two_blocks(|v| Some((v < 1050.0, v < 1050.0)));
        assert!(unread.is_empty());
        let state = model.unwrap().final_state().unwrap();
        assert_eq!(state.bodies.iter().map(|b| b.names.is_saved()).collect::<Vec<_>>(), [true, false]);
        assert!(state.bodies.iter().all(|b| crate::naming::face_names(b).iter().filter(|n| !n.is_empty()).count() == 6));
    }

    /// A round's body whose history was left out keeps its shape; the record of the rounds that
    /// made it goes with the history it needs, and the model still opens.
    #[test]
    fn a_rounded_body_without_its_history_still_opens() {
        let mut doc = Document::new("rounded");
        block(&mut doc, ["0", "0", "0"], ["20", "20", "20"]);
        let round = serde_json::from_value(json!({"type": "fillet", "edges": [[10.0, 0.0, 20.0]], "radius": "2"})).unwrap();
        let round = doc.add_feature(round, None).unwrap();
        let mut model = Model::default();
        model.evaluate(&doc);
        assert_eq!(model.result(round).unwrap().error, None);
        let saved = model.saved(&doc).unwrap();
        assert_eq!(saved.records["rounds"].as_array().unwrap().len(), 1);
        let faces = saved.bodies.iter().map(Body::face_count).max();
        let read = saved
            .bodies
            .iter()
            .map(|b| Some(ReadBody { body: b.clone(), same_faces: true, whole: false, shown_wrong: false, open_corner: None }))
            .collect();
        let (kept, _) = SavedModel::of_read(saved.records, read).unwrap();
        let kept = kept.unwrap();
        assert_eq!(kept.records["rounds"], json!([]));
        let state = kept.final_state().unwrap();
        assert_eq!(Some(state.bodies[0].body.face_count()), faces);
    }
}
