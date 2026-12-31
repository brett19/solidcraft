//! Which face of an edge has the first distance of a Chamfer by two distances, or a distance and an
//! angle, where neither of its faces looks up most (behaviour decision 288): an upright edge's. The
//! kernel chooses by the way the edge runs, which a later version or another cut can turn round, so the
//! Chamfer keeps by name what it built ([`Feature::first_sides`]) and is built by that again.

use serde::{Deserialize, Serialize};
use solidcraft_kernel as kernel;
use solidcraft_values::Vec3;

use crate::name_lookup::{edge_called, named_now};
use crate::{Document, Feature, FeatureKind, ModelBody, ModelState, naming};

/// The face of an edge that has a Chamfer's first distance, or its second with Flip on.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FirstSide {
    /// The edge's name, as the body has it just before the Chamfer.
    pub edge: String,
    /// The name of one of its two faces.
    pub face: String,
}

/// Whether `kind` is a Chamfer with a first and a second side.
#[must_use]
pub fn has_sides(kind: &FeatureKind) -> bool {
    matches!(kind, FeatureKind::Chamfer { distance2, angle, .. } if distance2.is_some() || angle.is_some())
}

/// Held while Chamfer `f` is built on `mb`: its first distance goes to the faces `f` keeps. `None` where
/// it keeps none.
pub(crate) fn scope(f: &Feature, mb: &ModelBody) -> Option<kernel::FirstSidesScope> {
    if f.first_sides.is_empty() || !has_sides(&f.kind) || mb.body.is_mesh() {
        return None;
    }
    let (edges, names) = (naming::edge_names(mb), naming::names(mb));
    let beside = mb.body.edge_face_lists();
    let side = |saved: &FirstSide| {
        let edge = edges.iter().position(|n| *n == saved.edge).or_else(|| {
            let mut called = edges.iter().enumerate().filter(|(_, n)| edge_called(mb, n, &saved.edge)).map(|(e, _)| e);
            called.next().filter(|_| called.next().is_none())
        })?;
        let face = named_now(&names, &saved.face);
        let mut own = beside.get(edge)?.iter().map(|g| *g as usize).filter(|g| names.faces.get(*g).is_some_and(|n| n == face));
        let face = own.next().filter(|_| own.next().is_none())?;
        kernel::first_side(&mb.body, edge, face)
    };
    Some(kernel::first_sides_scope(f.first_sides.iter().filter_map(side).collect()))
}

/// The first sides of Chamfer `f` on its bodies in `before`, the model just before it: those it keeps, and
/// for an edge it keeps none for what `rule` says. `points` are the edges it blended, by body.
fn sides(f: &Feature, before: &ModelState, points: &[(usize, Vec<Vec3>)], rule: kernel::TieRule) -> Vec<FirstSide> {
    let mut found = Vec::new();
    for (ti, points) in points {
        let Some(mb) = before.bodies.get(*ti).filter(|mb| !mb.body.is_mesh()) else { continue };
        let tied = {
            let _kept = scope(f, mb);
            kernel::tied_first_faces(&mb.body, points, rule)
        };
        if tied.is_empty() {
            continue;
        }
        let (edges, faces) = (naming::edge_names(mb), naming::face_names(mb));
        let named = |t: &kernel::TiedEdge| Some(FirstSide { edge: edges.get(t.edge)?.clone(), face: faces.get(t.faces[0])?.clone() });
        found.extend(tied.iter().filter_map(named).filter(|s| !s.edge.is_empty() && !s.face.is_empty()));
    }
    found
}

/// The first sides Chamfer `f` was built with, where it doesn't keep them all yet. `before` is the model
/// just before it. `None` where there is nothing to add.
#[must_use]
pub fn first_sides_in_use(doc: &Document, before: &ModelState, after: &ModelState, f: &Feature) -> Option<Vec<FirstSide>> {
    if !has_sides(&f.kind) {
        return None;
    }
    let found = sides(f, before, &crate::eval::blended_points(doc, before, Some(after), f)?, kernel::TieRule::AsItRuns);
    let keeps = |s: &FirstSide| f.first_sides.iter().any(|k| k.edge == s.edge);
    if found.iter().all(keeps) {
        return None;
    }
    // One for an edge that isn't there now stays: the edge can come back.
    let gone: Vec<FirstSide> = f.first_sides.iter().filter(|k| found.iter().all(|s| s.edge != k.edge)).cloned().collect();
    Some(found.into_iter().chain(gone).collect())
}

/// The most edges [`other_first_sides`] turns one by one.
const TURNED_ALONE: usize = 8;

/// The other first sides Chamfer `f` could have been built with, for a design saved before it kept them:
/// first as rounds 46 to 56 of the port had it (every edge as if it ran upward), then the present ones
/// with one edge turned, then with all of them turned.
#[must_use]
pub fn other_first_sides(doc: &Document, before: &ModelState, f: &Feature) -> Vec<Vec<FirstSide>> {
    if !has_sides(&f.kind) {
        return Vec::new();
    }
    let bare = Feature { first_sides: Vec::new(), ..f.clone() };
    let Some(points) = crate::eval::blended_points(doc, before, None, f) else { return Vec::new() };
    let now = sides(&bare, before, &points, kernel::TieRule::AsItRuns);
    if now.is_empty() {
        return Vec::new();
    }
    let other = |side: &FirstSide| {
        let face = crate::name_lookup::split_top_level_bars(&side.edge).into_iter().find(|n| *n != side.face)?;
        Some(FirstSide { face: face.to_owned(), ..side.clone() })
    };
    let mut found = vec![sides(&bare, before, &points, kernel::TieRule::Upward)];
    let turned = |only: Option<usize>| -> Vec<FirstSide> {
        let turn =
            |(i, side): (usize, &FirstSide)| if only.is_none_or(|k| k == i) { other(side).unwrap_or_else(|| side.clone()) } else { side.clone() };
        now.iter().enumerate().map(turn).collect()
    };
    if now.len() > 1 {
        found.extend((0..now.len().min(TURNED_ALONE)).map(|k| turned(Some(k))));
    }
    found.push(turned(None));
    let mut told: Vec<Vec<FirstSide>> = vec![now.clone()];
    for sides in found {
        if !told.contains(&sides) {
            told.push(sides);
        }
    }
    told.split_off(1)
}
