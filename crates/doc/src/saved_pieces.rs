//! What the model a release kept in a design file says of the pieces it had a wall in.
//!
//! solidcore cuts a round wall at a seam and may leave its faces, and the edges across the seam, in
//! pieces (`F2:side#1`), which scx has whole. A saved name alone does not say whether its piece was
//! a seam's or one that a feature cut, nor whether the release rounded it. The model saved with the
//! design shows more: what the release made of exactly this document, with the pieces the round was
//! given and whether it ran without a word. That is what is checked (decision 151); it is no proof
//! that the cut in the wall was a seam.

use std::collections::BTreeSet;

use serde::Deserialize;
use serde::de::IgnoredAny;
use solidcraft_values::Vec3;

use crate::naming::strip_piece;
use crate::persistent_name::FaceName;

/// The names a release's saved model has for the faces of each body, after each feature. The parts
/// of the model's records that hold them, and nothing else of it. Whatever does not fit together
/// says nothing.
#[derive(Debug, Deserialize)]
pub struct SavedPieces {
    features: Vec<SavedFeature>,
    states: Vec<SavedState>,
    model_bodies: Vec<SavedBody>,
    names: Vec<SavedNames>,
}

#[derive(Debug, Deserialize)]
struct SavedFeature {
    id: u64,
    /// `None` where the model was saved without the state it left.
    #[serde(default)]
    state: Option<usize>,
    #[serde(default)]
    errored: bool,
    /// Suppressed, or after the history marker: its state is the one before it.
    #[serde(default)]
    skipped: Option<bool>,
    /// What it said, in the words of the release, which saved no kind with them.
    #[serde(default)]
    warning: Option<serde_json::Value>,
}

impl SavedFeature {
    /// Whether it says that it ran, and built.
    fn ran(&self) -> bool {
        self.skipped == Some(false) && !self.errored
    }
}

#[derive(Debug, Deserialize)]
struct SavedState {
    /// Runs of the bodies: the first and how many.
    bodies: Vec<(usize, usize)>,
}

#[derive(Debug, Deserialize)]
struct SavedBody {
    name: String,
    names: usize,
    /// Which build of the body it is: the same in two states while no feature changed it.
    #[serde(default)]
    key: Option<String>,
}

#[derive(Debug, Deserialize)]
struct SavedNames {
    faces: Vec<String>,
    #[serde(default)]
    info: Vec<SavedInfo>,
}

/// What the model says of a face beside its name ([`crate::history_names::FaceInfo`]).
#[derive(Debug, Deserialize)]
#[serde(untagged)]
enum SavedInfo {
    /// Its aliases, the names of the faces round it, whether those are exact, its synonyms and, where it has
    /// them, its former names.
    Known(IgnoredAny, BTreeSet<String>, bool, IgnoredAny, #[serde(default)] IgnoredAny, #[serde(default)] IgnoredAny),
    /// Written with more in it, or in another way: nothing is taken from it.
    Other(IgnoredAny),
}

impl SavedNames {
    /// The walls the faces are of ([`strip_piece`]).
    fn walls(&self) -> BTreeSet<&str> {
        self.faces.iter().map(|f| strip_piece(f)).collect()
    }

    /// The walls whose every neighbour is one of `picked`, without those themselves. `None` where a face says
    /// nothing of its neighbours.
    fn closed_in(&self, picked: &BTreeSet<&str>) -> Option<BTreeSet<&str>> {
        if self.info.len() != self.faces.len() {
            return None;
        }
        let (mut inside, mut open) = (BTreeSet::new(), BTreeSet::new());
        for (face, info) in self.faces.iter().zip(&self.info) {
            let SavedInfo::Known(_, round, true, ..) = info else { return None };
            let wall = strip_piece(face);
            if picked.contains(wall) {
                continue;
            }
            let all = !round.is_empty() && round.iter().all(|f| picked.contains(strip_piece(f)));
            if all {
                inside.insert(wall)
            } else {
                open.insert(wall)
            };
        }
        inside.retain(|wall| !open.contains(wall));
        Some(inside)
    }
}

/// Whether a round's whole warning is a sentence the releases wrote for a radius reduced to fit: the
/// first time, or of a round that kept its reduced radius when a later release opened the design.
/// They joined whatever else a round had to say, a lost pick too, to the same text, so such a
/// sentence alone says that no pick was lost.
fn only_reduced(warning: &serde_json::Value) -> bool {
    const KEPT: &str = ", as it was saved; change its radius or its fit to get the largest that fits now";
    let sizes = |s: &str| s.split(", ").all(|n| n.parse::<f64>().is_ok_and(|n| n.is_finite() && n > 0.0));
    let count = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
    let Some(rest) = warning.as_str().and_then(|w| w.strip_prefix("the radius is reduced to ")) else { return false };
    let one = |r: &str| r.strip_suffix(" mm").is_some_and(sizes);
    let some = |r: &str| {
        let told = r.strip_suffix(" edges").and_then(|r| r.split_once(" mm on "));
        told.is_some_and(|(size, edges)| sizes(size) && edges.split_once(" of ").is_some_and(|(n, all)| count(n) && count(all)))
    };
    rest.strip_suffix(", the largest that fits these edges").is_some_and(one)
        || rest.strip_suffix(", the largest that fits them").is_some_and(some)
        || rest.strip_suffix(KEPT).is_some_and(|r| one(r) || some(r))
}

/// Whether a round's whole warning is what 0.67.1 and 0.69.0 wrote of a varying radius that failed along
/// the tangent chain of the one picked edge, at `pick`, and ran on that edge alone. It names the point
/// picked, so the edge was found: no pick was lost. The file holds no kind beside the text. Another note in
/// the same text, which they joined with "; ", is no such warning.
fn only_alone(warning: &serde_json::Value, pick: Vec3) -> bool {
    const SHARP: &str = "1 edge that the picked edge runs on into smoothly is still sharp because the round takes the picked edges alone \
                         (to blend it too, pick it in another fillet, which may fail where the edges meet)";
    let place = |s: &str| -> Option<Vec3> {
        let [x, y, z] = <[f64; 3]>::try_from(s.split(", ").map(|n| n.parse().ok()).collect::<Option<Vec<f64>>>()?).ok()?;
        [x, y, z].iter().all(|n: &f64| n.is_finite()).then(|| Vec3::new(x, y, z))
    };
    let read = || {
        let rest = warning.as_str()?.strip_prefix("the radius could not run along the tangent chain of the edge at (")?;
        let (at, rest) = rest.split_once("), so the round takes that edge alone (the operation failed: SMLib variable fillet: ")?;
        let (cause, sharp) = rest.split_once("); ")?;
        let sharp = sharp.strip_prefix(SHARP)?;
        // 0.69.0 says where the sharp edge is as well.
        let told = sharp.is_empty() || sharp.strip_prefix("; a point on it: (").and_then(|p| place(p.strip_suffix(')')?)).is_some();
        // The place is written to three decimals.
        let near = |a: f64, b: f64| (a - b).abs() <= 5.1e-4;
        let at = place(at)?;
        Some(told && !cause.contains("; ") && near(at.x, pick.x) && near(at.y, pick.y) && near(at.z, pick.z))
    };
    read().unwrap_or(false)
}

impl SavedPieces {
    /// Those of a saved model's records (`model` of the container's manifest), which the caller has
    /// found to be a release's for exactly the design being read. `None` when they do not read.
    pub fn read(model: serde_json::Value) -> Option<SavedPieces> {
        serde_json::from_value(model).ok()
    }

    /// The faces of `body` in the model that the round or chamfer `id` was given, which ran without a
    /// word, or with none but that its radius was reduced to fit ([`only_reduced`]): one that builds
    /// may have left out a pick it lost and said so, and nothing saved with a warning tells which
    /// kind it is. `before` is the feature just before it in the design. `alone`, the place of the one pick
    /// of a round whose radius varies, lets the warning pass that it ran on that edge alone
    /// ([`only_alone`]).
    fn given(&self, id: u64, before: u64, body: &str, alone: Option<Vec3>) -> Option<&[String]> {
        let at = self.features.iter().position(|f| f.id == id)?;
        let (last, own) = (self.features.get(at.checked_sub(1)?)?, self.features.get(at)?);
        let harmless = |w: &serde_json::Value| only_reduced(w) || alone.is_some_and(|pick| only_alone(w, pick));
        if last.id != before || !last.ran() || !own.ran() || !own.warning.as_ref().is_none_or(harmless) {
            return None;
        }
        let state = self.states.get(last.state?)?;
        let held = |&(first, count): &(usize, usize)| self.model_bodies.get(first..first.checked_add(count)?);
        let body = state.bodies.iter().filter_map(held).flatten().find(|b| b.name == body)?;
        self.names.get(body.names).map(|n| n.faces.as_slice())
    }

    /// Whether the Delete Face `id`, which picked the faces named `picked` (of `body`, where it says which),
    /// took the faces they closed in as well, and no other. So it was where the body it changed lacks the walls
    /// picked and every wall whose neighbours were all picked, has all the others, and has no new one. Anything
    /// the model does not say, or a word of warning, counts as no.
    pub(crate) fn took_closed_in(&self, id: u64, body: Option<&str>, picked: &[String]) -> bool {
        self.closed_in_taken(id, body, picked).unwrap_or(false)
    }

    fn closed_in_taken(&self, id: u64, body: Option<&str>, picked: &[String]) -> Option<bool> {
        let at = self.features.iter().position(|f| f.id == id)?;
        let (last, own) = (self.features.get(at.checked_sub(1)?)?, self.features.get(at)?);
        if last.errored || !own.ran() || own.warning.as_ref().is_some_and(|w| !w.is_null()) {
            return None;
        }
        let bodies = |of: &SavedFeature| -> Option<Vec<&SavedBody>> {
            let run = |&(first, count): &(usize, usize)| self.model_bodies.get(first..first.checked_add(count)?);
            Some(self.states.get(of.state?)?.bodies.iter().map(run).collect::<Option<Vec<_>>>()?.into_iter().flatten().collect())
        };
        let (before, after) = (bodies(last)?, bodies(own)?);
        let mut changed = before.into_iter().filter_map(|was| {
            let now = after.iter().find(|b| b.name == was.name)?;
            (was.key.is_some() && now.key.is_some() && now.key != was.key).then_some((was, now))
        });
        let (Some((was, now)), None) = (changed.next(), changed.next()) else { return None };
        if body.is_some_and(|name| name != was.name) {
            return None;
        }
        let (was, now) = (self.names.get(was.names)?, self.names.get(now.names)?);
        let picked: BTreeSet<&str> = picked.iter().map(|f| strip_piece(f)).collect();
        let (had, has) = (was.walls(), now.walls());
        if picked.is_empty() || !picked.is_subset(&had) || !has.is_subset(&had) {
            return None;
        }
        let inside = was.closed_in(&picked)?;
        let gone: BTreeSet<&str> = had.difference(&has).copied().collect();
        Some(!inside.is_empty() && gone == picked.union(&inside).copied().collect())
    }

    /// What the release had, on `body` as feature `id` was given it, of the walls that `faces` are, or
    /// are pieces of: each wall whole, or every piece of it.
    pub(crate) fn pieces_of(&self, id: u64, before: u64, body: &str, faces: &[FaceName], alone: Option<Vec3>) -> Vec<&str> {
        let walls: Vec<String> = faces.iter().map(|f| strip_piece(&f.to_string()).to_string()).collect();
        let given = self.given(id, before, body, alone).unwrap_or_default().iter().map(String::as_str);
        given.filter(|face| walls.iter().any(|w| w == strip_piece(face))).collect()
    }

    /// Whether on `body`, as feature `id` was given it, the release had the very `faces` that an
    /// edge's name tells it by, one of them at least a piece beside another of the same wall.
    pub(crate) fn has_piece(&self, id: u64, before: u64, body: &str, faces: &[FaceName], alone: Option<Vec3>) -> bool {
        let Some(given) = self.given(id, before, body, alone) else { return false };
        let named: Vec<String> = faces.iter().map(ToString::to_string).collect();
        let has = |face: &String| given.contains(face);
        let beside = |face: &String| given.iter().any(|other| other != face && strip_piece(other) == strip_piece(face));
        named.iter().all(has) && named.iter().any(beside)
    }
}
