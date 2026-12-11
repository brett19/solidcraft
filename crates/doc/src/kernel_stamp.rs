//! The kernel a design was built on (`docs/design/kernel-layer.md` §5, "Designs record their
//! kernel"): a design saved on a route other than all solidcore records the route, the kernels'
//! versions and a digest of each feature's face and edge names; opened on another route, it
//! replays in full (the model cache's identity holds the route) and says which features name
//! their faces differently here, or failed here. Nothing is refused: the design opens as any
//! other, and saving it records the route it was saved under.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::eval::{Model, ModelBody};

/// What a design records of the route that built it ([`stamp`]). Left out on the all-solidcore
/// route, so every design built there keeps its bytes.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DesignKernel {
    /// The route ([`solidcraft_kernel::route_spelling`]): each operation not on solidcore by
    /// name, `*` for the kernel asked first for the rest.
    #[serde(default)]
    pub route: BTreeMap<String, String>,
    /// Each kernel on the route by name, with its version.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub versions: BTreeMap<String, String>,
    /// Per feature (`F<id>`), a digest of the face and edge names of the bodies it made or
    /// changed ([`name_digests`]).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub names: BTreeMap<String, String>,
}

/// What a design built in `model` records of this process's route: `None` on the all-solidcore
/// route (nothing computed then).
pub fn stamp(model: &Model) -> Option<DesignKernel> {
    let route = solidcraft_kernel::route_spelling();
    if route.is_empty() {
        return None;
    }
    Some(DesignKernel { route, versions: solidcraft_kernel::kernel_route().versions, names: name_digests(model) })
}

/// Per feature that built (`F<id>`), a digest of the face and edge names of the bodies it made
/// or changed: each such body's name, then its face names and its edge names, each sorted.
/// A feature that failed, was skipped or changed no body has none.
pub fn name_digests(model: &Model) -> BTreeMap<String, String> {
    let mut out = BTreeMap::new();
    let mut before: Option<&std::sync::Arc<crate::eval::ModelState>> = None;
    for r in &model.results {
        if r.skipped {
            continue;
        }
        let prior = before.replace(&r.state);
        if r.error.is_some() {
            continue;
        }
        let touched: Vec<&ModelBody> = r
            .state
            .bodies
            .iter()
            .filter(|b| !prior.is_some_and(|p| p.bodies.iter().any(|o| o.name == b.name && o.body.same_shape(&b.body))))
            .collect();
        if touched.is_empty() {
            continue;
        }
        let mut hash = Sha256::new();
        for b in touched {
            // The edges' names as a set (decision 27): hashed sorted, they need no edge's place.
            hash_names(&mut hash, b, crate::naming::edge_name_set(b));
        }
        let digest = hash.finalize();
        out.insert(format!("F{}", r.id), digest.iter().take(8).map(|b| format!("{b:02x}")).collect());
    }
    out
}

/// Adds body `b`'s name, its face names and `edges`, its edge names, each list sorted, to `hash`.
fn hash_names(hash: &mut Sha256, b: &ModelBody, edges: Vec<String>) {
    hash.update(b.name.as_bytes());
    hash.update([0]);
    for names in [crate::naming::face_names(b).to_vec(), edges] {
        let mut names = names;
        names.sort_unstable();
        for n in names {
            hash.update(n.as_bytes());
            hash.update([1]);
        }
        hash.update([2]);
    }
}

/// What opening a design that records `recorded` (`None`: all solidcore) says when this process
/// runs another route, after the replay in `model`: the two routes, then the features whose
/// names differ here and those that failed here but built on the recorded route. Nothing when
/// the routes are the same.
pub fn differences(recorded: Option<&DesignKernel>, model: &Model) -> Vec<String> {
    let running = solidcraft_kernel::route_spelling();
    let empty = BTreeMap::new();
    let was = recorded.map_or(&empty, |k| &k.route);
    if *was == running {
        return Vec::new();
    }
    let words = solidcraft_kernel::route_spelling_words;
    let mut out = vec![format!(
        "This design was built on the kernel route \"{}\"; this run uses \"{}\", so it was rebuilt on this route",
        words(was),
        words(&running)
    )];
    let Some(recorded) = recorded.filter(|k| !k.names.is_empty()) else { return out };
    let now = name_digests(model);
    let named = |key: &str| {
        let id = key.strip_prefix('F').and_then(|n| n.parse::<u64>().ok());
        id.and_then(|id| model.result(id)).map_or_else(|| key.to_owned(), |r| format!("{} ({key})", r.name))
    };
    let (mut differ, mut failed) = (Vec::new(), Vec::new());
    for (key, digest) in &recorded.names {
        match now.get(key) {
            Some(d) if d == digest => {}
            Some(_) => differ.push(named(key)),
            None => failed.push(named(key)),
        }
    }
    if !differ.is_empty() {
        out.push(format!("Features whose faces and edges are named differently on this route: {}", differ.join(", ")));
    }
    if !failed.is_empty() {
        out.push(format!("Features that built on the recorded route but not on this one: {}", failed.join(", ")));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Document, FeatureKind};

    fn feature(doc: &mut Document, kind: serde_json::Value) -> u64 {
        let kind: FeatureKind = serde_json::from_value(kind).unwrap();
        doc.add_feature(kind, None).unwrap()
    }

    /// Two boxes and a cut through one: each feature that built has a digest of its bodies'
    /// names, the same on every build of the design, and one that changed no body has none.
    fn built() -> (Document, Model, [u64; 3]) {
        let mut doc = Document::new("kernel stamp");
        let a = feature(
            &mut doc,
            serde_json::json!({"type": "box", "corner": [0.0, 0.0, 0.0], "length": "10", "width": "10", "height": "10", "operation": "new_body"}),
        );
        let b = feature(
            &mut doc,
            serde_json::json!({"type": "box", "corner": [20.0, 0.0, 0.0], "length": "10", "width": "10", "height": "10", "operation": "new_body"}),
        );
        let cut = feature(
            &mut doc,
            serde_json::json!({"type": "cylinder", "base": [5.0, 5.0, -1.0], "axis": [0.0, 0.0, 1.0], "radius": "2", "height": "20", "operation": "cut"}),
        );
        let mut model = Model::new();
        model.evaluate(&doc);
        assert!(model.results.iter().all(|r| r.error.is_none()), "{:?}", model.results.iter().map(|r| &r.error).collect::<Vec<_>>());
        (doc, model, [a, b, cut])
    }

    #[test]
    fn each_feature_that_built_has_a_digest_of_its_names() {
        let (doc, model, [a, b, cut]) = built();
        let digests = name_digests(&model);
        let keys: Vec<String> = [a, b, cut].iter().map(|id| format!("F{id}")).collect();
        assert_eq!(digests.keys().cloned().collect::<Vec<_>>(), keys, "{digests:?}");
        assert!(digests.values().all(|d| d.len() == 16), "{digests:?}");
        assert_ne!(digests[&keys[0]], digests[&keys[1]], "two boxes have bodies of different names");
        let mut again = Model::new();
        again.evaluate(&doc);
        assert_eq!(name_digests(&again), digests, "a rebuild names them alike");
    }

    /// A design built here records this run's route; one that records nothing was built on
    /// solidcore, so it opens saying it was rebuilt on this route, as does one that records the
    /// empty route; one built on this route opens with nothing said; one built on another route
    /// says so, then which features name their faces differently here and which built only there.
    ///
    /// Test change: unstamped means built on solidcore (main's rule); this branch builds on scx,
    /// so the warning is expected. For the same reason a design built here records scx's route
    /// (`stamp` is `Some`, owner ruling 2026-12-09: saves stamp scx) and the running route reads
    /// "all scx" where main's read "all solidcore"; and a route of `*` alone reads "all alt", not
    /// main's "alt first, solidcore the rest", because this branch has no solidcore to run the
    /// rest (`route_spelling_words`). The checks on which features differ or failed are main's.
    #[test]
    fn opened_on_another_route_it_says_what_differs() {
        let (_, model, [a, b, _]) = built();
        let running = solidcraft_kernel::route_spelling();
        let running_words = format!("\"{}\"", solidcraft_kernel::route_spelling_words(&running));
        let stamped = stamp(&model);
        assert_eq!(stamped.as_ref().map(|k| &k.route), Some(&running), "a design built here records this run's route");
        let unstamped = differences(None, &model);
        assert_eq!(unstamped.len(), 1, "{unstamped:?}");
        assert!(unstamped[0].contains("\"all solidcore\"") && unstamped[0].contains(&running_words), "{unstamped:?}");
        let empty_route = DesignKernel::default();
        assert_eq!(differences(Some(&empty_route), &model), unstamped, "an empty route is all solidcore");
        assert!(differences(stamped.as_ref(), &model).is_empty(), "built on this route: nothing said");
        let mut names = name_digests(&model);
        names.insert(format!("F{a}"), "0000000000000000".into());
        names.insert("F999".into(), "0000000000000000".into());
        let recorded = DesignKernel { route: BTreeMap::from([("*".to_owned(), "alt".to_owned())]), versions: BTreeMap::new(), names };
        let said = differences(Some(&recorded), &model);
        assert_eq!(said.len(), 3, "{said:?}");
        assert!(said[0].contains("\"all alt\"") && said[0].contains(&running_words), "{said:?}");
        assert!(said[1].contains(&format!("(F{a})")) && !said[1].contains(&format!("F{b}")), "{said:?}");
        assert!(said[2].ends_with("F999"), "{said:?}");
    }

    /// The field reads back as saved, and a design without it saves none.
    #[test]
    fn a_design_reads_its_kernel_back_and_one_without_saves_none() {
        let (mut doc, model, _) = built();
        let saved = doc.to_json();
        assert!(!saved.contains("\"kernel\""), "all solidcore: no field");
        doc.kernel = Some(DesignKernel {
            route: BTreeMap::from([("fillet".to_owned(), "alt".to_owned())]),
            versions: BTreeMap::from([("alt".to_owned(), "1.0".to_owned())]),
            names: name_digests(&model),
        });
        let saved = doc.to_json();
        let opened = Document::from_json(&saved).unwrap();
        assert_eq!(opened.kernel, doc.kernel);
        assert_eq!(opened.to_json(), saved, "saved again, the same bytes");
    }

    /// The stamp hashes a body's edge names as a set, read from how many edges share each name
    /// (decision 27), and gives the bytes the full names gave: on a box and on a loft with a
    /// NURBS wall, with their own face names (no edge name repeats) and with one name for every
    /// face (every edge's name repeats), the digest of `edge_name_set` is that of `edge_names`.
    #[test]
    fn the_stamp_hashes_edge_names_from_their_counts_alike() {
        use solidcraft_values::{Loop2, Plane, Vec2, Vec3};
        let at = |z: f64| Plane { origin: Vec3::new(0.0, 0.0, z), x: Vec3::X, y: Vec3::Y };
        let square = Loop2::polygon(&[Vec2::new(-12.0, -12.0), Vec2::new(12.0, -12.0), Vec2::new(12.0, 12.0), Vec2::new(-12.0, 12.0)]);
        let loft = solidcraft_kernel::loft(&[(at(0.0), Loop2::circle(Vec2::ZERO, 10.0)), (at(30.0), square)]).unwrap();
        let block = solidcraft_kernel::box_solid(Vec3::ZERO, Vec3::new(8., 4., 2.)).unwrap();
        for (label, body) in [("box", block), ("loft", loft)] {
            let own = ModelBody::new("Own".into(), body.clone(), 1);
            let mut shared = ModelBody::new("Shared".into(), body, 1);
            let faces = crate::naming::face_names(&own).len();
            shared.names = crate::naming::NameCell::known(std::sync::Arc::new(vec!["shared".into(); faces]));
            for (case, b, repeats) in [("own", own, false), ("shared", shared, true)] {
                let full = crate::naming::edge_names(&b);
                assert_eq!(full.iter().any(|n| n.contains('~')), repeats, "{label}, {case}: {full:?}");
                let digest = |edges: Vec<String>| {
                    let mut hash = Sha256::new();
                    hash_names(&mut hash, &b, edges);
                    hash.finalize().to_vec()
                };
                assert_eq!(digest(crate::naming::edge_name_set(&b)), digest(full), "{label}, {case}");
            }
        }
    }
}
