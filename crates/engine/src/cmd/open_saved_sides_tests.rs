//! Which face has the first distance of a two-sided Chamfer at an upright edge (behaviour decision 288).
//! The block is 60 x 40 x 30 with a slot 20 wide, 24 deep and 18 high open at its front (y = 0); the
//! volumes a chamfer takes away are worked out by hand from the six prisms at the slot's mouth less what
//! they share at its corners, for the first distance on the block's own faces and on the slot's walls.

use serde_json::{Value, json};
use solidcraft_doc::{Document, FeatureKind, first_sides};

use super::open_kept_tests::with_stale_model;
use crate::Session;

/// The six edges of the slot's mouth: on the top, then on the front.
const MOUTH: [[f64; 3]; 6] = [[20.0, 12.0, 30.0], [40.0, 12.0, 30.0], [30.0, 24.0, 30.0], [20.0, 0.0, 20.0], [40.0, 0.0, 20.0], [30.0, 0.0, 12.0]];
const BLOCK: f64 = 60.0 * 40.0 * 30.0 - 20.0 * 24.0 * 18.0;
/// What 3 and 5 take away with the 3 along the front at the slot's upright edges, as in SolidCraft 0.77.0.
const ON_THE_FRONT: f64 = 946.0;
/// And along the slot's walls, as in rounds 46 to 56.
const ON_THE_WALLS: f64 = 974.0;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    s.execute(id, &p).unwrap_or_else(|e| panic!("{id}: {e}"))
}

fn slotted() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 60, "width": 40, "height": 30, "body_name": "P"}));
    run(&mut s, "solid.box", json!({"corner": [20, -5, 12], "length": 20, "width": 29, "height": 30, "operation": "cut", "targets": ["P"]}));
    s
}

/// The slotted block with its mouth chamfered 3 and 5.
fn chamfered() -> Session {
    let mut s = slotted();
    run(&mut s, "solid.chamfer", json!({"body": "P", "edges": MOUTH, "distance": 3, "distance2": 5}));
    s
}

fn volume(s: &Session) -> f64 {
    solidcraft_kernel::measure(&s.model.state().body("P").unwrap().body).unwrap().volume
}

fn takes(s: &Session, away: f64) {
    let volume = volume(s);
    assert!((BLOCK - volume - away).abs() < 1e-5, "{} taken away, not {away}", BLOCK - volume);
}

fn chamfer(doc: &Document) -> &solidcraft_doc::Feature {
    doc.features.iter().find(|f| matches!(f.kind, FeatureKind::Chamfer { .. })).unwrap()
}

fn kept(s: &Session) -> Vec<(String, String)> {
    chamfer(&s.doc).first_sides.iter().map(|k| (k.edge.clone(), k.face.clone())).collect()
}

/// `s` with the Chamfer's first sides `sides`, evaluated.
fn with_sides(s: &mut Session, sides: Vec<first_sides::FirstSide>) {
    let mut doc = (*s.doc).clone();
    let id = chamfer(&doc).id;
    doc.feature_mut(id).unwrap().first_sides = sides;
    s.set_doc(doc);
    s.refresh();
}

/// `s` as rounds 46 to 56 built it.
fn as_round_55(s: &mut Session) {
    let before = s.model.state_before(chamfer(&s.doc).id);
    let sides = first_sides::other_first_sides(&s.doc, &before, chamfer(&s.doc)).swap_remove(0);
    with_sides(s, sides);
}

/// The design and model of `s`, saved by a build that didn't keep the first sides.
fn saved_before(dir: &std::path::Path, s: &Session, model: bool) -> std::path::PathBuf {
    let mut doc = (*s.doc).clone();
    doc.format_pending.retain(|name| name != "chamfer-first-sides");
    let saved = s.model.saved(&s.doc).unwrap();
    let id = chamfer(&doc).id;
    doc.feature_mut(id).unwrap().first_sides.clear();
    if model {
        return with_stale_model(dir, "saved.sc", &doc, &saved);
    }
    let path = dir.join("bare.sc");
    std::fs::write(&path, solidcraft_io::write_design_container(&doc).unwrap()).unwrap();
    path
}

fn opened(path: &std::path::Path) -> (Session, Vec<String>) {
    let mut s = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut s, "doc.open", json!({"path": path}));
    let said = s.settle_recheck(true);
    (s, said)
}

/// A new chamfer has its first distance along the block's own front at both upright edges, keeps that by
/// name, and Flip gives it to the other faces everywhere: 5 and 3 without it.
#[test]
fn a_new_chamfer_has_the_first_distance_on_the_front_and_keeps_it() {
    let mut s = chamfered();
    takes(&s, ON_THE_FRONT);
    let names = kept(&s);
    assert_eq!(names.len(), 2, "{names:?}");
    assert!(names.iter().all(|(edge, face)| face.starts_with("F1:-y") && edge.contains("F2:")), "{names:?}");
    let name = chamfer(&s.doc).name.clone();
    run(&mut s, "timeline.edit", json!({"feature": name, "set": {"flip": true}}));
    assert_eq!(kept(&s), names, "Flip stays a choice of its own");
    // 5 along the block's faces and 3 down the walls.
    takes(&s, 986.0);
}

/// A chamfer saved by round 55 has the first distance on the slot's walls, and keeps it there as it opens
/// and after another size, where the rule alone would swap it. Nothing is said: nothing came out otherwise.
#[test]
fn a_chamfer_saved_with_the_sides_of_round_55_keeps_them() {
    let mut old = chamfered();
    as_round_55(&mut old);
    takes(&old, ON_THE_WALLS);
    let dir = tempfile::tempdir().unwrap();
    let (mut s, said) = opened(&saved_before(dir.path(), &old, true));
    takes(&s, ON_THE_WALLS);
    assert!(said.is_empty(), "{said:?}");
    let names = kept(&s);
    assert!(names.len() == 2 && names.iter().all(|(_, face)| face.starts_with("F2:")), "{names:?}");
    // 5 and 3 on the same faces: what 3 and 5 on the others take away at the upright edges.
    let name = chamfer(&s.doc).name.clone();
    run(&mut s, "timeline.edit", json!({"feature": name, "set": {"distance": 5, "distance2": 3}}));
    takes(&s, 974.0);
    assert_eq!(kept(&s), names);
}

/// A chamfer SolidCraft 0.77.0 saved keeps 0.77.0's sides, and so does one a round opened and saved again
/// with the body it had: neither says anything.
#[test]
fn a_chamfer_saved_with_the_sides_of_solidcraft_0_77_keeps_them() {
    let dir = tempfile::tempdir().unwrap();
    let (s, said) = opened(&saved_before(dir.path(), &chamfered(), true));
    takes(&s, ON_THE_FRONT);
    assert!(said.is_empty(), "{said:?}");
    assert!(kept(&s).iter().all(|(_, face)| face.starts_with("F1:-y")), "{:?}", kept(&s));
}

/// Without a saved body the rule of a new chamfer holds, and where the saved body shows no choice of
/// sides (it is of other sizes) too: then the difference is said, as any other.
#[test]
fn a_chamfer_whose_saved_body_shows_no_sides_goes_by_the_rule() {
    let dir = tempfile::tempdir().unwrap();
    let mut old = chamfered();
    as_round_55(&mut old);
    let (s, _) = opened(&saved_before(dir.path(), &old, false));
    takes(&s, ON_THE_FRONT);

    let mut other = slotted();
    run(&mut other, "solid.chamfer", json!({"body": "P", "edges": MOUTH, "distance": 2, "distance2": 4}));
    let mut saved = chamfered().model.saved(&chamfered().doc).unwrap();
    saved.bodies = other.model.saved(&other.doc).unwrap().bodies;
    let mut doc = (*chamfered().doc).clone();
    let id = chamfer(&doc).id;
    doc.feature_mut(id).unwrap().first_sides.clear();
    let (s, said) = opened(&with_stale_model(dir.path(), "other.sc", &doc, &saved));
    assert!(said.iter().any(|line| line.contains('P')), "{said:?}");
    assert!(chamfer(&s.doc).first_sides.iter().all(|k| k.face.starts_with("F1:-y")), "{:?}", kept(&s));
}

/// An earlier step that changes keeps the sides: a deeper, lower slot under a chamfer that has the walls first.
#[test]
fn an_edit_upstream_does_not_swap_the_distances() {
    let mut s = slotted();
    run(&mut s, "solid.chamfer", json!({"body": "P", "edges": [MOUTH[3], MOUTH[4]], "distance": 3, "distance2": 5, "tangent_chain": false}));
    as_round_55(&mut s);
    let names = kept(&s);
    let slot = s.doc.features.iter().find(|f| matches!(f.kind, FeatureKind::Box { .. }) && f.id == 2).unwrap().name.clone();
    // Its left wall in line with nothing before, now 5 further left: the edge is made anew.
    run(&mut s, "timeline.edit", json!({"feature": slot, "set": {"corner": [15, -5, 12], "length": 25}}));
    assert_eq!(kept(&s), names);
    let state = s.model.state();
    let body = &state.body("P").unwrap().body;
    let ends = |x: f64, y: f64| {
        let near =
            |e: usize| solidcraft_kernel::edge_distance(body, e, solidcraft_values::Vec3::new(x, y, 20.0)).ok().flatten().is_some_and(|d| d < 1e-6);
        (0..body.edge_count()).any(near)
    };
    for (x, out) in [(15.0, -1.0), (40.0, 1.0)] {
        assert!(ends(x, 3.0) && ends(x + out * 5.0, 0.0), "3 along the wall, 5 along the front at x = {x}");
    }
}
