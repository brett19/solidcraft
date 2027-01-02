//! Plain parts: a block 20 x 10 x 5 (or a ring's half), a Boundary Surface from its edges, thickened
//! 2 to the side the sheet faces. Where the slab lies says which side that is.

use serde_json::{Value, json};
use solidcraft_doc::{NetworkSide, network_side_mut, network_side_of};

use crate::Session;

fn run(s: &mut Session, command: &str, params: Value) -> Value {
    s.execute(command, &params).unwrap_or_else(|e| panic!("{command} {params}: {e}"))
}

/// The slab `W` between its lowest and highest z.
fn slab(s: &mut Session) -> [f64; 2] {
    let m = run(s, "inspect.measure", json!({"bodies": ["W"]}));
    [&m["bodies"][0]["bbox"]["min"][2], &m["bodies"][0]["bbox"]["max"][2]].map(|z| z.as_f64().unwrap())
}

/// A block under z = 0, a Boundary Surface `S` across its top from the four top edges, and `W`
/// thickened from it.
fn part(length: f64) -> Session {
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "Base"}));
    run(&mut s, "sketch.rectangle.two_point", json!({"p0": [0, 0], "p1": [length, 10]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "solid.extrude", json!({"sketch": "Base", "distance": -5, "operation": "new", "body_name": "B"}));
    let edge = |x: f64, y: f64| json!({"body": "B", "edges": [[x, y, 0.0]]});
    let half = length / 2.0;
    run(&mut s, "surface.boundary", json!({"u": [edge(half, 0.0), edge(half, 10.0)], "v": [edge(0.0, 5.0), edge(length, 5.0)], "body_name": "S"}));
    run(&mut s, "surface.thicken", json!({"bodies": ["S"], "thickness": 2, "body_name": "W"}));
    s
}

fn network(s: &Session) -> u64 {
    s.doc.features.iter().find(|f| network_side_of(&f.kind).is_some()).unwrap().id
}

fn side(s: &Session) -> Option<NetworkSide> {
    network_side_of(&s.doc.feature(network(s)).unwrap().kind).unwrap().clone()
}

/// The design of `s` with the side of its Boundary Surface taken out, as an older version saved it.
fn older(s: &Session) -> solidcraft_doc::Document {
    let mut doc = (*s.doc).clone();
    *network_side_mut(&mut doc.feature_mut(network(s)).unwrap().kind).unwrap() = None;
    doc
}

/// A new step saves its side with the command that makes it, and a rebuild turns the sheet to the
/// side saved: the other side gives the slab on the other side.
#[test]
fn a_new_boundary_surface_saves_its_side_and_a_rebuild_keeps_it() {
    let mut s = part(20.0);
    let Some(NetworkSide::Said(saved)) = side(&s) else { panic!("{:?}", side(&s)) };
    let there = slab(&mut s);
    assert!((there[1] - there[0] - 2.0).abs() < 1e-6, "{there:?}");
    let mut doc = (*s.doc).clone();
    *network_side_mut(&mut doc.feature_mut(network(&s)).unwrap().kind).unwrap() = Some(NetworkSide::Said(saved.turned()));
    let mut other = Session::opened(doc, None);
    let over = slab(&mut other);
    assert!((over[0] + there[1]).abs() < 1e-6 && (over[1] + there[0]).abs() < 1e-6, "{there:?} turned over: {over:?}");
    assert_eq!(side(&other), Some(NetworkSide::Said(saved.turned())), "the side saved stands");
}

/// `s` as a version that built its sheet facing `turned` away from this build's saw it, and the model
/// that version saved.
fn saved_facing(s: &Session, turned: bool) -> (Session, solidcraft_doc::SavedModel) {
    let Some(NetworkSide::Said(built)) = side(s) else { panic!("{:?}", side(s)) };
    let mut doc = (*s.doc).clone();
    let was = if turned { built.turned() } else { built };
    *network_side_mut(&mut doc.feature_mut(network(s)).unwrap().kind).unwrap() = Some(NetworkSide::Said(was));
    let before = Session::opened(doc, None);
    let saved = crate::cmd::file::saved_geometry_now(&before, &before.doc).unwrap().0;
    (before, saved)
}

/// An older design whose saved model shows the sheet facing the other way than this build makes it:
/// the open turns it back, says nothing and leaves nothing unsaved. An edit upstream keeps it.
#[test]
fn an_older_design_keeps_the_side_its_saved_model_shows() {
    let s = part(20.0);
    for turned in [false, true] {
        let (mut before, saved) = saved_facing(&s, turned);
        let shown = slab(&mut before);

        let mut opened = Session::opened(older(&s), None);
        opened.mark_saved();
        assert_eq!(super::settle(&mut opened, Some(&saved)), Vec::<String>::new());
        assert_eq!(side(&opened), side(&before));
        assert!(!opened.is_dirty() && opened.undo.is_empty(), "nothing unsaved, no undo step");
        assert_eq!(slab(&mut opened), shown);

        // The block made longer: the slab stays on its side.
        run(&mut opened, "timeline.edit", json!({"feature": "Extrude1", "set": {"extent": {"distance": "7"}}}));
        assert_eq!(slab(&mut opened), shown);
    }
}

/// Without a saved model the side is the one built, and saved. The open says that a later step goes
/// by it; a design with no such step says nothing.
#[test]
fn an_older_design_without_a_saved_model_says_that_the_side_may_differ() {
    let s = part(20.0);
    let mut opened = Session::opened(older(&s), None);
    let said = super::settle(&mut opened, None);
    let [line] = said.as_slice() else { panic!("{said:?}") };
    assert!(line.contains("may face another way") && line.contains("goes by the side it faces"), "{line}");
    assert!(matches!(side(&opened), Some(NetworkSide::Said(_))));
    assert!(super::settle(&mut opened, None).is_empty(), "said once");

    let mut doc = older(&s);
    doc.features.retain(|f| !matches!(f.kind, solidcraft_doc::FeatureKind::Thicken { .. }));
    let mut alone = Session::opened(doc, None);
    assert_eq!(super::settle(&mut alone, None), Vec::<String>::new());
}

/// A file thinned to its last state shows the sheet only as the design ends. One that no later step
/// changed gives its side. One reversed by a later step, after the slab was made from it, says
/// nothing of the side it was made with: the sheet keeps the side built, and the slab its place.
#[test]
fn a_sheet_changed_since_does_not_say_how_it_was_made() {
    for reversed in [false, true] {
        let mut s = part(20.0);
        if reversed {
            run(&mut s, "surface.reverse_normal", json!({"body": "S"}));
        }
        let there = slab(&mut s);
        let (mut before, saved) = saved_facing(&s, !reversed);
        let shown = slab(&mut before);
        let pieces: Vec<_> = (0..saved.bodies.len()).map(|i| vec![(i, 1)]).collect();
        let (thinned, _, _) = saved.thinned(&pieces, 0).unwrap();
        assert_eq!(thinned.records["states"].as_array().unwrap().len(), 1, "the final state only");
        let mut opened = Session::opened(older(&s), None);
        super::settle(&mut opened, Some(&thinned));
        assert_eq!(slab(&mut opened), shown, "reversed {reversed}");
        assert_eq!(shown == there, reversed, "{shown:?} {there:?}");
    }
}

/// An older design opened in a window and edited twice before its rebuild ends, thickened by 3, then
/// 4: the slab lies on the side saved, nothing is said to have come out differently, and undo gives
/// the earlier slabs on that side.
#[test]
fn an_edit_before_the_rebuild_ends_keeps_the_side_saved() {
    let dir = tempfile::tempdir().unwrap();
    let s = part(20.0);
    let (mut before, saved) = saved_facing(&s, true);
    let up = slab(&mut before)[1] > 1.0;
    let path = crate::cmd::open_kept_tests::with_stale_model(dir.path(), "older.sc", &older(&s), &saved);
    let mut opened = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut opened, "doc.open", json!({"path": path}));
    let thicken = opened.doc.features.iter().find(|f| matches!(f.kind, solidcraft_doc::FeatureKind::Thicken { .. })).unwrap().id;
    for thickness in ["3", "4"] {
        run(&mut opened, "timeline.edit", json!({"feature": thicken, "set": {"thickness": thickness}}));
    }
    let said = opened.settle_recheck(true).join("\n");
    assert!(!said.contains("came out differently"), "{said}");
    for thickness in [4.0, 3.0, 2.0] {
        let want = if up { [0.0, thickness] } else { [-thickness, 0.0] };
        let is = slab(&mut opened);
        assert!((is[0] - want[0]).abs() < 1e-6 && (is[1] - want[1]).abs() < 1e-6, "{is:?}, not {want:?}");
        if thickness > 2.0 {
            run(&mut opened, "edit.undo", json!({}));
        }
    }
    crate::wait_for_kept_designs();
}

/// A side the file has unreadable stays as it is, with its warning, through the next command. An edit
/// of the step saves its side anew.
#[test]
fn a_side_that_could_not_be_read_stays_until_its_step_is_edited() {
    let s = part(20.0);
    let mut doc = (*s.doc).clone();
    let id = network(&s);
    *network_side_mut(&mut doc.feature_mut(id).unwrap().kind).unwrap() = Some(NetworkSide::Unreadable(json!(7)));
    let mut opened = Session::opened(doc, None);
    let warned = |s: &Session| s.model.result(id).unwrap().warning.as_ref().is_some_and(|w| w.contains("could not be read"));
    run(&mut opened, "solid.box", json!({"length": 1, "width": 1, "height": 1, "corner": [50, 0, 0], "body_name": "Far"}));
    assert_eq!(side(&opened), Some(NetworkSide::Unreadable(json!(7))));
    assert!(warned(&opened));
    run(&mut opened, "timeline.edit", json!({"feature": id, "set": {"omit_construction": false}}));
    assert_eq!(side(&opened), side(&s));
    assert!(!warned(&opened));
}
