//! A Delete Face of a chamfered blind hole's wall, saved by a release that took the hole's floor along
//! (decision 286). The plate is 40 x 30 x 5, the hole's radius 10 and its floor 1 above the plate's
//! underside, the chamfer 1.
use super::*;
use solidcraft_derive::json;
use std::f64::consts::PI;

fn opened(path: &std::path::Path) -> (Session, String) {
    let mut s = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut s, "doc.open", json!({"path": path}));
    let said = s.settle_recheck(true).join(" ");
    (s, said)
}

fn fixture(name: &str) -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures").join(name)
}

/// Whether the design's Delete Face has the mark.
fn marked(s: &Session) -> bool {
    let marks: Vec<bool> = s
        .doc
        .features
        .iter()
        .filter_map(|f| if let solidcraft_doc::FeatureKind::DeleteFace { closed_in, .. } = &f.kind { Some(*closed_in) } else { None })
        .collect();
    assert_eq!(marks.len(), 1, "one Delete Face");
    marks[0]
}

fn plate_long(s: &mut Session, length: f64) {
    let plate = json!({"corner": [0, 0, 0], "length": length, "width": 30, "height": 5, "operation": "new", "body_name": "Plate"});
    run(s, "timeline.redefine", json!({"feature": 1, "command": "solid.box", "params": plate}));
}

/// The plate with the chamfer's 45° cone cut off by its underside: radius 11 at the top, 6 there.
fn cone_through(length: f64) -> f64 {
    length * 150.0 - 5.0 * PI * (121.0 + 66.0 + 36.0) / 3.0
}

/// The plate with the cone stopped by the hole's floor, radius 7 there.
fn cone_on_floor(length: f64) -> f64 {
    length * 150.0 - 4.0 * PI * (121.0 + 77.0 + 49.0) / 3.0
}

/// `delete-face-blind-hole-wall-chamfered-0.77.0.sc`, saved by SolidCraft 0.77.0 (`solidcraft-cli run
/// --save`): the wall alone was picked, and the floor went with it. Nothing is said on opening, and the
/// step takes the floor after an edit of the plate too, and after a save and an open. An edit of its picks
/// makes it a new step, which leaves the floor.
#[test]
fn a_chamfered_blind_holes_floor_that_went_with_the_wall_goes_after_edits_too() {
    let (mut s, said) = opened(&fixture("delete-face-blind-hole-wall-chamfered-0.77.0.sc"));
    assert!(marked(&s));
    assert!(!said.contains("differently"), "{said}");
    assert!(rel(volume(&mut s), cone_through(40.0)) < 1e-6, "{}", volume(&mut s));
    plate_long(&mut s, 50.0);
    assert!(rel(volume(&mut s), cone_through(50.0)) < 1e-6, "{}", volume(&mut s));
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("again.sc");
    run(&mut s, "file.save_as", json!({"path": path}));
    let (mut s, said) = opened(&path);
    assert!(marked(&s), "kept in the file");
    assert!(!said.contains("differently"), "{said}");
    plate_long(&mut s, 60.0);
    assert!(rel(volume(&mut s), cone_through(60.0)) < 1e-6, "{}", volume(&mut s));
    // The same picks again keep it; the wall picked at another place is a pick made now.
    let pick = |at: [f64; 3]| json!({"feature": 5, "command": "face.delete", "params": {"faces": [at], "body": "Plate"}});
    run(&mut s, "timeline.redefine", pick([30.0, 15.0, 2.5]));
    assert!(marked(&s), "an edit that changes nothing");
    run(&mut s, "timeline.redefine", pick([10.0, 15.0, 2.5]));
    assert!(!marked(&s));
    assert!(rel(volume(&mut s), cone_on_floor(60.0)) < 1e-6, "{}", volume(&mut s));
}

/// `delete-face-pocket-walls-chamfered-0.77.0.sc`: a pocket 20 x 12 and 5 deep in a plate 40 x 30 x 20,
/// its mouth chamfered by 1 and its four walls picked. 0.77.0 left the floor there, so the step gets no mark:
/// the slopes run from 22 x 14 at the top to 12 x 4 on the floor.
#[test]
fn a_chamfered_pockets_floor_that_stayed_gets_no_mark() {
    let (mut s, said) = opened(&fixture("delete-face-pocket-walls-chamfered-0.77.0.sc"));
    assert!(!marked(&s));
    assert!(!said.contains("differently"), "{said}");
    let pocket = 5.0 / 6.0 * (22.0 * 14.0 + 4.0 * 17.0 * 9.0 + 12.0 * 4.0);
    assert!(rel(volume(&mut s), 24000.0 - pocket) < 1e-6, "{}", volume(&mut s));
}

/// `delete-face-blind-hole-wall-chamfered-scx-0.4.0.sc`, the same plate saved by a build on scx 0.4.0, which
/// left the floor: no mark, and the floor stays after an edit.
#[test]
fn a_blind_holes_floor_that_stayed_gets_no_mark() {
    let (mut s, said) = opened(&fixture("delete-face-blind-hole-wall-chamfered-scx-0.4.0.sc"));
    assert!(!marked(&s));
    assert!(!said.contains("differently"), "{said}");
    plate_long(&mut s, 50.0);
    assert!(rel(volume(&mut s), cone_on_floor(50.0)) < 1e-6, "{}", volume(&mut s));
}

/// The 0.77.0 design without the model it was saved with (as plain JSON): nothing shows that the floor went, so the step is
/// built as one made now and leaves it.
#[test]
fn a_design_without_its_saved_model_gets_no_mark() {
    let dir = tempfile::tempdir().unwrap();
    let bytes = std::fs::read(fixture("delete-face-blind-hole-wall-chamfered-0.77.0.sc")).unwrap();
    let mut zip = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
    let mut text = String::new();
    std::io::Read::read_to_string(&mut zip.by_name("document.json").unwrap(), &mut text).unwrap();
    let path = dir.path().join("plate.json");
    std::fs::write(&path, text).unwrap();
    let (mut s, _) = opened(&path);
    assert!(!marked(&s));
    assert!(rel(volume(&mut s), cone_on_floor(40.0)) < 1e-6, "{}", volume(&mut s));
}
