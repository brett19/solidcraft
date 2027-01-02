//! Designs saved by builds on an earlier scx (behaviour decision 174, APP-99): their saved bodies are read,
//! whatever record format of scx's they are in, and held against the rebuild as those a release saved are.
//! `scx-record-37` files were saved by the CLI of round 54, the last on scx 0.4.0, `scx-record-31` ones by
//! round 42's, `scx-record-27` ones by round 41's, `round-51.1` ones by that round's (keyed by scx's own
//! digest), `solidcore` ones by the release they name.

use super::*;

fn opened(file: &str) -> (Session, String) {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures").join(file);
    let mut s = Session::default();
    let reply = run(&mut s, "doc.open", json!({"path": path, "reuse_import": false}));
    let said = reply["warnings"].as_array().into_iter().flatten().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    (s, said)
}

/// The saved model of `file` as an open reads it: every body of it, and none left unread.
fn saved_volumes(file: &str) -> Vec<f64> {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures").join(file);
    let read = solidcraft_io::read_design_file_to_open(&path.to_string_lossy(), None::<fn(solidcraft_io::DesignPreview)>, false, false);
    let (file, unread) = read.unwrap();
    assert!(file.model.is_none(), "another build's model is never taken as this one's");
    let (stale, unread) = unread.expect("the file keeps a model").read();
    assert!(unread.is_empty(), "{} bodies are not read", unread.len());
    let state = stale.expect("its bodies are read").final_state().unwrap();
    state.bodies.iter().map(|b| solidcraft_kernel::measure(&b.body).unwrap().volume).collect()
}

/// A block of 10 x 20 x 30 comes out as it was saved, and so nothing is said.
#[test]
fn a_block_saved_on_an_earlier_scx_is_held_against_its_rebuild() {
    for file in ["block-scx-record-27.sc", "block-scx-record-31.sc", "block-scx-record-37.sc"] {
        let saved = saved_volumes(file);
        assert!(saved.len() == 1 && (saved[0] - 6000.0).abs() < 1e-9, "{file}: {saved:?}");
        let (mut s, said) = opened(file);
        assert_eq!(said, "", "{file}");
        assert!(!s.is_dirty() && s.doc.find_feature("Block Saved Model").is_none(), "{file}");
        assert!((volume(&mut s) - 6000.0).abs() < 1e-9, "{file}");
    }
}

/// A ball of radius 5 cut flat at z = 3, whose file contradicts itself, was read as the cap by round 42 and
/// is read as the rest of the ball now (behaviour decision 173). The design keeps the cap it was saved with
/// and says so; Use Rebuilt Body shows the rest.
#[test]
fn a_body_that_differs_from_what_an_earlier_scx_saved_is_kept_as_saved() {
    let cap = 52.0 * PI / 3.0;
    let rest = 500.0 * PI / 3.0 - cap;
    let (mut s, said) = opened("ball-cut-flat-scx-record-31.sc");
    assert!(said.contains("Ball came out differently") && !said.contains("could not be read"), "{said}");
    assert!((volume(&mut s) - cap).abs() < 1e-6, "{} for the cap's {cap}", volume(&mut s));
    run(&mut s, "timeline.use_rebuilt", json!({}));
    assert!((volume(&mut s) - rest).abs() < 1e-6, "{} for the rest's {rest}", volume(&mut s));
}

/// A block of 10 x 20 x 30 with a hole of radius 2 through it, its history removed: the shape is the
/// design's own record, not the model beside it, and opens as it is, with nothing said.
#[test]
fn a_body_without_its_history_saved_on_an_earlier_scx_opens_with_its_shape() {
    let want = 6000.0 - 120.0 * PI;
    for record in [27, 31, 37] {
        let file = &format!("block-without-history-scx-record-{record}.sc");
        let saved = saved_volumes(file);
        assert!(saved.len() == 1 && (saved[0] - want).abs() < 1e-6, "{file}: {saved:?}");
        let (mut s, said) = opened(file);
        assert_eq!(said, "", "{file}");
        assert!((volume(&mut s) - want).abs() < 1e-6, "{file}: {}", volume(&mut s));
        assert_eq!(s.doc.features.len(), 1, "{file}: only the body as it was kept");
    }
}

/// A ball of radius 12 bored through its middle by radius 2, saved by round 41, which counted the ball's two
/// poles as edges: 4/3·π·(12² − 2²)^(3/2), read and held against the rebuild with nothing said.
#[test]
fn a_ball_saved_while_its_poles_were_edges_is_read() {
    let want = 4.0 / 3.0 * PI * 140.0 * 140.0_f64.sqrt();
    let saved = saved_volumes("ball-bored-scx-record-27.sc");
    assert!(saved.len() == 1 && (saved[0] - want).abs() < 1e-6, "{saved:?} for {want}");
    let (mut s, said) = opened("ball-bored-scx-record-27.sc");
    assert_eq!(said, "");
    assert!(!s.is_dirty() && (volume(&mut s) - want).abs() < 1e-6);
}

/// Two designs round 42 saved with a step it could not build: it kept that body as it was saved, with nothing
/// to take away. This build makes the step again, and the design still shows one body, the kept one, not both
/// in one place (behaviour decision 180). Undo shows the rebuilt one alone, and Use Rebuilt Body too.
///
/// - `ring-slide-unbuilt-scx-record-31.sc`: a ring 3 / 1 slid 0.3 along Y, 66.415574118 mm³ (`solid_sweep_saved.rs`
///   has the integral), saved short by 0.70.0 with 63.760104203.
/// - `ball-hole-unbuilt-scx-record-31.sc`: a ball of radius 5 less a hole of radius 3 from its middle out,
///   126 pi (`step_ball_blind_hole_saved.rs`), of which 0.69.0 saved the piece cut off: the rest, `500 pi / 3 -
///   126 pi`, is 122 pi / 3.
#[test]
fn a_step_that_builds_again_does_not_double_the_body_kept_for_it() {
    let pi = std::f64::consts::PI;
    for (file, name, kept, rebuilt) in [
        ("ring-slide-unbuilt-scx-record-31.sc", "Slid", 63.760104203, 66.415574118),
        ("ball-hole-unbuilt-scx-record-31.sc", "Ball", 122.0 * pi / 3.0, 126.0 * pi),
    ] {
        let of = |s: &Session| -> Vec<f64> {
            let state = s.model.state();
            let named = state.bodies.iter().filter(|b| b.name.starts_with(name));
            named.map(|b| solidcraft_kernel::measure(&b.body).unwrap().volume).collect()
        };
        let one = |s: &Session, want: f64, when: &str| {
            let got = of(s);
            assert!(got.len() == 1 && rel(got[0], want) < 1e-6, "{file}, {when}: {got:?} for {want}");
            assert!(s.model.state().body(name).is_some(), "{file}, {when}: its name is kept");
        };
        let (mut s, said) = opened(file);
        one(&s, kept, "opened");
        assert!(said.contains(&format!("{name} came out differently")) && said.contains("builds again now"), "{said}");
        assert_eq!(s.doc.features.iter().filter(|f| f.name.contains("Saved Model")).count(), 1, "{file}");
        let features = s.doc.features.len();
        run(&mut s, "edit.undo", json!({}));
        one(&s, rebuilt, "undone");
        run(&mut s, "edit.redo", json!({}));
        one(&s, kept, "redone");
        // Saved and opened again: as it is, with nothing more to say.
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("again.sc");
        run(&mut s, "file.save_as", json!({"path": path}));
        let mut again = Session::default();
        run(&mut again, "doc.open", json!({"path": path}));
        one(&again, kept, "opened again");
        assert!(again.doc.features.len() == features && !again.is_dirty(), "{file}");
        run(&mut s, "timeline.use_rebuilt", json!({"bodies": [name]}));
        one(&s, rebuilt, "the rebuilt body used");
    }
}

/// The `.records` files of the design at `path`: the shapes of its bodies without history, by name.
fn records(path: &std::path::Path) -> std::collections::BTreeMap<String, Vec<u8>> {
    use std::io::Read as _;
    let mut archive = zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap();
    let names: Vec<String> = archive.file_names().map(|n| n.unwrap().into_owned()).filter(|n| n.ends_with(".records")).collect();
    let mut read = |name: &str| {
        let mut bytes = Vec::new();
        archive.by_name(name).unwrap().read_to_end(&mut bytes).unwrap();
        bytes
    };
    names.iter().map(|n| (n.clone(), read(n))).collect()
}

/// The key of a build's scx decides about caches alone (behaviour decision 244): a body without
/// history is the design's only record of its shape, so it opens whatever key the build that froze it
/// had, here with no key known, and saving the design again keeps its bytes. The same block with the
/// hole, 6000 - 120 pi, frozen by round 51.1 (keyed by scx's own digest) and by SolidCraft 0.76.0 on
/// solidcore (no scx at all).
#[test]
fn a_body_without_history_opens_and_keeps_its_bytes_whichever_scx_key_it_was_frozen_under() {
    let want = 6000.0 - 120.0 * PI;
    assert_eq!(solidcraft_kernel::scx_key(), "unknown", "no program recorded a key here");
    for file in ["block-without-history-round-51.1.sc", "block-without-history-0.76.0-solidcore.sc"] {
        let kept = records(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures").join(file));
        assert_eq!(kept.len(), 1, "{file}");
        let (mut s, _) = opened(file);
        assert!(s.model.results.iter().all(|r| r.error.is_none()), "{file}");
        assert!((volume(&mut s) - want).abs() < 1e-6, "{file}: {}", volume(&mut s));
        run(&mut s, "solid.box", json!({"length": 5, "width": 5, "height": 5, "corner": [120, 0, 0], "body_name": "Late"}));
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("again.sc");
        run(&mut s, "file.save_as", json!({"path": path}));
        assert_eq!(records(&path), kept, "{file}: the shape's bytes are kept");
    }
}

/// The same block with its history: the model saved beside it is another build's, so it is never taken
/// as this build's own, and what the design is rebuilt to is the shape it was saved with.
#[test]
fn a_design_saved_under_another_scx_key_is_rebuilt_and_agrees() {
    let want = 6000.0 - 120.0 * PI;
    for file in ["block-bored-round-51.1.sc", "block-bored-0.76.0-solidcore.sc"] {
        let saved = saved_volumes(file);
        assert!(saved.len() == 1 && (saved[0] - want).abs() < 1e-6, "{file}: {saved:?}");
        let (mut s, said) = opened(file);
        // A design from solidcore says that it is rebuilt on another kernel, and nothing else.
        let others: Vec<&str> = said.lines().filter(|l| !l.starts_with("This design was built on the kernel route \"all solidcore\"")).collect();
        assert!(others.is_empty() && said.is_empty() != file.contains("solidcore"), "{file}: {said}");
        assert!(s.doc.features.len() == 2 && (volume(&mut s) - want).abs() < 1e-6, "{file}: {}", volume(&mut s));
    }
}

/// Run by [`a_program_that_does_not_know_its_scx_saves_a_design_the_same_every_time`] in a process of its
/// own: saves the bored block, one copy with its history and one without, in the folder it is given.
#[test]
fn save_as_a_program_that_does_not_know_its_scx() {
    let Some(dir) = std::env::var_os("SOLIDCRAFT_UNKNOWN_SCX_DIR") else { return };
    // As a program built without git records its commit; it records no scx key at all.
    solidcraft_io::set_source_commit("unknown");
    let dir = std::path::PathBuf::from(dir);
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 20, "height": 30, "body_name": "Block"}));
    run(&mut s, "solid.cylinder", json!({"radius": 2, "height": 32, "base": [5, 10, -1], "operation": "cut"}));
    run(&mut s, "file.save_as", json!({"path": dir.join("bored.sc")}));
    run(&mut s, "body.remove_history", json!({"body": "Block"}));
    run(&mut s, "file.save_as", json!({"path": dir.join("without-history.sc")}));
}

/// A program that does not know its scx writes the word `unknown`, nothing of its own run: two runs of it
/// save the same design as the same bytes, the saved model and the frozen body included.
#[test]
fn a_program_that_does_not_know_its_scx_saves_a_design_the_same_every_time() {
    let saved = || {
        let dir = tempfile::tempdir().unwrap();
        let out = std::process::Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "tests::saved_on_another_scx::save_as_a_program_that_does_not_know_its_scx", "--test-threads=1"])
            .env("SOLIDCRAFT_UNKNOWN_SCX_DIR", dir.path())
            .output()
            .unwrap();
        assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stdout));
        ["bored.sc", "without-history.sc"].map(|f| {
            use std::io::Read as _;
            let path = dir.path().join(f);
            let mut archive = zip::ZipArchive::new(std::fs::File::open(&path).unwrap()).unwrap();
            let mut model = String::new();
            archive.by_name("cache/model.json").unwrap().read_to_string(&mut model).unwrap();
            assert!(model.contains("+unknown-reader-"), "{f}: {model}");
            std::fs::read(&path).unwrap()
        })
    };
    let (one, two) = (saved(), saved());
    assert!(one[0] == two[0], "a design with its history");
    assert!(one[1] == two[1], "a body without its history");
}
