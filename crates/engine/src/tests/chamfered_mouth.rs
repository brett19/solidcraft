//! What is put on the cone a Chamfer leaves at a hole's mouth: a fastener and a thread's end. The
//! port read a cone whose sense is turned round as opening the other way, which cut the thread's
//! end too wide.

use super::*;

fn place(s: &mut Session, occurrence: &str) -> (Vec3, Vec3) {
    let p = run(s, "occurrence.properties", json!({"occurrence": occurrence}));
    let m = &p["placement"]["world"]["matrix"];
    let column = |c: usize| {
        let at = |r: usize| m[r][c].as_f64().unwrap();
        Vec3::new(at(0), at(1), at(2))
    };
    (column(3), column(2))
}

fn volume(s: &mut Session) -> f64 {
    run(s, "inspect.measure", json!({}))["bodies"][0]["volume_mm3"].as_f64().unwrap()
}

/// A plate 20 thick with a 6.6 hole, chamfered 1 mm at both mouths. A screw and a nut picked on
/// either cone sit on the plate's own face there, outside it: at z = 20 pointing up, at z = 0
/// pointing down.
#[test]
fn a_fastener_picked_on_a_chamfered_mouth_sits_outside_the_plate() {
    for (family, name) in [("socket_head_cap_screw", "SHCS M6x16:1"), ("hex_nut", "Hex Nut M6:1")] {
        for (pick, seat, out) in [([24.1, 15.0, 19.8], 20.0, 1.0), ([24.1, 15.0, 0.2], 0.0, -1.0)] {
            let mut s = Session::default();
            run(&mut s, "component.create", json!({"name": "Base", "grounded": true, "activate": true}));
            run(&mut s, "solid.box", json!({"length": 60, "width": 30, "height": 20, "body_name": "Plate"}));
            run(&mut s, "solid.hole", json!({"position": [20, 15, 20], "diameter": 6.6}));
            run(&mut s, "solid.chamfer", json!({"edges": [[23.3, 15, 20], [23.3, 15, 0]], "distance": 1}));
            run(&mut s, "component.activate", json!({"component": "root"}));
            run(&mut s, "parts.fastener", json!({"family": family, "size": "M6", "at": pick}));
            let (at, z) = place(&mut s, name);
            assert!(at.dist(Vec3::new(20.0, 15.0, seat)) < 1e-6, "{family} at {pick:?}: sits at {at:?}");
            assert!(z.dist(Vec3::new(0.0, 0.0, out)) < 1e-9, "{family} at {pick:?}: points {z:?}");
        }
    }
}

/// The same hole chamfered 3 mm, wider than the screw's head. A point half way up the cone is as near
/// to one rim as to the other: the wide one, on the plate's face, is taken at both mouths.
#[test]
fn a_screw_picked_half_way_up_a_wide_mouth_sits_on_the_face() {
    for (pick, seat, out) in [([24.8, 15.0, 18.5], 20.0, 1.0), ([24.8, 15.0, 1.5], 0.0, -1.0)] {
        let mut s = Session::default();
        run(&mut s, "component.create", json!({"name": "Base", "grounded": true, "activate": true}));
        run(&mut s, "solid.box", json!({"length": 60, "width": 30, "height": 20, "body_name": "Plate"}));
        run(&mut s, "solid.hole", json!({"position": [20, 15, 20], "diameter": 6.6}));
        run(&mut s, "solid.chamfer", json!({"edges": [[23.3, 15, 20], [23.3, 15, 0]], "distance": 3}));
        run(&mut s, "component.activate", json!({"component": "root"}));
        run(&mut s, "parts.fastener", json!({"family": "socket_head_cap_screw", "size": "M6", "at": pick}));
        let (at, z) = place(&mut s, "SHCS M6x16:1");
        assert!(at.dist(Vec3::new(20.0, 15.0, seat)) < 1e-6, "{pick:?}: sits at {at:?}");
        assert!(z.dist(Vec3::new(0.0, 0.0, out)) < 1e-9, "{pick:?}: points {z:?}");
    }
}

fn threaded(tip: &str) -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"corner": [-15, -15, 0], "length": 30, "width": 30, "height": 10, "body_name": "B"}));
    run(&mut s, "solid.hole", json!({"position": [0, 0, 10], "diameter": 6.647}));
    run(&mut s, "solid.chamfer", json!({"edges": [[3.3235, 0, 10], [3.3235, 0, 0]], "distance": 1}));
    run(&mut s, "solid.thread", json!({"face": [3.3235, 0, 5], "designation": "M8", "modeled": true, "tip": tip}));
    s
}

/// A hole's mouths opened to 8.647 by a 1 mm Chamfer are wider than the M8's countersunk entry: the
/// thread's chamfered ends there take nothing more, so the part is the one with no chamfered end.
#[test]
fn a_threads_chamfered_ends_in_wider_mouths_take_nothing_more() {
    let [plain, both] = ["none", "both"].map(|tip| volume(&mut threaded(tip)));
    assert!((plain - both).abs() < 1e-3, "{plain} without chamfered ends, {both} with them");
}

fn open(file: &str) -> Session {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures").join(file);
    let mut opened = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut opened, "doc.open", json!({"path": path}));
    opened
}

/// The screw above picked at (23.8, 15, 19.5) in round 56, half way up the cone, where neither rim is
/// nearer: it went to the cone's foot, pointing down, as SolidCraft up to 0.77.0 seats one picked in
/// the cone's lower half. Its joint names that end of the cone, so it stays there when opened, and
/// nothing is said. Placed again by a point near the face it sits on the face, pointing up.
#[test]
fn a_screw_saved_at_the_foot_of_a_chamfer_stays_until_it_is_placed_again() {
    let mut s = open("chamfered-mouth-screw-scx-round-56.sc");
    let said = s.settle_recheck(true);
    assert!(said.is_empty(), "{said:?}");
    let (at, z) = place(&mut s, "SHCS M6x16:1");
    assert!(at.dist(Vec3::new(20.0, 15.0, 19.0)) < 1e-6 && z.dist(-Vec3::Z) < 1e-9, "{at:?} {z:?}");
    run(&mut s, "parts.fastener", json!({"family": "socket_head_cap_screw", "size": "M6", "at": [24.1, 15, 19.8]}));
    let (at, z) = place(&mut s, "SHCS M6x16:2");
    assert!(at.dist(Vec3::new(20.0, 15.0, 20.0)) < 1e-6 && z.dist(Vec3::Z) < 1e-9, "{at:?} {z:?}");
}

/// The thread above with a chamfer at the top mouth only, saved by round 56, which cut the end
/// 8.93 mm3 too wide: shown as saved when opened, the rebuild says it came out differently, and
/// Undo shows the part with nothing more taken.
#[test]
fn a_thread_end_saved_too_wide_by_round_56_is_said_and_undo_mends_it() {
    let mut s = open("chamfered-mouth-thread-scx-round-56.sc");
    assert!((volume(&mut s) - 8570.868).abs() < 1e-2, "{}", volume(&mut s));
    let said = s.settle_recheck(true).join(" ");
    assert!(said.contains("came out differently") && said.contains("Undo"), "{said}");
    run(&mut s, "edit.undo", json!({}));
    assert!((volume(&mut s) - 8579.799).abs() < 1e-2, "{}", volume(&mut s));
    assert!(s.model.results.iter().all(|r| r.error.is_none()), "{:?}", s.model.results);
}
