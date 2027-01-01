use super::*;

/// SolidCraft 0.74.0 saved `boundary-network-on-a-box-top-0.74.0.sc`: a box 40 x 40 x `h` (10), and
/// on a plane at `h` a Boundary Surface through a curve network, the square (5, 5)..(25, 25) of four
/// lines, which lies on the box's top. That build named its face from geometry, after the box's
/// top it lies on (`F1:+z`). The sheet is thickened 2 up, the slab's top edge along y = 25 rounded
/// with radius 0.5 and its bottom edge along y = 5 chamfered 0.4, both picks stored by names that
/// hold `F1:+z`. A network made now names its face `F<feature>:face:0`, by history; one saved
/// before keeps the names it was saved with (`Feature::network_face_history`), so both picks are
/// found again and the design rebuilds as it was saved: the slab is 20 x 20 x 2 = 800 less the
/// round's (1 - pi/4) r^2 L = (1 - pi/4) 0.25 x 20 and the chamfer's d^2/2 L = 0.08 x 20, along
/// edges 20 long between faces at a right angle, which share no corner.
#[test]
fn a_boundary_network_on_a_box_s_top_saved_by_0_74_0_keeps_its_names() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures/boundary-network-on-a-box-top-0.74.0.sc");
    let mut s = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut s, "doc.open", json!({"path": path}));
    let want = 800.0 - (1.0 - PI / 4.0) * 0.25 * 20.0 - 0.08 * 20.0;
    let slab = |s: &mut Session| run(s, "inspect.measure", json!({"bodies": ["Slab"]}))["bodies"][0]["volume_mm3"].as_f64().unwrap();
    let saved = slab(&mut s);
    assert!(rel(saved, want) < 1e-9, "shown as saved: {saved} vs {want}");
    let said = s.settle_recheck(true).join(" ");
    assert!(!said.contains("came out differently"), "{said}");
    assert!(s.model.results.iter().all(|r| r.error.is_none()), "{:?}", s.model.results);
    let faces = run(&mut s, "model.faces", json!({"body": "Sheet"}));
    assert_eq!(faces["faces"][0]["name"], json!("F1:+z"), "{faces}");
    let rebuilt = slab(&mut s);
    assert!(rel(rebuilt, want) < 1e-9, "rebuilt: {rebuilt} vs {want}");
}

/// A Boundary Surface saved before its face had a history (`Feature::network_face_history`) is
/// named from exact points inside it: naming it makes no mesh. Two flat sheets, at z = 0
/// and z = 300, end on one curve with a tight bend (a cubic with control points (0, -80), (80, -1),
/// (80, 1), (0, 80)), and the surface runs tangent from one to the other. Its proved mesh takes
/// minutes, and opening such a design waited for it. The surface lies on neither sheet, so its one
/// face has the name of its place.
#[test]
fn an_older_boundary_surface_is_named_without_its_proved_mesh() {
    let mut s = Session::default();
    let mut add = |feature: serde_json::Value| run(&mut s, "timeline.add", json!({"feature": feature}));
    let spline = |id: u64, plane: Value, control: bool, points: [[f64; 2]; 4]| {
        let mut all = vec![json!({"id": "origin", "pos": [0.0, 0.0], "fixed": true})];
        all.extend(points.iter().enumerate().map(|(k, p)| json!({"id": format!("p{}", k + 1), "pos": p, "fixed": false})));
        json!({"type": "sketch", "id": id, "name": format!("Sketch{id}"), "plane": plane, "suppressed": false, "sketch": {
            "points": all, "constraints": [], "counters": {"p": 4, "s": 1},
            "curves": [{"type": "spline", "id": "s1", "degree": 3, "control": control, "construction": false, "pts": [1, 2, 3, 4]}],
        }})
    };
    let cut = |id: u64, body: &str, keep: [f64; 3]| {
        json!({"type": "surface_trim", "id": id, "name": format!("Trim{id}"), "body": body, "suppressed": false,
            "plane": {"type": "origin", "name": "XY"}, "curves": {"sketch": 7, "curves": ["s1"]}, "keep": keep})
    };
    for (first, body, z) in [(1, "Low", 0.0), (4, "High", 300.0)] {
        for (id, y) in [(first, "-60"), (first + 1, "60")] {
            let plane = json!({"type": "offset", "base": {"type": "origin", "name": "XZ"}, "distance": y});
            add(spline(id, plane, false, [[-200.0, -z], [-50.0, -z], [80.0, -z], [200.0, -z]]));
        }
        add(json!({"type": "surface_loft", "id": first + 2, "name": format!("Loft{body}"), "body_names": [body], "suppressed": false,
            "sections": [{"sketch": first, "curves": ["s1"]}, {"sketch": first + 1, "curves": ["s1"]}]}));
    }
    add(spline(7, json!({"type": "origin", "name": "XY"}), true, [[0.0, -80.0], [80.0, -1.0], [80.0, 1.0], [0.0, 80.0]]));
    add(cut(8, "Low", [-100.0, 0.0, 0.0]));
    add(cut(9, "High", [150.0, 0.0, 300.0]));
    add(json!({"type": "surface_network", "id": 10, "name": "Boundary", "body_names": ["Mid"], "operation": "new_body", "suppressed": false,
        "u": [{"body": "Low", "continuity": "g1", "edges": [[60.0, 0.0, 0.0]]}, {"body": "High", "continuity": "g1", "edges": [[60.0, 0.0, 300.0]]}]}));
    assert!(s.model.results.iter().all(|r| r.error.is_none()), "{:?}", s.model.results);
    let state = s.model.state();
    let made = state.body("Mid").unwrap();
    assert_eq!(*crate::doc::naming::face_names(made), ["F10:face:0"]);
    assert_eq!(made.body.display_plans_made(), (0, 0), "no mesh is made for the name");
}
