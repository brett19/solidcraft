use super::*;

/// An offset curve on the wall of a hole stays on its side, whichever build saved the design (APP-243,
/// behaviour decision 297). The box is 40 x 40 x 20 with a hole of radius 10 up through (20, 20); the
/// offset is 4 mm along its wall from the line at angle 0, so 0.4 rad on, and T is a pipe of 1 mm along
/// it: its centre is (20 + 10 cos 0.4, 20 + 10 sin 0.4, 10). SolidCraft 0.78.0 saved the side as left, seen
/// from the hole's middle. The first builds on scx saved the same line as right, by the surface's normal.
#[test]
fn offset_curves_in_a_hole_keep_their_side_whoever_saved_them() {
    use solidcraft_math::det::DetMath;
    let (x, y) = (20.0 + 10.0 * 0.4f64.det_cos(), 20.0 + 10.0 * 0.4f64.det_sin());
    let fixtures = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures");
    let dir = tempfile::tempdir().unwrap();
    let on_its_side = |s: &Session, what: &str| {
        let st = s.model.state();
        let pipe = st.bodies.iter().find(|b| b.name == "T").unwrap_or_else(|| panic!("{what}: no pipe"));
        let c = solidcraft_kernel::measure(&pipe.body).unwrap().centroid;
        assert!((c.x - x).abs() < 1e-3 && (c.y - y).abs() < 1e-3 && (c.z - 10.0).abs() < 1e-3, "{what}: {c:?}, not ({x}, {y}, 10)");
    };
    let sides = |s: &Session| -> Vec<Value> {
        let doc: Value = serde_json::from_str(&s.doc.to_json()).unwrap();
        let links = doc["features"].as_array().unwrap().iter().filter_map(|f| f["sketch"]["links"].as_array()).flatten();
        links.filter(|l| l["source"]["type"] == "face_offset").map(|l| l["source"]["side"].clone()).collect()
    };
    for (file, side, marked) in [("offset-curve-in-a-hole-0.78.0.sc", "left", false), ("offset-curve-in-a-hole-first-scx-builds.sc", "right", true)] {
        let mut s = Session::default();
        run(&mut s, "doc.open", json!({"path": fixtures.join(file)}));
        let saved = sides(&s);
        assert_eq!(saved.len(), 1, "{file}");
        assert_eq!((&saved[0]["side"], saved[0]["by_surface"] == true), (&json!(side), marked), "{file}: {saved:?}");
        run(&mut s, "timeline.compute_all", json!({}));
        on_its_side(&s, file);
        // Saved by this build and opened again, the mark stays with it and so does the line.
        let path = dir.path().join(file);
        run(&mut s, "doc.save", json!({"path": path}));
        let mut again = Session::default();
        run(&mut again, "doc.open", json!({"path": path}));
        run(&mut again, "timeline.compute_all", json!({}));
        assert_eq!(sides(&again), sides(&s), "{file}, saved again");
        on_its_side(&again, &format!("{file}, saved again"));
    }
}
