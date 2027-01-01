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
    for (file, side, marked) in
        [("offset-curve-in-a-hole-0.78.0.sc", "left", "solidcore"), ("offset-curve-in-a-hole-first-scx-builds.sc", "right", "early_scx")]
    {
        let mut s = Session::default();
        run(&mut s, "doc.open", json!({"path": fixtures.join(file)}));
        let saved = sides(&s);
        assert_eq!(saved.len(), 1, "{file}");
        assert_eq!((&saved[0]["side"], &saved[0]["told_by"]), (&json!(side), &json!(marked)), "{file}: {saved:?}");
        run(&mut s, "timeline.compute_all", json!({}));
        on_its_side(&s, file);
        // Saved by this build and opened again, the mark stays with it and so does the line.
        let path = dir.path().join(file);
        run(&mut s, "file.save", json!({"path": path}));
        let mut again = Session::default();
        run(&mut again, "doc.open", json!({"path": path}));
        run(&mut again, "timeline.compute_all", json!({}));
        assert_eq!(sides(&again), sides(&s), "{file}, saved again");
        on_its_side(&again, &format!("{file}, saved again"));
    }
}

/// On a face that closes on itself solidcore told a side by the surface's normal, not the front, so a side
/// it saved on one that looks against its surface is swapped (decision 297). Four designs by 0.78.0, each
/// with an offset 2 mm up from a level circle, picked by a point 0.4 rad up from the middle:
///
/// - a hollow ball and a mirrored ball, radius 10, and a hollow ring, 20 and 6. After the offset was made
///   the circle went up to 0.6 rad, past the point, so only the saved side says up: 0.6 + 2/10 rad on
///   the balls, 0.6 + 2/6 on the ring. 0.78.0 gives the same.
/// - the surface of a ball turned over, its circle at the middle: 2/10 rad.
///
/// The hollow ball is there as 0.79.0 and 0.80.0 saved it too: a file without a list of changes, of a
/// number past 108, got none of this build's own, and its curve went to sin 0.4 without a word.
#[test]
fn an_offset_curve_saved_by_solidcore_on_a_whole_ball_or_ring_keeps_its_side() {
    use solidcraft_math::det::DetMath;
    let fixtures = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures");
    for (what, z) in [
        ("hollow-ball-0.78.0", 10.0 * 0.8f64.det_sin()),
        ("hollow-ball-0.79.0", 10.0 * 0.8f64.det_sin()),
        ("hollow-ball-0.80.0", 10.0 * 0.8f64.det_sin()),
        ("mirrored-ball-0.78.0", 10.0 * 0.8f64.det_sin()),
        ("hollow-torus-0.78.0", 6.0 * (0.6f64 + 1.0 / 3.0).det_sin()),
        ("turned-ball-sheet-0.78.0", 10.0 * 0.2f64.det_sin()),
    ] {
        let mut s = Session::default();
        run(&mut s, "doc.open", json!({"path": fixtures.join(format!("offset-curve-on-a-{what}.sc"))}));
        run(&mut s, "timeline.compute_all", json!({}));
        let sketch = s.doc.features.iter().find(|f| f.name == "O").unwrap().id;
        let st = s.model.state();
        let source = st.sketch(sketch).unwrap().sketch.links[0].source.clone();
        let at = |source: &solidcraft_sketch::LinkSource, what: &str| {
            let (found, _, offset) = solidcraft_doc::project::face_offset(&st, source).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert!(!offset.curves.is_empty(), "{what}");
            for (curve, [a, b]) in &offset.curves {
                for k in 0..=8 {
                    let p = curve.point(a + (b - a) * f64::from(k) / 8.0);
                    assert!((p.z - z).abs() < 1e-3, "{what}: {p:?}, not at z = {z}");
                }
            }
            found
        };
        // Read again as an edit saves it, by the front, it is the same line.
        let found = at(&source, what);
        let side = serde_json::to_value(&found).unwrap()["side"].clone();
        assert!(side["side"].is_string() && side.get("told_by").is_none(), "{what}: {side}");
        at(&found, &format!("{what}, saved anew"));
    }
}
