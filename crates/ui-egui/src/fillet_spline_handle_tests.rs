use crate::scenario::Harness;
use solidcraft_math::det::DetMath;
use serde_json::{Value, json};
use solidcraft_engine::doc::{FeatureKind, FilletStyle, kernel};
use solidcraft_engine::geom::prelude::*;

/// A plate 25 high whose top narrows from 12 to 10.05 mm along 40 mm, with a closed hollow 2.9 × 5
/// just under its top and another just over its bottom, at y 6.6 to 9.5 for x 34 to 39.5, behind
/// roofs 0.5 thick: a round of 10 on its top or bottom front edge would open them (the engine's
/// `hollow_plate`, which derives it), and fit on its faces everywhere.
///
/// Test change (PF5529, 12-18): the plate narrowed from 20 to 2 against a wall behind it, 15
/// high, with R3; scx builds R3 there (the into-wall and overflow rules, PF5495), so nothing
/// tapered and the preview had no taper to drag. The engine test
/// `a_constant_round_that_would_open_a_hollow_tapers` checks this fixture's refusal and taper.
fn plate(h: &mut Harness) {
    h.app.run("sketch.create", json!({"plane": "XY"})).unwrap();
    h.app.run("sketch.line", json!({"points": [[0, 0], [40, 0], [40, 10.05], [0, 12]], "closed": true})).unwrap();
    h.app.run("solid.extrude", json!({"distance": 25, "body_name": "Plate"})).unwrap();
    for z in [19.5, 0.5] {
        h.app.run("solid.box", json!({"corner": [34, 6.6, z], "length": 5.5, "width": 2.9, "height": 5, "operation": "cut"})).unwrap();
    }
}

/// [`plate`], its top front edge rounded at 10 mm with Taper to Fit.
fn fixture() -> Harness {
    let mut h = Harness::new();
    plate(&mut h);
    h.app.run("solid.fillet", json!({"edges": [[20, 0, 25]], "radius": 10, "fit": "taper", "name": "Round"})).unwrap();
    h.frames(4);
    h
}

/// Open the fillet for editing and wait for its preview.
fn open(h: &mut Harness) {
    h.step(&json!({"call": "ui.view", "params": {"view": "iso"}})).unwrap();
    h.step(&json!({"call": "ui.view", "params": {"view": "fit"}})).unwrap();
    h.step(&json!({"call": "ui.editFeature", "params": {"feature": "Round"}})).unwrap();
    // The preview's fillet runs on a worker thread; the loop ends as soon as it is in. The
    // ceiling is only for a preview that never comes: with every test binary running at once,
    // that thread can wait more than a minute for a core. A preview that ends in an error ends
    // the wait at once.
    let began = std::time::Instant::now();
    let failed = |h: &Harness| !h.app.preview.busy && h.app.preview.error.is_some();
    while (h.app.preview.busy || h.app.preview.tapered.is_empty()) && !failed(h) && began.elapsed() < std::time::Duration::from_secs(300) {
        h.frame();
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    assert!(!failed(h), "the fillet's preview failed: {:?}", h.app.preview.error);
    h.frames(4);
}

fn volume(h: &Harness) -> f64 {
    kernel::measure(&h.app.session.world_state().unwrap().body("Plate").unwrap().body).unwrap().volume
}

#[test]
fn dragging_a_taper_handle_makes_the_fillet_a_spline() {
    let mut h = fixture();
    let tapered = volume(&h);
    open(&mut h);
    let (_, taper) = h.app.preview.tapered.first().cloned().expect("the preview's taper");
    let law = if taper.start.dist(solidcraft_values::Vec3::new(0.0, 0.0, 25.0)) < 1e-9 { taper.spline.clone() } else { taper.spline.reversed() };
    // A handle per control radius, each that radius into the body from the edge.
    let into = solidcraft_values::Vec3::new(0.0, 1.0, -1.0) * std::f64::consts::FRAC_1_SQRT_2;
    let at = |u: f64, r: f64| {
        let p = solidcraft_values::Vec3::new(40.0 * u, 0.0, 25.0) + into * r;
        json!([p.x, p.y, p.z])
    };
    let g = law.greville();
    assert_eq!(g.len(), law.radii.len());
    for (k, (u, r)) in g.iter().zip(&law.radii).enumerate() {
        let k = if taper.spline == law { k } else { g.len() - 1 - k };
        let shown = h.at(&json!({"handle": format!("fillet_r{k}")})).unwrap();
        let want = h.at(&json!({"world": at(*u, *r)})).unwrap();
        assert!((shown[0] - want[0]).det_hypot(shown[1] - want[1]) < 1.0, "handle {k}: {shown:?} vs {want:?}");
    }
    // The middle control radius pulled in to 4 mm (free drag): the fillet keeps the taper's
    // spline as its own with that radius changed.
    //
    // Test change (PF5529, 12-18): 4 was above the old taper's 3, so the drag pulled the handle
    // out and the part lost material. On the new plate the taper is 0.9 × 11.025 at the middle
    // (x = 20) and the top only 11.025 wide; a drag out to 10.5, the most the top leaves, moves the
    // handle too little to start a drag here, so the handle is pulled in and the part keeps more. (The engine's
    // `spline_fillet_takes_over_a_taper` raises a middle radius and checks that more goes.)
    let mid = g.len() / 2;
    let k = if taper.spline == law { mid } else { g.len() - 1 - mid };
    h.step(&json!({"drag": [{"handle": format!("fillet_r{k}")}, {"world": at(g[mid], 4.0)}], "ctrl": true})).unwrap();
    let d = h.app.dialog.as_ref().unwrap();
    assert_eq!(d.extra.get("type").and_then(Value::as_str), Some("spline"));
    assert!(d.extra.get("fit").is_none());
    h.step(&json!({"widget": "OK"})).unwrap();
    let FeatureKind::Fillet { style: FilletStyle::Spline { knots, radii, .. }, radius, .. } = &h.app.session.doc.find_feature("Round").unwrap().kind
    else {
        panic!("a spline fillet")
    };
    assert_eq!(knots, &taper.spline.knots);
    let values: Vec<f64> =
        std::iter::once(radius).chain(radii).map(|e| h.app.session.doc.eval(e, solidcraft_engine::doc::expr::Kind::Length).unwrap()).collect();
    let moved: Vec<usize> = (0..values.len()).filter(|i| (values[*i] - taper.spline.radii[*i]).abs() > 1e-3).collect();
    assert_eq!(moved, [k], "{values:?} vs {:?}", taper.spline.radii);
    assert!((values[k] - 4.0).abs() < 0.05, "{values:?}");
    assert!(volume(&h) > tapered, "{} vs {tapered}", volume(&h));
}

/// A 40x30x20 box, its two top edges along x rounded by one cubic radius spline of two spans
/// from x = 0: control radii 2, 3, 4, 3, 2.
fn spline_fixture() -> Harness {
    let mut h = Harness::new();
    h.app.run("sketch.create", json!({"plane": "XY"})).unwrap();
    h.app.run("sketch.line", json!({"points": [[0, 0], [40, 0], [40, 30], [0, 30]], "closed": true})).unwrap();
    h.app.run("solid.extrude", json!({"distance": 20, "body_name": "Box"})).unwrap();
    h.app
        .run(
            "solid.fillet",
            json!({"edges": [[20, 0, 20], [20, 30, 20]], "radius": 2, "type": "spline", "start": [0, 0, 20],
                "knots": [0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], "radii": [3, 4, 3, 2], "name": "Round"}),
        )
        .unwrap();
    h.frames(4);
    h.step(&json!({"call": "ui.view", "params": {"view": "iso"}})).unwrap();
    h.step(&json!({"call": "ui.view", "params": {"view": "fit"}})).unwrap();
    h.step(&json!({"call": "ui.editFeature", "params": {"feature": "Round"}})).unwrap();
    let began = std::time::Instant::now();
    while h.app.preview.busy && began.elapsed() < std::time::Duration::from_secs(60) {
        h.frame();
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    h.frames(4);
    h
}

/// The dialog's spline: knots and control radii.
fn dialog_spline(h: &Harness) -> kernel::RadiusSpline {
    let d = h.app.dialog.as_ref().unwrap();
    let crate::dialogs::Kind::Fillet { radius, .. } = &d.kind else { panic!("a fillet dialog") };
    let knots: Vec<f64> = d.extra["knots"].as_array().unwrap().iter().filter_map(Value::as_f64).collect();
    let rest: Vec<String> = d.extra["radii"].as_array().unwrap().iter().map(|r| r.as_str().map_or_else(|| r.to_string(), str::to_owned)).collect();
    let values =
        std::iter::once(radius).chain(&rest).map(|e| h.app.session.doc.eval(e, solidcraft_engine::doc::expr::Kind::Length).unwrap()).collect();
    FilletStyle::spline(&knots, values)
}

/// A point `r` into the box from the top edge at y (0 or 30), x = 40 u.
fn into_box(u: f64, y: f64, r: f64) -> Value {
    let side = if y == 0.0 { 1.0 } else { -1.0 };
    let p = solidcraft_values::Vec3::new(40.0 * u, y + side * r * std::f64::consts::FRAC_1_SQRT_2, 20.0 - r * std::f64::consts::FRAC_1_SQRT_2);
    json!({"world": [p.x, p.y, p.z]})
}

#[test]
fn every_edge_of_a_spline_fillet_has_handles_for_its_one_spline() {
    let mut h = spline_fixture();
    let law = dialog_spline(&h);
    let g = law.greville();
    for (k, (u, r)) in g.iter().zip(&law.radii).enumerate() {
        for (name, y) in [(format!("fillet_r{k}"), 0.0), (format!("fillet_e1_r{k}"), 30.0)] {
            let shown = h.at(&json!({"handle": name})).unwrap();
            let want = h.at(&into_box(*u, y, *r)).unwrap();
            assert!((shown[0] - want[0]).det_hypot(shown[1] - want[1]) < 1.0, "{name}: {shown:?} vs {want:?}");
        }
    }
    // The back edge's middle handle pulled to 5 mm: the shared spline's middle radius.
    h.step(&json!({"drag": [{"handle": "fillet_e1_r2"}, into_box(g[2], 30.0, 5.0)], "ctrl": true})).unwrap();
    let moved = dialog_spline(&h);
    assert_eq!(moved.knots, law.knots);
    let changed: Vec<usize> = (0..law.radii.len()).filter(|i| (moved.radii[*i] - law.radii[*i]).abs() > 1e-3).collect();
    assert_eq!(changed, [2], "{:?}", moved.radii);
    assert!((moved.radii[2] - 5.0).abs() < 0.05, "{:?}", moved.radii);
}

#[test]
fn double_clicks_add_and_remove_control_radii() {
    let mut h = spline_fixture();
    let law = dialog_spline(&h);
    let edges = h.app.dialog.as_ref().unwrap().inputs[0].items.len();
    // On the curve at x = 12: one more control radius, the same curve.
    h.step(&json!({"click": into_box(0.3, 0.0, law.eval(0.3)), "double": true})).unwrap();
    let more = dialog_spline(&h);
    assert_eq!((more.radii.len(), more.knots.len()), (law.radii.len() + 1, law.knots.len() + 1));
    let worst = (0..=100).map(|i| f64::from(i) / 100.0).map(|t| (more.eval(t) - law.eval(t)).abs()).fold(0.0, f64::max);
    // Control radii are kept to the dialog's precision.
    assert!(worst < 1e-3, "the curve moved by {worst}");
    assert_eq!(h.app.dialog.as_ref().unwrap().inputs[0].items.len(), edges, "the double-click picked something");
    // A middle handle double-clicked: gone again. An end handle stays.
    // A pause between gestures, so egui doesn't take the next two clicks for a triple click.
    h.frames(30);
    h.step(&json!({"click": {"handle": "fillet_r1"}, "double": true})).unwrap();
    assert_eq!(dialog_spline(&h).radii.len(), law.radii.len());
    h.frames(30);
    h.step(&json!({"click": {"handle": "fillet_r0"}, "double": true})).unwrap();
    assert_eq!(dialog_spline(&h).radii.len(), law.radii.len());
    // The fillet builds with the edited spline.
    h.step(&json!({"widget": "OK"})).unwrap();
    let FeatureKind::Fillet { style: FilletStyle::Spline { radii, .. }, .. } = &h.app.session.doc.find_feature("Round").unwrap().kind else {
        panic!("a spline fillet")
    };
    assert_eq!(radii.len() + 1, law.radii.len());
    assert!(h.app.session.world_state().unwrap().body("Box").is_some());
}

#[test]
fn a_taper_over_several_edges_keeps_the_radius_arrow() {
    let mut h = Harness::new();
    plate(&mut h);
    h.app.run("solid.fillet", json!({"edges": [[20, 0, 25], [20, 0, 0]], "radius": 10, "fit": "taper", "name": "Round"})).unwrap();
    h.frames(4);
    open(&mut h);
    assert_eq!(h.app.preview.tapered.len(), 2, "both edges taper");
    // One spline would replace every edge's taper, so none is offered to drag.
    assert!(crate::scenario::handles("fillet_").is_empty(), "{:?}", crate::scenario::handles("fillet_"));
    assert!(h.at(&json!({"handle": "arrow"})).is_ok());
}

// Ctrl+Z after a radius handle drag puts the fillet's own radii back too: they are kept beside
// the window's other values (#22838 review).
#[test]
fn undo_takes_back_a_radius_handle_drag() {
    let mut h = fixture();
    open(&mut h);
    let (_, taper) = h.app.preview.tapered.first().cloned().expect("the preview's taper");
    let law = if taper.start.dist(solidcraft_values::Vec3::new(0.0, 0.0, 25.0)) < 1e-9 { taper.spline.clone() } else { taper.spline.reversed() };
    let into = solidcraft_values::Vec3::new(0.0, 1.0, -1.0) * std::f64::consts::FRAC_1_SQRT_2;
    let g = law.greville();
    let mid = g.len() / 2;
    let k = if taper.spline == law { mid } else { g.len() - 1 - mid };
    let p = solidcraft_values::Vec3::new(40.0 * g[mid], 0.0, 25.0) + into * 4.0;
    let before = h.app.dialog.as_ref().map(|d| d.extra.clone()).unwrap();
    h.step(&json!({"drag": [{"handle": format!("fillet_r{k}")}, {"world": [p.x, p.y, p.z]}], "ctrl": true})).unwrap();
    h.frames(2);
    let dragged = h.app.dialog.as_ref().map(|d| d.extra.clone()).unwrap();
    assert_eq!(dragged.get("type").and_then(Value::as_str), Some("spline"));
    h.ctx.memory_mut(|m| m.stop_text_input());
    h.frames(1);
    h.step(&json!({"key": "Z", "cmd": true})).unwrap();
    h.frames(2);
    assert_eq!(h.app.dialog.as_ref().map(|d| d.extra.clone()), Some(before), "the radii are put back");
    h.step(&json!({"key": "Y", "cmd": true})).unwrap();
    h.frames(2);
    assert_eq!(h.app.dialog.as_ref().map(|d| d.extra.clone()), Some(dragged), "Redo drags them again");
}

/// #13449: variable and spline fillets keep their radius controls in the dialog
/// instead of offering a misleading single-radius editor on the canvas.
#[test]
fn multiple_radii_have_no_single_canvas_radius_editor() {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"length":40,"width":30,"height":20})).unwrap();
    let mut d = crate::dialogs::Dialog::for_command(&h.app, "solid.fillet").unwrap();
    assert_eq!(d.primary().map(|(label, _, _)| label), Some("Radius"));
    for style in ["variable", "spline"] {
        d.extra.insert("type".into(), json!(style));
        assert!(d.primary().is_none(), "{style}");
    }
    d.extra.insert("type".into(), json!("curvature"));
    assert_eq!(d.primary().map(|(label, _, _)| label), Some("Equivalent Radius"));
    let mut chamfer = crate::dialogs::Dialog::for_command(&h.app, "solid.chamfer").unwrap();
    assert!(chamfer.primary().is_some(), "chamfer distances are unaffected");
}

#[test]
fn a_spline_fillet_keeps_its_individual_handles_without_a_radius_arrow() {
    let mut h = spline_fixture();
    assert!(h.app.dialog.as_mut().unwrap().primary().is_none());
    assert!(h.at(&json!({"handle":"arrow"})).is_err());
    assert!(h.at(&json!({"handle":"fillet_r0"})).is_ok());
    assert!(h.at(&json!({"handle":"fillet_r2"})).is_ok());
}
