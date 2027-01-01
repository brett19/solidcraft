//! Designs of SolidCraft's releases, which list no changes: each gets this build's own changes, which no
//! release has, and one of a format this build still has pending is a newer version's (behaviour
//! decision 290).
use super::*;
use solidcraft_doc::format::{DESIGN, FORMAT, pending_names};
use solidcraft_doc::{Document, FeatureKind};

/// The design's text in one of the test files.
fn text(file: &str) -> String {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures").join(file);
    let mut zip = zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap();
    let mut text = String::new();
    std::io::Read::read_to_string(&mut zip.by_name("document.json").unwrap(), &mut text).unwrap();
    text
}

/// The fillet of the design: whether it keeps far edges only where it is of one edge.
fn keeps_alone(doc: &Document) -> bool {
    doc.features
        .iter()
        .find_map(|f| match &f.kind {
            FeatureKind::Fillet { keeps_alone, .. } => Some(*keeps_alone),
            _ => None,
        })
        .unwrap()
}

/// The volume of the bar, body `Body2`, built again from its features.
fn bar(doc: &Document) -> f64 {
    let mut s = Session::new(doc.clone());
    run(&mut s, "inspect.measure", json!({"bodies": ["Body2"]}))["total"]["volume_mm3"].as_f64().unwrap()
}

/// The rules the design's loft is built by, and the volume of its body, built again.
fn loft(doc: &Document) -> (Value, f64) {
    let saved: Value = serde_json::from_str(&doc.to_json()).unwrap();
    let rules = saved["features"].as_array().unwrap().iter().find(|f| f["type"] == "loft").unwrap()["skin_rules"].clone();
    let mut s = Session::new(doc.clone());
    (rules, run(&mut s, "inspect.measure", json!({"bodies": ["Body1"]}))["total"]["volume_mm3"].as_f64().unwrap())
}

/// The loft through circles of radius 20, 10 and 20 at z 0, 5 and 40, as the releases build it: its side is
/// the parabola through (20, 0), (10, 5) and (20, 40), at 0, √125 and √125 + √1325 (the chords between
/// them), turned about z. Its volume is ∫ π r² dz. This build's own loft of the circles is 17876.631.
const LOFT: f64 = 16_624.367_010;

/// `loft-and-boxed-text-0.79.0.sc`: that loft, and a sketch text typed with a width, which 0.79.0 leaves out.
/// Its format is a finished one here.
#[test]
fn a_loft_of_0_79_0_keeps_its_shape() {
    let doc = Document::from_json(&text("loft-and-boxed-text-0.79.0.sc")).unwrap();
    assert!(doc.newer_file.is_none());
    let (rules, volume) = loft(&doc);
    assert_eq!(rules, json!({"curve_spacing": true, "cubic_ends": true}));
    assert!((volume - LOFT).abs() < 1e-5, "{volume}");
}

/// `loft-and-boxed-text-0.80.0.sc`: the same saved by 0.80.0, whose format 110 this build still has pending.
/// The loft keeps its shape by this build's own step, and the file is said to be a newer version's: the
/// text's box isn't read, is named, and goes back when the design is saved.
#[test]
fn a_loft_of_0_80_0_keeps_its_shape_and_what_is_not_read_is_named_and_kept() {
    let text = text("loft-and-boxed-text-0.80.0.sc");
    assert!(solidcraft_doc::format::says_newer(&text));
    let doc = Document::from_json(&text).unwrap();
    let newer = doc.newer_file.as_deref().unwrap();
    assert!(newer.notice().contains("Saved by a newer SolidCraft (format 110 with `"), "{}", newer.notice());
    assert!(newer.not_understood.iter().any(|what| what.contains("links[0].source.style")), "{:?}", newer.not_understood);
    let (rules, volume) = loft(&doc);
    assert_eq!(rules, json!({"curve_spacing": true, "cubic_ends": true}));
    assert!((volume - LOFT).abs() < 1e-5, "{volume}");

    let saved = doc.to_json();
    let json: Value = serde_json::from_str(&saved).unwrap();
    assert_eq!(json["format"], json!(DESIGN.format_string(FORMAT)));
    let listed: Vec<String> = serde_json::from_value(json["format_pending"].clone()).unwrap();
    assert!(pending_names().iter().all(|own| listed.contains(own)), "{listed:?}");
    assert!(listed.iter().any(|name| name == "sketch-text-width"), "{listed:?}");
    let before: Value = serde_json::from_str(&text).unwrap();
    let style = |design: &Value| design["features"].as_array().unwrap().last().unwrap()["sketch"]["links"][0]["source"]["style"].clone();
    assert!(!style(&before).is_null());
    assert_eq!(style(&json), style(&before));

    let again = Document::from_json(&saved).unwrap();
    assert!(again.newer_file.is_some() && !DESIGN.needs_upgrade(FORMAT, Some(&listed)));
    assert_eq!(serde_json::from_str::<Value>(&again.to_json()).unwrap(), json, "a second save changes nothing");
}

/// `extrude-offset-and-fillet-0.78.0.sc`, saved by SolidCraft 0.78.0: a square extruded with its sides
/// moved out by 1, and a bar 3 x 20 x 40 with two opposite edges rounded by 5, wider than the 3 mm face,
/// set to keep edges. 0.78.0 rolls past the face's far edge where several edges are picked and says
/// 2196.336713 mm³ for the bar. Its format is a finished one here: the offset is read, and this build's own
/// step for such a fillet runs, so the bar stays as 0.78.0 built it.
#[test]
fn a_design_of_0_78_0_gets_this_build_s_steps() {
    let doc = Document::from_json(&text("extrude-offset-and-fillet-0.78.0.sc")).unwrap();
    assert!(doc.newer_file.is_none() && keeps_alone(&doc));
    assert!((bar(&doc) - 2_196.336_713).abs() < 1e-5, "{}", bar(&doc));
    let json: Value = serde_json::from_str(&doc.to_json()).unwrap();
    assert_eq!(json["features"][1]["extent"]["profile_offset"], json!("1"));
}

/// `extrude-and-fillet-scx-round-55.sc`, the same bodies without the offset, saved by round 55's
/// CLI with its list of 25 changes. That build's fillet keeps the far edge of each round's face:
/// `40·(3·√(5² − 2²) − ∫₀³ √(5² − (5 − x)²) dx)` = 153.572371 mm³ off the bar's 2400.
///
/// It is no newer version's file, and a change it lists doesn't run again: the fillet isn't marked as
/// one from before the rule.
#[test]
fn a_design_of_an_earlier_scx_build_gets_only_the_steps_it_misses() {
    let text = text("extrude-and-fillet-scx-round-55.sc");
    assert!(!solidcraft_doc::format::says_newer(&text));
    let listed: Vec<String> = serde_json::from_value(serde_json::from_str::<Value>(&text).unwrap()["format_pending"].clone()).unwrap();
    assert!(listed.len() == 25 && listed.iter().any(|name| name == "fillet-keeps-alone"));
    let doc = Document::from_json(&text).unwrap();
    assert!(doc.newer_file.is_none() && !keeps_alone(&doc));
    assert!((bar(&doc) - 2_246.427_629).abs() < 1e-5, "{}", bar(&doc));
    assert_eq!(doc.format_pending, pending_names());
}

/// A script step that says the format of 0.78.0 or 0.80.0 without a list is that release's: its fillet gets
/// the step too, and one that lists this build's changes, or says no format, doesn't.
#[test]
fn a_script_step_of_a_release_gets_this_build_s_steps() {
    let fillet = serde_json::from_str::<Value>(&text("extrude-offset-and-fillet-0.78.0.sc")).unwrap()["features"][3].clone();
    let of = |number: u32| DESIGN.format_string(number);
    for (said, marked) in [
        (json!({"format": of(108)}), true),
        (json!({"format": of(110)}), true),
        (json!({"format": of(FORMAT), "format_pending": pending_names()}), false),
        (json!({}), false),
    ] {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 3, "width": 20, "height": 40}));
        let mut params = said.clone();
        params["feature"] = fillet.clone();
        run(&mut s, "timeline.add", params);
        assert_eq!(keeps_alone(&s.doc), marked, "{said}");
    }
}

/// The design in `file`, read with the model saved beside it, and built from its features alone.
fn opened(file: &str) -> Session {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures").join(file);
    let read = solidcraft_io::read_design_file_once(&path.to_string_lossy(), None::<fn(solidcraft_io::DesignPreview)>, false).unwrap();
    Session::new(read.doc)
}

/// The fields `field` of the design's features of type `kind`.
fn saved_field(s: &Session, kind: &str, field: &str) -> Vec<Value> {
    let doc: Value = serde_json::from_str(&s.doc.to_json()).unwrap();
    doc["features"].as_array().unwrap().iter().filter(|f| f["type"] == kind).map(|f| f[field].clone()).collect()
}

/// `shaft-flat-chamfered-*.sc`: a shaft of radius 5.25 and length 6.254 with a flat 3.177 beyond its middle,
/// both long edges of the flat chamfered by 0.5. The releases have the shaft's wall in two pieces at its
/// seam and save the edges by them (`F1:side#2|F2:-y`); here the wall is whole. Only the model saved in the
/// file tells that the pieces are a seam's. Read without it, as a newer version's file was, both edges
/// had to be picked again and the chamfers were gone: 465.846850.
///
/// By hand: each chamfer takes the triangle between the 0.5 on the flat, the chord of the 0.5 round
/// the shaft (behaviour decision 99) and the chamfer, and the sliver between that chord and the shaft.
/// The releases took 0.5 as the chord, which makes 464.533645.
#[test]
fn chamfers_on_a_wall_the_releases_have_in_pieces_stay() {
    use solidcraft_math::det::DetMath;
    let (r, c, h, d) = (5.25f64, -3.177f64, 6.254f64, 0.5f64);
    let round = (c / r).det_acos();
    let shaft = h * (r * r * round - c * (r * r - c * c).sqrt());
    let chord = 2.0 * r * (d / (2.0 * r)).det_sin();
    let sliver = r * r * (d / r - (d / r).det_sin()) / 2.0;
    let want = shaft - 2.0 * h * (d * chord * (round - d / (2.0 * r)).det_sin() / 2.0 + sliver);
    assert!((want - 464.534_176).abs() < 1e-6, "{want}");
    for version in ["0.78.0", "0.79.0", "0.80.0"] {
        let mut s = opened(&format!("shaft-flat-chamfered-{version}.sc"));
        let names = saved_field(&s, "chamfer", "edge_names");
        assert!(!names[0].to_string().contains("??"), "{version}: {names:?}");
        let got = volume(&mut s);
        assert!((got - want).abs() < 1e-5, "{version}: {got}, not {want}");
    }
}

/// `delete-face-blind-hole-wall-chamfered-*.sc`: a plate 40 x 30 x 5 with a blind hole of radius 10, its floor
/// 1 above the underside, its rim chamfered by 1, and the hole's wall deleted. The releases took the floor
/// along (behaviour decision 286), which only the model saved in the file tells: the 45 degree cone runs on
/// through the plate, radius 11 at the top and 6 at the underside. With the floor left it is 4965.368819.
#[test]
fn a_blind_holes_floor_the_releases_took_along_goes() {
    let want = 6000.0 - 5.0 * std::f64::consts::PI * (121.0 + 66.0 + 36.0) / 3.0;
    for version in ["0.79.0", "0.80.0"] {
        let mut s = opened(&format!("delete-face-blind-hole-wall-chamfered-{version}.sc"));
        assert_eq!(saved_field(&s, "delete_face", "closed_in"), [json!(true)], "{version}");
        let got = volume(&mut s);
        assert!((got - want).abs() < 1e-5, "{version}: {got}, not {want}");
    }
}

/// `bar-rounds-keep-edges-*.sc`: a bar 3 x 20 x 40, two opposite long edges rounded by 5, wider than its 3 mm
/// faces, set to keep edges. With several edges picked the releases roll past the face, so each round takes
/// `40·(15 − ∫₀³ √(25 − (5 − x)²) dx)`. Kept at the far edges it is 2092.855258.
#[test]
fn rounds_of_several_edges_roll_past_as_the_releases_built_them() {
    use solidcraft_math::det::DetMath;
    // ∫ √(25 − u²) du from 2 to 5.
    let under = 25.0 * std::f64::consts::FRAC_PI_4 - (21f64.sqrt() + 12.5 * 0.4f64.det_asin());
    let want = 2400.0 - 80.0 * (15.0 - under);
    for version in ["0.79.0", "0.80.0"] {
        let mut s = opened(&format!("bar-rounds-keep-edges-{version}.sc"));
        assert_eq!(saved_field(&s, "fillet", "keeps_alone"), [json!(true)], "{version}");
        let got = volume(&mut s);
        assert!((got - want).abs() < 1e-5, "{version}: {got}, not {want}");
    }
}

/// `sheet-loft-net-edited-*.sc`: a sheet lofted between two equal cubic splines with the control points
/// (0, 0), (10, 2), (20, 0), (30, 2), (40, 0), at y 0 and 20, and the middle control point at y 0 moved up by
/// 10. Halfway along the splines their weights are 1/4, 1/2, 1/4, so the sheet is 1 high there and the edit
/// lifts it by 5. Its net runs the other way here than on solidcore (behaviour decision 210): read by this
/// build's directions the edit fails, and the sheet is as lofted.
#[test]
fn an_edit_of_a_sheet_lofts_net_moves_the_point_it_was_made_on() {
    for version in ["0.79.0", "0.80.0"] {
        let s = opened(&format!("sheet-loft-net-edited-{version}.sc"));
        assert_eq!(saved_field(&s, "edit_face", "loft_net"), [json!("as_lofted")], "{version}");
        let sheet = s.world_state().unwrap().body("Skin").unwrap().body.exact_bounds().unwrap();
        assert!((sheet.max.z - 6.0).abs() < 1e-4, "{version}: {sheet:?}");
    }
}

/// `loft-start-angle-*.sc`: a loft from a circle of radius 10 to one of radius 5, 20 above it, leaving the first
/// at 20 degrees. The volume is the one that 0.78.0, 0.79.0 and 0.80.0 give, not one worked out by
/// hand. By this build's older rule for the angle it is 4242.120090, in six faces.
#[test]
fn a_loft_leaving_at_an_angle_keeps_the_releases_rule() {
    for version in ["0.79.0", "0.80.0"] {
        let mut s = opened(&format!("loft-start-angle-{version}.sc"));
        assert_eq!(saved_field(&s, "loft", "angle_by_normals"), [json!(true)], "{version}");
        let got = volume(&mut s);
        assert!((got - 4_305.129_084).abs() < 1e-5, "{version}: {got}");
    }
}

/// Files that 0.80.0 saved and round 60 opened and saved again (`*-0.80.0-saved-again-by-scx-round-60.sc`): they
/// have 0.80.0's format, no list of changes, and a kernel stamp that names scx. Each stays as round 60
/// showed it, as nothing in it tells what was made where:
///
/// - the bar's two rounds kept at the far edges: 153.572371 off for each, where 0.80.0's own file,
///   above, has them roll past;
/// - the shaft's chamfers, whose edges still have 0.80.0's names, with no model of a release beside them;
/// - a box of 20 with one wall drafted by 5 degrees and then by 3 more with the pull (0.2, 0, 1): the 3 are
///   added to the wall's lean, `8000 − 4000·tan 8°`. Measured from the pull it is 8584.245085.
#[test]
fn a_release_s_design_saved_again_by_round_60_stays_as_shown_there() {
    use solidcraft_math::det::DetMath;
    let draft = 8000.0 - 4000.0 * 8f64.to_radians().det_tan();
    for (file, want) in [("bar-rounds-keep-edges", 2_092.855_258), ("shaft-flat-chamfered", 464.534_176), ("leaning-draft-from-a-pull", draft)] {
        let mut s = opened(&format!("{file}-0.80.0-saved-again-by-scx-round-60.sc"));
        let got = volume(&mut s);
        assert!((got - want).abs() < 1e-5, "{file}: {got}, not {want}");
    }
}
