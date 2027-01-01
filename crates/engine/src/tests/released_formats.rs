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
