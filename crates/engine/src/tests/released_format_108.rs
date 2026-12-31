//! Format 108 is what SolidCraft 0.78.0 fixed, and what this build still writes with a list of its own
//! changes: each one's file opens as what it is (behaviour decision 290). Goes when `v108/` comes in.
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

/// `extrude-offset-and-fillet-0.78.0.sc`, saved by SolidCraft 0.78.0: a square extruded with its sides
/// moved out by 1 (`profile_offset`, which this build doesn't have), and a bar 3 x 20 x 40 with two
/// opposite edges rounded by 5, wider than the 3 mm face, set to keep edges. 0.78.0 rolls past the
/// face's far edge where several edges are picked and says 2196.336713 mm³ for the bar.
///
/// The file is said to be a newer version's, what isn't read is named and goes back when it is saved,
/// and this build's own step for such a fillet runs, once: the bar stays as 0.78.0 built it.
#[test]
fn a_design_of_0_78_0_is_a_newer_version_s_and_gets_this_build_s_steps() {
    let text = text("extrude-offset-and-fillet-0.78.0.sc");
    assert!(solidcraft_doc::format::says_newer(&text));
    let doc = Document::from_json(&text).unwrap();
    let newer = doc.newer_file.as_deref().unwrap();
    assert!(newer.notice().contains("Saved by a newer SolidCraft (format 108 with `"), "{}", newer.notice());
    assert!(newer.not_understood.iter().any(|what| what.contains("profile_offset")), "{:?}", newer.not_understood);
    assert!(keeps_alone(&doc));
    assert!((bar(&doc) - 2_196.336_713).abs() < 1e-5, "{}", bar(&doc));

    let saved = doc.to_json();
    let json: Value = serde_json::from_str(&saved).unwrap();
    assert_eq!(json["format"], json!(DESIGN.format_string(FORMAT)));
    let listed: Vec<String> = serde_json::from_value(json["format_pending"].clone()).unwrap();
    assert!(pending_names().iter().all(|own| listed.contains(own)), "{listed:?}");
    assert!(listed.iter().any(|name| name == "extrude-profile-offset"), "{listed:?}");
    assert_eq!(json["features"][1]["extent"]["profile_offset"], json!("1"));

    let again = Document::from_json(&saved).unwrap();
    assert!(again.newer_file.is_some() && !DESIGN.needs_upgrade(FORMAT, Some(&listed)));
    assert_eq!(serde_json::from_str::<Value>(&again.to_json()).unwrap(), json, "a second save changes nothing");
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

/// A script step that says format 108 without a list is 0.78.0's: its fillet gets the step too, and one
/// that lists this build's changes, or says no format, doesn't.
#[test]
fn a_script_step_of_0_78_0_gets_this_build_s_steps() {
    let fillet = serde_json::from_str::<Value>(&text("extrude-offset-and-fillet-0.78.0.sc")).unwrap()["features"][3].clone();
    let format = DESIGN.format_string(108);
    for (said, marked) in
        [(json!({"format": format}), true), (json!({"format": format, "format_pending": pending_names()}), false), (json!({}), false)]
    {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 3, "width": 20, "height": 40}));
        let mut params = said.clone();
        params["feature"] = fillet.clone();
        run(&mut s, "timeline.add", params);
        assert_eq!(keeps_alone(&s.doc), marked, "{said}");
    }
}
