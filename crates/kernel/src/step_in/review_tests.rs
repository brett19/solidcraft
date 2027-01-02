//! Text and links read from drawn annotations, on records added to the conformance washer.

use super::step_read_callout_text;

#[test]
fn drawn_pmi_text_keeps_links_on_members_and_does_not_infer_values_from_names() {
    let records = r"#200=DRAUGHTING_CALLOUT('diameter 12',(#201,#202));
#201=(ANNOTATION_CURVE_OCCURRENCE() ANNOTATION_OCCURRENCE() STYLED_ITEM('',(),#203));
#203=GEOMETRIC_CURVE_SET('diameter',());
#204=DIMENSIONAL_SIZE(#205,'diameter');
#205=SHAPE_ASPECT('','',#13,.T.);
#206=DRAUGHTING_MODEL_ITEM_ASSOCIATION('','',#204,#100,#201);
#207=DRAUGHTING_MODEL_ITEM_ASSOCIATION('','',#204,#100,#200);
#208=ANNOTATION_CURVE_OCCURRENCE('Flatness.1',(),#203);
";
    let file = |lines: &str| crate::STEP_WASHER.replace("ENDSEC;\nEND-ISO", &format!("{lines}ENDSEC;\nEND-ISO"));
    let readings = step_read_callout_text(&file(records)).unwrap();
    assert_eq!(readings.len(), 2);
    assert_eq!(readings[0].semantic, [204]);
    assert_eq!(readings[0].missing, [202]);
    assert_eq!(readings[0].kinds, ["diameter"]);
    assert!(readings[0].texts.is_empty());
    assert_eq!(readings[1].item, 208);
    assert!(readings[1].semantic.is_empty());
    assert!(readings[1].texts.is_empty());
    let duplicate = file("#200=DRAUGHTING_CALLOUT('a',());\n#200=DRAUGHTING_CALLOUT('b',());\n");
    assert!(step_read_callout_text(&duplicate).is_err());
}

#[test]
fn drawn_pmi_text_bounds_the_work_of_repeated_references() {
    // The text itself fits. Expanding one long literal for every occurrence does not.
    let text = "1".repeat(4096);
    let members = vec!["#201"; 1025].join(",");
    let records = format!(
        "#200=DRAUGHTING_CALLOUT('a',({members}));\n#201=ANNOTATION_TEXT_OCCURRENCE('',(),#202);\n\
         #202=TEXT_LITERAL('','{text}',#17,'',.RIGHT.,$);\n"
    );
    let file = crate::STEP_WASHER.replace("ENDSEC;\nEND-ISO", &format!("{records}ENDSEC;\nEND-ISO"));
    let error = step_read_callout_text(&file).unwrap_err();
    assert!(error.to_string().contains("too much STEP annotation text"), "{error}");
}

#[test]
fn drawn_pmi_keeps_validation_text_and_missing_links_on_their_own_callout() {
    let records = "#200=DRAUGHTING_CALLOUT('A',(#201));
#201=ANNOTATION_CURVE_OCCURRENCE('',(),#202);
#202=GEOMETRIC_CURVE_SET('',());
#203=CHARACTERIZED_ITEM_WITHIN_REPRESENTATION('','',#201,#100);
#204=PROPERTY_DEFINITION('pmi validation property','',#203);
#205=PROPERTY_DEFINITION_REPRESENTATION(#204,#206);
#206=REPRESENTATION('',(#207,#208,#209),#5);
#207=DESCRIPTIVE_REPRESENTATION_ITEM('equivalent unicode string','12');
#208=DESCRIPTIVE_REPRESENTATION_ITEM('count','1');
#210=DRAUGHTING_CALLOUT('B',(#211));
#211=ANNOTATION_CURVE_OCCURRENCE('',(),#202);
#212=CHARACTERIZED_ITEM_WITHIN_REPRESENTATION('','',#210,#100);
#213=PROPERTY_DEFINITION('pmi validation property','',#212);
#214=PROPERTY_DEFINITION_REPRESENTATION(#213,#215);
";
    let file = crate::STEP_WASHER.replace("ENDSEC;\nEND-ISO", &format!("{records}ENDSEC;\nEND-ISO"));
    let readings = step_read_callout_text(&file).unwrap();
    assert_eq!(readings.len(), 2);
    assert_eq!(readings[0].item, 200);
    assert_eq!(readings[0].missing, [209]);
    assert_eq!(readings[0].texts.len(), 1);
    let text = &readings[0].texts[0];
    assert_eq!((text.owner, text.record, text.text.as_str()), (201, 207, "12"));
    assert_eq!(readings[1].item, 210);
    assert_eq!(readings[1].missing, [215]);
    assert!(readings[1].texts.is_empty());
}

#[test]
fn drawn_pmi_reads_names_and_literals_on_simple_and_complex_items() {
    let records = "#200=(DRAUGHTING_CALLOUT((#201)) GEOMETRICAL_TOLERANCE_CALLOUT() REPRESENTATION_ITEM('Bore'));
#201=ANNOTATION_TEXT_OCCURRENCE('Label',(#204),#202);
#202=TEXT_LITERAL('','10',#17,'',.RIGHT.,$);
#203=(ANNOTATION_OCCURRENCE() ANNOTATION_TEXT_OCCURRENCE() DRAUGHTING_ANNOTATION_OCCURRENCE()
      GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM('Note') STYLED_ITEM((#204),#202));
#204=PRESENTATION_STYLE_ASSIGNMENT(());
#205=ANNOTATION_TEXT_OCCURRENCE('Free',(#204),#202);
";
    let file = crate::STEP_WASHER.replace("ENDSEC;\nEND-ISO", &format!("{records}ENDSEC;\nEND-ISO"));
    let readings = step_read_callout_text(&file).unwrap();
    assert_eq!(readings.len(), 3);
    for (row, (item, name, owner)) in readings.iter().zip([(200, "Bore", 201), (203, "Note", 203), (205, "Free", 205)]) {
        assert_eq!((row.item, row.name.as_str()), (item, name));
        assert_eq!(row.occurrences, [owner]);
        assert!(row.missing.is_empty());
        assert_eq!(row.texts.len(), 1);
        let text = &row.texts[0];
        assert_eq!((text.owner, text.record, text.text.as_str(), text.placement), (owner, 202, "10", Some(17)));
    }
}
