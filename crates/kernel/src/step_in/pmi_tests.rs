//! The semantic PMI of a STEP file read back ([`crate::step_read_pmi`]): main's tests of units, groups of
//! faces and tables. Reading it is refused here yet, so they fail until it is there; each is listed in
//! tests/KNOWN_FAILING_TESTS.

use super::p21;
use crate::body::Body;
use crate::step_pmi::*;
use crate::{ExportBody, StepHeader, step_export_bodies_with_pmi};
use solidcraft_geom::prelude::*;
use solidcraft_values::Vec3;

/// The box's record face on `axis` at its low or high end.
fn box_face(body: &Body, axis: u8, high: bool) -> usize {
    let sources = body.face_sources().unwrap();
    sources.iter().position(|s| matches!(s.as_ref(), Some(crate::FaceSource::Box { axis: a, high: h, .. }) if *a == axis && *h == high)).unwrap()
}

fn side(pin: &Body) -> usize {
    (0..pin.face_count()).find(|f| matches!(crate::face_surface(pin, *f), Some(crate::FaceSurface::Cylinder { .. }))).unwrap()
}

/// A block and two pins, one part, and PMI of every kind the writer writes on them: datums on a
/// face and an edge, a size establishing a datum, the form, orientation, location and runout
/// tolerances with zones and modifiers, a size of two like features, distances between faces,
/// edges, a vertex and a centre, an angle, a basic and a reference dimension, and a fit.
fn every_kind() -> (Vec<Body>, StepPmi) {
    let block = crate::box_solid(Vec3::ZERO, Vec3::new(40.0, 30.0, 10.0)).unwrap();
    let pins: Vec<Body> = [60.0, 80.0].iter().map(|x| crate::cylinder(Vec3::new(*x, 15.0, 0.0), Vec3::Z, 5.0, 10.0).unwrap()).collect();
    let face = |axis, high| PmiItem::Face(PmiFace { body: 0, face: box_face(&block, axis, high) });
    let pin = |i: usize| PmiFace { body: i + 1, face: side(&pins[i]) };
    let ends = block.edge_ends(1e-3).unwrap();
    let edge = ends.iter().position(|e| e.iter().all(|p| p.z.abs() < 1e-9)).unwrap();
    let other = ends.iter().position(|e| e.iter().all(|p| (p.z - 10.0).abs() < 1e-9)).unwrap();
    let corner = (0..block.vertex_count()).position(|v| block.vertex_point(v).unwrap().dist(Vec3::ZERO) < 1e-9).unwrap();
    let to = |label: &str, material| PmiDatumRef { label: label.into(), material };
    let tolerance =
        |kind, name: &str, value_mm, zone, material, datums, items| PmiTolerance { kind, name: name.into(), value_mm, zone, material, datums, items };
    let dimension = |measured, value, deviations, qualifier, fit, datum| PmiDimension { measured, value, deviations, qualifier, fit, datum };
    let pmi = StepPmi {
        datums: vec![
            PmiDatum { label: "A".into(), items: vec![face(2, false)] },
            PmiDatum { label: "B".into(), items: vec![PmiItem::Edge(PmiEdge { body: 0, edge })] },
        ],
        dimensions: vec![
            dimension(PmiMeasured::Size { size: PmiSize::Diameter, items: vec![PmiItem::Face(pin(0))] }, 10.0, None, None, None, Some("C".into())),
            dimension(
                PmiMeasured::PatternSize { size: PmiSize::Radius, features: vec![vec![PmiItem::Face(pin(0))], vec![PmiItem::Face(pin(1))]] },
                5.0,
                Some([0.1, -0.05]),
                None,
                None,
                None,
            ),
            dimension(
                PmiMeasured::Distance { from: vec![face(1, false)], to: vec![face(1, true)] },
                30.0,
                None,
                None,
                Some(PmiFit { deviation: "h".into(), grade: "7".into() }),
                None,
            ),
            dimension(
                PmiMeasured::Distance { from: vec![PmiItem::Edge(PmiEdge { body: 0, edge: other })], to: vec![face(2, false)] },
                10.0,
                None,
                Some(PmiQualifier::Theoretical),
                None,
                None,
            ),
            dimension(
                PmiMeasured::Distance { from: vec![PmiItem::Vertex(PmiVertex { body: 0, vertex: corner })], to: vec![PmiItem::Centre(pin(1))] },
                80.0,
                None,
                Some(PmiQualifier::Auxiliary),
                None,
                None,
            ),
            dimension(
                PmiMeasured::Angle { from: vec![face(2, false)], to: vec![face(0, false)] },
                std::f64::consts::FRAC_PI_2,
                Some([0.5f64.to_radians(), -0.25f64.to_radians()]),
                None,
                None,
                None,
            ),
        ],
        tolerances: vec![
            tolerance(PmiToleranceKind::Flatness, "F1", 0.05, PmiZone::Width, None, vec![], vec![face(2, false)]),
            tolerance(PmiToleranceKind::Perpendicularity, "F2", 0.1, PmiZone::Width, None, vec![to("A", None)], vec![face(0, true)]),
            tolerance(
                PmiToleranceKind::Position,
                "F3",
                0.2,
                PmiZone::Diameter,
                Some(PmiMaterial::Maximum),
                vec![to("A", None), to("B", Some(PmiMaterial::Least)), to("C", Some(PmiMaterial::Maximum))],
                vec![PmiItem::Face(pin(1))],
            ),
            tolerance(PmiToleranceKind::CircularRunout, "F4", 0.02, PmiZone::Width, None, vec![to("C", None)], vec![face(1, false)]),
            tolerance(
                PmiToleranceKind::Straightness,
                "F5",
                0.01,
                PmiZone::Width,
                None,
                vec![],
                vec![PmiItem::Edge(PmiEdge { body: 0, edge: other })],
            ),
            tolerance(PmiToleranceKind::Position, "F6", 0.3, PmiZone::SphericalDiameter, None, vec![to("A", None)], vec![face(0, false)]),
        ],
    };
    let mut bodies = vec![block];
    bodies.extend(pins);
    (bodies, pmi)
}

fn export(bodies: &[Body], pmi: &StepPmi) -> crate::StepExport {
    let names = ["Block", "Pin", "Pin 2"];
    let bodies: Vec<ExportBody> = bodies.iter().zip(names).map(|(body, name)| ExportBody { name: name.into(), body, color: None }).collect();
    step_export_bodies_with_pmi(&bodies, &StepHeader::default(), |_, _| String::new(), pmi).unwrap()
}

/// #34015: every kind of PMI reads back the same from a file in any length unit: the sizes,
/// distances, deviations and tolerance zones in millimetres, the angles as they were.
#[test]
fn every_kind_of_pmi_reads_back_the_same_from_every_length_unit() {
    let (bodies, pmi) = every_kind();
    let exported: Vec<ExportBody> = bodies.iter().map(|body| ExportBody { name: "Part".into(), body, color: None }).collect();
    // Dividing by the unit and multiplying back rounds the last digits.
    let round = |x: f64| (x * 1e9).round() / 1e9;
    let read = |length_unit| {
        let header = StepHeader { length_unit, ..Default::default() };
        let text = step_export_bodies_with_pmi(&exported, &header, |_, _| String::new(), &pmi).unwrap().text;
        let imported = crate::step_import(&text).unwrap();
        assert!(imported.warnings.is_empty(), "{length_unit:?}: {:?}", imported.warnings);
        let mut read = step_read_pmi(&text, &imported.bodies).unwrap();
        assert_eq!(read.not_read, Vec::<String>::new(), "{length_unit:?}");
        for t in &mut read.pmi.tolerances {
            t.value_mm = round(t.value_mm);
        }
        for d in &mut read.pmi.dimensions {
            d.value = round(d.value);
            d.deviations = d.deviations.map(|d| d.map(round));
        }
        // The axis a distance is measured from is geometry added after the export: the second pin's,
        // through (80, 15).
        let ex = p21::parse(&text).unwrap().exchange;
        let axis = ex.instances().find(|(_, e)| e.name() == "AXIS1_PLACEMENT").unwrap().1.params()[1].as_ref_id().unwrap();
        let point =
            ex.get(axis).unwrap().params()[1].as_list().unwrap().iter().map(|x| round(x.as_f64().unwrap() * length_unit.mm())).collect::<Vec<_>>();
        assert_eq!(point[..2], [80.0, 15.0], "{length_unit:?}");
        read.pmi
    };
    let mm = read(crate::LengthUnit::Millimetre);
    assert_eq!((mm.datums.is_empty(), mm.dimensions.len(), mm.tolerances.len()), (false, pmi.dimensions.len(), pmi.tolerances.len()));
    assert_eq!(mm.dimensions[0].value, 10.0);
    for unit in crate::LengthUnit::ALL {
        assert_eq!(read(unit), mm, "{unit:?}");
    }
}

/// The sample file (`docs/formats/samples/pmi-block.step`), a block with datums A and B, flatness
/// F1, perpendicularity F2, position F3 and circular runout F4, with lines changed by hand.
fn edited(changes: &[(&str, &str)]) -> ReadPmi {
    let mut text = include_str!("../../../../docs/formats/samples/pmi-block.step").to_owned();
    for (line, by) in changes {
        assert_eq!(text.matches(line).count(), 1, "the sample has one line `{line}`");
        text = text.replace(line, by);
    }
    step_read_pmi(&text, &crate::step_import(&text).unwrap().bodies).unwrap()
}

fn tolerance_names(read: &ReadPmi) -> Vec<&str> {
    read.pmi.tolerances.iter().map(|t| t.name.as_str()).collect()
}

const END: &str = "ENDSEC;\nEND-ISO-10303-21;";

const MAGNITUDE: &str = "#224=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#5);";

/// #42346: a tolerance of 0.02 in is 0.02 x 25.4 = 0.508 mm however the file defines the inch: over
/// any SI length, with its records together or alone, and with a factor of one record or two. A
/// centimetre written alone came in as 0.0508 mm, and a metre as 0.000508 mm.
#[test]
fn an_inch_reads_at_its_size_whatever_it_is_defined_over() {
    let mut want = edited(&[]);
    let mut check = |value: &str, unit: &str| {
        let records =
            format!("#224=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({value}),#303);\n#302=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n{unit}");
        let read = edited(&[(MAGNITUDE, &records)]);
        let got = read.pmi.tolerances[0].value_mm;
        assert!((got - 0.508).abs() < 1e-12, "{got}: {unit}");
        want.pmi.tolerances[0].value_mm = got;
        assert_eq!(read, want, "{unit}");
    };
    for (prefix, factor) in
        [(".MILLI.", "25.4"), (".CENTI.", "2.54"), (".DECI.", "0.254"), ("$", "0.0254"), (".KILO.", "2.54E-5"), (".MICRO.", "25400.")]
    {
        for base in [format!("SI_UNIT(*,{prefix},.METRE.)"), format!("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT({prefix},.METRE.))")] {
            for measure in [
                format!("LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({factor}),#300)"),
                format!("(LENGTH_MEASURE_WITH_UNIT()MEASURE_WITH_UNIT(LENGTH_MEASURE({factor}),#300))"),
            ] {
                for inch in ["(CONVERSION_BASED_UNIT('INCH',#301)LENGTH_UNIT()NAMED_UNIT(#302))", "CONVERSION_BASED_UNIT(#302,'INCH',#301)"] {
                    check("0.02", &format!("#300={base};\n#301={measure};\n#303={inch};"));
                }
            }
        }
    }
    // The SI units themselves written alone, and 0.001 of 20 in given as a unit of its own.
    check("0.508", "#303=SI_UNIT(*,.MILLI.,.METRE.);");
    check("0.0508", "#303=SI_UNIT(*,.CENTI.,.METRE.);");
    check("0.000508", "#303=SI_UNIT(*,$,.METRE.);");
    check(
        "0.001",
        "#299=SI_UNIT(*,.CENTI.,.METRE.);
#300=CONVERSION_BASED_UNIT(#302,'INCH',#298);
#298=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(2.54),#299);
#301=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(20.),#300);
#303=(CONVERSION_BASED_UNIT('TWENTY INCH',#301)LENGTH_UNIT()NAMED_UNIT(#302));",
    );
}

/// #42346: a tolerance whose unit is no length, or has no size this reader can tell, is listed with
/// its measure and unit, never read as so many mm; the others still read.
#[test]
fn a_tolerance_in_a_unit_that_is_no_known_length_is_listed_with_its_unit() {
    let all = edited(&[]);
    let known = "unit #303 is not one this reader knows";
    for (unit, why) in [
        ("SI_UNIT(*,$,.RADIAN.)", "#224 is a length, and its unit #303 is an angle's"),
        ("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))", "#224 is a length, and its unit #303 is an angle's"),
        ("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.RADIAN.))", known),
        ("(CONVERSION_BASED_UNIT('INCH',#304)LENGTH_UNIT()NAMED_UNIT(*))", known),
        ("(CONVERSION_BASED_UNIT('INCH',#305)LENGTH_UNIT()NAMED_UNIT(*))", known),
        ("(CONVERSION_BASED_UNIT('INCH',#306)LENGTH_UNIT()NAMED_UNIT(*))", known),
        ("SI_UNIT(*,.WIBBLE.,.METRE.)", known),
        ("SI_UNIT(*,$,.GRAM.)", known),
        ("SI_UNIT(.METRE.)", known),
        ("(CONTEXT_DEPENDENT_UNIT('INCH')LENGTH_UNIT()NAMED_UNIT(*))", known),
    ] {
        let records = format!(
            "#224=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#303);\n#303={unit};\n#304=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(25.4),#6);\n#305=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.),#5);\n#306=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.),#303);"
        );
        let read = edited(&[(MAGNITUDE, &records)]);
        assert_eq!(read.pmi.tolerances, all.pmi.tolerances[1..], "{unit}");
        let [line] = read.not_read.as_slice() else { panic!("{unit}: {:?}", read.not_read) };
        assert!(line.contains("`F1`") && line.contains("#224") && line.contains(why), "{unit}: {line}");
    }
}

/// #42346: a dimension on a vertex finds it where the bodies have it. Once in a file whose own unit
/// is an inch over a centimetre written alone, whose points come in at 2.54 mm per unit while its
/// tolerances read as the inches they are; and once where only the product's context is in inches
/// and the bodies' own is in mm.
#[test]
fn a_vertex_is_found_at_the_size_the_bodies_came_in() {
    let (bodies, pmi) = every_kind();
    let text = export(&bodies, &pmi).text;
    let changed = |changes: &[(&str, &str)]| {
        changes.iter().fold(text.clone(), |text, (line, by)| {
            assert_eq!(text.matches(line).count(), 1, "the export has `{line}` once");
            text.replace(line, by)
        })
    };
    // The block's length along x, and what is read.
    let read = |text: &str| {
        let bodies = crate::step_import(text).unwrap().bodies;
        let block = &bodies.iter().find(|b| b.face_origin.len() == 6).unwrap().body;
        let xs: Vec<f64> = (0..block.vertex_count()).map(|v| block.vertex_point(v).unwrap().x).collect();
        (xs.iter().copied().fold(f64::MIN, f64::max) - xs.iter().copied().fold(f64::MAX, f64::min), step_read_pmi(text, &bodies).unwrap())
    };
    let near = |got: f64, want: f64| assert!((got - want).abs() < 1e-9, "{got}, not {want}");
    let unit = "#5=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));";
    let (length, mm) = read(&changed(&[(unit, unit)]));
    near(length, 40.0);
    assert!(mm.not_read.is_empty(), "{:?}", mm.not_read);

    let over_cm = "#5=(CONVERSION_BASED_UNIT('INCH',#999001)LENGTH_UNIT()NAMED_UNIT(*));
#999000=SI_UNIT(*,.CENTI.,.METRE.);
#999001=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(2.54),#999000);";
    let (length, inch) = read(&changed(&[(unit, over_cm)]));
    near(length, 40.0 * 2.54);
    assert!(inch.not_read.is_empty(), "{:?}", inch.not_read);
    assert_eq!(inch.pmi.dimensions.len(), mm.pmi.dimensions.len());
    for (inch, mm) in inch.pmi.tolerances.iter().zip(&mm.pmi.tolerances) {
        near(inch.value_mm, mm.value_mm * 25.4);
    }

    let context = text.lines().find(|l| l.starts_with("#9=(GEOMETRIC_REPRESENTATION_CONTEXT(3)")).unwrap();
    let in_inches = format!(
        "{}\n{}\n#999002=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#5);\n#999003=(CONVERSION_BASED_UNIT('INCH',#999002)LENGTH_UNIT()NAMED_UNIT(*));",
        context.replace("_CONTEXT((#5,", "_CONTEXT((#999003,"),
        context.replace("#9=", "#999009=")
    );
    assert!(in_inches.contains("((#999003,"));
    // The bodies' representation written as one record, and as one of several.
    for complex in [false, true] {
        let of_bodies = |l: &str| match l.split_once("=ADVANCED_BREP_SHAPE_REPRESENTATION(") {
            Some((id, values)) if complex => {
                let values = values.replace(",#9);", ",#999009)");
                format!("{id}=(ADVANCED_BREP_SHAPE_REPRESENTATION()REPRESENTATION({}SHAPE_REPRESENTATION());", values.replace(");", ")"))
            }
            Some(_) => l.replace(",#9);", ",#999009);"),
            None if l == context => in_inches.clone(),
            None => l.to_owned(),
        };
        let (length, two) = read(&text.lines().map(of_bodies).collect::<Vec<_>>().join("\n"));
        near(length, 40.0);
        assert_eq!(two, mm, "{complex}");
    }
}

/// F1's feature, and what names its face (the block's bottom, `#208`, which datum A is on too).
const FEATURE: &str = "#222=SHAPE_ASPECT('','',#17,.T.);";
const USAGE: &str = "#223=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#222,#211,#208);";

/// F1's feature as a group of `kind` with one member per item of `on` (`#208`, or a set of them),
/// each a shape aspect of its own.
fn group(kind: &str, on: &[&str]) -> (String, String) {
    let members: Vec<String> = (300..)
        .step_by(3)
        .zip(on)
        .map(|(id, item)| {
            let usage = if item.starts_with('#') { "GEOMETRIC_ITEM_SPECIFIC_USAGE" } else { "ITEM_IDENTIFIED_REPRESENTATION_USAGE" };
            format!(
                "#{id}=SHAPE_ASPECT('','',#17,.T.);\n#{}={usage}('','',#{id},#211,{item});\n#{}=SHAPE_ASPECT_RELATIONSHIP('','',#222,#{id});",
                id + 1,
                id + 2
            )
        })
        .collect();
    (format!("#222={kind}('','',#17,.T.);"), members.join("\n"))
}

/// #36561: a tolerance on a group with one feature is on that feature's face, through as many
/// groups as the file has, and however the usage names it.
#[test]
fn a_tolerance_on_a_group_is_followed_to_its_members_face() {
    let sample = edited(&[]);
    let on = |kind: &str, item: &str| {
        let (feature, members) = group(kind, &[item]);
        edited(&[(FEATURE, &feature), (USAGE, &members)])
    };
    for kind in ["COMPOSITE_SHAPE_ASPECT", "COMPOSITE_GROUP_SHAPE_ASPECT", "CONTINUOUS_SHAPE_ASPECT"] {
        assert_eq!(on(kind, "#208"), sample, "{kind}");
    }
    let (feature, member) = group("COMPOSITE_GROUP_SHAPE_ASPECT", &["#208"]);
    let nested = member
        .replace(
            "#300=SHAPE_ASPECT(",
            "#310=COMPOSITE_SHAPE_ASPECT('','',#17,.T.);\n#311=SHAPE_ASPECT_RELATIONSHIP('','',#310,#300);\n#300=SHAPE_ASPECT(",
        )
        .replace("#222,#300", "#222,#310");
    assert_eq!(edited(&[(FEATURE, &feature), (USAGE, &nested)]), sample, "a group in a group");

    for item in ["#208", "SET_REPRESENTATION_ITEM((#208))", "SET_REPRESENTATION_ITEM(#208)", "LIST_REPRESENTATION_ITEM((#208))"] {
        let usage = format!("#223=ITEM_IDENTIFIED_REPRESENTATION_USAGE('','',#222,#211,{item});");
        assert_eq!(edited(&[(USAGE, &usage)]), sample, "{item}");
    }
    // As one record of several, beside a callout's link to the same feature, which names no face.
    let combined = "#223=(GEOMETRIC_ITEM_SPECIFIC_USAGE()ITEM_IDENTIFIED_REPRESENTATION_USAGE('','',#222,#211,#208));\n#300=(DRAUGHTING_MODEL_ITEM_ASSOCIATION()ITEM_IDENTIFIED_REPRESENTATION_USAGE('','',#222,#301,#302));";
    assert_eq!(edited(&[(USAGE, combined)]), sample);
}

/// #36561: a tolerance or a datum on several faces is listed with their number, never put on the
/// first of them, whichever way the file names them.
#[test]
fn a_tolerance_or_a_datum_on_several_faces_is_listed_with_their_number() {
    let several = |n: usize, of: &str| format!("it is on {n} {of}, and SolidCraft can't keep more than one yet");
    let around = |n: &str| format!("it is all around {n}, which SolidCraft can't keep yet");
    let set = "SET_REPRESENTATION_ITEM((#201,#165))";
    let cases = [
        ("COMPOSITE_SHAPE_ASPECT", vec!["#208", "#201"], several(2, "faces")),
        ("COMPOSITE_GROUP_SHAPE_ASPECT", vec!["#208", set, "#98"], several(4, "faces")),
        ("ALL_AROUND_SHAPE_ASPECT", vec!["#201", "#165", "#187"], around("3 faces")),
        ("ALL_AROUND_SHAPE_ASPECT", vec!["#98"], around("1 face")),
        ("COMPOSITE_SHAPE_ASPECT", vec!["#137", "#94"], several(2, "edges")),
        ("COMPOSITE_SHAPE_ASPECT", vec!["#208", "#137"], several(2, "items")),
    ];
    for (kind, on, why) in cases {
        let (feature, members) = group(kind, &on);
        let read = edited(&[(FEATURE, &feature), (USAGE, &members)]);
        assert_eq!(tolerance_names(&read), ["F2", "F3", "F4"], "{kind} {on:?}");
        assert_eq!(read.not_read, [format!("tolerance `F1` (#225): {why}")], "{kind} {on:?}");
    }
    // One feature of two faces, in one usage or in two.
    let one = edited(&[(USAGE, "#223=ITEM_IDENTIFIED_REPRESENTATION_USAGE('','',#222,#211,SET_REPRESENTATION_ITEM((#208,#201)));")]);
    let two = edited(&[(USAGE, &format!("{USAGE}\n#300=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#222,#211,#201);"))]);
    for read in [one, two] {
        assert_eq!(read.not_read, [format!("tolerance `F1` (#225): {}", several(2, "faces"))]);
    }
    let usage = "#215=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#214,#211,#208);";
    let datum = edited(&[(usage, "#215=ITEM_IDENTIFIED_REPRESENTATION_USAGE('','',#214,#211,SET_REPRESENTATION_ITEM((#208,#142)));")]);
    assert_eq!(datum.pmi.datums.iter().map(|d| d.label.as_str()).collect::<Vec<_>>(), ["B"]);
    assert_eq!(datum.not_read, [format!("datum A: {}", several(2, "faces"))]);
}

/// All around a face means more than the face, however deep in a group the file says it: the
/// tolerance or the datum is listed, not read without it (Codex and CodeRabbit on #39072).
#[test]
fn all_around_inside_a_group_is_not_lost() {
    let why = "it is on 1 face with an all around condition, which SolidCraft can't keep yet";
    let member = "#300=SHAPE_ASPECT('','',#17,.T.);\n#301=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#300,#211,#208);\n#302=ALL_AROUND_SHAPE_ASPECT('','',#17,.T.);\n#303=SHAPE_ASPECT_RELATIONSHIP('','',#302,#300);\n";
    let (feature, _) = group("COMPOSITE_SHAPE_ASPECT", &["#208"]);
    let tolerance = edited(&[(FEATURE, &feature), (USAGE, &format!("{member}#304=SHAPE_ASPECT_RELATIONSHIP('','',#222,#302);"))]);
    assert_eq!(tolerance_names(&tolerance), ["F2", "F3", "F4"]);
    assert_eq!(tolerance.not_read, [format!("tolerance `F1` (#225): {why}")]);

    let usage = "#215=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#214,#211,#208);";
    let datum = edited(&[(usage, &format!("{member}#304=SHAPE_ASPECT_RELATIONSHIP('','',#214,#302);"))]);
    assert_eq!(datum.pmi.datums.iter().map(|d| d.label.as_str()).collect::<Vec<_>>(), ["B"]);
    assert_eq!(datum.not_read, [format!("datum A: {why}")]);
}

/// #36561: a datum feature's face can be its own, a member's or a group's (CAx-IF PMI practice
/// 4.1, 6.5.2), and its letter comes from its datum whichever of the two names the other.
#[test]
fn a_datum_reads_through_its_members_and_from_both_ends_of_its_link() {
    let sample = edited(&[]);
    let usage = "#215=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#214,#211,#208);";
    let member = "#300=SHAPE_ASPECT('','',#17,.T.);\n#301=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#300,#211,#208);\n";
    let direct = format!("{member}#302=SHAPE_ASPECT_RELATIONSHIP('','datum feature',#214,#300);");
    let grouped = format!(
        "{member}#302=COMPOSITE_GROUP_SHAPE_ASPECT('','multiple elements',#17,.T.);\n#303=SHAPE_ASPECT_RELATIONSHIP('','',#302,#300);\n#304=SHAPE_ASPECT_RELATIONSHIP('','',#214,#302);"
    );
    for records in [direct, grouped] {
        assert_eq!(edited(&[(usage, &records)]), sample, "{records}");
    }
    // The feature's own name is another letter: only its datum gives the right one.
    let (feature, renamed) = ("#214=DATUM_FEATURE('A','',#17,.T.);", "#214=DATUM_FEATURE('X','',#17,.T.);");
    let (link, turned) = ("#217=SHAPE_ASPECT_RELATIONSHIP('','',#214,#216);", "#217=SHAPE_ASPECT_RELATIONSHIP('','',#216,#214);");
    assert_eq!(edited(&[(feature, renamed)]), sample);
    assert_eq!(edited(&[(feature, renamed), (link, turned)]), sample);
}

/// #36561: a member named twice is one feature, as is a face two members share.
#[test]
fn a_member_or_a_face_named_twice_counts_once() {
    let sample = edited(&[]);
    let (feature, member) = group("COMPOSITE_GROUP_SHAPE_ASPECT", &["#208"]);
    let twice = format!("{member}\n#310=SHAPE_ASPECT_RELATIONSHIP('','',#222,#300);");
    assert_eq!(edited(&[(FEATURE, &feature), (USAGE, &twice)]), sample, "the member twice");
    let (feature, members) = group("COMPOSITE_GROUP_SHAPE_ASPECT", &["#208", "SET_REPRESENTATION_ITEM((#208,#208))"]);
    assert_eq!(edited(&[(FEATURE, &feature), (USAGE, &members)]), sample, "the face three times");
}

/// #36561: a group with no members, or a member with no face, is listed: the rest of the group
/// alone would be less than the file asks for.
#[test]
fn an_empty_group_or_member_is_listed() {
    let empty = edited(&[(FEATURE, "#222=COMPOSITE_GROUP_SHAPE_ASPECT('','multiple elements',#17,.T.);"), (USAGE, "")]);
    assert_eq!(empty.not_read, ["tolerance `F1` (#225): #222 is a group with no members"]);
    let (feature, members) = group("COMPOSITE_SHAPE_ASPECT", &["#208"]);
    let more =
        |record: &str| edited(&[(FEATURE, &feature), (USAGE, &format!("{members}\n#311=SHAPE_ASPECT_RELATIONSHIP('','',#222,#310);\n{record}"))]);
    assert_eq!(more("#310=SHAPE_ASPECT('','',#17,.T.);").not_read, ["tolerance `F1` (#225): #310 names no face, edge or vertex"]);
    assert_eq!(more("").not_read, ["tolerance `F1` (#225): #310 names no face, edge or vertex"], "a member the file does not have");
    let set = edited(&[(USAGE, "#223=ITEM_IDENTIFIED_REPRESENTATION_USAGE('','',#222,#211,SET_REPRESENTATION_ITEM((#208,$)));")]);
    assert_eq!(set.not_read, ["tolerance `F1` (#225): #0 is a missing entity (not a face, edge or vertex)"]);
    let between = edited(&[(FEATURE, "#222=BETWEEN_SHAPE_ASPECT('','',#17,.T.);")]);
    assert_eq!(between.not_read, ["tolerance `F1` (#225): #222 runs between two ends, which are not read yet"]);
}

/// #36561: a group that comes back to itself, and one too large or too deep to follow, end in a
/// line.
#[test]
fn a_group_in_a_circle_or_too_large_is_listed() {
    let group = |id: usize, member: usize| {
        format!("#{id}=COMPOSITE_SHAPE_ASPECT('','',#17,.T.);\n#{}=SHAPE_ASPECT_RELATIONSHIP('','',#{id},#{member});\n", id + 1)
    };
    let feature = "#222=COMPOSITE_SHAPE_ASPECT('','',#17,.T.);";
    let link = |to: usize| format!("{USAGE}\n#299=SHAPE_ASPECT_RELATIONSHIP('','',#222,#{to});\n");
    let itself = edited(&[(FEATURE, feature), (USAGE, &link(222))]);
    let circle = edited(&[(FEATURE, feature), (USAGE, &(link(300) + &group(300, 302) + &group(302, 222)))]);
    for read in [itself, circle] {
        assert_eq!(read.not_read, ["tolerance `F1` (#225): #222 is a group that is a member of itself"]);
    }
    let deep: String = (0..40).map(|i| group(300 + 2 * i, 302 + 2 * i)).collect();
    let members: String = (1000..6000)
        .map(|i| format!("#{i}=SHAPE_ASPECT('','',#17,.T.);\n#{}=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{i},#211,#208);\n#{}=SHAPE_ASPECT_RELATIONSHIP('','',#222,#{i});\n", i + 10_000, i + 20_000))
        .collect();
    for records in [link(300) + &deep, format!("{USAGE}\n{members}")] {
        let read = edited(&[(FEATURE, feature), (USAGE, &records)]);
        let [line] = read.not_read.as_slice() else { panic!("one line: {:?}", read.not_read) };
        assert!(line.starts_with("tolerance `F1` (#225): #") && line.ends_with(" has too many members or levels to follow"), "{line}");
    }
}

/// #36561: a large group is followed once however many tolerances are on it, and a file whose
/// groups all share it is followed so far and no further: every tolerance is read or listed.
#[test]
fn many_tolerances_on_large_groups_are_each_read_or_listed() {
    let member = |i: usize| {
        let (usage, link) = (i + 10_000, i + 20_000);
        format!(
            "#{i}=SHAPE_ASPECT('','',#17,.T.);\n#{usage}=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{i},#211,#208);\n#{link}=SHAPE_ASPECT_RELATIONSHIP('','',#222,#{i});\n"
        )
    };
    let shared = |i: usize| format!("#{i}=FLATNESS_TOLERANCE('shared','',#224,#222);\n");
    let own = |i: usize| {
        let (link, tolerance) = (i + 10_000, i + 20_000);
        format!(
            "#{i}=COMPOSITE_SHAPE_ASPECT('','',#17,.T.);\n#{link}=SHAPE_ASPECT_RELATIONSHIP('','',#{i},#222);\n#{tolerance}=FLATNESS_TOLERANCE('own','',#224,#{i});\n"
        )
    };
    let records: String = (1000..5000).map(member).chain((40_000..43_000).map(shared)).chain((50_000..50_600).map(own)).collect();
    let read = edited(&[(FEATURE, "#222=COMPOSITE_SHAPE_ASPECT('','',#17,.T.);"), (USAGE, &records)]);
    let named = |name: &str| tolerance_names(&read).iter().filter(|n| **n == name).count();
    assert_eq!(named("shared"), 3000);
    let (own, listed) = (named("own"), read.not_read.iter().filter(|l| l.starts_with("tolerance `own` (#")).count());
    assert!(own > 0 && listed > 0 && own + listed == 600, "{own} read, {listed} listed");
}

/// #36561: a size on a pattern keeps each feature with all its faces (a bore of two halves is
/// one), and a size with a datum on several faces lists that datum.
#[test]
fn a_size_on_a_group_keeps_its_features_apart() {
    let value = "#320=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#321,#322);\n#322=SHAPE_DIMENSION_REPRESENTATION('',(#323),#211);\n#323=(LENGTH_MEASURE_WITH_UNIT()MEASURE_REPRESENTATION_ITEM()MEASURE_WITH_UNIT(LENGTH_MEASURE(6.),#5)REPRESENTATION_ITEM('nominal value'));";
    let size = "#321=DIMENSIONAL_SIZE(#222,'diameter');";
    let on = |kind: &str, items: &[&str], more: &str| {
        let (feature, members) = group(kind, items);
        edited(&[(FEATURE, &feature), (USAGE, &format!("{members}\n{value}\n{size}\n{more}"))])
    };
    let faces = |read: &ReadPmi| match &read.pmi.dimensions[0].measured {
        PmiMeasured::PatternSize { features, .. } => features.iter().map(Vec::len).collect::<Vec<_>>(),
        PmiMeasured::Size { items, .. } => vec![items.len()],
        other => panic!("a size: {other:?}"),
    };
    let halves = ["SET_REPRESENTATION_ITEM((#208,#201))", "SET_REPRESENTATION_ITEM((#165,#187))"];
    assert_eq!(faces(&on("COMPOSITE_GROUP_SHAPE_ASPECT", &halves, "")), [2, 2]);
    assert_eq!(faces(&on("COMPOSITE_GROUP_SHAPE_ASPECT", &halves, "#330=SHAPE_ASPECT_RELATIONSHIP('','',#222,#300);")), [2, 2], "the first twice");
    assert_eq!(faces(&on("COMPOSITE_SHAPE_ASPECT", &["#208", "#201"], "")), [2]);
    let distance = on("COMPOSITE_GROUP_SHAPE_ASPECT", &halves, "#331=DIMENSIONAL_LOCATION('linear distance','',#222,#226);");
    assert!(
        distance.not_read.iter().any(|l| l == "dimension #331: a location of several features at once is not read yet"),
        "{:?}",
        distance.not_read
    );

    let records = format!(
        "{}\n#330=ITEM_IDENTIFIED_REPRESENTATION_USAGE('','',#321,#211,SET_REPRESENTATION_ITEM((#98,#187)));\n#331=DATUM('','',#17,.F.,'C');\n#332=SHAPE_ASPECT_RELATIONSHIP('','',#321,#331);\n#321=DIMENSIONAL_SIZE_WITH_DATUM_FEATURE('','',#17,.T.,#321,'diameter');\n{END}",
        value
    );
    let sized = edited(&[(END, &records)]);
    assert_eq!((faces(&sized), &sized.pmi.dimensions[0].datum), (vec![2], &None));
    assert_eq!(sized.not_read, ["datum C: it is on 2 faces, and SolidCraft can't keep more than one yet"]);
}

/// A table's own list, not the order of its definitions or their numbers, orders its rows.
#[test]
fn step_table_sources_follow_reordered_and_missing_rows_without_rebinding() {
    let source = "#21=DESCRIPTIVE_REPRESENTATION_ITEM('','Deburr');
#22=DESCRIPTIVE_REPRESENTATION_ITEM('','Inspect');
#31=ROW_REPRESENTATION_ITEM('',(#21));
#32=(COMPOUND_REPRESENTATION_ITEM((#22))REPRESENTATION_ITEM('')ROW_REPRESENTATION_ITEM());
#33=TBRPIT('Instructions',LIST_REPRESENTATION_ITEM((#31,#32)));
#34=REPRESENTATION_ITEM_RELATIONSHIP('use','',#32,#21);";
    let read = |s: &str| step_read_pmi(&format!("ISO-10303-21;DATA;{s}ENDSEC;END-ISO-10303-21;"), &[]).unwrap().table_sources;
    let original = read(source);
    let backwards = source.lines().rev().collect::<Vec<_>>().join("\n");
    assert_eq!(original, read(&backwards));
    let moved = read(&source.replace("#31,#32", "#32,#31"));
    let table = moved.iter().find(|r| r.id == 33).unwrap();
    assert_eq!(table.links.iter().map(|l| l.target).collect::<Vec<_>>(), [Some(32), Some(31)]);
    assert_eq!(moved.iter().find(|r| r.id == 32).unwrap().referenced_by, [33, 34]);
    let missing = read(&source.replace("#32=(", "#35=("));
    let slot = &missing.iter().find(|r| r.id == 33).unwrap().links[1];
    assert_eq!((slot.target, slot.problem), (Some(32), Some("missing_record")));
    assert!(!missing.iter().any(|r| r.id == 35));
    assert_eq!(missing.iter().find(|r| r.id == 34).unwrap().links[0].problem, Some("missing_record"));
    assert!(read("#310=ANNOTATION_OCCURRENCE('10 mm +/-0.1',(),$);").is_empty());
    assert!(edited(&[]).table_sources.is_empty());
}

#[test]
fn step_table_sources_report_bad_links_and_units_and_limit_shared_lists() {
    let read = |data: &str| step_read_pmi(&format!("ISO-10303-21;DATA;{data}ENDSEC;END-ISO-10303-21;"), &[]).unwrap();
    let result = read(
        "
#1=TABLE_REPRESENTATION_ITEM('A',LIST_REPRESENTATION_ITEM((#1,#2,#3,#4,$,#5)));
#2=ROW_VALUE('',());
#3=ROW_REPRESENTATION_ITEM('',(#7));
#3=ROW_REPRESENTATION_ITEM('',(#8));
#5=ROW_REPRESENTATION_ITEM('',(#6,#7,#8,#9,#15,#16,#18));
#6=MEASURE_REPRESENTATION_ITEM('upper limit',LENGTH_MEASURE(1.),#10);
#7=MEASURE_REPRESENTATION_ITEM('lower limit',LENGTH_MEASURE(1.E400),#11);
#8=MEASURE_REPRESENTATION_ITEM('lower limit',LENGTH_MEASURE(2.),#12);
#9=MEASURE_REPRESENTATION_ITEM('lower limit',LENGTH_MEASURE(0.01),#11);
#10=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#11=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.));
#13=(CONVERSION_BASED_UNIT('inch',#14)LENGTH_UNIT()NAMED_UNIT(*));
#14=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0254),#11);
#15=MEASURE_REPRESENTATION_ITEM('lower limit',LENGTH_MEASURE(1.),#13);
#16=MEASURE_REPRESENTATION_ITEM('upper limit',LENGTH_MEASURE(2.),#17);
#17=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.)SI_UNIT($,.METRE.));
#18=MEASURE_REPRESENTATION_ITEM('upper limit',LENGTH_MEASURE(3.),#19);
#19=(CONVERSION_BASED_UNIT('inch',#5)LENGTH_UNIT()NAMED_UNIT(*));",
    );
    let at = |id| result.table_sources.iter().find(|r| r.id == id).unwrap();
    assert!(at(1).referenced_by.is_empty());
    assert_eq!(
        at(1).links.iter().map(|l| l.problem).collect::<Vec<_>>(),
        [Some("self_reference"), Some("unexpected_kind"), Some("duplicate_id"), Some("missing_record"), Some("missing_reference"), None,]
    );
    assert_eq!(at(6).problem, Some("unsupported_unit"));
    assert_eq!(at(7).problem, Some("invalid_measure"));
    assert_eq!(at(8).links[0].problem, Some("missing_record"));
    for id in 6..=8 {
        assert!(at(id).measure.is_none());
    }
    let m = at(9).measure.as_ref().unwrap();
    assert_eq!((m.value, m.unit.as_str()), (0.01, "METRE"));
    let inch = at(15).measure.as_ref().unwrap();
    assert_eq!((inch.value, inch.unit.as_str(), inch.unit_id), (1., "inch", 13));
    assert_eq!(at(15).links[1].target, Some(14));
    assert_eq!(at(16).problem, Some("ambiguous_unit"));
    assert_eq!(at(18).problem, Some("invalid_conversion"));
    assert!(at(16).measure.is_none() && at(18).measure.is_none());
    let many = "#2,  ".repeat(16_384);
    let limited = read(&format!("#1=TABLE_REPRESENTATION_ITEM('A',LIST_REPRESENTATION_ITEM(({many}#2)));#2=ROW_REPRESENTATION_ITEM('',(#3));"));
    assert!(limited.table_sources.is_empty());
    assert!(limited.not_read.iter().any(|s| s.contains("table sources exceed")));
}

#[test]
fn step_table_sources_keep_set_members_and_ordered_uses_distinct() {
    let source = "ISO-10303-21;DATA;
#1=TABLE_REPRESENTATION_ITEM('Notes',SET_REPRESENTATION_ITEM((#2,#3)));
#2=ROW_REPRESENTATION_ITEM('',(#4));
#3=ROW_REPRESENTATION_ITEM('',(#5));
#4=DESCRIPTIVE_REPRESENTATION_ITEM('','Inspect');
#5=DESCRIPTIVE_REPRESENTATION_ITEM('','Deburr');
#6=ITEM_IDENTIFIED_REPRESENTATION_USAGE('front','',#7,#8,LIST_REPRESENTATION_ITEM((#3,#2)));
#7=PROPERTY_DEFINITION('notes','',#9);
#8=REPRESENTATION('front',(#2,#3),#10);
#11=TABLE_REPRESENTATION_ITEM('Repeated',SET_REPRESENTATION_ITEM((#2,#2)));
#12=(COMPOUND_REPRESENTATION_ITEM((#2))REPRESENTATION_ITEM('')ROW_REPRESENTATION_ITEM()TABLE_REPRESENTATION_ITEM());
#13=TABLE_REPRESENTATION_ITEM('Cycle',LIST_REPRESENTATION_ITEM((#14)));
#14=ROW_REPRESENTATION_ITEM('',(#13));
ENDSEC;END-ISO-10303-21;";
    let read = step_read_pmi(source, &[]).unwrap();
    let at = |id| read.table_sources.iter().find(|r| r.id == id).unwrap();
    assert_eq!(at(1).ordered, Some(false));
    assert_eq!(at(6).ordered, Some(true));
    assert_eq!(at(6).links.iter().filter(|l| l.role == "identified_item").map(|l| l.target).collect::<Vec<_>>(), [Some(3), Some(2)]);
    assert_eq!(at(2).referenced_by, [1, 6, 11]);
    assert_eq!(at(11).problem, Some("repeated_set_member"));
    assert_eq!(at(12).problem, Some("ambiguous_kind"));
    assert!(at(12).links.is_empty());
    assert_eq!(at(13).referenced_by, [14]);
    assert_eq!(at(14).referenced_by, [13]);
}

#[test]
fn step_table_sources_follow_relationships_to_the_containing_representation() {
    let data = "#1=REPRESENTATION_RELATIONSHIP('before','',#2,#10);
#2=REPRESENTATION('other',(#13),#20);
#10=REPRESENTATION('instructions',(#11),#20);
#11=TABLE_REPRESENTATION_ITEM('',LIST_REPRESENTATION_ITEM((#12)));
#12=ROW_REPRESENTATION_ITEM('',(#13));
#13=DESCRIPTIVE_REPRESENTATION_ITEM('','Inspect');
#20=REPRESENTATION_CONTEXT('','');
#21=REPRESENTATION_RELATIONSHIP('after','',#10,#2);";
    let read = |s: &str| step_read_pmi(&format!("ISO-10303-21;DATA;{s}ENDSEC;END-ISO-10303-21;"), &[]).unwrap().table_sources;
    let records = read(data);
    assert_eq!(records, read(&data.lines().rev().collect::<Vec<_>>().join("\n")));
    let at = |id| records.iter().find(|r| r.id == id).unwrap();
    assert_eq!(at(10).referenced_by, [1, 21]);
    for (id, role) in [(1, "related"), (21, "relating")] {
        let link = at(id).links.iter().find(|l| l.role == role).unwrap();
        assert_eq!((link.target, link.problem), (Some(10), None));
    }
    assert!(!records.iter().any(|r| r.id == 2));
}

#[test]
fn step_table_sources_check_dimension_subtypes_on_both_links() {
    let check = |dimension: &str, problem: Option<&str>| {
        let source = format!(
            "ISO-10303-21;DATA;
#1=DEFAULT_TOLERANCE_TABLE('',(#2),#20);
#2=DEFAULT_TOLERANCE_TABLE_CELL('A',SET_REPRESENTATION_ITEM((#8)));
#3=PLUS_MINUS_TOLERANCE(#4,#5);
#4=LIMITS_AND_FITS('H','7','','');
#5={dimension};
#6=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#5,#7);
#7=SHAPE_DIMENSION_REPRESENTATION('',(#8),#20);
#8=DESCRIPTIVE_REPRESENTATION_ITEM('','A');
#20=REPRESENTATION_CONTEXT('','');
ENDSEC;END-ISO-10303-21;"
        );
        let records = step_read_pmi(&source, &[]).unwrap().table_sources;
        for id in [3, 6] {
            let record = records.iter().find(|r| r.id == id).unwrap();
            let link = record.links.iter().find(|l| l.role == "dimension").unwrap();
            assert_eq!((link.target, link.problem), (Some(5), problem), "{dimension}");
        }
        assert!(!records.iter().any(|r| r.id == 5));
    };
    for dimension in [
        "ANGULAR_SIZE(#11,'angle',.SMALL.)",
        "DIRECTED_DIMENSIONAL_LOCATION('offset','',#11,#12)",
        "DIMENSIONAL_SIZE_WITH_PATH(#11,'length',#13)",
        "DIMENSIONAL_LOCATION_WITH_PATH('distance','',#11,#12,#13)",
        "DIMENSIONAL_LOCATION_WITH_NORMAL_CONSTRAINT('distance','',#11,#12,.UNIFORM_THICKNESS_PLANE_PLANE.)",
        "(ANGULAR_SIZE(.SMALL.)DIMENSIONAL_SIZE(#11,'angle'))",
    ] {
        check(dimension, None);
    }
    check("DESCRIPTIVE_REPRESENTATION_ITEM('','ANGULAR_SIZE')", Some("unexpected_kind"));
}

#[test]
fn step_table_sources_validate_every_unit_in_a_conversion() {
    let read = |factor: &str, base: &str| {
        let source = format!(
            "ISO-10303-21;DATA;
#1=TABLE_REPRESENTATION_ITEM('',LIST_REPRESENTATION_ITEM((#2)));
#2=ROW_REPRESENTATION_ITEM('',(#3));
#3=MEASURE_REPRESENTATION_ITEM('upper limit',LENGTH_MEASURE(2.),#4);
#4=(CONVERSION_BASED_UNIT('foot',#5)LENGTH_UNIT()NAMED_UNIT(*));
#5=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(12.),#6);
#6=(CONVERSION_BASED_UNIT('inch',#7)LENGTH_UNIT()NAMED_UNIT(*));
#7={factor};
#8={base};
ENDSEC;END-ISO-10303-21;"
        );
        step_read_pmi(&source, &[]).unwrap().table_sources.into_iter().find(|r| r.id == 3).unwrap()
    };
    let metre = "(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.))";
    let simple = "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0254),#8)";
    let complex = "(LENGTH_MEASURE_WITH_UNIT()MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0254),#8))";
    let record = read(complex, metre);
    assert_eq!(record, read(simple, metre));
    assert_eq!(record.problem, None);
    let m = record.measure.unwrap();
    assert_eq!((m.value, m.unit.as_str(), m.unit_id), (2., "foot", 4));
    for (factor, base) in [
        (complex, "DESCRIPTIVE_REPRESENTATION_ITEM('','metre')"),
        (simple, "(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))"),
        (simple, "(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.RADIAN.))"),
        (simple, "(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.UNKNOWN.,.METRE.))"),
        ("MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(1.),#8)", metre),
        ("PLANE_ANGLE_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.),#8)", metre),
        ("MEASURE_WITH_UNIT(LENGTH_MEASURE(0.),#8)", metre),
        ("MEASURE_WITH_UNIT(LENGTH_MEASURE(1.),#4)", metre),
    ] {
        let bad = read(factor, base);
        assert_eq!(bad.problem, Some("invalid_conversion"), "{factor} over {base}");
        assert!(bad.measure.is_none());
        assert_eq!(bad.links[1].target, Some(5));
    }
}

#[test]
fn step_table_sources_discard_the_whole_list_on_record_or_text_overflow() {
    let records = (1..=4097).map(|id| format!("#{id}=TABLE_REPRESENTATION_ITEM('',());")).collect::<Vec<_>>().join("\n");
    let long = format!("#1=STRUCTURED_TEXT_REPRESENTATION('',(#2),#3);#2=DESCRIPTIVE_REPRESENTATION_ITEM('','{}');", "x".repeat((1 << 20) + 1));
    for data in [records, long] {
        let read = step_read_pmi(&format!("ISO-10303-21;DATA;{data}ENDSEC;END-ISO-10303-21;"), &[]).unwrap();
        assert!(read.table_sources.is_empty());
        assert!(read.not_read.iter().any(|s| s.contains("table sources exceed")));
    }
}
