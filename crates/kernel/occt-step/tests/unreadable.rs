//! What cannot be read in a file is an error, or it does not matter. The bodies are known: a block and a drum, written by
//! this crate, in which one record after the other is made unreadable. Whatever is read then has the volume it had.

use occt_step::destep::Parameters;
use occt_step::entities::step_repr::RepresentationContext;
use occt_step::for_datum::{import_step, write_step, StepTree};
use occt_step::step_construct::UnitContext;
use occt_step::step_control::WorkSession;
use occt_step::step_data::{StepFactors, StepModel, StepWriter};
use occt_step::step_file::step_file_read;
use occt_step::Result;
use occt_topo::{Builder, Explorer, Shape, ShapeEnum};

fn as_it_is(s: &Shape, _: &WorkSession) -> Result<Shape> {
    Ok(s.clone())
}

/// A block and a drum beside it.
fn text() -> String {
    let block: Shape = occt_prim::api::MakeBox::new(10., 20., 5.).solid().unwrap().into();
    let mut at = occt_gp::Trsf::default();
    at.set_translation(&occt_gp::Vec3::new(40., 0., 0.));
    let drum = occt_prim::api::MakeOneAxis::cylinder(6., 7.).solid().unwrap().into_shape();
    let both: Shape = Builder.make_compound().into();
    Builder.add(&both, &block).unwrap();
    Builder.add(&both, &drum.moved(&occt_topo::Location::new(&at))).unwrap();
    String::from_utf8(write_step(&both, "main.stp").unwrap()).unwrap()
}

fn volume(s: &Shape) -> f64 {
    occt_gprop::volume_properties(s, false, false).unwrap().mass()
}

/// Reads a text in both ways. `None`: an error.
fn read(text: &str) -> [Option<f64>; 2] {
    let whole = import_step("main.stp", text.into(), &mut as_it_is).ok().map(|s| volume(&s));
    let tree = StepTree::new("main.stp", text.into(), None).and_then(|t| t.bodies(&mut as_it_is));
    [whole, tree.ok().map(|all| all.iter().map(|(s, _)| volume(s)).sum())]
}

const VOLUME: f64 = 1000. + std::f64::consts::PI * 36. * 7.;

fn check_volume(text: &str, expected: f64) {
    for v in read(text) {
        assert!(v.is_some_and(|v| (v - expected).abs() < 1e-6 * expected), "expected {expected}, got {v:?}");
    }
}

fn rewritten(text: &str) -> String {
    let mut model = StepModel::new(Parameters::from_static());
    step_file_read(text.into(), &mut model).unwrap();
    let mut writer = StepWriter::new(&model);
    writer.send_model().unwrap();
    String::from_utf8(writer.finish().0).unwrap()
}

fn degrees() -> String {
    let text = text();
    let radian = "( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )";
    assert!(text.contains(radian));
    let degrees = text.replace(radian, "(CONVERSION_BASED_UNIT('DEGREE',#9002)NAMED_UNIT(*)PLANE_ANGLE_UNIT())");
    degrees.replacen(
        "DATA;",
        &format!(
            "DATA;\n#9001 = {radian};\n\
             #9002 = PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(1.745329251994E-2),#9001);"
        ),
        1,
    )
}

#[test]
fn converted_degrees_can_have_derived_dimensions() {
    let degrees = degrees();
    check_volume(&degrees, VOLUME);
    check_volume(&rewritten(&degrees), VOLUME);
    let explicit = degrees.replace("#9002)NAMED_UNIT(*)", "#9002)NAMED_UNIT(#9003)")
        .replacen("DATA;", "DATA;\n#9003 = DIMENSIONAL_EXPONENTS(0.,0.,0.,0.,0.,0.,0.);", 1);
    check_volume(&explicit, VOLUME);
    assert!(rewritten(&explicit).contains("NAMED_UNIT(#"));
    assert_eq!(read(&degrees.replace("'DEGREE',#9002", "'DEGREE',$")), [None, None]);
    assert_eq!(read(&degrees.replace("'DEGREE',#9002", "'DEGREE',#9001")), [None, None]);
    assert_eq!(read(&degrees.replace("1.745329251994E-2", "0.")), [None, None]);
    assert_eq!(read(&degrees.replace(".RADIAN.", ".BAD.")), [None, None]);
    assert_eq!(read(&degrees.replace("#9002)NAMED_UNIT(*)", "#9002)NAMED_UNIT($)")), [None, None]);
    assert_eq!(read(&degrees.replace("#9002)NAMED_UNIT(*)", "#9002)NAMED_UNIT(#9001)")), [None, None]);
}

#[test]
fn the_solid_angle_can_precede_the_si_unit() {
    let text = text();
    let unit = "( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() )";
    assert!(text.contains(unit));
    let reordered = text.replace(unit, "(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.))");
    check_volume(&reordered, VOLUME);
    assert_eq!(read(&reordered.replace("$,.STERADIAN.", ".STERADIAN.")), [None, None]);
    assert_eq!(read(&reordered.replace(".STERADIAN.", ".BAD.")), [None, None]);
}

fn inches() -> String {
    let mm = "( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )";
    let inches = text().replace(mm, "(CONVERSION_BASED_UNIT('INCH',#9002)LENGTH_UNIT()NAMED_UNIT(#9003))");
    inches.replacen(
        "DATA;",
        &format!(
            "DATA;\n#9001 = {mm};\n\
             #9002 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#9001);\n\
             #9003 = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);"
        ),
        1,
    )
}

#[test]
fn a_bad_length_unit_must_not_change_the_scale() {
    let text = text();
    let inches = inches();
    check_volume(&inches, VOLUME * 25.4_f64.powi(3));
    assert_eq!(read(&inches.replace("'INCH',#9002", "'INCH',#9001")), [None, None]);
    assert_eq!(read(&inches.replace(".MILLI.", ".BAD.")), [None, None]);
    assert_eq!(read(&text.replace(".MILLI.,.METRE.", ".METRE.")), [None, None]);
    assert_eq!(read(&text.replace(".MILLI.", ".BAD.")), [None, None]);
}

#[test]
fn a_conversion_agrees_with_its_measure_and_unit() {
    let radian = "(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))";
    let inch = inches().replacen("DATA;", &format!("DATA;\n#9004 = {radian};"), 1);
    let replace = |measure| inch.replace("LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#9001)", measure);
    let mm = "( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )";
    check_volume(&inch.replace(mm, "SI_UNIT(*,.MILLI.,.METRE.)"), VOLUME * 25.4_f64.powi(3));
    let angle = "(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT(.MILLI.,.METRE.))";
    assert_eq!(read(&inch.replace(mm, angle)), [None, None]);
    assert_eq!(read(&inch.replace(".METRE.", ".RADIAN.")), [None, None]);
    for wrong in [
        "PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(1.),#9004)",
        "PLANE_ANGLE_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#9001)",
        "LENGTH_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(25.4),#9001)",
        "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#9004)",
    ] {
        assert_eq!(read(&replace(wrong)), [None, None], "{wrong}");
    }
    for right in [
        "LENGTH_MEASURE_WITH_UNIT(25.4,#9001)",
        "MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(25.4),#9001)",
    ] {
        check_volume(&replace(right), VOLUME * 25.4_f64.powi(3));
    }
}

#[test]
fn two_lengths_in_one_context_are_an_error_in_either_order() {
    let inch = inches();
    let (head, context) = inch.split_once("GLOBAL_UNIT_ASSIGNED_CONTEXT").unwrap();
    let (start, list) = context.split_once('#').unwrap();
    let (length, tail) = list.split_once(',').unwrap();
    for pair in [format!("#9001,#{length}"), format!("#{length},#9001")] {
        let both = format!("{head}GLOBAL_UNIT_ASSIGNED_CONTEXT{start}{pair},{tail}");
        assert_ne!(both, inch);
        assert_eq!(read(&both), [None, None]);
        assert_eq!(read(&both.replace("LENGTH_MEASURE(25.4)", "LENGTH_MEASURE(0.)")), [None, None]);
    }
}

#[test]
fn a_foot_is_twelve_inches() {
    let foot = inches().replace("'INCH',#9002", "'FOOT',#9004").replacen(
        "DATA;",
        "DATA;\n#9004 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(12.),#9005);\n\
         #9005 = (CONVERSION_BASED_UNIT('INCH',#9002)LENGTH_UNIT()NAMED_UNIT(#9003));",
        1,
    );
    check_volume(&foot, VOLUME * 304.8_f64.powi(3));
    check_volume(&rewritten(&foot), VOLUME * 304.8_f64.powi(3));
    let cycle = foot.replace("25.4),#9001", "25.4),#9005");
    assert_eq!(read(&cycle), [None, None]);
    let negative = foot.replace("25.4)", "-25.4)").replace("12.),#9005", "-12.),#9005");
    assert_eq!(read(&negative), [None, None]);
}

#[test]
fn a_degree_can_be_measured_in_arcminutes() {
    let radian = "( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )";
    let degrees = text().replace(radian, "(CONVERSION_BASED_UNIT('DEGREE',#9002)NAMED_UNIT(#9003)PLANE_ANGLE_UNIT())");
    let degrees = degrees.replacen(
        "DATA;",
        &format!(
            "DATA;\n#9001 = {radian};\n\
             #9002 = PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(60.),#9004);\n\
             #9003 = DIMENSIONAL_EXPONENTS(0.,0.,0.,0.,0.,0.,0.);\n\
             #9004 = (CONVERSION_BASED_UNIT('ARCMINUTE',#9005)NAMED_UNIT(#9003)PLANE_ANGLE_UNIT());\n\
             #9005 = PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(2.908882086657216E-4),#9001);"
        ),
        1,
    );
    check_volume(&degrees, VOLUME);
    for (count, expected) in [("60.", 180.), ("30.", 360.)] {
        let mut model = StepModel::new(Parameters::from_static());
        let file = degrees.replace("60.),#9004", &format!("{count}),#9004"));
        step_file_read(file.into(), &mut model).unwrap();
        let mut unit = UnitContext::default();
        let units = model.entities_of::<RepresentationContext>()
            .find_map(|r| UnitContext::units(&model, Some(r))).unwrap();
        assert_eq!(unit.compute_factors(&model, Some(units), &StepFactors::default()).unwrap(), 0);
        assert!(unit.plane_angle_done);
        assert!((unit.plane_angle_factor - std::f64::consts::PI / expected).abs() < 1e-14);
    }
    let wrong = degrees.replace("PLANE_ANGLE_MEASURE(60.)", "LENGTH_MEASURE(60.)");
    assert_eq!(read(&wrong), [None, None]);
    assert_eq!(read(&degrees.replace(".RADIAN.", ".METRE.")), [None, None]);
}

#[test]
fn what_cannot_be_read_is_an_error_or_does_not_matter() {
    damage_one_in(11);
}

#[test]
#[ignore = "a minute in a release build"]
fn whatever_cannot_be_read_is_an_error_or_does_not_matter() {
    damage_one_in(1);
}

/// Of all ways to damage a record, one in `n`.
fn damage_one_in(n: usize) {
    let text = text();
    check_volume(&text, VOLUME);
    let (head, data) = text.split_once("DATA;").unwrap();
    let records: Vec<&str> = data.split_inclusive(";\n").collect();
    let mut kinds = std::collections::BTreeMap::new();
    let (mut errors, mut harmless, mut wrong) = (0, 0, Vec::new());
    for (i, record) in records.iter().enumerate().filter(|(_, r)| r.trim_start().starts_with('#')) {
        let (number, rest) = record.split_once('=').unwrap();
        let first_of = |found: Option<usize>, with: &str| {
            let at = found?;
            let end = at + rest[at..].find([',', ')'])?;
            Some(format!("{number}={}{with}{}", &rest[..at], &rest[end..]))
        };
        let number_at = rest.find(|c: char| c.is_ascii_digit() && !rest.contains('#'));
        let reference = rest.find('#');
        let broken = [
            Some(String::new()),
            first_of(number_at, "INF"),
            first_of(number_at, "$"),
            first_of(number_at, "'a'"),
            first_of(reference, "#999999"),
            first_of(reference, "$"),
            Some(format!("{number}= NOBODY_KNOWS_THIS('');\n")),
            Some(record.replacen('(', "((", 1)),
        ];
        for (_, new) in broken.into_iter().flatten().enumerate().filter(|(k, _)| (i + k) % n == 0) {
            let body: String = records.iter().enumerate().map(|(k, r)| if k == i { &new } else { *r }).collect();
            for (way, v) in read(&format!("{head}DATA;{body}")).into_iter().enumerate() {
                match v {
                    None => errors += 1,
                    Some(v) if (v - VOLUME).abs() < 1e-6 * VOLUME => {
                        harmless += 1;
                        *kinds.entry(rest.split('(').next().unwrap().trim()).or_insert(0) += 1;
                    }
                    Some(v) => wrong.push(format!("{way} {v:.2}: {}  ->  {}", record.trim(), new.trim())),
                }
            }
        }
    }
    println!("without a consequence: {kinds:?}");
    println!("{errors} errors, {harmless} without a consequence, {} wrong", wrong.len());
    assert!(errors > 3000 / n && harmless > 50 / n);
    assert!(wrong.is_empty(), "{} are read wrong:\n{}", wrong.len(), wrong.join("\n"));
}

#[test]
fn a_complex_measure_keeps_the_reference_to_its_unit() {
    let inch = inches().replace(
        "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#9001)",
        "(LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() \
         MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#9001) REPRESENTATION_ITEM(''))",
    );
    let degree = degrees().replace(
        "PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(1.745329251994E-2),#9001)",
        "(MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(1.745329251994E-2),#9001) \
         PLANE_ANGLE_MEASURE_WITH_UNIT() REPRESENTATION_ITEM(''))",
    );
    for (file, expected, from, to) in [
        (inch, VOLUME * 25.4_f64.powi(3), ".MILLI.", ".BOGUS."),
        (degree, VOLUME, "$,.RADIAN.", ".BOGUS.,.RADIAN."),
    ] {
        let qualified = file.replace(" REPRESENTATION_ITEM(''))", " QUALIFIED_REPRESENTATION_ITEM((#9006)) REPRESENTATION_ITEM(''))")
            .replacen("DATA;", "DATA;\n#9006 = PRECISION_QUALIFIER(3);", 1);
        for complex in [file, qualified] {
            check_volume(&complex, expected);
            let damaged = complex.replace(from, to);
            let Err(e) = import_step("main.stp", damaged.clone().into(), &mut as_it_is) else {
                panic!("missed the damaged unit behind the measure")
            };
            assert!(e.to_string().contains("#9001"), "{e}");
            assert_eq!(read(&damaged), [None, None]);
        }
    }
}

#[test]
fn an_uncertainty_measure_can_define_an_inch() {
    let inch = inches().replace(
        "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#9001)",
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#9001,'distance_accuracy_value','')",
    );
    check_volume(&inch, VOLUME * 25.4_f64.powi(3));
    assert_eq!(read(&inch.replace("LENGTH_MEASURE(25.4)", "PLANE_ANGLE_MEASURE(25.4)")), [None, None]);
}

#[test]
fn the_si_name_agrees_with_the_kind_of_the_context_unit() {
    let original = text();
    for (from, to) in [
        (".MILLI.,.METRE.", "$,.RADIAN."),
        ("$,.RADIAN.", "$,.METRE."),
    ] {
        let wrong = original.replace(from, to);
        assert_ne!(wrong, original);
        assert_eq!(read(&wrong), [None, None], "{from} as {to}");
    }
}

#[test]
fn a_solid_angle_of_another_kind_does_not_matter() {
    let original = text();
    let wrong = original.replace("$,.STERADIAN.", "$,.RADIAN.");
    assert_ne!(wrong, original);
    check_volume(&wrong, VOLUME);
}

/// An assembly of blocks by their names and sizes.
fn machine(parts: &[(&str, [f64; 3])]) -> String {
    let assembly: Shape = Builder.make_compound().into();
    let (mut names, mut below) = (vec!["machine".to_string()], vec![parts.len() as u32]);
    for &(name, [x, y, z]) in parts {
        Builder.add(&assembly, &occt_prim::api::MakeBox::new(x, y, z).solid().unwrap().into()).unwrap();
        names.push(name.into());
        below.push(0);
    }
    let bytes = occt_step::for_datum::write_step_named(&assembly, &below, &names, "main.stp").unwrap();
    String::from_utf8(bytes).unwrap()
}

fn plate() -> String {
    machine(&[("plate", [10., 20., 5.])])
}

fn with_placement(plate: &str) -> String {
    plate.replacen(
        "DATA;",
        "DATA;\n\
         #9001 = (LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.BOGUS.,.METRE.));\n\
         #9002 = (GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#9001))\n\
         REPRESENTATION_CONTEXT('',''));\n\
         #9003 = CARTESIAN_POINT('',(0.,0.,0.));\n\
         #9004 = AXIS2_PLACEMENT_3D('',#9003,$,$);\n\
         #9005 = SHAPE_REPRESENTATION('',(#9004),#9002);",
        1,
    )
}

/// The id, arguments and context of the plate's B-rep.
fn brep(text: &str) -> (&str, &str, &str) {
    let (before, shape) = text.split_once(" = ADVANCED_BREP_SHAPE_REPRESENTATION").unwrap();
    let rep = before.split_whitespace().next_back().unwrap();
    let (record, _) = shape.split_once(';').unwrap();
    let (_, context) = record.rsplit_once(',').unwrap();
    (rep, record, context.trim_end_matches(')'))
}

#[test]
fn a_product_does_not_use_the_unit_of_an_unrelated_placement() {
    let plate = plate();
    let text = with_placement(&plate);
    let find = |text: &str| StepTree::new("main.stp", text.into(), None).unwrap().find("plate");
    assert!((volume(&find(&plate).unwrap().unwrap()) - 1000.).abs() < 1e-6);
    assert!((volume(&find(&text).unwrap().unwrap()) - 1000.).abs() < 1e-6);
    check_volume(&text, 1000.);

    let (rep, record, context) = brep(&text);
    let rejects = |text: &str| {
        let Err(e) = find(text) else { panic!("missed the unit of the plate") };
        assert!(e.to_string().contains("#9001"), "{e}");
        assert_eq!(read(text), [None, None]);
    };
    rejects(&text.replacen(record, &record.replace(context, "#9002"), 1));
    for link in [
        format!("SHAPE_REPRESENTATION_RELATIONSHIP('','',{rep},#9005)"),
        format!("SHAPE_REPRESENTATION_RELATIONSHIP('','',#9005,{rep})"),
        format!("MECHANICAL_DESIGN_AND_DRAUGHTING_RELATIONSHIP('','',{rep},#9005)"),
        format!("MECHANICAL_DESIGN_AND_DRAUGHTING_RELATIONSHIP('','',#9005,{rep})"),
    ] {
        rejects(&text.replacen("DATA;", &format!("DATA;\n#9006 = {link};"), 1));
    }
}

#[test]
fn a_drawing_has_its_own_units() {
    let drawing = with_placement(&plate()).replace("SHAPE_REPRESENTATION('',(#9004)", "DRAUGHTING_MODEL('',(#9003)");
    let (rep, _, _) = brep(&drawing);
    for kind in ["MECHANICAL_DESIGN_AND_DRAUGHTING_RELATIONSHIP", "SHAPE_REPRESENTATION_RELATIONSHIP"] {
        for pair in [format!("{rep},#9005"), format!("#9005,{rep}")] {
            let file = drawing.replacen("DATA;", &format!("DATA;\n#9006 = {kind}('','',{pair});"), 1);
            check_volume(&file, 1000.);
            check_volume(&file.replace(".BOGUS.", ".MILLI."), 1000.);
        }
    }
}

fn without_shape_definition(file: &str) -> String {
    let (rep, _, _) = brep(file);
    let definition = file.split_inclusive(';').find(|s| {
        s.contains(" = SHAPE_DEFINITION_REPRESENTATION(") && s.ends_with(&format!(",{rep});"))
    }).unwrap();
    file.replace(definition, "")
}

/// The first part of a machine has no shape of its own: its occurrence gets the B-rep from a later relationship, `x` beside
/// the origin.
fn behind_a_later_relationship(machine: &str, x: f64) -> String {
    let file = with_placement(machine);
    let (rep, _, context) = brep(&file);
    let placement = without_shape_definition(&file)
        .replace(&format!("REPRESENTATION_RELATIONSHIP('','',{rep},"), "REPRESENTATION_RELATIONSHIP('','',#9005,")
        .replace("(#9004),#9002", &format!("(#9004),{context}"));
    let (before, after) = placement.rsplit_once("ENDSEC;").unwrap();
    format!(
        "{before}#9006 = (REPRESENTATION_RELATIONSHIP('','',{rep},#9005) \
         REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#9007) SHAPE_REPRESENTATION_RELATIONSHIP());\n\
         #9007 = ITEM_DEFINED_TRANSFORMATION('','',#9004,#9009);\n\
         #9008 = CARTESIAN_POINT('',({x:?},0.,0.));\n#9009 = AXIS2_PLACEMENT_3D('',#9008,$,$);\nENDSEC;{after}"
    )
}

/// Both ways to read a file name the entity that is damaged.
fn check_names(text: &str, entity: &str) {
    let whole = import_step("main.stp", text.into(), &mut as_it_is).map(|s| volume(&s));
    let tree = StepTree::new("main.stp", text.into(), None).and_then(|t| t.bodies(&mut as_it_is)).map(|all| all.len() as f64);
    for read in [whole, tree] {
        let Err(e) = read else { panic!("missed the damage of {entity}") };
        assert!(e.to_string().contains(&format!("{entity} ")), "{entity}: {e}");
    }
}

#[test]
fn an_occurrence_can_get_its_body_from_a_later_relationship() {
    let file = behind_a_later_relationship(&plate(), 100.);
    check_volume(&file, 1000.);
    let shape = import_step("main.stp", file.clone().into(), &mut as_it_is).unwrap();
    let centre = occt_gprop::volume_properties(&shape, false, false).unwrap().centre_of_mass();
    assert!((centre.x() - 105.).abs() < 1e-6, "{}", centre.x());
    let (_, record, context) = brep(&file);
    check_names(&file.replacen(record, &record.replace(context, "#9002"), 1), "#9001");
}

#[test]
fn each_occurrence_has_its_own_place_without_a_shape_definition() {
    // The same plate at x = 0 and x = 40. The relationship adds 100 mm in both places.
    let plate: Shape = occt_prim::api::MakeBox::new(10., 20., 5.).solid().unwrap().into();
    let mut at = occt_gp::Trsf::default();
    at.set_translation(&occt_gp::Vec3::new(40., 0., 0.));
    let both: Shape = Builder.make_compound().into();
    Builder.add(&both, &plate).unwrap();
    Builder.add(&both, &plate.moved(&occt_topo::Location::new(&at))).unwrap();
    let names = ["machine".into(), "plate 1".into(), "plate 2".into()];
    let bytes = occt_step::for_datum::write_step_named(&both, &[2, 0, 0], &names, "main.stp").unwrap();
    let machine = String::from_utf8(bytes).unwrap();
    let direct = without_shape_definition(&machine);
    let file = behind_a_later_relationship(&machine, 100.);
    // The relationship may also come before the two that place the plate.
    let link = file.split_inclusive(';').find(|s| s.trim_start().starts_with("#9006 = ")).unwrap();
    let early = file.replace(link, "").replacen("DATA;", &format!("DATA;{link}"), 1);
    for (text, expected) in [(file, [105., 145.]), (early, [105., 145.]), (direct, [5., 45.])] {
        let whole = import_step("main.stp", text.clone().into(), &mut as_it_is).unwrap();
        let solids = Explorer::new(&whole, ShapeEnum::Solid, ShapeEnum::Shape).collect::<Vec<_>>();
        let tree = StepTree::new("main.stp", text.into(), None).unwrap();
        let bodies = tree.bodies(&mut as_it_is).unwrap();
        for parts in [solids, bodies.into_iter().map(|(s, _)| s).collect()] {
            let mut x: Vec<_> = parts.iter().map(|s| {
                occt_gprop::volume_properties(s, false, false).unwrap().centre_of_mass().x()
            }).collect();
            x.sort_by(f64::total_cmp);
            assert_eq!(x.len(), 2, "{x:?}");
            assert!((x[0] - expected[0]).abs() < 1e-6 && (x[1] - expected[1]).abs() < 1e-6, "{x:?}");
        }
    }
}

#[test]
fn damage_behind_a_later_relationship_is_an_error() {
    let file = behind_a_later_relationship(&machine(&[("plate", [10., 20., 5.]), ("bar", [3., 3., 30.])]), 100.);
    check_volume(&file, 1270.);
    let (rep, _, _) = brep(&file);
    let ends = format!("'',{rep},#9005)");
    for (from, to, entity) in [
        ("'',#9004,#9009)", "'',#9004,#999999)", "#9007"),
        ("'',#9004,#9009)", "'',#9004,$)", "#9007"),
        ("'',#9008,$,$)", "'',#999999,$,$)", "#9009"),
        (&ends, &format!("'',{rep},$)"), "#9006"),
        (&ends, "'',$,#9005)", "#9006"),
    ] {
        let damaged = file.replace(from, to);
        assert_ne!(damaged, file);
        check_names(&damaged, entity);
    }
    // The plate loses its shell. The bar can still be read.
    let (before, solid) = file.split_once(" = MANIFOLD_SOLID_BREP('',").unwrap();
    let (shell, after) = solid.split_once(')').unwrap();
    let entity = before.split_whitespace().next_back().unwrap();
    assert!(shell.starts_with('#'));
    check_names(&format!("{before} = MANIFOLD_SOLID_BREP('',#999999){after}"), entity);
}
