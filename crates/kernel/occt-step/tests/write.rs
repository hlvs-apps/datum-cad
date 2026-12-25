// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What `step_control::Writer` makes of shapes: the same text as from OCCT, and the same entities for each part of the
//! shape (`oracle/step_write.cpp`).

use occt_step::destep::*;
use occt_gp::Pnt;
use occt_step::step_construct::ValidationProps;
use occt_step::step_control::{ReturnStatus, Writer};
use occt_step::transfer::BinderResult;
use occt_testkit::golden;
use occt_topo::{top_exp, IndexedMapOfShape, Shape, ShapeEnum};
use serde_json::Value;

fn parameters(set: &Value) -> Parameters {
    let mut p = Parameters::from_static();
    for (name, v) in set.as_object().unwrap() {
        let v = v.as_f64().unwrap();
        match name.as_str() {
            "schema" => {
                p.write_schema = match v as i32 {
                    1 => StepSchema::Ap214Cd,
                    2 => StepSchema::Ap214Dis,
                    3 => StepSchema::Ap203,
                    4 => StepSchema::Ap214Is,
                    _ => StepSchema::Ap242Dis,
                }
            }
            "unit" => {
                p.write_unit = match v as i32 {
                    1 => LengthUnit::Inch,
                    2 => LengthUnit::Millimeter,
                    9 => LengthUnit::Micron,
                    _ => panic!("unit {v}"),
                }
            }
            "assembly" => p.write_assembly = [WriteAssembly::Off, WriteAssembly::On, WriteAssembly::Auto][v as usize],
            "pcurves" => p.write_surface_curve_mode = v != 0.,
            "vertex" => p.write_vertex_single = v != 0.,
            "nonmanifold" => p.write_nonmanifold = v != 0.,
            "tessellated" => p.write_tessellated = [Tessellated::Off, Tessellated::On, Tessellated::OnNoBRep][v as usize],
            "precision" => {
                let modes = [WritePrecision::Least, WritePrecision::Average, WritePrecision::Greatest, WritePrecision::Session];
                p.write_precision_mode = modes[(v + 1.) as usize];
            }
            "precision_val" => p.write_precision_val = v,
            "angle" => p.angle_unit = [AngleUnit::File, AngleUnit::Rad, AngleUnit::Deg][v as usize],
            "scaling" => p.write_scaling_trsf = v != 0.,
            "clean" => p.clean_duplicates = v != 0.,
            "validation" => {}
            _ => panic!("no setting {name}"),
        }
    }
    p
}

fn mode(v: &Value) -> StepModelType {
    use StepModelType::*;
    let modes = [
        AsIs,
        ManifoldSolidBrep,
        BrepWithVoids,
        FacetedBrep,
        FacetedBrepAndBrepWithVoids,
        ShellBasedSurfaceModel,
        GeometricCurveSet,
        Hybrid,
    ];
    modes[v.as_u64().unwrap() as usize]
}

struct Written {
    status: Vec<i64>,
    text: String,
    parts: Vec<String>,
    /// The messages, for whoever looks into a difference.
    messages: Vec<String>,
}

fn write(case: &Value) -> Written {
    let parameters = parameters(&case["set"]);
    let mut writer = Writer { time_stamp: "2026-12-25T12:00:00".into(), ..Writer::default() };
    writer.new_model(parameters.clone());
    let mut status = Vec::new();
    let mut first = None;
    for (input, m) in case["input"].as_array().unwrap().iter().zip(case["modes"].as_array().unwrap()) {
        let shape = occt_topo::brep_tools::read(input.as_str().unwrap()).unwrap().shape;
        status.push(match writer.transfer(&shape, mode(m), &parameters) {
            Ok(ReturnStatus::Void) => 0,
            Ok(ReturnStatus::Done) => 1,
            Ok(ReturnStatus::Error) => 2,
            Ok(ReturnStatus::Fail) => 3,
            Err(e) => panic!("{}: {e}", case["name"]),
        });
        first.get_or_insert(shape);
    }
    if parameters.clean_duplicates {
        writer.clean_duplicate_entities();
    }
    for _ in 0..case["set"]["validation"].as_f64().unwrap_or(0.) as usize {
        status.extend(add_validation(&mut writer, first.as_ref().unwrap()));
    }
    let text = String::from_utf8(writer.write_text().unwrap().0).unwrap();
    let mut map = IndexedMapOfShape::new();
    top_exp::map_shapes_all(&first.unwrap(), &mut map, true, true);
    let parts = map.iter().map(|s| results(&writer, s)).collect();
    let mut messages = Vec::new();
    for i in 1..=writer.ws.fp.process.nb_mapped() {
        let (shape, binder) = writer.ws.fp.process.map_item(i).unwrap();
        messages.extend(binder.check.fails.iter().map(|m| format!("fail on {:?}: {m}", shape.shape_type())));
    }
    Written { status, text, parts, messages }
}

/// Numbers for a check beside the first two parts of each kind. What was written: 1 a volume, 2 an area, 4 a centre.
fn add_validation(writer: &mut Writer, shape: &Shape) -> Vec<i64> {
    let ws = &mut writer.ws;
    ws.compute_graph();
    let mut props = ValidationProps::default();
    let mut out = Vec::new();
    for kind in [ShapeEnum::Compound, ShapeEnum::Solid, ShapeEnum::Shell, ShapeEnum::Face, ShapeEnum::Edge] {
        let mut of = IndexedMapOfShape::new();
        top_exp::map_shapes(shape, kind, &mut of);
        for (i, part) in (1..).zip(of.iter().take(2)) {
            let i = f64::from(i);
            let volume = props.add_volume(ws, part, 1.5 * i).unwrap();
            let area = props.add_area(ws, part, 2.5 * i).unwrap();
            let centre = ValidationProps::add_centroid(ws, part, &Pnt::new(i, 2., 3.), false).unwrap();
            out.push(i64::from(volume) + 2 * i64::from(area) + 4 * i64::from(centre));
        }
    }
    out
}

fn results(writer: &Writer, s: &Shape) -> String {
    let model = &writer.ws.model;
    let Some(binder) = writer.ws.fp.find(s) else { return String::new() };
    let mut all: Vec<String> = Vec::new();
    if binder.void_first {
        all.push("v".into());
    }
    all.extend(binder.results.iter().map(|r| match r {
        BinderResult::Transient(e) => format!("{}#{}", model.class_of(*e).name(), model.number(*e)),
        BinderResult::TransientList(_) => "L".into(),
        BinderResult::Shape(_) => "S".into(),
        BinderResult::Curve(_) => "C".into(),
    }));
    all.join(" ")
}

/// The first entity of each class: whoever looks for the entity of a shape takes that. The binders of OCCT are shared, so
/// that a face at the origin and the same one in its place may both get what became of another instance.
fn firsts(part: &str) -> Vec<&str> {
    let mut all: Vec<&str> = Vec::new();
    for word in part.split(' ') {
        let class = |w: &str| w.split('#').next().map(str::to_string);
        if !all.iter().any(|a| class(a) == class(word)) {
            all.push(word);
        }
    }
    all
}

/// `strict`: a shape has to have become entities of the same classes, not only no other ones.
fn compare(name: &str, strict: bool) {
    let only = std::env::var("ONLY").ok();
    let (mut nb, mut wrong, mut crashed) = (0, Vec::new(), 0);
    for case in golden(name) {
        let title = format!("{} {} {}", case["name"], case["modes"], case["set"]);
        if only.as_ref().is_some_and(|o| !title.contains(o)) {
            continue;
        }
        let rust = write(&case);
        if case["crash"] == Value::Bool(true) {
            crashed += 1;
            assert_eq!(rust.status, [1], "{title}: OCCT crashes, but this can be written");
            continue;
        }
        nb += 1;
        let occt = case["output"].as_str().unwrap();
        if title.starts_with("\"meshed facets") && case["set"]["tessellated"] == 1. {
            // OCCT has the triangles and forgets them.
            assert!(rust.text.contains("TESSELLATED_SOLID") && !occt.contains("TESSELLATED_SOLID"), "{title}");
            continue;
        }
        // OCCT forgets the schema when it takes out what is there twice, and writes the default one into the header.
        let is_cleaned = case["set"]["clean"] == 1. && case["set"]["schema"] == 5.;
        let of_file = |text: &str| text.find("DATA;").filter(|_| is_cleaned).map_or(0, |at| at);
        let (rust_text, occt) = (&rust.text[of_file(&rust.text)..], &occt[of_file(occt)..]);
        let line = rust_text.lines().zip(occt.lines()).enumerate().find(|(_, (a, b))| a != b);
        let line = line.map(|(i, (a, b))| format!("line {}:\n  Rust {a}\n  OCCT {b}", i + 1));
        let status: Vec<i64> = case["status"].as_array().unwrap().iter().map(|s| s.as_i64().unwrap()).collect();
        let parts = case["parts"].as_array().unwrap();
        let part = rust.parts.iter().zip(parts).enumerate().find(|(_, (a, b))| {
            let (a, b) = (firsts(a), firsts(b.as_str().unwrap()));
            if strict { a != b } else { a.iter().any(|a| !b.contains(a)) }
        });
        let part = part.map(|(i, (a, b))| format!("part {}:\n  Rust {a}\n  OCCT {}", i + 1, b.as_str().unwrap()));
        if rust_text != occt || rust.status != status || part.is_some() || rust.parts.len() != parts.len() {
            wrong.push(title.clone());
            println!("{title}: status {:?} {status:?}, {} and {} letters", rust.status, rust.text.len(), occt.len());
            [line, part].iter().flatten().for_each(|l| println!("  {l}"));
            rust.messages.iter().for_each(|m| println!("  {m}"));
            case["messages"].as_array().into_iter().flatten().for_each(|m| println!("  OCCT {m}"));
            if let Ok(folder) = std::env::var("KEEP") {
                let name = case["name"].as_str().unwrap().trim_end_matches(".brep");
                let keep = |what: &str, text: &str| std::fs::write(format!("{folder}/{name}.{what}"), text).unwrap();
                keep("rust.step", &rust.text);
                keep("occt.step", case["output"].as_str().unwrap());
                keep("rust.parts", &rust.parts.join("\n"));
                keep("occt.parts", &parts.iter().map(|p| p.as_str().unwrap()).collect::<Vec<_>>().join("\n"));
            }
        }
    }
    println!("{nb} files compared, {} differ, {crashed} where OCCT crashes", wrong.len());
    assert!(nb > 0 && wrong.is_empty(), "{wrong:#?}");
}

/// OCCT crashes here. A box has six faces with four corners each, whatever kernel writes it.
#[test]
fn a_box_of_polygons() {
    let case = golden("step_write").into_iter().find(|c| c["name"] == "box as 3").unwrap();
    let text = write(&case).text.replace(['\n', ' '], "");
    let count = |what: &str| text.matches(what).count();
    assert_eq!((count("=FACETED_BREP("), count("=CLOSED_SHELL("), count("=PLANE(")), (1, 1, 6));
    assert_eq!((count("=EDGE_CURVE("), count("=VERTEX_POINT(")), (0, 0));
    let loops: Vec<Vec<&str>> = text.split("=POLY_LOOP('',(").skip(1).map(|l| l[..l.find(')').unwrap()].split(',').collect()).collect();
    assert_eq!(loops.iter().map(Vec::len).collect::<Vec<_>>(), [4; 6]);
    let mut corners = std::collections::BTreeSet::new();
    for number in loops.iter().flatten() {
        let from = text.find(&format!("{number}=CARTESIAN_POINT('',(")).unwrap();
        let point = &text[from..][..text[from..].find(");").unwrap()];
        let point = point.rsplit('(').next().unwrap().trim_end_matches(')');
        let at: Vec<f64> = point.split(',').map(|x| x.parse().unwrap()).collect();
        assert!(at.iter().all(|&x| x == 1. || x == 3.), "{point}");
        corners.insert(point);
    }
    assert_eq!(corners.len(), 8);
}

#[test]
fn no_shape_gives_no_file() {
    let mut writer = Writer::default();
    let status = writer.transfer(&Shape::default(), StepModelType::AsIs, &Parameters::from_static()).unwrap();
    assert_eq!((status, writer.ws.model.nb_entities()), (ReturnStatus::Void, 0));
}

#[test]
fn same_files_as_occt() {
    compare("step_write", true);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn same_files_as_occt_all() {
    compare("step_write_own", true);
}

/// Sound and broken bodies (`oracle/heal_corpus.cpp`).
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn same_files_as_occt_of_a_corpus() {
    compare("step_write_corpus", true);
}

/// What booleans left behind.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn same_files_as_occt_of_booleans() {
    compare("step_write_booleans", true);
}

/// The answers of `oracle/step_corpus.py` for a folder of shapes, named in `STEP_WRITE_GOLDEN`.
#[test]
#[ignore = "needs STEP_WRITE_GOLDEN"]
fn files_of_a_folder() {
    if let Ok(path) = std::env::var("STEP_WRITE_GOLDEN") {
        compare(path.trim_end_matches(".json"), false);
    }
}

/// `STEPConstruct_ValidationProps`.
#[test]
fn validation_properties_as_occt() {
    compare("step_validation", true);
}
