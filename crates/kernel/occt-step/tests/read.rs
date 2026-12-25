// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the reader makes of whole files: the same roots, shapes and messages as OCCT (`oracle/step_read.cpp`).

use occt_shapediff::{compare, read_text, Options, Verdict};
use occt_step::destep::{AngleUnit, AssemblyLevel, Parameters, ProductContext, ShapeRepr, SurfaceCurveMode, Tessellated};
use occt_step::entities::step_basic::ProductDefinition;
use occt_step::entities::{step_geom as sg, step_repr as sr, step_shape as ss, step_visual as sv, Any, ClassId, EntityClass, Ref};
use occt_step::interface::Check;
use occt_step::step_data::StepModel;
use occt_step::step_control::Reader;
use occt_step::transfer::ShapeOperations;
use occt_topo::Shape;
use serde_json::Value;

/// Sets a parameter by its name and value in the oracle.
fn set(p: &mut Parameters, option: &str) {
    let (name, value) = option.split_once('=').unwrap();
    let v: f64 = value.parse().unwrap();
    let on = v != 0.;
    match name {
        "nonmanifold" => p.read_nonmanifold = on,
        "ideas" => p.read_ideas = on,
        "all_shapes" => p.read_all_shapes = on,
        "tessellated" => p.read_tessellated = [Tessellated::Off, Tessellated::On, Tessellated::OnNoBRep][v as usize],
        "product_mode" => p.read_product_mode = on,
        "assembly_level" => {
            p.read_assembly_level =
                [AssemblyLevel::All, AssemblyLevel::Assembly, AssemblyLevel::Structure, AssemblyLevel::Shape][v as usize - 1];
        }
        "shape_repr" => {
            p.read_shape_repr = [
                ShapeRepr::All,
                ShapeRepr::AdvancedBrep,
                ShapeRepr::ManifoldSurface,
                ShapeRepr::GeometricallyBoundedSurface,
                ShapeRepr::FacetedBrep,
                ShapeRepr::EdgeBasedWireframe,
                ShapeRepr::GeometricallyBoundedWireframe,
            ][v as usize - 1];
        }
        "relationship" => p.read_relationship = on,
        "shape_aspect" => p.read_shape_aspect = on,
        "constr" => p.read_constr_relation = on,
        "root_trsf" => p.read_root_transformation = on,
        "surfacecurve" => {
            p.read_surface_curve_mode = match v as i32 {
                2 => SurfaceCurveMode::Prefer2d,
                -2 => SurfaceCurveMode::Force2d,
                3 => SurfaceCurveMode::Prefer3d,
                -3 => SurfaceCurveMode::Force3d,
                _ => SurfaceCurveMode::Default,
            }
        }
        "max_forced" => p.read_max_precision_forced = on,
        "max_precision" => p.read_max_precision_val = v,
        "precision" => (p.read_precision_user, p.read_precision_val) = (true, v),
        "angle" => p.angle_unit = [AngleUnit::File, AngleUnit::Rad, AngleUnit::Deg][v as usize],
        "context" => p.read_product_context = [ProductContext::All, ProductContext::Design, ProductContext::Analysis][v as usize - 1],
        "raw" | "each" | "unit" => {}
        _ => panic!("{option}?"),
    }
}

/// Whether an entity is of the kind that `each=which` stands for.
fn belongs(model: &StepModel, entity: Ref<Any>, which: i32) -> bool {
    let of = |classes: &[ClassId]| classes.iter().any(|&c| model.is_kind(entity, c));
    match which {
        1 => of(&[ss::ShapeDefinitionRepresentation::CLASS]),
        2 => of(&[ss::ContextDependentShapeRepresentation::CLASS]),
        3 => of(&[sr::ShapeRepresentationRelationship::CLASS]),
        4 => of(&[sr::NextAssemblyUsageOccurrence::CLASS]),
        5 => of(&[
            ss::SolidModel::CLASS,
            sr::MappedItem::CLASS,
            ss::ShellBasedSurfaceModel::CLASS,
            ss::GeometricSet::CLASS,
            sv::TessellatedItem::CLASS,
        ]),
        6 => of(&[ss::FaceSurface::CLASS]),
        7 => of(&[ProductDefinition::CLASS]),
        8 => of(&[sg::BoundedCurve::CLASS, sg::BoundedSurface::CLASS]),
        _ => of(&[sr::Representation::CLASS]),
    }
}

/// The value of an option that is no parameter.
fn option(options: &str, name: &str) -> Option<f64> {
    options.split_whitespace().find_map(|o| o.strip_prefix(name)?.strip_prefix('=')?.parse().ok())
}

/// What came of a file: the units, the entities that were transferred and the messages; the shapes, and their texts as they
/// were before the next entity was transferred, which may share faces with them.
#[derive(Default)]
struct Outcome {
    log: Vec<String>,
    shapes: Vec<Shape>,
    texts: Vec<String>,
}

fn read(text: Vec<u8>, options: &str) -> Outcome {
    let mut p = Parameters::from_static();
    options.split_whitespace().for_each(|o| set(&mut p, o));
    let mut reader = Reader::default();
    let mut log = Vec::new();
    if reader.read("in", text, p).is_err() {
        return Outcome { log: vec!["not read".into()], ..Outcome::default() };
    }
    if option(options, "raw") == Some(1.) {
        reader.actor.operations = ShapeOperations::default();
    }
    if let Some(unit) = option(options, "unit") {
        reader.set_system_length_unit(unit);
    }
    let what = match option(options, "each") {
        Some(which) => {
            let model = &reader.ws.model;
            (1..=model.nb_entities()).filter_map(|i| model.value(i)).filter(|&e| belongs(model, e, which as i32)).collect()
        }
        None => {
            let roots = reader.roots_for_transfer().unwrap().to_vec();
            log.push(std::iter::once("units".into()).chain(reader.file_units().unwrap().concat()).collect::<Vec<_>>().join(" "));
            roots
        }
    };
    let (mut shapes, mut texts) = (Vec::new(), Vec::new());
    for start in what {
        let before = reader.shapes().len();
        let done = match reader.transfer_entity(Some(start)) {
            Ok(true) => "done".into(),
            Ok(false) => "none".into(),
            Err(e) => format!("raised ({e})"),
        };
        let shape = reader.shapes().get(before).cloned().unwrap_or_default();
        log.push(format!("root {} {done}{}", reader.ws.model.number(start), if shape.is_null() { " null" } else { "" }));
        texts.push(if shape.is_null() { String::new() } else { occt_topo::brep_tools::write(&shape) });
        shapes.push(shape);
    }
    let process = &reader.ws.tp.process;
    for i in 1..=process.nb_mapped() {
        let Some((entity, binder)) = process.map_item(i) else { continue };
        let number = reader.ws.model.number(*entity);
        let Check { fails, warnings, .. } = &binder.check;
        log.extend(fails.iter().map(|f| format!("{number} F {f}")));
        log.extend(warnings.iter().map(|w| format!("{number} W {w}")));
    }
    Outcome { log, shapes, texts }
}

/// How two texts of a shape differ. `None`: they are the same.
fn difference(rust: &str, occt: &str) -> Option<String> {
    if rust == occt {
        return None;
    }
    let first = (1..).zip(rust.lines().zip(occt.lines())).find(|(_, (a, b))| a != b);
    let part = |l: &str, w: usize| l.split(' ').skip(w.saturating_sub(4)).take(9).collect::<Vec<_>>().join(" ");
    let first = first.map_or("the length".into(), |(n, (a, b))| {
        let w = a.split(' ').zip(b.split(' ')).position(|(a, b)| a != b).unwrap_or(0);
        format!("line {n} word {w}: {:?} instead of {:?}", part(a, w), part(b, w))
    });
    let verdict = match (read_text(rust), read_text(occt)) {
        (Ok(a), Ok(b)) => {
            let report = compare(&a, &b, &Options::default());
            if report.verdict == Verdict::Different { report.text().lines().take(14).collect::<Vec<_>>().join("\n") } else { format!("{:?}", report.verdict) }
        }
        _ => "cannot be read again".into(),
    };
    Some(format!("{first}\n{verdict}"))
}

/// The messages that count. A fail names its reason here.
fn plain(log: &[String]) -> Vec<String> {
    let keep = |l: &&String| !l.contains(" W The healing stopped");
    let mut out: Vec<String> = log.iter().filter(keep).map(|l| l.split(" (").next().unwrap_or(l).to_owned()).collect();
    out.sort();
    // OCCT writes some messages down twice when it binds the result of an entity.
    out.dedup();
    out
}

enum Compared {
    Same,
    Not,
    Differs(String),
}

/// What is made of file `i` against what OCCT makes of it.
fn compare_file(i: usize, case: &Value) -> Compared {
    let input = case["input"].as_str().unwrap();
    let (text, title) = if input.starts_with('/') {
        let Ok(text) = std::fs::read(input) else { return Compared::Not };
        (text, format!("case {i} {input}"))
    } else {
        (input.chars().map(|c| c as u8).collect(), format!("case {i}"))
    };
    let options = case["options"].as_str().unwrap();
    let start = std::time::Instant::now();
    let Ok(Outcome { log, texts, .. }) = std::panic::catch_unwind(|| read(text, options)) else {
        return Compared::Differs(format!("{title} {options}\npanic\n"));
    };
    if start.elapsed().as_secs() > 5 {
        eprintln!("{title}: {:?}", start.elapsed());
    }
    let occt: Vec<String> = case["log"].as_array().unwrap().iter().map(|l| l.as_str().unwrap().into()).collect();
    let (mut a, mut b) = (plain(&log), plain(&occt));
    // Messages about a null entity are about the one that holds it here.
    (a, b) = (a.iter().filter(|l| !b.contains(l)).cloned().collect(), b.iter().filter(|l| !a.contains(l)).cloned().collect());
    let null: Vec<String> = b.iter().filter_map(|l| l.strip_prefix("0 ").map(str::to_owned)).collect();
    let text_of = |l: &str| l.split_once(' ').map(|(_, t)| t.to_owned()).unwrap_or_default();
    let here = plain(&log);
    b.retain(|l| !(l.starts_with("0 ") && here.iter().any(|m| text_of(m) == l[2..])));
    // Where wires cross each other OCCT notes another copy of the new wire than the one that is in the face, and loses
    // what is said about that.
    a.retain(|l| !null.contains(&text_of(l)) && !l.ends_with(" W Cannot orient wire"));
    // A face of triangles that cannot be read is told, where OCCT adds the one before it once more.
    let twice = a.iter().any(|l| l.ends_with("face if not mapped to TopoDS")) && !b.iter().any(|l| l.ends_with("face if not mapped to TopoDS"));
    if twice {
        return Compared::Not;
    }
    let mut text = String::new();
    if a != b {
        text += &format!("messages: only here {:#?}, only OCCT {:#?}\n", &a[..a.len().min(6)], &b[..b.len().min(6)]);
    }
    for (k, brep) in case["brep"].as_array().unwrap().iter().enumerate() {
        if let Some(d) = difference(texts.get(k).map_or("", |t| t), brep.as_str().unwrap()) {
            text += &format!("shape {k}: {d}\n");
        }
    }
    if text.is_empty() { Compared::Same } else { Compared::Differs(format!("{title} {options}\n{text}")) }
}

/// Compares with a golden, by name or path. `allowed`: how many files may come out differently.
fn read_golden(name: &str, allowed: usize) {
    let cases = if name.ends_with(".json") {
        let v: Value = serde_json::from_str(&std::fs::read_to_string(name).unwrap()).unwrap();
        v["cases"].as_array().unwrap().clone()
    } else {
        occt_testkit::golden(name)
    };
    let next = std::sync::atomic::AtomicUsize::new(0);
    let work = || {
        let mut out = Vec::new();
        loop {
            let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            let Some(case) = cases.get(i) else { return out };
            out.push((i, compare_file(i, case)));
        }
    };
    let mut all: Vec<_> = std::thread::scope(|s| {
        let threads: Vec<_> = (0..8).map(|_| s.spawn(work)).collect();
        threads.into_iter().flat_map(|t| t.join().unwrap()).collect()
    });
    all.sort_by_key(|(i, _)| *i);
    let skipped = all.iter().filter(|(_, c)| matches!(c, Compared::Not)).count();
    let wrong: Vec<String> = all.into_iter().filter_map(|(_, c)| if let Compared::Differs(text) = c { Some(text) } else { None }).collect();
    eprintln!("{name}: {} files, {} differ, {skipped} not compared", cases.len(), wrong.len());
    for w in wrong.iter().take(5000) {
        eprintln!("---- {w}");
    }
    assert!(wrong.len() <= allowed, "{} of {} files differ", wrong.len(), cases.len());
}

#[test]
fn same_shapes_as_occt() {
    read_golden("step_read", 0);
}

/// A cube of 12 with a hole of 4 inside, all of polygons. OCCT reads the body without its hole.
#[test]
fn a_faceted_body_keeps_its_voids() {
    let mut data = String::new();
    let mut add = |entity: String| {
        let n = 100 + data.matches(';').count();
        data += &format!("#{n}={entity};");
        n
    };
    let mut shell = |half: f64| {
        let at = |i: usize| [i & 1, i >> 1 & 1, i >> 2].map(|up| if up == 1 { half } else { -half });
        let points: Vec<usize> = (0..8).map(|i| add(format!("CARTESIAN_POINT('',({:?},{:?},{:?}))", at(i)[0], at(i)[1], at(i)[2]))).collect();
        // The corners of each side, seen from outside, and the way out.
        let sides = [([0, 2, 3, 1], "0.,0.,-1."), ([4, 5, 7, 6], "0.,0.,1."), ([0, 1, 5, 4], "0.,-1.,0."), ([2, 6, 7, 3], "0.,1.,0."),
            ([0, 4, 6, 2], "-1.,0.,0."), ([1, 3, 7, 5], "1.,0.,0.")];
        let faces = sides.map(|(corners, out)| {
            let c = corners.map(|i| format!("#{}", points[i])).join(",");
            let polygon = add(format!("POLY_LOOP('',({c}))"));
            let bound = add(format!("FACE_OUTER_BOUND('',#{polygon},.T.)"));
            let normal = add(format!("DIRECTION('',({out}))"));
            let place = add(format!("AXIS2_PLACEMENT_3D('',#{},#{normal},$)", points[corners[0]]));
            let plane = add(format!("PLANE('',#{place})"));
            format!("#{}", add(format!("FACE_SURFACE('',(#{bound}),#{plane},.T.)")))
        });
        add(format!("CLOSED_SHELL('',({}))", faces.join(",")))
    };
    let (outer, inner) = (shell(6.), shell(2.));
    let text = format!("{BEGIN}{data}#90=ORIENTED_CLOSED_SHELL('',*,#{inner},.F.);\
        #91=(BREP_WITH_VOIDS((#90)) FACETED_BREP() GEOMETRIC_REPRESENTATION_ITEM() MANIFOLD_SOLID_BREP(#{outer}) REPRESENTATION_ITEM('') SOLID_MODEL());\
        #92=FACETED_BREP_SHAPE_REPRESENTATION('',(#7,#91),#3);{}{END}", product(92));
    let Outcome { log, shapes, .. } = read(text.into_bytes(), "");
    let volume = occt_gprop::volume_properties(&shapes[0], false, false).unwrap().mass();
    assert!((volume - (12f64.powi(3) - 4f64.powi(3))).abs() < 1e-9, "{volume} {log:?}");
}

/// A ring without a hole: a circle of radius 2 that touches the axis it is turned about, in an upper and a lower half. OCCT
/// loses the upper half, since it does not see that the surface has a point there.
#[test]
fn a_ring_that_touches_its_axis_is_read_whole() {
    let flat = |n: usize, u: f64, v: f64, along: &str| {
        // A line in the plane of the parameters as a curve on the surface #110.
        format!("#{n}=CARTESIAN_POINT('',({u:?},{v:?}));#{}=DIRECTION('',({along}));#{}=VECTOR('',#{},1.);#{}=LINE('',#{n},#{});\
            #{}=DEFINITIONAL_REPRESENTATION('',(#{}),#99);#{}=PCURVE('',#110,#{});",
            n + 1, n + 2, n + 1, n + 3, n + 2, n + 4, n + 3, n + 5, n + 4)
    };
    let tau = std::f64::consts::TAU;
    let half = |n: usize, bounds: &str| {
        format!("#{}=EDGE_LOOP('',({bounds}));#{}=FACE_BOUND('',#{},.T.);#{n}=ADVANCED_FACE('',(#{}),#110,.T.);", n + 1, n + 2, n + 1, n + 2)
    };
    let text = format!(
        "{BEGIN}#99=(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('',''));\
        #100=CARTESIAN_POINT('',(2.,0.,0.));#101=DIRECTION('',(0.,-1.,0.));#102=AXIS2_PLACEMENT_3D('',#100,#101,#6);\
        #103=CIRCLE('',#102,2.);#104=AXIS1_PLACEMENT('',#4,#5);#110=SURFACE_OF_REVOLUTION('',#103,#104);\
        #105=CIRCLE('',#7,4.);#106=CARTESIAN_POINT('',(4.,0.,0.));#107=VERTEX_POINT('',#106);#108=VERTEX_POINT('',#4);\
        {}{}{}{}#150=SURFACE_CURVE('',#105,(#125,#135),.CURVE_3D.);#151=SEAM_CURVE('',#103,(#145,#165),.CURVE_3D.);\
        #152=EDGE_CURVE('',#107,#107,#150,.T.);#153=EDGE_CURVE('',#107,#108,#151,.T.);#154=EDGE_CURVE('',#108,#107,#151,.T.);\
        #155=ORIENTED_EDGE('',*,*,#152,.T.);#156=ORIENTED_EDGE('',*,*,#153,.T.);#157=ORIENTED_EDGE('',*,*,#153,.F.);\
        #158=ORIENTED_EDGE('',*,*,#154,.T.);#159=ORIENTED_EDGE('',*,*,#152,.F.);#170=ORIENTED_EDGE('',*,*,#154,.F.);{}{}\
        #190=CLOSED_SHELL('',(#175,#180));#191=MANIFOLD_SOLID_BREP('',#190);#192=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#7,#191),#3);{}{END}",
        flat(120, 0., 0., "1.,0."), flat(130, 0., tau, "1.,0."), flat(140, 0., 0., "0.,1."), flat(160, tau, 0., "0.,1."),
        half(175, "#155,#156,#157"), half(180, "#158,#159,#170"), product(192),
    );
    let Outcome { log, shapes, .. } = read(text.into_bytes(), "");
    let volume = occt_gprop::volume_properties(&shapes[0], false, false).unwrap().mass();
    assert!((volume - 2. * std::f64::consts::PI.powi(2) * 2. * 4.).abs() < 1e-6, "{volume} {log:?}");
}

/// A circle of radius 5 whose middle is 3 beside the axis, turned about it: a vertex stands for the border of the only face, and
/// its flag says whether the face is the apple outside or the lemon in the middle. OCCT makes a surface of both.
#[test]
fn a_whole_apple_or_lemon() {
    // Rings of an apple with its two dents, and of a lemon.
    let (n, radius, away) = (200_000, 5_f64, 3_f64);
    let half = (radius * radius - away * away).sqrt();
    let (mut apple, mut lemon) = (0., 0.);
    for i in 0..n {
        let z = radius * (f64::from(i) + 0.5) / f64::from(n);
        let s = (radius * radius - z * z).sqrt();
        let ring = 2. * std::f64::consts::PI * radius / f64::from(n);
        apple += ring * if z < half { (away + s).powi(2) } else { 4. * away * s };
        lemon += ring * if z < half { (s - away).powi(2) } else { 0. };
    }
    for (flag, truth) in [(".T.", apple), (".F.", lemon)] {
        // The normal looks away from the middle of the circle where the circle goes up outside of it.
        let text = format!(
            "{BEGIN}#100=CARTESIAN_POINT('',(3.,0.,0.));#101=DIRECTION('',(0.,-1.,0.));#102=AXIS2_PLACEMENT_3D('',#100,#101,#6);\
            #103=CIRCLE('',#102,5.);#104=AXIS1_PLACEMENT('',#4,#5);#110=SURFACE_OF_REVOLUTION('',#103,#104);\
            #105=CARTESIAN_POINT('',(0.,0.,4.));#106=VERTEX_POINT('',#105);#107=VERTEX_LOOP('',#106);#108=FACE_BOUND('',#107,.T.);\
            #109=ADVANCED_FACE('',(#108),#110,{flag});#190=CLOSED_SHELL('',(#109));#191=MANIFOLD_SOLID_BREP('',#190);\
            #192=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#7,#191),#3);{}{END}",
            product(192)
        );
        let Outcome { log, shapes, .. } = read(text.into_bytes(), "");
        let volume = occt_gprop::volume_properties(&shapes[0], false, false).unwrap().mass();
        assert!((volume - truth).abs() < 1e-4 * truth, "{flag}: {volume} for {truth} {log:?}");
        assert!(occt_check::Analyzer::new(&shapes[0], true).unwrap().is_valid_shape().unwrap(), "{flag}");
    }
}

/// The product whose shape is the representation `rep`.
fn product(rep: usize) -> String {
    format!("#30=PRODUCT_DEFINITION_SHAPE('','',#31);#31=PRODUCT_DEFINITION('','',#19,#20);#32=SHAPE_DEFINITION_REPRESENTATION(#30,#{rep});")
}

/// What stands before and after the entities of a file: a unit, a place, and a sphere of radius 5 in a representation.
const BEGIN: &str = "ISO-10303-21;HEADER;FILE_DESCRIPTION((''),'2;1');FILE_NAME('','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\
    ENDSEC;DATA;#1=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));#2=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));\
    #3=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('',''));\
    #4=CARTESIAN_POINT('',(0.,0.,0.));#5=DIRECTION('',(0.,0.,1.));#6=DIRECTION('',(1.,0.,0.));#7=AXIS2_PLACEMENT_3D('',#4,#5,#6);\
    #8=SPHERICAL_SURFACE('',#7,5.);#9=CARTESIAN_POINT('',(0.,0.,5.));#10=VERTEX_POINT('',#9);#11=VERTEX_LOOP('',#10);\
    #12=FACE_BOUND('',#11,.T.);#13=ADVANCED_FACE('',(#12),#8,.T.);#14=CLOSED_SHELL('',(#13));#15=MANIFOLD_SOLID_BREP('',#14);\
    #16=APPLICATION_CONTEXT('');#17=PRODUCT_CONTEXT('',#16,'mechanical');#18=PRODUCT('p','p','',(#17));\
    #19=PRODUCT_DEFINITION_FORMATION('','',#18);#20=PRODUCT_DEFINITION_CONTEXT('part definition',#16,'design');";
const END: &str = "ENDSEC;END-ISO-10303-21;";

/// Things that contain themselves, and things that lie in each other `n` deep, a few with two uses at each step: whatever comes
/// out, it comes out soon. (Many steps with two uses each are as many shapes to heal as there are ways through them.)
#[test]
fn rings_and_chains_come_to_an_end() {
    let sphere = "#50=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#7,#15),#3);";
    // A step of each kind: entity number `a` uses what begins at `b`, once or twice.
    let mapped = |a: usize, b: usize, twice: bool| {
        let (map, one, two) = (a + 1, a + 2, a + 3);
        let second = if twice { format!(",#{two}") } else { String::new() };
        format!("#{map}=REPRESENTATION_MAP(#7,#{b});#{one}=MAPPED_ITEM('',#{map},#7);#{two}=MAPPED_ITEM('',#{map},#7);\
            #{a}=SHAPE_REPRESENTATION('',(#7,#{one}{second}),#3);")
    };
    let related = |a: usize, b: usize, twice: bool| {
        let back = if twice { format!("#{}=SHAPE_REPRESENTATION_RELATIONSHIP('','',#{b},#{a});", a + 2) } else { String::new() };
        format!("#{a}=SHAPE_REPRESENTATION('',(#7),#3);#{}=SHAPE_REPRESENTATION_RELATIONSHIP('','',#{a},#{b});{back}", a + 1)
    };
    let used = |a: usize, b: usize, twice: bool| {
        let (one, shape, rep) = (a + 1, a + 3, a + 4);
        let second = if twice { format!("#{}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','','',#{a},#{b},$);", a + 2) } else { String::new() };
        format!("#{a}=PRODUCT_DEFINITION('','',#19,#20);#{one}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','','',#{a},#{b},$);{second}\
            #{shape}=PRODUCT_DEFINITION_SHAPE('','',#{a});#{rep}=SHAPE_REPRESENTATION('',(#7),#3);\
            #{}=SHAPE_DEFINITION_REPRESENTATION(#{shape},#{rep});", a + 5)
    };
    let turned = |a: usize, b: usize, _: bool| {
        let (void, inner) = (a + 1, if b == 50 { 14 } else { b + 1 });
        format!("#{void}=ORIENTED_CLOSED_SHELL('',*,#{inner},.F.);#{a}=BREP_WITH_VOIDS('',#14,(#{void}));")
    };
    let steps: [&dyn Fn(usize, usize, bool) -> String; 4] = [&mapped, &related, &used, &turned];
    for (kind, step) in steps.iter().enumerate() {
        for (n, ring) in [1, 2, 9, 5000].into_iter().flat_map(|n| [(n, false), (n, true)]) {
            let last = 100 + 10 * (n - 1);
            let first = if ring { last } else { 50 };
            let chain: String = (0..n).map(|i| step(100 + 10 * i, if i == 0 { first } else { 90 + 10 * i }, n < 10)).collect();
            let shape = match kind {
                2 => String::new(),
                3 => format!("#33=SHAPE_REPRESENTATION('',(#7,#{last}),#3);") + &product(33),
                _ => product(last),
            };
            let start = std::time::Instant::now();
            read(format!("{BEGIN}{sphere}{shape}{chain}{END}").into_bytes(), "");
            assert!(start.elapsed().as_secs() < 20, "kind {kind}, {n} steps, ring {ring}: {:?}", start.elapsed());
        }
    }
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn same_shapes_as_occt_for_many_files() {
    // One has a whole ball with its seam as border, of which OCCT makes a face without area (`tests/poles.rs`). In one a shell
    // touches itself and OCCT turns it inside out (`tests/again/touching.rs`). In one a half of a ball has a wrong flag: OCCT makes
    // both halves the same one, with nothing in between (`step_control/other_side.rs`).
    read_golden("step_read_files", 3);
}

/// The files that the names in a golden lead to, for a look at a folder of files (`oracle/step_corpus.py`):
/// `STEP_READ_GOLDEN=file.json cargo test ... --ignored files_of_a_folder`.
#[test]
#[ignore = "needs STEP_READ_GOLDEN"]
fn files_of_a_folder() {
    if let Ok(path) = std::env::var("STEP_READ_GOLDEN") {
        read_golden(&path, usize::MAX);
    }
}
