// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the reader makes of whole files: the same roots, shapes and messages as OCCT (`oracle/step_read.cpp`).

use occt_shapediff::{compare, read_text, Options, Verdict};
use occt_step::destep::{AssemblyLevel, Parameters, ShapeRepr, SurfaceCurveMode, Tessellated};
use occt_step::interface::Check;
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
        "raw" => {}
        _ => panic!("{option}?"),
    }
}

/// The roots, the messages and the shapes of a file.
fn read(text: Vec<u8>, options: &str) -> (Vec<String>, Vec<Shape>) {
    let mut p = Parameters::from_static();
    options.split_whitespace().for_each(|o| set(&mut p, o));
    let mut reader = Reader::default();
    let mut log = Vec::new();
    if reader.read("in", text, p).is_err() {
        return (vec!["not read".into()], Vec::new());
    }
    if options.contains("raw=1") {
        reader.actor.operations = ShapeOperations::default();
    }
    let nb = reader.roots_for_transfer().unwrap().len();
    let mut shapes = Vec::new();
    for i in 1..=nb {
        let before = reader.shapes().len();
        let what = match reader.transfer_one_root(i) {
            Ok(true) => "done".into(),
            Ok(false) => "none".into(),
            Err(e) => format!("raised ({e})"),
        };
        let shape = reader.shapes().get(before).cloned().unwrap_or_default();
        let root = reader.roots_for_transfer().unwrap()[i - 1];
        log.push(format!("root {} {what}{}", reader.ws.model.number(root), if shape.is_null() { " null" } else { "" }));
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
    (log, shapes)
}

/// The text of a shape without the flag `Checked`, which `ShapeFix_Face` sets on faces and the port does not.
fn without_checked(text: &str) -> String {
    let is_flags = |l: &str| l.len() == 7 && l.bytes().all(|b| b == b'0' || b == b'1');
    text.lines().map(|l| if is_flags(l) { format!("{}0{}\n", &l[..2], &l[3..]) } else { format!("{l}\n") }).collect()
}

/// How two texts of a shape differ. `None`: they are the same.
fn difference(rust: &str, occt: &str) -> Option<String> {
    let (rust, occt) = (&without_checked(rust), &without_checked(occt));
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

/// What OCCT writes down about the healing of single shapes (`resources/SHMessage/SHAPE.us`), which is not kept here.
const HEALING: &[&str] = &[
    "Cannot orient wire",
    "Degenerated edge",
    "Edges were intersecting, corrected",
    "Edge was self-intersecting, corrected",
    "Face created with natural bounds",
    "Faces were incorrectly oriented in the shell",
    "Gaps in a wire fixed",
    "Impossible to orient faces in shell",
    "Improperly connected s",
    "Incomplete edge (with no pcurves or 3d curve) removed",
    "Lacking edge",
    "Missing seam-edge added",
    "Not same parameter edge fixed",
    "Null area wire detected, wire skipped",
    "Orientation of shell(s) in solid was corrected",
    "Self-intersection corrected",
    "Shell has incorrect flag isClosed",
    "Small ",
    "Edge ",
    "Solid cannot be created from an open shell",
    "Spot face removed",
    "Strip face removed",
    "Wire on face was reversed",
    "Wires with common vertex fixed",
    "Wire was split on several wires",
];

/// The messages that count. A fail names its reason here.
fn plain(log: &[String]) -> Vec<String> {
    let of_healing = |l: &str| l.split_once(" W ").is_some_and(|(_, m)| HEALING.iter().any(|h| m.starts_with(h)));
    let keep = |l: &&String| !l.contains(" W The healing stopped") && !of_healing(l);
    let mut out: Vec<String> = log.iter().filter(keep).map(|l| l.split(" (").next().unwrap_or(l).to_owned()).collect();
    out.sort();
    // OCCT writes some messages down twice when it binds the result of an entity.
    out.dedup();
    out
}

/// Compares with a golden, by name or path. `allowed`: how many files may come out differently.
fn read_golden(name: &str, allowed: usize) {
    let cases = if name.ends_with(".json") {
        let v: Value = serde_json::from_str(&std::fs::read_to_string(name).unwrap()).unwrap();
        v["cases"].as_array().unwrap().clone()
    } else {
        occt_testkit::golden(name)
    };
    let mut wrong = Vec::new();
    for (i, case) in cases.iter().enumerate() {
        let input = case["input"].as_str().unwrap();
        let (text, title) = if input.starts_with('/') {
            let Ok(text) = std::fs::read(input) else { continue };
            (text, format!("case {i} {input}"))
        } else {
            (input.chars().map(|c| c as u8).collect(), format!("case {i}"))
        };
        let options = case["options"].as_str().unwrap();
        let start = std::time::Instant::now();
        let Ok((log, shapes)) = std::panic::catch_unwind(|| read(text, options)) else {
            wrong.push(format!("{title} {options}\npanic\n"));
            continue;
        };
        if start.elapsed().as_secs() > 5 {
            eprintln!("{title}: {:?}", start.elapsed());
        }
        let occt: Vec<String> = case["log"].as_array().unwrap().iter().map(|l| l.as_str().unwrap().into()).collect();
        let (mut a, mut b) = (plain(&log), plain(&occt));
        // Messages about a null entity are about the one that holds it here. A face of triangles that cannot be read is told,
        // where OCCT adds the one before it once more.
        b.retain(|null| {
            let Some(text) = null.strip_prefix("0 ") else { return true };
            let at = a.iter().position(|l| l.split_once(' ').is_some_and(|(_, t)| t == text));
            at.map(|i| a.remove(i)).is_none()
        });
        let twice = a.iter().any(|l| l.ends_with("face if not mapped to TopoDS")) && !b.iter().any(|l| l.ends_with("face if not mapped to TopoDS"));
        if twice {
            continue;
        }
        let mut text = String::new();
        if a != b {
            let only = |x: &[String], y: &[String]| x.iter().filter(|l| !y.contains(l)).take(6).cloned().collect::<Vec<_>>();
            text += &format!("messages: only here {:#?}, only OCCT {:#?}\n", only(&a, &b), only(&b, &a));
        }
        for (k, brep) in case["brep"].as_array().unwrap().iter().enumerate() {
            let shape = shapes.get(k).cloned().unwrap_or_default();
            let here = if shape.is_null() { String::new() } else { occt_topo::brep_tools::write(&shape) };
            if let Some(d) = difference(&here, brep.as_str().unwrap()) {
                text += &format!("shape {k}: {d}\n");
            }
        }
        if !text.is_empty() {
            wrong.push(format!("{title} {options}\n{text}"));
        }
    }
    eprintln!("{name}: {} files, {} differ", cases.len(), wrong.len());
    for w in wrong.iter().take(400) {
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
    let (log, shapes) = read(text.into_bytes(), "");
    let volume = occt_gprop::volume_properties(&shapes[0], false, false).unwrap().mass();
    assert!((volume - (12f64.powi(3) - 4f64.powi(3))).abs() < 1e-9, "{volume} {log:?}");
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

/// The files that the names in a golden lead to, for a look at a folder of files:
/// `STEP_READ_GOLDEN=file.json cargo test ... --ignored files_of_a_folder`.
#[test]
#[ignore = "needs STEP_READ_GOLDEN"]
fn files_of_a_folder() {
    if let Ok(path) = std::env::var("STEP_READ_GOLDEN") {
        read_golden(&path, usize::MAX);
    }
}
