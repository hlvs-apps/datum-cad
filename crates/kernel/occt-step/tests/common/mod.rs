// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Reads files as `oracle/step_read.cpp` does and compares.

use occt_shapediff::{brep_write, compare, read_text, Options, Verdict};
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
pub fn read(text: Vec<u8>, options: &str) -> (Vec<String>, Vec<Shape>) {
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
    let first = first.map_or("the length".into(), |(n, (a, b))| format!("line {n}: {a:?} instead of {b:?}"));
    let verdict = match (read_text(rust), read_text(occt)) {
        (Ok(a), Ok(b)) => {
            let report = compare(&a, &b, &Options::default());
            if report.verdict == Verdict::Different { report.text().lines().take(14).collect::<Vec<_>>().join("\n") } else { format!("{:?}", report.verdict) }
        }
        _ => "cannot be read again".into(),
    };
    Some(format!("{first}\n{verdict}"))
}

/// The messages that count: OCCT also writes down what the healing did to single shapes, here a fail names its reason.
fn plain(log: &[String]) -> Vec<String> {
    let keep = |l: &&String| !l.contains(" W The healing stopped") ;
    let mut out: Vec<String> = log.iter().filter(keep).map(|l| l.split(" (").next().unwrap_or(l).to_owned()).collect();
    out.sort();
    out
}

/// Compares with a golden, by name or path. `allowed`: how many files may come out differently.
pub fn read_golden(name: &str, allowed: usize) {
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
            (std::fs::read(input).unwrap(), format!("case {i} {input}"))
        } else {
            (input.chars().map(|c| c as u8).collect(), format!("case {i}"))
        };
        let options = case["options"].as_str().unwrap();
        let (log, shapes) = read(text, options);
        let occt: Vec<String> = case["log"].as_array().unwrap().iter().map(|l| l.as_str().unwrap().into()).collect();
        let (a, b) = (plain(&log), plain(&occt));
        let mut text = String::new();
        if a != b {
            let only = |x: &[String], y: &[String]| x.iter().filter(|l| !y.contains(l)).take(6).cloned().collect::<Vec<_>>();
            text += &format!("messages: only here {:#?}, only OCCT {:#?}\n", only(&a, &b), only(&b, &a));
        }
        for (k, brep) in case["brep"].as_array().unwrap().iter().enumerate() {
            let shape = shapes.get(k).cloned().unwrap_or_default();
            let here = if shape.is_null() { String::new() } else { brep_write::write(&shape) };
            if let Some(d) = difference(&here, brep.as_str().unwrap()) {
                text += &format!("shape {k}: {d}\n");
            }
        }
        if !text.is_empty() {
            wrong.push(format!("{title} {options}\n{text}"));
        }
    }
    eprintln!("{name}: {} files, {} differ", cases.len(), wrong.len());
    for w in wrong.iter().take(40) {
        eprintln!("---- {w}");
    }
    assert!(wrong.len() <= allowed, "{} of {} files differ", wrong.len(), cases.len());
}
