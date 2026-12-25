// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What datum gets of files and writes into them: the same as from the functions of its C++ shim on OCCT 8.0.2
//! (`oracle/for_datum/build.sh`).

mod common;

use common::entities;
use occt_step::for_datum::{
    import_assembly, import_step, step_contents, write_step, write_step_assembly, write_step_named, AssemblyItem, StepTree,
};
use occt_step::step_caf_control::Files;
use occt_step::Result;
use occt_testkit::golden;
use occt_topo::topods::Iterator as Children;
use occt_topo::{top_exp, IndexedMapOfShape, Shape, ShapeEnum};
use serde_json::{json, Value};
use std::rc::Rc;

const TYPES: [ShapeEnum; 8] = [
    ShapeEnum::Compound,
    ShapeEnum::CompSolid,
    ShapeEnum::Solid,
    ShapeEnum::Shell,
    ShapeEnum::Face,
    ShapeEnum::Wire,
    ShapeEnum::Edge,
    ShapeEnum::Vertex,
];

fn measure(s: &Shape) -> Value {
    let mut out = vec![json!(TYPES.iter().position(|&t| t == s.shape_type())), json!(s.orientation() as i32)];
    for of in [ShapeEnum::Solid, ShapeEnum::Face, ShapeEnum::Edge, ShapeEnum::Vertex] {
        let mut all = IndexedMapOfShape::new();
        top_exp::map_shapes(s, of, &mut all);
        out.push(json!(all.extent()));
    }
    let t = s.location().transformation();
    for (i, j) in (1..=3).flat_map(|i| (1..=4).map(move |j| (i, j))) {
        out.push(json!(t.value(i, j).unwrap()));
    }
    out.into()
}

fn or_error(result: Result<Value>) -> Value {
    result.unwrap_or_else(|e| e.to_string().into())
}

fn same(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(a), Value::Number(b)) => a.as_f64() == b.as_f64(),
        (Value::Array(a), Value::Array(b)) => a.len() == b.len() && a.iter().zip(b).all(|(a, b)| same(a, b)),
        // The errors of this crate say more behind the same words.
        (Value::String(a), Value::String(b)) => a.starts_with(b.as_str()),
        _ => a == b,
    }
}

fn read(case: &Value) -> Vec<(&'static str, Value)> {
    let text: Vec<u8> = case["text"].as_str().unwrap().chars().map(|c| c as u8).collect();
    let as_it_is = &mut |s: &Shape, _: &_| Ok(s.clone());
    let step = import_step("main.stp", text.clone(), as_it_is).map(|s| measure(&s));
    let members = import_assembly("main.stp", text.clone(), as_it_is);
    let left_out = members.as_ref().map_or(Value::Null, |m| m.1.clone().into());
    let members = members.map(|m| m.0.iter().map(measure).collect());
    let tree = StepTree::new("main.stp", text, None);
    let bodies = match &tree {
        Ok(t) => t.bodies(as_it_is).map(|b| b.iter().map(|(s, n)| json!([n, measure(s)])).collect()),
        Err(e) => Err(e.clone()),
    };
    let wanted = case["products"].as_array().unwrap().iter().map(|p| p[0].as_str().unwrap());
    let products = wanted.map(|name| {
        let found = match &tree {
            Ok(t) => t.product(name, as_it_is).map(|s| measure(&s)),
            Err(e) => Err(e.clone()),
        };
        json!([name, or_error(found)])
    });
    let products = products.collect();
    vec![
        ("step", or_error(step)),
        ("members", or_error(members)),
        ("left_out", left_out),
        ("bodies", or_error(bodies)),
        ("products", products),
    ]
}

fn written(result: Result<Vec<u8>>) -> std::result::Result<String, String> {
    result.map(|t| String::from_utf8(t).unwrap()).map_err(|e| e.to_string())
}

fn write(case: &Value) -> Vec<(&'static str, std::result::Result<String, String>)> {
    const FILE: &str = "out part.x.stp";
    let shape = occt_shapediff::read_text(case["shape"].as_str().unwrap()).unwrap();
    let counts: Vec<u32> = case["counts"].as_array().unwrap().iter().map(|n| n.as_u64().unwrap() as u32).collect();
    let names: Vec<String> = case["names"].as_str().unwrap().split('\n').map(String::from).collect();
    let rgb: Vec<f64> = case["rgb"].as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
    let items = case["items"].as_str().unwrap().split('\n').zip(rgb.chunks(3)).zip(Children::of(&shape));
    let items: Vec<AssemblyItem> =
        items.map(|((name, c), shape)| AssemblyItem { shape, name: name.into(), rgb: [c[0], c[1], c[2]] }).collect();
    vec![
        ("plain", written(write_step(&shape, FILE))),
        ("named", written(write_step_named(&shape, &counts, &names, FILE))),
        ("assembly", written(write_step_assembly(&items, "machine"))),
    ]
}

fn compare(name: &str) {
    let mut wrong: Vec<String> = Vec::new();
    let mut nb = 0;
    for case in golden(name) {
        if case["seed"].is_null() {
            for (what, rust) in read(&case) {
                nb += 1;
                if !same(&rust, &case[what]) {
                    wrong.push(format!("{} {what}: {rust} instead of {}", case["file"], case[what]));
                }
            }
            continue;
        }
        let shape = occt_shapediff::read_text(case["shape"].as_str().unwrap()).unwrap();
        nb += 1;
        if json!(step_contents(&shape)) != case["contents"] {
            wrong.push(format!("{} contents: {:?} instead of {}", case["seed"], step_contents(&shape), case["contents"]));
        }
        // Of a body that is there more than once, or lies somewhere, the shim loses names and colours.
        let parts: Vec<Shape> = Children::of(&shape).collect();
        let is_twice = |(i, s): (usize, &Shape)| parts[..i].iter().any(|p| p.is_partner(s));
        let is_placed = parts.iter().enumerate().any(|(i, s)| !s.location().is_identity() || is_twice((i, s)));
        for (what, rust) in write(&case) {
            if what == "assembly" && is_placed {
                continue;
            }
            nb += 1;
            let difference = match (&rust, &case[what]) {
                (Ok(a), Value::String(b)) if a == b => continue,
                // The colours stand in the order of the addresses of the shapes.
                (Ok(a), Value::String(b)) if what == "assembly" && entities(a) == entities(b) => continue,
                (Err(a), Value::Array(b)) if a.starts_with(b[0].as_str().unwrap()) => continue,
                (Ok(a), Value::String(b)) => {
                    let line = (1..).zip(a.lines().zip(b.lines())).find(|(_, (a, b))| a != b);
                    format!("{} and {} lines, {line:?}", a.lines().count(), b.lines().count())
                }
                (Err(a), b) => format!("{a} instead of {}", &b.to_string()[..60.min(b.to_string().len())]),
                (Ok(_), b) => format!("a file instead of {b}"),
            };
            wrong.push(format!("{} {what}: {difference}", case["seed"]));
        }
    }
    let cut = |s: &String| s.chars().take(700).collect::<String>();
    assert!(wrong.is_empty(), "{} of {nb} differ: {:#?}", wrong.len(), wrong.iter().take(14).map(cut).collect::<Vec<_>>());
}

/// A file with products and the links between them, by their numbers, and nothing else.
fn products_and_links(nb: usize, links: &[(usize, usize)]) -> Vec<u8> {
    let mut text = String::from(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('','',(''),(''),'','','');\n\
         FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n",
    );
    text += "#1=APPLICATION_CONTEXT('');\n#2=PRODUCT_CONTEXT('',#1,'');\n#3=PRODUCT_DEFINITION_CONTEXT('',#1,'');\n";
    for i in 0..nb {
        let id = 10 * (i + 1);
        text += &format!("#{id}=PRODUCT('p{i}','p{i}','',(#2));\n");
        text += &format!("#{}=PRODUCT_DEFINITION_FORMATION('','',#{id});\n", id + 1);
        text += &format!("#{}=PRODUCT_DEFINITION('','',#{},#3);\n", id + 2, id + 1);
    }
    for (k, (parent, child)) in links.iter().enumerate() {
        let (id, parent, child) = (10 * (nb + 1) + k, 10 * (parent + 1) + 2, 10 * (child + 1) + 2);
        text += &format!("#{id}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('{k}','','',#{parent},#{child},$);\n");
    }
    (text + "ENDSEC;\nEND-ISO-10303-21;\n").into()
}

/// A small file can hold a tree of products that nobody has the time for. It is refused before anything is translated.
#[test]
fn trees_that_explode_are_refused() {
    let refused = |nb, links: &[(usize, usize)]| {
        let text = products_and_links(nb, links);
        let as_it_is = &mut |s: &Shape, _: &_| Ok(s.clone());
        let one = import_step("main.stp", text.clone(), as_it_is).err().map(|e| e.to_string()).unwrap_or_default();
        let tree = StepTree::new("main.stp", text, None).err().map(|e| e.to_string()).unwrap_or_default();
        assert_eq!(one, tree);
        tree
    };
    let twice: Vec<_> = (0..40).flat_map(|i| [(i, i + 1), (i, i + 1)]).collect();
    assert!(refused(41, &twice).contains("more than 100000 instances"));
    let deep: Vec<_> = (0..70).map(|i| (i, i + 1)).collect();
    assert!(refused(71, &deep).contains("deeper than 64 levels"));
    assert!(refused(3, &[(0, 1), (1, 2), (2, 0)]).contains("contains itself"));
    assert!(refused(4, &[(3, 0), (0, 1), (1, 0)]).contains("contains itself"));
}

/// The files that a case of the oracle was written to.
struct Written(Value);

impl Files for Written {
    fn exists(&self, path: &str) -> bool {
        self.0[path].is_string()
    }
    fn read(&self, path: &str) -> std::io::Result<Vec<u8>> {
        Ok(self.0[path].as_str().unwrap().into())
    }
}

/// The shape of a product may be in another file. Without that, who asks for the shape gets an error that names it.
#[test]
fn shapes_in_other_files_are_an_error() {
    let mut nb = 0;
    for case in golden("step_caf").iter().filter(|c| c["multi"] == true) {
        let tree = StepTree::new("main.stp", case["text"].as_str().unwrap().into(), None).unwrap();
        let as_it_is = &mut |s: &Shape, _: &_| Ok(s.clone());
        for product in tree.doc.products.iter().filter(|p| p.extern_file.is_some() && !p.is_assembly()) {
            let file = product.extern_file.as_deref().unwrap();
            assert!(case["files"][file].is_string(), "{file}");
            assert!(tree.reader.files.values().any(|f| f.name == file));
            let error = tree.product(&product.name, as_it_is).unwrap_err().to_string();
            assert!(error.contains("is in another file") && error.contains(file), "{error}");
            nb += 1;
        }
        assert!(tree.bodies(as_it_is).unwrap_err().to_string().contains("is in another file"));
        // With it every product has its shape.
        let files = Rc::new(Written(case["files"].clone()));
        let whole = StepTree::new("main.stp", case["text"].as_str().unwrap().into(), Some(files)).unwrap();
        assert!(!whole.bodies(as_it_is).unwrap().is_empty());
        for product in tree.doc.products.iter().filter(|p| p.extern_file.is_some() && !p.is_assembly()) {
            whole.find(&product.name).unwrap().unwrap();
        }
    }
    assert!(nb > 1);
}

/// The same input gives the same bytes, and a file gives back the bodies that went in.
#[test]
fn what_is_written_is_read_again() {
    for case in golden("step_for_datum").iter().filter(|c| !c["seed"].is_null()) {
        let shape = occt_shapediff::read_text(case["shape"].as_str().unwrap()).unwrap();
        let text = write_step(&shape, "part.stp").unwrap();
        assert!(text == write_step(&shape, "part.stp").unwrap());
        let back = import_step("part.stp", text, &mut |s, _| Ok(s.clone())).unwrap();
        assert_eq!(step_contents(&back), step_contents(&shape), "seed {}", case["seed"]);
    }
}

#[test]
fn same_as_the_shim() {
    compare("step_for_datum");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn same_as_the_shim_for_many() {
    compare("step_for_datum_all");
}

/// Faces on what is swept from the offset of a curve, for which a file has no word: they are written on splines.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn surfaces_without_a_word_as_the_shim() {
    compare("step_for_datum_swept");
}
