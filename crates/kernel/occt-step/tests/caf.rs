// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Trees of products with names, colours, layers and assemblies: made by the same steps as in OCCT, written and read again
//! (`oracle/step_caf.cpp`).

use std::collections::{BTreeMap, HashMap};

use occt_gp::{Mat, Trsf, TrsfForm, XYZ};
use occt_step::destep::{LengthUnit, Parameters, StepModelType, StepSchema};
use occt_step::step_caf_control::{Color, ColorRgba, ColorType, Document, Label, Reader, Style, Styled, Writer};
use occt_step::step_control;
use occt_step::{Result, StepError};
use occt_testkit::golden;
use occt_topo::topods::Iterator as Children;
use occt_topo::{top_exp, IndexedMapOfShape, Location, Shape, ShapeEnum};
use serde_json::{json, Map, Value};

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

// ---- the tree as JSON ----

struct Tree<'a> {
    doc: &'a Document,
    names: BTreeMap<Label, String>,
}

impl<'a> Tree<'a> {
    fn new(doc: &'a Document) -> Self {
        let mut names = BTreeMap::new();
        for (i, label) in (1..).zip(doc.top_labels()) {
            names.insert(label, format!("T{i}"));
            let Label::Product(p) = label else { continue };
            for (k, c) in (1..).zip(doc.components(p)) {
                names.insert(c, format!("C{i}.{k}"));
            }
            for k in 0..doc.products[p].sub_shapes.len() {
                names.insert(Label::SubShape(p, k), format!("S{i}.{}", k + 1));
            }
        }
        Self { doc, names }
    }

    fn look(style: &Style) -> Map<String, Value> {
        let mut out = Map::new();
        let kinds = [("generic", ColorType::Generic), ("surface", ColorType::Surface), ("curve", ColorType::Curve)];
        for (name, kind) in kinds {
            if let Some(c) = style.color(kind) {
                out.insert(name.into(), json!([c.rgb.r, c.rgb.g, c.rgb.b, c.alpha]));
            }
        }
        if !style.visible {
            out.insert("hidden".into(), true.into());
        }
        out
    }

    fn label(&self, label: Label) -> Map<String, Value> {
        let mut out = Self::look(self.doc.style(label).unwrap());
        out.insert("name".into(), self.doc.name(label).unwrap().into());
        if Document::is_reference(label) {
            let of = Label::Product(self.doc.product_of(label).unwrap());
            out.insert("of".into(), self.names[&of].clone().into());
            out.insert("at".into(), place(&self.doc.location(label)));
        }
        out
    }

    fn json(&self) -> Value {
        let list = |labels: Vec<Label>| labels.iter().map(|l| self.names[l].clone().into()).collect::<Vec<Value>>();
        let top = self.doc.top_labels().into_iter().map(|label| {
            let mut out = self.label(label);
            let Label::Product(p) = label else { return out };
            let product = &self.doc.products[p];
            out.insert("shape".into(), shape(&product.shape));
            if product.is_assembly() {
                out.insert("components".into(), self.doc.components(p).map(|c| self.label(c)).collect());
            } else if !product.sub_shapes.is_empty() {
                let parts = product.sub_shapes.iter().enumerate().map(|(i, s)| {
                    let mut out = self.label(Label::SubShape(p, i));
                    out.insert("shape".into(), shape(&s.shape));
                    out.insert("at".into(), place(s.shape.location()));
                    out
                });
                out.insert("parts".into(), parts.collect());
            }
            if let Some(file) = &product.extern_file {
                out.insert("file".into(), file.clone().into());
            }
            out
        });
        let top: Value = top.collect();
        let layers: Vec<Value> = (self.doc.layers.iter())
            .map(|l| json!({"name": l.name, "visible": l.visible, "members": list(l.members.clone())}))
            .collect();
        // In the order of the components at their top.
        let mut styles: Vec<_> = (0..self.doc.instance_styles.len()).collect();
        styles.sort_by_key(|&i| self.names[&self.doc.instance_styles[i].path[0]].clone());
        let styles: Vec<Value> = styles
            .into_iter()
            .map(|i| {
                let mut out = Self::look(self.doc.style(Styled::InstanceStyle(i)).unwrap());
                out.insert("path".into(), list(self.doc.instance_styles[i].path.clone()).into());
                out.into()
            })
            .collect();
        json!({"top": top, "free": list(self.doc.free_shapes()), "layers": layers, "styles": styles})
    }
}

fn place(l: &Location) -> Value {
    if l.is_identity() {
        return Value::Null;
    }
    let t = l.transformation();
    (1..=3).flat_map(|i| (1..=4).map(move |j| (i, j))).map(|(i, j)| json!(t.value(i, j).unwrap())).collect()
}

fn shape(s: &Shape) -> Value {
    if s.is_null() {
        return Value::Null;
    }
    let count = |t| {
        let mut all = IndexedMapOfShape::new();
        top_exp::map_shapes(s, t, &mut all);
        all.extent()
    };
    let of = [ShapeEnum::Solid, ShapeEnum::Face, ShapeEnum::Edge, ShapeEnum::Vertex];
    let kind = TYPES.iter().position(|&t| t == s.shape_type());
    std::iter::once(kind.unwrap()).chain(of.map(count)).map(Value::from).collect()
}

/// The first place at which two values differ. Numbers are the same if they are the same to the last bit.
fn difference(rust: &Value, occt: &Value, at: &str) -> Option<String> {
    match (rust, occt) {
        (Value::Number(a), Value::Number(b)) if a.as_f64() == b.as_f64() => None,
        (Value::Array(a), Value::Array(b)) if a.len() == b.len() => {
            a.iter().zip(b).enumerate().find_map(|(i, (a, b))| difference(a, b, &format!("{at}[{i}]")))
        }
        (Value::Object(a), Value::Object(b)) => a.keys().chain(b.keys()).find_map(|k| {
            difference(a.get(k).unwrap_or(&Value::Null), b.get(k).unwrap_or(&Value::Null), &format!("{at}.{k}"))
        }),
        (a, b) if a == b => None,
        _ => Some(format!("{at}: {rust} instead of {occt}")),
    }
}

// ---- the steps that make a document ----

fn location(v: &Value) -> Location {
    let Some(v) = v.as_array() else { return Location::default() };
    let v: Vec<f64> = v.iter().map(|x| x.as_f64().unwrap()).collect();
    let matrix = Mat::new(v[0], v[1], v[2], v[4], v[5], v[6], v[8], v[9], v[10]);
    let is_turned = (1..=3).any(|i| (1..=3).any(|j| matrix.value(i, j).unwrap() != f64::from(u8::from(i == j))));
    let form = if is_turned { TrsfForm::CompoundTrsf } else { TrsfForm::Translation };
    Location::new(&Trsf::from_parts_unchecked(1., form, matrix, XYZ::new(v[3], v[7], v[11])))
}

fn document(case: &Value) -> Document {
    let all = occt_shapediff::read_text(case["shapes"].as_str().unwrap()).unwrap();
    let pool: Vec<Shape> = Children::of(&all).collect();
    let mut doc = Document::default();
    let mut labels: Vec<Label> = Vec::new();
    for step in case["steps"].as_array().unwrap() {
        let nb = |i: usize| step[i].as_u64().unwrap() as usize;
        let of = |doc: &Document, i: usize| match step[i].as_u64() {
            Some(k) => Styled::Label(labels[k as usize]),
            None => Styled::InstanceStyle(doc.instance_styles.len() - 1),
        };
        match step[0].as_str().unwrap() {
            "unit" => doc.length_unit = step[1].as_f64(),
            "shape" => labels.push(doc.add_shape(&pool[nb(1)].located(location(&step[2]))).unwrap()),
            "name" => doc.set_name(labels[nb(1)], step[2].as_str().unwrap()),
            "part" => {
                let Label::Product(p) = labels[nb(1)] else { panic!("no product") };
                let mut parts = IndexedMapOfShape::new();
                top_exp::map_shapes(&doc.products[p].shape, TYPES[nb(2)], &mut parts);
                labels.push(doc.add_sub_shape(p, &parts[nb(3)]).unwrap());
            }
            "assembly" => labels.push(Label::Product(doc.new_shape())),
            "component" => {
                let (Label::Product(p), Label::Product(q)) = (labels[nb(1)], labels[nb(2)]) else { panic!("no product") };
                labels.push(doc.add_component(p, q, location(&step[3])).unwrap());
            }
            "update" => doc.update_assemblies().unwrap(),
            "color" => {
                let c: Vec<f32> = step[3].as_array().unwrap().iter().map(|x| x.as_f64().unwrap() as f32).collect();
                let kind = [ColorType::Generic, ColorType::Surface, ColorType::Curve][nb(2)];
                doc.set_color(of(&doc, 1), ColorRgba { rgb: Color::rgb(c[0], c[1], c[2]), alpha: c[3] }, kind);
            }
            "hide" => doc.set_visibility(of(&doc, 1), false),
            "layer" => {
                let layer = doc.add_layer(step[1].as_str().unwrap(), step[2].as_bool().unwrap());
                doc.layers[layer].visible = step[2].as_bool().unwrap();
                let members = step[3].as_array().unwrap().iter().map(|k| labels[k.as_u64().unwrap() as usize]);
                doc.layers[layer].members.extend(members);
            }
            "style" => {
                let path = step[1].as_array().unwrap().iter().map(|k| labels[k.as_u64().unwrap() as usize]);
                doc.set_shuo(path.collect()).unwrap();
            }
            other => panic!("{other}"),
        }
    }
    doc
}

fn write(case: &Value, doc: &Document) -> Result<(String, BTreeMap<String, String>)> {
    let parameters = Parameters {
        write_schema: match case["schema"].as_u64().unwrap() {
            1 => StepSchema::Ap214Cd,
            2 => StepSchema::Ap214Dis,
            4 => StepSchema::Ap214Is,
            _ => StepSchema::Ap242Dis,
        },
        write_unit: match case["unit"].as_u64().unwrap() {
            1 => LengthUnit::Inch,
            2 => LengthUnit::Millimeter,
            _ => LengthUnit::Meter,
        },
        write_subshape_names: case["names"].as_bool().unwrap(),
        write_surface_curve_mode: case["pcurves"].as_bool().unwrap(),
        ..Parameters::from_static()
    };
    let mut writer = Writer::default();
    let time = "2026-12-25T12:00:00";
    writer.writer.time_stamp = time.into();
    let multi = case["multi"].as_bool().unwrap().then_some("of_");
    writer.transfer(doc, &parameters, StepModelType::AsIs, multi)?;
    let text = |t: Vec<u8>| String::from_utf8(t).unwrap();
    let mut files = BTreeMap::new();
    for (name, file) in std::mem::take(&mut writer.files) {
        let mut of_file = step_control::Writer { ws: file.ws, time_stamp: time.into(), ..Default::default() };
        files.insert(name, text(of_file.write_text()?.0));
    }
    Ok((text(writer.write_text()?.0), files))
}

fn read(name: &str, text: Vec<u8>, names: bool) -> Result<Value> {
    let mut reader = Reader { shuo_mode: true, ..Reader::default() };
    reader.read(name, text, Parameters { read_subshape_names: names, ..Parameters::from_static() })?;
    let mut doc = Document::default();
    reader.transfer(&mut doc)?;
    let tree = Tree::new(&doc).json();
    Ok(tree)
}

/// The entities of a file as a set, each with all that it uses written out as a hash: the order does not count.
fn entities(text: &str) -> Vec<u64> {
    use std::hash::{DefaultHasher, Hash, Hasher};
    let records: Vec<(&str, &str)> =
        text.split(";\n").filter_map(|r| r.trim_start().strip_prefix('#')?.split_once(" = ")).collect();
    let mut known: HashMap<&str, u64> = HashMap::new();
    let by_id: HashMap<&str, &str> = records.iter().copied().collect();
    fn hash<'a>(id: &'a str, by_id: &HashMap<&'a str, &'a str>, known: &mut HashMap<&'a str, u64>) -> u64 {
        if let Some(&h) = known.get(id) {
            return h;
        }
        known.insert(id, 0);
        let mut h = DefaultHasher::new();
        let mut in_string = false;
        let text = by_id.get(id).copied().unwrap_or("?");
        let mut at = 0;
        while let Some(c) = text[at..].chars().next() {
            in_string ^= c == '\'';
            if c == '#' && !in_string {
                let end = text[at + 1..].find(|c: char| !c.is_ascii_digit()).map_or(text.len(), |e| at + 1 + e);
                hash(&text[at + 1..end], by_id, known).hash(&mut h);
                at = end;
            } else {
                if !c.is_whitespace() {
                    c.hash(&mut h);
                }
                at += c.len_utf8();
            }
        }
        let h = h.finish();
        known.insert(id, h);
        h
    }
    let mut all: Vec<u64> = records.iter().map(|r| hash(r.0, &by_id, &mut known)).collect();
    all.sort_unstable();
    all
}

/// The products without a name have a number, which OCCT counts on from one file to the next.
fn without_numbers(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(at) = ["Product ", "translator 8.0 "].iter().filter_map(|n| rest.find(n).map(|i| i + n.len())).min() {
        out.push_str(&rest[..at]);
        rest = rest[at..].trim_start_matches(|c: char| c.is_ascii_digit() || c == '.');
    }
    out + rest
}

/// The representations with styles stand in the file in the order of the addresses of their shapes, if OCCT writes it.
/// `one_of_several`: a file for one product, where OCCT also has the styles of the products before it.
fn text_difference(rust: &str, occt: &str, one_of_several: bool) -> Option<String> {
    if rust == occt {
        return None;
    }
    let nb_styles = occt.matches("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION").count();
    let (r, o) = (entities(&without_numbers(rust)), entities(&without_numbers(occt)));
    if r == o && (nb_styles > 1 || one_of_several) {
        return None;
    }
    if one_of_several && nb_styles > 0 {
        let mut left = o.iter();
        if r.iter().all(|e| left.any(|x| x == e)) {
            return None;
        }
    }
    let line = (1..).zip(rust.lines().zip(occt.lines())).find(|(_, (a, b))| a != b);
    Some(format!("{} and {} lines, first: {line:?}", rust.lines().count(), occt.lines().count()))
}

#[derive(Default)]
struct Wrong(BTreeMap<&'static str, Vec<String>>, usize);

impl Wrong {
    fn add(&mut self, what: &'static str, case: &Value, difference: Option<String>) {
        self.1 += 1;
        if let Some(d) = difference {
            let from = if case["seed"].is_null() { &case["file"] } else { &case["seed"] };
            self.0.entry(what).or_default().push(format!("{from}: {d}"));
        }
    }

    fn assert(self) {
        let some: Vec<_> = self.0.iter().map(|(k, v)| (k, v.len(), &v[..v.len().min(12)])).collect();
        assert!(some.is_empty(), "of {}: {some:#?}", self.1);
    }
}

fn compare(name: &str) {
    let mut wrong = Wrong::default();
    for case in golden(name) {
        let doc = document(&case);
        wrong.add("document", &case, difference(&Tree::new(&doc).json(), &case["document"], ""));
        match write(&case, &doc) {
            Ok((text, files)) => {
                wrong.add("text", &case, text_difference(&text, case["text"].as_str().unwrap(), !files.is_empty()));
                let occt = case["files"].as_object().unwrap();
                wrong.add("files", &case, (!occt.keys().eq(files.keys())).then(|| format!("{:?}", files.keys())));
                for (file, text) in &files {
                    if let Some(occt) = occt.get(file) {
                        wrong.add("file", &case, text_difference(text, occt.as_str().unwrap(), true));
                    }
                }
            }
            Err(e) => wrong.add("text", &case, Some(e.to_string())),
        }
        let tree = read("main.stp", case["text"].as_str().unwrap().into(), case["names"].as_bool().unwrap());
        wrong.add("tree", &case, tree.map_or_else(|e| Some(e.to_string()), |t| difference(&t, &case["tree"], "")));
    }
    wrong.assert();
}

/// Files of other programs, and files with a record of every class and random parameters.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn files_read_as_occt_does() {
    let mut wrong = Wrong::default();
    for case in golden("step_caf_files") {
        let text = case["text"].as_str().unwrap().chars().map(|c| c as u8).collect();
        // OCCT has no tree of a file that it cannot read.
        let tree = match read("main.stp", text, true) {
            Err(StepError::Syntax(_)) => Ok(Value::Null),
            tree => tree,
        };
        wrong.add("tree", &case, tree.map_or_else(|e| Some(e.to_string()), |t| difference(&t, &case["tree"], "")));
    }
    wrong.assert();
}

/// Files that say anything end in a tree or an error, and soon.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn odd_files_give_a_tree_or_an_error() {
    let mut wrong = Vec::new();
    for (i, case) in golden("step_rewrite_all").iter().enumerate().filter(|(_, c)| !c.is_null()) {
        let text: Vec<u8> = case["input"].as_str().unwrap().chars().map(|c| c as u8).collect();
        let start = std::time::Instant::now();
        let done = std::panic::catch_unwind(|| read("main.stp", text, true).map(|_| ()));
        if done.is_err() || start.elapsed().as_secs() > 5 {
            wrong.push((i, done.is_err(), start.elapsed().as_secs()));
        }
    }
    assert!(wrong.is_empty(), "{} files: {:?}", wrong.len(), &wrong[..wrong.len().min(20)]);
}

#[test]
fn same_as_occt() {
    compare("step_caf");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn same_as_occt_for_many_trees() {
    compare("step_caf_all");
}
