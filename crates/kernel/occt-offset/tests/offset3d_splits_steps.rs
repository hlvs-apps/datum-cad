// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BuildOffsetFaces` against OCCT step by step, on the arguments that OCCT's `BRepOffset_MakeOffset` gives it
//! (`oracle/offset3d_splits_steps.cpp`). `STEPS_ONLY` names a part of a case's name; with `STEPS` set the content of the
//! maps is printed, as the oracle does.

mod offset3d;

use occt_offset::{Analyse, AsDes, BuildOffsetFaces, DataMapOfShapeListOfShape, DataMapOfShapeShape, Image, Result};
use occt_testkit::{f, golden};
use occt_topo::{brep, topods, Explorer, IndexedMapOfShape, Shape, ShapeEnum};
use offset3d::{read, Index, Tally};
use serde_json::{json, Value};

fn point(q: &[f64; 3]) -> String {
    let digits = q.iter().map(|x| {
        let x = (x * 1000.0).round();
        if x.abs() > 1e9 {
            format!("{}inf", if x < 0.0 { "-" } else { "" })
        } else {
            format!("{}", x as i64)
        }
    });
    digits.collect::<Vec<_>>().join(",")
}

fn label(s: &Shape) -> String {
    if s.is_null() {
        return "null".into();
    }
    let v: Vec<[f64; 3]> = Explorer::find(s, ShapeEnum::Vertex)
        .map(|v| {
            let p = brep::tool::pnt(&topods::vertex(&v).unwrap());
            [p.x(), p.y(), p.z()]
        })
        .collect();
    let t = s.shape_type();
    if t == ShapeEnum::Edge || t == ShapeEnum::Vertex {
        let mut v: Vec<String> = v.iter().map(|p| format!("({})", point(p))).collect();
        v.sort();
        return format!("{}:{}", t as i32, v.concat());
    }
    let mut c = [0.0; 3];
    for p in &v {
        (0..3).for_each(|i| c[i] += p[i]);
    }
    if !v.is_empty() {
        c.iter_mut().for_each(|x| *x /= v.len() as f64);
    }
    format!("{}:{}({})", t as i32, Explorer::find(s, ShapeEnum::Edge).count(), point(&c))
}

fn labels<'a>(l: impl IntoIterator<Item = &'a Shape>) -> String {
    let mut v: Vec<String> = l.into_iter().map(label).collect();
    v.sort();
    v.iter().map(|x| format!(" {x}")).collect()
}

fn part(name: &str, mut v: Vec<String>) -> Value {
    v.sort();
    let mut h: u64 = 1469598103934665603;
    for c in v.iter().flat_map(|s| s.bytes().chain([b'\n'])) {
        h = (h ^ u64::from(c)).wrapping_mul(1099511628211);
    }
    if std::env::var_os("STEPS").is_some() {
        for s in &v {
            println!("  {name} {s}");
        }
    }
    json!(format!("{name} {} {h}", v.len()))
}

fn lists<'a>(name: &str, m: impl Iterator<Item = (&'a Shape, &'a Vec<Shape>)>) -> Value {
    part(name, m.map(|(k, l)| format!("{} ->{}", label(k), labels(l))).collect())
}

fn set<'a>(name: &str, m: impl Iterator<Item = &'a Shape>) -> Value {
    part(name, m.map(label).collect())
}

fn state(name: &str, b: &BuildOffsetFaces) -> Value {
    if std::env::var_os("STEPS").is_some() {
        println!("## {name}");
    }
    let as_des = b.as_des.as_ref().unwrap();
    let mut d = DataMapOfShapeListOfShape::new();
    for f in b.faces.unwrap() {
        d.bind(f, as_des.descendant(f));
    }
    let mut parts = vec![
        lists("faces", b.of_images.iter()),
        lists("edges", b.oe_images.iter()),
        lists("edge_origins", b.oe_origins.iter()),
        set("invalid_edges", b.invalid_edges.iter()),
        set("valid_edges", b.valid_edges.iter()),
        set("inverted_edges", b.inverted_edges.iter()),
        set("edges_to_avoid", b.edges_to_avoid.iter()),
        set("last_inv_edges", b.last_inv_edges.iter()),
        set("modified_edges", b.modified_edges.iter()),
        set("inside_edges", b.inside_edges.iter()),
        lists("invalid_faces", b.invalid_faces.iter()),
        part(
            "art_invalid_faces",
            b.art_invalid_faces.iter().map(|(k, m)| format!("{} ->{}", label(k), labels(m.iter()))).collect(),
        ),
        lists("ss_interfs", b.ss_interfs.iter()),
        lists("ss_interfs_art", b.ss_interfs_art.iter()),
        lists("faces_to_rebuild", b.faces_to_rebuild.iter()),
        set("f_self_reb_avoid", b.f_self_reb_avoid.iter()),
        lists("asdes", d.iter()),
    ];
    if let Some(m) = &b.edges_origins {
        parts.push(lists("eor", m.iter()));
    }
    parts.push(part("solids", vec![label(&b.solids)]));
    json!([name, parts])
}

fn ints(v: &Value) -> Vec<i64> {
    v.as_array().unwrap().iter().map(|x| x.as_i64().unwrap()).collect()
}

fn steps(call: &Value, out: &mut Vec<Value>) -> Result<()> {
    let m: IndexedMapOfShape = Index::new(&read(&call["shapes"])).0;
    let at = |i: i64| {
        use occt_topo::Orientation::{External, Forward, Internal, Reversed};
        m[(i / 4) as usize].oriented([Forward, Reversed, Internal, External][(i % 4) as usize])
    };
    let rows = |k: &str| -> Vec<Vec<Shape>> {
        call[k].as_array().unwrap().iter().map(|v| ints(v).into_iter().map(at).collect()).collect()
    };
    let faces: Vec<Shape> = ints(&call["faces"]).into_iter().map(at).collect();
    let as_des = AsDes::new();
    for v in rows("asdes") {
        as_des.add_list(&v[0], &v[1..]);
    }
    let mut eor = DataMapOfShapeListOfShape::new();
    for v in rows("eor") {
        eor.bind(&v[0], v[1..].to_vec());
    }
    let pairs = |k: &str| {
        let mut o = DataMapOfShapeShape::new();
        for v in rows(k) {
            o.bind(&v[0], v[1].clone());
        }
        o
    };
    let (mut f_or, mut inf) = (pairs("for"), pairs("inf"));
    let mut image = Image::new();
    let analyse;
    let mut b = BuildOffsetFaces::new(&mut image);
    b.faces = Some(&faces);
    b.as_des = Some(as_des);
    b.e_trim_e_inf = Some(&mut inf);
    if call["trimmed"] == 1 {
        b.build_splits_of_trimmed_faces()?;
        out.push(state("BuildSplitsOfTrimmedFaces", &b));
    } else {
        analyse = Analyse::from_shape(&at(call["body"].as_i64().unwrap()), f(&call["angle"]))?;
        b.analyzer = Some(&analyse);
        b.edges_origins = Some(&mut eor);
        b.faces_origins = Some(&mut f_or);
        b.intersect_trimmed_edges()?;
        out.push(state("IntersectTrimmedEdges", &b));
        let mut avoid = occt_topo::MapOfShape::new();
        for _ in 0..10 {
            b.clear_step();
            b.build_splits_of_faces()?;
            out.push(state("BuildSplitsOfFaces", &b));
            if b.invalid_faces.is_empty() {
                break;
            }
            b.find_faces_to_rebuild()?;
            out.push(state("FindFacesToRebuild", &b));
            if b.faces_to_rebuild.is_empty() {
                break;
            }
            b.modified_edges.clear();
            b.intersect_faces(&mut avoid)?;
            out.push(state("IntersectFaces", &b));
        }
        b.fill_gaps()?;
        out.push(state("FillGaps", &b));
        b.fill_history()?;
    }
    let im: Vec<(Shape, Vec<Shape>)> =
        image.roots().iter().filter(|r| image.has_image(r)).map(|r| (r.clone(), image.image(r))).collect();
    out.push(json!(["image", [lists("image", im.iter().map(|(k, l)| (k, l)))]]));
    Ok(())
}

fn compare(golden_name: &str) {
    let only = std::env::var("STEPS_ONLY").unwrap_or_default();
    let mut t = Tally::default();
    let mut moved = 0;
    for c in golden(golden_name) {
        let name = c["name"].as_str().unwrap();
        if !format!("^{name}$").contains(&only) {
            continue;
        }
        for (k, call) in c["calls"].as_array().unwrap().iter().enumerate() {
            let mut port = Vec::new();
            if let Err(e) = steps(call, &mut port) {
                port.push(json!("x"));
                if std::env::var_os("STEPS").is_some() {
                    println!("{e}");
                }
            }
            let occt = &call["steps"];
            if occt == "crash" {
                continue;
            }
            // OCCT walks some maps in the order of addresses: what it gives with other addresses is right too.
            let same = std::iter::once(occt).chain(call["other"].as_array().unwrap()).position(|o| *o == json!(port));
            if same.is_some_and(|i| i > 0) {
                moved += 1;
            }
            let first = |v: &Value, w: &Value| {
                let (v, w) = (v.as_array().unwrap(), w.as_array().unwrap());
                let i = v.iter().zip(w).position(|(a, b)| a != b).unwrap_or(v.len().min(w.len()));
                let part = |x: Option<&Value>, y: Option<&Value>| {
                    let (Some(x), Some(y)) = (x, y) else { return x.cloned().unwrap_or(json!("end")) };
                    let (Some(p), Some(q)) = (x[1].as_array(), y[1].as_array()) else { return x.clone() };
                    let d: Vec<&Value> = p.iter().zip(q).filter(|(a, b)| a != b).map(|(a, _)| a).collect();
                    json!([i, x[0], d])
                };
                part(v.get(i), w.get(i))
            };
            match same {
                Some(_) => t.check(format!("{name} {k}"), &json!(1), &json!(1)),
                None => t.check(format!("{name} {k}"), &first(&json!(port), occt), &first(occt, &json!(port))),
            }
        }
    }
    println!("{moved} are what OCCT gives with other addresses");
    t.finish(golden_name);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn steps_as_occt() {
    compare("offset3d_splits_steps");
}

/// A few bodies whose faces are rebuilt four or five times.
#[test]
fn some_steps_as_occt() {
    compare("offset3d_splits_small");
}
