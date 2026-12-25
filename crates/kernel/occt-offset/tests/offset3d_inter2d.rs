// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Inter2d`, `BRepAlgo_Loop` and `BRepAlgo_FaceRestrictor` against OCCT (`oracle/offset3d_inter2d.cpp`).

mod offset3d;

use occt_brepalgo::{AsDes, FaceRestrictor, Image, Loop};
use occt_offset::inter2d;
use occt_offset::shape_maps::DataMapOfShapeListOfShape;
use occt_testkit::{f, golden};
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{
    topods, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, Orientation, Shape, ShapeEnum,
};
use offset3d::{compound, dump, map, read, text, Tally};
use serde_json::{json, Value};

type Res<T> = Result<T, Box<dyn std::error::Error>>;

struct Check {
    t: Tally,
    n: usize,
}

impl Check {
    fn new() -> Self {
        Self { t: Tally::default(), n: 0 }
    }
    /// A text of a shape; "x" when it failed.
    fn shape(&mut self, what: String, port: Res<String>, occt: &Value) {
        let (port, why) = match port {
            Ok(p) => (json!(p), String::new()),
            Err(e) => (json!("x"), format!(": {e}")),
        };
        if port != *occt {
            self.n += 1;
            let name = format!("{:03}_{}", self.n, what.replace([' ', ':'], "_"));
            dump(&name, port.as_str().unwrap(), occt.as_str().unwrap_or("x"));
        }
        self.t.check(format!("{what}{why}"), &port, occt);
    }
}

/// The faces that the wires bound, turned as the oracle turns them.
fn restrict(face: &Face, wires: &[Shape], turned: u64) -> Res<String> {
    let mut r = FaceRestrictor::new();
    r.init(&face.oriented(Orientation::Forward), false, true);
    for (i, w) in wires.iter().enumerate() {
        r.add(&topods::wire(&if turned >> i & 1 == 1 { w.reversed() } else { w.clone() })?);
    }
    r.perform()?;
    let mut l = Vec::new();
    while r.more() {
        l.push(r.current()?.into_shape());
        r.next();
    }
    Ok(text(&compound(&l)))
}

fn loop_faces(l: &mut Loop) -> Res<String> {
    l.wires_to_faces()?;
    Ok(text(&compound(l.new_faces())))
}

fn sides(t: &mut Check, n: usize, c: &Value) -> Res<()> {
    let name = format!("{n} {}", c["surface"].as_str().unwrap());
    let items: Vec<Shape> = TIterator::of(&read(&c["in"])).collect();
    let face = topods::face(&items[0])?;
    let e: Vec<Edge> = items[1..].iter().map(|e| topods::edge(e).unwrap()).collect();
    let given: Vec<bool> = c["given"].as_array().unwrap().iter().map(|g| g != &json!(0)).collect();
    let r = &c["r"];

    let d = AsDes::new();
    let mut news = IndexedMapOfShape::new();
    for (x, given) in e.iter().zip(&given) {
        if !given {
            d.add(&face, x);
            news.add(x);
        }
    }
    let mut dmvv = IndexedDataMapOfShapeListOfShape::new();
    inter2d::compute(&d, &face, &news, f(&c["tol"]), &DataMapOfShapeListOfShape::new(), &mut dmvv)?;
    let vertices = || {
        let with = |x: &Edge| {
            let mut l = vec![x.as_shape().clone()];
            l.extend(d.descendant(x));
            compound(&l)
        };
        text(&compound(&e.iter().map(with).collect::<Vec<_>>()))
    };
    t.shape(format!("{name} compute"), Ok(vertices()), &r["compute"]);
    let chain: Vec<usize> = dmvv.values().iter().map(Vec::len).collect();
    t.t.check(format!("{name} chains"), &json!(chain), &r["dmvv"]);
    let mut vv = Image::new();
    let fused = inter2d::fuse_vertices(&dmvv, &d, &mut vv)?;
    t.t.check(format!("{name} fused"), &json!(i32::from(fused)), &r["fused"]);
    t.shape(format!("{name} fuse"), Ok(vertices()), &r["fuse"]);

    let mut l = Loop::new();
    l.init(&face);
    l.set_image_vv(&vv);
    for (x, given) in e.iter().zip(&given) {
        if *given {
            l.add_const_edge(x);
        } else {
            l.add_edge(x, &d.descendant(x));
        }
    }
    l.perform()?;
    t.shape(format!("{name} wires"), Ok(text(&compound(l.new_wires()))), &r["wires"]);
    let cut: Vec<i64> =
        e.iter().zip(&given).map(|(x, given)| if *given { -1 } else { l.new_edges(x).unwrap().len() as i64 }).collect();
    t.t.check(format!("{name} cut edges"), &json!(cut), &r["cut"]);
    let turned = c["turned"].as_u64().unwrap();
    t.shape(format!("{name} faces"), restrict(&face, l.new_wires(), turned), &r["faces"]);
    t.shape(format!("{name} faces of the loop"), loop_faces(&mut l), &r["loop_faces"]);
    Ok(())
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn sides_of_polygons() {
    let mut t = Check::new();
    for (n, c) in golden("offset3d_inter2d").iter().filter(|c| c["kind"] == "sides").enumerate() {
        if let Err(e) = sides(&mut t, n, c) {
            t.t.check(format!("{n}: {e}"), &json!("x"), &c["r"]);
        }
    }
    t.t.finish("sides of polygons");
}

fn own(t: &mut Check, name: &str, face: &Shape, r: &Value) -> Res<()> {
    let face = topods::face(face)?;
    let mut l = Loop::new();
    l.init(&face);
    for x in Explorer::find(&face.oriented(Orientation::Forward), ShapeEnum::Edge) {
        l.add_const_edge(&topods::edge(&x)?);
    }
    l.perform()?;
    t.shape(format!("{name} wires"), Ok(text(&compound(l.new_wires()))), &r["wires"]);
    t.shape(format!("{name} faces"), restrict(&face, l.new_wires(), 0), &r["faces"]);
    t.shape(format!("{name} faces of the loop"), loop_faces(&mut l), &r["loop_faces"]);
    Ok(())
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn faces_from_their_own_edges() {
    let mut t = Check::new();
    for c in golden("offset3d_inter2d").iter().filter(|c| c["kind"] == "own") {
        let s = read(&c["in"]);
        for (i, (face, r)) in map(&s, ShapeEnum::Face).iter().zip(c["r"].as_array().unwrap()).enumerate() {
            let name = format!("{} face {}", c["name"].as_str().unwrap(), i + 1);
            if let Err(e) = own(&mut t, &name, face, r) {
                t.t.check(format!("{name}: {e}"), &json!("x"), r);
            }
        }
    }
    t.t.finish("faces from their own edges");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn extent_edge() {
    let mut t = Check::new();
    for c in golden("offset3d_inter2d").iter().filter(|c| c["kind"] == "extent") {
        let s = read(&c["in"]);
        for (i, (e, r)) in map(&s, ShapeEnum::Edge).iter().zip(c["r"].as_array().unwrap()).enumerate() {
            let name = format!("{} edge {}", c["name"].as_str().unwrap(), i + 1);
            match inter2d::extent_edge(&topods::edge(e).unwrap(), f(&r[0])) {
                Err(e) => t.t.check(format!("{name}: {e}"), &json!("x"), &r[1]),
                Ok((ok, ne)) => {
                    t.t.check(format!("{name} done"), &json!(i32::from(ok)), &r[1]);
                    t.shape(name, Ok(text(&ne)), &r[2]);
                }
            }
        }
    }
    t.t.finish("extent edge");
}
