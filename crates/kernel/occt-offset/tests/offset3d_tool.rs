// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Tool` against OCCT (`oracle/offset3d_tool.cpp`): each function with the same arguments. The arguments as
//! they are afterwards and the results have to be the same text.

mod offset3d;

use std::collections::BTreeMap;

use occt_geom::{HSurface, Surface};
use occt_offset::shape_maps::{DataMapOfShapeListOfShape, DataMapOfShapeShape};
use occt_offset::{tool, Analyse, Result};
use occt_testkit::{fs, golden};
use occt_topo::topods::{edge, face, vertex, wire, Iterator as TIterator};
use occt_topo::{Edge, Explorer, Face, MapOfShape, Orientation, Shape, ShapeEnum, State};
use offset3d::{compound, dump, map, read, text, Index};
use serde_json::Value;

fn ints(v: &Value) -> Vec<i64> {
    fs(v).iter().map(|x| *x as i64).collect()
}

fn side(i: i64) -> State {
    if i != 0 {
        State::Out
    } else {
        State::In
    }
}

fn flag(b: bool) -> f64 {
    b as i32 as f64
}

/// OCCT raises the degree of a B-spline surface of degree 1 in place when it makes the surface larger, and with it the
/// surface of the argument. The port leaves the argument alone.
fn changed_in_place(f: &Face) -> bool {
    let s = tool_surface(f);
    let s = match s.as_ref() {
        Surface::Offset(o) => o.basis_surface().clone(),
        _ => s,
    };
    matches!(s.as_ref(), Surface::BSpline(b) if b.u_degree() < 2 || b.v_degree() < 2)
}

fn tool_surface(f: &Face) -> HSurface {
    occt_topo::brep::tool::surface(f).0.unwrap()
}

/// The shapes to compare, and numbers.
fn call(q: &str, s: &[Shape], a: &[f64], i: &[i64]) -> Result<(Vec<Shape>, Vec<f64>)> {
    let f = |k: usize| face(&s[k]).unwrap();
    let e = |k: usize| edge(&s[k]).unwrap();
    let lists = |args: &[Shape], l1: &[Shape], l2: &[Shape]| {
        let mut r = args.to_vec();
        r.push(compound(l1));
        r.push(compound(l2));
        r
    };
    let (mut l1, mut l2) = (Vec::new(), Vec::new());
    let mut v = Vec::new();
    let shapes = match q {
        "bounds" => {
            let an = Analyse::from_shape(&s[0], 0.01)?;
            for x in map(&s[0], ShapeEnum::Face).iter() {
                let (u, v1, v2) = tool::check_bounds(&face(x).unwrap(), &an)?;
                v.extend([flag(u), flag(v1), flag(v2)]);
            }
            vec![]
        }
        "deboucle" => {
            let mut m = MapOfShape::new();
            if i[0] != 0 {
                Explorer::find(&s[0], ShapeEnum::Edge).for_each(|x| {
                    m.add(&x);
                });
            }
            let r = tool::deboucle_3d(&s[0], &m)?;
            if r.is_null() {
                vec![]
            } else {
                vec![r]
            }
        }
        "enlarge" => {
            let b = |k: usize| i[k] != 0;
            let in_place = changed_in_place(&f(0));
            let (changed, bf) =
                tool::enlarge_face(&f(0), b(0), b(1), b(2), b(3), b(4), i[5] as i32, a[0], a[1], a[2], a[3])?;
            v.push(flag(changed));
            if in_place {
                vec![bf.into_shape()]
            } else {
                vec![s[0].clone(), bf.into_shape()]
            }
        }
        "wires" => {
            let ix = Index::new(&s[0]);
            for x in Explorer::find(&s[0], ShapeEnum::Wire) {
                let (mut n1, mut n2) = (DataMapOfShapeShape::new(), DataMapOfShapeShape::new());
                let mut mev = DataMapOfShapeListOfShape::new();
                tool::build_neighbour(&wire(&x).unwrap(), &f(0), &mut n1, &mut n2)?;
                tool::map_vertex_edges(&x, &mut mev)?;
                for y in ix.0.iter() {
                    v.push(n1.seek(y).map_or(-9., |n| ix.of(n) as f64));
                    v.push(n2.seek(y).map_or(-9., |n| ix.of(n) as f64));
                    v.extend(mev.seek(y).into_iter().flatten().map(|z| ix.of(z) as f64));
                }
            }
            vec![]
        }
        "extentface" => {
            let (mut con, mut build) = (DataMapOfShapeShape::new(), DataMapOfShapeShape::new());
            let edges = map(&s[0], ShapeEnum::Edge);
            for (k, n) in i[..i.len() - 1].iter().enumerate() {
                build.bind(edges.find_key(*n as usize), s[k + 1].clone());
            }
            let nf = tool::extent_face(&f(0), &mut con, &mut build, side(i[i.len() - 1]), 1e-6)?;
            let mut r = vec![s[0].clone(), nf.into_shape()];
            r.extend(edges.iter().filter_map(|x| con.seek(x).cloned()));
            r
        }
        "project" => {
            v.push(flag(tool::try_project(&f(0), &f(1), &s[2..3], &mut l1, &mut l2, State::In, 1e-5)?));
            lists(s, &l1, &l2)
        }
        "inter3d" => {
            let (re, rf1, rf2) = if i[1] != 0 { (e(2), f(3), f(4)) } else { (Edge::default(), Face::default(), Face::default()) };
            tool::inter_3d(&f(0), &f(1), &mut l1, &mut l2, side(i[0]), &re, &rf1, &rf2)?;
            lists(&s[..2], &l1, &l2)
        }
        "pipeinter" => {
            tool::pipe_inter(&f(0), &f(1), &mut l1, &mut l2, side(i[0]))?;
            lists(s, &l1, &l2)
        }
        "interorextent" => {
            tool::inter_or_extent(&f(0), &f(1), &mut l1, &mut l2, side(i[0]))?;
            lists(s, &l1, &l2)
        }
        "glue" => {
            let (v1, v2) = (vertex(&s[4]).unwrap(), vertex(&s[5]).unwrap());
            let r = tool::glue(&e(2), &e(3), &v1, &v2, i[0] != 0, &f(0), true, &f(1), true, 1e-7)?;
            if r.is_null() {
                vec![]
            } else {
                vec![r.into_shape(), s[0].clone(), s[1].clone()]
            }
        }
        "inter2d" => {
            tool::inter2d(&f(0), &e(1), &e(2), &mut l1, 1e-6)?;
            lists(s, &l1, &l2)
        }
        "select" => {
            let mut li: Vec<Shape> = TIterator::of(&s[2]).collect();
            tool::select_edge(&f(0), &f(0), &e(1), &mut li)?;
            vec![li[0].clone()]
        }
        "extentedge" => vec![tool::extent_edge(&f(0), &f(0), &e(2))?.into_shape(), s[0].clone()],
        "vertexonedge" => {
            let x = vertex(&s[0]).unwrap();
            v.push(flag(tool::project_vertex_on_edge(&x, &e(1), 1e-6)?));
            v.push(flag(tool::try_parameter(&e(2), &x, &e(2), 1e-6)?));
            s.to_vec()
        }
        _ => panic!("{q}"),
    };
    Ok((shapes, v))
}

fn run(name: &str) {
    let only = std::env::var("OCCT_CASE").ok();
    let mut count: BTreeMap<String, [usize; 2]> = BTreeMap::new();
    let mut fails = Vec::new();
    for (k, c) in golden(name).iter().enumerate() {
        let q = c["q"].as_str().unwrap();
        if only.as_ref().is_some_and(|o| o.parse() != Ok(k) && o != q) {
            continue;
        }
        let args: Vec<Shape> = TIterator::of(&read(&c["in"])).collect();
        let r = std::panic::catch_unwind(|| call(q, &args, &fs(&c["a"]), &ints(&c["i"])))
            .unwrap_or(Err(occt_offset::Error::NotDone("panic")));
        let (port, v) = match &r {
            Ok((s, v)) => (text(&compound(s)), v.clone()),
            Err(_) => ("x".to_string(), vec![]),
        };
        let occt = c["out"].as_str().unwrap();
        let n = count.entry(q.to_string()).or_default();
        n[1] += 1;
        if port == occt && v == fs(&c["v"]) {
            n[0] += 1;
            continue;
        }
        let why = match r {
            Err(e) => format!("{e}"),
            Ok(_) if occt == "x" => "OCCT throws".to_string(),
            Ok(_) if port == occt => format!("{v:?} instead of {}", c["v"]),
            Ok(_) => {
                let r = occt_shapediff::compare_texts(occt, &port, &occt_shapediff::Options::default()).unwrap();
                let d: Vec<String> = r.first(2).iter().chain(r.largest(1).iter()).map(|d| d.line()).collect();
                format!("{:?} {d:?}", r.verdict)
            }
        };
        dump(&format!("tool_{k}"), &port, occt);
        fails.push(format!("case {k} {q} {} {}: {why}", c["name"], c["i"]));
    }
    for (q, [same, all]) in &count {
        println!("{q}: {same} of {all} agree");
    }
    for f in fails.iter().take(600) {
        println!("  {}", f.chars().take(900).collect::<String>());
    }
    assert!(fails.is_empty(), "{} differ", fails.len());
}

#[test]
fn some_calls() {
    run("offset3d_tool_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_calls() {
    run("offset3d_tool");
}

/// A vertex keeps its orientation: the helpers of the tool only change what lies behind it.
#[test]
fn edge_vertices() {
    let b = occt_topo::Builder;
    let e = b.make_edge_empty();
    let v = [0., 1.].map(|x| b.make_vertex(&occt_gp::Pnt::new(x, 0., 0.), 1e-7));
    b.add(&e, &v[0].oriented(Orientation::Forward)).unwrap();
    b.add(&e, &v[1].oriented(Orientation::Reversed)).unwrap();
    let (first, last) = tool::edge_vertices(&e);
    assert!(first.is_same(&v[0]) && last.is_same(&v[1]));
    let (first, last) = tool::edge_vertices(&e.reversed());
    assert!(first.is_same(&v[1]) && last.is_same(&v[0]));
}
