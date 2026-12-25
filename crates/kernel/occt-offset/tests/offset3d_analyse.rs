// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Analyse`, `ChFi3d::DefineConnectType`, `ChFi3d::IsTangentFaces` and `LocalAnalysis_SurfaceContinuity`
//! against OCCT (`oracle/offset3d_analyse.cpp`).

mod offset3d;

use occt_brepbuilder2::local_analysis::{Limits, SurfaceContinuity};
use occt_fillet::chfi3d::ch_fi3d;
use occt_geom::Shape as Cont;
use occt_offset::shape_maps::DataMapOfShapeReal;
use occt_offset::{Analyse, TypeOfConcavity};
use occt_testkit::golden;
use occt_topo::brep::tool as bt;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{top_exp, topods, Explorer, IndexedDataMapOfShapeListOfShape, Shape, ShapeEnum};
use offset3d::{compound, dump, map, nums, read, text, Index, Tally};
use serde_json::{json, Value};

const TYPES: [TypeOfConcavity; 6] = [
    TypeOfConcavity::Concave,
    TypeOfConcavity::Convex,
    TypeOfConcavity::Tangential,
    TypeOfConcavity::FreeBound,
    TypeOfConcavity::Other,
    TypeOfConcavity::Mixed,
];

fn intervals(a: &Analyse, e: &Shape) -> Value {
    let l = a.edge_type(&topods::edge(e).unwrap()).unwrap();
    let number = |t| TYPES.iter().position(|x| *x == t).unwrap() as f64;
    Value::Array(l.iter().map(|i| nums(&[i.first(), i.last(), number(i.kind())])).collect())
}

fn or_x<T>(r: Result<T, occt_offset::Error>, f: impl Fn(T) -> Value) -> Value {
    r.map_or(json!("x"), f)
}

fn analysis(t: &mut Tally, name: &str, s: &Shape, c: &Value) {
    let ix = Index::new(s);
    let a = Analyse::from_shape(s, 0.01).unwrap();
    let es = map(s, ShapeEnum::Edge);
    let vs = map(s, ShapeEnum::Vertex);
    let fs = map(s, ShapeEnum::Face);
    t.check(format!("{name} edges"), &Value::Array(es.iter().map(|e| intervals(&a, e)).collect()), &c["edges"]);
    let anc = es.iter().chain(vs.iter()).map(|x| or_x(a.ancestors(x), |l| ix.list(l))).collect();
    t.check(format!("{name} ancestors"), &Value::Array(anc), &c["anc"]);

    let mut of = Vec::new();
    for v in vs.iter() {
        let v = topods::vertex(v).unwrap();
        for ty in TYPES {
            let mut l = Vec::new();
            a.edges_of_vertex(&v, ty, &mut l).unwrap();
            of.push(ix.list(&l));
        }
        for e in a.ancestors(&v).unwrap() {
            let mut l = Vec::new();
            let r = a.tangent_edges(&topods::edge(e).unwrap(), &v, &mut l);
            of.push(or_x(r, |()| ix.list(&l)));
        }
    }
    t.check(format!("{name} edges of vertices"), &Value::Array(of), &c["of"]);

    let mut faces = Vec::new();
    for f in fs.iter() {
        for ty in TYPES {
            let mut l = Vec::new();
            a.edges_of_face(&topods::face(f).unwrap(), ty, &mut l).unwrap();
            faces.push(ix.list(&l));
        }
        faces.push(a.descendants(f, false).map_or(Value::Null, |l| ix.list(&l)));
    }
    t.check(format!("{name} edges of faces"), &Value::Array(faces), &c["faces"]);

    let groups = |l: &[Shape]| -> Value {
        l.iter().map(|g| ix.list(&TIterator::of(g).collect::<Vec<_>>())).collect::<Vec<_>>().into()
    };
    let mut explode = Vec::new();
    let mut l = Vec::new();
    for ty in TYPES {
        a.explode(&mut l, ty).unwrap();
        explode.push(groups(&l));
    }
    a.explode_two(&mut l, TypeOfConcavity::Tangential, TypeOfConcavity::Convex).unwrap();
    explode.push(groups(&l));
    t.check(format!("{name} explode"), &Value::Array(explode), &c["explode"]);
}

fn connections(t: &mut Tally, name: &str, s: &Shape, c: &Value) {
    let mut m = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(s, ShapeEnum::Edge, ShapeEnum::Face, &mut m);
    for r in c["conn"].as_array().unwrap() {
        let i = r[0].as_u64().unwrap() as usize;
        let e = topods::edge(m.find_key(i)).unwrap();
        let l = m.find_from_index(i);
        let (f1, f2) = (topods::face(&l[0]).unwrap(), topods::face(&l[1]).unwrap());
        let mut row = vec![json!(i)];
        for correct in [false, true] {
            row.push(or_x(ch_fi3d::define_connect_type(&e, &f1, &f2, 0.001, correct).map_err(Into::into), |ty| {
                json!(TYPES.iter().position(|x| *x == ty))
            }));
        }
        for order in [Cont::G1, Cont::G2] {
            row.push(or_x(ch_fi3d::is_tangent_faces(&e, &f1, &f2, order).map_err(Into::into), |b| json!(i32::from(b))));
        }
        let c1 = bt::curve_on_surface(&e, &f1).0.unwrap();
        let (c2, first, last, _) = bt::curve_on_surface(&e, &f2);
        let c2 = c2.unwrap();
        let s1 = bt::surface_transformed(&f1).unwrap().unwrap();
        let s2 = bt::surface_transformed(&f2).unwrap().unwrap();
        let limits = Limits { eps_c1: 0.1, eps_c2: 0.1, eps_g1: 0.1, ..Limits::default() };
        for p in [0.0, 0.3, 1.0] {
            for order in [Cont::C0, Cont::G1, Cont::C1, Cont::G2, Cont::C2] {
                let u = first + p * (last - first);
                let a = SurfaceContinuity::on_curves(&c1, &c2, u, &s1, &s2, order, limits);
                let values = |a: SurfaceContinuity| -> occt_brepbuilder2::Result<Value> {
                    let b = |x: bool| f64::from(i32::from(x));
                    Ok(nums(&[
                        a.c0_value()?,
                        a.c1u_angle()?,
                        a.c1v_angle()?,
                        a.c2u_angle()?,
                        a.c2v_angle()?,
                        a.g1_angle()?,
                        a.c1u_ratio()?,
                        a.c2u_ratio()?,
                        a.c1v_ratio()?,
                        a.c2v_ratio()?,
                        a.g2_curvature_gap()?,
                        b(a.is_c0()?),
                        b(a.is_c1()?),
                        b(a.is_c2()?),
                        b(a.is_g1()?),
                        b(a.is_g2()?),
                    ]))
                };
                row.push(match a {
                    Ok(a) if a.is_done() => values(a).unwrap_or(json!("x")),
                    Ok(_) => json!(-1),
                    Err(_) => json!("x"),
                });
            }
        }
        for (k, (port, occt)) in row.iter().zip(r.as_array().unwrap()).enumerate() {
            t.check(format!("{name} connection of edge {i}, value {k}"), port, occt);
        }
    }
}

fn with_offsets(t: &mut Tally, name: &str, s: &Shape, c: &Value) {
    let ix = Index::new(s);
    let es = map(s, ShapeEnum::Edge);
    let fs = map(s, ShapeEnum::Face);
    for o in c["off"].as_array().unwrap() {
        let k = o["k"].as_i64().unwrap();
        let name = format!("{name} offsets {k}");
        let mut m = DataMapOfShapeReal::new();
        for (f, v) in fs.iter().zip(o["v"].as_array().unwrap()) {
            let v = v.as_f64().unwrap();
            if v != 0.0 {
                m.bind(f, if k == 2 { -0.5 * v } else { 0.5 * v });
            }
        }
        let mut a = Analyse::new();
        a.set_offset_value(1.0);
        a.set_face_offset_map(&m);
        if let Err(e) = a.perform(s, 0.01) {
            t.check(format!("{name}: {e}"), &json!("x"), &o["r"]);
            continue;
        }
        let r = &o["r"];
        let new_faces = text(&compound(a.new_faces()));
        if json!(new_faces) != r["new"] {
            dump(&name.replace(' ', "_"), &new_faces, r["new"].as_str().unwrap());
        }
        t.check(format!("{name} new faces"), &json!(new_faces), &r["new"]);
        t.check(format!("{name} edges"), &Value::Array(es.iter().map(|e| intervals(&a, e)).collect()), &r["edges"]);
        let generated = |x: &Shape| {
            let g = a.generated(x);
            json!(if g.is_null() { -1 } else { g.shape_type() as i32 * 4 + g.orientation() as i32 })
        };
        t.check(format!("{name} generated"), &Value::Array(ix.0.iter().map(generated).collect()), &r["gen"]);
        let mut rep = Vec::new();
        for f in fs.iter() {
            for e in Explorer::find(f, ShapeEnum::Edge) {
                let e = a.edge_replacement(&topods::face(f).unwrap(), &topods::edge(&e).unwrap()).unwrap();
                rep.push(json!(if ix.of(&e) == -2 { e.orientation() as i64 - 8 } else { ix.of(&e) }));
            }
        }
        t.check(format!("{name} replacement"), &Value::Array(rep), &r["rep"]);
        let anc = |x: &Shape| if a.has_ancestor(x) { ix.list(a.ancestors(x).unwrap()) } else { Value::Null };
        t.check(format!("{name} ancestors"), &Value::Array(ix.0.iter().map(anc).collect()), &r["anc"]);
    }
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn analyse() {
    let mut t = Tally::default();
    for c in golden("offset3d_analyse") {
        let name = c["name"].as_str().unwrap();
        let s = read(&c["in"]);
        connections(&mut t, name, &s, &c);
        analysis(&mut t, name, &s, &c);
        with_offsets(&mut t, name, &s, &c);
    }
    t.finish("offset3d_analyse");
}
