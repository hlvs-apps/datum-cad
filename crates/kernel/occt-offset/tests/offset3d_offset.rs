// NOTE from the main agent (delete this line, do not commit it): 03:36 all_calls held 37 GB and nearly took down the machine; two runs were killed. One call allocates without end (about 160 MB/s). Find it before you run all_calls again: print each case before its call and start the program with `prlimit --as=8000000000`. Then compare that loop with the C++ and see whether a limit is missing in the port.
// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Offset` and `BRepOffset` against OCCT (`oracle/offset3d_offset.cpp`).

mod offset3d;
mod offset3d_calls;

use occt_offset::shape_maps::DataMapOfShapeShape;
use occt_offset::{brep_offset, JoinType, Offset, Result};
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::topods::{edge, face, vertex};
use occt_topo::{top_exp, Builder, Edge, IndexedMapOfShape, Shape, ShapeEnum};
use offset3d::map;
use offset3d_calls::{flag, run};

/// The offset face, the images of all subshapes of the initial shape that can have one, and the status.
fn images(o: &Offset, of: &Shape, status: bool, r: &mut Vec<Shape>, v: &mut Vec<f64>) -> Result<()> {
    r.push(o.face().as_shape().clone());
    if status {
        v.push(o.status() as i32 as f64);
    }
    let kind = if of.shape_type() == ShapeEnum::Face { ShapeEnum::Edge } else { ShapeEnum::Vertex };
    for s in map(of, kind).iter() {
        let image = o.generated(s)?;
        v.push(flag(image.is_null()));
        if !image.is_null() {
            r.push(image);
        }
    }
    Ok(())
}

fn join(i: i64) -> JoinType {
    if i == 0 {
        JoinType::Arc
    } else {
        JoinType::Intersection
    }
}

fn call(q: &str, s: &[Shape], a: &[f64], i: &[i64]) -> Result<(Vec<Shape>, Vec<f64>)> {
    let f = |k: usize| face(&s[k]).unwrap();
    let e = |k: usize| edge(&s[k]).unwrap();
    let mut o = Offset::new();
    let mut r = s.to_vec();
    let mut v = Vec::new();
    let new_face = |surface| vec![Builder.make_face(Some(surface), 1e-7).into_shape()];
    match q {
        "face" => {
            o.init_face(&f(0), a[0], i[0] != 0, join(i[1]))?;
            images(&o, &s[0], true, &mut r, &mut v)?;
        }
        "created" => {
            let mut all = IndexedMapOfShape::new();
            top_exp::map_shapes_all(&s[0], &mut all, true, true);
            let mut created = DataMapOfShapeShape::new();
            for (k, n) in i[2..].iter().enumerate() {
                created.bind(all.find_key(*n as usize), s[k + 1].clone());
            }
            o.init_face_with_created(&f(0), a[0], &created, i[0] != 0, join(i[1]))?;
            images(&o, &s[0], true, &mut r, &mut v)?;
        }
        "pipe" => {
            let (first, last) = (i[0] != 0, i[1] != 0);
            let conti = [Continuity::C1, Continuity::C2, Continuity::C0][i[3] as usize];
            if !first && !last {
                o.init_edge(&e(0), &e(1), &e(2), a[0], i[2] != 0, a[1], conti)?;
            } else {
                let given = |there: bool, k: usize| if there { e(k) } else { Edge::default() };
                let (e3, e4) = (given(first, 3), given(last, 4));
                o.init_edge_between(&e(0), &e(1), &e(2), a[0], &e3, &e4, i[2] != 0, a[1], conti)?;
            }
            images(&o, &s[0], true, &mut r, &mut v)?;
        }
        "sphere" => {
            o.init_vertex(&vertex(&s[0]).unwrap(), &s[1..], a[0], i[0] != 0, a[1], Continuity::C1)?;
            r.push(o.face().as_shape().clone());
            v.push(o.status() as i32 as f64);
        }
        "free" => {
            o.init_free_edge(&e(0), a[0])?;
            images(&o, &s[0], false, &mut r, &mut v)?;
        }
        "surface" => {
            let (surface, status) = brep_offset::surface(&bt::surface_transformed(&f(0))?.unwrap(), a[0], i[0] != 0)?;
            v.push(status as i32 as f64);
            r = new_face(surface);
        }
        "collapse" => {
            let surface = bt::surface(&f(0)).0.unwrap();
            r = new_face(brep_offset::collapse_singularities(&surface, &f(0), a[0]));
        }
        _ => panic!("{q}"),
    }
    Ok((r, v))
}

#[test]
fn some_calls() {
    run("offset3d_offset_small", call);
}

/// Random faces (`oracle/offset3d_random.cpp`).
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn random_calls() {
    run("offset3d_random_offset", call);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_calls() {
    run("offset3d_offset", call);
}

/// Faces on surfaces with sides that are points, closed or infinite.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn sides() {
    run("offset3d_sides_offset", call);
}
