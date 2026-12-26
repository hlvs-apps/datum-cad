// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MakePipe` and `BRepFill_Pipe` against `oracle/brepfill_pipe.cpp`.

pub mod common;

use std::sync::Arc;

use common::{check_valid, compare_shape, count, selected, shape, sub_shape, wire, Tally};
use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepfill::api::MakePipe;
use occt_brepfill::{Result, TrihedronKind};
use occt_geom::{BSplineCurve, Curve, GeomCurve, Surface};
use occt_gp::{Ax2, Circ, Dir, Pnt};
use occt_testkit::f;
use occt_topo::top_abs::ShapeEnum;
use occt_topo::topods::{self, Shape};
use serde_json::Value;

const RAISED: &str = "raised";

/// One answer of the history: a shape, none, or an exception.
fn same(t: &mut Tally, name: &str, what: &str, got: Result<Shape>, want: &Value) {
    match (got, want.as_str()) {
        (Err(_), Some(RAISED)) => {}
        (Ok(s), None) if s.is_null() => {}
        (Ok(s), Some(w)) if w != RAISED && !s.is_null() => t.add(name, what, compare_shape(&format!("{name}.{what}").replace(' ', "-"), &s, w)),
        (g, w) => t.fail(name, what, &format!("{:?}, OCCT {:?}", g.map(|s| if s.is_null() { "null" } else { "a shape" }), w.map(|w| &w[..w.len().min(8)]))),
    }
}

pub fn run(c: &Value, t: &mut Tally) -> Result<()> {
    let name = c["name"].as_str().unwrap();
    let (spine, profile) = (wire(&c["spine"]), shape(&c["profile"]));
    let kind = match c["mode"].as_i64().unwrap() {
        -1 => None,
        0 => Some(TrihedronKind::CorrectedFrenet),
        2 => Some(TrihedronKind::Frenet),
        9 => Some(TrihedronKind::DiscreteTrihedron),
        m => panic!("mode {m}"),
    };
    let mk = match kind {
        None => MakePipe::new(&spine, &profile)?,
        Some(m) => MakePipe::with_mode(&spine, &profile, m, c["c1"].as_bool().unwrap())?,
    };
    if c["done"].as_bool() != Some(mk.is_done()) {
        t.fail(name, "outcome", &format!("done {}, OCCT {}", mk.is_done(), c["done"]));
    }
    if !mk.is_done() {
        t.cases += 1;
        t.text += 1;
        return Ok(());
    }
    if mk.error_on_surface() != f(&c["err"]) {
        println!("{name}: error on surface {:e}, OCCT {:e}", mk.error_on_surface(), f(&c["err"]));
    }
    same(t, name, "shape", Ok(mk.shape().clone()), &c["shape"]);
    same(t, name, "first", Ok(mk.first_shape().clone()), &c["first"]);
    same(t, name, "last", Ok(mk.last_shape().clone()), &c["last"]);
    let Some(gen) = c.get("generated").and_then(Value::as_array) else {
        check_valid(t, name, "shape", mk.shape(), &c["valid"]);
        return Ok(());
    };

    let mut gen = gen.iter().enumerate();
    for kind in [ShapeEnum::Vertex, ShapeEnum::Edge, ShapeEnum::Face] {
        for of in [spine.as_shape(), &profile] {
            for i in 1..=count(of, kind) {
                let (k, want) = gen.next().unwrap();
                let (got, want) = (mk.generated(&sub_shape(of, kind, i)), want.as_array().unwrap());
                if got.len() != want.len() {
                    t.fail(name, &format!("generated {k}"), &format!("{} shapes, OCCT {}", got.len(), want.len()));
                }
                for (g, w) in got.iter().zip(want) {
                    same(t, name, &format!("generated {k}"), Ok(g.clone()), w);
                }
            }
        }
    }
    let mut pairs = c["pairs"].as_array().unwrap().iter().enumerate();
    for i in 1..=count(&spine, ShapeEnum::Edge) {
        let e = sub_shape(&spine, ShapeEnum::Edge, i);
        for kind in [ShapeEnum::Edge, ShapeEnum::Vertex] {
            for j in 1..=count(&profile, kind) {
                if let Some((k, want)) = pairs.next() {
                    same(t, name, &format!("pair {k}"), mk.generated_pair(&e, &sub_shape(&profile, kind, j)), want);
                }
            }
        }
    }
    for (k, want) in c["sections"].as_array().unwrap().iter().enumerate() {
        let v = topods::vertex(&sub_shape(&spine, ShapeEnum::Vertex, k + 1))?;
        same(t, name, &format!("section {k}"), mk.pipe().section(&v), want);
    }
    if !mk.shape().is_null() {
        check_valid(t, name, "shape", mk.shape(), &c["valid"]);
    }
    let mut pipe = mk.into_pipe();
    same(t, name, "line", pipe.pipe_line(&Pnt::new(0.7, 0.4, 0.0)).map(|w| w.into_shape()), &c["line"]);
    Ok(())
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn every_profile() {
    let mut t = Tally::default();
    for c in occt_testkit::golden("brepfill_pipe") {
        let name = c["name"].as_str().unwrap();
        if !selected(name) {
            continue;
        }
        match (run(&c, &mut t), c.get("error").and_then(Value::as_str)) {
            (Ok(()), None) => {}
            // OCCT raises when a result that is not done is asked for.
            (Ok(()), Some(_)) if c["done"].as_bool() == Some(false) => {}
            (Ok(()), Some(w)) => t.fail(name, "outcome", &format!("no error, OCCT: {w}")),
            (Err(e), Some(_)) if !e.to_string().contains("NotImplemented") => {
                println!("{name}: refused, {e}");
                t.cases += 1;
                t.text += 1;
            }
            (Err(e), _) => t.fail(name, "error", &e.to_string()),
        }
    }
    t.print();
    assert!(t.bad.is_empty());
}

/// A ring along a spline of a high degree, which is smooth at its knots: OCCT approximates the wall over all of the spline
/// and cuts it in halves where that is not near enough. One of degree 3 it cuts at each knot. The knots are OCCT 8.0.2's.
#[test]
fn a_sweep_over_a_smooth_spline_has_the_pieces_of_occt() {
    const SPANS: i32 = 7;
    let every = [0., 1., 1.050_643_503_209_871_3, 2., 3., 4., 5., 6., 7.];
    let halves = [0., 0.875, 1.75, 3.5, 5.25, 6.125, 7.];
    for (degree, want) in [(3, &every[..]), (5, &halves[..])] {
        let pole = |k: i32| {
            let k = f64::from(k);
            Pnt::new(30. * (0.1 * k).cos(), 30. * (0.1 * k).sin(), 0.1 * k * k)
        };
        let mults = (0..=SPANS).map(|k| if k % SPANS == 0 { degree + 1 } else { 1 }).collect();
        let knots = (0..=SPANS).map(f64::from).collect();
        let path = BSplineCurve::new((0..SPANS + degree).map(pole).collect(), knots, mults, degree, false).unwrap();
        let path = Arc::new(Curve::from(path));
        let start = path.d1(0.).unwrap();
        let ring = Circ::new(Ax2::from_pnt_dir(start.p, Dir::from_vec(start.d1).unwrap()), 1.).unwrap();
        let wire_of = |curve| {
            let edge = MakeEdge::curve(&curve).unwrap().edge().unwrap().clone();
            MakeWire::from_edges(&[edge]).unwrap().wire().unwrap().clone()
        };
        let ring = wire_of(MakeEdge::circle(&ring));
        let pipe = MakePipe::new(&wire_of(path), ring.as_shape()).unwrap();
        let wall = topods::Face::from_shape_unchecked(sub_shape(pipe.shape(), ShapeEnum::Face, 1));
        let wall = occt_topo::brep::tool::surface_transformed(&wall).unwrap().unwrap();
        let Surface::BSpline(wall) = &*wall else { panic!("no spline") };
        let same = wall.v_knots().len() == want.len() && wall.v_knots().iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-9);
        assert!(same, "degree {degree}: {:?}", wall.v_knots());
    }
}
