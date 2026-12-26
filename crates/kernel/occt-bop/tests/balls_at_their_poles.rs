// Written for datum since 2026-12-25, not a part of Open CASCADE Technology: see NOTICE.
//! A ball that is cut by a plane or by another ball, beside and through its poles: what crosses there are circles, and the edges of
//! the bodies are these circles, as many as OCCT 8.0.2 makes.
use std::f64::consts::PI;

use occt_bop::{BooleanOperation, Operation};
use occt_geom::Curve;
use occt_gp::{Ax2, Dir, Pnt};
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_testkit::golden;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::map_shapes;
use occt_topo::{Edge, IndexedMapOfShape, Shape, ShapeEnum};

fn boolean(a: &Shape, b: &Shape, op: Operation) -> Result<Shape, String> {
    let mut o = BooleanOperation::new();
    o.set_operation(op);
    o.set_arguments(vec![a.clone()]);
    o.set_tools(vec![b.clone()]);
    o.set_run_parallel(false);
    o.build();
    if o.has_errors() { Err(format!("{:?}", o.report())) } else { Ok(o.shape().clone()) }
}

fn volume(s: &Shape) -> f64 {
    occt_gprop::volume_properties_eps(s, 1e-4, false, false).unwrap().0.mass()
}

#[test]
fn circles_as_many_as_in_occt() {
    let mut wrong = Vec::new();
    for (n, c) in golden("bop_balls_at_their_poles").iter().enumerate() {
        let f = |k: &str| c[k].as_f64().unwrap();
        let v = |k: &str| -> [f64; 3] { std::array::from_fn(|i| c[k][i].as_f64().unwrap()) };
        let [x, y, z] = v("at");
        let (r, at) = (f("r"), Pnt::new(x, y, z));
        let ball = MakeOneAxis::sphere(r).solid().unwrap().into_shape();
        let other = if c.get("s").is_some() {
            MakeOneAxis::sphere_center(at, f("s")).solid().unwrap().into_shape()
        } else {
            let [n, x] = ["n", "x"].map(|k| v(k)).map(|[x, y, z]| Dir::new(x, y, z).unwrap());
            MakeBox::from_axes(Ax2::new(at, n, x).unwrap(), 6.0 * r, 6.0 * r, 6.0 * r).solid().unwrap().into_shape()
        };
        let (common, rest) = match (boolean(&ball, &other, Operation::Common), boolean(&ball, &other, Operation::Cut)) {
            (Ok(common), Ok(rest)) => (common, rest),
            (a, b) => {
                wrong.push(format!("{n}: {:?} {:?}, occt {c}", a.err(), b.err()));
                continue;
            }
        };
        let (mut circles, mut others, mut poles, mut tol) = (0, 0, 0, 0.0f64);
        let mut edges = IndexedMapOfShape::default();
        map_shapes(&common, ShapeEnum::Edge, &mut edges);
        for e in edges.iter() {
            let e = Edge::from_shape_unchecked(e.clone());
            if bt::degenerated(&e) {
                poles += 1;
                continue;
            }
            tol = tol.max(bt::tolerance_edge(&e));
            let curve = bt::curve(&e).0.unwrap();
            let curve = if let Curve::Trimmed(t) = &*curve { t.basis_curve().clone() } else { curve };
            if matches!(*curve, Curve::Circle(_)) { circles += 1 } else { others += 1 }
        }
        let whole = if c.get("s").is_some() {
            let (s, d) = (f("s"), at.distance(&Pnt::new(0.0, 0.0, 0.0)));
            PI * (r + s - d).powi(2) * (d * d + 2.0 * d * (r + s) - 3.0 * (r - s).powi(2)) / (12.0 * d)
        } else {
            let [a, b, c] = v("n");
            let height = r - (x * a + y * b + z * c);
            PI * height * height * (r - height / 3.0)
        };
        let got = volume(&common);
        let cut = volume(&rest);
        let all = 4.0 / 3.0 * PI * r.powi(3);
        let want = ["circles", "others", "poles"].map(|k| c[k].as_u64().unwrap());
        // Where the circle passes a pole by more than the tolerance, OCCT's curve on the ball may go through the pole all the same. Then its
        // body is empty, or has a corner in the pole.
        let axis = f64::copysign(r, if n % 2 == 0 { -1.0 } else { 1.0 });
        let aside = if c.get("s").is_some() {
            (at.distance(&Pnt::new(0.0, 0.0, axis)) - f("s")).abs()
        } else {
            let [a, b, c] = v("n");
            ((x * a + y * b + (z - axis) * c) / a.hypot(b)).abs()
        };
        let same = [circles, others, poles] == want && tol <= 1.5 * f("tol").max(1e-7);
        if others > 0 || !same && !(aside > 2e-7 && (f("tol") > aside || want == [0; 3])) || (got - whole).abs() > 1e-3 || (got + cut - all).abs() > 1e-3 {
            wrong.push(format!("{n}: {circles} {others} {poles} {tol:.2e} {got} {}, {whole}, occt {want:?} {:.2e}", got + cut - all, f("tol")));
        }
    }
    assert!(wrong.is_empty(), "{}: {wrong:#?}", wrong.len());
}
