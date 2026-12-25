// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepIntCurveSurface_Inter and BRepLProp_SLProps against oracle/classify_inter.cpp: lines, circles and splines
//! through bodies, and the tangents, normals and curvatures of their faces. All numbers are OCCT's to the last bit.
use occt_brepadaptor::BRepAdaptorSurface;
use occt_classify::inter::Inter;
use occt_extrema2::int_cs::TransitionOnCurve;
use occt_geom::{BSplineCurve, Circle, Curve, GeomAdaptorCurve, HCurve, Line, SLProps};
use occt_gp::{Ax1, Ax2, Dir, Pnt};
use occt_testkit::{f, fs, golden, Agreement};
use occt_topo::{top_exp, Face, IndexedMapOfShape, Shape, ShapeEnum, State};

fn dir(a: &Pnt, b: &Pnt) -> Dir {
    Dir::from_xyz(b.xyz() - a.xyz()).unwrap()
}

/// The curve of query `k`, as the oracle makes it.
fn curve(k: usize, c: &[f64]) -> GeomAdaptorCurve {
    let p: Vec<Pnt> = c.chunks(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect();
    let (c, range): (Curve, _) = if k < 12 {
        (Line::new(Ax1::new(p[0], dir(&p[0], &p[1]))).into(), None)
    } else if k < 18 {
        let a = Ax2::new(p[0], dir(&p[0], &p[1]), dir(&p[0], &p[2])).unwrap();
        (Circle::new(a, p[0].distance(&p[2])).unwrap().into(), Some((0., if k % 2 == 1 { 6.2 } else { 2.9 })))
    } else {
        (BSplineCurve::new(p, vec![0., 0.6, 1.], vec![4, 1, 4], 3, false).unwrap().into(), Some((0., 1.)))
    };
    let c = HCurve::new(c);
    match range {
        None => GeomAdaptorCurve::new(&c).unwrap(),
        Some((a, b)) => GeomAdaptorCurve::with_bounds(&c, a, b).unwrap(),
    }
}

fn crossings(s: &Shape, faces: &IndexedMapOfShape, c: &GeomAdaptorCurve, tol: f64) -> Vec<f64> {
    let mut v = Vec::new();
    let mut inter = Inter::new(s, c, tol).unwrap();
    while inter.more() {
        let p = *inter.point().unwrap();
        v.push(faces.find_index(inter.face().unwrap()) as f64);
        v.extend([p.u, p.v, p.w, p.p.x(), p.p.y(), p.p.z()]);
        v.push(match inter.state() {
            State::In => 0.,
            State::Out => 1.,
            State::On => 2.,
            State::Unknown => 3.,
        });
        v.push(match p.trans {
            TransitionOnCurve::Tangent => 0.,
            TransitionOnCurve::In => 1.,
            TransitionOnCurve::Out => 2.,
        });
        inter.next().unwrap();
    }
    v
}

fn properties(face: &Face, u: f64, v: f64, order: i32) -> Vec<f64> {
    let s = BRepAdaptorSurface::new(face, true).unwrap();
    let mut p = SLProps::at(s.transformed(), u, v, order, 1e-7).unwrap();
    let mut x = Vec::new();
    let put = |x: &mut Vec<f64>, d: Dir| x.extend([d.x(), d.y(), d.z()]);
    let is = p.is_tangent_u_defined().unwrap();
    x.push(is.into());
    if is {
        put(&mut x, p.tangent_u().unwrap());
    }
    let is = p.is_tangent_v_defined().unwrap();
    x.push(is.into());
    if is {
        put(&mut x, p.tangent_v().unwrap());
    }
    x.push(p.is_normal_defined().into());
    if p.is_normal_defined() {
        put(&mut x, p.normal().unwrap());
    }
    let is = p.is_curvature_defined().unwrap();
    x.push(is.into());
    if is {
        let c = p.curvatures().unwrap();
        x.extend([c.min, c.max, c.mean, c.gaussian, p.is_umbilic().unwrap().into()]);
        put(&mut x, c.dir_max);
        put(&mut x, c.dir_min);
    }
    x
}

fn compare(name: &str) {
    let mut a = Agreement::default();
    let mut bad = Vec::new();
    let (mut lines, mut points) = (0, 0);
    let mut check = |what: String, ours: Vec<f64>, occt: &[f64]| {
        if ours.len() != occt.len() {
            bad.push(format!("{what}: {} numbers, OCCT {}: {ours:?} {occt:?}", ours.len(), occt.len()));
        } else {
            a.check_all(&what, &ours, occt);
        }
    };
    for c in &golden(name) {
        let body = c["name"].as_str().unwrap();
        let s = occt_topo::brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape;
        let mut faces = IndexedMapOfShape::new();
        top_exp::map_shapes(&s, ShapeEnum::Face, &mut faces);
        for (k, q) in c["q"].as_array().unwrap().iter().enumerate() {
            let ours = crossings(&s, &faces, &curve(k, &fs(&q["c"])), f(&q["t"]));
            points += ours.len() / 9;
            lines += 1;
            check(format!("{body} curve {k}"), ours, &fs(&q["v"]));
        }
        for l in c["l"].as_array().unwrap() {
            let l = fs(l);
            let face = Face::from_shape_unchecked(faces.find_key(l[0] as usize).clone());
            check(format!("{body} face {} at {} {}", l[0], l[1], l[2]), properties(&face, l[1], l[2], l[3] as i32), &l[4..]);
        }
    }
    eprintln!("{name}: {lines} curves, {points} points");
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
    a.assert_within(name, 0);
}

#[test]
fn classify_inter() {
    compare("classify_inter");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn classify_inter_bodies() {
    compare("classify_inter_bodies");
}
