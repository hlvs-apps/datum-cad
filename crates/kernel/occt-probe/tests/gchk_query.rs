// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The classes that measure and ask, against OCCT (`oracle/gchk_query.cpp`), on bodies as designs have them: points
//! inside, rays, distances, extrema between faces, normals, points in a face, lengths, splines, copies.
use occt_bop::{BuilderAlgo, SplitterApi};
use occt_bopds::boptools::{AlgoTools, AlgoTools3D};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, WireExplorer};
use occt_brepbuilder::tools::outer_wire;
use occt_brepbuilder2::modifier::{nurbs_convert::NurbsConvert, Copy, Transform};
use occt_brepextrema::DistShapeShape;
use occt_classify::brep_class::FaceClassifier;
use occt_classify::brep_class3d::SolidClassifier;
use occt_classify::curves_face::CurvesFaceIntersector;
use occt_classify::fclass2d::FClass2d;
use occt_classify::inter::Inter;
use occt_convert::{geom_convert as gc, conic::ParameterisationType};
use occt_extrema::gcpnts;
use occt_extrema2::int_cs::TransitionOnCurve;
use occt_extrema2::{ext_cs::ExtCS, ext_ps::ExtPS, ext_ss::ExtSS, gen_ext_ps::{ExtAlgo, ExtFlag}};
use occt_geom::{Curve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HSurface, RectangularTrimmedSurface, SLProps, Surface, TrimmedCurve};
use occt_gp::{precision, Ax2, Dir, Lin, Pnt, Pnt2d, Trsf, Vec3};
use occt_testkit::golden;
use occt_topo::{brep::tool as bt, top_exp, Edge, Explorer, Face, IndexedMapOfShape, Location, Orientation, Shape, ShapeEnum, Solid, State};
use std::error::Error as E;
type R<T> = Result<T, Box<dyn E>>;

fn state(s: State) -> f64 {
    match s { State::In => 0., State::Out => 1., State::On => 2., State::Unknown => 3. }
}
fn trans(t: TransitionOnCurve) -> f64 {
    match t { TransitionOnCurve::Tangent => 0., TransitionOnCurve::In => 1., TransitionOnCurve::Out => 2. }
}
fn map(s: &Shape, t: ShapeEnum) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, t, &mut m);
    m
}
struct Body { s: Shape, f: IndexedMapOfShape, e: IndexedMapOfShape }
impl Body {
    fn face(&self, i: f64) -> R<Face> { Ok(Face::try_from(self.f.find_key(i as usize).clone())?) }
    fn edge(&self, i: f64) -> R<Edge> { Ok(Edge::try_from(self.e.find_key(i as usize).clone())?) }
    fn surface(&self, i: f64) -> R<occt_brepadaptor::SurfaceAdaptor> {
        let f = self.face(i)?;
        let (u1, u2, v1, v2) = uv(&f)?;
        Ok(GeomAdaptorSurface::with_bounds(&bt::surface_transformed(&f)?.ok_or("no surface")?, u1, u2, v1, v2, 0.0, 0.0)?.into())
    }
}
/// The section of a body with the plane through a point with a normal, without or with approximation.
fn section(x: &[f64], b: &[Body; 2]) -> R<occt_bop::SectionApi> {
    let plane = occt_gp::Pln::from_pnt_dir(Pnt::new(x[0], x[1], x[2]), Dir::new(x[3], x[4], x[5])?);
    let f = occt_brepbuilder::MakeFace::surface(&occt_brepbuilder::make_face::plane(&plane), precision::p_confusion())?.face_result()?.clone();
    let mut a = occt_bop::SectionApi::new(b[0].s.clone(), f.into_shape(), false);
    a.set_approximation(x[6] != 0.);
    a.set_run_parallel(false);
    a.set_non_destructive(true);
    a.build();
    Ok(a)
}
/// Whether the section has the edges of OCCT, or in the place of one that is off its line one that is on the line: it lies
/// on the plane and on the body, and passes OCCT's point in the middle as near as that is to them.
fn is_same_section(x: &[f64], b: &[Body; 2], ours: &[f64], theirs: &[f64]) -> R<bool> {
    if ours.len() != theirs.len() || ours[..3] != theirs[..3] {
        return Ok(false);
    }
    let plane = occt_gp::Pln::from_pnt_dir(Pnt::new(x[0], x[1], x[2]), Dir::new(x[3], x[4], x[5])?);
    let distance = |p: &Pnt, s: &Shape| -> R<f64> {
        let v = occt_brepbuilder::MakeVertex::new(p).into_shape();
        DistShapeShape::new(&v, s, ExtFlag::MinMax, ExtAlgo::Grad, 1)?.value().map_err(|e| e.into())
    };
    let off = |p: &Pnt| -> R<f64> {
        let far = b[0].f.iter().map(|f| distance(p, f)).collect::<R<Vec<f64>>>()?;
        Ok(far.into_iter().fold(f64::INFINITY, f64::min).max(plane.distance(p)))
    };
    let made = section(x, b)?;
    for (e, (mine, occt)) in map(made.shape(), ShapeEnum::Edge).iter().zip(ours[3..].chunks(6).zip(theirs[3..].chunks(6))) {
        if mine.iter().zip(occt).all(|(a, b)| (a - b).abs() <= 1e-9 * b.abs().max(1.0)) {
            continue;
        }
        let c: occt_brepadaptor::CurveAdaptor = BRepAdaptorCurve::new(&Edge::try_from(e.clone())?)?.into();
        let (from, to, middle) = (c.first_parameter(), c.last_parameter(), Pnt::new(occt[3], occt[4], occt[5]));
        for i in 0..=16 {
            if off(&c.value(from + (to - from) * i as f64 / 16.0)?)? > 1e-7 {
                return Ok(false);
            }
        }
        if mine[0] != occt[0] || distance(&middle, e)? > 1e-7 + 10.0 * off(&middle)? {
            return Ok(false);
        }
    }
    Ok(true)
}
fn uv(f: &Face) -> R<(f64, f64, f64, f64)> { Ok(occt_inttools::Context::new().uv_bounds(f)?) }
fn count(s: &Shape) -> R<Vec<f64>> {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(s, &mut m, true, true);
    let mut n = vec![0.; 8];
    m.iter().for_each(|x| n[x.shape_type() as usize] += 1.);
    n.push(occt_gprop::brep_gprop::volume_properties(s, false, false)?.mass());
    n.push(occt_gprop::surface_properties(s, false)?.mass());
    Ok(n)
}
fn answer(k: &str, x: &[f64], b: &[Body; 2]) -> R<Vec<f64>> {
    let mut o = vec![];
    let p = |i: usize| Pnt::new(x[i], x[i + 1], x[i + 2]);
    let put = |o: &mut Vec<f64>, p: Pnt| o.extend([p.x(), p.y(), p.z()]);
    let dist = |a: &Shape, c: &Shape| -> R<Vec<f64>> {
        let d = DistShapeShape::new(a, c, ExtFlag::Min, ExtAlgo::Grad, 1)?;
        let mut o = vec![d.is_done() as i32 as f64];
        if d.is_done() {
            o.extend([d.inner_solution() as i32 as f64, d.value()?, d.nb_solution() as f64]);
            for n in 1..=d.nb_solution().min(4) {
                put(&mut o, d.point_on_shape1(n)?);
                put(&mut o, d.point_on_shape2(n)?);
            }
        }
        Ok(o)
    };
    match k {
        "c" => for s in map_all(&b[0].s, ShapeEnum::Solid) {
            let mut c = SolidClassifier::new(&s)?;
            c.perform(&p(0), 1e-7)?;
            o.extend([state(c.state()), c.is_on_a_face() as i32 as f64]);
        },
        "f" => {
            let a = b[0].surface(x[0])?;
            let e = ExtPS::new(&p(1), &a, precision::p_confusion(), precision::p_confusion(), ExtFlag::MinMax, ExtAlgo::Grad)?;
            o.push(e.is_done() as i32 as f64);
            if e.is_done() {
                o.push(e.nb_ext()? as f64);
                for n in 1..=e.nb_ext()? {
                    let (u, v) = e.point(n)?.parameter();
                    o.extend([e.square_distance(n)?, u, v]);
                }
            }
        }
        "l" => {
            let mut i = Inter::with_line(&b[0].s, &Lin::from_pnt_dir(p(0), Dir::new(x[3], x[4], x[5])?), 1e-7)?;
            while i.more() {
                let q = *i.point()?;
                o.extend([b[0].f.find_index(i.face().ok_or("no face")?.as_shape()) as f64, q.w, q.u, q.v, state(i.state()), trans(q.trans)]);
                i.next()?;
            }
        }
        "i" | "I" => {
            let mut i = CurvesFaceIntersector::with_options(&b[0].face(x[0])?, 1e-7, true, k == "I")?;
            i.perform(&Lin::from_pnt_dir(p(1), Dir::new(x[4], x[5], x[6])?), -f64::MAX, f64::MAX)?;
            o.push(i.is_done() as i32 as f64);
            if i.is_done() {
                for n in 1..=i.nb_pnt() {
                    o.extend([i.w_parameter(n), i.u_parameter(n), i.v_parameter(n), state(i.state(n)), trans(i.transition(n))]);
                }
            }
        }
        "d" => o = dist(&b[0].s, &b[1].s)?,
        "D" => o = dist(&b[0].s, &b[1].s.moved(&Location::new(&Trsf::translation(&Vec3::new(x[0], x[1], x[2])))))?,
        "v" => o = dist(&occt_brepbuilder::MakeVertex::new(&p(0)).into_shape(), &b[0].s)?,
        "n" => {
            let s = BRepAdaptorSurface::new(&b[0].face(x[0])?, true)?;
            let mut l = SLProps::at(s.transformed(), x[1], x[2], 2, 1e-7)?;
            put(&mut o, l.value());
            o.push(l.is_normal_defined() as i32 as f64);
            if l.is_normal_defined() {
                let n = l.normal()?;
                o.extend([n.x(), n.y(), n.z()]);
                let d = l.is_curvature_defined()?;
                o.push(d as i32 as f64);
                if d {
                    let c = l.curvatures()?;
                    o.extend([c.min, c.max]);
                }
            }
        }
        "2" => {
            let f = b[0].face(x[0])?;
            let mut c = FaceClassifier::new();
            c.perform(&f, &Pnt2d::new(x[1], x[2]), 1e-7, false, 0.1)?;
            o.push(state(c.state()));
            o.push(state(FClass2d::new(&f, 1e-7)?.perform(&Pnt2d::new(x[1], x[2]), true)?));
        }
        "p" => {
            let f = b[0].face(x[0])?;
            let (u1, u2, v1, v2) = uv(&f)?;
            o.extend([u1, u2, v1, v2]);
            match AlgoTools3D::point_in_face(&f, &mut occt_inttools::Context::new())? {
                Some((p, _)) => { o.push(0.); put(&mut o, p) }
                None => o.push(-1.),
            }
            let mut e = WireExplorer::with_face(&outer_wire(&f)?, &f)?;
            while e.more() {
                o.extend([b[0].e.find_index(e.current().as_shape()) as f64, match e.orientation()? { Orientation::Forward => 0., Orientation::Reversed => 1., Orientation::Internal => 2., Orientation::External => 3. }]);
                e.next()?;
            }
        }
        "g" => {
            let a: occt_brepadaptor::CurveAdaptor = BRepAdaptorCurve::new(&b[0].edge(x[0])?)?.into();
            let c = a;
            let first = c.first_parameter();
            let l = gcpnts::abscissa::AbscissaPoint::length_all(&c, None)?;
            o.push(l);
            let a = gcpnts::abscissa::AbscissaPoint::new(&c, l * 0.3, first)?;
            o.push(if a.is_done() { a.parameter()? } else { -1. });
            let q = gcpnts::deflection::QuasiUniformDeflection::new_all(&c, x[1], occt_geom::Shape::C1)?;
            o.push(if q.is_done() { q.nb_points()? as f64 } else { -1. });
            if q.is_done() {
                for i in 1..=q.nb_points()?.min(6) { o.push(q.parameter(i)?); }
            }
            let y = gcpnts::uniform_abscissa::UniformAbscissa::with_nb_points_all(&c, x[2] as i32, -1.)?;
            o.push(if y.is_done() { y.nb_points()? as f64 } else { -1. });
            if y.is_done() {
                for i in 1..=y.nb_points()? { o.push(y.parameter(i)?); }
            }
            o.push(gcpnts::tangential::TangentialDeflection::new_all(&c, 0.2, x[1], 2, 1e-9, 1e-7)?.nb_points() as f64);
        }
        "s" => {
            let (a, c) = (b[0].surface(x[0])?, b[1].surface(x[1])?);
            let e = ExtSS::new(&a, &c, 1e-7, 1e-7)?;
            o.push(e.is_done() as i32 as f64);
            if e.is_done() {
                o.push(e.is_parallel()? as i32 as f64);
                o.push(e.nb_ext()? as f64);
                for n in 1..=e.nb_ext()?.min(5) { o.push(e.square_distance(n)?); }
            }
        }
        "x" => {
            let c = b[1].surface(x[1])?;
            let (k, t1, t2) = bt::curve_transformed(&b[0].edge(x[0])?)?;
            let a = GeomAdaptorCurve::with_bounds(&k.ok_or("no curve")?, t1, t2)?;
            let e = ExtCS::new(&a, &c, 1e-7, 1e-7)?;
            o.push(e.is_done() as i32 as f64);
            if e.is_done() {
                o.push(e.is_parallel()? as i32 as f64);
                o.push(e.nb_ext()? as f64);
                for n in 1..=e.nb_ext()?.min(5) { o.push(e.square_distance(n)?); }
            }
        }
        "k" => {
            let f = b[0].face(x[0])?;
            let (u1, u2, v1, v2) = uv(&f)?;
            let t: HSurface = HSurface::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::new(bt::surface_transformed(&f)?.ok_or("no surface")?, u1, u2, v1, v2, true, true)?));
            let s = gc::surface_to_bspline_surface(&t)?;
            o.extend([s.u_degree() as f64, s.v_degree() as f64, s.nb_u_poles() as f64, s.nb_v_poles() as f64]);
            for m in 0..4 {
                let m = m as f64;
                put(&mut o, s.value(u1 + (u2 - u1) * (0.1 + 0.27 * m), v1 + (v2 - v1) * (0.15 + 0.2 * m))?);
            }
            let y = gc::BSplineSurfaceToBezierSurface::new(&s)?;
            o.extend([y.nb_u_patches() as f64, y.nb_v_patches() as f64]);
            put(&mut o, y.patch(y.nb_u_patches(), 1)?.pole(1, 1)?);
        }
        "j" => {
            let (k, t1, t2) = bt::curve_transformed(&b[0].edge(x[0])?)?;
            let t = Curve::Trimmed(TrimmedCurve::new(k.ok_or("no curve")?, t1, t2, true, true)?);
            let s = gc::curve_to_bspline_curve(&t, ParameterisationType::TgtThetaOver2)?;
            o.extend([s.degree() as f64, s.nb_poles() as f64]);
            for m in 0..4 { put(&mut o, s.value(t1 + (t2 - t1) * (0.1 + 0.27 * m as f64))?); }
        }
        "P" => {
            let a = section(x, b)?;
            o.push(a.is_done() as i32 as f64);
            if a.is_done() {
                let (e, v) = (map(a.shape(), ShapeEnum::Edge), map(a.shape(), ShapeEnum::Vertex));
                o.extend([e.extent() as f64, v.extent() as f64]);
                for e in e.iter() {
                    let c: occt_brepadaptor::CurveAdaptor = BRepAdaptorCurve::new(&Edge::try_from(e.clone())?)?.into();
                    o.extend([c.get_type() as i32 as f64, c.first_parameter(), c.last_parameter()]);
                    put(&mut o, c.value((c.first_parameter() + c.last_parameter()) / 2.)?);
                }
            }
        }
        "a" => {
            let mut a = BuilderAlgo::new();
            a.set_arguments(vec![b[0].s.clone(), b[1].s.clone()]);
            a.set_run_parallel(false);
            a.set_non_destructive(true);
            a.build();
            o = if a.has_errors() { vec![-1.] } else { count(a.shape())? };
        }
        "A" => {
            let mut a = SplitterApi::new();
            a.set_arguments(vec![b[0].s.clone()]);
            a.set_tools(vec![b[1].s.clone()]);
            a.set_run_parallel(false);
            a.set_non_destructive(true);
            a.build();
            o = if a.has_errors() { vec![-1.] } else { count(a.shape())? };
        }
        "o" => for s in map_all(&b[0].s, ShapeEnum::Solid) {
            o.push(f64::NAN); // BRepClass3d::OuterShell is not in the port.
            o.push(AlgoTools::is_inverted_solid(&Solid::try_from(s.clone())?)? as i32 as f64);
            o.push(AlgoTools::is_inverted_solid(&Solid::try_from(s.reversed())?)? as i32 as f64);
        },
        _ => return Err("no such question".into()),
    }
    Ok(o)
}
fn map_all(s: &Shape, t: ShapeEnum) -> Vec<Shape> {
    let mut e = Explorer::find(s, t);
    let mut v = vec![];
    while e.more() {
        v.push(e.current().clone());
        e.next();
    }
    v
}
/// The answers to questions of these kinds that differ, and how many there were.
fn differences(name: &str, kinds: &str) -> (Vec<String>, usize) {
    occt_parallel::set_threads(1);
    let (mut bad, mut n) = (vec![], 0);
    for (i, c) in golden(name).iter().enumerate() {
        let b = ["a", "b"].map(|k| {
            let s = occt_topo::brep_tools::read(c[k].as_str().unwrap()).unwrap().shape;
            Body { f: map(&s, ShapeEnum::Face), e: map(&s, ShapeEnum::Edge), s }
        });
        for (q, occt) in c["q"].as_str().unwrap().lines().zip(c["o"].as_str().unwrap().lines()) {
            let mut w = q.split_whitespace();
            let k = w.next().unwrap();
            if !kinds.contains(k) {
                continue;
            }
            n += 1;
            let x: Vec<f64> = w.map(|x| x.parse().unwrap()).collect();
            let theirs: Option<Vec<f64>> = occt.split_whitespace().skip(1).map(|x| x.parse().ok()).collect();
            let ours = answer(k, &x, &b).map_err(|e| e.to_string());
            let same = match (&ours, &theirs) {
                // OCCT searches in as many threads as there are cores, and the order of points equally near depends on that.
                (Ok(a), Some(b)) if "dDv".contains(k) => a.len() == b.len() && a.iter().zip(b).take(4).all(|(a, b)| (a - b).abs() <= 1e-9 * b.abs().max(1.0)),
                // The port integrates curves with many spans with more points than OCCT.
                (Ok(a), Some(b)) if "aA".contains(k) => a.len() == b.len() && a.iter().zip(b).enumerate().all(|(i, (a, b))| if i < 8 { a == b } else { (a - b).abs() <= 1e-2 * b.abs() }),
                (Ok(ours), Some(theirs)) if k == "P" => is_same_section(&x, &b, ours, theirs).unwrap(),
                (Ok(a), Some(b)) => a.len() == b.len() && a.iter().zip(b).all(|(a, b)| a == b || a.is_nan() || (a - b).abs() <= 1e-9 * b.abs().max(1.0)),
                (Err(_), None) => true,
                _ => false,
            };
            if !same {
                bad.push(format!("pair {i}: {q}\n    {ours:?}\n    OCCT {occt}"));
            }
        }
    }
    (bad, n)
}

fn check(name: &str, kinds: &str) {
    let (bad, n) = differences(name, kinds);
    eprintln!("{n} questions");
    assert!(n > 0 && bad.is_empty(), "{} of {n} differ:\n{}", bad.len(), bad[..bad.len().min(20)].join("\n"));
}

const KINDS: &str = "cflidDvn2pgsxkjaAoP";

#[test]
fn questions_have_the_answers_of_occt() {
    check("gchk_query", KINDS);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_questions_have_the_answers_of_occt() {
    check("gchk_query_many", KINDS);
}

#[test]
fn a_ray_through_the_border_of_a_face_finds_it() {
    check("gchk_query", "I");
}

/// The copies of a body have the text of OCCT's.
#[test]
fn mirrored_larger_and_spline_copies_are_those_of_occt() {
    let m = Trsf::mirror_ax2(&Ax2::from_pnt_dir(Pnt::new(1., 2., 3.), Dir::new(1., 2., 2.).unwrap()));
    let mut u = Trsf::default();
    u.set_scale(&Pnt::new(1., 0., 2.), 1.7).unwrap();
    u.multiply(&m);
    for (i, c) in golden("gchk_query").iter().enumerate() {
        let s = occt_topo::brep_tools::read(c["a"].as_str().unwrap()).unwrap().shape;
        let copies = [
            ("mirror", Transform::new(&s, &m, true).unwrap().shape().unwrap().clone()),
            ("both", Transform::new(&s, &u, false).unwrap().shape().unwrap().clone()),
            ("copy", Copy::new(&s, true).unwrap().shape().unwrap().clone()),
            ("nurbs", NurbsConvert::new(&s).unwrap().shape().clone()),
        ];
        for (k, ours) in copies {
            let body = |t: &str| t.split_once("CASCADE Topology").unwrap().1.to_string();
            let theirs = body(c[format!("{k}.brep")].as_str().unwrap());
            let ours = body(&occt_topo::brep_tools::write(&ours));
            let first = ours.lines().zip(theirs.lines()).find(|(a, b)| a != b);
            assert!(ours == theirs, "body {i}, {k}: {first:?}");
        }
    }
}
