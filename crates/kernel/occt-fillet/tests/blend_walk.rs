// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The walkers of `BRepBlend` against `oracle/blend_walk.cpp` and `oracle/blend_ways.cpp`: every section, the ends with
//! their transitions, and the surfaces through the sections. `oracle/blend_nasty.cpp` runs both on many other solids,
//! `oracle/blend_free.cpp` with chance radii, laws, tolerances and steps, and asks every function at single points.
//! `oracle/blend_rest.cpp` adds walks along splines near an edge and walks to a curve with chance numbers.

use std::collections::BTreeMap;
use std::sync::Arc;

use occt_blend::blend::{
    BlendAppFunction, BlendCSFunction, BlendCurvPointFuncInv, BlendFuncInv, BlendFunction, BlendPoint,
    BlendRstRstFunction, BlendSurfCurvFuncInv, BlendSurfPointFuncInv, BlendSurfRstFunction,
};
use occt_blend::blend_func::*;
use occt_blend::chfids::ChFiDSElSpine;
use occt_blend::error::Result;
use occt_brepadaptor::{
    BRepAdaptorCurve, BRepAdaptorCurve2d, BRepAdaptorSurface, Curve2dAdaptor, CurveAdaptor, CurveOnSurface,
    SurfaceAdaptor,
};
use occt_fillet::brep_blend::*;
use occt_geom::{BSplineCurve, Curve, Shape as Cont};
use occt_geomfill::app_blend::AppBlendApprox;
use occt_geomfill::law::{LawComposite, LawConstant, LawFunc, LawInterpol, LawLinear, LawS};
use occt_geomfill::sweep_approx::ApproxSweepFunction;
use occt_gp::{Ax1, Circ, Dir, Lin, Pnt, Pnt2d, Vec2d, Vec3};
use occt_math::{FunctionSet, FunctionSetRoot, FunctionSetWithDerivatives, Matrix, Vector};
use occt_testkit::{f, fs, golden, Agreement};
use occt_topo::top_abs::{Orientation, ShapeEnum, State};
use occt_topo::top_exp::map_shapes;
use occt_topo::top_tools::IndexedMapOfShape;
use occt_topo::{Edge, Face};
use serde_json::Value;

const TOL3D: f64 = 1.0e-4;
const TOL2D: f64 = 1.0e-5;

struct Solid {
    faces: IndexedMapOfShape,
    edges: IndexedMapOfShape,
}

impl Solid {
    fn face(&self, i: &Value) -> Face {
        let s = self.faces.find_key(i.as_u64().unwrap() as usize);
        Face::try_from(s.oriented(Orientation::Forward)).unwrap()
    }
    fn edge(&self, i: &Value) -> Edge {
        Edge::try_from(self.edges.find_key(i.as_u64().unwrap() as usize).clone()).unwrap()
    }
}

struct Setup {
    f1: Face,
    f2: Face,
    s1: SurfaceAdaptor,
    s2: SurfaceAdaptor,
    el: Arc<ChFiDSElSpine>,
    guide: CurveAdaptor,
    choix: i32,
    first: f64,
    last: f64,
    pdep: f64,
    tolguide: f64,
}

fn surface(f: &Face) -> SurfaceAdaptor {
    BRepAdaptorSurface::new(f, true).unwrap().to_surface()
}

/// The numbers of a list that may be missing or empty.
fn v_list(v: &Value) -> Option<Vec<f64>> {
    v.is_array().then(|| fs(v)).filter(|v| !v.is_empty())
}

#[allow(clippy::arc_with_non_send_sync)]
fn setup(solid: &Solid, c: &Value) -> Setup {
    let (f1, f2) = (solid.face(&c["faces"][0]), solid.face(&c["faces"][1]));
    let e = solid.edge(&c["edge"]);
    let curve = occt_topo::brep::tool::curve_transformed(&e).unwrap().0;
    let range = fs(&c["range"]);
    let mut el = ChFiDSElSpine::new();
    el.set_curve((*curve.unwrap()).clone()).unwrap();
    el.set_first_parameter(range[0]);
    el.set_last_parameter(range[1]);
    if c["periodic"].as_bool().unwrap() {
        el.set_periodic(true);
    }
    let len = range[1] - range[0];
    if c["way"] == "vertices" {
        el.set_first_parameter(range[0] + 0.05 * len);
        el.set_last_parameter(range[1] - 0.05 * len);
        el.save_first_parameter();
        el.save_last_parameter();
        el.set_first_parameter(range[0]);
        el.set_last_parameter(range[1]);
        for w in [range[0] + 0.0654 * len, range[1] - 0.0654 * len] {
            let r = el.d1(w).unwrap();
            el.add_vertex_with_tangent(Ax1::new(r.p, Dir::from_vec(r.d1).unwrap()));
        }
    }
    if let Some(v) = v_list(&c["verts"]) {
        for a in v[..12].chunks(6) {
            let d = Dir::new(a[3], a[4], a[5]).unwrap();
            el.add_vertex_with_tangent(Ax1::new(Pnt::new(a[0], a[1], a[2]), d));
        }
        el.set_first_parameter(v[12]);
        el.set_last_parameter(v[13]);
        el.save_first_parameter();
        el.save_last_parameter();
        el.set_first_parameter(range[0]);
        el.set_last_parameter(range[1]);
    }
    let guide = el.adaptor();
    let tolguide = el.resolution(TOL3D);
    Setup {
        s1: surface(&f1),
        s2: surface(&f2),
        f1,
        f2,
        el: Arc::new(el),
        guide,
        choix: c["choix"].as_i64().unwrap() as i32,
        first: range[0],
        last: range[1],
        pdep: if c["pdep"].is_null() {
            range[0] + 0.45 * len
        } else {
            f(&c["pdep"])
        },
        tolguide,
    }
}

fn vector(v: &[f64]) -> Vector {
    Vector::from_slice(1, v)
}

fn push3(v: &mut Vec<f64>, p: Pnt) {
    v.extend([p.x(), p.y(), p.z()]);
}
fn push_vec(v: &mut Vec<f64>, p: Vec3) {
    v.extend([p.x(), p.y(), p.z()]);
}

fn points(l: &[BlendPoint]) -> Vec<f64> {
    let mut v = Vec::new();
    for p in l {
        v.push(p.parameter());
        push3(&mut v, p.point_on_s1());
        push3(&mut v, p.point_on_s2());
        if !p.is_tangency_point() {
            push_vec(&mut v, p.tangent_on_s1().unwrap());
            push_vec(&mut v, p.tangent_on_s2().unwrap());
        }
    }
    v
}

/// The first difference of a case, and how far apart the numbers are.
struct Report {
    ag: Agreement,
    wrong: Vec<String>,
    cases: usize,
    good: usize,
}

struct Cmp<'a> {
    name: String,
    ag: &'a mut Agreement,
    bad: Option<String>,
}

impl Cmp<'_> {
    fn say(&mut self, what: String) {
        self.bad.get_or_insert(what);
    }
    fn nums(&mut self, what: &str, rust: &[f64], occt: &Value) {
        if occt.is_null() {
            return self.say(format!("{what}: OCCT did not come so far"));
        }
        let occt = fs(occt);
        if std::env::var_os("BLEND_TRACE").is_some() && rust != occt {
            eprintln!("{} {what}:\n  rust {rust:?}\n  occt {occt:?}", self.name);
        }
        if rust.len() != occt.len() {
            return self.say(format!("{what}: {} numbers, OCCT {}", rust.len(), occt.len()));
        }
        for (i, (r, o)) in rust.iter().zip(&occt).enumerate() {
            if r.is_nan() && o.is_nan() {
                continue;
            }
            let name = &self.name;
            self.ag.check(|| format!("{name} {what}[{i}]"), *r, *o);
            if r.to_bits() != o.to_bits() && r != o {
                self.bad.get_or_insert(format!("{what}[{i}]: {r:e}, OCCT {o:e}"));
            }
        }
    }
    fn same<T: PartialEq + std::fmt::Debug>(&mut self, what: &str, rust: T, occt: T) -> bool {
        if rust != occt {
            self.say(format!("{what}: {rust:?}, OCCT {occt:?}"));
            return false;
        }
        true
    }
}

fn trans(t: &Transition) -> f64 {
    f64::from(t.transition_type() as i32)
}

fn check_line(c: &mut Cmp, l: &Line, want: &Value) {
    if !c.same("sections", l.nb_points() as u64, want["n"].as_u64().unwrap()) {
        let mine: Vec<f64> = l.points().iter().map(|p| p.parameter()).collect();
        if std::env::var_os("BLEND_TRACE").is_some() {
            eprintln!("{}: parameters {mine:?}", c.name);
        }
        return;
    }
    c.nums("line", &points(l.points()), &want["line"]);
    let tra = match (l.transition_on_s1(), l.transition_on_s2()) {
        (Ok(a), Ok(b)) => [a as i32 as f64, b as i32 as f64],
        _ => [-1.0, -1.0],
    };
    c.nums("transitions", &tra, &want["tra"]);
    let ends = [
        l.start_point_on_first(),
        l.start_point_on_second(),
        l.end_point_on_first(),
        l.end_point_on_second(),
    ];
    for (i, e) in ends.iter().enumerate() {
        let w = &want["ends"][i];
        let mut v = Vec::new();
        push3(&mut v, e.value());
        let (a, b) = e.parameters();
        v.extend([a, b, e.parameter_on_guide(), e.tolerance()]);
        if let Ok(t) = e.tangent() {
            push_vec(&mut v, t);
        }
        c.nums(&format!("end {i}"), &v, &w["v"]);
        c.same(
            &format!("vertex at end {i}"),
            e.is_vertex(),
            w["vtx"].as_bool().unwrap(),
        );
        let rst = w["rst"].as_array().unwrap();
        if c.same(&format!("restrictions at end {i}"), e.nb_point_on_rst(), rst.len()) {
            for (k, r) in rst.iter().enumerate() {
                let p = e.point_on_rst(k + 1).unwrap();
                let mine = [
                    p.parameter_on_arc(),
                    trans(p.transition_on_line()),
                    trans(p.transition_on_arc()),
                ];
                c.nums(&format!("restriction {k} at end {i}"), &mine, r);
            }
        }
    }
}

/// A surface through sections, whichever class made it.
struct Through {
    shape: Vec<i64>,
    poles: Vec<Pnt>,
    weights: Vec<f64>,
    knots: Vec<f64>,
    curves: Vec<f64>,
    tol: (f64, f64),
}

fn with_mults(k: &[f64], m: &[i32]) -> impl Iterator<Item = f64> {
    let v: Vec<f64> = k.iter().zip(m).flat_map(|(k, m)| [*k, f64::from(*m)]).collect();
    v.into_iter()
}

fn check_surface(c: &mut Cmp, s: Result<Option<Through>>, want: &Value) {
    let done = want["done"].as_bool().unwrap();
    let not_numbers = want["poles"].as_array().is_some_and(|a| a.iter().any(|x| x == "nan"));
    let s = match s {
        // OCCT smooths with tangents without length and hands out poles that are no numbers.
        Err(_) if not_numbers => return,
        Ok(Some(s)) => s,
        r => {
            if done {
                c.say(format!(
                    "the approximation is not done: {:?}",
                    r.err().map(|e| e.to_string())
                ));
            }
            return;
        }
    };
    if !c.same("approximation done", true, done) {
        return;
    }
    let shape: Vec<i64> = want["shape"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_i64().unwrap())
        .collect();
    if !c.same("degrees and poles", s.shape, shape) {
        return;
    }
    let mut poles = Vec::new();
    s.poles.iter().for_each(|p| push3(&mut poles, *p));
    c.nums("poles", &poles, &want["poles"]);
    c.nums("weights", &s.weights, &want["weights"]);
    c.nums("knots", &s.knots, &want["knots"]);
    c.nums("curves", &s.curves, &want["curves"]);
    c.nums("tolerance reached", &[s.tol.0, s.tol.1], &want["tol"]);
}

fn check_approx(c: &mut Cmp, func: &mut dyn ApproxSweepFunction, a: f64, b: f64, want: &Value) {
    check_approx_with(c, func, (a, b), (TOL3D, TOL2D), (Cont::C2, 8, 30), want);
}

fn check_approx_with(
    c: &mut Cmp,
    func: &mut dyn ApproxSweepFunction,
    (a, b): (f64, f64),
    (tol3d, tol2d): (f64, f64),
    (cont, degmax, segmax): (Cont, i32, i32),
    want: &Value,
) {
    if want.is_null() {
        return;
    }
    let mut through = || -> Result<Option<Through>> {
        let s = AppSurface::new(func, a, b, tol3d, tol2d, 0.1, cont, degmax, segmax)?;
        if !s.is_done() {
            return Ok(None);
        }
        let (ud, vd, nu, nv, _, _) = s.surf_shape()?;
        let mut curves = Vec::new();
        for i in 1..=s.nb_curves2d()? {
            s.curve2d_poles(i)?.iter().for_each(|p| curves.extend([p.x(), p.y()]));
        }
        Ok(Some(Through {
            shape: vec![i64::from(ud), i64::from(vd), nu as i64, nv as i64],
            poles: s.surf_poles()?.to_vec(),
            weights: s.surf_weights()?.to_vec(),
            knots: with_mults(s.surf_u_knots()?, s.surf_u_mults()?)
                .chain(with_mults(s.surf_v_knots()?, s.surf_v_mults()?))
                .collect(),
            curves,
            tol: s.tol_reached()?,
        }))
    };
    check_surface(c, through(), want);
}

/// `BRepBlend_AppSurf` on the sections as they are.
fn check_through(c: &mut Cmp, line: &Line, func: &mut dyn BlendAppFunction, want: &Value) {
    if want.is_null() {
        return;
    }
    let how: Vec<i64> = want["how"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_i64().unwrap())
        .collect();
    let mut through = || -> Result<Option<Through>> {
        let mut s = AppSurf::new(2, 8, TOL3D, TOL2D, 5, how[1] != 0);
        if how[2] < 0 {
            s.perform_smoothing(line, func)?;
        } else if how[2] != 0 {
            s.perform_with_max_p(line, func, how[2] as i32)?;
        } else {
            s.perform(line, func, how[0] != 0)?;
        }
        if !s.is_done() {
            return Ok(None);
        }
        let other = |e: occt_geomfill::Error| occt_blend::Error::Other(e.to_string());
        let (ud, vd, nu, nv, _, _) = s.surf_shape().map_err(other)?;
        let mut curves = Vec::new();
        for i in 1..=s.nb_curves2d() {
            let poles = s.curve2d_poles(i as i32).map_err(other)?;
            poles.iter().for_each(|p| curves.extend([p.x(), p.y()]));
        }
        Ok(Some(Through {
            shape: vec![i64::from(ud), i64::from(vd), nu as i64, nv as i64],
            poles: s.surf_poles().to_vec(),
            weights: s.surf_weights().to_vec(),
            knots: with_mults(s.surf_u_knots(), s.surf_u_mults())
                .chain(with_mults(s.surf_v_knots(), s.surf_v_mults()))
                .collect(),
            curves,
            tol: s.tol_reached(),
        }))
    };
    check_surface(c, through(), want);
}

fn ends_of(l: &Line) -> (f64, f64) {
    (l.points()[0].parameter(), l.points()[l.nb_points() - 1].parameter())
}

fn functions(s: &Setup, v: &Value) -> (Box<dyn BlendFunction>, Box<dyn BlendFuncInv>) {
    let r = f(&v["r"]);
    let g = || (s.s1.clone(), s.s2.clone(), s.guide.clone());
    let which = v["fn"].as_str().unwrap();
    match which {
        "const_rad" | "const_rad_quasi" | "const_rad_poly" => {
            let ((a, b, c), (d, e, f)) = (g(), g());
            let (mut q, mut i) = (BlendFuncConstRad::new(a, b, c), BlendFuncConstRadInv::new(d, e, f));
            q.set(r, s.choix);
            q.set_section_shape(match which {
                "const_rad_quasi" => SectionShape::QuasiAngular,
                "const_rad_poly" => SectionShape::Polynomial,
                _ => SectionShape::Rational,
            });
            i.set(r, s.choix);
            (Box::new(q), Box::new(i))
        }
        "evol_rad" | "evol_rad_s" => {
            let law = law(which, s.first, 0.5, s.last, 0.9);
            let ((a, b, c), (d, e, f)) = (g(), g());
            let (mut q, mut i) = (
                BlendFuncEvolRad::new(a, b, c, law.clone()),
                BlendFuncEvolRadInv::new(d, e, f, law),
            );
            q.set_choix(s.choix);
            q.set_section_shape(SectionShape::Rational);
            i.set_choix(s.choix);
            (Box::new(q), Box::new(i))
        }
        "chamfer" => {
            let ((a, b, c), (d, e, f)) = (g(), g());
            let (mut q, mut i) = (BlendFuncChamfer::new(a, b, c), BlendFuncChamfInv::new(d, e, f));
            q.set(0.6, 0.8, s.choix);
            i.set(0.6, 0.8, s.choix);
            (Box::new(q), Box::new(i))
        }
        "ch_asym" => {
            let ((a, b, c), (d, e, f)) = (g(), g());
            let (mut q, mut i) = (BlendFuncChAsym::new(a, b, c), BlendFuncChAsymInv::new(d, e, f));
            q.set(0.6, 0.7, s.choix);
            i.set(0.6, 0.7, s.choix);
            (Box::new(q), Box::new(i))
        }
        "const_throat_pen" => {
            let ((a, b, c), (d, e, f)) = (g(), g());
            let (mut q, mut i) = (
                BlendFuncConstThroatWithPenetration::new(a, b, c),
                BlendFuncConstThroatWithPenetrationInv::new(d, e, f),
            );
            q.set(0.5, 0.5, s.choix);
            i.set(0.5, 0.5, s.choix);
            (Box::new(q), Box::new(i))
        }
        "ruled" => {
            let ((a, b, c), (d, e, f)) = (g(), g());
            (
                Box::new(BlendFuncRuled::new(a, b, c)),
                Box::new(BlendFuncRuledInv::new(d, e, f)),
            )
        }
        _ => {
            let ((a, b, c), (d, e, f)) = (g(), g());
            let (mut q, mut i) = (
                BlendFuncConstThroat::new(a, b, c),
                BlendFuncConstThroatInv::new(d, e, f),
            );
            q.set(0.5, 0.5, s.choix);
            i.set(0.5, 0.5, s.choix);
            (Box::new(q), Box::new(i))
        }
    }
}

fn between_surfaces(s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let r = f(&v["r"]);
    let (mut func, mut inv) = functions(s, v);
    let (d1, d2) = (Domain::from_face(&s.f1)?, Domain::from_face(&s.f2)?);
    let walker = || Walking::new(s.s1.clone(), s.s2.clone(), d1.clone(), d2.clone(), s.el.clone());
    let mut sol = vector(&fs(&v["start"]));
    let (mut p1, mut p2) = (State::Unknown, State::Unknown);
    let ok = walker().perform_first_section(&mut *func, s.pdep, &mut sol, TOL3D, s.tolguide, &mut p1, &mut p2)?;
    c.nums(
        "first section",
        &[f64::from(ok as u8), p1 as i32 as f64, p2 as i32 as f64],
        &v["first"],
    );
    c.nums("first solution", sol.as_slice(), &v["sol"]);
    if !ok || v["done"].is_null() {
        return Ok(());
    }
    let mut w = walker();
    let step = (s.last - s.first) / if r == 2.1 { 20.0 } else { 8.0 };
    w.perform(
        &mut *func,
        &mut *inv,
        s.pdep,
        s.last,
        step,
        TOL3D,
        s.tolguide,
        &sol,
        0.02 * r,
        false,
    )?;
    if !c.same("done", w.is_done(), v["done"] == true) || !w.is_done() {
        return Ok(());
    }
    w.complete(&mut *func, &mut *inv, s.first)?;
    let mut line = w.line()?.clone();
    check_line(c, &line, v);
    if c.bad.is_none() {
        let (a, b) = ends_of(&line);
        let mut app = AppFunc::new(&mut line, &mut *func, TOL3D, TOL2D)?;
        check_approx(c, &mut app, a, b, &v["app"]);
    }
    Ok(())
}

fn law(which: &str, first: f64, r1: f64, last: f64, r2: f64) -> LawFunc {
    if which == "evol_rad_s" {
        LawFunc::BSpFunc(LawS::build(first, r1, last, r2).unwrap())
    } else {
        let mut l = LawLinear::new();
        l.set(first, r1, last, r2);
        LawFunc::Linear(l)
    }
}

fn arc(d: &HDomain, k: &Value) -> HArc {
    d.arcs()[k.as_u64().unwrap() as usize - 1].clone()
}

fn pcurve(e: &Edge, f: &Face) -> Curve2dAdaptor {
    BRepAdaptorCurve2d::new(e, f).unwrap().to_curve2d()
}

fn on(c: &HArc, s: &SurfaceAdaptor) -> CurveAdaptor {
    CurveOnSurface::new(c.curve().clone(), s.clone()).unwrap().into()
}

/// The section at the start by the solver alone, as the oracle finds it.
fn solve<F: BlendAppFunction + ?Sized>(func: &mut F, pdep: f64, start: &Vector) -> Result<Vector> {
    func.set_param(pdep)?;
    let n = start.length();
    let (mut tol, mut inf, mut sup) = (Vector::new(1, n), Vector::new(1, n), Vector::new(1, n));
    func.get_tolerance(&mut tol, TOL3D)?;
    func.get_bounds(&mut inf, &mut sup)?;
    let mut rs = FunctionSetRoot::with_tolerance(func, &tol, 30);
    rs.perform_bounded(func, start, &inf, &sup, false);
    let sol = rs.root()?.clone();
    if !func.is_solution(&sol, TOL3D)? {
        return Err(occt_blend::Error::Failure("no section at the start"));
    }
    Ok(sol)
}

type Four = (
    Box<dyn BlendSurfRstFunction>,
    Box<dyn BlendFuncInv>,
    Box<dyn BlendSurfPointFuncInv>,
    Box<dyn BlendSurfCurvFuncInv>,
);

/// The law of the radius and the form of the section: a free walk brings its own.
fn law_and_shape(s: &Setup, v: &Value, r: f64) -> Result<(LawFunc, SectionShape)> {
    Ok(if v["how"].is_null() {
        (law("", s.first, r, s.last, 1.1 * r), SectionShape::Rational)
    } else {
        (free_law(v)?, How::new(v).evol_shape())
    })
}

/// The functions of a blend from the first surface to the arc `pc2` of the surface `s2`.
fn to_restriction(solid: &Solid, s: &Setup, v: &Value, s2: &SurfaceAdaptor, pc2: &HArc) -> Result<Four> {
    let r = f(&v["r"]);
    let evol = v["evol"].as_bool().unwrap();
    let petit = v["petit"].as_i64().unwrap() as i32;
    let fr = solid.face(&v["ref"][0]);
    let sr = surface(&fr);
    let pcr = pcurve(&solid.edge(&v["ref"][1]), &fr);
    let hc = on(pc2, s2);
    let (s1, gd) = (|| s.s1.clone(), || s.guide.clone());
    let (lw, shape) = law_and_shape(s, v, r)?;
    Ok(if !evol {
        let mut q = SurfRstConstRad::new(s1(), s2.clone(), pc2.curve().clone(), gd())?;
        let mut i = BlendFuncConstRadInv::new(s1(), sr.clone(), gd());
        let mut ic = SurfCurvConstRadInv::new(s1(), hc, gd());
        let mut ip = SurfPointConstRadInv::new(s1(), gd());
        q.set_restriction(&sr, &pcr)?;
        i.set_curve(false, &pcr)?;
        i.set(r, s.choix);
        ic.set(r, petit);
        ip.set(r, petit);
        q.set(r, petit);
        q.set_section_shape(shape);
        (Box::new(q), Box::new(i), Box::new(ip), Box::new(ic))
    } else {
        let mut q = SurfRstEvolRad::new(s1(), s2.clone(), pc2.curve().clone(), gd(), lw.clone())?;
        let mut i = BlendFuncEvolRadInv::new(s1(), sr.clone(), gd(), lw.clone());
        let mut ic = SurfCurvEvolRadInv::new(s1(), hc, gd(), lw.clone());
        let mut ip = SurfPointEvolRadInv::new(s1(), gd(), lw);
        q.set_restriction(&sr, &pcr)?;
        i.set_curve(false, &pcr)?;
        i.set_choix(s.choix);
        ic.set_choix(petit);
        ip.set_choix(petit);
        q.set_choix(petit);
        q.set_section_shape(shape);
        (Box::new(q), Box::new(i), Box::new(ip), Box::new(ic))
    })
}

/// A walk from the first surface to an arc of a face. For a contact that came from the second face over an edge
/// (`back`) it is the face behind that edge.
fn on_restriction(solid: &Solid, s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let r = f(&v["r"]);
    let back = v["kind"] == "back";
    let f2 = if back { solid.face(&v["faces2"]) } else { s.f2.clone() };
    let s2 = surface(&f2);
    let (d1, d2) = (Domain::from_face(&s.f1)?, Domain::from_face(&f2)?);
    let pc2 = arc(&d2, &v["arc"]);
    let (mut func, mut inv, mut invp, mut invc) = to_restriction(solid, s, v, &s2, &pc2)?;
    let sol = solve(&mut *func, s.pdep, &vector(&fs(&v["start"])))?;
    c.nums("first solution", sol.as_slice(), &v["sol"]);
    let builder = || SurfRstLineBuilder::new(s.s1.clone(), d1.clone(), s2.clone(), pc2.clone(), d2.clone());
    let mut w = builder();
    let step = (s.last - s.first) / 8.0;
    w.perform(
        &mut *func,
        &mut *inv,
        &mut *invp,
        &mut *invc,
        s.pdep,
        s.last,
        step,
        TOL3D,
        TOL2D,
        s.tolguide,
        &sol,
        0.02 * r,
        true,
    )?;
    if c.same("done", w.is_done(), v["done"] == true) && w.is_done() {
        w.complete(&mut *func, &mut *inv, &mut *invp, &mut *invc, s.first)?;
        let mut line = w.line()?.clone();
        check_line(c, &line, v);
        let lost = [f64::from(w.decroch_start() as u8), f64::from(w.decroch_end() as u8)];
        c.nums("contact lost", &lost, &v["lost"]);
        if c.bad.is_none() {
            let (a, b) = ends_of(&line);
            let mut app = AppFuncRst::new(&mut line, &mut *func, TOL3D, TOL2D)?;
            check_approx(c, &mut app, a, b, &v["app"]);
        }
    }
    if back {
        moved(c, v, &sol, |at, x| {
            builder().perform_first_section(
                &mut *func, &mut *inv, &mut *invp, &mut *invc, s.pdep, s.last, &sol, TOL3D, TOL2D, s.tolguide, true,
                true, true, at, x,
            )
        })?;
    }
    Ok(())
}

/// A start that was moved to where the contact ends.
fn moved(
    c: &mut Cmp,
    v: &Value,
    sol: &Vector,
    first: impl FnOnce(&mut f64, &mut Vector) -> Result<bool>,
) -> Result<Option<(f64, Vector)>> {
    let (mut at, mut x) = (0.0, sol.clone());
    let ok = first(&mut at, &mut x)?;
    if !c.same("start moved", ok, v["moved"] == true) || !ok {
        return Ok(None);
    }
    c.nums("moved to", &[at], &Value::Array(vec![v["at"].clone()]));
    c.nums("moved solution", x.as_slice(), &v["in"]);
    Ok(Some((at, x)))
}

type Three = (
    Box<dyn BlendRstRstFunction>,
    Box<dyn BlendSurfCurvFuncInv>,
    Box<dyn BlendSurfCurvFuncInv>,
);

/// The functions of a blend from the arc `pc1` of `s1` to the arc `pc2` of `s2`.
fn on_both(
    solid: &Solid,
    s: &Setup,
    v: &Value,
    s1: &SurfaceAdaptor,
    s2: &SurfaceAdaptor,
    pc1: &HArc,
    pc2: &HArc,
) -> Result<(Three, (CurvPointRadInv, CurvPointRadInv))> {
    let r = f(&v["r"]);
    let evol = v["evol"].as_bool().unwrap();
    let ch = [v["ch"][0].as_i64().unwrap() as i32, v["ch"][1].as_i64().unwrap() as i32];
    let (fr1, fr2) = (solid.face(&v["refs"][0]), solid.face(&v["refs"][2]));
    let (sr1, sr2) = (surface(&fr1), surface(&fr2));
    let (pcr1, pcr2) = (
        pcurve(&solid.edge(&v["refs"][1]), &fr1),
        pcurve(&solid.edge(&v["refs"][3]), &fr2),
    );
    let (hc1, hc2) = (on(pc1, s1), on(pc2, s2));
    let gd = || s.guide.clone();
    let (lw, shape) = law_and_shape(s, v, r)?;
    let mut x1 = CurvPointRadInv::new(gd(), hc2.clone());
    let mut x2 = CurvPointRadInv::new(gd(), hc1.clone());
    x1.set_choix(s.choix);
    x2.set_choix(s.choix);
    let (c1, c2) = (pc1.curve().clone(), pc2.curve().clone());
    let three: Three = if !evol {
        let mut q = RstRstConstRad::new(s1.clone(), c1, s2.clone(), c2, gd())?;
        q.set_restriction(&sr1, &pcr1, &sr2, &pcr2)?;
        q.set(r, s.choix);
        q.set_section_shape(shape);
        let mut a = SurfCurvConstRadInv::new(sr1, hc2, gd());
        let mut b = SurfCurvConstRadInv::new(sr2, hc1, gd());
        a.set_curve(&pcr1)?;
        b.set_curve(&pcr2)?;
        a.set(r, ch[0]);
        b.set(r, ch[1]);
        (Box::new(q), Box::new(a), Box::new(b))
    } else {
        let mut q = RstRstEvolRad::new(s1.clone(), c1, s2.clone(), c2, gd(), lw.clone())?;
        q.set_restriction(&sr1, &pcr1, &sr2, &pcr2)?;
        q.set_choix(s.choix);
        q.set_section_shape(shape);
        let mut a = SurfCurvEvolRadInv::new(sr1, hc2, gd(), lw.clone());
        let mut b = SurfCurvEvolRadInv::new(sr2, hc1, gd(), lw);
        a.set_curve(&pcr1)?;
        b.set_curve(&pcr2)?;
        a.set_choix(ch[0]);
        b.set_choix(ch[1]);
        (Box::new(q), Box::new(a), Box::new(b))
    };
    Ok((three, (x1, x2)))
}

fn between_restrictions(solid: &Solid, s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let r = f(&v["r"]);
    let back = v["kind"] == "backs";
    let (f1, f2) = if back {
        (solid.face(&v["faces2"][0]), solid.face(&v["faces2"][1]))
    } else {
        (s.f1.clone(), s.f2.clone())
    };
    let (s1, s2) = (surface(&f1), surface(&f2));
    let (d1, d2) = (Domain::from_face(&f1)?, Domain::from_face(&f2)?);
    let (pc1, pc2) = (arc(&d1, &v["arcs"][0]), arc(&d2, &v["arcs"][1]));
    let ((mut func, mut v1, mut v2), (mut x1, mut x2)) = on_both(solid, s, v, &s1, &s2, &pc1, &pc2)?;
    let sol = solve(&mut *func, s.pdep, &vector(&fs(&v["start"])))?;
    c.nums("first solution", sol.as_slice(), &v["sol"]);
    let builder = || {
        let ((s1, s2), (d1, d2)) = ((s1.clone(), s2.clone()), (d1.clone(), d2.clone()));
        RstRstLineBuilder::new(s1, pc1.clone(), d1, s2, pc2.clone(), d2)
    };
    let mut w = builder();
    let step = (s.last - s.first) / 8.0;
    let (x1, x2): (&mut dyn BlendCurvPointFuncInv, &mut dyn BlendCurvPointFuncInv) = (&mut x1, &mut x2);
    w.perform(
        &mut *func,
        &mut *v1,
        x1,
        &mut *v2,
        x2,
        s.pdep,
        s.last,
        step,
        TOL3D,
        s.tolguide,
        &sol,
        0.02 * r,
        true,
    )?;
    if c.same("done", w.is_done(), v["done"] == true) && w.is_done() {
        w.complete(&mut *func, &mut *v1, x1, &mut *v2, x2, s.first)?;
        let mut line = w.line()?.clone();
        check_line(c, &line, v);
        let lost = [
            w.decroch1_start(),
            w.decroch1_end(),
            w.decroch2_start(),
            w.decroch2_end(),
        ]
        .map(|b| f64::from(b as u8));
        c.nums("contact lost", &lost, &v["lost"]);
        if c.bad.is_none() {
            let (a, b) = ends_of(&line);
            let mut app = AppFuncRstRst::new(&mut line, &mut *func, TOL3D, TOL2D)?;
            check_approx(c, &mut app, a, b, &v["app"]);
        }
    }
    if back {
        moved(c, v, &sol, |at, x| {
            builder().perform_first_section(
                &mut *func, &mut *v1, x1, &mut *v2, x2, s.pdep, s.last, &sol, TOL3D, s.tolguide, true, true, true,
                true, at, x,
            )
        })?;
    }
    Ok(())
}

/// The first section and what follows it, as a fillet calls the walker.
fn by_a_way(s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let r = f(&v["r"]);
    let way = v["way"].as_str().unwrap();
    let len = s.last - s.first;
    let (mut func, mut inv) = functions(s, v);
    #[allow(clippy::arc_with_non_send_sync)]
    let whole = |f: &SurfaceAdaptor| Domain::from_surface(Arc::new(f.clone()));
    let (d1, d2) = if way == "natural" {
        (whole(&s.s1)?, whole(&s.s2)?)
    } else {
        (Domain::from_face(&s.f1)?, Domain::from_face(&s.f2)?)
    };
    let mut walk = Walking::new(s.s1.clone(), s.s2.clone(), d1, d2, s.el.clone());
    walk.check2d(false);
    if way == "other_domains" {
        walk.set_domains_to_recadre(&whole(&s.s1)?, &whole(&s.s2)?)?;
    }
    let start = vector(&fs(&v["start"]));
    if way == "singular" {
        let mut known = Vec::new();
        for q in [0.2, 0.61] {
            let u = s.first + q * len;
            let Ok(at) = solve(&mut *func, u, &start) else {
                continue;
            };
            let (p1, p2) = (func.point_on_s1(), func.point_on_s2());
            walk.add_singular_point(BlendPoint::new_ss(p1, p2, u, at[1], at[2], at[3], at[4]));
            known.push(u);
        }
        c.nums("known sections", &known, &v["known"]);
    }
    let (mut p1, mut p2) = (State::Unknown, State::Unknown);
    let mut sol = start;
    let mut from = s.pdep;
    let mut ok = walk.perform_first_section(&mut *func, from, &mut sol, TOL3D, s.tolguide, &mut p1, &mut p2)?;
    let first = [f64::from(ok as u8), p1 as i32 as f64, p2 as i32 as f64];
    c.nums("first section", &first, &v["first"]);
    c.nums("first solution", sol.as_slice(), &v["sol"]);
    if v["fn"] == "ruled" {
        ok = p1 != State::Unknown;
    }
    if way == "outside" {
        let to = moved(c, v, &sol, |at, x| {
            let (out1, out2) = (p1 == State::Out, p2 == State::Out);
            let (f, i) = (&mut *func, &mut *inv);
            walk.perform_first_section_on_rst(f, i, from, s.last, &sol, TOL3D, s.tolguide, out1, out2, at, x)
        })?;
        ok = to.is_some();
        if let Some((at, x)) = to {
            (from, sol) = (at, x);
        }
    }
    if !ok {
        return Ok(());
    }
    let goes_on = way.starts_with("go_on");
    let end = if goes_on { from + 0.3 * len } else { s.last };
    let step = len / 8.0;
    let deflection = 0.02 * r;
    let (f, i) = (&mut *func, &mut *inv);
    walk.perform(f, i, from, end, step, TOL3D, s.tolguide, &sol, deflection, true)?;
    if !c.same("done", walk.is_done(), v["done"] == true) || !walk.is_done() {
        return Ok(());
    }
    if goes_on {
        let l = walk.line()?;
        c.same("sections at first", l.nb_points() as u64, v["n0"].as_u64().unwrap());
        let on1 = l.end_point_on_first().nb_point_on_rst() > 0;
        let on2 = l.end_point_on_second().nb_point_on_rst() > 0;
        walk.classification_on_s1(!on1);
        walk.classification_on_s2(!on2);
        walk.check2d(true);
        let more = if way == "go_on" {
            walk.continu(f, i, s.last)?
        } else {
            walk.continu_on(f, i, s.last, way == "go_on_first")?
        };
        walk.classification_on_s1(true);
        walk.classification_on_s2(true);
        walk.check2d(false);
        c.same("went on", more, v["more"] == true);
    }
    if way == "unchecked" {
        walk.check(false);
        walk.perform(f, i, from, s.last, len / 3.0, TOL3D, s.tolguide, &sol, deflection, true)?;
    }
    walk.complete(f, i, s.first)?;
    let mut line = walk.line()?.clone();
    check_line(c, &line, v);
    let twist = [f64::from(walk.twist_on_s1() as u8), f64::from(walk.twist_on_s2() as u8)];
    c.nums("twist", &twist, &v["twist"]);
    if c.bad.is_none() {
        let (a, b) = ends_of(&line);
        let mut app = AppFunc::new(&mut line, f, TOL3D, TOL2D)?;
        check_approx(c, &mut app, a, b, &v["app"]);
    }
    check_through(c, &line, f, &v["through"]);
    Ok(())
}

/// Between a face and a curve.
fn to_curve(solid: &Solid, s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let curve = || CurveAdaptor::BRep(Box::new(BRepAdaptorCurve::new(&solid.edge(&v["edge"])).unwrap()));
    let mut func: Box<dyn BlendCSFunction> = if v["circular"] == true {
        let law = law("", s.first, s.first, s.last, s.last);
        let mut q = BlendFuncCSCircular::new(s.s1.clone(), curve(), s.guide.clone(), law);
        q.set(0.6, s.choix);
        Box::new(q)
    } else {
        let mut q = BlendFuncCSConstRad::new(s.s1.clone(), curve(), s.guide.clone());
        q.set(0.6, s.choix);
        Box::new(q)
    };
    let sol = match solve(&mut *func, s.pdep, &vector(&fs(&v["start"]))) {
        Err(occt_blend::Error::Failure("no section at the start")) if v["ok"] == false => return Ok(()),
        r => r?,
    };
    c.same("a section at the start", true, v["ok"] == true);
    c.nums("first solution", sol.as_slice(), &v["sol"]);
    let mut walk = CSWalking::new(curve(), s.s1.clone(), Domain::from_face(&s.f1)?);
    let step = (s.last - s.first) / 8.0;
    walk.perform(&mut *func, s.pdep, s.last, step, TOL3D, s.tolguide, &sol, 0.02, false)?;
    if c.same("done", walk.is_done(), v["done"] == true) && walk.is_done() {
        walk.complete(&mut *func, s.first)?;
        check_line(c, walk.line()?, v);
    }
    Ok(())
}

/// Between a face and a curve, with the numbers of `oracle/blend_rest.cpp`.
fn to_curve_free(solid: &Solid, s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let curve = || CurveAdaptor::BRep(Box::new(BRepAdaptorCurve::new(&solid.edge(&v["edge"])).unwrap()));
    let r = f(&v["r"]);
    let mut func: Box<dyn BlendCSFunction> = if v["circular"] == true {
        let law = law("", s.first, s.first, s.last, s.last);
        let mut q = BlendFuncCSCircular::new(s.s1.clone(), curve(), s.guide.clone(), law);
        q.set(r, s.choix);
        Box::new(q)
    } else {
        let mut q = BlendFuncCSConstRad::new(s.s1.clone(), curve(), s.guide.clone());
        q.set(r, s.choix);
        Box::new(q)
    };
    let n = fs(&v["num"]);
    let (to, other) = if v["back"] == true { (s.first, s.last) } else { (s.last, s.first) };
    let mut walk = CSWalking::new(curve(), s.s1.clone(), Domain::from_face(&s.f1)?);
    let start = vector(&fs(&v["start"]));
    walk.perform(&mut *func, s.pdep, to, n[0], n[1], n[3], &start, n[2], v["appro"] == true)?;
    if c.same("done", walk.is_done(), v["done"] == true) && walk.is_done() {
        if v["complete"] == true {
            walk.complete(&mut *func, other)?;
        }
        check_line(c, walk.line()?, v);
    }
    Ok(())
}

/// Between two faces along a spline near their edge.
#[allow(clippy::arc_with_non_send_sync)]
fn along_a_spline(s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let (poles, knots) = (fs(&v["poles"]), fs(&v["knots"]));
    let poles: Vec<Pnt> = poles.chunks(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect();
    let closed = v["periodic"] == true;
    let curve = BSplineCurve::new(
        poles,
        knots.iter().step_by(2).copied().collect(),
        knots.iter().skip(1).step_by(2).map(|m| *m as i32).collect(),
        v["degree"].as_i64().unwrap() as i32,
        closed,
    )?;
    let mut el = ChFiDSElSpine::new();
    el.set_curve(Curve::BSpline(curve))?;
    el.set_first_parameter(s.first);
    el.set_last_parameter(s.last);
    if closed {
        el.set_periodic(true);
    }
    if f(&v["origin"]) != 0.0 {
        el.set_origin(f(&v["origin"]))?;
    }
    let n = fs(&v["num"]);
    c.nums("tolerance on the guide", &[el.resolution(TOL3D)], &Value::from(vec![n[2]]));
    let (r, k, guide) = (f(&v["r"]), s.choix, el.adaptor());
    let g = || (s.s1.clone(), s.s2.clone(), guide.clone());
    let ((a, b, e), (a2, b2, e2)) = (g(), g());
    let (mut func, mut inv): (Box<dyn BlendFunction>, Box<dyn BlendFuncInv>) = match v["what"].as_i64().unwrap() {
        0 => {
            let (mut q, mut i) = (BlendFuncConstRad::new(a, b, e), BlendFuncConstRadInv::new(a2, b2, e2));
            q.set(r, k);
            q.set_section_shape(SectionShape::Rational);
            i.set(r, k);
            (Box::new(q), Box::new(i))
        }
        1 => {
            let law = law("evol_rad_s", s.first, r, s.last, 1.3 * r);
            let mut q = BlendFuncEvolRad::new(a, b, e, law.clone());
            let mut i = BlendFuncEvolRadInv::new(a2, b2, e2, law);
            q.set_choix(k);
            q.set_section_shape(SectionShape::Rational);
            i.set_choix(k);
            (Box::new(q), Box::new(i))
        }
        _ => {
            let (mut q, mut i) = (BlendFuncChamfer::new(a, b, e), BlendFuncChamfInv::new(a2, b2, e2));
            q.set(r, 0.7 * r, k);
            i.set(r, 0.7 * r, k);
            (Box::new(q), Box::new(i))
        }
    };
    let (d1, d2) = (Domain::from_face(&s.f1)?, Domain::from_face(&s.f2)?);
    let mut walk = Walking::new(s.s1.clone(), s.s2.clone(), d1, d2, Arc::new(el));
    walk.check2d(false);
    let (to, other) = if v["back"] == true { (s.first, s.last) } else { (s.last, s.first) };
    let start = vector(&fs(&v["start"]));
    let (q, i) = (&mut *func, &mut *inv);
    walk.perform(q, i, s.pdep, to, n[0], TOL3D, n[2], &start, n[1], true)?;
    if c.same("done", walk.is_done(), v["done"] == true) && walk.is_done() {
        walk.complete(q, i, other)?;
        let mut line = walk.line()?.clone();
        check_line(c, &line, v);
        if v["what"] == 0 {
            for p in line.points() {
                if let Some(bad) = no_ball(s, &guide, r, p)? {
                    c.say(format!("wrong by its formula at {}: {bad}", p.parameter()));
                }
            }
        }
        if c.bad.is_none() && line.nb_points() > 1 {
            let (a, b) = ends_of(&line);
            let mut app = AppFunc::new(&mut line, q, TOL3D, TOL2D)?;
            check_approx(c, &mut app, a, b, &v["app"]);
        }
    }
    Ok(())
}

/// What needs no kernel: a ball of the radius touches both faces at the two contacts, and its centre lies with them in the
/// plane across the guide.
fn no_ball(s: &Setup, guide: &CurveAdaptor, r: f64, p: &BlendPoint) -> Result<Option<String>> {
    let at = guide.d1(p.parameter())?;
    let across = at.d1.multiplied(1.0 / at.d1.magnitude());
    let mut centres = Vec::new();
    for (surf, (u, v), on) in [
        (&s.s1, p.parameters_on_s1()?, p.point_on_s1()),
        (&s.s2, p.parameters_on_s2()?, p.point_on_s2()),
    ] {
        let d = surf.d1(u, v)?;
        let off = d.p.distance(&on);
        let slope = Vec3::from_points(&at.p, &on).dot(&across);
        if off > 1.0e-9 * (1.0 + on.xyz().modulus()) || slope.abs() > 3.0e-3 {
            return Ok(Some(format!("a contact is {off:e} off its face, {slope:e} off the plane")));
        }
        // In the plane across the guide the centre lies on the normal of the face, laid into that plane.
        let n = d.d1u.crossed(&d.d1v);
        let n = n.subtracted(&across.multiplied(n.dot(&across)));
        let n = n.multiplied(r / n.magnitude());
        centres.push([on.xyz().added(n.xyz()), on.xyz().subtracted(n.xyz())]);
    }
    let gap = (0..4)
        .map(|i| centres[0][i / 2].subtracted(centres[1][i % 2]).modulus())
        .fold(f64::INFINITY, f64::min);
    Ok((gap > 3.0e-3).then(|| format!("the centres are {gap:e} apart, r {r}")))
}

/// `BlendFunc_ConstRad::AxeRot` at some places of the guide.
fn axes(s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let mut q = BlendFuncConstRad::new(s.s1.clone(), s.s2.clone(), s.guide.clone());
    let mut n = Vec::new();
    for w in fs(&v["at"]) {
        let a = q.axe_rot(w)?;
        push3(&mut n, *a.location());
        push_vec(&mut n, Vec3::from_dir(a.direction()));
    }
    c.nums("axes", &n, &v["axes"]);
    Ok(())
}

type Ends<C> = Result<(f64, f64, C)>;

fn circle(v: &mut Vec<f64>, r: Ends<Circ>) {
    let Ok((a, b, c)) = r else {
        return v.push(f64::NAN);
    };
    v.extend([a, b]);
    push3(v, *c.location());
    for d in [*c.axis(), c.x_axis(), c.y_axis()] {
        push_vec(v, Vec3::from_dir(d.direction()));
    }
    v.push(c.radius());
}

fn line(v: &mut Vec<f64>, r: Ends<Lin>) {
    let Ok((a, b, l)) = r else {
        return v.push(f64::NAN);
    };
    v.extend([a, b]);
    push3(v, *l.location());
    push_vec(v, Vec3::from_dir(l.direction()));
}

fn seven(v: &mut Vec<f64>, section: impl FnOnce(&mut [Pnt], &mut [Vec3]) -> Result<bool>) {
    let (mut p, mut t) = ([Pnt::default(); 7], [Vec3::default(); 7]);
    let Ok(ok) = section(&mut p, &mut t) else {
        return v.push(f64::NAN);
    };
    v.push(f64::from(ok as u8));
    p.iter().for_each(|p| push3(v, *p));
    if ok {
        t.iter().for_each(|t| push_vec(v, *t));
    }
}

/// The sections as circles, lines and points at three parameters, whether they are solutions or not.
fn sections(solid: &Solid, s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let at = fs(&v["at"]);
    let x = fs(&v["x"]);
    let (u1, v1, u2, v2) = (x[0], x[1], x[2], x[3]);
    let g = || (s.s1.clone(), s.s2.clone(), s.guide.clone());
    let radii = |a: f64, b: f64| law("", s.first, a, s.last, b);
    let mut check = |name: &str, one: &mut dyn FnMut(&mut Vec<f64>, f64)| {
        let mut n = Vec::new();
        at.iter().for_each(|w| one(&mut n, *w));
        c.nums(name, &n, &v[name]);
    };
    let (a, b, e) = g();
    let mut q = BlendFuncConstRad::new(a, b, e);
    q.set(1.0, s.choix);
    check("const_rad", &mut |n, w| circle(n, q.section_circ(w, u1, v1, u2, v2)));
    let (a, b, e) = g();
    let mut q = BlendFuncEvolRad::new(a, b, e, radii(0.9, 1.1));
    q.set_choix(s.choix);
    check("evol_rad", &mut |n, w| circle(n, q.section_circ(w, u1, v1, u2, v2)));
    let (a, b, e) = g();
    let mut q = BlendFuncChamfer::new(a, b, e);
    q.set(0.7, 0.8, s.choix);
    check("chamfer", &mut |n, w| line(n, q.section_lin(w, u1, v1, u2, v2)));
    let (a, b, e) = g();
    let mut q = BlendFuncChAsym::new(a, b, e);
    q.set(0.7, 0.8, s.choix);
    check("ch_asym", &mut |n, w| line(n, q.section_lin(w, u1, v1, u2, v2)));
    let (a, b, e) = g();
    let mut q = BlendFuncRuled::new(a, b, e);
    check("ruled", &mut |n, w| {
        seven(n, |p, t| q.get_section(w, u1, v1, u2, v2, p, t))
    });
    let edge = CurveAdaptor::BRep(Box::new(BRepAdaptorCurve::new(&solid.edge(&v["edge"])).unwrap()));
    let mut q = BlendFuncCSConstRad::new(s.s1.clone(), edge.clone(), s.guide.clone());
    q.set(1.0, s.choix);
    check("cs_const_rad", &mut |n, w| circle(n, q.section_circ(w, u1, v1, w)));
    check("cs_const_rad_points", &mut |n, w| {
        seven(n, |p, t| q.get_section(w, u1, v1, w, p, t))
    });
    let mut q = BlendFuncCSCircular::new(s.s1.clone(), edge, s.guide.clone(), radii(s.first, s.last));
    q.set(1.0, s.choix);
    check("cs_circular", &mut |n, w| circle(n, q.section_circ(w, u1, v1, w)));
    check("cs_circular_points", &mut |n, w| {
        seven(n, |p, t| q.get_section(w, u1, v1, w, p, t))
    });
    if v["arcs"].is_null() {
        return Ok(());
    }
    let (d1, d2) = (Domain::from_face(&s.f1)?, Domain::from_face(&s.f2)?);
    let (pc1, pc2) = (arc(&d1, &v["arcs"][0]), arc(&d2, &v["arcs"][1]));
    let (pc1, pc2) = (pc1.curve(), pc2.curve());
    let (y1, y2) = (f(&v["y"][0]), f(&v["y"][1]));
    let petit = v["petit"].as_i64().unwrap() as i32;
    let (a, b, e) = g();
    let mut q = SurfRstConstRad::new(a, b, pc2.clone(), e)?;
    q.set(1.0, petit);
    let mut at_plane = |w| q.set_param(w).and_then(|()| q.section_circ(w, u1, v1, y2));
    check("surf_rst_const_rad", &mut |n, w| circle(n, at_plane(w)));
    let (a, b, e) = g();
    let mut q = SurfRstEvolRad::new(a, b, pc2.clone(), e, radii(0.9, 1.1))?;
    q.set_choix(petit);
    let mut at_plane = |w| q.set_param(w).and_then(|()| q.section_circ(w, u1, v1, y2));
    check("surf_rst_evol_rad", &mut |n, w| circle(n, at_plane(w)));
    let (a, b, e) = g();
    let mut q = RstRstConstRad::new(a, pc1.clone(), b, pc2.clone(), e)?;
    q.set(20.0, s.choix);
    check("rst_rst_const_rad", &mut |n, w| circle(n, q.section_circ(w, y1, y2)));
    let (a, b, e) = g();
    let mut q = RstRstEvolRad::new(a, pc1.clone(), b, pc2.clone(), e, radii(20.0, 22.0))?;
    q.set_choix(s.choix);
    check("rst_rst_evol_rad", &mut |n, w| circle(n, q.section_circ(w, y1, y2)));
    Ok(())
}

/// The numbers of a free walk (`oracle/blend_free.cpp`).
struct How {
    tol3d: f64,
    tol2d: f64,
    step: f64,
    fleche: f64,
    pdep: f64,
    appro: bool,
    check2d: bool,
    shape: SectionShape,
    cont: Cont,
    degmax: i32,
    segmax: i32,
}

impl How {
    /// Only `BlendFunc_ConstRad` sets its kind of conversion for a linear section, the others leave it undefined.
    fn evol_shape(&self) -> SectionShape {
        match self.shape {
            SectionShape::Linear => SectionShape::Polynomial,
            s => s,
        }
    }

    fn new(v: &Value) -> How {
        let h = fs(&v["how"]);
        How {
            tol3d: h[0],
            tol2d: h[1],
            step: h[2],
            fleche: h[3],
            pdep: h[4],
            appro: h[5] != 0.0,
            check2d: h[6] != 0.0,
            shape: [
                SectionShape::Rational,
                SectionShape::QuasiAngular,
                SectionShape::Polynomial,
                SectionShape::Linear,
            ][h[7] as usize],
            // GeomAbs_Shape counts C0, G1, C1, G2, C2.
            cont: [Cont::C0, Cont::G1, Cont::C1, Cont::G2, Cont::C2][h[8] as usize],
            degmax: h[9] as i32,
            segmax: h[10] as i32,
        }
    }
}

fn free_law(v: &Value) -> Result<LawFunc> {
    let l = fs(&v["lawv"]);
    Ok(match v["law"].as_i64().unwrap() {
        0 | 1 => LawFunc::Linear(LawLinear::with_values(l[0], l[1], l[2], l[3])),
        2 => LawFunc::BSpFunc(LawS::build(l[0], l[1], l[2], l[3])?),
        4 => {
            let (first, r1, m1, m2, r2, last) = (l[0], l[1], l[2], l[3], l[4], l[5]);
            let mut c = LawComposite::with_bounds(first, last, 1e-9);
            let parts = c.laws_mut();
            parts.push(LawFunc::Constant(LawConstant::with_values(r1, first, m1)));
            parts.push(LawFunc::BSpFunc(LawS::build(m1, r1, m2, r2)?));
            parts.push(LawFunc::Constant(LawConstant::with_values(r2, m2, last)));
            LawFunc::Composite(c)
        }
        _ => {
            let p: Vec<Pnt2d> = l.chunks(2).map(|c| Pnt2d::new(c[0], c[1])).collect();
            LawFunc::BSpFunc(LawInterpol::build(&p, false)?)
        }
    })
}

/// The numbers of one query, or NaN when it raises.
fn tried(v: &mut Vec<f64>, f: impl FnOnce(&mut Vec<f64>) -> Result<()>) {
    let n = v.len();
    if f(v).is_err() {
        v.truncate(n);
        v.push(f64::NAN);
    }
}

/// Everything that a blend function tells at a parameter of the guide, as `queries` of the oracle.
fn queries<F: BlendAppFunction + ?Sized>(
    f: &mut F,
    w: f64,
    x: &Vector,
    tol: f64,
    point: impl FnOnce(Pnt, Pnt) -> BlendPoint,
) -> Vec<f64> {
    let mut v = Vec::new();
    let (n, m) = (f.nb_variables(), f.nb_equations());
    let flag = |b: bool| f64::from(b as u8);
    tried(&mut v, |v| {
        f.set_param(w)?;
        let (mut r, mut d) = (Vector::new(1, m), Matrix::new(1, m, 1, n));
        v.push(flag(f.value(x, &mut r)));
        (1..=m).for_each(|i| v.push(r[i]));
        v.push(flag(f.derivatives(x, &mut d)));
        (1..=m).for_each(|i| (1..=n).for_each(|j| v.push(d.value(i, j))));
        v.push(flag(f.values(x, &mut r, &mut d)));
        for i in 1..=m {
            v.push(r[i]);
            (1..=n).for_each(|j| v.push(d.value(i, j)));
        }
        occt_blend::blend::raised(f)
    });
    tried(&mut v, |v| {
        v.push(flag(f.is_solution(x, tol)?));
        push3(v, f.pnt1());
        push3(v, f.pnt2());
        v.push(flag(f.is_rational()));
        Ok(())
    });
    tried(&mut v, |v| {
        v.push(f.get_minimal_distance()?);
        Ok(())
    });
    tried(&mut v, |v| {
        v.push(f.get_section_size()?);
        Ok(())
    });
    let mut shape = (0, 0, 0, 0);
    tried(&mut v, |v| {
        shape = f.get_shape()?;
        v.extend([shape.0, shape.1, shape.2, shape.3].map(f64::from));
        Ok(())
    });
    if shape.0 < 1 || shape.1 < 1 {
        return v;
    }
    let (np, nk, n2) = (shape.0 as usize, shape.1 as usize, shape.3);
    tried(&mut v, |v| {
        let (mut k, mut u) = (vec![0.0; nk], vec![0; nk]);
        f.knots(&mut k)?;
        f.mults(&mut u)?;
        v.extend(with_mults(&k, &u));
        Ok(())
    });
    tried(&mut v, |v| {
        let mut k = vec![0.0; np];
        f.get_minimal_weight(&mut k)?;
        v.extend(k);
        Ok(())
    });
    let pairs = |v: &mut Vec<f64>, a: &Vector, b: &Vector| {
        (1..=a.length()).for_each(|i| v.extend([a[i], b[i]]));
    };
    tried(&mut v, |v| {
        let (mut a, mut b) = (Vector::new(1, np as i32), Vector::new(1, np as i32));
        f.get_tolerance_uv(1e-4, 1e-3, 0.01, &mut a, &mut b)?;
        pairs(v, &a, &b);
        Ok(())
    });
    tried(&mut v, |v| {
        let mut a = Vector::new(1, n);
        f.get_tolerance(&mut a, 1e-3)?;
        v.extend(a.as_slice());
        Ok(())
    });
    tried(&mut v, |v| {
        let (mut a, mut b) = (Vector::new(1, n), Vector::new(1, n));
        f.get_bounds(&mut a, &mut b)?;
        pairs(v, &a, &b);
        Ok(())
    });
    for s in [Cont::C0, Cont::C1, Cont::C2] {
        tried(&mut v, |v| {
            let k = f.nb_intervals(s)?;
            let mut t = vec![0.0; k as usize + 1];
            f.intervals(&mut t, s)?;
            v.push(f64::from(k));
            v.extend(t);
            Ok(())
        });
    }
    for i in 1..=n2 {
        tried(&mut v, |v| {
            let (a, b) = f.resolution(i, 1e-3)?;
            v.extend([a, b]);
            Ok(())
        });
    }
    let at = point(f.pnt1(), f.pnt2());
    let (mut p, mut q, mut g) = (vec![Pnt::default(); np], [Pnt2d::default(); 2], vec![0.0; np]);
    let (mut dp, mut dq, mut dg) = (vec![Vec3::default(); np], [Vec2d::default(); 2], vec![0.0; np]);
    let (mut d2p, mut d2q, mut d2g) = (vec![Vec3::default(); np], [Vec2d::default(); 2], vec![0.0; np]);
    let n2 = n2 as usize;
    tried(&mut v, |v| {
        f.section_d0(&at, &mut p, &mut q, &mut g)?;
        for i in 0..np {
            push3(v, p[i]);
            v.push(g[i]);
        }
        q.iter().take(n2).for_each(|q| v.extend([q.x(), q.y()]));
        Ok(())
    });
    tried(&mut v, |v| {
        let ok = f.section_d1(&at, &mut p, &mut dp, &mut q, &mut dq, &mut g, &mut dg)?;
        v.push(flag(ok));
        if ok {
            for i in 0..np {
                push3(v, p[i]);
                v.push(g[i]);
                push_vec(v, dp[i]);
                v.push(dg[i]);
            }
            (0..n2).for_each(|i| v.extend([q[i].x(), q[i].y(), dq[i].x(), dq[i].y()]));
        }
        Ok(())
    });
    tried(&mut v, |v| {
        let ok = f.section_d2(
            &at, &mut p, &mut dp, &mut d2p, &mut q, &mut dq, &mut d2q, &mut g, &mut dg, &mut d2g,
        )?;
        v.push(flag(ok));
        if ok {
            for i in 0..np {
                push3(v, p[i]);
                v.push(g[i]);
                push_vec(v, dp[i]);
                v.push(dg[i]);
                push_vec(v, d2p[i]);
                v.push(d2g[i]);
            }
            (0..n2).for_each(|i| v.extend([q[i].x(), q[i].y(), dq[i].x(), dq[i].y(), d2q[i].x(), d2q[i].y()]));
        }
        Ok(())
    });
    v
}

fn check_queries<F: BlendAppFunction + ?Sized>(
    c: &mut Cmp,
    f: &mut F,
    v: &Value,
    tol: f64,
    point: fn(Pnt, Pnt, f64, &Vector) -> BlendPoint,
) {
    for (i, at) in v["at"].as_array().unwrap().iter().enumerate() {
        let (w, x) = (occt_testkit::f(&at["w"]), vector(&fs(&at["x"])));
        let n = queries(f, w, &x, tol, |a, b| point(a, b, w, &x));
        c.nums(&format!("queries at {i}"), &n, &at["q"]);
    }
}

/// Where a free walk goes first, and where it is completed to.
fn ways(s: &Setup, v: &Value) -> (f64, f64) {
    if v["back"] == true {
        (s.first, s.last)
    } else {
        (s.last, s.first)
    }
}

/// The section at a parameter by the solver alone, as `solveFree` of the oracle.
fn solved<F: BlendAppFunction + ?Sized>(func: &mut F, w: f64, start: &Vector, tol3d: f64) -> Result<Option<Vector>> {
    func.set_param(w)?;
    let n = func.nb_variables();
    let (mut tol, mut inf, mut sup) = (Vector::new(1, n), Vector::new(1, n), Vector::new(1, n));
    func.get_tolerance(&mut tol, tol3d)?;
    func.get_bounds(&mut inf, &mut sup)?;
    let mut rs = FunctionSetRoot::with_tolerance(func, &tol, 30);
    rs.perform_bounded(func, start, &inf, &sup, false);
    occt_blend::blend::raised(func)?;
    if !rs.is_done() {
        return Ok(None);
    }
    let sol = rs.root()?.clone();
    Ok(func.is_solution(&sol, tol3d)?.then_some(sol))
}

fn free_surfaces(s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let h = How::new(v);
    let (r, r2, angle) = (f(&v["r"]), f(&v["r2"]), f(&v["angle"]));
    let g = || (s.s1.clone(), s.s2.clone(), s.guide.clone());
    let ((a, b, e), (a2, b2, e2)) = (g(), g());
    let k = s.choix;
    let (mut func, mut inv): (Box<dyn BlendFunction>, Box<dyn BlendFuncInv>) = match v["fn"].as_str().unwrap() {
        "const_rad" => {
            let (mut q, mut i) = (BlendFuncConstRad::new(a, b, e), BlendFuncConstRadInv::new(a2, b2, e2));
            q.set(r, k);
            q.set_section_shape(h.shape);
            i.set(r, k);
            (Box::new(q), Box::new(i))
        }
        "evol_rad" => {
            let l = free_law(v)?;
            let (mut q, mut i) = (
                BlendFuncEvolRad::new(a, b, e, l.clone()),
                BlendFuncEvolRadInv::new(a2, b2, e2, l),
            );
            q.set_choix(k);
            q.set_section_shape(h.evol_shape());
            i.set_choix(k);
            (Box::new(q), Box::new(i))
        }
        "chamfer" => {
            let (mut q, mut i) = (BlendFuncChamfer::new(a, b, e), BlendFuncChamfInv::new(a2, b2, e2));
            q.set(r, r2, k);
            i.set(r, r2, k);
            (Box::new(q), Box::new(i))
        }
        "ch_asym" => {
            let (mut q, mut i) = (BlendFuncChAsym::new(a, b, e), BlendFuncChAsymInv::new(a2, b2, e2));
            q.set(r, angle, k);
            i.set(r, angle, k);
            (Box::new(q), Box::new(i))
        }
        "const_throat" => {
            let (mut q, mut i) = (
                BlendFuncConstThroat::new(a, b, e),
                BlendFuncConstThroatInv::new(a2, b2, e2),
            );
            q.set(r, r, k);
            i.set(r, r, k);
            (Box::new(q), Box::new(i))
        }
        _ => {
            let (mut q, mut i) = (
                BlendFuncConstThroatWithPenetration::new(a, b, e),
                BlendFuncConstThroatWithPenetrationInv::new(a2, b2, e2),
            );
            q.set(r, r2, k);
            i.set(r, r2, k);
            (Box::new(q), Box::new(i))
        }
    };
    let tolguide = s.el.resolution(h.tol3d);
    let (d1, d2) = (Domain::from_face(&s.f1)?, Domain::from_face(&s.f2)?);
    let mut w = Walking::new(s.s1.clone(), s.s2.clone(), d1, d2, s.el.clone());
    w.check2d(h.check2d);
    if v["known"].is_array() {
        let mut known = Vec::new();
        for q in [0.15, 0.8, 0.5] {
            let u = s.first + q * (s.last - s.first);
            let Some(x) = solved(&mut *func, u, &vector(&fs(&v["start"])), h.tol3d)? else {
                continue;
            };
            let (a, b) = (func.point_on_s1(), func.point_on_s2());
            w.add_singular_point(BlendPoint::new_ss(a, b, u, x[1], x[2], x[3], x[4]));
            known.push(u);
        }
        c.nums("known sections", &known, &v["known"]);
    }
    let mut sol = vector(&fs(&v["start"]));
    let (mut p1, mut p2) = (State::Unknown, State::Unknown);
    let mut ok = w.perform_first_section(&mut *func, h.pdep, &mut sol, h.tol3d, tolguide, &mut p1, &mut p2)?;
    let first = [f64::from(ok as u8), p1 as i32 as f64, p2 as i32 as f64];
    c.nums("first section", &first, &v["first"]);
    c.nums("first solution", sol.as_slice(), &v["sol"]);
    let (q, i) = (&mut *func, &mut *inv);
    let mut from = h.pdep;
    let (to, other) = ways(s, v);
    let parts = v["parts"].as_i64().unwrap_or(0);
    let (out1, out2) = (p1 == State::Out, p2 == State::Out);
    if !ok && (out1 || out2) {
        let (mut at, mut x) = (from, sol.clone());
        ok = w.perform_first_section_on_rst(q, i, h.pdep, to, &sol, h.tol3d, tolguide, out1, out2, &mut at, &mut x)?;
        if !c.same("start moved", ok, v["moved"] == true) {
            return Ok(());
        }
        if ok {
            c.nums("moved to", &[at], &Value::Array(vec![v["at0"].clone()]));
            c.nums("moved solution", x.as_slice(), &v["in"]);
            (from, sol) = (at, x);
        }
    }
    if !ok {
        return Ok(());
    }
    let part = if parts != 0 { from + 0.4 * (to - from) } else { to };
    w.perform(q, i, from, part, h.step, h.tol3d, tolguide, &sol, h.fleche, h.appro)?;
    if !c.same("done", w.is_done(), v["done"] == true) || !w.is_done() {
        return Ok(());
    }
    if parts != 0 {
        let more = if parts == 1 {
            w.continu(q, i, to)?
        } else {
            w.continu_on(q, i, to, parts == 2)?
        };
        c.same("went on", more, v["more"] == true);
        c.same("sections then", w.line()?.nb_points() as u64, v["n1"].as_u64().unwrap());
    }
    w.complete(q, i, other)?;
    let mut line = w.line()?.clone();
    check_line(c, &line, v);
    if c.bad.is_some() {
        return Ok(());
    }
    check_queries(c, q, v, h.tol3d, |a, b, w, x| {
        BlendPoint::new_ss(a, b, w, x[1], x[2], x[3], x[4])
    });
    let ends = ends_of(&line);
    let mut app = AppFunc::new(&mut line, q, h.tol3d, h.tol2d)?;
    check_approx_with(
        c,
        &mut app,
        ends,
        (h.tol3d, h.tol2d),
        (h.cont, h.degmax, h.segmax),
        &v["app"],
    );
    Ok(())
}

/// Everything that an inverse function tells at one point, as `inverse` of the oracle. The traits of the inverse
/// functions have the same four queries, but no trait in common.
macro_rules! inverse {
    ($v:expr, $f:expr, $x:expr, $tol:expr) => {{
        let (f, x) = (&mut $f, vector(&$x));
        let (n, m) = (f.nb_variables(), f.nb_equations());
        let flag = |b: bool| f64::from(b as u8);
        tried($v, |v| {
            let mut r = Vector::new(1, m);
            v.push(flag(FunctionSet::value(f, &x, &mut r)));
            (1..=m).for_each(|i| v.push(r[i]));
            occt_blend::blend::raised(f)
        });
        tried($v, |v| {
            let mut d = Matrix::new(1, m, 1, n);
            v.push(flag(FunctionSetWithDerivatives::derivatives(f, &x, &mut d)));
            (1..=m).for_each(|i| (1..=n).for_each(|j| v.push(d.value(i, j))));
            occt_blend::blend::raised(f)
        });
        tried($v, |v| {
            let (mut r, mut d) = (Vector::new(1, m), Matrix::new(1, m, 1, n));
            v.push(flag(FunctionSetWithDerivatives::values(f, &x, &mut r, &mut d)));
            for i in 1..=m {
                v.push(r[i]);
                (1..=n).for_each(|j| v.push(d.value(i, j)));
            }
            occt_blend::blend::raised(f)
        });
        tried($v, |v| {
            let (mut a, mut b, mut c) = (Vector::new(1, n), Vector::new(1, n), Vector::new(1, n));
            f.get_tolerance(&mut a, $tol)?;
            f.get_bounds(&mut b, &mut c)?;
            (1..=n).for_each(|i| v.extend([a[i], b[i], c[i]]));
            Ok(())
        });
        tried($v, |v| {
            v.push(flag(f.is_solution(&x, $tol)?));
            Ok(())
        });
    }};
}

/// Every function at one point, whether it is a solution or not: the point of the edge itself, or one beside it.
fn probe(solid: &Solid, s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let h = How::new(v);
    let (r, r2, w, tol) = (f(&v["r"]), f(&v["r2"]), f(&v["w"]), h.tol3d);
    let x = fs(&v["x"]);
    let y = fs(&v["y"]);
    let k = s.choix;
    let law = || free_law(v);
    let g = || (s.s1.clone(), s.s2.clone(), s.guide.clone());
    macro_rules! four {
        ($name:expr, $new:expr, $set:expr) => {{
            let mut q = $new;
            #[allow(clippy::redundant_closure_call)]
            $set(&mut q);
            let n = queries(&mut q, w, &vector(&x), tol, |a, b| {
                BlendPoint::new_ss(a, b, w, x[0], x[1], x[2], x[3])
            });
            c.nums($name, &n, &v[$name]);
        }};
    }
    let (a, b, e) = g();
    four!(
        "const_rad",
        BlendFuncConstRad::new(a, b, e),
        |q: &mut BlendFuncConstRad| {
            q.set(r, k);
            q.set_section_shape(h.shape);
        }
    );
    let (a, b, e) = g();
    four!(
        "evol_rad",
        BlendFuncEvolRad::new(a, b, e, law()?),
        |q: &mut BlendFuncEvolRad| {
            q.set_choix(k);
            q.set_section_shape(h.evol_shape());
        }
    );
    let (a, b, e) = g();
    four!("chamfer", BlendFuncChamfer::new(a, b, e), |q: &mut BlendFuncChamfer| q
        .set(r, r2, k));
    let (a, b, e) = g();
    four!("ch_asym", BlendFuncChAsym::new(a, b, e), |q: &mut BlendFuncChAsym| q
        .set(r, 0.7, k));
    let (a, b, e) = g();
    four!(
        "const_throat",
        BlendFuncConstThroat::new(a, b, e),
        |q: &mut BlendFuncConstThroat| q.set(r, r, k)
    );
    let (a, b, e) = g();
    four!(
        "const_throat_pen",
        BlendFuncConstThroatWithPenetration::new(a, b, e),
        |q: &mut BlendFuncConstThroatWithPenetration| q.set(r, r2, k)
    );
    let (a, b, e) = g();
    four!("ruled", BlendFuncRuled::new(a, b, e), |_: &mut BlendFuncRuled| ());
    let edge = || CurveAdaptor::BRep(Box::new(BRepAdaptorCurve::new(&solid.edge(&v["edge"])).unwrap()));
    let mut q = BlendFuncCSConstRad::new(s.s1.clone(), edge(), s.guide.clone());
    q.set(r, k);
    let at = |a, b| BlendPoint::new_sc(a, b, w, x[0], x[1], w);
    let n = queries(&mut q, w, &vector(&[x[0], x[1], w]), tol, at);
    c.nums("cs_const_rad", &n, &v["cs_const_rad"]);
    let along = LawFunc::Linear(LawLinear::with_values(s.first, s.first, s.last, s.last));
    let mut q = BlendFuncCSCircular::new(s.s1.clone(), edge(), s.guide.clone(), along);
    q.set(r, k);
    let n = queries(&mut q, w, &vector(&x[..2]), tol, at);
    c.nums("cs_circular", &n, &v["cs_circular"]);
    if v["arcs"].is_null() {
        return Ok(());
    }
    let (d1, d2) = (Domain::from_face(&s.f1)?, Domain::from_face(&s.f2)?);
    let (c1, c2) = (arc(&d1, &v["arcs"][0]), arc(&d2, &v["arcs"][1]));
    for on in [false, true] {
        let mut n = Vec::new();
        let (a, z) = if on {
            (c1.curve(), [y[0], w, x[2], x[3]])
        } else {
            (c2.curve(), [y[1], w, x[0], x[1]])
        };
        macro_rules! go {
            ($new:ident ( $($more:expr),* ), $($set:ident ( $($arg:expr),* )),*) => {{
                let (s1, s2, e) = g();
                let mut q = $new::new(s1, s2, e $(, $more)*);
                $(q.$set($($arg),*);)*
                q.set_curve(on, a)?;
                inverse!(&mut n, q, z, tol);
            }};
        }
        go!(BlendFuncConstRadInv(), set(r, k));
        go!(BlendFuncEvolRadInv(law()?), set_choix(k));
        go!(BlendFuncChamfInv(), set(r, r2, k));
        go!(BlendFuncChAsymInv(), set(r, 0.7, k));
        go!(BlendFuncConstThroatInv(), set(r, r, k));
        go!(BlendFuncConstThroatWithPenetrationInv(), set(r, r2, k));
        go!(BlendFuncRuledInv(),);
        let name = if on { "inv1" } else { "inv2" };
        c.nums(name, &n, &v[name]);
    }
    let side = v["side"].as_i64().unwrap() as i32;
    let p = s.el.d1(w)?.p;
    let mut n = Vec::new();
    let (s1, gd, hc2) = (|| s.s1.clone(), || s.guide.clone(), || on(&c2, &s.s2));
    let mut q = SurfCurvConstRadInv::new(s1(), hc2(), gd());
    q.set_curve(c1.curve())?;
    q.set(r, side);
    inverse!(&mut n, q, [w, y[1], y[0]], tol);
    let mut q = SurfCurvEvolRadInv::new(s1(), hc2(), gd(), law()?);
    q.set_curve(c1.curve())?;
    q.set_choix(side);
    inverse!(&mut n, q, [w, y[1], y[0]], tol);
    let mut q = SurfPointConstRadInv::new(s1(), gd());
    q.set(r, side);
    q.set_point(p)?;
    inverse!(&mut n, q, [w, x[0], x[1]], tol);
    let mut q = SurfPointEvolRadInv::new(s1(), gd(), law()?);
    q.set_choix(side);
    q.set_point(p)?;
    inverse!(&mut n, q, [w, x[0], x[1]], tol);
    let mut q = CurvPointRadInv::new(gd(), hc2());
    q.set_choix(side);
    q.set_point(p)?;
    inverse!(&mut n, q, [w, y[1]], tol);
    c.nums("others", &n, &v["others"]);
    let (p1, p2) = (|| c1.curve().clone(), || c2.curve().clone());
    let three = vector(&[x[0], x[1], y[1]]);
    let at = |a, b| BlendPoint::new_sc(a, b, w, x[0], x[1], y[1]);
    let mut q = SurfRstConstRad::new(s1(), s.s2.clone(), p2(), gd())?;
    q.set(r, side);
    q.set_section_shape(h.evol_shape());
    c.nums(
        "surf_rst_const",
        &queries(&mut q, w, &three, tol, at),
        &v["surf_rst_const"],
    );
    let mut q = SurfRstEvolRad::new(s1(), s.s2.clone(), p2(), gd(), law()?)?;
    q.set_choix(side);
    q.set_section_shape(h.evol_shape());
    c.nums(
        "surf_rst_evol",
        &queries(&mut q, w, &three, tol, at),
        &v["surf_rst_evol"],
    );
    let two = vector(&y);
    let at = |a, b| BlendPoint::new_cc(a, b, w, y[0], y[1]);
    let mut q = RstRstConstRad::new(s1(), p1(), s.s2.clone(), p2(), gd())?;
    q.set(r, k);
    q.set_section_shape(h.evol_shape());
    c.nums("rst_rst_const", &queries(&mut q, w, &two, tol, at), &v["rst_rst_const"]);
    let mut q = RstRstEvolRad::new(s1(), p1(), s.s2.clone(), p2(), gd(), law()?)?;
    q.set_choix(k);
    q.set_section_shape(h.evol_shape());
    c.nums("rst_rst_evol", &queries(&mut q, w, &two, tol, at), &v["rst_rst_evol"]);
    Ok(())
}

/// The section at the start.
fn free_start<F: BlendAppFunction + ?Sized>(c: &mut Cmp, func: &mut F, v: &Value, h: &How) -> Result<Option<Vector>> {
    func.set_param(h.pdep)?;
    let n = func.nb_variables();
    let (mut tol, mut inf, mut sup) = (Vector::new(1, n), Vector::new(1, n), Vector::new(1, n));
    func.get_tolerance(&mut tol, h.tol3d)?;
    func.get_bounds(&mut inf, &mut sup)?;
    let mut rs = FunctionSetRoot::with_tolerance(func, &tol, 30);
    rs.perform_bounded(func, &vector(&fs(&v["start"])), &inf, &sup, false);
    occt_blend::blend::raised(func)?;
    let sol = if rs.is_done() { Some(rs.root()?.clone()) } else { None };
    let ok = match &sol {
        Some(x) => func.is_solution(x, h.tol3d)?,
        None => false,
    };
    if v["ok"].is_null() || !c.same("a section at the start", ok, v["ok"] == true) || !ok {
        return Ok(None);
    }
    let sol = sol.unwrap();
    c.nums("first solution", sol.as_slice(), &v["sol"]);
    Ok(Some(sol))
}

fn free_restriction(solid: &Solid, s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let h = How::new(v);
    let (d1, d2) = (Domain::from_face(&s.f1)?, Domain::from_face(&s.f2)?);
    let pc2 = arc(&d2, &v["arc"]);
    let (mut func, mut inv, mut invp, mut invc) = to_restriction(solid, s, v, &s.s2, &pc2)?;
    let Some(sol) = free_start(c, &mut *func, v, &h)? else {
        return Ok(());
    };
    let tolguide = s.el.resolution(h.tol3d);
    let (to, other) = ways(s, v);
    let mut w = SurfRstLineBuilder::new(s.s1.clone(), d1, s.s2.clone(), pc2, d2);
    let (q, i, ip, ic) = (&mut *func, &mut *inv, &mut *invp, &mut *invc);
    w.perform(
        q, i, ip, ic, h.pdep, to, h.step, h.tol3d, h.tol2d, tolguide, &sol, h.fleche, h.appro,
    )?;
    if !c.same("done", w.is_done(), v["done"] == true) || !w.is_done() {
        return Ok(());
    }
    w.complete(q, i, ip, ic, other)?;
    let mut line = w.line()?.clone();
    check_line(c, &line, v);
    let lost = [w.decroch_start(), w.decroch_end()].map(|b| f64::from(b as u8));
    c.nums("contact lost", &lost, &v["lost"]);
    if c.bad.is_some() {
        return Ok(());
    }
    check_queries(c, q, v, h.tol3d, |a, b, w, x| {
        BlendPoint::new_sc(a, b, w, x[1], x[2], x[3])
    });
    let ends = ends_of(&line);
    let mut app = AppFuncRst::new(&mut line, q, h.tol3d, h.tol2d)?;
    let how = (h.cont, h.degmax, h.segmax);
    check_approx_with(c, &mut app, ends, (h.tol3d, h.tol2d), how, &v["app"]);
    Ok(())
}

fn free_restrictions(solid: &Solid, s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let h = How::new(v);
    let (d1, d2) = (Domain::from_face(&s.f1)?, Domain::from_face(&s.f2)?);
    let (pc1, pc2) = (arc(&d1, &v["arcs"][0]), arc(&d2, &v["arcs"][1]));
    let ((mut func, mut v1, mut v2), (mut x1, mut x2)) = on_both(solid, s, v, &s.s1, &s.s2, &pc1, &pc2)?;
    let Some(sol) = free_start(c, &mut *func, v, &h)? else {
        return Ok(());
    };
    let tolguide = s.el.resolution(h.tol3d);
    let (to, other) = ways(s, v);
    let mut w = RstRstLineBuilder::new(s.s1.clone(), pc1, d1, s.s2.clone(), pc2, d2);
    let (q, v1, v2) = (&mut *func, &mut *v1, &mut *v2);
    w.perform(
        q, v1, &mut x1, v2, &mut x2, h.pdep, to, h.step, h.tol3d, tolguide, &sol, h.fleche, h.appro,
    )?;
    if !c.same("done", w.is_done(), v["done"] == true) || !w.is_done() {
        return Ok(());
    }
    w.complete(q, v1, &mut x1, v2, &mut x2, other)?;
    let mut line = w.line()?.clone();
    check_line(c, &line, v);
    let lost = [
        w.decroch1_start(),
        w.decroch1_end(),
        w.decroch2_start(),
        w.decroch2_end(),
    ];
    c.nums("contact lost", &lost.map(|b| f64::from(b as u8)), &v["lost"]);
    if c.bad.is_some() {
        return Ok(());
    }
    check_queries(c, q, v, h.tol3d, |a, b, w, x| BlendPoint::new_cc(a, b, w, x[1], x[2]));
    let ends = ends_of(&line);
    let mut app = AppFuncRstRst::new(&mut line, q, h.tol3d, h.tol2d)?;
    let how = (h.cont, h.degmax, h.segmax);
    check_approx_with(c, &mut app, ends, (h.tol3d, h.tol2d), how, &v["app"]);
    Ok(())
}

fn domain_numbers(f: &Face) -> Vec<f64> {
    let d = Domain::from_face(f).unwrap();
    let mut v = Vec::new();
    for a in d.arcs() {
        let c = a.curve();
        let (first, last) = (c.first_parameter(), c.last_parameter());
        v.extend([first, last]);
        for w in [first, 0.3 * first + 0.7 * last, last] {
            let r = c.d1(w).unwrap();
            v.extend([r.p.x(), r.p.y(), r.d1.x(), r.d1.y()]);
        }
        d.init_vertex_iterator(a).unwrap();
        while d.more_vertex() {
            let x = d.vertex().unwrap();
            v.extend([x.parameter(a).unwrap(), x.resolution(a).unwrap()]);
            d.next_vertex();
        }
    }
    v
}

fn read_solid(v: &Value) -> Solid {
    let shape = occt_topo::brep_tools::read(v["brep"].as_str().unwrap()).unwrap().shape;
    let (mut faces, mut edges) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    map_shapes(&shape, ShapeEnum::Face, &mut faces);
    map_shapes(&shape, ShapeEnum::Edge, &mut edges);
    Solid { faces, edges }
}

fn run(file: &str) -> Report {
    let mut rep = Report {
        ag: Agreement::default(),
        wrong: Vec::new(),
        cases: 0,
        good: 0,
    };
    let mut solids: BTreeMap<String, Solid> = BTreeMap::new();
    let only = std::env::var("BLEND_CASE").ok().and_then(|s| s.parse::<usize>().ok());
    for (n, v) in golden(file).iter().enumerate() {
        if v["kind"] == "solid" {
            let solid = read_solid(v);
            let name = format!("#{n} domains of {}", v["name"].as_str().unwrap());
            let mut c = Cmp {
                name,
                ag: &mut rep.ag,
                bad: None,
            };
            for (i, want) in v["domains"].as_array().unwrap().iter().enumerate() {
                let f = Face::try_from(solid.faces.find_key(i + 1).oriented(Orientation::Forward)).unwrap();
                c.nums(&format!("face {}", i + 1), &domain_numbers(&f), want);
            }
            rep.cases += 1;
            match c.bad {
                Some(b) => rep.wrong.push(format!("{}: {b}", c.name)),
                None => rep.good += 1,
            }
            solids.insert(v["name"].as_str().unwrap().to_string(), solid);
            continue;
        }
        if only.is_some_and(|o| o != n) {
            continue;
        }
        rep.cases += 1;
        let solid = &solids[v["solid"].as_str().unwrap()];
        let kind = v["kind"].as_str().unwrap();
        let what = v["fn"]
            .as_str()
            .unwrap_or(if v["evol"] == true { "evol" } else { "const" });
        let way = v["way"].as_str().unwrap_or("");
        let name = format!(
            "#{n} {kind} {way} {} edge {} {what}",
            v["solid"].as_str().unwrap(),
            v["edge"]
        );
        let s = setup(solid, v);
        if std::env::var_os("BLEND_TRACE").is_some() {
            eprintln!("{name}");
        }
        let mut c = Cmp {
            name,
            ag: &mut rep.ag,
            bad: None,
        };
        let one = std::panic::AssertUnwindSafe(|| match kind {
            "ss" => between_surfaces(&s, v, &mut c),
            "way" => by_a_way(&s, v, &mut c),
            "cs" => to_curve(solid, &s, v, &mut c),
            "cs_free" => to_curve_free(solid, &s, v, &mut c),
            "axe" => axes(&s, v, &mut c),
            "guide" => along_a_spline(&s, v, &mut c),
            "section" => sections(solid, &s, v, &mut c),
            "sr" | "back" => on_restriction(solid, &s, v, &mut c),
            "free" => free_surfaces(&s, v, &mut c),
            "probe" => probe(solid, &s, v, &mut c),
            "free_sr" => free_restriction(solid, &s, v, &mut c),
            "free_rr" => free_restrictions(solid, &s, v, &mut c),
            _ => between_restrictions(solid, &s, v, &mut c),
        });
        let r = std::panic::catch_unwind(one).unwrap_or_else(|_| {
            c.say("panic".into());
            Ok(())
        });
        match r {
            Err(e) if v["raised"] != true => c.say(format!("error: {e}")),
            Ok(()) if v["raised"] == true && c.bad.is_none() => c.say("no exception, OCCT has one".into()),
            _ => {}
        }
        match c.bad {
            Some(b) => rep.wrong.push(format!("{}: {b}", c.name)),
            None => rep.good += 1,
        }
    }
    eprintln!(
        "{file}: {} of {} cases equal; {} of {} numbers",
        rep.good, rep.cases, rep.ag.exact, rep.ag.compared
    );
    let show = std::env::var("BLEND_SHOW")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(25);
    rep.wrong.iter().take(show).for_each(|w| eprintln!("  {w}"));
    rep
}

#[test]
fn walkers_on_a_few_solids() {
    let r = run("blend_walk");
    assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
}

#[test]
fn ways_of_a_fillet_on_a_few_solids() {
    let r = run("blend_ways");
    assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
}

#[test]
fn a_smoothed_surface() {
    let r = run("blend_smooth");
    assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_smoothed_surfaces() {
    let r = run("blend_smooth_all");
    assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn ways_of_a_fillet_like_occt() {
    for file in ["blend_ways_all", "blend_sections_all"] {
        let r = run(file);
        assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
    }
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn walkers_like_occt() {
    let r = run("blend_walk_all");
    assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
}

/// Cases of `blend_free` on several solids, one of each kind and outcome.
#[test]
fn walks_with_chance_numbers() {
    let r = run("blend_free");
    assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn nasty_solids_like_occt() {
    let r = run("blend_nasty_all");
    assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
}

#[test]
fn walks_to_a_curve_go_back_to_the_start() {
    let r = run("blend_cs_back");
    assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
}

#[test]
fn walks_that_end_at_a_pole() {
    let r = run("blend_walk_to_pole");
    assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
}

/// Cases of `blend_rest` and `blend_free` on a few solids of `blend_more.hxx`.
#[test]
fn walks_on_more_solids() {
    let r = run("blend_more");
    assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn walks_on_many_more_solids() {
    let r = run("blend_more_all");
    assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
}

/// A walk whose tolerance on the guide is 0 has to end, or to fail. OCCT halves the step for ever, too.
#[test]
#[ignore = "fault: a walk with a tolerance of 0 on the guide never ends"]
fn a_walk_without_a_tolerance_on_the_guide_ends() {
    let (tell, told) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let mut ag = Agreement::default();
        let mut solid = None;
        for v in golden("blend_walk_no_tolerance") {
            if v["kind"] == "solid" {
                solid = Some(read_solid(&v));
                continue;
            }
            let solid = solid.as_ref().unwrap();
            let mut s = setup(solid, &v);
            s.tolguide = 0.0;
            let mut c = Cmp {
                name: String::new(),
                ag: &mut ag,
                bad: None,
            };
            let _ = on_restriction(solid, &s, &v, &mut c);
        }
        tell.send(()).unwrap();
    });
    assert!(told.recv_timeout(std::time::Duration::from_secs(20)).is_ok(), "still walking after 20 s");
}

/// The files of `oracle/blend_nasty.cpp` and `oracle/blend_free.cpp`: `BLEND_FILES` holds their paths without `.json`,
/// separated by blanks.
#[test]
#[ignore = "needs BLEND_FILES"]
fn files_like_occt() {
    let files = std::env::var("BLEND_FILES").unwrap_or_default();
    let mut wrong = Vec::new();
    for file in files.split_whitespace() {
        let r = run(file);
        wrong.extend(r.wrong.iter().map(|w| format!("{file} {w}")));
    }
    assert!(wrong.is_empty(), "{} wrong, {}", wrong.len(), wrong[0]);
}
