// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The walkers of `BRepBlend` against `oracle/blend_walk.cpp`: every section, the ends with their transitions, and the
//! surface approximated through the sections.

use std::collections::BTreeMap;
use std::sync::Arc;

use occt_blend::blend::{
    BlendAppFunction, BlendCurvPointFuncInv, BlendFuncInv, BlendFunction, BlendPoint, BlendRstRstFunction,
    BlendSurfCurvFuncInv, BlendSurfPointFuncInv, BlendSurfRstFunction,
};
use occt_blend::blend_func::*;
use occt_blend::chfids::ChFiDSElSpine;
use occt_blend::error::Result;
use occt_brepadaptor::{
    BRepAdaptorCurve2d, BRepAdaptorSurface, Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor,
};
use occt_fillet::brep_blend::*;
use occt_geom::Shape as Cont;
use occt_geomfill::law::{LawFunc, LawLinear, LawS};
use occt_geomfill::sweep_approx::ApproxSweepFunction;
use occt_gp::{Pnt, Vec3};
use occt_math::{FunctionSetRoot, Vector};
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
        pdep: range[0] + 0.45 * (range[1] - range[0]),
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
        let occt = fs(occt);
        if std::env::var_os("BLEND_TRACE").is_some() && rust != occt {
            eprintln!("{} {what}:\n  rust {rust:?}\n  occt {occt:?}", self.name);
        }
        if rust.len() != occt.len() {
            return self.say(format!("{what}: {} numbers, OCCT {}", rust.len(), occt.len()));
        }
        for (i, (r, o)) in rust.iter().zip(&occt).enumerate() {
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

fn check_approx(c: &mut Cmp, func: &mut dyn ApproxSweepFunction, a: f64, b: f64, want: &Value) -> Result<()> {
    if want.is_null() {
        return Ok(());
    }
    let done = want["done"].as_bool().unwrap();
    let s = match AppSurface::new(func, a, b, TOL3D, TOL2D, 0.1, Cont::C2, 8, 30) {
        Ok(s) if s.is_done() => s,
        r => {
            let e = r.err().map(|e| e.to_string());
            if done {
                c.say(format!("the approximation is not done: {e:?}"));
            }
            return Ok(());
        }
    };
    if !c.same("approximation done", true, done) {
        return Ok(());
    }
    let (ud, vd, nu, nv, _, _) = s.surf_shape()?;
    let shape: Vec<i64> = want["shape"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_i64().unwrap())
        .collect();
    if !c.same(
        "degrees and poles",
        vec![i64::from(ud), i64::from(vd), nu as i64, nv as i64],
        shape,
    ) {
        return Ok(());
    }
    let mut poles = Vec::new();
    s.surf_poles()?.iter().for_each(|p| push3(&mut poles, *p));
    c.nums("poles", &poles, &want["poles"]);
    c.nums("weights", s.surf_weights()?, &want["weights"]);
    let mut knots = Vec::new();
    for (k, m) in s
        .surf_u_knots()?
        .iter()
        .zip(s.surf_u_mults()?)
        .chain(s.surf_v_knots()?.iter().zip(s.surf_v_mults()?))
    {
        knots.extend([*k, f64::from(*m)]);
    }
    c.nums("knots", &knots, &want["knots"]);
    let mut curves = Vec::new();
    for i in 1..=s.nb_curves2d()? {
        s.curve2d_poles(i)?.iter().for_each(|p| curves.extend([p.x(), p.y()]));
    }
    c.nums("curves", &curves, &want["curves"]);
    let (t3, t2) = s.tol_reached()?;
    c.nums("tolerance reached", &[t3, t2], &want["tol"]);
    Ok(())
}

fn ends_of(l: &Line) -> (f64, f64) {
    (l.points()[0].parameter(), l.points()[l.nb_points() - 1].parameter())
}

fn between_surfaces(s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let r = f(&v["r"]);
    let g = || (s.s1.clone(), s.s2.clone(), s.guide.clone());
    let which = v["fn"].as_str().unwrap();
    let (mut func, mut inv): (Box<dyn BlendFunction>, Box<dyn BlendFuncInv>) = match which {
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
    };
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
    if !c.same("done", w.is_done(), v["done"].as_bool().unwrap()) || !w.is_done() {
        return Ok(());
    }
    w.complete(&mut *func, &mut *inv, s.first)?;
    let mut line = w.line()?.clone();
    check_line(c, &line, v);
    if c.bad.is_none() {
        let (a, b) = ends_of(&line);
        let mut app = AppFunc::new(&mut line, &mut *func, TOL3D, TOL2D)?;
        check_approx(c, &mut app, a, b, &v["app"])?;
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
    func.is_solution(&sol, TOL3D)?;
    Ok(sol)
}

fn on_restriction(solid: &Solid, s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let r = f(&v["r"]);
    let evol = v["evol"].as_bool().unwrap();
    let petit = v["petit"].as_i64().unwrap() as i32;
    let (d1, d2) = (Domain::from_face(&s.f1)?, Domain::from_face(&s.f2)?);
    let pc2 = arc(&d2, &v["arc"]);
    let fr = solid.face(&v["ref"][0]);
    let sr = surface(&fr);
    let pcr = pcurve(&solid.edge(&v["ref"][1]), &fr);
    let hc = on(&pc2, &s.s2);
    let (s1, gd) = (|| s.s1.clone(), || s.guide.clone());
    let lw = law("", s.first, r, s.last, 1.1 * r);
    type Four = (
        Box<dyn BlendSurfRstFunction>,
        Box<dyn BlendFuncInv>,
        Box<dyn BlendSurfPointFuncInv>,
        Box<dyn BlendSurfCurvFuncInv>,
    );
    let (mut func, mut inv, mut invp, mut invc): Four = if !evol {
        let mut q = SurfRstConstRad::new(s1(), s.s2.clone(), pc2.curve().clone(), gd())?;
        let mut i = BlendFuncConstRadInv::new(s1(), sr.clone(), gd());
        let mut ic = SurfCurvConstRadInv::new(s1(), hc, gd());
        let mut ip = SurfPointConstRadInv::new(s1(), gd());
        q.set_restriction(&sr, &pcr)?;
        i.set_curve(false, &pcr)?;
        i.set(r, s.choix);
        ic.set(r, petit);
        ip.set(r, petit);
        q.set(r, petit);
        q.set_section_shape(SectionShape::Rational);
        (Box::new(q), Box::new(i), Box::new(ip), Box::new(ic))
    } else {
        let mut q = SurfRstEvolRad::new(s1(), s.s2.clone(), pc2.curve().clone(), gd(), lw.clone())?;
        let mut i = BlendFuncEvolRadInv::new(s1(), sr.clone(), gd(), lw.clone());
        let mut ic = SurfCurvEvolRadInv::new(s1(), hc, gd(), lw.clone());
        let mut ip = SurfPointEvolRadInv::new(s1(), gd(), lw);
        q.set_restriction(&sr, &pcr)?;
        i.set_curve(false, &pcr)?;
        i.set_choix(s.choix);
        ic.set_choix(petit);
        ip.set_choix(petit);
        q.set_choix(petit);
        q.set_section_shape(SectionShape::Rational);
        (Box::new(q), Box::new(i), Box::new(ip), Box::new(ic))
    };
    let sol = solve(&mut *func, s.pdep, &vector(&fs(&v["start"])))?;
    c.nums("first solution", sol.as_slice(), &v["sol"]);
    let mut w = SurfRstLineBuilder::new(s1(), d1, s.s2.clone(), pc2, d2);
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
    if !c.same("done", w.is_done(), v["done"].as_bool().unwrap()) || !w.is_done() {
        return Ok(());
    }
    w.complete(&mut *func, &mut *inv, &mut *invp, &mut *invc, s.first)?;
    let mut line = w.line()?.clone();
    check_line(c, &line, v);
    let lost = [f64::from(w.decroch_start() as u8), f64::from(w.decroch_end() as u8)];
    c.nums("contact lost", &lost, &v["lost"]);
    if c.bad.is_none() {
        let (a, b) = ends_of(&line);
        let mut app = AppFuncRst::new(&mut line, &mut *func, TOL3D, TOL2D)?;
        check_approx(c, &mut app, a, b, &v["app"])?;
    }
    Ok(())
}

fn between_restrictions(solid: &Solid, s: &Setup, v: &Value, c: &mut Cmp) -> Result<()> {
    let r = f(&v["r"]);
    let evol = v["evol"].as_bool().unwrap();
    let ch = [v["ch"][0].as_i64().unwrap() as i32, v["ch"][1].as_i64().unwrap() as i32];
    let (d1, d2) = (Domain::from_face(&s.f1)?, Domain::from_face(&s.f2)?);
    let (pc1, pc2) = (arc(&d1, &v["arcs"][0]), arc(&d2, &v["arcs"][1]));
    let (fr1, fr2) = (solid.face(&v["refs"][0]), solid.face(&v["refs"][2]));
    let (sr1, sr2) = (surface(&fr1), surface(&fr2));
    let (pcr1, pcr2) = (
        pcurve(&solid.edge(&v["refs"][1]), &fr1),
        pcurve(&solid.edge(&v["refs"][3]), &fr2),
    );
    let (hc1, hc2) = (on(&pc1, &s.s1), on(&pc2, &s.s2));
    let gd = || s.guide.clone();
    let lw = law("", s.first, r, s.last, 1.1 * r);
    let mut x1 = CurvPointRadInv::new(gd(), hc2.clone());
    let mut x2 = CurvPointRadInv::new(gd(), hc1.clone());
    x1.set_choix(s.choix);
    x2.set_choix(s.choix);
    type Three = (
        Box<dyn BlendRstRstFunction>,
        Box<dyn BlendSurfCurvFuncInv>,
        Box<dyn BlendSurfCurvFuncInv>,
    );
    let (c1, c2) = (pc1.curve().clone(), pc2.curve().clone());
    let (mut func, mut v1, mut v2): Three = if !evol {
        let mut q = RstRstConstRad::new(s.s1.clone(), c1, s.s2.clone(), c2, gd())?;
        q.set_restriction(&sr1, &pcr1, &sr2, &pcr2)?;
        q.set(r, s.choix);
        q.set_section_shape(SectionShape::Rational);
        let mut a = SurfCurvConstRadInv::new(sr1, hc2, gd());
        let mut b = SurfCurvConstRadInv::new(sr2, hc1, gd());
        a.set_curve(&pcr1)?;
        b.set_curve(&pcr2)?;
        a.set(r, ch[0]);
        b.set(r, ch[1]);
        (Box::new(q), Box::new(a), Box::new(b))
    } else {
        let mut q = RstRstEvolRad::new(s.s1.clone(), c1, s.s2.clone(), c2, gd(), lw.clone())?;
        q.set_restriction(&sr1, &pcr1, &sr2, &pcr2)?;
        q.set_choix(s.choix);
        q.set_section_shape(SectionShape::Rational);
        let mut a = SurfCurvEvolRadInv::new(sr1, hc2, gd(), lw.clone());
        let mut b = SurfCurvEvolRadInv::new(sr2, hc1, gd(), lw);
        a.set_curve(&pcr1)?;
        b.set_curve(&pcr2)?;
        a.set_choix(ch[0]);
        b.set_choix(ch[1]);
        (Box::new(q), Box::new(a), Box::new(b))
    };
    let sol = solve(&mut *func, s.pdep, &vector(&fs(&v["start"])))?;
    c.nums("first solution", sol.as_slice(), &v["sol"]);
    let mut w = RstRstLineBuilder::new(s.s1.clone(), pc1, d1, s.s2.clone(), pc2, d2);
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
    if !c.same("done", w.is_done(), v["done"].as_bool().unwrap()) || !w.is_done() {
        return Ok(());
    }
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
        check_approx(c, &mut app, a, b, &v["app"])?;
    }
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
            let shape = occt_topo::brep_tools::read(v["brep"].as_str().unwrap()).unwrap().shape;
            let (mut faces, mut edges) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
            map_shapes(&shape, ShapeEnum::Face, &mut faces);
            map_shapes(&shape, ShapeEnum::Edge, &mut edges);
            let name = format!("#{n} domains of {}", v["name"].as_str().unwrap());
            let mut c = Cmp {
                name,
                ag: &mut rep.ag,
                bad: None,
            };
            for (i, want) in v["domains"].as_array().unwrap().iter().enumerate() {
                let f = Face::try_from(faces.find_key(i + 1).oriented(Orientation::Forward)).unwrap();
                c.nums(&format!("face {}", i + 1), &domain_numbers(&f), want);
            }
            rep.cases += 1;
            match c.bad {
                Some(b) => rep.wrong.push(format!("{}: {b}", c.name)),
                None => rep.good += 1,
            }
            solids.insert(v["name"].as_str().unwrap().to_string(), Solid { faces, edges });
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
        let name = format!("#{n} {kind} {} edge {} {what}", v["solid"].as_str().unwrap(), v["edge"]);
        let s = setup(solid, v);
        if std::env::var_os("BLEND_TRACE").is_some() {
            eprintln!("{name}");
        }
        let mut c = Cmp {
            name,
            ag: &mut rep.ag,
            bad: None,
        };
        let r = match kind {
            "ss" => between_surfaces(&s, v, &mut c),
            "sr" => on_restriction(solid, &s, v, &mut c),
            _ => between_restrictions(solid, &s, v, &mut c),
        };
        match r {
            Err(e) if v["raised"] != true => c.say(format!("error: {e}")),
            Ok(()) if v["raised"] == true => c.say("no exception, OCCT has one".into()),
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
#[ignore = "needs OCCT_GOLDENS"]
fn walkers_like_occt() {
    let r = run("blend_walk_all");
    assert_eq!(r.good, r.cases, "{}", r.wrong.first().map_or("", |w| w));
}
