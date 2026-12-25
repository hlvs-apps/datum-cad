// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The questions of `oracle/heal_units.cpp`: the small classes of TKShHealing one by one, at random points of a body.

use std::fmt::Write;

use occt_brepbuilder2::modifier::Copy;
use occt_gp::{Pnt2d as P2, Trsf2d};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis as sa;
use occt_shapeanalysis::shape_analysis::{
    FreeBounds, FreeBoundsProperties, ShapeAnalysisCurve, ShapeAnalysisEdge, ShapeAnalysisShell, ShapeAnalysisSurface, TransferParameters,
    TransferParametersProj, ShapeContents, ShapeTolerance, WireOrder,
};
use occt_shapefix::{shapefix, ShapeFixEdge, ShapeFixFace, ShapeFixShell, ShapeFixSolid, ShapeFixWire};

type E = Box<dyn std::error::Error>;

/// splitmix64, as `oracle::Rng`.
pub struct Rng(u64);
impl Rng {
    pub fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn uniform(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * ((self.next() >> 11) as f64 * (1.0 / 9007199254740992.0))
    }
    fn pick(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
}

pub fn seed_of(name: &str) -> u64 {
    name.bytes().fold(1469598103934665603, |h: u64, c| (h ^ u64::from(c)).wrapping_mul(1099511628211))
}

fn num(v: f64) -> String {
    if v.is_nan() {
        "\"nan\"".into()
    } else if v.is_infinite() {
        if v > 0. { "\"inf\"".into() } else { "\"-inf\"".into() }
    } else {
        occt_topo::brep_tools::fmt::g(v, 17)
    }
}
fn arr(v: &[f64]) -> String {
    format!("[{}]", v.iter().map(|x| num(*x)).collect::<Vec<_>>().join(","))
}
fn p3(p: &Pnt) -> String {
    arr(&[p.x(), p.y(), p.z()])
}
fn p2(p: &P2) -> String {
    arr(&[p.x(), p.y()])
}
fn b(v: bool) -> i32 {
    i32::from(v)
}
fn wild(x: f64) -> bool {
    !(x.abs() < 1e50)
}
fn flags(st: i32) -> i32 {
    const ALL: [Status; 18] = [
        Status::Ok, Status::Done1, Status::Done2, Status::Done3, Status::Done4, Status::Done5, Status::Done6, Status::Done7, Status::Done8,
        Status::Done, Status::Fail1, Status::Fail2, Status::Fail3, Status::Fail4, Status::Fail5, Status::Fail6, Status::Fail7, Status::Fail8,
    ];
    ALL.iter().enumerate().map(|(i, &s)| i32::from(decode_status(st, s)) << i).sum()
}
fn all(s: &Shape, t: ShapeEnum) -> Vec<Shape> {
    let mut m = IndexedMapOfShape::new();
    if !s.is_null() {
        top_exp::map_shapes(s, t, &mut m);
    }
    m.iter().cloned().collect()
}
fn near(p: &Pnt, r: &mut Rng, h: f64) -> Pnt {
    // The C++ evaluates the arguments of a constructor from the last to the first.
    let z = p.z() + r.uniform(-h, h);
    let y = p.y() + r.uniform(-h, h);
    let x = p.x() + r.uniform(-h, h);
    Pnt::new(x, y, z)
}
/// The answer of one question; `threw` where it failed. With LOUD=1 the error is told on the way.
fn ask(said: &mut String, name: &str, f: impl FnOnce(&mut String) -> Result<(), E>) {
    write!(said, " {name}:").unwrap();
    if let Err(e) = f(said) {
        if std::env::var("LOUD").is_ok() {
            eprintln!("{name}: {e}");
        }
        said.push_str("threw");
    }
}
macro_rules! say { ($s:expr, $($t:tt)*) => { write!($s, $($t)*)? } }

fn edges(s: &Shape, r: &mut Rng, said: &mut String) {
    let mut n = 0;
    for x in all(s, ShapeEnum::Face) {
        let f = as_f(&x);
        for y in Explorer::find(&f, ShapeEnum::Edge) {
            if n >= 60 {
                break;
            }
            let e = as_e(&y);
            write!(said, "\ne{n}").unwrap();
            n += 1;
            let mut q = ShapeAnalysisEdge::new();
            ask(said, "same", |o| { let (k, a) = q.check_same_parameter(&e, 23)?; say!(o, "{}{}{}", b(k), flags(q.status_flags()), arr(&[a])); Ok(()) });
            ask(said, "samef", |o| { let (k, a) = q.check_same_parameter_face(&e, &f, 7)?; say!(o, "{}{}{}", b(k), flags(q.status_flags()), arr(&[a])); Ok(()) });
            ask(said, "tol", |o| { let (k, u, v) = q.check_vertex_tolerance(&e)?; say!(o, "{}{}{}", b(k), flags(q.status_flags()), arr(&[u, v])); Ok(()) });
            ask(said, "tolf", |o| { let (k, u, v) = q.check_vertex_tolerance_face(&e, &f)?; say!(o, "{}{}{}", b(k), flags(q.status_flags()), arr(&[u, v])); Ok(()) });
            ask(said, "c3p", |o| { let k = q.check_curve3d_with_pcurve_face(&e, &f)?; say!(o, "{}{}", b(k), flags(q.status_flags())); Ok(()) });
            ask(said, "vc", |o| {
                let v = (r.next() % 3) as i32;
                let p = if r.uniform(0., 1.) < 0.5 { -1. } else { 1e-9 };
                let k = q.check_vertices_with_curve3d(&e, p, v)?;
                say!(o, "{}{}", b(k), flags(q.status_flags()));
                Ok(())
            });
            ask(said, "vp", |o| {
                let v = (r.next() % 3) as i32;
                let p = if r.uniform(0., 1.) < 0.5 { -1. } else { 1e-9 };
                let k = q.check_vertices_with_pcurve_face(&e, &f, p, v)?;
                say!(o, "{}{}", b(k), flags(q.status_flags()));
                Ok(())
            });
            ask(said, "cl", |o| { say!(o, "{}{}{}{}", b(q.is_closed3d(&e)), b(q.has_pcurve_face(&e, &f)), b(q.has_curve3d(&e)), b(q.is_seam_face(&e, &f))); Ok(()) });
            ask(said, "uv", |o| { let z = q.bound_uv_face(&e, &f)?; say!(o, "{}", b(z.is_some())); let (u, v) = z.unwrap_or((P2::new(0., 0.), P2::new(0., 0.))); say!(o, "{}{}", p2(&u), p2(&v)); Ok(()) });
            for d in [0., 0.1, 0.7] {
                for at in [false, true] {
                    ask(said, "tan", |o| {
                        let z = q.get_end_tangent2d_face(&e, &f, at, d)?;
                        say!(o, "{}", b(z.is_some()));
                        if let Some((p, v)) = z {
                            say!(o, "{}", arr(&[p.x(), p.y(), v.x(), v.y()]));
                        }
                        Ok(())
                    });
                }
            }
        }
    }
}

fn copied(s: &Shape) -> Result<Shape, E> {
    Ok(Copy::new(s, true)?.shape()?.clone())
}

fn overlap(s: &Shape, r: &mut Rng, said: &mut String) -> Result<(), E> {
    let es = all(s, ShapeEnum::Edge);
    for i in 0..es.len().min(25) {
        let (e, g) = (as_e(&es[i]), as_e(&es[(i + 1) % es.len()]));
        if bt::degenerated(&e) || bt::degenerated(&g) {
            continue;
        }
        write!(said, "\no{i}")?;
        let mut t = occt_gp::Trsf::new();
        t.set_translation(&Vec3::new(r.uniform(-1e-3, 1e-3), 0., 0.));
        let m = as_e(&copied(&e)?.moved(&Location::new(&t)));
        for d in [0., 0.7] {
            ask(said, "next", |o| { let mut q = ShapeAnalysisEdge::new(); let mut tol = 1e-3; let k = q.check_overlapping(&e, &g, &mut tol, d)?; say!(o, "{}{}{}", b(k), flags(q.status_flags()), arr(&[tol])); Ok(()) });
            ask(said, "self", |o| { let mut q = ShapeAnalysisEdge::new(); let mut tol = 2e-3; let k = q.check_overlapping(&e, &m, &mut tol, d)?; say!(o, "{}{}{}", b(k), flags(q.status_flags()), arr(&[tol])); Ok(()) });
        }
    }
    Ok(())
}

fn curves(s: &Shape, r: &mut Rng, said: &mut String) -> Result<(), E> {
    let q = ShapeAnalysisCurve::new();
    for (n, x) in all(s, ShapeEnum::Edge).iter().enumerate().take(30) {
        let (Some(c), a, z) = curve3d(&as_e(x)) else { continue };
        if wild(a) || wild(z) {
            continue;
        }
        write!(said, "\nc{}", n + 1)?;
        let m = c.value((a + z) / 2.)?;
        let size = c.value(a)?.distance(&m) + 1e-3;
        let mut prev = a;
        for i in 0..6 {
            // near(c->Value(r.uniform()), r, h): the C++ evaluates the point first here.
            let mut p = { let at = c.value(r.uniform(a, z))?; near(&at, r, size * if i < 2 { 1e-6 } else if i < 4 { 0.1 } else { 2. }) };
            let pre = if i % 2 == 1 { 1e-7 } else { 1e-2 };
            if i == 5 {
                p = c.value(z)?;
            }
            let full = |(d, w, t): (f64, Pnt, f64)| format!("{}{}{}", arr(&[d]), arr(&[t]), p3(&w));
            let short = |(d, _, t): (f64, Pnt, f64)| format!("{}{}", arr(&[d]), arr(&[t]));
            ask(said, "p", |o| { say!(o, "{}", full(q.project(&c, &p, pre, true)?)); Ok(()) });
            ask(said, "pn", |o| { say!(o, "{}", full(q.project(&c, &p, pre, false)?)); Ok(()) });
            ask(said, "pr", |o| { say!(o, "{}", full(q.project_range(&c, &p, pre, a, z, true)?)); Ok(()) });
            ask(said, "prn", |o| { say!(o, "{}", full(q.project_range(&c, &p, pre, a + (z - a) * 0.3, z, false)?)); Ok(()) });
            ask(said, "nx", |o| { let w = q.next_project_range(prev, &c, &p, pre, a, z, true)?; say!(o, "{}", full(w)); prev = w.2; Ok(()) });
            ask(said, "nxn", |o| { say!(o, "{}", full(q.next_project_range(prev, &c, &p, pre, a, z, false)?)); Ok(()) });
            let g = occt_geom::GeomAdaptorCurve::with_bounds(&c, a, z)?;
            ask(said, "ad", |o| { say!(o, "{}", short(q.project_adaptor(&g, &p, pre, true)?)); Ok(()) });
            ask(said, "act", |o| { say!(o, "{}", short(q.project_act(&g, &p, pre)?)); Ok(()) });
            ask(said, "nxa", |o| { say!(o, "{}", short(q.next_project_adaptor(prev, &g, &p, pre)?)); Ok(()) });
        }
        for i in 0..6 {
            let mut f = r.uniform(a - (z - a), z + (z - a));
            let mut l = if i % 3 == 2 { f } else { r.uniform(a - (z - a), z + (z - a)) };
            if i == 4 {
                (f, l) = (a, z + 1e-9);
            }
            if i == 5 {
                (f, l) = (z, a);
            }
            ask(said, "range", |o| { let (mut d, mut u, mut v) = (c.clone(), f, l); let k = q.validate_range(&mut d, &mut u, &mut v, 1e-5); say!(o, "{}{}", b(k), arr(&[u, v])); Ok(()) });
        }
        ask(said, "closed", |o| { say!(o, "{}{}{}", b(ShapeAnalysisCurve::is_closed(&c, -1.)), b(ShapeAnalysisCurve::is_closed(&c, size)), b(ShapeAnalysisCurve::is_periodic(&c))); Ok(()) });
        ask(said, "planar", |o| {
            let mut w = XYZ::new(0., 0., 0.);
            say!(o, "{}", b(ShapeAnalysisCurve::is_planar_curve(&c, &mut w, 1e-5)));
            say!(o, "{}", arr(&[w.x(), w.y(), w.z()]));
            let mut v = XYZ::new(0., 0., 1.);
            say!(o, "{}", b(ShapeAnalysisCurve::is_planar_curve(&c, &mut v, 1e-5)));
            Ok(())
        });
        ask(said, "pts", |o| {
            let mut l = Vec::new();
            let k = ShapeAnalysisCurve::get_sample_points_3d(&c, a, z, &mut l)?;
            say!(o, "{}{}", b(k), l.len());
            if !l.is_empty() {
                say!(o, "{}{}{}", p3(&l[0]), p3(&l[l.len().div_ceil(2) - 1]), p3(&l[l.len() - 1]));
            }
            Ok(())
        });
    }
    let mut n = 0;
    for x in all(s, ShapeEnum::Face) {
        let f = as_f(&x.oriented(Orientation::Forward));
        for y in all(&f, ShapeEnum::Edge) {
            n += 1;
            if n > 40 {
                break;
            }
            let e = as_e(&y.oriented(Orientation::Forward));
            let ((c, _, _), (d, a, z)) = (pcurve(&e, &f), pcurve(&as_e(&e.reversed()), &f));
            let (Some(c), Some(d)) = (c, d) else { continue };
            if wild(a) || wild(z) {
                continue;
            }
            write!(said, "\nd{n}")?;
            ask(said, "box", |o| {
                for k in [false, true] {
                    for m in [2, 7] {
                        let mut w = occt_bnd::BndBox2d::default();
                        q.fill_bnd_box(&c, a, z, m, k, &mut w)?;
                        let (i, j, u, v) = w.get().map_err(|_| "void")?;
                        say!(o, "{}", arr(&[i, j, u, v]));
                    }
                }
                Ok(())
            });
            ask(said, "seam", |o| { say!(o, "{}{}", q.select_forward_seam(&c, &d), q.select_forward_seam(&d, &c)); Ok(()) });
            ask(said, "per", |o| { say!(o, "{}", b(ShapeAnalysisCurve::is_periodic_2d(&c))); Ok(()) });
            ask(said, "pts", |o| {
                let mut l = Vec::new();
                let k = ShapeAnalysisCurve::get_sample_points_2d(&c, a, z, &mut l)?;
                say!(o, "{}{}", b(k), l.len());
                if !l.is_empty() {
                    say!(o, "{}{}{}", p2(&l[0]), p2(&l[l.len().div_ceil(2) - 1]), p2(&l[l.len() - 1]));
                }
                Ok(())
            });
            ask(said, "rng", |o| {
                for h in [0., 1., 4.] {
                    say!(o, "{}", b(ShapeAnalysisEdge::check_pcurve_range(a - h, z + h, &c)));
                }
                Ok(())
            });
        }
    }
    Ok(())
}

fn surfaces(s: &Shape, r: &mut Rng, said: &mut String) -> Result<(), E> {
    for (n, x) in all(s, ShapeEnum::Face).iter().enumerate().take(25) {
        let f = as_f(x);
        let Some(g) = surface_of(&f) else { continue };
        let (a, z, c, d) = occt_bnd::brep_bnd_lib::uv_bounds(&f)?;
        if wild(a) || wild(z) || wild(c) || wild(d) || !(z > a) || !(d > c) {
            continue;
        }
        let mut q = ShapeAnalysisSurface::new(g.clone())?;
        write!(said, "\nf{}", n + 1)?;
        let size = g.value(a, c)?.distance(&g.value((a + z) / 2., (c + d) / 2.)?) + 1e-3;
        let mut prev = P2::new(a, c);
        for i in 0..8 {
            let u = if i == 6 { a } else { r.uniform(a, z) };
            let v = if i == 7 { d } else { r.uniform(c, d) };
            let p = near(&g.value(u, v)?, r, size * if !(3..=5).contains(&i) { 1e-7 } else if i < 5 { 0.05 } else { 1. });
            let pre = if i % 2 == 1 { 1e-7 } else { 1e-3 };
            ask(said, "uv", |o| { let w = q.value_of_uv(p, pre)?; say!(o, "{}{}", p2(&w), arr(&[q.gap()])); Ok(()) });
            ask(said, "nx", |o| { prev = q.next_value_of_uv(prev, p, pre, -1.)?; say!(o, "{}{}", p2(&prev), arr(&[q.gap()])); Ok(()) });
            ask(said, "nxm", |o| { let w = q.next_value_of_uv(prev, p, pre, 1e-2)?; say!(o, "{}{}", p2(&w), arr(&[q.gap()])); Ok(()) });
            ask(said, "iso", |o| { let (mut e, mut h) = (r.uniform(a, z), 0.); h += r.uniform(c, d); let w = q.uv_from_iso(p, pre, &mut e, &mut h)?; say!(o, "{}", arr(&[w, e, h])); Ok(()) });
            ask(said, "deg", |o| {
                say!(o, "{}", b(q.is_degenerated_pnt(p, size * 0.3)?));
                let mut k = P2::new(u, v);
                let y = r.uniform(c, d);
                let near = P2::new(r.uniform(a, z), y);
                say!(o, "{}{}", b(q.project_degenerated(p, size * 0.3, near, &mut k)?), p2(&k));
                Ok(())
            });
            ask(said, "dv", |o| {
                let w = q.degenerated_values(p, size * 0.3)?;
                say!(o, "{}", b(w.is_some()));
                if let Some((k, l, y, z)) = w {
                    say!(o, "{}{}{}", p2(&k), p2(&l), arr(&[y, z]));
                }
                Ok(())
            });
            ask(said, "seg", |o| { let (k, l) = (P2::new(u, v), P2::new(r.uniform(a, z), v)); say!(o, "{}{}", b(q.is_degenerated_segment(k, l, 1e-3, 10.)?), b(q.is_degenerated_segment(k, l, size, 0.1)?)); Ok(()) });
        }
        ask(said, "closed", |o| { for e in [-1., 1e-9, 1e-2, 1.] { say!(o, "{}{}", b(q.is_u_closed(e)?), b(q.is_v_closed(e)?)); } Ok(()) });
        ask(said, "sing", |o| { for e in [1e-9, 1e-2, 5.] { say!(o, "{}{}", b(q.has_singularities(e)?), q.nb_singularities(e)?); } Ok(()) });
        ask(said, "box", |o| {
            let l = [q.box_uf().clone(), q.box_ul().clone(), q.box_vf().clone(), q.box_vl().clone()];
            for w in &l {
                say!(o, "{}{}", b(w.is_void()), b(w.is_open()));
            }
            Ok(())
        });
        ask(said, "points", |o| {
            let mut us: Vec<P2> = (0..9).map(|i| P2::new(a + (z - a) * f64::from(i) / 8., c + (d - c) * if i < 3 { 0. } else if i < 6 { 0.5 } else { 1. })).collect();
            let ps = us.iter().map(|w| g.value(w.x(), w.y())).collect::<Result<Vec<_>, _>>()?;
            for k in [true, false] {
                say!(o, "{}", b(q.project_degenerated_seq(&ps, &mut us, 1e-2, k)?));
                for u in &us {
                    say!(o, "{}", p2(u));
                }
            }
            Ok(())
        });
    }
    Ok(())
}

fn transfer(s: &Shape, r: &mut Rng, said: &mut String) -> Result<Shape, E> {
    let s = copied(s)?;
    let made = Builder.make_compound();
    let mut n = 0;
    for x in all(&s, ShapeEnum::Face) {
        for y in all(&x, ShapeEnum::Edge) {
            n += 1;
            if n > 30 {
                break;
            }
            let (f, e) = (as_f(&x), as_e(&y));
            let (a, z) = bt::range(&e);
            if wild(a) || wild(z) {
                continue;
            }
            write!(said, "\nt{n}")?;
            for k in 0..2 {
                ask(said, if k == 1 { "proj" } else { "lin" }, |o| {
                    let ts: Vec<f64> = (0..5).map(|i| if i == 0 { a } else if i == 1 { z } else { r.uniform(a, z) }).collect();
                    let knots: Vec<f64> = (0..5).map(|i| a + (z - a) * f64::from(i) / 4.).collect();
                    let m = ShapeBuildEdge.copy(&e, false);
                    let (from, to) = (a + (z - a) * 0.25, a + (z - a) * 0.6);
                    macro_rules! go {
                        ($q:expr, $r:path) => {{
                            let q = $q;
                            say!(o, "{}", b(q.is_same_range()));
                            for &t in &ts {
                                say!(o, "{}", arr(&[$r(q.perform(t, true))?, $r(q.perform(t, false))?]));
                            }
                            for to in [true, false] {
                                for v in $r(q.perform_seq(&knots, to))? {
                                    say!(o, "{} ", num(v));
                                }
                            }
                            if bt::degenerated(&e) {
                                return Ok(());
                            }
                            $r(q.transfer_range(&m, from, to, k == 1 && n % 2 == 1))?;
                        }};
                    }
                    if k == 1 {
                        let mut q = TransferParametersProj::from_edge_face(&e, &f)?;
                        q.set_max_tolerance(1e-3);
                        go!(q, std::convert::identity);
                    } else {
                        let mut q = TransferParameters::from_edge_face(&e, &f);
                        q.set_max_tolerance(1e-3);
                        go!(q, Ok::<_, E>);
                    }
                    Builder.add(&made, &m)?;
                    Ok(())
                });
            }
        }
    }
    Ok(made.as_shape().clone())
}

fn build(s: &Shape, r: &mut Rng, said: &mut String) -> Result<Shape, E> {
    let s = copied(s)?;
    let made = Builder.make_compound();
    let keep = |x: &Shape| -> Result<(), E> {
        if !x.is_null() {
            Builder.add(&made, x)?;
        }
        Ok(())
    };
    let q = ShapeBuildEdge;
    let mut fix = ShapeFixEdge::new();
    let fs = all(&s, ShapeEnum::Face);
    let mut n = 0;
    for (j, x) in fs.iter().enumerate() {
        for y in all(x, ShapeEnum::Edge) {
            n += 1;
            if n > 24 {
                break;
            }
            let (f, e) = (as_f(x), as_e(&y));
            let (a, z) = bt::range(&e);
            if wild(a) || wild(z) {
                continue;
            }
            write!(said, "\nb{n}")?;
            ask(said, "copy", |_| keep(&q.copy(&e, n % 2 == 1)));
            ask(said, "new", |_| {
                let v = Builder.make_vertex(&Pnt::new(1., 2., 3.), 1e-3);
                keep(&q.copy_replace_vertices(&e, &v, &Shape::default()))?;
                keep(&q.copy_replace_vertices(&as_e(&e.reversed()), &Shape::default(), &v))
            });
            ask(said, "ranges", |_| { let m = q.copy(&e, false); q.set_range_3d(&m, a, a + (z - a) * 0.5); q.copy_ranges(&m, &e, 0.2, 0.7); keep(&m) });
            ask(said, "trsf", |o| {
                let (c, u, v) = pcurve(&e, &f);
                let Some(c) = c else { return Ok(()) };
                if wild(u) || wild(v) {
                    return Ok(());
                }
                let mut t = Trsf2d::new();
                t.set_rotation(&P2::new(0.3, 0.1), r.uniform(-1., 1.));
                for k in [1., 2.5, -0.5] {
                    let (mut g, mut h) = (u, v);
                    let d = q.transform_pcurve(&c, &t, k, &mut g, &mut h)?;
                    let name = match &*d {
                        Curve2d::Line(_) => "Geom2d_Line",
                        Curve2d::Circle(_) => "Geom2d_Circle",
                        Curve2d::Ellipse(_) => "Geom2d_Ellipse",
                        Curve2d::Bezier(_) => "Geom2d_BezierCurve",
                        Curve2d::BSpline(_) => "Geom2d_BSplineCurve",
                        Curve2d::Trimmed(_) => "Geom2d_TrimmedCurve",
                        _ => "other",
                    };
                    say!(o, "{}{name}", arr(&[g, h]));
                    for i in 0..3 {
                        say!(o, "{}", p2(&d.value(g + (h - g) * f64::from(i) / 2.)?));
                    }
                }
                Ok(())
            });
            ask(said, "reassign", |o| { let m = q.copy(&e, false); say!(o, "{}", b(q.reassign_pcurve(&m, &f, &as_f(&fs[(j + 1) % fs.len()])))); keep(&m) });
            ask(said, "nopc", |o| { let m = q.copy(&e, false); q.remove_pcurve_face(&m, &f); let k = fix.fix_add_pcurve_face(&m, &f, bt::is_closed_on_face(&e, &f), 0.)?; say!(o, "{}{}", b(k), flags(fix.status_flags())); keep(&m) });
            ask(said, "noc3", |o| { let m = q.copy(&e, false); if !bt::degenerated(&m) { q.remove_curve3d(&m); say!(o, "{}", b(q.build_curve3d(&m))); keep(&m)?; } Ok(()) });
            ask(said, "c3", |o| { let m = q.copy(&e, false); if !bt::degenerated(&m) { q.remove_curve3d(&m); say!(o, "{}{}", b(fix.fix_add_curve3d(&m)?), flags(fix.status_flags())); keep(&m)?; } Ok(()) });
            ask(said, "rm", |o| {
                let m = q.copy(&e, false);
                let k = fix.fix_remove_pcurve_face(&m, &f)?;
                say!(o, "{}{}", b(k), flags(fix.status_flags()));
                let k = fix.fix_remove_curve3d(&m)?;
                say!(o, "{}{}", b(k), flags(fix.status_flags()));
                keep(&m)
            });
            ask(said, "vtol", |o| {
                let m = as_e(&copied(&e)?);
                let k = fix.fix_vertex_tolerance(&m)?;
                say!(o, "{}{}", b(k), flags(fix.status_flags()));
                let k = fix.fix_vertex_tolerance_face(&m, &f)?;
                say!(o, "{}{}", b(k), flags(fix.status_flags()));
                keep(&m)
            });
            ask(said, "rev", |o| { let m = q.copy(&e, false); let k = fix.fix_reversed_2d_face(&m, &f)?; say!(o, "{}{}", b(k), flags(fix.status_flags())); keep(&m) });
            ask(said, "sp", |o| {
                let m = as_e(&copied(&e)?);
                Builder.same_parameter(&m, false)?;
                let k = fix.fix_same_parameter(&m, if n % 3 != 0 { 0. } else { 1e-3 })?;
                say!(o, "{}{}", b(k), flags(fix.status_flags()));
                keep(&m)
            });
        }
    }
    Ok(made.as_shape().clone())
}

fn counts(s: &Shape, r: &mut Rng, said: &mut String) {
    const KINDS: [ShapeEnum; 7] = [ShapeEnum::Shape, ShapeEnum::Vertex, ShapeEnum::Edge, ShapeEnum::Face, ShapeEnum::Shell, ShapeEnum::Wire, ShapeEnum::Solid];
    ask(said, "tol", |o| {
        let mut t = ShapeTolerance::new();
        for k in &KINDS[..5] {
            for m in [-1, 0, 1] {
                say!(o, "{}", arr(&[t.tolerance(s, m, *k)?]));
            }
        }
        for k in KINDS {
            say!(o, " {}/{}", t.over_tolerance(s, 1e-6, k)?.len(), t.in_tolerance(s, 1e-8, 1e-5, k)?.len());
        }
        Ok(())
    });
    ask(said, "contents", |o| {
        let mut c = ShapeContents::new();
        c.modify_big_spline_mode = true;
        c.modify_indirect_mode = true;
        c.modify_offset_surface_mode = true;
        c.modify_trimmed3d_mode = true;
        c.modify_offset_curve_mode = true;
        c.modify_trimmed2d_mode = true;
        c.perform(s);
        let l = [
            c.nb_solids, c.nb_shells, c.nb_faces, c.nb_wires, c.nb_edges, c.nb_vertices, c.nb_solids_with_voids, c.nb_big_splines, c.nb_c0_surfaces, c.nb_c0_curves,
            c.nb_offset_surf, c.nb_indirect_surf, c.nb_offset_curves, c.nb_trimmed_curve_2d, c.nb_trimmed_curve_3d, c.nb_bspline_surf, c.nb_bezier_surf, c.nb_trim_surf, c.nb_wire_with_seam, c.nb_wire_with_sev_seams,
            c.nb_face_with_sev_wires, c.nb_no_pcurve, c.nb_free_faces, c.nb_free_wires, c.nb_free_edges, c.nb_shared_solids, c.nb_shared_shells, c.nb_shared_faces, c.nb_shared_wires, c.nb_shared_free_wires,
            c.nb_shared_free_edges, c.nb_shared_edges, c.nb_shared_vertices,
        ];
        say!(o, "{}", l.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(" "));
        Ok(())
    });
    ask(said, "shell", |o| {
        let mut q = ShapeAnalysisShell::new();
        q.load_shells(s);
        say!(o, "{}", q.nb_loaded());
        for i in [false, true] {
            for j in [false, true] {
                let k = q.check_oriented_shells(s, i, j);
                say!(o, " {}{}{}{} {}/{}", b(k), b(q.has_bad_edges()), b(q.has_free_edges()), b(q.has_connected_edges()), all(&q.bad_edges(), ShapeEnum::Edge).len(), all(&q.free_edges(), ShapeEnum::Edge).len());
            }
        }
        Ok(())
    });
    ask(said, "bounds", |o| {
        let c = Builder.make_compound();
        for f in all(s, ShapeEnum::Face) {
            if r.uniform(0., 1.) < 0.6 {
                Builder.add(&c, &f)?;
            }
        }
        for tol in [0., 1e-4] {
            let mut q = FreeBoundsProperties::new(&c, tol, tol > 0., tol > 0.);
            let k = q.perform()?;
            say!(o, "{}{}/{}", b(k), q.closed_free_bounds.len(), q.open_free_bounds.len());
            for d in q.closed_free_bounds.iter().chain(&q.open_free_bounds) {
                say!(o, "{}{}", arr(&[d.area, d.perimeter, d.ratio, d.width]), d.notches.len());
            }
        }
        Ok(())
    });
    ask(said, "least", |o| { say!(o, "{}", arr(&[shapefix::least_edge_size(s)?])); Ok(()) });
}

fn order(r: &mut Rng, said: &mut String) -> Result<(), E> {
    for k in 0..40 {
        write!(said, "\nw{k}")?;
        // "1 + r.next() % 9, loops = 1 + r.next() % 3" stand in one declaration: from left to right.
        let n = 1 + r.pick(9);
        let loops = 1 + r.pick(3);
        let mut es: Vec<[f64; 10]> = Vec::new();
        let gap = 10f64.powf(r.uniform(-9., -1.));
        for l in 0..loops {
            let (mut p, mut u): (Vec<[f64; 3]>, Vec<[f64; 2]>) = (Vec::new(), Vec::new());
            for _ in 0..=n {
                let z = r.uniform(-1., 1.) + 5. * l as f64;
                let y = r.uniform(-9., 9.);
                p.push([r.uniform(-9., 9.), y, z]);
                let v = r.uniform(-3., 3.);
                u.push([r.uniform(-3., 3.), v]);
            }
            if r.uniform(0., 1.) < 0.7 {
                p[n] = p[0];
                u[n] = u[0];
            }
            for i in 0..n {
                let (mut a, mut z, mut c, mut d) = (p[i], p[i + 1], u[i], u[i + 1]);
                a[0] += r.uniform(-gap, gap);
                d[0] += r.uniform(-gap, gap);
                if r.uniform(0., 1.) < 0.25 {
                    std::mem::swap(&mut a, &mut z);
                    std::mem::swap(&mut c, &mut d);
                }
                es.push([a[0], a[1], a[2], z[0], z[1], z[2], c[0], c[1], d[0], d[1]]);
            }
        }
        for i in (2..=es.len()).rev() {
            if r.uniform(0., 1.) < 0.6 {
                let j = r.pick(i);
                es.swap(i - 1, j);
            }
        }
        for m in 0..3 {
            ask(said, "order", |o| {
                let mut w = WireOrder::with_mode(m != 0, 10f64.powf(-1. - 3. * f64::from(m)), m == 2);
                w.set_keep_loops_mode(k % 2 == 1);
                for e in &es {
                    let (a, z) = (XYZ::new(e[0], e[1], e[2]), XYZ::new(e[3], e[4], e[5]));
                    let (c, d) = (XY::new(e[6], e[7]), XY::new(e[8], e[9]));
                    match m {
                        0 => w.add_2d(c, d),
                        1 => w.add_3d(a, z),
                        _ => w.add_both(a, z, c, d),
                    }
                }
                w.perform(true);
                say!(o, "{}{}(", b(w.is_done()), w.status());
                for i in 1..=w.nb_edges() {
                    say!(o, "{} ", w.ordered(i));
                }
                say!(o, "){}", arr(&[w.gap(0), w.gap(1)]));
                w.set_chains(1e-3);
                say!(o, "{}", w.nb_chains());
                for i in 1..=w.nb_chains() {
                    let (a, z) = w.chain(i);
                    say!(o, ",{a}-{z}");
                }
                Ok(())
            });
        }
    }
    Ok(())
}

fn wires(s: &Shape, r: &mut Rng, said: &mut String) -> Result<Shape, E> {
    let made = Builder.make_compound();
    let es = all(s, ShapeEnum::Edge);
    for k in 0..6 {
        let shared = k % 2 == 1;
        let mut l: Vec<Shape> = Vec::new();
        for e in &es {
            if r.uniform(0., 1.) < 0.35 || l.len() > 40 {
                continue;
            }
            let x = if shared { e.clone() } else { copied(e)? };
            l.push(if r.uniform(0., 1.) < 0.3 { x.reversed() } else { x });
        }
        if l.is_empty() {
            continue;
        }
        for i in (2..=l.len()).rev() {
            let j = r.pick(i);
            l.swap(i - 1, j);
        }
        ask(said, "join", |o| {
            let w = FreeBounds::connect_edges_to_wires(&mut l, if k < 4 { 1e-6 } else { 1e-2 }, shared)?;
            say!(o, "{}", w.len());
            for x in &w {
                Builder.add(&made, x)?;
            }
            let (c, p) = FreeBounds::split_wires(&w, 1e-6, shared)?;
            say!(o, "/{}/{}", c.len(), p.len());
            for x in &c {
                Builder.add(&made, x)?;
            }
            let (mut d, mut e) = (Compound::default(), Compound::default());
            FreeBounds::dispatch_wires(&w, &mut d, &mut e);
            Builder.add(&made, &d)?;
            Builder.add(&made, &e)?;
            Ok(())
        });
    }
    Ok(made.as_shape().clone())
}

/// ShapeFix_Face and ShapeFix_Wire with their switches set at random, on every face.
fn switches(s: &Shape, r: &mut Rng, said: &mut String) -> Result<Shape, E> {
    let made = Builder.make_compound();
    fn w(r: &mut Rng) -> i32 {
        let t = r.uniform(0., 1.);
        if t < 0.4 { -1 } else if t < 0.7 { 1 } else { 0 }
    }
    fn set(q: &mut ShapeFixWire, r: &mut Rng) {
        let m = &mut q.modes;
        m.modify_topology = r.uniform(0., 1.) < 0.5;
        m.modify_geometry = r.uniform(0., 1.) < 0.7;
        m.modify_remove_loop = w(r);
        m.closed_wire = r.uniform(0., 1.) < 0.8;
        m.preference_pcurve = r.uniform(0., 1.) < 0.5;
        m.fix_gaps_by_ranges = r.uniform(0., 1.) < 0.5;
        m.fix_reorder = w(r);
        m.fix_small = w(r);
        m.fix_connected = w(r);
        m.fix_edge_curves = w(r);
        m.fix_degenerated = w(r);
        m.fix_self_intersection = w(r);
        m.fix_lacking = w(r);
        m.fix_gaps3d = w(r);
        m.fix_gaps2d = w(r);
        m.fix_reversed_2d = w(r);
        m.fix_remove_pcurve = w(r);
        m.fix_add_pcurve = w(r);
        m.fix_remove_curve3d = 0;
        m.fix_add_curve3d = w(r);
        m.fix_seam = w(r);
        m.fix_shifted = w(r);
        m.fix_same_parameter = w(r);
        m.fix_vertex_tolerance = w(r);
        m.fix_notched_edges = w(r);
        m.fix_self_intersecting_edge = w(r);
        m.fix_intersecting_edges = w(r);
        m.fix_non_adjacent_intersecting_edges = w(r);
        m.fix_tails = w(r);
        q.set_max_tail_angle(if r.uniform(0., 1.) < 0.5 { 0.1 } else { 0.5 });
        q.set_max_tail_width(if r.uniform(0., 1.) < 0.5 { 1e-2 } else { 0.3 });
    }
    fn tell(q: &ShapeFixWire, o: &mut String) -> Result<(), E> {
        let t = &q.statuses;
        for (n, v) in [
            (" r", t.reorder), ("s", t.small), ("c", t.connected), ("e", t.edge_curves), ("d", t.degenerated), ("i", t.self_intersection), ("l", t.lacking),
            ("o", t.closed), ("G", t.gaps3d), ("g", t.gaps2d), ("n", t.notches), ("t", t.tails),
        ] {
            say!(o, "{n}{}", flags(v));
        }
        Ok(())
    }
    for (n, x) in all(s, ShapeEnum::Face).iter().enumerate().take(14) {
        for k in 0..4 {
            let f = as_f(&copied(x)?);
            let small = 10f64.powf(r.uniform(-7., -2.));
            let large = 10f64.powf(r.uniform(-3., 0.));
            write!(said, "\nm{}.{k}", n + 1)?;
            let with = r.uniform(0., 1.) < 0.6;
            if k % 2 == 1 {
                ask(said, "face", |o| {
                    let mut q = ShapeFixFace::from_face(&f)?;
                    if with {
                        q.set_context(Some(HReShape::new()));
                    }
                    q.set_precision(small);
                    q.set_max_tolerance(large);
                    set(q.fix_wire_tool(), r);
                    let m = &mut q.modes;
                    m.fix_orientation = w(r);
                    m.fix_add_natural_bound = w(r);
                    m.fix_missing_seam = w(r);
                    m.fix_small_area_wire = w(r);
                    m.remove_small_area_face = w(r);
                    m.fix_intersecting_wires = w(r);
                    m.fix_loop_wires = w(r);
                    m.fix_split_face = w(r);
                    m.auto_correct_precision = r.uniform(0., 1.) < 0.5;
                    m.fix_periodic_degenerated = w(r);
                    let d = q.perform()?;
                    let st: i32 = ALL.iter().enumerate().map(|(i, &s)| b(q.status(s)) << i).sum();
                    say!(o, "{}{st}", b(d));
                    tell(q.fix_wire_tool(), o)?;
                    if !q.result().is_null() {
                        Builder.add(&made, &q.result())?;
                    }
                    Ok(())
                });
            } else {
                for y in all(&f, ShapeEnum::Wire) {
                    ask(said, "wire", |o| {
                        let mut q = ShapeFixWire::from_wire_face(&as_w(&y), &f, small)?;
                        if with {
                            q.set_context(Some(HReShape::new()));
                        }
                        q.root.set_max_tolerance(large);
                        set(&mut q, r);
                        let d = q.perform()?;
                        say!(o, "{}", b(d));
                        tell(&q, o)?;
                        let h = as_f(&f.empty_copied());
                        Builder.add(&h, &q.wire())?;
                        Builder.add(&made, &h)?;
                        Ok(())
                    });
                }
            }
        }
    }
    Ok(made.as_shape().clone())
}

/// ShapeFix_WireVertex, ShapeFix_SplitTool, ShapeAnalysis_Geom and the converters of ShapeConstruct.
fn tools(s: &Shape, r: &mut Rng, said: &mut String) -> Result<Shape, E> {
    use occt_shapeanalysis::shape_analysis::geom::{nearest_plane, position_trsf};
    use occt_shapeanalysis::shape_construct as con;
    use occt_shapefix::{ShapeFixSplitTool, ShapeFixWireVertex};
    let made = Builder.make_compound();
    for (n, x) in all(s, ShapeEnum::Face).iter().enumerate().take(8) {
        let f = as_f(&copied(x)?);
        write!(said, "\nt{}", n + 1)?;
        for y in all(&f, ShapeEnum::Wire) {
            for k in 0..2 {
                let pre = 10f64.powf(r.uniform(-7., -1.));
                let w = as_w(&copied(&y)?);
                ask(said, "ends", |o| {
                    let mut q = ShapeFixWireVertex::new();
                    q.init_wire(&w, pre)?;
                    for i in 1..=q.analyzer().nb_edges() {
                        say!(o, "{}{}", q.analyzer().status(i), arr(&[q.analyzer().u_previous(i), q.analyzer().u_following(i)]));
                    }
                    let c = if k == 1 { q.fix()? } else { q.fix_same()? };
                    say!(o, " {c}");
                    Builder.add(&made, &q.wire())?;
                    Ok(())
                });
            }
        }
        for (m, y) in Explorer::find(&f, ShapeEnum::Edge).enumerate().take(12) {
            let e = as_e(&y);
            let (u, v) = bt::range(&e);
            if wild(u) || wild(v) {
                continue;
            }
            let t = r.uniform(u, v);
            let h = r.uniform(u, v);
            ask(said, "split", |o| {
                let p = pcurve(&e, &f).0.ok_or("none")?.value(t)?;
                let z = Builder.make_vertex(&surface_of(&f).ok_or("none")?.value(p.x(), p.y())?, 1e-6);
                let q = ShapeFixSplitTool::new();
                for k in 0..2 {
                    let d = if k == 0 { q.split_edge(&e, t, &z, &f, 1e-4, 1e-6)? } else { q.split_edge_range(&e, t.min(h), t.max(h), &z, &f, 1e-1, 1e-2)? };
                    say!(o, "{}", b(d.is_some()));
                    if let Some((c, d)) = d {
                        Builder.add(&made, &c)?;
                        Builder.add(&made, &d)?;
                    }
                }
                Ok(())
            });
            ask(said, "cut", |o| {
                let c = ShapeBuildEdge.copy(&e, false);
                let (k, line) = ShapeFixSplitTool::new().cut_edge(&c, if m % 2 == 1 { u } else { v }, t, &f)?;
                say!(o, "{}{}", b(k), b(line));
                Builder.add(&made, &c)?;
                Ok(())
            });
            ask(said, "spline", |o| {
                if bt::degenerated(&e) {
                    return Ok(());
                }
                let (c, u, v) = curve3d(&e);
                let c = c.ok_or("none")?;
                let cont = if m % 2 == 1 { occt_geom::Shape::C1 } else { occt_geom::Shape::C2 };
                let z = con::convert_curve_to_bspline(&c, u, v, 1e-5, cont, 50, 3 + (m % 6) as i32)?;
                let (a, l) = (z.first_parameter(), z.last_parameter());
                say!(o, "{} {}{}", z.degree(), z.nb_poles(), arr(&[a, l]));
                for j in 0..4 {
                    say!(o, "{}", p3(&z.value(a + (l - a) * f64::from(j) / 3.)?));
                }
                let y = con::curve::convert_to_bspline(&c, u, v, 1e-6);
                say!(o, "{}", b(y.is_some()));
                if let Some(y) = y {
                    say!(o, "{} {}{}{}", y.degree(), y.nb_poles(), p3(&y.value(u)?), p3(&y.value(v)?));
                }
                Ok(())
            });
        }
        ask(said, "spline2", |o| {
            let (a, c, d, e) = occt_bnd::brep_bnd_lib::uv_bounds(&f)?;
            if wild(a) || wild(c) || wild(d) || wild(e) || c - a < 1e-6 || e - d < 1e-6 {
                return Ok(());
            }
            let z = con::convert_surface_to_bspline(&surface_of(&f).ok_or("none")?, a, c, d, e, 1e-3, occt_geom::Shape::C1, 100, 8)?;
            let Some(z) = z else { return Ok(()) };
            say!(o, "{} {} {} {}", z.u_degree(), z.v_degree(), z.nb_u_poles(), z.nb_v_poles());
            let (u0, u1, v0, v1) = z.bounds();
            say!(o, "{}", arr(&[u0, u1, v0, v1]));
            for j in 0..4 {
                let j = f64::from(j);
                say!(o, "{}", p3(&z.value(u0 + (u1 - u0) * j / 3., v0 + (v1 - v0) * (3. - j) / 3.)?));
            }
            Ok(())
        });
    }
    for k in 0..12 {
        write!(said, "\np{k}")?;
        let nb = 3 + r.pick(8);
        let flat = 10f64.powf(r.uniform(-6., 0.5));
        let mut t = occt_gp::Trsf::new();
        t.set_rotation(&occt_gp::Ax1::new(Pnt::new(1., 2., 3.), occt_gp::Dir::new(1., 2., f64::from(k))?), f64::from(k));
        let p: Vec<Pnt> = (0..nb).map(|_| { let (c, d, e) = (r.uniform(-flat, flat), r.uniform(-5., 5.), r.uniform(-5., 5.)); Pnt::new(d, e, c).transformed(&t) }).collect();
        ask(said, "plane", |o| {
            let q = nearest_plane(&p)?;
            say!(o, "{}", b(q.is_some()));
            if let Some((q, d)) = q {
                say!(o, "{}", arr(&[d, q.distance(&Pnt::new(0., 0., 0.)), q.position().direction().z().abs()]));
            }
            Ok(())
        });
        ask(said, "trsf", |o| {
            let scale = if k % 3 != 0 { 1. } else { r.uniform(0.5, 3.) };
            let noise = if k % 2 == 1 { 0. } else { 10f64.powf(r.uniform(-9., -2.)) };
            let mut c = [[0.; 4]; 3];
            for (i, row) in c.iter_mut().enumerate() {
                for (j, v) in row.iter_mut().enumerate() {
                    let w = r.uniform(-noise, noise);
                    *v = t.value(i as i32 + 1, j as i32 + 1)? * if j < 3 { scale } else { 1. } + w;
                }
            }
            let q = position_trsf(&c, if k % 4 != 0 { 1. } else { 25.4 }, 1e-4)?;
            say!(o, "{}", b(q.is_some()));
            if let Some(q) = q {
                for i in 1..=3 {
                    say!(o, "{}", arr(&[q.value(i, 1)?, q.value(i, 2)?, q.value(i, 3)?, q.value(i, 4)?]));
                }
            }
            Ok(())
        });
    }
    Ok(made.as_shape().clone())
}

fn whole(g: &str, s: &Shape, r: &mut Rng, said: &mut String) -> Result<Shape, E> {
    let mut s = copied(s)?;
    match g {
        "smallremove" => Ok(shapefix::remove_small_edges(&s, 2e-2)?.0),
        "vertexposition" => {
            let k = shapefix::fix_vertex_position(&mut s, 1e-4, &HReShape::new())?;
            write!(said, "{}", b(k))?;
            Ok(s)
        }
        "regularity" => {
            for _ in all(&s, ShapeEnum::Edge) {
                r.next();
            }
            shapefix::encode_regularity(&s, 1e-3)?;
            Ok(s)
        }
        "solids" => {
            let made = Builder.make_compound();
            for h in all(&s, ShapeEnum::Shell) {
                ask(said, "solid", |o| {
                    let mut f = ShapeFixSolid::new();
                    f.create_open_solid_mode = true;
                    Builder.add(&made, &f.solid_from_shell(&as_shell(&h))?.as_shape().clone())?;
                    say!(o, "{}", solid_flags(&f));
                    Ok(())
                });
                ask(said, "shell", |o| {
                    let mut f = ShapeFixShell::from_shell(&as_shell(&h));
                    f.set_non_manifold_flag(true);
                    let k = f.fix_face_orientation(&as_shell(&h), true, true)?;
                    say!(o, "{}{}{}", b(k), f.nb_shells(), shell_flags(&f));
                    if !f.shape().is_null() {
                        Builder.add(&made, f.shape())?;
                    }
                    if !f.error_faces().is_null() {
                        Builder.add(&made, f.error_faces())?;
                    }
                    Ok(())
                });
            }
            Ok(made.as_shape().clone())
        }
        _ => Err("unknown group".into()),
    }
}

const ALL: [Status; 18] = [
    Status::Ok, Status::Done1, Status::Done2, Status::Done3, Status::Done4, Status::Done5, Status::Done6, Status::Done7, Status::Done8,
    Status::Done, Status::Fail1, Status::Fail2, Status::Fail3, Status::Fail4, Status::Fail5, Status::Fail6, Status::Fail7, Status::Fail8,
];
fn solid_flags(f: &ShapeFixSolid) -> i32 {
    ALL.iter().enumerate().map(|(i, &s)| b(f.status(s)) << i).sum()
}
fn shell_flags(f: &ShapeFixShell) -> i32 {
    ALL.iter().enumerate().map(|(i, &s)| b(f.status(s)) << i).sum()
}

/// The answers of a group of questions, and the shape it made.
pub fn run(group: &str, s: &Shape, name: &str, said: &mut String) -> Option<Shape> {
    let mut r = Rng(seed_of(name));
    let _ = sa::is_outer_bound;
    let made: Result<Option<Shape>, E> = match group {
        "edges" => { edges(s, &mut r, said); Ok(None) }
        "overlap" => overlap(s, &mut r, said).map(|_| None),
        "curves" => curves(s, &mut r, said).map(|_| None),
        "surfaces" => surfaces(s, &mut r, said).map(|_| None),
        "transfer" => transfer(s, &mut r, said).map(Some),
        "build" => build(s, &mut r, said).map(Some),
        "counts" => { counts(s, &mut r, said); Ok(None) }
        "order" => order(&mut r, said).map(|_| None),
        "wires" => wires(s, &mut r, said).map(Some),
        "switches" => switches(s, &mut r, said).map(Some),
        "tools" => tools(s, &mut r, said).map(Some),
        _ => whole(group, s, &mut r, said).map(Some),
    };
    made.unwrap_or_else(|_| {
        said.push_str("threw");
        None
    })
}
