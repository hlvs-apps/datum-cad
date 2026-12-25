// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The functions of `ChFi3d_Builder_0.cxx` that work on curves and surfaces, on the edges and faces of many bodies and
//! on random faces (`oracle/chfi3d_geom.cpp`).

use std::sync::Arc;

use occt_blend::chfids::{ChFiDSCommonPoint, ChFiDSMap, ChFiDSSurfData, HSurfData};
use occt_bnd::BndBox;
use occt_brepadaptor::{BRepAdaptorSurface, CurveAdaptor, SurfaceAdaptor};
use occt_fillet::chfi3d::{builder_0 as b0, SearchSing};
use occt_fillet::geom_fill::{BoundaryCurve, HBoundary};
use occt_geom::geom2d::{BSplineCurve2d, Circle2d, GeomCurve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::{
    Circle, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, Line,
    RectangularTrimmedSurface, SurfaceType, TrimmedCurve,
};
use occt_gp::{elclib, gp2d, Ax2, Ax2d, Circ, Dir, Dir2d, Pnt, Pnt2d, Vec2d, Vec3};
use occt_math::function::{Function, FunctionWithDerivative};
use occt_topo::brep::tool as bt;
use occt_topo::{top_exp, topods, Edge, Explorer, Face, Orientation, ShapeEnum};
use serde_json::Value;

use crate::common::{a_box, map, read, Rng, Tally, L};

fn boundary(o: &mut L, b: &HBoundary) {
    let b = b.get();
    let (c, with_surf): (CurveAdaptor, bool) = match &b.curve {
        BoundaryCurve::Simple(c) => (c.clone(), false),
        BoundaryCurve::WithSurf(c) => ((**c).clone().into(), true),
    };
    let (f, l) = (c.first_parameter(), c.last_parameter());
    o.b(with_surf).n(b.tol3d).n(b.tolang).n(f).n(l);
    for k in 0..=4 {
        let d = c.d1(f + (l - f) * f64::from(k) / 4.0).unwrap();
        o.p(&d.p).v(&d.d1);
    }
}

/// A line that others cross more than once: a circle, a wave along x, a wave along y.
fn trace(r: &mut Rng, kind: i32) -> HCurve2d {
    if kind == 0 {
        let q = r.two(5.0);
        let at = Ax2d::new(Pnt2d::new(q.x() * 0.2, q.y() * 0.2), gp2d::DX2D);
        return Arc::new(Circle2d::new(&at, r.uniform(1.0, 3.0), true).unwrap().into());
    }
    let x0 = r.uniform(-1.0, 1.0);
    let y0 = r.uniform(-1.0, 1.0);
    let h = r.uniform(1.0, 3.0);
    let pole = |i: i32| {
        let (x, y) = (x0 + f64::from(i - 4) * 1.3, y0 + if i % 2 != 0 { h } else { -h });
        if kind == 2 { Pnt2d::new(y, x) } else { Pnt2d::new(x, y) }
    };
    let kn = vec![0.0, 1.0, 2.0, 3.0, 4.0];
    Arc::new(BSplineCurve2d::new((1..=7).map(pole).collect(), kn, vec![4, 1, 1, 1, 4], 3, false).unwrap().into())
}

fn numbers(t: &mut Tally, c: &Value, small: bool) {
    let mut r = Rng(11);
    let mut l = L::new();
    for k in 0..if small { 6 } else { 40 } {
        let mut u = r.uniform(-20.0, 20.0);
        let f = r.uniform(-5.0, 5.0);
        let p = r.uniform(1.0, 7.0);
        if k % 5 == 0 {
            u = f + 2.0 * p + if k % 10 != 0 { 1e-9 } else { -1e-9 };
        }
        l.t(|o| Ok({ o.n(b0::in_period(u, f, f + p, 1e-8)?); }));
        let (a, b, c, d) = (r.two(5.0), r.two(5.0), r.two(5.0), r.two(5.0));
        l.t(|o| {
            let mut x = [0.0; 6];
            let [x0, x1, x2, x3, ..] = &mut x;
            b0::boite(&a, &b, x0, x1, x2, x3)?;
            x[..4].iter().for_each(|y| { o.n(*y); });
            let [x0, x1, x2, x3, x4, x5] = &mut x;
            b0::boite_of_four(&a, &b, &c, &d, x0, x1, x2, x3, x4, x5)?;
            x.iter().for_each(|y| { o.n(*y); });
            Ok(())
        });
        let (v, du, dv) = (Vec3(r.three(5.0)), Vec3(r.three(5.0)), Vec3(r.three(5.0)));
        l.t(|o| {
            let (mut x, mut y) = (0.0, 0.0);
            b0::coefficient(&v, &du, &dv, &mut x, &mut y)?;
            o.n(x).n(y);
            Ok(())
        });
        l.t(|o| {
            let (mut s, mut m) = ([0; 3], [[0.0; 3]; 3]);
            for i in 0..3 {
                s[i] = if r.next() % 2 != 0 { 1 } else { -1 };
                for j in 0..3 {
                    m[i][j] = r.uniform(0.0, 1.0);
                }
            }
            o.i(b0::search_pivot(&mut s, &m, 0.05)?);
            Ok(())
        });
        let (pa, pb) = (Pnt::from_xyz(r.three(5.0)), Pnt::from_xyz(r.three(5.0)));
        l.t(|o| {
            let (mut va, mut vb) = (v, du);
            o.curve(Some(&b0::spine_curve(&pa, &mut va, &pb, &mut vb, 0.7)?));
            o.v(&va).v(&vb);
            Ok(())
        });
        l.t(|o| {
            let (mut f, mut l) = (-7.0, -8.0);
            o.curve(b0::circular_spine(&mut f, &mut l, &pa, &v, &pb, &du, 1.5)?.as_ref());
            o.n(f).n(l);
            Ok(())
        });
        l.t(|o| {
            let ax = Ax2::new(pa, Dir::from_vec(v)?, Dir::from_vec(v.crossed(&du))?)?;
            let c = Circ::new(ax, 2.5)?;
            let a0 = r.uniform(0.0, 1.0);
            let a1 = a0 + r.uniform(0.2, 3.0);
            let (q0, t0) = elclib::d1_circ(a0, &c);
            let (q1, t1) = elclib::d1_circ(a1, &c);
            let (mut f, mut l) = (-7.0, -8.0);
            let t1 = if k % 2 != 0 { t1 } else { t1.reversed() };
            o.curve(b0::circular_spine(&mut f, &mut l, &q0, &t0, &q1, &t1, 2.5)?.as_ref());
            o.n(f).n(l);
            Ok(())
        });
        for j in 0..6 {
            let from = r.uniform(-3.0, 3.0);
            let len = r.uniform(0.5, 4.0);
            let q = match j {
                1 => Pnt2d::new(a.x(), a.y() + len),
                2 => Pnt2d::new(a.x(), a.y() - len),
                3 => Pnt2d::new(a.x() + len, a.y()),
                4 => Pnt2d::new(a.x() - len, a.y()),
                5 => Pnt2d::new(a.x() - len * 1.1, a.y()),
                _ => b,
            };
            l.t(|o| {
                let mut c = None;
                b0::compute_pcurv_uv(&a, &q, &mut c, from, from + len, k % 2 != 0)?;
                o.curve2d(c.as_ref());
                Ok(())
            });
        }
        for j in 0..8 {
            let t1 = trace(&mut r, j % 3);
            let t2 = trace(&mut r, j / 3);
            let data = |c: &HCurve2d| {
                let mut d = ChFiDSSurfData::new();
                let i = d.change_interference_on_s1();
                i.set_interference(1, Orientation::Forward, Some(c.clone()), Some(c.clone()));
                i.set_first_parameter(c.first_parameter());
                i.set_last_parameter(c.last_parameter());
                HSurfData::new(d)
            };
            let (d1, d2) = (data(&t1), data(&t2));
            for m in 0..8 {
                let r1 = r.uniform(0.0, 4.0);
                let r2 = r.uniform(0.0, 4.0);
                let at = r.two(5.0);
                l.t(|o| {
                    let (mut x, mut y) = (-7.0, -8.0);
                    let (s1, s2) = (if m & 1 != 0 { 1 } else { -1 }, if m & 2 != 0 { 1 } else { -1 });
                    let ok = b0::int_traces(&d1, r1, &mut x, 1, s1, &d2, r2, &mut y, 1, s2, &at, m & 4 != 0, false)?;
                    o.b(ok).n(x).n(y);
                    Ok(())
                });
            }
        }
        l.t(|o| {
            let (mut d1, mut d2) = (Dir2d::new(c.x(), c.y())?, Dir2d::new(d.x(), d.y())?);
            o.curve2d(b0::build_pcurve_dir(&a, &mut d1, &b, &mut d2, k % 2 != 0)?.as_ref());
            o.n(d1.x()).n(d1.y()).n(d2.x()).n(d2.y());
            Ok(())
        });
    }
    t.check_each("numbers", &l.list(), &c["r"]);
}

fn trimmed(f: &Face) -> GeomAdaptorSurface {
    let b = BRepAdaptorSurface::new(f, true).unwrap();
    let (u1, u2) = (b.first_u_parameter().max(-40.0), b.last_u_parameter().min(40.0));
    let (v1, v2) = (b.first_v_parameter().max(-40.0), b.last_v_parameter().min(40.0));
    let s = bt::surface_transformed(f).unwrap().unwrap();
    let s = RectangularTrimmedSurface::with_bounds(s, u1, u2, v1, v2).unwrap();
    GeomAdaptorSurface::new(&Arc::new(s.into())).unwrap()
}

/// The surface of a face with a location (kind 0), the same with its bounds (1), the surface alone (2), cut at the
/// bounds (3).
fn adaptor(f: &Face, kind: i32) -> SurfaceAdaptor {
    if kind < 2 {
        BRepAdaptorSurface::new(f, kind == 1).unwrap().to_surface()
    } else if kind == 3 {
        trimmed(f).into()
    } else {
        GeomAdaptorSurface::new(&bt::surface_transformed(f).unwrap().unwrap()).unwrap().into()
    }
}

fn face(t: &mut Tally, name: &str, f: &Face, r: &mut Rng, small: bool, occt: &Value) {
    let bs = BRepAdaptorSurface::new(f, true).unwrap();
    let (u1, u2) = (bs.first_u_parameter().max(-50.0), bs.last_u_parameter().min(50.0));
    let (v1, v2) = (bs.first_v_parameter().max(-50.0), bs.last_v_parameter().min(50.0));
    let uv = |r: &mut Rng| {
        let a = r.uniform(0.05, 0.95);
        let b = r.uniform(0.05, 0.95);
        Pnt2d::new(u1 + (u2 - u1) * a, v1 + (v2 - v1) * b)
    };
    let s0: HSurface = bt::surface_transformed(f).unwrap().unwrap();
    let mut es = Vec::new();
    let mut x = Explorer::find(f, ShapeEnum::Edge);
    while x.more() {
        let e = topods::edge(x.current()).unwrap();
        if !bt::degenerated(&e) {
            es.push(e);
        }
        x.next();
    }
    let mut l = L::new();
    for kind in 0..4 {
        let s = adaptor(f, kind);
        l.t(|o| Ok({ o.n(b0::conv_tol2d_to_tol3d(&s, 1e-5)?); }));
        l.t(|o| {
            let t = b0::trsfsurf(&s)?.unwrap();
            let b = t.bounds();
            let q = uv(r);
            o.n(b.0).n(b.1).n(b.2).n(b.3).p(&t.value(q.x(), q.y())?);
            Ok(())
        });
    }
    for k in 0..4 {
        let (a, b) = (uv(r), uv(r));
        let (mut x0, mut x1, mut x2, mut x3) = (0.0, 0.0, 0.0, 0.0);
        b0::boite(&a, &b, &mut x0, &mut x1, &mut x2, &mut x3).unwrap();
        l.t(|o| {
            let mut s = BRepAdaptorSurface::new(f, k / 2 != 0)?;
            b0::bound_fac(&mut s, x0, x1, x2, x3, k % 2 != 0)?;
            o.n(s.first_u_parameter()).n(s.last_u_parameter()).n(s.first_v_parameter()).n(s.last_v_parameter());
            o.p(&s.d0(a.x(), a.y())?);
            Ok(())
        });
        l.t(|o| {
            let mut s = GeomAdaptorSurface::new(&s0)?;
            b0::bound_srf(&mut s, x0, x1, x2, x3, k % 2 != 0)?;
            o.n(s.first_u_parameter()).n(s.last_u_parameter()).n(s.first_v_parameter()).n(s.last_v_parameter());
            Ok(())
        });
        l.t(|o| {
            let mut s = trimmed(f);
            b0::bound_srf(&mut s, x0, x1, x2, x3, k % 2 != 0)?;
            o.n(s.first_u_parameter()).n(s.last_u_parameter()).n(s.first_v_parameter()).n(s.last_v_parameter());
            Ok(())
        });
    }
    for k in 0..3 {
        let (a, b) = (uv(r), uv(r));
        let odd = k % 2 != 0;
        l.t(|o| {
            let mut p = s0.value(a.x(), a.y())?;
            if k == 1 {
                p.translate(&Vec3::new(0.01, -0.02, 0.03));
            }
            let (mut u, mut v) = (0.0, 0.0);
            b0::parameters(&s0, &p, &mut u, &mut v)?;
            o.n(u).n(v);
            Ok(())
        });
        let s = adaptor(f, k);
        let (wa, wb) = (r.two(1.0), r.two(1.0));
        let (wa, wb) = (Vec2d::new(wa.x(), wa.y()), Vec2d::new(wb.x(), wb.y()));
        let (va, vb) = (Vec3(r.three(1.0)), Vec3(r.three(1.0)));
        l.t(|o| Ok({ o.curve2d(b0::build_pcurve_vec2d(&s, &a, &wa, &b, &wb, odd)?.as_ref()); }));
        l.t(|o| Ok({ o.curve2d(b0::build_pcurve_vec(&s, &a, &va, &b, &vb, odd)?.as_ref()); }));
        let (s1, s2) = (if k != 0 { 1 } else { -1 }, if k == 1 { 1 } else { -1 });
        l.t(|o| {
            let mut c = None;
            boundary(o, &b0::mkbound_vec2d(&s, &mut c, s1, &a, &wa, s2, &b, &wb, 1e-4, 1e-3)?);
            o.curve2d(c.as_ref());
            Ok(())
        });
        l.t(|o| {
            let (mut c, mut x, mut y) = (None, va, vb);
            boundary(o, &b0::mkbound_vec(&s, &mut c, s1, &a, &mut x, s2, &b, &mut y, 1e-4, 1e-3)?);
            o.curve2d(c.as_ref()).v(&x).v(&y);
            Ok(())
        });
        l.t(|o| Ok(boundary(o, &b0::mkbound_geom(&s0, &a, &b, 1e-4, 1e-3, odd)?)));
        l.t(|o| Ok(boundary(o, &b0::mkbound_points(&s, &a, &b, 1e-4, 1e-3, odd)?)));
        l.t(|o| {
            let mut c = None;
            boundary(o, &b0::mkbound_points_curve(&s, &mut c, &a, &b, 1e-4, 1e-3, odd)?);
            o.curve2d(c.as_ref());
            Ok(())
        });
        let p = s.value(a.x(), a.y()).unwrap();
        let mut n = va;
        if n.magnitude() < 0.1 {
            n = Vec3::new(0.0, 0.0, 1.0);
        }
        let line = Line::from_pnt_dir(p.translated(&n.multiplied(-3.0)), Dir::from_vec(n).unwrap());
        let ax = Ax2::from_pnt_dir(p.translated(&n), Dir::from_vec(n.crossed(&vb)).unwrap());
        let circ = Circle::new(ax, n.magnitude()).unwrap();
        let line: CurveAdaptor = GeomAdaptorCurve::with_bounds(&Arc::new(line.into()), -40.0, 60.0).unwrap().into();
        let circ: CurveAdaptor = GeomAdaptorCurve::new(&Arc::new(circ.into())).unwrap().into();
        for c in [line, circ] {
            for w in [-2.0e100, 2.0e100, 1.0] {
                l.t(|o| {
                    let (mut q, mut x) = (Pnt2d::new(-1.0, -2.0), w);
                    let ok = b0::int_cs(&s, &c, &mut q, &mut x)?;
                    o.b(ok).q(&q).n(x);
                    Ok(())
                });
            }
            if bs.get_type() == SurfaceType::Plane {
                for sens in [true, false] {
                    l.t(|o| {
                        let mut x = -77.0;
                        let ok = b0::inter_plane_edge(&s, &c, &mut x, sens, 1e-4)?;
                        o.b(ok).n(x);
                        Ok(())
                    });
                }
            }
        }
    }
    let ne = es.len().min(if small { 1 } else { 4 });
    for i in 0..ne {
        border(&mut l, f, &s0, &es[i], &es[(i + 1) % es.len()], bs.get_type());
    }
    t.check_each(name, &l.list(), occt);
}

/// The functions that take curves, on two edges of a face.
fn border(l: &mut L, face: &Face, s0: &HSurface, e: &Edge, e2: &Edge, typ: SurfaceType) {
    let (pc, ..) = bt::curve_on_surface(e, face);
    let (mut pd, f2, t2, _) = bt::curve_on_surface(e2, face);
    if e2.is_same(e) {
        pd = pc.clone();
    }
    let (c3, f, t) = bt::curve_transformed(e).unwrap();
    let (Some(pc), Some(pd), Some(c3)) = (pc, pd, c3) else { return };
    let hc: CurveAdaptor = GeomAdaptorCurve::with_bounds(&c3, f, t).unwrap().into();
    for kind in 0..3 {
        let s = adaptor(face, kind);
        l.t(|o| {
            let (mut c, mut tol) = (None, -1.0);
            b0::project_pcurv(&hc, &s, &mut c, 1e-4, &mut tol)?;
            o.curve2d(c.as_ref()).n(tol);
            Ok(())
        });
        l.t(|o| {
            let (mut c, mut tol) = (Some(pc.clone()), -1.0);
            let ok = b0::check_same_parameter(&hc, &mut c, &s, 1e-4, &mut tol)?;
            o.b(ok).n(tol);
            Ok(())
        });
        l.t(|o| {
            let (mut c, mut tol) = (None, -1.0);
            b0::compute_pcurv(&hc, &pc.value(f)?, &pc.value(t)?, &mut c, &s, f, t, 1e-4, &mut tol, false)?;
            o.curve2d(c.as_ref()).n(tol);
            Ok(())
        });
        l.t(|o| {
            let (mut c, mut tol) = (None, -1.0);
            b0::compute_pcurv(&hc, &pc.value(t)?, &pc.value(f)?, &mut c, &s, f, t, 1e-4, &mut tol, true)?;
            o.b(b0::same_parameter(&hc, &mut c, &s, 1e-6, &mut tol)?);
            o.curve2d(c.as_ref()).n(tol);
            Ok(())
        });
    }
    l.t(|o| {
        let (mut c, mut tol) = (None, -1.0);
        b0::compute_pcurv_geom(&c3, &pc.value(f)?, &pc.value(t)?, &mut c, s0, f, t, 1e-4, &mut tol, false)?;
        o.b(b0::same_parameter_geom(&c3, &mut c, s0, f, t, 1e-7, &mut tol)?);
        o.curve2d(c.as_ref()).n(tol);
        Ok(())
    });
    l.t(|o| {
        let tr = TrimmedCurve2d::with_defaults(pc.clone(), f + (t - f) * 0.2, f + (t - f) * 0.7)?;
        let mut c: Option<HCurve2d> = Some(Arc::new(tr.into()));
        b0::reparam_pcurv(1.0, 2.5, &mut c)?;
        o.curve2d(c.as_ref());
        let mut c = Some(pc.clone());
        b0::reparam_pcurv(1.0, 2.5, &mut c)?;
        o.curve2d(c.as_ref());
        Ok(())
    });
    l.t(|o| {
        let mut c = None;
        b0::trim_curve(&c3, &c3.value(f + (t - f) * 0.2)?, &c3.value(f + (t - f) * 0.7)?, &mut c)?;
        o.curve(c.as_ref());
        Ok(())
    });
    l.t(|o| {
        let (mut a, mut b) = (BndBox::default(), BndBox::default());
        b0::enlarge_box_by_curve(&c3, f, t, &mut a, &mut b)?;
        a_box(o, &a);
        b0::enlarge_box_by_pcurve(&adaptor(face, 0), &pc, f, t, &mut a, &mut b)?;
        a_box(o, &a);
        a_box(o, &b);
        b0::enlarge_box_by_edge(e, &[face.as_shape().clone()], (f + t) / 2.0, &mut a)?;
        a_box(o, &a);
        Ok(())
    });
    l.t(|o| {
        let (c, _, h) = bt::curve_transformed(e2)?;
        let mut s = SearchSing::new(&c3, &c.unwrap());
        for k in 0..3 {
            let (x, mut v, mut d) = (t.min(h) * 0.3 * f64::from(k + 1), 0.0, 0.0);
            assert!(s.value(x, &mut v) && s.derivative(x, &mut d));
            o.n(v).n(d);
            assert!(s.values(x, &mut v, &mut d));
            o.n(v).n(d);
        }
        Ok(())
    });
    let spline = matches!(typ, SurfaceType::BSplineSurface | SurfaceType::BezierSurface);
    for k in 0..7 {
        if k == 6 && spline {
            continue;
        }
        let (ta, tb) = (f + (t - f) * 0.25, f2 + (t2 - f2) * 0.6);
        let (a, mut b) = (pc.value(ta).unwrap(), pd.value(tb).unwrap());
        if k == 4 {
            b.set_x(a.x());
        }
        if k == 5 {
            b.set_y(a.y());
        }
        let (mut p1, mut p2) = (ChFiDSCommonPoint::new(), ChFiDSCommonPoint::new());
        p1.set_point(s0.value(a.x(), a.y()).unwrap());
        p2.set_point(s0.value(b.x(), b.y()).unwrap());
        if k != 3 {
            p1.set_arc(1e-4, e.clone(), ta, Orientation::Forward);
        }
        p2.set_arc(1e-4, e2.clone(), tb, Orientation::Reversed);
        if k == 2 {
            p2.set_vertex(top_exp::first_vertex(e2, false));
        }
        l.t(|o| {
            let mut c = (k == 6).then(|| c3.clone());
            let (mut p, mut x, mut y, mut tol) = (None, f, t, -1.0);
            let arete = |c: &mut Option<HCurve>, p: &mut Option<HCurve2d>, x: &mut f64, y: &mut f64, tol: &mut f64, flag| {
                b0::compute_arete(&p1, &a, &p2, &b, s0, c, p, x, y, 1e-4, 1e-5, tol, flag)
            };
            arete(&mut c, &mut p, &mut x, &mut y, &mut tol, if k == 6 { 2 } else { 0 })?;
            o.curve(c.as_ref()).curve2d(p.as_ref()).n(x).n(y).n(tol);
            if k == 4 || k == 5 {
                for flag in [1, 2] {
                    arete(&mut c, &mut p, &mut x, &mut y, &mut tol, flag)?;
                    o.curve2d(p.as_ref()).n(tol);
                }
            }
            Ok(())
        });
    }
    for k in 0..6 {
        let q = if k == 5 { &pc } else { &pd };
        let (j1, j2) = (1 + k % 2, 1 + k / 2 % 2);
        let data = |j: i32, c: &HCurve2d, f: f64, t: f64| {
            let mut d = ChFiDSSurfData::new();
            let i = d.change_interference(j);
            i.set_interference(1, Orientation::Forward, Some(c.clone()), Some(c.clone()));
            i.set_first_parameter(f);
            i.set_last_parameter(t);
            HSurfData::new(d)
        };
        let d1 = data(j1, &pc, f, t);
        let d2 = if k == 5 { data(j2, q, f, t) } else { data(j2, q, f2, t2) };
        let (s1, s2) = (if k & 1 != 0 { -1 } else { 1 }, if k & 2 != 0 { -1 } else { 1 });
        l.t(|o| {
            let (mut x, mut y) = (-7.0, -8.0);
            let (r1, r2) = (if s1 > 0 { f } else { t }, if s2 > 0 { f2 } else { t2 });
            let at = pc.value(t)?;
            let ok = b0::int_traces(&d1, r1, &mut x, j1, s1, &d2, r2, &mut y, j2, s2, &at, k >= 3, k != 4)?;
            o.b(ok).n(x).n(y);
            Ok(())
        });
        l.t(|o| {
            let gs = GeomAdaptorSurface::new(s0)?;
            let mut x = f + (t - f) * (0.2 + 0.1 * f64::from(k));
            let mut y = f2 + (t2 - f2) * (0.9 - 0.1 * f64::from(k));
            let mut p = Pnt::default();
            let (d1, d2) = (d1.get(), d2.get());
            b0::computes_int_pc_point(d1.interference(j1), d2.interference(j2), &gs, &gs, &mut x, &mut y, &mut p)?;
            o.n(x).n(y).p(&p);
            Ok(())
        });
    }
}

fn pair(t: &mut Tally, name: &str, i: usize, e: &Edge, f1: &Face, f2: &Face, occt: &Value) {
    let (p1, ..) = bt::curve_on_surface(e, f1);
    let (p2, ..) = bt::curve_on_surface(e, f2);
    let (c3, f, t0) = bt::curve_transformed(e).unwrap();
    let (Some(p1), Some(p2), Some(c3)) = (p1, p2, c3) else { return };
    let mut l = L::new();
    l.i(i as i32);
    l.t(|o| {
        let c: HCurve = Arc::new(TrimmedCurve::with_defaults(c3.clone(), f, t0)?.into());
        o.n(b0::eval_tol_reached(&adaptor(f1, 0), &p1, &adaptor(f2, 0), &p2, &c)?);
        Ok(())
    });
    for k in 0..8 {
        let mut x = f + (t0 - f) * if k >= 2 { 0.1 } else { 0.0 };
        let mut y = t0 - (t0 - f) * if k >= 2 { 0.3 } else { 0.0 };
        if k == 5 || k == 7 {
            std::mem::swap(&mut x, &mut y);
        }
        l.t(|o| {
            let (a1, b1) = (p1.value(x)?, p1.value(y)?);
            let (a2, b2) = (p2.value(x)?, p2.value(y)?);
            let mut s1 = BRepAdaptorSurface::new(f1, false)?;
            let mut s2 = BRepAdaptorSurface::new(f2, false)?;
            if k != 1 && k < 6 {
                let (mut q0, mut q1, mut q2, mut q3) = (0.0, 0.0, 0.0, 0.0);
                b0::boite(&a1, &b1, &mut q0, &mut q1, &mut q2, &mut q3)?;
                b0::bound_fac(&mut s1, q0, q1, q2, q3, true)?;
                b0::boite(&a2, &b2, &mut q0, &mut q1, &mut q2, &mut q3)?;
                b0::bound_fac(&mut s2, q0, q1, q2, q3, true)?;
            }
            let (mut c, mut c1, mut c2, mut tol) = (None, None, None, -1.0);
            let ok = b0::compute_curves(
                &s1.to_surface(),
                &s2.to_surface(),
                &[a1.x(), a1.y(), a2.x(), a2.y()],
                &[b1.x(), b1.y(), b2.x(), b2.y()],
                &mut c,
                &mut c1,
                &mut c2,
                if k == 4 { 1e-6 } else { 1e-4 },
                1e-5,
                &mut tol,
                k < 3,
            )?;
            o.b(ok);
            if ok {
                o.n(tol).curve(c.as_ref()).curve2d(c1.as_ref()).curve2d(c2.as_ref());
            }
            Ok(())
        });
    }
    t.check_each(name, &l.list(), occt);
}

fn run(golden: &str, small: bool) {
    let (mut tf, mut tp) = (Tally::default(), Tally::default());
    for c in occt_testkit::golden(golden) {
        let name = c["name"].as_str().unwrap();
        if std::env::var("CHFI3D_ONLY").is_ok_and(|o| o != name) {
            continue;
        }
        if name == "numbers" {
            numbers(&mut tf, &c, small);
            continue;
        }
        let s = read(&c["brep"]);
        let mut r = Rng(5);
        let fs = map(&s, ShapeEnum::Face);
        for (i, (f, occt)) in fs.iter().zip(c["faces"].as_array().unwrap()).enumerate() {
            face(&mut tf, &format!("{name} face {}", i + 1), &topods::face(f).unwrap(), &mut r, small, occt);
        }
        let mut ef = ChFiDSMap::new();
        ef.fill(&s, ShapeEnum::Edge, ShapeEnum::Face);
        let es = map(&s, ShapeEnum::Edge);
        for occt in c["pairs"].as_array().unwrap() {
            let i = occt[0].as_u64().unwrap() as usize;
            let e = topods::edge(es.find_key(i)).unwrap();
            let (mut f1, mut f2) = (Face::default(), Face::default());
            b0::conexfaces(&e, &mut f1, &mut f2, &ef).unwrap();
            pair(&mut tp, &format!("{name} edge {i}"), i, &e, &f1, &f2, occt);
        }
    }
    println!("{golden}, two faces");
    tp.report();
    tf.finish(golden);
    tp.finish(golden);
}

#[test]
fn few_faces() {
    run("chfi3d_geom_small", true);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_faces() {
    run("chfi3d_geom", false);
}
