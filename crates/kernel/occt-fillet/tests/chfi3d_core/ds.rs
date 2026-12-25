// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The functions of `ChFi3d_Builder_0.cxx` that work on stripes and on the data structure, on stripes made of random
//! numbers along the contours of many bodies (`oracle/chfi3d_ds.cpp`).

use std::sync::Arc;

use occt_blend::chfids::{
    AnySpine, ChFiDSCommonPoint, ChFiDSElSpine, ChFiDSFilSpine, ChFiDSMap, ChFiDSStripe, ChFiDSSurfData, HElSpine,
    HSpine, HStripe, HSurfData, State,
};
use occt_bnd::BndBox;
use occt_fillet::chfi3d::builder_0 as b0;
use occt_geom::geom2d::{BSplineCurve2d, GeomCurve2d, HCurve2d};
use occt_geom::{
    BSplineCurve, BSplineSurface, CylindricalSurface, GeomSurface, HCurve, HSurface, Plane, Shape as Cont, ToroidalSurface,
};
use occt_gp::{Ax3, Dir, Pnt, Pnt2d, Vec3, XY};
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, State as TopState,
};
use occt_topopebrep::ds::{Curve as DSCurve, DataStructure, HInterference, Surface as DSSurface};
use serde_json::Value;

use crate::common::{a_box, read, Index, Rng, Tally, L};

fn pick(r: &mut Rng, n: u64) -> u64 {
    r.next() % n
}

fn side(r: &mut Rng) -> Orientation {
    if pick(r, 2) != 0 {
        Orientation::Forward
    } else {
        Orientation::Reversed
    }
}

fn seg(a: Pnt, b: Pnt) -> HCurve {
    Arc::new(BSplineCurve::new(vec![a, b], vec![0.0, 1.0], vec![2, 2], 1, false).unwrap().into())
}

fn seg2(a: Pnt2d, b: Pnt2d) -> HCurve2d {
    Arc::new(BSplineCurve2d::new(vec![a, b], vec![0.0, 1.0], vec![2, 2], 1, false).unwrap().into())
}

fn edges_of(f: &Face) -> Vec<Edge> {
    let mut es = Vec::new();
    let mut x = Explorer::find(f, ShapeEnum::Edge);
    while x.more() {
        let e = topods::edge(x.current()).unwrap();
        if !bt::degenerated(&e) {
            es.push(e);
        }
        x.next();
    }
    es
}

fn common_point(cp: &mut ChFiDSCommonPoint, r: &mut Rng, p: Pnt, f: &Face) {
    cp.set_point(p);
    cp.set_tolerance(r.uniform(1e-7, 1e-3));
    let es = edges_of(f);
    let e = &es[pick(r, es.len() as u64) as usize];
    let (a, b) = bt::range(e);
    let w = a + (b - a) * r.uniform(0.1, 0.9);
    let o = side(r);
    if pick(r, 3) != 0 {
        cp.set_arc(1e-4, e.clone(), w, o);
    }
    if pick(r, 5) == 0 {
        let v = top_exp::first_vertex(e, false);
        if !v.is_null() {
            cp.set_point(bt::pnt(&v));
            cp.set_vertex(v);
        }
    }
}

struct Contour {
    es: Vec<Edge>,
    closed: bool,
}

fn make(d: &DataStructure, r: &mut Rng, c: &Contour, ef: &ChFiDSMap, body: &Shape) -> HStripe {
    let mut sp = ChFiDSFilSpine::with_tol(1.0e-4);
    for e in &c.es {
        sp.set_edges(e);
    }
    if c.closed {
        sp.set_first_status(State::Closed);
        sp.set_last_status(State::Closed);
    }
    sp.load().unwrap();
    sp.set_radius(1.5).unwrap();
    let last = sp.last_parameter().unwrap();
    if pick(r, 3) == 0 {
        sp.set_radius_at(&XY::new(last * 0.5, 2.0), 1).unwrap();
    }
    let mut es = ChFiDSElSpine::new();
    es.set_first_parameter(sp.first_parameter());
    es.set_last_parameter(last);
    es.set_periodic(c.closed);
    let (p, v) = sp.d1(sp.first_parameter()).unwrap();
    es.set_first_point_and_tgt(p, v);
    let (p, v) = sp.d1(last).unwrap();
    es.set_last_point_and_tgt(p, v);
    let mut hes = HElSpine::new(es);
    let mut hsp = HSpine::new(AnySpine::Fil(sp));
    b0::perform_el_spine(&mut hes, &mut hsp, Cont::C1, 1.0e-4, false, None).unwrap();
    hsp.change(|s| s.append_el_spine(&hes)).unwrap();
    let sp = hsp.get();

    let mut st = ChFiDSStripe::new();
    st.set_spine(hsp.clone());
    st.set_solid_index(d.add_shape(body));
    st.set_orientation_on_s(side(r), 1);
    st.set_orientation_on_s(side(r), 2);
    st.change_set_of_surf_data();
    let mut before: Option<HSurfData> = None;
    for (n, e) in c.es.iter().enumerate() {
        let (mut f0, mut f1) = (Face::default(), Face::default());
        b0::conexfaces(e, &mut f0, &mut f1, ef).unwrap();
        if f1.is_null() {
            f1 = f0.clone();
        }
        let f = [f0, f1];
        let mut sd = ChFiDSSurfData::new();
        *sd.change_orientation() = side(r);
        let kind = pick(r, 4);
        let loc = Pnt::from_xyz(r.three(5.0));
        let ax = Ax3::from_pnt_dir(loc, Dir::from_xyz(r.three(1.0)).unwrap());
        let (mut uv, mut us) = ([[Pnt2d::default(); 2]; 2], [[Pnt2d::default(); 2]; 2]);
        let mut p = [[Pnt::default(); 2]; 2];
        let rev = e.orientation() == Orientation::Reversed;
        for s in 0..2 {
            let (pc, a, b, _) = bt::curve_on_surface(e, &f[s]);
            let pc = pc.unwrap();
            let off = r.two(0.3);
            for k in 0..2 {
                let at = pc.value(if (k == 1) != rev { b } else { a }).unwrap();
                uv[s][k] = Pnt2d::new(at.x() + off.x(), at.y() + off.y());
                let sf = bt::surface_transformed(&f[s]).unwrap().unwrap();
                p[s][k] = sf.value(uv[s][k].x(), uv[s][k].y()).unwrap();
            }
        }
        let surf: HSurface = if kind == 0 {
            for s in 0..2 {
                for k in 0..2 {
                    us[s][k] = Pnt2d::new(k as f64, s as f64);
                }
            }
            // Row by row: along the edge, then across.
            let q = [p[0][0], p[1][0], p[0][1], p[1][1]];
            let (kn, m) = ([0.0, 1.0], [2, 2]);
            Arc::new(BSplineSurface::new(&q, 2, &kn, &kn, &m, &m, 1, 1, false, false).unwrap().into())
        } else {
            let a = r.uniform(0.0, 1.0);
            let b = r.uniform(1.5, 3.0);
            for s in 0..2 {
                for k in 0..2 {
                    let off = if pick(r, 3) != 0 { 0.0 } else { 0.5 };
                    us[s][k] = if kind != 2 {
                        Pnt2d::new(if s != 0 { b } else { a }, 4.0 * k as f64 + off)
                    } else {
                        Pnt2d::new(if k != 0 { b } else { a }, 1.0 + s as f64 + off)
                    };
                }
            }
            let surf: HSurface = if kind == 1 {
                Arc::new(CylindricalSurface::new(ax, 2.0).unwrap().into())
            } else if kind == 3 {
                Arc::new(Plane::new(ax).into())
            } else {
                Arc::new(ToroidalSurface::new(ax, 6.0, 1.5).unwrap().into())
            };
            for s in 0..2 {
                for k in 0..2 {
                    p[s][k] = surf.value(us[s][k].x(), us[s][k].y()).unwrap();
                }
            }
            surf
        };
        sd.change_surf(d.add_surface(&DSSurface::new(Some(surf), 1e-4)));
        for s in 0..2 {
            let on = s as i32 + 1;
            let line = if pick(r, 12) != 0 {
                d.add_curve(&mut DSCurve::new(Some(seg(p[s][0], p[s][1])), 1e-4, false))
            } else {
                0
            };
            let fi = sd.change_interference(on);
            fi.set_interference(line, side(r), Some(seg2(uv[s][0], uv[s][1])), Some(seg2(us[s][0], us[s][1])));
            let from = if pick(r, 4) != 0 { 0.0 } else { 0.05 };
            fi.set_first_parameter(from);
            fi.set_last_parameter(if pick(r, 9) != 0 { 1.0 } else { from });
            let is = match pick(r, 8) {
                0 => 0,
                1 => -d.add_surface(&DSSurface::new(Some(Arc::new(Plane::new(ax).into())), 1e-4)),
                _ => d.add_shape(&f[s]),
            };
            let ic = if pick(r, 6) != 0 { 0 } else { d.add_shape(e) };
            if s == 0 {
                sd.change_index_of_s1(is);
                sd.set_index_of_c1(ic);
            } else {
                sd.change_index_of_s2(is);
                sd.set_index_of_c2(ic);
            }
            for k in 0..2 {
                common_point(sd.change_vertex(k == 0, on), r, p[s][k], &f[s]);
            }
            if let Some(b) = &before {
                if pick(r, 2) != 0 {
                    *sd.change_vertex(true, on) = b.get().vertex(false, on).clone();
                }
            }
        }
        for k in 0..2 {
            if pick(r, 6) == 0 {
                *sd.change_vertex(k == 0, 2) = sd.vertex(k == 0, 1).clone();
            }
        }
        sd.set_first_spine_param(sp.first_parameter_of(n as i32 + 1).unwrap());
        sd.set_last_spine_param(sp.last_parameter_of(n as i32 + 1).unwrap());
        let sd = HSurfData::new(sd);
        st.change_set_of_surf_data().push(sd.clone());
        before = Some(sd);
    }
    for first in [true, false] {
        let l = st.set_of_surf_data();
        let sd = if first { l.first() } else { l.last() }.unwrap().get();
        if !first && c.closed && pick(r, 2) != 0 {
            st.set_curve(st.curve(true), false);
            for s in 1..=2 {
                st.set_index_point(st.index_point(true, s), false, s);
            }
        } else {
            let c = seg(*sd.vertex(first, 1).point(), *sd.vertex(first, 2).point());
            st.set_curve(d.add_curve(&mut DSCurve::new(Some(c), 1e-4, false)), first);
            for s in 1..=2 {
                st.set_index_point(b0::index_point_in_ds(sd.vertex(first, s), d).unwrap(), first, s);
            }
        }
        let (a, b) = (r.two(1.0), r.two(1.0));
        *st.change_p_curve(first) = Some(seg2(a, b));
        st.set_parameters(first, 0.1, 0.9);
        st.set_orientation_curve(side(r), first);
        if pick(r, 4) == 0 {
            st.in_ds(first, 1 + pick(r, 2) as i32);
        }
    }
    HStripe::new(st)
}

fn list(o: &mut L, li: &[HInterference]) {
    let mut l = L::new();
    for i in li {
        let i = i.get();
        let (gk, g, sk, s) = i.gkgsks();
        let mut x = L::new();
        x.i(gk as i32).i(g).i(sk as i32).i(s).i(i.transition().orientation(TopState::In) as i32);
        if let Some(c) = i.as_curve_point() {
            x.n(c.parameter());
        }
        if let Some(c) = i.as_surface_curve() {
            x.curve2d(c.pcurve());
        }
        l.raw(x.list());
    }
    o.raw(l.list());
}

fn dump(out: &mut L, d: &DataStructure, ix: &Index) {
    let (mut sh, mut cu, mut su, mut pt) = (L::new(), L::new(), L::new(), L::new());
    for i in 1..=d.nb_shapes() {
        let mut x = L::new();
        x.i(ix.of(&d.shape(i, false)));
        list(&mut x, &d.shape_interferences(i, false).unwrap());
        sh.raw(x.list());
    }
    for i in 1..=d.nb_curves() {
        let mut x = L::new();
        let c = d.curve(i);
        x.n(c.tolerance()).i(c.get_sci1().map_or(-1, |s| s.get().geometry())).b(c.get_sci2().is_none());
        x.curve(c.curve());
        list(&mut x, &d.curve_interferences(i));
        cu.raw(x.list());
    }
    for i in 1..=d.nb_surfaces() {
        let mut x = L::new();
        list(&mut x, &d.surface_interferences(i));
        su.raw(x.list());
    }
    for i in 1..=d.nb_points() {
        let mut x = L::new();
        let p = d.point(i).unwrap();
        x.p(p.point()).n(p.tolerance());
        pt.raw(x.list());
    }
    out.raw(sh.list()).raw(cu.list()).raw(su.list()).raw(pt.list());
}

/// All functions on one stripe.
fn alone(l: &mut L, d: &DataStructure, st: &HStripe) {
    for (j, sd) in st.get().set_of_surf_data().iter().enumerate() {
        let j = j as i32 + 1;
        for m in 0..4 {
            l.t(|o| {
                let (mut x, mut y) = (BndBox::default(), BndBox::default());
                b0::enlarge_box_by_surf_data(d, (m & 1 != 0).then_some(st), sd, &mut x, &mut y, m & 2 != 0)?;
                a_box(o, &x);
                a_box(o, &y);
                if d.nb_points() > 0 {
                    b0::set_point_tolerance(d, &x, 1 + (j + m) % d.nb_points())?;
                }
                Ok(())
            });
        }
        for jf in 1..=2 {
            l.t(|o| {
                let (mut p, mut v, mut r) = (Pnt::default(), Vec3::default(), 0.0);
                let sens = if jf == 1 { 1 } else { -1 };
                b0::extr_spine_carac(d, st, j, 0.3 * f64::from(jf), jf, sens, &mut p, &mut v, &mut r)?;
                o.p(&p).v(&v).n(r);
                Ok(())
            });
        }
        l.t(|o| {
            for m in 0..3 {
                let s = b0::bound_surf(d, sd, m, if m == 2 { 1 } else { 2 })?;
                o.n(s.first_u_parameter()).n(s.last_u_parameter()).n(s.first_v_parameter()).n(s.last_v_parameter());
            }
            Ok(())
        });
    }
}

fn run_one(d: &DataStructure, c: [&Contour; 2], st: &[HStripe; 2], ix: &Index, ids: &Value) -> Value {
    let mut l = L::new();
    l.raw(ids.clone());
    for s in st {
        alone(&mut l, d, s);
    }
    let vtx = top_exp::first_vertex(&c[0].es[0], false);
    let n = [st[0].get().set_of_surf_data().len() as i32, st[1].get().set_of_surf_data().len() as i32];
    for m in 0..8 {
        let (s1, s2) = (if m & 1 != 0 { 1 } else { -1 }, if m & 2 != 0 { 1 } else { -1 });
        let (i1, i2) = (if s1 == 1 { 1 } else { n[0] }, if s2 == 1 { 1 } else { n[1] });
        let far = m & 4 != 0;
        l.t(|o| {
            let (mut p1, mut p2, mut f, mut same) = (-7.0, -8.0, Face::default(), false);
            let (mut j1, mut j2, mut vis) = (-1, -1, false);
            let ok = b0::is_in_front(
                d, &st[0], &st[1], i1, i2, s1, s2, &mut p1, &mut p2, &mut f, &mut same, &mut j1, &mut j2, &mut vis, &vtx,
                far, far,
            )?;
            o.b(ok).n(p1).n(p2).i(ix.of(&f)).b(same).i(j1).i(j2).b(vis);
            Ok(())
        });
        if m < 4 {
            l.t(|o| {
                let (mut p1, mut p2, mut f, mut same) = (-7.0, -8.0, Face::default(), false);
                let (mut j1, mut j2, mut k1, mut k2) = (-1, -1, -1, -1);
                let ok = b0::search_fd(
                    d, &st[0], &st[1], s1, s2, &mut k1, &mut k2, &mut p1, &mut p2, i1, i2, &mut f, &mut same, &mut j1,
                    &mut j2,
                )?;
                o.b(ok).n(p1).n(p2).i(ix.of(&f)).b(same).i(j1).i(j2).i(k1).i(k2);
                Ok(())
            });
        }
    }
    l.t(|o| {
        b0::stripe_edge_inter(&st[0], &st[1], d, 1e-5)?;
        o.i(1);
        Ok(())
    });
    let mut reg = Vec::new();
    for s in st {
        l.t(|o| {
            b0::fil_ds(s.get().solid_index(), s, d, &mut reg, 1e-4, 1e-5)?;
            o.i(1);
            Ok(())
        });
    }
    let mut rg = L::new();
    for g in &reg {
        rg.i(g.curve()).b(g.is_surface1()).i(g.s1()).b(g.is_surface2()).i(g.s2());
    }
    l.raw(rg.list());
    dump(&mut l, d, ix);
    l.list()
}

fn body(t: &mut Tally, c: &Value) -> usize {
    let name = c["name"].as_str().unwrap();
    let s = read(&c["brep"]);
    let ix = Index::new(&s);
    let mut all = IndexedMapOfShape::new();
    top_exp::map_shapes_all(&s, &mut all, true, true);
    let mut ef = ChFiDSMap::new();
    ef.fill(&s, ShapeEnum::Edge, ShapeEnum::Face);
    let mut r = Rng(3);
    let runs = c["runs"].as_array().unwrap();
    let mut left_out = 0;
    for (i, occt) in runs.iter().enumerate() {
        let ids = if occt.is_null() { &c["lost"][i] } else { &occt[0] };
        let contour = |v: &Value| {
            let v: Vec<i64> = v.as_array().unwrap().iter().map(|x| x.as_i64().unwrap()).collect();
            let edge = |x: &i64| {
                let o = Orientation::from_i32((x % 4) as i32).unwrap();
                topods::edge(&all.find_key((x / 4) as usize).oriented(o)).unwrap()
            };
            Contour { closed: v[0] == 1, es: v[1..].iter().map(edge).collect() }
        };
        let cs = [contour(&ids[0]), contour(&ids[1])];
        let d = DataStructure::new();
        let st = [make(&d, &mut r, &cs[0], &ef, &s), make(&d, &mut r, &cs[1], &ef, &s)];
        let port = run_one(&d, [&cs[0], &cs[1]], &st, &ix, ids);
        if occt.is_null() {
            left_out += 1;
        } else {
            t.check_each(&format!("{name} run {i} step"), &port, occt);
        }
    }
    left_out
}

fn run(golden: &str) {
    let mut t = Tally::default();
    let left_out: usize = occt_testkit::golden(golden).iter().map(|c| body(&mut t, c)).sum();
    println!("{left_out} runs left out: OCCT reads through a null handle there");
    t.finish(golden);
}

#[test]
fn few_stripes() {
    run("chfi3d_ds_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_stripes() {
    run("chfi3d_ds");
}
