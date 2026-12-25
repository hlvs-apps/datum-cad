// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d.cxx` and the functions of `ChFi3d_Builder_0.cxx` that look at edges, faces and vertices, on every edge, face
//! and vertex of many bodies (`oracle/chfi3d_topo.cpp`).

use std::rc::Rc;

use occt_blend::chfids::{
    AnySpine, ChFiDSCommonPoint, ChFiDSFilSpine, ChFiDSMap, ChFiDSStripe, ChFiDSSurfData, HSpine, HStripe, HSurfData,
};
use occt_brepadaptor::BRepAdaptorSurface;
use occt_fillet::brep_blend::{DomainArc, Extremity, HVertex, Transition, TypeTrans};
use occt_fillet::chfi3d::{builder_0 as b0, ch_fi3d};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Geom2dAdaptorCurve, GeomSurface, Shape as Cont};
use occt_gp::{Vec3, XY};
use occt_topo::brep::tool as bt;
use occt_topo::{top_exp, topods, Edge, Explorer, Face, Orientation, Shape, ShapeEnum, Vertex};
use occt_topopebrep::ds::DataStructure;
use serde_json::Value;

use crate::common::{map, read, Index, Tally, L};

fn map_of(s: &Shape, a: ShapeEnum, b: ShapeEnum) -> ChFiDSMap {
    let mut m = ChFiDSMap::new();
    m.fill(s, a, b);
    m
}

fn spine_of(e: &Edge) -> ChFiDSFilSpine {
    let mut sp = ChFiDSFilSpine::with_tol(1.0e-4);
    sp.set_edges(e);
    sp.load().unwrap();
    sp
}

fn stripe_of(e: &Edge, nb_surf: Option<usize>) -> HStripe {
    let mut st = ChFiDSStripe::new();
    st.set_spine(HSpine::new(AnySpine::Fil(spine_of(e))));
    if let Some(n) = nb_surf {
        let l = st.change_set_of_surf_data();
        l.extend((0..n).map(|_| HSurfData::new(ChFiDSSurfData::new())));
    }
    HStripe::new(st)
}

/// The ends of a walk on a face: beside an edge, in a vertex, free.
fn ends(l: &mut L, f: &Face, ix: &Index) {
    let s = bt::surface_transformed(f).unwrap().unwrap();
    let mut n = 0;
    let mut x = Explorer::find(f, ShapeEnum::Edge);
    while x.more() && n < 3 {
        let e = topods::edge(x.current()).unwrap();
        x.next();
        if bt::degenerated(&e) {
            continue;
        }
        n += 1;
        let (pc, a, b, _) = bt::curve_on_surface(&e, f);
        let pc = pc.unwrap();
        for k in 0..6 {
            let w = match k {
                0 => a + (b - a) * 0.4,
                1 => a + (b - a) * 1e-6,
                2 => b - (b - a) * 1e-6,
                _ => a,
            };
            let q = pc.value(w).unwrap();
            let p = s.value(q.x(), q.y()).unwrap();
            let on_edge = Rc::new(DomainArc::from_edge(&e, f).unwrap());
            let arc = if k == 5 {
                let c = Geom2dAdaptorCurve::with_bounds(&pc, a, b).unwrap();
                Rc::new(DomainArc::from_curve(c.into()).unwrap())
            } else {
                on_edge.clone()
            };
            let mut end = Extremity::on_surface(p, q.x(), q.y(), 0.37, 2e-5);
            if k == 3 {
                end.set_vertex(HVertex::BRep(top_exp::first_vertex(&e, false), on_edge));
            }
            if k != 4 {
                let of = |t| Transition::new_type(false, t);
                end.add_arc(arc, w, of(TypeTrans::In), of(TypeTrans::Out));
            }
            if k != 2 {
                end.set_tangent(Vec3::new(1.0, -2.0, 3.0));
            }
            for (m, trans) in [TypeTrans::In, TypeTrans::Out, TypeTrans::Touch, TypeTrans::Undecided].into_iter().enumerate()
            {
                l.t(|o| {
                    let mut c = ChFiDSCommonPoint::new();
                    c.set_tolerance(1e-6);
                    b0::fil_common_point(&end, trans, m % 2 != k % 2, &mut c, if m == 3 { 1e-2 } else { 1e-4 })?;
                    o.p(c.point()).n(c.tolerance()).n(c.parameter());
                    o.b(c.is_vertex()).b(c.is_on_arc()).b(c.has_vector());
                    if c.is_vertex() {
                        o.i(ix.of(c.vertex()?));
                    }
                    if c.is_on_arc() {
                        o.i(ix.of(c.arc()?)).n(c.parameter_on_arc()?).i(c.transition_on_arc()? as i32);
                    }
                    if c.has_vector() {
                        o.v(c.vector()?);
                    }
                    Ok(())
                });
            }
        }
    }
}

fn body(t: &mut Tally, c: &Value) {
    let name = c["name"].as_str().unwrap();
    let s = read(&c["brep"]);
    let ix = Index::new(&s);
    let ef = map_of(&s, ShapeEnum::Edge, ShapeEnum::Face);
    let ve = map_of(&s, ShapeEnum::Vertex, ShapeEnum::Edge);
    let vf = map_of(&s, ShapeEnum::Vertex, ShapeEnum::Face);
    let mut eso = map_of(&s, ShapeEnum::Edge, ShapeEnum::Solid);
    let mut esh = map_of(&s, ShapeEnum::Edge, ShapeEnum::Shell);
    let (es, fs, vs) = (map(&s, ShapeEnum::Edge), map(&s, ShapeEnum::Face), map(&s, ShapeEnum::Vertex));

    let mut edges = L::new();
    for e in es.iter() {
        let e = topods::edge(e).unwrap();
        let mut l = L::new();
        let (mut f1, mut f2) = (Face::default(), Face::default());
        l.t(|o| {
            b0::conexfaces(&e, &mut f1, &mut f2, &ef)?;
            o.i(ix.of(&f1)).i(ix.of(&f2));
            Ok(())
        });
        l.t(|o| {
            let (mut a, mut c) = (Face::default(), Face::default());
            b0::edge_common_faces(ef.find_from_key(&e)?, &mut a, &mut c)?;
            o.i(ix.of(&a)).i(ix.of(&c));
            Ok(())
        });
        l.t(|o| {
            let (mut a, mut c) = (Face::default(), Face::default());
            b0::edge_common_faces(ef.find_from_key(&e)?, &mut a, &mut c)?;
            if bt::degenerated(&e) || a.is_same(&c) {
                return Ok(());
            }
            let (s1, s2) = (BRepAdaptorSurface::new(&a, true)?, BRepAdaptorSurface::new(&c, true)?);
            let (mut o1, mut o2) = (Orientation::Internal, Orientation::Internal);
            let k = ch_fi3d::concave_side(&s1, &s2, &e, &mut o1, &mut o2)?;
            o.i(k).i(o1 as i32).i(o2 as i32).i(ch_fi3d::define_connect_type(&e, &a, &c, 1.0e-3, true)? as i32);
            for order in [Cont::G1, Cont::G2] {
                o.b(ch_fi3d::is_tangent_faces(&e, &a, &c, order)?);
            }
            Ok(())
        });
        l.t(|o| {
            let mut f = Face::default();
            b0::cherche_face1(ef.find_from_key(&e)?, &f1, &mut f)?;
            o.i(ix.of(&f));
            Ok(())
        });
        if !f1.is_null() {
            l.t(|o| Ok({ o.b(b0::is_pseudo_seam(&e, &f1)?); }));
        }
        if bt::degenerated(&e) {
            edges.raw(l.list());
            continue;
        }
        if !f2.is_null() {
            for k in 0..4 {
                let (mut e, mut f1, mut f2) = (e.clone(), f1.clone(), f2.clone());
                match k {
                    1 => e.reverse(),
                    2 => f1.reverse(),
                    3 => std::mem::swap(&mut f1, &mut f2),
                    _ => {}
                }
                l.t(|o| {
                    let (s1, s2) = (BRepAdaptorSurface::new(&f1, true)?, BRepAdaptorSurface::new(&f2, true)?);
                    let (mut o1, mut o2) = (Orientation::Internal, Orientation::Internal);
                    let c = ch_fi3d::concave_side(&s1, &s2, &e, &mut o1, &mut o2)?;
                    o.i(c).i(o1 as i32).i(o2 as i32);
                    Ok(())
                });
                l.t(|o| {
                    o.i(ch_fi3d::define_connect_type(&e, &f1, &f2, 1.0e-3, true)? as i32)
                        .i(ch_fi3d::define_connect_type(&e, &f1, &f2, 0.6, false)? as i32);
                    Ok(())
                });
            }
            for order in [Cont::G1, Cont::G2, Cont::C2] {
                l.t(|o| Ok({ o.b(ch_fi3d::is_tangent_faces(&e, &f1, &f2, order)?); }));
            }
            l.t(|o| Ok({ o.i(b0::evalconti(&e, &f1, &f2)? as i32); }));
            l.t(|o| {
                let mut sp = spine_of(&e);
                sp.set_radius(1.0)?;
                let (s1, s2) = (BRepAdaptorSurface::new(&f1, true)?, BRepAdaptorSurface::new(&f2, true)?);
                let h = HSpine::new(AnySpine::Fil(sp.clone()));
                o.b(b0::kparticular(&h, 1, &s1, &s2)?).b(b0::kparticular(&h, 1, &s2, &s1)?);
                let half = XY::new(sp.last_parameter()? * 0.5, 2.0);
                sp.set_radius_at(&half, 1)?;
                o.b(b0::kparticular(&HSpine::new(AnySpine::Fil(sp)), 1, &s1, &s2)?);
                Ok(())
            });
        }
        if esh.find_from_key(&e).is_ok_and(|l| !l.is_empty()) {
            l.t(|o| {
                let d = DataStructure::new();
                d.add_shape(&s);
                let sp = stripe_of(&e, Some(0)).get().spine().unwrap().clone();
                o.i(b0::solid_index(&sp, &d, &mut eso, &mut esh)?);
                o.i(d.nb_shapes()).i(ix.of(&d.shape(d.nb_shapes(), true)));
                Ok(())
            });
        }
        let (v0, v1) = top_exp::vertices(&e, false);
        let other = vs.iter().find(|v| !v.is_same(&v0) && !v.is_same(&v1));
        let other = other.map_or(Vertex::default(), |v| topods::vertex(v).unwrap());
        for v in [v0, v1, other] {
            if v.is_null() {
                continue;
            }
            for nb in [None, Some(3)] {
                l.t(|o| {
                    let mut sens = 7;
                    let r = b0::index_of_surf_data(&v, &stripe_of(&e, nb), &mut sens)?;
                    o.i(r).i(sens);
                    Ok(())
                });
            }
            l.t(|o| {
                let mut sens = 7;
                let r = b0::edge_from_v1(&v, &stripe_of(&e, Some(0)), &mut sens)?;
                o.i(ix.of(&r)).i(sens);
                Ok(())
            });
        }
        edges.raw(l.list());
    }

    let mut faces = L::new();
    for f in fs.iter() {
        let f = topods::face(f).unwrap();
        let mut l = L::new();
        l.t(|o| {
            let (mut c, mut e) = (true, Edge::default());
            b0::couture(&f, &mut c, &mut e)?;
            o.b(c).i(ix.of(&e));
            Ok(())
        });
        ends(&mut l, &f, &ix);
        let (fv, fe) = (map(&f, ShapeEnum::Vertex), map(&f, ShapeEnum::Edge));
        for v in fv.iter() {
            let v = topods::vertex(v).unwrap();
            l.t(|o| {
                let (mut c, mut e) = (true, Edge::default());
                b0::couture_on_vertex(&f, &v, &mut c, &mut e)?;
                o.b(c).i(ix.of(&e));
                Ok(())
            });
            for j in 1..=fe.extent() {
                let e1 = topods::edge(fe.find_key(j)).unwrap();
                l.t(|o| {
                    let (mut e, mut w) = (Edge::default(), Vertex::default());
                    b0::cherche_element(&v, &e1, &f, &mut e, &mut w)?;
                    o.i(ix.of(&e)).i(ix.of(&w));
                    Ok(())
                });
                l.t(|o| {
                    let a = [e1.as_shape().clone(), fe.find_key(j % fe.extent() + 1).clone()];
                    let (mut e, mut w) = (Edge::default(), Vertex::default());
                    b0::cherche_edge(&v, &a, &f, &mut e, &mut w)?;
                    o.i(ix.of(&e)).i(ix.of(&w));
                    Ok(())
                });
            }
        }
        faces.raw(l.list());
    }

    let mut verts = L::new();
    for v in vs.iter() {
        let v = topods::vertex(v).unwrap();
        let mut l = L::new();
        l.t(|o| Ok({ o.i(b0::nbface(vf.find_from_key(&v)?)?); }));
        l.t(|o| Ok({ o.i(b0::nb_not_degenerated_edges(&v, &ve)?).i(b0::number_of_edges(&v, &ve)?); }));
        l.t(|o| Ok({ o.i(b0::nb_sharp_edges(&v, &ve, &ef)?).i(b0::number_of_sharp_edges(&v, &ve, &ef)?); }));
        l.t(|o| {
            let (mut f, mut a, mut c) = (true, Edge::default(), Edge::default());
            b0::cherche_bords_libres(&ve, &v, &mut f, &mut a, &mut c)?;
            o.b(f).i(ix.of(&a)).i(ix.of(&c));
            Ok(())
        });
        let mut at: Vec<Edge> = Vec::new();
        for e in ve.find_from_key(&v).unwrap() {
            let e = topods::edge(e).unwrap();
            if !bt::degenerated(&e) && !at.iter().any(|x| x.is_same(&e)) {
                at.push(e);
            }
        }
        for x in &at {
            for y in &at {
                l.t(|o| Ok({ o.n(b0::angle_edge(&v, x, y)?); }));
                l.t(|o| {
                    let (mut w, mut f) = (Vertex::default(), true);
                    b0::cherche_vertex(x, y, &mut w, &mut f)?;
                    o.b(f).i(ix.of(&w));
                    Ok(())
                });
            }
        }
        if at.len() >= 3 {
            l.t(|o| Ok({ o.i(b0::edge_state(&at, &ef)? as i32); }));
        }
        verts.raw(l.list());
    }
    for (what, port) in [("edges", edges), ("faces", faces), ("verts", verts)] {
        let (port, occt) = (port.list(), &c[what]);
        for (i, (p, o)) in port.as_array().unwrap().iter().zip(occt.as_array().unwrap()).enumerate() {
            t.check_each(&format!("{name} {what} {}", i + 1), p, o);
        }
        assert_eq!(port.as_array().unwrap().len(), occt.as_array().unwrap().len());
    }
}

fn sides(t: &mut Tally, c: &Value) {
    let os = [Orientation::Forward, Orientation::Reversed];
    let mut l = L::new();
    for a in os {
        for c in os {
            for d in os {
                for e in os {
                    for ch in [-8, -7, -4, -1, 1, 2, 3, 4, 5, 6, 7, 8] {
                        let (mut o1, mut o2) = (a, c);
                        let r = ch_fi3d::next_side(&mut o1, &mut o2, d, e, ch).unwrap();
                        l.i(r).i(o1 as i32).i(o2 as i32);
                    }
                    let mut o = a;
                    ch_fi3d::next_side_of_face(&mut o, c, d).unwrap();
                    l.i(o as i32);
                    for g in os {
                        l.b(ch_fi3d::same_side(a, c, d, e, g).unwrap());
                    }
                }
            }
        }
    }
    t.check_each("sides", &l.list(), &c["r"]);
}

fn run(golden: &str) {
    let mut t = Tally::default();
    for c in occt_testkit::golden(golden) {
        if c["name"] == "sides" {
            sides(&mut t, &c);
        } else {
            body(&mut t, &c);
        }
    }
    t.finish(golden);
}

#[test]
fn few_bodies() {
    run("chfi3d_topo_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_bodies() {
    run("chfi3d_topo");
}
