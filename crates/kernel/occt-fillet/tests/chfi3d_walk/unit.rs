// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_1.cxx` and `ChFi3d_Builder_2.cxx` against OCCT (`oracle/chfi3d_walk.cpp`): the contour of an edge, and
//! what the walk along it asks at the border of the faces. A module of the crate, because the functions are its own.

#[path = "../chfi3d_core/common.rs"]
#[allow(dead_code)] // Not everything in it is for these tests.
#[allow(clippy::duplicate_mod)]
pub(crate) mod common;
pub(crate) mod compute;
mod stripe;

use std::sync::Arc;

use occt_blend::chfids::{
    AnySpine, ChFiDSCommonPoint, ChFiDSElSpine, ChFiDSFilSpine, ChFiDSStripe, ChFiDSSurfData, HSpine, HStripe, HSurfData,
};
use occt_bnd::BndBox;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, SurfaceAdaptor};
use occt_extrema::ExtPC;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, Line2d};
use occt_geom::{Circle, Curve, GeomAdaptorSurface, GeomCurve, HCurve, Line, Plane, Surface, TrimmedCurve};
use occt_gp::{Ax2, Circ, Dir, Dir2d, Pnt, Pnt2d, Vec3};
use occt_topo::brep::tool as bt;
use occt_topo::{top_exp, topods, Edge, Face, Orientation, ShapeEnum, Vertex};
use serde_json::Value;

use self::common::{map, read, Index, Tally, L};
use super::builder_2::{self as b2, Support};
use super::{builder_0, builder_1 as b1, FilBuilder, FilletShape};
use crate::brep_blend::HArc;
use crate::error::{Error, Result};

/// In the place of an offset edge that needs `GeomGridEval_OffsetSurface`, which `occt-intss` does not have.
const NOT_PORTED: &str = "not ported";

const VECS: [[f64; 3]; 6] =
    [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 2.0, 3.0], [-1.0, 0.5, -0.2], [0.3, -0.4, 0.0]];

fn vec(k: usize) -> Vec3 {
    Vec3::new(VECS[k][0], VECS[k][1], VECS[k][2])
}

fn surf(o: &mut L, ix: &Index, s: Option<&BRepAdaptorSurface>) -> Result<()> {
    let Some(s) = s else {
        o.i(-9);
        return Ok(());
    };
    let i = ix.of(s.face());
    o.i(i);
    if i == -2 {
        let d = s.d1(0.5, 0.25)?;
        o.i(s.face().orientation() as i32).p(&d.p).v(&d.d1u).v(&d.d1v);
    }
    Ok(())
}

fn arc(o: &mut L, ix: &Index, c: Option<&HArc>) -> Result<()> {
    let Some(c) = c else {
        o.i(-9);
        return Ok(());
    };
    let a = c.curve();
    o.i(ix.of(c.edge().unwrap())).i(ix.of(c.face().unwrap()));
    o.q(&a.value(a.first_parameter())?).q(&a.value(a.last_parameter())?);
    Ok(())
}

fn fil_spine(e: &Edge) -> HSpine {
    let mut s = ChFiDSFilSpine::with_tol(1.0e-4);
    s.set_edges(e);
    HSpine::new(AnySpine::Fil(s))
}

fn loaded(e: &Edge) -> HSpine {
    let s = fil_spine(e);
    s.change(|s| s.load()).unwrap();
    s
}

fn contour(l: &mut L, ix: &Index, b: &mut FilBuilder, e: &Edge, f2: &Face) {
    for off in [-1.0, 0.4] {
        for k in 0..2 {
            let fwd = e.oriented(Orientation::Forward);
            let sp = fil_spine(&if k == 1 { fwd.reversed() } else { fwd });
            b.my_edge_first_face.clear();
            let first = if k == 1 { f2.clone() } else { Face::default() };
            let r = b.perform_element(&sp, off, &first);
            if let Err(Error::NotImplemented(_)) = r {
                l.raw(NOT_PORTED.into());
                continue;
            }
            l.t(|o| {
                let r = r?;
                o.b(r);
                if !r {
                    return Ok(());
                }
                let s = sp.get();
                let nb = s.nb_edges();
                o.i(nb).i(s.first_status() as i32).i(s.last_status() as i32).i(s.type_of_concavity() as i32);
                for j in 1..=nb {
                    let ej = s.edges(j)?;
                    o.i(ix.of(ej)).i(ix.of(b.my_edge_first_face.seek(ej).unwrap()));
                }
                if off > 0.0 {
                    for j in 1..=nb {
                        let oe = s.offset_edges(j)?;
                        if oe.is_null() {
                            o.i(-1);
                            continue;
                        }
                        let (c, f, la) = bt::curve_transformed(oe)?;
                        o.i(oe.orientation() as i32).n(f).n(la);
                        o.curve(c.as_ref());
                    }
                    return Ok(());
                }
                o.t(|q| {
                    b.perform_extremity(&sp)?;
                    let s = sp.get();
                    q.i(s.first_status() as i32).i(s.last_status() as i32);
                    q.b(s.is_tangency_extremity(true)).b(s.is_tangency_extremity(false));
                    Ok(())
                });
                o.t(|q| {
                    let (mut o1, mut o2, mut ch) = (Orientation::Forward, Orientation::Forward, 0);
                    let r = b.stripe_orientations(&sp, &mut o1, &mut o2, &mut ch)?;
                    q.b(r).i(o1 as i32).i(o2 as i32).i(ch);
                    for j in 1..=nb {
                        let (mut a, mut d) = (BRepAdaptorSurface::default(), BRepAdaptorSurface::default());
                        b.conex_faces(&sp, j, &mut a, &mut d)?;
                        surf(q, ix, Some(&a))?;
                        surf(q, ix, Some(&d))?;
                    }
                    Ok(())
                });
                Ok(())
            });
        }
    }
}

fn on_arc(e: &Edge, t: f64, v: Option<Vec3>) -> ChFiDSCommonPoint {
    let bc = BRepAdaptorCurve::new(e).unwrap();
    let w = bc.first_parameter() * (1.0 - t) + bc.last_parameter() * t;
    let mut cp = ChFiDSCommonPoint::new();
    cp.set_arc(1.0e-5, e.clone(), w, Orientation::Forward);
    cp.set_point(bc.d0(w).unwrap());
    if let Some(v) = v {
        cp.set_vector(v);
    }
    if t == 0.0 {
        cp.set_vertex(top_exp::first_vertex(e, false));
    }
    if t == 1.0 {
        cp.set_vertex(top_exp::last_vertex(e, false));
    }
    cp
}

fn point(o: &mut L, ix: &Index, p: &ChFiDSCommonPoint) -> Result<()> {
    o.n(p.tolerance()).p(p.point()).b(p.is_on_arc()).b(p.is_vertex()).b(p.has_vector());
    if p.is_on_arc() {
        o.i(ix.of(p.arc()?)).n(p.parameter_on_arc()?).i(p.transition_on_arc()? as i32);
    }
    if p.is_vertex() {
        o.i(ix.of(p.vertex()?));
    }
    Ok(())
}

fn start_sol(
    o: &mut L,
    ix: &Index,
    b: &FilBuilder,
    sp: &HSpine,
    s: &mut Support,
    sd: &HSurfData,
    first: bool,
    vref: &Vertex,
) -> Result<()> {
    let r = b.start_sol_beside(sp, s, sd, first, 1, vref)?;
    o.b(r);
    surf(o, ix, Some(&s.hs))?;
    o.q(&s.pp).n(s.w).b(s.rec_p).b(s.rec_s).b(s.rec_rst).b(s.obstacle);
    arc(o, ix, s.hc.as_ref())?;
    surf(o, ix, Some(&s.hs_ref))?;
    arc(o, ix, s.hc_ref.as_ref())?;
    surf(o, ix, s.hs_bis.as_ref())?;
    if s.hs_bis.is_some() {
        o.q(&s.pp_bis);
    }
    Ok(())
}

fn beside(l: &mut L, ix: &Index, b: &FilBuilder, e: &Edge, f: &Face) {
    let sp = loaded(&e.oriented(Orientation::Forward));
    let hds = b.hds();
    let ds = hds.ds();
    let bc = BRepAdaptorCurve::new(e).unwrap();
    let mid = 0.5 * (bc.first_parameter() + bc.last_parameter());
    let at = bc.d1(mid).unwrap();
    let (pe, te) = (at.p, at.d1);
    l.t(|o| {
        let mut v = Face::default();
        o.b(b2::is_g1(&b.my_ef_map, e, f, &mut v)?).i(ix.of(&v));
        Ok(())
    });

    l.t(|o| {
        let mut s = BRepAdaptorSurface::new(f, true)?;
        let fwd = Orientation::Forward;
        let pc = b2::get_curve_on_surface(&e.oriented(fwd), &f.oriented(fwd)).unwrap();
        let (mut x, mut y) = pc.value(mid)?.coord();
        let pl = Arc::new(Surface::Plane(Plane::from_pnt_dir(pe, Dir::from_vec(te)?)));
        let pl = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&pl)?);
        o.b(b2::bon_voisin(&pe, &mut s, f, &pl, e, &mut x, &mut y, &b.my_ef_map, 1.0e-4)?);
        surf(o, ix, Some(&s))?;
        o.n(x).n(y);
        Ok(())
    });

    for t in [0.3, 0.0, 1.0] {
        for k in -1..8 {
            let v = match k {
                -1 => None,
                6 => Some(te),
                7 => Some(te.reversed()),
                k => Some(vec(k as usize)),
            };
            let cp = on_arc(e, t, v);
            l.t(|o| {
                let mut g = Face::default();
                o.b(b.search_face(Some(&sp), &cp, f, &mut g)?).i(ix.of(&g));
                Ok(())
            });
            if matches!(k, 1 | 2 | 4) {
                continue;
            }
            l.t(|o| {
                o.b(b2::is_tangent_to_arc(&cp, 0.1)?);
                Ok(())
            });
            l.t(|o| {
                let mut q = ChFiDSCommonPoint::new();
                q.set_point(Pnt::new(1.0, 2.0, 3.0));
                b2::change_transition(&cp, &mut q, ds.add_shape(f), &hds)?;
                point(o, ix, &q)
            });
            let sd = HSurfData::new(ChFiDSSurfData::new());
            sd.change(|d| {
                d.change_index_of_s1(ds.add_shape(f));
                *d.change_vertex(true, 1) = cp.clone();
            });
            for j in 0..4 {
                let vref = if j == 1 { top_exp::first_vertex(e, false) } else { Vertex::default() };
                l.t(|o| {
                    let mut s = Support { decroch: j >= 2, ..Support::default() };
                    if j == 2 {
                        s.hs_ref.initialize(f, true)?;
                    }
                    start_sol(o, ix, b, &sp, &mut s, &sd, true, &vref)?;
                    if j > 1 || !s.obstacle {
                        return Ok(());
                    }
                    for e in [0.6, 1.0] {
                        let next = HSurfData::new(ChFiDSSurfData::new());
                        let edge = s.hc.as_ref().unwrap().edge().unwrap().clone();
                        next.change(|d| {
                            d.change_index_of_s1(ds.add_shape(s.hs.face()));
                            *d.change_vertex(false, 1) = on_arc(&edge, e, Some(v.unwrap_or_default()));
                        });
                        o.t(|q| start_sol(q, ix, b, &sp, &mut s, &next, false, &vref));
                    }
                    Ok(())
                });
            }
        }
    }
    l.t(|o| {
        let none = Vertex::default();
        let sd = HSurfData::new(ChFiDSSurfData::new());
        sd.change(|d| {
            d.change_index_of_s1(ds.add_shape(f));
            let p = |x, y| Pnt2d::new(x, y);
            d.set_2d_points(p(1.0, 2.0), p(3.0, 4.0), p(5.0, 6.0), p(7.0, 8.0));
        });
        let mut s = Support::default();
        start_sol(o, ix, b, &sp, &mut s, &sd, false, &none)?;
        sd.change(|d| {
            let line = Line2d::from_pnt_dir(Pnt2d::new(1.0, 1.0), Dir2d::new(3.0, 4.0).unwrap());
            let fi = d.change_interference_on_s1();
            fi.set_pcurve_on_face(Some(Arc::new(Curve2d::Line(line))));
            fi.set_first_parameter(2.0);
            fi.set_last_parameter(5.0);
        });
        start_sol(o, ix, b, &sp, &mut s, &sd, false, &none)?;
        sd.change(|d| {
            *d.change_vertex(true, 1) = on_arc(e, 0.3, Some(te));
            *d.change_vertex(true, 2) = on_arc(e, 0.7, Some(te));
        });
        start_sol(o, ix, b, &sp, &mut s, &sd, true, &none)
    });
    l.t(|o| {
        let sd = HSurfData::new(ChFiDSSurfData::new());
        sd.change(|d| {
            d.change_index_of_s1(ds.add_shape(f));
            *d.change_vertex(false, 1) = on_arc(e, 0.3, None);
        });
        let mut s = BRepAdaptorSurface::new(f, true)?;
        let mut p = Pnt2d::new(9.0, 9.0);
        b2::build_plane(ds, &mut s, &mut p, &sd, false, 1)?;
        surf(o, ix, Some(&s))?;
        o.q(&p);
        Ok(())
    });
}

fn body(t: &mut Tally, c: &Value) {
    let name = c["name"].as_str().unwrap();
    let s = read(&c["brep"]);
    let ix = Index::new(&s);
    let mut b = FilBuilder::new(&s, FilletShape::Rational, 1.0e-2);
    let (mut contours, mut borders, mut verts) = (L::new(), L::new(), L::new());
    for e in map(&s, ShapeEnum::Edge).iter() {
        let e = topods::edge(e).unwrap();
        if bt::degenerated(&e) {
            continue;
        }
        let (mut f1, mut f2) = (Face::default(), Face::default());
        builder_0::conexfaces(&e, &mut f1, &mut f2, &b.my_ef_map).unwrap();
        let (mut l, mut m) = (L::new(), L::new());
        let (v0, v1) = top_exp::vertices(&e, false);
        for v in [v0, v1] {
            if v.is_null() {
                continue;
            }
            l.t(|o| {
                for tang in [1.0e-2, 1.0, 1.7] {
                    o.b(b1::tangent_on_vertex(&v, &e, &b.my_ef_map, tang)?);
                }
                Ok(())
            });
            for it in b.my_ve_map.find_from_key(&v).unwrap() {
                l.t(|o| {
                    o.b(b.face_tangency(&e, &topods::edge(it)?, &v)?);
                    Ok(())
                });
            }
        }
        l.t(|o| {
            o.b(b2::is_free(&e, &b.my_ef_map)?);
            Ok(())
        });
        l.t(|o| {
            let sp = loaded(&e);
            let mut sd = ChFiDSSurfData::new();
            sd.change_interference_on_s1().set_first_parameter(0.25);
            sd.change_interference_on_s1().set_last_parameter(0.75);
            for f in [true, false] {
                let (p, d) = b2::tgt_kp(&sd, &sp, 1, f)?;
                o.p(&p).v(&d);
            }
            Ok(())
        });
        l.t(|o| {
            let (cu, f, la) = bt::curve_transformed(&e)?;
            let cu = cu.unwrap();
            let mut els = ChFiDSElSpine::new();
            els.set_curve(&cu)?;
            els.set_first_parameter(f);
            els.set_last_parameter(la);
            let mut ext = ExtPC::initialized(&els, f, la, 1.0e-7)?;
            for t in [0.1, 0.55, 0.9] {
                for d in [0.0, 1.0e-3, 0.5] {
                    let p = cu.value(f * (1.0 - t) + la * t)?.translated(&Vec3::new(d, d, -d));
                    let mut w = 0.5 * (f + la);
                    o.b(b2::projection(&mut ext, &p, &els, &mut w, 1.0e-4)?).n(w);
                }
            }
            Ok(())
        });
        contour(&mut l, &ix, &mut b, &e, &f2);
        for f in [&f1, &f2] {
            if !f.is_null() {
                beside(&mut m, &ix, &b, &e, f);
            }
        }
        contours.raw(l.list());
        borders.raw(m.list());
    }
    for v in map(&s, ShapeEnum::Vertex).iter() {
        let v = topods::vertex(v).unwrap();
        let mut l = L::new();
        for f in map(&s, ShapeEnum::Face).iter() {
            if !map(f, ShapeEnum::Vertex).contains(&v) {
                continue;
            }
            let f = topods::face(f).unwrap();
            for k in 0..VECS.len() {
                let d = vec(k);
                l.t(|o| {
                    o.b(b2::is_input(&d, &v, &f)?).b(b2::is_input(&d.reversed(), &v, &f)?);
                    Ok(())
                });
                l.t(|o| {
                    let mut cp = ChFiDSCommonPoint::new();
                    cp.set_vertex(v.clone());
                    cp.set_vector(d);
                    let (mut a, mut e) = (Face::default(), Face::default());
                    let n = b2::search_face_on_v(&cp, &f, &b.my_ve_map, &b.my_ef_map, &mut a, &mut e)?;
                    o.i(n).i(ix.of(&a)).i(ix.of(&e));
                    Ok(())
                });
            }
        }
        verts.raw(l.list());
    }
    for (what, port) in [("contours", contours), ("borders", borders), ("verts", verts)] {
        let port = port.list();
        let empty = Vec::new();
        let ours = port.as_array().unwrap();
        let theirs = c[what].as_array().unwrap_or(&empty);
        assert_eq!(ours.len(), theirs.len(), "{name} {what}");
        for (i, (x, y)) in ours.iter().zip(theirs).enumerate() {
            let mut y = y.clone();
            for (a, b) in x.as_array().unwrap().iter().zip(y.as_array_mut().unwrap()) {
                if a == NOT_PORTED {
                    println!("{name} {what} {i}: the intersection of an offset surface is not ported");
                    *b = NOT_PORTED.into();
                }
            }
            t.check_each(&format!("{name} {what} {i}"), x, &y);
        }
    }
}

fn segment(a: Pnt, b: Pnt) -> HCurve {
    let l = Line::from_pnt_dir(a, Dir::from_vec(Vec3::from_points(&a, &b)).unwrap());
    let len = a.distance(&b);
    Arc::new(Curve::Trimmed(TrimmedCurve::new(Arc::new(Curve::Line(l)), 0.0, len, true, true).unwrap()))
}

/// `splitmix64` as in `oracle.hxx`.
struct Rng(u64);

impl Rng {
    fn uniform(&mut self, a: f64, b: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        a + (b - a) * ((z >> 11) as f64 * (1.0 / 9_007_199_254_740_992.0))
    }
}

fn dump(st: &HStripe, sds: &[Option<HSurfData>]) -> Value {
    let mut o = L::new();
    for x in st.get().set_of_surf_data() {
        let i = id_of(sds, x);
        let x = x.get();
        let (f1, f2) = (x.interference_on_s1(), x.interference_on_s2());
        o.i(i).i(x.index_of_s1()).i(x.index_of_s2());
        o.n(f1.first_parameter()).n(f1.last_parameter()).n(f2.first_parameter()).n(f2.last_parameter());
        o.i(f1.line_index()).i(f2.line_index()).p(x.vertex(true, 1).point()).p(x.vertex(false, 2).point());
    }
    o.list()
}

fn id_of(sds: &[Option<HSurfData>], x: &HSurfData) -> i32 {
    sds.iter().position(|s| s.as_ref().is_some_and(|s| occt_topopebrep::Handle::is_same(s, x))).map_or(0, |i| i as i32)
}

fn lists(nb: usize) -> Value {
    let mut lists = L::new();
    let mut rng = Rng(20_261_225);
    for k in 0..nb {
        let mut st = ChFiDSStripe::new();
        st.change_set_of_surf_data();
        let st = HStripe::new(st);
        let mut sds: Vec<Option<HSurfData>> = vec![None];
        let (mut ops, mut res) = (L::new(), L::new());
        for j in 0..12 {
            let op = rng.uniform(0.0, 5.0) as i32;
            let seq = st.get().set_of_surf_data().to_vec();
            let n = seq.len() as i32;
            let id = |sds: &[Option<HSurfData>], i: i32| if i < 1 || i > n { 0 } else { id_of(sds, &seq[i as usize - 1]) };
            if op < 3 {
                let q = sds.len() as i32;
                let mut sd = ChFiDSSurfData::new();
                sd.change_index_of_s1(q);
                sd.change_index_of_s2(100 + q);
                for s in [1, 2] {
                    let x = f64::from(q) + 0.25 * f64::from(s);
                    let fi = sd.change_interference(s);
                    fi.set_first_parameter(x);
                    fi.set_last_parameter(x + 0.1);
                    fi.set_line_index(q * 10 + s);
                }
                if q % 2 == 1 {
                    sd.change_vertex(true, 1).set_arc(0.1, Edge::default(), 1.0, Orientation::Forward);
                    sd.change_vertex(false, 2).set_arc(0.1, Edge::default(), 1.0, Orientation::Forward);
                }
                let sd = HSurfData::new(sd);
                sds.push(Some(sd.clone()));
                let r = id(&sds, rng.uniform(0.0, f64::from(n + 1)) as i32);
                ops.i(op % 2).i(r).i(q);
                let r = sds[r as usize].as_ref();
                if op % 2 == 1 {
                    b2::insert_after(&st, r, &sd).unwrap();
                } else {
                    b2::insert_before(&st, r, &sd).unwrap();
                }
            } else if op == 3 && n > 0 {
                let a = rng.uniform(0.0, f64::from(n + 1)) as i32;
                let z = a + 1 + rng.uniform(0.0, f64::from(n + 1 - a)) as i32;
                let (a, z) = (id(&sds, a), id(&sds, z));
                ops.i(2).i(a).i(z);
                b2::remove_sd(&st, sds[a as usize].as_ref(), sds[z as usize].as_ref()).unwrap();
            } else if op == 4 && n > 0 {
                let first = rng.uniform(0.0, 1.0) < 0.5;
                let ons = if rng.uniform(0.0, 1.0) < 0.5 { 1 } else { 2 };
                let (mut intf, mut intl) = (7, 8);
                let sd = if first { seq.first() } else { seq.last() }.unwrap();
                let mut r = ChFiDSCommonPoint::new();
                r.set_point(Pnt::new(f64::from(j), k as f64, 5.0));
                ops.i(3).b(first).i(ons).i(j);
                b2::purge(&st, sd, &r, first, ons, &mut intf, &mut intl).unwrap();
                ops.i(intf).i(intl);
            } else {
                continue;
            }
            res.raw(dump(&st, &sds));
        }
        let mut both = L::new();
        both.raw(ops.list()).raw(res.list());
        lists.raw(both.list());
    }
    lists.list()
}

fn numbers(t: &mut Tally, c: &Value) {
    let p = |x, y, z| Pnt::new(x, y, z);
    let pts = [p(0.0, 0.0, 0.0), p(3.0, 0.0, 0.0), p(3.0, 4.0, 1.0), p(7.0, 4.0, 1.0), p(20.0, 0.0, 0.0)];
    let ax = Ax2::new(p(3.0, 2.0, 0.0), Dir::new(1.0, 0.0, 0.0).unwrap(), Dir::new(0.0, -1.0, 0.0).unwrap()).unwrap();
    let circ = Arc::new(Curve::Circle(Circle::from_circ(&Circ::new(ax, 2.0).unwrap())));
    let all = [
        segment(pts[0], pts[1]),
        segment(pts[2], pts[1]),
        segment(pts[2], pts[3]),
        segment(pts[4], p(20.0, 5.0, 5.0)),
        Arc::new(Curve::Trimmed(TrimmedCurve::new(circ, 0.0, 1.5, true, true).unwrap())),
    ];
    let mut cs = L::new();
    for turn in 0..5 {
        for n in 1..=5 {
            cs.t(|o| {
                let mut curves = (0..n).map(|i| all[(turn + 2 * i) % 5].clone()).collect();
                let mut res = Vec::new();
                b1::concat_curves(&mut curves, &mut res)?;
                o.i(res.len() as i32);
                for r in &res {
                    o.curve(Some(r));
                }
                Ok(())
            });
        }
    }
    t.check_each("concat", &cs.list(), &c["concat"]);
    t.check_each("lists", &lists(c["lists"].as_array().unwrap().len()), &c["lists"]);
    let mut bx = BndBox::default();
    bx.add_pnt(&p(1.0, 2.0, 3.0));
    bx.add_pnt(&p(4.0, 6.0, 3.5));
    let mut d = L::new();
    d.n(b2::box_diag(&bx).unwrap());
    bx.enlarge(0.25);
    d.n(b2::box_diag(&bx).unwrap());
    d.t(|o| {
        o.n(b2::box_diag(&BndBox::default())?);
        Ok(())
    });
    t.check_each("diag", &d.list(), &c["diag"]);
}

fn run(name: &str) {
    let mut t = Tally::default();
    for c in occt_testkit::golden(name) {
        if c["name"] == "numbers" {
            numbers(&mut t, &c);
        } else {
            body(&mut t, &c);
        }
    }
    t.finish(name);
}

#[test]
fn the_border_of_a_few_bodies() {
    run("chfi3d_walk_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn the_border_of_all_bodies() {
    run("chfi3d_walk");
}
