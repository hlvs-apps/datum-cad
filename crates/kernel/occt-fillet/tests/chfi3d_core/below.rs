// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! What `ChFi3d_Builder_0.cxx` needs from below, on random curves (`oracle/chfi3d_below.cpp`): `Extrema_LocateExtCC`,
//! `LocalAnalysis_CurveContinuity`, `GeomLProp_CLProps`, `GeomLib::AdjustExtremity`.

use std::sync::Arc;

use occt_approx2::geomlib::adjust_extremity;
use occt_brepbuilder2::local_analysis_curve::{CurveContinuity, CurveLimits};
use occt_extrema2::locate_ext_cc::LocateExtCC;
use occt_geom::lprop::CLProps;
use occt_geom::{
    BSplineCurve, BezierCurve, Circle, Curve, Ellipse, GeomAdaptorCurve, GeomCurve, HCurve, Line, Shape as Cont, TrimmedCurve,
};
use occt_gp::{Ax2, Dir, Pnt, Vec3, XYZ};

use crate::common::{Rng, Tally, L};

fn curves(n: usize) -> Vec<HCurve> {
    let mut r = Rng(31);
    let mut l: Vec<HCurve> = Vec::new();
    for i in 0..n {
        let o = Pnt::from_xyz(r.three(3.0));
        let z = Dir::from_xyz(r.three(1.0)).unwrap();
        let x = Dir::from_xyz(r.three(1.0)).unwrap();
        let ax = Ax2::new(o, z, x).unwrap();
        let a = r.uniform(1.0, 4.0);
        let b = a * r.uniform(0.2, 1.0);
        l.push(Arc::new(match i % 6 {
            0 => Line::from_pnt_dir(o, z).into(),
            1 => Circle::new(ax, a).unwrap().into(),
            2 => Ellipse::new(ax, a, b).unwrap().into(),
            _ => {
                let np = 4 + i % 3;
                let mut p: Vec<Pnt> = (1..=np)
                    .map(|k| Pnt::from_xyz(o.xyz().added(r.three(1.0)).added(XYZ::new(k as f64, 0.0, 0.0))))
                    .collect();
                if i % 12 == 4 {
                    p[1] = p[0];
                }
                if i % 12 == 5 {
                    p[2] = p[0];
                    p[1] = p[0];
                }
                if i % 6 == 3 {
                    let m = np as i32 - 1;
                    BSplineCurve::new(p, vec![0.0, 0.4, 1.0], vec![m, 1, m], m - 1, false).unwrap().into()
                } else {
                    BezierCurve::new(p).unwrap().into()
                }
            }
        }));
    }
    l
}

fn run(golden: &str, n: usize) {
    let cs = curves(n);
    let mut r = Rng(77);
    let (mut ext, mut cont, mut props, mut adj) = (L::new(), L::new(), L::new(), L::new());
    for (i, c) in cs.iter().enumerate() {
        let e = &cs[(i * 7 + 3) % cs.len()];
        let ends = |c: &HCurve| (c.first_parameter().max(-3.0), c.last_parameter().min(3.0));
        let ((cf, cl), (ef, el)) = (ends(c), ends(e));
        for k in 0..6 {
            let u = cf + (cl - cf) * if k == 0 { 0.0 } else { r.uniform(0.0, 1.0) };
            let v = ef + (el - ef) * if k == 0 { 0.0 } else { r.uniform(0.0, 1.0) };
            ext.t(|o| {
                let a = GeomAdaptorCurve::with_bounds(c, cf, cl)?;
                let b = GeomAdaptorCurve::with_bounds(e, ef, el)?;
                let x = LocateExtCC::new(&a, &b, u, v)?;
                o.b(x.is_done());
                if x.is_done() {
                    let (p, q) = x.point()?;
                    o.n(x.square_distance()?).n(p.parameter()).n(q.parameter()).p(&p.value()).p(&q.value());
                }
                Ok(())
            });
            let (g, w) = if k % 2 != 0 { (c, u) } else { (e, v) };
            for s in [Cont::C0, Cont::C1, Cont::C2, Cont::G1, Cont::G2, Cont::C3] {
                cont.t(|o| {
                    let limits = CurveLimits {
                        eps_c0: if k > 3 { 100.0 } else { 0.001 },
                        eps_c1: 0.5,
                        eps_c2: 0.5,
                        eps_g1: 0.5,
                        eps_g2: 0.5,
                        ..CurveLimits::new(1e-6)
                    };
                    let x = CurveContinuity::new(c, u, g, w, s, limits)?;
                    o.b(x.is_done()).i(x.status_error().map_or(0, |e| e as i32));
                    if !x.is_done() {
                        return Ok(());
                    }
                    o.b(x.is_c0()?).b(x.is_c1()?).b(x.is_c2()?).b(x.is_g1()?).b(x.is_g2()?);
                    o.n(x.c0_value()?).n(x.c1_angle()?).n(x.c2_angle()?).n(x.g1_angle()?).n(x.g2_angle()?);
                    o.n(x.c1_ratio()?).n(x.c2_ratio()?).n(x.g2_curvature_variation()?);
                    Ok(())
                });
            }
            for n in 0..=3 {
                let mut p = CLProps::at(c, u, n, 1e-9).unwrap();
                props.t(|o| {
                    o.p(p.value()).b(p.is_tangent_defined()?).v(&p.d1()?).v(&p.d2()?).v(&p.d3()?);
                    Ok(())
                });
                props.t(|o| Ok({ o.v(&Vec3::from_dir(&p.tangent()?)); }));
                props.t(|o| Ok({ o.n(p.curvature()?); }));
                props.t(|o| Ok({ o.v(&Vec3::from_dir(&p.normal()?)); }));
                props.t(|o| Ok({ o.p(&p.centre_of_curvature()?); }));
            }
        }
        adj.t(|o| {
            let bounded = matches!(&**c, Curve::BSpline(_) | Curve::Bezier(_));
            let mut t = c.clone();
            if !bounded || i % 2 != 0 {
                let whole = c.clone();
                t = Arc::new(TrimmedCurve::with_defaults(whole, cf + (cl - cf) * 0.1, cf + (cl - cf) * 0.8)?.into());
            }
            let (a, b) = (t.d1(t.first_parameter())?, t.d1(t.last_parameter())?);
            let pa = a.p.translated(&Vec3(r.three(0.1)));
            let pb = b.p.translated(&Vec3(r.three(0.1)));
            let va = a.d1.added(&Vec3(r.three(0.2)));
            let vb = b.d1.added(&Vec3(r.three(0.2)));
            adjust_extremity(&mut t, &pa, &pb, &va, &vb)?;
            o.curve(Some(&t));
            Ok(())
        });
    }
    let c = &occt_testkit::golden(golden)[0];
    let mut t = Tally::default();
    for (what, l) in [("ext", ext), ("cont", cont), ("props", props), ("adjust", adj)] {
        t.check_each(what, &l.list(), &c[what]);
    }
    t.finish(golden);
}

#[test]
fn few_curves() {
    run("chfi3d_below_small", 18);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_curves() {
    run("chfi3d_below", 120);
}
