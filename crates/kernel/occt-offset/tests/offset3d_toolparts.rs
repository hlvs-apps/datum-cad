// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The smaller functions of `BRepOffset_Tool` against OCCT (`oracle/offset3d_toolparts.cpp`).

mod offset3d;
mod offset3d_calls;

use std::sync::Arc;

use occt_brepalgo::{AsDes, Image};
use occt_geom::{Curve, GeomCurve, HCurve, TrimmedCurve};
use occt_gp::Vec3;
use occt_offset::{tool, Result};
use occt_topo::brep::tool as bt;
use occt_topo::topods::{edge, face, wire, Iterator as TIterator};
use occt_topo::{IndexedMapOfShape, Shape, ShapeEnum, State};
use offset3d::{compound, map};
use offset3d_calls::{flag, run};

fn call(q: &str, s: &[Shape], a: &[f64], i: &[i64]) -> Result<(Vec<Shape>, Vec<f64>)> {
    let f = |k: usize| face(&s[k]).unwrap();
    let e = |k: usize| edge(&s[k]).unwrap();
    let w = |k: usize| wire(&s[k]).unwrap();
    let (mut l1, mut l2) = (Vec::new(), Vec::new());
    let mut v = Vec::new();
    let shapes = match q {
        "pair" => {
            v.push(flag(tool::check_planes_normals(&f(0), &f(1), a[0])?));
            v.push(flag(tool::find_common_shapes(&f(0), &f(1), &mut l1, &mut l2)));
            vec![compound(&l1), compound(&l2)]
        }
        "faceuv" => {
            let (a, b, c, d) = tool::find_period(&f(0))?;
            v.extend([a, b, c, d]);
            let (a, b, c, d) = tool::compact_uv_bounds(&f(0))?;
            v.extend([a, b, c, d]);
            vec![]
        }
        "vertextol" => {
            tool::update_vertex_tolerances(&f(0))?;
            s.to_vec()
        }
        "curve" => {
            let (c, f0, l0) = bt::curve_transformed(&e(2))?;
            let trimmed = |c: HCurve, f, l| -> Result<HCurve> { Ok(Arc::new(Curve::Trimmed(TrimmedCurve::new(c, f, l, true, true)?))) };
            let mut c = trimmed(c.unwrap(), f0, l0)?;
            v.push(tool::gabarit(&c)?);
            v.push(flag(tool::to_small(&c)?));
            v.push(flag(tool::to_small(&trimmed(c.clone(), f0, f0 + 1e-7)?)?));
            for k in 0..2 {
                let (on, tol) = tool::is_on_surface(&c, &bt::surface_transformed(&f(k))?.unwrap(), 1e-5)?;
                v.extend([flag(on), tol]);
                Arc::make_mut(&mut c).translate(&Vec3::new(1e-6, 2e-5, 0.))?;
            }
            vec![]
        }
        "reconstruct" => {
            tool::reconstruct_pcurves(&e(2))?;
            s.to_vec()
        }
        "planes" => {
            let side = if i[0] != 0 { State::Out } else { State::In };
            tool::perform_planes(&f(0), &f(1), side, &mut l1, &mut l2)?;
            vec![s[0].clone(), s[1].clone(), compound(&l1), compound(&l2)]
        }
        "edges" => {
            v.push(flag(tool::are_closed(&e(0), &e(1))?));
            for p in 2..5 {
                v.push(flag(tool::are_connex(&w(p), &w(3))?));
            }
            for k in 0..4 {
                let (both, angle) = tool::bspline_edges(&e(0), &e(1), k / 2, k % 2)?;
                v.extend([flag(both), angle]);
            }
            if v[4] != 0. {
                v.push(tool::angle_wire_edge(&w(2), &e(1))?);
                v.push(tool::angle_wire_edge(&w(2), &edge(&s[1].reversed()).unwrap())?);
            }
            vec![]
        }
        "orient" => {
            let n = (s.len() - 1) / 2;
            let faces = map(&s[0], ShapeEnum::Face);
            let mut news = IndexedMapOfShape::new();
            let (as_des, mut image) = (AsDes::new(), Image::new());
            let mut k = 0;
            for i in 0..n {
                image.bind(faces.find_key(i + 1), &s[1 + i])?;
                for x in TIterator::of(&s[1 + n + i]) {
                    as_des.add(&s[1 + i], &x);
                    if k % 4 != 3 {
                        news.add(&x);
                    }
                    k += 1;
                }
            }
            tool::correct_orientation(&s[0], &news, &as_des, &mut image, a[0])?;
            s[1..=n].iter().map(|of| compound(&as_des.descendant(of))).collect()
        }
        _ => panic!("{q}"),
    };
    Ok((shapes, v))
}

#[test]
fn some_calls() {
    run("offset3d_toolparts_small", call);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all_calls() {
    run("offset3d_toolparts", call);
}
