// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the fillings of tests/fill.rs do not reach (oracle/geomplate_parts.cpp): GeomPlate_BuildAveragePlane by itself, the
//! constructor of GeomPlate_BuildPlateSurface from arrays, laws as tolerances, the errors of one curve.

mod common;

use common::read;
use occt_geomfill::law::{LawFunc, LawLinear};
use occt_geomplate::average_plane::{AxesOption, NormalOption};
use occt_geomplate::{BuildAveragePlane, BuildPlateSurface, CurveConstraint, PointConstraint, Result, Settings};
use occt_gp::{Pnt, Vec3};
use occt_testkit::{fa, fs, golden, Agreement};
use serde_json::Value;

#[test]
fn some_parts() {
    compare("geomplate_parts_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn parts() {
    compare("geomplate_parts");
}

/// A plate without constraints is done but has no surface, also after another one was solved.
#[test]
fn no_constraints_no_surface() {
    let mut b = BuildPlateSurface::new(Settings::default()).unwrap();
    b.perform().unwrap();
    assert!(b.is_done() && b.surface().is_none());
    for (x, y, z) in [(0., 0., 0.), (1., 0., 0.), (0., 1., 0.), (1., 1., 0.1)] {
        b.add_point(PointConstraint::new(Pnt::new(x, y, z), 0, 0.0001).unwrap());
    }
    b.perform().unwrap();
    assert!(b.is_done() && b.surface().is_some());
    b.init();
    b.perform().unwrap();
    assert!(b.is_done() && b.surface().is_none());
}

fn vecs(v: &Value) -> Vec<Vec3> {
    fs(v).chunks_exact(3).map(|p| Vec3::new(p[0], p[1], p[2])).collect()
}

fn numbers(v: &[Vec3]) -> Vec<f64> {
    v.iter().flat_map(|n| n.xyz().to_array()).collect()
}

fn average_plane(agr: &mut Agreement, c: &Value) -> Result<()> {
    let pts: Vec<Pnt> = vecs(&c["p"]).iter().map(|v| Pnt::new(v.x(), v.y(), v.z())).collect();
    let b = if c["k"] == 0 {
        let [nb, tol, po, no] = fa(&c["o"]);
        let axes = if po == 1. { AxesOption::Automatic } else { AxesOption::Inertia };
        let normal = if no == 1. { NormalOption::Inertia } else { NormalOption::MaxFlow };
        BuildAveragePlane::from_points(&pts, nb as usize, tol, axes, normal)?
    } else {
        BuildAveragePlane::from_normals(&vecs(&c["n"]), &pts)?
    };
    let is = [b.is_plane(), b.is_line()].map(|x| f64::from(u8::from(x)));
    agr.check_all("is plane, is line", &is, &fs(&c["is"]));
    if b.is_plane() {
        let a = *b.plane()?.pln().position();
        let pl = [a.location().xyz(), a.x_direction().xyz(), a.y_direction().xyz(), a.direction().xyz()];
        agr.check_all("plane", &pl.map(|x| x.to_array()).concat(), &fs(&c["pl"]));
        let (u0, u1, v0, v1) = b.min_max_box();
        agr.check_all("box", &[u0, u1, v0, v1], &fs(&c["b"]));
    } else {
        let a = *b.line()?.lin().position();
        agr.check_all("line", &[a.location().xyz(), a.direction().xyz()].map(|x| x.to_array()).concat(), &fs(&c["li"]));
    }
    Ok(())
}

fn half_space(agr: &mut Agreement, c: &Value) {
    let [lin_tol, ang_tol] = fa(&c["o"]);
    let (mut normals, mut bset, mut answers) = (vec![], vec![], vec![]);
    for (h, q) in c["h"].as_array().unwrap().iter().zip(c["q"].as_array().unwrap()) {
        let fits = BuildAveragePlane::half_space(&vecs(h), &mut normals, &mut bset, lin_tol, ang_tol);
        answers.extend([f64::from(u8::from(fits)), bset.len() as f64]);
        agr.check_all("normals", &numbers(&normals), &fs(q));
    }
    agr.check_all("answers", &answers, &fs(&c["r"]));
}

fn plate(agr: &mut Agreement, c: &Value) -> Result<()> {
    let (sides, _) = read(&c["in"]);
    let [laws, degree, npc, nit] = fa(&c["o"]);
    let con: Vec<[f64; 2]> = c["con"].as_array().unwrap().iter().map(fa).collect();
    let mut b = if laws == 0. {
        let curves = sides.iter().zip(&con).map(|(s, [order, n])| (s.adaptor(), *n as i32, *order as i32)).collect();
        BuildPlateSurface::from_curves(curves, degree as i32, nit as i32, 1e-5, 1e-4, 0.01)?
    } else {
        let settings = Settings { degree: degree as i32, nb_pts_on_cur: npc as i32, nb_iter: nit as i32, tol2d: 1e-5, tol3d: 1e-4, tol_ang: 0.01 };
        let mut b = BuildPlateSurface::new(settings)?;
        for ((side, [order, n]), la) in sides.iter().zip(&con).zip(c["la"].as_array().unwrap()) {
            let [d0, d1, a0, a1] = fa(la);
            let curve = side.adaptor();
            let (first, last) = (curve.first_parameter(), curve.last_parameter());
            let mut cc = CurveConstraint::new(curve, *order as i32, *n as i32, 0.0001, 0.01, 0.1)?;
            cc.set_g0_criterion(LawFunc::Linear(LawLinear::with_values(first, d0, last, d1)));
            let angles = cc.set_g1_criterion(LawFunc::Linear(LawLinear::with_values(first, a0, last, a1)));
            assert_eq!(angles.is_ok(), matches!(side, common::Side::OnSurface(..)));
            b.add_curve(cc);
        }
        b
    };
    b.perform()?;
    let done = b.is_done() && b.surface().is_some();
    assert_eq!(done, c["done"] == 1);
    if !done {
        return Ok(());
    }
    let s = b.surface().unwrap().clone();
    let (u0, u1, v0, v1) = s.bounds();
    let mut ev = vec![];
    for i in 0..3 {
        for j in 0..3 {
            ev.extend(s.d0(u0 + (u1 - u0) * f64::from(i) / 2., v0 + (v1 - v0) * f64::from(j) / 2.)?.xyz().to_array());
        }
    }
    agr.check_all("surface", &ev, &fs(&c["ev"]));
    agr.check_all("errors", &[b.g0_error(), b.g1_error(), b.g2_error()], &fs(&c["err"]));
    if laws != 0. {
        for (i, want) in c["ei"].as_array().unwrap().iter().enumerate() {
            agr.check_all("errors of a curve", &b.errors_of(i + 1)?, &fs(want));
        }
    }
    Ok(())
}

fn compare(name: &str) {
    let only: Option<i64> = std::env::var("CASE").ok().map(|c| c.parse().unwrap());
    let (mut agr, mut fails, mut thrown) = (Agreement::default(), vec![], 0);
    for c in golden(name) {
        let (k, kind) = (c["c"].as_i64().unwrap(), c["k"].as_i64().unwrap());
        if only.is_some_and(|o| o != k) {
            continue;
        }
        let mut agr_c = Agreement::default();
        let result = match kind {
            0 | 1 => average_plane(&mut agr_c, &c),
            2 => {
                half_space(&mut agr_c, &c);
                Ok(())
            }
            _ => plate(&mut agr_c, &c),
        };
        // OCCT goes on with directions made from null vectors, which are no numbers.
        let nan = ["pl", "li"].iter().any(|v| c.get(v).is_some_and(|v| fs(v).iter().any(|x| x.is_nan())));
        match result {
            Err(_) if c.get("x").is_some() || nan => thrown += 1,
            Err(e) => fails.push(format!("case {k} kind {kind}: {e}")),
            Ok(()) if c.get("x").is_some() => fails.push(format!("case {k} kind {kind}: OCCT throws")),
            Ok(()) => {}
        }
        agr.compared += agr_c.compared;
        agr.exact += agr_c.exact;
        if agr_c.max_ulps > agr.max_ulps {
            (agr.max_ulps, agr.max_abs, agr.worst) = (agr_c.max_ulps, agr_c.max_abs, format!("case {k} {}", agr_c.worst));
        }
        if agr_c.max_ulps > 0 {
            eprintln!("case {k} kind {kind}: {} of {} differ, worst {} ulps {}", agr_c.compared - agr_c.exact, agr_c.compared, agr_c.max_ulps, agr_c.worst);
        }
    }
    eprintln!("{thrown} exceptions or null directions on both sides");
    assert!(fails.is_empty(), "{} fail:\n{}", fails.len(), fails.join("\n"));
    agr.assert_within(name, 0);
}
