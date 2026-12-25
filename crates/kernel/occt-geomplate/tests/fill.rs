// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomPlate_BuildPlateSurface and GeomPlate_MakeApprox against OCCT (oracle/geomplate_fill.cpp).

mod common;
#[path = "../../occt-approx2/tests/common/mod.rs"]
mod curves;

use common::{compare_surface, read};
use occt_geom::{GeomSurface, Shape};
use occt_geomplate::{BuildPlateSurface, CurveConstraint, MakeApprox, PlateG0Criterion, PointConstraint, Result, Settings};
use occt_gp::Pnt;
use occt_testkit::{fa, fs, golden, Agreement};
use serde_json::Value;

#[test]
fn some_fillings() {
    compare("geomplate_fill_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn fillings() {
    compare("geomplate_fill");
}

/// The filled surface, or how OCCT's Perform ends otherwise.
fn build(c: &Value) -> Result<BuildPlateSurface> {
    let (sides, extra) = read(&c["in"]);
    let [degree, npc, nit, tol2d, tol3d, tol_ang, nbb, _, _] = fa::<9>(&c["prm"]);
    let settings = Settings { degree: degree as i32, nb_pts_on_cur: npc as i32, nb_iter: nit as i32, tol2d, tol3d, tol_ang };
    let mut b = match extra {
        Some(s) => BuildPlateSurface::with_surface(s, settings)?,
        None => BuildPlateSurface::new(settings)?,
    };
    for (side, con) in sides.iter().zip(c["con"].as_array().unwrap()) {
        let [order, np, td, ta] = fa::<4>(con);
        b.add_curve(CurveConstraint::new(side.adaptor(), order as i32, np as i32, td, ta, 0.1)?);
    }
    if nbb > 0. {
        b.set_nb_bounds(nbb as usize);
    }
    for pt in c["pt"].as_array().unwrap() {
        let v = fs(pt);
        b.add_point(if v.len() == 4 {
            PointConstraint::on_surface(v[1], v[2], sides[v[0] as usize].surface().clone(), v[3] as i32, 1e-4, 1e-2, 0.1)?
        } else {
            PointConstraint::new(Pnt::new(v[0], v[1], v[2]), v[3] as i32, 1e-4)?
        });
    }
    let start = std::time::Instant::now();
    b.perform()?;
    if std::env::var_os("GPL_TIME").is_some() {
        eprintln!("case {}: {:.6} s", c["c"], start.elapsed().as_secs_f64());
    }
    Ok(b)
}

fn compare(name: &str) {
    let only: Option<i64> = std::env::var("CASE").ok().map(|c| c.parse().unwrap());
    let (mut agr, mut fails, mut thrown) = (Agreement::default(), vec![], 0);
    for c in golden(name) {
        let k = c["c"].as_i64().unwrap();
        if only.is_some_and(|o| o != k) {
            continue;
        }
        let built = build(&c);
        if c.get("x").is_some() || built.is_err() {
            match built {
                Err(_) if c.get("x").is_some() => thrown += 1,
                Err(e) => fails.push(format!("case {k} kind {}: {e}", c["kind"])),
                Ok(_) => fails.push(format!("case {k} kind {}: OCCT throws", c["kind"])),
            }
            continue;
        }
        let mut b = built.unwrap();
        let has = b.surface().is_some();
        if [b.is_done(), has] != [c["done"] == 1, c["has"] == 1] {
            fails.push(format!("case {k} kind {}: done {} surface {has}", c["kind"], b.is_done()));
            continue;
        }
        if !(b.is_done() && has) {
            continue;
        }
        let mut agr_c = Agreement::default();
        let errors = [b.g0_error(), b.g1_error(), b.g2_error()];
        agr_c.check_all("sense", &b.sense().unwrap().iter().map(|x| f64::from(*x)).collect::<Vec<_>>(), &fs(&c["sense"]));
        agr_c.check_all("order", &b.order().unwrap().iter().map(|x| *x as f64).collect::<Vec<_>>(), &fs(&c["ord"]));
        let si = b.surf_init().unwrap();
        let (u0, u1, v0, v1) = si.bounds();
        let mut pts = vec![];
        for i in 1..4 {
            for j in 1..4 {
                pts.extend(si.d0(u0 + (u1 - u0) * f64::from(i) / 4., v0 + (v1 - v0) * f64::from(j) / 4.).unwrap().xyz().to_array());
            }
        }
        agr_c.check_all("initial surface", &pts, &fs(&c["si"]));
        for (i, c2d) in b.curves2d().unwrap().iter().enumerate() {
            curves::cmp_c2d(&mut agr_c, &format!("curve {i}"), c2d.as_deref(), &c[format!("c{i}")], &mut fails);
        }
        let s = b.surface().unwrap().clone();
        let (u0, u1, v0, v1) = s.bounds();
        agr_c.check_all("box", &[u0, u1, v0, v1], &fs(&c["box"]));
        let mut ev = vec![];
        for i in 0..3 {
            for j in 0..3 {
                let d = s.d2(u0 + (u1 - u0) * f64::from(i) / 2., v0 + (v1 - v0) * f64::from(j) / 2.).unwrap();
                for x in [d.p.xyz(), d.d1u.xyz(), d.d1v.xyz(), d.d2u.xyz(), d.d2v.xyz(), d.d2uv.xyz()] {
                    ev.extend(x.to_array());
                }
            }
        }
        agr_c.check_all("surface", &ev, &fs(&c["ev"]));
        if !c["con"].as_array().unwrap().is_empty() {
            agr_c.check_all("errors", &errors, &fs(&c["err"]));
        }
        let d2 = b.disc_2d_contour().unwrap();
        let d3 = b.disc_3d_contour(0).unwrap();
        agr_c.check_all("contour 2d", &d2.iter().flat_map(|p| p.to_array()).collect::<Vec<_>>(), &fs(&c["d2"]));
        agr_c.check_all("contour 3d", &d3.iter().flat_map(|p| p.to_array()).collect::<Vec<_>>(), &fs(&c["d3"]));
        let apk = fs(&c["prm"])[8] as i32;
        let approx = if apk <= 1 {
            let crit = PlateG0Criterion::new(d2, d3, (10. * errors[0]).max(1e-3));
            MakeApprox::with_criterion(&s, &crit, 1e-3, 9, 8, Shape::C1, 1.1)
        } else {
            MakeApprox::new(&s, 1e-3, 4, 7, errors[0], apk - 2, if apk == 3 { Shape::C0 } else { Shape::C1 }, 1.1)
        };
        let approx = approx.unwrap();
        agr_c.check_all("approximation errors", &[approx.approx_error(), approx.criterion_error()], &fs(&c["ae"]));
        compare_surface(&mut agr_c, "approximation", approx.surface(), &c["ap"]);
        agr.compared += agr_c.compared;
        agr.exact += agr_c.exact;
        if agr_c.max_ulps > agr.max_ulps {
            (agr.max_ulps, agr.max_abs, agr.worst) = (agr_c.max_ulps, agr_c.max_abs, format!("case {k} {}", agr_c.worst));
        }
        if agr_c.max_ulps > 0 {
            eprintln!("case {k} kind {}: {} of {} differ, worst {} ulps {}", c["kind"], agr_c.compared - agr_c.exact, agr_c.compared, agr_c.max_ulps, agr_c.worst);
        }
    }
    eprintln!("{thrown} exceptions on both sides");
    assert!(fails.is_empty(), "{} fail:\n{}", fails.len(), fails.join("\n"));
    agr.assert_within(name, 0);
}
