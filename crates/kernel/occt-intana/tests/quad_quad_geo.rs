// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! IntAna_QuadQuadGeo against goldens/intana_qqg.json (oracle/intana_qqg.cpp): raw state and every accessor.
mod common;
use common::*;
use occt_intana::QuadQuadGeo;

fn eval(op: &str, i: &mut In) -> R {
    let g = match op {
        "pln_pln" => {
            let (p1, p2) = (i.pln(), i.pln());
            QuadQuadGeo::pln_pln(&p1, &p2, i.f(), i.f())
        }
        "pln_cyl" => {
            let (p, c) = (i.pln(), i.cyl());
            QuadQuadGeo::pln_cylinder(&p, &c, i.f(), i.f(), i.f())
        }
        "pln_sph" => {
            let (p, s) = (i.pln(), i.sph());
            QuadQuadGeo::pln_sphere(&p, &s)
        }
        "pln_cone" => {
            let (p, c) = (i.pln(), i.cone());
            QuadQuadGeo::pln_cone(&p, &c, i.f(), i.f())
        }
        "cyl_cyl" => {
            let (a, b) = (i.cyl(), i.cyl());
            QuadQuadGeo::cylinder_cylinder(&a, &b, i.f())
        }
        "cyl_cone" => {
            let (a, b) = (i.cyl(), i.cone());
            QuadQuadGeo::cylinder_cone(&a, &b, i.f())
        }
        "cyl_sph" => {
            let (a, b) = (i.cyl(), i.sph());
            QuadQuadGeo::cylinder_sphere(&a, &b, i.f())
        }
        "sph_sph" => {
            let (a, b) = (i.sph(), i.sph());
            QuadQuadGeo::sphere_sphere(&a, &b, i.f())
        }
        "sph_cone" => {
            let (a, b) = (i.sph(), i.cone());
            QuadQuadGeo::sphere_cone(&a, &b, i.f())
        }
        "cone_cone" => {
            let (a, b) = (i.cone(), i.cone());
            QuadQuadGeo::cone_cone(&a, &b, i.f())
        }
        "pln_tor" => {
            let (a, b) = (i.pln(), i.tor());
            QuadQuadGeo::pln_torus(&a, &b, i.f())
        }
        "cyl_tor" => {
            let (a, b) = (i.cyl(), i.tor());
            QuadQuadGeo::cylinder_torus(&a, &b, i.f())
        }
        "cone_tor" => {
            let (a, b) = (i.cone(), i.tor());
            QuadQuadGeo::cone_torus(&a, &b, i.f())
        }
        "sph_tor" => {
            let (a, b) = (i.sph(), i.tor());
            QuadQuadGeo::sphere_torus(&a, &b, i.f())
        }
        "tor_tor" => {
            let (a, b) = (i.tor(), i.tor());
            QuadQuadGeo::torus_torus(&a, &b, i.f())
        }
        _ => panic!("unknown op {op}"),
    };
    let mut o = Out::default();
    put_qqg(&mut o, &g);
    Some(o.0)
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn quad_quad_geo_matches_occt() {
    // A ball that touches a plane or a ball but for rounding does not cross it in a circle (DEPARTURES.md, `rounding`), and
    // the point where a ball touches another one from inside is on both. OCCT gives the centre of the small one.
    let touch = |c: &serde_json::Value| {
        let numbers = |k: &str| c[k].as_array().map(|v| v.iter().map(occt_testkit::f).collect::<Vec<f64>>()).unwrap_or_default();
        let (op, a, r) = (c["op"].as_str().unwrap(), numbers("a"), numbers("r"));
        let ours = if matches!(op, "pln_sph" | "sph_sph") { eval(op, &mut In { a: &a, i: 0 }) } else { None };
        let is = |r: &[f64], t: occt_intana::ResultType| r[2] == t as i32 as f64;
        let Some(ours) = ours.filter(|o| !is(o, occt_intana::ResultType::Circle)) else { return false };
        const RADIUS: usize = 27;
        let tiny = is(&r, occt_intana::ResultType::Circle) && r[RADIUS] < 1e-6 * a.iter().fold(1.0, |m: f64, x| m.max(x.abs()));
        let off = |p: &[f64]| {
            let mut i = In { a: &a, i: 0 };
            let (s, t) = (i.sph(), i.sph());
            let p = occt_gp::Pnt::new(p[3], p[4], p[5]);
            (s.location().distance(&p) - s.radius()).abs().max((t.location().distance(&p) - t.radius()).abs())
        };
        tiny || op == "sph_sph" && is(&r, occt_intana::ResultType::Point) && r[3..6] != ours[3..6] && off(&ours) < 1e-9 && off(&r) > 1e-9
    };
    let cases = occt_testkit::golden("intana_qqg");
    let departures: Vec<usize> = (0..cases.len()).filter(|&i| touch(&cases[i])).collect();
    run_except("intana_qqg", eval, |_| 0, &departures);
}
