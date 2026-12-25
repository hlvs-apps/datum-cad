// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomLib::ExtendCurveToPoint, GeomLib::ExtendSurfByLength and GeomConvert_ApproxSurface against OCCT
//! (oracle/approx2_extend.cpp).
mod common;
use common::*;
use occt_approx2::approx_surface::ApproxSurface;
use occt_approx2::geomlib::{extend_curve_to_point, extend_surf_by_length};
use occt_geom::{Curve, GeomSurface, HSurface, Shape, Surface};
use occt_gp::Pnt;
use occt_topo::brep::tool;
use occt_topo::{Edge, Face};
use serde_json::Value;

fn cmp_surface(ag: &mut Agreement, what: &str, s: &Surface, occt: &Value, fails: &mut Vec<String>) {
    if s.type_name() != occt["t"].as_str().unwrap() {
        fails.push(format!("{what}: rust {} occt {}", s.type_name(), occt["t"]));
        return;
    }
    let (a, b, c, d) = s.bounds();
    ag.check_all(&format!("{what} bounds"), &[a, b, c, d], &fs(&occt["b"]));
    let Surface::BSpline(b) = s else { return };
    let flags = [b.is_u_periodic(), b.is_v_periodic(), b.is_u_rational(), b.is_v_rational()].map(i32::from);
    let form = [&[b.u_degree(), b.v_degree()][..], &flags].concat();
    let mults = [b.u_multiplicities(), b.v_multiplicities()].map(|m| m.to_vec());
    if form != ints(&occt["d"]) || mults != [ints(&occt["mu"]), ints(&occt["mv"])] {
        fails.push(format!("{what}: rust {form:?} {mults:?} occt {} {} {}", occt["d"], occt["mu"], occt["mv"]));
        return;
    }
    ag.check_all(&format!("{what} knots u"), b.u_knots(), &fs(&occt["ku"]));
    ag.check_all(&format!("{what} knots v"), b.v_knots(), &fs(&occt["kv"]));
    let poles: Vec<f64> = b.poles().iter().zip(b.weights()).flat_map(|(p, w)| [p.x(), p.y(), p.z(), *w]).collect();
    ag.check_all(&format!("{what} poles"), &poles, &fs(&occt["p"]));
}

fn compare(name: &str) {
    let (mut ag, mut fails, mut thrown) = (Agreement::default(), Vec::new(), 0);
    let cases = golden(name);
    for (k, c) in cases.iter().enumerate() {
        let input = occt_shapediff::read_text(c["in"].as_str().unwrap()).unwrap();
        let q = c["q"].as_str().unwrap();
        let what = format!("case {k} {q}");
        let surface = |s: &occt_topo::Shape| -> HSurface { tool::surface(&Face::from_shape_unchecked(s.clone())).0.unwrap() };
        let error = match q {
            "curve" => {
                let (a, prm) = (fs(&c["a"]), ints(&c["prm"]));
                let mut curve = tool::curve(&Edge::from_shape_unchecked(input)).0.unwrap();
                let r = extend_curve_to_point(&mut curve, &Pnt::new(a[0], a[1], a[2]), prm[0], prm[1] != 0);
                if r.is_ok() && c.get("x").is_none() {
                    let b = match curve.as_ref() {
                        Curve::BSpline(b) => Some(b),
                        _ => None,
                    };
                    cmp_c3d(&mut ag, &what, b, &c["c"], &mut fails);
                }
                r.err()
            }
            "surf" => {
                let (a, prm) = (fs(&c["a"]), ints(&c["prm"]));
                let mut s = surface(&input);
                let r = extend_surf_by_length(&mut s, a[0], prm[0], prm[1] != 0, prm[2] != 0);
                if r.is_ok() && c.get("x").is_none() {
                    cmp_surface(&mut ag, &what, &s, &c["s"], &mut fails);
                }
                r.err()
            }
            _ => match ApproxSurface::new(&surface(&input), 1e-4, [Shape::C1; 2], [8; 2], 4, 0) {
                Ok(a) => {
                    if c.get("x").is_none() {
                        assert_eq!([a.is_done(), a.has_result()].map(i32::from).as_slice(), ints(&c["ok"]), "{what}");
                        ag.check_all(&format!("{what} error"), &[a.max_error()], &fs(&c["err"]));
                        cmp_surface(&mut ag, &what, &Surface::BSpline(a.surface().unwrap().clone()), &c["s"], &mut fails);
                    }
                    None
                }
                Err(e) => Some(e.into()),
            },
        };
        match (error, c.get("x")) {
            (None, None) => {}
            (Some(_), Some(_)) => thrown += 1,
            (e, x) => fails.push(format!("{what}: rust {e:?}, occt throws: {}", x.is_some())),
        }
    }
    eprintln!("{} cases, {thrown} refused on both sides", cases.len());
    assert!(fails.is_empty(), "{} failures: {:#?}", fails.len(), &fails[..fails.len().min(20)]);
    ag.assert_within(name, 0);
}

#[test]
fn some_extensions() {
    compare("approx2_extend_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn extensions() {
    compare("approx2_extend");
}
