// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Grids of points on curves and surfaces against goldens/geom_grid.json (oracle/geom_grid.cpp 2).

use occt_geom::grid_eval::{curve_grid_geom, surface_grid_geom};
use occt_geom::{
    BSplineCurve, BSplineSurface, BezierCurve, BezierSurface, Circle, Curve, Ellipse, HCurve, HSurface, Hyperbola, Line,
    OffsetCurve, OffsetSurface, Parabola, Surface, SurfaceOfLinearExtrusion, SurfaceOfRevolution,
};
use occt_gp::{Ax1, Ax2, Dir, Pnt};
use occt_testkit::{fs, golden, Agreement};
use serde_json::Value;
use std::sync::Arc;

fn points(v: &[f64]) -> Vec<Pnt> {
    v.chunks_exact(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect()
}

fn dir(v: &[f64]) -> Dir {
    Dir::new(v[0], v[1], v[2]).unwrap()
}

/// A knot of the end of a spline of degree 3 counts four times.
fn mults(knots: &[f64]) -> Vec<i32> {
    (0..knots.len()).map(|i| if i == 0 || i + 1 == knots.len() { 4 } else { 1 }).collect()
}

fn curve(c: &Value) -> HCurve {
    let (kind, p) = (c["k"].as_str().unwrap(), fs(&c["p"]));
    if kind == "offset" {
        return Arc::new(Curve::Offset(OffsetCurve::new(curve(&c["c"]), p[3], dir(&p), false).unwrap()));
    }
    let (n, w) = (fs(&c["n"]), fs(&c["w"]));
    let axes = || Ax2::new(Pnt::new(p[0], p[1], p[2]), dir(&p[3..]), dir(&p[6..])).unwrap();
    Arc::new(match kind {
        "line" => Curve::Line(Line::new(Ax1::new(Pnt::new(p[0], p[1], p[2]), dir(&p[3..])))),
        "circle" => Curve::Circle(Circle::new(axes(), p[9]).unwrap()),
        "ellipse" => Curve::Ellipse(Ellipse::new(axes(), p[9], p[10]).unwrap()),
        "hyperbola" => Curve::Hyperbola(Hyperbola::new(axes(), p[9], p[10]).unwrap()),
        "parabola" => Curve::Parabola(Parabola::new(axes(), p[9]).unwrap()),
        "bezier" if w.is_empty() => Curve::Bezier(BezierCurve::new(points(&p)).unwrap()),
        "bezier" => Curve::Bezier(BezierCurve::new_rational(points(&p), w).unwrap()),
        _ if w.is_empty() => Curve::BSpline(BSplineCurve::new(points(&p), n.clone(), mults(&n), 3, false).unwrap()),
        _ => Curve::BSpline(BSplineCurve::new_rational(points(&p), w, n.clone(), mults(&n), 3, false, true).unwrap()),
    })
}

fn surface(s: &Value) -> HSurface {
    let p = fs(&s["p"]);
    Arc::new(match s["k"].as_str().unwrap() {
        "extrusion" => Surface::LinearExtrusion(SurfaceOfLinearExtrusion::new(curve(&s["c"]), dir(&p))),
        "revolution" => {
            let axis = Ax1::new(Pnt::new(p[0], p[1], p[2]), dir(&p[3..]));
            Surface::Revolution(SurfaceOfRevolution::new(curve(&s["c"]), &axis))
        }
        "offsets" => Surface::Offset(OffsetSurface::new(surface(&s["s"]), p[0], false).unwrap()),
        kind => {
            let nv = s["nv"].as_u64().unwrap() as usize;
            let (u, v) = (fs(&s["u"]), fs(&s["v"]));
            if kind == "beziers" {
                Surface::Bezier(BezierSurface::new(&points(&p), nv).unwrap())
            } else {
                Surface::BSpline(BSplineSurface::new(&points(&p), nv, &u, &v, &mults(&u), &mults(&v), 3, 3, false, false).unwrap())
            }
        }
    })
}

fn compare(name: &str) {
    let mut seen = Agreement::default();
    for (n, c) in golden(name).iter().enumerate() {
        let (t, right) = (fs(&c["t"]), fs(&c["r"]));
        let (what, got) = if c["c"].is_null() {
            let g = surface_grid_geom(&surface(&c["s"]), &t, &fs(&c["tv"])).unwrap();
            (format!("{n} {}", &c["s"].to_string()[..60]), g.pts)
        } else {
            (format!("{n} {}", &c["c"].to_string()[..60]), curve_grid_geom(&curve(&c["c"]), &t).unwrap())
        };
        let got: Vec<f64> = got.iter().flat_map(|p| [p.x(), p.y(), p.z()]).collect();
        assert_eq!(got.len(), right.len(), "{what}");
        seen.check_all(&what, &got, &right);
    }
    seen.assert_within(name, 0);
}

#[test]
fn geom_grid() {
    compare("geom_grid");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn geom_grid_many() {
    compare("geom_grid_many");
}
