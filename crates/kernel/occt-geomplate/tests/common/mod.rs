// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Reads the contours of oracle/geomplate_common.hxx and compares surfaces.
#![allow(dead_code)]

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{BSplineSurface, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, HCurve, HSurface};
use occt_testkit::{fs, Agreement};
use occt_topo::brep::tool;
use occt_topo::topods::Iterator as TIter;
use occt_topo::{Edge, Face, ShapeEnum};
use serde_json::Value;

/// One side of a contour.
pub enum Side {
    OnSurface(HCurve2d, HSurface, f64, f64),
    Free(HCurve, f64, f64),
}

impl Side {
    pub fn adaptor(&self) -> CurveAdaptor {
        match self {
            Side::OnSurface(c, s, f, l) => {
                let c = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(c, *f, *l).unwrap());
                CurveOnSurface::new(c, SurfaceAdaptor::Geom(GeomAdaptorSurface::new(s).unwrap())).unwrap().into()
            }
            Side::Free(c, f, l) => GeomAdaptorCurve::with_bounds(c, *f, *l).unwrap().into(),
        }
    }
    pub fn surface(&self) -> &HSurface {
        match self {
            Side::OnSurface(_, s, ..) => s,
            Side::Free(..) => panic!("a free curve"),
        }
    }
}

/// The sides, and the surface behind them when there is one more.
pub fn read(text: &Value) -> (Vec<Side>, Option<HSurface>) {
    let shape = occt_shapediff::read_text(text.as_str().unwrap()).expect("input compound");
    let mut sides = vec![];
    let mut it = TIter::of(&shape);
    while it.more() {
        if it.value().shape_type() == ShapeEnum::Face {
            let face = Face::from_shape_unchecked(it.value().clone());
            return (sides, tool::surface(&face).0);
        }
        let e = Edge::from_shape_unchecked(it.value().clone());
        it.next();
        let (c3d, _, a, b) = tool::curve(&e);
        if let Some(c) = c3d {
            sides.push(Side::Free(c, a, b));
            continue;
        }
        let face = Face::from_shape_unchecked(it.value().clone());
        it.next();
        let (c2d, f, l, _) = tool::curve_on_surface(&e, &face);
        sides.push(Side::OnSurface(c2d.unwrap(), tool::surface(&face).0.unwrap(), f, l));
    }
    (sides, None)
}

/// Degrees, knots, multiplicities and poles.
pub fn compare_surface(agr: &mut Agreement, what: &str, b: &BSplineSurface, want: &Value) {
    let deg = [f64::from(b.u_degree()), f64::from(b.v_degree())];
    assert_eq!(deg.to_vec(), fs(&want["d"]), "{what}: degrees");
    let pairs = |k: &[f64], m: &[i32]| k.iter().zip(m).flat_map(|(k, m)| [*k, f64::from(*m)]).collect::<Vec<_>>();
    let knots = [pairs(b.u_knots(), b.u_multiplicities()), pairs(b.v_knots(), b.v_multiplicities())].concat();
    agr.check_all(&format!("{what}: knots"), &knots, &fs(&want["k"]));
    let poles: Vec<f64> = b.poles().iter().flat_map(|p| [p.x(), p.y(), p.z()]).collect();
    agr.check_all(&format!("{what}: poles"), &poles, &fs(&want["p"]));
}
