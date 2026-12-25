// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BndLib_Add3dCurve::Add / AddOptimal (GeomBndLib_Curve) against goldens/bnd_curve.json (oracle/bnd_curve.cpp).
mod common;
use common::*;
use occt_bnd::geom_bnd_lib as g;
use occt_geom::{Curve, GeomAdaptorCurve, GeomCurve};
use std::sync::Arc;

/// Whether the range is longer than the period of a closed spline, which OCCT boxes then in part only.
fn goes_more_than_once_round(c: &Curve, (u1, u2): (f64, f64)) -> bool {
    match c {
        Curve::Trimmed(t) => goes_more_than_once_round(t.basis_curve(), (u1, u2)),
        Curve::Offset(o) => goes_more_than_once_round(o.basis_curve(), (u1, u2)),
        Curve::BSpline(b) => b.is_periodic() && u2 - u1 > b.last_parameter() - b.first_parameter(),
        _ => false,
    }
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn bnd_curve() {
    let departure = std::cell::Cell::new(Departure::None);
    run_with_departures("bnd_curve", 0, &departure, |op, rd| {
        let mut b = rd.box3();
        let (mode, u1, u2, t) = (rd.n(), rd.n(), rd.n(), rd.n());
        let c = Arc::new(build_curve(rd).expect("oracle built this curve"));
        let ga = GeomAdaptorCurve::new(&c).expect("oracle loaded this curve");
        let r = match (op, mode == 0.0) {
            ("add", true) => g::add_curve(&ga, t, &mut b),
            ("add", false) => g::add_curve_range(&ga, u1, u2, t, &mut b),
            ("addopt", true) => g::add_curve_optimal(&ga, t, &mut b),
            ("addopt", false) => g::add_curve_optimal_range(&ga, u1, u2, t, &mut b),
            (o, _) => panic!("{o}"),
        };
        r.map_err(|_| ())?;
        if mode != 0.0 && goes_more_than_once_round(&c, (u1, u2)) {
            departure.set(Departure::Another);
            let mut held = b;
            held.enlarge(1e-9);
            for i in 0..=500 {
                let p = c.d0(c.first_parameter() + (c.last_parameter() - c.first_parameter()) * f64::from(i) / 500.).unwrap();
                assert!(!held.is_out_pnt(&p), "{op}: a point of the curve is outside of the box");
            }
        }
        let mut v = Vec::new();
        raw3(&mut v, &b);
        Ok(v)
    });
}

/// A range that is a little longer than the period is all of the curve, not the little that is left after one round.
#[test]
fn a_range_longer_than_the_period_is_all_of_the_curve() {
    let poles = [(5., 2., 1.), (100., 80., -7.), (2., -3., 60.), (-50., -40., 0.)].map(|(x, y, z)| occt_gp::Pnt::new(x, y, z));
    let spline = occt_geom::BSplineCurve::new(poles.to_vec(), vec![0., 1., 2., 3., 4.], vec![1; 5], 2, true).unwrap();
    let c = GeomAdaptorCurve::new(&Arc::new(Curve::BSpline(spline))).unwrap();
    for range in [(0., 4. + 1e-7), (-1., 3.5), (3., 11.)] {
        let mut b = occt_bnd::BndBox::new();
        g::add_curve_range(&c, range.0, range.1, 1e-7, &mut b).unwrap();
        for i in 0..=400 {
            let u = f64::from(i) / 100.;
            assert!(!b.is_out_pnt(&c.d0(u).unwrap()), "{range:?}: the point at {u} is outside of {:?}", b.limits());
        }
    }
}
