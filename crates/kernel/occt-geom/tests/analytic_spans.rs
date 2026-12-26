//! The two questions for the pieces of a curve or surface. Whoever measures asks for its spans: with the continuity CN a
//! spline has a bound at every knot, however smooth it is there. Whoever builds asks for its intervals: they are OCCT's, for
//! which a spline that is four times smooth is one piece.

use std::sync::Arc;

use occt_geom::geom2d::{BSplineCurve2d, Curve2d};
use occt_geom::{
    BSplineCurve, Curve, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, OffsetCurve, Shape, Surface,
    SurfaceOfLinearExtrusion, SurfaceOfRevolution,
};
use occt_gp::{Ax1, Dir, Pnt, Pnt2d};

const SPANS: usize = 7;

/// The knots and the multiplicities of a spline of this degree with simple knots inside.
fn knots(degree: i32) -> (Vec<f64>, Vec<i32>) {
    let knots = (0..=SPANS).map(|k| k as f64).collect();
    let mut mults = vec![1; SPANS + 1];
    mults[0] = degree + 1;
    mults[SPANS] = degree + 1;
    (knots, mults)
}

/// A wave in the plane y = 0.
fn wave(degree: i32) -> Arc<Curve> {
    let (knots, mults) = knots(degree);
    let poles = (0..SPANS as i32 + degree).map(|k| Pnt::new(f64::from(k), 0., f64::from(k % 3)));
    Arc::new(BSplineCurve::new(poles.collect(), knots, mults, degree, false).unwrap().into())
}

#[test]
fn a_spline_has_a_bound_at_every_knot() {
    for degree in 1..=8 {
        let every: Vec<f64> = knots(degree).0;
        let curve = GeomAdaptorCurve::new(&wave(degree)).unwrap();
        assert_eq!(curve.spans(Shape::CN).unwrap(), every, "degree {degree}");
        assert_eq!(curve.nb_intervals(Shape::CN).unwrap(), if degree > 4 { 1 } else { SPANS as i32 });

        let (knots, mults) = knots(degree);
        let poles = (0..SPANS as i32 + degree).map(|k| Pnt2d::new(f64::from(k), f64::from(k % 3)));
        let flat = BSplineCurve2d::new(poles.collect(), knots, mults, degree, false).unwrap();
        let flat = Geom2dAdaptorCurve::new(&Arc::new(Curve2d::from(flat))).unwrap();
        assert_eq!(flat.spans(Shape::CN).unwrap(), every, "degree {degree}, in the plane");
        assert_eq!(flat.nb_intervals(Shape::CN).unwrap(), if degree > 4 { 1 } else { SPANS as i32 });
        // What is smooth enough is one piece for whoever asks for no more.
        if degree > 3 {
            assert_eq!(curve.nb_intervals(Shape::C3).unwrap(), 1);
            assert_eq!(flat.nb_intervals(Shape::C3).unwrap(), 1);
        }
    }
}

#[test]
fn a_swept_surface_has_the_spans_of_its_curve() {
    let axis = Ax1::new(Pnt::new(0., 0., -20.), Dir::new(1., 0., 0.).unwrap());
    let along = Dir::new(0., 1., 0.).unwrap();
    for degree in [3, 5] {
        let every: Vec<f64> = knots(degree).0;
        let beside = OffsetCurve::new(wave(degree), 0.01, along, false).unwrap();
        for (curve, pieces) in [(wave(degree), if degree > 4 { 1 } else { SPANS }), (Arc::new(Curve::from(beside)), 1)] {
            let wall: Surface = SurfaceOfLinearExtrusion::new(curve.clone(), along).into();
            let wall = GeomAdaptorSurface::with_bounds(&Arc::new(wall), 0., SPANS as f64, 0., 1., 0., 0.).unwrap();
            assert_eq!(wall.u_spans(Shape::CN).unwrap(), every, "degree {degree}");
            assert_eq!(wall.v_spans(Shape::CN).unwrap(), [0., 1.]);
            // (OCCT asks no curve but a spline for its intervals.)
            assert_eq!(wall.nb_u_intervals(Shape::CN).unwrap(), pieces as i32, "degree {degree}");
            assert_eq!(wall.u_intervals(Shape::CN).unwrap().len(), pieces + 1, "degree {degree}");
            let turned: Surface = SurfaceOfRevolution::new(curve, &axis).into();
            let turned = GeomAdaptorSurface::with_bounds(&Arc::new(turned), 0., 1., 0., SPANS as f64, 0., 0.).unwrap();
            assert_eq!(turned.v_spans(Shape::CN).unwrap(), every, "degree {degree}");
            assert_eq!(turned.nb_v_intervals(Shape::CN).unwrap(), pieces as i32, "degree {degree}");
            assert_eq!(turned.v_intervals(Shape::CN).unwrap().len(), pieces + 1, "degree {degree}");
            assert_eq!(turned.u_spans(Shape::CN).unwrap(), [0., 1.]);
        }
    }
}
