// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Volume and area of walls along an offset of a closed spline with twenty spans. OCCT takes no notice of the spans and
//! may be off by a tenth while it reports 1e-16 (DEPARTURES.md), so the right numbers come from Simpson's rule here.

use occt_geom::{BSplineCurve, Curve, GeomCurve, OffsetCurve, OffsetSurface, RectangularTrimmedSurface, Surface, SurfaceOfLinearExtrusion};
use occt_gp::{Dir, Pnt};
use occt_gprop::{surface_properties_eps, volume_properties_eps};
use std::f64::consts::TAU;
use std::sync::Arc;

const SPANS: usize = 20;
const HEIGHT: f64 = 10.0;

fn knots() -> Vec<f64> {
    (0..=SPANS).map(|i| 5.0 * i as f64 + if i % 3 == 1 { 1.5 } else { 0.0 }).collect()
}

fn outline() -> Arc<Curve> {
    let pole = |i: usize| {
        let a = TAU * i as f64 / SPANS as f64;
        let r = 20.0 + 4.0 * (5.0 * a).sin() + (i % 4) as f64;
        Pnt::new(r * a.cos(), r * a.sin(), 0.0)
    };
    Arc::new(Curve::BSpline(BSplineCurve::new((0..SPANS).map(pole).collect(), knots(), vec![1; SPANS + 1], 3, true).unwrap()))
}

/// The volume (from the origin) and the area of the wall along a curve in the plane.
fn right(c: &OffsetCurve) -> (f64, f64) {
    let steps = 2000;
    let (mut volume, mut area) = (0.0, 0.0);
    for span in knots().windows(2) {
        let h = (span[1] - span[0]) / f64::from(steps);
        for i in 0..=steps {
            let at = c.d1((span[0] + h * f64::from(i)).min(span[1])).unwrap();
            let w = h / 3.0 * if i == 0 || i == steps { 1.0 } else { f64::from(2 + 2 * (i % 2)) };
            volume += w * HEIGHT / 3.0 * (at.p.x() * at.d1.y() - at.p.y() * at.d1.x());
            area += w * HEIGHT * at.d1.magnitude();
        }
    }
    (volume, area)
}

#[test]
fn an_offset_has_the_spans_of_its_basis() {
    let (z, k) = (Dir::new(0.0, 0.0, 1.0).unwrap(), knots());
    for distance in [-2.0, 2.0] {
        let offset = OffsetCurve::new(outline(), distance, z, false).unwrap();
        let (volume, area) = right(&offset);
        let extruded = |c: Arc<Curve>| Surface::LinearExtrusion(SurfaceOfLinearExtrusion::new(c, z));
        let of_the_offset = extruded(Arc::new(Curve::Offset(offset)));
        let offset_of = Surface::Offset(OffsetSurface::new(Arc::new(extruded(outline())), distance, true).unwrap());
        for (what, s) in [("wall of the offset", of_the_offset), ("offset of the wall", offset_of)] {
            let s = RectangularTrimmedSurface::with_bounds(Arc::new(s), k[0], k[SPANS], 0.0, HEIGHT).unwrap();
            let face = occt_topo::Builder.make_face(Some(Arc::new(Surface::RectangularTrimmed(s))), 1e-7).into_shape();
            for eps in [1e-4, 1e-6, 1e-9] {
                let (v, _) = volume_properties_eps(&face, eps, false, false).unwrap();
                let (a, _) = surface_properties_eps(&face, eps, false).unwrap();
                assert!((v.mass() - volume).abs() < eps * volume, "{what} by {distance}, {eps}: volume {} for {volume}", v.mass());
                assert!((a.mass() - area).abs() < eps * area, "{what} by {distance}, {eps}: area {} for {area}", a.mass());
            }
        }
    }
}
