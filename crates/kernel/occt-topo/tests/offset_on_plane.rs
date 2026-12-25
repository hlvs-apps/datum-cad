// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRep_Tool::CurveOnPlane of an offset curve: the points of the 2D curve lie on the 3D curve, at its parameters, and it
//! ends where the edge ends.

use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Curve, Ellipse, GeomCurve, GeomSurface, HCurve, OffsetCurve, Plane, Surface, TrimmedCurve};
use occt_gp::{Ax2, Dir, Elips, Pnt};
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Location};
use std::sync::Arc;

#[test]
fn an_offset_curve_on_planes_of_both_senses_and_hands() {
    let at = Pnt::new(1., 2., 3.);
    let n = Dir::new(1., -2., 2.).unwrap();
    let ellipse: HCurve =
        Arc::new(Curve::Ellipse(Ellipse::from_elips(&Elips::new(Ax2::from_pnt_dir(at, n), 20., 12.).unwrap())));
    for offset in [2.5, -1.5] {
        for turned in [false, true] {
            let v = if turned { n.reversed() } else { n };
            let c = Curve::Offset(OffsetCurve::new(ellipse.clone(), offset, v, false).unwrap());
            let c: HCurve = Arc::new(Curve::Trimmed(TrimmedCurve::new(Arc::new(c), 0.5, 4., true, true).unwrap()));
            let right = [n, n.reversed()].map(|z| Plane::from_pnt_dir(Pnt::new(at.x() + 2., at.y() + 1., at.z()), z));
            // A mirror leaves a frame that is left-handed.
            let left = right.map(|p| {
                let mut frame = *p.pln().position();
                frame.y_reverse();
                Plane::new(frame)
            });
            for plane in right.into_iter().chain(left) {
                let e = Builder.make_edge(Some(c.clone()), 1e-7);
                Builder.range(&e, 0.5, 4., false).unwrap();
                let s = Arc::new(Surface::Plane(plane));
                let (p, f, l) = bt::curve_on_plane(&e, Some(&s), &Location::default()).unwrap();
                let p = p.unwrap();
                assert_eq!((f, l), (0.5, 4.));
                assert_eq!((p.first_parameter(), p.last_parameter(), p.is_periodic()), (f, l, false));
                for i in 0..=20 {
                    let u = f + (l - f) * f64::from(i) / 20.;
                    let q = p.d0(u).unwrap();
                    let d = s.d0(q.x(), q.y()).unwrap().distance(&c.d0(u).unwrap());
                    assert!(d < 1e-12, "offset {offset}, turned {turned}, at {u}: {d}");
                }
            }
        }
    }
}
