// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Periodic splines whose degree reaches over more than one period, where OCCT reads beyond its knots. The same curve
//! written with three periods is long enough and gives the right answers.

use occt_geom::{BSplineCurve, GeomCurve};
use occt_gp::Pnt;

fn curve(periods: usize, degree: i32, knots: &[f64], poles: &[Pnt]) -> BSplineCurve {
    let period = knots[knots.len() - 1];
    let mut k = vec![0.0];
    for i in 0..periods {
        k.extend(knots[1..].iter().map(|x| x + period * i as f64));
    }
    let p: Vec<Pnt> = (0..periods).flat_map(|_| poles.to_vec()).collect();
    {
        let n = k.len();
        BSplineCurve::new(p, k, vec![1; n], degree, true)
    }.unwrap()
}

#[test]
fn a_degree_longer_than_the_period() {
    let poles = [Pnt::new(1.0, 0.0, 2.0), Pnt::new(-3.0, 4.0, 0.5), Pnt::new(0.0, -2.0, 1.0)];
    for (knots, n) in [(&[0.0, 1.0, 3.0][..], 2), (&[0.0, 0.5, 2.0, 3.0][..], 3)] {
        for degree in 3..=7 {
            let mut short = curve(1, degree, knots, &poles[..n]);
            let long = curve(5, degree, knots, &poles[..n]);
            assert!(short.resolution(1.0e-3) > 0.0);
            for not_periodic in [false, true] {
                if not_periodic {
                    short.set_not_periodic();
                }
                for i in 0..=30 {
                    let u = 0.1 * f64::from(i);
                    let (a, b) = (short.d2(u).unwrap(), long.d2(u).unwrap());
                    let off = a.p.distance(&b.p) + a.d1.subtracted(&b.d1).magnitude() + a.d2.subtracted(&b.d2).magnitude();
                    assert!(off < 1.0e-10, "degree {degree}, {n} poles, u = {u}: {off:e}");
                }
            }
        }
    }
}
