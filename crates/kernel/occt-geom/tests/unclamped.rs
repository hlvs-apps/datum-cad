// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Splines whose range begins or ends inside a run of equal knots: OCCT reads beyond its arrays there (oracle/geom_curve.cpp
//! leaves them out). The port may give an error or any number, but must not panic.

use occt_geom::{BSplineCurve, Curve, GeomAdaptorCurve, GeomCurve, HCurve};
use occt_gp::Pnt;
use std::sync::Arc;

#[test]
fn a_range_that_ends_in_a_run_of_knots_gives_no_panic() {
    let mut state = 0x51u64;
    let mut random = |n: u64| {
        state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (state >> 33) % n
    };
    let (mut made, mut bad) = (0, vec![]);
    for case in 0..20000 {
        let degree = 1 + random(5) as i32;
        let n = 2 + random(5) as usize;
        let mults: Vec<i32> = (0..n).map(|i| 1 + random(if i == 0 || i == n - 1 { degree as u64 + 1 } else { degree as u64 }) as i32).collect();
        let knots: Vec<f64> = (0..n).map(|i| i as f64).collect();
        let poles = mults.iter().sum::<i32>() - degree - 1;
        if poles < 2 {
            continue;
        }
        let poles: Vec<Pnt> = (0..poles).map(|i| Pnt::new(f64::from(i), random(9) as f64, random(9) as f64)).collect();
        let Ok(c) = BSplineCurve::new(poles, knots.clone(), mults.clone(), degree, false) else { continue };
        let (first, last) = (c.first_parameter(), c.last_parameter());
        if first >= last {
            continue;
        }
        made += 1;
        let tried = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let h: HCurve = Arc::new(Curve::BSpline(c.clone()));
            let a = GeomAdaptorCurve::new(&h);
            for k in 0..=12 {
                let u = first + (last - first) * f64::from(k) / 12.0;
                let _ = (c.d0(u), c.d1(u), c.d2(u), c.d3(u), c.dn(u, 1));
                if let Ok(a) = &a {
                    let _ = (a.d0(u), a.d1(u), a.d2(u));
                }
            }
            let _ = occt_geom::grid_eval::curve_grid_geom(&h, &[first, (first + last) / 2.0, last]);
        }));
        if tried.is_err() {
            bad.push(format!("case {case}: degree {degree}, multiplicities {mults:?}, from {first} to {last}"));
        }
    }
    assert!(bad.is_empty(), "{} of {made} curves\n{}", bad.len(), bad[..bad.len().min(8)].join("\n"));
}
