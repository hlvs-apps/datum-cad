// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! B-splines and parameters as a damaged file can hold them: knots and ranges that are very large, at infinity or no number.
//! An error is right for these, and so is any curve; OCCT reads past the ends of its arrays.

use occt_geom::BSplineCurve;
use occt_gp::Pnt;

struct Random(u64);

impl Random {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn one_of<T: Copy>(&mut self, of: &[T]) -> T {
        of[(self.next() * of.len() as f64) as usize]
    }
}

const ODD: [f64; 11] = [1e300, 1e-300, 1e15, 1e10, 1e-9, 1e-15, f64::MAX, f64::INFINITY, f64::NAN, -1e300, 1e308];

#[test]
fn a_part_of_an_odd_curve_is_an_error_or_a_curve() {
    let mut r = Random(7);
    let (mut made, mut parts) = (0, 0);
    for _ in 0..100_000 {
        let degree = 1 + (r.next() * 5.0) as i32;
        let is_periodic = r.next() < 0.5;
        let nb = 2 + (r.next() * 6.0) as usize;
        let mut knots: Vec<f64> = (0..nb).map(|k| k as f64).collect();
        let at = (r.next() * nb as f64) as usize;
        match (r.next() * 6.0) as usize {
            0 | 1 => knots[nb - 1] = r.one_of(&ODD),
            2 => knots[0] = -r.one_of(&ODD),
            3 => knots[at] = r.one_of(&ODD),
            _ => {}
        }
        let mut mults: Vec<i32> = (0..nb).map(|_| 1 + (r.next() * degree as f64) as i32).collect();
        let end = if is_periodic { mults[0] } else { degree + 1 };
        (mults[0], mults[nb - 1]) = (end, end);
        let poles = (0..mults.iter().sum::<i32>() - end).map(|_| Pnt::new(r.next(), r.next(), r.next())).collect();
        let Ok(curve) = BSplineCurve::new(poles, knots.clone(), mults, degree, is_periodic) else { continue };
        made += 1;
        let mut parameter = || match (r.next() * 10.0) as usize {
            0 | 1 => r.one_of(&ODD),
            2 => r.one_of(&knots),
            _ => knots[0] + r.next() * (knots[nb - 1] - knots[0]),
        };
        let (from, to) = (parameter(), parameter());
        for tolerance in [0.0, 1e-7] {
            parts += curve.clone().segment(from, to, tolerance).is_ok() as usize;
            let _ = curve.clone().insert_knots(&[from], &[1], tolerance, true);
        }
    }
    assert!(made > 50_000 && parts > 40_000, "{made} curves, {parts} parts");
}
