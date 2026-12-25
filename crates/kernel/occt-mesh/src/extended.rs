// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The `long double` of x86: 64 binary digits. Delabella decides on the sign of numbers of that kind, so its triangles
//! depend on the last of these digits. Only what Delabella needs: finite numbers, sums, products and comparisons.

use std::cmp::Ordering;

/// `mantissa` * 2^`exp`, where the highest bit of the mantissa is set, or 0. Rounded to even like the processor does it.
#[derive(Clone, Copy, Debug)]
pub struct F80 {
    negative: bool,
    exp: i32,
    mantissa: u64,
}

impl F80 {
    pub const ZERO: F80 = F80 { negative: false, exp: 0, mantissa: 0 };

    /// Rounds a number of up to 128 digits, with `sticky` for whether something was left out below them.
    fn round(negative: bool, exp: i32, mantissa: u128, sticky: bool) -> F80 {
        if mantissa == 0 {
            return F80::ZERO;
        }
        let shift = 64 - mantissa.leading_zeros() as i32;
        if shift <= 0 {
            return F80 { negative, exp: exp + shift, mantissa: (mantissa << -shift) as u64 };
        }
        let kept = (mantissa >> shift) as u64;
        let rest = mantissa & ((1 << shift) - 1);
        let half = 1u128 << (shift - 1);
        let is_up = rest > half || (rest == half && (sticky || kept & 1 == 1));
        let (mantissa, is_carry) = kept.overflowing_add(is_up as u64);
        if is_carry {
            return F80 { negative, exp: exp + shift + 1, mantissa: 1 << 63 };
        }
        F80 { negative, exp: exp + shift, mantissa }
    }
    pub fn is_zero(self) -> bool {
        self.mantissa == 0
    }
    pub fn is_positive(self) -> bool {
        !self.negative && !self.is_zero()
    }
    pub fn is_negative(self) -> bool {
        self.negative && !self.is_zero()
    }
}

impl From<f64> for F80 {
    fn from(v: f64) -> F80 {
        let bits = v.to_bits();
        let (e, m) = ((bits >> 52 & 0x7FF) as i32, bits & ((1 << 52) - 1));
        let (exp, mantissa) = if e == 0 { (-1074, m) } else { (e - 1075, m | 1 << 52) };
        F80::round(v < 0.0, exp, mantissa as u128, false)
    }
}

impl std::ops::Neg for F80 {
    type Output = F80;
    fn neg(self) -> F80 {
        F80 { negative: !self.negative, ..self }
    }
}

impl std::ops::Mul for F80 {
    type Output = F80;
    fn mul(self, o: F80) -> F80 {
        F80::round(self.negative != o.negative, self.exp + o.exp, self.mantissa as u128 * o.mantissa as u128, false)
    }
}

impl std::ops::Add for F80 {
    type Output = F80;
    fn add(self, o: F80) -> F80 {
        if self.is_zero() || o.is_zero() {
            return if self.is_zero() { o } else { self };
        }
        let (a, b) = if (self.exp, self.mantissa) >= (o.exp, o.mantissa) { (self, o) } else { (o, self) };
        // 62 digits more than the larger one has, and one to carry into.
        let (exp, wide) = (a.exp - 62, (a.mantissa as u128) << 62);
        let shift = a.exp - b.exp;
        let small = (b.mantissa as u128) << 62;
        let (low, is_cut) =
            if shift >= 127 { (0, true) } else { (small >> shift, small & ((1u128 << shift) - 1) != 0) };
        if a.negative == b.negative {
            F80::round(a.negative, exp, wide + low, is_cut)
        } else {
            // What was cut off makes the difference smaller: one less, and something below that again.
            F80::round(a.negative, exp, wide - low - is_cut as u128, is_cut)
        }
    }
}

impl std::ops::Sub for F80 {
    type Output = F80;
    fn sub(self, o: F80) -> F80 {
        self + -o
    }
}

impl PartialEq for F80 {
    fn eq(&self, o: &F80) -> bool {
        self.cmp(o) == Ordering::Equal
    }
}
impl Eq for F80 {}
impl PartialOrd for F80 {
    fn partial_cmp(&self, o: &F80) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for F80 {
    fn cmp(&self, o: &F80) -> Ordering {
        let sign = |v: &F80| v.is_positive() as i8 - v.is_negative() as i8;
        let size = |v: &F80| (v.exp, v.mantissa);
        match sign(self).cmp(&sign(o)) {
            Ordering::Equal if self.is_zero() => Ordering::Equal,
            Ordering::Equal if self.negative => size(o).cmp(&size(self)),
            Ordering::Equal => size(self).cmp(&size(o)),
            other => other,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The processor's own answer.
    #[cfg(target_arch = "x86_64")]
    fn x87(a: f64, b: f64, c: f64, d: f64) -> (u64, u16) {
        // a * b + c * d, each step in 80 bits.
        let mut out = [0u8; 16];
        unsafe {
            std::arch::asm!(
                "fld qword ptr [{a}]", "fmul qword ptr [{b}]",
                "fld qword ptr [{c}]", "fmul qword ptr [{d}]",
                "faddp st(1), st", "fstp tbyte ptr [{o}]",
                a = in(reg) &a, b = in(reg) &b, c = in(reg) &c, d = in(reg) &d, o = in(reg) &mut out,
                out("st(0)") _, out("st(1)") _, out("st(2)") _, out("st(3)") _, out("st(4)") _, out("st(5)") _,
                out("st(6)") _, out("st(7)") _,
            );
        }
        (u64::from_le_bytes(out[..8].try_into().unwrap()), u16::from_le_bytes([out[8], out[9]]))
    }

    #[cfg(target_arch = "x86_64")]
    #[test]
    fn it_rounds_like_the_processor() {
        let mut s = 1u64;
        let mut next = || {
            s = s.wrapping_mul(0x5851_F42D_4C95_7F2D).wrapping_add(0x1405_7B7E_F767_814F);
            let z = (s ^ (s >> 33)).wrapping_mul(0xFF51_AFD7_ED55_8CCD);
            let v = ((z >> 11) as f64 / (1u64 << 53) as f64 - 0.5) * 2f64.powi((z % 90) as i32 - 45);
            // Many numbers with few digits, whose sums end halfway between two.
            if z & 0x700 == 0 { (v * 8.0).round() / 8.0 } else { v }
        };
        for i in 0..400_000 {
            let (a, b, mut c, d) = (next(), next(), next(), next());
            if i % 5 == 0 && d != 0.0 {
                c = -a * b / d * (1.0 + 2f64.powi(-(i % 53)));
            }
            let ours = F80::from(a) * F80::from(b) + F80::from(c) * F80::from(d);
            let (mantissa, sign_exp) = x87(a, b, c, d);
            assert_eq!(ours.mantissa, mantissa, "{a:e} {b:e} {c:e} {d:e}");
            if mantissa != 0 {
                assert_eq!((ours.negative as u16) << 15 | (ours.exp + 16383 + 63) as u16, sign_exp);
            }
        }
    }

    #[test]
    fn it_compares() {
        let v = [-3.0, -1.5, 0.0, 1e-300, 2.0].map(F80::from);
        assert!(v.windows(2).all(|w| w[0] < w[1] && -w[0] > -w[1]));
        assert!(F80::from(0.0) == -F80::from(0.0) && (v[4] - v[4]).is_zero());
    }
}
