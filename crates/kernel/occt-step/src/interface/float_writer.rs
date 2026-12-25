// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Interface_FloatWriter`: how a number is written.

use std::io::Write;

/// `Convert` with the formats of a STEP file, `%14.12E` and, from 0.1 up to 1000, `%14.12f`, without the zeros at the end
/// and without `E+00`. A number with a sign and three digits before the point loses its last two digits, as in OCCT.
/// Returns how much of `text` is used.
pub(crate) fn write_real(val: f64, text: &mut [u8; 32]) -> usize {
    // One more than the longest text there is: what lies behind it counts as the end of a string of C.
    text.fill(0);
    let mut rest = &mut text[..];
    let written = if (0.1..1000.).contains(&val) || (val <= -0.1 && val > -1000.) {
        write!(rest, "{val:.12}")
    } else if val.is_finite() {
        // Rust writes 1.5e-7 where C writes 1.5E-07.
        let mut digits = [0u8; 32];
        let mut d = &mut digits[..];
        let _ = write!(d, "{val:.12e}");
        let len = 32 - d.len();
        let e = digits[..len].iter().position(|&b| b == b'e').unwrap_or(len);
        let (sign, exponent) = match digits.get(e + 1) {
            Some(b'-') => (b'-', &digits[e + 2..len]),
            _ => (b'+', digits.get(e + 1..len).unwrap_or(&[])),
        };
        let zero: &[u8] = if exponent.len() < 2 { b"0" } else { b"" };
        [&digits[..e], b"E", &[sign], zero, exponent].iter().try_for_each(|part| rest.write_all(part))
    } else {
        let name = match val {
            _ if val.is_nan() => "NAN",
            _ if val > 0. => "INF",
            _ => "-INF",
        };
        write!(rest, "{name:>14}")
    };
    // 32 bytes hold every number of these formats.
    debug_assert!(written.is_ok());
    let mut exponent = [0u8; 5];
    let mut end = 0;
    for i in 0..16 {
        end = i;
        if text[i] == b'E' {
            exponent = [b'E', text[i + 1], text[i + 2], text[i + 3], text[i + 4]];
            if exponent == *b"E+00\0" {
                exponent[0] = 0;
            }
            text[i] = 0;
        }
        if text[i] == 0 {
            break;
        }
    }
    let mut last = 0;
    for j in (0..end).rev() {
        last = j;
        if text[j] != b'0' {
            break;
        }
    }
    text[last + 1..last + 6].copy_from_slice(&exponent);
    text[last + 6] = 0;
    text.iter().position(|&b| b == 0).unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::write_real;

    #[test]
    fn numbers() {
        // What `Interface_FloatWriter(12)` writes for them.
        for (val, text) in [
            (0., "0."),
            (1., "1."),
            (-1., "-1."),
            (0.1, "0.1"),
            (999.999, "999.999"),
            (1000., "1.E+03"),
            (1e-7, "1.E-07"),
            (1.0 / 3.0, "0.333333333333"),
            (-123.123456789012, "-123.123456789"),
            (123.123456789012, "123.12345678901"),
            (1.5e100, "1.5E+100"),
            (-2.5e-3, "-2.5E-03"),
            (100., "100."),
        ] {
            let mut b = [0; 32];
            let n = write_real(val, &mut b);
            assert_eq!(std::str::from_utf8(&b[..n]).unwrap(), text);
        }
    }
}
