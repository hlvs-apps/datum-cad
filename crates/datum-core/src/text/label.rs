//! How `label` prints a number: with its unit, at most three decimals, rounded as a reader rounds.

use crate::ast::{BinOp, Expr};
use crate::span::Span;
use crate::units::{Dimension, Quantity};

/// The most decimals a label shows.
const DECIMALS: usize = 3;

/// A value this little below a half is the half: `100.0005 - 100` is `0.00049999999999` in
/// floating-point arithmetic, and a reader rounds `0.0005`.
const HALF_SLACK: f64 = 1e-9;

/// A quantity as a label prints it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Printed {
    /// `8mm`, `20°`, `0.3`.
    pub text: String,
    /// Whether the value is not zero and still prints as `0`.
    pub vanished: bool,
}

/// The value of `q` in the unit a label prints it in, and that unit; `None` for a dimension a label
/// does not print.
fn in_unit(q: Quantity) -> Option<(f64, &'static str)> {
    match q.dim {
        Dimension::Length => Some((q.value, "mm")),
        Dimension::Angle => Some((q.value.to_degrees(), "°")),
        Dimension::Count | Dimension::Dimensionless => Some((q.value, "")),
        _ => None,
    }
}

/// `q` as a label prints it; `None` for a dimension a label does not print.
pub fn print(q: Quantity) -> Option<Printed> {
    let (value, unit) = in_unit(q)?;
    let number = decimal(value);
    Some(Printed {
        vanished: value != 0.0 && number == "0",
        text: number + unit,
    })
}

/// `v` with at most [`DECIMALS`] decimals: a half rounds away from zero, trailing zeros are dropped,
/// a zero has no sign.
fn decimal(v: f64) -> String {
    let digits = format!("{:.*}", DECIMALS, v.abs() + HALF_SLACK);
    let digits = digits.trim_end_matches('0').trim_end_matches('.');
    let sign = if v < 0.0 && digits != "0" { "-" } else { "" };
    format!("{sign}{digits}")
}

/// `q` with its first digits, however small it is: `0.0002mm`, `5.5e-17mm`.
pub fn in_full(q: Quantity) -> String {
    let (value, unit) = in_unit(q).unwrap_or((q.value, ""));
    let short = format!("{value:.5e}").parse().unwrap_or(value);
    if value != 0.0 && value.abs() < 1e-6 {
        format!("{short:e}{unit}")
    } else {
        format!("{short}{unit}")
    }
}

/// The unit a value that vanished is divided by to print it in a smaller one; of each of those, how
/// many make that unit, and its name.
fn smaller_units(dim: Dimension) -> (Option<&'static str>, &'static [(i64, &'static str)]) {
    match dim {
        Dimension::Length => (
            Some("mm"),
            &[(1_000, "µm"), (1_000_000, "nm"), (1_000_000_000, "pm")],
        ),
        Dimension::Angle => (Some("deg"), &[(3_600, "arcsec"), (3_600_000, "mas")]),
        _ => (None, &[(1_000_000, "ppm"), (1_000_000_000, "ppb")]),
    }
}

/// What the argument `arg`, which comes to `q`, tells the size of: `x` where it is `x / 25.4mm`, else
/// itself. `None` for a number that is divided by something else that may be a unit.
fn measured(arg: &Expr, q: Quantity) -> Option<(&Expr, Quantity)> {
    if !q.dim.is_scalar_like() {
        return Some((arg, q));
    }
    // What a literal with a unit stands for.
    let unit = |e: &Expr| match e {
        Expr::Number { value, unit, .. } if !unit.is_empty() => {
            crate::units::quantity_from_literal(*value, unit).ok()
        }
        _ => None,
    };
    if let Expr::Binary {
        op: BinOp::Div,
        lhs,
        rhs,
        ..
    } = arg
    {
        let by = unit(rhs).filter(|by| smaller_units(by.dim).0.is_some());
        if let Some(by) = by {
            return Some((lhs, Quantity::new(q.value * by.value, by.dim)));
        }
    }
    let mut may_count_a_unit = false;
    crate::ast::walk::shared::expr(arg, &mut |e| {
        if let Expr::Binary {
            op: BinOp::Div,
            rhs,
            ..
        } = e
        {
            let number = matches!(rhs.as_ref(), Expr::Int { .. } | Expr::Number { .. });
            may_count_a_unit |= !number || unit(rhs).is_some();
        }
        matches!(e, Expr::Binary { .. } | Expr::Unary { .. })
    });
    (!may_count_a_unit).then_some((arg, q))
}

/// How to show the value `q` of the argument `arg` of a `label`, which vanished.
pub fn advice(arg: &Expr, q: Quantity) -> String {
    let Some((of, q)) = measured(arg, q) else {
        return "print it in a smaller unit, as `label(x / 1mm * 1000, \"µm\")` prints a length"
            .to_string();
    };
    match in_smaller_unit(of, q) {
        Some(call) => format!("print it in a smaller unit, `{call}`"),
        None => "no unit is small enough for it (a sum that should be zero leaves such a rest)"
            .to_string(),
    }
}

/// The `label` call that shows the value `q` of `arg` in a smaller unit; `None` when it is too small
/// for all of them.
fn in_smaller_unit(arg: &Expr, q: Quantity) -> Option<String> {
    let (value, _) = in_unit(q)?;
    let (unit, smaller) = smaller_units(q.dim);
    let (factor, name) = smaller
        .iter()
        .find(|(factor, _)| value.abs() * *factor as f64 >= 0.001)?;
    let at = Span::new(0, 0);
    let binary = |op, lhs, rhs| Expr::Binary {
        op,
        lhs: Box::new(lhs),
        rhs: Box::new(rhs),
        span: at,
    };
    let bare = match unit {
        Some(unit) => {
            let one = Expr::Number {
                value: 1.0,
                unit: unit.to_string(),
                span: at,
            };
            binary(BinOp::Div, arg.clone(), one)
        }
        None => arg.clone(),
    };
    let times = Expr::Int {
        value: *factor,
        span: at,
    };
    let number = crate::pretty::format_expr(&binary(BinOp::Mul, bare, times));
    Some(format!("label({number}, \"{name}\")"))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn printed(value: f64, dim: Dimension) -> String {
        print(Quantity::new(value, dim)).expect("prints").text
    }

    #[test]
    fn units_zeros_and_signs() {
        let mm = |v| printed(v, Dimension::Length);
        assert_eq!(mm(8.0), "8mm");
        assert_eq!(mm(0.0), "0mm");
        assert_eq!(mm(-0.0), "0mm");
        assert_eq!(mm(-0.0002), "0mm");
        assert_eq!(mm(-8.25), "-8.25mm");
        assert_eq!(mm(100.0), "100mm");
        assert_eq!(mm(0.1 + 0.2), "0.3mm");
        assert_eq!(mm(9.9996), "10mm");
        assert_eq!(mm(-0.9995), "-1mm");
        let deg = |v: f64| printed(v.to_radians(), Dimension::Angle);
        assert_eq!(deg(20.0), "20°");
        assert_eq!(deg(22.5), "22.5°");
        assert_eq!(deg(-120.0), "-120°");
        assert_eq!(printed(6.0, Dimension::Count), "6");
        assert_eq!(printed(1.0 / 3.0, Dimension::Dimensionless), "0.333");
        assert_eq!(printed(1e15, Dimension::Count), "1000000000000000");
        assert_eq!(print(Quantity::new(1.0, Dimension::Force)), None);
        assert_eq!(print(Quantity::new(1.0, Dimension::Area)), None);
    }

    #[test]
    fn a_half_rounds_away_from_zero_through_the_noise_of_the_arithmetic() {
        // Binary halves, decimal halves just below and above their double, and a difference.
        for (v, want) in [
            (0.0625, "0.063"),
            (0.0005, "0.001"),
            (1.0005, "1.001"),
            (2.0015, "2.002"),
            (100.0005 - 100.0, "0.001"),
            (100.0004 - 100.0, "0"),
            (0.00049999, "0"),
            (-1.0005, "-1.001"),
        ] {
            assert_eq!(decimal(v), want, "{v:?}");
        }
    }

    /// `n` / 10^8 with three decimals, a half away from zero, in whole numbers only.
    fn exact(n: i64) -> String {
        let thousandths = (n.abs() + 50_000) / 100_000;
        let sign = if n < 0 && thousandths > 0 { "-" } else { "" };
        let text = format!("{sign}{}.{:03}", thousandths / 1000, thousandths % 1000);
        text.trim_end_matches('0').trim_end_matches('.').to_string()
    }

    #[test]
    fn random_decimals_round_like_whole_number_arithmetic() {
        let mut state = 0x9e37_79b9_7f4a_7c15_u64;
        let mut random = |below: i64| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state % below as u64) as i64
        };
        for round in 0..200_000 {
            // Up to 100 m in steps of 1e-8 mm; every second value lies on or beside a half.
            let mut n = random(10_i64.pow(8 + (round % 6) as u32));
            if round % 2 == 0 {
                n = n / 100_000 * 100_000 + 50_000 + random(3) - 1;
            }
            if random(2) == 0 {
                n = -n;
            }
            let written: f64 = format!("{n}e-8").parse().expect("a number");
            assert_eq!(decimal(written), exact(n), "{n}e-8");
            // The same value as a sum and as a product, each with the noise of its arithmetic.
            let part = random(10_i64.pow(12)) as f64 / 1e8;
            assert_eq!(
                decimal((written - part) + part),
                exact(n),
                "{n}e-8 as a sum"
            );
            assert_eq!(
                decimal(written / 7.0 * 7.0),
                exact(n),
                "{n}e-8 as a product"
            );
        }
    }

    #[test]
    fn only_a_value_that_is_not_zero_vanishes() {
        let vanished = |v, dim| print(Quantity::new(v, dim)).expect("prints").vanished;
        assert!(vanished(0.0002, Dimension::Length));
        assert!(vanished(-0.0004, Dimension::Dimensionless));
        assert!(vanished(1e-300, Dimension::Length));
        assert!(!vanished(0.0, Dimension::Length));
        assert!(!vanished(-0.0, Dimension::Angle));
        assert!(!vanished(0.0005, Dimension::Length));
    }
}
