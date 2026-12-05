//! Physical dimensions and unit handling: a GENERAL DIMENSIONAL ALGEBRA.
//!
//! Every numeric value is an `f64` magnitude in canonical base units plus a
//! [`Dimension`] tag (NOT the `uom` crate). Unit *suffixes* in source (`mm`, `deg`,
//! `rad`, `N`, `kN`, `MPa`, `GPa`) are parsed by the lexer and interpreted here into
//! a canonical [`Quantity`] (one table, [`UNIT_SUFFIXES`]).
//!
//! # Dimensions are exponent vectors
//!
//! A [`Dimension`] is a fixed-size exponent vector over four BASE dimensions —
//! mass, length, time, angle (`[i8; 4]`, deterministic, no map) — plus a `Count`
//! flag. `Force` is `mass·length·time⁻²`, `Stress` is `mass·length⁻¹·time⁻²`, `Area`
//! is `length²`, and so on: products and quotients of dimensions are computed, not
//! looked up, so `N/mm²` IS `MPa` and `N*mm` IS a torque. Angle is a base dimension
//! of its own (datum never silently drops radians), so `Length + Angle` stays the
//! dimension error it always was.
//!
//! # Canonical units (the runtime contract)
//!
//! Every [`Quantity::value`] is stored in the consistent **mm–t–s** system, so
//! downstream code (geometry, FEM) can rely on the magnitudes without conversion:
//!
//! | base / derived | canonical unit | note |
//! |---|---|---|
//! | Length | mm | |
//! | Mass | t (tonne = 1000 kg) | chosen so that 1 t·mm/s² = 1 N exactly |
//! | Time | s | |
//! | Angle | rad | `deg` literals convert ×π/180 |
//! | Force | N | `kN` literals convert ×1000 |
//! | Stress | MPa (= N/mm²) | `GPa` literals convert ×1000 |
//! | Torque | N·mm | |
//! | Area / Volume | mm² / mm³ | |
//! | Stiffness | N/mm | |
//! | RotationalStiffness | N·mm/rad | no literal suffix |
//! | Density | t/mm³ | 1 g/cm³ = 1e-9 t/mm³ |
//!
//! # Algebra rules
//!
//! - `+`, `-` and comparisons need equal dimensions (`Count` and `Dimensionless`
//!   form ONE additive group, collapsing to `Count`). `2.0mm + 20deg` is an error.
//! - `*`: a scalar-like operand (`Count` / `Dimensionless`) preserves the other
//!   operand's dimension (`Length * Count -> Length`); two scalar-likes give
//!   `Count`; two dimensioned operands ADD exponents (`Length * Length -> Area`,
//!   `Force * Length -> Torque`).
//! - `/`: `X / scalar -> X`; `scalar / scalar -> Count`; otherwise exponents
//!   SUBTRACT (`Force / Area -> Stress`, `Count / Length -> 1/mm`).
//! - A dimensioned result whose exponents all cancel is `Dimensionless` — a pure
//!   ratio, distinct from `Count` (`Length / Length`, `Stress / Stress`).
//! - Exponents are bounded by [`MAX_EXPONENT`]; a product beyond it is an error
//!   (checked arithmetic, never a wrap or panic).
//!
//! `Count` vs `Dimensionless`: `Count` is the dimension of a bare integer (a tooth
//! count) and of a bare unit-less real used as a multiplier. `Dimensionless` is the
//! dimension that *results* from cancelling a dimension against itself. Keeping
//! them distinct lets the checker accept `module * teeth` (Count) while still naming
//! the ratio produced by division; the two remain mutually assignable.
//!
//! # Names and spellings
//!
//! A dimension in the [named table](Dimension::named) displays as its type name
//! (`Length`, `Force`, `Stress`, …), which is also writable as a type annotation.
//! Any other dimension displays as its canonical unit spelling built from `N`, `t`,
//! `mm`, `s`, `rad` with `·` products, Unicode superscript exponents and one `/`
//! (`1/mm`, `mm/s²`, `1/(mm·rad)`) — see [`Dimension::type_name`].
//! `RotationalStiffness` keeps the historical `N·mm/rad` spelling in reports.

use std::borrow::Cow;
use std::fmt;

/// How many BASE dimensions a [`Dimension`] exponent vector spans.
pub const BASE_DIMENSIONS: usize = 4;
/// Index of the MASS exponent (canonical unit: tonne, `t`).
pub const MASS: usize = 0;
/// Index of the LENGTH exponent (canonical unit: millimetre, `mm`).
pub const LENGTH: usize = 1;
/// Index of the TIME exponent (canonical unit: second, `s`).
pub const TIME: usize = 2;
/// Index of the ANGLE exponent (canonical unit: radian, `rad`).
pub const ANGLE: usize = 3;

/// The largest magnitude a single base exponent may reach. A product or quotient
/// that would exceed it is rejected (a dimension error), so exponent arithmetic is
/// total: no wrap, no panic, however long a `mm * mm * …` chain gets.
pub const MAX_EXPONENT: i8 = 64;

/// A physical dimension: an exponent vector over the four base dimensions (mass,
/// length, time, angle — see [`MASS`], [`LENGTH`], [`TIME`], [`ANGLE`]) plus a
/// `Count` flag that is only ever set on the all-zero vector.
///
/// The familiar dimensions are associated constants spelled like the source type
/// names (`Dimension::Length`, `Dimension::Force`, …) so they read — and match in
/// patterns — exactly like the closed enum this type replaced. A `match` over a
/// `Dimension` therefore needs a wildcard arm.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Dimension {
    exps: [i8; BASE_DIMENSIONS],
    count: bool,
}

/// STANDARD GRAVITY `g₀` (B14): exactly 9.80665 m/s² (CGPM 1901, ISO 80000-3), in the
/// canonical units — 9806.65 mm/s², so `mass × g₀` is a `Force` in N (t·mm/s² = N).
pub const STANDARD_GRAVITY: f64 = 9806.65;

/// The dimension of an acceleration, `mm/s²` (a derived dimension: not writable as an
/// annotation).
pub const ACCELERATION: Dimension = Dimension::from_exponents(0, 1, -2, 0);

/// One row of the named-dimension table: the dimension, its type name (also its
/// source annotation) and its canonical unit spelling.
struct Named {
    dim: Dimension,
    name: &'static str,
    unit: &'static str,
}

/// The NAMED dimensions, in display order. Every name here is also a writable type
/// annotation ([`Dimension::from_type_name`]); every other dimension displays as its
/// computed unit spelling. One table, scanned linearly (deterministic).
#[rustfmt::skip]
const NAMED: [Named; 14] = [
    Named { dim: Dimension::Length, name: "Length", unit: "mm" },
    Named { dim: Dimension::Angle, name: "Angle", unit: "rad" },
    Named { dim: Dimension::Count, name: "Count", unit: "(count)" },
    Named { dim: Dimension::Dimensionless, name: "Dimensionless", unit: "(ratio)" },
    Named { dim: Dimension::Area, name: "Area", unit: "mm²" },
    Named { dim: Dimension::Volume, name: "Volume", unit: "mm³" },
    Named { dim: Dimension::Mass, name: "Mass", unit: "t" },
    Named { dim: Dimension::Time, name: "Time", unit: "s" },
    Named { dim: Dimension::Force, name: "Force", unit: "N" },
    Named { dim: Dimension::Stress, name: "Stress", unit: "MPa" },
    Named { dim: Dimension::Torque, name: "Torque", unit: "N·mm" },
    Named { dim: Dimension::Stiffness, name: "Stiffness", unit: "N/mm" },
    Named { dim: Dimension::Density, name: "Density", unit: "t/mm³" },
    Named { dim: Dimension::RotationalStiffness, name: "RotationalStiffness", unit: "N·mm/rad" },
];

// The constants deliberately keep the CamelCase spelling of the enum they replace
// (and of the source type names), so every `Dimension::Length` in the workspace —
// expressions and patterns alike — keeps compiling unchanged.
#[allow(non_upper_case_globals)]
impl Dimension {
    /// `mm`.
    pub const Length: Dimension = Dimension::from_exponents(0, 1, 0, 0);
    /// `rad` (`deg` literals are converted).
    pub const Angle: Dimension = Dimension::from_exponents(0, 0, 0, 1);
    /// A bare integer / unit-less multiplier: preserves the other operand's
    /// dimension under `*` and `/`.
    pub const Count: Dimension = Dimension {
        exps: [0; BASE_DIMENSIONS],
        count: true,
    };
    /// A pure, unit-less ratio — the result of a dimension cancelling against
    /// itself (`Length / Length`). Distinct from (but assignable to) `Count`.
    pub const Dimensionless: Dimension = Dimension::from_exponents(0, 0, 0, 0);
    /// `mm²`.
    pub const Area: Dimension = Dimension::from_exponents(0, 2, 0, 0);
    /// `mm³`.
    pub const Volume: Dimension = Dimension::from_exponents(0, 3, 0, 0);
    /// `t` (tonne) — the mass unit that makes the mm–t–s system consistent.
    pub const Mass: Dimension = Dimension::from_exponents(1, 0, 0, 0);
    /// `s`.
    pub const Time: Dimension = Dimension::from_exponents(0, 0, 1, 0);
    /// `N` = t·mm/s².
    pub const Force: Dimension = Dimension::from_exponents(1, 1, -2, 0);
    /// `MPa` = N/mm² (stress and pressure).
    pub const Stress: Dimension = Dimension::from_exponents(1, -1, -2, 0);
    /// `N·mm` (torque; energy shares the dimension).
    pub const Torque: Dimension = Dimension::from_exponents(1, 2, -2, 0);
    /// `N/mm` (a linear spring rate).
    pub const Stiffness: Dimension = Dimension::from_exponents(1, 0, -2, 0);
    /// `N·mm/rad` (a torsional spring rate).
    pub const RotationalStiffness: Dimension = Dimension::from_exponents(1, 2, -2, -1);
    /// `t/mm³`.
    pub const Density: Dimension = Dimension::from_exponents(1, -3, 0, 0);
}

impl Dimension {
    /// The (non-`Count`) dimension `mass^m · length^l · time^t · angle^a`. The
    /// all-zero vector is [`Dimension::Dimensionless`].
    pub const fn from_exponents(mass: i8, length: i8, time: i8, angle: i8) -> Dimension {
        Dimension {
            exps: [mass, length, time, angle],
            count: false,
        }
    }

    /// The exponent vector, indexed by [`MASS`], [`LENGTH`], [`TIME`], [`ANGLE`].
    pub fn exponents(self) -> [i8; BASE_DIMENSIONS] {
        self.exps
    }

    /// The row of the named table for this dimension, if any.
    fn named_row(self) -> Option<&'static Named> {
        NAMED.iter().find(|n| n.dim == self)
    }

    /// The type name of a NAMED dimension (`Length`, `Force`, `Stress`, …), or
    /// `None` for an anonymous derived dimension (`mm/rad`).
    pub fn named(self) -> Option<&'static str> {
        self.named_row().map(|n| n.name)
    }

    /// The dimension a type-annotation name denotes (`"Force"` -> `Force`), for
    /// every named dimension. `None` for any other name.
    pub fn from_type_name(name: &str) -> Option<Dimension> {
        NAMED.iter().find(|n| n.name == name).map(|n| n.dim)
    }

    /// The type names of every named dimension, in table order (for docs/tests).
    pub fn named_type_names() -> impl Iterator<Item = &'static str> {
        NAMED.iter().map(|n| n.name)
    }

    /// The canonical unit of this dimension's runtime magnitude, for diagnostics:
    /// `mm`, `rad`, `N`, `MPa`, `N·mm`, `mm²`, `(count)`, `(ratio)`, or the
    /// computed spelling of an anonymous dimension (`mm/rad`).
    pub fn canonical_unit(self) -> Cow<'static, str> {
        match self.named_row() {
            Some(n) => Cow::Borrowed(n.unit),
            None => Cow::Owned(self.spelling()),
        }
    }

    /// Human-readable name for diagnostics: the type name of a named dimension
    /// (matching the source annotation), else the canonical unit spelling of the
    /// anonymous dimension (`1/mm`, `mm·rad`). Rotational stiffness retains its
    /// established display spelling `N·mm/rad`.
    pub fn type_name(self) -> Cow<'static, str> {
        if self == Self::RotationalStiffness {
            return self.canonical_unit();
        }
        match self.named_row() {
            Some(n) => Cow::Borrowed(n.name),
            None => Cow::Owned(self.spelling()),
        }
    }

    /// The canonical unit spelling of an arbitrary dimension: a force factor `N^k`
    /// is pulled out when the mass and time exponents allow it (`t^k·s^-2k`), the
    /// remaining base units follow in the order `t`, `mm`, `s`, `rad`; positive
    /// exponents form the numerator (`1` when empty), negative ones a single
    /// denominator (parenthesised when it has several factors).
    fn spelling(self) -> String {
        let [mut m, mut l, mut t, a] = self.exps.map(i32::from);
        let mut factors: Vec<(&str, i32)> = Vec::with_capacity(5);
        if m != 0 && t == -2 * m {
            factors.push(("N", m));
            l -= m;
            t = 0;
            m = 0;
        }
        factors.extend([("t", m), ("mm", l), ("s", t), ("rad", a)]);
        let join = |sign: i32| -> Vec<String> {
            factors
                .iter()
                .filter(|(_, e)| e.signum() == sign)
                .map(|(sym, e)| format!("{sym}{}", superscript(e.abs())))
                .collect()
        };
        let num = join(1);
        let den = join(-1);
        let num = if num.is_empty() {
            "1".to_string()
        } else {
            num.join("·")
        };
        match den.len() {
            0 => num,
            1 => format!("{num}/{}", den[0]),
            _ => format!("{num}/({})", den.join("·")),
        }
    }

    /// Whether this dimension behaves as a dimensionless scalar (a count or a
    /// pure ratio). Such operands multiply/divide *into* a dimensioned operand
    /// without changing its dimension.
    pub fn is_scalar_like(self) -> bool {
        self.exps == [0; BASE_DIMENSIONS]
    }

    /// Combine two dimensions under addition or subtraction. Both operands must
    /// share a dimension; otherwise this is a dimension mismatch and the result
    /// is `None` (the caller turns it into a localized diagnostic).
    ///
    /// `Count` and `Dimensionless` are treated as the same additive group (both
    /// are unit-less scalars), so `1 + 0.5ratio` is permitted; everything else
    /// must match exactly. This is the rule that flags `2.0mm + 20deg`.
    pub fn add_sub(self, other: Dimension) -> Option<Dimension> {
        if self == other {
            return Some(self);
        }
        if self.is_scalar_like() && other.is_scalar_like() {
            // Adding a pure ratio to a count (or vice versa) stays unit-less. We
            // collapse to `Count` so bare-number arithmetic keeps the friendlier
            // `Count` name the reference program uses.
            return Some(Dimension::Count);
        }
        None
    }

    /// Combine two dimensions under multiplication.
    ///
    /// A scalar-like operand (`Count`/`Dimensionless`) preserves the other
    /// operand's dimension: `Length * Count -> Length`, `Count * Angle -> Angle`.
    /// Two scalar-likes yield `Count`. Two dimensioned operands add exponents
    /// (`Length * Length -> Area`, `Force * Length -> Torque`); a result whose
    /// exponents cancel is `Dimensionless`. `None` only when an exponent would
    /// exceed [`MAX_EXPONENT`].
    ///
    /// Named `combine_mul` (not `mul`) to avoid shadowing `std::ops::Mul`.
    pub fn combine_mul(self, other: Dimension) -> Option<Dimension> {
        match (self.is_scalar_like(), other.is_scalar_like()) {
            (true, true) => Some(Dimension::Count),
            (false, true) => Some(self),
            (true, false) => Some(other),
            (false, false) => self.zip_exps(other, |a, b| a + b),
        }
    }

    /// Combine two dimensions under division.
    ///
    /// - `X / scalar -> X` (dividing by a count/ratio preserves the dimension).
    /// - `scalar / scalar -> Count`.
    /// - otherwise exponents subtract: `X / X -> Dimensionless` (like dimensions
    ///   cancel to a pure ratio), `Force / Area -> Stress`, `Count / Length -> 1/mm`.
    ///
    /// `None` only when an exponent would exceed [`MAX_EXPONENT`].
    ///
    /// Named `combine_div` (not `div`) to avoid shadowing `std::ops::Div`.
    pub fn combine_div(self, other: Dimension) -> Option<Dimension> {
        match (self.is_scalar_like(), other.is_scalar_like()) {
            (true, true) => Some(Dimension::Count),
            (false, true) => Some(self),
            _ => self.zip_exps(other, |a, b| a - b),
        }
    }

    /// The square root of this dimension: a scalar-like operand gives
    /// `Dimensionless`; a dimension whose exponents are all even halves them
    /// (`Area -> Length`, `mm⁴ -> Area`); anything else (`Length`, `Force`) has no
    /// square root in datum (`None`).
    pub fn sqrt(self) -> Option<Dimension> {
        if self.is_scalar_like() {
            return Some(Dimension::Dimensionless);
        }
        if self.exps.iter().any(|e| e % 2 != 0) {
            return None;
        }
        Some(Dimension {
            exps: self.exps.map(|e| e / 2),
            count: false,
        })
    }

    /// Combine two exponent vectors element-wise (in `i16`, so the sum/difference
    /// of two in-range exponents never overflows), rejecting any result beyond
    /// [`MAX_EXPONENT`]. The result is never `Count` (an all-zero result is the
    /// cancelled ratio, `Dimensionless`).
    fn zip_exps(self, other: Dimension, f: impl Fn(i16, i16) -> i16) -> Option<Dimension> {
        let mut exps = [0i8; BASE_DIMENSIONS];
        for (i, e) in exps.iter_mut().enumerate() {
            let v = f(i16::from(self.exps[i]), i16::from(other.exps[i]));
            if v.abs() > i16::from(MAX_EXPONENT) {
                return None;
            }
            *e = i8::try_from(v).ok()?;
        }
        Some(Dimension { exps, count: false })
    }
}

/// `n` (≥ 0) as Unicode superscript digits; `1` renders as nothing.
fn superscript(n: i32) -> String {
    if n == 1 {
        return String::new();
    }
    n.to_string()
        .chars()
        .map(|c| match c {
            '0' => '⁰',
            '1' => '¹',
            '2' => '²',
            '3' => '³',
            '4' => '⁴',
            '5' => '⁵',
            '6' => '⁶',
            '7' => '⁷',
            '8' => '⁸',
            _ => '⁹',
        })
        .collect()
}

/// `Debug` prints the display name (`Length`, `Force`, `N·mm/rad`) — the same
/// rendering the closed enum's derived `Debug` produced for the four original
/// dimensions.
impl fmt::Debug for Dimension {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.type_name())
    }
}

impl fmt::Display for Dimension {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.type_name())
    }
}

/// A dimensioned scalar value: a magnitude in canonical base units plus its
/// dimension. This is the runtime value of every numeric expression in the
/// evaluator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quantity {
    /// Magnitude in canonical base units of the mm–t–s system (mm for Length,
    /// rad for Angle, N for Force, MPa for Stress, N·mm for Torque, the raw number
    /// for Count/Dimensionless — see the module docs).
    pub value: f64,
    pub dim: Dimension,
}

impl Quantity {
    pub fn new(value: f64, dim: Dimension) -> Self {
        Quantity { value, dim }
    }

    /// A `Length` in millimetres.
    pub fn mm(value: f64) -> Self {
        Quantity::new(value, Dimension::Length)
    }

    /// An `Angle` from radians.
    pub fn rad(value: f64) -> Self {
        Quantity::new(value, Dimension::Angle)
    }

    /// A `Count`.
    pub fn count(value: f64) -> Self {
        Quantity::new(value, Dimension::Count)
    }

    /// A pure, unit-less ratio.
    pub fn ratio(value: f64) -> Self {
        Quantity::new(value, Dimension::Dimensionless)
    }

    /// A `Force` in newtons.
    pub fn newton(value: f64) -> Self {
        Quantity::new(value, Dimension::Force)
    }

    /// A `Stress` in MPa (N/mm²).
    pub fn mpa(value: f64) -> Self {
        Quantity::new(value, Dimension::Stress)
    }

    /// Checked addition: both operands must share a dimension. Returns `Err`
    /// (with a ready-made message) on a dimension mismatch — never a panic. This
    /// is the value-level counterpart of [`Dimension::add_sub`]; the evaluator
    /// uses it so runtime arithmetic stays as dimension-safe as the type check.
    pub fn checked_add(self, other: Quantity) -> Result<Quantity, UnitError> {
        match self.dim.add_sub(other.dim) {
            Some(dim) => finite(self.value + other.value, dim),
            None => Err(UnitError::mismatch("add", self.dim, other.dim)),
        }
    }

    /// Checked subtraction (same rules as [`Quantity::checked_add`]).
    pub fn checked_sub(self, other: Quantity) -> Result<Quantity, UnitError> {
        match self.dim.add_sub(other.dim) {
            Some(dim) => finite(self.value - other.value, dim),
            None => Err(UnitError::mismatch("subtract", self.dim, other.dim)),
        }
    }

    /// Checked multiplication: combines dimensions per [`Dimension::combine_mul`]
    /// (`Length * Count -> Length`, `Length * Length -> Area`). Only an exponent
    /// beyond [`MAX_EXPONENT`] is a dimension `Err`.
    ///
    /// An overflowing product (two large finite magnitudes whose product is no
    /// longer representable) is rejected as a non-finite result rather than
    /// returned as `Ok(inf)`, mirroring how [`Quantity::checked_div`] rejects a
    /// zero divisor — so the IR's invariant that every dimensioned value is finite
    /// holds, and a non-finite magnitude can never flow into the geometry backend.
    pub fn checked_mul(self, other: Quantity) -> Result<Quantity, UnitError> {
        match self.dim.combine_mul(other.dim) {
            Some(dim) => finite(self.value * other.value, dim),
            None => Err(UnitError::exponent_range("multiply", self.dim, other.dim)),
        }
    }

    /// Checked division: combines dimensions per [`Dimension::combine_div`]
    /// (`Length / Length -> Dimensionless`, `Length / Count -> Length`,
    /// `Force / Area -> Stress`). Only an exponent beyond [`MAX_EXPONENT`] is a
    /// dimension `Err`.
    /// Division by zero is reported as a `UnitError` rather than producing a
    /// non-finite value, so the evaluator never silently yields `inf`/`NaN`.
    pub fn checked_div(self, other: Quantity) -> Result<Quantity, UnitError> {
        let dim = self
            .dim
            .combine_div(other.dim)
            .ok_or_else(|| UnitError::exponent_range("divide", self.dim, other.dim))?;
        if other.value == 0.0 {
            return Err(UnitError {
                message: "division by zero".to_string(),
            });
        }
        finite(self.value / other.value, dim)
    }
}

/// Wrap a freshly-computed magnitude into a [`Quantity`], rejecting a non-finite
/// result (`inf`/`NaN`, e.g. from arithmetic overflow) as a [`UnitError`] so the
/// evaluator never silently yields a non-finite dimensioned value. A non-finite
/// magnitude reaching the geometry backend can crash or hang the kernel, so this
/// is the front-line guard that keeps the IR's "all dimensioned values are finite"
/// invariant.
fn finite(value: f64, dim: Dimension) -> Result<Quantity, UnitError> {
    if value.is_finite() {
        Ok(Quantity::new(value, dim))
    } else {
        Err(UnitError {
            message: "arithmetic overflow: non-finite result".to_string(),
        })
    }
}

/// The PURE math builtins: `sin`/`cos`/`tan(Angle) -> Dimensionless`,
/// `asin`/`acos(Dimensionless) -> Angle`, `atan2(Length, Length) -> Angle`,
/// `sqrt(X) -> X^½` (see [`Dimension::sqrt`]: `sqrt(Dimensionless) -> Dimensionless`,
/// `sqrt(Area) -> Length`), and the two-argument, dimension-preserving
/// `hypot`/`min`/`max(X, X) -> X` (both arguments in one additive group, the `+` rule
/// of [`Dimension::add_sub`]). ONE table shared by the evaluator (`eval::is_builtin` +
/// its dispatch), the side-effect-free const folders (`eval::const_quantity_pure`,
/// `configure::const_eval_default`), so the phases can never disagree on which names
/// are math builtins. The static signatures live in `typeck::builtin`.
pub const MATH_BUILTINS: [&str; 10] = [
    "sin", "cos", "tan", "asin", "acos", "atan2", "sqrt", "hypot", "min", "max",
];

/// How far past `±1` (float noise from a computed ratio such as `a / a`) an
/// `asin`/`acos` argument is still read as exactly `±1`. Anything farther is a domain
/// error (`E0485`), never a silent `NaN`.
pub const ASIN_ACOS_SLACK: f64 = 1e-12;

/// The number of arguments math builtin `name` takes (the two-argument ones are
/// `atan2`, `hypot`, `min`, `max`; every other one takes one).
pub fn math_builtin_arity(name: &str) -> usize {
    match name {
        "atan2" | "hypot" | "min" | "max" => 2,
        _ => 1,
    }
}

/// Whether `name` is one of the [`MATH_BUILTINS`].
pub fn is_math_builtin(name: &str) -> bool {
    MATH_BUILTINS.contains(&name)
}

/// Below this `|cos θ|`, `tan θ` is treated as a SINGULARITY (θ = 90° + k·180°): in
/// f64, `cos(π/2)` is `6.1e-17`, never exactly zero, so an exact-zero test would
/// silently return `tan(90°) ≈ 1.6e16`. `1e-12` rejects every angle within ~1e-12 rad
/// of a pole (`|tan| > 1e12`) — far beyond any real geometry.
pub const TAN_POLE_EPS: f64 = 1e-12;

/// Why a [`math_builtin`] call failed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MathError {
    /// A DOMAIN error the author must repair (`tan` at a pole, `sqrt` of a negative,
    /// `atan2(0, 0)`, a non-finite result) — the evaluator's `E0485`.
    Domain(String),
    /// A wrong arity / argument dimension. The static type checker pre-empts this
    /// (`E0100`); the evaluator's runtime safety net reports it as `E0305`.
    Signature(String),
}

/// Evaluate the pure math builtin `name` over already-evaluated `args`, using ONLY Rust
/// `f64` std methods (deterministic across runs and platforms that share libm). Returns
/// `None` when `name` is not a math builtin, `Some(Err(..))` for a domain or signature
/// error, and `Some(Ok(q))` otherwise. Never panics, never yields a non-finite value.
pub fn math_builtin(name: &str, args: &[Quantity]) -> Option<Result<Quantity, MathError>> {
    if !is_math_builtin(name) {
        return None;
    }
    let arity = math_builtin_arity(name);
    if args.len() != arity {
        return Some(Err(MathError::Signature(format!(
            "`{name}` takes {arity} argument{}, but {} were given",
            if arity == 1 { "" } else { "s" },
            args.len()
        ))));
    }
    let wrong_dim = |want: &str, got: Dimension| {
        MathError::Signature(format!(
            "`{name}` expects {want}, found a `{}`",
            got.type_name()
        ))
    };
    let result = match name {
        "sin" | "cos" | "tan" => {
            let a = args[0];
            if a.dim != Dimension::Angle {
                return Some(Err(wrong_dim("an `Angle`", a.dim)));
            }
            let theta = a.value;
            match name {
                "sin" => theta.sin(),
                "cos" => theta.cos(),
                _ => {
                    if theta.cos().abs() < TAN_POLE_EPS {
                        return Some(Err(MathError::Domain(format!(
                            "tan({}deg) is undefined: the angle is a pole of tan \
                             (90° + k·180°, where cos = 0)",
                            fmt_deg(theta)
                        ))));
                    }
                    theta.tan()
                }
            }
        }
        "asin" | "acos" => {
            // A RATIO in [-1, 1] -> an Angle. Float noise a hair past ±1 (a computed
            // `a / a`) reads as exactly ±1; anything farther is a domain error.
            let v = args[0];
            if !v.dim.is_scalar_like() {
                return Some(Err(wrong_dim("a dimensionless ratio", v.dim)));
            }
            let x = v.value;
            // `x.abs() > …` alone would let a NaN through; `is_nan` keeps it total.
            if x.is_nan() || x.abs() > 1.0 + ASIN_ACOS_SLACK {
                return Some(Err(MathError::Domain(format!(
                    "{name}({x}) is undefined: the argument must be a ratio between -1 and 1"
                ))));
            }
            let x = x.clamp(-1.0, 1.0);
            let a = if name == "asin" { x.asin() } else { x.acos() };
            return Some(finite_math(name, a, Dimension::Angle));
        }
        "hypot" | "min" | "max" => {
            // Two operands of ONE additive group (the `+` rule: `Length` with
            // `Length`, `Count` with a ratio); the result keeps that dimension.
            let (a, b) = (args[0], args[1]);
            let Some(dim) = a.dim.add_sub(b.dim) else {
                return Some(Err(MathError::Signature(format!(
                    "`{name}` needs two values of the same dimension, found `{}` and `{}`",
                    a.dim.type_name(),
                    b.dim.type_name()
                ))));
            };
            let v = match name {
                "hypot" => a.value.hypot(b.value),
                "min" => a.value.min(b.value),
                _ => a.value.max(b.value),
            };
            return Some(finite_math(name, v, dim));
        }
        "atan2" => {
            let (y, x) = (args[0], args[1]);
            if y.dim != Dimension::Length {
                return Some(Err(wrong_dim("a `Length` (the y component)", y.dim)));
            }
            if x.dim != Dimension::Length {
                return Some(Err(wrong_dim("a `Length` (the x component)", x.dim)));
            }
            if y.value == 0.0 && x.value == 0.0 {
                return Some(Err(MathError::Domain(
                    "atan2(0mm, 0mm) is undefined: a zero-length vector has no direction"
                        .to_string(),
                )));
            }
            return Some(finite_math(name, y.value.atan2(x.value), Dimension::Angle));
        }
        _ => {
            // "sqrt": the dimension's exponents halve (`sqrt(Area) -> Length`).
            let v = args[0];
            let Some(dim) = v.dim.sqrt() else {
                return Some(Err(wrong_dim(
                    "a dimensionless number or a dimension with a square root (e.g. an \
                     `Area`)",
                    v.dim,
                )));
            };
            if v.value < 0.0 {
                return Some(Err(MathError::Domain(format!(
                    "sqrt({}) is undefined: the argument is negative",
                    v.value
                ))));
            }
            return Some(finite_math(name, v.value.sqrt(), dim));
        }
    };
    Some(finite_math(name, result, Dimension::Dimensionless))
}

/// Wrap a math result, rejecting a non-finite value as a domain error (a non-finite
/// argument can only come from an already-rejected overflow, but stay total).
fn finite_math(name: &str, value: f64, dim: Dimension) -> Result<Quantity, MathError> {
    if value.is_finite() {
        Ok(Quantity::new(value, dim))
    } else {
        Err(MathError::Domain(format!(
            "`{name}` produced a non-finite result"
        )))
    }
}

/// An angle in radians rendered in degrees for a diagnostic (trimmed, deterministic).
fn fmt_deg(rad: f64) -> String {
    let d = rad.to_degrees();
    let s = format!("{d:.6}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// An error produced when a unit suffix in source is not recognized or is
/// inconsistent. Carries a message; the caller attaches a span.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UnitError {
    pub message: String,
}

impl UnitError {
    /// Build a `cannot <op> <A> and <B>` mismatch message naming both
    /// dimensions. `op` is an infinitive like "add" / "multiply".
    pub fn mismatch(op: &str, a: Dimension, b: Dimension) -> Self {
        UnitError {
            message: format!(
                "cannot {} {} and {}: incompatible dimensions",
                op,
                a.type_name(),
                b.type_name()
            ),
        }
    }

    /// Build the message for a product/quotient whose dimension exponent would
    /// exceed [`MAX_EXPONENT`] (the only way `*` / `/` can fail dimensionally).
    pub fn exponent_range(op: &str, a: Dimension, b: Dimension) -> Self {
        UnitError {
            message: format!(
                "cannot {} {} and {}: {}",
                op,
                a.type_name(),
                b.type_name(),
                exponent_range_reason()
            ),
        }
    }
}

/// The shared reason text for an out-of-range dimension exponent (used by the
/// evaluator's [`UnitError::exponent_range`] and the type checker's diagnostic).
pub fn exponent_range_reason() -> String {
    format!("the result's dimension exponent would exceed ±{MAX_EXPONENT}")
}

/// One source-level unit suffix: the text after the digits, the dimension it
/// denotes, and its conversion to the canonical unit (`value * mul / div`, written
/// as two factors so `deg` keeps its exact historical `value * π / 180` rounding).
#[derive(Clone, Copy, Debug)]
pub struct UnitSuffix {
    /// The suffix as written (`"mm"`, `"kN"`).
    pub suffix: &'static str,
    /// The dimension a literal with this suffix has.
    pub dim: Dimension,
    mul: f64,
    div: f64,
}

impl UnitSuffix {
    /// Convert a literal magnitude in this unit to the canonical unit.
    pub fn to_canonical(&self, value: f64) -> f64 {
        value * self.mul / self.div
    }
}

/// EVERY unit suffix the language accepts — the single source of truth for the
/// literal → [`Quantity`] mapping, [`split_unit`] and [`dimension_of_suffix`]. The
/// lexer's `Number` regex (`token.rs`) spells the same set; a lexer test keeps the
/// two in sync. ORDER MATTERS for [`split_unit`]: a suffix that ends with another
/// suffix (`kN` ends with `N`) must come first.
#[rustfmt::skip]
pub const UNIT_SUFFIXES: [UnitSuffix; 7] = [
    UnitSuffix { suffix: "mm", dim: Dimension::Length, mul: 1.0, div: 1.0 },
    UnitSuffix { suffix: "deg", dim: Dimension::Angle, mul: std::f64::consts::PI, div: 180.0 },
    UnitSuffix { suffix: "rad", dim: Dimension::Angle, mul: 1.0, div: 1.0 },
    UnitSuffix { suffix: "kN", dim: Dimension::Force, mul: 1000.0, div: 1.0 },
    UnitSuffix { suffix: "N", dim: Dimension::Force, mul: 1.0, div: 1.0 },
    UnitSuffix { suffix: "MPa", dim: Dimension::Stress, mul: 1.0, div: 1.0 },
    UnitSuffix { suffix: "GPa", dim: Dimension::Stress, mul: 1000.0, div: 1.0 },
];

/// The [`UnitSuffix`] row for `unit_suffix`, if it is a known (non-empty) suffix.
pub fn unit_suffix(unit_suffix: &str) -> Option<&'static UnitSuffix> {
    UNIT_SUFFIXES.iter().find(|u| u.suffix == unit_suffix)
}

/// Interpret a numeric literal's `(value, unit_suffix)` into a canonical
/// [`Quantity`] per [`UNIT_SUFFIXES`]:
/// - `"mm"` -> Length (mm); `"rad"` / `"deg"` -> Angle (rad; `deg` × π/180);
/// - `"N"` / `"kN"` -> Force (N; `kN` × 1000);
/// - `"MPa"` / `"GPa"` -> Stress (MPa; `GPa` × 1000);
/// - `""` -> a dimensionless real (`Count`); value as-is.
///
/// Returns `Err` for an unknown suffix (which the lexer never produces, but we
/// stay total) and for a magnitude whose canonical conversion is not finite (the
/// lexer reports that as `E0004` first).
pub fn quantity_from_literal(value: f64, unit_suffix_text: &str) -> Result<Quantity, UnitError> {
    if unit_suffix_text.is_empty() {
        return Ok(Quantity::count(value));
    }
    let Some(u) = unit_suffix(unit_suffix_text) else {
        return Err(UnitError {
            message: format!("unknown unit suffix `{}`", unit_suffix_text),
        });
    };
    let v = u.to_canonical(value);
    if !v.is_finite() {
        return Err(UnitError {
            message: format!("numeric literal `{value}{unit_suffix_text}` is out of range"),
        });
    }
    Ok(Quantity::new(v, u.dim))
}

/// Split a numeric slice like `"2.0mm"`, `"20deg"`, `"2kN"` or `"2.0"` into
/// `(magnitude_text, unit_suffix)`. Returns the leading numeric portion and the
/// trailing unit (or `""` when there is none).
///
/// The single source of truth shared by the lexer (token classification) and
/// the parser (literal interpretation); the `Number` regex only ever produces a
/// numeric prefix followed by one of [`UNIT_SUFFIXES`] or nothing, so this split
/// is exact (the table order makes `2kN` split as `kN`, not `N`).
pub fn split_unit(slice: &str) -> (&str, &str) {
    for u in &UNIT_SUFFIXES {
        if let Some(num) = slice.strip_suffix(u.suffix) {
            return (num, u.suffix);
        }
    }
    (slice, "")
}

/// Map a unit suffix directly to the dimension it denotes (no magnitude
/// conversion). Used by the type checker, which works on dimensions not values.
pub fn dimension_of_suffix(unit_suffix_text: &str) -> Option<Dimension> {
    if unit_suffix_text.is_empty() {
        return Some(Dimension::Count);
    }
    unit_suffix(unit_suffix_text).map(|u| u.dim)
}

/// Heuristic recognizer for an ISO fit-class symbol (`H7`, `g6`, `p6`, `s6`):
/// one or two ASCII letters followed by one or two digits. The single source of
/// truth shared by the type checker ([`crate::typeck`]) and the evaluator
/// ([`crate::eval`]) so the two phases never disagree on what is a fit class.
///
/// Used only as a fallback when an identifier resolves to no binding, so
/// ordinary undefined variables (`foo`, `x2y`) still error rather than being
/// mistaken for fit classes.
pub fn is_fit_class(name: &str) -> bool {
    let bytes = name.as_bytes();
    let n = bytes.len();
    if !(2..=4).contains(&n) {
        return false;
    }
    let letters = bytes.iter().take_while(|b| b.is_ascii_alphabetic()).count();
    if !(1..=2).contains(&letters) {
        return false;
    }
    let digits = n - letters;
    if !(1..=2).contains(&digits) {
        return false;
    }
    bytes[letters..].iter().all(|b| b.is_ascii_digit())
}

/// The default epsilon (in canonical base units) for tolerance-band `approx_eq`
/// on dimensioned values. Used by `ensure(a == b)`. Never compare dimensioned
/// floats with exact `==`.
pub const DEFAULT_EPSILON: f64 = 1e-6;

/// Tolerance-band equality for two magnitudes in the same canonical unit.
pub fn approx_eq(a: f64, b: f64, eps: f64) -> bool {
    (a - b).abs() <= eps
}

/// THE tolerance-band equality of two dimensioned values (the language's `==`, and
/// the static signature checks): `|a − b| <= DEFAULT_EPSILON · max(|a|, |b|, floor)`.
///
/// The band is RELATIVE (it grows with the magnitude, so two large equal lengths are
/// not split by float noise) with an absolute floor of `DEFAULT_EPSILON` canonical
/// units — the familiar sub-micron band for lengths — for every dimension whose
/// canonical unit is human-scale: mass-free dimensions (`mm`, `rad`, ratios, `mm²`, …)
/// and force-based ones (`N`, `MPa`, `N·mm`, `N/mm`). A dimension with a bare MASS
/// factor (`Mass` in tonnes, `Density` in t/mm³, where a real value is ~1e-9) gets
/// NO floor: an absolute 1e-6 band there would make steel (7.85e-9 t/mm³) equal
/// aluminium (2.7e-9 t/mm³). Assumes the dimensions are comparable (the caller has
/// already checked `add_sub`).
///
/// A `Count` (either side) is compared in an ABSOLUTE `DEFAULT_EPSILON` band, never a
/// relative one (W2 review: the relative band made `1000000 == 1000001` true). That is
/// exact for every whole count — distinct integers are ≥ 1 apart — while a bare real
/// still tolerates float noise (`0.1 + 0.2 == 0.3`), as before W1.
pub fn quantity_approx_eq(a: Quantity, b: Quantity) -> bool {
    if a.dim == Dimension::Count || b.dim == Dimension::Count {
        return approx_eq(a.value, b.value, DEFAULT_EPSILON);
    }
    let floor = if a.dim.has_human_scale_unit() {
        1.0
    } else {
        0.0
    };
    let scale = a.value.abs().max(b.value.abs()).max(floor);
    approx_eq(a.value, b.value, DEFAULT_EPSILON * scale)
}

impl Dimension {
    /// Whether this dimension's canonical unit is human-scale for tolerances: it has
    /// no mass factor, or its mass factor is all inside newtons (`t^m·s^-2m`). See
    /// [`quantity_approx_eq`].
    pub fn has_human_scale_unit(self) -> bool {
        let [m, _, t, _] = self.exps.map(i32::from);
        m == 0 || t == -2 * m
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_compare_exactly_and_never_merge_neighbours() {
        // W2 review: the relative band made large neighbouring counts equal.
        let c = Quantity::count;
        assert!(!quantity_approx_eq(c(1_000_000.0), c(1_000_001.0)));
        assert!(!quantity_approx_eq(
            c(9_007_199_254_740_990.0),
            c(9_007_199_254_740_992.0)
        ));
        assert!(quantity_approx_eq(c(1_000_000.0), c(1_000_000.0)));
        // A bare real keeps its float-noise tolerance.
        assert!(quantity_approx_eq(c(0.1 + 0.2), c(0.3)));
        // A count against a ratio (one additive group) uses the count rule too.
        assert!(!quantity_approx_eq(c(1e6), Quantity::ratio(1e6 + 1.0)));
        // Ratios keep the relative band.
        assert!(quantity_approx_eq(
            Quantity::ratio(1e9),
            Quantity::ratio(1e9 + 1e-3)
        ));
    }

    #[test]
    fn equality_band_is_relative_and_never_merges_tiny_magnitudes() {
        // W1 review: an absolute 1e-6 band made every density (t/mm³, ~1e-9) equal.
        let steel = Quantity::new(7.85e-9, Dimension::Density);
        let alu = Quantity::new(2.70e-9, Dimension::Density);
        assert!(!quantity_approx_eq(steel, alu));
        assert!(quantity_approx_eq(steel, steel));
        assert!(quantity_approx_eq(
            steel,
            Quantity::new(7.85e-9 * (1.0 + 1e-12), Dimension::Density)
        ));
        let g = Quantity::new(1e-6, Dimension::Mass); // 1 g in tonnes
        assert!(!quantity_approx_eq(g, Quantity::new(2e-6, Dimension::Mass)));
        // Lengths keep the sub-micron absolute band near zero …
        assert!(quantity_approx_eq(Quantity::mm(0.0), Quantity::mm(5e-7)));
        assert!(!quantity_approx_eq(Quantity::mm(0.0), Quantity::mm(2e-6)));
        assert!(quantity_approx_eq(
            Quantity::mm(0.1 + 0.2),
            Quantity::mm(0.3)
        ));
        // … and grow relatively for large magnitudes.
        assert!(quantity_approx_eq(
            Quantity::mm(1e9),
            Quantity::mm(1e9 + 1e-3)
        ));
        // Force-based units are human-scale (floor kept).
        assert!(quantity_approx_eq(
            Quantity::newton(0.0),
            Quantity::newton(5e-7)
        ));
        assert!(quantity_approx_eq(
            Quantity::mpa(0.5),
            Quantity::mpa(0.5 + 1e-9)
        ));
        assert!(Dimension::Stress.has_human_scale_unit());
        assert!(Dimension::Torque.has_human_scale_unit());
        assert!(Dimension::Length.has_human_scale_unit());
        assert!(!Dimension::Density.has_human_scale_unit());
        assert!(!Dimension::Mass.has_human_scale_unit());
    }

    #[test]
    fn add_same_dimension_ok() {
        let a = Quantity::mm(2.0);
        let b = Quantity::mm(6.0);
        let sum = a.checked_add(b).expect("Length + Length is fine");
        assert_eq!(sum.dim, Dimension::Length);
        assert!(approx_eq(sum.value, 8.0, DEFAULT_EPSILON));
    }

    #[test]
    fn add_length_and_angle_is_dimension_error() {
        // The canonical kill case: `2.0mm + 20deg`.
        let mm = Quantity::mm(2.0);
        let deg = Quantity::rad(20.0_f64.to_radians());
        let err = mm.checked_sub(deg).expect_err("Length - Angle must reject");
        assert!(err.message.contains("Length"));
        assert!(err.message.contains("Angle"));
        // And the same for addition.
        assert!(mm.checked_add(deg).is_err());
    }

    #[test]
    fn length_times_count_preserves_length() {
        // `module * teeth`: Length * Count -> Length.
        let module = Quantity::mm(2.0);
        let teeth = Quantity::count(17.0);
        let pitch = module.checked_mul(teeth).expect("Length * Count is fine");
        assert_eq!(pitch.dim, Dimension::Length);
        assert!(approx_eq(pitch.value, 34.0, DEFAULT_EPSILON));
    }

    #[test]
    fn length_over_count_preserves_length() {
        // `module*(z1+z2)/2`: dividing a Length by a bare integer stays a Length.
        let total = Quantity::mm(96.0);
        let two = Quantity::count(2.0);
        let half = total.checked_div(two).expect("Length / Count is fine");
        assert_eq!(half.dim, Dimension::Length);
        assert!(approx_eq(half.value, 48.0, DEFAULT_EPSILON));
    }

    #[test]
    fn length_over_length_is_dimensionless() {
        let a = Quantity::mm(10.0);
        let b = Quantity::mm(4.0);
        let ratio = a.checked_div(b).expect("Length / Length cancels");
        assert_eq!(ratio.dim, Dimension::Dimensionless);
        assert!(approx_eq(ratio.value, 2.5, DEFAULT_EPSILON));
    }

    #[test]
    fn length_times_length_is_an_area() {
        // W1 (general unit algebra, D6): this USED to be a dimension error
        // (`length_times_length_has_no_dimension`); `mm * mm` is now an `Area`.
        // Listed in docs/design/units-v2-intended-changes.md.
        let a = Quantity::mm(2.0);
        let b = Quantity::mm(3.0);
        let area = a.checked_mul(b).expect("Length * Length is an Area");
        assert_eq!(area.dim, Dimension::Area);
        assert!(approx_eq(area.value, 6.0, DEFAULT_EPSILON));
    }

    #[test]
    fn multiply_overflow_is_error_not_inf() {
        // Two large finite magnitudes whose product overflows f64 must yield a
        // UnitError, NOT Ok(inf): a non-finite Length flowing into the geometry
        // backend can crash/hang the kernel, so the IR must never produce one.
        let big = Quantity::new(1e308, Dimension::Length);
        let mult = Quantity::new(1e308, Dimension::Dimensionless);
        let err = big
            .checked_mul(mult)
            .expect_err("an overflowing product must be rejected");
        assert!(err.message.contains("non-finite"));
        // The symmetric add/sub overflow path is guarded too.
        let huge = Quantity::new(f64::MAX, Dimension::Length);
        assert!(huge.checked_add(huge).is_err());
    }

    #[test]
    fn division_by_zero_is_error_not_nan() {
        let a = Quantity::mm(2.0);
        let zero = Quantity::count(0.0);
        let err = a.checked_div(zero).expect_err("must reject divide by zero");
        assert!(err.message.contains("zero"));
    }

    #[test]
    fn approx_eq_uses_a_band_not_exact_equality() {
        // Two values that differ below the epsilon compare equal; a value just
        // outside does not. We must NEVER use exact float `==` for dimensioned
        // equality — this guards that contract.
        assert!(approx_eq(0.2, 0.2 + 1e-9, DEFAULT_EPSILON));
        assert!(!approx_eq(0.2, 0.2 + 1e-3, DEFAULT_EPSILON));
        // Exactly at the band edge is inclusive.
        assert!(approx_eq(1.0, 1.0 + DEFAULT_EPSILON, DEFAULT_EPSILON));
    }

    #[test]
    fn quantity_from_literal_canonicalizes_degrees() {
        let q = quantity_from_literal(180.0, "deg").expect("deg is a known suffix");
        assert_eq!(q.dim, Dimension::Angle);
        assert!(approx_eq(q.value, std::f64::consts::PI, 1e-9));
    }

    #[test]
    fn unknown_suffix_is_error_not_panic() {
        assert!(quantity_from_literal(1.0, "furlong").is_err());
        assert!(dimension_of_suffix("furlong").is_none());
    }

    fn deg(d: f64) -> Quantity {
        quantity_from_literal(d, "deg").unwrap()
    }

    fn ok(name: &str, args: &[Quantity]) -> Quantity {
        math_builtin(name, args)
            .expect("a math builtin")
            .unwrap_or_else(|e| panic!("{name} failed: {e:?}"))
    }

    #[test]
    fn trig_values_and_dimensions() {
        let s = ok("sin", &[deg(30.0)]);
        assert_eq!(s.dim, Dimension::Dimensionless);
        assert!((s.value - 0.5).abs() < 1e-12);
        assert!((ok("cos", &[deg(60.0)]).value - 0.5).abs() < 1e-12);
        assert!((ok("tan", &[deg(45.0)]).value - 1.0).abs() < 1e-12);
        // tan of a negative / large-but-regular angle is fine.
        assert!((ok("tan", &[deg(-45.0)]).value + 1.0).abs() < 1e-12);
        let a = ok("atan2", &[Quantity::mm(1.0), Quantity::mm(1.0)]);
        assert_eq!(a.dim, Dimension::Angle);
        assert!((a.value - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
        // atan2 covers all four quadrants (y, x order like std).
        let q2 = ok("atan2", &[Quantity::mm(1.0), Quantity::mm(-1.0)]);
        assert!((q2.value - 3.0 * std::f64::consts::FRAC_PI_4).abs() < 1e-12);
        let r = ok("sqrt", &[Quantity::count(2.0)]);
        assert_eq!(r.dim, Dimension::Dimensionless);
        assert!((r.value - std::f64::consts::SQRT_2).abs() < 1e-15);
        assert_eq!(ok("sqrt", &[Quantity::ratio(0.0)]).value, 0.0);
    }

    #[test]
    fn trig_domain_errors_are_domain_not_values() {
        for (name, args) in [
            ("tan", vec![deg(90.0)]),
            ("tan", vec![deg(-270.0)]),
            ("sqrt", vec![Quantity::count(-1.0)]),
            ("atan2", vec![Quantity::mm(0.0), Quantity::mm(0.0)]),
        ] {
            match math_builtin(name, &args) {
                Some(Err(MathError::Domain(_))) => {}
                other => panic!("{name}{args:?} must be a domain error, got {other:?}"),
            }
        }
    }

    #[test]
    fn trig_signature_errors_and_non_math_names() {
        assert!(math_builtin("box", &[]).is_none());
        assert!(!is_math_builtin("len"));
        for (name, args) in [
            ("sin", vec![Quantity::mm(1.0)]),
            ("sqrt", vec![Quantity::mm(4.0)]),
            ("atan2", vec![deg(1.0), Quantity::mm(1.0)]),
            ("cos", vec![]),
            ("atan2", vec![Quantity::mm(1.0)]),
        ] {
            assert!(
                matches!(
                    math_builtin(name, &args),
                    Some(Err(MathError::Signature(_)))
                ),
                "{name}{args:?} must be a signature error"
            );
        }
    }

    #[test]
    fn inverse_trig_returns_an_angle_and_clamps_only_float_noise() {
        let a = ok("asin", &[Quantity::ratio(0.5)]);
        assert_eq!(a.dim, Dimension::Angle);
        assert!((a.value - std::f64::consts::FRAC_PI_6).abs() < 1e-12);
        let c = ok("acos", &[Quantity::count(0.5)]);
        assert_eq!(c.dim, Dimension::Angle);
        assert!((c.value - std::f64::consts::FRAC_PI_3).abs() < 1e-12);
        assert_eq!(ok("acos", &[Quantity::ratio(1.0)]).value, 0.0);
        assert_eq!(
            ok("asin", &[Quantity::ratio(-1.0)]).value,
            -std::f64::consts::FRAC_PI_2
        );
        // A computed ratio a hair past 1 (float noise) reads as exactly 1 ...
        assert_eq!(ok("acos", &[Quantity::ratio(1.0 + 1e-15)]).value, 0.0);
        // ... but a real excursion is a domain error, never NaN.
        for (name, x) in [("asin", 1.001), ("acos", -2.0), ("asin", 1.0 + 1e-9)] {
            assert!(
                matches!(
                    math_builtin(name, &[Quantity::ratio(x)]),
                    Some(Err(MathError::Domain(_)))
                ),
                "{name}({x}) must be a domain error"
            );
        }
    }

    #[test]
    fn hypot_min_max_keep_the_shared_dimension() {
        let h = ok("hypot", &[Quantity::mm(3.0), Quantity::mm(4.0)]);
        assert_eq!((h.value, h.dim), (5.0, Dimension::Length));
        let lo = ok("min", &[deg(10.0), deg(-5.0)]);
        assert_eq!(lo.dim, Dimension::Angle);
        assert!((lo.value + 5f64.to_radians()).abs() < 1e-15);
        let hi = ok("max", &[Quantity::mm(2.0), Quantity::mm(7.5)]);
        assert_eq!((hi.value, hi.dim), (7.5, Dimension::Length));
        // A Count and a ratio share the unit-less group (the `+` rule -> Count).
        let m = ok("max", &[Quantity::count(2.0), Quantity::ratio(0.5)]);
        assert_eq!((m.value, m.dim), (2.0, Dimension::Count));
        // Derived dimensions work too: an Area with an Area.
        let area = Quantity::mm(2.0).checked_mul(Quantity::mm(3.0)).unwrap();
        assert_eq!(ok("min", &[area, area]).dim, Dimension::Area);
    }

    #[test]
    fn hypot_min_max_reject_mixed_dimensions_and_bad_arity() {
        for (name, args) in [
            ("hypot", vec![Quantity::mm(1.0), deg(1.0)]),
            ("min", vec![Quantity::mm(1.0), Quantity::count(1.0)]),
            ("max", vec![deg(1.0)]),
            ("asin", vec![Quantity::mm(0.5)]),
            ("acos", vec![deg(0.5)]),
            (
                "hypot",
                vec![Quantity::mm(1.0), Quantity::mm(1.0), Quantity::mm(1.0)],
            ),
        ] {
            assert!(
                matches!(
                    math_builtin(name, &args),
                    Some(Err(MathError::Signature(_)))
                ),
                "{name}{args:?} must be a signature error"
            );
        }
        assert_eq!(math_builtin_arity("min"), 2);
        assert_eq!(math_builtin_arity("acos"), 1);
    }

    // ---- general dimensional algebra (W1, D6): table-driven -------------------

    fn lit(v: f64, unit: &str) -> Quantity {
        quantity_from_literal(v, unit).unwrap_or_else(|e| panic!("{v}{unit}: {e:?}"))
    }

    /// `a op b` for the four arithmetic operators.
    fn apply(a: Quantity, op: char, b: Quantity) -> Result<Quantity, UnitError> {
        match op {
            '+' => a.checked_add(b),
            '-' => a.checked_sub(b),
            '*' => a.checked_mul(b),
            '/' => a.checked_div(b),
            _ => unreachable!("test table uses + - * / only"),
        }
    }

    #[test]
    fn derived_dimensions_table() {
        let mm = |v| lit(v, "mm");
        let area = Quantity::new(100.0, Dimension::Area);
        // (lhs, op, rhs, expected display name, expected canonical magnitude)
        let cases: Vec<(Quantity, char, Quantity, &str, f64)> = vec![
            (mm(2.0), '*', mm(3.0), "Area", 6.0),
            (area, '*', mm(4.0), "Volume", 400.0),
            (lit(50.0, "N"), '/', area, "Stress", 0.5),
            (lit(20.0, "N"), '*', mm(10.0), "Torque", 200.0),
            (lit(20.0, "N"), '/', mm(4.0), "Stiffness", 5.0),
            (lit(30.0, "MPa"), '*', area, "Force", 3000.0),
            (lit(2.0, "kN"), '/', lit(500.0, "N"), "Dimensionless", 4.0),
            (
                lit(1.0, "GPa"),
                '/',
                lit(250.0, "MPa"),
                "Dimensionless",
                4.0,
            ),
            (area, '/', mm(4.0), "Length", 25.0),
            (mm(10.0), '/', mm(4.0), "Dimensionless", 2.5),
            (Quantity::count(1.0), '/', mm(4.0), "1/mm", 0.25),
            (mm(2.0), '/', area, "1/mm", 0.02),
            (mm(2.0), '*', lit(1.0, "rad"), "mm·rad", 2.0),
            (mm(3.0), '/', lit(2.0, "rad"), "mm/rad", 1.5),
            (lit(200.0, "N"), '*', mm(1.0), "Torque", 200.0),
            (
                Quantity::new(10.0, Dimension::Torque),
                '/',
                lit(2.0, "rad"),
                "N·mm/rad",
                5.0,
            ),
            (
                Quantity::count(1.0),
                '/',
                Quantity::new(2.0, Dimension::from_exponents(0, 1, 0, 1)),
                "1/(mm·rad)",
                0.5,
            ),
            (lit(4.0, "N"), '*', lit(2.0, "N"), "N²", 8.0),
            (area, '*', area, "mm⁴", 10000.0),
            (
                mm(6.0),
                '/',
                Quantity::new(2.0, Dimension::Time),
                "mm/s",
                3.0,
            ),
            (
                Quantity::new(2.0, Dimension::Mass),
                '*',
                mm(1.0),
                "t·mm",
                2.0,
            ),
            (
                Quantity::new(3.0, Dimension::Density),
                '*',
                Quantity::new(2.0, Dimension::Volume),
                "Mass",
                6.0,
            ),
            // Count / ratio rules are preserved exactly.
            (Quantity::count(3.0), '*', lit(20.0, "N"), "Force", 60.0),
            (lit(20.0, "N"), '/', Quantity::count(4.0), "Force", 5.0),
            (
                Quantity::ratio(2.0),
                '*',
                Quantity::ratio(3.0),
                "Count",
                6.0,
            ),
            (
                Quantity::ratio(6.0),
                '/',
                Quantity::count(3.0),
                "Count",
                2.0,
            ),
            (
                Quantity::count(1.0),
                '+',
                Quantity::ratio(0.5),
                "Count",
                1.5,
            ),
            (lit(1.0, "kN"), '+', lit(250.0, "N"), "Force", 1250.0),
            (lit(1.0, "GPa"), '-', lit(1.0, "MPa"), "Stress", 999.0),
        ];
        for (a, op, b, want, value) in cases {
            let r = apply(a, op, b)
                .unwrap_or_else(|e| panic!("{a:?} {op} {b:?} must be accepted: {e:?}"));
            assert_eq!(r.dim.type_name(), want, "{a:?} {op} {b:?}");
            assert!(
                approx_eq(r.value, value, 1e-9),
                "{a:?} {op} {b:?} = {} (want {value})",
                r.value
            );
        }
    }

    #[test]
    fn stress_from_force_over_area_equals_the_mpa_literal() {
        // The plan's acceptance case: `50N / (10mm * 10mm) == 0.5MPa`.
        let area = lit(10.0, "mm").checked_mul(lit(10.0, "mm")).unwrap();
        let s = lit(50.0, "N").checked_div(area).unwrap();
        assert_eq!(s.dim, Dimension::Stress);
        assert_eq!(s.dim, lit(0.5, "MPa").dim);
        assert!(approx_eq(s.value, lit(0.5, "MPa").value, DEFAULT_EPSILON));
    }

    #[test]
    fn incompatible_dimensions_table() {
        let area = Quantity::new(1.0, Dimension::Area);
        let cases: Vec<(Quantity, char, Quantity)> = vec![
            (lit(20.0, "N"), '+', lit(2.0, "mm")),
            (lit(30.0, "MPa"), '-', lit(30.0, "N")),
            (area, '+', lit(1.0, "mm")),
            (Quantity::new(1.0, Dimension::Torque), '+', lit(1.0, "MPa")),
            (lit(1.0, "N"), '+', Quantity::count(1.0)),
            (lit(1.0, "rad"), '-', Quantity::ratio(1.0)),
        ];
        for (a, op, b) in cases {
            let e = apply(a, op, b).expect_err("must be a dimension mismatch");
            assert!(
                e.message.contains("incompatible dimensions"),
                "{}",
                e.message
            );
            // Comparisons share the additive rule.
            assert!(a.dim.add_sub(b.dim).is_none());
        }
        // The mismatch names derived dimensions by their type name.
        let e = lit(20.0, "N").checked_add(lit(2.0, "mm")).unwrap_err();
        assert_eq!(
            e.message,
            "cannot add Force and Length: incompatible dimensions"
        );
    }

    #[test]
    fn dimension_exponents_are_bounded_not_wrapped() {
        let mut q = lit(1.0, "mm");
        for _ in 1..MAX_EXPONENT {
            q = q
                .checked_mul(lit(1.0, "mm"))
                .expect("within the exponent bound");
        }
        assert_eq!(q.dim.exponents()[LENGTH], MAX_EXPONENT);
        let e = q.checked_mul(lit(1.0, "mm")).expect_err("beyond the bound");
        assert!(e.message.contains("exponent"), "{}", e.message);
        // The same bound on the negative side, via division.
        let inv = Quantity::count(1.0)
            .checked_div(q)
            .expect("1/mm^64 is in range");
        assert!(inv.checked_div(lit(1.0, "mm")).is_err());
    }

    #[test]
    fn sqrt_halves_even_exponents() {
        let area = Quantity::new(9.0, Dimension::Area);
        let r = ok("sqrt", &[area]);
        assert_eq!(r.dim, Dimension::Length);
        assert!((r.value - 3.0).abs() < 1e-12);
        let mm4 = area
            .checked_mul(Quantity::new(4.0, Dimension::Area))
            .unwrap();
        assert_eq!(ok("sqrt", &[mm4]).dim, Dimension::Area);
        assert_eq!(
            ok("sqrt", &[Quantity::count(4.0)]).dim,
            Dimension::Dimensionless
        );
        for odd in [
            lit(4.0, "mm"),
            lit(4.0, "N"),
            lit(4.0, "MPa"),
            lit(4.0, "rad"),
        ] {
            assert!(
                matches!(
                    math_builtin("sqrt", &[odd]),
                    Some(Err(MathError::Signature(_)))
                ),
                "sqrt({odd:?}) has no root dimension"
            );
        }
        assert_eq!(Dimension::Stress.sqrt(), None);
        assert_eq!(Dimension::Volume.sqrt(), None);
    }

    #[test]
    fn suffix_table_round_trips_and_converts() {
        for u in &UNIT_SUFFIXES {
            let text = format!("2.5{}", u.suffix);
            assert_eq!(split_unit(&text), ("2.5", u.suffix), "{text}");
            assert_eq!(dimension_of_suffix(u.suffix), Some(u.dim));
            assert_eq!(lit(2.5, u.suffix).dim, u.dim);
        }
        // `kN` must not split as `k` + `N`.
        assert_eq!(split_unit("3kN"), ("3", "kN"));
        assert_eq!(lit(2.5, "kN").value, 2500.0);
        assert_eq!(lit(2.0, "GPa").value, 2000.0);
        assert_eq!(lit(20.0, "N").value, 20.0);
        assert_eq!(lit(30.0, "MPa").value, 30.0);
        // `deg` keeps its exact historical rounding (value * PI / 180).
        assert_eq!(lit(30.0, "deg").value, 30.0 * std::f64::consts::PI / 180.0);
        assert_eq!(split_unit("2.0"), ("2.0", ""));
        assert_eq!(dimension_of_suffix(""), Some(Dimension::Count));
        // A finite magnitude whose canonical conversion overflows is an error.
        assert!(quantity_from_literal(1e307, "kN").is_err());
        assert!(quantity_from_literal(1e307, "N").is_ok());
    }

    #[test]
    fn named_dimensions_resolve_both_ways() {
        let names: Vec<&str> = Dimension::named_type_names().collect();
        assert_eq!(
            names,
            [
                "Length",
                "Angle",
                "Count",
                "Dimensionless",
                "Area",
                "Volume",
                "Mass",
                "Time",
                "Force",
                "Stress",
                "Torque",
                "Stiffness",
                "Density",
                "RotationalStiffness",
            ]
        );
        for name in names {
            let d = Dimension::from_type_name(name).expect("a named dimension");
            assert_eq!(d.named(), Some(name));
            let display = if d == Dimension::RotationalStiffness {
                "N·mm/rad"
            } else {
                name
            };
            assert_eq!(d.type_name(), display);
            assert_eq!(format!("{d:?}"), display);
        }
        assert_eq!(Dimension::from_type_name("Solid"), None);
        assert_eq!(Dimension::Force.canonical_unit(), "N");
        assert_eq!(Dimension::Stress.canonical_unit(), "MPa");
        assert_eq!(Dimension::Torque.canonical_unit(), "N·mm");
        // An anonymous dimension's unit IS its name.
        let d = Dimension::from_exponents(0, 1, 0, -1);
        assert_eq!(d.named(), None);
        assert_eq!(d.type_name(), "mm/rad");
        assert_eq!(d.canonical_unit(), "mm/rad");
        // Count and the cancelled ratio share the zero vector but stay distinct.
        assert_ne!(Dimension::Count, Dimension::Dimensionless);
        assert_eq!(
            Dimension::Count.exponents(),
            Dimension::Dimensionless.exponents()
        );
    }
}
