//! Physical dimensions and unit handling.
//!
//! Per the design doc, M0 has three base dimensions — `Length`, `Angle`,
//! `Count` — represented as `f64` magnitude + a [`Dimension`] tag (NOT the `uom`
//! crate). All magnitudes are stored in a canonical base unit:
//! - `Length`: millimetres (mm)
//! - `Angle`: radians (rad)
//! - `Count`: dimensionless (the integer count itself)
//!
//! Unit *suffixes* in source (`mm`, `deg`, `rad`) are parsed by the lexer and
//! interpreted here into a canonical [`Quantity`].
//!
//! Dimensional algebra rules (frozen):
//! - `Length + Length -> Length`, `Angle + Angle -> Angle`, etc. (same-dim).
//! - `Length + Angle` is a dimension ERROR (the `2.0mm + 20deg` kill case).
//! - `Length * Count -> Length` (Count preserves the other operand's dim).
//! - `Length / Count -> Length`, `Count * Count -> Count`.
//! - `Length / Length -> Dimensionless` (a pure ratio).
//! - Comparisons require matching dimensions.
//!
//! These signatures are FROZEN so the type checker ([`crate::typeck`]) and
//! evaluator ([`crate::eval`]) can rely on them.
//!
//! `Count` vs `Dimensionless`: `Count` is the dimension of a bare integer (a
//! tooth count) and of a bare unit-less real used as a multiplier — it behaves
//! as a dimensionless scalar that *preserves* the other operand's dimension in
//! multiplication (`Length * Count -> Length`). `Dimensionless` is the dimension
//! that *results* from cancelling a dimension against itself (`Length / Length`).
//! Keeping them distinct lets the checker accept `module * teeth` (Count) while
//! still naming the ratio dimension produced by division.

/// A physical dimension. `Count` is a dimensionless integer count; `Angle`
/// carries radians as its canonical unit; `Length` carries millimetres;
/// `Dimensionless` is a pure ratio produced by cancelling like dimensions.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Dimension {
    Length,
    Angle,
    Count,
    /// A pure, unit-less ratio — the result of e.g. `Length / Length`. Distinct
    /// from `Count` (which preserves the other operand's dimension under `*`).
    Dimensionless,
}

impl Dimension {
    /// The canonical unit symbol for this dimension (for diagnostics).
    pub fn canonical_unit(self) -> &'static str {
        match self {
            Dimension::Length => "mm",
            Dimension::Angle => "rad",
            Dimension::Count => "(count)",
            Dimension::Dimensionless => "(ratio)",
        }
    }

    /// Human-readable name (matches the type name used in source).
    pub fn type_name(self) -> &'static str {
        match self {
            Dimension::Length => "Length",
            Dimension::Angle => "Angle",
            Dimension::Count => "Count",
            Dimension::Dimensionless => "Dimensionless",
        }
    }

    /// Whether this dimension behaves as a dimensionless scalar (a count or a
    /// pure ratio). Such operands multiply/divide *into* a dimensioned operand
    /// without changing its dimension.
    pub fn is_scalar_like(self) -> bool {
        matches!(self, Dimension::Count | Dimension::Dimensionless)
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
    /// Two scalar-likes yield `Count`. Multiplying two genuinely dimensioned
    /// operands (`Length * Length`, `Length * Angle`) has no representable
    /// product dimension in the M0 system and is a mismatch (`None`).
    ///
    /// Named `combine_mul` (not `mul`) to avoid shadowing `std::ops::Mul`.
    pub fn combine_mul(self, other: Dimension) -> Option<Dimension> {
        match (self.is_scalar_like(), other.is_scalar_like()) {
            (true, true) => Some(Dimension::Count),
            (false, true) => Some(self),
            (true, false) => Some(other),
            // Two dimensioned operands: no area/torque dimension exists in M0.
            (false, false) => None,
        }
    }

    /// Combine two dimensions under division.
    ///
    /// - `X / scalar -> X` (dividing by a count/ratio preserves the dimension).
    /// - `X / X -> Dimensionless` (like dimensions cancel to a pure ratio).
    /// - `scalar / scalar -> Count`.
    /// - `X / Y` for distinct dimensioned `X`, `Y` (e.g. `Length / Angle`) has no
    ///   representable quotient dimension and is a mismatch (`None`).
    ///
    /// Named `combine_div` (not `div`) to avoid shadowing `std::ops::Div`.
    pub fn combine_div(self, other: Dimension) -> Option<Dimension> {
        match (self.is_scalar_like(), other.is_scalar_like()) {
            // scalar / scalar -> Count.
            (true, true) => Some(Dimension::Count),
            // X / scalar -> X (dividing by a count/ratio preserves dimension).
            (false, true) => Some(self),
            // scalar / dimensioned -> no representable dimension (e.g. 1 / Length).
            (true, false) => None,
            // dimensioned / dimensioned: cancel iff identical, else mismatch.
            (false, false) => {
                if self == other {
                    Some(Dimension::Dimensionless)
                } else {
                    None
                }
            }
        }
    }
}

/// A dimensioned scalar value: a magnitude in canonical base units plus its
/// dimension. This is the runtime value of every numeric expression in the
/// evaluator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quantity {
    /// Magnitude in canonical base units (mm for Length, rad for Angle, the
    /// raw count for Count).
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
    /// (`Length * Count -> Length`). Two genuinely dimensioned operands have no
    /// product dimension in M0 and yield `Err`.
    ///
    /// An overflowing product (two large finite magnitudes whose product is no
    /// longer representable) is rejected as a non-finite result rather than
    /// returned as `Ok(inf)`, mirroring how [`Quantity::checked_div`] rejects a
    /// zero divisor — so the IR's invariant that every dimensioned value is finite
    /// holds, and a non-finite magnitude can never flow into the geometry backend.
    pub fn checked_mul(self, other: Quantity) -> Result<Quantity, UnitError> {
        match self.dim.combine_mul(other.dim) {
            Some(dim) => finite(self.value * other.value, dim),
            None => Err(UnitError::mismatch("multiply", self.dim, other.dim)),
        }
    }

    /// Checked division: combines dimensions per [`Dimension::combine_div`]
    /// (`Length / Length -> Dimensionless`, `Length / Count -> Length`).
    /// Division by zero is reported as a `UnitError` rather than producing a
    /// non-finite value, so the evaluator never silently yields `inf`/`NaN`.
    pub fn checked_div(self, other: Quantity) -> Result<Quantity, UnitError> {
        let dim = self
            .dim
            .combine_div(other.dim)
            .ok_or_else(|| UnitError::mismatch("divide", self.dim, other.dim))?;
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
/// `atan2(Length, Length) -> Angle`, `sqrt(Dimensionless) -> Dimensionless`. ONE table
/// shared by the evaluator (`eval::is_builtin` + its dispatch), the side-effect-free
/// const folders (`eval::const_quantity_pure`, `configure::const_eval_default`), so the
/// phases can never disagree on which names are math builtins. The static signatures
/// live in `typeck::builtin`.
pub const MATH_BUILTINS: [&str; 5] = ["sin", "cos", "tan", "atan2", "sqrt"];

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
    let arity = if name == "atan2" { 2 } else { 1 };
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
            // "sqrt"
            let v = args[0];
            if !v.dim.is_scalar_like() {
                return Some(Err(wrong_dim(
                    "a dimensionless number (sqrt of a Length/Angle has no dimension in datum)",
                    v.dim,
                )));
            }
            if v.value < 0.0 {
                return Some(Err(MathError::Domain(format!(
                    "sqrt({}) is undefined: the argument is negative",
                    v.value
                ))));
            }
            v.value.sqrt()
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
        Err(MathError::Domain(format!("`{name}` produced a non-finite result")))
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
}

/// Interpret a numeric literal's `(value, unit_suffix)` into a canonical
/// [`Quantity`]. An empty suffix on a value with a decimal point is treated as a
/// bare `Length`-less real — but in M0 a unit-less real is only valid where a
/// `Count`-like bare number is expected; the type checker resolves that. Here
/// we map the *suffix* to a dimension and canonicalize the magnitude:
/// - `"mm"`  -> Length, value as-is (already mm)
/// - `"rad"` -> Angle, value as-is (already rad)
/// - `"deg"` -> Angle, value * pi/180 (canonicalize to rad)
/// - `""`    -> a dimensionless real (Count-compatible); value as-is
///
/// Returns `Err` only for an unknown suffix (which the lexer should never
/// produce, but we stay total).
pub fn quantity_from_literal(value: f64, unit_suffix: &str) -> Result<Quantity, UnitError> {
    match unit_suffix {
        "mm" => Ok(Quantity::mm(value)),
        "rad" => Ok(Quantity::rad(value)),
        "deg" => Ok(Quantity::rad(value * std::f64::consts::PI / 180.0)),
        "" => Ok(Quantity::count(value)),
        other => Err(UnitError {
            message: format!("unknown unit suffix `{}`", other),
        }),
    }
}

/// Split a numeric slice like `"2.0mm"`, `"20deg"`, or `"2.0"` into
/// `(magnitude_text, unit_suffix)`. Returns the leading numeric portion and the
/// trailing unit (or `""` when there is none).
///
/// The single source of truth shared by the lexer (token classification) and
/// the parser (literal interpretation); the `Number` regex only ever produces a
/// numeric prefix followed by one of the known suffixes (`mm`/`deg`/`rad`) or
/// nothing, so this split is exact.
pub fn split_unit(slice: &str) -> (&str, &str) {
    for suffix in ["mm", "deg", "rad"] {
        if let Some(num) = slice.strip_suffix(suffix) {
            return (num, suffix);
        }
    }
    (slice, "")
}

/// Map a unit suffix directly to the dimension it denotes (no magnitude
/// conversion). Used by the type checker, which works on dimensions not values.
pub fn dimension_of_suffix(unit_suffix: &str) -> Option<Dimension> {
    match unit_suffix {
        "mm" => Some(Dimension::Length),
        "rad" | "deg" => Some(Dimension::Angle),
        "" => Some(Dimension::Count),
        _ => None,
    }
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

#[cfg(test)]
mod tests {
    use super::*;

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
    fn length_times_length_has_no_dimension() {
        // M0 has no area dimension, so this must be rejected, not silently typed.
        let a = Quantity::mm(2.0);
        let b = Quantity::mm(3.0);
        assert!(a.checked_mul(b).is_err());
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
                matches!(math_builtin(name, &args), Some(Err(MathError::Signature(_)))),
                "{name}{args:?} must be a signature error"
            );
        }
    }
}
