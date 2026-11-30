//! Model expressions as FUSION expression text (FUSION.md §3).
//!
//! - Every literal carries its unit (`60 mm`, `30 deg`, `0.5 rad`; a count is bare): a
//!   bare number would take the parameter's unit, and in an angle context it is DEGREES.
//! - Parameters are written as `{name}` placeholders with the DATUM name; the script's
//!   `E()` replaces each by the Fusion name it resolved at run time. A derived parameter's
//!   formula appearing inside an expression is written as that parameter (`{dd}`), so a
//!   change of its drivers follows through Fusion's own dependency.
//! - Functions use `;` between arguments; `min` / `max` take exactly two; `PI` (never
//!   `pi`). datum's tracked functions (`sin cos tan asin acos sqrt min max`) all exist in
//!   Fusion; `atan2` / `hypot` are never tracked nodes (Phase 1), so never printed.
//! - Trig arguments are angle-typed in datum (an `Angle` parameter or an expression with an
//!   explicit `rad`/`deg` literal), so Fusion never reads a bare number as degrees there.
//! - Printing is iterative (no recursion on the expression depth) and bounded by
//!   [`MAX_EXPR_LEN`].

use std::collections::BTreeMap;

use crate::model::{Dimension, ExprArena, ExprId, Func, Node, ParamModel, ParamRole, Quantity};

/// The longest expression the writer emits (an expression past it is reported).
pub(crate) const MAX_EXPR_LEN: usize = 16 * 1024;

/// Why an expression cannot be printed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum PrintError {
    TooLong,
    UnknownNode(usize),
    /// A literal of a dimension Fusion cannot spell.
    Dimension(String),
}

impl PrintError {
    pub(crate) fn message(&self) -> String {
        match self {
            PrintError::TooLong => format!("expression longer than {MAX_EXPR_LEN} characters"),
            PrintError::UnknownNode(i) => format!("no expression node #{i}"),
            PrintError::Dimension(d) => format!("a literal of dimension {d} has no Fusion unit"),
        }
    }
}

/// A plain number: integers without a fraction, else Rust's shortest round-trip form
/// (`0.1`, `1e-9`); `-0` prints as `0`.
pub(crate) fn number(v: f64) -> String {
    if v == 0.0 {
        "0".to_string()
    } else if v.fract() == 0.0 && v.abs() < 1e15 {
        format!("{}", v as i64)
    } else {
        format!("{v:?}")
    }
}

/// An angle in radians as a literal: whole-ish degrees (`30 deg`) when that reads back to
/// the same radians bit for bit, else radians (`0.5 rad`).
fn angle_literal(rad: f64) -> String {
    let d = rad.to_degrees();
    let r = (d * 1e9).round() / 1e9;
    if r.to_radians().to_bits() == rad.to_bits() {
        format!("{} deg", number(r))
    } else {
        format!("{} rad", number(rad))
    }
}

/// A literal of `q`: its text and whether it carries a unit (then it is parenthesized
/// as an operand of `*` / `/`).
pub(crate) fn literal(q: Quantity) -> Result<(String, bool), PrintError> {
    let v = q.value;
    if q.dim.is_scalar_like() {
        if v.to_bits() == std::f64::consts::PI.to_bits() {
            return Ok(("PI".to_string(), false));
        }
        return Ok((number(v), false));
    }
    if q.dim == Dimension::Length {
        return Ok((format!("{} mm", number(v)), true));
    }
    if q.dim == Dimension::Angle {
        return Ok((angle_literal(v), true));
    }
    // Any other dimension: the number times its base units, spelled out.
    let [mass, length, time, angle] = q.dim.exponents();
    let factor = 1000f64.powi(i32::from(mass));
    if !(v * factor).is_finite() {
        return Err(PrintError::Dimension(q.dim.type_name().into_owned()));
    }
    let mut s = format!("({}", number(v * factor));
    for (unit, e) in [("kg", mass), ("mm", length), ("s", time), ("rad", angle)] {
        for _ in 0..e.unsigned_abs() {
            s.push_str(if e > 0 { " * 1 " } else { " / 1 " });
            s.push_str(unit);
        }
    }
    s.push(')');
    Ok((s, false))
}

/// The Fusion unit of a user parameter of dimension `dim`, and the factor from datum's
/// canonical value to Fusion's INTERNAL value (cm, rad, kg, …).
pub(crate) fn param_unit(dim: Dimension) -> Option<(&'static str, f64)> {
    Some(if dim.is_scalar_like() {
        ("", 1.0)
    } else if dim == Dimension::Length {
        ("mm", 0.1)
    } else if dim == Dimension::Angle {
        ("deg", 1.0)
    } else if dim == Dimension::Area {
        ("mm^2", 0.01)
    } else if dim == Dimension::Volume {
        ("mm^3", 0.001)
    } else if dim == Dimension::Force {
        // kg·cm/s² = 0.01 N.
        ("N", 100.0)
    } else if dim == Dimension::Stress {
        // `30 MPa` evaluates to 300000 (FUSION.md §3.1).
        ("MPa", 10000.0)
    } else if dim == Dimension::Mass {
        ("kg", 1000.0)
    } else if dim == Dimension::Time {
        ("s", 1.0)
    } else {
        return None;
    })
}

/// The printer: knows which nodes are parameters.
pub(crate) struct Printer<'a> {
    arena: &'a ExprArena,
    /// node → (declaration index, datum name): free leaves and derived formulas (the
    /// first parameter wins a shared formula).
    named: BTreeMap<ExprId, (usize, &'a str, bool)>,
    /// STRUCTURAL parameters' nodes → their default: no CAD parameter can follow them
    /// (they fix how much geometry there is), so they print as the literal at export.
    fixed: BTreeMap<ExprId, Quantity>,
}

impl<'a> Printer<'a> {
    pub(crate) fn new(model: &'a ParamModel) -> Self {
        let mut named = BTreeMap::new();
        let mut fixed = BTreeMap::new();
        for (i, p) in model.params.iter().enumerate() {
            let (id, free) = match p.role {
                ParamRole::Free { leaf } => (leaf, true),
                ParamRole::Derived { expr } => (expr, false),
            };
            if p.structural {
                fixed.entry(id).or_insert(p.default);
                continue;
            }
            named.entry(id).or_insert((i, p.name.as_str(), free));
        }
        Printer {
            arena: &model.arena,
            named,
            fixed,
        }
    }

    /// The constant `id` prints as: a literal, or a structural parameter's default.
    fn constant(&self, id: ExprId) -> Option<Quantity> {
        if let Some(q) = self.fixed.get(&id) {
            return Some(*q);
        }
        match self.arena.get(id).map(|n| &n.node) {
            Some(Node::Const(q)) => Some(*q),
            _ => None,
        }
    }

    /// The name a node prints as, when parameters `0..limit` may be named.
    fn name(&self, id: ExprId, limit: usize) -> Option<&'a str> {
        match self.named.get(&id) {
            Some(&(_, n, true)) => Some(n),
            Some(&(i, n, false)) if i < limit => Some(n),
            _ => None,
        }
    }

    /// Precedence: `+ -` 1, `* /` 2, a negation / negative literal 3, an atom 4.
    fn prec(&self, id: ExprId, limit: usize) -> u8 {
        if self.name(id, limit).is_some() {
            return 4;
        }
        if let Some(q) = self.constant(id) {
            return if q.value < 0.0 { 3 } else { 4 };
        }
        match self.arena.get(id).map(|n| &n.node) {
            Some(Node::Add(..) | Node::Sub(..)) => 1,
            Some(Node::Mul(..) | Node::Div(..)) => 2,
            Some(Node::Neg(_)) => 3,
            _ => 4,
        }
    }

    /// Whether node `id` prints as a literal with a unit.
    fn unit_literal(&self, id: ExprId, limit: usize) -> bool {
        self.name(id, limit).is_none()
            && self
                .constant(id)
                .is_some_and(|q| q.dim == Dimension::Length || q.dim == Dimension::Angle)
    }

    /// `id` as Fusion text, naming parameters `0..limit` (derived ones) and every free
    /// parameter as `{name}`.
    pub(crate) fn print(&self, id: ExprId, limit: usize) -> Result<String, PrintError> {
        enum Piece {
            Node(ExprId, bool),
            Text(&'static str),
        }
        let mut out = String::new();
        let mut work = vec![Piece::Node(id, false)];
        while let Some(piece) = work.pop() {
            if out.len() > MAX_EXPR_LEN {
                return Err(PrintError::TooLong);
            }
            let (id, paren) = match piece {
                Piece::Text(s) => {
                    out.push_str(s);
                    continue;
                }
                Piece::Node(id, paren) => (id, paren),
            };
            if paren {
                out.push('(');
                work.push(Piece::Text(")"));
            }
            if let Some(n) = self.name(id, limit) {
                out.push('{');
                out.push_str(n);
                out.push('}');
                continue;
            }
            if let Some(q) = self.fixed.get(&id) {
                out.push_str(&literal(*q)?.0);
                continue;
            }
            let node = self
                .arena
                .get(id)
                .ok_or(PrintError::UnknownNode(id.index()))?;
            let (a, op, b, p) = match &node.node {
                Node::Param { name, .. } => {
                    // A leaf no parameter declares (validation rejects it).
                    out.push('{');
                    out.push_str(name);
                    out.push('}');
                    continue;
                }
                Node::Const(q) => {
                    out.push_str(&literal(*q)?.0);
                    continue;
                }
                Node::Neg(a) => {
                    out.push('-');
                    work.push(Piece::Node(*a, self.prec(*a, limit) < 4));
                    continue;
                }
                Node::Call { func, args } => {
                    out.push_str(match func {
                        Func::Sin => "sin",
                        Func::Cos => "cos",
                        Func::Tan => "tan",
                        Func::Asin => "asin",
                        Func::Acos => "acos",
                        Func::Sqrt => "sqrt",
                        Func::Min => "min",
                        Func::Max => "max",
                    });
                    out.push('(');
                    work.push(Piece::Text(")"));
                    for (i, a) in args.iter().enumerate().rev() {
                        work.push(Piece::Node(*a, false));
                        if i > 0 {
                            work.push(Piece::Text("; "));
                        }
                    }
                    continue;
                }
                Node::Add(a, b) => (*a, " + ", *b, 1),
                Node::Sub(a, b) => (*a, " - ", *b, 1),
                Node::Mul(a, b) => (*a, " * ", *b, 2),
                Node::Div(a, b) => (*a, " / ", *b, 2),
            };
            let operand_paren = |c: ExprId, right: bool| {
                let cp = self.prec(c, limit);
                cp < p || (right && cp == p) || cp == 3 || (p == 2 && self.unit_literal(c, limit))
            };
            work.push(Piece::Node(b, operand_paren(b, true)));
            work.push(Piece::Text(op));
            work.push(Piece::Node(a, operand_paren(a, false)));
        }
        if out.len() > MAX_EXPR_LEN {
            return Err(PrintError::TooLong);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::ModelBuilder;

    #[test]
    fn literals_carry_units_and_full_precision() {
        assert_eq!(literal(Quantity::mm(60.0)).unwrap().0, "60 mm");
        assert_eq!(literal(Quantity::mm(0.1)).unwrap().0, "0.1 mm");
        assert_eq!(literal(Quantity::mm(1e-9)).unwrap().0, "1e-9 mm");
        assert_eq!(
            literal(Quantity::rad(30f64.to_radians())).unwrap().0,
            "30 deg"
        );
        assert_eq!(literal(Quantity::rad(0.5)).unwrap().0, "0.5 rad");
        assert_eq!(literal(Quantity::count(4.0)).unwrap().0, "4");
        assert_eq!(
            literal(Quantity::ratio(std::f64::consts::PI)).unwrap().0,
            "PI"
        );
        assert_eq!(
            literal(Quantity::new(9.0, Dimension::Area)).unwrap().0,
            "(9 * 1 mm * 1 mm)"
        );
    }

    #[test]
    fn expressions_print_with_fusion_syntax_and_parameter_names() {
        let mut b = ModelBuilder::new("t");
        b.param("w", Quantity::mm(40.0)).unwrap();
        b.param("h", Quantity::mm(20.0)).unwrap();
        b.param("a", Quantity::rad(0.5)).unwrap();
        b.derived("dd", "w * 2 + 3mm").unwrap();
        let e1 = b.e("(dd - h) / 2").unwrap();
        let e2 = b.e("max(w, h * 3) - -2mm").unwrap();
        let e3 = b.e("w * sin(a) / 4mm").unwrap();
        let e4 = b.e("-(w + h)").unwrap();
        let m = b.finish().unwrap();
        let p = Printer::new(&m);
        let all = m.params.len();
        assert_eq!(p.print(e1, all).unwrap(), "({dd} - {h}) / 2");
        assert_eq!(p.print(e2, all).unwrap(), "max({w}; {h} * 3) - (-2 mm)");
        assert_eq!(p.print(e3, all).unwrap(), "{w} * sin({a}) / (4 mm)");
        assert_eq!(p.print(e4, all).unwrap(), "-({w} + {h})");
        // The derived parameter's own definition is printed expanded.
        let dd = match m.param("dd").unwrap().role {
            ParamRole::Derived { expr } => expr,
            _ => unreachable!(),
        };
        assert_eq!(p.print(dd, 3).unwrap(), "{w} * 2 + 3 mm");
    }
}
