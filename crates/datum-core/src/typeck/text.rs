//! Type rules of a `Text`: what `label` prints, and what a text is not made for.

use super::{Checker, Scope};
use crate::ast::{Arg, BinOp, Expr};
use crate::span::Span;
use crate::text::call::{align_word, is_word, TextCall};
use crate::types::Type;
use crate::units::Dimension;

/// Whether `label` prints a value of type `t`.
fn prints(t: &Type) -> bool {
    use Dimension as D;
    matches!(
        t,
        Type::Text | Type::Scalar(D::Count | D::Dimensionless | D::Length | D::Angle) | Type::Error
    )
}

/// A unit that is one source literal, for a dimension `label` does not print.
fn unit_literal(t: &Type) -> Option<&'static str> {
    match t {
        Type::Scalar(Dimension::Force) => Some("N"),
        Type::Scalar(Dimension::Stress) => Some("MPa"),
        _ => None,
    }
}

/// The option of `text_profile` a value of type `t` can be for.
fn option_for(t: &Type) -> Option<&'static str> {
    match t {
        Type::Scalar(Dimension::Length) => Some("stroke"),
        Type::Font => Some("font"),
        _ => None,
    }
}

impl Checker {
    /// `text_profile(content, height, …options) -> Profile` and
    /// `text_width(content, height, …options) -> Length`.
    pub(super) fn check_text_call(
        &mut self,
        name: &str,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> Type {
        let ret = match name {
            "text_width" => Type::length(),
            _ => Type::Profile,
        };
        // A bare word has no type, neither behind `align:` nor where that is missing.
        let known = |scope: &Scope, a: &Arg| match &a.value {
            Expr::Ident { name, .. } => scope.lookup(name).is_some(),
            _ => true,
        };
        let types: Vec<(Span, Type)> = args
            .iter()
            .map(|a| {
                let word = is_word(name, a)
                    || (a.name.is_none() && align_word(&a.value).is_some() && !known(scope, a));
                let t = if word {
                    Type::Error
                } else {
                    self.infer_expr(&a.value, scope)
                };
                (a.value.span(), t)
            })
            .collect();
        let type_of = |e: &Expr| {
            let found = types.iter().find(|(at, _)| *at == e.span());
            found.map_or(Type::Error, |(_, t)| t.clone())
        };
        let call = match TextCall::read(name, args, span, &|e| option_for(&type_of(e))) {
            Ok(call) => call,
            Err(d) => {
                self.diagnostics.push(d);
                return ret;
            }
        };
        let wanted = [
            ("argument 1", Some(call.content), Type::Text),
            ("argument 2", Some(call.height), Type::length()),
            ("`stroke:`", call.stroke, Type::length()),
            ("`font:`", call.font, Type::Font),
        ];
        for (what, value, want) in wanted {
            let Some(value) = value else { continue };
            let found = type_of(value);
            if !found.assignable_to(&want) {
                self.error(
                    format!(
                        "{what} of `{name}` expects `{}`, found `{}`",
                        want.display(),
                        found.display()
                    ),
                    value.span(),
                );
            }
        }
        ret
    }

    /// The arguments of `label(a, b, …)`, already inferred as `types`: a Text, a number, a Length or
    /// an Angle each, or a spread list of them (`E0110`).
    pub(super) fn check_label_args(&mut self, args: &[Arg], types: &[Type], scope: &mut Scope) {
        for (arg, t) in args.iter().zip(types) {
            if let Expr::Spread { list, .. } = &arg.value {
                // `check_builtin_args` has reported what is wrong with the list itself.
                let reported = self.diagnostics.len();
                let list_type = self.infer_expr(list, scope);
                self.diagnostics.truncate(reported);
                if let Type::List(element) = list_type {
                    self.check_printed(&element, arg.value.span());
                }
            } else {
                self.check_printed(t, arg.value.span());
            }
        }
    }

    fn check_printed(&mut self, t: &Type, span: Span) {
        if prints(t) {
            return;
        }
        let fix = match (t, unit_literal(t)) {
            (_, Some(unit)) => {
                format!("divide it by its unit and name the unit, `label(x / 1{unit}, \"{unit}\")`")
            }
            (Type::Scalar(_), None) => "divide it by its unit and name the unit".to_string(),
            (Type::List(t), None) if prints(t) => "spread the list, `label(..xs)`".to_string(),
            _ => "it prints a Text, a number, a Length or an Angle".to_string(),
        };
        self.error_code(
            format!("`label` cannot print `{}`: {fix}", t.display()),
            span,
            "E0110",
        );
    }

    /// `a op b` where one side is a Text, or `-t` as the operator `-` (`E0110`).
    pub(super) fn text_operand(&mut self, op: BinOp, span: Span) {
        let why = if op.is_comparison() {
            "a Text cannot be compared: compare the number or the choice it was made from"
        } else if op == BinOp::Add {
            "`+` does not join texts: write `label(a, b)`"
        } else {
            "a Text is not a number: calculate first, then print the result with `label`"
        };
        self.error_code(why, span, "E0110");
    }
}
