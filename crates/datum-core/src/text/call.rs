//! The arguments of `text_profile` and `text_width`: the text and the letter height by position, the
//! options by name.

use super::layout::Align;
use crate::ast::{Arg, Expr};
use crate::diag::{Diagnostic, Label};
use crate::span::{Span, Spanned};

/// Whether `name` is a builtin that takes the arguments of a [`TextCall`].
pub(crate) fn is_text_call(name: &str) -> bool {
    matches!(name, "text_profile" | "text_width")
}

/// Whether `arg` of a call of the builtin `callee` is a bare word and no value: that of `align:`.
pub(crate) fn is_word(callee: &str, arg: &Arg) -> bool {
    is_text_call(callee)
        && matches!(arg.value, Expr::Ident { .. })
        && arg.name.as_ref().is_some_and(|n| n.node == "align")
}

/// The options of `text_profile`, each with an example.
const OPTIONS: [(&str, &str); 3] = [
    ("stroke", "stroke: 0.8mm"),
    ("font", "font: brand"),
    ("align", "align: center"),
];

/// The options `name` takes. A text is as wide with every `align`.
fn options(name: &str) -> &'static [(&'static str, &'static str)] {
    if name == "text_width" {
        &OPTIONS[..2]
    } else {
        &OPTIONS
    }
}

/// A call of `text_profile` or `text_width`.
pub(crate) struct TextCall<'a> {
    pub(crate) content: &'a Expr,
    pub(crate) height: &'a Expr,
    pub(crate) stroke: Option<&'a Expr>,
    pub(crate) font: Option<&'a Expr>,
    pub(crate) align: Align,
}

impl<'a> TextCall<'a> {
    /// Read the arguments of a call of `name`, or say what is wrong with them (`E0542`).
    /// `option_for` knows the option the value of an argument without a name is for.
    pub(crate) fn read(
        name: &str,
        args: &'a [Arg],
        span: Span,
        option_for: &dyn Fn(&Expr) -> Option<&'static str>,
    ) -> Result<TextCall<'a>, Diagnostic> {
        let refuse =
            |message: String, at: Span| Err(Diagnostic::error(message, at).with_code("E0542"));
        let all = || {
            let examples: Vec<String> = options(name)
                .iter()
                .map(|(_, example)| format!("`{example}`"))
                .collect();
            examples.join(", ")
        };
        let positional: Vec<&Arg> = args.iter().filter(|a| a.name.is_none()).collect();
        // The text and the height, then the options.
        let late = args.iter().take(2).find(|a| a.name.is_some());
        let (&[content, height, ref more @ ..], None) = (&positional[..], late) else {
            let hint = match right_call(name, args, option_for) {
                Some(call) => format!("write `{call}`"),
                None => format!("`{name}(\"M6\", 5mm)`"),
            };
            return refuse(
                format!(
                    "`{name}` takes the text and the letter height first, without names: {hint}"
                ),
                late.map_or(span, |a| a.span),
            );
        };
        if let Some(extra) = more.first() {
            let hint = match right_call(name, args, option_for) {
                Some(call) => format!("write `{call}`"),
                None => format!("the options are {}", all()),
            };
            return refuse(
                format!("`{name}` takes its options by name: {hint}"),
                extra.span,
            );
        }
        let mut call = TextCall {
            content: &content.value,
            height: &height.value,
            stroke: None,
            font: None,
            align: Align::Left,
        };
        let mut given: Vec<&Spanned<String>> = Vec::new();
        for arg in &args[2..] {
            let Some(option) = &arg.name else { continue };
            let word = option.node.as_str();
            if !options(name).iter().any(|(o, _)| *o == word) {
                let why = match word {
                    "align" => "the width is the same with every `align`".to_string(),
                    _ => format!("the options are {}", all()),
                };
                return refuse(
                    format!("`{name}` has no option `{word}`: {why}"),
                    option.span,
                );
            }
            let clash = |g: &&&Spanned<String>| {
                g.node == word
                    || matches!(
                        (g.node.as_str(), word),
                        ("font", "stroke") | ("stroke", "font")
                    )
            };
            if let Some(first) = given.iter().find(clash) {
                let message = if first.node == word {
                    format!("`{word}` is given twice")
                } else {
                    "`font` and `stroke` exclude each other: the letters of a font have their own \
                     stroke"
                        .to_string()
                };
                return refuse(message, option.span)
                    .map_err(|d| d.with_label(Label::new(first.span, "the first one")));
            }
            given.push(option);
            match word {
                "stroke" => call.stroke = Some(&arg.value),
                "font" => call.font = Some(&arg.value),
                _ => {
                    call.align = align_word(&arg.value).ok_or_else(|| {
                        Diagnostic::error(
                            format!(
                                "`align:` takes one of the words `left`, `center` and `right`, not `{}`",
                                crate::pretty::format_expr(&arg.value)
                            ),
                            arg.value.span(),
                        )
                        .with_code("E0542")
                    })?;
                }
            }
        }
        Ok(call)
    }
}

/// The alignment a bare word names.
pub(crate) fn align_word(e: &Expr) -> Option<Align> {
    match e {
        Expr::Ident { name, .. } => match name.as_str() {
            "left" => Some(Align::Left),
            "center" => Some(Align::Center),
            "right" => Some(Align::Right),
            _ => None,
        },
        _ => None,
    }
}

/// The call with the same values, written right: the text and the height first, a name for every
/// other value. `None` where that needs a guess.
fn right_call(
    name: &str,
    args: &[Arg],
    option_for: &dyn Fn(&Expr) -> Option<&'static str>,
) -> Option<String> {
    let (unnamed, mut rest): (Vec<Arg>, Vec<Arg>) =
        args.iter().cloned().partition(|a| a.name.is_none());
    let mut unnamed = unnamed.into_iter();
    let mut all = vec![unnamed.next()?, unnamed.next()?];
    for mut arg in unnamed {
        let word = align_word(&arg.value).map(|_| "align");
        let option = option_for(&arg.value).or(word)?;
        arg.name = Some(Spanned::new(option.to_string(), arg.span));
        rest.push(arg);
    }
    all.append(&mut rest);
    let span = Span::new(0, 0);
    let right = TextCall::read(name, &all, span, &|_| None).is_ok();
    let callee = Box::new(Expr::Ident {
        name: name.to_string(),
        span,
    });
    let args = all;
    right.then(|| crate::pretty::format_expr(&Expr::Call { callee, args, span }))
}
