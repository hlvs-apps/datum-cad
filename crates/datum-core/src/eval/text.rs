//! `Text` values: literals, `label`, and the numbers a text was made from.

use std::collections::BTreeMap;

use super::{unmangle_name, Abort, EvalOut, Evaluator, Scope, Value};
use crate::ast::{Arg, Expr, FnDecl, FnParam};
use crate::diag::Diagnostic;
use crate::ir::{Profile, ProfileId};
use crate::param::{ExprId, Sym};
use crate::span::Span;
use crate::text::call::TextCall;
use crate::text::kept::Kept;
use crate::text::label::{advice, in_full, print};
use crate::text::{
    content, layout, needs_one_outline, size, FontLetters, LetterSource, TextProfile,
    FUEL_PER_CHARACTER, MAX_TEXT_CHARS,
};
use crate::units::{Dimension, Quantity};

/// A number and how the parametric shadow tracks it.
type Number = (Quantity, Sym<ExprId>);

/// A text of at most [`MAX_TEXT_CHARS`] characters.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct Text {
    content: String,
    /// The numbers printed in it that a parameter may move, in reading order; filled in a parametric
    /// evaluation only. Each prints at least one character, so there are never more of them.
    numbers: Vec<Number>,
}

impl Text {
    pub(super) fn numbers(&self) -> &[Number] {
        &self.numbers
    }

    pub(super) fn content(&self) -> &str {
        &self.content
    }

    /// How many characters it has.
    pub(super) fn chars(&self) -> u64 {
        self.content.chars().count() as u64
    }
}

/// The texts among the `fields` of a struct value, by name.
pub(super) fn text_fields(fields: BTreeMap<String, Value>) -> BTreeMap<String, String> {
    let text = |(name, value)| match value {
        Value::Text(t) => Some((name, t.content)),
        _ => None,
    };
    fields.into_iter().filter_map(text).collect()
}

impl Evaluator<'_> {
    /// A text literal.
    pub(super) fn eval_str(&mut self, value: &str, span: Span) -> EvalOut<Value> {
        let mut text = Text::default();
        self.append(&mut text, value, &[], span)?;
        Ok(Value::Text(text))
    }

    /// `label(a, b, …)`: the values as one text, one after the other.
    pub(super) fn eval_label(
        &mut self,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let mut text = Text::default();
        for (value, at) in self.eval_positional_args("label", args, scope)? {
            let kind = value.kind_name();
            let piece = match value {
                Value::Text(t) => Some(t),
                Value::Number(q, sym) => print(q).map(|printed| {
                    if printed.vanished && self.label_warned.insert(at) {
                        let arg = args.iter().map(|a| &a.value).find(|a| a.span() == at);
                        let arg = arg.filter(|a| !matches!(a, Expr::Spread { .. }));
                        self.diagnostics.push(vanished(q, &printed.text, arg, at));
                    }
                    let moves = self.param.is_some() && sym != Sym::Const;
                    Text {
                        content: printed.text,
                        numbers: moves.then_some((q, sym)).into_iter().collect(),
                    }
                }),
                _ => None,
            };
            let Some(piece) = piece else {
                self.fatal(
                    format!(
                        "`label` prints a text, a number, a length or an angle, not this {kind}"
                    ),
                    at,
                    "E0329",
                );
                return Err(Abort);
            };
            self.append(&mut text, &piece.content, &piece.numbers, span)?;
        }
        Ok(Value::Text(text))
    }

    /// Put `piece` and the `numbers` in it at the end of `text`, one step of fuel per character.
    fn append(
        &mut self,
        text: &mut Text,
        piece: &str,
        numbers: &[Number],
        span: Span,
    ) -> EvalOut<()> {
        let length = text.content.chars().count() + piece.chars().count();
        if length > MAX_TEXT_CHARS {
            self.fatal(
                format!("a text has at most {MAX_TEXT_CHARS} characters, this one has {length}"),
                span,
                "E0540",
            );
            return Err(Abort);
        }
        self.spend_n(piece.chars().count() as u64, span)?;
        text.content.push_str(piece);
        text.numbers.extend_from_slice(numbers);
        Ok(())
    }

    /// `text_profile(content, height, …options)` and `text_width(content, height, …options)`.
    pub(super) fn eval_text_call(
        &mut self,
        name: &str,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let call = match TextCall::read(name, args, span, &|_| None) {
            Ok(call) => call,
            Err(d) => {
                self.diagnostics.push(d);
                self.aborted = true;
                return Err(Abort);
            }
        };
        let text = match self.eval_expr(call.content, scope)? {
            Value::Text(text) => text,
            other => {
                return self.bad_arg(name, 0, "a text", other.kind_name(), call.content.span())
            }
        };
        let height = self.text_size(name, 1, call.height, scope)?;
        let mut sizes = vec![height];
        if let Some(stroke) = call.stroke {
            sizes.push(self.text_size(name, 2, stroke, scope)?);
        }
        let (height, stroke) = (height.0.value, sizes.get(1).map(|s| s.0.value));
        if let Some(why) = size::bad_height(height) {
            self.fatal(why, call.height.span(), "E0543");
            return Err(Abort);
        }
        let made = if let Some(font) = call.font {
            let font = match self.eval_expr(font, scope)? {
                Value::Font(font) => font,
                other => {
                    self.fatal(
                        format!("`font:` must be a font, found {}", other.kind_name()),
                        font.span(),
                        "E0329",
                    );
                    return Err(Abort);
                }
            };
            let source = format!("the font `{}`", font.name());
            let letters = FontLetters::new(font, height);
            self.set_text(&text, &call, height, &letters, &source, span)?
        } else {
            let letters = size::technical(&text.content, height, stroke).map_err(|why| {
                let at = call.stroke.unwrap_or(call.height).span();
                self.fatal(why, at, "E0543");
                Abort
            })?;
            let made = std::mem::take(&mut self.letters);
            let kept = Kept { letters, made };
            let source = "the technical lettering";
            let set = self.set_text(&text, &call, height, &kept, source, span);
            self.letters = kept.made;
            set?
        };
        if name == "text_width" {
            let moved = self.record_text(None, &text, &sizes, span);
            let width = made.bounds().map_or(0.0, |b| b.max.0 - b.min.0) + moved;
            let fixed = text.numbers.is_empty() && sizes.iter().all(|s| s.1 == Sym::Const);
            let width = Quantity::mm(width);
            let sym = match self.param.as_mut() {
                _ if fixed => Sym::Const,
                None => Sym::Untracked,
                Some(st) => {
                    let (nodes, guards) = (st.nodes(), st.guard_count());
                    let sym = st.width(width);
                    self.charge_param(nodes, guards, span)?;
                    sym
                }
            };
            return Ok(Value::Number(width, sym));
        }
        let id = self.design.add_profile(Profile::Text(Box::new(made)));
        self.record_text(Some(id), &text, &sizes, span);
        Ok(Value::Profile(id))
    }

    /// Argument `i` of `name` as a profile of one closed outline, which a text is not (`E0545`).
    pub(super) fn arg_outline(
        &mut self,
        name: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<ProfileId> {
        let id = self.arg_profile(name, argv, i, span)?;
        self.one_outline(name, id, argv.get(i).map_or(span, |a| a.1))
    }

    pub(super) fn one_outline(
        &mut self,
        name: &str,
        id: ProfileId,
        at: Span,
    ) -> EvalOut<ProfileId> {
        if let Some(Profile::Text(_)) = self.design.profiles.get(id.0) {
            self.diagnostics.push(needs_one_outline(name, at));
            self.aborted = true;
            return Err(Abort);
        }
        Ok(id)
    }

    /// A length that says how large letters are.
    fn text_size(&mut self, name: &str, i: usize, e: &Expr, scope: &mut Scope) -> EvalOut<Number> {
        match self.eval_expr(e, scope)? {
            Value::Number(q, sym) if q.dim == Dimension::Length => Ok((q, sym)),
            other => self.bad_arg(name, i, "a length", other.kind_name(), e.span()),
        }
    }

    /// Set `text` as `call` says in `letters`, which messages call `source`. It is paid for before it
    /// is done.
    fn set_text(
        &mut self,
        text: &Text,
        call: &TextCall,
        height: f64,
        letters: &dyn LetterSource,
        source: &str,
        span: Span,
    ) -> EvalOut<TextProfile> {
        let text = &text.content;
        let refused = |this: &mut Self, why: &str| {
            this.fatal(why, call.content.span(), "E0540");
            Abort
        };
        content::check(text).map_err(|why| refused(self, why))?;
        self.spend_n(text.chars().count() as u64 * FUEL_PER_CHARACTER, span)?;
        if let Some(why) = letters.refusal(text) {
            return Err(refused(self, &why));
        }
        self.spend_n(letters.cost(text), span)?;
        let made = layout::set(text, letters, height, call.align).map_err(|missing| {
            refused(self, &content::no_letter(text, missing, letters, source))
        })?;
        if made.letters.is_empty() {
            return Err(refused(self, content::ONLY_BLANKS));
        }
        self.spend_n(layout::pairs_cost(&made), span)?;
        self.spend_n(layout::solid_cost(&made), span)?;
        Ok(made)
    }

    /// Bind the `Text` parameter `p` of `f`, which runs on its own, to its default.
    pub(super) fn bind_text_default(
        &mut self,
        f: &FnDecl,
        p: &FnParam,
        scope: &mut Scope,
    ) -> EvalOut<()> {
        let name = &p.name.node;
        let Some(default) = &p.default else {
            let function = unmangle_name(&f.name.node);
            self.fatal(
                format!("`{function}` is missing argument `{name}`"),
                p.name.span,
                "E0314",
            );
            return Err(Abort);
        };
        let value = self.eval_expr(default, scope)?;
        scope.bind(name.clone(), value);
        Ok(())
    }

    /// Record what the text of `profile`, or one that is measured, was made from: the numbers printed
    /// in `text` and the `sizes` (height, stroke) of its letters
    /// ([`crate::param::ParamRecord::texts`]). What to add to its width, 0 but in a check.
    fn record_text(
        &mut self,
        profile: Option<ProfileId>,
        text: &Text,
        sizes: &[Number],
        span: Span,
    ) -> f64 {
        self.param.as_mut().map_or(0.0, |st| {
            let numbers = text.numbers.iter().chain(sizes).copied();
            st.text(profile, numbers.collect(), span)
        })
    }
}

/// The `W0542` of a value `q` that is not zero and prints as `shown`.
fn vanished(q: Quantity, shown: &str, arg: Option<&Expr>, at: Span) -> Diagnostic {
    let x = Expr::Ident {
        name: "x".to_string(),
        span: at,
    };
    let fix = advice(arg.unwrap_or(&x), q);
    Diagnostic::warning(
        format!(
            "{} is not zero, but a label shows it as `{shown}` (three decimals): {fix}",
            in_full(q)
        ),
        at,
    )
    .with_code("W0542")
}

#[cfg(test)]
mod tests {
    use super::super::*;
    use super::Text;
    use crate::param::ParamState;

    /// `fn probe() -> …` of `source`, run on its own with the free parameters `pins`.
    fn probe(
        source: &str,
        pins: &[(&str, Quantity)],
        fuel: u64,
    ) -> (Option<Value>, Vec<Diagnostic>) {
        let parsed = crate::parser::parse_source(source);
        assert!(parsed.errors.is_empty(), "{:?}", parsed.errors);
        let checked = crate::typeck::check_program(&parsed.program);
        assert!(checked.diagnostics.is_empty(), "{:?}", checked.diagnostics);
        let mut ev = Evaluator::new(&parsed.program, fuel);
        ev.param = Some(ParamState::new("probe"));
        ev.param_live = true;
        let pins = pins.iter().map(|(n, q)| (n.to_string(), *q)).collect();
        let value = ev.run_parametric("probe", &pins, &BTreeMap::new());
        (value, ev.diagnostics)
    }

    fn text(source: &str) -> (Text, Vec<Diagnostic>) {
        match probe(source, &[], DEFAULT_FUEL) {
            (Some(Value::Text(t)), diagnostics) => (t, diagnostics),
            other => panic!("no text: {other:?}"),
        }
    }

    /// The text of the expression `e`, which gives no warning.
    fn content(e: &str) -> String {
        let (t, diagnostics) = text(&format!("fn probe() -> Text {{ return {e}; }}"));
        assert!(diagnostics.is_empty(), "{e}: {diagnostics:?}");
        t.content
    }

    #[test]
    fn label_joins_and_prints() {
        for (e, want) in [
            (r#""M6""#, "M6"),
            (r#"label("a", "", "b\n\"")"#, "ab\n\""),
            (r#"label("M", 6, " x ", 20mm)"#, "M6 x 20mm"),
            ("label(8mm)", "8mm"),
            ("label(20deg)", "20°"),
            ("label(1.5rad)", "85.944°"),
            ("label(3, 1 / 4, 10 / 4)", "30.252.5"),
            ("label(0.1 + 0.2)", "0.3"),
            ("label(0.1mm + 0.2mm)", "0.3mm"),
            ("label(100.0005mm - 100mm)", "0.001mm"),
            ("label(2 / 3)", "0.667"),
            (r#"label(-2.5mm, " ", -0mm, " ", 0deg)"#, "-2.5mm 0mm 0°"),
            (r#"label("Ø", 8mm / 1mm)"#, "Ø8"),
            (r#"label(50.8mm / 25.4mm, "\"")"#, "2\""),
            (r#"label(1500mm / 1000mm, "m")"#, "1.5m"),
            (r#"label(..["a", "b"], ..[1mm, 2mm])"#, "ab1mm2mm"),
            (r#"label(label("a", 1), label(2, "b"))"#, "a12b"),
        ] {
            assert_eq!(content(e), want, "{e}");
        }
    }

    #[test]
    fn a_text_goes_wherever_a_value_goes() {
        let source = r#"
            struct Tag { text: Text, all: [(Text, Count)] }
            context maker: Text = "HS";
            fn tag(text: Text = "A", more: Text = label(text, "!")) -> Tag {
                return Tag { text: more, all: [(text, 1), (maker, 2)] };
            }
            fn pick(n: Count) -> Text {
                if n == 0 { return "zero"; }
                return label(n);
            }
            fn probe() -> Text {
                let t = tag(text: "B");
                let (first, n) = t.all[0];
                let (second, m) = t.all[1];
                let names = [pick(i) for i in 0..3];
                for name in names {
                    if n == 1 { return label(t.text, tag().text, first, second, name, ..names); }
                }
                return "none";
            }
        "#;
        let mut parsed = crate::parser::parse_source(source);
        crate::context::lower(&mut parsed.program);
        let checked = crate::typeck::check_program(&parsed.program);
        assert!(!checked.has_errors(), "{:?}", checked.diagnostics);
        let mut ev = Evaluator::new(&parsed.program, DEFAULT_FUEL);
        match ev.run_parametric("probe", &BTreeMap::new(), &BTreeMap::new()) {
            Some(Value::Text(t)) => assert_eq!(t.content, "B!A!BHSzerozero12"),
            other => panic!("{other:?} {:?}", ev.diagnostics),
        }
    }

    #[test]
    fn a_vanished_value_warns_once_and_the_advice_shows_it() {
        for (body, arg_scope, shown) in [
            ("label(a)", "let a = 0.0002mm;", "0.2µm"),
            (
                "label(a - b)",
                "let a = 0.0002mm; let b = 0.0001mm;",
                "0.1µm",
            ),
            ("label(-a)", "let a = 0.0000003mm;", "-0.3nm"),
            ("label(a)", "let a = 0.0001deg;", "0.36arcsec"),
            ("label(a / 1mm)", "let a = 0.0004mm;", "0.4µm"),
            ("label(a / 1deg)", "let a = 0.0004deg;", "1.44arcsec"),
            ("label(1 / 4000)", "", "250ppm"),
            // The unit it is divided by is not the one it is shown in.
            ("label(a / 25.4mm)", "let a = 0.01mm;", "10µm"),
            ("label(a / 1000mm)", "let a = -0.0004mm;", "-0.4µm"),
            ("label(2 * a / 90deg)", "let a = 0.0001deg;", "0.72arcsec"),
            ("label(a * a / 1mm)", "let a = 0.02mm;", "0.4µm"),
        ] {
            let source = |e: &str| format!("fn probe() -> Text {{ {arg_scope} return {e}; }}");
            let (t, diagnostics) = text(&source(body));
            assert!(t.content.starts_with('0'), "{body}: {}", t.content);
            let [d] = &diagnostics[..] else {
                panic!("{body}: {diagnostics:?}")
            };
            assert_eq!(d.code.as_deref(), Some("W0542"));
            assert_eq!(d.severity, crate::diag::Severity::Warning);
            let advice = d
                .message
                .split('`')
                .rev()
                .nth(1)
                .expect("a call in the message");
            let (t, diagnostics) = text(&source(advice));
            assert_eq!(
                (t.content.as_str(), diagnostics.len()),
                (shown, 0),
                "{advice}"
            );
        }
        // What the number counts cannot be told: no unit is made up.
        for body in [
            "label(a / inch)",
            "label(a / 25.4mm * 2)",
            "label(-(a / 1mm / 1000))",
            "label(20N * 0.00001 / 1N)",
        ] {
            let source = format!(
                "fn probe() -> Text {{ let a = 0.0001mm; let inch = 25.4mm; return {body}; }}"
            );
            let (t, diagnostics) = text(&source);
            assert_eq!((t.content.as_str(), diagnostics.len()), ("0", 1), "{body}");
            let said = &diagnostics[0].message;
            assert!(
                !said.contains("ppm") && said.contains("a smaller unit"),
                "{said}"
            );
        }
        let looped =
            "fn probe() -> Text { let all = [label(0.0001mm * i) for i in 0..5]; return all[3]; }";
        let (t, diagnostics) = text(looped);
        assert_eq!((t.content.as_str(), diagnostics.len()), ("0mm", 1));
    }

    #[test]
    fn a_users_own_label_wins_in_its_module() {
        let source = "fn label(d: Length) -> Text { return \"mine\"; }
                      fn probe() -> Text { return label(d: 8mm); }";
        assert_eq!(text(source).0.content, "mine");
    }

    #[test]
    fn an_override_is_never_a_text() {
        let source = "fn post(w: Length, name: Text = \"A\") -> Solid { return box(w, w, w); }
                      fn main() { process fdm; emit post(1mm); }";
        let program = crate::parser::parse_source(source).program;
        let over = BTreeMap::from([("name".to_string(), Quantity::count(5.0))]);
        let run = evaluate_with_overrides(&program, &over);
        let codes: Vec<_> = run
            .diagnostics
            .iter()
            .filter_map(|d| d.code.as_deref())
            .collect();
        assert_eq!(codes, ["E0360"]);
    }

    #[test]
    fn a_text_is_capped_and_its_copies_are_paid_for() {
        let doubled = |times: usize| {
            format!(
                "fn twice(t: Text) -> Text {{ return label(t, t); }}
                 fn probe() -> Text {{ return {}\"0123456789abcdef\"{}; }}",
                "twice(".repeat(times),
                ")".repeat(times)
            )
        };
        assert_eq!(text(&doubled(4)).0.content.len(), 256);
        let code = |source: &str, fuel: u64| {
            let (value, diagnostics) = probe(source, &[], fuel);
            assert!(value.is_none(), "{value:?}");
            diagnostics.last().and_then(|d| d.code.clone())
        };
        assert_eq!(code(&doubled(5), DEFAULT_FUEL).as_deref(), Some("E0540"));
        // Characters count, not bytes.
        assert_eq!(
            content(&format!("\"{}\"", "ß".repeat(256))).chars().count(),
            256
        );
        let long = format!("fn probe() -> Text {{ return \"{}\"; }}", "a".repeat(257));
        assert_eq!(code(&long, DEFAULT_FUEL).as_deref(), Some("E0540"));

        // 100 copies of 250 characters cost 25000 steps, far more than the 100 of the loop.
        let copies = format!(
            "fn probe() -> Text {{ let t = \"{}\"; let all = [t for i in 0..100]; return \"\"; }}",
            "a".repeat(250)
        );
        assert_eq!(code(&copies, 25_000).as_deref(), Some("E0300"));
        assert!(probe(&copies, &[], 26_000).0.is_some());
    }

    #[test]
    fn a_text_remembers_the_parameters_of_its_numbers() {
        // Through a derived default, two functions, a struct, a list and a spread; `h` reaches the
        // text only as a constant it is not printed in, `n` not at all.
        let source = r#"
            struct Tag { text: Text, h: Length }
            fn tag(d: Length, h: Length) -> Tag { return Tag { text: label("Ø", d / 1mm), h: h }; }
            fn side(t: Tag, a: Angle) -> [Text] { return [t.text, "/", label(a)]; }
            fn probe(d: Length = 8mm, h: Length = 3mm, n: Count = 2, a: Angle = 20deg,
                     inner: Length = d - 2mm, top: Text = label(inner)) -> Text {
                let all = side(tag(d, h), a);
                return label(top, " ", ..all, " ", 7, atan2(h, d));
            }
        "#;
        let pins = [
            ("d", Quantity::mm(8.0)),
            ("h", Quantity::mm(3.0)),
            ("n", Quantity::count(2.0)),
            (
                "a",
                Quantity::new(20f64.to_radians(), crate::units::Dimension::Angle),
            ),
        ];
        let parsed = crate::parser::parse_source(source);
        let mut ev = Evaluator::new(&parsed.program, DEFAULT_FUEL);
        ev.param = Some(ParamState::new("probe"));
        ev.param_live = true;
        let pinned = pins.iter().map(|(n, q)| (n.to_string(), *q)).collect();
        let Some(Value::Text(t)) = ev.run_parametric("probe", &pinned, &BTreeMap::new()) else {
            panic!("{:?}", ev.diagnostics)
        };
        assert_eq!(t.content, "6mm Ø8/20° 720.556°");
        assert_eq!(
            t.numbers.len(),
            4,
            "the constant 7 is no number of a parameter"
        );

        let height = (Quantity::mm(3.0), Sym::Untracked);
        let span = Span::new(1, 2);
        ev.record_text(Some(crate::ir::ProfileId(0)), &t, &[height], span);
        let record = ev.param.take().expect("a record").finish();
        let [made] = &record.texts[..] else {
            panic!("{:?}", record.texts)
        };
        let first = Some(crate::ir::ProfileId(0));
        assert_eq!((made.profile, made.span), (first, span));
        assert_eq!(
            record.text_reads(made).into_iter().collect::<Vec<_>>(),
            ["a", "d"]
        );
        // `atan2` has no expression: its number is kept, exact, for a comparison of two runs.
        let untracked: Vec<_> = made
            .numbers
            .iter()
            .filter(|(_, s)| *s == Sym::Untracked)
            .collect();
        assert_eq!(untracked.len(), 2);
        assert_eq!(untracked[0].0.value, 3f64.atan2(8.0));
    }

    // Value: protects=a letter is paid for when it is made, once for its size; fails_when=many sizes
    // cost as little as one, and a design makes letters for minutes, or a letter is made for every
    // text; why_new=making a letter takes as long as thousands of steps; no_claim=the time
    #[test]
    fn letters_of_a_new_size_are_paid_for() {
        let run = |height: &str| {
            let source = format!(
                "fn probe() -> Length {{
                     let all = [text_width(\"W\", {height}) for i in 0..20];
                     return all[0];
                 }}"
            );
            let (value, diagnostics) = probe(&source, &[], 9_000);
            (value.is_some(), diagnostics.len())
        };
        assert_eq!(run("5mm"), (true, 0));
        assert_eq!(run("5mm + 0.001mm * i"), (false, 1));
    }

    // Value: protects=an export knows every parameter a text on a part was made from: in its content,
    // its height and its stroke; fails_when=the builtin forgets one, and the part keeps old letters
    // without a warning; why_new=the test above records by hand; no_claim=the warning of the export
    #[test]
    fn a_text_profile_records_the_parameters_it_was_made_from() {
        let reads = |body: &str| {
            let source = format!(
                "fn probe(d: Length = 8mm, h: Length = 5mm, s: Length = 0.5mm) -> Length {{
                     {body}
                 }}"
            );
            let parsed = crate::parser::parse_source(&source);
            let mut ev = Evaluator::new(&parsed.program, DEFAULT_FUEL);
            ev.param = Some(ParamState::new("probe"));
            ev.param_live = true;
            let pins = [("d", 8.0), ("h", 5.0), ("s", 0.5)];
            let pins = pins.map(|(n, v)| (n.to_string(), Quantity::mm(v))).into();
            let Some(Value::Number(_, sym)) = ev.run_parametric("probe", &pins, &BTreeMap::new())
            else {
                panic!("{body}: {:?}", ev.diagnostics)
            };
            let record = ev.param.take().expect("a record").finish();
            let of = |t| record.text_reads(t).into_iter().collect::<String>();
            (record.texts.iter().map(of).collect::<Vec<_>>(), sym)
        };
        let whole = "let a = text_profile(label(d), h / 1, stroke: s);
                     let b = text_profile(\"M\", h, align: right); let c = text_profile(\"M\", 5mm);
                     return text_width(\"M\", 5mm, stroke: 0.5mm);";
        let (texts, sym) = reads(whole);
        assert_eq!(texts, ["dhs", "h", "", ""]);
        // A width moves with the text and the sizes, by no expression.
        assert_eq!(sym, Sym::Const);
        for width in [
            "text_width(label(d), 5mm)",
            "text_width(\"M\", h)",
            "text_width(\"M\", 5mm, stroke: s)",
        ] {
            let (texts, sym) = reads(&format!("return {width};"));
            assert_eq!((texts.len(), texts[0].len()), (1, 1));
            assert!(matches!(sym, Sym::WithLetters(_)), "{sym:?}");
        }
    }
}
