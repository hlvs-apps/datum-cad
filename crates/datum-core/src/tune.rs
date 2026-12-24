//! The numbers of a WHOLE design that can be tried out without editing it.
//!
//! [`crate::configure`] knows the arguments of ONE part function. This module knows those of a
//! design as `fn main` builds it, and puts other values in their place in the LOADED program:
//! no file is written, and every span still points at the file on disk, so an error, a click in
//! the viewer and `datum check` keep naming the line the author would edit.
//!
//! A row is one expression in the source that sets one number:
//!
//!  - a parameter of a module context's constructor (`context c: Cfg = cfg();` gives `c.tb`),
//!  - a defaulted parameter of a function `fn main` calls for what it emits,
//!  - a literal argument in that call.
//!
//! What is emitted may be the result itself or anything made from it (`emit rotate(f(20mm), …)`,
//! `let a = f(20mm); emit union(a, g(3mm).part);`). A call no emitted value is made from gives no
//! rows, nor does a number that stands in `fn main` outside such a call.
//!
//! One expression is one row, however many calls read it: a default two calls leave alone is
//! one number, and trying another value changes both, as editing it would. Two calls that each
//! write the number are two rows. An argument that is no literal (`f(2 * w)`) is a row with a
//! formula, like a parameter's default that is computed from others.
//!
//! ```text
//! module::load ──► discover ──► TuneModel ──► apply(values) ──► the same checks as `datum build`
//! ```
//!
//! ## Keys
//!
//! `<heading>.<name>`. The heading is the context's name, or the function as the entry file
//! calls it. It says more only where that is not enough: which module's context
//! (`lib::c.tb`), which of several calls of one function, by the `let` it is bound to or else
//! by its number (`bracket@left.w`, `bracket@2.w`), and which call sets a context that others
//! leave alone or set too (`lib::maschine.c.tb`). The defaults of two constructors that fill
//! the same place stand under the constructors, and a default that one call leaves alone and
//! another does not under `bracket@default`.
//!
//! Calls whose result is emitted as it is are named first, then the others. So the key of a
//! number stays when somebody makes something from the result of one more call.
//!
//! A key with a number in it COUNTS the calls, and one without anything says that there is only one.
//! Such a key may mean another call after an edit: with one more `emit bracket(…);` at the top the
//! old `bracket@2.w` is `bracket@3.w`, and the old `bracket@1.w` is `bracket@2.w`. Whoever keeps a
//! value over an edit has to ask [`Calls::moved`] which keys may have gone to another number.

use std::collections::{BTreeMap, BTreeSet};

use crate::ast::walk::{exclusive, shared};
use crate::ast::{
    Arg, Block, ContextDecl, Expr, FnDecl, FnParam, Item, Program, Stmt, StructField, TypeExpr,
};
use crate::configure::{
    emit_source, field_doc, find_struct, is_constant, last_binding, last_let, number_row,
    tunable_dim, ArgRow,
};
use crate::context::{module_display, module_of};
use crate::eval::{numbers_at_calls, unmangle_name, CallNumbers};
use crate::module::LoadedModule;
use crate::span::Span;
use crate::token::Token;
use crate::units::Quantity;

/// One number of a design that can be tried out.
#[derive(Clone, Debug, PartialEq)]
pub struct TuneRow {
    /// Names the row in the whole design: `c.tb`, `lib::maschine_t.hub`. What `--set KEY=VALUE`
    /// takes. After an edit it names the same number again, unless it counts calls and those are
    /// others now: [`Calls::moved`].
    pub key: String,
    /// The heading it stands under: the context or the call it belongs to.
    pub group: String,
    /// Its name below that heading, its dimension, default, formula and description.
    pub arg: ArgRow,
    /// The expression that sets it now, which is what somebody edits to keep another value.
    pub at: Span,
}

/// Every row of a design: heading by heading, first the calls in the order `fn main` emits
/// them, then the contexts in the order the source declares them; below a heading in the
/// order the parameters are declared.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TuneModel {
    pub rows: Vec<TuneRow>,
    pub calls: Calls,
}

impl TuneModel {
    pub fn row(&self, key: &str) -> Option<&TuneRow> {
        self.rows.iter().find(|row| row.key == key)
    }

    /// A value as typed (`4mm`), checked against the row's dimension.
    pub fn parse(&self, key: &str, text: &str) -> Result<Quantity, String> {
        self.row(key).ok_or_else(|| unknown(key))?.parse(text)
    }
}

impl TuneRow {
    /// As [`TuneModel::parse`].
    pub fn parse(&self, text: &str) -> Result<Quantity, String> {
        let value = crate::configure::parse_value(&self.key, text, self.arg.dim)?;
        literal(&value).map(|_| value)
    }
}

fn unknown(key: &str) -> String {
    format!(
        "the design has no parameter `{key}` (only numbers are, a Text is written in the source)"
    )
}

/// The rows of a loaded design. Empty when it has none; never an error, because a design without
/// parameters is as good as any other.
pub fn discover(loaded: &LoadedModule) -> TuneModel {
    let (found, calls) = find(loaded);
    let rows = found.into_iter().map(|found| found.row).collect();
    TuneModel { rows, calls }
}

/// Put `values` in the place of the expressions that set them now. `Err`: a key the design has
/// no row for, or a value no source can hold; nothing is replaced then.
pub fn apply(
    loaded: &mut LoadedModule,
    model: &TuneModel,
    values: &BTreeMap<String, Quantity>,
) -> Result<(), String> {
    let literals = literals(model, values)?;
    if literals.is_empty() {
        return Ok(());
    }
    loaded.edit(|program, source| replace(program, source, &literals));
    Ok(())
}

/// What every row comes to with `values` in place: a formula follows what it is made from. A row
/// whose value cannot be told is left out.
///
/// A formula that several calls evaluate has the value it has in the first.
///
/// Formulas are read off a run of `fn main` that stops as soon as it knows them. It recurses
/// over the source like every evaluation: call it on a thread with the stack a compile gets.
pub fn resolve(
    loaded: &LoadedModule,
    model: &TuneModel,
    values: &BTreeMap<String, Quantity>,
) -> BTreeMap<String, Quantity> {
    let given = |row: &TuneRow| match values.get(&row.key) {
        None if row.arg.derived => None,
        pin => pin.copied().or(row.arg.default),
    };
    let mut known: BTreeMap<String, Quantity> = (model.rows.iter())
        .filter_map(|row| Some((row.key.clone(), given(row)?)))
        .collect();
    let formulas: Vec<Found> = (find(loaded).0.into_iter())
        .filter(|f| model.row(&f.row.key).is_some() && !known.contains_key(&f.row.key))
        .collect();
    let calls: CallNumbers = (formulas.iter())
        .map(|f| (f.bound_by.clone(), None))
        .collect();
    let numbers = if values.is_empty() {
        numbers_at_calls(&loaded.program, calls)
    } else {
        let mut tried = loaded.clone();
        if apply(&mut tried, model, values).is_err() {
            return known;
        }
        numbers_at_calls(&tried.program, calls)
    };
    known.extend(formulas.into_iter().filter_map(|f| {
        let bound = numbers.get(&f.bound_by)?.as_ref()?;
        Some((f.row.key, *bound.get(&f.param)?))
    }));
    known
}

// ---- replacing --------------------------------------------------------------------------

/// Every value as the expression somebody would type, at the place of the one it replaces.
fn literals(
    model: &TuneModel,
    values: &BTreeMap<String, Quantity>,
) -> Result<BTreeMap<Span, Expr>, String> {
    let placed = |(key, value): (&String, &Quantity)| {
        let row = model.row(key).ok_or_else(|| unknown(key))?;
        let mut literal = literal(value).map_err(|why| format!("`{key}`: {why}"))?;
        exclusive::expr(&mut literal, &mut |e| {
            set_span(e, row.at);
            true
        });
        Ok((row.at, literal))
    };
    values.iter().map(placed).collect()
}

/// A value as source has it, `4mm`.
fn literal(value: &Quantity) -> Result<Expr, String> {
    let text = crate::configure::render_value(value);
    let parsed = crate::parser::parse_source(&format!("fn value() {{ return {text}; }}"));
    let statement = match parsed.program.into_iter().next() {
        Some(Item::Fn(mut f)) if parsed.errors.is_empty() => f.body.stmts.pop(),
        _ => None,
    };
    match statement {
        Some(Stmt::Return { value, .. }) => Ok(value),
        _ => Err(format!("`{text}` is out of range")),
    }
}

/// The nodes [`crate::configure::render_value`] writes: literals, operators and calls.
fn set_span(e: &mut Expr, at: Span) {
    match e {
        Expr::Number { span, .. }
        | Expr::Int { span, .. }
        | Expr::Ident { span, .. }
        | Expr::Binary { span, .. }
        | Expr::Unary { span, .. } => *span = at,
        Expr::Call { args, span, .. } => {
            *span = at;
            args.iter_mut().for_each(|a| a.span = at);
        }
        _ => {}
    }
}

fn replace(program: &mut Program, source: &str, literals: &BTreeMap<Span, Expr>) {
    for item in program {
        exclusive::item(
            item,
            &mut |e| match literals.get(&whole(source, e.span())) {
                Some(literal) => {
                    *e = literal.clone();
                    false
                }
                None => true,
            },
        );
    }
}

// ---- the same number after an edit ------------------------------------------------------

/// Which number a key means that does not name its call, and how the calls are told apart when the
/// source is another one.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Calls {
    /// By function, as the keys spell it: its calls in the order they are counted.
    of: BTreeMap<String, Vec<Written>>,
    /// By key. One that has the name of a `let` in it is not here.
    keys: BTreeMap<String, Meant>,
}

/// What a key means.
#[derive(Clone, Debug, PartialEq)]
struct Meant {
    /// The function or the context it belongs to.
    of: String,
    /// That function has no other call, or that context is set nowhere else: then there is only
    /// this number, wherever it is written.
    only: bool,
    which: Which,
}

#[derive(Clone, Debug, PartialEq)]
enum Which {
    /// What this one of the calls passes, from 0.
    Call(usize),
    /// What all share that do not set it themselves, by where that is written.
    Shared(String),
}

/// A call as the source has it, each text as [`line`] gives it.
#[derive(Clone, Debug, PartialEq)]
struct Written {
    call: String,
    /// The same with `_` for its numbers.
    form: String,
    /// Its numbers: the key of each and what is written there.
    numbers: Vec<(String, String)>,
    /// Where it stands: the statement, with `_` for the calls of this function.
    place: String,
}

impl Calls {
    /// The keys that do not certainly mean the same number in the source of `now` as here. One whose
    /// number is not there any more, under no key, is not among them.
    ///
    /// The only call of a function is certain. One of several is when it is found again under the
    /// same number: by its text, if no other call has that and none has taken its place, or in its
    /// old place, if all the others are found too. `asked`: the number at this key is now what
    /// somebody was asked to write there, so its call is not another one for that.
    pub fn moved(&self, now: &Calls, asked: impl Fn(&str) -> bool) -> BTreeSet<String> {
        let calls = |all: &Calls, of: &str| all.of.get(of).cloned().unwrap_or_default();
        let named = |key: &str, other: &str| key.rsplit('.').next() == other.rsplit('.').next();
        let same = |key: &String| {
            let Some(was) = self.keys.get(key) else {
                return false;
            };
            let (before, after) = (calls(self, &was.of), calls(now, &was.of));
            let Some(is) = now.keys.get(key) else {
                // Its number may be there still, under a key that says more or less about it.
                return match &was.which {
                    Which::Call(_) => {
                        let mut numbers = after.iter().flat_map(|c| &c.numbers);
                        numbers.all(|(other, _)| !named(key, other))
                    }
                    Which::Shared(_) => {
                        let one = |is: &Meant| is.of == was.of && is.which == was.which;
                        now.keys.iter().all(|(k, is)| !one(is) || !named(key, k))
                    }
                };
            };
            let stays = || match &was.which {
                Which::Call(k) => same_call(&before, &after, *k, &asked),
                Which::Shared(_) => true,
            };
            let only = was.only && is.only;
            was.of == is.of && (only || was.which == is.which && stays())
        };
        let all = self.keys.keys().chain(now.keys.keys());
        all.filter(|key| !same(key)).cloned().collect()
    }
}

/// In one line, with no more spaces than it needs: somebody who lays out the source changes no
/// call.
fn line(text: &str) -> String {
    let in_word = |c: char| c.is_alphanumeric() || c == '_';
    let mut out = String::with_capacity(text.len());
    for part in text.split_whitespace() {
        if out.ends_with(in_word) && part.starts_with(in_word) {
            out.push(' ');
        }
        out.push_str(part);
    }
    out
}

/// Whether call `k` of both lists is certainly the same one.
fn same_call(before: &[Written], now: &[Written], k: usize, asked: &dyn Fn(&str) -> bool) -> bool {
    let found = |was: &Written, is: &Written| {
        let alone = |calls: &[Written]| calls.iter().filter(|c| c.call == is.call).count() == 1;
        // Whether fewer of the second list stand at this place than of the first.
        let left = |place: &str, first: &[Written], second: &[Written]| {
            let [a, b] = [first, second].map(|calls| {
                let there = calls.iter().filter(|c| c.place == place);
                there.count()
            });
            a > b
        };
        // It has gone from there, and nothing was here.
        let went = || left(&was.place, before, now) && left(&is.place, now, before);
        let same = was.call == is.call && alone(before) && alone(now);
        same && (was.place == is.place || went())
    };
    let stayed = |was: &Written, is: &Written| {
        let mut numbers = was.numbers.iter().zip(&is.numbers);
        was.place == is.place
            && was.form == is.form
            && was.numbers.len() == is.numbers.len()
            && numbers.all(|(a, b)| a == b || a.0 == b.0 && asked(&b.0))
    };
    let (Some(was), Some(is)) = (before.get(k), now.get(k)) else {
        return false;
    };
    let mut others = (before.iter().zip(now).enumerate()).filter(|(j, _)| *j != k);
    let in_place = |(_, (was, is))| found(was, is) || stayed(was, is);
    found(was, is) || was.place == is.place && before.len() == now.len() && others.all(in_place)
}

// ---- finding ----------------------------------------------------------------------------

/// A row, and the call that binds its number to a parameter when the design runs.
struct Found {
    row: TuneRow,
    bound_by: (Span, String),
    param: String,
}

/// A call of a user function, and what its arguments can see.
#[derive(Clone, Copy)]
struct Call<'p> {
    function: &'p FnDecl,
    args: &'p [Arg],
    span: Span,
    scope: Scope<'p>,
}

impl Call<'_> {
    fn key(&self) -> (Span, String) {
        (self.span, self.function.name.node.clone())
    }
}

/// The statement an expression stands in: `stmts[at]`.
#[derive(Clone, Copy)]
struct Scope<'p> {
    stmts: &'p [Stmt],
    at: usize,
}

impl<'p> Scope<'p> {
    /// The expression `e` gets its value from: a name leads to what the `let` binds it to.
    fn source(mut self, mut e: &'p Expr) -> (&'p Expr, Self) {
        while let Expr::Ident { name, .. } = e {
            if self.binds_inside(name) {
                break;
            }
            let Some((value, at)) = last_let(self.stmts, self.at, name) else {
                break;
            };
            (e, self.at) = (value, at);
        }
        (e, self)
    }

    /// Whether a comprehension in the statement itself binds `name`, so that an expression
    /// in it may mean that one.
    fn binds_inside(&self, name: &str) -> bool {
        let mut found = false;
        if let Some(stmt) = self.stmts.get(self.at) {
            shared::stmt(stmt, &mut |e| {
                found |= matches!(e, Expr::ListComp { var, .. } if var.node == name);
                !found
            });
        }
        found
    }

    /// The name the statement binds its value to.
    fn bound_to(&self) -> Option<&'p str> {
        match self.stmts.get(self.at) {
            Some(Stmt::Let { name, .. }) => Some(&name.node),
            _ => None,
        }
    }
}

/// Where no `let` can be seen from: the place of a default, which is evaluated for itself.
const NOWHERE: Scope<'static> = Scope { stmts: &[], at: 0 };

/// What an expression is made from.
enum Read<'p> {
    Call(Call<'p>),
    /// A name it does not bind itself.
    Name(&'p str),
}

/// Whose number a row is, which gives it its heading.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Owner<'p> {
    /// The defaults of a function.
    Function(&'p str),
    /// What one call of a function passes.
    Call(Span),
    /// A context as its module declares it: module and name.
    Context(&'p str, &'p str),
    /// A context as one call sets it.
    SetBy(Span, &'p str),
}

/// A row that has no heading yet.
struct Draft<'p> {
    owner: Owner<'p>,
    /// `None`: the heading is its name too (a context that is a number itself).
    below: Option<String>,
    arg: ArgRow,
    at: Span,
    call: Call<'p>,
    param: &'p str,
    /// Whether it is the default of that parameter, not what the call passes.
    default: bool,
    from: Origin,
}

/// How a row was found.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Origin {
    /// By this call of `fn main`, counted as somebody reads what is emitted.
    /// `computed`: the emitted value is made from its result and is not the result itself.
    Call { number: usize, computed: bool },
    /// By a context: whether it has only this one value in the design, and whether a call sets it.
    Context { only: bool, set: bool },
}

impl Origin {
    /// These are named after all others, so that a key does not change when somebody makes
    /// something from the result of one more call.
    fn computed(self) -> bool {
        matches!(self, Origin::Call { computed: true, .. })
    }
}

/// The heading of a row, and its name below it.
struct Heading {
    group: String,
    below: Option<String>,
}

impl Heading {
    fn new(group: &str, below: Option<&str>) -> Self {
        Heading {
            group: group.to_string(),
            below: below.map(str::to_string),
        }
    }

    fn key(&self) -> String {
        match &self.below {
            Some(name) => format!("{}.{name}", self.group),
            None => self.group.clone(),
        }
    }
}

/// What a call is called.
struct Named<'p> {
    call: Call<'p>,
    name: String,
    /// Which one of its function it is, from 1.
    number: usize,
    /// The name has that of its `let` in it.
    bound: bool,
}

/// Where the numbers of one call or one struct go.
#[derive(Clone, Copy)]
struct Place<'p, 'n> {
    /// What the call itself passes.
    passed: Owner<'p>,
    /// What it leaves to the function's own defaults.
    left: Owner<'p>,
    /// What stands before each name (`c.` for the parts of a struct argument `c`).
    prefix: &'n str,
    /// The description of the struct they are parts of.
    doc: Option<&'n str>,
}

struct Finder<'p> {
    loaded: &'p LoadedModule,
    functions: BTreeMap<&'p str, &'p FnDecl>,
    /// How the modules that are imported are called.
    modules: BTreeMap<&'p str, String>,
    drafts: Vec<Draft<'p>>,
    /// How the drafts that come next are found.
    from: Origin,
    /// The expressions that have their row.
    taken: BTreeSet<Span>,
    /// The calls whose numbers have theirs. Looking into each once is enough, and is what ends
    /// a constructor whose default needs itself.
    seen: BTreeSet<Span>,
}

fn find(loaded: &LoadedModule) -> (Vec<Found>, Calls) {
    let functions: BTreeMap<&str, &FnDecl> = (loaded.program.iter())
        .filter_map(|item| match item {
            Item::Fn(f) => Some((f.name.node.as_str(), f)),
            _ => None,
        })
        .collect();
    let Some(main) = functions.get("main").copied() else {
        return Default::default();
    };
    let mut finder = Finder {
        loaded,
        functions,
        modules: module_names(loaded),
        drafts: Vec::new(),
        from: Origin::Call {
            number: 0,
            computed: false,
        },
        taken: BTreeSet::new(),
        seen: BTreeSet::new(),
    };
    let mut emitted = Emitted::default();
    finder.emitted(&main.body.stmts, &mut emitted);
    let Emitted { direct, read, .. } = emitted;
    for call in &direct {
        let same = |c: &Call| c.span == call.span;
        finder.from = Origin::Call {
            number: read.iter().position(same).unwrap_or_default(),
            computed: false,
        };
        finder.numbers(*call);
    }
    let entered = finder.contexts(main);
    let mut more = Vec::new();
    for (number, call) in read.iter().enumerate() {
        // One that makes a struct for another call has its rows there.
        if finder.seen.contains(&call.span) {
            continue;
        }
        finder.from = Origin::Call {
            number,
            computed: true,
        };
        finder.numbers(*call);
        more.push(*call);
    }
    finder.named(&direct, &more, &entered)
}

/// The calls of user functions `fn main` makes for what it emits.
#[derive(Default)]
struct Emitted<'p> {
    /// Every one, as somebody reads them: emit by emit, a name where it is read.
    read: Vec<Call<'p>>,
    /// Those whose result is emitted as it is, or a field of it.
    direct: Vec<Call<'p>>,
    /// The statements of `fn main` that were looked into.
    seen: BTreeSet<usize>,
}

/// A context where a module that has it is entered from one that has not.
#[derive(Clone, Copy)]
struct Entered<'p> {
    context: &'p ContextDecl,
    /// The call that enters it.
    by: Call<'p>,
    /// What sets the context, and what that expression can see.
    value: (&'p Expr, Scope<'p>),
    set: bool,
}

impl<'p> Finder<'p> {
    fn called(&self, e: &'p Expr, scope: Scope<'p>) -> Option<Call<'p>> {
        let Expr::Call { callee, args, span } = e else {
            return None;
        };
        let Expr::Ident { name, .. } = callee.as_ref() else {
            return None;
        };
        Some(Call {
            function: self.functions.get(name.as_str()).copied()?,
            args,
            span: *span,
            scope,
        })
    }

    /// The calls for what `fn main` emits. An `emit` stands in no inner block (typeck).
    fn emitted(&self, stmts: &'p [Stmt], out: &mut Emitted<'p>) {
        for (at, stmt) in stmts.iter().enumerate() {
            let Stmt::Emit { value, .. } = stmt else {
                continue;
            };
            let direct = emit_source(stmts, at)
                .and_then(|(call, at, _)| self.called(call, Scope { stmts, at }))
                .filter(|call| out.direct.iter().all(|known| known.span != call.span));
            out.direct.extend(direct);
            self.made_from(value, Scope { stmts, at }, out);
        }
    }

    /// The calls the value of `e` is made from, also through the statements that bind what it
    /// names. Each of those is looked into once, however often it is named.
    fn made_from(&self, e: &'p Expr, scope: Scope<'p>, out: &mut Emitted<'p>) {
        let mut found = Vec::new();
        self.reads(e, scope, &mut Vec::new(), &mut found);
        // The next one to look at is the last.
        let mut open: Vec<(Read<'p>, Scope<'p>)> = Vec::new();
        loop {
            open.extend(found.drain(..).rev());
            let Some((read, scope)) = open.pop() else {
                return;
            };
            let name = match read {
                Read::Call(call) => {
                    out.read.push(call);
                    continue;
                }
                Read::Name(name) => name,
            };
            let Some(at) = last_binding(scope.stmts, scope.at, name) else {
                continue;
            };
            if let (true, Stmt::Let { value, .. } | Stmt::LetTuple { value, .. }) =
                (out.seen.insert(at), &scope.stmts[at])
            {
                self.reads(value, Scope { at, ..scope }, &mut Vec::new(), &mut found);
            }
        }
    }

    /// What `e`, which stands at `scope`, is made from, in the order it is written. `inner`:
    /// the names comprehensions around it bind.
    fn reads(
        &self,
        e: &'p Expr,
        scope: Scope<'p>,
        inner: &mut Vec<&'p str>,
        out: &mut Vec<(Read<'p>, Scope<'p>)>,
    ) {
        shared::expr(e, &mut |e| match e {
            Expr::Ident { name, .. } => {
                if !inner.contains(&name.as_str()) {
                    out.push((Read::Name(name), scope));
                }
                false
            }
            // What is called is a function, never a name somebody bound.
            Expr::Call { callee, args, .. } => {
                let call = self.called(e, scope);
                // Nor is the word of an option of a builtin (`align: center`).
                let word = |a: &Arg| {
                    call.is_none()
                        && matches!(callee.as_ref(), Expr::Ident { name, .. }
                            if crate::text::call::is_word(name, a))
                };
                out.extend(call.map(|call| (Read::Call(call), scope)));
                for a in args.iter().filter(|a| !word(a)) {
                    self.reads(&a.value, scope, inner, out);
                }
                false
            }
            Expr::ListComp {
                elem, var, iter, ..
            } => {
                inner.push(&var.node);
                self.reads(elem, scope, inner, out);
                inner.pop();
                shared::for_iter(iter, &mut |e| {
                    self.reads(e, scope, inner, out);
                    false
                });
                false
            }
            _ => true,
        });
    }

    /// The rows of a call `fn main` makes.
    fn numbers(&mut self, call: Call<'p>) {
        let place = Place {
            passed: Owner::Call(call.span),
            left: Owner::Function(&call.function.name.node),
            prefix: "",
            doc: None,
        };
        self.call(call, place);
    }

    /// The numbers one call binds: what it passes, and the defaults it leaves alone.
    fn call(&mut self, call: Call<'p>, place: Place<'p, '_>) {
        let f = call.function;
        let Some(passed) = passed(f, call.args).filter(|_| self.seen.insert(call.span)) else {
            return;
        };
        let mut resolved = BTreeMap::new();
        for (p, given) in f.params.iter().zip(passed) {
            let Some(value) = given.or(p.default.as_ref()).filter(|_| !p.context) else {
                continue;
            };
            let owner = given.map_or(place.left, |_| place.passed);
            let name = format!("{}{}", place.prefix, p.name.node);
            let Some(dim) = tunable_dim(&p.ty) else {
                let parts = Place {
                    passed: owner,
                    prefix: &format!("{name}."),
                    doc: p.doc.as_deref().or(place.doc),
                    ..place
                };
                let scope = given.map_or(NOWHERE, |_| call.scope);
                self.parts(&p.ty, (value, scope), call, parts);
                continue;
            };
            // `let w = 20mm; emit f(w);`: the number is the `20mm`, for the first who reads it.
            let value = match given.map(|e| call.scope.source(e).0) {
                Some(e) if is_constant(e) && !self.taken.contains(&e.span()) => e,
                _ => value,
            };
            // An argument sees the caller's names, not the parameters before it.
            let mut arg = match given {
                Some(_) => number_row(name.clone(), p, dim, Some(value), &mut BTreeMap::new()),
                None => number_row(name.clone(), p, dim, Some(value), &mut resolved),
            };
            resolved.extend(arg.default.map(|q| (p.name.node.clone(), q)));
            arg.description = arg.description.or_else(|| self.field_doc(f, p));
            arg.group = place.doc.map(str::to_string);
            let param = (p.name.node.as_str(), given.is_none());
            self.draft(owner, Some(name), arg, value, call, param);
        }
    }

    /// The numbers of a struct value that `by` binds: the arguments of its constructor call,
    /// which [`crate::configure`] flattens too, or the constants of a struct literal. A part
    /// that is no number is left out.
    fn parts(
        &mut self,
        ty: &TypeExpr,
        (value, scope): (&'p Expr, Scope<'p>),
        by: Call<'p>,
        place: Place<'p, '_>,
    ) {
        let Some(made) = find_struct(&self.loaded.program, ty) else {
            return;
        };
        let (value, scope) = scope.source(value);
        if let Some(call) = self.called(value, scope) {
            return self.call(call, place);
        }
        let Expr::StructLit { fields, .. } = value else {
            return;
        };
        for init in fields.iter().filter(|init| is_constant(&init.value)) {
            let same = |f: &&StructField| f.name.node == init.name.node;
            let Some(field) = made.fields.iter().find(same) else {
                continue;
            };
            let Some(dim) = tunable_dim(&field.ty) else {
                continue;
            };
            let p = FnParam {
                name: field.name.clone(),
                ty: field.ty.clone(),
                default: None,
                context: false,
                doc: field.doc.clone(),
                span: field.span,
            };
            let name = format!("{}{}", place.prefix, init.name.node);
            let value = Some(&init.value);
            let mut arg = number_row(name.clone(), &p, dim, value, &mut BTreeMap::new());
            arg.group = place.doc.map(str::to_string);
            let param = (init.name.node.as_str(), false);
            self.draft(place.passed, Some(name), arg, &init.value, by, param);
        }
    }

    fn field_doc(&self, f: &FnDecl, p: &FnParam) -> Option<String> {
        field_doc(&self.loaded.program, f, p)
    }

    fn draft(
        &mut self,
        owner: Owner<'p>,
        below: Option<String>,
        mut arg: ArgRow,
        value: &Expr,
        call: Call<'p>,
        (param, default): (&'p str, bool),
    ) {
        // A constant of another dimension is the error the checks report.
        let fits = arg.default.is_none_or(|q| {
            q.dim == arg.dim || (q.dim.is_scalar_like() && arg.dim.is_scalar_like())
        });
        if !fits || !self.taken.insert(value.span()) {
            return;
        }
        let at = whole(&self.loaded.source, value.span());
        if arg.derived {
            // As written: the lowered program also passes the contexts on (`stroke(c: c)`).
            let text = self.loaded.source.get(at.start..at.end).unwrap_or_default();
            if !text.contains("//") {
                arg.formula = Some(text.split_whitespace().collect::<Vec<_>>().join(" "));
            }
        }
        self.drafts.push(Draft {
            owner,
            below,
            arg,
            at,
            call,
            param,
            default,
            from: self.from,
        });
    }

    /// The rows of every context the design reads, and the calls that enter it.
    fn contexts(&mut self, main: &'p FnDecl) -> Vec<Entered<'p>> {
        let entered = self.entered(main);
        for item in &self.loaded.program {
            let Item::Context(context) = item else {
                continue;
            };
            let here = |e: &&Entered<'p>| std::ptr::eq(e.context, context);
            let mut known = BTreeSet::new();
            let sources: Vec<&Entered<'p>> = (entered.iter().filter(here))
                .filter(|e| known.insert(e.value.0.span()))
                .collect();
            let declared = Owner::Context(&context.module, &context.name.node);
            for e in sources.iter().copied() {
                let passed = match sources.len() {
                    2.. if e.set => Owner::SetBy(e.by.span, &context.name.node),
                    _ => declared,
                };
                self.from = Origin::Context {
                    only: sources.len() == 1,
                    set: e.set,
                };
                self.context(e, passed, declared);
            }
        }
        entered
    }

    fn context(&mut self, e: &Entered<'p>, passed: Owner<'p>, declared: Owner<'p>) {
        let name = &e.context.name.node;
        let function = e.by.function;
        let Some(p) = function.params.iter().find(|p| p.name.node == *name) else {
            return;
        };
        let (value, _) = e.value;
        if let Some(dim) = tunable_dim(&p.ty) {
            let arg = number_row(name.clone(), p, dim, Some(value), &mut BTreeMap::new());
            self.draft(passed, None, arg, value, e.by, (name, false));
            return;
        }
        let place = Place {
            passed,
            left: declared,
            prefix: "",
            doc: e.context.doc.as_deref(),
        };
        self.parts(&p.ty, e.value, e.by, place);
    }

    /// Where the design enters a module with a context, in the order the calls are reached
    /// from `fn main`.
    fn entered(&self, main: &'p FnDecl) -> Vec<Entered<'p>> {
        let declared: BTreeMap<(&str, &str), &'p ContextDecl> = (self.loaded.program.iter())
            .filter_map(|item| match item {
                Item::Context(d) => Some(((d.module.as_str(), d.name.node.as_str()), d)),
                _ => None,
            })
            .collect();
        let mut out = Vec::new();
        if declared.is_empty() {
            return out;
        }
        let mut reached = vec![main];
        let mut known = BTreeSet::from(["main"]);
        let mut next = 0;
        while let Some(caller) = reached.get(next).copied() {
            next += 1;
            for call in self.calls_of(caller) {
                let mut reach = |f: &'p FnDecl| {
                    if known.insert(f.name.node.as_str()) {
                        reached.push(f);
                    }
                };
                reach(call.function);
                let module = module_of(&call.function.name.node);
                for p in call.function.params.iter().filter(|p| p.context) {
                    let name = p.name.node.as_str();
                    let has = |q: &FnParam| q.context && q.name.node == name;
                    let Some(context) = declared.get(&(module, name)).copied() else {
                        continue;
                    };
                    if caller.params.iter().any(has) {
                        continue; // passed down
                    }
                    let named = |a: &&Arg| a.name.as_ref().is_some_and(|n| n.node == name);
                    let set = call.args.iter().find(named);
                    let value = match set {
                        Some(arg) => call.scope.source(&arg.value),
                        None => (&context.default, NOWHERE),
                    };
                    if set.is_none() {
                        let default = crate::context::default_fn_symbol(module, name);
                        if let Some(f) = self.functions.get(default.as_str()) {
                            reach(f);
                        }
                    }
                    out.push(Entered {
                        context,
                        by: call,
                        value,
                        set: set.is_some(),
                    });
                }
            }
        }
        out
    }

    /// Every call of a user function in the body and the parameter defaults of `f`.
    fn calls_of(&self, f: &'p FnDecl) -> Vec<Call<'p>> {
        let mut out = Vec::new();
        let written = f.params.iter().filter(|p| !p.context);
        for default in written.filter_map(|p| p.default.as_ref()) {
            shared::expr(default, &mut |e| {
                out.extend(self.called(e, NOWHERE));
                true
            });
        }
        self.calls_in_block(&f.body, &mut out);
        out
    }

    fn calls_in_block(&self, block: &'p Block, out: &mut Vec<Call<'p>>) {
        let stmts = &block.stmts;
        for (at, stmt) in stmts.iter().enumerate() {
            let mut note = |e: &'p Expr| {
                out.extend(self.called(e, Scope { stmts, at }));
                true
            };
            match stmt {
                Stmt::If { cond, .. } => shared::expr(cond, &mut note),
                Stmt::For { iter, .. } => shared::for_iter(iter, &mut note),
                _ => shared::stmt(stmt, &mut note),
            }
            each_block(stmt, &mut |inner| self.calls_in_block(inner, out));
        }
    }

    /// The headings, and the drafts as rows below them. `direct`: the calls whose result is
    /// emitted as it is; `more`: the others `fn main` makes for what it emits.
    fn named(
        self,
        direct: &[Call<'p>],
        more: &[Call<'p>],
        entered: &[Entered<'p>],
    ) -> (Vec<Found>, Calls) {
        let setting = |e: &&Entered<'p>| {
            let owner = Owner::SetBy(e.by.span, &e.context.name.node);
            self.drafts.iter().any(|d| d.owner == owner)
        };
        let mut first: Vec<Call<'p>> = direct.to_vec();
        for call in entered.iter().filter(setting).map(|e| e.by) {
            if first.iter().all(|known| known.span != call.span) {
                first.push(call);
            }
        }
        let calls = self.call_names(&first, more);
        let of_call = |span: &Span| calls.get(span).map(|c| c.name.clone()).unwrap_or_default();
        let plain = |owner: &Owner<'p>| match owner {
            Owner::Function(symbol) => self.spelled(symbol),
            Owner::Call(span) => of_call(span),
            Owner::Context(_, name) => name.to_string(),
            Owner::SetBy(span, name) => format!("{}.{name}", of_call(span)),
        };
        let owners: BTreeSet<Owner<'p>> = (self.drafts.iter())
            .filter(|d| !d.from.computed())
            .map(|d| d.owner)
            .collect();
        let heading = |owner: Owner<'p>| {
            let text = plain(&owner);
            match owner {
                // Another module's context of the same name, or a function called like it.
                Owner::Context(module, name)
                    if !module.is_empty()
                        && owners.iter().any(|o| *o != owner && plain(o) == text) =>
                {
                    format!("{}::{name}", self.module_name(module))
                }
                _ => text,
            }
        };
        let headings: BTreeMap<Owner<'p>, String> = (self.drafts.iter())
            .map(|d| (d.owner, heading(d.owner)))
            .collect();
        let mut keys: BTreeSet<String> = BTreeSet::new();
        let (mut meant, mut passed) = (BTreeMap::new(), BTreeMap::new());
        let mut rows: Vec<(Origin, Found)> = Vec::new();
        for computed in [false, true] {
            let plain = |d: &Draft<'p>| Heading::new(&headings[&d.owner], d.below.as_deref());
            let mut rows_of: BTreeMap<String, usize> = BTreeMap::new();
            for d in self
                .drafts
                .iter()
                .filter(|d| computed || !d.from.computed())
            {
                *rows_of.entry(plain(d).key()).or_default() += 1;
            }
            for d in self.drafts.iter().filter(|d| computed == d.from.computed()) {
                let mut at = plain(d);
                if d.default && rows_of[&at.key()] > 1 {
                    // Two constructors make the same struct, or a call passes what another
                    // leaves alone: the default stands under the function that has it.
                    let function = self.spelled(&d.call.function.name.node);
                    at = Heading::new(&function, Some(d.param));
                    if keys.contains(&at.key()) {
                        at = Heading::new(&format!("{function}@default"), Some(d.param));
                    }
                }
                let more = (2..).map(|n| format!("{}#{n}", at.key()));
                let mut free = std::iter::once(at.key()).chain(more);
                let key = free.find(|key| !keys.contains(key)).unwrap_or_default();
                keys.insert(key.clone());
                if let Owner::Call(by) | Owner::SetBy(by, _) = d.owner {
                    let passed: &mut Vec<_> = passed.entry(by).or_default();
                    passed.push((key.clone(), d.at));
                }
                meant.extend(self.meant(d, &calls).map(|meant| (key.clone(), meant)));
                let name = at.below.unwrap_or_else(|| d.arg.name.clone());
                let row = TuneRow {
                    key,
                    group: at.group,
                    arg: ArgRow {
                        name,
                        ..d.arg.clone()
                    },
                    at: d.at,
                };
                let found = Found {
                    row,
                    bound_by: d.call.key(),
                    param: d.param.to_string(),
                };
                rows.push((d.from, found));
            }
        }
        rows.sort_by_key(|(from, _)| match from {
            Origin::Call { number, .. } => *number,
            Origin::Context { .. } => usize::MAX,
        });
        // Heading by heading, each where its first row is.
        let mut places: BTreeMap<String, usize> = BTreeMap::new();
        for (_, found) in &rows {
            let next = places.len();
            places.entry(found.row.group.clone()).or_insert(next);
        }
        let mut found: Vec<Found> = rows.into_iter().map(|(_, found)| found).collect();
        found.sort_by_key(|f| places[&f.row.group]);
        let of = self.written(calls.into_values().collect(), &passed);
        (found, Calls { of, keys: meant })
    }

    /// What the key of `d` means; `None` when it has the name of a `let` in it.
    fn meant(&self, d: &Draft<'p>, calls: &BTreeMap<Span, Named<'p>>) -> Option<Meant> {
        let only = |symbol: &str| {
            let same = calls
                .values()
                .filter(|c| c.call.function.name.node == symbol);
            same.count() == 1
        };
        let place = || format!("{}.{}", d.call.function.name.node, d.param);
        Some(match (d.owner, d.from) {
            (Owner::Call(by) | Owner::SetBy(by, _), _) => {
                let by = calls.get(&by).filter(|by| !by.bound)?;
                let symbol = &by.call.function.name.node;
                Meant {
                    of: self.spelled(symbol),
                    only: only(symbol),
                    which: Which::Call(by.number - 1),
                }
            }
            (Owner::Context(module, name), Origin::Context { only, set }) => Meant {
                of: format!("context {module}::{name}"),
                only,
                which: Which::Shared(match (d.default, set) {
                    (true, _) => place(),
                    (false, true) => "set by a call".to_string(),
                    (false, false) => "where it is declared".to_string(),
                }),
            },
            (Owner::Context(_, symbol) | Owner::Function(symbol), _) => Meant {
                of: self.spelled(symbol),
                only: only(symbol),
                which: Which::Shared(place()),
            },
        })
    }

    /// The calls of every function as the source has them. `passed`: the numbers of each, their
    /// keys and where they are written.
    fn written(
        &self,
        mut calls: Vec<Named<'p>>,
        passed: &BTreeMap<Span, Vec<(String, Span)>>,
    ) -> BTreeMap<String, Vec<Written>> {
        calls.sort_by_key(|c| c.number);
        let text = |at: Span| self.loaded.source.get(at.start..at.end).unwrap_or_default();
        // `_` in the place of every one of `holes`; one inside another goes with that.
        let cut = |all: Span, mut holes: Vec<Span>| {
            holes.sort_by_key(|at| at.start);
            let (mut out, mut from) = (String::new(), all.start);
            for at in holes {
                if at.start >= from && at.end <= all.end {
                    out.push_str(text(Span::new(from, at.start)));
                    out.push('_');
                    from = at.end;
                }
            }
            out.push_str(text(Span::new(from, all.end)));
            line(&out)
        };
        let mut out: BTreeMap<String, Vec<Written>> = BTreeMap::new();
        for c in &calls {
            let (symbol, span) = (&c.call.function.name.node, c.call.span);
            let numbers = passed.get(&span).map_or(&[][..], Vec::as_slice);
            let statement = c.call.scope.stmts.get(c.call.scope.at);
            let of_it = calls
                .iter()
                .filter(|c| c.call.function.name.node == *symbol);
            let written = numbers
                .iter()
                .map(|(key, at)| (key.clone(), line(text(*at))));
            out.entry(self.spelled(symbol)).or_default().push(Written {
                call: line(text(span)),
                form: cut(span, numbers.iter().map(|(_, at)| *at).collect()),
                numbers: written.collect(),
                place: cut(
                    statement.map_or(span, Stmt::span),
                    of_it.map(|c| c.call.span).collect(),
                ),
            });
        }
        out
    }

    /// What each call is called: the function, and with several calls of it which one. The
    /// names of `first` do not depend on `more`.
    fn call_names(&self, first: &[Call<'p>], more: &[Call<'p>]) -> BTreeMap<Span, Named<'p>> {
        let mut names = BTreeMap::new();
        let mut all: Vec<Call<'p>> = Vec::new();
        for calls in [first, more] {
            let new = |c: &&Call<'p>| all.iter().all(|known| known.span != c.span);
            let calls: Vec<Call<'p>> = calls.iter().filter(new).copied().collect();
            all.extend(&calls);
            for call in &calls {
                let symbol = &call.function.name.node;
                let same: Vec<&Call> = (all.iter())
                    .filter(|c| c.function.name.node == *symbol)
                    .collect();
                let bound = call.scope.bound_to();
                let of_it = same.iter().filter(|c| c.scope.bound_to() == bound);
                let own = of_it.count() == 1;
                let number = same.iter().take_while(|c| c.span != call.span).count() + 1;
                let bound = bound.filter(|_| own && same.len() > 1);
                let name = match bound {
                    _ if same.len() == 1 => self.spelled(symbol),
                    Some(bound) => format!("{}@{bound}", self.spelled(symbol)),
                    None => format!("{}@{number}", self.spelled(symbol)),
                };
                let named = Named {
                    call: *call,
                    name,
                    number,
                    bound: bound.is_some(),
                };
                names.insert(call.span, named);
            }
        }
        names
    }

    fn module_name(&self, prefix: &'p str) -> &str {
        self.modules.get(prefix).map_or(prefix, String::as_str)
    }

    /// A function as the entry file calls it, `lib::maschine`.
    fn spelled(&self, symbol: &'p str) -> String {
        match module_of(symbol) {
            "" => symbol.to_string(),
            module => format!("{}::{}", self.module_name(module), unmangle_name(symbol)),
        }
    }
}

/// The name of every imported module: its folder or file, with as many of the folders above
/// as it takes to tell it from the others (`a/util`, `b/util`).
fn module_names(loaded: &LoadedModule) -> BTreeMap<&str, String> {
    let mut places: BTreeMap<&str, Span> = BTreeMap::new();
    for item in &loaded.program {
        let (module, at) = match item {
            Item::Fn(f) => (module_of(&f.name.node), f.span),
            Item::Context(d) => (d.module.as_str(), d.span),
            _ => continue,
        };
        places.entry(module).or_insert(at);
    }
    places.remove("");
    let paths: BTreeMap<&str, Vec<String>> = (places.into_iter())
        .map(|(module, at)| (module, folders(loaded, &module_display(module), at)))
        .collect();
    let tail = |of: &[String], n: usize| of[of.len().saturating_sub(n)..].join("/");
    let name = |(module, own): (&&'_ str, &Vec<String>)| {
        let alone = |n: &usize| {
            let same = |of: &&Vec<String>| tail(of, *n) == tail(own, *n);
            paths.values().filter(same).count() == 1
        };
        let n = (1..=own.len()).find(alone);
        n.map_or_else(|| module.to_string(), |n| tail(own, n))
    };
    let names: Vec<String> = paths.iter().map(name).collect();
    paths.into_keys().zip(names).collect()
}

/// The path of the module `name` that holds `at`, down to the module itself.
fn folders(loaded: &LoadedModule, name: &str, at: Span) -> Vec<String> {
    let holds = |f: &&crate::diag::SourceFile| (f.start..=f.start + f.len).contains(&at.start);
    let Some(file) = loaded.files.iter().find(holds) else {
        return vec![name.to_string()];
    };
    let mut path: Vec<String> = (std::path::Path::new(&file.path).components())
        .map(|c| c.as_os_str().to_string_lossy().into_owned())
        .collect();
    path.pop();
    if path.last().is_none_or(|folder| folder != name) {
        path.push(name.to_string());
    }
    path
}

fn each_block<'p>(stmt: &'p Stmt, f: &mut dyn FnMut(&'p Block)) {
    match stmt {
        Stmt::If {
            then_block,
            else_block,
            ..
        } => {
            f(then_block);
            else_block.iter().for_each(f);
        }
        Stmt::For { body, .. } => f(body),
        _ => {}
    }
}

/// The argument each parameter of `f` is given. `None`: they do not fit (an error of the
/// design), or a spread hides which is which.
fn passed<'p>(f: &'p FnDecl, args: &'p [Arg]) -> Option<Vec<Option<&'p Expr>>> {
    let mut slots: Vec<Option<&'p Expr>> = vec![None; f.params.len()];
    for a in args {
        let free = |(p, slot): (&FnParam, &Option<&Expr>)| !p.context && slot.is_none();
        let at = match &a.name {
            _ if matches!(a.value, Expr::Spread { .. }) => None,
            Some(name) => f.params.iter().position(|p| p.name.node == name.node),
            None => f.params.iter().zip(&slots).position(free),
        };
        *slots.get_mut(at?)? = Some(&a.value);
    }
    Some(slots)
}

/// Every parenthesis of `text` that is in no comment and no string: whether it opens.
fn parentheses(text: &str) -> Vec<bool> {
    if !text.contains(['(', ')']) {
        return Vec::new();
    }
    let tokens = crate::lexer::lex(text).tokens;
    let opens = tokens.iter().filter_map(|t| match t.node {
        Token::LParen => Some(true),
        Token::RParen => Some(false),
        _ => None,
    });
    opens.collect()
}

/// The whole expression at `at`: the parser gives `(a + b) * 2` the span from `a` on, so the
/// parentheses it lacks are taken in from beside it.
fn whole(source: &str, at: Span) -> Span {
    let (mut open, mut unopened) = (0usize, 0usize);
    let text = source.get(at.start..at.end).unwrap_or_default();
    for opens in parentheses(text) {
        match opens {
            true => open += 1,
            false if open > 0 => open -= 1,
            false => unopened += 1,
        }
    }
    let mut all = at;
    for _ in 0..unopened {
        let before = source[..all.start].trim_end();
        all.start = before.strip_suffix('(').map_or(all.start, str::len);
    }
    for _ in 0..open {
        let after = source[all.end..].trim_start();
        all.end = (after.strip_prefix(')')).map_or(all.end, |rest| source.len() - rest.len());
    }
    all
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::module::tests::TempTree;
    use crate::pipeline::{compile_loaded, CompileResult, Phase};

    fn load(entry: &std::path::Path) -> LoadedModule {
        let loaded = crate::module::load(entry);
        assert!(!loaded.has_errors(), "{:#?}", loaded.diagnostics);
        loaded
    }

    fn compile(loaded: LoadedModule, entry: &std::path::Path) -> CompileResult {
        compile_loaded(loaded, entry, Phase::Check, &BTreeMap::new(), &None)
    }

    /// Every row as `key = the expression that sets it`.
    fn listed(loaded: &LoadedModule) -> Vec<String> {
        let text = |row: &TuneRow| loaded.source[row.at.start..row.at.end].to_string();
        let rows = discover(loaded).rows;
        for row in &rows {
            let below = row.key.strip_prefix(row.group.as_str());
            let name = below.map(|b| b.strip_prefix('.').unwrap_or(b));
            assert!(name == Some(&row.arg.name) || name == Some(""), "{row:?}");
        }
        let keys: BTreeSet<&str> = rows.iter().map(|r| r.key.as_str()).collect();
        assert_eq!(keys.len(), rows.len(), "every key once");
        rows.iter()
            .map(|r| format!("{} = {}", r.key, text(r)))
            .collect()
    }

    const NUMBERS: &str = "\
pub struct Cfg {
    wall: Length,    /// How thick the boards are
    tilt: Angle,
    holes: Count,
}
pub fn cfg(wall: Length = 3.0mm, tilt: Angle = 10.5deg, holes: Count = 2, half: Length = wall / 2.0) -> Cfg {
    require(wall > 1mm);
    return Cfg { wall: wall + half, tilt: tilt, holes: holes };
}
/// The machine's numbers
context c: Cfg = cfg(holes: 4);
";

    const PARTS: &str = "\
import \"../screws\";
pub struct Made { body: Solid, len: Length }
pub fn stroke() -> Length { return c.wall * 2; }
pub fn made(len: Length, off: Length, h: Length = (len + off) * 2, deep: Length = c.wall, bore: Length = 2.5mm) -> Made {
    let body = cut(box(len, 40mm + off, h + deep), move(box(bore, 5mm, 90mm), screws::pitch(), 5mm, 0mm));
    return Made { body: rotate(body, 0, 0, 1, c.tilt), len: len };
}
pub fn row(n: Count = 3) -> Solid { return union(..[move(box(2mm, 2mm, c.wall), 3mm * i, 0mm, 0mm) for i in 0..n]); }
";

    const SCREWS: &str = "\
struct Cfg { pitch: Length }
fn cfg(pitch: Length = 1.25mm) -> Cfg { return Cfg { pitch: pitch * 4 }; }
context s: Cfg = cfg();
pub fn pitch() -> Length { return s.pitch; }
";

    const MAIN: &str = "\
import \"../lib\";
fn main() {
    process fdm;
    let made = lib::made(20.0mm, lib::stroke());
    emit made.body;
    emit lib::row();
}
";

    /// A folder that imports a folder that imports a folder.
    fn machine() -> (TempTree, LoadedModule) {
        let tree = TempTree::new();
        tree.write("screws/screws.datum", SCREWS);
        tree.write("lib/numbers.datum", NUMBERS);
        tree.write("lib/parts.datum", PARTS);
        tree.write("main/main.datum", MAIN);
        let loaded = load(&tree.path("main"));
        (tree, loaded)
    }

    // Value: protects=every number of a design in folders is a row once, under a readable
    // heading, with the expression an author would edit; fails_when=a kind of row, a module
    // behind an import, or the context's own arguments are missed.
    #[test]
    fn a_design_in_folders_has_its_calls_and_every_context() {
        let (_tree, loaded) = machine();
        assert_eq!(
            listed(&loaded),
            [
                "lib::made.len = 20.0mm",
                "lib::made.off = lib::stroke()",
                "lib::made.h = (len + off) * 2",
                "lib::made.deep = c.wall",
                "lib::made.bore = 2.5mm",
                "lib::row.n = 3",
                "c.wall = 3.0mm",
                "c.tilt = 10.5deg",
                "c.holes = 4",
                "c.half = wall / 2.0",
                "s.pitch = 1.25mm",
            ]
        );
        let model = discover(&loaded);
        let row = |key: &str| &model.row(key).expect(key).arg;
        let wall = row("c.wall");
        assert_eq!(wall.default, Some(Quantity::mm(3.0)));
        assert_eq!(
            wall.description.as_deref(),
            Some("How thick the boards are")
        );
        assert_eq!(wall.group.as_deref(), Some("The machine's numbers"));
        assert!(!wall.derived && wall.formula.is_none());
        // Formulas as written, also where the parser drops a parenthesis or adds an argument.
        let formula = |key: &str| row(key).formula.clone().unwrap_or_default();
        assert_eq!(formula("lib::made.off"), "lib::stroke()");
        assert_eq!(formula("lib::made.h"), "(len + off) * 2");
        assert_eq!(formula("lib::made.deep"), "c.wall");
        assert_eq!(formula("c.half"), "wall / 2.0");
        assert_eq!(row("c.half").default, Some(Quantity::mm(1.5)));
    }

    // Value: protects=a text beside a number does not move the number's place;
    // fails_when=the parentheses or the `//` in a text are read as code.
    #[test]
    fn a_text_in_the_source_is_no_code() {
        let make = || {
            let tree = TempTree::new();
            tree.write(
                "main.datum",
                r#"fn wide(t: Text, by: Length = 5mm) -> Length { return by; }
fn part(w: Length, name: Text = ":)", h: Length = 2mm) -> Solid { return box(w, h, h); }
fn slab(w: Length) -> Solid { return box(w, 1mm, 1mm); }
fn main() {
    process fdm;
    emit part(wide(":( // ("));
    emit slab(wide(":)"));
}
"#,
            );
            let loaded = load(&tree.path("main.datum"));
            (tree, loaded)
        };
        let rows = [
            "part.w = wide(\":( // (\")",
            "part.h = 2mm",
            "wide.by = 5mm",
            "slab.w = wide(\":)\")",
        ];
        assert_eq!(listed(&make().1), rows);
        let tried = [
            ("part.w", "7mm"),
            ("part.h", "3mm"),
            ("wide.by", "6mm"),
            ("slab.w", "8mm"),
        ];
        same_as_edited(&make, "main.datum", &tried);
    }

    // Value: protects=the word behind `align:` leads to no `let` of that name; fails_when=a part that
    // is not emitted gets rows; why_new=an option of a text is the only word among the values;
    // no_claim=a function of the design's own with such a parameter gets its value (second case)
    #[test]
    fn the_word_of_align_is_no_variable() {
        let rows = |own: &str| {
            let tree = TempTree::new();
            let source = format!(
                "fn wide(w: Length) -> Length {{ return w; }}
                 {own}
                 fn main() {{
                     process fdm;
                     let center = wide(9mm);
                     emit extrude(text_profile(\"M6\", wide(5mm), align: center), 1mm, datum_z());
                 }}"
            );
            listed(&load(&tree.write("main.datum", &source)))
        };
        assert_eq!(rows(""), ["wide.w = 5mm"]);
        let own = "fn text_profile(t: Text, h: Length, align: Length) -> Profile \
                   { return rect_profile(h, align); }";
        let read = rows(own);
        assert!(read.iter().any(|row| row.ends_with("= 9mm")), "{read:?}");
    }

    /// Try each `(key, value)` alone on the design `make` writes, and hold it against the same
    /// design with that value written into the source. The values are not longer than what
    /// they replace, so that every other span stays where it is.
    fn same_as_edited(
        make: &dyn Fn() -> (TempTree, LoadedModule),
        entry: &str,
        tried: &[(&str, &str)],
    ) {
        for (key, value) in tried {
            let (tree, mut loaded) = make();
            let entry = tree.path(entry);
            let model = discover(&loaded);
            let at = model.row(key).expect(key).at;
            let file = (loaded.files.iter())
                .find(|f| (f.start..f.start + f.len).contains(&at.start))
                .expect("its file");
            let path = file.path.clone();
            let mut text = std::fs::read_to_string(&path).expect("the source");
            assert!(value.len() <= at.len(), "{key}");
            let padded = format!("{value:<n$}", n = at.len());
            text.replace_range(at.start - file.start..at.end - file.start, &padded);

            let values = BTreeMap::from([(key.to_string(), model.parse(key, value).expect(key))]);
            let resolved = resolve(&loaded, &model, &values);
            apply(&mut loaded, &model, &values).expect(key);
            let ours = compile(loaded, &entry);
            std::fs::write(path, text).expect("the edited copy");
            let edited = load(&entry);
            let there = resolve(&edited, &discover(&edited), &BTreeMap::new());
            assert_eq!(resolved, there, "{key}");
            let edited = compile(edited, &entry);

            // One value the designs here forbid.
            let fine = *value != "0.5mm";
            assert_eq!(ours.accepted(), fine, "{key}: {:?}", ours.diagnostics);
            // The literal's own span ends where the shorter one does.
            let same = |r: &CompileResult| {
                let whole = format!("{:?}", (&r.design, &r.diagnostics, &r.emits, &r.contexts));
                let short = format!("{}..{}", at.start, at.start + value.len());
                whole
                    .replace(&short, "HERE")
                    .replace(&format!("{at:?}"), "HERE")
            };
            assert!(same(&ours) == same(&edited), "{key}");
            let digests =
                |r: &CompileResult| r.design.as_ref().map(crate::geom::memo::shape_digests);
            assert!(digests(&ours) == digests(&edited), "{key}");
        }
        let (_tree, loaded) = make();
        let model = discover(&loaded);
        let missing = |row: &&TuneRow| tried.iter().all(|(key, _)| *key != row.key);
        assert_eq!(model.rows.iter().find(missing), None, "every row is tried");
        let values = resolve(&loaded, &model, &BTreeMap::new());
        assert_eq!(values.len(), model.rows.len(), "every row has a value");
    }

    // Value: protects=a value put into the loaded program IS the edited source, for every row:
    // the same IR with the same spans, the same cache keys, the same diagnostics;
    // fails_when=a copy of the expression is missed, a value arrives rounded, or a span moves.
    #[test]
    fn a_tried_value_is_the_edited_source() {
        let tried = [
            ("lib::made.len", "21.5mm"),
            ("lib::made.off", "5.123456789mm"),
            ("lib::made.h", "70.12345mm"),
            ("lib::made.deep", "6.25mm"),
            ("lib::made.bore", "3.1mm"),
            ("lib::row.n", "7"),
            ("c.wall", "4.7mm"),
            ("c.tilt", "12.3deg"),
            ("c.holes", "9"),
            ("c.half", "1.23456mm"),
            ("s.pitch", "1.75mm"),
            ("c.wall", "0.5mm"),
        ];
        same_as_edited(&machine, "main", &tried);
    }

    /// `fn main` works on what the functions make before it emits it.
    const COMPUTED: &str = "\
struct Made { body: Solid, len: Length }
fn plate(w: Length, h: Length = 3.00mm) -> Solid { require(w > 1mm); return box(w, 9mm, h); }
fn made(l: Length) -> Made { return Made { body: box(l, 2mm, 2mm), len: l * 2 }; }
fn pair(d: Length) -> (Solid, Solid) { return (box(d, 1mm, 1mm), box(1mm, d, 1mm)); }
fn off(d: Length) -> Length { return d * 3; }
fn spots(n: Count) -> [Length] { return [20mm * i for i in 0..n]; }
fn peg(x: Length, r: Length) -> Solid { return move(box(r, r, r), x, 0mm, 0mm); }
fn main() {
    process fdm;
    let unused = plate(99.0mm);
    let m = made(12.0mm);
    let (a, b) = pair(11.0mm);
    let parts = [plate(13.0mm), m.body];
    let x = move(rotate(plate(14.0mm, h: 2mm * 2), 0, 0, 1, 180deg), 15mm + off(1.25mm), 0mm, 0mm);
    emit union(x, a, move(parts[1], m.len, 0mm, 0mm), parts[0]);
    emit plate(16.0mm);
    let side = 5.0mm;
    let p = [peg(spot, side) for spot in spots(2)];
    let row = union(..p, peg(m.len - 1mm, 2.5mm));
    emit move(row, 0mm, 50mm, 0mm);
    emit union(..[peg(7mm * unused, 1.5mm) for unused in 1..4]);
}
";

    fn computed() -> (TempTree, LoadedModule) {
        let tree = TempTree::new();
        let loaded = load(&tree.write("part.datum", COMPUTED));
        (tree, loaded)
    }

    // Value: protects=an emit that is computed gives the numbers of every call it is made
    // from, in reading order, and of no other; fails_when=a call inside a builtin, a list, a
    // tuple, an operator, a loop or behind a `let` is missed, or a call nothing emitted
    // depends on gets rows.
    #[test]
    fn what_is_emitted_leads_to_every_call_it_is_made_from() {
        let (_tree, loaded) = computed();
        assert_eq!(
            listed(&loaded),
            [
                "plate@x.w = 14.0mm",
                "plate@x.h = 2mm * 2",
                "off.d = 1.25mm",
                "pair.d = 11.0mm",
                "plate@parts.w = 13.0mm",
                "made.l = 12.0mm",
                // The one that is emitted as it is has the plain name.
                "plate.w = 16.0mm",
                "plate.h = 3.00mm",
                "peg@p.x = spot",
                "peg@p.r = 5.0mm",
                "spots.n = 2",
                "peg@row.x = m.len - 1mm",
                "peg@row.r = 2.5mm",
                "peg@3.x = 7mm * unused",
                "peg@3.r = 1.5mm",
            ]
        );
    }

    // Value: protects=the values of a computed emit are the edited source too; fails_when=as
    // for a call that is emitted as it is.
    #[test]
    fn a_tried_value_of_a_computed_emit_is_the_edited_source() {
        let tried = [
            ("plate@x.w", "14.5mm"),
            ("plate@x.h", "4.125mm"),
            ("off.d", "1.75mm"),
            ("pair.d", "10.5mm"),
            ("plate@parts.w", "12.5mm"),
            ("made.l", "11.5mm"),
            ("plate.w", "17.5mm"),
            ("plate.h", "3.25mm"),
            ("peg@p.x", "4mm"),
            ("peg@p.r", "4.5mm"),
            ("spots.n", "3"),
            ("peg@row.x", "31.5mm"),
            ("peg@row.r", "3.5mm"),
            ("peg@3.x", "8.5mm"),
            ("peg@3.r", "1.7mm"),
            ("plate@x.w", "0.5mm"),
        ];
        same_as_edited(&computed, "part.datum", &tried);
    }

    // Value: protects=a value somebody pinned keeps its key when `fn main` starts to use more
    // calls; fails_when=a call that is emitted as it is is renamed because of another one.
    #[test]
    fn a_key_stays_when_more_calls_are_used() {
        let lib = "struct P { d: Length, w: Length }\n\
            fn small(d: Length = 1mm, w: Length = 2mm) -> P { return P { d: d, w: w }; }\n\
            fn large(d: Length = 8mm) -> P { return P { d: d, w: 9mm }; }\n\
            fn part(p: P, h: Length = 3mm) -> Solid { return box(p.d, p.w, h); }\n";
        let main = |more: &str| {
            format!("{lib}fn main() {{ process fdm; let a = part(small(w: 5mm), h: 4mm); {more} emit a; }}\n")
        };
        let before = rows_of(&main(""));
        assert_eq!(before, ["part.p.d = 1mm", "part.p.w = 5mm", "part.h = 4mm"]);
        let after = rows_of(&main(
            "emit move(part(large()), 9mm, 0mm, 0mm); emit union(part(small(w: 6mm)), a);",
        ));
        assert_eq!(
            after,
            [
                "large.d = 8mm",
                "part@default.h = 3mm",
                "part@3.p.w = 6mm",
                "part.p.d = 1mm",
                "part.p.w = 5mm",
                "part.h = 4mm",
            ]
        );
    }

    /// The calls of a design whose `fn main` has this body.
    fn calls_of(body: &str) -> Calls {
        let tree = TempTree::new();
        let source = format!(
            "fn plate(w: Length = 20mm, h: Length = 3mm) -> Solid {{ return box(w, 9mm, h); }}\n\
             fn other() -> Solid {{ return box(1mm, 1mm, 1mm); }}\n\
             fn main() {{ process fdm; {body}\n}}\n"
        );
        discover(&load(&tree.write("part.datum", &source))).calls
    }

    // Value: protects=a value somebody holds never goes to another number: a key that counts the
    // calls is given up as soon as an edit leaves a doubt which call it is, and is kept when the
    // calls are the same or say themselves which is which; fails_when=only the number of calls is
    // compared, or only the key.
    #[test]
    fn a_key_that_counts_calls_is_kept_only_for_the_same_call() {
        let two = "emit plate(30mm); emit plate(40mm);";
        let moved = "emit plate(30mm); emit move(plate(30mm), 90mm, 0mm, 0mm);";
        let in_one = "emit union(plate(30mm), move(plate(40mm), 90mm, 0mm, 0mm));";
        // Before, after, and which of the keys of both do not mean what they meant.
        for (before, after, lost) in [
            (two, two, &[][..]),
            // The numbers themselves, and what has nothing to do with these calls.
            (two, "emit plate(30mm); emit plate(45mm);", &[]),
            (two, "emit other(); emit plate(30mm);\n emit plate( 40mm ); // two", &[]),
            (two, "emit plate(30mm); emit plate(40mm, h: 5mm);", &["plate@2.h"]),
            // One more or less.
            (two, "emit plate(20mm); emit plate(30mm); emit plate(40mm);", &["plate@1.w", "plate@2.w", "plate@3.w"]),
            (two, "emit plate(30mm); emit plate(40mm); emit plate(50mm);", &["plate@3.w"]),
            (two, "emit plate(30mm); emit plate(40mm); emit plate(40mm);", &["plate@2.w", "plate@3.w"]),
            (two, "emit plate(40mm);", &["plate.w", "plate@1.w", "plate@2.w"]),
            // Nothing else has its value now.
            ("emit plate(30mm);", "emit other();", &[]),
            ("emit plate(30mm, h: 5mm);", "emit plate(30mm);", &[]),
            // It may be, under another key.
            (
                two,
                "emit plate(30mm); emit plate(h: 5mm);",
                &["plate.w", "plate@2.h", "plate@2.w"],
            ),
            (
                two,
                "let a = plate(30mm); let b = plate(40mm); emit a; emit b;",
                &["plate@1.w", "plate@2.w"],
            ),
            // As many as before, but they can be others.
            (two, "emit plate(20mm); emit plate(30mm);", &["plate@1.w", "plate@2.w"]),
            (two, "emit plate(40mm); emit plate(30mm);", &["plate@1.w", "plate@2.w"]),
            // Equal ones are told apart by where they stand.
            (moved, moved, &[]),
            // Its text is found, but its place has another one now.
            (
                "emit plate(31mm); emit move(plate(30mm), 90mm, 0mm, 0mm);",
                "emit move(plate(31mm), 90mm, 0mm, 0mm); emit plate(30mm);",
                &["plate.w", "plate@2.w"],
            ),
            (two, "emit plate(30mm); emit move(plate(40mm), 1mm, 0mm, 0mm);", &["plate.w", "plate@1.w"]),
            (moved, "emit move(plate(30mm), 90mm, 0mm, 0mm); emit move(plate(30mm), 95mm, 0mm, 0mm);", &["plate.w", "plate@1.w", "plate@2.w"]),
            (in_one, "emit union(plate(30mm), move(plate(45mm), 90mm, 0mm, 0mm));", &[]),
            (in_one, "emit union(plate(20mm), move(plate(30mm), 90mm, 0mm, 0mm));", &["plate@1.w", "plate@2.w"]),
            // The only call, however it is written; and then the plain name is the default's.
            ("emit plate(30mm);", "emit move(plate(35mm), 1mm, 0mm, 0mm);", &[]),
            ("emit plate(30mm);", "emit plate();", &[]),
            ("emit plate(30mm);", "emit plate(); emit plate(30mm);", &["plate.w", "plate@2.w"]),
            ("emit plate(); emit plate(30mm);", "emit plate(30mm);", &["plate.w", "plate@2.w"]),
            // Named by what they are bound to: no matter how many there are.
            (
                "let a = plate(30mm); let b = plate(40mm); emit a; emit b;",
                "let c = plate(20mm); let b = plate(41mm); let a = plate(31mm); emit c; emit b; emit a;",
                &[],
            ),
        ] {
            let found = calls_of(before).moved(&calls_of(after), |_| false);
            assert!(found.iter().eq(lost), "{before} -> {after}: {found:?}");
        }
        // Both numbers are others now, and the calls the same if that is what was asked for.
        let (before, after) = (
            calls_of(two),
            calls_of("emit plate(31mm); emit plate(45mm);"),
        );
        assert_eq!(before.moved(&after, |_| false).len(), 2);
        assert!(before.moved(&after, |_| true).is_empty());
        let only_first = |key: &str| key == "plate@1.w";
        assert!(before.moved(&after, only_first).iter().eq(["plate@1.w"]));
    }

    // Value: protects=the plain name of a context for the number it means: when one more call sets
    // the context, or a context of that name comes first, it is another one; fails_when=only calls
    // are looked at.
    #[test]
    fn a_context_that_is_set_in_more_places_has_other_numbers() {
        let calls = |context: &str, body: &str| {
            let head = format!("import \"a/util\";\n{context}fn main() {{ process fdm;");
            discover(&plates(&format!("{head} {body} }}\n")).1).calls
        };
        let one = calls("", "emit util::plate(5mm, c: util::cfg(t: 4mm));");
        let same = calls(
            "",
            "emit move(util::plate(6mm, c: util::cfg(t: 5mm)), 1mm, 0mm, 0mm);",
        );
        assert_eq!(one.moved(&same, |_| false), BTreeSet::new());
        let two = "emit util::plate(5mm, c: util::cfg(t: 4mm)); emit util::plate(7mm);";
        let moved = one.moved(&calls("", two), |_| false);
        assert!(moved.contains("c.t"), "4mm was meant, not 3mm: {moved:?}");
        assert!(!moved.contains("c.w"), "that is the 16mm still");
        let own =
            "struct Own { t: Length }\nfn own(t: Length = 1mm) -> Own { return Own { t: t }; }\n\
                   context c: Own = own();\nfn mine() -> Solid { return box(c.t, c.t, c.t); }\n";
        let both = calls(
            own,
            "emit util::plate(5mm, c: util::cfg(t: 4mm)); emit mine();",
        );
        assert!(one.moved(&both, |_| false).contains("c.t"));
    }

    // Value: protects=the walk looks into each statement once; fails_when=a value that is used
    // twice at every step is followed 2^60 times.
    #[test]
    fn a_long_chain_of_values_is_followed_once() {
        let steps: String = (0..60)
            .map(|i| format!("let a{} = union(a{i}, move(a{i}, 1mm, 0mm, 0mm)); ", i + 1))
            .collect();
        let part = "fn part(w: Length) -> Solid { return box(w, w, w); }\n";
        assert_eq!(
            rows_of(&format!(
                "{part}fn main() {{ process fdm; let a0 = part(2mm); {steps} emit a60; }}\n"
            )),
            ["part.w = 2mm"]
        );
    }

    /// The rows of a design of one file, as [`listed`].
    fn rows_of(source: &str) -> Vec<String> {
        let tree = TempTree::new();
        listed(&load(&tree.write("part.datum", source)))
    }

    // Value: protects=two calls of one function are two numbers and their shared default one;
    // fails_when=one value reaches both calls, or a default gets a row for every call.
    #[test]
    fn every_call_has_its_own_arguments_and_all_share_a_default() {
        let bracket =
            "fn bracket(w: Length, h: Length = 3mm) -> Solid { return box(w, 9mm, h); }\n";
        let main = "fn main() { process fdm; let left = bracket(10mm); let right = bracket(20mm, h: 4mm); \
                    emit left; emit right; emit bracket(30mm); }\n";
        let two = format!("{bracket}{main}");
        assert_eq!(
            rows_of(&two),
            [
                "bracket@left.w = 10mm",
                "bracket.h = 3mm",
                "bracket@right.w = 20mm",
                "bracket@right.h = 4mm",
                "bracket@3.w = 30mm",
            ]
        );
        let tree = TempTree::new();
        let entry = tree.write("part.datum", &two);
        let mut loaded = load(&entry);
        let model = discover(&loaded);
        let values = BTreeMap::from([
            ("bracket@right.w".to_string(), Quantity::mm(25.0)),
            ("bracket.h".to_string(), Quantity::mm(5.0)),
        ]);
        apply(&mut loaded, &model, &values).expect("applied");
        let design = compile(loaded, &entry).design.expect("a design");
        let boxes: Vec<String> = (design.shapes.iter())
            .map(|s| format!("{:?}", s.kind))
            .collect();
        let edited = two.replace("20mm", "25mm").replace("= 3mm", "= 5mm");
        tree.write("part.datum", &edited);
        let edited = compile(load(&entry), &entry).design.expect("a design");
        let there: Vec<String> = (edited.shapes.iter())
            .map(|s| format!("{:?}", s.kind))
            .collect();
        assert_eq!(boxes, there);
    }

    // Value: protects=the number of `let w = 20mm; emit f(w);` is the 20mm, which everything
    // that reads `w` follows; fails_when=a shadowed or a comprehension's name is taken for it.
    #[test]
    fn an_argument_leads_to_the_let_it_is_written_in() {
        let part = "fn part(w: Length, d: Length, h: Length) -> Solid { return box(w, d, h); }\n";
        let main = "fn main() { process fdm; let w = 1mm; let w = 20mm; let h = w / 2; \
                    let p = part(w, w, h); let w = 3mm; emit p; }\n";
        assert_eq!(
            rows_of(&format!("{part}{main}")),
            ["part.w = 20mm", "part.d = w", "part.h = h"]
        );
    }

    // Value: protects=the expression a row points at is whole, so that replacing its text
    // leaves a source that parses; fails_when=parentheses the parser drops, or those in a
    // comment, shift its ends.
    #[test]
    fn a_row_points_at_the_whole_expression() {
        let part = "fn part(a: Length, b: Length = ((a + 1mm) * 2), c: Length = (a // (one\n + b) * 2) -> Solid {\n\
                    return box(a, b, c); }\n";
        let main = "fn main() { process fdm; emit part(2 * (1mm + 3mm)); }\n";
        assert_eq!(
            rows_of(&format!("{part}{main}")),
            [
                "part.a = 2 * (1mm + 3mm)",
                "part.b = (a + 1mm) * 2",
                "part.c = (a // (one\n + b) * 2",
            ]
        );
    }

    /// Two modules with a context `c`, and one that only passes through.
    fn plates(main: &str) -> (TempTree, LoadedModule) {
        let tree = TempTree::new();
        let plate = "pub struct Cfg { t: Length, w: Length }\n\
            pub fn cfg(t: Length = 3mm, w: Length = 16mm) -> Cfg { return Cfg { t: t, w: w }; }\n\
            context c: Cfg = cfg();\n\
            pub fn plate(l: Length) -> Solid { return box(l, c.w, c.t); }\n";
        tree.write("a/util/util.datum", plate);
        tree.write("b/util/util.datum", plate);
        tree.write(
            "b/cover.datum",
            "import \"util\";\npub fn cover() -> Solid { return util::plate(7mm); }\n",
        );
        tree.write("main.datum", main);
        let loaded = load(&tree.path("main.datum"));
        (tree, loaded)
    }

    // Value: protects=a context somebody sets is changed where it is set, and only there;
    // fails_when=the row points at the default while the call has its own value.
    #[test]
    fn a_context_set_at_a_call_is_changed_there() {
        let rows = |body: &str| {
            let main = format!("import \"a/util\";\nfn main() {{ process fdm; {body} }}\n");
            listed(&plates(&main).1)
        };
        assert_eq!(
            rows("emit util::plate(5mm, c: util::cfg(t: 4mm));"),
            ["util::plate.l = 5mm", "c.t = 4mm", "c.w = 16mm"]
        );
        // Bound first, and read by two calls: still one number.
        assert_eq!(
            rows(
                "let mine = util::cfg(t: 4mm); let x = util::plate(5mm, c: mine); \
                 let y = util::plate(6mm, c: mine); emit x; emit y;"
            ),
            [
                "util::plate@x.l = 5mm",
                "util::plate@y.l = 6mm",
                "c.t = 4mm",
                "c.w = 16mm"
            ]
        );
        // One call sets it, the other leaves it alone.
        assert_eq!(
            rows(
                "let x = util::plate(5mm, c: util::cfg(t: 4mm)); let y = util::plate(6mm); \
                 emit x; emit y;"
            ),
            [
                "util::plate@x.l = 5mm",
                "util::plate@y.l = 6mm",
                "util::plate@x.c.t = 4mm",
                "c.w = 16mm",
                "c.t = 3mm",
            ]
        );
        // The comprehension's `t`, not the one before it.
        assert_eq!(
            rows(
                "let t = 9mm; let all = [util::plate(5mm, c: util::cfg(t: t)) for t in [2mm, 4mm]]; \
                 emit all[0];"
            ),
            ["util::plate.l = 5mm", "c.t = t", "c.w = 16mm"]
        );
    }

    // Value: protects=contexts of one name in several modules, also modules of one name, are
    // told apart by keys that stay readable; fails_when=two rows share a key.
    #[test]
    fn contexts_of_one_name_are_told_apart() {
        let main = "import \"a/util\";\nimport \"b/cover.datum\";\n\
                    fn main() { process fdm; emit util::plate(5mm); emit cover::cover(); }\n";
        assert_eq!(
            listed(&plates(main).1),
            [
                "a/util::plate.l = 5mm",
                "a/util::c.t = 3mm",
                "a/util::c.w = 16mm",
                "b/util::c.t = 3mm",
                "b/util::c.w = 16mm",
            ]
        );
        // The one of the entry module has no other name.
        let own = "import \"a/util\";\ncontext c: Length = 2mm;\n\
                   fn bar() -> Solid { return box(c, c, 5mm); }\n\
                   fn main() { process fdm; emit bar(); emit util::plate(5mm); }\n";
        assert_eq!(
            listed(&plates(own).1),
            [
                "util::plate.l = 5mm",
                "c = 2mm",
                "util::c.t = 3mm",
                "util::c.w = 16mm",
            ]
        );
    }

    // Value: protects=two constructors of one struct keep their own defaults, under the name of
    // the constructor; fails_when=both get the key of the parameter they fill, and a value goes
    // to the first of them.
    #[test]
    fn the_defaults_of_two_constructors_are_told_apart() {
        let lib = "struct P { d: Length, w: Length }\n\
            fn small(d: Length = 1mm, w: Length = 2mm) -> P { return P { d: d, w: w }; }\n\
            fn large(d: Length = 8mm) -> P { return P { d: d, w: 9mm }; }\n\
            fn part(p: P) -> Solid { return box(p.d, p.w, 3mm); }\n";
        let main = |body: &str| format!("{lib}fn main() {{ process fdm; {body} }}\n");
        assert_eq!(
            rows_of(&main(
                "let a = part(small(w: 5mm)); let b = part(large()); emit a; emit b;"
            )),
            ["small.d = 1mm", "part@a.p.w = 5mm", "large.d = 8mm"]
        );
        // With one call there is nothing to tell apart.
        assert_eq!(
            rows_of(&main("emit part(small(w: 5mm));")),
            ["part.p.d = 1mm", "part.p.w = 5mm"]
        );
        let context =
            "context c: P = small();\nfn made() -> Solid { return box(c.d, c.w, 3mm); }\n";
        let set = main("let a = made(); let b = made(c: large()); emit a; emit b;");
        assert_eq!(
            rows_of(&format!("{context}{set}")),
            ["small.d = 1mm", "c.w = 2mm", "large.d = 8mm"]
        );
    }

    // Value: protects=whatever is no number of a named dimension is left out and takes nothing
    // else with it; fails_when=one odd parameter hides the rest, or discovery panics.
    #[test]
    fn what_is_no_number_is_left_out() {
        let odd = "struct Cfg { a: Length, b: Area, n: [Length], other: Length }\n\
            fn two() -> Length { return 2mm; }\n\
            context k: Cfg = Cfg { a: 1mm, b: 2mm * 2mm, n: [1mm], other: two() };\n\
            struct Hole { d: Length, at: [Length] }\n\
            fn hole(d: Length = 2mm, at: [Length] = [1mm, 2mm], e: Length = d) -> Hole { return Hole { d: d + e, at: at }; }\n\
            fn part(body: Solid, sizes: [Length], h: Hole = hole(d: 1.5mm), z: Length = 4mm) -> Solid {\n\
                return cut(body, box(sizes[0], h.d, z + k.a)); }\n\
            fn main() { process fdm; emit part(box(9mm, 9mm, 9mm), [1mm, 2mm]); }\n";
        assert_eq!(
            rows_of(odd),
            [
                "part.h.d = 1.5mm",
                "part.h.e = d",
                "part.z = 4mm",
                "k.a = 1mm",
                "k.b = 2mm * 2mm",
            ]
        );
        for nothing in [
            "fn main() { process fdm; emit box(1mm, 2mm, 3mm); }\n",
            "fn part() -> Solid { return box(1mm, 1mm, 1mm); }\nfn main() { process fdm; emit part(); }\n",
            "fn main() { process fdm; }\n",
            "fn part(w: Length = 1mm) -> Solid { return box(w, w, w); }\n",
        ] {
            assert!(rows_of(nothing).is_empty(), "{nothing}");
        }
    }

    // Value: protects=a source that does not compile has the rows it can have and never a
    // panic; fails_when=discovery trusts what only the checks establish.
    #[test]
    fn a_broken_source_is_read_as_far_as_it_goes() {
        let read = |source: &str| {
            let tree = TempTree::new();
            let loaded = crate::module::load(&tree.write("part.datum", source));
            let model = discover(&loaded);
            let _ = resolve(&loaded, &model, &BTreeMap::new());
            model.rows.len()
        };
        let part = "fn part(w: Length, h: Length = 2mm) -> Solid { return box(w, w, h); }\n";
        let with = |main: &str| read(&format!("{part}fn main() {{ process fdm; {main} }}\n"));
        assert_eq!(with("emit part(1mm);"), 2);
        assert_eq!(with("emit part(1kN);"), 1);
        assert_eq!(with("emit part(1mm, 2mm, 3mm);"), 0);
        assert_eq!(with("emit part(1mm, x: 2mm);"), 0);
        assert_eq!(with("emit part(..[1mm]);"), 0);
        assert_eq!(with("emit part();"), 1);
        assert_eq!(with("emit nobody(1mm);"), 0);
        assert_eq!(with("let x = x; emit x;"), 0);
        assert_eq!(
            read("import \"gone\";\nfn main() { emit gone::x(1mm); }\n"),
            0
        );
        assert_eq!(read("fn main( {"), 0);
        // Constructors that would be looked into 2^40 times if every way to one counted.
        let deep: String = (0..40)
            .map(|i| {
                format!(
                    "fn s{i}(x: C = s{0}(), y: C = s{0}()) -> C {{ return x; }}\n",
                    i + 1
                )
            })
            .collect();
        assert_eq!(
            read(&format!(
                "struct C {{ a: Length }}\n{deep}fn s40(a: Length = 1mm) -> C {{ return C {{ a: a }}; }}\n\
                 context k: C = s0();\nfn part() -> Solid {{ return box(k.a, k.a, k.a); }}\n\
                 fn main() {{ process fdm; emit part(); }}\n"
            )),
            1
        );
        // A constructor that needs itself.
        assert_eq!(
            read(
                "struct C { a: Length }\nfn cfg(a: Length = 1mm, c: C = cfg()) -> C { return C { a: a }; }\n\
                 context k: C = cfg();\nfn part() -> Solid { return box(k.a, k.a, k.a); }\n\
                 fn main() { process fdm; emit part(); }\n"
            ),
            1
        );
    }

    // Value: protects=a value the user typed stays with its number while others work on the
    // source; fails_when=a key depends on a line, an order or an unrelated import.
    #[test]
    fn a_key_survives_an_edit_elsewhere() {
        let (tree, before) = machine();
        let known = listed(&before);
        tree.write(
            "extra/extra.datum",
            "pub fn block(w: Length) -> Solid { return box(w, w, w); }\n",
        );
        let parts = PARTS.replace(
            "pub fn row(",
            "fn unused(n: Count = 5) -> Count { return n; }\npub fn row(",
        );
        tree.write("lib/parts.datum", &format!("// A comment.\n{parts}"));
        let main = MAIN
            .replace("import", "import \"../extra\";\nimport")
            .replace(
                "    emit made",
                "    emit extra::block(8mm);\n    emit made",
            );
        tree.write("main/main.datum", &main);
        let after = listed(&load(&tree.path("main")));
        assert_eq!(after.len(), known.len() + 1);
        assert!(known.iter().all(|row| after.contains(row)), "{after:#?}");
    }

    // Value: protects=the values the panel shows are the evaluator's, with every pin in place;
    // fails_when=a formula is worked out from the source's numbers instead of the pinned ones.
    #[test]
    fn formulas_follow_the_values_tried() {
        let (_tree, loaded) = machine();
        let model = discover(&loaded);
        let mm = |values: &BTreeMap<String, Quantity>, key: &str| values.get(key).map(|q| q.value);
        let plain = resolve(&loaded, &model, &BTreeMap::new());
        assert_eq!(plain.len(), model.rows.len(), "every row has a value");
        assert_eq!(mm(&plain, "lib::made.off"), Some(9.0));
        assert_eq!(mm(&plain, "lib::made.h"), Some(58.0));
        let pins = BTreeMap::from([
            ("c.wall".to_string(), Quantity::mm(4.0)),
            ("lib::made.len".to_string(), Quantity::mm(10.0)),
        ]);
        let tried = resolve(&loaded, &model, &pins);
        // wall 4 + half 2 = 6, off = 6 * 2, h = (10 + 12) * 2
        assert_eq!(mm(&tried, "c.half"), Some(2.0));
        assert_eq!(mm(&tried, "lib::made.deep"), Some(6.0));
        assert_eq!(mm(&tried, "lib::made.off"), Some(12.0));
        assert_eq!(mm(&tried, "lib::made.h"), Some(44.0));
        assert_eq!(mm(&tried, "c.wall"), Some(4.0));
        // A pinned formula is a value like any other, and what follows it follows.
        let pins = BTreeMap::from([("lib::made.off".to_string(), Quantity::mm(1.0))]);
        assert_eq!(
            mm(&resolve(&loaded, &model, &pins), "lib::made.h"),
            Some(42.0)
        );
    }

    // Value: protects=the panel keeps its values when the body of the part fails, which is
    // when the user needs them; fails_when=resolving runs further than it has to.
    #[test]
    fn values_are_known_before_the_body_runs() {
        let tree = TempTree::new();
        let entry = tree.write(
            "part.datum",
            "fn part(w: Length, h: Length = w * 2) -> Solid { return box(w, h, part_h(w)); }\n\
             fn part_h(w: Length) -> Length { return w * (1 / 0); }\n\
             fn never(w: Length = 1mm, h: Length = w * 2) -> Solid { return box(w, w, h); }\n\
             fn main() { process fdm; emit part(3mm); emit never(); }\n",
        );
        let loaded = load(&entry);
        let model = discover(&loaded);
        let values = resolve(&loaded, &model, &BTreeMap::new());
        let keys: Vec<&str> = values.keys().map(String::as_str).collect();
        // `never.h` cannot be told: nothing gets there.
        assert_eq!(keys, ["never.w", "part.h", "part.w"]);
        assert_eq!(values["part.h"], Quantity::mm(6.0));
    }

    // Value: protects=a runaway value ends as in the source, and one no source can hold is
    // refused; fails_when=a pin gets round the evaluator's limits.
    #[test]
    fn a_huge_count_ends_like_the_same_count_in_the_source() {
        let source = "fn part(n: Count = 0000000003) -> Solid {\n\
            let t = steps(n); return box(t, 1mm, 1mm); }\n\
            fn steps(n: Count) -> Length { for i in 0..n { let x = i; } return 1mm; }\n\
            fn main() { process fdm; emit part(); }\n";
        let tree = TempTree::new();
        let entry = tree.write("part.datum", source);
        let mut loaded = load(&entry);
        let model = discover(&loaded);
        let huge = model.parse("part.n", "1000000000").expect("a count");
        let values = BTreeMap::from([("part.n".to_string(), huge)]);
        apply(&mut loaded, &model, &values).expect("applied");
        let ours = compile(loaded, &entry).diagnostics;
        tree.write("part.datum", &source.replace("0000000003", "1000000000"));
        let there = compile(load(&entry), &entry).diagnostics;
        assert_eq!(ours[0].code.as_deref(), Some("E0300"));
        assert_eq!(ours, there);

        assert!(model
            .parse("part.n", "1e30")
            .unwrap_err()
            .contains("out of range"));
        assert!(model
            .parse("part.n", "3mm")
            .unwrap_err()
            .contains("`part.n` is a Count"));
        assert!(model
            .parse("part.m", "3")
            .unwrap_err()
            .contains("no parameter `part.m`"));
    }

    // Value: protects=a set of values goes in whole or not at all; fails_when=an unknown key
    // leaves the others applied.
    #[test]
    fn an_unknown_key_changes_nothing() {
        let (_tree, mut loaded) = machine();
        let model = discover(&loaded);
        let before = loaded.program.clone();
        let values = BTreeMap::from([
            ("c.wall".to_string(), Quantity::mm(4.0)),
            ("c.gone".to_string(), Quantity::mm(4.0)),
        ]);
        let why = apply(&mut loaded, &model, &values).unwrap_err();
        assert!(
            why.starts_with("the design has no parameter `c.gone`"),
            "{why}"
        );
        assert_eq!(loaded.program, before);
    }

    // Value: protects=values can go into a design that has some already, also one that is spelled
    // as a call (`Time` has no literal); fails_when=the second round takes the first for
    // something the context lowering put in.
    #[test]
    fn values_go_in_one_after_the_other() {
        let source = "context k: Length = 2mm;\n\
            fn part(t: Time = 1.0 * sqrt(9806.65mm / standard_gravity()), w: Length = k) -> Solid {\n\
                return box(w, w, t * 1mm / sqrt(9806.65mm / standard_gravity())); }\n\
            fn main() { process fdm; emit part(); }\n";
        let tree = TempTree::new();
        let entry = tree.write("part.datum", source);
        let tried = |rounds: &[&[(&str, &str)]]| {
            let mut loaded = load(&entry);
            for round in rounds {
                let model = discover(&loaded);
                let value = |(key, text): &(&str, &str)| {
                    (key.to_string(), model.parse(key, text).expect(key))
                };
                let values = round.iter().map(value).collect();
                apply(&mut loaded, &model, &values).expect("applied");
            }
            let r = compile(loaded, &entry);
            assert!(r.accepted(), "{:?}", r.diagnostics);
            format!("{:?}", r.design)
        };
        let (t, k) = (("part.t", "2500ms"), ("k", "3mm"));
        assert_eq!(tried(&[&[t], &[k]]), tried(&[&[t, k]]));
    }

    // Value: protects=a context the function no longer reads is not run any more either, as in
    // the edited source; fails_when=values go into the lowered program and leave its shape.
    #[test]
    fn a_read_that_is_replaced_is_gone() {
        let source = "struct Cfg { t: Length }\n\
            fn cfg(t: Length = 3mm) -> Cfg { require(t < 1mm); return Cfg { t: t }; }\n\
            context c: Cfg = cfg();\n\
            fn part(t: Length = c.t) -> Solid { return box(t, t, t); }\n\
            fn main() { process fdm; emit part(); }\n";
        let tree = TempTree::new();
        let entry = tree.write("part.datum", source);
        assert!(
            !compile(load(&entry), &entry).accepted(),
            "the default is forbidden"
        );
        let mut loaded = load(&entry);
        let model = discover(&loaded);
        let values = BTreeMap::from([("part.t".to_string(), Quantity::mm(5.0))]);
        apply(&mut loaded, &model, &values).expect("applied");
        assert!(loaded.contexts[0].readers.is_empty());
        let ours = compile(loaded, &entry);
        assert!(
            ours.accepted() && ours.diagnostics.is_empty(),
            "{:?}",
            ours.diagnostics
        );
    }
}
