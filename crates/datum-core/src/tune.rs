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
//!  - a defaulted parameter of a function whose result `fn main` emits,
//!  - a literal argument in that call.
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
//! leave alone or set too (`lib::maschine.c.tb`).

use std::collections::{BTreeMap, BTreeSet};

use crate::ast::walk::{exclusive, shared};
use crate::ast::{Arg, Block, ContextDecl, Expr, FnDecl, FnParam, Item, Program, Stmt};
use crate::configure::{
    emit_source, field_doc, find_struct, is_constant, last_let, number_row, tunable_dim, ArgRow,
};
use crate::context::{module_display, module_of};
use crate::eval::{numbers_at_calls, unmangle_name, CallNumbers};
use crate::module::LoadedModule;
use crate::span::Span;
use crate::units::Quantity;

/// One number of a design that can be tried out.
#[derive(Clone, Debug, PartialEq)]
pub struct TuneRow {
    /// Names the row in the whole design, and the same number again after an edit elsewhere in
    /// the source: `c.tb`, `lib::maschine_t.hub`. What `--set KEY=VALUE` takes.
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
    format!("the design has no parameter `{key}`")
}

/// The rows of a loaded design. Empty when it has none; never an error, because a design without
/// parameters is as good as any other.
pub fn discover(loaded: &LoadedModule) -> TuneModel {
    let rows = find(loaded).into_iter().map(|found| found.row).collect();
    TuneModel { rows }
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
    let formulas: Vec<Found> = find(loaded)
        .into_iter()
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
}

/// Where the parts of a struct belong: what the call itself passes, and what it leaves to
/// the function's own defaults.
#[derive(Clone, Copy)]
struct Owners<'p> {
    passed: Owner<'p>,
    left: Owner<'p>,
}

struct Finder<'p> {
    loaded: &'p LoadedModule,
    functions: BTreeMap<&'p str, &'p FnDecl>,
    drafts: Vec<Draft<'p>>,
    /// The expressions that have their row.
    taken: BTreeSet<Span>,
}

fn find(loaded: &LoadedModule) -> Vec<Found> {
    let functions: BTreeMap<&str, &FnDecl> = (loaded.program.iter())
        .filter_map(|item| match item {
            Item::Fn(f) => Some((f.name.node.as_str(), f)),
            _ => None,
        })
        .collect();
    let Some(main) = functions.get("main").copied() else {
        return Vec::new();
    };
    let mut finder = Finder {
        loaded,
        functions,
        drafts: Vec::new(),
        taken: BTreeSet::new(),
    };
    let mut emitted = Vec::new();
    finder.emitted_calls(&main.body, &mut emitted);
    for call in &emitted {
        let owners = Owners {
            passed: Owner::Call(call.span),
            left: Owner::Function(&call.function.name.node),
        };
        finder.call(*call, owners, "", None, &mut Vec::new());
    }
    let entered = finder.contexts(main);
    finder.named(&emitted, &entered)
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

    /// The calls whose result `fn main` emits, each once.
    fn emitted_calls(&self, block: &'p Block, out: &mut Vec<Call<'p>>) {
        let stmts = &block.stmts;
        for (i, stmt) in stmts.iter().enumerate() {
            each_block(stmt, &mut |inner| self.emitted_calls(inner, out));
            let Some((call, at, _)) = emit_source(stmts, i) else {
                continue;
            };
            let call = self.called(call, Scope { stmts, at });
            out.extend(call.filter(|c| out.iter().all(|known| known.span != c.span)));
        }
    }

    /// The numbers one call binds: what it passes, and the defaults it leaves alone.
    fn call(
        &mut self,
        call: Call<'p>,
        owners: Owners<'p>,
        prefix: &str,
        group: Option<&str>,
        running: &mut Vec<&'p str>,
    ) {
        let f = call.function;
        let Some(passed) = passed(f, call.args) else {
            return;
        };
        // A constructor whose default calls itself is an error of the design, not ours.
        if running.contains(&f.name.node.as_str()) {
            return;
        }
        running.push(&f.name.node);
        let mut resolved = BTreeMap::new();
        for (p, given) in f.params.iter().zip(passed) {
            let Some(value) = given.or(p.default.as_ref()).filter(|_| !p.context) else {
                continue;
            };
            let owner = given.map_or(owners.left, |_| owners.passed);
            let name = format!("{prefix}{}", p.name.node);
            let Some(dim) = tunable_dim(&p.ty) else {
                let scope = given.map_or(NOWHERE, |_| call.scope);
                let doc = p.doc.as_deref().or(group);
                let owners = Owners {
                    passed: owner,
                    ..owners
                };
                self.fields(p, (value, scope), owners, &format!("{name}."), doc, running);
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
            arg.group = group.map(str::to_string);
            self.draft(owner, Some(name), arg, value, call, &p.name.node);
        }
        running.pop();
    }

    /// The numbers of a struct made by a constructor call: what [`crate::configure`] flattens
    /// too, but a part of it that is no number is only left out.
    fn fields(
        &mut self,
        p: &'p FnParam,
        (value, scope): (&'p Expr, Scope<'p>),
        owners: Owners<'p>,
        prefix: &str,
        group: Option<&str>,
        running: &mut Vec<&'p str>,
    ) {
        if find_struct(&self.loaded.program, &p.ty).is_none() {
            return;
        }
        let (value, scope) = scope.source(value);
        if let Some(call) = self.called(value, scope) {
            self.call(call, owners, prefix, group, running);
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
        param: &'p str,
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
            let mut sources: Vec<Entered<'p>> = Vec::new();
            for e in entered.iter().filter(here) {
                let known = |s: &Entered<'p>| s.value.0.span() == e.value.0.span();
                if !sources.iter().any(known) {
                    sources.push(*e);
                }
            }
            let declared = Owner::Context(&context.module, &context.name.node);
            for e in &sources {
                let passed = match sources.len() {
                    2.. if e.set => Owner::SetBy(e.by.span, &context.name.node),
                    _ => declared,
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
            self.draft(passed, None, arg, value, e.by, name);
            return;
        }
        let owners = Owners {
            passed,
            left: declared,
        };
        let doc = e.context.doc.as_deref();
        self.fields(p, e.value, owners, "", doc, &mut Vec::new());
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
        let mut next = 0;
        while let Some(caller) = reached.get(next).copied() {
            next += 1;
            for call in self.calls_of(caller) {
                let mut reach = |f: &'p FnDecl| {
                    if !reached.iter().any(|known| std::ptr::eq(*known, f)) {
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
        for p in f.params.iter().filter(|p| !p.context) {
            if let Some(default) = &p.default {
                self.calls_in(NOWHERE, &mut |found| shared::expr(default, found), &mut out);
            }
        }
        self.calls_in_block(&f.body, &mut out);
        out
    }

    fn calls_in_block(&self, block: &'p Block, out: &mut Vec<Call<'p>>) {
        let stmts = &block.stmts;
        for (at, stmt) in stmts.iter().enumerate() {
            let scope = Scope { stmts, at };
            match stmt {
                Stmt::If { cond, .. } => {
                    self.calls_in(scope, &mut |found| shared::expr(cond, found), out)
                }
                Stmt::For { iter, .. } => {
                    self.calls_in(scope, &mut |found| shared::for_iter(iter, found), out)
                }
                _ => self.calls_in(scope, &mut |found| shared::stmt(stmt, found), out),
            }
            each_block(stmt, &mut |inner| self.calls_in_block(inner, out));
        }
    }

    fn calls_in(
        &self,
        scope: Scope<'p>,
        walk: &mut dyn FnMut(&mut dyn FnMut(&'p Expr) -> bool),
        out: &mut Vec<Call<'p>>,
    ) {
        walk(&mut |e| {
            out.extend(self.called(e, scope));
            true
        });
    }

    /// The headings, and the drafts as rows below them.
    fn named(self, emitted: &[Call<'p>], entered: &[Entered<'p>]) -> Vec<Found> {
        let setting = |e: &&Entered<'p>| {
            let owner = Owner::SetBy(e.by.span, &e.context.name.node);
            self.drafts.iter().any(|d| d.owner == owner)
        };
        let mut calls: Vec<Call<'p>> = emitted.to_vec();
        for call in entered.iter().filter(setting).map(|e| e.by) {
            if calls.iter().all(|known| known.span != call.span) {
                calls.push(call);
            }
        }
        let calls = call_names(&calls, |symbol| self.spelled(symbol));
        let of_call = |span: &Span| calls.get(span).cloned().unwrap_or_default();
        let plain = |owner: &Owner<'p>| match owner {
            Owner::Function(symbol) => self.spelled(symbol),
            Owner::Call(span) => of_call(span),
            Owner::Context(_, name) => name.to_string(),
            Owner::SetBy(span, name) => format!("{}.{name}", of_call(span)),
        };
        let owners: BTreeSet<Owner<'p>> = self.drafts.iter().map(|d| d.owner).collect();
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
        let headings: BTreeMap<Owner<'p>, String> =
            owners.iter().map(|o| (*o, heading(*o))).collect();
        let mut order: Vec<&str> = Vec::new();
        for d in &self.drafts {
            let heading = headings[&d.owner].as_str();
            if !order.contains(&heading) {
                order.push(heading);
            }
        }
        let mut found = Vec::new();
        for heading in order {
            for d in self.drafts.iter().filter(|d| headings[&d.owner] == heading) {
                let key = match &d.below {
                    Some(name) => format!("{heading}.{name}"),
                    None => heading.to_string(),
                };
                found.push(Found {
                    row: TuneRow {
                        key,
                        group: heading.to_string(),
                        arg: d.arg.clone(),
                        at: d.at,
                    },
                    bound_by: d.call.key(),
                    param: d.param.to_string(),
                });
            }
        }
        found
    }

    /// A function as the entry file calls it, `lib::maschine`.
    fn spelled(&self, symbol: &str) -> String {
        match module_of(symbol) {
            "" => symbol.to_string(),
            module => format!("{}::{}", self.module_name(module), unmangle_name(symbol)),
        }
    }

    /// The name of an imported module: its folder or file, with as many of the folders above
    /// as it takes to tell it from the others (`a/util`, `b/util`).
    fn module_name(&self, prefix: &str) -> String {
        let name = module_display(prefix);
        let modules: BTreeMap<&str, Vec<String>> = (self.loaded.program.iter())
            .filter_map(|item| match item {
                Item::Fn(f) => Some((module_of(&f.name.node), f.span)),
                Item::Context(d) => Some((d.module.as_str(), d.span)),
                _ => None,
            })
            .filter(|(module, _)| !module.is_empty() && module_display(module) == name)
            .map(|(module, at)| (module, self.folders(&name, at)))
            .collect();
        let own = modules.get(prefix).cloned().unwrap_or_default();
        let tail = |of: &[String], n: usize| of[of.len().saturating_sub(n)..].join("/");
        (1..=own.len())
            .map(|n| (tail(&own, n), n))
            .find(|(text, n)| {
                let same = |of: &&Vec<String>| tail(of, *n) == *text;
                modules.values().filter(same).count() == 1
            })
            .map_or_else(|| prefix.to_string(), |(text, _)| text)
    }

    /// The path of the module `name` that holds `at`, down to the module itself.
    fn folders(&self, name: &str, at: Span) -> Vec<String> {
        let holds = |f: &&crate::diag::SourceFile| (f.start..=f.start + f.len).contains(&at.start);
        let Some(file) = self.loaded.files.iter().find(holds) else {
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
}

/// An expression no `let` can be seen from: a default, evaluated for itself.
const NOWHERE: Scope<'static> = Scope { stmts: &[], at: 0 };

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

/// What each call is called: the function, and with several calls of it which one.
fn call_names(calls: &[Call], spelled: impl Fn(&str) -> String) -> BTreeMap<Span, String> {
    let mut names = BTreeMap::new();
    for call in calls {
        let symbol = &call.function.name.node;
        let same: Vec<&Call> = (calls.iter())
            .filter(|c| c.function.name.node == *symbol)
            .collect();
        let bound = call.scope.bound_to();
        let own = same.iter().filter(|c| c.scope.bound_to() == bound).count() == 1;
        let number = same.iter().take_while(|c| c.span != call.span).count() + 1;
        let name = match bound {
            _ if same.len() == 1 => spelled(symbol),
            Some(bound) if own => format!("{}@{bound}", spelled(symbol)),
            _ => format!("{}@{number}", spelled(symbol)),
        };
        names.insert(call.span, name);
    }
    names
}

/// The whole expression at `at`: the parser gives `(a + b) * 2` the span from `a` on, so the
/// parentheses it lacks are taken in from beside it.
fn whole(source: &str, at: Span) -> Span {
    let (mut open, mut unopened) = (0usize, 0usize);
    for c in source.get(at.start..at.end).unwrap_or_default().bytes() {
        match c {
            b'(' => open += 1,
            b')' if open > 0 => open -= 1,
            b')' => unopened += 1,
            _ => {}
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

    // Value: protects=a value put into the loaded program IS the edited source, for every row:
    // the same IR with the same spans, the same cache keys, the same diagnostics;
    // fails_when=a copy of the expression is missed, a value arrives rounded, or a span moves.
    #[test]
    fn a_tried_value_is_the_edited_source() {
        // As long as what they replace, so that every other span stays where it is.
        let tried = [
            ("lib::made.len", "21.5mm", "21.5mm"),
            ("lib::made.off", "5.123456789mm", "5.123456789mm"),
            ("lib::made.h", "70.12345mm", "70.12345mm"),
            ("lib::made.deep", "6.25mm", "6.25mm"),
            ("lib::made.bore", "3.1mm", "3.1mm"),
            ("lib::row.n", "7", "7"),
            ("c.wall", "4.7mm", "4.7mm"),
            ("c.tilt", "12.3deg", "12.3deg"),
            ("c.holes", "9", "9"),
            ("c.half", "1.23456mm", "1.23456mm"),
            ("s.pitch", "1.75mm", "1.75mm"),
            // One the design itself forbids.
            ("c.wall", "0.5mm", "0.5mm"),
        ];
        let mut covered = BTreeSet::new();
        for (key, typed, written) in tried {
            let (tree, mut loaded) = machine();
            let entry = tree.path("main");
            let model = discover(&loaded);
            let row = model.row(key).expect(key);
            covered.insert(key);
            let at = row.at;
            let file = (loaded.files.iter())
                .find(|f| (f.start..f.start + f.len).contains(&at.start))
                .expect("its file");
            let mut text = std::fs::read_to_string(&file.path).expect("the source");
            let place = at.start - file.start..at.end - file.start;
            assert!(written.len() <= place.len(), "{key}");
            text.replace_range(place.clone(), &format!("{written:<n$}", n = place.len()));
            let path = file.path.clone();

            let values = BTreeMap::from([(key.to_string(), model.parse(key, typed).expect(key))]);
            let resolved = resolve(&loaded, &model, &values);
            apply(&mut loaded, &model, &values).expect(key);
            let ours = compile(loaded, &entry);
            std::fs::write(path, text).expect("the edited copy");
            let edited = load(&entry);
            let there = resolve(&edited, &discover(&edited), &BTreeMap::new());
            assert_eq!(resolved, there, "{key}");
            let edited = compile(edited, &entry);

            assert_eq!(
                ours.accepted(),
                typed != "0.5mm",
                "{key}: {:?}",
                ours.diagnostics
            );
            // The literal's own span ends where the shorter one does.
            let same = |r: &CompileResult| {
                let whole = format!("{:?}", (&r.design, &r.diagnostics, &r.emits, &r.contexts));
                whole
                    .replace(
                        &format!("{}..{}", at.start, at.start + written.len()),
                        "HERE",
                    )
                    .replace(&format!("{at:?}"), "HERE")
            };
            assert!(same(&ours) == same(&edited), "{key}");
            let digests =
                |r: &CompileResult| r.design.as_ref().map(crate::geom::memo::shape_digests);
            assert!(digests(&ours) == digests(&edited), "{key}");
        }
        let (_tree, loaded) = machine();
        let all: Vec<String> = discover(&loaded).rows.into_iter().map(|r| r.key).collect();
        assert!(
            all.iter().all(|key| covered.contains(key.as_str())),
            "{all:?}"
        );
    }
}
