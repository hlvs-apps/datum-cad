//! Module CONTEXT parameters: `context name: Type = default;`.
//!
//! A module declares a context once; every function of that module may read `name`
//! without declaring it. The context is
//!
//! - **passed down automatically** to every call into a function of a module that
//!   declares the same context (same name, same type) — the entry module's and
//!   imported modules' alike;
//! - **not settable inside** such a module (`f(c: …)` there is `E0123`): a one-off
//!   variant is an ordinary argument;
//! - **set only where the module is ENTERED from outside** — from `fn main`, from a
//!   module that does not declare it, or from the `<part>_configured` wrapper `datum
//!   configure` generates ([`lower_with_entries`]) — by NAMED argument at that call
//!   (`lib::maschine(0mm, c: lib::cfg(tb: 4mm))`); omitted there, it is the declared
//!   default.
//!
//! ## Lowering (same IR)
//!
//! The context is sugar over ordinary parameters, so the evaluator, the IR and every
//! tool downstream are unchanged (`AGENTS.md`, the same-IR invariant):
//!
//! 1. The default becomes a private function `context#name() -> Type` of the
//!    declaring module (the synthesized name holds a `#`, so no source can name it):
//!    the default is evaluated in the module's scope with NO locals — it can never
//!    capture a parameter of the function it is the default of.
//! 2. Every function that READS the context — directly (`c.tb`, `c`) or through a
//!    call into a function that reads it and whose module declares the same context
//!    — gets a leading parameter `name: Type = context#name()` marked
//!    [`FnParam::context`]. Leading, so every written parameter's default may read it
//!    too; marked, so a positional argument never binds it (typeck / eval skip it).
//! 3. Every call from such a function into a reader of the same context gets the
//!    named argument `name: name` appended — the passing down.
//!
//! **Only the functions that read it get it** (inferred over the static call graph:
//! datum has no function values, so the call graph is exact). That keeps every other
//! function's signature as written (configure / export of a function that does not
//! need the context is unchanged), lets a diagnostic say which entry call reads which
//! context, and tells the parametric export which deliverables depend on it.
//!
//! ## Errors (`docs/ERRORS.md` §3)
//!
//! `E0122` the name is reused in a declaring module (a parameter, `let`, loop /
//! comprehension variable, a top-level item, a second `context`); `E0123` the context
//! set inside a declaring module; `E0124` set at a call whose function does not read
//! it; `E0125` the caller's module declares it with another type; `E0126` its default
//! reads a context of its own module (a cycle); `E0127` `fn main` reads it. A default
//! of the wrong type is typeck's `E0128`.

use std::collections::{BTreeMap, BTreeSet};

use crate::ast::{
    Arg, Block, ContextDecl, Expr, FnDecl, FnParam, ForIter, Item, Program, Stmt, TypeExpr,
};
use crate::diag::{Diagnostic, Label};
use crate::span::{Span, Spanned};

/// The separator the module loader mangles imported names with (`prefix·name`).
const SEP: char = '\u{00B7}';

/// The synthesized default function of context `name` declared in module `module`.
pub fn default_fn_symbol(module: &str, name: &str) -> String {
    if module.is_empty() {
        format!("context#{name}")
    } else {
        format!("{module}{SEP}context#{name}")
    }
}

/// Whether `symbol` is a synthesized context default function; returns the
/// context's name.
pub fn default_fn_context(symbol: &str) -> Option<&str> {
    let last = symbol.rsplit(SEP).next().unwrap_or(symbol);
    last.strip_prefix("context#")
}

/// The module prefix of a flat-program function symbol (`""` = the entry module).
pub(crate) fn module_of(symbol: &str) -> &str {
    match symbol.split_once(SEP) {
        Some((m, _)) => m,
        None => "",
    }
}

/// A flat symbol as the source spells it: `lib#0·maschine` → `lib::maschine`.
pub fn display_symbol(symbol: &str) -> String {
    match symbol.split_once(SEP) {
        Some((m, n)) => format!("{}::{}", module_display(m), n),
        None => symbol.to_string(),
    }
}

/// A module prefix as the source spells its alias: `lib#0` → `lib`, `""` → the entry.
pub fn module_display(prefix: &str) -> String {
    if prefix.is_empty() {
        "the entry module".to_string()
    } else {
        prefix.split('#').next().unwrap_or(prefix).to_string()
    }
}

/// A printed expression as the declaring module's source spells it: its own names
/// bare, an imported module's `alias::name` (`lib#0·cfg()` → `cfg()` in `lib`).
fn demangle_text(s: &str, home: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        if ch == SEP {
            let mut prefix = String::new();
            while let Some(c) = out
                .chars()
                .last()
                .filter(|c| c.is_ascii_alphanumeric() || *c == '_' || *c == '#')
            {
                out.pop();
                prefix.insert(0, c);
            }
            if prefix != home {
                out.push_str(&module_display(&prefix));
                out.push_str("::");
            }
        } else {
            out.push(ch);
        }
    }
    out
}

/// What the lowering found out about one declared context (for the tools: the
/// `datum check` notes, configure, the parametric export).
#[derive(Clone, Debug, PartialEq)]
pub struct ContextInfo {
    /// The declaring module's prefix (`""` = the entry module).
    pub module: String,
    pub name: String,
    pub decl_span: Span,
    /// The synthesized default function ([`default_fn_symbol`]).
    pub default_fn: String,
    /// The default as written (module prefixes stripped), e.g. `cfg()`.
    pub default_text: String,
    /// Every function that reads it (directly or through calls), flat symbols in
    /// program order.
    pub readers: Vec<String>,
    /// Per reader, the fields of the context it reads (directly or through calls);
    /// `None` = it reads the whole value (`c` passed on, compared, …).
    pub fields: BTreeMap<String, Option<BTreeSet<String>>>,
}

/// The result of [`lower`].
#[derive(Debug, Default)]
pub struct ContextReport {
    pub diagnostics: Vec<Diagnostic>,
    pub contexts: Vec<ContextInfo>,
}

/// One module's declared contexts, by name.
type ModuleContexts<'a> = BTreeMap<String, &'a ContextDecl>;

/// A call to a user function found in a function body / parameter default.
struct CallSite {
    callee: String,
    span: Span,
    /// The named arguments written at the call (name, span).
    named: Vec<(String, Span)>,
}

/// What one function does with the contexts, read off its body.
#[derive(Default)]
struct FnFacts {
    /// Direct reads: context name → the fields read (`None` = the whole value),
    /// and the first span.
    reads: BTreeMap<String, (Option<BTreeSet<String>>, Span)>,
    calls: Vec<CallSite>,
}

/// Lower every `context` of the flat `program` (see the module docs). Run once on
/// the flattened program, before typeck. A program without a `context` item is left
/// untouched.
pub fn lower(program: &mut Program) -> ContextReport {
    lower_with_entries(program, &BTreeSet::new())
}

/// [`lower`], with the functions `entries` (flat symbols) entering their module from
/// OUTSIDE like `fn main`: the `<part>_configured` wrappers `datum configure` generates
/// ([`crate::configure::render_wrapper`]; the module loader names them,
/// [`crate::configure::generated_wrapper_fn`]). Such a function sets a context at its call
/// (`part(c: cfg(tb: 4mm))`) even in a module that declares it — no `E0123` — and, like
/// `main`, is never handed a context itself (it cannot read one: `E0127`). Every other
/// function of the module keeps every rule.
pub fn lower_with_entries(program: &mut Program, entries: &BTreeSet<String>) -> ContextReport {
    let mut report = ContextReport::default();
    // `fn main` and the generated wrappers: where a module is entered from outside.
    let is_entry = |f: &FnDecl| f.is_main() || entries.contains(&f.name.node);
    if !program.iter().any(|i| matches!(i, Item::Context(_))) {
        return report;
    }

    // ---- the declarations, per module ------------------------------------------
    let mut by_module: BTreeMap<String, ModuleContexts> = BTreeMap::new();
    let mut order: Vec<(String, String)> = Vec::new();
    let mut top_level: BTreeMap<(String, String), Span> = BTreeMap::new();
    for item in program.iter() {
        let (sym, span) = match item {
            Item::Fn(f) => (f.name.node.as_str(), f.name.span),
            Item::Struct(s) => (s.name.node.as_str(), s.name.span),
            Item::ImportGeometry(d) => (d.name.node.as_str(), d.name.span),
            Item::ImportAssembly(d) => (d.name.node.as_str(), d.name.span),
            Item::ImportFont(d) => (d.name.node.as_str(), d.name.span),
            _ => continue,
        };
        let (m, n) = match sym.split_once(SEP) {
            Some((m, n)) => (m.to_string(), n.to_string()),
            None => (String::new(), sym.to_string()),
        };
        top_level.entry((m, n)).or_insert(span);
    }
    for item in program.iter() {
        let Item::Context(d) = item else { continue };
        let ctxs = by_module.entry(d.module.clone()).or_default();
        if let Some(prev) = ctxs.get(&d.name.node) {
            report.diagnostics.push(
                Diagnostic::error(
                    format!(
                        "context `{}` is declared more than once in this module",
                        d.name.node
                    ),
                    d.name.span,
                )
                .with_code("E0122")
                .with_label(Label::new(prev.name.span, "first declared here")),
            );
            continue;
        }
        if let Some(&span) = top_level.get(&(d.module.clone(), d.name.node.clone())) {
            report.diagnostics.push(
                Diagnostic::error(
                    format!(
                        "context `{}` has the name of a top-level item of this module; \
                         rename one of them",
                        d.name.node
                    ),
                    d.name.span,
                )
                .with_code("E0122")
                .with_label(Label::new(span, "the item")),
            );
            continue;
        }
        ctxs.insert(d.name.node.clone(), d);
        order.push((d.module.clone(), d.name.node.clone()));
    }

    // ---- the functions: facts, shadowing, `fn main` --------------------------------
    // The synthesized default functions take part in the analysis like any function
    // of their module (so a default that reads a context is found: E0126).
    let mut synth: Vec<FnDecl> = Vec::new();
    for (m, n) in &order {
        let d = by_module[m][n];
        synth.push(FnDecl {
            vis: crate::ast::Visibility::Private,
            name: Spanned::new(default_fn_symbol(m, n), d.name.span),
            params: Vec::new(),
            ret: Some(d.ty.clone()),
            body: Block {
                stmts: vec![Stmt::Return {
                    value: d.default.clone(),
                    span: d.default.span(),
                }],
                span: d.span,
            },
            span: d.span,
        });
    }
    let fns: Vec<&FnDecl> = program
        .iter()
        .filter_map(|i| match i {
            Item::Fn(f) => Some(f),
            _ => None,
        })
        .chain(synth.iter())
        .collect();
    let index: BTreeMap<&str, usize> = fns
        .iter()
        .enumerate()
        .map(|(i, f)| (f.name.node.as_str(), i))
        .collect();
    let empty = ModuleContexts::new();
    let ctx_of = |sym: &str| -> &ModuleContexts { by_module.get(module_of(sym)).unwrap_or(&empty) };

    let mut facts: Vec<FnFacts> = Vec::with_capacity(fns.len());
    for f in &fns {
        let mine = ctx_of(&f.name.node);
        let mut fx = FnFacts::default();
        let mut binds: Vec<Spanned<String>> = Vec::new();
        for p in &f.params {
            binds.push(p.name.clone());
            if let Some(d) = &p.default {
                scan_expr(d, mine, &index, &mut fx, &mut binds);
            }
        }
        scan_block(&f.body, mine, &index, &mut fx, &mut binds);
        for b in &binds {
            if mine.contains_key(&b.node) {
                report.diagnostics.push(
                    Diagnostic::error(
                        format!(
                            "`{}` is this module's context; a parameter or local binding \
                             cannot reuse its name — rename it",
                            b.node
                        ),
                        b.span,
                    )
                    .with_code("E0122")
                    .with_label(Label::new(mine[&b.node].name.span, "the context")),
                );
            }
        }
        if is_entry(f) {
            let name = crate::eval::unmangle_name(&f.name.node);
            for (k, (_, span)) in &fx.reads {
                report.diagnostics.push(
                    Diagnostic::error(
                        format!(
                            "`fn {name}` cannot read the context `{k}`: `{name}` is outside \
                             every module's context — set it at a call (`f(…, {k}: …)`) or \
                             read it in a function of the module"
                        ),
                        *span,
                    )
                    .with_code("E0127"),
                );
            }
            fx.reads.clear();
        }
        facts.push(fx);
    }

    // ---- who reads which context: a fixpoint over the call graph -------------------
    // uses[f]: context name → the fields read (None = the whole value).
    let mut uses: Vec<BTreeMap<String, Option<BTreeSet<String>>>> = facts
        .iter()
        .map(|fx| {
            fx.reads
                .iter()
                .map(|(k, (fl, _))| (k.clone(), fl.clone()))
                .collect()
        })
        .collect();
    let mut mismatch: BTreeSet<(usize, usize, String)> = BTreeSet::new();
    loop {
        let mut changed = false;
        for (fi, f) in fns.iter().enumerate() {
            if is_entry(f) {
                continue;
            }
            let mine = ctx_of(&f.name.node);
            if mine.is_empty() {
                continue;
            }
            for (ci, call) in facts[fi].calls.iter().enumerate() {
                let Some(&gi) = index.get(call.callee.as_str()) else {
                    continue;
                };
                let theirs = ctx_of(&fns[gi].name.node);
                let callee_uses: Vec<(String, Option<BTreeSet<String>>)> = uses[gi]
                    .iter()
                    .map(|(k, v)| (k.clone(), v.clone()))
                    .collect();
                for (k, fields) in callee_uses {
                    let Some(my_decl) = mine.get(&k) else {
                        continue;
                    };
                    if !same_type(&my_decl.ty, &theirs[&k].ty) {
                        mismatch.insert((fi, ci, k));
                        continue;
                    }
                    changed |= merge_fields(&mut uses[fi], &k, &fields);
                }
            }
        }
        if !changed {
            break;
        }
    }
    for (fi, ci, k) in &mismatch {
        let call = &facts[*fi].calls[*ci];
        let caller = module_of(&fns[*fi].name.node);
        let callee = module_of(&call.callee);
        let a = by_module[caller][k];
        let b = by_module[callee][k];
        report.diagnostics.push(
            Diagnostic::error(
                format!(
                    "`{}` reads the context `{k}` of {} as `{}`, but this module declares \
                     `{k}` as `{}`: a context is passed down only between modules that \
                     declare it with the same type — rename one of them",
                    display_symbol(&call.callee),
                    module_display(callee),
                    type_text(&b.ty),
                    type_text(&a.ty),
                ),
                call.span,
            )
            .with_code("E0125")
            .with_label(Label::new(b.name.span, "declared there"))
            .with_label(Label::new(a.name.span, "declared here")),
        );
    }
    // A default that reads a context of its own module would need itself (E0126).
    let first_synth = fns.len() - synth.len();
    for si in first_synth..fns.len() {
        let name = default_fn_context(&fns[si].name.node).unwrap_or_default();
        if let Some(k) = uses[si].keys().next() {
            report.diagnostics.push(
                Diagnostic::error(
                    format!(
                        "the default of context `{name}` reads the context `{k}` of the same \
                         module (directly or through a call): a context default is evaluated \
                         before any context exists — compute it without `{k}`"
                    ),
                    fns[si].body.stmts[0].span(),
                )
                .with_code("E0126"),
            );
        }
        uses[si].clear();
    }

    // ---- setting a context at a call: E0123 / E0124 ---------------------------------
    for (fi, f) in fns.iter().enumerate() {
        let mine = ctx_of(&f.name.node);
        let inside = !is_entry(f);
        for call in &facts[fi].calls {
            let Some(&gi) = index.get(call.callee.as_str()) else {
                continue;
            };
            let g = fns[gi];
            let theirs = ctx_of(&g.name.node);
            for (n, nspan) in &call.named {
                if g.params.iter().any(|p| &p.name.node == n) {
                    continue; // an ordinary parameter of that name
                }
                let Some(decl) = theirs.get(n) else { continue };
                if inside && mine.contains_key(n) {
                    report.diagnostics.push(
                        Diagnostic::error(
                            format!(
                                "the context `{n}` cannot be set inside a module that declares \
                                 it: it is passed down to `{}` as it is — for a one-off variant \
                                 give that function an ordinary parameter",
                                display_symbol(&g.name.node)
                            ),
                            *nspan,
                        )
                        .with_code("E0123"),
                    );
                } else if !uses[gi].contains_key(n) {
                    report.diagnostics.push(
                        Diagnostic::error(
                            format!(
                                "`{}` does not read the context `{n}` of {} (neither it nor a \
                                 function it calls reads `{n}`), so it cannot be set here",
                                display_symbol(&g.name.node),
                                module_display(&decl.module)
                            ),
                            *nspan,
                        )
                        .with_code("E0124"),
                    );
                }
            }
        }
    }

    // ---- the tools' view ---------------------------------------------------------
    for (m, n) in &order {
        let d = by_module[m][n];
        let mut readers = Vec::new();
        let mut fields = BTreeMap::new();
        for (fi, f) in fns.iter().enumerate().take(first_synth) {
            if let Some(fl) = uses[fi].get(n) {
                if module_of(&f.name.node) == m.as_str() {
                    readers.push(f.name.node.clone());
                    fields.insert(f.name.node.clone(), fl.clone());
                }
            }
        }
        report.contexts.push(ContextInfo {
            module: m.clone(),
            name: n.clone(),
            decl_span: d.span,
            default_fn: default_fn_symbol(m, n),
            default_text: demangle_text(&crate::pretty::format_expr(&d.default), m),
            readers,
            fields,
        });
    }

    // Entry calls: where a module's context is entered from outside — the hidden
    // dependency made visible (N0002).
    for (fi, f) in fns.iter().enumerate().take(first_synth) {
        let mine = ctx_of(&f.name.node);
        for call in &facts[fi].calls {
            let Some(&gi) = index.get(call.callee.as_str()) else {
                continue;
            };
            for (k, fl) in &uses[gi] {
                let passed = !is_entry(f) && mine.contains_key(k);
                if passed {
                    continue;
                }
                let decl = ctx_of(&fns[gi].name.node)[k];
                let how = match call.named.iter().find(|(n, _)| n == k) {
                    Some(_) => format!("set here by `{k}: …`"),
                    None => format!(
                        "not set here, so it is the default `{}`",
                        demangle_text(&crate::pretty::format_expr(&decl.default), &decl.module)
                    ),
                };
                let what = match fl {
                    Some(set) if !set.is_empty() && set.len() <= 8 => format!(
                        " (fields {})",
                        set.iter()
                            .map(|s| format!("`{s}`"))
                            .collect::<Vec<_>>()
                            .join(", ")
                    ),
                    Some(set) if !set.is_empty() => format!(" ({} of its fields)", set.len()),
                    _ => String::new(),
                };
                report.diagnostics.push(
                    Diagnostic::note(
                        format!(
                            "`{}` reads the context `{k}: {}` of {}{what}: {how}",
                            display_symbol(&fns[gi].name.node),
                            type_text(&decl.ty),
                            module_display(&decl.module),
                        ),
                        call.span,
                    )
                    .with_code("N0002")
                    .with_label(Label::new(decl.name.span, "the context")),
                );
            }
        }
    }

    if report
        .diagnostics
        .iter()
        .any(|d| d.severity == crate::diag::Severity::Error)
    {
        return report;
    }

    // ---- rewrite: leading context parameters, passing down at calls ----------------
    let uses_by_name: BTreeMap<String, Vec<String>> = fns
        .iter()
        .enumerate()
        .take(first_synth)
        .filter(|(fi, _)| !uses[*fi].is_empty())
        .map(|(fi, f)| {
            // In the module's declaration order (deterministic, and the order of the
            // leading parameters).
            let m = module_of(&f.name.node);
            let ks = order
                .iter()
                .filter(|(om, k)| om == m && uses[fi].contains_key(k))
                .map(|(_, k)| k.clone())
                .collect();
            (f.name.node.clone(), ks)
        })
        .collect();
    let decls: BTreeMap<(String, String), ContextDecl> = order
        .iter()
        .map(|(m, n)| ((m.clone(), n.clone()), by_module[m][n].clone()))
        .collect();
    let mut out: Program = Vec::with_capacity(program.len() + synth.len());
    let mut synth_iter = synth.into_iter();
    for item in std::mem::take(program) {
        match item {
            Item::Fn(mut f) => {
                let m = module_of(&f.name.node).to_string();
                let passes: Vec<String> = if is_entry(&f) {
                    Vec::new()
                } else {
                    order
                        .iter()
                        .filter(|(om, _)| *om == m)
                        .map(|(_, k)| k.clone())
                        .collect()
                };
                if let Some(ks) = uses_by_name.get(&f.name.node) {
                    let mut lead: Vec<FnParam> = ks
                        .iter()
                        .map(|k| {
                            let d = &decls[&(m.clone(), k.clone())];
                            FnParam {
                                name: Spanned::new(k.clone(), d.name.span),
                                ty: d.ty.clone(),
                                default: Some(Expr::Call {
                                    callee: Box::new(Expr::Ident {
                                        name: default_fn_symbol(&m, k),
                                        span: d.default.span(),
                                    }),
                                    args: Vec::new(),
                                    span: d.default.span(),
                                }),
                                context: true,
                                doc: d.doc.clone(),
                                span: d.span,
                            }
                        })
                        .collect();
                    lead.append(&mut f.params);
                    f.params = lead;
                }
                if !passes.is_empty() {
                    let mut pass = |callee: &str, args: &mut Vec<Arg>, span: Span| {
                        let Some(ks) = uses_by_name.get(callee) else {
                            return;
                        };
                        for k in ks {
                            if !passes.contains(k)
                                || args
                                    .iter()
                                    .any(|a| a.name.as_ref().is_some_and(|n| &n.node == k))
                            {
                                continue;
                            }
                            args.push(Arg {
                                name: Some(Spanned::new(k.clone(), span)),
                                value: Expr::Ident {
                                    name: k.clone(),
                                    span,
                                },
                                span,
                            });
                        }
                    };
                    for p in &mut f.params {
                        if let Some(d) = &mut p.default {
                            rewrite_calls_expr(d, &mut pass);
                        }
                    }
                    rewrite_calls_block(&mut f.body, &mut pass);
                }
                out.push(Item::Fn(f));
            }
            Item::Context(d) => {
                out.push(Item::Context(d));
                if let Some(s) = synth_iter.next() {
                    out.push(Item::Fn(s));
                }
            }
            other => out.push(other),
        }
    }
    // (A duplicate `context` was rejected above, so every synthesized function was
    // placed after its declaration.)
    *program = out;
    report
}

/// Merge `fields` into `uses[k]`; whether anything changed.
fn merge_fields(
    uses: &mut BTreeMap<String, Option<BTreeSet<String>>>,
    k: &str,
    fields: &Option<BTreeSet<String>>,
) -> bool {
    match uses.get_mut(k) {
        None => {
            uses.insert(k.to_string(), fields.clone());
            true
        }
        Some(None) => false,
        Some(Some(have)) => match fields {
            None => {
                uses.insert(k.to_string(), None);
                true
            }
            Some(more) => {
                let before = have.len();
                have.extend(more.iter().cloned());
                have.len() != before
            }
        },
    }
}

/// Two type annotations name the same type (spans ignored).
fn same_type(a: &TypeExpr, b: &TypeExpr) -> bool {
    match (a, b) {
        (TypeExpr::Named { name: x, .. }, TypeExpr::Named { name: y, .. }) => x == y,
        (TypeExpr::List { elem: x, .. }, TypeExpr::List { elem: y, .. }) => same_type(x, y),
        (TypeExpr::Tuple { elems: x, .. }, TypeExpr::Tuple { elems: y, .. }) => {
            x.len() == y.len() && x.iter().zip(y).all(|(a, b)| same_type(a, b))
        }
        (
            TypeExpr::Path {
                module: m1,
                name: n1,
                ..
            },
            TypeExpr::Path {
                module: m2,
                name: n2,
                ..
            },
        ) => m1.node == m2.node && n1.node == n2.node,
        _ => false,
    }
}

/// A type annotation as the source spells it (module prefixes as aliases).
pub fn type_text(t: &TypeExpr) -> String {
    match t {
        TypeExpr::Named { name, .. } => match name.split_once(SEP) {
            Some((_, n)) => n.to_string(),
            None => name.clone(),
        },
        TypeExpr::List { elem, .. } => format!("[{}]", type_text(elem)),
        TypeExpr::Tuple { elems, .. } => format!(
            "({})",
            elems.iter().map(type_text).collect::<Vec<_>>().join(", ")
        ),
        TypeExpr::Path { module, name, .. } => format!("{}::{}", module.node, name.node),
    }
}

// ---- reading a body -----------------------------------------------------------------

fn scan_block(
    b: &Block,
    mine: &ModuleContexts,
    index: &BTreeMap<&str, usize>,
    fx: &mut FnFacts,
    binds: &mut Vec<Spanned<String>>,
) {
    for s in &b.stmts {
        match s {
            Stmt::Let { name, value, .. } => {
                scan_expr(value, mine, index, fx, binds);
                binds.push(name.clone());
            }
            Stmt::LetTuple { names, value, .. } => {
                scan_expr(value, mine, index, fx, binds);
                binds.extend(names.iter().cloned());
            }
            Stmt::Return { value, .. } | Stmt::Emit { value, .. } => {
                scan_expr(value, mine, index, fx, binds)
            }
            Stmt::Process { settings, .. } => {
                for fi in settings {
                    scan_expr(&fi.value, mine, index, fx, binds);
                }
            }
            Stmt::Assign { target, value, .. } => {
                scan_expr(target, mine, index, fx, binds);
                scan_expr(value, mine, index, fx, binds);
            }
            Stmt::Name { target, .. } => scan_expr(target, mine, index, fx, binds),
            Stmt::Expr { expr, .. } => scan_expr(expr, mine, index, fx, binds),
            Stmt::If {
                cond,
                then_block,
                else_block,
                ..
            } => {
                scan_expr(cond, mine, index, fx, binds);
                scan_block(then_block, mine, index, fx, binds);
                if let Some(e) = else_block {
                    scan_block(e, mine, index, fx, binds);
                }
            }
            Stmt::For {
                var, iter, body, ..
            } => {
                scan_iter(iter, mine, index, fx, binds);
                binds.push(var.clone());
                scan_block(body, mine, index, fx, binds);
            }
        }
    }
}

fn scan_iter(
    it: &ForIter,
    mine: &ModuleContexts,
    index: &BTreeMap<&str, usize>,
    fx: &mut FnFacts,
    binds: &mut Vec<Spanned<String>>,
) {
    match it {
        ForIter::Range { start, end } => {
            scan_expr(start, mine, index, fx, binds);
            scan_expr(end, mine, index, fx, binds);
        }
        ForIter::List(e) => scan_expr(e, mine, index, fx, binds),
    }
}

/// Record a read of context `k`: `field` = the field read off it, `None` = the
/// whole value.
fn note_read(fx: &mut FnFacts, k: &str, field: Option<&str>, span: Span) {
    let entry = fx
        .reads
        .entry(k.to_string())
        .or_insert_with(|| (Some(BTreeSet::new()), span));
    match (&mut entry.0, field) {
        (Some(set), Some(f)) => {
            set.insert(f.to_string());
        }
        (slot, None) => *slot = None,
        (None, Some(_)) => {}
    }
}

fn scan_expr(
    e: &Expr,
    mine: &ModuleContexts,
    index: &BTreeMap<&str, usize>,
    fx: &mut FnFacts,
    binds: &mut Vec<Spanned<String>>,
) {
    match e {
        Expr::Number { .. } | Expr::Int { .. } | Expr::Path { .. } => {}
        Expr::Ident { name, span } => {
            if mine.contains_key(name) {
                note_read(fx, name, None, *span);
            }
        }
        Expr::Field { base, field, span } => {
            if let Expr::Ident { name, .. } = base.as_ref() {
                if mine.contains_key(name) {
                    note_read(fx, name, Some(&field.node), *span);
                    return;
                }
            }
            scan_expr(base, mine, index, fx, binds);
        }
        Expr::Binary { lhs, rhs, .. } => {
            scan_expr(lhs, mine, index, fx, binds);
            scan_expr(rhs, mine, index, fx, binds);
        }
        Expr::Unary { operand, .. } => scan_expr(operand, mine, index, fx, binds),
        Expr::Call { callee, args, span } => {
            // A callee names a function, never a value read.
            match callee.as_ref() {
                Expr::Ident { name, .. } => {
                    if index.contains_key(name.as_str()) {
                        fx.calls.push(CallSite {
                            callee: name.clone(),
                            span: *span,
                            named: args
                                .iter()
                                .filter_map(|a| a.name.as_ref().map(|n| (n.node.clone(), n.span)))
                                .collect(),
                        });
                    }
                }
                Expr::Path { .. } => {}
                other => scan_expr(other, mine, index, fx, binds),
            }
            for a in args {
                scan_expr(&a.value, mine, index, fx, binds);
            }
        }
        Expr::StructLit { fields, .. } => {
            for f in fields {
                scan_expr(&f.value, mine, index, fx, binds);
            }
        }
        Expr::List { elems, .. } | Expr::Tuple { elems, .. } => {
            for x in elems {
                scan_expr(x, mine, index, fx, binds);
            }
        }
        Expr::ListComp {
            elem, var, iter, ..
        } => {
            scan_iter(iter, mine, index, fx, binds);
            binds.push(var.clone());
            scan_expr(elem, mine, index, fx, binds);
        }
        Expr::Index {
            base, index: ix, ..
        } => {
            scan_expr(base, mine, index, fx, binds);
            scan_expr(ix, mine, index, fx, binds);
        }
        Expr::Spread { list, .. } => scan_expr(list, mine, index, fx, binds),
    }
}

// ---- rewriting the calls ------------------------------------------------------------

fn rewrite_calls_block(b: &mut Block, f: &mut impl FnMut(&str, &mut Vec<Arg>, Span)) {
    for s in &mut b.stmts {
        match s {
            Stmt::Let { value, .. }
            | Stmt::LetTuple { value, .. }
            | Stmt::Return { value, .. }
            | Stmt::Emit { value, .. } => rewrite_calls_expr(value, f),
            Stmt::Process { settings, .. } => {
                for fi in settings {
                    rewrite_calls_expr(&mut fi.value, f);
                }
            }
            Stmt::Assign { target, value, .. } => {
                rewrite_calls_expr(target, f);
                rewrite_calls_expr(value, f);
            }
            Stmt::Name { target, .. } => rewrite_calls_expr(target, f),
            Stmt::Expr { expr, .. } => rewrite_calls_expr(expr, f),
            Stmt::If {
                cond,
                then_block,
                else_block,
                ..
            } => {
                rewrite_calls_expr(cond, f);
                rewrite_calls_block(then_block, f);
                if let Some(e) = else_block {
                    rewrite_calls_block(e, f);
                }
            }
            Stmt::For { iter, body, .. } => {
                rewrite_calls_iter(iter, f);
                rewrite_calls_block(body, f);
            }
        }
    }
}

fn rewrite_calls_iter(it: &mut ForIter, f: &mut impl FnMut(&str, &mut Vec<Arg>, Span)) {
    match it {
        ForIter::Range { start, end } => {
            rewrite_calls_expr(start, f);
            rewrite_calls_expr(end, f);
        }
        ForIter::List(e) => rewrite_calls_expr(e, f),
    }
}

fn rewrite_calls_expr(e: &mut Expr, f: &mut impl FnMut(&str, &mut Vec<Arg>, Span)) {
    match e {
        Expr::Number { .. } | Expr::Int { .. } | Expr::Path { .. } | Expr::Ident { .. } => {}
        Expr::Field { base, .. } => rewrite_calls_expr(base, f),
        Expr::Binary { lhs, rhs, .. } => {
            rewrite_calls_expr(lhs, f);
            rewrite_calls_expr(rhs, f);
        }
        Expr::Unary { operand, .. } => rewrite_calls_expr(operand, f),
        Expr::Call { callee, args, span } => {
            for a in args.iter_mut() {
                rewrite_calls_expr(&mut a.value, f);
            }
            match callee.as_mut() {
                Expr::Ident { name, .. } => {
                    let name = name.clone();
                    f(&name, args, *span);
                }
                other => rewrite_calls_expr(other, f),
            }
        }
        Expr::StructLit { fields, .. } => {
            for fi in fields {
                rewrite_calls_expr(&mut fi.value, f);
            }
        }
        Expr::List { elems, .. } | Expr::Tuple { elems, .. } => {
            for x in elems {
                rewrite_calls_expr(x, f);
            }
        }
        Expr::ListComp { elem, iter, .. } => {
            rewrite_calls_iter(iter, f);
            rewrite_calls_expr(elem, f);
        }
        Expr::Index { base, index, .. } => {
            rewrite_calls_expr(base, f);
            rewrite_calls_expr(index, f);
        }
        Expr::Spread { list, .. } => rewrite_calls_expr(list, f),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn compile(src: &str) -> crate::pipeline::CompileResult {
        crate::pipeline::compile(src)
    }

    fn fn_of<'p>(p: &'p Program, name: &str) -> &'p FnDecl {
        p.iter()
            .find_map(|i| match i {
                Item::Fn(f) if f.name.node == name => Some(f),
                _ => None,
            })
            .expect("fn")
    }

    const SRC: &str = "struct Cfg { tb: Length, wb: Length }\n\
        fn cfg(tb: Length = 3mm, wb: Length = 16mm) -> Cfg { return Cfg { tb: tb, wb: wb }; }\n\
        context c: Cfg = cfg();\n\
        fn t() -> Length { return c.tb; }\n\
        fn via() -> Length { return t() + 1mm; }\n\
        fn plain(w: Length) -> Length { return w; }\n\
        fn board(len: Length, h: Length = c.wb) -> Solid { return box(h, len, via()); }\n\
        fn main() { process fdm; emit board(10mm, c: cfg(tb: 4mm)); }\n";

    #[test]
    fn only_the_readers_get_the_context_parameter_first_and_marked() {
        let r = compile(SRC);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let p = &r.program;
        for name in ["t", "via", "board"] {
            let f = fn_of(p, name);
            assert_eq!(f.params[0].name.node, "c", "{name}");
            assert!(f.params[0].context, "{name}");
            assert_eq!(f.params.iter().filter(|p| p.context).count(), 1);
        }
        for name in ["plain", "cfg", "main"] {
            assert!(fn_of(p, name).params.iter().all(|p| !p.context), "{name}");
        }
        // the synthesized default function, private and unnameable
        assert!(fn_of(p, "context#c").params.is_empty());
        let info = &r.contexts[0];
        assert_eq!(info.readers, vec!["t", "via", "board"]);
        let fields: BTreeSet<String> = ["tb", "wb"].iter().map(|s| s.to_string()).collect();
        assert_eq!(info.fields["board"], Some(fields));
        assert_eq!(info.default_text, "cfg()");
    }

    #[test]
    fn a_call_inside_the_module_passes_the_context_on() {
        let r = compile(SRC);
        let via = fn_of(&r.program, "via");
        let Stmt::Return { value, .. } = &via.body.stmts[0] else {
            panic!()
        };
        let Expr::Binary { lhs, .. } = value else {
            panic!()
        };
        let Expr::Call { args, .. } = lhs.as_ref() else {
            panic!()
        };
        assert_eq!(args.len(), 1);
        assert_eq!(args[0].name.as_ref().unwrap().node, "c");
        assert!(matches!(&args[0].value, Expr::Ident { name, .. } if name == "c"));
        // main's call is an ENTRY: its own `c: …` is kept, nothing is added
        let main = fn_of(&r.program, "main");
        let Stmt::Emit {
            value: Expr::Call { args, .. },
            ..
        } = &main.body.stmts[1]
        else {
            panic!()
        };
        assert_eq!(args.len(), 2);
    }

    #[test]
    fn the_entry_call_is_noted_and_a_program_without_contexts_is_untouched() {
        let r = compile(SRC);
        let notes: Vec<&Diagnostic> = r
            .diagnostics
            .iter()
            .filter(|d| d.code.as_deref() == Some("N0002"))
            .collect();
        assert_eq!(notes.len(), 1);
        assert!(notes[0]
            .message
            .contains("`board` reads the context `c: Cfg`"));
        assert!(notes[0].message.contains("set here"));
        let plain = "fn main() { process fdm; emit box(1mm, 1mm, 1mm); }\n";
        let mut p = crate::parser::parse_source(plain).program;
        let before = p.clone();
        let rep = lower(&mut p);
        assert!(rep.diagnostics.is_empty() && rep.contexts.is_empty());
        assert_eq!(p, before);
    }

    #[test]
    fn recursion_and_mutual_calls_reach_a_fixpoint() {
        let src = "struct Cfg { n: Count }\n\
            context c: Cfg = Cfg { n: 3 };\n\
            fn a(k: Count) -> Count { if k >= c.n { return k; } return b(k + 1); }\n\
            fn b(k: Count) -> Count { return a(k); }\n\
            fn main() { process fdm; require(a(0) == 3); emit box(1mm, 1mm, 1mm); }\n";
        let r = compile(src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        assert!(fn_of(&r.program, "b").params[0].context);
    }

    #[test]
    fn display_names() {
        assert_eq!(display_symbol("lib#0\u{00B7}maschine"), "lib::maschine");
        assert_eq!(display_symbol("main"), "main");
        assert_eq!(default_fn_context("lib#0\u{00B7}context#c"), Some("c"));
        assert_eq!(default_fn_context("context#c"), Some("c"));
        assert_eq!(default_fn_context("lib#0\u{00B7}cfg"), None);
        assert_eq!(
            demangle_text("lib#0\u{00B7}cfg(tb: 4mm)", "lib#0"),
            "cfg(tb: 4mm)"
        );
        assert_eq!(demangle_text("lib#0\u{00B7}cfg()", ""), "lib::cfg()");
    }
}
