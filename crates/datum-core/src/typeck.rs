//! The dimensioned type checker (LANGUAGE v2).
//!
//! Phase 2a of the compiler: checks unit/dimensional consistency and structural
//! typing over the v2 AST, BEFORE evaluation. The key obligations:
//! - `Length + Angle` is a dimension error (`2.0mm + 20deg`).
//! - `Length * Count -> Length`; comparisons require matching dimensions.
//! - every `name: Type` annotation resolves; struct literals match their decl;
//!   field access and calls are well-typed.
//!
//! v2-specific surface:
//! - `param`/`target` top-level decls are GONE. Parameters are function
//!   ARGUMENTS (with optional defaults); the build process is a built-in ident.
//! - `fn main` is the entry point; `process <ident>;` (in main) sets the default
//!   process; `emit <expr>;` declares a deliverable; `part.process = <ident>;`
//!   overrides a part's process.
//! - calls accept POSITIONAL and/or NAMED arguments, with defaults filling the
//!   rest ([`Checker::check_call_args`]).
//! - built-in process idents (`fdm`/`sla`/`cnc_mill`/`turning`/`casting`) type as
//!   [`Type::Target`] (the obligation target), replacing v1's `target` decls.
//! - `module::name` ([`Expr::Path`]) is a qualified reference into an imported
//!   module; full cross-module resolution is the module-loader's job, so here a
//!   path into a KNOWN import alias is typed opaquely (no spurious error).
//!
//! The checker is *total* and *non-panicking*: malformed input produces
//! [`Diagnostic`]s, never a panic. After it emits a diagnostic for a
//! subexpression it substitutes [`Type::Error`], which is compatible with
//! everything, so a single mistake does not cascade.

use std::collections::{BTreeMap, BTreeSet};

use crate::ast::{
    Arg, BinOp, Block, Expr, FieldInit, FnDecl, ForIter, Item, Program, Stmt, StructDecl, TypeExpr,
    UnOp,
};
use crate::diag::{Diagnostic, Label, Severity};
use crate::material::{is_material, material_idents, property_dimension, MATERIAL_PROPERTIES};
use crate::process::{is_process, BuiltinProcess, SettingKind};
use crate::span::{Span, Spanned};
use crate::types::Type;
use crate::units::{dimension_of_suffix, Dimension};

mod text;

/// The result of type checking: any diagnostics produced. An empty (error-free)
/// vector means the program is well-typed.
#[derive(Debug, Default)]
pub struct TypeckResult {
    pub diagnostics: Vec<Diagnostic>,
}

impl TypeckResult {
    /// Whether type checking found any hard errors.
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error)
    }
}

/// Type-check a whole program. Frozen entry point.
pub fn check_program(program: &Program) -> TypeckResult {
    let mut cx = Checker::new();
    cx.collect_decls(program);
    cx.check_items(program);
    TypeckResult {
        diagnostics: cx.diagnostics,
    }
}

// ---------------------------------------------------------------------------
// Declaration tables
// ---------------------------------------------------------------------------

/// A declared struct: its fields, in declaration order, each resolved to a type.
#[derive(Clone, Debug)]
struct StructDef {
    /// Field name -> (declared type, name span). `BTreeMap` for deterministic
    /// missing/extra-field reporting.
    fields: BTreeMap<String, (Type, Span)>,
    /// Field order as declared, so a struct-literal mismatch can be reported in
    /// source order rather than alphabetical.
    order: Vec<String>,
    span: Span,
}

/// A single formal parameter of a declared function: its name, type, and whether
/// it has a default (so it may be omitted at the call site).
#[derive(Clone, Debug)]
struct ParamSpec {
    name: String,
    ty: Type,
    has_default: bool,
    /// A module context parameter ([`crate::context`]): bound by name only.
    context: bool,
}

/// A declared function signature: its ordered parameter specs and return type.
#[derive(Clone, Debug)]
struct FnSig {
    params: Vec<ParamSpec>,
    ret: Type,
}

/// A built-in library function over the IR (geometry builders / measurement
/// accessors). These are NOT language constructs — they are functions with fixed
/// signatures the checker knows.
#[derive(Clone, Debug)]
struct Builtin {
    params: Vec<Type>,
    ret: Type,
    /// If `Some(n)`, the last declared parameter type repeats to accept `>= n`
    /// arguments total (variadic, e.g. `union`).
    variadic_min: Option<usize>,
    /// If `Some(n)`, only the first `n` parameters are required and the rest are
    /// OPTIONAL trailing ones (`revolve(profile, angle[, axis_offset])`): any count in
    /// `n..=params.len()` is accepted. `None` = every parameter is required.
    required: Option<usize>,
}

// ---------------------------------------------------------------------------
// The checker
// ---------------------------------------------------------------------------

/// The maximum *expression nesting* depth the type checker will recurse into.
/// Like the evaluator's [`crate::eval::MAX_EXPR_DEPTH`] (kept in lock-step with
/// it), this bounds native call-stack growth so a pathologically nested
/// expression is rejected with a localized diagnostic instead of overflowing the
/// stack.
const MAX_EXPR_DEPTH: usize = crate::eval::MAX_EXPR_DEPTH;

struct Checker {
    structs: BTreeMap<String, StructDef>,
    /// Every struct NAME the program declares, registered before any field or
    /// signature is resolved, so a type annotation may name a struct declared LATER in
    /// the flat program — items are order-free, and the module loader places an
    /// imported module's `pub struct` after the entry's items (W7 B5: `lib::Seat`).
    struct_names: std::collections::BTreeSet<String>,
    fns: BTreeMap<String, FnSig>,
    /// Aliases of imported modules (`import "a/drivetrain"` -> `drivetrain`).
    /// A `module::name` path into a known alias is typed opaquely; an unknown
    /// alias is an error. (Cross-module resolution is the module-loader's job.)
    imports: BTreeSet<String>,
    /// Names bound by `import_geometry <name> "path";` (Pillar 5) — module-scoped,
    /// immutable `Solid`s. A free identifier matching one types as `Type::Solid`.
    module_solids: BTreeSet<String>,
    /// Names bound by `import_assembly <name> "path";` (assembly-motion inference M0) —
    /// module-scoped, immutable multi-member `Part`s. A free identifier matching one types
    /// as `Type::Part` (it is many bodies, so it never casts back to a single `Solid`).
    module_parts: BTreeSet<String>,
    /// Names bound by `import_font <name> "path";`: module-scoped `Font`s.
    module_fonts: BTreeSet<String>,
    diagnostics: Vec<Diagnostic>,
    /// Current expression-nesting depth (for the stack-overflow guard).
    expr_depth: usize,
    /// Set once the expression-depth guard fires, so the cascade of follow-on
    /// "too deep" errors is suppressed to a single diagnostic.
    depth_exceeded: bool,
    /// Whether the function being checked is an IMPORTED module's (mangled
    /// `prefix·name`): there a yielding builtin ([`is_yielding_builtin`]) stays the
    /// builtin — an unmangled user function of its name is the ENTRY module's.
    in_imported_module: bool,
    /// Every declared module `context`: name → the modules declaring it (for the
    /// "unknown name" hint in a module that does not declare it).
    contexts: BTreeMap<String, Vec<String>>,
    /// The context whose synthesized default function is being checked (its
    /// `return` is the default: a mismatch is `E0128`).
    context_default: Option<String>,
}

impl Checker {
    fn new() -> Self {
        Checker {
            structs: BTreeMap::new(),
            struct_names: std::collections::BTreeSet::new(),
            fns: BTreeMap::new(),
            imports: BTreeSet::new(),
            module_solids: BTreeSet::new(),
            module_parts: BTreeSet::new(),
            module_fonts: BTreeSet::new(),
            diagnostics: Vec::new(),
            expr_depth: 0,
            depth_exceeded: false,
            in_imported_module: false,
            contexts: BTreeMap::new(),
            context_default: None,
        }
    }

    fn error(&mut self, message: impl Into<String>, span: Span) {
        self.diagnostics
            .push(Diagnostic::error(message, span).with_code("E0100"));
    }

    fn error_with_label(&mut self, message: impl Into<String>, span: Span, label: Label) {
        self.diagnostics.push(
            Diagnostic::error(message, span)
                .with_code("E0100")
                .with_label(label),
        );
    }

    /// Push an error with an EXPLICIT diagnostic code (the depth-feature codes
    /// E0110-E0119). The plain `error` helper hard-codes E0100; this sibling lets
    /// the collection/control-flow arms carry their precise band code.
    fn error_code(&mut self, message: impl Into<String>, span: Span, code: &str) {
        self.diagnostics
            .push(Diagnostic::error(message, span).with_code(code));
    }

    // -- pass 1: collect top-level declarations ----------------------------

    fn collect_decls(&mut self, program: &Program) {
        for item in program {
            if let Item::Struct(st) = item {
                let n = &st.name.node;
                if Type::from_builtin_name(n).is_none() && !crate::process::is_process(n) {
                    self.struct_names.insert(n.clone());
                }
            }
        }
        for item in program {
            match item {
                Item::Struct(s) => self.collect_struct(s),
                Item::Fn(f) => self.collect_fn(f),
                Item::Import(i) => {
                    self.imports.insert(i.module.clone());
                }
                Item::ImportGeometry(d) => {
                    // `import_geometry <name> "path";` binds a module-scoped,
                    // immutable `Solid`. Record the name so a free identifier
                    // referencing it types as `Solid` (Pillar 5).
                    self.module_solids.insert(d.name.node.clone());
                }
                Item::ImportAssembly(d) => {
                    // `import_assembly <name> "path";` binds a module-scoped, immutable
                    // multi-member `Part` (assembly-motion inference M0). Record the name
                    // so a free identifier referencing it types as `Part`.
                    self.module_parts.insert(d.name.node.clone());
                }
                Item::ImportFont(d) => {
                    self.module_fonts.insert(d.name.node.clone());
                }
                // A module context lowered to parameters (crate::context); its type and
                // default are checked through its synthesized default function.
                Item::Context(d) => {
                    self.contexts
                        .entry(d.name.node.clone())
                        .or_default()
                        .push(crate::context::module_display(&d.module));
                }
            }
        }
    }

    fn collect_struct(&mut self, s: &StructDecl) {
        // A struct may not take the name of a BUILT-IN type (`Length`, `Time`,
        // `Area`, `Solid`, …): annotations resolve built-ins first, so the struct
        // would be silently unreachable (`struct Time { … }` compiled while every
        // `: Time` meant the dimension; `struct Area { … }` gave a baffling
        // "expected `Area`, found `Area`"). Reject the declaration, naming the clash.
        if Type::from_builtin_name(&s.name.node).is_some() {
            self.error_code(
                format!(
                    "struct `{}` has the name of a built-in type; rename the struct \
                     (every `: {}` annotation means the built-in type)",
                    s.name.node, s.name.node
                ),
                s.name.span,
                "E0120",
            );
            return;
        }
        // Nor the name of a built-in PROCESS (`fdm`, `sla`, …): `sla { w: 2mm }` reads
        // as a process SETTINGS literal, so the struct literal could never be written
        // (W2 review: it surfaced as a baffling E0700 naming `fdm`).
        if crate::process::is_process(&s.name.node) {
            self.error_code(
                format!(
                    "struct `{}` has the name of a built-in process; rename the struct \
                     (`{} {{ … }}` is a process settings literal)",
                    s.name.node, s.name.node
                ),
                s.name.span,
                "E0120",
            );
            return;
        }
        if self.structs.contains_key(&s.name.node) {
            self.error(
                format!("struct `{}` is already declared", s.name.node),
                s.name.span,
            );
            return;
        }
        let mut fields = BTreeMap::new();
        let mut order = Vec::new();
        for field in &s.fields {
            // Resolve the field type now, before any struct body is registered,
            // so a field can reference an already-declared struct.
            let ty = self.resolve_type_expr(&field.ty);
            if fields.contains_key(&field.name.node) {
                self.error(
                    format!(
                        "field `{}` declared more than once in struct `{}`",
                        field.name.node, s.name.node
                    ),
                    field.name.span,
                );
                continue;
            }
            order.push(field.name.node.clone());
            fields.insert(field.name.node.clone(), (ty, field.name.span));
        }
        self.structs.insert(
            s.name.node.clone(),
            StructDef {
                fields,
                order,
                span: s.span,
            },
        );
    }

    fn collect_fn(&mut self, f: &FnDecl) {
        if self.fns.contains_key(&f.name.node) {
            self.error(
                format!("function `{}` is already declared", f.name.node),
                f.name.span,
            );
            return;
        }
        let params = f
            .params
            .iter()
            .map(|p| ParamSpec {
                name: p.name.node.clone(),
                // A context parameter's type is the context's (reported once, at its
                // default function's return type).
                ty: if p.context {
                    self.resolve_type_quiet(&p.ty)
                } else {
                    self.resolve_type_expr(&p.ty)
                },
                has_default: p.has_default(),
                context: p.context,
            })
            .collect();
        let ret = match &f.ret {
            Some(t) => self.resolve_type_expr(t),
            None => Type::Unit,
        };
        self.fns.insert(f.name.node.clone(), FnSig { params, ret });
    }

    /// Resolve a written type annotation to a [`Type`]. Unknown names that are
    /// not declared structs produce an "unknown type" diagnostic and yield
    /// [`Type::Error`] so checking continues.
    fn resolve_type_expr(&mut self, te: &TypeExpr) -> Type {
        match te {
            TypeExpr::Named { name, span } => {
                if let Some(t) = Type::from_builtin_name(name) {
                    return t;
                }
                if self.structs.contains_key(name) || self.struct_names.contains(name) {
                    return Type::Struct(name.to_string());
                }
                self.error(format!("unknown type `{}`", name), *span);
                Type::Error
            }
            TypeExpr::List { elem, .. } => Type::List(Box::new(self.resolve_type_expr(elem))),
            TypeExpr::Tuple { elems, .. } => {
                Type::Tuple(elems.iter().map(|e| self.resolve_type_expr(e)).collect())
            }
            // `lib::Seat` survives only a compile WITHOUT the module loader (the library
            // `compile(src)`): the loader rewrites it to the struct's flat symbol. Like a
            // `module::name` path there, it is opaque when the module is imported.
            TypeExpr::Path { module, name, span } => {
                self.infer_path(&module.node, module.span, &name.node, *span)
            }
        }
    }

    // -- pass 2: check declarations & bodies --------------------------------

    fn check_items(&mut self, program: &Program) {
        for item in program {
            match item {
                Item::Fn(f) => self.check_fn(f),
                // Struct field types were validated during collection; imports and
                // import_geometry bind nothing further checkable here (the asset
                // path is sandbox-validated by the loader, the name is collected as
                // a module Solid above).
                Item::Struct(_)
                | Item::Import(_)
                | Item::ImportGeometry(_)
                | Item::ImportAssembly(_)
                | Item::ImportFont(_)
                | Item::Context(_) => {}
            }
        }
    }

    fn check_fn(&mut self, f: &FnDecl) {
        self.in_imported_module = crate::module::is_imported_symbol(&f.name.node);
        self.context_default = crate::context::default_fn_context(&f.name.node).map(str::to_string);
        let ret = self.fns.get(&f.name.node).map(|s| s.ret.clone());
        let ret = ret.unwrap_or(Type::Unit);
        let is_main = f.is_main();
        // A user fn named like a builtin / contract form is a SILENT trap: the
        // evaluator resolves the BUILTIN first (eval_call), while a call site would be
        // type-checked against the USER signature — so the program would type-check
        // and then run the builtin instead. Reject the declaration loudly. (Imported
        // modules' names are mangled `prefix·name`, so only entry-module fns can hit
        // this.)
        // (The forms added after user programs existed — `screw`, `rest`, … — YIELD to a
        // user function of that name at every call site instead, so declaring one is fine.)
        if shadows_builtin(&f.name.node) && !is_yielding_builtin(&f.name.node) {
            self.error(
                format!(
                    "`fn {}` shadows the builtin `{}` (builtins always win at the call \
                     site, so this function could never be called) — rename it",
                    f.name.node, f.name.node
                ),
                f.name.span,
            );
        }
        let mut scope = Scope::new();
        // Track declared parameter names so a duplicate formal parameter is
        // rejected loudly, rather than silently shadowing.
        let mut seen: BTreeMap<&str, ()> = BTreeMap::new();
        for p in &f.params {
            if seen.insert(p.name.node.as_str(), ()).is_some() {
                self.error(
                    format!(
                        "parameter `{}` is declared more than once in `{}`",
                        p.name.node, f.name.node
                    ),
                    p.name.span,
                );
            }
            let ty = if p.context {
                self.resolve_type_quiet(&p.ty)
            } else {
                self.resolve_type_expr(&p.ty)
            };
            // A default value must be assignable to the parameter's declared type.
            if let Some(default) = &p.default {
                let got = self.infer_expr(default, &mut scope);
                self.check_assignable(&got, &ty, default.span(), "parameter default");
            }
            scope.bind(p.name.node.clone(), ty);
        }
        // `fn main` is the entry point: it takes no parameters and returns unit.
        if is_main && !f.params.is_empty() {
            self.error("`fn main` must take no parameters", f.name.span);
        }
        self.check_block(&f.body, &mut scope, &ret, is_main);

        // A function declaring a non-unit return type must actually produce a
        // value. Bodies are flat (no branching), so "has a reachable return"
        // reduces to "contains a `return` statement". (Unit-returning fns need no
        // `return`.)
        if !matches!(ret, Type::Unit | Type::Error)
            && !f
                .body
                .stmts
                .iter()
                .any(|s| matches!(s, Stmt::Return { .. }))
        {
            self.error(
                format!(
                    "function `{}` declares return type `{}` but has no `return`",
                    f.name.node,
                    ret.display()
                ),
                f.name.span,
            );
        }
    }

    fn check_block(&mut self, block: &Block, scope: &mut Scope, ret: &Type, is_main: bool) {
        if is_main {
            self.check_process_settings_position(block);
        }
        for stmt in &block.stmts {
            self.check_stmt(stmt, scope, ret, is_main);
        }
    }

    /// W2: a `process` statement WITH a settings block (`process fdm { … };`) must be
    /// the FIRST statement of `fn main` and the only `process` statement there, so
    /// every part built and every setting read (`fdm.running_clearance`) during
    /// evaluation sees the declared settings — never the defaults first and the
    /// block later (`E0704`).
    fn check_process_settings_position(&mut self, block: &Block) {
        let with_settings = block
            .stmts
            .iter()
            .position(|s| matches!(s, Stmt::Process { settings, .. } if !settings.is_empty()));
        let Some(idx) = with_settings else {
            return;
        };
        if idx != 0 {
            self.error_code(
                "a `process` statement with a settings block must be the first statement \
                 of `fn main` (parts built before it would not see its settings); move it \
                 to the top",
                block.stmts[idx].span(),
                "E0704",
            );
        }
        for (i, stmt) in block.stmts.iter().enumerate() {
            if i != idx && matches!(stmt, Stmt::Process { .. }) {
                self.error_code(
                    "`fn main` declares a `process` settings block, so it may contain no \
                     other `process` statement (it would replace the settings)",
                    stmt.span(),
                    "E0704",
                );
            }
        }
    }

    /// Type-check the fields of a process SETTINGS block — `process fdm { … };` or
    /// the settings literal `fdm { … }` (W2). Each field must be a setting of that
    /// process (`E0700`), given once (`E0703`), with the right type (`E0701`). The
    /// value RANGE (`infill` in (0, 1], …) is checked at evaluation (`E0702`).
    fn check_settings(&mut self, process: &str, fields: &[FieldInit], scope: &mut Scope) {
        let builtin = BuiltinProcess::from_ident(process);
        let mut seen: BTreeSet<&str> = BTreeSet::new();
        for fi in fields {
            // `printer: neu` names a printer of the calibration (LANGUAGE.md §11.4): an id,
            // not an expression — never inferred (the evaluator checks it exists, E0713).
            if fi.name.node == crate::ir::PRINTER_SETTING && builtin == Some(BuiltinProcess::Fdm) {
                if !seen.insert(fi.name.node.as_str()) {
                    self.error_code(
                        format!("setting `{}` is given more than once", fi.name.node),
                        fi.name.span,
                        "E0703",
                    );
                } else if !matches!(fi.value, Expr::Ident { .. }) {
                    self.error_code(
                        "setting `printer` of `fdm` expects a printer id of `datum-printer.toml` \
                         (e.g. `printer: neu`), found an expression",
                        fi.value.span(),
                        "E0701",
                    );
                }
                continue;
            }
            let t = self.infer_expr(&fi.value, scope);
            if !seen.insert(fi.name.node.as_str()) {
                self.error_code(
                    format!("setting `{}` is given more than once", fi.name.node),
                    fi.name.span,
                    "E0703",
                );
                continue;
            }
            // An unknown process ident is reported by the caller.
            let Some(p) = builtin else { continue };
            let Some(spec) = p.setting(&fi.name.node) else {
                self.error_code(
                    unknown_setting_message(p, &fi.name.node),
                    fi.name.span,
                    "E0700",
                );
                continue;
            };
            match &t {
                Type::Error => {}
                Type::Scalar(d) if spec.kind.accepts(*d) => {}
                other => self.error_code(
                    format!(
                        "setting `{}` of `{}` expects {}, found `{}`",
                        fi.name.node,
                        process,
                        setting_type_phrase(spec.kind),
                        other.display()
                    ),
                    fi.value.span(),
                    "E0701",
                ),
            }
        }
    }

    fn check_stmt(&mut self, stmt: &Stmt, scope: &mut Scope, ret: &Type, is_main: bool) {
        match stmt {
            Stmt::Let {
                name, ty, value, ..
            } => {
                let got = self.infer_expr(value, scope);
                let bound = match ty {
                    Some(annot) => {
                        let declared = self.resolve_type_expr(annot);
                        self.check_assignable(&got, &declared, value.span(), "let binding");
                        // Bind to the *declared* type so later uses see what the
                        // author intended, even if the value mismatched.
                        declared
                    }
                    None => got,
                };
                scope.bind(name.node.clone(), bound);
            }
            Stmt::Return { value, span } => {
                let got = self.infer_expr(value, scope);
                if matches!(ret, Type::Unit) {
                    // Returning a value from a unit fn: only flag a real value,
                    // not an already-errored expression.
                    if !matches!(got, Type::Unit | Type::Error) {
                        self.error(
                            format!(
                                "this function returns `{}` but its signature declares no return type",
                                got.display()
                            ),
                            *span,
                        );
                    }
                } else if let Some(name) = self.context_default.clone() {
                    // The synthesized default function of a module context: its
                    // `return` is the context's default.
                    if !got.assignable_to(ret) && !matches!(got, Type::Error) {
                        self.error_code(
                            format!(
                                "the default of context `{name}` is `{}`, but the context is \
                                 declared `{}`",
                                got.display(),
                                ret.display()
                            ),
                            value.span(),
                            "E0128",
                        );
                    }
                } else {
                    self.check_assignable(&got, ret, value.span(), "return value");
                }
            }
            Stmt::Process {
                process,
                settings,
                span,
            } => {
                // `process <ident> [{ settings }];` sets the build default — only
                // meaningful in `fn main`, and the ident must name a built-in process.
                self.check_settings(&process.node, settings, scope);
                if !is_main {
                    self.error(
                        "`process` may only set the build default inside `fn main`",
                        *span,
                    );
                }
                if !is_process(&process.node) {
                    self.error(
                        format!(
                            "`{}` is not a built-in process (expected one of fdm, sla, cnc_mill, turning, casting, laser_cut)",
                            process.node
                        ),
                        process.span,
                    );
                }
            }
            Stmt::Emit { value, span } => {
                // `emit <expr>;` declares a deliverable — a `Solid` or `Part`.
                // Only meaningful in `fn main`.
                if !is_main {
                    self.error(
                        "`emit` may only declare a deliverable inside `fn main`",
                        *span,
                    );
                }
                let got = self.infer_expr(value, scope);
                // A deliverable is anything that is (or auto-casts to) a `Part`: a
                // `Solid`, a `Part`, or a purchased `StandardPart` (mirrors `eval`,
                // which records a `StandardPart` emit as a `purchased` deliverable).
                if !got.assignable_to(&Type::Part) {
                    self.error(
                        format!(
                            "`emit` expects a deliverable (a Solid or Part), found `{}`",
                            got.display()
                        ),
                        value.span(),
                    );
                }
            }
            Stmt::Assign {
                target,
                value,
                span,
            } => {
                self.check_assign(target, value, *span, scope);
            }
            Stmt::Name { target, name, .. } => self.check_name(target, name, scope),
            Stmt::Expr { expr, .. } => {
                let _ = self.infer_expr(expr, scope);
            }
            Stmt::If {
                cond,
                then_block,
                else_block,
                ..
            } => {
                let ct = self.infer_expr(cond, scope);
                if !matches!(ct, Type::Bool | Type::Error) {
                    self.error_code(
                        format!("`if` condition must be a Bool, found `{}`", ct.display()),
                        cond.span(),
                        "E0110",
                    );
                }
                // Each block is checked in a CHILD scope (truncate after) so a
                // block-local `let` does not leak. Flat Scope => snapshot len.
                // is_main is DEMOTED to false for nested blocks: `emit`/`process`
                // are illegal inside a branch, and override eligibility never
                // reaches a nested call.
                let mark = scope.bindings.len();
                self.check_block(then_block, scope, ret, /* is_main */ false);
                scope.bindings.truncate(mark);
                if let Some(eb) = else_block {
                    let mark = scope.bindings.len();
                    self.check_block(eb, scope, ret, /* is_main */ false);
                    scope.bindings.truncate(mark);
                }
            }
            Stmt::For {
                var, iter, body, ..
            } => {
                let elem = self.infer_for_iter(iter, scope);
                let mark = scope.bindings.len();
                scope.bind(var.node.clone(), elem); // loop var visible in body only
                                                    // is_main DEMOTED to false: no `emit`/`process` inside a loop body,
                                                    // and no override eligibility for nested calls.
                self.check_block(body, scope, ret, /* is_main */ false);
                scope.bindings.truncate(mark); // pop var + body locals
            }
            Stmt::LetTuple {
                names,
                ty,
                value,
                span,
            } => {
                let got = self.infer_expr(value, scope);
                // Optional annotation: `let (a, b): (Length, Solid) = ...`.
                let declared: Option<Vec<Type>> =
                    ty.as_ref().and_then(|t| match self.resolve_type_expr(t) {
                        Type::Tuple(ts) => Some(ts),
                        Type::Error => None,
                        other => {
                            self.error_code(
                                format!(
                                    "destructuring annotation must be a tuple type, found `{}`",
                                    other.display()
                                ),
                                t.span(),
                                "E0113",
                            );
                            None
                        }
                    });
                match got {
                    Type::Tuple(elems) if elems.len() == names.len() => {
                        for (i, (n, t)) in names.iter().zip(elems).enumerate() {
                            if let Some(d) = declared.as_ref().and_then(|d| d.get(i)) {
                                self.check_assignable(&t, d, value.span(), "destructuring binding");
                                scope.bind(n.node.clone(), d.clone());
                            } else {
                                scope.bind(n.node.clone(), t);
                            }
                        }
                    }
                    Type::Tuple(elems) => {
                        self.error_code(
                            format!(
                                "tuple destructuring arity mismatch: pattern binds {} name(s) but value is a {}-tuple",
                                names.len(),
                                elems.len()
                            ),
                            *span,
                            "E0113",
                        );
                        for n in names {
                            scope.bind(n.node.clone(), Type::Error);
                        }
                    }
                    Type::Error => {
                        for n in names {
                            scope.bind(n.node.clone(), Type::Error);
                        }
                    }
                    other => {
                        self.error_code(
                            format!(
                                "cannot destructure a non-tuple value of type `{}`",
                                other.display()
                            ),
                            value.span(),
                            "E0113",
                        );
                        for n in names {
                            scope.bind(n.node.clone(), Type::Error);
                        }
                    }
                }
            }
        }
    }

    /// Check an assignment statement. The only assignable place in v2 is a part's
    /// `process` field (`part.process = cnc_mill;`): the target must be a
    /// `<part>.process` field access onto a `Solid`/`Part`, and the value must be
    /// a built-in process ident.
    fn check_assign(&mut self, target: &Expr, value: &Expr, span: Span, scope: &mut Scope) {
        match target {
            Expr::Field { base, field, .. } if field.node == "material" => {
                let base_ty = self.infer_expr(base, scope);
                if !matches!(base_ty, Type::Solid | Type::Part | Type::Error) {
                    self.error(
                        format!(
                            "`.material` may only be assigned on a part, found `{}`",
                            base_ty.display()
                        ),
                        base.span(),
                    );
                }
                // An unbound bare name on the right is most likely a material typo
                // (`nylon`): name the valid idents instead of a bare "unknown name".
                if let Expr::Ident { name, span: vspan } = value {
                    if scope.lookup(name).is_none()
                        && !is_material(name)
                        && !is_process(name)
                        && !self.module_solids.contains(name)
                        && !self.module_parts.contains(name)
                    {
                        self.error_code(
                            format!(
                                "unknown material `{}` (expected one of {})",
                                name,
                                material_idents()
                            ),
                            *vspan,
                            "E0705",
                        );
                        return;
                    }
                }
                let val_ty = self.infer_expr(value, scope);
                if !matches!(val_ty, Type::Material | Type::Error) {
                    self.error_code(
                        format!(
                            "`part.material` must be a material ({}), found `{}`",
                            material_idents(),
                            val_ty.display()
                        ),
                        value.span(),
                        "E0705",
                    );
                }
            }
            Expr::Field { base, field, .. } if field.node == "process" => {
                let base_ty = self.infer_expr(base, scope);
                if !matches!(base_ty, Type::Solid | Type::Part | Type::Error) {
                    self.error(
                        format!(
                            "`.process` may only be assigned on a part, found `{}`",
                            base_ty.display()
                        ),
                        base.span(),
                    );
                }
                let val_ty = self.infer_expr(value, scope);
                if !matches!(val_ty, Type::Target | Type::ProcessSettings | Type::Error) {
                    self.error(
                        format!(
                            "`part.process` must be a built-in process, found `{}`",
                            val_ty.display()
                        ),
                        value.span(),
                    );
                }
            }
            // LANGUAGE.md §7.5: a part's name is a string literal (a `Stmt::Name`).
            Expr::Field { base, field, .. } if field.node == "name" => {
                let _ = self.infer_expr(base, scope);
                let _ = self.infer_expr(value, scope);
                self.error_code(
                    "`part.name` must be a string literal (`part.name = \"3-BS-A-2001_Kopf\";`)",
                    value.span(),
                    "E0200",
                );
            }
            // W7 B7: the print orientation, a direction of three unit-less numbers.
            Expr::Field { base, field, .. } if field.node == "print_up" => {
                let base_ty = self.infer_expr(base, scope);
                if !matches!(base_ty, Type::Solid | Type::Part | Type::Error) {
                    self.error(
                        format!(
                            "`.print_up` may only be assigned on a part, found `{}`",
                            base_ty.display()
                        ),
                        base.span(),
                    );
                }
                let val_ty = self.infer_expr(value, scope);
                let dir = Type::Tuple(vec![Type::dimensionless(); 3]);
                if !matches!(val_ty, Type::Error) && !val_ty.assignable_to(&dir) {
                    self.error_code(
                        format!(
                            "`part.print_up` must be a direction `(x, y, z)` of three \
                             unit-less numbers (e.g. `(0, 0, -1)`), found `{}`",
                            val_ty.display()
                        ),
                        value.span(),
                        "E0710",
                    );
                }
            }
            _ => {
                // Type the operands so their internal errors still surface.
                let _ = self.infer_expr(target, scope);
                let _ = self.infer_expr(value, scope);
                self.error(
                    "the only assignable fields are a part's `process`, `material`, \
                     `print_up` and `name` (`part.process = ...;`, `part.material = ...;`, \
                     `part.print_up = (0, 0, -1);`, `part.name = \"…\";`)",
                    span,
                );
            }
        }
    }

    /// `x.name = "…";` (LANGUAGE.md §7.5): the target must be `<part>.name` on a part, an
    /// assembly or a list of them; any other field given a string literal is `E0200`.
    fn check_name(&mut self, target: &Expr, name: &Spanned<String>, scope: &mut Scope) {
        match target {
            Expr::Field { base, field, .. } if field.node == "name" => {
                let base_ty = self.infer_expr(base, scope);
                let ok = |t: &Type| {
                    matches!(
                        t,
                        Type::Solid
                            | Type::Part
                            | Type::Spring
                            | Type::KnownSpring(crate::spring::SpringFamily::PrintedCoil)
                            | Type::Error
                    )
                };
                let fine = match &base_ty {
                    Type::List(e) => ok(e),
                    t => ok(t),
                };
                if !fine {
                    self.error_code(
                        format!(
                            "`.name` may only be assigned on a part, an assembly, a printed coil or a list of \
                             them, found `{}`",
                            base_ty.display()
                        ),
                        base.span(),
                        "E0375",
                    );
                }
            }
            Expr::Field { base, field, .. } => {
                let _ = self.infer_expr(base, scope);
                self.error_code(
                    format!(
                        "a string is assigned only to a part's name (`part.name = \"…\";`): \
                         `part.{}` does not take a string",
                        field.node
                    ),
                    name.span,
                    "E0200",
                );
            }
            other => {
                let _ = self.infer_expr(other, scope);
                self.error_code(
                    "a string is assigned only to a part's name (`part.name = \"…\";`)",
                    name.span,
                    "E0200",
                );
            }
        }
    }

    /// Report an assignment/annotation mismatch unless the value type already
    /// errored (cascade suppression).
    fn check_assignable(&mut self, got: &Type, expected: &Type, span: Span, context: &str) {
        if got.assignable_to(expected) {
            return;
        }
        self.error(
            format!(
                "type mismatch in {}: expected `{}`, found `{}`",
                context,
                expected.display(),
                got.display()
            ),
            span,
        );
    }

    // -- expression typing --------------------------------------------------

    fn infer_expr(&mut self, expr: &Expr, scope: &mut Scope) -> Type {
        // Bound native call-stack depth: a pathologically nested expression is a
        // compile error, never a stack-overflow crash.
        self.expr_depth += 1;
        if self.expr_depth > MAX_EXPR_DEPTH {
            if !self.depth_exceeded {
                self.depth_exceeded = true;
                self.error(
                    "expression nested too deeply: the nesting depth limit was exceeded",
                    expr.span(),
                );
            }
            self.expr_depth -= 1;
            return Type::Error;
        }
        let ty = self.infer_expr_inner(expr, scope);
        self.expr_depth -= 1;
        ty
    }

    fn infer_expr_inner(&mut self, expr: &Expr, scope: &mut Scope) -> Type {
        match expr {
            Expr::Number { unit, span, .. } => match dimension_of_suffix(unit) {
                Some(dim) => Type::Scalar(dim),
                None => {
                    self.error(format!("unknown unit suffix `{}`", unit), *span);
                    Type::Error
                }
            },
            Expr::Int { .. } => Type::count(),
            Expr::Str { .. } => Type::Text,
            Expr::Ident { name, span } => self.infer_ident(name, *span, scope),
            Expr::Path {
                module, name, span, ..
            } => self.infer_path(&module.node, module.span, &name.node, *span),
            Expr::Unary { op, operand, span } => self.infer_unary(*op, operand, *span, scope),
            Expr::Binary { op, lhs, rhs, span } => self.infer_binary(*op, lhs, rhs, *span, scope),
            Expr::Call { callee, args, span } => self.infer_call(callee, args, *span, scope),
            Expr::Field { base, field, .. } => {
                self.infer_field(base, &field.node, field.span, scope)
            }
            Expr::StructLit {
                module: Some(module),
                name,
                fields,
                span,
            } => {
                // Unresolved by a loader (see `TypeExpr::Path`): type the field values,
                // then treat it like a `module::name` path.
                for fi in fields {
                    self.infer_expr(&fi.value, scope);
                }
                self.infer_path(&module.node, module.span, &name.node, *span)
            }
            Expr::StructLit {
                module: None,
                name,
                fields,
                span,
            } => self.infer_struct_lit(name.node.as_str(), name.span, fields, *span, scope),
            Expr::List { elems, span } => self.infer_list_lit(elems, *span, scope),
            Expr::ListComp {
                elem, var, iter, ..
            } => self.infer_list_comp(elem, var, iter, scope),
            Expr::Index { base, index, span } => self.infer_index(base, index, *span, scope),
            Expr::Tuple { elems, span } => self.infer_tuple_lit(elems, *span, scope),
            Expr::Spread { span, .. } => {
                // A spread is typed EXCLUSIVELY inside `check_builtin_args` (which maps
                // a spread arg to `Type::Error` BEFORE calling `infer_expr`, so the
                // generic per-index loop never mis-fires). Reaching this arm means a
                // spread escaped a builtin arg list — a genuinely stray spread (the
                // parser forbids it syntactically). Defensive E0119. We deliberately do
                // NOT return `Type::List(..)` here: that would make `assembly(..gears)`
                // spuriously fail with "expects `Solid`, found `[Solid]`".
                self.error_code(
                    "`..` spread is only valid in a call-argument position",
                    *span,
                    "E0119",
                );
                Type::Error
            }
        }
    }

    /// Infer a tuple literal `(a, b, ...)`. Each element is inferred EXACTLY ONCE
    /// (so a degenerate literal is not re-walked and re-diagnosed); a `Unit` element
    /// is rejected (E0114); arity must be >= 2 (a 1-paren is grouping, collapsed in
    /// the parser — a `< 2` literal reaching here is E0114).
    fn infer_tuple_lit(&mut self, elems: &[Expr], span: Span, scope: &mut Scope) -> Type {
        let mut tys: Vec<Type> = Vec::with_capacity(elems.len());
        for e in elems {
            let t = self.infer_expr(e, scope);
            if matches!(t, Type::Unit) {
                self.error_code(
                    "a tuple element must be a value, found `()`",
                    e.span(),
                    "E0114",
                );
                tys.push(Type::Error);
            } else {
                tys.push(t);
            }
        }
        if elems.len() < 2 {
            self.error_code("a tuple needs at least two elements", span, "E0114");
            return Type::Error;
        }
        Type::Tuple(tys)
    }

    /// Infer a list literal `[a, b, c]`. All elements must JOIN to a single
    /// element type; an empty literal or a `Unit` element is rejected (E0114).
    fn infer_list_lit(&mut self, elems: &[Expr], span: Span, scope: &mut Scope) -> Type {
        if elems.is_empty() {
            // No element to infer from; an empty list has no usable element
            // type. Reject (no type-annotation flows in here in v2).
            self.error_code(
                "empty list literal has no element type; bind it with an annotation \
                 or give at least one element",
                span,
                "E0114",
            );
            return Type::Error;
        }
        // A list element must be a VALUE, never `()`. A statement-like call
        // (`provide(..)`/`connect(..)`) types as `Unit`; `[provide(a)]` would
        // otherwise type as `[()]` and eval to `Value::List([Unit])`, which is
        // nonsense. Reject any `Unit` element with E0114.
        let reject_unit = |me: &mut Self, t: &Type, sp: Span| -> bool {
            if matches!(t, Type::Unit) {
                me.error_code("a list element must be a value, found `()`", sp, "E0114");
                true
            } else {
                false
            }
        };
        // All elements must JOIN to one element type. `join` reuses
        // assignable_to (so [solid, part] : [Part]); mismatch => E0114.
        let mut elem_ty = self.infer_expr(&elems[0], scope);
        if reject_unit(self, &elem_ty, elems[0].span()) {
            elem_ty = Type::Error;
        }
        for e in &elems[1..] {
            let mut t = self.infer_expr(e, scope);
            if reject_unit(self, &t, e.span()) {
                t = Type::Error;
            }
            match join(&elem_ty, &t) {
                Some(j) => elem_ty = j,
                None => {
                    self.error_code(
                        format!(
                            "list elements disagree: `{}` vs `{}`",
                            elem_ty.display(),
                            t.display()
                        ),
                        e.span(),
                        "E0114",
                    );
                    elem_ty = Type::Error;
                }
            }
        }
        Type::List(Box::new(elem_ty))
    }

    /// Infer a list comprehension `[elem for var in iter]` -> `[T]` (`T` = `elem`'s
    /// type). The iterable follows the `for` statement's rules (an integer `Count`
    /// range, E0111; or a list, E0112); `var` is bound for `elem` only; a `Unit`
    /// element is E0114 (like a list literal's).
    fn infer_list_comp(
        &mut self,
        elem: &Expr,
        var: &Spanned<String>,
        iter: &ForIter,
        scope: &mut Scope,
    ) -> Type {
        let var_ty = self.infer_for_iter(iter, scope);
        let mark = scope.bindings.len();
        scope.bind(var.node.clone(), var_ty);
        let mut t = self.infer_expr(elem, scope);
        scope.bindings.truncate(mark);
        if matches!(t, Type::Unit) {
            self.error_code(
                "a list element must be a value, found `()`",
                elem.span(),
                "E0114",
            );
            t = Type::Error;
        }
        Type::List(Box::new(t))
    }

    /// The loop-variable type of a `for` / comprehension iterable: `Count` for an
    /// integer range (each bound must be a `Count`, E0111), the element type for a list
    /// (anything else is E0112).
    fn infer_for_iter(&mut self, iter: &ForIter, scope: &mut Scope) -> Type {
        match iter {
            ForIter::Range { start, end } => {
                for e in [start, end] {
                    let t = self.infer_expr(e, scope);
                    if !t.assignable_to(&Type::count()) && !matches!(t, Type::Error) {
                        self.error_code(
                            format!(
                                "range bound must be an integer Count, found `{}`",
                                t.display()
                            ),
                            e.span(),
                            "E0111",
                        );
                    }
                }
                Type::count()
            }
            ForIter::List(list_e) => match self.infer_expr(list_e, scope) {
                Type::List(t) => *t,
                Type::Error => Type::Error,
                other => {
                    self.error_code(
                        format!(
                            "`for` can only iterate a list or an integer range, found `{}`",
                            other.display()
                        ),
                        list_e.span(),
                        "E0112",
                    );
                    Type::Error
                }
            },
        }
    }

    /// Infer an index expression `base[index]`. The index must be a `Count`; the
    /// base must be a list. A tuple is heterogeneous and has no static element type
    /// for a runtime index, so indexing one is E0117 (destructure instead); any
    /// other non-list base is E0118.
    fn infer_index(&mut self, base: &Expr, index: &Expr, span: Span, scope: &mut Scope) -> Type {
        let it = self.infer_expr(index, scope);
        if !it.assignable_to(&Type::count()) && !matches!(it, Type::Error) {
            self.error_code(
                format!("index must be a Count, found `{}`", it.display()),
                index.span(),
                "E0116",
            );
        }
        match self.infer_expr(base, scope) {
            Type::List(t) => *t,
            Type::Tuple(_) => {
                self.error_code(
                    "a tuple cannot be indexed; destructure it with `let (a, b) = ...`",
                    span,
                    "E0117",
                );
                Type::Error
            }
            Type::Error => Type::Error,
            other => {
                self.error_code(
                    format!("cannot index a value of type `{}`", other.display()),
                    base.span(),
                    "E0118",
                );
                Type::Error
            }
        }
    }

    fn infer_ident(&mut self, name: &str, span: Span, scope: &Scope) -> Type {
        if let Some(t) = scope.lookup(name) {
            return t.clone();
        }
        // A module-scoped `import_geometry` binding is an immutable `Solid`
        // (Pillar 5). It is module-global (like a fn name), so it resolves here even
        // when not in the local `scope`.
        if self.module_solids.contains(name) {
            return Type::Solid;
        }
        // A module-scoped `import_assembly` binding is an immutable multi-member `Part`
        // (assembly-motion inference M0). Module-global like a fn name, so it resolves
        // here even when not in the local `scope`.
        if self.module_parts.contains(name) {
            return Type::Part;
        }
        if self.module_fonts.contains(name) {
            return Type::Font;
        }
        // A built-in process ident (`fdm`, `cnc_mill`, ...) is an obligation
        // target — the v2 replacement for v1's `target` decls.
        if is_process(name) {
            return Type::Target;
        }
        // A tabulated material ident (`petg`) — W2.
        if is_material(name) {
            return Type::Material;
        }
        if crate::units::is_fit_class(name) {
            return Type::FitClass;
        }
        if let Some(modules) = self.contexts.get(name) {
            self.error(
                format!(
                    "unknown name `{name}`: `{name}` is a context of {} — only the functions of \
                     a module that declares `context {name}` can read it; pass it to this \
                     function as an ordinary argument",
                    modules.join(", ")
                ),
                span,
            );
            return Type::Error;
        }
        self.error(format!("unknown name `{}`", name), span);
        Type::Error
    }

    /// [`Self::resolve_type_expr`] without its diagnostics (they are reported once
    /// elsewhere — a context parameter's type at the context's default function).
    fn resolve_type_quiet(&mut self, t: &TypeExpr) -> Type {
        let n = self.diagnostics.len();
        let ty = self.resolve_type_expr(t);
        self.diagnostics.truncate(n);
        ty
    }

    /// Type a `module::name` path reference. Full cross-module resolution is the
    /// module-loader's job (a later stage); in a single-module compile a path into
    /// a KNOWN import alias is typed opaquely (`Type::Error` — which suppresses
    /// cascades but emits no spurious error), while an UNKNOWN alias is reported.
    fn infer_path(&mut self, module: &str, module_span: Span, _name: &str, _span: Span) -> Type {
        if self.imports.contains(module) {
            // Resolved-but-opaque: defer the real cross-module type to the loader.
            return Type::Error;
        }
        self.error(
            format!(
                "unknown module `{}` (did you forget to `import` it?)",
                module
            ),
            module_span,
        );
        Type::Error
    }

    fn infer_unary(&mut self, op: UnOp, operand: &Expr, span: Span, scope: &mut Scope) -> Type {
        let t = self.infer_expr(operand, scope);
        match op {
            UnOp::Neg => match &t {
                Type::Error => Type::Error,
                Type::Scalar(d) => Type::Scalar(*d),
                Type::Text => {
                    self.text_operand(BinOp::Sub, span);
                    Type::Error
                }
                other => {
                    self.error(
                        format!("cannot negate a value of type `{}`", other.display()),
                        span,
                    );
                    Type::Error
                }
            },
        }
    }

    fn infer_binary(
        &mut self,
        op: BinOp,
        lhs: &Expr,
        rhs: &Expr,
        span: Span,
        scope: &mut Scope,
    ) -> Type {
        let lt = self.infer_expr(lhs, scope);
        let rt = self.infer_expr(rhs, scope);

        // If either side already errored, don't pile on.
        if matches!(lt, Type::Error) || matches!(rt, Type::Error) {
            return if op.is_comparison() {
                Type::Bool
            } else {
                Type::Error
            };
        }

        let (ld, rd) = match (lt.as_dimension(), rt.as_dimension()) {
            (Some(a), Some(b)) => (a, b),
            _ if matches!(lt, Type::Text) || matches!(rt, Type::Text) => {
                self.text_operand(op, span);
                return if op.is_comparison() {
                    Type::Bool
                } else {
                    Type::Error
                };
            }
            _ => {
                // A non-scalar operand to an arithmetic/comparison op.
                self.error(
                    format!(
                        "operator `{}` expects numeric operands, found `{}` and `{}`",
                        op.symbol(),
                        lt.display(),
                        rt.display()
                    ),
                    span,
                );
                return if op.is_comparison() {
                    Type::Bool
                } else {
                    Type::Error
                };
            }
        };

        match op {
            BinOp::Add | BinOp::Sub => match ld.add_sub(rd) {
                Some(d) => Type::Scalar(d),
                None => {
                    self.dimension_mismatch(op, lhs, rhs, ld, rd, span);
                    Type::Error
                }
            },
            // `*` / `/` combine exponent vectors (`Length * Length -> Area`,
            // `Force / Area -> Stress`); the only failure left is an exponent beyond
            // `units::MAX_EXPONENT`.
            BinOp::Mul => match ld.combine_mul(rd) {
                Some(d) => Type::Scalar(d),
                None => {
                    self.exponent_out_of_range(op, lhs, rhs, ld, rd, span);
                    Type::Error
                }
            },
            BinOp::Div => match ld.combine_div(rd) {
                Some(d) => Type::Scalar(d),
                None => {
                    self.exponent_out_of_range(op, lhs, rhs, ld, rd, span);
                    Type::Error
                }
            },
            // Comparisons: operands must share an additive group (same rule as
            // `+`), and the result is always Bool.
            BinOp::Ge | BinOp::Gt | BinOp::Le | BinOp::Lt | BinOp::Eq => {
                if ld.add_sub(rd).is_none() {
                    self.dimension_mismatch(op, lhs, rhs, ld, rd, span);
                }
                Type::Bool
            }
        }
    }

    /// Emit a localized dimension-mismatch error, pointing the carets at the
    /// whole operation and annotating each operand with its dimension.
    fn dimension_mismatch(
        &mut self,
        op: BinOp,
        lhs: &Expr,
        rhs: &Expr,
        ld: Dimension,
        rd: Dimension,
        span: Span,
    ) {
        let message = format!(
            "incompatible dimensions for `{}`: `{}` and `{}`",
            op.symbol(),
            ld.type_name(),
            rd.type_name()
        );
        self.error_with_label(
            message,
            span,
            Label::new(
                lhs.span().merge(rhs.span()),
                format!("`{}` here, `{}` there", ld.type_name(), rd.type_name()),
            ),
        );
    }

    /// Emit the localized error for a `*` / `/` whose result dimension would have
    /// an exponent beyond [`crate::units::MAX_EXPONENT`] (a pathological
    /// `mm * mm * …` chain) — the only way those operators fail dimensionally.
    fn exponent_out_of_range(
        &mut self,
        op: BinOp,
        lhs: &Expr,
        rhs: &Expr,
        ld: Dimension,
        rd: Dimension,
        span: Span,
    ) {
        let message = format!(
            "dimension out of range for `{}`: `{}` and `{}`: {}",
            op.symbol(),
            ld.type_name(),
            rd.type_name(),
            crate::units::exponent_range_reason()
        );
        self.error_with_label(
            message,
            span,
            Label::new(
                lhs.span().merge(rhs.span()),
                format!("`{}` here, `{}` there", ld.type_name(), rd.type_name()),
            ),
        );
    }

    fn infer_field(
        &mut self,
        base: &Expr,
        field_name: &str,
        span: Span,
        scope: &mut Scope,
    ) -> Type {
        let base_ty = self.infer_expr(base, scope);
        // A `.face_<tag>` access (Pillar 2 Phase 1) on a solid/part names a
        // TAG-defined SET of the solid's kernel faces (`b.face_top`), distinct from a
        // construction-history interface name. It yields a `FaceSet` (consumed by
        // `shell(...)`). The `face_` prefix is reserved for this scheme. Any tag is
        // ACCEPTED here (like `inner`/`axis` today); an unknown tag for that builder
        // is caught at lowering (E0434), because typeck does not know which solid
        // produced the base.
        if matches!(&base_ty, Type::Solid | Type::Part | Type::Face)
            && field_name.starts_with("face_")
        {
            return Type::FaceSet;
        }
        // A `.edge_<tag>` access (Pillar 2 Phase 2) on a solid/part names a
        // TAG-defined SET of the solid's kernel edges (`b.edge_top`,
        // `b.edge_vertical`). It yields an `EdgeSet` (consumed by `fillet_edges` /
        // `chamfer_edges`). The `edge_` prefix is reserved for this scheme. Any tag is
        // ACCEPTED here (like `inner`/`axis` today); an unknown tag for that builder
        // is caught at lowering (E0434), because typeck does not know which solid
        // produced the base.
        if matches!(&base_ty, Type::Solid | Type::Part | Type::Face)
            && field_name.starts_with("edge_")
        {
            return Type::EdgeSet;
        }
        // A `.mate_<tag>` access (Pillar 5 Phase 3) on a solid names the foreign part's
        // MATE FEATURE (`b.mate_outer`/`b.mate_bore`/`b.mate_face`) — the dominant
        // analytic feature the packaging mates to. It yields a `FaceSet` (consumed by
        // `pocket_to_fit` / `insertion_bevel`), exactly like a `.face_*`. The `mate_`
        // prefix is reserved for this scheme; the feature is resolved + MEASURED at
        // geometry lowering by the deterministic §3 rule (a zero/ambiguous/STL mate is
        // E0450/E0451/E0448), never here — typeck does not know which solid the base is.
        if matches!(&base_ty, Type::Solid | Type::Part | Type::Face)
            && field_name.starts_with("mate_")
        {
            return Type::FaceSet;
        }
        // W2: a part's material (`link.material`).
        if matches!(&base_ty, Type::Solid | Type::Part) && field_name == "material" {
            return Type::Material;
        }
        match &base_ty {
            Type::Error => Type::Error,
            // A material property (`petg.youngs_modulus` is a `Stress`).
            Type::Material => match property_dimension(field_name) {
                Some(dim) => Type::Scalar(dim),
                None => {
                    self.error_code(
                        format!(
                            "a material has no property `{}` (expected one of {})",
                            field_name,
                            MATERIAL_PROPERTIES
                                .iter()
                                .map(|(n, _)| *n)
                                .collect::<Vec<_>>()
                                .join(", ")
                        ),
                        span,
                        "E0706",
                    );
                    Type::Error
                }
            },
            // A process setting (`fdm.running_clearance`, `(fdm { infill: 1.0 }).infill`):
            // the RESOLVED value. A bare process ident or settings literal names its
            // process. For a binding with erased process identity, look up the field
            // in the catalog and let evaluation check its actual process.
            Type::Target | Type::ProcessSettings => {
                let process = match base {
                    Expr::Ident { name, .. } if scope.lookup(name).is_none() => {
                        BuiltinProcess::from_ident(name)
                    }
                    Expr::StructLit { name, .. } => BuiltinProcess::from_ident(&name.node),
                    _ => None,
                };
                let spec = match process {
                    Some(p) => p.setting(field_name),
                    None => BuiltinProcess::ALL
                        .iter()
                        .find_map(|p| p.setting(field_name)),
                };
                match spec {
                    Some(spec) => match spec.kind {
                        SettingKind::NonNegativeLength | SettingKind::PositiveLength => {
                            Type::length()
                        }
                        SettingKind::WholeCount { .. } => Type::count(),
                        SettingKind::UnitInterval | SettingKind::StiffnessExponent => {
                            Type::dimensionless()
                        }
                    },
                    None => {
                        self.error_code(
                            process
                                .map(|p| unknown_setting_message(p, field_name))
                                .unwrap_or_else(|| {
                                    format!("unknown process setting `{field_name}`")
                                }),
                            span,
                            "E0700",
                        );
                        Type::Error
                    }
                }
            }
            Type::Spring | Type::KnownSpring(_) => {
                match crate::spring::property_dimension(field_name).filter(|_| match base_ty {
                    Type::KnownSpring(family) => family.has_property(field_name),
                    _ => true,
                }) {
                    Some(dim) => Type::Scalar(dim),
                    None => {
                        self.error_code(
                            format!("a spring has no field `{field_name}`"),
                            span,
                            "E0121",
                        );
                        Type::Error
                    }
                }
            }
            // A dovetail's two features and its sizes.
            Type::Dovetail => match field_name {
                "tail" | "socket" => Type::Solid,
                "neck" | "tip" | "depth" | "height" | "fit" | "ledge" | "root_radius"
                | "root_width" => Type::length(),
                "angle" => Type::angle(),
                _ => {
                    self.error_code(
                        format!(
                            "a dovetail has no field `{field_name}` (its features are `tail` and \
                             `socket`; its sizes `neck`, `tip`, `depth`, `height`, `angle`, \
                             `fit`, `ledge`, `root_radius`, `root_width`)"
                        ),
                        span,
                        "E0793",
                    );
                    Type::Error
                }
            },
            // A retained joint's features and attachment dimensions (W5).
            Type::Joint => match field_name {
                "ball" | "socket" | "pin" | "barrel" | "peg" | "lock" | "tongue" | "seat"
                | "slot" => Type::Solid,
                "mover_top" | "receiver_bottom" | "receiver_width" | "receiver_length" => {
                    Type::length()
                }
                _ => {
                    self.error_code(
                        format!(
                            "a joint has no field `{field_name}` (a ball joint has `ball` and \
                             `socket`, a hinge `pin` and `barrel`, a tongue `tongue`, `seat` and \
                             `slot`; all have `mover_top`, `receiver_bottom` and \
                             `receiver_width`)"
                        ),
                        span,
                        "E0724",
                    );
                    Type::Error
                }
            },
            // A symbolic named face/axis on a solid/part (`body.inner`,
            // `body.axis`). These are construction-history names resolved
            // pre-kernel; any name is accepted here and typed as an opaque Face.
            Type::Solid | Type::Part | Type::Face => Type::Face,
            // `part.<dimension>` reads a named nominal dimension off a standard
            // part as a `Length` (all norm dimensions are mm lengths). The
            // specific name is validated against the cited tables in the evaluator.
            Type::StandardPart => Type::length(),
            // A struct value's field (W7 B6): its DECLARED type (`seat.d` is the
            // `Length` of `struct Seat { d: Length }`); an undeclared field is `E0121`.
            Type::Struct(name) => match self
                .structs
                .get(name)
                .and_then(|d| d.fields.get(field_name))
            {
                Some((ty, _)) => ty.clone(),
                None => {
                    let fields = self
                        .structs
                        .get(name)
                        .map(|d| d.order.join(", "))
                        .unwrap_or_default();
                    self.error_code(
                        format!(
                            "struct `{}` has no field `{}` (its fields: {})",
                            crate::eval::unmangle_name(name),
                            field_name,
                            if fields.is_empty() {
                                "none"
                            } else {
                                fields.as_str()
                            }
                        ),
                        span,
                        "E0121",
                    );
                    Type::Error
                }
            },
            other => {
                self.error(
                    format!("cannot access a field of `{}`", other.display()),
                    span,
                );
                Type::Error
            }
        }
    }

    fn infer_struct_lit(
        &mut self,
        name: &str,
        name_span: Span,
        fields: &[FieldInit],
        _span: Span,
        scope: &mut Scope,
    ) -> Type {
        // W2: `fdm { infill: 1.0 }` — a process SETTINGS literal (a built-in process
        // ident is never a struct name), the value of `part.process = …`.
        if is_process(name) {
            self.check_settings(name, fields, scope);
            return Type::ProcessSettings;
        }
        // Type each provided field value first (always, so internal errors in a
        // field expression are reported even if the struct is unknown).
        let mut provided: BTreeMap<String, (Type, Span)> = BTreeMap::new();
        for fi in fields {
            let vt = self.infer_expr(&fi.value, scope);
            if provided.contains_key(&fi.name.node) {
                self.error(
                    format!("field `{}` set more than once", fi.name.node),
                    fi.name.span,
                );
            }
            provided.insert(fi.name.node.clone(), (vt, fi.value.span()));
        }

        let def = match self.structs.get(name).cloned() {
            Some(d) => d,
            None => {
                self.error(format!("unknown struct `{}`", name), name_span);
                return Type::Error;
            }
        };

        // Missing fields (in declaration order, deterministic).
        for fname in &def.order {
            if !provided.contains_key(fname) {
                self.error_with_label(
                    format!("missing field `{}` in `{}` literal", fname, name),
                    name_span,
                    Label::new(def.span, format!("`{}` declared here", name)),
                );
            }
        }

        // Extra / mistyped fields.
        for (fname, (vt, vspan)) in &provided {
            match def.fields.get(fname) {
                None => {
                    self.error(format!("`{}` has no field `{}`", name, fname), *vspan);
                }
                Some((decl_ty, _)) => {
                    if !vt.assignable_to(decl_ty) {
                        self.error(
                            format!(
                                "field `{}` of `{}` expects `{}`, found `{}`",
                                fname,
                                name,
                                decl_ty.display(),
                                vt.display()
                            ),
                            *vspan,
                        );
                    }
                }
            }
        }

        Type::Struct(name.to_string())
    }

    fn infer_call(&mut self, callee: &Expr, args: &[Arg], span: Span, scope: &mut Scope) -> Type {
        // A call into an imported module: `drivetrain::gear(...)`. Cross-module
        // resolution is the loader's job; here we type the arguments (for their
        // own errors), validate the module alias is imported, and type the result
        // opaquely.
        if let Expr::Path { module, .. } = callee {
            for a in args {
                let _ = self.infer_expr(&a.value, scope);
            }
            if !self.imports.contains(&module.node) {
                self.error(
                    format!(
                        "unknown module `{}` (did you forget to `import` it?)",
                        module.node
                    ),
                    module.span,
                );
            }
            return Type::Error;
        }

        // Otherwise the callee is a bare identifier (a fn, a builtin, or a reserved
        // contract form). Anything else is not callable.
        let name = match callee {
            Expr::Ident { name, .. } => name.clone(),
            other => {
                let _ = self.infer_expr(callee, scope);
                self.error("expression is not callable", other.span());
                for a in args {
                    let _ = self.infer_expr(&a.value, scope);
                }
                return Type::Error;
            }
        };

        // `len(list) -> Count`. The builtin wins over any user `fn len` (mirrors
        // eval's `is_builtin`, which makes `len` win at the call site). We
        // intercept it HERE — ahead of the user-fn lookup AND the generic builtin
        // lookup — so the two phases agree that the builtin wins. `len`'s param is
        // `[T]` for any `T`, which the fixed `Builtin` table can't express, so it
        // is handled inline. The single argument is inferred EXACTLY ONCE.
        if name == "len" {
            let arg_ty = args.first().map(|a| self.infer_expr(&a.value, scope));
            // Type any further args (for their own diagnostics) without re-walking
            // the first.
            for a in args.iter().skip(1) {
                let _ = self.infer_expr(&a.value, scope);
            }
            if args.len() != 1 || args.iter().any(|a| a.is_named()) {
                self.error_code(
                    "`len` takes exactly one positional list argument",
                    span,
                    "E0118",
                );
            }
            match &arg_ty {
                Some(Type::List(_)) | Some(Type::Error) | None => {}
                Some(t) => self.error_code(
                    format!("`len` expects a list, found `{}`", t.display()),
                    span,
                    "E0118",
                ),
            }
            return Type::count();
        }

        // `concat(xs, ys, …) -> [T]` (W4b): list concatenation. Like `len` its
        // parameters are `[T]` for any `T`, which the fixed table cannot express, so it
        // is checked inline (and wins over a user `fn concat`).
        if name == "concat" {
            return self.check_concat(args, span, scope);
        }

        // FEM load cases (W4b): `fixture` / `force` / `load_case` and the obligation
        // metrics `safety_factor` / `max_deflection` (see `check_fem_builtin`).
        // (`contact` / `tied` / `joint_gap` came later: a user function of that name
        // wins, like the other yielding builtins.)
        let user_fem =
            is_yielding_builtin(&name) && !self.in_imported_module && self.fns.contains_key(&name);
        if is_fem_builtin(&name) && !user_fem {
            return self.check_fem_builtin(&name, args, span, scope);
        }

        // Rides (W6b): `tensioner(points, direction, lo, hi [, idler]) -> Tensioner`,
        // `wheel(part, center, axis, pitch_radius) -> Wheel`.
        if name == "tensioner" {
            return self.check_tensioner(args, span, scope);
        }
        if name == "wheel" {
            return self.check_wheel(args, span, scope);
        }
        // `drop_in(direction) -> RideAssembly`, `thread_from(entry [, direction])`.
        if name == "drop_in" || name == "thread_from" {
            return self.check_ride_assembly(&name, args, span, scope);
        }

        // `shell(solid, open_faces, thickness) -> Solid` (Pillar 2 Phase 1). Its
        // second parameter is OVERLOADED — a single `FaceSet` (`b.face_top`) OR a
        // `[FaceSet]` (`[b.face_top, b.face_xmin]`), the single form being sugar for a
        // one-element list. The fixed `Builtin` table can't express that union, so it
        // is checked inline like `len`. The §3 tag resolution, the zero-match (E0434),
        // degenerate-thickness (E0437) and open-set (E0438) checks all fire at
        // geometry lowering — typeck only validates the argument SHAPES.
        if name == "shell" {
            return self.check_shell(&name, args, span, scope);
        }

        // `fillet_profile(profile, radius | [radius, …]) -> Profile`: the radius slot
        // is OVERLOADED — one `Length` for every sharp corner, or a `[Length]` with one
        // radius per corner. Checked inline like `shell`; the sign / arity / fit checks
        // are the evaluator's E0488.
        if name == "fillet_profile" {
            return self.check_fillet_profile(&name, args, span, scope);
        }

        // The mechanism-assembly forms (`screw`, `pivot`, …) and `reference` came later
        // than the user programs that may already define functions with those names: a
        // user function of that name wins — in the module that declares it (the entry:
        // an imported module's functions are mangled), never inside an imported one.
        if is_yielding_builtin(&name) && !self.in_imported_module {
            if let Some(sig) = self.fns.get(&name).cloned() {
                self.check_call_args(&name, &sig.params, args, span, scope);
                return sig.ret;
            }
        }

        // `text_profile` / `text_width`: their options go by name.
        if crate::text::call::is_text_call(&name) {
            return self.check_text_call(&name, args, span, scope);
        }

        // `turning(part [, part]) -> Turning`: which operand(s) of a `screw` turn.
        if name == "turning" {
            return self.check_turning(args, span, scope);
        }

        // Reserved contract forms get bespoke handling.
        if is_reserved_callee(&name) {
            return self.check_reserved(&name, args, span, scope);
        }

        // Standard-part builders take a norm DESIGNATION as bare tokens.
        if is_standard_builder(&name) {
            return self.check_standard_builder(&name, args, span, scope);
        }

        // `dovetail_joint(neck, depth, height [, angle [, hold [, fit]]])` -> Dovetail, and
        // its lap variant `lap_dovetail(… [, supported])`.
        if name == "dovetail_joint" || name == "lap_dovetail" {
            return self.check_dovetail_builder(&name, args, span, scope);
        }

        // Retained-joint builders take a bare STYLE ident (`keyed` / `snap` / …).
        if is_joint_builder(&name) {
            return self.check_joint_builder(&name, args, span, scope);
        }

        // User function? (Never the entry's function of a yielding builtin's name inside
        // an imported module: there the builtin stands, above.)
        if let Some(sig) = self
            .fns
            .get(&name)
            .filter(|_| !(is_yielding_builtin(&name) && self.in_imported_module))
            .cloned()
        {
            self.check_call_args(&name, &sig.params, args, span, scope);
            return sig.ret;
        }

        // Built-in library function?
        if let Some(b) = builtin(&name) {
            // Infer every argument ONCE, then let an OVERLOADED / dimension-polymorphic
            // builtin pick its signature from the inferred types (`revolve`'s profile
            // form, `point_path`'s fixed vs per-point `up`, `min`/`max`/`hypot`'s shared
            // dimension) before the shared arity / per-argument checks run.
            let inferred = self.infer_builtin_arg_types(args, scope);
            let b = resolve_overload(&name, &inferred, b);
            let arg_types = self.check_builtin_args(&name, &b, args, inferred, span, scope);
            if name == "label" {
                self.check_label_args(args, &arg_types);
            }
            // `sqrt` is dimension-polymorphic (`sqrt(Area) -> Length`): its result
            // halves the argument's exponents. Any other arity/argument shape keeps
            // the table's `Dimensionless` (the argument error already fired).
            if name == "sqrt" {
                if let [Type::Scalar(d)] = arg_types.as_slice() {
                    if let Some(root) = d.sqrt() {
                        return Type::Scalar(root);
                    }
                }
            }
            return b.ret;
        }

        // Unknown callee: still type the args so their internal errors surface.
        for a in args {
            let _ = self.infer_expr(&a.value, scope);
        }
        self.error(format!("unknown function `{}`", name), callee.span());
        Type::Error
    }

    /// Type-check `shell(solid, open_faces, thickness) -> Solid`, whose second
    /// parameter is OVERLOADED: a single `FaceSet` OR a `[FaceSet]` (the single form
    /// is sugar for a one-element list). Every argument is typed (so its own errors
    /// surface); the result is always `Solid`. Named arguments are rejected (`shell`
    /// is positional, like every other builtin). The deeper semantic checks (tag
    /// resolution, thickness fit, open-set non-emptiness) are LOWERING-time E-codes.
    fn check_shell(&mut self, name: &str, args: &[Arg], span: Span, scope: &mut Scope) -> Type {
        let arg_types: Vec<(Type, Span)> = args
            .iter()
            .map(|a| (self.infer_expr(&a.value, scope), a.value.span()))
            .collect();
        if args.iter().any(|a| a.is_named()) {
            self.error(format!("`{}` does not take named arguments", name), span);
        }
        if args.len() != 3 {
            self.error(
                format!(
                    "`{}` takes 3 arguments (solid, open faces, thickness), but {} were given",
                    name,
                    args.len()
                ),
                span,
            );
            return Type::Solid;
        }
        // arg 0: the solid to hollow.
        let (t0, s0) = &arg_types[0];
        if !t0.assignable_to(&Type::Solid) {
            self.error(
                format!(
                    "argument 1 of `{}` must be a `Solid`, found `{}`",
                    name,
                    t0.display()
                ),
                *s0,
            );
        }
        // arg 1: a `FaceSet` or a `[FaceSet]` (the open faces).
        let (t1, s1) = &arg_types[1];
        let open_ok = matches!(t1, Type::FaceSet | Type::Error)
            || matches!(t1, Type::List(inner) if matches!(inner.as_ref(), Type::FaceSet | Type::Error));
        if !open_ok {
            self.error(
                format!(
                    "argument 2 of `{}` must be a face set (a `.face_*`) or a list of them, \
                     found `{}`",
                    name,
                    t1.display()
                ),
                *s1,
            );
        }
        // arg 2: the wall thickness (a Length).
        let (t2, s2) = &arg_types[2];
        if !t2.assignable_to(&Type::length()) {
            self.error(
                format!(
                    "argument 3 of `{}` must be a `Length` (the wall thickness), found `{}`",
                    name,
                    t2.display()
                ),
                *s2,
            );
        }
        Type::Solid
    }

    /// Type-check `fillet_profile(profile, radius | [radius, …]) -> Profile`. Every
    /// argument is typed (so its own errors surface); the result is always `Profile`.
    fn check_fillet_profile(
        &mut self,
        name: &str,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> Type {
        let arg_types: Vec<(Type, Span)> = args
            .iter()
            .map(|a| (self.infer_expr(&a.value, scope), a.value.span()))
            .collect();
        if args.iter().any(|a| a.is_named()) {
            self.error(format!("`{}` does not take named arguments", name), span);
        }
        if args.len() != 2 {
            self.error(
                format!(
                    "`{}` takes 2 arguments (profile, radius or [radius, …]), but {} were given",
                    name,
                    args.len()
                ),
                span,
            );
            return Type::Profile;
        }
        let (t0, s0) = &arg_types[0];
        if !t0.assignable_to(&Type::Profile) {
            self.error(
                format!(
                    "argument 1 of `{}` must be a `Profile`, found `{}`",
                    name,
                    t0.display()
                ),
                *s0,
            );
        }
        let (t1, s1) = &arg_types[1];
        let radius_ok = t1.assignable_to(&Type::length())
            || matches!(t1, Type::List(inner) if inner.assignable_to(&Type::length()));
        if !radius_ok {
            self.error(
                format!(
                    "argument 2 of `{}` must be a `Length` radius or a `[Length]` list (one \
                     per corner), found `{}`",
                    name,
                    t1.display()
                ),
                *s1,
            );
        }
        Type::Profile
    }

    /// Check a call against a USER function's parameter specs, supporting POSITIONAL
    /// and NAMED arguments with DEFAULTS filling the omitted ones. Always types
    /// every argument (even on an error) so each argument's own diagnostics fire.
    ///
    /// Rules:
    ///  - positional args bind to parameters by position, left to right;
    ///  - a named arg `p: e` binds to the parameter named `p` (must exist; may not
    ///    duplicate a position already filled, and may not repeat);
    ///  - a positional arg may not follow a named arg (keeps binding unambiguous);
    ///  - every parameter must end up bound, either by an argument or its default.
    fn check_call_args(
        &mut self,
        name: &str,
        params: &[ParamSpec],
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) {
        // Type every argument value up front (deterministic, source order).
        let arg_types: Vec<(Type, Span)> = args
            .iter()
            .map(|a| (self.infer_expr(&a.value, scope), a.value.span()))
            .collect();

        // bound[i] = whether parameter i has been supplied by an argument.
        let mut bound = vec![false; params.len()];
        let mut seen_named = false;

        for (arg, (at, aspan)) in args.iter().zip(&arg_types) {
            match &arg.name {
                None => {
                    if seen_named {
                        self.error(
                            "a positional argument cannot follow a named argument",
                            *aspan,
                        );
                        continue;
                    }
                    // Bind to the next unfilled position (a module context parameter
                    // is set by name only, never by position).
                    match bound.iter().zip(params).position(|(b, p)| !b && !p.context) {
                        Some(i) => {
                            bound[i] = true;
                            self.check_arg_type(name, &params[i], at, *aspan);
                        }
                        None => {
                            let ctx: Vec<&str> = params
                                .iter()
                                .filter(|p| p.context)
                                .map(|p| p.name.as_str())
                                .collect();
                            let hint = match ctx.first() {
                                Some(k) => {
                                    format!(" (its context `{k}` is set by name only: `{k}: …`)")
                                }
                                None => String::new(),
                            };
                            self.error(
                                format!(
                                    "`{}` takes {} argument(s), but more were given{hint}",
                                    name,
                                    params.iter().filter(|p| !p.context).count()
                                ),
                                *aspan,
                            );
                        }
                    }
                }
                Some(arg_name) => {
                    seen_named = true;
                    match params.iter().position(|p| p.name == arg_name.node) {
                        Some(i) => {
                            if bound[i] {
                                self.error(
                                    format!("argument `{}` is given more than once", arg_name.node),
                                    arg_name.span,
                                );
                            } else {
                                bound[i] = true;
                                self.check_arg_type(name, &params[i], at, *aspan);
                            }
                        }
                        None => {
                            self.error(
                                format!("`{}` has no parameter `{}`", name, arg_name.node),
                                arg_name.span,
                            );
                        }
                    }
                }
            }
        }

        // Every unbound parameter must have a default; otherwise it is missing.
        let missing: Vec<&str> = params
            .iter()
            .zip(&bound)
            .filter(|(p, &b)| !b && !p.has_default)
            .map(|(p, _)| p.name.as_str())
            .collect();
        if !missing.is_empty() {
            self.error(
                format!("`{}` is missing argument(s): {}", name, missing.join(", ")),
                span,
            );
        }
    }

    /// Check one bound argument's type against its parameter (skipping a named
    /// designation token mismatch is not relevant here — user params are typed).
    fn check_arg_type(&mut self, fn_name: &str, param: &ParamSpec, at: &Type, span: Span) {
        if !at.assignable_to(&param.ty) {
            self.error(
                format!(
                    "argument `{}` of `{}` expects `{}`, found `{}`",
                    param.name,
                    fn_name,
                    param.ty.display(),
                    at.display()
                ),
                span,
            );
        }
    }

    /// Check a call against a BUILTIN's fixed (optionally variadic) positional
    /// signature. Builtins take positional args only; a named argument to a
    /// builtin is an error.
    /// Returns the inferred argument types (a spread argument as that of its list, `Type::Error`
    /// where that is none).
    /// Infer a builtin call's argument types (each argument exactly once), for
    /// [`Self::check_builtin_args`]. A spread argument is NOT typed here — see below.
    fn infer_builtin_arg_types(&mut self, args: &[Arg], scope: &mut Scope) -> Vec<(Type, Span)> {
        args.iter()
            .map(|a| match &a.value {
                // A spread is typed by the dedicated loop in `check_builtin_args`, NOT
                // here. Mapping it to `Type::Error` keeps the generic per-index loop
                // silent (`Error.assignable_to` is always true) AND avoids the defensive
                // `Expr::Spread` arm in `infer_expr` firing a second E0119 for a
                // legitimate in-arg spread. WITHOUT this, the per-index loop would
                // compute `List(Solid).assignable_to(Solid)` → false → a spurious
                // "expects `Solid`, found `[Solid]`" on every `assembly(..gears)`.
                Expr::Spread { span, .. } => (Type::Error, *span),
                _ => (self.infer_expr(&a.value, scope), a.value.span()),
            })
            .collect()
    }

    fn check_builtin_args(
        &mut self,
        name: &str,
        b: &Builtin,
        args: &[Arg],
        arg_types: Vec<(Type, Span)>,
        span: Span,
        scope: &mut Scope,
    ) -> Vec<Type> {
        for a in args {
            if let Some(n) = &a.name {
                self.error(
                    format!("built-in `{}` does not take named arguments", name),
                    n.span,
                );
            }
        }

        // Spread checking — the ONLY place a spread is typed. `arg_types` above
        // already mapped each spread to `Type::Error` (so the generic per-index loop
        // ignores it); here we do the real variadic-element check, inferring the
        // spread's BODY (the list) so the defensive `Expr::Spread` arm is never hit.
        let mut lists: BTreeMap<usize, Type> = BTreeMap::new();
        for (i, a) in args.iter().enumerate() {
            if let Expr::Spread { list, span } = &a.value {
                if b.variadic_min.is_none() {
                    self.error_code(
                        "`..` spread is only valid for a variadic builtin",
                        *span,
                        "E0119",
                    );
                    continue;
                }
                match self.infer_expr(list, scope) {
                    Type::List(e) => {
                        if let Some(param) = b.params.last() {
                            if !e.assignable_to(param) && !matches!(*e, Type::Error) {
                                self.error_code(
                                    format!(
                                        "spread element `{}` not assignable to variadic param `{}`",
                                        e.display(),
                                        param.display()
                                    ),
                                    *span,
                                    "E0119",
                                );
                            }
                        }
                        lists.insert(i, Type::List(e));
                    }
                    Type::Error => {}
                    other => self.error_code(
                        format!("`..` can only spread a list, found `{}`", other.display()),
                        *span,
                        "E0119",
                    ),
                }
            }
        }

        let arity_ok = match (b.variadic_min, b.required) {
            (Some(min), _) => args.len() >= min,
            (None, Some(req)) => (req..=b.params.len()).contains(&args.len()),
            (None, None) => args.len() == b.params.len(),
        };
        if !arity_ok {
            let want = match (b.variadic_min, b.required) {
                (Some(min), _) => format!("at least {}", min),
                (None, Some(req)) => format!("{} or {}", req, b.params.len()),
                (None, None) => b.params.len().to_string(),
            };
            self.error(
                format!(
                    "`{}` takes {} argument(s), found {}",
                    name,
                    want,
                    args.len()
                ),
                span,
            );
        }

        for (i, (at, aspan)) in arg_types.iter().enumerate() {
            let expected = if i < b.params.len() {
                &b.params[i]
            } else if b.variadic_min.is_some() {
                match b.params.last() {
                    Some(t) => t,
                    None => continue,
                }
            } else {
                continue;
            };
            // `hypot`/`min`/`max` take two numbers of ANY one dimension: a
            // non-number names that (the shared-dimension rule is the resolved
            // signature's ordinary per-argument check).
            if matches!(name, "hypot" | "min" | "max")
                && !matches!(at, Type::Scalar(_) | Type::Error)
            {
                self.error(
                    format!(
                        "argument {} of `{}` expects a number (both arguments share one \
                         dimension), found `{}`",
                        i + 1,
                        name,
                        at.display()
                    ),
                    *aspan,
                );
                continue;
            }
            // `rack_along`'s pitch point is `(x, y)` or `(x, y, z)` (z: along the tangent).
            if name == "rack_along" && i == 4 && *at == point3_type() {
                continue;
            }
            // `sqrt` accepts ANY dimension with a square root (`Area`, `mm⁴`, a
            // scalar), not just the table's `Dimensionless`.
            if name == "sqrt" {
                let ok = match at {
                    Type::Scalar(d) => d.sqrt().is_some(),
                    other => other.assignable_to(expected),
                };
                if !ok {
                    self.error(
                        format!(
                            "argument {} of `sqrt` expects `Dimensionless` or a dimension with \
                             a square root (e.g. `Area`), found `{}`",
                            i + 1,
                            at.display()
                        ),
                        *aspan,
                    );
                }
                continue;
            }
            if !at.assignable_to(expected) {
                self.error(
                    format!(
                        "argument {} of `{}` expects `{}`, found `{}`",
                        i + 1,
                        name,
                        expected.display(),
                        at.display()
                    ),
                    *aspan,
                );
            }
        }
        let types = arg_types.into_iter().enumerate();
        types
            .map(|(i, (t, _))| lists.remove(&i).unwrap_or(t))
            .collect()
    }

    /// Handle the reserved contract forms: `require`, `ensure`, `obligation`,
    /// `provide`, `connect`, `bolt`. They type-check their arguments for internal
    /// consistency and basic shape; their deeper semantics run over the IR in
    /// later phases. All take POSITIONAL arguments. All return `Unit`.
    fn check_reserved(&mut self, name: &str, args: &[Arg], span: Span, scope: &mut Scope) -> Type {
        for a in args {
            if let Some(n) = &a.name {
                self.error(format!("`{}` does not take named arguments", name), n.span);
            }
        }
        let arg_types: Vec<(Type, Span)> = args
            .iter()
            .map(|a| (self.infer_expr(&a.value, scope), a.value.span()))
            .collect();

        match name {
            "require" | "ensure" => {
                self.expect_arity(name, 1, &arg_types, span);
                if let Some((t, s)) = arg_types.first() {
                    self.expect_bool(name, t, *s);
                }
            }
            "obligation" => {
                self.expect_arity(name, 2, &arg_types, span);
                if let Some((t, s)) = arg_types.first() {
                    self.expect_bool(name, t, *s);
                }
                if let Some((t, s)) = arg_types.get(1) {
                    if !matches!(t, Type::Target | Type::Error) {
                        self.error(
                            format!(
                                "second argument of `obligation` must be a process, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
            }
            "provide" => {
                if arg_types.len() != 2 && arg_types.len() != 3 {
                    self.error(
                        format!(
                            "`provide` takes 2 or 3 arguments (the optional 3rd is a locator \
                             solid), found {}",
                            arg_types.len()
                        ),
                        span,
                    );
                }
                // The optional 3rd argument is the LOCATOR: a solid whose construction
                // frame is the interface's mate frame (located interfaces).
                if let Some((t, s)) = arg_types.get(2) {
                    if !matches!(t, Type::Solid | Type::Error) {
                        self.error(
                            format!(
                                "the 3rd argument of `provide` (the locator) must be a `Solid`, \
                                 found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
                if let Some((t, s)) = arg_types.first() {
                    if !matches!(t, Type::Face | Type::Error) {
                        self.error(
                            format!(
                                "first argument of `provide` must be a named face, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
                if let Some((t, s)) = arg_types.get(1) {
                    if !matches!(t, Type::Struct(_) | Type::Error) {
                        self.error(
                            format!(
                                "second argument of `provide` must be an interface signature, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
            }
            "connect" => {
                if arg_types.len() != 2 && arg_types.len() != 3 {
                    self.error(
                        format!(
                            "`connect` takes 2 or 3 arguments (the optional 3rd is a gear-mesh \
                             center distance), found {}",
                            arg_types.len()
                        ),
                        span,
                    );
                }
                // The two operands are provided interfaces.
                for (t, s) in arg_types.iter().take(2) {
                    if !matches!(t, Type::Face | Type::Error) {
                        self.error(
                            format!(
                                "`connect` operands must be provided interfaces, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
                // The optional 3rd argument is an explicit center distance — a
                // LENGTH specifically. A bare scalar of any other dimension (an
                // Angle, a Count) would be consumed verbatim as millimetres and
                // silently mis-place the gear, so reject every non-Length here.
                if let Some((t, s)) = arg_types.get(2) {
                    if !matches!(t, Type::Scalar(Dimension::Length) | Type::Error) {
                        self.error(
                            format!(
                                "the 3rd argument of `connect` (center distance) must be a length, \
                                 found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
            }
            "bolt" => {
                if !(3..=4).contains(&arg_types.len()) {
                    self.error(
                        format!("`bolt` takes 3 or 4 arguments, found {}", arg_types.len()),
                        span,
                    );
                }
                if let Some((t, s)) = arg_types.get(3) {
                    if !matches!(t, Type::StandardPart | Type::Error) {
                        self.error(
                            "fourth argument of `bolt` must be a plain washer".to_string(),
                            *s,
                        );
                    }
                }
                for (t, s) in arg_types.iter().take(2) {
                    if !matches!(t, Type::Face | Type::Error) {
                        self.error(
                            format!(
                                "`bolt` operands must be provided interfaces, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
                if let Some((t, s)) = arg_types.get(2) {
                    if !matches!(t, Type::StandardPart | Type::Error) {
                        self.error(
                            format!(
                                "third argument of `bolt` must be a norm fastener (a standard part), found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
            }
            "panel_mount" => {
                // `panel_mount(hole, part)` or `panel_mount(hole, part, nut)`: the optional
                // 3rd argument is the part's own panel NUT — a nut standard part
                // (`hex_nut(M…)`) or a custom nut `Solid` (E0505 otherwise).
                if !(2..=3).contains(&arg_types.len()) {
                    self.error(
                        format!(
                            "`panel_mount` takes 2 or 3 argument(s) (hole, part[, nut]), found {}",
                            arg_types.len()
                        ),
                        span,
                    );
                }
                for (t, s) in arg_types.iter().take(2) {
                    if !matches!(t, Type::Face | Type::Error) {
                        self.error(
                            format!(
                                "`panel_mount` operands must be provided interfaces, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
                if let Some((t, s)) = arg_types.get(2) {
                    // A `Part` (a solid carrying a `.process`) is allowed; eval rejects
                    // a composite assembly part.
                    if !matches!(
                        t,
                        Type::StandardPart | Type::Solid | Type::Part | Type::Error
                    ) {
                        self.error_code(
                            format!(
                                "third argument of `panel_mount` must be the part's panel nut — a \
                                 nut standard part (`hex_nut(M…)`) or a nut `Solid` — found `{}`",
                                t.display()
                            ),
                            *s,
                            "E0505",
                        );
                    }
                }
            }
            "screw" => {
                // `screw(hole, thread [, turning(…)])`: the two PLACED printed-thread features
                // (traced and validated at eval, E0770–E0772), then which part turns.
                if !matches!(arg_types.len(), 2 | 3) {
                    self.error_code(
                        format!(
                            "`screw` takes 2 or 3 arguments (the placed `printed_thread_hole` \
                             cutter, then the placed `printed_thread`[, `turning(…)`]), found {}",
                            arg_types.len()
                        ),
                        span,
                        "E0770",
                    );
                }
                if let Some((t, s)) = arg_types.get(2) {
                    if !matches!(t, Type::Turning | Type::Error) {
                        self.error_code(
                            format!(
                                "the third argument of `screw` says which part turns \
                                 (`turning(hole)`, `turning(hole, thread)`), found `{}`",
                                t.display()
                            ),
                            *s,
                            "E0770",
                        );
                    }
                }
                for (t, s) in arg_types.iter().take(2) {
                    if !matches!(t, Type::Solid | Type::Part | Type::Error) {
                        self.error_code(
                            format!(
                                "`screw` operands are the placed thread features (solids such as \
                                 `move(printed_thread(6mm, 1mm, 5mm), …)`), found `{}`",
                                t.display()
                            ),
                            *s,
                            "E0770",
                        );
                    }
                }
            }
            "pivot" | "slide" | "rail" | "rest" => {
                // Mechanism joints: two LOCATED provided interfaces, then (pivot: optional)
                // the range `lo, hi` and the optional pose `at` — angles for a pivot,
                // lengths for a slide / rail; a rest takes no numbers.
                let (ok, takes) = match name {
                    "pivot" => (
                        matches!(arg_types.len(), 2 | 4 | 5),
                        "2, 4 or 5 arguments (axle, hub[, lo, hi[, at]])",
                    ),
                    "rest" => (arg_types.len() == 2, "2 arguments (support, part)"),
                    _ => (
                        matches!(arg_types.len(), 4 | 5),
                        "4 or 5 arguments (guide, carriage, lo, hi[, at])",
                    ),
                };
                if !ok {
                    self.error_code(
                        format!("`{name}` takes {takes}, found {}", arg_types.len()),
                        span,
                        "E0773",
                    );
                }
                for (t, s) in arg_types.iter().take(2) {
                    if !matches!(t, Type::Face | Type::Error) {
                        self.error(
                            format!(
                                "`{name}` operands must be provided interfaces, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
                let (want, unit) = if name == "pivot" {
                    (Dimension::Angle, "an angle")
                } else {
                    (Dimension::Length, "a length")
                };
                for (t, s) in arg_types.iter().skip(2) {
                    if !(matches!(t, Type::Error) || *t == Type::Scalar(want)) {
                        self.error_code(
                            format!(
                                "the range and pose of `{name}` are {unit} each, found `{}`",
                                t.display()
                            ),
                            *s,
                            "E0773",
                        );
                    }
                }
            }
            "rail_along" => {
                // `rail_along(track, carriage, path, lo, hi [, at])`: the track solid the
                // path is drawn in, the carriage's LOCATED interface (checked at eval), the
                // path, and arc lengths along it.
                if !matches!(arg_types.len(), 5 | 6) {
                    self.error_code(
                        format!(
                            "`rail_along` takes 5 or 6 arguments (track, carriage, path, lo, \
                             hi[, at]), found {}",
                            arg_types.len()
                        ),
                        span,
                        "E0525",
                    );
                }
                if let Some((t, s)) = arg_types.first() {
                    if !matches!(t, Type::Solid | Type::Part | Type::Error) {
                        self.error_code(
                            format!(
                                "the first argument of `rail_along` is the track solid the path \
                                 is drawn in, found `{}`",
                                t.display()
                            ),
                            *s,
                            "E0525",
                        );
                    }
                }
                if let Some((t, s)) = arg_types.get(1) {
                    if !matches!(t, Type::Face | Type::Error) {
                        self.error(
                            format!(
                                "the carriage of `rail_along` must be a provided interface, \
                                 found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
                if let Some((t, s)) = arg_types.get(2) {
                    if !matches!(t, Type::Path | Type::Error) {
                        self.error_code(
                            format!(
                                "the third argument of `rail_along` is the path the carriage \
                                 travels along, found `{}`",
                                t.display()
                            ),
                            *s,
                            "E0525",
                        );
                    }
                }
                for (t, s) in arg_types.iter().skip(3) {
                    if !(matches!(t, Type::Error) || *t == Type::Scalar(Dimension::Length)) {
                        self.error_code(
                            format!(
                                "the range and pose of `rail_along` are arc lengths along the \
                                 path (a length each), found `{}`",
                                t.display()
                            ),
                            *s,
                            "E0773",
                        );
                    }
                }
            }
            "rack_drive" => {
                // `rack_drive(rack, pinion)`: two solids (resolved at eval).
                self.expect_arity(name, 2, &arg_types, span);
                for (t, s) in arg_types.iter().take(2) {
                    if !matches!(t, Type::Solid | Type::Part | Type::Error) {
                        self.error_code(
                            format!(
                                "`rack_drive(rack, pinion)` takes two solids (the rack, the \
                                 pinion), found `{}`",
                                t.display()
                            ),
                            *s,
                            "E0526",
                        );
                    }
                }
            }
            "glue" | "nest" | "attach" => {
                self.expect_arity(name, 2, &arg_types, span);
                // Both operands are provided (and, checked at eval, LOCATED) interfaces.
                for (t, s) in arg_types.iter().take(2) {
                    if !matches!(t, Type::Face | Type::Error) {
                        self.error(
                            format!(
                                "`{name}` operands must be provided interfaces, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
            }
            "ride" => {
                // `ride(track, path, links, phase [, tensioner] [, wheels] [, assembly])`
                // (W6b): the semantic checks (a CLOSED point path, ≥ 3 distinct links, …)
                // are eval's E0750. The optional arguments come in that order, each at
                // most once.
                if !(4..=7).contains(&arg_types.len()) {
                    self.error_code(
                        format!(
                            "`ride` takes 4 to 7 arguments (track, path, links, phase[, \
                             tensioner][, wheels][, assembly]), found {}",
                            arg_types.len()
                        ),
                        span,
                        "E0750",
                    );
                }
                let wheels = Type::List(Box::new(Type::Wheel));
                let mut rank = 0;
                for (i, (t, s)) in arg_types.iter().enumerate().skip(4) {
                    if matches!(t, Type::Error) {
                        continue;
                    }
                    let r = if t.assignable_to(&Type::Tensioner) {
                        1
                    } else if *t == wheels {
                        2
                    } else if t.assignable_to(&Type::RideAssembly) {
                        3
                    } else {
                        0
                    };
                    if r == 0 || r <= rank {
                        self.error_code(
                            format!(
                                "argument {} of `ride` expects {}, found `{}`",
                                i + 1,
                                "the `Tensioner`, the wheels `[Wheel]` or the `RideAssembly` \
                                 (in that order, each at most once)",
                                t.display()
                            ),
                            *s,
                            "E0750",
                        );
                    }
                    rank = rank.max(r);
                }
                let expected: [(Type, &str); 4] = [
                    (Type::Solid, "the track solid (the path's frame)"),
                    (Type::Path, "the closed point path the joint centres ride"),
                    (
                        Type::List(Box::new(Type::Solid)),
                        "the links `[Solid]` in chain order",
                    ),
                    (Type::length(), "the build phase (an arc length)"),
                ];
                for (i, ((t, s), (want, what))) in arg_types.iter().zip(&expected).enumerate() {
                    let ok = match want {
                        Type::Solid => matches!(t, Type::Solid | Type::Part | Type::Error),
                        Type::List(_) => {
                            matches!(
                                t,
                                Type::List(e) if matches!(**e, Type::Solid | Type::Part | Type::Error)
                            ) || matches!(t, Type::Error)
                        }
                        other => t.assignable_to(other),
                    };
                    if !ok {
                        self.error_code(
                            format!(
                                "argument {} of `ride` ({what}) expects `{}`, found `{}`",
                                i + 1,
                                want.display(),
                                t.display()
                            ),
                            *s,
                            "E0750",
                        );
                    }
                }
            }
            "joint" => {
                // `joint(receiver_feature, mover_feature [, lock])` — the PLACED features
                // of one `ball_joint`/`hinge_joint`/`peg_joint` (W5c: the third is a locked
                // joint's collar; traced and validated at eval, E0723).
                if arg_types.len() != 2 && arg_types.len() != 3 {
                    self.error_code(
                        format!(
                            "`joint` takes 2 arguments (the placed receiver feature, then the \
                             placed mover feature) — or 3 with a locked joint's placed lock \
                             collar — found {}",
                            arg_types.len()
                        ),
                        span,
                        "E0723",
                    );
                }
                for (t, s) in arg_types.iter().take(3) {
                    if !matches!(t, Type::Solid | Type::Part | Type::Error) {
                        self.error_code(
                            format!(
                                "`joint` operands are the placed joint FEATURES (solids such as \
                                 `move(j.socket, …)`), found `{}`",
                                t.display()
                            ),
                            *s,
                            "E0723",
                        );
                    }
                }
            }
            "bayonet" => {
                self.expect_arity(name, 3, &arg_types, span);
                // The two operands are provided interfaces (like `connect`/`bolt`).
                for (t, s) in arg_types.iter().take(2) {
                    if !matches!(t, Type::Face | Type::Error) {
                        self.error(
                            format!(
                                "`bayonet` operands must be provided interfaces, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
                // The 3rd argument is the locking twist — an ANGLE specifically. A
                // Length (or any other dimension) here is a dimension mismatch (a
                // static type error, mirroring revolve's angle slot); the (0, 2π]
                // RANGE guard fires later at eval (a new E-code, like revolve's
                // runtime E0428).
                if let Some((t, s)) = arg_types.get(2) {
                    if !matches!(t, Type::Scalar(Dimension::Angle) | Type::Error) {
                        self.error(
                            format!(
                                "the 3rd argument of `bayonet` (lock angle) must be an angle, \
                                 found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
            }
            _ => unreachable!("is_reserved_callee gate is exhaustive"),
        }
        // `provide(...)` returns the interface it registers (`let seat = provide(...);`),
        // so a face that carries several LOCATED interfaces can name each one.
        if name == "provide" {
            return Type::Face;
        }
        Type::Unit
    }

    /// Type-check a retained-joint builder (W5):
    /// `ball_joint(d, tilt, twist, style [, material [, hold]])` and
    /// `hinge_joint(d, width, lo, hi, style [, material [, hold]])`. The `style` slot
    /// is a BARE ident (`keyed` / `snap` / `snap_repeated`, `E0721`); every other
    /// argument is an ordinary typed expression. Range checks are the evaluator's
    /// (`E0720` / `E0722`). Positional only.
    fn check_dovetail_builder(
        &mut self,
        name: &str,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> Type {
        let lap = name == "lap_dovetail";
        let usage = if lap {
            "lap_dovetail(neck, depth, height [, angle [, hold [, fit]]] [, supported])"
        } else {
            "dovetail_joint(neck, depth, height [, angle [, hold [, fit]]])"
        };
        if args.iter().any(|a| a.is_named()) {
            self.error_code(
                format!("`{name}` takes positional arguments only: {usage}"),
                span,
                "E0793",
            );
        }
        // `lap_dovetail(…, supported)`: a trailing bare word (not a binding).
        let supported = lap
            && args.len() > 3
            && args.last().is_some_and(|a| {
                matches!(&a.value, Expr::Ident { name: n, .. }
                    if n == "supported" && scope.lookup(n).is_none())
            });
        let args = if supported {
            &args[..args.len() - 1]
        } else {
            args
        };
        if !(3..=6).contains(&args.len()) {
            self.error_code(
                format!("`{name}` takes 3 to 6 arguments: {usage}"),
                span,
                "E0793",
            );
        }
        let want = [
            Type::length(),
            Type::length(),
            Type::length(),
            Type::angle(),
            Type::Scalar(crate::units::Dimension::Force),
            Type::length(),
        ];
        for (i, a) in args.iter().enumerate() {
            let t = self.infer_expr(&a.value, scope);
            let Some(w) = want.get(i) else { continue };
            if !t.assignable_to(w) {
                self.error_code(
                    format!(
                        "argument {} of `{name}` must be a `{}`, found `{}` ({usage})",
                        i + 1,
                        w.display(),
                        t.display()
                    ),
                    a.value.span(),
                    "E0793",
                );
            }
        }
        Type::Dovetail
    }

    fn check_joint_builder(
        &mut self,
        name: &str,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> Type {
        let (dims, style_at): (&[Type], usize) = if name == "ball_joint" {
            (&[Type::length(), Type::angle(), Type::angle()], 3)
        } else if name == "peg_joint" {
            (&[Type::length()], 1)
        } else if name == "tongue_joint" {
            (&[Type::length(), Type::length()], 2)
        } else {
            (
                &[Type::length(), Type::length(), Type::angle(), Type::angle()],
                4,
            )
        };
        let usage = if name == "ball_joint" {
            "ball_joint(diameter, tilt, twist, style [, material [, hold [, max_insert]]])"
        } else if name == "peg_joint" {
            "peg_joint(diameter, snap_locked [, material [, hold [, max_insert]]])"
        } else if name == "tongue_joint" {
            "tongue_joint(thickness, plate, snap_locked [, material [, hold [, max_insert]]])"
        } else {
            "hinge_joint(diameter, width, lo, hi, style [, material [, hold [, max_insert]]])"
        };
        if args.iter().any(|a| a.is_named()) {
            self.error_code(
                format!("`{name}` takes positional arguments only: {usage}"),
                span,
                "E0720",
            );
        }
        if args.len() < style_at + 1 || args.len() > style_at + 4 {
            self.error_code(
                format!(
                    "`{name}` takes {} to {} arguments: {usage}",
                    style_at + 1,
                    style_at + 4
                ),
                span,
                "E0720",
            );
        }
        for (i, a) in args.iter().enumerate() {
            if i == style_at {
                // W5c: `snap_locked` (ball joints and pegs; the evaluator rejects it on a
                // hinge and anything else on a peg, E0721).
                let ok = matches!(&a.value, Expr::Ident { name: n, .. }
                    if scope.lookup(n).is_none()
                        && (crate::joint::JointStyle::from_ident(n).is_some() || n == "snap_locked"));
                if !ok {
                    self.error_code(
                        format!(
                            "the joint style must be one of {} (a bare word), found `{}`",
                            crate::joint::STYLE_IDENTS.join(", "),
                            describe_style_arg(&a.value)
                        ),
                        a.value.span(),
                        "E0721",
                    );
                }
                continue;
            }
            let t = self.infer_expr(&a.value, scope);
            let want = if i < style_at {
                dims[i].clone()
            } else if i == style_at + 1 {
                Type::Material
            } else {
                Type::Scalar(crate::units::Dimension::Force)
            };
            if !t.assignable_to(&want) {
                self.error_code(
                    format!(
                        "argument {} of `{name}` must be a `{}`, found `{}` ({usage})",
                        i + 1,
                        want.display(),
                        t.display()
                    ),
                    a.value.span(),
                    "E0720",
                );
            }
        }
        Type::Joint
    }

    /// Type-check a standard-part builder call (`cap_screw` / `hex_nut` / `plain_washer` /
    /// `ball_bearing`). These take a norm DESIGNATION expressed with the existing
    /// token surface (no string literals). The designation arguments are NOT
    /// ordinary expressions (a bare `M8` is not a bound name), so we validate their
    /// SHAPE — an identifier or an integer literal — and check arity, then return
    /// [`Type::StandardPart`]. Designation args are positional only.
    fn check_standard_builder(
        &mut self,
        name: &str,
        args: &[Arg],
        span: Span,
        _scope: &mut Scope,
    ) -> Type {
        for a in args {
            if let Some(n) = &a.name {
                self.error(format!("`{}` does not take named arguments", name), n.span);
            }
            if !is_designation_arg(&a.value) {
                self.error(
                    format!(
                        "argument of `{}` must be a norm designation token (an identifier like `M8` or an integer like `608`), not `{}`",
                        name,
                        describe_arg_shape(&a.value)
                    ),
                    a.value.span(),
                );
            }
        }
        let want = match name {
            "cap_screw" => 2usize,
            "hex_nut" | "plain_washer" | "ball_bearing" => 1usize,
            _ => unreachable!("is_standard_builder gate is exhaustive"),
        };
        if args.len() != want {
            self.error(
                format!(
                    "`{}` takes {} argument(s), found {}",
                    name,
                    want,
                    args.len()
                ),
                span,
            );
        }
        Type::StandardPart
    }

    fn expect_arity(&mut self, name: &str, want: usize, args: &[(Type, Span)], span: Span) {
        if args.len() != want {
            self.error(
                format!(
                    "`{}` takes {} argument(s), found {}",
                    name,
                    want,
                    args.len()
                ),
                span,
            );
        }
    }

    fn expect_bool(&mut self, name: &str, t: &Type, span: Span) {
        if !matches!(t, Type::Bool | Type::Error) {
            self.error(
                format!(
                    "`{}` expects a boolean predicate, found `{}`",
                    name,
                    t.display()
                ),
                span,
            );
        }
    }
}

// ---------------------------------------------------------------------------
// W4b: list concatenation and FEM load cases
// ---------------------------------------------------------------------------

impl Checker {
    /// `concat(xs, ys, …) -> [T]`: two or more positional LIST arguments whose element
    /// types join (the list-literal rule, so `concat([Solid], [Part])` is `[Part]`). A
    /// non-list argument or a wrong arity is `E0118` (the `len` band), elements that do
    /// not join `E0114` (the list-literal band). The evaluator meters fuel per element
    /// and caps the length (`E0497`).
    fn check_concat(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> Type {
        let arg_types: Vec<(Type, Span)> = args
            .iter()
            .map(|a| (self.infer_expr(&a.value, scope), a.value.span()))
            .collect();
        if args.iter().any(|a| a.is_named()) {
            self.error_code("`concat` does not take named arguments", span, "E0118");
        }
        if args.len() < 2 {
            self.error_code(
                format!(
                    "`concat` joins two or more lists (`concat(xs, ys)`), found {} argument{}",
                    args.len(),
                    if args.len() == 1 { "" } else { "s" }
                ),
                span,
                "E0118",
            );
        }
        let mut elem: Option<Type> = None;
        for (i, (t, s)) in arg_types.iter().enumerate() {
            let inner = match t {
                Type::List(inner) => inner.as_ref().clone(),
                Type::Error => Type::Error,
                other => {
                    self.error_code(
                        format!(
                            "argument {} of `concat` must be a list, found `{}`",
                            i + 1,
                            other.display()
                        ),
                        *s,
                        "E0118",
                    );
                    Type::Error
                }
            };
            elem = match elem {
                None => Some(inner),
                Some(prev) => match join(&prev, &inner) {
                    Some(j) => Some(j),
                    None => {
                        self.error_code(
                            format!(
                                "`concat` joins lists of one element type: argument {} is \
                                 `[{}]`, but the lists before it are `[{}]`",
                                i + 1,
                                inner.display(),
                                prev.display()
                            ),
                            *s,
                            "E0114",
                        );
                        Some(Type::Error)
                    }
                },
            };
        }
        match elem {
            Some(Type::Error) | None => Type::Error,
            Some(t) => Type::List(Box::new(t)),
        }
    }

    /// The FEM load-case builtins (positional arguments only; see LANGUAGE.md §9.2):
    ///
    /// - `fixture(region: Solid) -> Fixture`
    /// - `force(region: Solid, (Fx, Fy, Fz): (Force, Force, Force)) -> ForceLoad`
    /// - `load_case(part: Part, fixtures: [Fixture], forces: [ForceLoad]
    ///   [, mesh_size: Length]) -> LoadCase`
    /// - `joint_tension(part: Part, a: Solid, b: Solid, tension: Force
    ///   [, mesh_size: Length]) -> LoadCase` (W7a: a chain tension through two joints)
    /// - `safety_factor(part: Part, case: LoadCase) -> Dimensionless` and
    ///   `max_deflection(part: Part, case: LoadCase) -> Length` — obligation metrics,
    ///   legal only inside `obligation(...)` (the evaluator's `E0313`, like `clearance`).
    ///
    /// Shape errors are `E0100` like every other builtin; the semantic checks (an
    /// assembly as the part, a missing material, no fixture / load, a mismatched part)
    /// are the evaluator's `E08xx`.
    fn check_fem_builtin(
        &mut self,
        name: &str,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> Type {
        let arg_types: Vec<(Type, Span)> = args
            .iter()
            .map(|a| (self.infer_expr(&a.value, scope), a.value.span()))
            .collect();
        if let Some(n) = args.iter().find_map(|a| a.name.as_ref()) {
            self.error(format!("`{name}` does not take named arguments"), n.span);
        }
        let force3 = Type::Tuple(vec![Type::Scalar(Dimension::Force); 3]);
        let list = |t: Type| Type::List(Box::new(t));
        let (params, optional, ret): (Vec<(Type, &str)>, usize, Type) = match name {
            "fixture" => (vec![(Type::Solid, "the region solid")], 0, Type::Fixture),
            "force" => (
                vec![
                    (Type::Solid, "the region solid"),
                    (force3, "the force vector `(Fx, Fy, Fz)`"),
                ],
                0,
                Type::ForceLoad,
            ),
            // `load_case(part, fixtures, forces [, mesh_size] [, joint model])`: a
            // 4-argument call whose last is a joint model skips the mesh size.
            "load_case" if arg_types.len() == 4 && arg_types[3].0 == Type::JointModel => (
                vec![
                    (Type::Part, "the part"),
                    (list(Type::Fixture), "the fixtures `[fixture(…), …]`"),
                    (list(Type::ForceLoad), "the forces `[force(…), …]`"),
                    (Type::JointModel, "the joint model `contact(…)` / `tied()`"),
                ],
                0,
                Type::LoadCase,
            ),
            "load_case" => (
                vec![
                    (Type::Part, "the part"),
                    (list(Type::Fixture), "the fixtures `[fixture(…), …]`"),
                    (list(Type::ForceLoad), "the forces `[force(…), …]`"),
                    (Type::length(), "the mesh size"),
                    (Type::JointModel, "the joint model `contact(…)` / `tied()`"),
                ],
                2,
                Type::LoadCase,
            ),
            "joint_tension" => (
                vec![
                    (Type::Part, "the part"),
                    (Type::Solid, "the held joint feature"),
                    (Type::Solid, "the pulled joint feature"),
                    (Type::Scalar(Dimension::Force), "the chain tension"),
                    (Type::length(), "the mesh size"),
                ],
                1,
                Type::LoadCase,
            ),
            "safety_factor" => (
                vec![(Type::Part, "the part"), (Type::LoadCase, "the load case")],
                0,
                Type::dimensionless(),
            ),
            "joint_gap" => (
                vec![
                    (Type::Part, "the assembly"),
                    (Type::LoadCase, "the load case"),
                ],
                0,
                Type::length(),
            ),
            "contact" => (
                vec![(Type::dimensionless(), "the friction coefficient")],
                1,
                Type::JointModel,
            ),
            "tied" => (Vec::new(), 0, Type::JointModel),
            // `max_deflection`
            _ => (
                vec![(Type::Part, "the part"), (Type::LoadCase, "the load case")],
                0,
                Type::length(),
            ),
        };
        let max = params.len();
        let min = max - optional;
        if arg_types.len() < min || arg_types.len() > max {
            let want = if optional == 0 {
                format!("{max}")
            } else {
                format!("{min} or {max}")
            };
            self.error(
                format!(
                    "`{name}` takes {want} arguments, but {} were given",
                    arg_types.len()
                ),
                span,
            );
            return ret;
        }
        for (i, ((t, s), (expected, what))) in arg_types.iter().zip(&params).enumerate() {
            if !t.assignable_to(expected) {
                self.error(
                    format!(
                        "argument {} of `{name}` ({what}) expects `{}`, found `{}`",
                        i + 1,
                        expected.display(),
                        t.display()
                    ),
                    *s,
                );
            }
        }
        ret
    }
}

impl Checker {
    /// `tensioner(points: [Count], direction: (n, n, n), lo: Length, hi: Length
    /// [, idler: Solid]) -> Tensioner` (W6b). Shape errors are `E0750`; the value checks
    /// (point indices, a zero direction, `lo > hi`) are the evaluator's.
    fn check_tensioner(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> Type {
        let arg_types: Vec<(Type, Span)> = args
            .iter()
            .map(|a| (self.infer_expr(&a.value, scope), a.value.span()))
            .collect();
        if let Some(n) = args.iter().find_map(|a| a.name.as_ref()) {
            self.error(
                "`tensioner` does not take named arguments".to_string(),
                n.span,
            );
        }
        if arg_types.len() != 4 && arg_types.len() != 5 {
            self.error_code(
                format!(
                    "`tensioner` takes 4 or 5 arguments (points, direction, lo, hi[, idler]), \
                     found {}",
                    arg_types.len()
                ),
                span,
                "E0750",
            );
            return Type::Tensioner;
        }
        let unitless = |t: &Type| {
            matches!(t, Type::Error) || matches!(t, Type::Scalar(d) if d.is_scalar_like())
        };
        for (i, (t, s)) in arg_types.iter().enumerate() {
            let (ok, want) = match i {
                0 => (
                    matches!(t, Type::Error) || matches!(t, Type::List(e) if unitless(e)),
                    "the moving path point indices `[Count]`",
                ),
                1 => (
                    matches!(t, Type::Error)
                        || matches!(t, Type::Tuple(xs) if xs.len() == 3 && xs.iter().all(unitless)),
                    "the slide direction `(x, y, z)` (bare numbers)",
                ),
                2 | 3 => (t.assignable_to(&Type::length()), "a travel limit `Length`"),
                _ => (
                    matches!(t, Type::Solid | Type::Part | Type::Error),
                    "the idler part `Solid`",
                ),
            };
            if !ok {
                self.error_code(
                    format!(
                        "argument {} of `tensioner` ({want}) has the wrong type: found `{}`",
                        i + 1,
                        t.display()
                    ),
                    *s,
                    "E0750",
                );
            }
        }
        Type::Tensioner
    }

    /// `wheel(part: Solid, center: (Length, Length, Length), axis: (n, n, n),
    /// pitch_radius: Length) -> Wheel` (W6b). Shape errors are `E0750`.
    fn check_wheel(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> Type {
        let arg_types: Vec<(Type, Span)> = args
            .iter()
            .map(|a| (self.infer_expr(&a.value, scope), a.value.span()))
            .collect();
        if let Some(n) = args.iter().find_map(|a| a.name.as_ref()) {
            self.error("`wheel` does not take named arguments".to_string(), n.span);
        }
        if arg_types.len() != 4 {
            self.error_code(
                format!(
                    "`wheel` takes 4 arguments (part, center, axis, pitch_radius), found {}",
                    arg_types.len()
                ),
                span,
                "E0750",
            );
            return Type::Wheel;
        }
        let unitless = |t: &Type| {
            matches!(t, Type::Error) || matches!(t, Type::Scalar(d) if d.is_scalar_like())
        };
        let length3 = Type::Tuple(vec![Type::length(); 3]);
        for (i, (t, s)) in arg_types.iter().enumerate() {
            let (ok, want) = match i {
                0 => (
                    matches!(t, Type::Solid | Type::Part | Type::Error),
                    "the part that turns `Solid`",
                ),
                1 => (
                    t.assignable_to(&length3),
                    "the axis point `(x, y, z)` (lengths)",
                ),
                2 => (
                    matches!(t, Type::Error)
                        || matches!(t, Type::Tuple(xs) if xs.len() == 3 && xs.iter().all(unitless)),
                    "the axis direction `(x, y, z)` (bare numbers)",
                ),
                _ => (
                    t.assignable_to(&Type::length()),
                    "the pitch radius `Length`",
                ),
            };
            if !ok {
                self.error_code(
                    format!(
                        "argument {} of `wheel` ({want}) has the wrong type: found `{}`",
                        i + 1,
                        t.display()
                    ),
                    *s,
                    "E0750",
                );
            }
        }
        Type::Wheel
    }

    /// `turning(part: Solid [, part: Solid]) -> Turning`: the operand(s) of a `screw` whose
    /// part turns (that they ARE the screw's operands is checked at eval). Shape errors are
    /// `E0770`.
    fn check_turning(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> Type {
        let arg_types: Vec<(Type, Span)> = args
            .iter()
            .map(|a| (self.infer_expr(&a.value, scope), a.value.span()))
            .collect();
        if let Some(n) = args.iter().find_map(|a| a.name.as_ref()) {
            self.error("`turning` does not take named arguments", n.span);
        }
        if !(1..=2).contains(&arg_types.len()) {
            self.error_code(
                format!(
                    "`turning` takes 1 or 2 arguments (the `screw` operand(s) whose part turns), \
                     found {}",
                    arg_types.len()
                ),
                span,
                "E0770",
            );
        }
        for (t, s) in &arg_types {
            if !matches!(t, Type::Solid | Type::Part | Type::Error) {
                self.error_code(
                    format!(
                        "`turning` names a `screw` operand (the placed `printed_thread_hole` \
                         cutter or `printed_thread`), found `{}`",
                        t.display()
                    ),
                    *s,
                    "E0770",
                );
            }
        }
        Type::Turning
    }

    /// `drop_in(direction: (n, n, n)) -> RideAssembly`, `thread_from(entry: Length [,
    /// direction: (n, n, n)]) -> RideAssembly` (W6b). Shape errors are `E0750`.
    fn check_ride_assembly(
        &mut self,
        name: &str,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> Type {
        let arg_types: Vec<(Type, Span)> = args
            .iter()
            .map(|a| (self.infer_expr(&a.value, scope), a.value.span()))
            .collect();
        if let Some(n) = args.iter().find_map(|a| a.name.as_ref()) {
            self.error(format!("`{name}` does not take named arguments"), n.span);
        }
        let thread = name == "thread_from";
        let arity_ok = if thread {
            (1..=2).contains(&arg_types.len())
        } else {
            arg_types.len() == 1
        };
        if !arity_ok {
            self.error_code(
                if thread {
                    format!(
                        "`thread_from` takes 1 or 2 arguments (entry[, direction]), found {}",
                        arg_types.len()
                    )
                } else {
                    format!(
                        "`drop_in` takes 1 argument (direction), found {}",
                        arg_types.len()
                    )
                },
                span,
                "E0750",
            );
            return Type::RideAssembly;
        }
        let unitless = |t: &Type| {
            matches!(t, Type::Error) || matches!(t, Type::Scalar(d) if d.is_scalar_like())
        };
        for (i, (t, s)) in arg_types.iter().enumerate() {
            let (ok, want) = if thread && i == 0 {
                (
                    t.assignable_to(&Type::length()),
                    "the entry station `Length` (an arc length along the path)",
                )
            } else {
                (
                    matches!(t, Type::Error)
                        || matches!(t, Type::Tuple(xs) if xs.len() == 3 && xs.iter().all(unitless)),
                    "the direction `(x, y, z)` (bare numbers)",
                )
            };
            if !ok {
                self.error_code(
                    format!(
                        "argument {} of `{name}` ({want}) has the wrong type: found `{}`",
                        i + 1,
                        t.display()
                    ),
                    *s,
                    "E0750",
                );
            }
        }
        Type::RideAssembly
    }
}

/// Whether `name` is one of the FEM load-case builtins handled by
/// [`Checker::check_fem_builtin`] (and the evaluator's `eval_fem_builtin`).
pub(crate) fn is_fem_builtin(name: &str) -> bool {
    matches!(
        name,
        "fixture"
            | "force"
            | "load_case"
            | "joint_tension"
            | "safety_factor"
            | "max_deflection"
            | "joint_gap"
            | "contact"
            | "tied"
    )
}

// ---------------------------------------------------------------------------
// Lexical scope
// ---------------------------------------------------------------------------

/// A flat local scope. Functions have a single block scope (no nested shadowing
/// blocks), so a `Vec` of bindings — searched most-recent-first — is enough and
/// keeps ordering deterministic.
struct Scope {
    bindings: Vec<(String, Type)>,
}

impl Scope {
    fn new() -> Self {
        Scope {
            bindings: Vec::new(),
        }
    }

    fn bind(&mut self, name: String, ty: Type) {
        self.bindings.push((name, ty));
    }

    fn lookup(&self, name: &str) -> Option<&Type> {
        self.bindings
            .iter()
            .rev()
            .find(|(n, _)| n == name)
            .map(|(_, t)| t)
    }
}

// ---------------------------------------------------------------------------
// Built-in tables
// ---------------------------------------------------------------------------

/// The forms added after user programs existed (the mechanism connectors and
/// `reference`): a user function of the same name takes precedence over them.
pub fn is_yielding_builtin(name: &str) -> bool {
    matches!(
        name,
        "label"
            | "text_profile"
            | "text_width"
            | "line_to"
            | "path_line"
            | "path_turn"
            | "path_bend"
            | "segment_path"
            | "path_point"
            | "arc_through"
            | "outline_profile"
            | "sector_profile"
            | "screw"
            | "turning"
            | "pivot"
            | "slide"
            | "rail"
            | "rail_along"
            | "rack_drive"
            | "rest"
            | "attach"
            | "reference"
            | "compression_spring"
            | "extension_spring"
            | "torsion_spring"
            | "torsion_on"
            | "spring_strip"
            | "disc_spring"
            | "wave_spring"
            | "living_hinge"
            | "flexure_joint"
            | "printed_leaf"
            | "printed_coil"
            | "leaf_between"
            | "spring_fem"
            | "o_ring"
            | "o_ring_gland"
            | "spring_torque"
            | "spring"
            | "spring_rod"
            | "spring_bore"
            | "wire_tensile_strength"
            | "spring_force"
            | "spring_stop"
            | "load"
            | "stop_reaction"
            | "drive_force"
            | "drive_torque"
            | "dovetail_joint"
            | "lap_dovetail"
            | "contact"
            | "tied"
            | "joint_gap"
    )
}

/// Whether `name` is a reserved contract form handled by [`Checker::check_reserved`].
fn is_reserved_callee(name: &str) -> bool {
    matches!(
        name,
        "require"
            | "ensure"
            | "obligation"
            | "provide"
            | "connect"
            | "bolt"
            | "bayonet"
            | "glue"
            | "nest"
            | "panel_mount"
            | "joint"
            | "ride"
            | "screw"
            | "pivot"
            | "slide"
            | "rail"
            | "rail_along"
            | "rack_drive"
            | "rest"
            | "attach"
    )
}

/// The least upper bound of two element/branch types: deterministic, total,
/// preferring the WIDER via `assignable_to`. Returns `None` when the two cannot
/// reconcile (the caller then reports a mismatch). `Error` joins with anything
/// (it suppresses cascades after a prior diagnostic).
fn join(a: &Type, b: &Type) -> Option<Type> {
    if matches!(a, Type::Error) {
        return Some(b.clone());
    }
    if matches!(b, Type::Error) {
        return Some(a.clone());
    }
    if a == b {
        return Some(a.clone());
    }
    if matches!((a, b), (Type::KnownSpring(_), Type::KnownSpring(_))) && a != b {
        return Some(Type::Spring);
    }
    if a.assignable_to(b) {
        return Some(b.clone()); // b is wider (e.g. Part)
    }
    if b.assignable_to(a) {
        return Some(a.clone()); // a is wider
    }
    match (a, b) {
        (Type::List(x), Type::List(y)) => Some(Type::List(Box::new(join(x, y)?))),
        _ => None,
    }
}

/// Whether a user `fn` named `name` would be shadowed by a builtin the evaluator
/// resolves FIRST (`eval_call`: reserved contract forms, standard-part builders,
/// then every builtin) — the call-site resolution the declaration can never win.
fn shadows_builtin(name: &str) -> bool {
    builtin(name).is_some()
        || matches!(
            name,
            "len"
                | "concat"
                | "shell"
                | "fillet_profile"
                | "tensioner"
                | "wheel"
                | "drop_in"
                | "thread_from"
        )
        || is_fem_builtin(name)
        || is_reserved_callee(name)
        || is_standard_builder(name)
        || is_joint_builder(name)
}

/// Whether `name` is a retained-joint builder handled by
/// [`Checker::check_joint_builder`].
fn is_joint_builder(name: &str) -> bool {
    matches!(
        name,
        "ball_joint" | "hinge_joint" | "peg_joint" | "tongue_joint"
    )
}

/// Whether `name` is a standard-part builder handled by
/// [`Checker::check_standard_builder`].
fn is_standard_builder(name: &str) -> bool {
    matches!(
        name,
        "cap_screw" | "hex_nut" | "plain_washer" | "ball_bearing"
    )
}

/// Whether an argument expression is a valid norm-DESIGNATION token: a bare
/// identifier (a size like `M8`) or an integer / unit-less number literal (a
/// length `20`).
fn is_designation_arg(expr: &Expr) -> bool {
    match expr {
        Expr::Ident { .. } => true,
        Expr::Int { .. } => true,
        Expr::Number { unit, .. } => unit.is_empty(),
        _ => false,
    }
}

/// The source rendering of a joint style argument, for `E0721`.
fn describe_style_arg(expr: &Expr) -> String {
    match expr {
        Expr::Ident { name, .. } => name.clone(),
        other => describe_arg_shape(other).to_string(),
    }
}

/// A short description of an argument's shape, for the designation-token error.
fn describe_arg_shape(expr: &Expr) -> &'static str {
    match expr {
        Expr::Number { .. } => "a dimensioned number",
        Expr::Binary { .. } => "an expression",
        Expr::Unary { .. } => "an expression",
        Expr::Call { .. } => "a call",
        Expr::Field { .. } => "a field access",
        Expr::StructLit { .. } => "a struct literal",
        Expr::Path { .. } => "a path",
        Expr::List { .. } => "a list literal",
        Expr::ListComp { .. } => "a list comprehension",
        Expr::Index { .. } => "an index expression",
        Expr::Tuple { .. } => "a tuple",
        Expr::Str { .. } => "a text",
        Expr::Spread { .. } => "a spread",
        Expr::Ident { .. } | Expr::Int { .. } => "a designation token",
    }
}

/// The fixed signature of a built-in library function (geometry builder or
/// measurement accessor) over the IR. Returns `None` for a non-builtin name.
fn builtin(name: &str) -> Option<Builtin> {
    let b = |params: Vec<Type>, ret: Type| Builtin {
        params,
        ret,
        variadic_min: None,
        required: None,
    };
    use crate::spring::SpringFamily;
    let length = Type::length;
    let force = Type::Scalar(Dimension::Force);
    let torque = Type::Scalar(Dimension::Torque);
    let stress = Type::Scalar(Dimension::Stress);
    Some(match name {
        "extension_spring" => b(
            vec![
                length(),
                length(),
                Type::count(),
                force.clone(),
                length(),
                Type::Material,
            ],
            Type::KnownSpring(SpringFamily::Extension),
        ),
        "torsion_spring" => b(
            vec![
                length(),
                length(),
                Type::count(),
                length(),
                length(),
                Type::Material,
            ],
            Type::KnownSpring(SpringFamily::Torsion),
        ),
        "torsion_on" => Builtin {
            required: Some(6),
            ..b(
                vec![
                    Type::Face,
                    Type::Face,
                    Type::Face,
                    Type::Face,
                    Type::Spring,
                    Type::angle(),
                    Type::SpringGuide,
                ],
                Type::SpringSite,
            )
        },
        "spring_strip" => b(
            vec![stress.clone(), Type::dimensionless(), stress],
            Type::SpringStrip,
        ),
        "disc_spring" => b(
            vec![length(), length(), length(), length(), Type::SpringStrip],
            Type::KnownSpring(SpringFamily::Strip),
        ),
        "wave_spring" => b(
            vec![
                length(),
                length(),
                length(),
                length(),
                Type::count(),
                Type::angle(),
                Type::SpringStrip,
            ],
            Type::KnownSpring(SpringFamily::Strip),
        ),
        "living_hinge" => b(
            vec![length(), length(), length(), Type::Material],
            Type::KnownSpring(SpringFamily::Flexure),
        ),
        "flexure_joint" => Builtin {
            required: Some(5),
            ..b(
                vec![
                    Type::Face,
                    Type::Face,
                    Type::Spring,
                    Type::angle(),
                    Type::angle(),
                    Type::angle(),
                ],
                Type::SpringSite,
            )
        },
        "printed_leaf" => Builtin {
            required: Some(5),
            ..b(vec![length(); 6], Type::Solid)
        },
        "printed_coil" => b(
            vec![
                length(),
                length(),
                length(),
                length(),
                Type::count(),
                Type::Material,
                direction_type(),
            ],
            Type::KnownSpring(SpringFamily::PrintedCoil),
        ),
        "leaf_between" => b(vec![Type::Solid, Type::Face], Type::SpringSite),
        "spring_fem" => b(vec![Type::SpringSite], Type::Unit),
        "o_ring" => b(
            vec![length(), length()],
            Type::KnownSpring(SpringFamily::Ring),
        ),
        "o_ring_gland" => b(
            vec![
                Type::Face,
                Type::Face,
                Type::Spring,
                length(),
                length(),
                Type::dimensionless(),
            ],
            Type::SpringSite,
        ),
        "spring_torque" => b(vec![Type::SpringSite], torque),
        "compression_spring" => b(
            vec![
                Type::length(),
                Type::length(),
                Type::length(),
                Type::count(),
                Type::Material,
            ],
            Type::KnownSpring(SpringFamily::Compression),
        ),
        "spring" => Builtin {
            required: Some(3),
            ..b(
                vec![Type::Face, Type::Face, Type::Spring, Type::SpringGuide],
                Type::SpringSite,
            )
        },
        "spring_rod" | "spring_bore" => b(vec![Type::Face, Type::length()], Type::SpringGuide),
        "wire_tensile_strength" => b(
            vec![Type::Material, Type::length()],
            Type::Scalar(Dimension::Stress),
        ),
        "spring_force" => b(vec![Type::SpringSite], Type::Scalar(Dimension::Force)),
        "spring_stop" => b(vec![Type::Face, Type::Face], Type::StopSite),
        "load" => Builtin {
            required: Some(2),
            ..b(
                vec![
                    Type::Face,
                    Type::Tuple(vec![Type::Scalar(Dimension::Force); 3]),
                    Type::Tuple(vec![Type::Scalar(Dimension::Torque); 3]),
                ],
                Type::Unit,
            )
        },
        "stop_reaction" => b(vec![Type::StopSite], Type::Scalar(Dimension::Force)),
        "drive_force" => b(vec![Type::Face, Type::Face], Type::Scalar(Dimension::Force)),
        "drive_torque" => b(
            vec![Type::Face, Type::Face],
            Type::Scalar(Dimension::Torque),
        ),
        // Datum / axis construction.
        "datum_z" => b(vec![], Type::Axis),
        // Geometry builders return symbolic stub solids.
        "cylinder" => b(
            vec![Type::length(), Type::length(), Type::Axis],
            Type::Solid,
        ),
        // `cone(base_diameter, top_diameter, height, axis)` -> an ANALYTIC frustum
        // Solid: three Lengths + the `+Z` datum (the cylinder axis convention).
        // A degenerate case (equal/both-zero diameters, non-positive height) is
        // rejected at geometry lowering with E0469, mirroring the box (E0422)
        // positivity guard.
        "cone" => b(
            vec![Type::length(), Type::length(), Type::length(), Type::Axis],
            Type::Solid,
        ),
        // `box(x, y, z)` — three Length extents -> an axis-aligned rectangular Solid.
        // Positivity (a non-positive extent is degenerate) is enforced at geometry
        // lowering with E0422, mirroring the gear positivity guards (E0404).
        "box" => b(
            vec![Type::length(), Type::length(), Type::length()],
            Type::Solid,
        ),
        // `revolve(width, height, angle, axis)` -> a Solid of revolution: a WxH
        // rectangular section revolved about `axis` by `angle` (a shaft/disc/cone;
        // NO sketch grammar). `width`/`height` are Lengths, `angle` an Angle, `axis`
        // the `+Z` datum (matching the cylinder/box axis convention). A non-positive
        // width/height (E0427) or an angle outside (0, 2π] (E0428) is degenerate and
        // rejected at geometry lowering, mirroring the box (E0422) positivity guard.
        "revolve" => b(
            vec![Type::length(), Type::length(), Type::angle(), Type::Axis],
            Type::Solid,
        ),
        "bore_hole" => b(vec![Type::Solid, Type::length(), Type::Axis], Type::Solid),
        // `fillet(solid, radius)` -> a Solid with ALL edges rounded at `radius`.
        // `radius` is a Length. A non-positive radius (E0429), or a radius too large
        // for the smallest edge (E0430), is rejected/failed at geometry lowering,
        // mirroring the box (E0422) positivity guard.
        "fillet" => b(vec![Type::Solid, Type::length()], Type::Solid),
        // `chamfer(solid, distance)` -> a Solid with ALL edges bevelled at `distance`.
        // `distance` is a Length. A non-positive distance (E0432), or a distance too
        // large for the smallest edge (E0433), is rejected/failed at geometry lowering,
        // mirroring the fillet (E0429) positivity guard.
        "chamfer" => b(vec![Type::Solid, Type::length()], Type::Solid),
        // `fillet_in(solid, radius, region)` / `chamfer_in(solid, distance, region)` -> a
        // Solid with ONLY the edges of `solid` lying ENTIRELY inside-or-on the `region`
        // solid rounded/bevelled. Works on ANY solid (post-boolean, imported, moved) —
        // the selection is geometric, not a construction tag. A non-positive size is
        // E0429/E0432 (the all-edges family), a region that selects no edge is E0483, and
        // a kernel failure is E0430/E0433, all at geometry lowering.
        "fillet_in" => b(vec![Type::Solid, Type::length(), Type::Solid], Type::Solid),
        "chamfer_in" => b(vec![Type::Solid, Type::length(), Type::Solid], Type::Solid),
        // --- Rigid-body transforms (normalize an imported solid's frame) --------
        // `move(solid, dx, dy, dz)` -> a Solid TRANSLATED by the three Length
        // deltas, in its own construction frame (the `box`-style arg shape). The
        // `(0,0,0)` translation is a valid identity; a non-finite delta is rejected
        // at geometry lowering (E0408). A rigid motion: it transforms a Solid's
        // GEOMETRY (e.g. to re-frame an `import_geometry` B-rep before booleans /
        // connectors) — it does NOT position a `Part` in an assembly.
        "move" => b(
            vec![Type::Solid, Type::length(), Type::length(), Type::length()],
            Type::Solid,
        ),
        // `rotate(solid, ax, ay, az, angle)` -> a Solid ROTATED about the axis
        // direction `(ax, ay, az)` (a unitless ratio — bare numbers like `1, 0, 0`)
        // through the origin by `angle` (an Angle, e.g. `90deg`). A zero direction
        // is rejected at geometry lowering (E0464); a non-finite component/angle is
        // E0408. The `angle == 0` rotation is a valid identity.
        "rotate" => b(
            vec![
                Type::Solid,
                Type::dimensionless(),
                Type::dimensionless(),
                Type::dimensionless(),
                Type::angle(),
            ],
            Type::Solid,
        ),
        // `mirror(solid, nx, ny, nz)` -> the solid REFLECTED across the plane through
        // the origin with normal `(nx, ny, nz)` (Dimensionless, like `rotate`'s axis).
        // A zero normal is E0489 at lowering.
        "mirror" => b(
            vec![
                Type::Solid,
                Type::dimensionless(),
                Type::dimensionless(),
                Type::dimensionless(),
            ],
            Type::Solid,
        ),
        "trim_surface" => b(
            vec![
                Type::Surface,
                Type::dimensionless(),
                Type::dimensionless(),
                Type::dimensionless(),
                Type::dimensionless(),
            ],
            Type::Surface,
        ),
        // `intersect(a, b)` -> the boolean common volume (E0490 if empty).
        "intersect" => b(vec![Type::Solid, Type::Solid], Type::Solid),
        // `cut_opt(base, tool)` -> the OPTIONAL difference (a missing tool is W0491).
        "cut_opt" => b(vec![Type::Solid, Type::Solid], Type::Solid),
        // --- Selective fillet/chamfer + edge sets (Pillar 2 Phase 2) ------------
        // `fillet_edges(edges, radius)` / `chamfer_edges(edges, distance)` -> a Solid
        // with ONLY the named edges rounded/bevelled. `edges` is an `EdgeSet` (a
        // `.edge_*` field access or an `edge_between(...)`); the radius/distance is a
        // Length. A zero-match tag (E0434), a non-positive radius/distance (E0435), or
        // a radius/distance too large for the smallest SELECTED edge (E0436) is
        // rejected/failed at geometry lowering, mirroring the box (E0422) guard.
        "fillet_edges" => b(vec![Type::EdgeSet, Type::length()], Type::Solid),
        "chamfer_edges" => b(vec![Type::EdgeSet, Type::length()], Type::Solid),
        // `edge_between(faces_a, faces_b)` -> an `EdgeSet`: the edge(s) shared by the
        // two FACE sets (Approach C). E0444 if the two faces share zero or more than
        // one edge (ambiguous/empty), fired at geometry lowering.
        "edge_between" => b(vec![Type::FaceSet, Type::FaceSet], Type::EdgeSet),
        // --- Profile builders (Pillar 2 Phase 0) --------------------------------
        // Each takes dimensioned scalars (the vocabulary the language already has) and
        // yields an opaque, inherently-closed 2D `Profile`. A degenerate dimension, or
        // a `regular_profile` with `< 3` sides, is rejected at geometry lowering (E0439),
        // mirroring the box (E0422) positivity guard. The dimension checks (a Length
        // where a Length is wanted) are the EXISTING dimensioned-type checker — a
        // `circle_profile(20deg)` is the same error `box(20deg, …)` already gives.
        "rect_profile" | "ellipse_profile" => {
            b(vec![Type::length(), Type::length()], Type::Profile)
        }
        "surface_patch" => {
            let point = Type::Tuple(vec![Type::length(); 3]);
            let row = Type::List(Box::new(point));
            b(vec![Type::List(Box::new(row))], Type::Surface)
        }
        "circle_profile" => b(vec![Type::length()], Type::Profile),
        "regular_profile" => b(vec![Type::count(), Type::length()], Type::Profile),
        "rounded_rect_profile" => b(
            vec![Type::length(), Type::length(), Type::length()],
            Type::Profile,
        ),
        // A segment is [end] or [through, end]. Lists allow mixing both
        // kinds and computing a loop with an ordinary comprehension.
        "line_to" | "arc_through" | "outline_profile" => {
            let point = Type::Tuple(vec![Type::length(); 2]);
            let segment = Type::List(Box::new(point.clone()));
            match name {
                "line_to" => b(vec![point], segment),
                "arc_through" => b(vec![point.clone(), point], segment),
                _ => b(vec![Type::List(Box::new(segment))], Type::Profile),
            }
        }
        "sector_profile" => b(
            vec![Type::length(), Type::length(), Type::angle(), Type::angle()],
            Type::Profile,
        ),
        // `polygon_profile([(x, y), …])` -> an arbitrary simple polygon through
        // SECTION-LOCAL points; validity (≥ 3 points, no self-intersection, …) is the
        // evaluator's E0486. `offset_profile(p, d)` grows (`d > 0`) / shrinks a
        // profile with round joins (a collapse is E0487 at lowering).
        // (`fillet_profile`'s radius slot is overloaded `Length | [Length]` and is
        // checked inline, like `shell`.)
        "polygon_profile" | "spline_profile" => b(
            vec![Type::List(Box::new(Type::Tuple(vec![
                Type::length(),
                Type::length(),
            ])))],
            Type::Profile,
        ),
        "offset_profile" => b(vec![Type::Profile, Type::length()], Type::Profile),
        // `extrude(profile, height, axis)` -> a Solid: the 2D `profile` dragged
        // straight along `axis` (the `+Z` datum) for `height`. `height` is a Length. A
        // non-positive height (E0441), a degenerate profile (E0439), or a kernel build
        // failure (E0443) is rejected at geometry lowering, mirroring the box (E0422)
        // positivity guard.
        "extrude" => b(vec![Type::Profile, Type::length(), Type::Axis], Type::Solid),
        // --- Path builders + sweep/loft (Pillar 2 Phase 3) ----------------------
        // `arc_path(radius, angle)` / `helix_path(radius, pitch, turns)` -> a `Path`
        // (annotatable, like `Profile`/`Solid`). Built from dimensioned scalars only;
        // a degenerate path (radius ≤ 0, angle outside (0, 2π], non-positive
        // pitch/turns) is rejected at geometry lowering (E0440), mirroring the
        // revolve (E0427/E0428) positivity guards. The dimension checks are the
        // EXISTING dimensioned-type checker.
        // A segment carries a length (or radius), heading change, grade
        // change and the length of each curvature transition.
        "path_line" | "path_turn" | "path_bend" | "segment_path" => {
            let segment = Type::Tuple(vec![length(), Type::angle(), Type::angle(), length()]);
            match name {
                "path_line" => b(vec![length()], segment),
                "path_turn" | "path_bend" => Builtin {
                    required: Some(2),
                    ..b(vec![length(), Type::angle(), length()], segment)
                },
                _ => b(
                    vec![point3_type(), Type::angle(), Type::List(Box::new(segment))],
                    Type::Path,
                ),
            }
        }
        "arc_path" => b(vec![Type::length(), Type::angle()], Type::Path),
        "helix_path" => b(
            vec![Type::length(), Type::length(), Type::count()],
            Type::Path,
        ),
        // `sweep(profile, path)` -> a Solid: the 2D `profile` dragged along `path`
        // (a pipe/elbow/spring). A degenerate profile (E0439), a degenerate path
        // (E0440), or a kernel build failure — a self-intersecting sweep — (E0443) is
        // rejected at geometry lowering.
        "sweep" => b(vec![Type::Profile, Type::Path], Type::Solid),
        // --- Path frames (`path_frame.rs`): the frame `sweep` seats a profile in at arc
        // length `s`. Ranges off the path / a bad pitch are the evaluator's E0520, an
        // undefined frame E0521, a stalling locus or a cap E0522, rack parameters E0523, a
        // curve too tight for the rack E0524.
        "path_point" => Builtin {
            required: Some(2),
            ..b(vec![Type::Path, length(), point3_type()], point3_type())
        },
        "path_length" => b(vec![Type::Path], Type::length()),
        "sub_path" => b(vec![Type::Path, length(), length()], Type::Path),
        "on_path" => b(vec![Type::Solid, Type::Path, length()], Type::Solid),
        "trace_path" => b(
            vec![Type::Path, point3_type(), length(), length()],
            Type::Path,
        ),
        "path_stations" => b(
            vec![Type::Path, point3_type(), length(), length(), length()],
            Type::List(Box::new(length())),
        ),
        // `rolling_stations(path, (x, y, z), pitch, s0, s1)`: the same, by the ROLLING
        // advance (the stations `rack_along` sets its teeth at).
        "rolling_stations" => b(
            vec![Type::Path, point3_type(), length(), length(), length()],
            Type::List(Box::new(length())),
        ),
        "rack_along" => Builtin {
            required: Some(8),
            ..b(
                vec![
                    Type::Path,
                    length(),
                    Type::angle(),
                    length(),
                    Type::Tuple(vec![length(), length()]),
                    Type::Tuple(vec![Type::dimensionless(), Type::dimensionless()]),
                    length(),
                    length(),
                    length(),
                    length(),
                ],
                Type::Solid,
            )
        },
        "sweep_sections" => b(
            vec![Type::List(Box::new(Type::Profile)), Type::Path],
            Type::Solid,
        ),
        // `loft(profiles, height, axis)` -> a Solid: blend between the 2+ `profiles`
        // placed evenly along `axis` over `height`. `profiles` is a `[Profile]`;
        // `height` a Length. Fewer than 2 profiles (or more than MAX_PROFILE_SECTIONS,
        // the runaway guard) is E0442; a non-positive height (E0441), a degenerate
        // profile (E0439), or a kernel build failure — non-coplanar/incompatible
        // sections — (E0443) is rejected at geometry lowering.
        "stitch" => b(vec![Type::List(Box::new(Type::Surface))], Type::Solid),
        "thicken" => b(vec![Type::Surface, Type::length()], Type::Solid),
        "loft_sections" => b(
            vec![Type::List(Box::new(Type::Tuple(vec![
                Type::Profile,
                Type::Tuple(vec![Type::length(); 3]),
                Type::Tuple(vec![Type::angle(); 3]),
            ])))],
            Type::Solid,
        ),
        "loft" => b(
            vec![
                Type::List(Box::new(Type::Profile)),
                Type::length(),
                Type::Axis,
            ],
            Type::Solid,
        ),
        // Real involute gear blanks (teeth). spur: (module, teeth, pressure angle,
        // width); helical: + a helix angle. Both yield a Solid.
        "spur_gear" => b(
            vec![Type::length(), Type::count(), Type::angle(), Type::length()],
            Type::Solid,
        ),
        // Printed metric threads (diameter, pitch, length / depth [, clearance]) -> a Solid:
        // the screw and the solid that cuts its threaded hole; the optional clearance changes
        // the flank gap against the tested thread. Bad dimensions are the evaluator's E0499.
        // `printed_thread_iso` / `printed_thread_hole_iso`: the same on the ISO 68-1 basic
        // thread (the clearance against it, default 0; never calibrated, LANGUAGE.md §11.4).
        "printed_thread"
        | "printed_thread_hole"
        | "printed_thread_iso"
        | "printed_thread_hole_iso" => Builtin {
            required: Some(3),
            ..b(
                vec![
                    Type::length(),
                    Type::length(),
                    Type::length(),
                    Type::length(),
                ],
                Type::Solid,
            )
        },
        // `reference(solid)` -> the same Solid, marked as ENVIRONMENT geometry (a field,
        // a fixture, a workpiece): assembled and checked, never printed or listed.
        "reference" => b(vec![Type::Solid], Type::Solid),
        "helical_gear" => b(
            vec![
                Type::length(),
                Type::count(),
                Type::angle(),
                Type::length(),
                Type::angle(),
            ],
            Type::Solid,
        ),
        "union" => Builtin {
            params: vec![Type::Solid],
            ret: Type::Solid,
            variadic_min: Some(1),
            required: None,
        },
        // `fuse(a, b, ...)` -> a Solid: the boolean UNION of its operands WELDED into
        // ONE solid (a single connected body), distinct from `union` which keeps its
        // members as SEPARABLE geometry in a COMPOUND. Variadic over 2+ Solids (a fuse
        // of a single body is meaningless — the geometry lowering rejects it, E0480),
        // mirroring `union`'s variadic Builtin shape but with `variadic_min` at 2. A
        // degenerate fuse (a null boolean result) is rejected at lowering (E0480).
        "fuse" => Builtin {
            params: vec![Type::Solid],
            ret: Type::Solid,
            variadic_min: Some(2),
            required: None,
        },
        // `cut(base, tool)` -> the Solid `base` with the Solid `tool` removed
        // (general boolean DIFFERENCE). Unlike `bore_hole` (coaxial round hole),
        // the `tool` may be `move`d/`rotate`d, enabling off-center holes, slots,
        // and recesses. The exact `(Solid, Solid)` arity rejects wrong arg counts
        // and datum/Axis operands as E0100 at type-check, so no runtime codes are
        // needed for those; a `tool` that fully contains `base` (empty result) is
        // rejected at geometry lowering with E0467.
        "cut" => b(vec![Type::Solid, Type::Solid], Type::Solid),
        // `linear_pattern(solid, count, spacing, axis)` -> a Solid COMPOUND of
        // `count` copies of `solid` spaced `spacing` apart along `axis`. `count` is
        // a Count, `spacing` a Length, `axis` the `+Z` datum (matching the
        // cylinder/bore_hole/gear axis convention). A non-positive count/spacing is
        // degenerate and rejected at geometry lowering with E0423 / E0424,
        // mirroring the box (E0422) positivity guard.
        "linear_pattern" => b(
            vec![Type::Solid, Type::count(), Type::length(), Type::Axis],
            Type::Solid,
        ),
        // `circular_pattern(solid, count, radius, axis)` -> a Solid COMPOUND (a
        // bolt circle) of `count` copies of `solid` arranged evenly around a full
        // circle of `radius` centred on `axis`. `count` is a Count, `radius` a
        // Length, `axis` the `+Z` datum (matching the linear_pattern/cylinder axis
        // convention). A non-positive count/radius is degenerate and rejected at
        // geometry lowering with E0425 / E0426, mirroring the linear_pattern
        // (E0423 / E0424) positivity guards.
        "circular_pattern" => b(
            vec![Type::Solid, Type::count(), Type::length(), Type::Axis],
            Type::Solid,
        ),
        // `assembly(a, b, ...)` composes its members into a PART (a hierarchy of
        // sub-parts joined by connectors), distinct from `union` which compounds
        // separable solids into a Solid. Members are parts (a Solid auto-casts to Part), so the param type
        // is `Part`; the result is a `Part`.
        "assembly" => Builtin {
            params: vec![Type::Part],
            ret: Type::Part,
            variadic_min: Some(1),
            required: None,
        },
        // --- Pillar 5 Phase 3: pocket-to-fit + insertion bevel ------------------
        // `pocket_to_fit(base, mate, fit)` -> a Solid: size a coaxial pocket in `base`
        // to accept a foreign part's `mate` feature (a `.mate_*` FaceSet) with the
        // `fit`'s clearance band. The pocket Ø is DERIVED from the part's MEASURED mate Ø
        // at lowering (the author never types the foreign size); the fit is a single
        // SHAFT class (`g6`/`p6`/…) against the implicit `H7` datum hole. A zero/ambiguous
        // /STL mate (E0450/E0451/E0448), an invalid fit (E0452), or a pocket past the wall
        // (E0456) is rejected at geometry lowering.
        "pocket_to_fit" => b(
            vec![Type::Solid, Type::FaceSet, Type::FitClass],
            Type::Solid,
        ),
        // `insertion_bevel(pocket, mouth, mate, clearance, lead_in, fit)` -> a Solid: a
        // lead-in chamfer on the `mouth` edges (an `EdgeSet`) of `pocket`, sized against
        // the foreign part's `mate` feature (a `.mate_*` FaceSet) so it self-guides in.
        // `clearance` and `lead_in` are Lengths; `fit` the SHAFT class. The chamfer
        // setback is DERIVED from clearance + lead-in geometry. A non-positive/too-deep
        // lead-in (E0453), a non-positive/too-large clearance (E0454), a derived setback
        // too large for the mouth edge (E0455), or a bad mate/fit (E0450/E0451/E0448/
        // E0452) is rejected at geometry lowering. (Positional args; named-arg sugar is
        // doc only.)
        "insertion_bevel" => b(
            vec![
                Type::Solid,
                Type::EdgeSet,
                Type::FaceSet,
                Type::length(),
                Type::length(),
                Type::FitClass,
            ],
            Type::Solid,
        ),
        // `swept_volume(solid, dx, dy, dz, travel[, clearance])` -> a Solid: the exact volume
        // `solid`, grown by `clearance` on every side, passes through on a straight move of
        // `travel` along the direction (three plain numbers of any length). A direction, travel
        // or clearance that is not usable is E0966, a sweep the kernel cannot build is E0967.
        "swept_volume" => Builtin {
            required: Some(5),
            ..b(
                vec![
                    Type::Solid,
                    Type::dimensionless(),
                    Type::dimensionless(),
                    Type::dimensionless(),
                    Type::length(),
                    Type::length(),
                ],
                Type::Solid,
            )
        },
        // --- M1 headline: insertion_channel (swept clearance channel) ------------
        // `insertion_channel(base, insert, entry_face, depth, clearance)` -> a Solid:
        // carve a straight SWEPT clearance channel in `base` so the foreign `insert`
        // can slide along `entry_face`'s outward normal (a `.face_*` FaceSet on `base`)
        // to its seated `depth`, clearing `base`'s overhangs/undercuts. `depth` and
        // `clearance` are Lengths; the channel cutter is the swept-offset SEATED insert.
        // An STL insert (E0463), a non-box/unknown entry face (E0460/E0461), a kernel
        // offset/sweep/cut failure (E0459), or a far-wall breach (E0462) is rejected at
        // geometry lowering. (Positional args; no named-arg sugar.)
        "insertion_channel" => b(
            vec![
                Type::Solid,
                Type::Solid,
                Type::FaceSet,
                Type::length(),
                Type::length(),
            ],
            Type::Solid,
        ),
        // `insertion_channel_fit(base, insert, entry_face, depth, fit)` -> a Solid: like
        // `insertion_channel`, but the radial clearance is the ISO `fit` class's
        // clearance band (measured against the insert's `Outer` mate Ø — round-dominant
        // inserts only). An interference/transition fit (no positive clearance) is E0463.
        "insertion_channel_fit" => b(
            vec![
                Type::Solid,
                Type::Solid,
                Type::FaceSet,
                Type::length(),
                Type::FitClass,
            ],
            Type::Solid,
        ),
        // `insertion_channel_through(base, insert, entry_face, depth, clearance)` -> a
        // Solid: like `insertion_channel`, but the channel is INTENTIONALLY allowed to
        // breach the far wall (an open-bottom channel) — the E0462 far-wall guard is off.
        "insertion_channel_through" => b(
            vec![
                Type::Solid,
                Type::Solid,
                Type::FaceSet,
                Type::length(),
                Type::length(),
            ],
            Type::Solid,
        ),
        // --- Pure math (the shared `units::MATH_BUILTINS` table) -----------------
        // `sin/cos/tan(Angle) -> Dimensionless` so `w * sin(7deg)` is a Length;
        // `atan2(y: Length, x: Length) -> Angle`; `sqrt` is dimension-polymorphic
        // (`sqrt(Dimensionless) -> Dimensionless`, `sqrt(Area) -> Length`; odd
        // exponents like a `Length` have no root) — checked inline in
        // `check_builtin_args` / `infer_call`; this row gives its arity and its
        // fallback type. A pole of `tan`, `sqrt` of a negative and `atan2(0, 0)`
        // are the evaluator's E0485.
        "sin" | "cos" | "tan" => b(vec![Type::angle()], Type::dimensionless()),
        // `label(a, b, …) -> Text` prints values of several types; which ones is checked by
        // `Checker::check_label_args`, so this row takes any.
        "label" => Builtin {
            variadic_min: Some(1),
            ..b(vec![Type::Error], Type::Text)
        },
        // `asin`/`acos(ratio) -> Angle`; an argument outside [-1, 1] is E0485.
        "asin" | "acos" => b(vec![Type::dimensionless()], Type::angle()),
        "atan2" => b(vec![Type::length(), Type::length()], Type::angle()),
        "sqrt" => b(vec![Type::dimensionless()], Type::dimensionless()),
        // `hypot`/`min`/`max(X, X) -> X` are dimension-POLYMORPHIC: both arguments
        // share one dimension (the `+` rule) and the result keeps it — the real
        // signature is picked from the first argument by `resolve_overload`; this row
        // is the arity + the fallback.
        "hypot" | "min" | "max" => b(
            vec![Type::dimensionless(), Type::dimensionless()],
            Type::dimensionless(),
        ),
        // --- W3 modeling vocabulary ------------------------------------------------
        // `sphere(diameter) -> Solid`, centred on the origin. A non-positive diameter
        // is the evaluator's E0492.
        "sphere" => b(vec![Type::length()], Type::Solid),
        // `point_path(points, up)` / `closed_point_path(points, up)` -> a `Path`
        // through `[(x, y, z)]` Length points, kept upright by `up`: ONE direction
        // `(x, y, z)` (unit-less, like `rotate`'s axis) — this row — or one PER POINT
        // `[(x, y, z)]` (picked by `resolve_overload`). Degenerate inputs are the
        // evaluator's E0494.
        "point_path" | "closed_point_path" => {
            b(vec![point_list_type(), direction_type()], Type::Path)
        }
        // Measurement / interface accessors read the parametric IR.
        "mesh" => b(vec![Type::Solid], Type::Face),
        "center_distance" => b(vec![Type::Solid, Type::Solid], Type::length()),
        "clearance" => b(vec![Type::Solid, Type::Solid], Type::length()),
        "interference" => b(vec![Type::Solid, Type::Solid], Type::count()),
        // B14 physical properties (measured by the kernel — only inside `obligation`,
        // like `clearance`; E0313 elsewhere): of a part, or summed over an assembly.
        "volume" => b(vec![Type::Part], Type::Scalar(Dimension::Volume)),
        "mass" => b(vec![Type::Part], Type::Scalar(Dimension::Mass)),
        "weight" => b(vec![Type::Part], Type::Scalar(Dimension::Force)),
        // Standard gravity g₀ = 9806.65 mm/s² (a constant; `mass × g₀` is a Force).
        "standard_gravity" => b(vec![], Type::Scalar(crate::units::ACCELERATION)),
        _ => return None,
    })
}

/// `(Length, Length, Length)` — one point (a frame-local point of a path query).
fn point3_type() -> Type {
    Type::Tuple(vec![Type::length(), Type::length(), Type::length()])
}

/// `[(Length, Length, Length)]` — a point path's spine points.
fn point_list_type() -> Type {
    Type::List(Box::new(Type::Tuple(vec![
        Type::length(),
        Type::length(),
        Type::length(),
    ])))
}

/// `(Dimensionless, Dimensionless, Dimensionless)` — a unit-less direction (a point
/// path's `up`), like `rotate`'s axis. Bare numbers (`(0, 0, 1)`, `Count`s) fit.
fn direction_type() -> Type {
    Type::Tuple(vec![
        Type::dimensionless(),
        Type::dimensionless(),
        Type::dimensionless(),
    ])
}

/// Pick the signature of an OVERLOADED or dimension-POLYMORPHIC builtin from its
/// already-inferred argument types; every other builtin keeps its `table` row.
///
/// - `revolve(profile, angle[, axis_offset])` — a `Profile` first argument selects the
///   GENERAL revolve (an optional `Length` axis offset); anything else keeps the
///   rectangular `revolve(width, height, angle, axis)` row, so its diagnostics are
///   unchanged.
/// - `point_path` / `closed_point_path` — a LIST second argument is one `up` direction
///   per point (`[(x, y, z)]`); anything else is the single fixed direction.
/// - `hypot` / `min` / `max` — a scalar first argument fixes the dimension both
///   arguments must share and the result keeps (joined with the second like `+`, so a
///   `Count` and a ratio give `Count`).
fn resolve_overload(name: &str, args: &[(Type, Span)], table: Builtin) -> Builtin {
    let fixed = |params: Vec<Type>, ret: Type, required: Option<usize>| Builtin {
        params,
        ret,
        variadic_min: None,
        required,
    };
    match name {
        "revolve" if matches!(args.first(), Some((Type::Profile, _))) => fixed(
            vec![Type::Profile, Type::angle(), Type::length()],
            Type::Solid,
            Some(2),
        ),
        "point_path" | "closed_point_path" if matches!(args.get(1), Some((Type::List(_), _))) => {
            fixed(
                vec![point_list_type(), Type::List(Box::new(direction_type()))],
                Type::Path,
                None,
            )
        }
        // `interference(x)`: the solids of `x` against one another (B-within).
        "interference" if args.len() == 1 => fixed(vec![Type::Solid], Type::count(), None),
        "hypot" | "min" | "max" => {
            // The dimension comes from the first NUMBER argument (so a non-number in
            // slot 1 is reported there, without cascading into the caller).
            let scalar = |i: usize| match args.get(i) {
                Some((Type::Scalar(d), _)) => Some(*d),
                _ => None,
            };
            match scalar(0).or(scalar(1)) {
                Some(d) => {
                    let ret = match (scalar(0), scalar(1)) {
                        (Some(a), Some(b)) => a.add_sub(b).unwrap_or(d),
                        _ => d,
                    };
                    fixed(
                        vec![Type::Scalar(d), Type::Scalar(d)],
                        Type::Scalar(ret),
                        None,
                    )
                }
                None => Builtin {
                    ret: Type::Error,
                    ..table
                },
            }
        }
        _ => table,
    }
}

/// The `E0700` message for a field that is not a setting of `process`.
fn unknown_setting_message(process: BuiltinProcess, field: &str) -> String {
    if process == BuiltinProcess::Fdm && field == crate::ir::PRINTER_SETTING {
        return "the `printer` of `fdm` chooses a printer calibration (`fdm { printer: neu }`); \
                it is not a value and cannot be read"
            .to_string();
    }
    let mut names: Vec<&str> = process.settings().iter().map(|s| s.name).collect();
    if process == BuiltinProcess::Fdm {
        names.push(crate::ir::PRINTER_SETTING);
    }
    if names.is_empty() {
        format!(
            "process `{}` takes no settings, \
             found `{}`",
            process.ident(),
            field
        )
    } else {
        format!(
            "`{}` is not a setting of `{}` (expected one of {})",
            field,
            process.ident(),
            names.join(", ")
        )
    }
}

/// How a setting's expected type reads in `E0701`.
fn setting_type_phrase(kind: SettingKind) -> &'static str {
    match kind {
        SettingKind::NonNegativeLength | SettingKind::PositiveLength => "a `Length` (e.g. `0.3mm`)",
        SettingKind::WholeCount { .. } => "a whole `Count` (e.g. `3`)",
        SettingKind::UnitInterval | SettingKind::StiffnessExponent => {
            "a unit-less number (e.g. `0.2`)"
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lexer::lex;
    use crate::parser::parse;

    /// Parse + type-check `src`, returning the typeck diagnostics. Asserts there
    /// were no lex/parse errors so a test failure is unambiguous.
    fn typeck(src: &str) -> TypeckResult {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        check_program(&parsed.program)
    }

    fn error_messages(r: &TypeckResult) -> Vec<String> {
        r.diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .map(|d| d.message.clone())
            .collect()
    }

    /// The error codes of every error-severity diagnostic, in order.
    fn error_codes(r: &TypeckResult) -> Vec<String> {
        r.diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .filter_map(|d| d.code.clone())
            .collect()
    }

    #[test]
    fn process_settings_and_materials_type_check() {
        // W2: the accepted surface.
        let ok = r#"
            fn link(m: Material = petg) -> Part {
                let l = box(20mm + 2 * fdm.running_clearance, 10mm, 5mm);
                l.process = fdm { infill: 1.0, perimeters: 4, line_width: 0.5mm };
                l.material = m;
                let e: Stress = l.material.youngs_modulus;
                let k: Dimensionless = petg.z_knockdown;
                let n: Count = fdm.perimeters;
                let rho: Density = pla.density;
                require(e > 1GPa);
                return l;
            }
            fn main() {
                process fdm { infill: 0.2, perimeters: 3, running_clearance: 0.3mm };
                let a = link();
                a.process = fdm;
                emit a;
            }
        "#;
        let r = typeck(ok);
        assert!(error_codes(&r).is_empty(), "{:?}", error_messages(&r));
    }

    #[test]
    fn process_settings_errors_are_localized_codes() {
        let cases = [
            ("process fdm { infil: 0.2 };", "E0700"),
            ("process cnc_mill { infill: 0.2 };", "E0700"),
            ("process fdm { running_clearance: 0.3 };", "E0701"),
            ("process fdm { perimeters: 0.3mm };", "E0701"),
            ("process fdm { infill: 20deg };", "E0701"),
            ("process fdm { infill: 0.2, infill: 0.3 };", "E0703"),
        ];
        for (stmt, code) in cases {
            let src = format!("fn main() {{ {stmt} emit box(1mm, 1mm, 1mm); }}");
            let r = typeck(&src);
            assert_eq!(
                error_codes(&r),
                vec![code.to_string()],
                "{stmt}: {:?}",
                error_messages(&r)
            );
        }
        // A per-part literal is checked the same way.
        let r = typeck(
            "fn main() { let p = box(1mm, 1mm, 1mm); p.process = fdm { walls: 3 }; emit p; }",
        );
        assert_eq!(error_codes(&r), vec!["E0700".to_string()]);
        // A read of an unknown setting.
        let r = typeck("fn main() { emit box(fdm.clearance, 1mm, 1mm); }");
        assert_eq!(error_codes(&r), vec!["E0700".to_string()]);
        // Range checks are eval's job (the value may be computed).
        let r = typeck("fn main() { process fdm { infill: 2.0 }; emit box(1mm, 1mm, 1mm); }");
        assert!(error_codes(&r).is_empty());
    }

    #[test]
    fn a_settings_block_must_open_main_and_be_its_only_process_statement() {
        let late = "fn main() { let p = box(1mm, 1mm, 1mm); process fdm { infill: 0.3 }; emit p; }";
        assert_eq!(error_codes(&typeck(late)), vec!["E0704".to_string()]);
        let twice =
            "fn main() { process fdm { infill: 0.3 }; process sla; emit box(1mm, 1mm, 1mm); }";
        assert_eq!(error_codes(&typeck(twice)), vec!["E0704".to_string()]);
        // Bare process statements keep their old freedom (position, repetition).
        let bare = "fn main() { let p = box(1mm, 1mm, 1mm); process fdm; process sla; emit p; }";
        assert!(error_codes(&typeck(bare)).is_empty());
    }

    #[test]
    fn material_errors_are_localized_codes() {
        let r = typeck("fn main() { let p = box(1mm, 1mm, 1mm); p.material = nylon; emit p; }");
        assert_eq!(error_codes(&r), vec!["E0705".to_string()]);
        assert!(error_messages(&r)[0].contains("pla, petg"));
        let r = typeck("fn main() { let p = box(1mm, 1mm, 1mm); p.material = fdm; emit p; }");
        assert_eq!(error_codes(&r), vec!["E0705".to_string()]);
        let r = typeck("fn main() { emit box(petg.E * 1mm / 1MPa, 1mm, 1mm); }");
        assert_eq!(error_codes(&r), vec!["E0706".to_string()]);
        // A material is not a length: the usual dimension rule applies.
        let r = typeck("fn main() { emit box(petg.youngs_modulus, 1mm, 1mm); }");
        assert_eq!(error_codes(&r), vec!["E0100".to_string()]);
        // Process settings are not an obligation target (that names a bare process).
        let r = typeck(
            "fn main() { let p = box(1mm, 1mm, 1mm); obligation(clearance(p, p) >= 0.1mm, fdm { infill: 1.0 }); emit p; }",
        );
        assert!(
            error_codes(&r).contains(&"E0100".to_string()),
            "{:?}",
            error_messages(&r)
        );
        // `.material` on a non-part.
        let r = typeck("fn main() { let x = 1mm; x.material = petg; emit box(1mm, 1mm, 1mm); }");
        assert_eq!(error_codes(&r), vec!["E0100".to_string()]);
    }

    #[test]
    fn a_struct_named_like_a_process_is_e0120() {
        // W2 review: `struct sla { … }` + `sla { w: 2mm }` gave an E0700 naming `fdm`.
        for name in ["fdm", "sla", "cnc_mill", "turning", "casting"] {
            let src =
                format!("struct {name} {{ w: Length }}\nfn f() {{ let s = {name} {{ w: 2mm }}; }}");
            let r = typeck(&src);
            assert_eq!(
                error_codes(&r).first().map(String::as_str),
                Some("E0120"),
                "struct {name}: {:?}",
                error_messages(&r)
            );
            assert!(error_messages(&r)[0].contains("built-in process"));
        }
    }

    #[test]
    fn a_struct_named_like_a_built_in_type_is_e0120() {
        // W1 review: a built-in type name silently shadowed a user struct.
        for name in [
            "Time", "Area", "Length", "Solid", "Force", "Density", "Material",
        ] {
            let src = format!("struct {name} {{ a: Length }}\nfn f() {{ }}");
            let r = typeck(&src);
            assert_eq!(
                error_codes(&r),
                vec!["E0120".to_string()],
                "struct {name}: {:?}",
                error_messages(&r)
            );
            assert!(error_messages(&r)[0].contains(&format!("struct `{name}`")));
        }
        // An ordinary struct name is still fine.
        let r = typeck("struct Bore { d: Length }\nfn f() { }");
        assert!(error_codes(&r).is_empty(), "{:?}", error_messages(&r));
    }

    #[test]
    fn list_literal_joins_to_widest_element() {
        // [Solid, Part] joins to [Part]; the let binds cleanly to [Part].
        let ok = r#"
            fn s() -> Solid { let a: Axis = datum_z(); return cylinder(2.0mm, 1.0mm, a); }
            fn p() -> Part  { let a: Axis = datum_z(); return assembly(cylinder(2.0mm, 1.0mm, a)); }
            fn f() { let xs: [Part] = [s(), p()]; }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "a [Solid, Part] list should join to [Part], got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn fuse_is_a_variadic_solid_builtin_over_two_or_more_solids() {
        // `fuse(a, b, ...)` welds 2+ Solids into ONE Solid — a variadic builtin like
        // `union`, but with a minimum arity of two (a weld needs two bodies).
        let ok = r#"
            fn f() -> Solid {
                let a: Axis = datum_z();
                let s1 = cylinder(4.0mm, 6.0mm, a);
                let s2 = box(3.0mm, 3.0mm, 8.0mm);
                let s3 = box(2.0mm, 2.0mm, 2.0mm);
                return fuse(s1, s2, s3);
            }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "fuse of 2+ solids should type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn fuse_of_a_single_solid_is_an_arity_error() {
        // A fuse needs at least two bodies to weld — one argument is below the
        // variadic minimum and is rejected statically (an arity error).
        let bad = r#"
            fn f() -> Solid {
                let a: Axis = datum_z();
                return fuse(cylinder(4.0mm, 6.0mm, a));
            }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "fuse(single) must be rejected (needs 2+ solids), but type-checked clean"
        );
    }

    #[test]
    fn list_elements_must_join() {
        // A list mixing a Length and an Angle cannot join -> E0114.
        let bad = "fn f() { let xs = [2.0mm, 20deg]; }";
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0114"),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn empty_list_literal_rejected() {
        // An empty list literal has no element type -> E0114.
        let bad = "fn f() { let xs = []; }";
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0114"),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn list_of_unit_rejected() {
        // `[require(..)]` — a contract form types as Unit; a Unit element is E0114
        // ("a list element must be a value, found `()`").
        let bad = r#"
            struct Bore { d: Length, fit: FitClass }
            fn f() {
                let axis: Axis = datum_z();
                let body = cylinder(2.0mm, 1.0mm, axis);
                let xs = [require(2.0mm > 1.0mm)];
            }
        "#;
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0114"),
            "{:?}",
            r.diagnostics
        );
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("element must be a value")),
            "{:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn index_must_be_count() {
        // Indexing with a Length index is E0116.
        let bad = "fn f() { let xs = [2.0mm, 3.0mm]; let y = xs[2.0mm]; }";
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0116"),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn index_non_collection() {
        // Indexing a non-list base is E0118.
        let bad = "fn f() { let n = 5; let y = n[0]; }";
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0118"),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn index_of_list_has_element_type() {
        // `xs[0]` where xs: [Length] has type Length (no error).
        let ok = "fn f() { let xs = [2.0mm, 3.0mm]; let y: Length = xs[0]; }";
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "indexing a [Length] should yield Length, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn len_returns_count() {
        // `len(xs)` types as Count; binding it to a Count is fine.
        let ok = "fn f() { let xs = [2.0mm, 3.0mm]; let n: Count = len(xs); }";
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "len(list) should be a Count, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn len_wrong_arg_is_e0118() {
        // `len(5mm)` (non-list) and `len(a, b)` (wrong arity) are E0118, NOT the
        // generic E0100.
        let bad_non_list = "fn f() { let n = len(5.0mm); }";
        let r1 = typeck(bad_non_list);
        assert!(
            error_codes(&r1).iter().any(|c| c == "E0118"),
            "{:?}",
            r1.diagnostics
        );
        assert!(
            !error_codes(&r1).iter().any(|c| c == "E0100"),
            "len misuse must not surface as the generic E0100: {:?}",
            r1.diagnostics
        );

        let bad_arity = "fn f() { let xs = [2.0mm]; let n = len(xs, xs); }";
        let r2 = typeck(bad_arity);
        assert!(
            error_codes(&r2).iter().any(|c| c == "E0118"),
            "{:?}",
            r2.diagnostics
        );
    }

    #[test]
    fn emit_list_rejected() {
        // A list value is not assignable to Part, so `emit` of a list is rejected.
        let bad = r#"
            fn main() {
                process fdm;
                emit [2.0mm, 3.0mm];
            }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "emitting a list must be rejected"
        );
    }

    #[test]
    fn tuple_literal_needs_two() {
        // A 1-element paren is grouping, never a tuple; but a degenerate tuple
        // literal reaching `infer_tuple_lit` with `< 2` elements is E0114. We force
        // it via a trailing comma, which the parser keeps as a 1-elem tuple shape.
        // (The cleaner path: typeck of an empty `()` literal.)
        let bad = "fn f() { let z = (); }";
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0114"),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn tuple_of_unit_rejected() {
        // `(require(...), x)` — a tuple element that types as Unit is E0114
        // ("a tuple element must be a value, found `()`").
        let bad = r#"
            struct Bore { d: Length, fit: FitClass }
            fn f() {
                let axis: Axis = datum_z();
                let body = cylinder(2.0mm, 1.0mm, axis);
                let t = (require(2.0mm > 1.0mm), body);
            }
        "#;
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0114"),
            "{:?}",
            r.diagnostics
        );
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("a tuple element must be a value")),
            "{:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn tuple_index_rejected() {
        // A tuple is heterogeneous and has no static element type — indexing one is
        // E0117 ("a tuple cannot be indexed; destructure it ...").
        let bad = r#"
            fn f() {
                let axis: Axis = datum_z();
                let a = cylinder(2.0mm, 1.0mm, axis);
                let b = cylinder(4.0mm, 1.0mm, axis);
                let t = (a, b);
                let x = t[0];
            }
        "#;
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0117"),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn tuple_return_typechecks() {
        // `-> (Solid, Solid)` with `return (a, b);` where both are Solid type-checks.
        let ok = r#"
            fn pair() -> (Solid, Solid) {
                let axis: Axis = datum_z();
                let a = cylinder(2.0mm, 1.0mm, axis);
                let b = cylinder(4.0mm, 1.0mm, axis);
                return (a, b);
            }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "a (Solid, Solid) tuple return should type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn tuple_return_wrong_arity_errors() {
        // `-> (Solid, Solid)` but returning a single grouped `(a)` (which collapses
        // to a Solid, not a 2-tuple) is a return-type mismatch.
        let bad = r#"
            fn pair() -> (Solid, Solid) {
                let axis: Axis = datum_z();
                let a = cylinder(2.0mm, 1.0mm, axis);
                return (a);
            }
        "#;
        let r = typeck(bad);
        assert!(
            r.has_errors(),
            "returning a non-tuple from a (Solid, Solid) fn must be rejected"
        );
    }

    #[test]
    fn let_tuple_arity_mismatch() {
        // `let (a, b, c) = (x, y);` binds 3 names but the value is a 2-tuple -> E0113.
        let bad = r#"
            fn f() {
                let axis: Axis = datum_z();
                let x = cylinder(2.0mm, 1.0mm, axis);
                let y = cylinder(4.0mm, 1.0mm, axis);
                let (a, b, c) = (x, y);
            }
        "#;
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0113"),
            "{:?}",
            r.diagnostics
        );
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("arity mismatch")),
            "{:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn destructure_non_tuple() {
        // Destructuring a non-tuple value (a single Solid) into a tuple pattern
        // is E0113 ("cannot destructure a non-tuple value ...").
        let bad = r#"
            fn f() {
                let axis: Axis = datum_z();
                let s = cylinder(2.0mm, 1.0mm, axis);
                let (a, b) = s;
            }
        "#;
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0113"),
            "{:?}",
            r.diagnostics
        );
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("cannot destructure a non-tuple")),
            "{:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn emit_tuple_rejected() {
        // A tuple value is not assignable to Part, so `emit` of a tuple is rejected.
        let bad = r#"
            fn pair() -> (Solid, Solid) {
                let axis: Axis = datum_z();
                let a = cylinder(2.0mm, 1.0mm, axis);
                let b = cylinder(4.0mm, 1.0mm, axis);
                return (a, b);
            }
            fn main() {
                process fdm;
                emit pair();
            }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "emitting a tuple must be rejected"
        );
    }

    #[test]
    fn box_takes_three_lengths_and_returns_solid() {
        // `box(x, y, z)` over three Length extents type-checks and may be returned
        // from a `-> Solid` builder.
        let ok = r#"
            fn plate() -> Solid { return box(60.0mm, 40.0mm, 5.0mm); }
            fn main() { process fdm; emit plate(); }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "box(Length, Length, Length) -> Solid must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn box_with_a_non_length_extent_is_rejected() {
        // An Angle where a Length extent is required is a dimension/type mismatch:
        // the builtin signature is three Lengths.
        let bad = r#"
            fn plate() -> Solid { return box(60.0mm, 20deg, 5.0mm); }
            fn main() { process fdm; emit plate(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "box with an Angle extent must be rejected by typeck"
        );
    }

    #[test]
    fn box_with_wrong_arity_is_rejected() {
        // `box` is fixed-arity (three extents); two args is an arity error.
        let bad = r#"
            fn plate() -> Solid { return box(60.0mm, 40.0mm); }
            fn main() { process fdm; emit plate(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "box with two args must be rejected by typeck"
        );
    }

    #[test]
    fn revolve_takes_two_lengths_an_angle_and_an_axis_returns_solid() {
        // `revolve(width, height, angle, axis)` with the right dimensions
        // type-checks and may be returned from a `-> Solid` builder.
        let ok = r#"
            fn disc() -> Solid {
                let axis: Axis = datum_z();
                return revolve(20.0mm, 6.0mm, 360deg, axis);
            }
            fn main() { process fdm; emit disc(); }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "revolve(Length, Length, Angle, Axis) -> Solid must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn revolve_with_a_length_angle_is_rejected() {
        // The angle slot must be an Angle; a Length there is a dimension mismatch
        // (a static type error, NOT the runtime range guard E0428).
        let bad = r#"
            fn disc() -> Solid {
                let axis: Axis = datum_z();
                return revolve(20.0mm, 6.0mm, 6.0mm, axis);
            }
            fn main() { process fdm; emit disc(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "a Length in the angle slot of revolve must be rejected by typeck"
        );
    }

    #[test]
    fn revolve_with_wrong_arity_is_rejected() {
        // `revolve` is fixed-arity (width, height, angle, axis); dropping the axis
        // is an arity error.
        let bad = r#"
            fn disc() -> Solid {
                let axis: Axis = datum_z();
                return revolve(20.0mm, 6.0mm, 360deg);
            }
            fn main() { process fdm; emit disc(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "revolve with three args must be rejected by typeck"
        );
    }

    /// A plate with a provided `Bore` interface, plus a `bayonet(...)` joining two of
    /// them with `angle` in the 3rd slot — the shared fixture for the bayonet tests.
    fn bayonet_src(angle: &str) -> String {
        format!(
            r#"
            struct Bore {{ d: Length, fit: FitClass }}
            fn plate() -> Solid {{
                let axis: Axis = datum_z();
                let blank = cylinder(24.0mm, 6.0mm, axis);
                let body  = bore_hole(blank, 8.0mm, axis);
                provide(body.inner, Bore {{ d: 8.0mm, fit: H12 }});
                return body;
            }}
            fn joined() -> Solid {{
                let a = plate();
                let b = plate();
                bayonet(a.inner, b.inner, {angle});
                return union(a, b);
            }}
            fn main() {{ process fdm; emit joined(); }}
            "#
        )
    }

    #[test]
    fn bayonet_type_checks() {
        // `bayonet(interface, interface, Angle)` with the right shapes accepts.
        let r = typeck(&bayonet_src("30deg"));
        assert!(
            error_messages(&r).is_empty(),
            "bayonet(iface, iface, Angle) must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn bayonet_with_a_length_lock_angle_is_a_dimension_error() {
        // The 3rd slot must be an Angle; a Length there is a dimension mismatch (a
        // static type error, NOT the runtime range guard E0354).
        let r = typeck(&bayonet_src("6.0mm"));
        assert!(
            !error_messages(&r).is_empty(),
            "a Length in the lock-angle slot of bayonet must be rejected by typeck"
        );
    }

    #[test]
    fn bayonet_with_wrong_arity_is_rejected() {
        // `bayonet` is fixed-arity (a, b, angle); dropping the angle is an arity error.
        let bad = r#"
            struct Bore { d: Length, fit: FitClass }
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let body  = bore_hole(cylinder(24.0mm, 6.0mm, axis), 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                return body;
            }
            fn joined() -> Solid {
                let a = plate();
                let b = plate();
                bayonet(a.inner, b.inner);
                return union(a, b);
            }
            fn main() { process fdm; emit joined(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "bayonet with two args must be rejected by typeck"
        );
    }

    #[test]
    fn fillet_type_checks() {
        // `fillet(solid, radius) -> Solid` with the right dimensions accepts: a Solid
        // and a Length radius.
        let ok = r#"
            fn rounded() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet(block, 4.0mm);
            }
            fn main() { process fdm; emit rounded(); }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "fillet(solid, radius) -> Solid must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn fillet_wrong_radius_dimension_is_rejected() {
        // The radius must be a `Length`; an `Angle` in the radius slot is a static
        // dimension error (the generic builtin-arg-type check), NOT the runtime
        // positivity guard (E0429, fired at geometry lowering).
        let bad = r#"
            fn rounded() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet(block, 20deg);
            }
            fn main() { process fdm; emit rounded(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "an Angle in the radius slot of fillet must be rejected by typeck"
        );
    }

    #[test]
    fn fillet_wrong_arity_is_rejected() {
        // `fillet` is fixed-arity (solid, radius); dropping the radius is an arity error.
        let bad = r#"
            fn rounded() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet(block);
            }
            fn main() { process fdm; emit rounded(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "fillet with one arg must be rejected by typeck"
        );
    }

    #[test]
    fn shell_type_checks_single_and_list_open_faces() {
        // `shell(solid, FaceSet, Length) -> Solid` AND `shell(solid, [FaceSet], …)`
        // both type-check: the open-face arg is a `.face_*` (a FaceSet) or a list of
        // them. A `.face_*` access yields a FaceSet (the new Phase-1 type).
        let single = r#"
            fn cup() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return shell(block, block.face_top, 2.0mm);
            }
            fn main() { process fdm; emit cup(); }
        "#;
        let r = typeck(single);
        assert!(
            error_messages(&r).is_empty(),
            "shell(solid, FaceSet, Length) must type-check, got: {:?}",
            error_messages(&r)
        );
        let list = r#"
            fn tray() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return shell(block, [block.face_top, block.face_xmin], 1.5mm);
            }
            fn main() { process fdm; emit tray(); }
        "#;
        let r = typeck(list);
        assert!(
            error_messages(&r).is_empty(),
            "shell(solid, [FaceSet], Length) must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn shell_wrong_thickness_dimension_is_rejected() {
        // The thickness must be a `Length`; an `Angle` in the slot is a static
        // dimension error (NOT the runtime E0437 fired at lowering).
        let bad = r#"
            fn cup() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return shell(block, block.face_top, 20deg);
            }
            fn main() { process fdm; emit cup(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "an Angle in the thickness slot of shell must be rejected by typeck"
        );
    }

    #[test]
    fn shell_non_face_open_argument_is_rejected() {
        // The open-face arg must be a `FaceSet` (or list of them); a bare `Length`
        // there is a static type error.
        let bad = r#"
            fn cup() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return shell(block, 5.0mm, 2.0mm);
            }
            fn main() { process fdm; emit cup(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "a non-FaceSet open-face argument must be rejected by typeck"
        );
    }

    #[test]
    fn shell_wrong_arity_is_rejected() {
        // `shell` takes exactly 3 args (solid, open faces, thickness); dropping the
        // thickness is an arity error.
        let bad = r#"
            fn cup() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return shell(block, block.face_top);
            }
            fn main() { process fdm; emit cup(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "shell with two args must be rejected by typeck"
        );
    }

    #[test]
    fn face_set_field_access_yields_a_face_set_not_a_face() {
        // A `.face_<tag>` access on a solid yields a `FaceSet`, distinct from a plain
        // `.fieldname` (a `Face`). We pin this by feeding it where a `FaceSet` is
        // wanted (shell's open arg) — which type-checks — while a plain `.inner`
        // (a `Face`) there does NOT.
        let face_in_shell = r#"
            fn cup() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return shell(block, block.inner, 2.0mm);
            }
            fn main() { process fdm; emit cup(); }
        "#;
        let r = typeck(face_in_shell);
        assert!(
            !error_messages(&r).is_empty(),
            "a plain `.inner` Face (not a FaceSet) in shell's open slot must be rejected"
        );
    }

    // ---- Selective fillet/chamfer + edge sets (Pillar 2 Phase 2) -------------

    #[test]
    fn fillet_edges_type_checks() {
        // `fillet_edges(EdgeSet, Length) -> Solid` accepts a `.edge_*` (an EdgeSet)
        // and a Length radius.
        let ok = r#"
            fn rounded() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet_edges(block.edge_vertical, 4.0mm);
            }
            fn main() { process fdm; emit rounded(); }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "fillet_edges(EdgeSet, Length) -> Solid must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn trig_builtins_type_check_into_length_arithmetic_and_contracts() {
        let ok = r#"
            fn part(h: Length = 20.0mm, draft: Angle = 7deg,
                    inset: Length = h * tan(draft)) -> Solid {
                let lean: Angle = atan2(inset, h);
                let k: Dimensionless = sqrt(2) * cos(draft);
                require(sin(lean) < 0.5);
                ensure(atan2(inset, h) == draft);
                return box(h * k, h + inset, 1.0mm);
            }
            fn main() { process fdm; emit part(); }
        "#;
        let r = typeck(ok);
        assert!(error_messages(&r).is_empty(), "{:?}", error_messages(&r));
    }

    #[test]
    fn trig_builtins_reject_wrong_dimensions_and_arity() {
        for (bad, why) in [
            ("sin(1.0mm)", "a Length into sin"),
            ("cos(0.5)", "a bare number into cos (an Angle is required)"),
            ("atan2(1.0mm, 30deg)", "an Angle into atan2"),
            ("sqrt(4.0mm)", "a Length into sqrt"),
            ("tan(1deg, 2deg)", "two args into tan"),
            ("atan2(1.0mm)", "one arg into atan2"),
        ] {
            let src = format!(
                r#"
                fn f() {{ let x = {bad}; }}
                fn main() {{ process fdm; emit box(1.0mm, 1.0mm, 1.0mm); }}
            "#
            );
            let r = typeck(&src);
            assert!(
                error_codes(&r).iter().any(|c| c == "E0100"),
                "{why} must be E0100, got {:?}",
                error_messages(&r)
            );
        }
        // A trig result is dimensionless: adding it to a Length is a mismatch.
        let r = typeck(
            "fn f() { let x = 1.0mm + sin(10deg); }\n\
             fn main() { process fdm; emit box(1.0mm, 1.0mm, 1.0mm); }",
        );
        assert!(
            !error_messages(&r).is_empty(),
            "Length + Dimensionless must be rejected"
        );
    }

    #[test]
    fn profile_builders_type_check_and_reject_bad_shapes() {
        let ok = r#"
            fn part(w: Length = 40.0mm) -> Solid {
                let p = polygon_profile([(0.0mm, 0.0mm), (w, 0.0mm), (w / 2, w * sin(60deg))]);
                let q: Profile = fillet_profile(offset_profile(p, 2.0mm), 1.0mm);
                let r = fillet_profile(rect_profile(w, 10.0mm), [1.0mm, 0.0mm, 1.0mm, 0.0mm]);
                return extrude(q, 5.0mm, datum_z());
            }
            fn main() { process fdm; emit part(); }
        "#;
        let r = typeck(ok);
        assert!(error_messages(&r).is_empty(), "{:?}", error_messages(&r));

        for (bad, why) in [
            (
                "polygon_profile([(0, 0), (1, 0), (0, 1)])",
                "bare-number points",
            ),
            (
                "polygon_profile([0.0mm, 1.0mm, 2.0mm])",
                "a list of Lengths, not points",
            ),
            ("polygon_profile((0.0mm, 0.0mm))", "a single tuple"),
            (
                "offset_profile(rect_profile(1.0mm, 1.0mm), 10deg)",
                "an Angle offset",
            ),
            (
                "offset_profile(box(1.0mm, 1.0mm, 1.0mm), 1.0mm)",
                "a Solid base",
            ),
            (
                "fillet_profile(rect_profile(1.0mm, 1.0mm), 10deg)",
                "an Angle radius",
            ),
            (
                "fillet_profile(rect_profile(1.0mm, 1.0mm), [1, 2])",
                "a bare-number list",
            ),
            (
                "fillet_profile(rect_profile(1.0mm, 1.0mm))",
                "a missing radius",
            ),
        ] {
            let src = format!(
                r#"
                fn f() {{ let x = {bad}; }}
                fn main() {{ process fdm; emit box(1.0mm, 1.0mm, 1.0mm); }}
            "#
            );
            let r = typeck(&src);
            assert!(
                error_codes(&r).iter().any(|c| c == "E0100"),
                "{why} must be E0100, got {:?}",
                error_messages(&r)
            );
        }
    }

    #[test]
    fn mirror_intersect_and_cut_opt_type_check() {
        let ok = r#"
            fn part() -> Solid {
                let a = box(10.0mm, 10.0mm, 10.0mm);
                let both = intersect(mirror(a, 0.0, 1.0, 0.0), move(a, 5.0mm, 0.0mm, 0.0mm));
                return cut_opt(both, box(1.0mm, 1.0mm, 1.0mm));
            }
            fn main() { process fdm; emit part(); }
        "#;
        let r = typeck(ok);
        assert!(error_messages(&r).is_empty(), "{:?}", error_messages(&r));
        for bad in [
            "mirror(box(1.0mm, 1.0mm, 1.0mm), 1.0mm, 0.0, 0.0)",
            "mirror(box(1.0mm, 1.0mm, 1.0mm), 1.0, 0.0)",
            "intersect(box(1.0mm, 1.0mm, 1.0mm), 1.0mm)",
            "intersect(box(1.0mm, 1.0mm, 1.0mm))",
            "cut_opt(box(1.0mm, 1.0mm, 1.0mm), 2.0mm)",
        ] {
            let src = format!(
                "fn f() {{ let x = {bad}; }}\nfn main() {{ process fdm; emit box(1.0mm, 1.0mm, 1.0mm); }}"
            );
            let r = typeck(&src);
            assert!(
                error_codes(&r).iter().any(|c| c == "E0100"),
                "{bad}: {:?}",
                error_messages(&r)
            );
        }
    }

    #[test]
    fn a_user_fn_named_like_a_builtin_is_rejected() {
        // eval resolves builtins FIRST, so `fn mirror(...)` / `fn sin(...)` could never
        // run — it must be a loud typeck error, not a silent builtin substitution.
        for name in ["sin", "atan2", "cut", "len", "require", "cap_screw"] {
            let src = format!(
                r#"
                fn {name}(x: Length) -> Length {{ return x; }}
                fn main() {{ process fdm; emit box(1.0mm, 1.0mm, 1.0mm); }}
            "#
            );
            let r = typeck(&src);
            assert!(
                error_messages(&r)
                    .iter()
                    .any(|m| m.contains("shadows the builtin")),
                "`fn {name}` must be rejected, got {:?}",
                error_messages(&r)
            );
        }
        // An ordinary helper name is fine.
        let r = typeck(
            "fn sine_helper(x: Length) -> Length { return x; }\n\
             fn main() { process fdm; emit box(1.0mm, 1.0mm, 1.0mm); }",
        );
        assert!(error_messages(&r).is_empty(), "{:?}", error_messages(&r));
    }

    #[test]
    fn fillet_in_and_chamfer_in_type_check_on_a_cut_solid() {
        // `fillet_in(Solid, Length, Solid)` / `chamfer_in(Solid, Length, Solid)` -> Solid
        // accept ANY solid (here a post-boolean `cut`) plus a region solid.
        let ok = r#"
            fn tub() -> Solid {
                let slotted = cut(box(40.0mm, 30.0mm, 20.0mm),
                                  move(box(20.0mm, 6.0mm, 16.0mm), 10.0mm, 12.0mm, 5.0mm));
                let mouth = move(box(24.0mm, 10.0mm, 4.0mm), 8.0mm, 10.0mm, 18.0mm);
                return chamfer_in(fillet_in(slotted, 1.0mm, mouth), 0.5mm, box(1.0mm, 1.0mm, 1.0mm));
            }
            fn main() { process fdm; emit tub(); }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "fillet_in/chamfer_in(Solid, Length, Solid) must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn fillet_in_rejects_an_angle_radius_an_axis_region_and_a_wrong_arity() {
        for (bad, why) in [
            ("fillet_in(b, 20deg, b)", "an Angle radius"),
            ("chamfer_in(b, 1.0mm, datum_z())", "an Axis region"),
            ("fillet_in(b, 1.0mm)", "a missing region"),
            ("chamfer_in(1.0mm, b, b)", "a Length where the solid goes"),
        ] {
            let src = format!(
                r#"
                fn part() -> Solid {{
                    let b = box(10.0mm, 10.0mm, 10.0mm);
                    return {bad};
                }}
                fn main() {{ process fdm; emit part(); }}
            "#
            );
            let r = typeck(&src);
            assert!(
                error_codes(&r).iter().any(|c| c == "E0100"),
                "{why} must be rejected by typeck (E0100), got: {:?}",
                error_messages(&r)
            );
        }
    }

    #[test]
    fn chamfer_edges_with_edge_between_type_checks() {
        // `chamfer_edges(EdgeSet, Length)` accepts an `edge_between(FaceSet, FaceSet)`
        // EdgeSet (Approach C) just like a `.edge_*` access.
        let ok = r#"
            fn bevelled() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                let e = edge_between(block.face_top, block.face_xmin);
                return chamfer_edges(e, 2.0mm);
            }
            fn main() { process fdm; emit bevelled(); }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "chamfer_edges of an edge_between must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn edge_set_field_access_yields_an_edge_set_not_a_face() {
        // A `.edge_<tag>` access on a solid yields an `EdgeSet`, distinct from a plain
        // `.fieldname` (a `Face`) and from a `.face_*` (a `FaceSet`). A plain `.inner`
        // (a Face) in fillet_edges's edge slot must be rejected.
        let bad = r#"
            fn rounded() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet_edges(block.inner, 4.0mm);
            }
            fn main() { process fdm; emit rounded(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "a plain `.inner` Face (not an EdgeSet) in fillet_edges's slot must be rejected"
        );
    }

    #[test]
    fn fillet_edges_with_a_face_set_is_rejected() {
        // A `FaceSet` (`.face_*`) is NOT an `EdgeSet`; fillet_edges wants an EdgeSet.
        let bad = r#"
            fn rounded() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet_edges(block.face_top, 4.0mm);
            }
            fn main() { process fdm; emit rounded(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "a FaceSet in fillet_edges's edge slot must be rejected by typeck"
        );
    }

    #[test]
    fn fillet_edges_wrong_radius_dimension_is_rejected() {
        // The radius must be a `Length`; an `Angle` in the radius slot is a static
        // dimension error (the generic builtin-arg-type check).
        let bad = r#"
            fn rounded() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet_edges(block.edge_vertical, 20deg);
            }
            fn main() { process fdm; emit rounded(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "an Angle in the radius slot of fillet_edges must be rejected by typeck"
        );
    }

    #[test]
    fn edge_between_requires_two_face_sets() {
        // `edge_between(FaceSet, FaceSet) -> EdgeSet`: a non-FaceSet argument (a bare
        // Length) is rejected by the builtin-arg-type check.
        let bad = r#"
            fn rounded() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                let e = edge_between(block.face_top, 2.0mm);
                return fillet_edges(e, 3.0mm);
            }
            fn main() { process fdm; emit rounded(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "a non-FaceSet argument to edge_between must be rejected by typeck"
        );
    }

    #[test]
    fn chamfer_type_checks() {
        // `chamfer(solid, distance) -> Solid` with the right dimensions accepts: a
        // Solid and a Length distance.
        let ok = r#"
            fn bevelled() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return chamfer(block, 4.0mm);
            }
            fn main() { process fdm; emit bevelled(); }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "chamfer(solid, distance) -> Solid must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn chamfer_wrong_distance_dimension_is_rejected() {
        // The distance must be a `Length`; an `Angle` in the distance slot is a static
        // dimension error (the generic builtin-arg-type check), NOT the runtime
        // positivity guard (E0432, fired at geometry lowering).
        let bad = r#"
            fn bevelled() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return chamfer(block, 20deg);
            }
            fn main() { process fdm; emit bevelled(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "an Angle in the distance slot of chamfer must be rejected by typeck"
        );
    }

    #[test]
    fn chamfer_wrong_arity_is_rejected() {
        // `chamfer` is fixed-arity (solid, distance); dropping the distance is an
        // arity error.
        let bad = r#"
            fn bevelled() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return chamfer(block);
            }
            fn main() { process fdm; emit bevelled(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "chamfer with one arg must be rejected by typeck"
        );
    }

    #[test]
    fn profile_builders_and_extrude_type_check() {
        // The four `*_profile(...)` builtins yield a `Profile` (annotatable, like
        // `Solid`), and `extrude(Profile, Length, Axis) -> Solid` accepts one.
        let ok = r#"
            fn post() -> Solid {
                let r: Profile = rect_profile(40.0mm, 20.0mm);
                let c: Profile = circle_profile(12.0mm);
                let g: Profile = regular_profile(6, 18.0mm);
                let s: Profile = rounded_rect_profile(40.0mm, 20.0mm, 5.0mm);
                return extrude(g, 25.0mm, datum_z());
            }
            fn main() { process fdm; emit post(); }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "the profile builders + extrude must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn circle_profile_with_an_angle_is_rejected() {
        // The radius/diameter must be a `Length`; an `Angle` is the SAME static
        // dimension error `box(20deg, …)` already gives (the generic builtin-arg-type
        // check), NOT a runtime degeneracy (E0439, fired at geometry lowering).
        let bad = r#"
            fn p() -> Profile {
                return circle_profile(20deg);
            }
            fn main() { process fdm; emit extrude(p(), 10.0mm, datum_z()); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "an Angle in circle_profile's diameter slot must be rejected by typeck"
        );
    }

    #[test]
    fn extrude_with_a_solid_in_the_profile_slot_is_rejected() {
        // `extrude`'s first argument must be a `Profile`, not a `Solid`. Passing a box
        // is a static type error (the two opaque types are not interchangeable).
        let bad = r#"
            fn s() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return extrude(block, 25.0mm, datum_z());
            }
            fn main() { process fdm; emit s(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "a Solid in extrude's profile slot must be rejected by typeck"
        );
    }

    #[test]
    fn extrude_wrong_height_dimension_is_rejected() {
        // The height must be a `Length`; an `Angle` in the height slot is a static
        // dimension error (NOT the runtime positivity guard E0441).
        let bad = r#"
            fn s() -> Solid {
                return extrude(rect_profile(40.0mm, 20.0mm), 20deg, datum_z());
            }
            fn main() { process fdm; emit s(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "an Angle in extrude's height slot must be rejected by typeck"
        );
    }

    #[test]
    fn path_builders_sweep_and_loft_type_check() {
        // `arc_path(Length, Angle)`/`helix_path(Length, Length, Count)` yield a `Path`
        // (annotatable, like `Profile`); `sweep(Profile, Path) -> Solid` and
        // `loft([Profile], Length, Axis) -> Solid` accept them.
        let ok = r#"
            fn pipe() -> Solid {
                let p: Path = arc_path(30.0mm, 90deg);
                return sweep(circle_profile(10.0mm), p);
            }
            fn spring() -> Solid {
                let h: Path = helix_path(20.0mm, 8.0mm, 5);
                return sweep(circle_profile(3.0mm), h);
            }
            fn horn() -> Solid {
                return loft([rect_profile(40.0mm, 20.0mm), circle_profile(15.0mm)], 30.0mm, datum_z());
            }
            fn main() { process fdm; emit pipe(); }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "the path builders + sweep + loft must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn arc_path_with_a_length_angle_is_rejected() {
        // `arc_path`'s second argument must be an `Angle`; a `Length` there is a static
        // dimension error (the same the existing dimensioned-type checker gives).
        let bad = r#"
            fn p() -> Path {
                return arc_path(30.0mm, 10.0mm);
            }
            fn main() { process fdm; emit sweep(circle_profile(5.0mm), p()); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "a Length in arc_path's angle slot must be rejected by typeck"
        );
    }

    #[test]
    fn sweep_with_a_solid_in_the_path_slot_is_rejected() {
        // `sweep`'s second argument must be a `Path`, not a `Solid`.
        let bad = r#"
            fn s() -> Solid {
                let block = box(10.0mm, 10.0mm, 10.0mm);
                return sweep(circle_profile(5.0mm), block);
            }
            fn main() { process fdm; emit s(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "a Solid in sweep's path slot must be rejected by typeck"
        );
    }

    #[test]
    fn loft_with_a_non_profile_list_is_rejected() {
        // `loft`'s first argument must be a `[Profile]`; a list of solids is rejected.
        let bad = r#"
            fn s() -> Solid {
                let a = box(10.0mm, 10.0mm, 10.0mm);
                let b = box(8.0mm, 8.0mm, 8.0mm);
                return loft([a, b], 30.0mm, datum_z());
            }
            fn main() { process fdm; emit s(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "a [Solid] in loft's profiles slot must be rejected by typeck"
        );
    }

    #[test]
    fn linear_pattern_type_checks() {
        // `linear_pattern(solid, count, spacing, axis) -> Solid` with the right
        // dimensions accepts: a Count, a Length spacing, and the +Z axis datum.
        let ok = r#"
            fn row() -> Solid {
                let axis: Axis = datum_z();
                let peg = cylinder(6.0mm, 4.0mm, axis);
                return linear_pattern(peg, 5, 10.0mm, axis);
            }
            fn main() { process fdm; emit row(); }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "linear_pattern(solid, count, spacing, axis) must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn linear_pattern_wrong_count_dimension_is_rejected() {
        // The count must be a `Count`; a `Length` in the count slot is a static
        // dimension error (the generic builtin-arg-type check), NOT a count-value
        // guard (that runtime guard is E0423, fired at geometry lowering).
        let bad = r#"
            fn row() -> Solid {
                let axis: Axis = datum_z();
                let peg = cylinder(6.0mm, 4.0mm, axis);
                return linear_pattern(peg, 5.0mm, 10.0mm, axis);
            }
            fn main() { process fdm; emit row(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "a Length in the count slot of linear_pattern must be rejected by typeck"
        );
    }

    #[test]
    fn linear_pattern_wrong_arity_is_rejected() {
        // `linear_pattern` is fixed-arity (solid, count, spacing, axis); dropping
        // the axis is an arity error.
        let bad = r#"
            fn row() -> Solid {
                let axis: Axis = datum_z();
                let peg = cylinder(6.0mm, 4.0mm, axis);
                return linear_pattern(peg, 5, 10.0mm);
            }
            fn main() { process fdm; emit row(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "linear_pattern with three args must be rejected by typeck"
        );
    }

    #[test]
    fn circular_pattern_type_checks() {
        // `circular_pattern(solid, count, radius, axis) -> Solid` with the right
        // dimensions accepts: a Count, a Length radius, and the +Z axis datum.
        let ok = r#"
            fn bolts() -> Solid {
                let axis: Axis = datum_z();
                let boss = cylinder(6.0mm, 4.0mm, axis);
                return circular_pattern(boss, 6, 25.0mm, axis);
            }
            fn main() { process fdm; emit bolts(); }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "circular_pattern(solid, count, radius, axis) must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn circular_pattern_wrong_radius_dimension_is_rejected() {
        // The radius must be a `Length`; an Angle in the radius slot is a static
        // dimension error (the generic builtin-arg-type check), NOT a radius-value
        // guard (that runtime guard is E0426, fired at geometry lowering).
        let bad = r#"
            fn bolts() -> Solid {
                let axis: Axis = datum_z();
                let boss = cylinder(6.0mm, 4.0mm, axis);
                return circular_pattern(boss, 6, 25deg, axis);
            }
            fn main() { process fdm; emit bolts(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "an Angle in the radius slot of circular_pattern must be rejected by typeck"
        );
    }

    #[test]
    fn circular_pattern_wrong_arity_is_rejected() {
        // `circular_pattern` is fixed-arity (solid, count, radius, axis); dropping
        // the axis is an arity error.
        let bad = r#"
            fn bolts() -> Solid {
                let axis: Axis = datum_z();
                let boss = cylinder(6.0mm, 4.0mm, axis);
                return circular_pattern(boss, 6, 25.0mm);
            }
            fn main() { process fdm; emit bolts(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "circular_pattern with three args must be rejected by typeck"
        );
    }

    #[test]
    fn assembly_is_part_typed_and_accepts_solid_members() {
        // `assembly(...)` returns `Part`; a `-> Part` builder may return it, and
        // `Solid` members auto-cast to the `Part` param.
        let ok = r#"
            fn plate() -> Solid { let axis: Axis = datum_z(); return cylinder(20.0mm, 6.0mm, axis); }
            fn stack() -> Part { let a = plate(); let b = plate(); return assembly(a, b); }
            fn main() { process fdm; emit stack(); }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "assembly(...) -> Part must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn assembly_result_is_not_a_solid() {
        // `assembly(...)` is a Part, NOT a Solid: returning it from a `-> Solid`
        // builder is a type error (Part does not auto-cast back to Solid). This is
        // what makes `assembly` distinct from `union` at the type level.
        let bad = r#"
            fn plate() -> Solid { let axis: Axis = datum_z(); return cylinder(20.0mm, 6.0mm, axis); }
            fn stack() -> Solid { let a = plate(); let b = plate(); return assembly(a, b); }
            fn main() { process fdm; emit stack(); }
        "#;
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "returning a Part (assembly) as a Solid must be rejected"
        );
    }

    /// The v2 reference program (a single-module gear pair with a `fn main`).
    const REFERENCE: &str = r#"
        struct Bore     { d: Length, fit: FitClass }
        struct GearMesh { module: Length, pa: Angle, teeth: Count }

        fn main() {
            process fdm;
            emit gear_pair(module: 2.0mm, z1: 17, z2: 31, pa: 20deg);
        }

        pub fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Solid {
            let g1 = gear(module, z1, pa, 8.0mm);
            let g2 = gear(module, z2, pa, 8.0mm);

            connect(mesh(g1), mesh(g2));
            ensure(center_distance(g1, g2) == module*(z1+z2)/2);

            obligation(clearance(g1, g2) >= 0.2mm, fdm);
            return union(g1, g2);
        }

        fn gear(module: Length, teeth: Count, pa: Angle = 20deg, bore: Length) -> Solid {
            require(teeth >= 8);
            let pitch_d: Length = module * teeth;
            require(bore < pitch_d - 4.0*module);

            let axis: Axis = datum_z();
            let blank = cylinder(pitch_d, 6.0mm, axis);
            let body  = bore_hole(blank, bore, axis);

            provide(body.inner, Bore { d: bore, fit: H7 });
            provide(body.axis,  GearMesh { module: module, pa: pa, teeth: teeth });
            return body;
        }
    "#;

    #[test]
    fn reference_gear_pair_typechecks() {
        let r = typeck(REFERENCE);
        assert!(
            !r.has_errors(),
            "reference program should type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn length_plus_angle_is_a_dimension_error() {
        let src = r#"
            fn f() -> Length {
                let x: Length = 2.0mm + 20deg;
                return x;
            }
        "#;
        let r = typeck(src);
        assert!(r.has_errors(), "Length + Angle must be rejected");
        let msgs = error_messages(&r);
        assert!(
            msgs.iter().any(|m| m.contains("incompatible dimensions")),
            "expected a dimension-mismatch message, got: {:?}",
            msgs
        );
    }

    #[test]
    fn dimension_error_is_localized_to_the_operation() {
        let src = r#"
            fn f() -> Length {
                return 2.0mm + 20deg;
            }
        "#;
        let r = typeck(src);
        let diag = r
            .diagnostics
            .iter()
            .find(|d| d.severity == Severity::Error)
            .expect("one error");
        let snippet = &src[diag.span.start..diag.span.end];
        assert!(
            snippet.contains("2.0mm") && snippet.contains("20deg"),
            "error should localize to the bad operation, got span text: {:?}",
            snippet
        );
    }

    #[test]
    fn length_times_count_is_length() {
        let src = r#"
            fn f(module: Length, teeth: Count) -> Length {
                let pitch: Length = module * teeth;
                return pitch;
            }
        "#;
        let r = typeck(src);
        assert!(
            !r.has_errors(),
            "Length * Count should be Length, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn annotation_mismatch_is_rejected() {
        let src = r#"
            fn f() -> Angle {
                let a: Length = 20deg;
                return a;
            }
        "#;
        let r = typeck(src);
        assert!(r.has_errors(), "Length = Angle must be rejected");
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("type mismatch") || m.contains("expected")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn unknown_type_annotation_is_rejected() {
        let src = r#"
            fn f() -> Widget {
                return 1;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("unknown type")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn unknown_variable_is_rejected() {
        let src = r#"
            fn f() -> Length {
                return missing;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("unknown name")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn struct_literal_missing_field_is_rejected() {
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn f() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(2.0mm, 6.0mm, axis);
                provide(blank.inner, Bore { d: 2.0mm });
                return blank;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("missing field")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn struct_field_type_mismatch_is_rejected() {
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn f() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(2.0mm, 6.0mm, axis);
                provide(blank.inner, Bore { d: 20deg, fit: H7 });
                return blank;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("expects `Length`")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn require_needs_a_boolean() {
        let src = r#"
            fn f() -> Solid {
                require(2.0mm);
                let axis: Axis = datum_z();
                return cylinder(2.0mm, 6.0mm, axis);
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("boolean predicate")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn builtin_arity_is_checked() {
        let src = r#"
            fn f() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(2.0mm, axis);
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r).iter().any(|m| m.contains("argument(s)")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn non_unit_function_without_return_is_rejected() {
        let src = r#"
            fn f() -> Solid {
                let axis: Axis = datum_z();
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("has no `return`")),
            "a non-unit fn with no return must be rejected, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn unit_function_without_return_is_accepted() {
        let src = r#"
            fn f() {
                let axis: Axis = datum_z();
            }
        "#;
        let r = typeck(src);
        assert!(
            !r.has_errors(),
            "a unit fn needs no return, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn duplicate_function_parameter_is_rejected() {
        let src = r#"
            fn f(a: Count, a: Count) -> Count {
                return a;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("declared more than once")),
            "a duplicated formal parameter must be rejected, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn no_panic_on_empty_program() {
        let r = check_program(&Vec::new());
        assert!(!r.has_errors());
    }

    #[test]
    fn import_geometry_binds_a_module_scoped_solid() {
        // The bound name types as `Solid` at module scope (visible to any fn, like a
        // fn name) — assigning it to a `Solid` let and emitting it both check.
        let ok = r#"
            import_geometry cube "vendor/cube.step";
            fn main() { process fdm; let s: Solid = cube; emit s; }
        "#;
        let r = typeck(ok);
        assert!(
            !r.has_errors(),
            "import_geometry must bind a Solid, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn import_assembly_binds_a_module_scoped_part() {
        // The bound name types as `Part` at module scope (a multi-member assembly, visible
        // to any fn like a fn name) — assigning it to a `Part` let and emitting it check.
        let ok = r#"
            import_assembly asm "vendor/asm.step";
            fn main() { process fdm; let p: Part = asm; emit p; }
        "#;
        let r = typeck(ok);
        assert!(
            !r.has_errors(),
            "import_assembly must bind a Part, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn imported_assembly_part_does_not_cast_to_solid() {
        // An imported assembly is MANY bodies, so it types as `Part` and must NOT cast back
        // to a single `Solid` (the language's Part-does-not-cast-to-Solid rule).
        let bad = r#"
            import_assembly asm "vendor/asm.step";
            fn main() { process fdm; let s: Solid = asm; emit s; }
        "#;
        let r = typeck(bad);
        assert!(
            r.has_errors(),
            "binding an imported assembly Part to a Solid must be a type error"
        );
    }

    #[test]
    fn imported_solid_is_not_a_length() {
        // The imported binding is a `Solid`, NOT a scalar: binding it to a `Length`
        // is a type error (no special-casing — it is an ordinary Solid).
        let bad = r#"
            import_geometry cube "vendor/cube.step";
            fn main() { process fdm; let bad: Length = cube; emit cube; }
        "#;
        let r = typeck(bad);
        assert!(
            r.has_errors(),
            "binding an imported Solid to a Length must be a type error"
        );
    }

    #[test]
    fn deeply_nested_expression_is_rejected_not_a_stack_overflow() {
        let mut deep = String::from("fn f() -> Count { return 1");
        // 400 terms: past this guard's 256-deep limit, inside the parser's E0005 nesting
        // limit (parser::MAX_PARSE_NESTING), which refuses ~5000 terms before an AST exists.
        for _ in 0..400 {
            deep.push_str(" + 1");
        }
        deep.push_str("; }");
        let r = typeck(&deep);
        assert!(r.has_errors(), "an over-deep expression must be rejected");
        let depth_errs = error_messages(&r)
            .iter()
            .filter(|m| m.contains("nested too deeply"))
            .count();
        assert_eq!(
            depth_errs,
            1,
            "expected exactly one nesting-depth error (cascade suppressed), got: {:?}",
            error_messages(&r)
        );
    }

    // -- v2 surface: named/positional/default arguments --------------------

    #[test]
    fn named_args_may_be_reordered() {
        let src = r#"
            fn gear(module: Length, teeth: Count) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(module * teeth, 6.0mm, axis);
            }
            fn f() -> Solid {
                return gear(teeth: 17, module: 2.0mm);
            }
        "#;
        let r = typeck(src);
        assert!(
            !r.has_errors(),
            "reordered named args should type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn a_default_arg_may_be_omitted() {
        let src = r#"
            fn gear(module: Length, pa: Angle = 20deg) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(module, 6.0mm, axis);
            }
            fn f() -> Solid {
                return gear(2.0mm);
            }
        "#;
        let r = typeck(src);
        assert!(
            !r.has_errors(),
            "an omitted defaulted arg should type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn a_missing_required_arg_is_rejected() {
        let src = r#"
            fn gear(module: Length, teeth: Count) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(module * teeth, 6.0mm, axis);
            }
            fn f() -> Solid {
                return gear(module: 2.0mm);
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("missing argument(s): teeth")),
            "a missing required arg must be reported, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn an_unknown_named_arg_is_rejected() {
        let src = r#"
            fn gear(module: Length) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(module, 6.0mm, axis);
            }
            fn f() -> Solid {
                return gear(modul: 2.0mm);
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("has no parameter `modul`")),
            "an unknown named arg must be reported, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn a_duplicate_argument_is_rejected() {
        let src = r#"
            fn gear(module: Length) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(module, 6.0mm, axis);
            }
            fn f() -> Solid {
                return gear(2.0mm, module: 3.0mm);
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("given more than once")),
            "a duplicate (positional + named) arg must be reported, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn a_positional_after_a_named_arg_is_rejected() {
        let src = r#"
            fn gear(module: Length, teeth: Count) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(module * teeth, 6.0mm, axis);
            }
            fn f() -> Solid {
                return gear(module: 2.0mm, 17);
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("positional argument cannot follow a named")),
            "a positional-after-named arg must be reported, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn a_wrong_arg_type_is_rejected_by_name() {
        let src = r#"
            fn gear(module: Length) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(module, 6.0mm, axis);
            }
            fn f() -> Solid {
                return gear(module: 20deg);
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("argument `module`") && m.contains("expects `Length`")),
            "a wrong-typed named arg must be reported, got: {:?}",
            error_messages(&r)
        );
    }

    // -- v2 surface: process / emit / per-part process ---------------------

    #[test]
    fn process_ident_types_as_an_obligation_target() {
        // `obligation(pred, cnc_mill)` must accept any built-in process ident.
        let src = r#"
            fn part() -> Solid {
                let axis: Axis = datum_z();
                let a = cylinder(10.0mm, 6.0mm, axis);
                let b = cylinder(10.0mm, 6.0mm, axis);
                obligation(clearance(a, b) >= 0.2mm, cnc_mill);
                return a;
            }
        "#;
        let r = typeck(src);
        assert!(
            !r.has_errors(),
            "a process ident should be a valid obligation target, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn an_unknown_process_in_main_is_rejected() {
        let src = r#"
            fn main() {
                process plasma;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("not a built-in process")),
            "an unknown process must be reported, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn process_statement_outside_main_is_rejected() {
        let src = r#"
            fn helper() {
                process fdm;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("only set the build default inside `fn main`")),
            "process outside main must be reported, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn emit_requires_a_deliverable() {
        let src = r#"
            fn main() {
                emit 2.0mm;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("expects a deliverable")),
            "emitting a non-deliverable must be reported, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn per_part_process_assignment_typechecks() {
        let src = r#"
            fn part() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(10.0mm, 6.0mm, axis);
            }
            fn main() {
                let body = part();
                body.process = cnc_mill;
                emit body;
            }
        "#;
        let r = typeck(src);
        assert!(
            !r.has_errors(),
            "a per-part process override should type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn per_part_process_must_be_a_process_ident() {
        let src = r#"
            fn part() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(10.0mm, 6.0mm, axis);
            }
            fn main() {
                let body = part();
                body.process = 2.0mm;
                emit body;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("must be a built-in process")),
            "a non-process process assignment must be reported, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn main_must_take_no_parameters() {
        let src = r#"
            fn main(x: Length) {
                emit cylinder(x, 6.0mm, datum_z());
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("`fn main` must take no parameters")),
            "main with parameters must be reported, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn fit_class_recognizer() {
        use crate::units::is_fit_class;
        assert!(is_fit_class("H7"));
        assert!(is_fit_class("g6"));
        assert!(!is_fit_class("foo"));
    }

    // ---- control flow (if / for) ------------------------------------------

    #[test]
    fn if_cond_must_be_bool() {
        // A non-Bool `if` condition is E0110.
        let bad = "fn f() { if 2.0mm { require(true); } }";
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0110"),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn if_bool_cond_ok() {
        // A comparison condition type-checks cleanly.
        let ok = "fn f(a: Count, b: Count) { if a >= b { require(a >= b); } }";
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "a Bool `if` condition must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn for_range_bound_must_be_count() {
        // A Length range bound is E0111.
        let bad = "fn f() { for i in 0..2.0mm { require(i); } }";
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0111"),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn for_range_count_bound_ok() {
        // A Count range type-checks; the loop var is a Count visible in the body.
        let ok = "fn f(n: Count) { for i in 0..n { require(i >= 0); } }";
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "a Count range must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn for_over_non_list() {
        // Iterating a non-list, non-range value is E0112.
        let bad = "fn f() { let n = 5; for x in n { require(x); } }";
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0112"),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn for_over_list_binds_element_type() {
        // `for x in xs` where xs: [Length] binds x: Length in the body.
        let ok = "fn f() { let xs = [2.0mm, 3.0mm]; for x in xs { let y: Length = x; } }";
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "iterating a [Length] should bind x: Length, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn loop_var_does_not_leak_in_typeck() {
        // The loop var is scoped to the body; referencing it after the loop is an
        // unknown identifier (some error is reported, never silently accepted).
        let bad = "fn f() { for i in 0..3 { require(i >= 0); } let y: Count = i; }";
        let r = typeck(bad);
        assert!(
            !error_messages(&r).is_empty(),
            "the loop var must not leak out of the for body"
        );
    }

    #[test]
    fn emit_inside_for_in_main_rejected() {
        // `main` is a flat emit sequence: an `emit` inside a `for` body is
        // rejected (is_main is demoted to false for nested blocks).
        let bad = r#"
            fn main() {
                process fdm;
                for i in 0..3 {
                    emit cylinder(2.0mm, 6.0mm, datum_z());
                }
            }
        "#;
        let r = typeck(bad);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("`emit` may only declare a deliverable inside `fn main`")),
            "emit inside a for in main must be rejected, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn emit_inside_if_in_main_rejected() {
        // The `if` analogue: an `emit` inside an `if` body in main is rejected.
        let bad = r#"
            fn main() {
                process fdm;
                if 1 >= 0 {
                    emit cylinder(2.0mm, 6.0mm, datum_z());
                }
            }
        "#;
        let r = typeck(bad);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("`emit` may only declare a deliverable inside `fn main`")),
            "emit inside an if in main must be rejected, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn process_inside_for_in_main_rejected() {
        // The `process` analogue: a `process` stmt inside a `for` body is rejected.
        let bad = r#"
            fn main() {
                for i in 0..3 {
                    process fdm;
                }
                emit cylinder(2.0mm, 6.0mm, datum_z());
            }
        "#;
        let r = typeck(bad);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("`process` may only set the build default inside `fn main`")),
            "process inside a for in main must be rejected, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn return_inside_if_typechecks() {
        // A `return` inside an `if` branch is checked against the fn's return type,
        // but the strict top-level-return rule still requires a top-level return.
        let ok = r#"
            fn f(c: Bool) -> Count {
                if c { return 1; }
                return 0;
            }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "a return inside an if (plus a top-level return) must type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn spread_into_assembly_ok() {
        // `assembly(..gears)` with `gears: [Solid]` type-checks with NO "expects
        // `Solid`, found `[Solid]`": the spread is typed ONLY in `check_builtin_args`,
        // never through the generic per-index loop. This is the load-bearing
        // verification that the spec's DELETED `infer_expr(Spread) -> List` path stays
        // deleted.
        let ok = r#"
            fn s() -> Solid { let a: Axis = datum_z(); return cylinder(2.0mm, 1.0mm, a); }
            fn f() -> Part {
                let gears: [Solid] = [s(), s(), s()];
                return assembly(..gears);
            }
        "#;
        let r = typeck(ok);
        assert!(
            error_messages(&r).is_empty(),
            "assembly(..gears) over [Solid] must type-check, got: {:?}",
            error_messages(&r)
        );
        assert!(
            !error_messages(&r)
                .iter()
                .any(|m| m.contains("Solid") && m.contains("[Solid]")),
            "no spurious `expects Solid, found [Solid]` may fire, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn spread_on_fixed_builtin_rejected() {
        // A spread into a NON-variadic builtin (`cylinder` is fixed-arity) is E0119:
        // a spread is only valid for a variadic builtin.
        let bad = r#"
            fn f() -> Solid {
                let xs: [Length] = [2.0mm, 1.0mm];
                let a: Axis = datum_z();
                return cylinder(..xs, a);
            }
        "#;
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0119"),
            "a spread into a fixed-arity builtin must be E0119, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn spread_element_type_checked() {
        // The spread's ELEMENT type is checked against the variadic param: spreading
        // a `[Length]` into `assembly` (which wants `Part`) is E0119 — a Length is not
        // assignable to Part.
        let bad = r#"
            fn f() -> Part {
                let lengths: [Length] = [2.0mm, 3.0mm];
                return assembly(..lengths);
            }
        "#;
        let r = typeck(bad);
        assert!(
            error_codes(&r).iter().any(|c| c == "E0119"),
            "a spread whose element is not assignable to the variadic param must be \
             E0119, got: {:?}",
            r.diagnostics
        );
    }
}
