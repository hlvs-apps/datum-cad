//! The abstract syntax tree for datum cad (LANGUAGE v2).
//!
//! v2 replaces v1's top-level `param`/`target` header with a `main` entry point,
//! function arguments (with defaults), Go-style modules, `pub` visibility, named
//! call arguments, `::` path access, and a per-part `process` field. The AST
//! below is the SURFACE of v2; it lowers to the SAME IR as v1 (the geometry
//! kernel, obligation discharge, norm parts, assembly solver, and optimizer are
//! unchanged) — see [`crate::eval`] / [`crate::typeck`] for the lowering.
//!
//! Every node carries a [`Span`] for diagnostics. The convention:
//! - Leaf and compound nodes that need a location store a `span` field, OR are
//!   wrapped in [`Spanned<T>`] by their parent. We use `Spanned<T>` for things
//!   that are conceptually "a T at a location" (expressions, statements, type
//!   expressions), and inline `span` fields for the larger declaration structs.
//!
//! Reserved-callee note: `require`, `ensure`, `obligation`, `provide`, and
//! `connect` are NOT special AST nodes. They parse as ordinary [`Expr::Call`]
//! with a callee [`Expr::Ident`] whose name is reserved. The static checker
//! ([`crate::check`]) special-cases them by name. This keeps the grammar tiny,
//! exactly as the design doc requires.
//!
//! v2 surface notes:
//! - `process <ident> [{ settings }];`, `emit <expr>;`, and `lhs.field = expr;` are real
//!   statements ([`Stmt::Process`] / [`Stmt::Emit`] / [`Stmt::Assign`]). They
//!   are NOT calls, so the grammar disambiguates them up front.
//! - `module::name` is an [`Expr::Path`] — a qualified reference into an imported
//!   module. A bare `name` stays an [`Expr::Ident`].
//! - Built-in process idents (`fdm`/`sla`/`cnc_mill`/`turning`/`casting`) lex as
//!   plain identifiers; the process table lives on the Rust side (eval/typeck).

use crate::span::{Span, Spanned};

pub mod walk;

/// A whole compilation unit (one `.datum` file): a sequence of top-level items.
pub type Program = Vec<Item>;

/// Item visibility. `pub` items are exported from their module (visible to
/// importing modules); the default is private (visible only within the module).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Visibility {
    /// Visible only within the declaring module (the default).
    Private,
    /// Exported — visible to importing modules via `module::name`.
    Public,
}

impl Visibility {
    /// Whether this item is exported (`pub`).
    pub fn is_public(self) -> bool {
        matches!(self, Visibility::Public)
    }
}

/// A top-level item.
#[derive(Clone, Debug, PartialEq)]
pub enum Item {
    /// `import "relative/path";`
    Import(ImportDecl),
    /// `import_geometry <name> "relative/path";` — bind a module-scoped, immutable
    /// foreign B-rep (a `Solid`) from an external STEP/STL asset (Pillar 5).
    ImportGeometry(ImportGeometryDecl),
    /// `import_assembly <name> "relative/path.step";` — bind a module-scoped, immutable
    /// MULTI-BODY foreign B-rep (a `Part`) from an external STEP asset, exploded at
    /// measure/lower time into N distinct, non-fused members (assembly-motion inference
    /// M0). The sibling of [`Item::ImportGeometry`]: one solid vs many.
    ImportAssembly(ImportAssemblyDecl),
    /// `import_font <name> "relative/path.ttf";`: bind a font file of the project.
    ImportFont(ImportFontDecl),
    /// `pub? struct Name { field: Type, ... }`
    Struct(StructDecl),
    /// `pub? fn name(args) -> Ret { body }`
    Fn(FnDecl),
    /// `context name: Type = default;` — a module-level CONTEXT parameter
    /// ([`crate::context`]). It lowers to ordinary function parameters: every
    /// function of the module that reads it (directly or through a call) gets a
    /// leading [`FnParam`] with [`FnParam::context`] set, and every call between
    /// functions of modules declaring the same context passes it on. The item
    /// stays in the flat program for the tools (configure, the parametric export).
    Context(ContextDecl),
}

impl Item {
    /// The full source span of this item.
    pub fn span(&self) -> Span {
        match self {
            Item::Import(d) => d.span,
            Item::ImportGeometry(d) => d.span,
            Item::ImportAssembly(d) => d.span,
            Item::ImportFont(d) => d.span,
            Item::Struct(d) => d.span,
            Item::Fn(d) => d.span,
            Item::Context(d) => d.span,
        }
    }

    /// The declared name of this item, or `None` for an `import` (which names a
    /// path, not a binding).
    pub fn name(&self) -> Option<&str> {
        match self {
            Item::Import(_) => None,
            Item::ImportGeometry(d) => Some(&d.name.node),
            Item::ImportAssembly(d) => Some(&d.name.node),
            Item::ImportFont(d) => Some(&d.name.node),
            Item::Struct(d) => Some(&d.name.node),
            Item::Fn(d) => Some(&d.name.node),
            Item::Context(d) => Some(&d.name.node),
        }
    }

    /// This item's visibility. `import` is always considered private (it binds
    /// nothing exportable); an `import_geometry` binding is module-private (it is a
    /// fixed local asset, like a private `let`, not an exported symbol).
    pub fn visibility(&self) -> Visibility {
        match self {
            Item::Import(_)
            | Item::ImportGeometry(_)
            | Item::ImportAssembly(_)
            | Item::ImportFont(_)
            | Item::Context(_) => Visibility::Private,
            Item::Struct(d) => d.vis,
            Item::Fn(d) => d.vis,
        }
    }
}

/// `import "relative/path";`
///
/// Pulls in another module (a sibling directory). The imported module's `pub`
/// names are then referenced qualified with `::` (`drivetrain::gearbox(...)`).
/// `module` is the last path segment — the name used to qualify (`drivetrain`).
#[derive(Clone, Debug, PartialEq)]
pub struct ImportDecl {
    /// The raw import path string, exactly as written (without quotes).
    pub path: Spanned<String>,
    /// The module alias derived from the path's last segment (the name used in
    /// `alias::item`). Computed by the parser from `path`.
    pub module: String,
    pub span: Span,
}

/// `import_geometry <name> "relative/path";`
///
/// Reference an externally-supplied B-rep (STEP/STL) as an IMMUTABLE, module-scoped
/// reference `Solid` (Pillar 5 Approach A). The path reuses the same [`Token::Str`]
/// and passes through the same E0389 project-root
/// sandbox as `import`; the bound `name` is a full first-class `Solid` (measurable,
/// boolean-able, connectable) that no in-place editor may mutate.
///
/// The file is read at LOWER time, never in the evaluator (the no-I/O-in-eval rule);
/// the evaluator only records the (sandbox-validated) path on a leaf IR node.
#[derive(Clone, Debug, PartialEq)]
pub struct ImportGeometryDecl {
    /// The module-scoped name the imported solid binds to.
    pub name: Spanned<String>,
    /// The asset FILE path. As parsed it is the written project-relative path up to
    /// its first `#` (see [`ImportGeometryDecl::product`]); the module loader decides
    /// the file / product split with the filesystem and REWRITES it in place to the
    /// sandbox-validated canonical (absolute) FILE path, so the lowerer can read it at
    /// build time without re-resolving the project root. Never re-split: a `#` in it
    /// (a project directory `proj#2/`, a file `bracket#2.step`) is part of the name.
    pub path: Spanned<String>,
    /// The STEP product selector (`"file.stp#product"`), carried apart from the path.
    /// The parser splits the written string at its FIRST `#` (lossless: `path#product`
    /// is the written string; `Some("")` for a trailing `#`). The module loader then
    /// re-decides with the filesystem ([`ImportGeometryDecl::written`]): no product when
    /// the whole written path names an existing file, else the LAST `#` whose prefix
    /// names one, else (nothing exists) the parser's first-`#` split; an empty selector
    /// is `None`.
    pub product: Option<String>,
    /// The PROJECT ROOT (canonical, absolute) the asset must stay inside, captured at
    /// module-load time so the lowerer can RE-VALIDATE the (now-existing) asset path
    /// against it at build time — closing the TOCTOU window where a missing in-tree
    /// intermediate directory is swapped for an out-of-tree symlink between check and
    /// build (E0458). `None` only for a not-yet-rooted loader (which bounds nothing);
    /// the loader always sets the root before any item is rewritten.
    pub root: Option<String>,
    pub span: Span,
}

impl ImportGeometryDecl {
    /// The asset string as WRITTEN (`path#product`), before the module loader rewrote
    /// the path — what the loader re-splits with the filesystem and what its
    /// diagnostics quote. After the rewrite it is the resolved `file#product`.
    pub fn written(&self) -> String {
        written_asset(&self.path.node, self.product.as_deref())
    }
}

/// `path#product` (or `path`): the inverse of the parser's first-`#` split.
fn written_asset(path: &str, product: Option<&str>) -> String {
    match product {
        Some(p) => format!("{path}#{p}"),
        None => path.to_string(),
    }
}

/// `import_assembly <name> "relative/path.step";`
///
/// Reference an externally-supplied MULTI-BODY B-rep (a STEP with several solids) as an
/// IMMUTABLE, module-scoped reference `Part` (assembly-motion inference M0). The path
/// reuses the same [`Token::Str`] and passes through the same E0389 project-root sandbox
/// as `import`/`import_geometry`; the bound `name` is a first-class `Part` whose distinct,
/// NON-FUSED members are separated at MEASURE/LOWER time by exploding the STEP's
/// `TopAbs_SOLID`s (never in the evaluator — the no-I/O-in-eval rule; the evaluator only
/// records the sandbox-validated path on ONE opaque leaf, arity UNKNOWN until the kernel
/// opens the file). Field layout mirrors [`ImportGeometryDecl`] exactly.
#[derive(Clone, Debug, PartialEq)]
pub struct ImportAssemblyDecl {
    /// The module-scoped name the imported assembly binds to.
    pub name: Spanned<String>,
    /// The asset FILE path. As parsed it is the written project-relative path up to its
    /// first `#`; the module loader REWRITES it in place to the sandbox-validated
    /// canonical (absolute) FILE path (never re-split — see [`ImportGeometryDecl::path`]).
    pub path: Spanned<String>,
    /// A `#product` selector, split exactly as [`ImportGeometryDecl::product`]. An
    /// `import_assembly` takes none: the evaluator rejects a `Some` (E0447).
    pub product: Option<String>,
    /// The PROJECT ROOT (canonical, absolute) the asset must stay inside, captured at
    /// module-load time for the build-time TOCTOU re-validation (E0458). `None` only for a
    /// not-yet-rooted loader.
    pub root: Option<String>,
    pub span: Span,
}

impl ImportAssemblyDecl {
    /// The asset string as WRITTEN (`path#product`) — see [`ImportGeometryDecl::written`].
    pub fn written(&self) -> String {
        written_asset(&self.path.node, self.product.as_deref())
    }
}

/// `import_font <name> "relative/path.ttf";`
///
/// A TrueType or OpenType font file of the project, bound to a module-scoped `Font`. The path
/// passes the same E0389 project-root sandbox as `import`. The module loader reads the file, as it
/// reads the sources, so the evaluator stays without I/O.
#[derive(Clone, Debug, PartialEq)]
pub struct ImportFontDecl {
    /// The module-scoped name the font binds to.
    pub name: Spanned<String>,
    /// The path as written; the module loader rewrites it to the canonical (absolute) one.
    pub path: Spanned<String>,
    /// The font, from the module loader. `None` in a program that did not come through the
    /// loader, or when the loader could not use the file and said so (`E0544`).
    pub font: Option<crate::text::Font>,
    pub span: Span,
}

/// `context name: Type = default;` — a module-level context parameter.
///
/// Declared once per module; every function of the module may read `name` without
/// declaring it. It is passed down automatically to every call into a function of a
/// module that declares the same context (same name and type), it cannot be set
/// inside such a module, and it is set by NAMED argument (`name: value`) only where
/// the module is entered from outside (`fn main`, or a module that does not declare
/// it); omitted there, it is `default`. See [`crate::context`] for the lowering.
#[derive(Clone, Debug, PartialEq)]
pub struct ContextDecl {
    /// The context's name — the name functions read and the named argument that
    /// sets it. Never mangled.
    pub name: Spanned<String>,
    pub ty: TypeExpr,
    /// The default value: evaluated (in the declaring module, with no locals in
    /// scope) when the module is entered without the context being set.
    pub default: Expr,
    /// The mangling prefix of the declaring module (`""` for the entry module),
    /// filled by the module loader — functions of that module are `prefix·name`.
    pub module: String,
    /// Its DESCRIPTION: the `///` doc comment written for it ([`crate::doc`]) — the
    /// description of the group of parameters it flattens into.
    pub doc: Option<String>,
    pub span: Span,
}

/// `pub? struct Name { field: Type, ... }`
///
/// Structs declare typed interface signatures (e.g. `Bore`, `GearMesh`) as well
/// as plain data records.
#[derive(Clone, Debug, PartialEq)]
pub struct StructDecl {
    pub vis: Visibility,
    pub name: Spanned<String>,
    pub fields: Vec<StructField>,
    pub span: Span,
}

/// A single `field: Type` member of a struct declaration.
#[derive(Clone, Debug, PartialEq)]
pub struct StructField {
    pub name: Spanned<String>,
    pub ty: TypeExpr,
    /// Its DESCRIPTION: the `///` doc comment written for it ([`crate::doc`]); it also
    /// describes the constructor parameter of the same name.
    pub doc: Option<String>,
    pub span: Span,
}

/// `pub? fn name(p: T [= default], ...) -> Ret { stmts }`
#[derive(Clone, Debug, PartialEq)]
pub struct FnDecl {
    pub vis: Visibility,
    pub name: Spanned<String>,
    pub params: Vec<FnParam>,
    /// Return type. `None` means no `-> T` was written (unit return).
    pub ret: Option<TypeExpr>,
    pub body: Block,
    pub span: Span,
}

impl FnDecl {
    /// Whether this is the entry point (`fn main`). The entry module is the one
    /// declaring `main`; it sets the default process and lists deliverables.
    pub fn is_main(&self) -> bool {
        self.name.node == "main"
    }
}

/// A single formal parameter `name: Type [= default]` in a function signature.
///
/// v2 parameters may carry a DEFAULT value (replacing v1's `param` defaults): a
/// parameter with `Some(default)` may be omitted at the call site. There is NO
/// "defaults must come last" rule — because calls accept NAMED arguments, any
/// parameter ordering remains callable, so a defaulted parameter may precede a
/// required one. The lowering binds each omitted argument from its default.
#[derive(Clone, Debug, PartialEq)]
pub struct FnParam {
    pub name: Spanned<String>,
    pub ty: TypeExpr,
    /// The default value expression, if the parameter was written `name: T = e`.
    pub default: Option<Expr>,
    /// Whether this is a module CONTEXT parameter inserted by [`crate::context`]
    /// (never written in source): it is bound by NAME only — a positional argument
    /// never binds it — and its default is the context's declared default.
    pub context: bool,
    /// Its DESCRIPTION: the `///` doc comment written for it ([`crate::doc`]) — what an
    /// export shows next to the parameter (a Fusion user parameter's comment). A context
    /// parameter carries its context's.
    pub doc: Option<String>,
    pub span: Span,
}

impl FnParam {
    /// Whether this parameter has a default (and so may be omitted at a call).
    pub fn has_default(&self) -> bool {
        self.default.is_some()
    }
}

/// A brace-delimited block of statements, optionally ending in a `return`.
#[derive(Clone, Debug, PartialEq)]
pub struct Block {
    pub stmts: Vec<Stmt>,
    pub span: Span,
}

/// The iterable in a `for` loop: an integer range or a list expression.
#[derive(Clone, Debug, PartialEq)]
pub enum ForIter {
    /// `lo..hi` — a half-open integer range (lo inclusive, hi exclusive).
    Range { start: Expr, end: Expr },
    /// `some_list` — iterate a list value's elements in order.
    List(Expr),
}

/// A statement inside a function body.
#[derive(Clone, Debug, PartialEq)]
pub enum Stmt {
    /// `let name: Type = expr;` — the type annotation is optional.
    Let {
        name: Spanned<String>,
        ty: Option<TypeExpr>,
        value: Expr,
        span: Span,
    },
    /// `return expr;`
    Return { value: Expr, span: Span },
    /// `process <ident>;` / `process <ident> { field: expr, … };` — sets the build's
    /// DEFAULT process and, with a block, the design's process SETTINGS (W2,
    /// `process fdm { infill: 0.2, perimeters: 3 };`). Only meaningful in `fn main`;
    /// the lowering rejects it elsewhere. `process` is the named process ident
    /// (`fdm`, `cnc_mill`, ...); `settings` is empty for the bare form.
    Process {
        process: Spanned<String>,
        settings: Vec<FieldInit>,
        span: Span,
    },
    /// `emit <expr>;` — declares a build deliverable (a `Solid` or `Part`). Only
    /// meaningful in `fn main`; `main` may emit several.
    Emit { value: Expr, span: Span },
    /// `target.field = value;` — a field assignment. The fields v2 assigns are the
    /// per-part `process` (`part.process = cnc_mill;`, `= fdm { infill: 1.0 };`) and
    /// `material` (`part.material = petg;`), but the grammar keeps it general (a
    /// place expr `=` value); the lowering validates the target.
    Assign {
        target: Expr,
        value: Expr,
        span: Span,
    },
    /// `target.name = "3-BS-A-2001_Kopf";` — a part's NAME (LANGUAGE.md §7.5): the one
    /// assignment whose value is a string literal (never a text that is bound or
    /// computed). The parser accepts any target; typeck / eval require
    /// `<part>.name` (or `<list of parts>.name`).
    Name {
        target: Expr,
        /// The literal's text (quotes stripped) and the literal's span.
        name: Spanned<String>,
        span: Span,
    },
    /// A bare expression statement, e.g. `require(...);`, `connect(...);`.
    Expr { expr: Expr, span: Span },
    /// `if cond { .. } else { .. }` — a statement (NOT an expression; mirrors how
    /// `=` is statement-level). `else` is optional. A statement-`if` produces no
    /// value, so `let x = if c {..} else {..};` is intentionally NOT supported.
    If {
        cond: Expr,
        then_block: Block,
        else_block: Option<Block>,
        span: Span,
    },
    /// `for v in <iter> { .. }` — a bounded loop. Runs at eval time and emits the
    /// same IR as the hand-unrolled equivalent. Fuel-bounded: every iteration
    /// spends fuel FIRST, so even an empty body over a huge range terminates.
    For {
        var: Spanned<String>,
        iter: ForIter,
        body: Block,
        span: Span,
    },
    /// `let (a, b, ...) = expr;` — tuple destructuring (arity >= 2). A separate
    /// statement from the single-name `Let` so the two stay grammatically
    /// distinct (a one-name `let (a)` is a targeted parse error, not sugar).
    LetTuple {
        names: Vec<Spanned<String>>,
        ty: Option<TypeExpr>,
        value: Expr,
        span: Span,
    },
}

impl Stmt {
    pub fn span(&self) -> Span {
        match self {
            Stmt::Let { span, .. } => *span,
            Stmt::Return { span, .. } => *span,
            Stmt::Process { span, .. } => *span,
            Stmt::Emit { span, .. } => *span,
            Stmt::Assign { span, .. } => *span,
            Stmt::Name { span, .. } => *span,
            Stmt::Expr { span, .. } => *span,
            Stmt::If { span, .. } => *span,
            Stmt::For { span, .. } => *span,
            Stmt::LetTuple { span, .. } => *span,
        }
    }
}

/// An expression. Wrapped in [`Spanned`] via the `span` accessor on the inner
/// kind. We store the span inline on each variant's data where it is a compound
/// node, and provide [`Expr::span`].
#[derive(Clone, Debug, PartialEq)]
pub enum Expr {
    /// A numeric literal with an optional unit suffix: `2.0mm`, `20deg`, `2.0`.
    /// `value` is the parsed magnitude; `unit` is the raw suffix ("mm", "deg",
    /// "rad") or empty for a bare real. The `units` stage maps the suffix to a
    /// `Dimension`.
    Number {
        value: f64,
        unit: String,
        span: Span,
    },
    /// A bare integer literal (a `Count`): `17`.
    Int { value: i64, span: Span },
    /// A text: `"M6"` (its escapes resolved).
    Str { value: String, span: Span },
    /// An identifier reference: a variable, fn argument, fn, struct, fit class
    /// (`H7`), or process ident (`fdm`).
    Ident { name: String, span: Span },
    /// A qualified path into an imported module: `drivetrain::gearbox`. `module`
    /// is the import alias (path's last segment); `name` is the `pub` item.
    Path {
        module: Spanned<String>,
        name: Spanned<String>,
        span: Span,
    },
    /// A binary operation: `a + b`, `a >= b`, `module * teeth`.
    Binary {
        op: BinOp,
        lhs: Box<Expr>,
        rhs: Box<Expr>,
        span: Span,
    },
    /// A unary negation: `-x`.
    Unary {
        op: UnOp,
        operand: Box<Expr>,
        span: Span,
    },
    /// A function/builtin call: `foo(a, b)`, `require(...)`, `cylinder(...)`,
    /// `drivetrain::gear(module: 2.0mm, teeth: 17)`. The callee is an expression
    /// (normally an [`Expr::Ident`] or [`Expr::Path`]); reserved callee names are
    /// interpreted by the static checker. Arguments may be positional or named
    /// (see [`Arg`]).
    Call {
        callee: Box<Expr>,
        args: Vec<Arg>,
        span: Span,
    },
    /// Field access: `body.inner`, `g1.axis`, `part.process`. In M0 these are
    /// symbolic construction-history names resolved pre-kernel.
    Field {
        base: Box<Expr>,
        field: Spanned<String>,
        span: Span,
    },
    /// A struct literal: `Bore { d: bore, fit: H7 }`, or a QUALIFIED one naming a
    /// `pub struct` of an imported module, `lib::Seat { d: 1mm }` (`module` = the import
    /// alias; the module loader resolves it to the struct's flat symbol and clears it).
    StructLit {
        module: Option<Spanned<String>>,
        name: Spanned<String>,
        fields: Vec<FieldInit>,
        span: Span,
    },
    /// A list literal: `[a, b, c]` (possibly empty `[]`).
    List { elems: Vec<Expr>, span: Span },
    /// A list COMPREHENSION (W3): `[elem for var in lo..hi]` or `[elem for var in xs]`
    /// — `elem` evaluated once per value of `var` (the integers of the half-open range,
    /// or the list's elements, in order), collected into a list. `var` is visible in
    /// `elem` only. Fuel-metered per element and length-capped
    /// ([`crate::eval::MAX_COMPREHENSION_LEN`], `E0497`), like a `for` loop.
    ListComp {
        elem: Box<Expr>,
        var: Spanned<String>,
        iter: Box<ForIter>,
        span: Span,
    },
    /// A tuple literal: `(a, b)` — arity >= 2 (a 1-paren is just grouping).
    Tuple { elems: Vec<Expr>, span: Span },
    /// Indexing: `base[index]`.
    Index {
        base: Box<Expr>,
        index: Box<Expr>,
        span: Span,
    },
    /// A list spread `..xs`, valid ONLY in call-argument position. It flattens its
    /// list operand's elements into the surrounding variadic call (`assembly(..gears)`).
    /// Produced exclusively by the parser's `spread_arg` alternative inside an arg
    /// list; any other position is a parse error.
    Spread { list: Box<Expr>, span: Span },
}

impl Expr {
    /// The source span of this expression.
    pub fn span(&self) -> Span {
        match self {
            Expr::Number { span, .. } => *span,
            Expr::Int { span, .. } => *span,
            Expr::Str { span, .. } => *span,
            Expr::Ident { span, .. } => *span,
            Expr::Path { span, .. } => *span,
            Expr::Binary { span, .. } => *span,
            Expr::Unary { span, .. } => *span,
            Expr::Call { span, .. } => *span,
            Expr::Field { span, .. } => *span,
            Expr::StructLit { span, .. } => *span,
            Expr::List { span, .. } => *span,
            Expr::ListComp { span, .. } => *span,
            Expr::Tuple { span, .. } => *span,
            Expr::Index { span, .. } => *span,
            Expr::Spread { span, .. } => *span,
        }
    }
}

/// A call argument: positional (`gear(2.0mm, 17)`) or named (`gear(module:
/// 2.0mm, teeth: 17)`).
///
/// Named arguments may be reordered; defaults fill omitted arguments. The
/// lowering ([`crate::eval`]) binds each argument to a formal parameter — by
/// position for a positional arg, by name for a named arg.
#[derive(Clone, Debug, PartialEq)]
pub struct Arg {
    /// The parameter name for a NAMED argument (`name: expr`), else `None` for a
    /// positional argument.
    pub name: Option<Spanned<String>>,
    /// The argument value.
    pub value: Expr,
    pub span: Span,
}

impl Arg {
    /// A positional argument (no leading `name:`).
    pub fn positional(value: Expr) -> Self {
        let span = value.span();
        Arg {
            name: None,
            value,
            span,
        }
    }

    /// Whether this argument is named (`name: expr`).
    pub fn is_named(&self) -> bool {
        self.name.is_some()
    }
}

/// A `field: expr` initializer, used by struct literals.
#[derive(Clone, Debug, PartialEq)]
pub struct FieldInit {
    pub name: Spanned<String>,
    pub value: Expr,
    pub span: Span,
}

/// A type annotation, e.g. `Length`, `Count`, `Angle`, `Solid`, `Part`, `Axis`,
/// `FitClass`, or a user struct name like `Bore`.
///
/// In v2 (as in M0) all type expressions are simple named types; we keep this an
/// enum (not a bare `String`) so it can grow (generics, etc.) without breaking
/// callers.
#[derive(Clone, Debug, PartialEq)]
pub enum TypeExpr {
    /// A named type: the identifier and its span.
    Named { name: String, span: Span },
    /// A homogeneous list type `[T]`.
    List { elem: Box<TypeExpr>, span: Span },
    /// A heterogeneous, fixed-arity tuple type `(T, U, ...)` — arity >= 2.
    Tuple { elems: Vec<TypeExpr>, span: Span },
    /// A QUALIFIED type naming a `pub struct` of an imported module: `lib::Seat`
    /// (`module` = the import alias). The module loader rewrites it to a
    /// [`TypeExpr::Named`] of the struct's flat symbol.
    Path {
        module: Spanned<String>,
        name: Spanned<String>,
        span: Span,
    },
}

impl TypeExpr {
    pub fn span(&self) -> Span {
        match self {
            TypeExpr::Named { span, .. } => *span,
            TypeExpr::List { span, .. } => *span,
            TypeExpr::Tuple { span, .. } => *span,
            TypeExpr::Path { span, .. } => *span,
        }
    }

    /// A synthetic name for diagnostics / legacy test call-sites. This is NOT
    /// load-bearing for resolution — [`crate::typeck`] matches on the node
    /// directly (see `resolve_type_expr`), so a `List`/`Tuple` type never
    /// resolves through this synthetic.
    pub fn name(&self) -> &str {
        match self {
            TypeExpr::Named { name, .. } => name,
            TypeExpr::List { .. } => "[..]",
            TypeExpr::Tuple { .. } => "(..)",
            TypeExpr::Path { name, .. } => &name.node,
        }
    }
}

/// Binary operators.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    /// `>=`
    Ge,
    /// `>`
    Gt,
    /// `<=`
    Le,
    /// `<`
    Lt,
    /// `==` (tolerance-band approx_eq for dimensioned values, never exact float)
    Eq,
}

impl BinOp {
    /// Whether this operator yields a boolean (a comparison).
    pub fn is_comparison(self) -> bool {
        matches!(
            self,
            BinOp::Ge | BinOp::Gt | BinOp::Le | BinOp::Lt | BinOp::Eq
        )
    }

    /// A symbol for diagnostics.
    pub fn symbol(self) -> &'static str {
        match self {
            BinOp::Add => "+",
            BinOp::Sub => "-",
            BinOp::Mul => "*",
            BinOp::Div => "/",
            BinOp::Ge => ">=",
            BinOp::Gt => ">",
            BinOp::Le => "<=",
            BinOp::Lt => "<",
            BinOp::Eq => "==",
        }
    }
}

/// Unary operators.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UnOp {
    /// Arithmetic negation `-x`.
    Neg,
}
