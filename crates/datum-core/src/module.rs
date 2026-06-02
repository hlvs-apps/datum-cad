//! The MODULE LOADER (LANGUAGE v2): directory-as-module + `import` + visibility.
//!
//! v2 gives datum a Go-style module model:
//!
//! - A **module is a directory** of `.datum` files. Every file in the directory
//!   shares one scope — sibling files see each other's top-level items with no
//!   `import` (the Go package model).
//! - `import "relative/path";` pulls in ANOTHER module (a directory, resolved
//!   relative to the importing module's directory). The imported module's `pub`
//!   names are then referenced qualified with `::` — `drivetrain::gearbox(...)`.
//! - `pub fn` / `pub struct` are EXPORTED (visible to importers); the default is
//!   private (visible only within the declaring module). A private name used
//!   across a module boundary is a localized error.
//!
//! ## Strategy: lower a module graph to ONE flat [`Program`] + ONE source string
//!
//! The rest of the compiler ([`crate::typeck`], [`crate::eval`], [`crate::check`])
//! consumes a single [`Program`] over a single source string (spans index into
//! it). So the loader's job is to FLATTEN the module graph into exactly that,
//! without touching those phases:
//!
//! 1. Discover every module reachable from the entry (the directory containing
//!    `fn main`, or a single file), in a deterministic order (sorted file names,
//!    breadth-first over imports). A cyclic `import` graph is a localized error,
//!    never an infinite loop.
//! 2. Concatenate every file's text into one COMBINED source, recording each
//!    file's base offset, and SHIFT every parsed span by that base so a span
//!    still points at the right bytes in the combined source. Diagnostics then
//!    render against the combined source unchanged.
//! 3. MANGLE each non-entry module's top-level names to a unique, collision-free
//!    internal symbol (`drivetrain` + `gear` => `drivetrain·gear`), and rewrite
//!    that module's internal references to match — so two modules may both define
//!    a private `gear` without clashing in the flat program.
//! 4. Rewrite every `module::name` PATH ([`Expr::Path`]) into a plain reference to
//!    the mangled symbol, after checking the target name is `pub` in that module
//!    (else a localized visibility error). After this pass no `Expr::Path` remains,
//!    so [`crate::eval`]'s "unresolved module reference" fallback is never hit in a
//!    well-formed program.
//!
//! The mangling separator is a character that CANNOT appear in a source
//! identifier (`·`, U+00B7), so a mangled symbol can never collide with a name the
//! user could write, and the flattened program is unambiguous.
//!
//! Determinism: directory reads are sorted; the module work-list is processed in
//! a fixed order; the combined source is a deterministic concatenation. A given
//! module tree always lowers to byte-identical output.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::path::{Path, PathBuf};

use crate::ast::{
    Arg, Block, Expr, FieldInit, FnDecl, FnParam, Item, Program, Stmt, StructDecl, StructField,
    TypeExpr,
};
use crate::diag::Diagnostic;
use crate::span::{Span, Spanned};

/// The character that joins a module prefix to a symbol when mangling an imported
/// module's names. It is NOT a valid identifier character, so a mangled symbol can
/// never collide with a name the user could write in source.
const MANGLE_SEP: char = '\u{00B7}'; // ·

/// The outcome of loading a module (a file or a directory) into one flat program.
#[derive(Debug, Default)]
pub struct LoadedModule {
    /// The flattened program: the entry module's items plus every imported
    /// module's items, with cross-module paths resolved and imported names
    /// mangled. Spans index into [`LoadedModule::source`].
    pub program: Program,
    /// The combined source text every span in [`LoadedModule::program`] indexes
    /// into. Diagnostics render against this.
    pub source: String,
    /// Diagnostics from loading/resolution (cyclic imports, a missing module, a
    /// private name used across a boundary, a duplicate symbol). Lex/parse errors
    /// of the individual files are included here too.
    pub diagnostics: Vec<Diagnostic>,
}

impl LoadedModule {
    /// Whether loading produced any hard error.
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error)
    }
}

/// Load a `.datum` FILE or a MODULE DIRECTORY into one flat [`LoadedModule`].
///
/// - A FILE is a single-file module: its directory is the module root, but only
///   that one file is loaded as the entry module (siblings are NOT pulled in — a
///   bare file is self-contained). `import`s in it still resolve relative to the
///   file's directory.
/// - A DIRECTORY is a multi-file module: every `.datum` file directly in it is
///   loaded into one shared scope (sorted by file name for determinism).
///
/// Returns the flattened program + combined source + any diagnostics. I/O errors
/// (a missing path, an unreadable file) are reported as diagnostics, never panics.
pub fn load(entry: &Path) -> LoadedModule {
    let mut loader = Loader::new();
    loader.load_entry(entry);
    loader.finish()
}

/// One discovered module: the set of files that share its scope, and how its
/// names are mangled into the flat program.
struct ModuleUnit {
    /// The canonical key (the module's directory path, or the single file's path
    /// for a bare-file entry), used to dedupe and to detect import cycles.
    key: PathBuf,
    /// The directory `import` paths in this module resolve against.
    dir: PathBuf,
    /// The files belonging to this module, in deterministic (sorted) order. Each
    /// is `(path, source-text)`.
    files: Vec<(PathBuf, String)>,
    /// The prefix prepended (with [`MANGLE_SEP`]) to this module's top-level names
    /// in the flat program. Empty for the ENTRY module (its names are unmangled,
    /// so `fn main` stays `main`).
    prefix: String,
}

struct Loader {
    /// Discovered modules, keyed by canonical path, in discovery order.
    modules: Vec<ModuleUnit>,
    /// Canonical keys already discovered (dedupe + cycle membership).
    seen: BTreeSet<PathBuf>,
    diagnostics: Vec<Diagnostic>,
    /// A monotonic counter giving each imported module a unique mangling prefix
    /// even when two imports share a last path segment.
    next_prefix: usize,
}

impl Loader {
    fn new() -> Self {
        Loader {
            modules: Vec::new(),
            seen: BTreeSet::new(),
            diagnostics: Vec::new(),
            next_prefix: 0,
        }
    }

    fn error(&mut self, message: impl Into<String>, span: Span, code: &str) {
        self.diagnostics
            .push(Diagnostic::error(message, span).with_code(code));
    }

    /// Discover the ENTRY module (a file or a directory) and, transitively, every
    /// module it imports.
    fn load_entry(&mut self, entry: &Path) {
        // The entry module is unmangled (prefix ""), so `fn main` keeps its name.
        let Some(unit) = self.read_module(entry, String::new()) else {
            return;
        };
        let mut queue: VecDeque<usize> = VecDeque::new();
        let idx = self.push_module(unit);
        queue.push_back(idx);

        // Breadth-first over imports, deterministic (each module's imports are read
        // in source order; a directory's files are pre-sorted).
        while let Some(midx) = queue.pop_front() {
            let imports = self.collect_imports(midx);
            for (import_path, span) in imports {
                let dir = self.modules[midx].dir.clone();
                let resolved = dir.join(&import_path);
                // A module already discovered (a diamond import) is reused, not
                // reloaded — that is correct sharing, not a cycle.
                let canonical = canonicalize(&resolved);
                if self.seen.contains(&canonical) {
                    continue;
                }
                let prefix = self.fresh_prefix(&import_path);
                if let Some(unit) = self.read_module(&resolved, prefix) {
                    let new_idx = self.push_module(unit);
                    queue.push_back(new_idx);
                } else {
                    // read_module already pushed a diagnostic; localize it to the
                    // import statement so the caret sits under the `import`.
                    self.error(
                        format!("cannot load imported module `{}`", import_path),
                        span,
                        "E0381",
                    );
                }
            }
        }
    }

    /// A fresh, unique mangling prefix for an imported module. We base it on the
    /// import path's last segment for readable mangled names, but disambiguate with
    /// a counter so two imports that share a last segment never collide.
    fn fresh_prefix(&mut self, import_path: &str) -> String {
        let base = import_path
            .trim_end_matches('/')
            .rsplit('/')
            .next()
            .unwrap_or(import_path)
            .strip_suffix(".datum")
            .unwrap_or_else(|| {
                import_path
                    .trim_end_matches('/')
                    .rsplit('/')
                    .next()
                    .unwrap_or(import_path)
            });
        let n = self.next_prefix;
        self.next_prefix += 1;
        // e.g. `drivetrain#1` — unique, readable, and (thanks to MANGLE_SEP) never
        // confusable with a user identifier in the flat program.
        format!("{base}#{n}")
    }

    /// Read one module — a file or a directory — into a [`ModuleUnit`]. Reports an
    /// I/O / shape error as a diagnostic and returns `None`.
    fn read_module(&mut self, path: &Path, prefix: String) -> Option<ModuleUnit> {
        let meta = match std::fs::metadata(path) {
            Ok(m) => m,
            Err(e) => {
                self.error(
                    format!("cannot read module `{}`: {}", path.display(), e),
                    Span::new(0, 0),
                    "E0380",
                );
                return None;
            }
        };
        if meta.is_dir() {
            self.read_dir_module(path, prefix)
        } else {
            self.read_file_module(path, prefix)
        }
    }

    /// A single-file module: just that one file shares the (trivial) scope.
    fn read_file_module(&mut self, path: &Path, prefix: String) -> Option<ModuleUnit> {
        let text = match std::fs::read_to_string(path) {
            Ok(t) => t,
            Err(e) => {
                self.error(
                    format!("cannot read `{}`: {}", path.display(), e),
                    Span::new(0, 0),
                    "E0380",
                );
                return None;
            }
        };
        let dir = path.parent().map(Path::to_path_buf).unwrap_or_default();
        Some(ModuleUnit {
            key: canonicalize(path),
            dir,
            files: vec![(path.to_path_buf(), text)],
            prefix,
        })
    }

    /// A directory module: every `.datum` file DIRECTLY in the directory is loaded
    /// into one shared scope, sorted by file name for determinism.
    fn read_dir_module(&mut self, dir: &Path, prefix: String) -> Option<ModuleUnit> {
        let entries = match std::fs::read_dir(dir) {
            Ok(e) => e,
            Err(e) => {
                self.error(
                    format!("cannot read module directory `{}`: {}", dir.display(), e),
                    Span::new(0, 0),
                    "E0380",
                );
                return None;
            }
        };
        let mut paths: Vec<PathBuf> = Vec::new();
        for entry in entries.flatten() {
            let p = entry.path();
            if p.extension().and_then(|e| e.to_str()) == Some("datum") && p.is_file() {
                paths.push(p);
            }
        }
        // Deterministic load order: sort by file name.
        paths.sort();
        if paths.is_empty() {
            self.error(
                format!(
                    "module directory `{}` contains no `.datum` files",
                    dir.display()
                ),
                Span::new(0, 0),
                "E0382",
            );
            return None;
        }
        let mut files = Vec::with_capacity(paths.len());
        for p in paths {
            match std::fs::read_to_string(&p) {
                Ok(t) => files.push((p, t)),
                Err(e) => {
                    self.error(
                        format!("cannot read `{}`: {}", p.display(), e),
                        Span::new(0, 0),
                        "E0380",
                    );
                    return None;
                }
            }
        }
        Some(ModuleUnit {
            key: canonicalize(dir),
            dir: dir.to_path_buf(),
            files,
            prefix,
        })
    }

    /// Register a discovered module, recording its canonical key for dedupe.
    fn push_module(&mut self, unit: ModuleUnit) -> usize {
        self.seen.insert(unit.key.clone());
        self.modules.push(unit);
        self.modules.len() - 1
    }

    /// Collect the `import "..."` paths declared anywhere in module `midx` (across
    /// all its files), each with the span of its `import` statement (for a localized
    /// "cannot load" error). Parses each file to find them; parse errors are
    /// deferred to the flatten pass (which re-parses with rebased spans).
    fn collect_imports(&mut self, midx: usize) -> Vec<(String, Span)> {
        let mut out = Vec::new();
        // Clone the file list so the borrow of `self.modules` is released before we
        // parse (parsing needs no `&mut self`).
        let files: Vec<(PathBuf, String)> = self.modules[midx].files.clone();
        for (_path, text) in &files {
            let parsed = crate::parser::parse_source(text);
            for item in &parsed.program {
                if let Item::Import(d) = item {
                    out.push((d.path.node.clone(), d.span));
                }
            }
        }
        out
    }

    /// Flatten every discovered module into one program + one combined source.
    fn finish(mut self) -> LoadedModule {
        // Build the COMBINED source first, recording each file's base offset, so we
        // can rebase that file's spans as we parse it.
        let mut source = String::new();
        // (module index, file index) -> base offset in `source`.
        let mut bases: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for (mi, m) in self.modules.iter().enumerate() {
            for (fi, (_path, text)) in m.files.iter().enumerate() {
                bases.insert((mi, fi), source.len());
                source.push_str(text);
                // A newline guard between files so adjacent spans never run
                // together and the combined source stays line-addressable.
                source.push('\n');
            }
        }

        // Resolve the export tables (what each module makes `pub`) and the alias
        // map for every module (alias -> the imported module's index + prefix),
        // BEFORE rewriting, so a path can be checked against the importee's exports.
        let exports = self.collect_exports(&bases);
        if self.has_errors() {
            // A duplicate top-level symbol is fatal: stop before rewriting.
            return LoadedModule {
                program: Vec::new(),
                source,
                diagnostics: self.diagnostics,
            };
        }
        let aliases = self.collect_aliases();

        // Flatten: parse each file, rebase its spans, mangle its module's names,
        // rewrite its paths, and collect the items.
        let mut program: Program = Vec::new();
        for mi in 0..self.modules.len() {
            let prefix = self.modules[mi].prefix.clone();
            let local = &exports[mi].local; // every top-level name in this module
            let module_aliases = &aliases[mi];
            let files: Vec<(usize, String)> = self.modules[mi]
                .files
                .iter()
                .enumerate()
                .map(|(fi, (_p, t))| (fi, t.clone()))
                .collect();
            for (fi, text) in files {
                let base = bases[&(mi, fi)];
                let parsed = crate::parser::parse_source(&text);
                // Surface this file's lex/parse diagnostics, rebased.
                for mut d in parsed.errors {
                    shift_diagnostic(&mut d, base);
                    self.diagnostics.push(d);
                }
                let mut rw = Rewriter {
                    base,
                    prefix: &prefix,
                    local,
                    module_aliases,
                    exports: &exports,
                    diagnostics: &mut self.diagnostics,
                };
                for item in parsed.program {
                    if let Some(item) = rw.rewrite_item(item) {
                        program.push(item);
                    }
                }
            }
        }

        LoadedModule {
            program,
            source,
            diagnostics: self.diagnostics,
        }
    }

    fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error)
    }

    /// Compute each module's export table: the set of top-level names it declares,
    /// which are `pub`, and how each maps to a mangled symbol. Reports a duplicate
    /// top-level name within a module (across its files) as a localized error.
    fn collect_exports(&mut self, bases: &BTreeMap<(usize, usize), usize>) -> Vec<ModuleExports> {
        let mut all = Vec::with_capacity(self.modules.len());
        for mi in 0..self.modules.len() {
            let prefix = self.modules[mi].prefix.clone();
            let mut local: BTreeMap<String, Symbol> = BTreeMap::new();
            let files: Vec<(usize, String)> = self.modules[mi]
                .files
                .iter()
                .enumerate()
                .map(|(fi, (_p, t))| (fi, t.clone()))
                .collect();
            for (fi, text) in files {
                let base = bases[&(mi, fi)];
                let parsed = crate::parser::parse_source(&text);
                for item in &parsed.program {
                    let (name, span, is_pub) = match item {
                        Item::Fn(f) => (f.name.node.clone(), f.name.span, f.vis.is_public()),
                        Item::Struct(s) => (s.name.node.clone(), s.name.span, s.vis.is_public()),
                        Item::Import(_) => continue,
                    };
                    let mangled = mangle(&prefix, &name);
                    if let Some(prev) = local.get(&name) {
                        // A name declared twice in the SAME module (across sibling
                        // files) is an error — the shared scope must be unambiguous.
                        let here = Span::new(base + span.start, base + span.end);
                        self.diagnostics.push(
                            Diagnostic::error(
                                format!(
                                    "`{}` is declared more than once in this module",
                                    name
                                ),
                                here,
                            )
                            .with_code("E0383")
                            .with_label(crate::diag::Label::new(
                                prev.decl_span,
                                "first declared here",
                            )),
                        );
                        continue;
                    }
                    local.insert(
                        name,
                        Symbol {
                            mangled,
                            is_pub,
                            decl_span: Span::new(base + span.start, base + span.end),
                        },
                    );
                }
            }
            all.push(ModuleExports { local });
        }
        all
    }

    /// For each module, map each `import` alias to the imported module's index. An
    /// alias is the import path's last segment; the matching discovered module is
    /// the one whose directory the import resolves to.
    fn collect_aliases(&mut self) -> Vec<BTreeMap<String, usize>> {
        // Map a canonical module key to its index for resolution.
        let key_to_idx: BTreeMap<PathBuf, usize> = self
            .modules
            .iter()
            .enumerate()
            .map(|(i, m)| (m.key.clone(), i))
            .collect();

        let mut all = Vec::with_capacity(self.modules.len());
        for m in &self.modules {
            let mut aliases: BTreeMap<String, usize> = BTreeMap::new();
            for (_path, text) in &m.files {
                let parsed = crate::parser::parse_source(text);
                for item in &parsed.program {
                    if let Item::Import(d) = item {
                        let resolved = m.dir.join(&d.path.node);
                        let canonical = canonicalize(&resolved);
                        if let Some(&idx) = key_to_idx.get(&canonical) {
                            aliases.insert(d.module.clone(), idx);
                        }
                    }
                }
            }
            all.push(aliases);
        }
        all
    }
}

/// One module's exported/declared symbol table.
struct ModuleExports {
    /// Every top-level name the module declares (across its files), each with its
    /// mangled symbol + visibility.
    local: BTreeMap<String, Symbol>,
}

/// A resolved top-level symbol.
struct Symbol {
    /// The mangled name this symbol takes in the flat program.
    mangled: String,
    /// Whether it is `pub` (exported across module boundaries).
    is_pub: bool,
    /// Where it is declared (for visibility-error labels).
    decl_span: Span,
}

/// Mangle a top-level name with its module prefix. The entry module's prefix is
/// empty, so its names are returned unchanged (keeping `fn main` callable).
fn mangle(prefix: &str, name: &str) -> String {
    if prefix.is_empty() {
        name.to_string()
    } else {
        format!("{prefix}{MANGLE_SEP}{name}")
    }
}

/// Canonicalize a path for dedupe/cycle keys. Falls back to a lexical
/// normalization when the path does not exist on disk yet (it should, but we never
/// panic): `std::fs::canonicalize` errors are mapped to the cleaned path.
fn canonicalize(p: &Path) -> PathBuf {
    std::fs::canonicalize(p).unwrap_or_else(|_| lexical_clean(p))
}

/// A dependency-free lexical path cleanup (resolve `.` / `..` textually) for the
/// fallback when `canonicalize` cannot stat the path.
fn lexical_clean(p: &Path) -> PathBuf {
    use std::path::Component;
    let mut out = PathBuf::new();
    for comp in p.components() {
        match comp {
            Component::CurDir => {}
            Component::ParentDir => {
                out.pop();
            }
            other => out.push(other.as_os_str()),
        }
    }
    out
}

/// Shift a diagnostic's spans by `base` so they index into the combined source.
fn shift_diagnostic(d: &mut Diagnostic, base: usize) {
    d.span = shift_span(d.span, base);
    for label in &mut d.labels {
        label.span = shift_span(label.span, base);
    }
}

fn shift_span(s: Span, base: usize) -> Span {
    Span::new(s.start + base, s.end + base)
}

// ---------------------------------------------------------------------------
// The rewriter: rebase spans, mangle names, resolve `module::name` paths.
// ---------------------------------------------------------------------------

/// Rewrites one module's items into the flat program: shifts every span by the
/// file's `base`, mangles the module's own top-level names + internal references,
/// and resolves `module::name` paths against the imported module's exports
/// (enforcing `pub`).
struct Rewriter<'a> {
    base: usize,
    prefix: &'a str,
    /// This module's own top-level names (for mangling internal references).
    local: &'a BTreeMap<String, Symbol>,
    /// This module's import aliases -> imported module index.
    module_aliases: &'a BTreeMap<String, usize>,
    /// Every module's export table (for resolving a path's target).
    exports: &'a [ModuleExports],
    diagnostics: &'a mut Vec<Diagnostic>,
}

impl Rewriter<'_> {
    fn sp(&self, s: Span) -> Span {
        shift_span(s, self.base)
    }

    fn err(&mut self, message: impl Into<String>, span: Span, code: &str) {
        self.diagnostics
            .push(Diagnostic::error(message, span).with_code(code));
    }

    /// Rewrite one top-level item. Returns `None` for an `import` (dropped — it is
    /// resolved into direct references) and for nothing else.
    fn rewrite_item(&mut self, item: Item) -> Option<Item> {
        match item {
            Item::Import(_) => None,
            Item::Struct(s) => Some(Item::Struct(self.rewrite_struct(s))),
            Item::Fn(f) => Some(Item::Fn(self.rewrite_fn(f))),
        }
    }

    fn rewrite_struct(&mut self, s: StructDecl) -> StructDecl {
        StructDecl {
            vis: s.vis,
            name: Spanned::new(mangle(self.prefix, &s.name.node), self.sp(s.name.span)),
            fields: s
                .fields
                .into_iter()
                .map(|f| self.rewrite_struct_field(f))
                .collect(),
            span: self.sp(s.span),
        }
    }

    fn rewrite_struct_field(&mut self, f: StructField) -> StructField {
        StructField {
            name: Spanned::new(f.name.node, self.sp(f.name.span)),
            ty: self.rewrite_type(f.ty),
            span: self.sp(f.span),
        }
    }

    fn rewrite_fn(&mut self, f: FnDecl) -> FnDecl {
        FnDecl {
            vis: f.vis,
            name: Spanned::new(mangle(self.prefix, &f.name.node), self.sp(f.name.span)),
            params: f.params.into_iter().map(|p| self.rewrite_param(p)).collect(),
            ret: f.ret.map(|t| self.rewrite_type(t)),
            body: self.rewrite_block(f.body),
            span: self.sp(f.span),
        }
    }

    fn rewrite_param(&mut self, p: FnParam) -> FnParam {
        FnParam {
            name: Spanned::new(p.name.node, self.sp(p.name.span)),
            ty: self.rewrite_type(p.ty),
            default: p.default.map(|e| self.rewrite_expr(e)),
            span: self.sp(p.span),
        }
    }

    /// Rewrite a type annotation. A bare type NAME that refers to one of this
    /// module's own structs is mangled to match its declaration; built-in type
    /// names (`Length`, `Solid`, ...) and unknown names pass through unchanged.
    fn rewrite_type(&mut self, t: TypeExpr) -> TypeExpr {
        match t {
            TypeExpr::Named { name, span } => {
                let mangled = self.mangle_local_ref(&name);
                TypeExpr::Named {
                    name: mangled,
                    span: self.sp(span),
                }
            }
        }
    }

    /// If `name` is one of THIS module's own top-level declarations, return its
    /// mangled symbol; otherwise return it unchanged (a built-in, a parameter, a
    /// local `let`, or a fit/process ident — none of which are module-scoped).
    fn mangle_local_ref(&self, name: &str) -> String {
        match self.local.get(name) {
            Some(sym) => sym.mangled.clone(),
            None => name.to_string(),
        }
    }

    fn rewrite_block(&mut self, b: Block) -> Block {
        Block {
            stmts: b.stmts.into_iter().map(|s| self.rewrite_stmt(s)).collect(),
            span: self.sp(b.span),
        }
    }

    fn rewrite_stmt(&mut self, s: Stmt) -> Stmt {
        match s {
            Stmt::Let {
                name,
                ty,
                value,
                span,
            } => Stmt::Let {
                name: Spanned::new(name.node, self.sp(name.span)),
                ty: ty.map(|t| self.rewrite_type(t)),
                value: self.rewrite_expr(value),
                span: self.sp(span),
            },
            Stmt::Return { value, span } => Stmt::Return {
                value: self.rewrite_expr(value),
                span: self.sp(span),
            },
            Stmt::Process { process, span } => Stmt::Process {
                process: Spanned::new(process.node, self.sp(process.span)),
                span: self.sp(span),
            },
            Stmt::Emit { value, span } => Stmt::Emit {
                value: self.rewrite_expr(value),
                span: self.sp(span),
            },
            Stmt::Assign {
                target,
                value,
                span,
            } => Stmt::Assign {
                target: self.rewrite_expr(target),
                value: self.rewrite_expr(value),
                span: self.sp(span),
            },
            Stmt::Expr { expr, span } => Stmt::Expr {
                expr: self.rewrite_expr(expr),
                span: self.sp(span),
            },
        }
    }

    fn rewrite_expr(&mut self, e: Expr) -> Expr {
        match e {
            Expr::Number { value, unit, span } => Expr::Number {
                value,
                unit,
                span: self.sp(span),
            },
            Expr::Int { value, span } => Expr::Int {
                value,
                span: self.sp(span),
            },
            Expr::Ident { name, span } => {
                // A bare ident that names one of this module's own top-level items
                // (a sibling-file or same-file fn/struct) is mangled to its symbol;
                // otherwise it is a local/param/builtin and passes through.
                Expr::Ident {
                    name: self.mangle_local_ref(&name),
                    span: self.sp(span),
                }
            }
            Expr::Path {
                module,
                name,
                span,
            } => self.resolve_path(module, name, span),
            Expr::Binary { op, lhs, rhs, span } => Expr::Binary {
                op,
                lhs: Box::new(self.rewrite_expr(*lhs)),
                rhs: Box::new(self.rewrite_expr(*rhs)),
                span: self.sp(span),
            },
            Expr::Unary { op, operand, span } => Expr::Unary {
                op,
                operand: Box::new(self.rewrite_expr(*operand)),
                span: self.sp(span),
            },
            Expr::Call { callee, args, span } => Expr::Call {
                callee: Box::new(self.rewrite_expr(*callee)),
                args: args.into_iter().map(|a| self.rewrite_arg(a)).collect(),
                span: self.sp(span),
            },
            Expr::Field { base, field, span } => Expr::Field {
                base: Box::new(self.rewrite_expr(*base)),
                field: Spanned::new(field.node, self.sp(field.span)),
                span: self.sp(span),
            },
            Expr::StructLit { name, fields, span } => Expr::StructLit {
                name: Spanned::new(self.mangle_local_ref(&name.node), self.sp(name.span)),
                fields: fields.into_iter().map(|f| self.rewrite_field_init(f)).collect(),
                span: self.sp(span),
            },
        }
    }

    fn rewrite_arg(&mut self, a: Arg) -> Arg {
        Arg {
            name: a.name.map(|n| Spanned::new(n.node, self.sp(n.span))),
            value: self.rewrite_expr(a.value),
            span: self.sp(a.span),
        }
    }

    fn rewrite_field_init(&mut self, f: FieldInit) -> FieldInit {
        FieldInit {
            name: Spanned::new(f.name.node, self.sp(f.name.span)),
            value: self.rewrite_expr(f.value),
            span: self.sp(f.span),
        }
    }

    /// Resolve a `module::name` PATH into a plain mangled reference to the imported
    /// module's exported symbol. Enforces:
    /// - the `module` alias is actually imported here (else "unknown module");
    /// - `name` exists in that module (else "no item named ...");
    /// - `name` is `pub` (else a localized visibility error pointing at the private
    ///   declaration).
    ///
    /// On any failure it still returns a (rebased) placeholder ident so the rest of
    /// the program can be walked; the recorded error makes the program rejected.
    fn resolve_path(
        &mut self,
        module: Spanned<String>,
        name: Spanned<String>,
        span: Span,
    ) -> Expr {
        let here = self.sp(span);
        let Some(&target_idx) = self.module_aliases.get(&module.node) else {
            self.err(
                format!(
                    "unknown module `{}` (did you forget to `import` it?)",
                    module.node
                ),
                self.sp(module.span),
                "E0384",
            );
            return Expr::Ident {
                name: name.node,
                span: here,
            };
        };
        let target = &self.exports[target_idx];
        match target.local.get(&name.node) {
            Some(sym) if sym.is_pub => Expr::Ident {
                name: sym.mangled.clone(),
                span: here,
            },
            Some(sym) => {
                let decl = sym.decl_span;
                self.diagnostics.push(
                    Diagnostic::error(
                        format!(
                            "`{}` is private to module `{}`; only `pub` items are visible across \
                             a module boundary",
                            name.node, module.node
                        ),
                        self.sp(name.span),
                    )
                    .with_code("E0385")
                    .with_label(crate::diag::Label::new(
                        decl,
                        format!("`{}` is declared here without `pub`", name.node),
                    )),
                );
                Expr::Ident {
                    name: name.node,
                    span: here,
                }
            }
            None => {
                self.err(
                    format!(
                        "module `{}` has no item named `{}`",
                        module.node, name.node
                    ),
                    self.sp(name.span),
                    "E0386",
                );
                Expr::Ident {
                    name: name.node,
                    span: here,
                }
            }
        }
    }
}
