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
use std::io::Read;
use std::path::{Path, PathBuf};

use crate::ast::{
    Arg, Block, Expr, FieldInit, FnDecl, FnParam, ForIter, Item, Program, Stmt, StructDecl,
    StructField, TypeExpr,
};
use crate::diag::{Diagnostic, SourceFile};
use crate::span::{Span, Spanned};
use crate::text::{too_large, Font, MAX_ALL_FONTS_BYTES, MAX_FONT_BYTES};

/// The character that joins a module prefix to a symbol when mangling an imported
/// module's names. It is NOT a valid identifier character, so a mangled symbol can
/// never collide with a name the user could write in source.
const MANGLE_SEP: char = '\u{00B7}'; // ·

/// Why a module could not be read: the message and its loader code (`E0380` I/O,
/// `E0382` an empty directory). The caller reports it at the right span.
type ReadError = (String, &'static str);

/// The outcome of loading a module (a file or a directory) into one flat program.
#[derive(Clone, Debug, Default)]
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
    /// The FILE TABLE of [`LoadedModule::source`]: where each loaded file's text sits
    /// in the combined source, so a diagnostic renders under the path + line of the
    /// file it came from ([`crate::diag::render_all_mapped`]) — not under the entry
    /// file's name with a line counted through the concatenation. In concatenation
    /// (ascending offset) order.
    pub files: Vec<SourceFile>,
    /// The ENTRY module's `import`s, one per alias (first binding wins, source
    /// order): how the entry file spells a cross-module name (`alias::name`) and which
    /// mangled prefix that alias maps to in [`LoadedModule::program`]. `datum
    /// configure` uses it to resolve `--fn alias::name` / a qualified `emit` target
    /// and to write the `import` a generated wrapper needs.
    pub entry_imports: Vec<EntryImport>,
    /// Every module `context` and the functions that read it
    /// ([`crate::context::lower`], already applied to [`LoadedModule::program`]).
    pub contexts: Vec<crate::context::ContextInfo>,
    /// The files its `import_geometry`, `import_assembly` and `import_font` items name.
    pub asset_paths: Vec<AssetPath>,
}

/// The way from an import to its file: a link on it can lead to another file later.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AssetPath {
    /// The path as written, from the folder of its module.
    pub written: PathBuf,
    /// Where [`canonicalize_existing_prefix`] says it led.
    pub file: PathBuf,
}

/// One `import` of the ENTRY module, resolved (see [`LoadedModule::entry_imports`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EntryImport {
    /// The alias the entry file names the module by (`drivetrain` in
    /// `drivetrain::gear_pair`).
    pub alias: String,
    /// The import path exactly as written (`"../drivetrain"`), relative to the entry
    /// module's directory.
    pub path: String,
    /// The mangling prefix of the imported module's names in the flat program.
    pub prefix: String,
}

impl EntryImport {
    /// The flat-program symbol of `name` declared in this imported module.
    pub fn symbol(&self, name: &str) -> String {
        mangle(&self.prefix, name)
    }
}

impl LoadedModule {
    /// Whether loading produced any hard error.
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error)
    }

    /// Lower the module contexts to ordinary parameters on the FLAT program (they pass
    /// across module boundaries).
    fn lower_contexts(&mut self) {
        // The `<part>_configured` wrappers `datum configure` generated (their file opens
        // with its header): they enter their module from outside, like `fn main`.
        let file_of = |at: Span| {
            let holds = |f: &&SourceFile| (f.start..=f.start + f.len).contains(&at.start);
            let file = self.files.iter().find(holds)?;
            self.source.get(file.start..file.start + file.len)
        };
        let entries: BTreeSet<String> = (self.program.iter())
            .filter_map(|item| match item {
                Item::Fn(f) => Some((&f.name.node, file_of(f.span)?)),
                _ => None,
            })
            .filter(|(name, text)| crate::configure::generated_wrapper_fn(text, name))
            .map(|(name, _)| name.clone())
            .collect();
        let report = crate::context::lower_with_entries(&mut self.program, &entries);
        self.diagnostics.extend(report.diagnostics);
        self.contexts = report.contexts;
    }

    /// Change the program as if its source had been edited: `change` sees it as written, and
    /// who reads which context is found out again afterwards.
    pub(crate) fn edit(&mut self, change: impl FnOnce(&mut Program, &str)) {
        crate::context::raise(&mut self.program);
        self.diagnostics
            .retain(|d| d.code.as_deref() != Some(crate::context::ENTRY_NOTE));
        change(&mut self.program, &self.source);
        self.lower_contexts();
    }
}

/// Load a `.datum` FILE or a MODULE DIRECTORY into one flat [`LoadedModule`].
///
/// - A DIRECTORY is a multi-file module: every `.datum` file directly in it is
///   loaded into one shared scope (sorted by file name for determinism).
/// - A FILE is resolved by [`resolve_entry`]: if it lives in a directory authored
///   as a SINGLE module (the Go package model — at most one file declares
///   `fn main`), the WHOLE directory is loaded, so `datum build foo/main.datum`
///   behaves like `datum build foo` and a sibling-defined `pub fn` resolves. A file
///   in a directory of INDEPENDENT scripts (two or more `fn main` files, e.g. the
///   flat `examples/` folder) is loaded alone — a self-contained single-file module.
///   Either way `import`s resolve relative to the file's directory.
///
/// Returns the flattened program + combined source + any diagnostics. I/O errors
/// (a missing path, an unreadable file) are reported as diagnostics, never panics.
pub fn load(entry: &Path) -> LoadedModule {
    let mut loader = Loader::new();
    let resolved = resolve_entry(entry);
    loader.load_entry(&resolved);
    loader.finish()
}

/// Load `entry` exactly like [`load`], with ONE extra in-memory file joined to the
/// ENTRY module as a sibling (`sibling` = its path, `text` = its source). A file
/// already on disk at the same path is REPLACED by `text` (so re-checking a
/// regenerated file never declares its symbols twice); an empty `text` just leaves
/// that on-disk file out.
///
/// `datum configure` compile-checks a generated wrapper this way: the wrapper sees
/// the entry module's names (Go-style sibling visibility) and its own `import`s
/// resolve against the entry module's directory, exactly as when it is saved there.
pub fn load_with_sibling(entry: &Path, sibling: &Path, text: &str) -> LoadedModule {
    let mut loader = Loader::new();
    loader.sibling = Some((sibling.to_path_buf(), text.to_string()));
    let resolved = resolve_entry(entry);
    loader.load_entry(&resolved);
    loader.finish()
}

/// Resolve a CLI entry path to the module that should actually be loaded.
///
/// A directory entry is returned unchanged. A `.datum` FILE is PROMOTED to its
/// parent directory when that directory is authored as a single module — i.e. it
/// holds two or more `.datum` files and at most ONE of them declares a top-level
/// `fn main` (the Go package model). That makes `datum <cmd> foo/main.datum` load
/// the same module as `datum <cmd> foo`, so a sibling-defined `pub fn` resolves
/// instead of failing with "unknown function". A file whose directory is a folder
/// of independent scripts (two or more files each declaring `fn main`, e.g. the
/// flat `examples/` directory) is loaded alone, exactly as before — promoting it
/// would collide their duplicate `main`/helper symbols.
pub fn resolve_entry(entry: &Path) -> PathBuf {
    if !entry.is_file() || entry.extension().and_then(|e| e.to_str()) != Some("datum") {
        return entry.to_path_buf();
    }
    let dir = parent_dir(entry);
    let Ok(read) = std::fs::read_dir(&dir) else {
        return entry.to_path_buf();
    };
    let datum_files: Vec<PathBuf> = read
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.is_file() && p.extension().and_then(|e| e.to_str()) == Some("datum"))
        .collect();
    // A lone file gains nothing from promotion; load it directly.
    if datum_files.len() < 2 {
        return entry.to_path_buf();
    }
    // A directory is "one module" iff at most one of its files declares `fn main`.
    // Two or more is a folder of independent scripts (their `main`/helper symbols
    // would collide if merged), so the passed file is loaded alone.
    let mains = datum_files.iter().filter(|p| file_declares_main(p)).count();
    if mains <= 1 {
        dir
    } else {
        entry.to_path_buf()
    }
}

/// Cheap classifier: does this file declare a top-level `fn main`? Scans each
/// line with its `//` comment stripped (datum has only line comments) for an
/// `fn main(` token (optionally `pub`). Used solely by [`resolve_entry`] to tell a
/// single module from a folder of independent scripts. A commented-out `main` is
/// correctly not counted; the only inaccuracy (a `main` mentioned in running text)
/// can at worst leave a single module un-promoted — never merge independent
/// scripts — so it degrades gracefully to the prior file-is-self-contained behavior.
fn file_declares_main(path: &Path) -> bool {
    let Ok(text) = std::fs::read_to_string(path) else {
        return false;
    };
    text.lines().any(|line| {
        let code = line.split_once("//").map(|(c, _)| c).unwrap_or(line);
        let t = code.trim_start();
        let t = t.strip_prefix("pub ").map(str::trim_start).unwrap_or(t);
        t.strip_prefix("fn ")
            .map(str::trim_start)
            .and_then(|r| r.strip_prefix("main"))
            .is_some_and(|after| after.trim_start().starts_with('('))
    })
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
    /// Every resolved IMPORT EDGE `(from-module-index, to-canonical-key, span)`,
    /// recorded as modules are discovered. Used AFTER discovery to detect a cyclic
    /// import graph (a directed cycle) — the `seen` set only dedupes a diamond, it
    /// does not distinguish a cycle, so the edges are tracked separately.
    import_edges: Vec<(usize, PathBuf, Span, usize)>,
    /// The PROJECT ROOT: the canonical directory every `import` must stay inside
    /// (BUG D3, path-traversal hardening). An import whose resolved canonical path
    /// is not a descendant of this root — an absolute path, a `../..` escape, or a
    /// symlink pointing outside — is rejected with `E0389`, never loaded. Set from
    /// the entry module when discovery begins (`None` until then, so a not-yet-rooted
    /// loader rejects nothing it cannot bound).
    root: Option<PathBuf>,
    /// An extra in-memory file joined to the ENTRY module ([`load_with_sibling`]).
    sibling: Option<(PathBuf, String)>,
    /// The entry module's resolved imports (filled while collecting aliases).
    entry_imports: Vec<EntryImport>,
    /// Errors raised at an `import` during DISCOVERY, whose span is still local to
    /// its file `(module, file)`: the combined-source bases are only known in
    /// `finish`, which rebases them (so the caret lands in the importing file).
    unrebased: Vec<(usize, usize, Diagnostic)>,
}

impl Loader {
    fn new() -> Self {
        Loader {
            modules: Vec::new(),
            seen: BTreeSet::new(),
            diagnostics: Vec::new(),
            next_prefix: 0,
            import_edges: Vec::new(),
            root: None,
            sibling: None,
            entry_imports: Vec::new(),
            unrebased: Vec::new(),
        }
    }

    /// An error at an `import` of module `midx`'s file `fi` (a FILE-LOCAL span),
    /// rebased onto the combined source in `finish`.
    fn import_error(
        &mut self,
        midx: usize,
        fi: usize,
        message: impl Into<String>,
        span: Span,
        code: &str,
    ) {
        self.unrebased
            .push((midx, fi, Diagnostic::error(message, span).with_code(code)));
    }

    fn error(&mut self, message: impl Into<String>, span: Span, code: &str) {
        self.diagnostics
            .push(Diagnostic::error(message, span).with_code(code));
    }

    /// Whether an `import` is allowed by the project-root sandbox (BUG D3). An
    /// import is REJECTED when:
    /// - the import path is ABSOLUTE (`import "/etc/passwd"` — never project-relative); or
    /// - its resolved CANONICAL path is not a descendant of (nor equal to) the
    ///   project root — a `../..` traversal that climbs out, or a symlink pointing
    ///   outside the tree (`canonicalize` resolves symlinks, so the real target is
    ///   what we bound).
    ///
    /// With no root established yet (a not-yet-rooted loader) nothing is bounded, so
    /// it permits — but `load_entry` always sets the root before the first import is
    /// considered, so in practice every import is checked.
    fn import_within_root(&self, import_path: &str, canonical: &Path) -> bool {
        // An absolute import path is never project-relative: reject outright, before
        // resolution (so `import "/abs"` is rejected even if `/abs` is inside root).
        if Path::new(import_path).is_absolute() {
            return false;
        }
        match &self.root {
            Some(root) => is_within(root, canonical),
            None => true,
        }
    }

    /// Discover the ENTRY module (a file or a directory) and, transitively, every
    /// module it imports.
    fn load_entry(&mut self, entry: &Path) {
        // The entry module is unmangled (prefix ""), so `fn main` keeps its name. The
        // entry has no `import` to point at, so its read error sits at the file start.
        let mut unit = match self.read_module(entry, String::new()) {
            Ok(unit) => unit,
            Err((message, code)) => {
                self.error(message, Span::new(0, 0), code);
                return;
            }
        };
        // `load_with_sibling`: join the in-memory file to the entry module, replacing
        // an on-disk file at the same path, then restore the sorted file order.
        if let Some((path, text)) = self.sibling.take() {
            let key = canonicalize_existing_prefix(&path);
            unit.files
                .retain(|(p, _)| canonicalize_existing_prefix(p) != key);
            // An EMPTY text only removes the on-disk file (configure loads the module
            // without a previous, possibly stale, wrapper).
            if !text.is_empty() {
                unit.files.push((path, text));
                unit.files.sort_by(|a, b| a.0.cmp(&b.0));
            }
        }
        // Establish the PROJECT ROOT every import must stay inside (BUG D3). The
        // entry module's directory is the boundary's INNER edge; sibling modules
        // (`import "../widgets"`) are a normal, supported shape, so the root is the
        // entry directory's PARENT — escaping it (`../../etc`, an absolute path, or a
        // symlink out) is what we reject. Computed from the discovered unit's
        // canonical key so it is symlink-resolved and stable.
        self.root = Some(project_root_of(&unit.key));
        let mut queue: VecDeque<usize> = VecDeque::new();
        let idx = self.push_module(unit);
        queue.push_back(idx);

        // Breadth-first over imports, deterministic (each module's imports are read
        // in source order; a directory's files are pre-sorted).
        while let Some(midx) = queue.pop_front() {
            let imports = self.collect_imports(midx);
            for (import_path, span, fi) in imports {
                let dir = self.modules[midx].dir.clone();
                let resolved = dir.join(&import_path);
                // Follow every link that is there and keep the missing names, exactly like
                // the `import_geometry` sandbox: a MISSING import then still has an
                // absolute, symlink-resolved key, so it is judged against the root
                // correctly (and reported as the missing file it is, E0381 — not mistaken
                // for a root escape when the entry path was relative), and a symlinked
                // intermediate directory cannot hide an escape.
                let canonical = canonicalize_existing_prefix(&resolved);
                // SECURITY (BUG D3): reject an import that escapes the project root —
                // an absolute path, a `../..` traversal, or a symlink pointing out.
                // The module is NOT loaded and its edge is NOT recorded, so an
                // attacker-supplied `import "/etc/passwd"` or `import "../../secret"`
                // can never read a file outside the project tree.
                if !self.import_within_root(&import_path, &canonical) {
                    self.import_error(
                        midx,
                        fi,
                        format!(
                            "import `{}` escapes the project root: imports must resolve to a file \
                             or directory INSIDE the project tree (no absolute paths, no `..` \
                             that climbs out, no symlink out of the tree)",
                            import_path
                        ),
                        span,
                        "E0389",
                    );
                    continue;
                }
                // Record the directed import EDGE for cycle detection (a back-edge to
                // an already-seen module must still be recorded — that IS the cycle).
                self.import_edges.push((midx, canonical.clone(), span, fi));
                // A module already discovered (a diamond import OR a cycle's other
                // leg) is reused, not reloaded — `seen` dedupes the WORK; whether it
                // forms a cycle is decided after discovery from `import_edges`.
                if self.seen.contains(&canonical) {
                    continue;
                }
                // An imported FILE must be a datum source: refuse anything else BEFORE
                // reading it, so a non-datum file's bytes are never parsed (and never
                // echoed back in a parse diagnostic).
                if resolved.is_file()
                    && resolved.extension().and_then(|e| e.to_str()) != Some("datum")
                {
                    self.import_error(
                        midx,
                        fi,
                        format!(
                            "cannot load imported module `{import_path}`: it is not a `.datum` \
                             source file (`import` loads datum modules only; a STEP/STL asset \
                             belongs in `import_geometry`)"
                        ),
                        span,
                        "E0381",
                    );
                    continue;
                }
                let prefix = self.fresh_prefix(&import_path);
                match self.read_module(&resolved, prefix) {
                    Ok(unit) => {
                        let new_idx = self.push_module(unit);
                        queue.push_back(new_idx);
                    }
                    // ONE diagnostic, at the `import` (the caret under the statement
                    // that named it), carrying the reason. An empty module directory
                    // keeps its specific E0382; every other failure is E0381.
                    Err((reason, code)) => self.import_error(
                        midx,
                        fi,
                        format!("cannot load imported module `{import_path}`: {reason}"),
                        span,
                        if code == "E0382" { "E0382" } else { "E0381" },
                    ),
                }
            }
        }

        // After discovery, REJECT a cyclic import graph (a localized error at the
        // back-edge's `import`), never a silent dedupe.
        self.detect_import_cycles();
    }

    /// Detect a CYCLIC import graph and report it as a localized error.
    ///
    /// The `seen` set only prevents reloading a module twice (it deduplicates a
    /// diamond import); it does NOT distinguish a diamond from a cycle. So we build
    /// the directed import graph from the recorded [`Loader::import_edges`] and run a
    /// deterministic DFS three-color cycle search. On finding a back-edge (an edge
    /// into a node currently on the DFS stack) we report `E0387` at that `import`'s
    /// span — the user's mutual/self import is rejected, not silently permitted.
    fn detect_import_cycles(&mut self) {
        // Map each discovered module's canonical key to its index, so an edge's
        // target key resolves to a node. An edge whose target never loaded (an I/O
        // error) was already reported; it simply has no node here.
        let key_to_idx: BTreeMap<PathBuf, usize> = self
            .modules
            .iter()
            .enumerate()
            .map(|(i, m)| (m.key.clone(), i))
            .collect();

        // Adjacency: module index -> its imported module indices, each with the
        // import span (for a localized back-edge error). Deterministic order: edges
        // are recorded in discovery (sorted-file, source) order.
        let n = self.modules.len();
        let mut adj: Vec<Vec<(usize, Span, usize)>> = vec![Vec::new(); n];
        for (from, target_key, span, fi) in &self.import_edges {
            if let Some(&to) = key_to_idx.get(target_key) {
                adj[*from].push((to, *span, *fi));
            }
        }

        // Three-color DFS: 0 = unvisited, 1 = on the current stack (gray), 2 = done
        // (black). A gray target is a back-edge — a cycle. We report the FIRST cycle
        // found (deterministic) and stop; the program is already rejected.
        let mut color = vec![0u8; n];
        for start in 0..n {
            if color[start] == 0 && self.dfs_find_cycle(start, &adj, &mut color) {
                return;
            }
        }
    }

    /// Iterative DFS from `start` over the import adjacency, reporting the first
    /// back-edge (a node revisited while still on the stack) as a localized cycle
    /// error. Returns `true` once a cycle has been reported. Iterative (an explicit
    /// stack) so a deep import chain never overflows the call stack.
    fn dfs_find_cycle(
        &mut self,
        start: usize,
        adj: &[Vec<(usize, Span, usize)>],
        color: &mut [u8],
    ) -> bool {
        // Each stack frame: the node, and the index of the next neighbour to visit.
        let mut stack: Vec<(usize, usize)> = vec![(start, 0)];
        color[start] = 1; // gray (on the stack)
        while let Some(&(node, next)) = stack.last() {
            if next < adj[node].len() {
                // Advance this frame's neighbour cursor, then visit the neighbour.
                stack.last_mut().unwrap().1 += 1;
                let (to, span, fi) = adj[node][next];
                match color[to] {
                    1 => {
                        // A back-edge into a node still on the stack: a cycle.
                        self.import_error(
                            node,
                            fi,
                            "cyclic `import` graph: this import closes a module cycle (a module \
                             cannot transitively import itself)",
                            span,
                            "E0387",
                        );
                        return true;
                    }
                    0 => {
                        color[to] = 1;
                        stack.push((to, 0));
                    }
                    _ => {} // black: already fully explored, no cycle through it.
                }
            } else {
                // All neighbours visited: this node is done (black), pop it.
                color[node] = 2;
                stack.pop();
            }
        }
        false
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

    /// Read one module — a file or a directory — into a [`ModuleUnit`]. An I/O /
    /// shape failure is returned as `(message, code)` (never reported here): the
    /// CALLER knows where the caret belongs (the `import` statement, or the entry).
    fn read_module(&mut self, path: &Path, prefix: String) -> Result<ModuleUnit, ReadError> {
        let meta = std::fs::metadata(path).map_err(|e| {
            (
                format!("cannot read module `{}`: {}", path.display(), e),
                "E0380",
            )
        })?;
        if meta.is_dir() {
            self.read_dir_module(path, prefix)
        } else {
            self.read_file_module(path, prefix)
        }
    }

    /// A single-file module: just that one file shares the (trivial) scope.
    fn read_file_module(&mut self, path: &Path, prefix: String) -> Result<ModuleUnit, ReadError> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| (format!("cannot read `{}`: {}", path.display(), e), "E0380"))?;
        let dir = parent_dir(path);
        Ok(ModuleUnit {
            key: canonicalize(path),
            dir,
            files: vec![(path.to_path_buf(), text)],
            prefix,
        })
    }

    /// A directory module: every `.datum` file DIRECTLY in the directory is loaded
    /// into one shared scope, sorted by file name for determinism.
    fn read_dir_module(&mut self, dir: &Path, prefix: String) -> Result<ModuleUnit, ReadError> {
        let entries = std::fs::read_dir(dir).map_err(|e| {
            (
                format!("cannot read module directory `{}`: {}", dir.display(), e),
                "E0380",
            )
        })?;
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
            return Err((
                format!(
                    "module directory `{}` contains no `.datum` files",
                    dir.display()
                ),
                "E0382",
            ));
        }
        let mut files = Vec::with_capacity(paths.len());
        for p in paths {
            let text = std::fs::read_to_string(&p)
                .map_err(|e| (format!("cannot read `{}`: {}", p.display(), e), "E0380"))?;
            files.push((p, text));
        }
        Ok(ModuleUnit {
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
    /// deferred to the flatten pass (which re-parses with rebased spans) — but those of a
    /// file with a wrong escape in the path of an import are reported here, and that path,
    /// which names no file, is left out.
    fn collect_imports(&mut self, midx: usize) -> Vec<(String, Span, usize)> {
        let mut out = Vec::new();
        // Clone the file list so the borrow of `self.modules` is released before we
        // parse (parsing needs no `&mut self`).
        let files: Vec<(PathBuf, String)> = self.modules[midx].files.clone();
        for (fi, (_path, text)) in files.iter().enumerate() {
            let parsed = crate::parser::parse_source(text);
            let mut misread = false;
            for item in &parsed.program {
                let path = match item {
                    Item::Import(d) => &d.path,
                    Item::ImportGeometry(d) => &d.path,
                    Item::ImportAssembly(d) => &d.path,
                    Item::ImportFont(d) => &d.path,
                    _ => continue,
                };
                if parsed.errors.iter().any(|e| is_wrong_escape(e, path.span)) {
                    misread = true;
                } else if let Item::Import(d) = item {
                    out.push((d.path.node.clone(), d.span, fi));
                }
            }
            if misread {
                let errors = parsed.errors.into_iter().map(|e| (midx, fi, e));
                self.unrebased.extend(errors);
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
        let mut files: Vec<SourceFile> = Vec::new();
        for (mi, m) in self.modules.iter().enumerate() {
            for (fi, (path, text)) in m.files.iter().enumerate() {
                bases.insert((mi, fi), source.len());
                files.push(SourceFile {
                    path: path.display().to_string(),
                    start: source.len(),
                    len: text.len(),
                });
                source.push_str(text);
                // A newline guard between files so adjacent spans never run
                // together and the combined source stays line-addressable.
                source.push('\n');
            }
        }
        // Discovery-time `import` errors carry FILE-local spans: rebase them now that
        // every file's base offset is known, so they render in the importing file.
        for (mi, fi, mut d) in std::mem::take(&mut self.unrebased) {
            shift_diagnostic(&mut d, bases.get(&(mi, fi)).copied().unwrap_or(0));
            self.diagnostics.push(d);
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
                files,
                entry_imports: Vec::new(),
                contexts: Vec::new(),
                asset_paths: Vec::new(),
            };
        }
        let aliases = self.collect_aliases(&bases);
        if self.has_errors() {
            // An ambiguous import alias (or a cyclic import recorded during
            // discovery) is fatal: stop before rewriting, so the user sees the root
            // cause and not a cascade of misresolved `alias::name` errors.
            return LoadedModule {
                program: Vec::new(),
                source,
                diagnostics: self.diagnostics,
                files,
                entry_imports: Vec::new(),
                contexts: Vec::new(),
                asset_paths: Vec::new(),
            };
        }

        // Flatten: parse each file, rebase its spans, mangle its module's names,
        // rewrite its paths, and collect the items.
        let mut program: Program = Vec::new();
        let root = self.root.clone();
        let mut fonts = Fonts::new();
        let mut asset_paths = Vec::new();
        for mi in 0..self.modules.len() {
            let prefix = self.modules[mi].prefix.clone();
            let dir = self.modules[mi].dir.clone();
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
                    dir: &dir,
                    root: root.as_deref(),
                    fonts: &mut fonts,
                    asset_paths: &mut asset_paths,
                    diagnostics: &mut self.diagnostics,
                    locals: Vec::new(),
                };
                for item in parsed.program {
                    // An IMPORTED module's `fn main` is INERT: only the entry file's main
                    // counts, so a deliverable file (its own `fn main` + `emit`) is also
                    // an importable library. Its main is dropped before rewriting, so its
                    // `process` / `emit` neither run nor error (E0100) here — they are
                    // checked when that file is itself the entry.
                    if !prefix.is_empty() && matches!(&item, Item::Fn(f) if f.is_main()) {
                        continue;
                    }
                    program.extend(rw.rewrite_item(item));
                }
            }
        }

        let mut loaded = LoadedModule {
            program,
            source,
            diagnostics: self.diagnostics,
            files,
            entry_imports: self.entry_imports,
            contexts: Vec::new(),
            asset_paths,
        };
        // Only a cleanly loaded program is lowered.
        if !loaded.has_errors() {
            loaded.lower_contexts();
        }
        loaded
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
                    let is_struct = matches!(item, Item::Struct(_));
                    let (name, span, is_pub) = match item {
                        // A non-entry module's `fn main` is inert (dropped from the flat
                        // program), so it is not a symbol importers could name either.
                        Item::Fn(f) if f.is_main() && !prefix.is_empty() => continue,
                        Item::Fn(f) => (f.name.node.clone(), f.name.span, f.vis.is_public()),
                        Item::Struct(s) => (s.name.node.clone(), s.name.span, s.vis.is_public()),
                        // `import_geometry <name> "path";` binds a module-scoped
                        // name (an immutable `Solid`). Register it like any other
                        // top-level binding so it is mangled per-module and a
                        // duplicate is caught — but it is module-private (never `pub`).
                        Item::ImportGeometry(d) => (d.name.node.clone(), d.name.span, false),
                        // `import_assembly <name> "path";` binds a module-scoped name (a
                        // multi-member `Part`). Registered like `import_geometry` — mangled
                        // per-module, duplicate-checked, module-private (never `pub`).
                        Item::ImportAssembly(d) => (d.name.node.clone(), d.name.span, false),
                        // A module-scoped `Font`, private like the other imported files.
                        Item::ImportFont(d) => (d.name.node.clone(), d.name.span, false),
                        // A `context` binds no top-level symbol: its name is read like a
                        // parameter (crate::context checks it against the module's items).
                        Item::Import(_) | Item::Context(_) => continue,
                    };
                    let mangled = mangle(&prefix, &name);
                    if let Some(prev) = local.get(&name) {
                        // A name declared twice in the SAME module (across sibling
                        // files) is an error — the shared scope must be unambiguous.
                        let here = Span::new(base + span.start, base + span.end);
                        self.diagnostics.push(
                            Diagnostic::error(
                                format!("`{}` is declared more than once in this module", name),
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
                            is_struct,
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
    ///
    /// Two imports with the SAME last segment but DIFFERENT targets (e.g.
    /// `import "../a/util"` and `import "../b/util"`) would both key the alias
    /// `util`; binding the second silently shadows the first, so `util::thing`
    /// misresolves. We DETECT that here — an alias already bound to a DIFFERENT
    /// module is an `E0388` "ambiguous import alias" error, localized to the second
    /// `import` — rather than letting the later import silently win.
    fn collect_aliases(
        &mut self,
        bases: &BTreeMap<(usize, usize), usize>,
    ) -> Vec<BTreeMap<String, usize>> {
        // Map a canonical module key to its index for resolution.
        let key_to_idx: BTreeMap<PathBuf, usize> = self
            .modules
            .iter()
            .enumerate()
            .map(|(i, m)| (m.key.clone(), i))
            .collect();

        // Snapshot the per-module file lists so we can parse without holding a borrow
        // of `self.modules` while pushing diagnostics.
        let module_files: Vec<(PathBuf, Vec<(usize, String)>)> = self
            .modules
            .iter()
            .map(|m| {
                let files = m
                    .files
                    .iter()
                    .enumerate()
                    .map(|(fi, (_p, t))| (fi, t.clone()))
                    .collect();
                (m.dir.clone(), files)
            })
            .collect();

        let mut all = Vec::with_capacity(self.modules.len());
        for (mi, (dir, files)) in module_files.iter().enumerate() {
            let mut aliases: BTreeMap<String, usize> = BTreeMap::new();
            for (fi, text) in files {
                let parsed = crate::parser::parse_source(text);
                for item in &parsed.program {
                    if let Item::Import(d) = item {
                        let resolved = dir.join(&d.path.node);
                        let canonical = canonicalize_existing_prefix(&resolved);
                        let Some(&idx) = key_to_idx.get(&canonical) else {
                            continue;
                        };
                        match aliases.get(&d.module) {
                            Some(&prev) if prev != idx => {
                                // Same alias, different target module: ambiguous.
                                let base = bases.get(&(mi, *fi)).copied().unwrap_or(0);
                                let span = shift_span(d.span, base);
                                self.diagnostics.push(
                                    Diagnostic::error(
                                        format!(
                                            "ambiguous import alias `{}`: two imports resolve to \
                                             this same alias but DIFFERENT modules; rename one \
                                             import path's last segment so the `{}::` prefix is \
                                             unambiguous",
                                            d.module, d.module
                                        ),
                                        span,
                                    )
                                    .with_code("E0388"),
                                );
                                // Keep the FIRST binding (deterministic); the program
                                // is already rejected.
                            }
                            Some(_) => {
                                // Same alias, SAME target (a duplicate import of the
                                // one module): harmless, keep the binding.
                            }
                            None => {
                                aliases.insert(d.module.clone(), idx);
                                if mi == 0 {
                                    self.entry_imports.push(EntryImport {
                                        alias: d.module.clone(),
                                        path: d.path.node.clone(),
                                        prefix: self.modules[idx].prefix.clone(),
                                    });
                                }
                            }
                        }
                    }
                }
            }
            all.push(aliases);
        }
        all
    }
}

/// Whether `error` is a wrong escape in the string at `string`.
fn is_wrong_escape(error: &Diagnostic, string: Span) -> bool {
    let inside = string.start <= error.span.start && error.span.end <= string.end;
    inside && error.code.as_deref() == Some("E0541")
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
    /// Whether it is a `struct` (the only items a qualified TYPE or struct literal,
    /// `lib::Seat`, may name).
    is_struct: bool,
    /// Where it is declared (for visibility-error labels).
    decl_span: Span,
}

/// Whether a top-level name of the flat program was declared in an IMPORTED module (it
/// is mangled `prefix·name`); the entry module's names are unmangled.
pub(crate) fn is_imported_symbol(name: &str) -> bool {
    name.contains(MANGLE_SEP)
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
/// The directory containing `p`, as a usable path: `Path::parent` of a bare relative
/// file name (`part.datum`) is the EMPTY path, which names nothing on disk (it cannot
/// be read, canonicalized or joined into an existing ancestor), so it maps to `.`.
/// Without this, `datum check part.datum` run inside the folder could not promote the
/// file to its module directory, and a missing `import` there was misjudged against
/// the sandbox root (a false E0389) instead of reported as missing (E0381).
fn parent_dir(p: &Path) -> PathBuf {
    match p.parent() {
        Some(d) if !d.as_os_str().is_empty() => d.to_path_buf(),
        _ => PathBuf::from("."),
    }
}

fn canonicalize(p: &Path) -> PathBuf {
    std::fs::canonicalize(p).unwrap_or_else(|_| lexical_clean(p))
}

/// Where `p` leads on this disk, also when it is not there (yet): every folder and link that is
/// there is followed, as the operating system does. A name that is missing (a link that leads
/// nowhere too) is kept, and `..` takes it away again, so `gone/../logo.ttf` is `logo.ttf`, which
/// can be a link. Every sandbox check judges this path: no link stays hidden behind a missing
/// name. A relative `p` starts at the working directory.
pub fn canonicalize_existing_prefix(p: &Path) -> PathBuf {
    use std::path::Component;
    if let Ok(real) = std::fs::canonicalize(p) {
        return real;
    }
    let absolute = std::path::absolute(p).unwrap_or_else(|_| p.to_path_buf());
    let mut out = PathBuf::new();
    for part in absolute.components() {
        match part {
            Component::CurDir => {}
            Component::ParentDir => {
                out.pop();
            }
            part => {
                out.push(part);
                // What follows, `..` too, starts where a link leads.
                if let Ok(real) = std::fs::canonicalize(&out) {
                    out = real;
                }
            }
        }
    }
    out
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

/// The PROJECT ROOT for the import sandbox (BUG D3): the canonical directory every
/// `import` must stay inside. `entry_key` is the entry module's canonical key (a
/// directory for a directory module, a file for a single-file module). We take its
/// containing directory's PARENT so that SIBLING modules (`import "../widgets"`, the
/// supported cross-module shape) resolve inside the root while `../..`-style escapes
/// fall outside it. A degenerate path with no parent yields the entry directory
/// itself (still a valid, if tighter, boundary) — never a panic.
fn project_root_of(entry_key: &Path) -> PathBuf {
    // The module DIRECTORY: the key itself if it is a directory, else its parent
    // (a single-file module's directory). We then climb ONE more level so siblings
    // are reachable. `canonicalize` already resolved symlinks in `entry_key`.
    let module_dir = if entry_key.is_dir() {
        entry_key.to_path_buf()
    } else {
        entry_key
            .parent()
            .map(Path::to_path_buf)
            .unwrap_or_else(|| entry_key.to_path_buf())
    };
    canonicalize(&module_dir)
        .parent()
        .map(Path::to_path_buf)
        .unwrap_or(module_dir)
}

/// Resolve an `import_geometry` ASSET path against the project-root sandbox
/// (Pillar 5), reusing the SAME E0389 rule `import` enforces. Returns the validated
/// CANONICAL (absolute) path string on success, or `Err(())` if the path escapes the
/// project tree — an absolute path, a `../..` climb, or a symlink whose real target
/// is outside the root (`canonicalize` resolves symlinks, so the real target is what
/// is bounded). The symlink guard holds even when the asset FILE is missing at
/// load/check time (the common case, since `check` does no I/O): every link on the way
/// is resolved to its real target ([`canonicalize_existing_prefix`]) before the
/// boundary check, so a symlinked subdir pointing out of the tree is rejected here
/// rather than slipping through to a build-time read. The returned string is what the
/// lowerer reads at build time.
///
/// `dir` is the importing module's directory (the asset path resolves against it,
/// exactly as a module `import` path does); `root` is the project root (`None` only
/// for a not-yet-rooted loader, which bounds nothing — but the loader always sets the
/// root before any item is rewritten).
fn resolve_asset_within_root(
    dir: &Path,
    root: Option<&Path>,
    asset_path: &str,
) -> Result<String, ()> {
    // An absolute asset path is never project-relative: reject outright, before
    // resolution (so `import_geometry x "/abs"` is rejected even if `/abs` is inside).
    if Path::new(asset_path).is_absolute() {
        return Err(());
    }
    // The asset may be missing at load time: then its place is judged, and its absence is E0445 at
    // BUILD time (the no-I/O-in-eval rule: `check` reads nothing).
    let canonical = canonicalize_existing_prefix(&dir.join(asset_path));
    match root {
        Some(root) if !is_within(root, &canonical) => Err(()),
        _ => Ok(canonical.to_string_lossy().into_owned()),
    }
}

/// The fonts of one design, each file read once.
struct Fonts {
    /// By canonical path: the font, or why it cannot be used.
    read: BTreeMap<String, Result<Font, String>>,
    /// How many bytes may still be read.
    left: u64,
}

impl Fonts {
    fn new() -> Fonts {
        Fonts {
            read: BTreeMap::new(),
            left: MAX_ALL_FONTS_BYTES,
        }
    }

    /// The font in the file at `path`, which was checked against the project root, called `name`
    /// in messages, or why it cannot be used.
    fn get(&mut self, path: &str, name: &str) -> Result<Font, String> {
        if let Some(known) = self.read.get(path) {
            return known.clone();
        }
        let font = self
            .bytes(Path::new(path))
            .and_then(|bytes| Font::new(name, bytes));
        self.read.insert(path.to_string(), font.clone());
        font
    }

    /// What is in the file at `path`. Only a regular file is opened (a pipe would wait), and one
    /// that is too large, alone or with the others, is not read.
    fn bytes(&mut self, path: &Path) -> Result<Vec<u8>, String> {
        let unreadable = |e: std::io::Error| match e.kind() {
            std::io::ErrorKind::NotFound => "there is no such file".to_string(),
            _ => format!("the file cannot be read ({e})"),
        };
        // `path` led to itself when it was checked. A link that stands there now was never judged.
        if std::fs::canonicalize(path).map_err(unreadable)? != path {
            return Err("the file was replaced by a link while the design was loaded".to_string());
        }
        let found = std::fs::metadata(path).map_err(unreadable)?;
        if !found.is_file() {
            return Err("it is not a file".to_string());
        }
        let most = self.left.min(MAX_FONT_BYTES);
        let mut bytes = Vec::new();
        if found.len() <= most {
            let file = std::fs::File::open(path).map_err(unreadable)?;
            file.take(most + 1)
                .read_to_end(&mut bytes)
                .map_err(unreadable)?;
        }
        // It can have grown since.
        let size = found.len().max(bytes.len() as u64);
        if size > MAX_FONT_BYTES {
            return Err(too_large());
        }
        self.left = self.left.checked_sub(size).ok_or_else(|| {
            format!(
                "with it the font files of this design are larger than {} MiB together",
                MAX_ALL_FONTS_BYTES >> 20
            )
        })?;
        Ok(bytes)
    }
}

/// Split a WRITTEN asset string (`"file.stp#product"`) into its file path and STEP
/// product selector, deciding with the filesystem (relative to the importing module's
/// `dir`), never by extension — a product name may itself look like a file name
/// (`asm.step#bracket.stp`), and a `#` may be part of a directory (`proj#2/`) or file
/// name (`bracket#2.step`):
///
/// 1. the WHOLE written path names an existing file → no product;
/// 2. else the LAST `#` whose prefix names an existing file splits it;
/// 3. else (nothing exists) the FIRST `#` splits it, so a missing file still reports
///    clearly (the selector is named in the E0447 / E0445 that follows).
///
/// An empty selector (`"file.stp#"`) is no selector. Only existence is probed (no file is
/// read); a path that escapes the root is rejected by the sandbox check right after.
fn split_asset_product(dir: &Path, written: &str) -> (String, Option<String>) {
    let names_file = |rel: &str| dir.join(rel).is_file();
    let split_at = |i: usize| {
        let product = &written[i + 1..];
        (
            written[..i].to_string(),
            (!product.is_empty()).then(|| product.to_string()),
        )
    };
    let hashes: Vec<usize> = written.match_indices('#').map(|(i, _)| i).collect();
    if hashes.is_empty() || names_file(written) {
        return (written.to_string(), None);
    }
    match hashes.iter().rev().find(|&&i| names_file(&written[..i])) {
        Some(&i) => split_at(i),
        None => split_at(hashes[0]),
    }
}

/// Whether the REAL (symlink-resolved) `real_path` ESCAPES the project `root` — the
/// build-time TOCTOU guard (E0458) the lowerer reuses (`crate::geom`). The asset path
/// is sandbox-checked at module-load time, but the file is only READ at build time
/// (the no-I/O-in-eval rule), so the filesystem may have changed between the two: a
/// missing in-tree intermediate directory can be swapped for a symlink pointing
/// outside the tree. Re-canonicalizing the now-EXISTING file resolves every symlink in
/// every component to its real target; this then bounds that real target against the
/// root. `true` (escapes) when `real_path` is not the root nor a descendant of it. The CLI's
/// verdict cache fingerprints assets through the same bound.
pub fn asset_escapes_root(root: &Path, real_path: &Path) -> bool {
    !is_within(root, real_path)
}

/// Whether `path` is the SAME as `root` or a descendant of it. Both should already
/// be canonical (symlink-resolved); the comparison is a prefix check over path
/// COMPONENTS (not raw bytes, so `/a/b` is correctly NOT a prefix of `/a/bc`).
fn is_within(root: &Path, path: &Path) -> bool {
    let mut rc = root.components();
    let mut pc = path.components();
    loop {
        match (rc.next(), pc.next()) {
            // Every root component must be matched by `path` in order.
            (Some(r), Some(p)) if r == p => continue,
            // A root component `path` does not share: `path` is outside the root.
            (Some(_), _) => return false,
            // Root exhausted: `path` is `root` itself or a descendant.
            (None, _) => return true,
        }
    }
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
    /// This module's directory — the base an `import_geometry` ASSET path resolves
    /// against (Pillar 5), exactly as an `import` module path resolves against it.
    dir: &'a Path,
    /// The project root the asset path must stay inside (the same E0389 sandbox
    /// boundary `import` uses). `None` only for a not-yet-rooted loader.
    root: Option<&'a Path>,
    fonts: &'a mut Fonts,
    asset_paths: &'a mut Vec<AssetPath>,
    diagnostics: &'a mut Vec<Diagnostic>,
    /// The LOCAL bindings in scope while a function body is rewritten (parameters,
    /// `let` / tuple names, loop and comprehension variables; block-scoped like the
    /// evaluator's). A value reference to one of them names the local, never a
    /// same-named top-level item — so a local shadows a module function whether the
    /// module is the entry (unmangled) or imported (mangled). A CALL's callee is always
    /// a function (the evaluator never calls a local), so it is mangled regardless.
    locals: Vec<String>,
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
            Item::ImportGeometry(d) => self.rewrite_import_geometry(d).map(Item::ImportGeometry),
            Item::ImportAssembly(d) => self.rewrite_import_assembly(d).map(Item::ImportAssembly),
            Item::ImportFont(d) => self.rewrite_import_font(d).map(Item::ImportFont),
            Item::Struct(s) => Some(Item::Struct(self.rewrite_struct(s))),
            Item::Fn(f) => Some(Item::Fn(self.rewrite_fn(f))),
            Item::Context(c) => Some(Item::Context(self.rewrite_context(c))),
        }
    }

    /// Rewrite a `context name: T = default;` item: its type and default resolve in
    /// this module (mangled like a function's), its name stays as written (it is the
    /// parameter name functions read and callers set), and it records the module.
    fn rewrite_context(&mut self, c: crate::ast::ContextDecl) -> crate::ast::ContextDecl {
        let mark = self.locals.len();
        let default = self.rewrite_expr(c.default);
        self.locals.truncate(mark);
        crate::ast::ContextDecl {
            name: Spanned::new(c.name.node, self.sp(c.name.span)),
            ty: self.rewrite_type(c.ty),
            default,
            module: self.prefix.to_string(),
            doc: c.doc,
            span: self.sp(c.span),
        }
    }

    /// Rewrite an `import_geometry <name> "path";` item (Pillar 5): mangle the bound
    /// name (so two modules may import distinct assets under the same name), rebase
    /// every span, and RESOLVE + SANDBOX-VALIDATE the asset path against the project
    /// root — the SAME E0389 machinery `import` uses. The path is rewritten in place
    /// to the validated CANONICAL (absolute) path so the lowerer can read it at build
    /// time without re-resolving the root. An asset path that escapes the project
    /// tree (an absolute path, a `../..` climb, or a symlink out) is rejected with
    /// E0389 and the item is DROPPED, never loaded.
    fn rewrite_import_geometry(
        &mut self,
        d: crate::ast::ImportGeometryDecl,
    ) -> Option<crate::ast::ImportGeometryDecl> {
        let name_span = self.sp(d.name.span);
        let path_span = self.sp(d.path.span);
        let item_span = self.sp(d.span);

        // `"file.stp#product"`: the sandbox rule applies to the file; the product selector
        // is carried in its OWN field (the evaluator never splits a path), decided here
        // with the filesystem so a `#` in a directory or file name stays in the path.
        let written = d.written();
        let (file, product) = split_asset_product(self.dir, &written);
        // Record the validated ABSOLUTE path; the raw written path was only ever needed for
        // resolution + the sandbox check, both done now.
        let abs = self.sandboxed("import_geometry asset", &file, &written, path_span)?;
        Some(crate::ast::ImportGeometryDecl {
            name: Spanned::new(mangle(self.prefix, &d.name.node), name_span),
            path: Spanned::new(abs, path_span),
            product,
            // Capture the project root so the lowerer can RE-VALIDATE the asset
            // path against this boundary at build time (E0458, the TOCTOU guard):
            // a missing in-tree intermediate dir swapped for an out-of-tree
            // symlink between check and build is caught at the build-time read.
            root: self.root.map(|r| r.to_string_lossy().into_owned()),
            span: item_span,
        })
    }

    /// The canonical path of `file` (relative to this module's directory), which must lie inside
    /// the project: else `E0389` at `span`, about the `what` that is written as `written`.
    fn sandboxed(&mut self, what: &str, file: &str, written: &str, span: Span) -> Option<String> {
        let inside = resolve_asset_within_root(self.dir, self.root, file);
        if let Ok(path) = &inside {
            self.asset_paths.push(AssetPath {
                written: self.dir.join(file),
                file: path.into(),
            });
        } else {
            self.err(
                format!(
                    "{what} `{written}` escapes the project root: an asset path must \
                     resolve to a file INSIDE the project tree (no absolute paths, no `..` \
                     that climbs out, no symlink out of the tree)"
                ),
                span,
                "E0389",
            );
        }
        inside.ok()
    }

    /// Rewrite an `import_font <name> "path";` item: mangle the name, rebase the spans, check the
    /// path against the project root (`E0389`) and READ the font (`E0544`). An item whose font
    /// cannot be used stays, without it, so the program still names every file it depends on.
    fn rewrite_import_font(
        &mut self,
        d: crate::ast::ImportFontDecl,
    ) -> Option<crate::ast::ImportFontDecl> {
        let written = d.path.node;
        let span = self.sp(d.path.span);
        let path = self.sandboxed("import_font file", &written, &written, span)?;
        let font = self.fonts.get(&path, &written);
        if let Err(why) = &font {
            self.err(
                format!("cannot use the font `{written}`: {why}"),
                span,
                "E0544",
            );
        }
        Some(crate::ast::ImportFontDecl {
            name: Spanned::new(mangle(self.prefix, &d.name.node), self.sp(d.name.span)),
            path: Spanned::new(path, span),
            font: font.ok(),
            span: self.sp(d.span),
        })
    }

    /// Rewrite an `import_assembly <name> "path";` item (assembly-motion inference M0):
    /// the EXACT counterpart of [`Rewriter::rewrite_import_geometry`] — mangle the bound
    /// name, rebase spans, and RESOLVE + SANDBOX-VALIDATE the asset path against the
    /// project root via the SAME E0389 machinery. An asset that escapes the project tree
    /// is rejected with E0389 and the item DROPPED, never loaded.
    fn rewrite_import_assembly(
        &mut self,
        d: crate::ast::ImportAssemblyDecl,
    ) -> Option<crate::ast::ImportAssemblyDecl> {
        let name_span = self.sp(d.name.span);
        let path_span = self.sp(d.path.span);
        let item_span = self.sp(d.span);

        // The same filesystem-decided `#product` split as `import_geometry`; a selector
        // that survives it is rejected by the evaluator (E0447).
        let written = d.written();
        let (file, product) = split_asset_product(self.dir, &written);
        let abs = self.sandboxed("import_assembly asset", &file, &written, path_span)?;
        Some(crate::ast::ImportAssemblyDecl {
            name: Spanned::new(mangle(self.prefix, &d.name.node), name_span),
            path: Spanned::new(abs, path_span),
            product,
            root: self.root.map(|r| r.to_string_lossy().into_owned()),
            span: item_span,
        })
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
            doc: f.doc,
            span: self.sp(f.span),
        }
    }

    fn rewrite_fn(&mut self, f: FnDecl) -> FnDecl {
        let mark = self.locals.len();
        let name = Spanned::new(mangle(self.prefix, &f.name.node), self.sp(f.name.span));
        // A default sees the parameters declared BEFORE it (left-to-right binding).
        let params = f
            .params
            .into_iter()
            .map(|p| self.rewrite_param(p))
            .collect();
        let ret = f.ret.map(|t| self.rewrite_type(t));
        let body = self.rewrite_block(f.body);
        self.locals.truncate(mark);
        FnDecl {
            vis: f.vis,
            name,
            params,
            ret,
            body,
            span: self.sp(f.span),
        }
    }

    fn rewrite_param(&mut self, p: FnParam) -> FnParam {
        let default = p.default.map(|e| self.rewrite_expr(e));
        self.locals.push(p.name.node.clone());
        FnParam {
            name: Spanned::new(p.name.node, self.sp(p.name.span)),
            ty: self.rewrite_type(p.ty),
            default,
            context: p.context,
            doc: p.doc,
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
            TypeExpr::List { elem, span } => TypeExpr::List {
                elem: Box::new(self.rewrite_type(*elem)),
                span: self.sp(span),
            },
            TypeExpr::Tuple { elems, span } => TypeExpr::Tuple {
                elems: elems.into_iter().map(|e| self.rewrite_type(e)).collect(),
                span: self.sp(span),
            },
            // `lib::Seat` — a `pub struct` of an imported module, resolved to its flat
            // symbol (an unresolvable one keeps its bare name: typeck then reports it
            // unknown, after the loader's error rejected the program).
            TypeExpr::Path { module, name, span } => {
                let here = self.sp(span);
                let resolved = self.resolve_struct(&module, &name);
                TypeExpr::Named {
                    name: resolved.unwrap_or(name.node),
                    span: here,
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
        // Block-scoped bindings, like the evaluator's (`let`s inside an `if` / `for`
        // body end with it).
        let mark = self.locals.len();
        let stmts = b.stmts.into_iter().map(|s| self.rewrite_stmt(s)).collect();
        self.locals.truncate(mark);
        Block {
            stmts,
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
            } => {
                // The value is rewritten BEFORE the name binds (`let ring = ring(2mm);`
                // calls the function).
                let value = self.rewrite_expr(value);
                self.locals.push(name.node.clone());
                Stmt::Let {
                    name: Spanned::new(name.node, self.sp(name.span)),
                    ty: ty.map(|t| self.rewrite_type(t)),
                    value,
                    span: self.sp(span),
                }
            }
            Stmt::LetTuple {
                names,
                ty,
                value,
                span,
            } => {
                let value = self.rewrite_expr(value);
                self.locals.extend(names.iter().map(|n| n.node.clone()));
                Stmt::LetTuple {
                    names: names
                        .into_iter()
                        .map(|n| Spanned::new(n.node, self.sp(n.span)))
                        .collect(),
                    ty: ty.map(|t| self.rewrite_type(t)),
                    value,
                    span: self.sp(span),
                }
            }
            Stmt::Return { value, span } => Stmt::Return {
                value: self.rewrite_expr(value),
                span: self.sp(span),
            },
            Stmt::Process {
                process,
                settings,
                span,
            } => Stmt::Process {
                process: Spanned::new(process.node, self.sp(process.span)),
                settings: settings
                    .into_iter()
                    .map(|f| self.rewrite_field_init(f))
                    .collect(),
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
            Stmt::Name { target, name, span } => Stmt::Name {
                target: self.rewrite_expr(target),
                name: Spanned::new(name.node, self.sp(name.span)),
                span: self.sp(span),
            },
            Stmt::Expr { expr, span } => Stmt::Expr {
                expr: self.rewrite_expr(expr),
                span: self.sp(span),
            },
            Stmt::If {
                cond,
                then_block,
                else_block,
                span,
            } => Stmt::If {
                cond: self.rewrite_expr(cond),
                then_block: self.rewrite_block(then_block),
                else_block: else_block.map(|b| self.rewrite_block(b)),
                span: self.sp(span),
            },
            Stmt::For {
                var,
                iter,
                body,
                span,
            } => {
                // The loop var is a local binding (it shadows in the body and is
                // not one of this module's top-level decls), so it passes through
                // `mangle_local_ref` unchanged — only its span is rebased.
                let iter = match iter {
                    ForIter::Range { start, end } => ForIter::Range {
                        start: self.rewrite_expr(start),
                        end: self.rewrite_expr(end),
                    },
                    ForIter::List(list_e) => ForIter::List(self.rewrite_expr(list_e)),
                };
                let mark = self.locals.len();
                self.locals.push(var.node.clone());
                let body = self.rewrite_block(body);
                self.locals.truncate(mark);
                Stmt::For {
                    var: Spanned::new(var.node, self.sp(var.span)),
                    iter,
                    body,
                    span: self.sp(span),
                }
            }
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
            Expr::Str { value, span } => Expr::Str {
                value,
                span: self.sp(span),
            },
            Expr::Ident { name, span } => {
                // A bare ident that names one of this module's own top-level items
                // (a sibling-file or same-file fn/struct) is mangled to its symbol —
                // unless a LOCAL binding of that name is in scope (it shadows the item,
                // exactly as in an unmangled entry module); otherwise it is a
                // local/param/builtin and passes through.
                let name = if self.locals.contains(&name) {
                    name
                } else {
                    self.mangle_local_ref(&name)
                };
                Expr::Ident {
                    name,
                    span: self.sp(span),
                }
            }
            Expr::Path { module, name, span } => self.resolve_path(module, name, span),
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
            Expr::Call { callee, args, span } => {
                // A callee is always a function, never a local (the evaluator calls by
                // name): mangle it even where a local of the same name is in scope.
                let callee = match *callee {
                    Expr::Ident { name, span } => Expr::Ident {
                        name: self.mangle_local_ref(&name),
                        span: self.sp(span),
                    },
                    other => self.rewrite_expr(other),
                };
                let args = args.into_iter().map(|a| {
                    // A bare word names no item, also when one is called like it.
                    let word = match (&callee, &a.value) {
                        (Expr::Ident { name: f, .. }, Expr::Ident { name, .. })
                            if crate::text::call::is_word(f, &a) =>
                        {
                            Some(name.clone())
                        }
                        _ => None,
                    };
                    let mark = self.locals.len();
                    self.locals.extend(word);
                    let a = self.rewrite_arg(a);
                    self.locals.truncate(mark);
                    a
                });
                let args = args.collect();
                Expr::Call {
                    callee: Box::new(callee),
                    args,
                    span: self.sp(span),
                }
            }
            Expr::Field { base, field, span } => Expr::Field {
                base: Box::new(self.rewrite_expr(*base)),
                field: Spanned::new(field.node, self.sp(field.span)),
                span: self.sp(span),
            },
            Expr::StructLit {
                module,
                name,
                fields,
                span,
            } => {
                // `lib::Seat { … }` names a `pub struct` of an imported module; a bare
                // `Seat { … }` one of this module's own (or a builtin process literal).
                let symbol = match &module {
                    Some(m) => self.resolve_struct(m, &name).unwrap_or(name.node.clone()),
                    None => self.mangle_local_ref(&name.node),
                };
                Expr::StructLit {
                    module: None,
                    name: Spanned::new(symbol, self.sp(name.span)),
                    fields: fields
                        .into_iter()
                        .map(|f| self.rewrite_field_init(f))
                        .collect(),
                    span: self.sp(span),
                }
            }
            Expr::List { elems, span } => Expr::List {
                elems: elems.into_iter().map(|e| self.rewrite_expr(e)).collect(),
                span: self.sp(span),
            },
            // The comprehension variable is a local binding (like a `for` loop var):
            // only its span is rebased.
            Expr::ListComp {
                elem,
                var,
                iter,
                span,
            } => {
                let iter = match *iter {
                    ForIter::Range { start, end } => ForIter::Range {
                        start: self.rewrite_expr(start),
                        end: self.rewrite_expr(end),
                    },
                    ForIter::List(list_e) => ForIter::List(self.rewrite_expr(list_e)),
                };
                // The variable is visible in the element only.
                let mark = self.locals.len();
                self.locals.push(var.node.clone());
                let elem = self.rewrite_expr(*elem);
                self.locals.truncate(mark);
                Expr::ListComp {
                    elem: Box::new(elem),
                    var: Spanned::new(var.node, self.sp(var.span)),
                    iter: Box::new(iter),
                    span: self.sp(span),
                }
            }
            Expr::Index { base, index, span } => Expr::Index {
                base: Box::new(self.rewrite_expr(*base)),
                index: Box::new(self.rewrite_expr(*index)),
                span: self.sp(span),
            },
            Expr::Tuple { elems, span } => Expr::Tuple {
                elems: elems.into_iter().map(|e| self.rewrite_expr(e)).collect(),
                span: self.sp(span),
            },
            Expr::Spread { list, span } => Expr::Spread {
                list: Box::new(self.rewrite_expr(*list)),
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

    /// Resolve a QUALIFIED struct name `module::Name` (a type annotation or a struct
    /// literal) to the imported struct's flat symbol, with the same checks as a path
    /// ([`Self::resolve_path`]: `E0384` unknown alias, `E0385` private, `E0386` no such
    /// item — here also an item that is not a struct). `None` after reporting.
    fn resolve_struct(
        &mut self,
        module: &Spanned<String>,
        name: &Spanned<String>,
    ) -> Option<String> {
        let Some(&target_idx) = self.module_aliases.get(&module.node) else {
            self.err(
                format!(
                    "unknown module `{}` (did you forget to `import` it?)",
                    module.node
                ),
                self.sp(module.span),
                "E0384",
            );
            return None;
        };
        let target = &self.exports[target_idx];
        match target.local.get(&name.node) {
            Some(sym) if sym.is_struct && sym.is_pub => Some(sym.mangled.clone()),
            Some(sym) if sym.is_struct => {
                let decl = sym.decl_span;
                self.diagnostics.push(
                    Diagnostic::error(
                        format!(
                            "struct `{}` is private to module `{}`; only a `pub struct` is \
                             visible across a module boundary",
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
                None
            }
            Some(_) => {
                self.err(
                    format!(
                        "`{}::{}` is not a struct: only a `pub struct` names a type or a \
                         struct literal",
                        module.node, name.node
                    ),
                    self.sp(name.span),
                    "E0386",
                );
                None
            }
            None => {
                self.err(
                    format!(
                        "module `{}` has no struct named `{}`",
                        module.node, name.node
                    ),
                    self.sp(name.span),
                    "E0386",
                );
                None
            }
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
    fn resolve_path(&mut self, module: Spanned<String>, name: Spanned<String>, span: Span) -> Expr {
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
                    format!("module `{}` has no item named `{}`", module.node, name.node),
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

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// A throwaway, self-cleaning directory tree under the OS temp dir for the
    /// module-loader tests (no `tempfile` dependency). Removed on drop.
    pub(crate) struct TempTree {
        root: PathBuf,
    }

    impl TempTree {
        /// Create a unique empty temp directory.
        pub(crate) fn new() -> Self {
            static COUNTER: AtomicUsize = AtomicUsize::new(0);
            let n = COUNTER.fetch_add(1, Ordering::Relaxed);
            let root = std::env::temp_dir().join(format!(
                "datum_module_test_{}_{}",
                std::process::id(),
                n
            ));
            let _ = std::fs::remove_dir_all(&root);
            std::fs::create_dir_all(&root).expect("create temp root");
            TempTree { root }
        }

        /// Write `contents` to `rel` (a relative path like `a/main.datum`),
        /// creating parent directories. Returns the absolute path written.
        pub(crate) fn write(&self, rel: &str, contents: &str) -> PathBuf {
            let path = self.root.join(rel);
            if let Some(parent) = path.parent() {
                std::fs::create_dir_all(parent).expect("create parent dir");
            }
            std::fs::write(&path, contents).expect("write file");
            path
        }

        pub(crate) fn path(&self, rel: &str) -> PathBuf {
            self.root.join(rel)
        }
    }

    impl Drop for TempTree {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.root);
        }
    }

    fn error_codes(m: &LoadedModule) -> Vec<String> {
        m.diagnostics
            .iter()
            .filter(|d| d.severity == crate::diag::Severity::Error)
            .filter_map(|d| d.code.clone())
            .collect()
    }

    fn error_messages(m: &LoadedModule) -> Vec<String> {
        m.diagnostics
            .iter()
            .filter(|d| d.severity == crate::diag::Severity::Error)
            .map(|d| d.message.clone())
            .collect()
    }

    #[test]
    fn entry_file_in_a_single_module_dir_resolves_siblings() {
        // Passing the ENTRY FILE of a multi-file module (one `fn main`, the rest
        // library files) must load the whole directory so a sibling `pub fn`
        // resolves — the README quick-start `datum build foo/main.datum` scenario,
        // which previously failed with E0100 unknown function.
        let t = TempTree::new();
        t.write(
            "m/main.datum",
            "fn main() { process fdm; emit widget(); }\n",
        );
        t.write(
            "m/lib.datum",
            "pub fn widget() -> Solid { let axis: Axis = datum_z(); return cylinder(10.0mm, 6.0mm, axis); }\n",
        );
        // Load the FILE, not the directory.
        let loaded = load(&t.path("m/main.datum"));
        assert!(
            !loaded.has_errors(),
            "the entry file must resolve its siblings, got: {:?}",
            error_messages(&loaded)
        );
        // End to end: the file form must now type-check (the sibling `widget` is
        // visible), exactly like passing the directory.
        let r = crate::pipeline::compile_path(&t.path("m/main.datum"));
        assert!(
            !r.has_errors(),
            "compiling the entry file must succeed (sibling resolved), got: {:?}",
            r.diagnostics.iter().map(|d| &d.message).collect::<Vec<_>>()
        );
    }

    #[test]
    fn entry_file_in_a_folder_of_independent_scripts_is_loaded_alone() {
        // A flat folder where MULTIPLE files each declare `fn main` is NOT one module
        // (the `examples/` shape). Passing one file must load only it — merging would
        // collide their duplicate `main` symbols. No-errors here proves it loaded alone.
        let t = TempTree::new();
        t.write(
            "scripts/a.datum",
            "fn main() { process fdm; emit thing(); }\nfn thing() -> Solid { let axis: Axis = datum_z(); return cylinder(10.0mm, 6.0mm, axis); }\n",
        );
        t.write(
            "scripts/b.datum",
            "fn main() { process fdm; emit other(); }\nfn other() -> Solid { let axis: Axis = datum_z(); return cylinder(8.0mm, 4.0mm, axis); }\n",
        );
        let r = crate::pipeline::compile_path(&t.path("scripts/a.datum"));
        assert!(
            !r.has_errors(),
            "an independent script must compile alone, not merge its `fn main` sibling, got: {:?}",
            r.diagnostics.iter().map(|d| &d.message).collect::<Vec<_>>()
        );
    }

    #[test]
    fn mutual_import_is_a_localized_cycle_error() {
        // a/ imports ../b, b/ imports ../a — a 2-cycle. The loader must REJECT it with
        // a localized cycle error (E0387), never silently dedupe it.
        let t = TempTree::new();
        t.write(
            "a/main.datum",
            "import \"../b\";\nfn main() { emit b::widget(); }\n",
        );
        t.write("b/lib.datum", "import \"../a\";\npub fn widget() -> Solid { let axis: Axis = datum_z(); return cylinder(10.0mm, 6.0mm, axis); }\n");

        let loaded = load(&t.path("a"));
        assert!(loaded.has_errors(), "a mutual import must be rejected");
        assert!(
            error_codes(&loaded).iter().any(|c| c == "E0387"),
            "expected a cycle error E0387, got: {:?}",
            error_messages(&loaded)
        );
        assert!(
            error_messages(&loaded)
                .iter()
                .any(|m| m.contains("cyclic `import` graph")),
            "expected a cyclic-import message, got: {:?}",
            error_messages(&loaded)
        );
    }

    #[test]
    fn a_self_import_is_a_cycle_error() {
        // A module importing itself is the degenerate 1-cycle.
        let t = TempTree::new();
        t.write(
            "m/main.datum",
            "import \"../m\";\nfn main() { emit thing(); }\npub fn thing() -> Solid { let axis: Axis = datum_z(); return cylinder(10.0mm, 6.0mm, axis); }\n",
        );
        let loaded = load(&t.path("m"));
        assert!(loaded.has_errors(), "a self import must be rejected");
        assert!(
            error_codes(&loaded).iter().any(|c| c == "E0387"),
            "expected a cycle error E0387, got: {:?}",
            error_messages(&loaded)
        );
    }

    #[test]
    fn an_acyclic_diamond_import_is_not_a_cycle() {
        // entry imports a and b; both import shared. A DIAMOND (shared common
        // dependency) is acyclic and must load cleanly — NOT flagged as a cycle.
        let t = TempTree::new();
        t.write(
            "entry/main.datum",
            "import \"../a\";\nimport \"../b\";\nfn main() { emit a::one(); }\n",
        );
        t.write(
            "a/a.datum",
            "import \"../shared\";\npub fn one() -> Solid { return shared::base(); }\n",
        );
        t.write(
            "b/b.datum",
            "import \"../shared\";\npub fn two() -> Solid { return shared::base(); }\n",
        );
        t.write(
            "shared/s.datum",
            "pub fn base() -> Solid { let axis: Axis = datum_z(); return cylinder(10.0mm, 6.0mm, axis); }\n",
        );
        let loaded = load(&t.path("entry"));
        assert!(
            !loaded.has_errors(),
            "an acyclic diamond must load cleanly, got: {:?}",
            error_messages(&loaded)
        );
    }

    #[test]
    fn ambiguous_import_alias_is_a_localized_error() {
        // Two imports whose last segment is the SAME (`util`) but resolve to
        // DIFFERENT modules: `a/util` and `b/util`. Both would key the alias `util`;
        // the second must NOT silently shadow the first — it is an E0388 ambiguous
        // alias error.
        let t = TempTree::new();
        t.write(
            "entry/main.datum",
            "import \"../a/util\";\nimport \"../b/util\";\nfn main() { emit util::thing(); }\n",
        );
        t.write(
            "a/util/u.datum",
            "pub fn thing() -> Solid { let axis: Axis = datum_z(); return cylinder(10.0mm, 6.0mm, axis); }\n",
        );
        t.write(
            "b/util/u.datum",
            "pub fn other() -> Solid { let axis: Axis = datum_z(); return cylinder(8.0mm, 6.0mm, axis); }\n",
        );
        let loaded = load(&t.path("entry"));
        assert!(loaded.has_errors(), "a colliding alias must be rejected");
        assert!(
            error_codes(&loaded).iter().any(|c| c == "E0388"),
            "expected an ambiguous-alias error E0388, got: {:?}",
            error_messages(&loaded)
        );
        assert!(
            error_messages(&loaded)
                .iter()
                .any(|m| m.contains("ambiguous import alias `util`")),
            "expected the ambiguous-alias message, got: {:?}",
            error_messages(&loaded)
        );
    }

    #[test]
    fn a_relative_escape_import_is_rejected_e0389() {
        // BUG D3 (path traversal): an `import "../../escape"` that climbs OUT of the
        // project root must be rejected with E0389 and the escaping module never
        // loaded — not silently read as a datum module.
        let t = TempTree::new();
        // The entry module is the directory <root>/project/main; its project root is
        // that directory's PARENT = <root>/project. `../../escape` from the module dir
        // (<root>/project/main) climbs to <root>/escape — OUTSIDE the root.
        t.write(
            "project/main/main.datum",
            "import \"../../escape\";\nfn main() { emit escape::widget(); }\n",
        );
        // A real module sitting OUTSIDE the root, to prove it is the SANDBOX (not a
        // missing file) that rejects it: even though this file exists and parses, the
        // import must still be refused.
        t.write(
            "escape/e.datum",
            "pub fn widget() -> Solid { let axis: Axis = datum_z(); return cylinder(10.0mm, 6.0mm, axis); }\n",
        );
        let loaded = load(&t.path("project/main"));
        assert!(loaded.has_errors(), "an escaping import must be rejected");
        assert!(
            error_codes(&loaded).iter().any(|c| c == "E0389"),
            "expected a path-traversal error E0389, got: {:?}",
            error_messages(&loaded)
        );
        assert!(
            error_messages(&loaded)
                .iter()
                .any(|m| m.contains("escapes the project root")),
            "expected the escape message, got: {:?}",
            error_messages(&loaded)
        );
    }

    #[test]
    fn an_absolute_import_is_rejected_e0389() {
        // BUG D3: an ABSOLUTE import path is never project-relative; it must be
        // rejected with E0389 regardless of what it points at.
        let t = TempTree::new();
        // Point the absolute import at a real, readable file (the entry's sibling) so
        // the rejection is the SANDBOX, not a missing-file error.
        let target = t.path("project/lib");
        std::fs::create_dir_all(&target).expect("create target dir");
        std::fs::write(
            target.join("u.datum"),
            "pub fn widget() -> Solid { let axis: Axis = datum_z(); return cylinder(10.0mm, 6.0mm, axis); }\n",
        )
        .expect("write target");
        let abs = target.to_string_lossy().replace('\\', "/");
        t.write(
            "project/app/main.datum",
            &format!("import \"{abs}\";\nfn main() {{ emit lib::widget(); }}\n"),
        );
        let loaded = load(&t.path("project/app"));
        assert!(loaded.has_errors(), "an absolute import must be rejected");
        assert!(
            error_codes(&loaded).iter().any(|c| c == "E0389"),
            "expected a path-traversal error E0389 for an absolute import, got: {:?}",
            error_messages(&loaded)
        );
    }

    #[test]
    fn a_normal_sibling_import_still_works() {
        // BUG D3 must not break the supported shape: a sibling module under the same
        // project root (`import "../lib"`) still resolves cleanly.
        let t = TempTree::new();
        t.write(
            "project/app/main.datum",
            "import \"../lib\";\nfn main() { emit lib::widget(); }\n",
        );
        t.write(
            "project/lib/u.datum",
            "pub fn widget() -> Solid { let axis: Axis = datum_z(); return cylinder(10.0mm, 6.0mm, axis); }\n",
        );
        let loaded = load(&t.path("project/app"));
        assert!(
            !loaded.has_errors(),
            "a sibling import inside the root must load cleanly, got: {:?}",
            error_messages(&loaded)
        );
    }

    #[test]
    fn a_subdir_import_still_works() {
        // BUG D3: a SUBDIRECTORY import (strictly inside the entry module's own dir)
        // is the most clearly-inside case and must load cleanly.
        let t = TempTree::new();
        t.write(
            "project/app/main.datum",
            "import \"sub\";\nfn main() { emit sub::widget(); }\n",
        );
        t.write(
            "project/app/sub/u.datum",
            "pub fn widget() -> Solid { let axis: Axis = datum_z(); return cylinder(10.0mm, 6.0mm, axis); }\n",
        );
        let loaded = load(&t.path("project/app"));
        assert!(
            !loaded.has_errors(),
            "a subdir import must load cleanly, got: {:?}",
            error_messages(&loaded)
        );
    }

    #[test]
    fn distinct_aliases_load_cleanly() {
        // The same two modules under DISTINCT last segments load with no ambiguity —
        // proving the collision check fires only on a genuine clash.
        let t = TempTree::new();
        t.write(
            "entry/main.datum",
            "import \"../a/util_a\";\nimport \"../b/util_b\";\nfn main() { emit util_a::thing(); }\n",
        );
        t.write(
            "a/util_a/u.datum",
            "pub fn thing() -> Solid { let axis: Axis = datum_z(); return cylinder(10.0mm, 6.0mm, axis); }\n",
        );
        t.write(
            "b/util_b/u.datum",
            "pub fn other() -> Solid { let axis: Axis = datum_z(); return cylinder(8.0mm, 6.0mm, axis); }\n",
        );
        let loaded = load(&t.path("entry"));
        assert!(
            !loaded.has_errors(),
            "distinct aliases must load cleanly, got: {:?}",
            error_messages(&loaded)
        );
    }

    // Pillar-5 review fix (c): the import-geometry sandbox must reject a symlinked
    // INTERMEDIATE DIRECTORY that escapes the root EVEN WHEN THE LEAF ASSET IS MISSING
    // (the common path, since `check` does no I/O): `canonicalize_existing_prefix`
    // resolves it to its real target before `is_within`.
    #[cfg(unix)]
    #[test]
    fn asset_path_through_a_symlinked_subdir_escaping_the_root_is_rejected() {
        let t = TempTree::new();
        // The project root the asset must stay inside. Create it FIRST, then
        // canonicalize (so the root is symlink-resolved, exactly as the real loader's
        // canonical entry key is — a temp dir may live under a symlinked `/tmp`).
        std::fs::create_dir_all(t.path("project")).expect("create project root");
        let root = canonicalize(&t.path("project"));
        let module_dir = root.join("main");
        std::fs::create_dir_all(&module_dir).expect("create module dir");
        // A real directory OUTSIDE the root that holds secrets.
        std::fs::create_dir_all(t.path("outside_secret")).expect("create outside dir");
        let outside = canonicalize(&t.path("outside_secret"));
        // A symlink INSIDE the module dir whose target is the out-of-tree directory.
        let link = module_dir.join("vendor");
        std::os::unix::fs::symlink(&outside, &link).expect("create symlink");

        // The leaf asset DOES NOT EXIST (the missing-file fallback path). Resolving
        // `vendor/secret.step` must be REJECTED: `vendor` resolves to the out-of-tree
        // directory, so the path escapes the root.
        let escaped = resolve_asset_within_root(&module_dir, Some(&root), "vendor/secret.step");
        assert!(
            escaped.is_err(),
            "a missing asset reached through a symlinked subdir that escapes the root must be \
             rejected, got: {escaped:?}"
        );

        // Positive control: a missing asset in a PLAIN (non-symlinked) in-tree subdir
        // is ACCEPTED (its absence surfaces as E0445 at build time, not a sandbox
        // rejection), so the fix does not over-reject the normal case.
        let in_tree = resolve_asset_within_root(&module_dir, Some(&root), "assets/part.step");
        assert!(
            in_tree.is_ok(),
            "a missing but in-tree asset must pass the sandbox (E0445 fires at build), got: {in_tree:?}"
        );
    }

    // Value: protects=only the file that was judged is opened; fails_when=a link put in its place
    // since then is followed; why_new=the path is judged first and opened later; no_claim=a change
    // between the last look and the opening
    #[cfg(unix)]
    #[test]
    fn a_font_path_that_became_a_link_is_not_read() {
        let t = TempTree::new();
        let root = canonicalize(&t.path(""));
        let font = include_bytes!("../tests/fixtures/fonts/NotoSans-subset.ttf");
        std::fs::write(root.join("other.ttf"), font).expect("write font");
        let path = resolve_asset_within_root(&root, Some(&root), "font.ttf").expect("in the tree");
        std::os::unix::fs::symlink(root.join("other.ttf"), &path).expect("create symlink");
        let why = Fonts::new().get(&path, "font.ttf").expect_err("a link");
        assert!(why.contains("replaced by a link"), "{why}");
        let other = root.join("other.ttf");
        assert!(Fonts::new()
            .get(&other.to_string_lossy(), "other.ttf")
            .is_ok());
    }

    // `canonicalize_existing_prefix` must also still reject a textual `../..` climb in the missing tail (no symlink involved) — the lexical guard is
    // preserved end-to-end.
    #[test]
    fn asset_path_climbing_out_with_dotdot_is_rejected_even_when_missing() {
        let t = TempTree::new();
        std::fs::create_dir_all(t.path("project")).expect("create project root");
        let root = canonicalize(&t.path("project"));
        let module_dir = root.join("main");
        std::fs::create_dir_all(&module_dir).expect("create module dir");
        let escaped = resolve_asset_within_root(&module_dir, Some(&root), "../../escape/part.step");
        assert!(
            escaped.is_err(),
            "a `../..` climb out of the root must be rejected even for a missing asset, got: {escaped:?}"
        );
    }

    // ---- single-file `import "x.datum"` (FIX-1) ----------------------------------

    /// A folder of two single-file deliverables (each with `fn main`) sharing one
    /// helper FILE. Each deliverable is loaded ALONE (the independent-scripts rule) and
    /// reaches the helper through its explicit import.
    fn shared_helper_tree(helper: &str) -> TempTree {
        let t = TempTree::new();
        t.write(
            "parts/left.datum",
            "import \"common.datum\";\nfn main() { process fdm; emit common::plate(20.0mm); }\n",
        );
        t.write(
            "parts/right.datum",
            "import \"common.datum\";\nfn main() { process fdm; emit common::plate(30.0mm); }\n",
        );
        t.write("parts/common.datum", helper);
        t
    }

    const HELPER: &str = "pub fn plate(w: Length) -> Solid { return box(w, w, side()); }\n\
                          fn side() -> Length { return 3.0mm; }\n";

    #[test]
    fn a_single_file_import_resolves_its_pub_items_from_every_deliverable() {
        let t = shared_helper_tree(HELPER);
        for entry in ["parts/left.datum", "parts/right.datum"] {
            let r = crate::pipeline::compile_path(&t.path(entry));
            assert!(
                !r.has_errors(),
                "{entry}: {:?}",
                r.diagnostics.iter().map(|d| &d.message).collect::<Vec<_>>()
            );
        }
    }

    #[test]
    fn a_private_item_of_an_imported_file_is_e0385() {
        let t = shared_helper_tree("fn plate(w: Length) -> Solid { return box(w, w, 3.0mm); }\n");
        let loaded = load(&t.path("parts/left.datum"));
        assert!(
            error_codes(&loaded).iter().any(|c| c == "E0385"),
            "{:?}",
            error_messages(&loaded)
        );
    }

    #[test]
    fn a_missing_imported_file_is_one_e0381_at_the_import() {
        let t = TempTree::new();
        let src =
            "import \"nope.datum\";\nfn main() { process fdm; emit box(1.0mm, 1.0mm, 1.0mm); }\n";
        t.write("solo/main.datum", src);
        let loaded = load(&t.path("solo/main.datum"));
        let errs: Vec<&Diagnostic> = loaded
            .diagnostics
            .iter()
            .filter(|d| d.severity == crate::diag::Severity::Error)
            .collect();
        assert_eq!(errs.len(), 1, "exactly one diagnostic, got {errs:?}");
        let d = errs[0];
        assert_eq!(d.code.as_deref(), Some("E0381"));
        assert!(
            d.message
                .contains("cannot load imported module `nope.datum`: cannot read"),
            "{}",
            d.message
        );
        // The caret is on the `import` statement, not at the start of an unrelated line.
        let at = &loaded.source[d.span.start..d.span.end];
        assert!(at.contains("nope.datum"), "span covers `{at}`");
    }

    #[test]
    fn importing_a_non_datum_file_is_e0381_and_never_parses_it() {
        let t = TempTree::new();
        t.write(
            "solo/main.datum",
            "import \"notes.txt\";\nfn main() { process fdm; emit box(1.0mm, 1.0mm, 1.0mm); }\n",
        );
        t.write(
            "solo/notes.txt",
            "SECRET-TOKEN-1234 this is not datum source\n",
        );
        let loaded = load(&t.path("solo/main.datum"));
        assert_eq!(
            error_codes(&loaded),
            vec!["E0381".to_string()],
            "{:?}",
            error_messages(&loaded)
        );
        assert!(error_messages(&loaded)[0].contains("not a `.datum` source file"));
        assert!(
            !loaded.source.contains("SECRET-TOKEN")
                && loaded
                    .diagnostics
                    .iter()
                    .all(|d| !d.message.contains("SECRET")),
            "the non-datum file's bytes must never be loaded"
        );
    }

    #[test]
    fn single_file_imports_that_cycle_or_escape_are_rejected() {
        let t = TempTree::new();
        t.write(
            "proj/app/a.datum",
            "import \"b.datum\";\nfn main() { process fdm; emit box(1.0mm, 1.0mm, 1.0mm); }\n",
        );
        t.write(
            "proj/app/b.datum",
            "import \"a.datum\";\npub fn f() -> Length { return 1.0mm; }\n",
        );
        // a.datum is the only `fn main`, so the entry is promoted to the `app` module;
        // load the FILE through a folder with a second script so it is loaded alone.
        t.write(
            "proj/app/other.datum",
            "fn main() { process fdm; emit box(2.0mm, 2.0mm, 2.0mm); }\n",
        );
        let loaded = load(&t.path("proj/app/a.datum"));
        assert!(
            error_codes(&loaded).iter().any(|c| c == "E0387"),
            "{:?}",
            error_messages(&loaded)
        );

        t.write(
            "proj/app/esc.datum",
            "import \"../../outside.datum\";\nfn main() { process fdm; emit box(1.0mm, 1.0mm, 1.0mm); }\n",
        );
        t.write("outside.datum", "pub fn f() -> Length { return 1.0mm; }\n");
        let loaded = load(&t.path("proj/app/esc.datum"));
        assert!(
            error_codes(&loaded).iter().any(|c| c == "E0389"),
            "{:?}",
            error_messages(&loaded)
        );
    }

    /// W7 B5 / B6: a `lib/` module exporting a record struct, and an entry `main.datum`.
    fn struct_tree(entry: &str) -> TempTree {
        let t = TempTree::new();
        t.write(
            "proj/lib/seat.datum",
            "pub struct Seat { d: Length, n: Count, body: Solid, xs: [Length] }\n\
             struct Hidden { a: Length }\n\
             pub fn seat(d: Length) -> Seat { return Seat { d: d, n: 3, body: box(d, d, d), xs: [d, 2 * d] }; }\n\
             pub fn hidden() -> Length { let h = Hidden { a: 2mm }; return h.a; }\n",
        );
        t.write("proj/main.datum", entry);
        t
    }

    #[test]
    fn a_pub_struct_is_named_across_modules_in_types_and_literals_and_its_fields_read() {
        let t = struct_tree(
            "import \"lib\";\n\
             struct Holder { s: lib::Seat, k: Length }\n\
             fn width(s: lib::Seat) -> Length { return s.d * s.n + s.xs[1]; }\n\
             fn first(ss: [lib::Seat]) -> lib::Seat { return ss[0]; }\n\
             fn main() {\n\
                 process fdm;\n\
                 let a: lib::Seat = lib::Seat { d: 4mm, n: 2, body: box(4mm, 4mm, 4mm), xs: [1mm, 2mm] };\n\
                 let b = lib::seat(5mm);\n\
                 let h = Holder { s: b, k: 1mm };\n\
                 let w = width(a) + first([b, a]).d + h.s.d + h.k + lib::seat(1mm).d + lib::hidden();\n\
                 emit box(w, 10mm, b.xs[0]);\n\
                 emit h.s.body;\n\
             }\n",
        );
        let r = crate::pipeline::compile_path(&t.path("proj/main.datum"));
        assert!(
            !r.has_errors(),
            "{:?}",
            r.diagnostics.iter().map(|d| &d.message).collect::<Vec<_>>()
        );
        let d = r.design.as_ref().expect("evaluated");
        // w = (4·2 + 2) + 5 + 5 + 1 + 1 + 2 = 24 mm; height = b.xs[0] = 5 mm.
        let boxes: Vec<(f64, f64, f64)> = d
            .shapes
            .iter()
            .filter_map(|s| match s.kind {
                crate::ir::ShapeKind::Box { dx, dy, dz } => Some((dx.value, dy.value, dz.value)),
                _ => None,
            })
            .collect();
        assert!(boxes.contains(&(24.0, 10.0, 5.0)), "{boxes:?}");
        // The `Solid` field is the very geometry built inside `lib::seat`.
        assert_eq!(r.emits.len(), 2);
    }

    #[test]
    fn qualified_struct_names_are_checked_like_paths() {
        for (body, code) in [
            ("let h = lib::Hidden { a: 1mm };", "E0385"),
            ("let t: lib::Hidden = lib::seat(1mm);", "E0385"),
            ("let t: lib::Nope = lib::seat(1mm);", "E0386"),
            ("let t: lib::seat = lib::seat(1mm);", "E0386"),
            ("let t = other::Seat { d: 1mm };", "E0384"),
        ] {
            let t = struct_tree(&format!(
                "import \"lib\";\nfn main() {{ process fdm; {body} emit box(1mm, 1mm, 1mm); }}\n"
            ));
            let loaded = load(&t.path("proj/main.datum"));
            assert!(
                error_codes(&loaded).iter().any(|c| c == code),
                "{body}: {:?}",
                error_messages(&loaded)
            );
        }
    }

    #[test]
    fn a_struct_field_read_is_typed_as_declared() {
        for (body, code) in [
            ("let a: Angle = lib::seat(1mm).d;", "E0100"),
            ("let a = lib::seat(1mm).width;", "E0121"),
        ] {
            let t = struct_tree(&format!(
                "import \"lib\";\nfn main() {{ process fdm; {body} emit box(1mm, 1mm, 1mm); }}\n"
            ));
            let r = crate::pipeline::compile_path(&t.path("proj/main.datum"));
            let codes: Vec<String> = r
                .diagnostics
                .iter()
                .filter_map(|d| d.code.clone())
                .collect();
            assert!(codes.iter().any(|c| c == code), "{body}: {codes:?}");
        }
    }

    #[test]
    fn a_local_shadows_a_module_function_in_an_imported_module_too() {
        // W7 bug 1 (the `ends` repro): `let ring = …` in an IMPORTED module that also
        // declares `fn ring` was mangled to `lib#0·ring` (E0100 unknown name); it works
        // when the module is the entry. Locals — `let`, parameters, loop and
        // comprehension variables — shadow a module item in both; a CALL still names
        // the function.
        let lib = "pub fn part() -> Solid {\n\
                       let ring = cylinder(10mm, 2mm, datum_z());\n\
                       return move(ring, 0mm, 0mm, 1mm);\n\
                   }\n\
                   fn ring(d: Length) -> Solid { return cylinder(d, 1mm, datum_z()); }\n\
                   pub fn by_param(ring: Length) -> Solid { return box(ring, ring, ring); }\n\
                   pub fn by_loop() -> Solid {\n\
                       let parts = [box(ring, 1mm, 1mm) for ring in [2mm, 3mm]];\n\
                       for ring in [4mm] { require(ring > 1mm); }\n\
                       let ring = ring(5mm);\n\
                       return union(ring, parts[0], parts[1]);\n\
                   }\n";
        let t = TempTree::new();
        t.write("proj/lib/lib.datum", lib);
        t.write(
            "proj/app/main.datum",
            "import \"../lib\";\n\
             fn main() { process fdm; emit lib::part(); emit lib::by_param(3mm); emit lib::by_loop(); }\n",
        );
        let imported = crate::pipeline::compile_path(&t.path("proj/app/main.datum"));
        assert!(
            !imported.has_errors(),
            "{:?}",
            imported
                .diagnostics
                .iter()
                .map(|d| &d.message)
                .collect::<Vec<_>>()
        );
        // The same module as the ENTRY builds the same geometry.
        t.write(
            "proj/solo/main.datum",
            &format!(
                "{}fn main() {{ process fdm; emit part(); emit by_param(3mm); emit by_loop(); }}\n",
                lib.replace("pub fn", "fn")
            ),
        );
        let entry = crate::pipeline::compile_path(&t.path("proj/solo/main.datum"));
        assert!(!entry.has_errors(), "{:?}", entry.diagnostics);
        let kinds = |r: &crate::pipeline::CompileResult| -> Vec<String> {
            r.design
                .as_ref()
                .unwrap()
                .shapes
                .iter()
                .map(|s| format!("{:?}", s.kind))
                .collect()
        };
        assert_eq!(kinds(&imported), kinds(&entry));
    }

    #[test]
    fn a_module_qualified_call_is_a_measured_obligations_threshold() {
        // B15, the conveyor's form: `obligation(2 * weight(chain) <= core::chain_hold(), fdm)`.
        let t = TempTree::new();
        t.write(
            "proj/core/params.datum",
            "pub fn chain_hold() -> Force { return 26N; }\n",
        );
        t.write(
            "proj/rig/main.datum",
            "import \"../core\";\n\
             fn main() { process fdm; let a = box(10mm, 10mm, 10mm); a.material = pla;\n\
                 obligation(2 * weight(a) <= core::chain_hold(), fdm);\n\
                 obligation(core::chain_hold() >= 4 * weight(a), fdm);\n\
                 emit a; }\n",
        );
        let r = crate::pipeline::compile_path(&t.path("proj/rig/main.datum"));
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let th: Vec<Option<f64>> = r
            .design
            .as_ref()
            .unwrap()
            .obligations
            .iter()
            .map(|o| o.predicate.as_ref().map(|p| p.threshold.value))
            .collect();
        assert_eq!(th, [Some(13.0), Some(6.5)]);
    }

    /// Compile `entry` and return (error messages, every imported asset as
    /// `(file path, product)`), the product read from the design's `asset_products`.
    fn compiled_assets(entry: &Path) -> (Vec<String>, Vec<(String, Option<String>)>) {
        let r = crate::pipeline::compile_path(entry);
        let errors = r
            .diagnostics
            .iter()
            .filter(|d| d.severity == crate::diag::Severity::Error)
            .map(|d| format!("[{}] {}", d.code.clone().unwrap_or_default(), d.message))
            .collect();
        let assets = r
            .design
            .as_ref()
            .map(|d| {
                d.imported_assets
                    .iter()
                    .enumerate()
                    .map(|(i, a)| {
                        let product = d.asset_products.get(&crate::ir::AssetId(i)).cloned();
                        (a.path.clone(), product)
                    })
                    .collect()
            })
            .unwrap_or_default();
        (errors, assets)
    }

    // Value: protects=an import_geometry / import_assembly in a project directory whose
    // name holds `#` (`proj#2/`); fails_when=the evaluator splits the resolved ABSOLUTE
    // path at its first `#` (false E0447 on `/…/proj`); why_new=no test put a `#` in the
    // project path; seam=none; no_claim=that the asset file is readable (check reads none).
    #[test]
    fn a_hash_in_the_project_directory_is_part_of_the_asset_path() {
        let t = TempTree::new();
        t.write("proj#2/part.stl", "solid x\nendsolid x\n");
        t.write("proj#2/asm.step", "ISO-10303-21;\n");
        t.write(
            "proj#2/main.datum",
            "import_geometry part \"part.stl\";\nimport_assembly asm \"asm.step\";\n\
             fn main() { process fdm; emit part; emit asm; }\n",
        );
        let (errors, assets) = compiled_assets(&t.path("proj#2/main.datum"));
        assert!(errors.is_empty(), "{errors:?}");
        assert_eq!(assets.len(), 2, "{assets:?}");
        assert!(assets[0].0.ends_with("proj#2/part.stl"), "{assets:?}");
        assert!(assets[1].0.ends_with("proj#2/asm.step"), "{assets:?}");
        assert_eq!((&assets[0].1, &assets[1].1), (&None, &None));
    }

    // Value: protects=an asset FILE named with `#` (`bracket#2.step`), and the LAST-`#`
    // rule (`a#b.step#gross` with `a#b.step` on disk); fails_when=the loader splits the
    // written path at its first `#` regardless of the filesystem; why_new=no test named a
    // file with `#`; seam=none; no_claim=the product is in the file (E0498 is build time).
    #[test]
    fn a_hash_in_the_asset_file_name_is_decided_by_the_filesystem() {
        let t = TempTree::new();
        t.write("m/bracket#2.step", "ISO-10303-21;\n");
        t.write("m/a#b.step", "ISO-10303-21;\n");
        t.write("m/asm.step", "ISO-10303-21;\n");
        t.write(
            "m/main.datum",
            "import_geometry b \"bracket#2.step\";\n\
             import_geometry g \"a#b.step#gross\";\n\
             import_geometry p \"asm.step#bracket.stp\";\n\
             import_geometry v \"vendor.step#klein\";\n\
             fn main() { process fdm; emit b; emit g; emit p; emit v; }\n",
        );
        let (errors, assets) = compiled_assets(&t.path("m/main.datum"));
        assert!(errors.is_empty(), "{errors:?}");
        let tails: Vec<(String, Option<String>)> = assets
            .iter()
            .map(|(path, product)| {
                let file = Path::new(path)
                    .file_name()
                    .unwrap()
                    .to_string_lossy()
                    .into_owned();
                (file, product.clone())
            })
            .collect();
        assert_eq!(
            tails,
            [
                ("bracket#2.step".to_string(), None),
                ("a#b.step".to_string(), Some("gross".to_string())),
                // A product named like a file: decided by what exists, never by extension.
                ("asm.step".to_string(), Some("bracket.stp".to_string())),
                // Nothing exists: the first-`#` rule (the missing file is E0445 at build).
                ("vendor.step".to_string(), Some("klein".to_string())),
            ]
        );
    }

    // Value: protects=a missing `bracket#2.step` still fails clearly at check (first-`#`
    // rule: file `bracket`, product `2.step`) and a selector on import_assembly stays
    // E0447; fails_when=the fallback drops the selector or the message hides the split;
    // why_new=the E0447 note naming the selector is new; seam=none; no_claim=E0445.
    #[test]
    fn a_missing_hash_named_asset_reports_the_selector_split() {
        let t = TempTree::new();
        t.write("m/asm.step", "ISO-10303-21;\n");
        t.write(
            "m/main.datum",
            "import_geometry b \"bracket#2.step\";\nimport_assembly a \"asm.step#top\";\n\
             fn main() { process fdm; emit b; emit a; }\n",
        );
        let (errors, _) = compiled_assets(&t.path("m/main.datum"));
        assert!(
            errors.iter().any(|e| e.starts_with("[E0447]")
                && e.contains("/m/bracket`")
                && e.contains("`2.step`, was read as a product selector")),
            "{errors:?}"
        );
        assert!(
            errors
                .iter()
                .any(|e| e.starts_with("[E0447]") && e.contains("asm.step#top")),
            "{errors:?}"
        );
    }
}
