//! What the SOURCE says about a shape: where its builder stands, what it is called, how
//! evaluation got there.
//!
//! ```text
//! fn bolt_hole(x: Length) -> Solid { return move(cylinder(6mm, 9mm, z), x, 0mm, -1mm); }
//! let left = bolt_hole(-10mm);
//! ```
//!
//! The cylinder is `left`: it is the value the call returned, and the call is what `left`
//! was set to. Without a `let` it is `bolt_hole`, and a shape that is neither bound nor
//! returned is only its builder, `cylinder`.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Component, Path, PathBuf};

use datum_core::ast::{Block, Expr, ForIter, Item, Program, Stmt};
use datum_core::build_chain::BuildStep;
use datum_core::context::display_symbol;
use datum_core::diag::{render_all_mapped, Severity, SourceMap};
use datum_core::ir::ShapeKind;
use datum_core::Span;
use datum_view_proto::{ChainStep, Diagnostic, SourceRef};

/// The longest excerpt, in characters.
const EXCERPT: usize = 120;

/// The most steps of a build chain that are written out: the outermost and the innermost half.
/// Each has its own place and excerpt, and a recursion of a few lines makes thousands of them for
/// every node.
const STEPS: usize = 32;

/// How the step that stands for the rest of them begins. No function has such a name.
pub(crate) const LEFT_OUT: &str = "… ";

/// Spans to places in the files as the user knows them.
pub(crate) struct Places<'a> {
    map: &'a SourceMap,
    /// The opened design's folder; files are shown relative to it.
    folder: PathBuf,
    /// Many shapes share a span and finding its line reads the file.
    seen: BTreeMap<Span, Option<SourceRef>>,
}

impl<'a> Places<'a> {
    pub(crate) fn new(map: &'a SourceMap, design: &Path) -> Self {
        let folder = if design.is_dir() {
            design.to_path_buf()
        } else {
            design.parent().map(Path::to_path_buf).unwrap_or_default()
        };
        Places {
            map,
            folder: clean(&folder),
            seen: BTreeMap::new(),
        }
    }

    /// `None` for a span that stands for no source text (a generated shape).
    pub(crate) fn at(&mut self, span: Span) -> Option<SourceRef> {
        if span.is_empty() {
            return None;
        }
        if let Some(known) = self.seen.get(&span) {
            return known.clone();
        }
        let (path, text, local) = self.map.locate(span);
        let found = text.get(local.start..local.end).map(|excerpt| {
            let (line, column) = line_column(text, local.start);
            let (end_line, end_column) = line_column(text, local.end);
            SourceRef {
                file: self.shown(path),
                line,
                column,
                end_line,
                end_column,
                excerpt: one_line(excerpt),
            }
        });
        self.seen.insert(span, found.clone());
        found
    }

    fn shown(&self, path: &str) -> String {
        let path = clean(Path::new(path));
        path.strip_prefix(&self.folder)
            .ok()
            .filter(|p| !p.as_os_str().is_empty())
            .map(Path::to_path_buf)
            .or_else(|| beside(&path, &self.folder))
            .unwrap_or(path)
            .display()
            .to_string()
    }

    /// The build chain of a shape, outermost step first. In the middle of a very long one a step
    /// says how many are left out: as a call, because the viewer knows calls and passes only, from
    /// where the first call among them stands.
    pub(crate) fn chain(&mut self, steps: &[BuildStep]) -> Vec<ChainStep> {
        // One left out would save nothing.
        if steps.len() <= STEPS + 1 {
            return self.steps(steps);
        }
        let (outer, rest) = steps.split_at(STEPS / 2);
        let (middle, inner) = rest.split_at(rest.len() - STEPS / 2);
        let call = (middle.iter()).find(|step| matches!(step, BuildStep::Call { .. }));
        let first = call.or(middle.first()).map(|step| match step {
            BuildStep::Call { span, .. } | BuildStep::Loop { span, .. } => *span,
        });
        let mut out = self.steps(outer);
        out.push(ChainStep::Call {
            function: format!("{LEFT_OUT}{} more steps", middle.len()),
            at: first.and_then(|span| self.at(span)).unwrap_or_default(),
        });
        out.extend(self.steps(inner));
        out
    }

    fn steps(&mut self, steps: &[BuildStep]) -> Vec<ChainStep> {
        steps
            .iter()
            .map(|step| match step {
                BuildStep::Call { function, span } => ChainStep::Call {
                    function: function.clone(),
                    at: self.at(*span).unwrap_or_default(),
                },
                BuildStep::Loop {
                    var,
                    pass,
                    value,
                    span,
                } => ChainStep::Loop {
                    var: var.clone(),
                    pass: *pass,
                    value: value.clone(),
                    at: self.at(*span).unwrap_or_default(),
                },
            })
            .collect()
    }

    pub(crate) fn diagnostic(&mut self, d: &datum_core::Diagnostic) -> Diagnostic {
        let mut rendered = without_colors(&render_all_mapped(std::slice::from_ref(d), self.map));
        // About the whole design: the caret would point at whatever stands at its start.
        if d.span == Span::new(0, 0) && d.labels.is_empty() {
            rendered.truncate(rendered.find('\n').map_or(rendered.len(), |end| end + 1));
        }
        Diagnostic {
            code: d.code.clone(),
            error: d.severity == Severity::Error,
            message: d.message.clone(),
            source: self.at(d.span),
            rendered,
        }
    }

    /// In source order, errors and notes alike, as `datum check` prints them.
    pub(crate) fn diagnostics(&mut self, all: &[datum_core::Diagnostic]) -> Vec<Diagnostic> {
        let mut sorted: Vec<&datum_core::Diagnostic> = all.iter().collect();
        sorted.sort_by_key(|d| (d.severity, d.span));
        sorted.into_iter().map(|d| self.diagnostic(d)).collect()
    }
}

/// `path` without `.` and with `a/..` folded, so `examples/../lib` reads `lib`.
pub(crate) fn clean(path: &Path) -> PathBuf {
    let mut out = PathBuf::new();
    for part in path.components() {
        match part {
            Component::CurDir => {}
            Component::ParentDir
                if matches!(out.components().next_back(), Some(Component::Normal(_))) =>
            {
                out.pop();
            }
            other => out.push(other),
        }
    }
    out
}

/// A file next to the folder (`../lib/kopf.datum`), where both are written the same way.
fn beside(path: &Path, folder: &Path) -> Option<PathBuf> {
    if path.is_absolute() != folder.is_absolute() {
        return None;
    }
    let up_allowed = |p: &Path| p.components().all(|c| c != Component::ParentDir);
    if !up_allowed(folder) {
        return None;
    }
    let shared = path
        .components()
        .zip(folder.components())
        .take_while(|(a, b)| a == b)
        .count();
    // Only the root in common: the whole path says more than a row of `..`.
    let names = path
        .components()
        .take(shared)
        .filter(|c| matches!(c, Component::Normal(_)))
        .count();
    if path.is_absolute() && names == 0 {
        return None;
    }
    let mut out = PathBuf::new();
    for _ in folder.components().skip(shared) {
        out.push("..");
    }
    out.extend(path.components().skip(shared));
    Some(out)
}

/// 1-based line and column (in characters) of byte `at`.
fn line_column(text: &str, at: usize) -> (u32, u32) {
    let before = text.get(..at).unwrap_or(text);
    let line = before.bytes().filter(|b| *b == b'\n').count() + 1;
    let column = before.rsplit('\n').next().unwrap_or("").chars().count() + 1;
    (line as u32, column as u32)
}

/// Source text as one readable line.
fn one_line(text: &str) -> String {
    let mut out = String::new();
    for (i, word) in text.split_whitespace().enumerate() {
        if i > 0 {
            out.push(' ');
        }
        out.push_str(word);
        // Enough for any excerpt: a function body is not walked to its end.
        if out.len() > 8 * EXCERPT {
            break;
        }
    }
    if out.chars().count() <= EXCERPT {
        return out;
    }
    let mut short: String = out.chars().take(EXCERPT - 1).collect();
    short.push('…');
    short
}

/// `text` without ANSI colour sequences.
fn without_colors(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut chars = text.chars();
    while let Some(c) = chars.next() {
        if c == '\u{1b}' {
            for c in chars.by_ref() {
                if c.is_ascii_alphabetic() {
                    break;
                }
            }
        } else {
            out.push(c);
        }
    }
    out
}

/// What an initialiser's value is called.
enum Bound {
    Name(String),
    /// Element `1` (from 1) of a list literal.
    Nth(String, usize),
    /// An element of the list comprehension at this span, numbered by its pass.
    PerPass(String, Span),
}

/// The names the program gives to values, by the span of the expression that made them.
#[derive(Default)]
pub(crate) struct Names {
    bound: BTreeMap<Span, Bound>,
    /// Expressions whose value a function returns.
    returned: BTreeSet<Span>,
    /// What each call calls, as the source spells it.
    callee: BTreeMap<Span, String>,
    functions: BTreeSet<String>,
}

impl Names {
    pub(crate) fn of(program: &Program) -> Self {
        let mut names = Names::default();
        for item in program {
            if let Item::Fn(f) = item {
                names.functions.insert(display_symbol(&f.name.node));
                names.block(&f.body, &mut BTreeMap::new());
            }
        }
        names
    }

    /// What to call the shape the builder at `span` made, run in `chain`: the name its
    /// caller gave it, else its own `let`, else the function that returned it.
    pub(crate) fn of_shape(&self, span: Span, chain: &[BuildStep]) -> Option<String> {
        let mut at = span;
        let mut outside = chain;
        let (mut name, mut function) = (None, None);
        loop {
            let call = outside
                .iter()
                .rposition(|s| matches!(s, BuildStep::Call { .. }));
            let frame = &outside[call.map_or(0, |k| k + 1)..];
            match self.bound.get(&at) {
                Some(Bound::Name(n)) => name = Some(n.clone()),
                Some(Bound::Nth(n, k)) => name = Some(format!("{n} {k}")),
                Some(Bound::PerPass(n, list)) => {
                    let pass = frame.iter().rev().find_map(|s| match s {
                        BuildStep::Loop { pass, span, .. } if span == list => Some(pass + 1),
                        _ => None,
                    });
                    name = Some(match pass {
                        Some(k) => format!("{n} {k}"),
                        None => n.clone(),
                    });
                }
                None => {}
            }
            let Some(k) = call.filter(|_| self.returned.contains(&at)) else {
                break;
            };
            let BuildStep::Call { function: f, span } = &outside[k] else {
                break;
            };
            function = Some(f.clone());
            at = *span;
            outside = &outside[..k];
        }
        name.or(function)
    }

    /// The builder in source spelling: the builtin called at `span`, else the shape's own
    /// kind (a shape the compiler made on its own).
    pub(crate) fn builder(&self, span: Span, kind: &ShapeKind) -> String {
        match self.callee.get(&span) {
            Some(c) if !self.functions.contains(c) => c.clone(),
            _ => builder_name(kind).to_string(),
        }
    }

    /// `set`: what each local was last set to, for `return body;`.
    fn block(&mut self, block: &Block, set: &mut BTreeMap<String, Span>) {
        for stmt in &block.stmts {
            match stmt {
                Stmt::Let { name, value, .. } => {
                    self.bind(&name.node, value);
                    self.expr(value);
                    let made = match value {
                        Expr::Ident { name, .. } => set.get(name).copied(),
                        other => Some(other.span()),
                    };
                    match made {
                        Some(span) => set.insert(name.node.clone(), span),
                        None => set.remove(&name.node),
                    };
                }
                Stmt::Return { value, .. } => {
                    match value {
                        Expr::Ident { name, .. } => self.returned.extend(set.get(name)),
                        other => {
                            self.returned.insert(other.span());
                        }
                    }
                    self.expr(value);
                }
                Stmt::Emit { value, .. }
                | Stmt::LetTuple { value, .. }
                | Stmt::Expr { expr: value, .. } => self.expr(value),
                Stmt::Assign { target, value, .. } => {
                    self.expr(target);
                    self.expr(value);
                }
                Stmt::Name { target, .. } => self.expr(target),
                Stmt::Process { settings, .. } => {
                    for s in settings {
                        self.expr(&s.value);
                    }
                }
                Stmt::If {
                    cond,
                    then_block,
                    else_block,
                    ..
                } => {
                    self.expr(cond);
                    self.block(then_block, set);
                    if let Some(b) = else_block {
                        self.block(b, set);
                    }
                }
                Stmt::For { iter, body, .. } => {
                    self.iter(iter);
                    self.block(body, set);
                }
            }
        }
    }

    fn bind(&mut self, name: &str, value: &Expr) {
        match value {
            Expr::List { elems, .. } => {
                for (i, e) in elems.iter().enumerate() {
                    self.bound
                        .insert(e.span(), Bound::Nth(name.to_string(), i + 1));
                }
            }
            Expr::ListComp { elem, span, .. } => {
                self.bound
                    .insert(elem.span(), Bound::PerPass(name.to_string(), *span));
            }
            other => {
                self.bound
                    .insert(other.span(), Bound::Name(name.to_string()));
            }
        }
    }

    fn iter(&mut self, iter: &ForIter) {
        match iter {
            ForIter::Range { start, end } => {
                self.expr(start);
                self.expr(end);
            }
            ForIter::List(e) => self.expr(e),
        }
    }

    /// Notes every call inside `e`. The parser bounds how deep an expression nests.
    fn expr(&mut self, e: &Expr) {
        match e {
            Expr::Number { .. }
            | Expr::Int { .. }
            | Expr::Str { .. }
            | Expr::Ident { .. }
            | Expr::Path { .. } => {}
            Expr::Binary { lhs, rhs, .. } => {
                self.expr(lhs);
                self.expr(rhs);
            }
            Expr::Unary { operand, .. } => self.expr(operand),
            Expr::Call { callee, args, span } => {
                match callee.as_ref() {
                    Expr::Ident { name, .. } => {
                        self.callee.insert(*span, display_symbol(name));
                    }
                    Expr::Path { module, name, .. } => {
                        self.callee
                            .insert(*span, format!("{}::{}", module.node, name.node));
                    }
                    other => self.expr(other),
                }
                for a in args {
                    self.expr(&a.value);
                }
            }
            Expr::Field { base, .. } => self.expr(base),
            Expr::StructLit { fields, .. } => {
                for f in fields {
                    self.bind(&f.name.node, &f.value);
                    self.expr(&f.value);
                }
            }
            Expr::List { elems, .. } | Expr::Tuple { elems, .. } => {
                for e in elems {
                    self.expr(e);
                }
            }
            Expr::ListComp { elem, iter, .. } => {
                self.iter(iter);
                self.expr(elem);
            }
            Expr::Index { base, index, .. } => {
                self.expr(base);
                self.expr(index);
            }
            Expr::Spread { list, .. } => self.expr(list),
        }
    }
}

/// The builtin that makes a shape of this kind.
fn builder_name(kind: &ShapeKind) -> &'static str {
    match kind {
        ShapeKind::SurfacePatch { .. } => "surface_patch",
        ShapeKind::Axis => "datum_z",
        ShapeKind::Cylinder { .. } => "cylinder",
        ShapeKind::Cone { .. } => "cone",
        ShapeKind::TrimSurface { .. } => "trim_surface",
        ShapeKind::Box { .. } => "box",
        ShapeKind::Revolve { .. } | ShapeKind::RevolveProfile { .. } => "revolve",
        ShapeKind::Sphere { .. } => "sphere",
        ShapeKind::BoreHole { .. } => "bore_hole",
        ShapeKind::Fillet { .. } => "fillet",
        ShapeKind::Chamfer { .. } => "chamfer",
        ShapeKind::FilletIn { .. } => "fillet_in",
        ShapeKind::ChamferIn { .. } => "chamfer_in",
        ShapeKind::Translate { .. } => "move",
        ShapeKind::Rotate { .. } => "rotate",
        ShapeKind::Mirror { .. } => "mirror",
        ShapeKind::Extrude { .. } => "extrude",
        ShapeKind::Shell { .. } => "shell",
        ShapeKind::FilletEdges { .. } => "fillet_edges",
        ShapeKind::ChamferEdges { .. } => "chamfer_edges",
        ShapeKind::Sweep { .. } => "sweep",
        ShapeKind::SweepSections { .. } => "sweep_sections",
        ShapeKind::Loft { .. } => "loft",
        ShapeKind::Stitch => "stitch",
        ShapeKind::Thicken { .. } => "thicken",
        ShapeKind::PlacedLoft { .. } => "loft_sections",
        ShapeKind::Gear { .. } => "helical_gear",
        ShapeKind::Union => "union",
        ShapeKind::Cut => "cut",
        ShapeKind::CutOpt => "cut_opt",
        ShapeKind::Intersect => "intersect",
        ShapeKind::Fuse => "fuse",
        ShapeKind::LinearPattern { .. } => "linear_pattern",
        ShapeKind::CircularPattern { .. } => "circular_pattern",
        ShapeKind::ImportedSolid { .. } => "import_geometry",
        ShapeKind::ImportedAssembly { .. } => "import_assembly",
        ShapeKind::PocketToFit { .. } => "pocket_to_fit",
        ShapeKind::InsertionBevel { .. } => "insertion_bevel",
        ShapeKind::InsertionChannel { .. } => "insertion_channel",
        ShapeKind::SweptVolume { .. } => "swept_volume",
        ShapeKind::Opaque => "shape",
    }
}
