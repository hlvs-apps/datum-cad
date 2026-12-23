//! INCREMENTAL push: what `datum fusion-push` needs to bring an existing folder of a DOCUMENTS
//! export up to date instead of pushing it again (docs/targets/FUSION.md §14).
//!
//! Every document datum saves carries its datum IDENTITY (a part's key — its naming site
//! for a named part, else its member path —, `parameters`, `assembly`) and the FINGERPRINTS of
//! what built it, as design attributes. The export writes them into each document's main
//! script as one `// DATUM-DOC {json}` line ([`manifest_line`]):
//!
//! - `fp` — the document's scripts, byte for byte, with the export identities taken out (they
//!   hash the whole model, so they change with any change anywhere): equal = the document is
//!   what datum would build now;
//! - `structure` — what the scripts BUILD, read as a syntax tree ([`structure_masking`]): datum's
//!   helper functions left out, and only the numbers an update of the parameters changes or
//!   checks masked — an explicit allow-list ([`call_mask`], [`table_mask`]): the value a free
//!   parameter is declared with and every parameter's comment, a sketch's default coordinates
//!   beside their expressions, an edge's or face's key point beside its expressions, a joint
//!   origin's anchor and frame, datum's measured build, the poses every update checks. Every
//!   other number (a constant box placed by `prismAt`, a fixed polygon, a frozen body and its
//!   pose, a joint's kind, axis or limits) is structure: equal while only parameter VALUES or
//!   DESCRIPTIONS changed — the part's timeline is the one it has, so updating its derived
//!   parameters and comments (and checking it) is enough. Tagged with its recipe
//!   ([`STRUCTURE_RECIPE`]): one stamped by another recipe is not compared.
//!
//! The runner then rebuilds a changed part IN its existing document (a new version of the same
//! file, so an outside assembly that inserts it keeps the reference): the timeline wiped
//! except the joint origins, the part's scripts run with [`NEW_DOC`] replaced by [`IN_PLACE`],
//! and every joint origin re-pointed (the prelude's `jointOrigins`), so outside joints on the
//! `datum:<k>` joint origins survive. An update only refreshes the derived parameters and
//! checks the part ([`part_update_script`]).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::OnceLock;

use oxc_allocator::Allocator;
use oxc_ast::ast::{
    ArrayExpression, ArrowFunctionExpression, BinaryExpression, BinaryOperator, BindingPattern,
    CallExpression, Expression, ExpressionStatement, FunctionBody, NewExpression, NumericLiteral,
    Statement, StringLiteral, TemplateLiteral, UnaryExpression, UnaryOperator,
};
use oxc_ast_visit::{walk, Visit};
use oxc_parser::Parser;
use oxc_span::{GetSpan, SourceType, Span};

use crate::model::{ComponentId, ParamModel, ParamRole};

/// The statement every first script of a document starts its document with.
pub const NEW_DOC: &str = "app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);";

/// What [`NEW_DOC`] becomes for a REBUILD in place: the active document must be the one the
/// runner opened and wiped (it stamps `datum` / `rebuild`); the stamp is consumed.
pub const IN_PLACE: &str =
    "{ const rp: any = adsk.core.Application.get().activeProduct; const ra = rp && \
     rp.attributes ? rp.attributes.itemByName('datum', 'rebuild') : null; if (!ra) throw new \
     Error('datum: the document to rebuild in place is not the active one'); ra.deleteMe(); }";

/// Where the runner puts the id of the document an update script opens (a `DataFile.id`).
pub const DOC_ID_MARK: &str = "@datum-doc-id@";

/// `datumWork(doc)`: the design attribute `datum` / `work` = the version of its file datum
/// opened (`DataFile.latestVersionNumber`) — what every datum script writes into a SAVED
/// document it changes, first thing after opening it and again after bringing its references up
/// to date (that may reload it). An open copy with unsaved changes stamped so at its file's latest
/// version is datum's own unfinished work — a run that stopped while updating, editing, wiping
/// or checking it — which `fusion-push` closes unsaved instead of refusing ([`LEFTOVER_FN`]).
/// Saved into a version it is inert: that version is newer than the one it names.
pub const WORK_FN: &str = "function datumWork(doc: any) { const d: any = doc ? \
     doc.products.itemByProductType('DesignProductType') : null; if (d && doc.dataFile) \
     d.attributes.add('datum', 'work', String(doc.dataFile.latestVersionNumber)); }\n";

/// `datumLeftover(x)`: whether open document `x` is datum's own unfinished copy — unsaved
/// changes and stamped `datum` / `work` ([`WORK_FN`]) or `datum` / `rebuild` (wiped for its
/// rebuild) with its file's LATEST version. A user's unsaved edit of a saved document is never
/// one (a stamp saved into a version names an older one), nor is a document never saved.
pub const LEFTOVER_FN: &str = "function datumLeftover(x: any): boolean { if (!x || \
     !x.isModified || !x.dataFile) return false; const d: any = \
     x.products.itemByProductType('DesignProductType'); if (!d) return false; const v = \
     String(x.dataFile.latestVersionNumber); for (const n of ['work', 'rebuild']) { const a = \
     d.attributes.itemByName('datum', n); if (a && a.value === v) return true; } return false; }\n";

/// What an error starts with that leaves a document as it is because someone changed it in
/// Fusion (`E0929`).
pub const UNSAVED_MARK: &str = "folder not updated: ";

/// The start of a manifest line.
pub const MANIFEST_MARK: &str = "// DATUM-DOC ";

/// One document's manifest: what the runner compares with the attributes the saved document
/// carries.
#[derive(Clone, Debug, PartialEq)]
pub struct DocManifest {
    /// `part`, `parameters` or `assembly`.
    pub kind: String,
    /// The datum identity (stable across renames): a part's naming site `name:<site>` or
    /// member path `member:<path>`; `parameters`; `assembly`.
    pub key: String,
    /// The document name (a part's; the parameters and assembly documents are named by the
    /// runner).
    pub name: String,
    /// A part's component name as an export before part names called it (the member's base
    /// name): how a document of such an export is recognised (adopted).
    pub legacy: Option<String>,
    /// The export identity the document's scripts stamp (`datum` / `export` or `parameters`).
    pub identity: String,
    /// [`fingerprint`] of its scripts.
    pub fp: String,
    /// [`structure`] of its scripts.
    pub structure: String,
    /// The assembly: how many of its scripts insert, joint and check (in that order).
    pub counts: Option<[usize; 3]>,
    /// Its folder in a folder TREE (`[tree]` of the project file, FUSION.md §15): the path
    /// below the tree root its rule gives (before a single-document subfolder is collapsed).
    pub folder: Option<String>,
    /// Why the tree's rules give it no folder (`fusion-push --tree` refuses, `E0951`).
    pub folder_error: Option<String>,
}

/// The start of the export-wide TREE line in the main script's header (`// DATUM-TREE {json}`,
/// FUSION.md §15): the export's scope, the retired folder, the collapse switch and the names
/// the registry retired.
pub const TREE_MARK: &str = "// DATUM-TREE ";

/// A JSON string literal that is also safe in a `//` comment line (the manifest and tree
/// headers): every control character and the JavaScript line terminators U+2028 / U+2029 —
/// which would end the comment, the rest of the line then being code — as `\uXXXX`.
pub fn json(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 || c == '\u{2028}' || c == '\u{2029}' => {
                out.push_str(&format!("\\u{:04x}", c as u32))
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// The manifest's header line (`// DATUM-DOC {json}` and a newline).
pub fn manifest_line(m: &DocManifest) -> String {
    let mut f = vec![
        format!("\"kind\":{}", json(&m.kind)),
        format!("\"key\":{}", json(&m.key)),
        format!("\"name\":{}", json(&m.name)),
    ];
    if let Some(l) = &m.legacy {
        f.push(format!("\"legacy\":{}", json(l)));
    }
    f.push(format!("\"identity\":{}", json(&m.identity)));
    f.push(format!("\"fp\":{}", json(&m.fp)));
    f.push(format!("\"structure\":{}", json(&m.structure)));
    if let Some([a, b, c]) = m.counts {
        f.push(format!("\"counts\":[{a},{b},{c}]"));
    }
    if let Some(p) = &m.folder {
        f.push(format!("\"folder\":{}", json(p)));
    }
    if let Some(e) = &m.folder_error {
        f.push(format!("\"folder_error\":{}", json(e)));
    }
    format!("{MANIFEST_MARK}{{{}}}\n", f.join(","))
}

/// FNV-1a 64.
fn fnv(h: u64, s: &str) -> u64 {
    s.bytes()
        .fold(h, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3))
}

const FNV0: u64 = 0xcbf2_9ce4_8422_2325;

/// FNV-1a 64 of `s` continued from `h` (`0`: a fresh hash), the group hashes of
/// `stages::with_marks`.
pub(crate) fn chain(h: u64, s: &str) -> u64 {
    fnv(if h == 0 { FNV0 } else { h }, s)
}

/// `text` without its comment lines (the header: the mark, the run order, the manifest) and
/// every `volatile` string (the export identities) taken out.
fn content(text: &str, volatile: &[&str]) -> String {
    let mut out = String::with_capacity(text.len());
    for l in text.lines() {
        if l.trim_start().starts_with("//") {
            continue;
        }
        out.push_str(l);
        out.push('\n');
    }
    for v in volatile.iter().filter(|v| !v.is_empty()) {
        out = out.replace(v, "");
    }
    out
}

/// The content fingerprint of a document's scripts (16 hex digits): every script in run
/// order, comment lines and the `volatile` export identities left out, and the values every
/// parameter is DECLARED with masked ([`mask_declared`]: a part script declares every free
/// parameter of the export, also those it does not read) — the values of the parameters the
/// document reads are `reads` (`name=value` lines, hashed as well).
pub fn fingerprint(texts: &[&str], volatile: &[&str], reads: &[String]) -> String {
    let mut h = FNV0;
    for t in texts {
        h = fnv(h, &mask_declared(&content(t, volatile)));
        h = fnv(h, "\u{0}");
    }
    for r in reads {
        h = fnv(h, r);
        h = fnv(h, "\n");
    }
    format!("{h:016x}")
}

/// The version tag of the [`structure`] recipe, the start of every structure it makes
/// (`s2:<16 hex digits>`). A structure stamped by another recipe — an older datum's, untagged —
/// cannot be compared with this one: `fusion-push` plans such a document like a value change (an
/// UPDATE, checked; one that does not follow is rebuilt) and stamps the new structure.
pub const STRUCTURE_RECIPE: &str = "s2:";

/// The STRUCTURE fingerprint ([`structure_masking`] without strings of its own to mask).
pub fn structure(texts: &[&str], volatile: &[&str]) -> String {
    structure_masking(texts, volatile, &[])
}

/// The STRUCTURE fingerprint of a document's scripts ([`STRUCTURE_RECIPE`] and 16 hex digits):
/// what they BUILD, read as a syntax tree — equal while they differ only in what an update of
/// the parameters changes or checks, different for anything else (a rebuild is always safe; an
/// update that misses a change leaves the document wrong and stamped up to date):
///
/// - datum's HELPERS (a top-level declaration of a name the prelude or the frozen-body runtime
///   declares) are no structure: a datum upgrade that changes one is an update, checked;
///   everything else is — the build (`function run()`), a frozen body and its data key, every
///   data TABLE (a top-level array: the assembly's rows, the joints, the member table);
/// - a number is masked only where the allow-list says it is a parameter's VALUE or a check
///   ([`call_mask`], [`table_mask`]): a key point beside its expressions and a joint origin's
///   anchor too (picked on the default geometry, moved by a parameter); every other number — of
///   `prismAt`, `polyAt`, `moveM`, a frozen body's pose, `helix`, `spline`, a key's direction or
///   normal, a joint row, a helper added later — is structure;
/// - the strings `masked` (the joint-origin names and keys, [`site_strings`]: a rename is an
///   update) are masked, every other string is structure; the `volatile` texts (the export
///   identities, a part's own quoted name) are taken out;
/// - a table cut between scripts (the assembly's insert / check rows) counts as ONE run of
///   rows: where the cut falls (it moves with the length of the numbers) is no structure.
///
/// A script that does not parse is structure as a whole (its every byte).
pub fn structure_masking(texts: &[&str], volatile: &[&str], masked: &[String]) -> String {
    let mut h = FNV0;
    let mut tables: BTreeMap<String, u64> = BTreeMap::new();
    for t in texts {
        let s = shape(&structure_content(t, volatile), masked);
        h = fnv(h, &s.code);
        h = fnv(h, "\u{0}");
        for (name, rows) in s.tables {
            let th = tables.entry(name).or_insert(FNV0);
            for r in rows {
                *th = fnv(fnv(*th, &r), "\u{0}");
            }
        }
    }
    for (name, th) in &tables {
        h = fnv(fnv(fnv(h, name), "\u{1}"), &format!("{th:016x}"));
    }
    format!("{STRUCTURE_RECIPE}{h:016x}")
}

/// One script as [`structure_masking`] reads it, as text: its build (every kept top-level
/// statement, masked) and then each data table (`NAME = [row, row, …];`).
pub fn structure_text(code: &str) -> String {
    let s = shape(code, &[]);
    let mut out = s.code;
    for (name, rows) in s.tables {
        out.push_str(&format!("\n{name} = [{}];", rows.join(", ")));
    }
    out
}

/// [`content`] for the structure: a `volatile` text in quotes (a part's own name) leaves an
/// empty string literal, so the script still parses.
fn structure_content(text: &str, volatile: &[&str]) -> String {
    let mut out = content(text, &[]);
    for v in volatile.iter().filter(|v| !v.is_empty()) {
        let quote = v.chars().next().filter(|q| matches!(q, '\'' | '"' | '`'));
        let empty = match quote {
            Some(q) if v.len() >= 2 && v.ends_with(q) => format!("{q}{q}"),
            _ => String::new(),
        };
        out = out.replace(v, &empty);
    }
    out
}

/// What [`structure_masking`] masks of a number (or a string).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Mask {
    /// Structure: kept.
    Keep,
    /// Its numbers.
    Numbers,
    /// Its numbers and strings (a declared value, a parameter's comment).
    Values,
}

/// The ALLOW-LIST of a call's arguments (`arg`, 0-based, of the function `call` called with
/// `argc` arguments; `path`: the element indices inside it) whose numbers a parameter update
/// changes or that only a check reads. Anything not listed is structure — a helper added later
/// too.
fn call_mask(call: &str, arg: usize, argc: usize, path: &[usize]) -> Mask {
    match (call, arg) {
        // The value a free parameter is declared with (the part reads it from the parameters
        // document) and its comment (a changed description is an update: set in place); a
        // derived parameter's expression (argument 2 of `param`) is structure.
        ("paramRef", 2 | 4) | ("param", 4) => Mask::Values,
        // The internal value every parameter is expected at.
        ("paramRef" | "param", 5) => Mask::Numbers,
        // A sketch curve's default coordinates and sizes, each written beside its expression
        // (a string: the structure, a constant in it as well) — a chain's start and segments,
        // a hole's centre, a pipe section's start and diameter likewise.
        ("rect", 1..=4)
        | ("circle", 1..=3)
        | ("ellipse" | "chain", 1 | 2)
        | ("poly" | "halfDisc", 1)
        | ("hole" | "pathCircle", 2 | 3) => Mask::Numbers,
        // A sketch's frame and an angled plane's normal: its plane's at the export values (the
        // plane's offset or angle an expression).
        ("frame", 3..=5) | ("anglePlane", 4) => Mask::Numbers,
        // Datum's measured build of a part, an occurrence's pose: only checked.
        ("checkPart", 2) | ("POSE", 1) => Mask::Numbers,
        // An edge's or a face's KEY point (`edgeByKey(bodies, p, dir, exprs)`, `faceByKey(c,
        // bodies, p, n, exprs)`): picked ONCE on the default geometry, then Fusion's topology
        // naming carries the entity through a change — a parameter that moves the edge moves
        // the numbers. The expressions they follow (`exprs`, a string each) are structure:
        // another edge or face (another expression, a constant moved) is a rebuild; so are its
        // direction and normal (constants of the box catalog datum keys on). A key without its
        // expressions (an older script) is structure as a whole.
        ("edgeByKey", 1) if argc >= 4 => Mask::Numbers,
        ("faceByKey", 2) if argc >= 5 => Mask::Numbers,
        // A joint origin's ANCHOR and frame (row elements 2 to 17: the rim or face point, its
        // normal and the rim's radius — the entity it sits on, picked on the default geometry
        // like an edge's key —, then the frame's origin, z and x at the export values): a
        // parameter moves them, and every update checks each joint origin sits at datum's frame
        // (`checkJointOrigins`, 1e-4 mm; one elsewhere is re-pointed by the edit, or the update
        // fails its check and the part is rebuilt). The anchor's KIND (element 1: the component
        // origin, a rim, a face), the frame's offset expressions and the keys are structure.
        ("jointOrigins" | "checkJointOrigins", 1) if matches!(path, [_, 2..=17]) => Mask::Numbers,
        _ => Mask::Keep,
    }
}

/// The ALLOW-LIST of a top-level data table's elements (`path`: row, column) that a parameter
/// update changes or that only a check reads.
fn table_mask(table: &str, path: &[usize]) -> Mask {
    match table {
        // An occurrence's pose in the assembly's insert, check and motion rows (`[document or
        // row, 9 rotation entries, 3 translations, …]`): the check run by every update compares
        // each occurrence with it (1e-4 mm, rotation entries 1e-6). The document, the row and
        // the grounding are structure.
        "ROWS" if matches!(path, [_, 1..=12]) => Mask::Numbers,
        // A part's box in the assembly check: only checked.
        "BOXES" => Mask::Numbers,
        _ => Mask::Keep,
    }
}

/// One script's structure: its build and its data tables' rows (each table's rows hashed as
/// one run across a document's scripts).
struct Shape {
    code: String,
    tables: Vec<(String, Vec<String>)>,
}

fn shape(src: &str, strings: &[String]) -> Shape {
    let alloc = Allocator::default();
    let parsed = Parser::new(&alloc, src, SourceType::ts().with_script(true)).parse();
    if parsed.fatal_error || parsed.diagnostics.has_errors() {
        return Shape {
            code: src.to_string(),
            tables: Vec::new(),
        };
    }
    let helpers = helper_names();
    let mut out = Shape {
        code: String::new(),
        tables: Vec::new(),
    };
    for st in &parsed.program.body {
        if let Some((name, rows)) = table_of(st) {
            let rows = rows
                .elements
                .iter()
                .enumerate()
                .map(|(i, e)| {
                    let frames = vec![Frame::Table(name.to_string()), Frame::Elem(i)];
                    let mut m = Masker::new(strings, frames);
                    m.visit_array_expression_element(e);
                    m.text(src, e.span())
                })
                .collect();
            out.tables.push((name.to_string(), rows));
            continue;
        }
        let names = declared_names(st);
        if !names.is_empty() && names.iter().all(|n| helpers.contains(*n)) {
            continue;
        }
        let mut m = Masker::new(strings, Vec::new());
        m.visit_statement(st);
        let text = m.text(src, st.span());
        if text.is_empty() {
            continue;
        }
        if !out.code.is_empty() {
            out.code.push('\n');
        }
        out.code.push_str(&text);
    }
    out
}

/// `const NAME = [ … ];`: a data TABLE (whatever its name) and its array.
fn table_of<'s, 'a>(st: &'s Statement<'a>) -> Option<(&'a str, &'s ArrayExpression<'a>)> {
    let Statement::VariableDeclaration(v) = st else {
        return None;
    };
    let [d] = v.declarations.as_slice() else {
        return None;
    };
    let (BindingPattern::BindingIdentifier(id), Some(Expression::ArrayExpression(a))) =
        (&d.id, &d.init)
    else {
        return None;
    };
    Some((id.name.as_str(), a))
}

/// The names a top-level declaration declares (none: no declaration).
fn declared_names<'a>(st: &Statement<'a>) -> Vec<&'a str> {
    match st {
        Statement::FunctionDeclaration(f) => f.id.iter().map(|i| i.name.as_str()).collect(),
        Statement::VariableDeclaration(v) => v
            .declarations
            .iter()
            .filter_map(|d| match &d.id {
                BindingPattern::BindingIdentifier(i) => Some(i.name.as_str()),
                _ => None,
            })
            .collect(),
        Statement::TSTypeAliasDeclaration(t) => vec![t.id.name.as_str()],
        Statement::TSInterfaceDeclaration(t) => vec![t.id.name.as_str()],
        _ => Vec::new(),
    }
}

/// Every name the top level of datum's prelude and frozen-body runtime declares: the HELPERS
/// a script carries above its build.
fn helper_names() -> &'static BTreeSet<String> {
    static NAMES: OnceLock<BTreeSet<String>> = OnceLock::new();
    NAMES.get_or_init(|| {
        let mut out = BTreeSet::new();
        for src in [
            super::prelude::PRELUDE,
            super::brep::RUNTIME,
            super::brep::LIB_RUNTIME,
        ] {
            let alloc = Allocator::default();
            let parsed = Parser::new(&alloc, src, SourceType::ts().with_script(true)).parse();
            for st in &parsed.program.body {
                out.extend(declared_names(st).into_iter().map(str::to_string));
            }
        }
        out
    })
}

/// Where the [`Masker`] stands.
#[derive(Clone, Debug)]
enum Frame {
    /// Argument `1` of a call of the plain function `0` with `2` arguments.
    Arg(String, usize, usize),
    /// A top-level data table.
    Table(String),
    /// Element `0` of an array.
    Elem(usize),
    /// Inside another call, a function body: no rule of an outer call reaches in.
    Opaque,
}

/// Collects the spans [`structure_masking`] writes `#` (`cuts`) and the group MARK
/// statements it leaves out (`drops`: `TLM(g, 'hash');`, `stages::with_marks` — where the
/// build's groups start is no structure).
struct Masker<'s> {
    strings: &'s [String],
    frames: Vec<Frame>,
    cuts: Vec<Span>,
    drops: Vec<Span>,
}

impl<'s> Masker<'s> {
    fn new(strings: &'s [String], frames: Vec<Frame>) -> Self {
        Masker {
            strings,
            frames,
            cuts: Vec::new(),
            drops: Vec::new(),
        }
    }

    /// The rule of the innermost call / table around the current position.
    fn mask(&self) -> Mask {
        let Some(k) = self
            .frames
            .iter()
            .rposition(|f| !matches!(f, Frame::Elem(_)))
        else {
            return Mask::Keep;
        };
        let path: Vec<usize> = self.frames[k + 1..]
            .iter()
            .filter_map(|f| match f {
                Frame::Elem(i) => Some(*i),
                _ => None,
            })
            .collect();
        match &self.frames[k] {
            Frame::Arg(call, arg, argc) => call_mask(call, *arg, *argc, &path),
            Frame::Table(t) => table_mask(t, &path),
            Frame::Elem(_) | Frame::Opaque => Mask::Keep,
        }
    }

    fn masks_string(&self, value: &str) -> bool {
        self.mask() == Mask::Values || self.strings.iter().any(|s| s == value)
    }

    /// `src[span]` with every collected cut inside it written `#` and every drop left out
    /// with the whitespace after it (so the text is the one the build without it has).
    fn text(&self, src: &str, span: Span) -> String {
        let (a, b) = (span.start as usize, span.end as usize);
        let range = |s: &Span, drop: bool| (s.start as usize, s.end as usize, drop);
        let mut cuts: Vec<(usize, usize, bool)> = self
            .cuts
            .iter()
            .map(|s| range(s, false))
            .chain(self.drops.iter().map(|s| range(s, true)))
            .filter(|&(s, e, _)| s >= a && e <= b)
            .collect();
        cuts.sort_unstable();
        let mut out = String::with_capacity(b.saturating_sub(a));
        let mut at = a;
        for (s, mut e, drop) in cuts {
            if s < at {
                continue;
            }
            out.push_str(src.get(at..s).unwrap_or(""));
            if drop {
                let rest = src.get(e..b).unwrap_or("");
                e += rest.len() - rest.trim_start().len();
            } else {
                out.push('#');
            }
            at = e;
        }
        out.push_str(src.get(at..b).unwrap_or(""));
        out
    }

    fn opaque(&mut self, f: impl FnOnce(&mut Self)) {
        self.frames.push(Frame::Opaque);
        f(self);
        self.frames.pop();
    }
}

impl<'a> Visit<'a> for Masker<'_> {
    fn visit_expression_statement(&mut self, it: &ExpressionStatement<'a>) {
        if let Expression::CallExpression(c) = &it.expression {
            if matches!(&c.callee, Expression::Identifier(id) if id.name.as_str() == "TLM") {
                self.drops.push(it.span);
                return;
            }
        }
        walk::walk_expression_statement(self, it);
    }

    fn visit_call_expression(&mut self, it: &CallExpression<'a>) {
        let call = match &it.callee {
            Expression::Identifier(id) => Some(id.name.as_str().to_string()),
            _ => None,
        };
        let argc = it.arguments.len();
        self.frames.push(Frame::Opaque);
        self.visit_expression(&it.callee);
        for (i, a) in it.arguments.iter().enumerate() {
            if let Some(f) = self.frames.last_mut() {
                *f = call
                    .clone()
                    .map_or(Frame::Opaque, |c| Frame::Arg(c, i, argc));
            }
            self.visit_argument(a);
        }
        self.frames.pop();
    }

    fn visit_new_expression(&mut self, it: &NewExpression<'a>) {
        self.opaque(|m| walk::walk_new_expression(m, it));
    }

    fn visit_function_body(&mut self, it: &FunctionBody<'a>) {
        self.opaque(|m| walk::walk_function_body(m, it));
    }

    fn visit_arrow_function_expression(&mut self, it: &ArrowFunctionExpression<'a>) {
        self.opaque(|m| walk::walk_arrow_function_expression(m, it));
    }

    fn visit_array_expression(&mut self, it: &ArrayExpression<'a>) {
        for (i, e) in it.elements.iter().enumerate() {
            self.frames.push(Frame::Elem(i));
            self.visit_array_expression_element(e);
            self.frames.pop();
        }
    }

    fn visit_numeric_literal(&mut self, it: &NumericLiteral<'a>) {
        if self.mask() != Mask::Keep {
            self.cuts.push(it.span);
        }
    }

    fn visit_unary_expression(&mut self, it: &UnaryExpression<'a>) {
        // A sign in front of a masked number belongs to the value.
        if matches!(
            it.operator,
            UnaryOperator::UnaryNegation | UnaryOperator::UnaryPlus
        ) && matches!(it.argument, Expression::NumericLiteral(_))
            && self.mask() != Mask::Keep
        {
            self.cuts.push(it.span);
            return;
        }
        walk::walk_unary_expression(self, it);
    }

    fn visit_binary_expression(&mut self, it: &BinaryExpression<'a>) {
        // `<n> + i`: the first row of a table's CHUNK (an insert or check script of a table cut
        // between scripts) — where the table is cut is no structure.
        if it.operator == BinaryOperator::Addition
            && matches!(&it.left, Expression::NumericLiteral(_))
            && matches!(&it.right, Expression::Identifier(id) if id.name.as_str() == "i")
        {
            self.cuts.push(it.left.span());
            return;
        }
        walk::walk_binary_expression(self, it);
    }

    fn visit_string_literal(&mut self, it: &StringLiteral<'a>) {
        if self.masks_string(it.value.as_str().unwrap_or("")) {
            self.cuts.push(it.span);
        }
    }

    fn visit_template_literal(&mut self, it: &TemplateLiteral<'a>) {
        if let ([q], true) = (it.quasis.as_slice(), it.expressions.is_empty()) {
            let v = q
                .value
                .cooked
                .and_then(|c| c.as_str())
                .unwrap_or(q.value.raw.as_str());
            if self.masks_string(v) {
                self.cuts.push(it.span);
                return;
            }
        }
        walk::walk_template_literal(self, it);
    }
}

/// `code` with the VALUES the parameters are declared with written `#`: of `paramRef(datum,
/// fusion, value, unit, note, expect)` the value and the expected internal value, of
/// `param(…, expect)` (a derived parameter: its third argument is its expression) the
/// expected value — what the content [`fingerprint`] leaves out (a part script declares every
/// free parameter of the export, also those it does not read).
pub fn mask_declared(code: &str) -> String {
    let b = code.as_bytes();
    let mut out = String::with_capacity(code.len());
    let mut i = 0;
    // Inside a declaration call: (is paramRef, argument index, nesting depth).
    let mut call: Option<(bool, usize, i32)> = None;
    let ident = |c: u8| c.is_ascii_alphanumeric() || c == b'_' || c == b'$';
    // The values a parameter is declared with.
    let masked = |call: &Option<(bool, usize, i32)>| match call {
        Some((r, n, 0)) => (*r && *n == 2) || *n == 5,
        _ => false,
    };
    while i < b.len() {
        let c = b[i];
        if c == b'\'' || c == b'"' || c == b'`' {
            let start = i;
            i += 1;
            while i < b.len() && b[i] != c {
                if b[i] == b'\\' {
                    i += 1;
                }
                i += 1;
            }
            i = (i + 1).min(b.len());
            if masked(&call) {
                out.push('#');
            } else {
                out.push_str(code.get(start..i).unwrap_or(""));
            }
            continue;
        }
        let num_start =
            c.is_ascii_digit() || (c == b'.' && i + 1 < b.len() && b[i + 1].is_ascii_digit());
        if num_start && !out.as_bytes().last().copied().is_some_and(ident) {
            let start = i;
            while i < b.len()
                && (b[i].is_ascii_alphanumeric()
                    || b[i] == b'.'
                    || ((b[i] == b'+' || b[i] == b'-') && matches!(b[i - 1], b'e' | b'E')))
            {
                i += 1;
            }
            if masked(&call) {
                // a sign in front belongs to the value
                if out.ends_with('-') {
                    out.pop();
                }
                out.push('#');
            } else {
                out.push_str(code.get(start..i).unwrap_or(""));
            }
            continue;
        }
        if ident(c) {
            let start = i;
            while i < b.len() && ident(b[i]) {
                i += 1;
            }
            let word = code.get(start..i).unwrap_or("");
            out.push_str(word);
            if (word == "paramRef" || word == "param") && b.get(i) == Some(&b'(') {
                let prev = code[..start].bytes().next_back();
                if !prev.is_some_and(|p| ident(p) || p == b'.') {
                    out.push('(');
                    i += 1;
                    call = Some((word == "paramRef", 0, 0));
                }
            }
            continue;
        }
        if let Some((_, n, depth)) = call.as_mut() {
            match c {
                b'(' | b'[' | b'{' => *depth += 1,
                b')' | b']' | b'}' if *depth == 0 => call = None,
                b')' | b']' | b'}' => *depth -= 1,
                b',' if *depth == 0 => *n += 1,
                _ => {}
            }
        }
        out.push(c as char);
        i += 1;
    }
    out
}

/// The joint-origin NAMES and KEYS in the scripts of part `c` (every part: `None`, the
/// assembly), as the scripts spell them — what [`structure`] leaves out besides the volatile
/// identities: a change of names alone (a renamed face, the source-named joint origins of
/// FUSION.md §14.4 replacing `datum:<k>`) is an UPDATE that renames the joint origins in place,
/// never a rebuild.
pub fn site_strings(model: &ParamModel, c: Option<ComponentId>) -> Vec<String> {
    let mut out = Vec::new();
    for s in super::documents::joint_sites(model) {
        if c.is_some_and(|c| c.0 != s.component) {
            continue;
        }
        out.extend([s.name, s.key, s.legacy[0].clone(), s.legacy[1].clone()]);
    }
    out.sort();
    out.dedup();
    out
}

/// The free parameters part `c` reads (a feature's or a joint origin's expression, directly
/// or through a derived one) with their Fusion names and internal values: what an updated
/// part document must read from the parameters document.
pub fn part_reads(model: &ParamModel, c: ComponentId) -> Vec<(String, String, f64)> {
    let sites = super::documents::joint_sites(model);
    let rows = super::writer::free_param_rows(model);
    model
        .params
        .iter()
        .filter(|p| !p.structural && matches!(p.role, ParamRole::Free { .. }))
        .filter(|p| super::documents::component_reads(model, &sites, c.0, &p.name))
        .filter_map(|p| {
            let (_, fusion, _, _, expect) = rows.iter().find(|r| r.0 == p.name)?;
            Some((p.name.clone(), fusion.clone(), *expect))
        })
        .collect()
}

/// The UPDATE of part document `name` (component `c`; its document opened by id,
/// [`DOC_ID_MARK`]): its references brought to the latest PARAMETERS document (each parameter
/// it reads must then have its value at `model`'s defaults — `datum: reference not updated`
/// otherwise, the runner tries again), recomputed, checked against datum's build
/// (`checkPart`, 1e-4 mm), its frozen bodies against the stamps `frozen` of the ones datum builds
/// (`checkFrozen`, `writer::DocumentCalls::frozen`) and its joint origins against datum's frames
/// (`checkJointOrigins`), stamped with `identity`. It is not saved: the runner stamps and saves it.
/// A `datum check:` failure means the document does not follow by an update — the runner rebuilds
/// it, edited in place first.
pub fn part_update_script(
    model: &ParamModel,
    c: ComponentId,
    name: &str,
    identity: &str,
    marks: &[String],
    frozen: &[String],
) -> String {
    use super::writer::js;
    let marks_js: Vec<String> = marks.iter().map(|h| js(h)).collect();
    let stamps: Vec<String> = frozen.iter().map(|h| js(h)).collect();
    let stamps = if stamps.is_empty() {
        String::new()
    } else {
        format!("  checkFrozen({}, [{}]);\n", js(name), stamps.join(", "))
    };
    let row = model
        .components
        .get(c.0)
        .and_then(|k| k.expect.as_ref())
        .map(super::writer::expect_row);
    let sites = super::documents::joint_sites(model);
    let jo = super::documents::site_rows(&sites, c.0, |_, _| {
        ["0".to_string(), "0".to_string(), "0".to_string()]
    });
    let comments: Vec<String> = declared_comments(model)
        .iter()
        .map(|(d, c)| format!("[{}, {}]", js(d), js(c)))
        .collect();
    let reads: Vec<String> = part_reads(model, c)
        .iter()
        .map(|(d, f, e)| format!("[{}, {}, {}]", js(d), js(f), num(*e)))
        .collect();
    let check = match &row {
        Some(r) => format!(
            "  CHECKS.push({}({}, root, {r}));\n",
            super::writer::check_call(r),
            js(name)
        ),
        None => String::new(),
    };
    let jos = if jo.is_empty() {
        String::new()
    } else {
        format!("  checkJointOrigins(root, [{}]);\n", jo.join(", "))
    };
    let body = format!(
        "{WORK_FN}// [datum name, Fusion name, value (internal units)] — the parameters this part reads\n\
         const READS: any[][] = [{reads}];\n\
         // [datum name, comment] — every parameter the part declares (FUSION.md §3.4)\n\
         const COMMENTS: any[][] = [{comments}];\n\
         function run() {{\n\
         \x20 const app = adsk.core.Application.get();\n\
         \x20 // (an open copy was closed by the runner in a call of its own: closing and opening in one \
         call can hang the engine)\n\
         \x20 const file = app.data.findFileById('{DOC_ID_MARK}');\n\
         \x20 if (!file) throw new Error('no document {DOC_ID_MARK}');\n\
         \x20 const opened = app.documents.open(file, true);\n\
         \x20 if (!opened) throw new Error('cannot open ' + file.name);\n\
         \x20 opened.activate();\n\
         \x20 datumWork(opened);\n\
         \x20 opened.updateAllReferences();\n\
         \x20 // the update may reload the document: take it (and its design) again\n\
         \x20 const doc = app.activeDocument;\n\
         \x20 datumWork(doc);\n\
         \x20 DESIGN = doc.products.itemByProductType('DesignProductType') as Design;\n\
         \x20 const root = DESIGN.rootComponent;\n\
         \x20 for (const [dn, fn, e] of READS) {{\n\
         \x20   let p: any = null;\n\
         \x20   for (const cand of [fn, fn + '_', fn + '__']) if (!p) p = DESIGN.userParameters.itemByName(cand);\n\
         \x20   if (!p) throw new Error('datum check: part ' + {n} + ' has no parameter ' + dn);\n\
         \x20   if (Math.abs(p.value - e) > 1e-9 * Math.max(1, Math.abs(e))) throw new Error('datum: \
         reference not updated: ' + {n} + ' reads ' + dn + ' = ' + p.value + ', expected ' + e);\n\
         \x20 }}\n\
         {stamps}\
         \x20 DESIGN.computeAll();\n\
         \x20 checkHealth();\n\
         \x20 const COMMENTED = setComments(DESIGN, COMMENTS);\n\
         \x20 const CHECKS: any[] = [];\n\
         {check}{jos}\
         \x20 DESIGN.attributes.add('datum', 'export', {id});\n\
         \x20 // the build's group marks now hash THIS export's groups (the same structure)\n\
         \x20 {{ const H = [{marks}]; const a = DESIGN.attributes.itemByName('datum', 'marks'); \
         const m: any[] = a ? JSON.parse(a.value) : []; if (m.length && m.length === H.length) \
         DESIGN.attributes.add('datum', 'marks', JSON.stringify(m.map((x: any) => [x[0], H[x[0]], \
         x[2]]))); else if (a) a.deleteMe(); }}\n\
         \x20 report({{ ok: true, part: {n}, checks: CHECKS, joint_origins: JO_REPORT, comments: COMMENTED }});\n\
         }}\n\nrun();\n",
        marks = marks_js.join(", "),
        reads = reads.join(", "),
        comments = comments.join(", "),
        n = js(name),
        id = js(identity),
    );
    format!(
        "// Generated by datum-param (Fusion 360 target, DOCUMENTS). Do not edit: re-export \
         instead.\n// UPDATE of part `{name}` in its saved document: its parameters follow the \
         parameters document, its geometry and joint origins checked (docs/targets/FUSION.md \
         §14).\n{}{body}",
        super::prelude::prelude_for(&body)
    )
}

/// Where the runner puts the token its SCRATCH build of a part is stamped with (`datum` /
/// `scratch`): the document an EDIT script reads the new values from.
pub const SCRATCH_MARK: &str = "@datum-scratch@";

/// The in-place EDIT (FUSION.md §14.3) as TypeScript: `datumEdit(T, S)` brings part design `T`
/// to the values of design `S` — the same export built fresh in a scratch document — where
/// both timelines (up to datum's `datum Z up` move) have the SAME structure: the same kinds of
/// items, sketches with the same curves, constraints, dimensions and profiles, features with
/// the same dimensions. Then every user parameter's and dimension's expression, every sketch
/// point's position, every circle's radius and every free move's transform of `S` is set in
/// `T` — Fusion carries every face along, as for a parameter change, so a joint made outside
/// on a raw face keeps it. Anything else differs: `datum: not editable: …` (the runner
/// rebuilds the document). So do other letters: a letter has no dimensions, and its curves do not
/// keep their form while their points are moved one by one.
///
/// A frozen body has no values to set: its exact geometry must be the new build's already, by the
/// stamp on its base feature (`brep::frozen_stamp`). In a document of an older export without
/// that stamp the bodies the two base features hold are compared (`datumShape`: the numbers that
/// define every face and edge, points to 1e-5 mm) and the stamp is added.
const EDIT_JS: &str = r#"
function datumTimeline(d: any): any[] {
  const tl = d.timeline; let end = -1;
  for (let i = 0; i < tl.count; i++) { const e: any = tl.item(i).entity; if (e && e.objectType === adsk.fusion.MoveFeature.classType() && e.name === 'datum Z up') end = i; }
  const out: any[] = [];
  for (let i = 0; i <= end; i++) out.push(tl.item(i).entity);
  return out;
}
function datumOwner(p: any): number {
  try { let o: any = p.createdBy; if (o && o.parentSketch) o = o.parentSketch; return o && o.timelineObject ? o.timelineObject.index : -1; } catch (e) { return -1; }
}
function datumDims(d: any, n: number): any {
  const by: any = Object.create(null);
  const mps = d.rootComponent.modelParameters;
  for (let i = 0; i < mps.count; i++) {
    const p = mps.item(i), k = datumOwner(p);
    if (k < 0 || k >= n) continue;
    const key = k + '|' + p.role;
    (by[key] = by[key] || []).push(p);
  }
  return by;
}
function datumSketchSig(s: any): string {
  const c = s.sketchCurves;
  return [s.sketchPoints.count, c.sketchLines.count, c.sketchCircles.count, c.sketchArcs.count, c.sketchEllipses.count,
    c.sketchFittedSplines.count, c.sketchFixedSplines.count, s.geometricConstraints.count, s.sketchDimensions.count, s.profiles.count].join(',');
}
// The numbers that define surface or curve g: its lengths (points and radii, cm) and the others
// (directions, angles, degrees, knots, weights). A line has none (the ends of its edge), a plane
// its normal (and its face's centroid). Another kind than a frozen body is built of, or one Fusion
// does not give: thrown.
function datumDefinition(g: any): number[][] {
  const flat = (v: any): number[] => (typeof v === 'number' || typeof v === 'boolean' ? [Number(v)] : typeof v.x === 'number' ? [v.x, v.y, v.z] : Array.from(v as any[]).flatMap(flat));
  const kind = g.objectType.split('::').pop();
  if (kind === 'NurbsCurve3D' || kind === 'NurbsSurface') {
    const [ok, ...data] = g.getData(), poles = (v: any) => v.length > 0 && typeof v[0].x === 'number';
    if (ok !== true || !data.some(poles)) throw new Error('no definition');
    return [flat(data.filter(poles)), flat(data.filter((v: any) => !poles(v)))];
  }
  const kinds: any = {
    Line3D: [[], []], Circle3D: [['center', 'radius'], ['normal']],
    Arc3D: [['center', 'radius'], ['normal', 'referenceVector', 'startAngle', 'endAngle']],
    Plane: [[], ['normal']], Cylinder: [['origin', 'radius'], ['axis']], Cone: [['origin', 'radius'], ['axis', 'halfAngle']],
    Sphere: [['origin', 'radius'], []], Torus: [['origin', 'majorRadius', 'minorRadius'], ['axis']],
  };
  if (!kinds[kind]) throw new Error('a ' + kind);
  return kinds[kind].map((names: string[]) => names.flatMap((n) => flat(g[n])));
}
// The exact geometry of the bodies base feature f holds (its SOURCE bodies: what datum put in,
// whatever later features made of them), a row [what, measure, lengths, other numbers] per
// volume, face and edge: its measure alone does not tell a face from its mirror image. null:
// Fusion does not give it.
function datumShape(f: any): any[][] | null {
  const rows: any[][] = [], pt = (p: any): number[] => [p.x, p.y, p.z];
  try {
    const bodies: any = f.sourceBodies;
    for (let n = 0; n < bodies.length; n++) {
      const b = bodies[n];
      rows.push(['body ' + n, b.volume, [], []]);
      for (let k = 0; k < b.faces.count; k++) {
        const q = b.faces.item(k), g = q.geometry, [len, num] = datumDefinition(g);
        rows.push([n + ' ' + g.objectType, q.area, [...pt(q.centroid), ...len], [Number(q.isParamReversed), ...num]]);
      }
      for (let k = 0; k < b.edges.count; k++) {
        const e = b.edges.item(k), g = e.geometry, [len, num] = datumDefinition(g);
        rows.push([n + ' ' + g.objectType, e.length, [...pt(e.startVertex.geometry), ...pt(e.endVertex.geometry), ...len], num]);
      }
    }
  } catch (e) { return null; }
  return rows.length ? rows : null;
}
// The faces of design d's finished bodies, a row like datumShape's by kind, area and centroid only:
// both designs hold the same features, so a face can only be another one by where it lies.
function datumFaces(d: any): any[][] {
  const rows: any[][] = [], bodies = d.rootComponent.bRepBodies;
  for (let n = 0; n < bodies.count; n++) for (let k = 0, fs = bodies.item(n).faces; k < fs.count; k++) {
    const q = fs.item(k), c = q.centroid;
    rows.push([n + ' ' + q.geometry.objectType, q.area, [c.x, c.y, c.z], []]);
  }
  return rows;
}
// Whether p and q are the same rows in any order: measures to `size` of their size, lengths to
// `length` cm, other numbers to 1e-9.
function datumSameShape(p: any[][], q: any[][], size = 1e-7, length = 1e-6): boolean {
  const near = (a: number[], b: number[], t: number) => a.length === b.length && a.every((v, i) => Math.abs(v - b[i]) <= t);
  const same = (a: any[], b: any[]) => a[0] === b[0] && Math.abs(a[1] - b[1]) <= size * Math.max(1, Math.abs(b[1])) && near(a[2], b[2], length) && near(a[3], b[3], 1e-9);
  const left = p.slice();
  return p.length === q.length && q.every((r) => { const j = left.findIndex((x) => same(x, r)); if (j >= 0) left.splice(j, 1); return j >= 0; });
}
function datumEdit(T: any, S: any): any {
  const bad = (why: string) => { throw new Error('datum: not editable: ' + why); };
  const a = datumTimeline(T), b = datumTimeline(S), n = a.length;
  if (n !== b.length) bad('the timeline has ' + n + ' items, the new build ' + b.length);
  const letters = (s: any) => { const v = s.attributes.itemByName('datum', 'letters'); return v ? v.value : ''; };
  const SK = adsk.fusion.Sketch.classType(), MV = adsk.fusion.MoveFeature.classType(), BF = adsk.fusion.BaseFeature.classType();
  for (let i = 0; i < n; i++) {
    const x = a[i], y = b[i];
    if (!x || !y || x.objectType !== y.objectType) bad('timeline item ' + i + ' is of another kind');
    if (x.objectType === SK && letters(x) !== letters(y)) bad('the letters of sketch ' + y.name + ' changed');
    if (x.objectType === SK && datumSketchSig(x) !== datumSketchSig(y)) bad('sketch ' + y.name + ' has other curves');
    if (x.objectType === SK && x.name !== y.name) x.name = y.name;
    let nx = -1, ny = -1;
    try { nx = x.bodies.count; ny = y.bodies.count; } catch (e) { /* no bodies */ }
    if (nx !== ny) bad('timeline item ' + i + ' makes another number of bodies');
  }
  // Before anything is set: every frozen body (datum's exact B-rep, no values to set) is the new
  // build's.
  let compared = 0;
  for (let i = 0; i < n; i++) {
    const x = a[i], y = b[i];
    if (x.objectType !== BF) continue;
    const old = x.attributes.itemByName('datum', 'frozen'), now = y.attributes.itemByName('datum', 'frozen');
    if (!now) bad('the new build of ' + y.name + ' carries no stamp of its geometry');
    if (old) { if (old.value !== now.value) bad('frozen body ' + y.name + ' changed'); continue; }
    const p = datumShape(x), q = datumShape(y);
    if (!p || !q) bad('frozen body ' + y.name + ' was saved without a stamp of its geometry, which Fusion does not give');
    if (!datumSameShape(p!, q!)) bad('frozen body ' + y.name + ' changed (saved without a stamp: compared face by face)');
    x.attributes.add('datum', 'frozen', now.value);
    compared++;
  }
  const da = datumDims(T, n), db = datumDims(S, n);
  const ka = Object.keys(da).sort().join(';'), kb = Object.keys(db).sort().join(';');
  if (ka !== kb) bad('other dimensions');
  for (const k of Object.keys(db)) if (da[k].length !== db[k].length) bad('other dimensions');
  const changed: string[] = [];
  for (let i = 0; i < S.userParameters.count; i++) {
    const u = S.userParameters.item(i), t = T.userParameters.itemByName(u.name);
    if (!t) bad('parameter ' + u.name + ' is new');
    if (t.expression !== u.expression) { t.expression = u.expression; changed.push(u.name + ' = ' + u.expression); }
    if (t.comment !== u.comment) t.comment = u.comment;
    const un = u.attributes.itemByName('datum', 'name');
    if (un && !t.attributes.itemByName('datum', 'name')) t.attributes.add('datum', 'name', un.value);
  }
  for (const k of Object.keys(db)) for (let j = 0; j < db[k].length; j++) {
    const t = da[k][j], u = db[k][j];
    if (t.expression !== u.expression) { t.expression = u.expression; changed.push(t.name + ' = ' + u.expression); }
  }
  T.computeAll();
  const off = (p: any, q: any) => { const g = p.geometry, h = q.geometry; return [h.x - g.x, h.y - g.y, h.z - g.z]; };
  const far = (v: number[]) => Math.hypot(v[0], v[1], v[2]) > 1e-8;
  let moved = 0;
  for (let i = 0; i < n; i++) {
    const x = a[i], y = b[i];
    if (x.objectType === SK) {
      for (let k = 0; k < y.sketchPoints.count; k++) {
        const v = off(x.sketchPoints.item(k), y.sketchPoints.item(k));
        if (far(v)) { x.sketchPoints.item(k).move(adsk.core.Vector3D.create(v[0], v[1], v[2])); moved++; }
      }
      for (let k = 0; k < y.sketchCurves.sketchCircles.count; k++) {
        const c = x.sketchCurves.sketchCircles.item(k), r = y.sketchCurves.sketchCircles.item(k).radius;
        if (Math.abs(c.radius - r) > 1e-8) { c.radius = r; moved++; }
      }
    } else if (x.objectType === MV) {
      const ta = x.transform.asArray(), tb = y.transform.asArray();
      if (ta.some((v: number, k: number) => Math.abs(v - tb[k]) > 1e-10)) {
        let ok = false;
        try { ok = x.redefineAsFreeMove(y.transform); } catch (e) { ok = false; }
        if (!ok) { x.timelineObject.rollTo(true); ok = a[i].redefineAsFreeMove(y.transform); T.timeline.moveToEnd(); }
        if (!ok) bad('the move ' + x.name + ' cannot take its new transform');
        changed.push(x.name + ' moved');
      }
    }
  }
  T.computeAll();
  // The bodies named as the new build names them (a later build finds them by name).
  const ba = T.rootComponent.bRepBodies, bb = S.rootComponent.bRepBodies;
  if (ba.count !== bb.count) bad('another number of bodies');
  for (let k = 0; k < bb.count; k++) if (ba.item(k).name !== bb.item(k).name) ba.item(k).name = bb.item(k).name;
  // Everything followed: every sketch point where the new build has it, and every face of the
  // finished bodies (to 1e-4 mm). What a fillet, a chamfer or a shell TAKES is no value this edit
  // sets: moved to an equal corner it keeps volume, area and box.
  for (let i = 0; i < n; i++) {
    const x = a[i], y = b[i];
    if (x.objectType !== SK) continue;
    for (let k = 0; k < y.sketchPoints.count; k++)
      if (far(off(x.sketchPoints.item(k), y.sketchPoints.item(k)))) bad('sketch ' + y.name + ' does not follow its new values');
  }
  if (!datumSameShape(datumFaces(T), datumFaces(S), 1e-5, 1e-5)) bad('the finished part has a face elsewhere than the new build');
  return { dimensions: changed.slice(0, 40), changed: changed.length, points: moved, ...(compared ? { frozen_compared: compared } : {}) };
}
"#;

/// The in-place EDIT of part document `name` (component `c`; opened by id, [`DOC_ID_MARK`]):
/// its references brought up to date, its timeline given the values of the scratch build
/// stamped [`SCRATCH_MARK`] ([`EDIT_JS`] — `datum: not editable` when the structure differs),
/// recomputed, checked against datum's build, its joint origins renamed and stamped where the
/// edit carried them to datum's frames and re-pointed where not (the prelude's
/// `checkJointOrigins` / `jointOrigins`, the rows the part script has), stamped with `identity`; not saved. `None` when a joint origin's offset cannot be written.
pub fn part_edit_script(
    model: &ParamModel,
    c: ComponentId,
    name: &str,
    identity: &str,
) -> Option<String> {
    use super::writer::js;
    let row = model
        .components
        .get(c.0)
        .and_then(|k| k.expect.as_ref())
        .map(super::writer::expect_row);
    let rows = super::writer::joint_origin_rows(model, c.0)?;
    let check = match &row {
        Some(r) => format!(
            "  CHECKS.push({}({}, root, {r}));\n",
            super::writer::check_call(r),
            js(name)
        ),
        None => String::new(),
    };
    let jos = if rows.is_empty() {
        String::new()
    } else {
        format!(
            "  // the joint origins an edit carried to datum's frames renamed and stamped; only those\n\
             \x20 // missing or elsewhere re-pointed (each re-point rolls the timeline twice)\n\
             \x20 const JO_MOVED = checkJointOrigins(root, [{}], true);\n\
             \x20 if (JO_MOVED.length) jointOrigins(root, JO_MOVED, true);\n",
            rows.join(", ")
        )
    };
    let body = format!(
        "{EDIT_JS}\n{WORK_FN}function run() {{\n\
         \x20 const app = adsk.core.Application.get();\n\
         \x20 // (an open copy was closed by the runner in a call of its own)\n\
         \x20 const file = app.data.findFileById('{DOC_ID_MARK}');\n\
         \x20 if (!file) throw new Error('no document {DOC_ID_MARK}');\n\
         \x20 const opened = app.documents.open(file, true);\n\
         \x20 if (!opened) throw new Error('cannot open ' + file.name);\n\
         \x20 opened.activate();\n\
         \x20 datumWork(opened);\n\
         \x20 opened.updateAllReferences();\n\
         \x20 const doc = app.activeDocument;\n\
         \x20 datumWork(doc);\n\
         \x20 DESIGN = doc.products.itemByProductType('DesignProductType') as Design;\n\
         \x20 const root = DESIGN.rootComponent;\n\
         \x20 {{ const ups = DESIGN.userParameters; for (let i = 0; i < ups.count; i++) {{ const p = \
         ups.item(i); const n = datumName(p); if (n) NAMES[n] = p.name; }} }}\n\
         \x20 let S: any = null;\n\
         \x20 for (let i = 0; i < app.documents.count; i++) {{ const x = app.documents.item(i); const dd: any \
         = x.products.itemByProductType('DesignProductType'); const at = dd ? \
         dd.attributes.itemByName('datum', 'scratch') : null; if (at && at.value === '{SCRATCH_MARK}') S = \
         dd; }}\n\
         \x20 if (!S) throw new Error('datum: not editable: the new build is not open');\n\
         \x20 const EDIT = datumEdit(DESIGN, S);\n\
         \x20 DESIGN.computeAll();\n\
         \x20 const CHECKS: any[] = [];\n\
         {check}{jos}\
         \x20 DESIGN.timeline.moveToEnd();\n\
         \x20 checkHealth();\n\
         \x20 DESIGN.attributes.add('datum', 'export', {id});\n\
         \x20 {{ const a = S.attributes.itemByName('datum', 'marks'); if (a) DESIGN.attributes.add('datum', \
         'marks', a.value); }}\n\
         \x20 report({{ ok: true, part: {n}, edit: EDIT, checks: CHECKS, joint_origins: JO_REPORT }});\n\
         }}\n\nrun();\n",
        n = js(name),
        id = js(identity),
    );
    Some(format!(
        "// Generated by datum-param (Fusion 360 target, DOCUMENTS). Do not edit: re-export \
         instead.\n// EDIT of part `{name}` in its saved document: the values of the new build set \
         in place, so its faces stay what outside joints hold (docs/targets/FUSION.md §14.3).\n{}{body}",
        super::prelude::prelude_for(&body)
    ))
}

/// The UPDATE of the PARAMETERS document (opened by id, [`DOC_ID_MARK`]): every free parameter
/// set to its value (a parameter the document does not have yet is added, a favourite), the
/// document stamped with `identity`; not saved (the runner stamps and saves it). Parameters the
/// export no longer has stay (parts of an outside assembly may read them) and are reported.
/// `None` when the model has no free parameter.
pub fn parameters_update_script(model: &ParamModel, identity: &str) -> Option<String> {
    let rows = super::writer::free_param_rows(model);
    if rows.is_empty() {
        return None;
    }
    let comments = super::describe::param_comments(model);
    let data: Vec<String> = rows
        .iter()
        .map(|(d, f, t, u, e)| {
            use super::writer::js;
            let c = comments.get(d).map_or("", String::as_str);
            format!(
                "[{}, {}, {}, {}, {}, {}]",
                js(d),
                js(f),
                js(t),
                js(u),
                num(*e),
                js(c)
            )
        })
        .collect();
    Some(format!(
        "// Generated by datum-param (Fusion 360 target, DOCUMENTS). Do not edit: re-export \
         instead.\n\
         // UPDATE of the PARAMETERS document: every free parameter at the export's value, with \
         its comment (docs/targets/FUSION.md §14).\n\
         type Design = import('@adsk/fusion').adsk.fusion.Design;\n\
         {nf}{WORK_FN}\
         // [datum name, Fusion name, value, unit, expected internal value, comment]\n\
         const ROWS: any[][] = [{data}];\n\
         function run() {{\n\
         \x20 const app = adsk.core.Application.get();\n\
         \x20 // (an open copy was closed by the runner in a call of its own: closing and opening in one \
         call can hang the engine)\n\
         \x20 const file = app.data.findFileById('{DOC_ID_MARK}');\n\
         \x20 if (!file) throw new Error('no document {DOC_ID_MARK}');\n\
         \x20 const doc = app.documents.open(file, true);\n\
         \x20 if (!doc) throw new Error('cannot open ' + file.name);\n\
         \x20 doc.activate();\n\
         \x20 datumWork(doc);\n\
         \x20 const d = doc.products.itemByProductType('DesignProductType') as Design;\n\
         \x20 const out: any[] = [], seen: string[] = [];\n\
         \x20 for (const [datum, fusion, e, unit, expect, note] of ROWS) {{\n\
         \x20   let p: any = null;\n\
         \x20   for (let i = 0; i < d.userParameters.count; i++) {{ const u = d.userParameters.item(i); \
         if (datumName(u) === datum) p = u; }}\n\
         \x20   let changed = false;\n\
         \x20   if (p) {{ if (p.expression !== e) {{ p.expression = e; changed = true; }} if (p.comment !== \
         note) {{ p.comment = note; changed = true; }} }}\n\
         \x20   else {{\n\
         \x20     for (const cand of [fusion, fusion + '_', fusion + '__']) {{\n\
         \x20       if (d.userParameters.itemByName(cand)) continue;\n\
         \x20       try {{ p = d.userParameters.add(cand, adsk.core.ValueInput.createByString(e), unit, \
         note); }}\n\
         \x20       catch (err) {{ if (String(err).indexOf('param name is not valid') < 0) throw err; \
         continue; }}\n\
         \x20       if (p) break;\n\
         \x20     }}\n\
         \x20     if (!p) throw new Error('parameter ' + datum + ': no valid Fusion name');\n\
         \x20     changed = true;\n\
         \x20   }}\n\
         \x20   p.isFavorite = true;\n\
         \x20   if (!p.attributes.itemByName('datum', 'name')) p.attributes.add('datum', 'name', datum);\n\
         \x20   if (Math.abs(p.value - expect) > 1e-9 * Math.max(1, Math.abs(expect))) throw new \
         Error('parameter ' + datum + ' = ' + p.value + ', expected ' + expect);\n\
         \x20   seen.push(datum);\n\
         \x20   if (changed) out.push({{ datum, fusion: p.name, expression: p.expression }});\n\
         \x20 }}\n\
         \x20 const stale: string[] = [];\n\
         \x20 for (let i = 0; i < d.userParameters.count; i++) {{ const u = d.userParameters.item(i); \
         if (seen.indexOf(String(datumName(u))) < 0) stale.push(u.name); }}\n\
         \x20 d.attributes.add('datum', 'parameters', {id});\n\
         \x20 adsk.result = JSON.stringify({{ ok: true, changed: out, stale }});\n\
         }}\n\nrun();\n",
        data = data.join(", "),
        id = super::writer::js(identity),
        nf = super::prelude::DATUM_NAME_FN,
    ))
}

/// `(datum name, comment)` of every parameter a part document DECLARES as a user parameter
/// (every non-structural one the writer has a unit for), in declaration order: what an update
/// sets in place ([`part_update_script`]).
pub fn declared_comments(model: &ParamModel) -> Vec<(String, String)> {
    let comments = super::describe::param_comments(model);
    model
        .params
        .iter()
        .filter(|p| !p.structural && super::expr::param_unit(p.dim).is_some())
        .map(|p| {
            (
                p.name.clone(),
                comments.get(&p.name).cloned().unwrap_or_default(),
            )
        })
        .collect()
}

/// A number as short as it stays exact to 1e-12 relative.
fn num(v: f64) -> String {
    format!("{v}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_structure_text_hides_numbers_and_declared_values_only() {
        let a = "paramRef('hx', 'hx', '20 mm', 'mm', '', 2);rect(s0_0, 0, 0, 60, 30, '', '', '{w}', '30 mm');checkPart('base', root, [1, 17886.9, 5475.3e-2]);";
        let b = "paramRef('hx', 'hx', '25 mm', 'mm', '', 2.5);rect(s0_0, 0, 0, 70, 30, '', '', '{w}', '30 mm');checkPart('base', root, [1, 18000.1, 1.5E+3]);";
        assert_eq!(structure_text(a), structure_text(b));
        assert!(
            structure_text(a).contains("paramRef('hx', 'hx', #, 'mm', #, #)"),
            "{}",
            structure_text(a)
        );
        // A changed COMMENT (the description, FUSION.md §3.4) is no structure — an update —
        // but it is content: the fingerprint keeps it.
        let d = a.replace("'mm', ''", "'mm', 'Dicke der Bretter → base'");
        assert_eq!(structure_text(a), structure_text(&d));
        assert_ne!(mask_declared(a), mask_declared(&d));
        assert_ne!(fingerprint(&[a], &[], &[]), fingerprint(&[&d], &[], &[]));
        // The values parameters are declared with are masked for the content fingerprint too,
        // every other number stays.
        assert_eq!(
            mask_declared("paramRef('hx', 'hx', '20 mm', 'mm', '', -2);param('d', 'd', '{w} / 2', 'mm', '', 3);f(1)"),
            "paramRef('hx', 'hx', #, 'mm', '', #);param('d', 'd', '{w} / 2', 'mm', '', #);f(1)"
        );
        // A constant inside an expression string is structure.
        let c = a.replace("'30 mm'", "'31 mm'");
        assert_ne!(structure_text(a), structure_text(&c));
        // An identifier with digits stays.
        assert!(structure_text(a).contains("s0_0"));
        // A derived parameter's expression (param's third argument) is the value it is
        // declared with too — but a template: it changes only with the structure anyway.
        assert_eq!(
            structure_text("x.param('a', 'b', 'c')"),
            "x.param('a', 'b', 'c')"
        );
    }

    #[test]
    fn fingerprints_ignore_comments_and_the_volatile_identities() {
        let a = "// datum export x 0123\nDESIGN.attributes.add('datum', 'export', 'x (assembly) 1111');\nf(1);\n";
        let b = "// datum export x 4567\n// DATUM-DOC {}\nDESIGN.attributes.add('datum', 'export', 'x (assembly) 2222');\nf(1);\n";
        assert_eq!(
            fingerprint(&[a], &["x (assembly) 1111"], &[]),
            fingerprint(&[b], &["x (assembly) 2222"], &[])
        );
        assert_ne!(fingerprint(&[a], &[], &[]), fingerprint(&[b], &[], &[]));
        assert_ne!(
            fingerprint(&[a], &["x (assembly) 1111"], &[]),
            fingerprint(&[&a.replace("f(1)", "f(2)")], &["x (assembly) 1111"], &[])
        );
        // The values of the parameters the document reads count.
        assert_ne!(
            fingerprint(&[a], &[], &["w=60 mm".into()]),
            fingerprint(&[a], &[], &["w=70 mm".into()])
        );
        assert_eq!(
            structure(&[a], &["x (assembly) 1111"]),
            structure(&[b], &["x (assembly) 2222"])
        );
        // A number no parameter update changes (not on the allow-list) is structure.
        assert_ne!(
            structure(&[a], &["x (assembly) 1111"]),
            structure(&[&a.replace("f(1)", "f(2)")], &["x (assembly) 1111"])
        );
    }

    #[test]
    fn the_structure_is_the_build_without_helpers_marks_and_site_names() {
        let build = "function run() {\n  TLM(0, '0123456789abcdef');\n  f(1, 'box_1');\n  jointOrigins(root, [['datum:auflage_3', 1, 'auflage_3', 'brett 3#base', 'datum:7']]);\n}\nrun();\n";
        let a = format!("function P(x) {{ return x; }}\n{build}");
        // Other helpers (a datum upgrade: `P` changed, `pin` added — names the prelude
        // declares), other marks, another site name: the same structure.
        let b = format!(
            "function P(x) {{ return x * 2; }}\nfunction pin() {{}}\n{}",
            build
                .replace("TLM(0, '0123456789abcdef');", "TLM(0,`fedcba9876543210`);")
                .replace("datum:auflage_3", "datum:7")
        );
        let names: Vec<String> = ["datum:auflage_3", "auflage_3", "brett 3#base", "datum:7"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        assert_eq!(
            structure_masking(&[&a], &[], &names),
            structure_masking(&[&b], &[], &names)
        );
        // Without the names masked the rename shows; another build statement always does.
        assert_ne!(structure(&[&a], &[]), structure(&[&b], &[]));
        let c = a.replace("'box_1'", "'box_2'");
        assert_ne!(
            structure_masking(&[&a], &[], &names),
            structure_masking(&[&c], &[], &names)
        );
        // A mark statement is left out with its line; the helper `TLM` and a call of another
        // name are not.
        assert_eq!(
            structure_text("a();TLM(3, 'x');b();xTLM(1);"),
            "a();\nb();\nxTLM(1);"
        );
        assert_eq!(
            structure_text("function run() {\n  a();\n  TLM(3, 'x');\n  b();\n}"),
            "function run() {\n  a();\n  b();\n}"
        );
        // A top-level function that is no helper of datum's (a frozen body's data, here its
        // key) is structure.
        let d = format!("function D_d01(): number[] {{ return datumLib('', 'd01'); }}\n{build}");
        let e = d.replace("'d01'", "'d02'");
        assert_ne!(
            structure_masking(&[&d], &[], &names),
            structure_masking(&[&e], &[], &names)
        );
    }

    /// One statement of a part's build, `what` in it replaced by `with`: equal structure?
    fn same(stmt: &str, what: &str, with: &str) -> bool {
        let a = format!("function run() {{\n  {stmt}\n}}\nrun();\n");
        let b = a.replace(what, with);
        assert_ne!(a, b, "{what} not in {stmt}");
        structure(&[&a], &[]) == structure(&[&b], &[])
    }

    // Value: protects=a constant of the build moved in datum (a box placed by `prismAt`, a
    // fixed polygon, a merged move, a frozen body's pose, a helix, a spline, another edge or
    // face picked — another key expression, direction or normal —, a joint origin's anchor kind)
    // is a REBUILD, while a value a parameter update changes or only checks (a sketch's default
    // coordinates beside their expressions, a key point beside its expressions, a frame,
    // datum's measured build, a joint origin's anchor and frame, the declared values) is an
    // update; fails_when=a number is masked outside the allow-list (an update leaves the old
    // geometry, stamped up to date) or a key point / anchor a parameter moves is structure
    // again (every keyed fillet, shell and joint origin rebuilt by a parameter change);
    // why_new=the structure masked every number, then none of a key; seam=sync::structure;
    // no_claim=Fusion
    #[test]
    fn a_constant_of_the_build_is_structure_and_a_parameter_value_is_not() {
        for (stmt, what, with) in [
            ("b0_1 = prismAt(root, 'p', [5, 5, 10, 5, 10, 10, 5, 10], null, -1, 10);", "[5, 5, 10, 5", "[15, 5, 20, 5"),
            ("b0_1 = prismAt(root, 'p', null, [5, 5, 3], -1, 10);", "-1, 10", "-2, 10"),
            ("polyAt(s0_1, [0, 0, 10, 0, 5, 8]);", "5, 8", "5, 9"),
            ("const f0_2 = moveM(root, b0_1, [1, 0, 0, 5, 0, 1, 0, 5, 0, 0, 1, -1]);", "0, 5, 0, 1", "0, 15, 0, 1"),
            ("b0_1 = [datumFrozen_thread(root, [1, 0, 0, 5, 0, 1, 0, 5, 0, 0, 1, 0])];", "0, 5, 0, 0", "0, 6, 0, 0"),
            ("const k0_1 = helix(s0_1, 5, 1.25, 8, 5, 0);", "1.25", "1.5"),
            ("const k0_1 = spline(s0_1, [[0, 0, 0], [10, 5, 0]]);", "[10, 5, 0]", "[10, 6, 0]"),
            // a key without its expressions (an older script): structure as a whole
            ("const f0_3 = fillet(root, [edgeByKey(b0_0, [0, 0, 4], [0, 0, 1])], '{r}', false);", "[0, 0, 4]", "[60, 0, 4]"),
            ("const f0_3 = shell(root, [faceByKey(root, b0_0, [5, 5, 8], [0, 0, 1])], '2 mm');", "[5, 5, 8]", "[5, 5, 0]"),
            // another edge or face: its expressions, its direction or normal
            ("const f0_3 = fillet(root, [edgeByKey(b0_0, [0, 15, 8], [0, 1, 0], ['', '{d} / 2', '{h}'])], '{r}', false);", "['', '{d} / 2', '{h}']", "['{w}', '{d} / 2', '{h}']"),
            ("const f0_3 = fillet(root, [edgeByKey(b0_0, [0, 15, 8], [0, 1, 0], ['', '{d} / 2', '{h}'])], '{r}', false);", "[0, 1, 0]", "[1, 0, 0]"),
            ("const f0_3 = shell(root, [faceByKey(root, b0_0, [20, 15, 20], [0, 0, 1], ['{w} / 2', '{d} / 2', '{h}'])], '2 mm');", "'{h}']", "'']"),
            ("const f0_3 = shell(root, [faceByKey(root, b0_0, [20, 15, 20], [0, 0, 1], ['{w} / 2', '{d} / 2', '{h}'])], '2 mm');", "[0, 0, 1]", "[0, 0, -1]"),
            // a joint origin's anchor kind (a rim → the component origin) and frame offsets
            ("jointOrigins(root, [['datum:a', 1, 5, 2, -5, 0, 1, 0, 1.5, 5, 2, -5, 0, 1, 0, 1, 0, 0, '0 mm', '0 mm', '0 mm', 'a', '', '']]);", "['datum:a', 1,", "['datum:a', 0,"),
            ("jointOrigins(root, [['datum:a', 1, 5, 2, -5, 0, 1, 0, 1.5, 5, 2, -5, 0, 1, 0, 1, 0, 0, '0 mm', '0 mm', '0 mm', 'a', '', '']]);", "'0 mm', '0 mm', '0 mm'", "'1 mm', '0 mm', '0 mm'"),
            ("const f0_1 = extrude(root, s0_0, profileOf(s0_0, 1), '{t}', true, 0, null);", "true, 0,", "true, 2,"),
            ("const f0_3 = hole(root, s0_3, 15, 20, '{w} / 4', '', 0, '{d}', '', '', '', '180 deg', b0_0);", ", 0, '{d}'", ", 1, '{d}'"),
        ] {
            assert!(!same(stmt, what, with), "a constant `{what}` → `{with}` is structure: {stmt}");
        }
        for (stmt, what, with) in [
            ("rect(s0_0, 0, 0, 60, 40, '', '', '{w}', '{d}');", "60, 40", "70, 45"),
            ("circle(s0_2, 30, -20, 10, '{w} / 2', '-({d} / 2)', '{hole_d}');", "30, -20, 10", "35, -25, 12"),
            ("const s0_3 = frame(root, pl0_0, 'p', [0, 0, 8], [1, 0, 0], [0, 1, 0]);", "[0, 0, 8]", "[0, 0, 9]"),
            ("const pl0_1 = anglePlane(root, 0, 0, '{a}', [0, -0.5, 0.866], 'plane pl0_1');", "-0.5, 0.866", "-0.6, 0.8"),
            ("const f0_3 = hole(root, s0_3, 15, 20, '{w} / 4', '{d} / 2', 0, '{d}', '', '', '', '180 deg', b0_0);", "15, 20", "17, 21"),
            ("chain(s0_1, [0, 0, '', ''], [['L', 60, 0, '{w}', ''], ['A', 65, 5, '{w} + 5 mm', '5 mm', 60, 10, '{w}', '10 mm', '']], true);", "60, 0,", "70, 0,"),
            ("CHECKS.push(checkPart('p', root, [1, 17886.9, 5475.3, 0, 0, -40, 60, 8, 0, 0.01, 0.02]));", "17886.9, 5475.3", "18000, 5500"),
            ("jointOrigins(root, [['datum:a', 0, 0, 0, 0, 0, 0, 0, 0, 5, 2, -5, 0, 1, 0, 1, 0, 0, '{w} / 2', '0 mm', '0 mm', 'a', '', '']]);", "5, 2, -5, 0, 1", "6, 2, -5, 0, 1"),
            // a key point a parameter moves, beside the expressions it follows (FUSION.md §5:
            // Fusion's topology naming carries the picked edge / face)
            ("const f0_3 = fillet(root, [edgeByKey(b0_0, [0, 0, 4], [0, 0, 1], ['', '', '{h} / 2']), edgeByKey(b0_0, [60, 0, 4], [0, 0, 1], ['{w}', '', '{h} / 2'])], '{r}', false);", "[60, 0, 4]", "[70, 0, 5]"),
            ("const f0_3 = shell(root, [faceByKey(root, b0_0, [20, 15, 20], [0, 0, 1], ['{w} / 2', '{d} / 2', '{h}'])], '{wall}');", "[20, 15, 20]", "[25, 15, 20]"),
            // a joint origin on a rim a parameter moves: its anchor (point, normal, radius) and
            // its frame (checked by every update)
            ("jointOrigins(root, [['datum:a', 1, 5, 2, -5, 0, 1, 0, 1.5, 5, 2, -5, 0, 1, 0, 1, 0, 0, '0 mm', '0 mm', '0 mm', 'a', '', '']]);", "1, 5, 2, -5, 0, 1, 0, 1.5, 5, 2, -5", "1, 6, 2, -5, 0, 1, 0, 2, 6, 2, -5"),
            ("checkJointOrigins(root, [['datum:a', 2, 5, 2, -5, 0, 1, 0, 0, 5, 2, -5, 0, 1, 0, 1, 0, 0, '0', '0', '0', 'a', '', '']]);", "2, 5, 2, -5, 0, 1, 0, 0, 5, 2, -5", "2, 9, 2, -5, 0, 1, 0, 0, 9, 2, -5"),
            ("paramRef('w', 'w', '60 mm', 'mm', 'Breite', 6);", "'60 mm', 'mm', 'Breite', 6", "'70 mm', 'mm', 'Breite (neu)', 7"),
        ] {
            assert!(same(stmt, what, with), "a value `{what}` → `{with}` is no structure: {stmt}");
        }
        // The expression beside a default value is structure (a constant in it too).
        assert!(!same(
            "rect(s0_0, 0, 0, 60, 40, '', '', '{w}', '40 mm');",
            "'40 mm'",
            "'45 mm'"
        ));
    }

    // Value: protects=every script the writer emits (the golden scripts, readable and
    // minified) PARSES for the structure — one that did not would be structure byte for byte
    // (helpers, every number: each parameter change a rebuild); fails_when=a script shape the
    // parser refuses, or the helpers are no longer recognised; why_new=the structure reads a
    // syntax tree; seam=sync::structure_text over tests/golden/fusion; no_claim=Fusion
    #[test]
    fn every_golden_script_parses_and_leaves_its_helpers_out() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/golden/fusion");
        let mut files: Vec<_> = std::fs::read_dir(&dir)
            .expect("goldens")
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.extension().is_some_and(|x| x == "ts"))
            .collect();
        files.sort();
        let mut seen = 0;
        for p in files {
            let t = std::fs::read_to_string(&p).expect("golden");
            if !t.contains("function checkHealth(") {
                continue;
            }
            for s in [t.clone(), crate::targets::fusion::minify::minify(&t)] {
                let st = structure_text(&content(&s, &[]));
                assert!(
                    !st.contains("function checkHealth(") && st.contains("checkHealth()"),
                    "{}: the helpers are structure (did it parse?)",
                    p.display()
                );
                assert!(st.contains("run();"), "{}: {st}", p.display());
            }
            seen += 1;
        }
        assert!(seen >= 10, "{seen} golden build scripts");
    }

    // Value: protects=the assembly's rows cut between several insert / check scripts are ONE
    // run: a cut that moves (the numbers' lengths changed with a parameter) keeps the
    // structure, a row that changes does not; fails_when=the structure hashes per script
    // again (every parameter change of a long assembly a rebuild); why_new=the tables above
    // `run()` were left out; seam=sync::structure; no_claim=Fusion
    #[test]
    fn a_table_cut_between_scripts_is_one_run_of_rows() {
        let script = |from: usize, rows: &[&str]| {
            format!(
                "type Design = import('@adsk/fusion').adsk.fusion.Design;\nconst DOCS: string[] = ['a', 'b'];\nconst ROWS: number[][] = [{}];\nfunction run() {{\n  for (let i = 0; i < ROWS.length; i++) o.attributes.add('datum', 'row', String({from} + i));\n}}\nrun();\n",
                rows.join(", ")
            )
        };
        let rows = [
            "[0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1]",
            "[1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 5, 2, -5, 0]",
            "[1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 15, 2, -5, 0]",
        ];
        let st = |cut: usize| {
            let (a, b) = (script(0, &rows[..cut]), script(cut, &rows[cut..]));
            structure(&[&a, &b], &[])
        };
        assert_eq!(st(1), st(2), "where the rows are cut is no structure");
        // A pose (checked by every update) is no structure; the document a row inserts and
        // its grounding are.
        let moved = |what: &str, with: &str| {
            let (a, b) = (
                script(0, &rows[..2]),
                script(2, &rows[2..]).replace(what, with),
            );
            structure(&[&a, &b], &[])
        };
        assert_eq!(st(2), moved("15, 2, -5", "25, 3, -6"));
        assert_ne!(
            st(2),
            moved(
                "[1, 1, 0, 0, 0, 1, 0, 0, 0, 1, 15",
                "[0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 15"
            )
        );
        assert_ne!(st(2), moved("-5, 0]", "-5, 1]"));
        assert_ne!(st(2), moved("['a', 'b']", "['a', 'c']"));
    }

    #[test]
    fn an_edit_script_sets_the_new_builds_values_and_repoints_the_joint_origins() {
        let m = crate::targets::fusion::documents::tests::levers();
        let s = part_edit_script(&m, ComponentId(0), "plate", "x (component #0 plate) 1").unwrap();
        for want in [
            "function datumEdit(",
            DOC_ID_MARK,
            SCRATCH_MARK,
            "datumEdit(DESIGN, S)",
            "checkJointOrigins(root, [['datum:achse'",
            "jointOrigins(root, JO_MOVED, true)",
            "'achse', 'lever#base', 'datum:0'",
            "'datum', 'marks'",
        ] {
            assert!(s.contains(want), "{want}: {s}");
        }
        // The update script renames in place and carries this export's group hashes.
        let u = part_update_script(
            &m,
            ComponentId(0),
            "plate",
            "x",
            &["aa".into(), "bb".into()],
            &[],
        );
        assert!(u.contains("checkJointOrigins(root, [['datum:achse'"), "{u}");
        assert!(u.contains("const H = ['aa', 'bb']"), "{u}");
        // ... and sets every declared parameter's comment (a changed description is an
        // update), finding each by its datum name
        let mut m = m;
        let w = "w".to_string();
        let q = datum_core::units::Quantity::mm(4.0);
        let leaf = m.arena.param(&w, q).unwrap();
        m.params.push(crate::model::Parameter {
            name: w.clone(),
            dim: q.dim,
            default: q,
            role: ParamRole::Free { leaf },
            structural: false,
            range: Default::default(),
            comment: String::new(),
            description: Some("Breite – neu".into()),
            group: None,
            declared_at: None,
        });
        let u = part_update_script(&m, ComponentId(0), "plate", "x", &[], &[]);
        assert!(u.contains(&format!("['{w}', 'Breite – neu")), "{u}");
        assert!(u.contains("setComments(DESIGN, COMMENTS)"), "{u}");
        assert!(
            u.contains("function setComments(") && u.contains("function datumName("),
            "{u}"
        );
        // the edit in place copies the comments of the new build
        let s = part_edit_script(&m, ComponentId(0), "plate", "x (component #0 plate) 1").unwrap();
        assert!(
            s.contains("if (t.comment !== u.comment) t.comment = u.comment;"),
            "{s}"
        );
        // Every script that changes a saved document marks it as datum's work (`datum` / `work`,
        // WORK_FN) once its references are up to date (that may reload it) and before it
        // changes anything: a run that stops leaves datum's own copy, closed unsaved by the next
        // run (LEFTOVER_FN) instead of refused.
        let p = parameters_update_script(&m, "x (assembly) 1").expect("a free parameter");
        for (what, t, before, after) in [
            (
                "update",
                &u,
                "opened.updateAllReferences();",
                "DESIGN.computeAll();",
            ),
            (
                "edit",
                &s,
                "opened.updateAllReferences();",
                "datumEdit(DESIGN, S)",
            ),
            ("parameters", &p, "doc.activate();", "p.expression = e;"),
        ] {
            assert!(t.contains(WORK_FN), "{what}: {t}");
            let run = &t[t.find("function run()").expect("run")..];
            if what != "parameters" {
                // also before the references are updated: that may stop halfway
                let first = run.find("datumWork(opened);").expect(what);
                assert!(first < run.find(before).expect(before), "{what}: {run}");
            }
            let mark = run.find("datumWork(doc);").expect(what);
            assert!(run.find(before).expect(before) < mark, "{what}: {run}");
            assert!(run.find(after).expect(after) > mark, "{what}: {run}");
        }
    }

    // Value: protects=datum's own unfinished copy is recognised only by its work or rebuild
    // stamp at its file's LATEST version: a stamp saved into a version names an older one (the
    // version datum opened), so a user's later unsaved edit of that document is never taken for
    // datum's and discarded; a document never saved never is; fails_when=the stamp is matched
    // without the version, or an unmodified copy counts; why_new=fix-check review;
    // seam=sync::WORK_FN / LEFTOVER_FN; no_claim=Fusion's latestVersionNumber
    #[test]
    fn datums_own_unfinished_copy_is_known_by_its_stamp_at_the_latest_version() {
        assert!(WORK_FN.starts_with("function datumWork(doc: any)"));
        assert!(WORK_FN.contains(
            "d.attributes.add('datum', 'work', String(doc.dataFile.latestVersionNumber));"
        ));
        assert!(
            WORK_FN.contains("if (d && doc.dataFile)"),
            "never saved: no stamp"
        );
        assert!(LEFTOVER_FN.contains("if (!x || !x.isModified || !x.dataFile) return false;"));
        assert!(LEFTOVER_FN.contains("const v = String(x.dataFile.latestVersionNumber);"));
        assert!(LEFTOVER_FN.contains("for (const n of ['work', 'rebuild'])"));
        assert!(LEFTOVER_FN.contains("if (a && a.value === v) return true;"));
        assert!(LEFTOVER_FN.trim_end().ends_with("return false; }"));
        // the rebuild in place still finds the stamp the wipe left (any value) and consumes it
        assert!(
            IN_PLACE.contains("itemByName('datum', 'rebuild')")
                && IN_PLACE.contains("ra.deleteMe()")
        );
    }

    #[test]
    fn a_manifest_line_is_one_json_object() {
        let m = DocManifest {
            kind: "part".into(),
            key: "name:lib/m.datum:kopf_t:teil".into(),
            name: "3-BS-A-2001_Kopf".into(),
            legacy: Some("kopf".into()),
            identity: "m.kopf.fusion (component #0 3-BS-A-2001_Kopf) 00".into(),
            fp: "0123456789abcdef".into(),
            structure: "fedcba9876543210".into(),
            counts: None,
            folder: Some("Komponenten/Verschalung".into()),
            folder_error: None,
        };
        let l = manifest_line(&m);
        assert!(l.contains("\"folder\":\"Komponenten/Verschalung\""), "{l}");
        assert!(l.starts_with(MANIFEST_MARK) && l.ends_with("}\n"), "{l}");
        assert!(l.contains("\"legacy\":\"kopf\""), "{l}");
        assert_eq!(json("a\"b\\c"), "\"a\\\"b\\\\c\"");
    }

    // Value: protects=a folder path or name with a JavaScript line terminator (U+2028 /
    // U+2029, possible in a datum.toml `[tree]` rule) stays inside the `// DATUM-DOC` comment
    // line — raw, it ends the comment and the rest of the header is code (the script breaks);
    // fails_when=json() writes them raw again; why_new=json() escaped only ASCII controls;
    // seam=sync::json / manifest_line; no_claim=serde_json reads ` ` (standard JSON)
    #[test]
    fn a_line_separator_in_a_manifest_stays_in_its_comment_line() {
        assert_eq!(json("a\u{2028}b\u{2029}c"), "\"a\\u2028b\\u2029c\"");
        let m = DocManifest {
            kind: "part".into(),
            key: "name:m.datum:t:teil".into(),
            name: "Teil\u{2029}A".into(),
            legacy: None,
            identity: "x".into(),
            fp: "0".into(),
            structure: "1".into(),
            counts: None,
            folder: Some("Komponenten\u{2028}Verschalung".into()),
            folder_error: None,
        };
        let l = manifest_line(&m);
        assert!(
            l.contains("\"folder\":\"Komponenten\\u2028Verschalung\""),
            "{l}"
        );
        // One comment line: no line terminator of JavaScript before its end.
        let body = l.strip_suffix('\n').unwrap_or(&l);
        assert!(
            !body.contains(['\n', '\r', '\u{2028}', '\u{2029}']),
            "{l:?}"
        );
    }
}
