//! PART NAMES (LANGUAGE.md §7.5): `part.name = "3-BS-A-2001_Kopf";`, the project's naming
//! CONVENTION (`datum.toml`) and the project's name REGISTRY (`datum-names.toml`).
//!
//! - **Plain names** ([`check_plain`]): every name is 1–96 characters of `[A-Za-z0-9_-]`,
//!   not starting with `-`, never a Windows device name — so it IS its file stem, a Fusion
//!   document name and a STEP product name unchanged (`E0201`, raised by the evaluator).
//! - **Distinct parts** ([`check_design`]): a name names ONE distinct part — the
//!   distinct-print rule of `datum export` ([`crate::part_plan::PrintKeys`]: same geometry
//!   digest, same resolved manufacturing); an assembly is one distinct assembly when its
//!   leaf members — environment geometry aside — are the same distinct parts, as often. Copies share their part's name.
//!   Two distinct parts with one name (also two names differing only in case) are `E0203`;
//!   one distinct part with two names is `E0202`. A name does NOT make parts distinct: it
//!   is a label of the part, the way its number labels a drawing.
//! - **The project file** ([`find_project`], [`parse_project`]): `datum.toml`, the nearest
//!   one found walking up from the entry's directory to the repository root (a directory
//!   holding `.git`) or the file system root. Its `[naming]` pattern is a sequence of
//!   FIELDS (`{rang}`) and literal separators; each `[field.<id>]` is a list of `choices`
//!   (codes with a meaning, optionally the `kind` of thing — `assembly` / `part` — and the
//!   `processes` that make it), a fixed number of `digits`, or the free `text` (last).
//!   Every name must match it (`E0206`, naming the field, what it allows and what was
//!   written, the caret on that field). The cross-checks are warnings: a choice's `kind`
//!   against an `assembly(...)` or a single part (`W0202`), its `processes` against the
//!   part's resolved process (`W0201`; `reference` = environment geometry).
//! - **The registry** ([`parse_registry`], [`write_registry`]): every name ever given, with
//!   the IDENTITY of its part — the naming SITE `<file relative to the project>:<fn>:<binding>`
//!   of its first `.name` assignment in source order (it survives every geometry edit; a
//!   moved assignment is re-bound explicitly with `datum names rebind`). A name is checked
//!   by its KEY (the convention's `key` fields, else the whole name): a key held by another
//!   active name, or retired, or a name registered for another site is `E0208`; a name not
//!   registered yet is `W0200` (`datum names register` records it; the writing commands
//!   refuse it, `E0209`). Nothing is ever deleted: `rename` and `retire` keep the old entry
//!   (`status = "retired"`), so a number is never given to another part.
//!
//! Everything here is deterministic: tables are read in source order, the registry is
//! written sorted by name, and every collection is a `Vec` / `BTreeMap`.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use crate::ast::{Item, Program};
use crate::diag::{Diagnostic, Label, SourceFile};
use crate::ir::{Design, ShapeId};
use crate::span::Span;

/// The project file's name.
pub const PROJECT_FILE: &str = "datum.toml";
/// The registry's default file name (next to the project file).
pub const DEFAULT_REGISTRY: &str = "datum-names.toml";
/// The longest name (bytes) — the export's longest file stem.
pub const MAX_NAME: usize = crate::part_plan::MAX_STEM;
/// The characters of a convention's free `text` field.
const TEXT_CHARS: &str = "letters A-Z / a-z, digits and `_`";

/// Whether `name` is a plain part name (see the module docs); the reason when not.
pub fn check_plain(name: &str) -> Result<(), String> {
    if name.is_empty() {
        return Err("a part name must not be empty".into());
    }
    if let Some(c) = name
        .chars()
        .find(|c| !(c.is_ascii_alphanumeric() || *c == '_' || *c == '-'))
    {
        let hint = match c {
            'ä' | 'ö' | 'ü' | 'Ä' | 'Ö' | 'Ü' | 'ß' => " (write umlauts as ae, oe, ue, ss)",
            ' ' => " (join words with `_`)",
            _ => "",
        };
        return Err(format!(
            "a part name may hold only letters A-Z / a-z, digits, `_` and `-` (it is a file \
             name, a STEP product and a Fusion document name), found `{c}`{hint}"
        ));
    }
    if name.starts_with('-') {
        return Err("a part name must not start with `-`".into());
    }
    if name.len() > MAX_NAME {
        return Err(format!(
            "a part name may be at most {MAX_NAME} characters long, this one has {}",
            name.len()
        ));
    }
    if crate::part_plan::sanitize(name) != name {
        return Err(format!(
            "`{name}` is a reserved device name on Windows — it cannot be a file name"
        ));
    }
    Ok(())
}

// ---------------------------------------------------------------------------------------
// A small spanned view of a TOML document (toml_edit keeps the byte spans)
// ---------------------------------------------------------------------------------------

/// A TOML value with the byte span of its text (absolute: the combined source's offset is
/// already added).
#[derive(Clone, Debug)]
enum Tv {
    Str(String),
    Int(i64),
    Bool(bool),
    Arr(Vec<(Tv, Span)>),
    /// `(key, key span, value, value span)`, in source order.
    Table(Vec<(String, Span, Tv, Span)>),
    Other(&'static str),
}

impl Tv {
    fn kind(&self) -> &'static str {
        match self {
            Tv::Str(_) => "a string",
            Tv::Int(_) => "an integer",
            Tv::Bool(_) => "a boolean",
            Tv::Arr(_) => "an array",
            Tv::Table(_) => "a table",
            Tv::Other(k) => k,
        }
    }
}

fn shift(r: Option<std::ops::Range<usize>>, base: usize, fallback: Span) -> Span {
    r.map(|r| Span::new(base + r.start, base + r.end))
        .unwrap_or(fallback)
}

fn tv_value(v: &toml_edit::Value, base: usize, fallback: Span) -> (Tv, Span) {
    let span = shift(v.span(), base, fallback);
    let tv = match v {
        toml_edit::Value::String(s) => Tv::Str(s.value().clone()),
        toml_edit::Value::Integer(i) => Tv::Int(*i.value()),
        toml_edit::Value::Boolean(b) => Tv::Bool(*b.value()),
        toml_edit::Value::Float(_) => Tv::Other("a float"),
        toml_edit::Value::Datetime(_) => Tv::Other("a date"),
        toml_edit::Value::Array(a) => Tv::Arr(a.iter().map(|x| tv_value(x, base, span)).collect()),
        toml_edit::Value::InlineTable(t) => Tv::Table(
            t.iter()
                .map(|(k, x)| {
                    let ks = shift(t.key(k).and_then(|k| k.span()), base, span);
                    let (tv, vs) = tv_value(x, base, ks);
                    (k.to_string(), ks, tv, vs)
                })
                .collect(),
        ),
    };
    (tv, span)
}

fn tv_table(t: &toml_edit::Table, base: usize, fallback: Span) -> Tv {
    Tv::Table(
        t.iter()
            .map(|(k, item)| {
                let ks = shift(t.key(k).and_then(|k| k.span()), base, fallback);
                let (tv, vs) = tv_item(item, base, ks);
                (k.to_string(), ks, tv, vs)
            })
            .collect(),
    )
}

fn tv_item(item: &toml_edit::Item, base: usize, fallback: Span) -> (Tv, Span) {
    match item {
        toml_edit::Item::Value(v) => tv_value(v, base, fallback),
        toml_edit::Item::Table(t) => {
            let span = shift(t.span(), base, fallback);
            (tv_table(t, base, span), span)
        }
        toml_edit::Item::ArrayOfTables(a) => {
            let span = shift(a.span(), base, fallback);
            let xs = a
                .iter()
                .map(|t| {
                    let s = shift(t.span(), base, span);
                    (tv_table(t, base, s), s)
                })
                .collect();
            (Tv::Arr(xs), span)
        }
        toml_edit::Item::None => (Tv::Other("nothing"), fallback),
    }
}

/// Parse `text` (placed at `base` in the combined source) into its root table, or the
/// syntax error (`code`) at its span.
fn parse_toml(
    text: &str,
    base: usize,
    what: &str,
    code: &str,
) -> Result<Vec<(String, Span, Tv, Span)>, Diagnostic> {
    let whole = Span::new(base, base + text.len());
    match toml_edit::Document::parse(text) {
        Ok(doc) => match tv_item(doc.as_item(), base, whole).0 {
            Tv::Table(t) => Ok(t),
            _ => Ok(Vec::new()),
        },
        Err(e) => {
            let span = shift(e.span(), base, Span::new(base, base));
            let msg = e.message().trim().replace('\n', " ");
            Err(Diagnostic::error(format!("{what} is not valid TOML: {msg}"), span).with_code(code))
        }
    }
}

/// Reads one table's keys against a schema, collecting `E0205` / `E0207` diagnostics.
struct Reader<'a> {
    code: &'static str,
    what: &'a str,
    diags: Vec<Diagnostic>,
}

impl Reader<'_> {
    fn err(&mut self, msg: impl Into<String>, span: Span) {
        self.diags.push(
            Diagnostic::error(format!("{}: {}", self.what, msg.into()), span).with_code(self.code),
        );
    }

    /// Refuse every key of `table` outside `known` (`context` names the table).
    fn only(&mut self, table: &[(String, Span, Tv, Span)], known: &[&str], context: &str) {
        for (k, ks, ..) in table {
            if !known.contains(&k.as_str()) {
                self.err(
                    format!(
                        "unknown key `{k}` in {context} (known: {})",
                        known.join(", ")
                    ),
                    *ks,
                );
            }
        }
    }

    fn str_of(&mut self, v: &Tv, span: Span, what: &str) -> Option<String> {
        match v {
            Tv::Str(s) => Some(s.clone()),
            other => {
                self.err(
                    format!("{what} must be a string, found {}", other.kind()),
                    span,
                );
                None
            }
        }
    }
}

fn get<'t>(
    table: &'t [(String, Span, Tv, Span)],
    key: &str,
) -> Option<&'t (String, Span, Tv, Span)> {
    table.iter().find(|(k, ..)| k == key)
}

// ---------------------------------------------------------------------------------------
// The project file
// ---------------------------------------------------------------------------------------

/// What kind of thing a convention code names (`kind = "assembly"` / `"part"`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// An `assembly(...)` (a system, a sub-assembly).
    Assembly,
    /// A single part (anything that is not an `assembly(...)`).
    Part,
}

impl Kind {
    fn word(self) -> &'static str {
        match self {
            Kind::Assembly => "an assembly",
            Kind::Part => "a single part",
        }
    }
}

/// One code of a `choices` field.
#[derive(Clone, Debug, PartialEq)]
pub struct Choice {
    pub code: String,
    /// What the code means (`Additiv`), shown in messages and reports.
    pub meaning: Option<String>,
    /// The kind of thing it names (`W0202` when the named thing is the other kind).
    pub kind: Option<Kind>,
    /// The processes that make a part of this code (`W0201` otherwise); `reference` is
    /// environment geometry (`reference(…)`, imports), `none` a part without a process.
    pub processes: Option<Vec<String>>,
}

/// What one field of the convention accepts.
#[derive(Clone, Debug, PartialEq)]
pub enum Rule {
    /// One of the codes (prefix-free).
    Choice(Vec<Choice>),
    /// Exactly this many decimal digits.
    Digits(usize),
    /// Free text of [`TEXT_CHARS`], `min..=max` characters; always the LAST piece.
    Text { min: usize, max: usize },
}

/// One field of the convention.
#[derive(Clone, Debug, PartialEq)]
pub struct Field {
    /// Its id in the pattern (`rang`).
    pub id: String,
    /// Its title in messages (`Rang`; default the id).
    pub title: String,
    pub rule: Rule,
}

/// One piece of the pattern.
#[derive(Clone, Debug, PartialEq)]
pub enum Piece {
    /// A literal separator (`-`, `_`).
    Lit(String),
    /// A field, by index into [`Convention::fields`].
    Field(usize),
}

/// The naming convention of a project.
#[derive(Clone, Debug, PartialEq)]
pub struct Convention {
    /// The pattern as written (`{rang}-{gruppe}-…`).
    pub pattern: String,
    pub pieces: Vec<Piece>,
    pub fields: Vec<Field>,
    /// The fields whose values identify a part in the registry; `None` = the whole name.
    pub key: Option<Vec<usize>>,
}

/// A parsed project file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ProjectSpec {
    /// `[project] name`, informational.
    pub name: Option<String>,
    pub convention: Option<Convention>,
    /// `[naming] registry`, relative to the project file's directory.
    pub registry: Option<String>,
}

/// Parse a project file's text placed at `base` in the combined source. Errors are
/// `E0204` (TOML syntax) / `E0205` (schema); the spec is returned only when there are none.
pub fn parse_project(text: &str, base: usize) -> (Option<ProjectSpec>, Vec<Diagnostic>) {
    let root = match parse_toml(text, base, "the project file", "E0204") {
        Ok(t) => t,
        Err(d) => return (None, vec![d]),
    };
    let mut r = Reader {
        code: "E0205",
        what: "project file",
        diags: Vec::new(),
    };
    r.only(&root, &["project", "naming", "field"], "the project file");
    let mut spec = ProjectSpec::default();
    if let Some((_, _, v, vs)) = get(&root, "project") {
        match v {
            Tv::Table(t) => {
                r.only(t, &["name"], "[project]");
                if let Some((_, _, v, vs)) = get(t, "name") {
                    spec.name = r.str_of(v, *vs, "[project] name");
                }
            }
            other => r.err(
                format!("[project] must be a table, found {}", other.kind()),
                *vs,
            ),
        }
    }
    // The fields, in source order.
    let mut fields: Vec<(Field, Span)> = Vec::new();
    // Fields whose definition failed (already reported): the pattern may name them.
    let mut broken: Vec<String> = Vec::new();
    if let Some((_, _, v, vs)) = get(&root, "field") {
        match v {
            Tv::Table(t) => {
                for (id, ks, fv, fs) in t {
                    match parse_field(&mut r, id, *ks, fv, *fs) {
                        Some(f) => fields.push((f, *ks)),
                        None => broken.push(id.clone()),
                    }
                }
            }
            other => r.err(
                format!("[field] must be a table of fields, found {}", other.kind()),
                *vs,
            ),
        }
    }
    if let Some((_, nks, v, vs)) = get(&root, "naming") {
        match v {
            Tv::Table(t) => {
                r.only(t, &["pattern", "key", "registry"], "[naming]");
                if let Some((_, _, v, vs)) = get(t, "registry") {
                    if let Some(p) = r.str_of(v, *vs, "[naming] registry") {
                        if p.is_empty() || Path::new(&p).is_absolute() || p.contains("..") {
                            r.err(
                                "[naming] registry must be a relative path inside the project \
                                 (e.g. `datum-names.toml`)",
                                *vs,
                            );
                        } else {
                            spec.registry = Some(p);
                        }
                    }
                }
                match get(t, "pattern") {
                    None => r.err(
                        "[naming] needs a `pattern` (e.g. `\"{rang}-{nummer}_{beschreibung}\"`)",
                        *nks,
                    ),
                    Some((_, _, v, vs)) => {
                        if let Some(p) = r.str_of(v, *vs, "[naming] pattern") {
                            spec.convention = parse_pattern(&mut r, &p, *vs, &fields, &broken, t);
                        }
                    }
                }
            }
            other => r.err(
                format!("[naming] must be a table, found {}", other.kind()),
                *vs,
            ),
        }
    } else if let Some((_, ks, ..)) = fields.first() {
        r.err(
            "fields are defined but there is no [naming] pattern that uses them",
            *ks,
        );
    }
    if r.diags.is_empty() {
        (Some(spec), r.diags)
    } else {
        (None, r.diags)
    }
}

fn parse_field(r: &mut Reader, id: &str, ks: Span, v: &Tv, vs: Span) -> Option<Field> {
    let Tv::Table(t) = v else {
        r.err(
            format!("[field.{id}] must be a table, found {}", v.kind()),
            vs,
        );
        return None;
    };
    if id.is_empty() || !id.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
        r.err(
            format!("field id `{id}` may hold only letters, digits and `_`"),
            ks,
        );
    }
    let ctx = format!("[field.{id}]");
    r.only(t, &["title", "choices", "digits", "text"], &ctx);
    let title = match get(t, "title") {
        Some((_, _, v, vs)) => r
            .str_of(v, *vs, &format!("{ctx} title"))
            .unwrap_or_else(|| id.to_string()),
        None => id.to_string(),
    };
    let rules: Vec<&(String, Span, Tv, Span)> = t
        .iter()
        .filter(|(k, ..)| matches!(k.as_str(), "choices" | "digits" | "text"))
        .collect();
    let unknown = t
        .iter()
        .any(|(k, ..)| !matches!(k.as_str(), "title" | "choices" | "digits" | "text"));
    if rules.is_empty() && unknown {
        // The unknown key (reported above) was meant as the rule.
        return None;
    }
    if rules.len() != 1 {
        r.err(
            format!(
                "{ctx} needs exactly one of `choices = [...]`, `digits = <n>` or `text = true`, \
                 found {}",
                rules.len()
            ),
            ks,
        );
        return None;
    }
    let (k, _, v, vs) = rules[0];
    let rule = match k.as_str() {
        "digits" => match v {
            Tv::Int(n) if (1..=12).contains(n) => Rule::Digits(*n as usize),
            other => {
                r.err(
                    format!(
                        "{ctx} digits must be a count 1..12, found {}",
                        describe(other)
                    ),
                    *vs,
                );
                return None;
            }
        },
        "text" => match v {
            Tv::Bool(true) => Rule::Text {
                min: 1,
                max: MAX_NAME,
            },
            Tv::Table(tt) => {
                r.only(tt, &["min", "max"], &format!("{ctx} text"));
                let num = |r: &mut Reader, key: &str, dflt: usize| match get(tt, key) {
                    None => Some(dflt),
                    Some((_, _, Tv::Int(n), _)) if (0..=MAX_NAME as i64).contains(n) => {
                        Some(*n as usize)
                    }
                    Some((_, _, v, vs)) => {
                        r.err(
                            format!(
                                "{ctx} text {key} must be a count 0..{MAX_NAME}, found {}",
                                describe(v)
                            ),
                            *vs,
                        );
                        None
                    }
                };
                let (min, max) = (num(r, "min", 1)?, num(r, "max", MAX_NAME)?);
                if min > max || max == 0 {
                    r.err(format!("{ctx} text needs 1 <= max and min <= max"), *vs);
                    return None;
                }
                Rule::Text { min, max }
            }
            other => {
                r.err(
                    format!(
                        "{ctx} text must be `true` or `{{ min = …, max = … }}`, found {}",
                        describe(other)
                    ),
                    *vs,
                );
                return None;
            }
        },
        _ => {
            let Tv::Arr(xs) = v else {
                r.err(
                    format!(
                        "{ctx} choices must be an array of `{{ code = \"…\", … }}`, found {}",
                        v.kind()
                    ),
                    *vs,
                );
                return None;
            };
            let mut out: Vec<Choice> = Vec::new();
            for (x, xs_span) in xs {
                if let Some(c) = parse_choice(r, &ctx, x, *xs_span) {
                    if let Some(o) = out
                        .iter()
                        .find(|o| o.code.starts_with(&c.code) || c.code.starts_with(&o.code))
                    {
                        r.err(
                            if o.code == c.code {
                                format!("{ctx} lists the code `{}` twice", c.code)
                            } else {
                                format!(
                                    "{ctx}: the codes `{}` and `{}` start alike — a name could not \
                                     tell them apart (codes must be prefix-free)",
                                    o.code, c.code
                                )
                            },
                            *xs_span,
                        );
                        continue;
                    }
                    out.push(c);
                }
            }
            if out.is_empty() {
                r.err(format!("{ctx} choices must list at least one code"), *vs);
                return None;
            }
            Rule::Choice(out)
        }
    };
    Some(Field {
        id: id.to_string(),
        title,
        rule,
    })
}

fn describe(v: &Tv) -> String {
    match v {
        Tv::Int(n) => n.to_string(),
        Tv::Str(s) => format!("\"{s}\""),
        Tv::Bool(b) => b.to_string(),
        other => other.kind().to_string(),
    }
}

fn parse_choice(r: &mut Reader, ctx: &str, v: &Tv, vs: Span) -> Option<Choice> {
    let t = match v {
        Tv::Table(t) => t,
        Tv::Str(s) => {
            return check_code(r, ctx, s, vs).then(|| Choice {
                code: s.clone(),
                meaning: None,
                kind: None,
                processes: None,
            })
        }
        other => {
            r.err(format!("{ctx}: a choice is `\"CODE\"` or `{{ code = \"…\", meaning = \"…\" }}`, found {}", other.kind()), vs);
            return None;
        }
    };
    r.only(
        t,
        &["code", "meaning", "kind", "processes"],
        &format!("{ctx} choice"),
    );
    let Some((_, _, cv, cs)) = get(t, "code") else {
        r.err(format!("{ctx}: a choice needs a `code`"), vs);
        return None;
    };
    let code = r.str_of(cv, *cs, "a choice's code")?;
    if !check_code(r, ctx, &code, *cs) {
        return None;
    }
    let meaning = match get(t, "meaning") {
        Some((_, _, v, vs)) => r.str_of(v, *vs, "a choice's meaning"),
        None => None,
    };
    let kind = match get(t, "kind") {
        None => None,
        Some((_, _, v, vs)) => match r.str_of(v, *vs, "a choice's kind")?.as_str() {
            "assembly" => Some(Kind::Assembly),
            "part" => Some(Kind::Part),
            other => {
                r.err(
                    format!("{ctx}: kind must be \"assembly\" or \"part\", found \"{other}\""),
                    *vs,
                );
                None
            }
        },
    };
    let processes = match get(t, "processes") {
        None => None,
        Some((_, _, Tv::Arr(xs), _)) => {
            let mut out = Vec::new();
            for (x, s) in xs {
                let Some(p) = r.str_of(x, *s, "a process") else {
                    continue;
                };
                if p != "reference"
                    && p != "none"
                    && crate::process::BuiltinProcess::from_ident(&p).is_none()
                {
                    r.err(
                        format!(
                            "{ctx}: unknown process `{p}` (fdm, sla, cnc_mill, turning, casting, \
                             laser_cut, or `reference` for environment geometry, `none`)"
                        ),
                        *s,
                    );
                    continue;
                }
                out.push(p);
            }
            Some(out)
        }
        Some((_, _, v, vs)) => {
            r.err(
                format!(
                    "{ctx}: processes must be an array of process names, found {}",
                    v.kind()
                ),
                *vs,
            );
            None
        }
    };
    Some(Choice {
        code,
        meaning,
        kind,
        processes,
    })
}

fn check_code(r: &mut Reader, ctx: &str, code: &str, span: Span) -> bool {
    if code.is_empty() || !code.chars().all(|c| c.is_ascii_alphanumeric()) {
        r.err(
            format!("{ctx}: a code is letters and digits only, found \"{code}\""),
            span,
        );
        return false;
    }
    true
}

fn parse_pattern(
    r: &mut Reader,
    pattern: &str,
    span: Span,
    fields: &[(Field, Span)],
    broken: &[String],
    naming: &[(String, Span, Tv, Span)],
) -> Option<Convention> {
    let mut pieces: Vec<Piece> = Vec::new();
    let mut used: Vec<usize> = Vec::new();
    let mut rest = pattern;
    let before = r.diags.len();
    while !rest.is_empty() {
        if let Some(after) = rest.strip_prefix('{') {
            let Some(end) = after.find('}') else {
                r.err("[naming] pattern: a `{` without its `}`", span);
                return None;
            };
            let id = &after[..end];
            match fields.iter().position(|(f, _)| f.id == id) {
                Some(i) => {
                    if used.contains(&i) {
                        r.err(
                            format!("[naming] pattern uses the field `{id}` twice"),
                            span,
                        );
                    }
                    used.push(i);
                    pieces.push(Piece::Field(i));
                }
                None if broken.iter().any(|b| b == id) => pieces.push(Piece::Lit(String::new())),
                None => r.err(
                    format!(
                        "[naming] pattern names the field `{id}`, but there is no [field.{id}]"
                    ),
                    span,
                ),
            }
            rest = &after[end + 1..];
        } else {
            let end = rest.find('{').unwrap_or(rest.len());
            let lit = &rest[..end];
            if let Some(c) = lit
                .chars()
                .find(|c| !(c.is_ascii_alphanumeric() || *c == '_' || *c == '-'))
            {
                r.err(
                    format!("[naming] pattern: the separator `{c}` is no part-name character (letters, digits, `_`, `-`)"),
                    span,
                );
            }
            pieces.push(Piece::Lit(lit.to_string()));
            rest = &rest[end..];
        }
    }
    if used.is_empty() {
        r.err("[naming] pattern names no field (`{id}`)", span);
    }
    for (i, (f, ks)) in fields.iter().enumerate() {
        if !used.contains(&i) {
            r.err(
                format!(
                    "the field `{}` is defined but not in the [naming] pattern",
                    f.id
                ),
                *ks,
            );
        }
    }
    // A text field must be the last piece; two fields side by side need a fixed width
    // before them (a choice / digits) — a text field never has a successor.
    for (k, p) in pieces.iter().enumerate() {
        if let Piece::Field(i) = p {
            if matches!(fields[*i].0.rule, Rule::Text { .. }) && k + 1 != pieces.len() {
                r.err(
                    format!(
                        "[naming] pattern: the text field `{}` must be the last piece",
                        fields[*i].0.id
                    ),
                    span,
                );
            }
        }
    }
    let key = match get(naming, "key") {
        None => None,
        Some((_, _, Tv::Arr(xs), _)) => {
            let mut out = Vec::new();
            for (x, s) in xs {
                let Some(id) = r.str_of(x, *s, "a key field") else {
                    continue;
                };
                match fields.iter().position(|(f, _)| f.id == id) {
                    Some(i) if matches!(fields[i].0.rule, Rule::Text { .. }) => r.err(
                        format!("[naming] key: the text field `{id}` cannot identify a part"),
                        *s,
                    ),
                    Some(i) if !out.contains(&i) => out.push(i),
                    Some(_) => r.err(format!("[naming] key lists `{id}` twice"), *s),
                    None => r.err(format!("[naming] key: no field `{id}`"), *s),
                }
            }
            if out.is_empty() && r.diags.len() == before {
                r.err("[naming] key must list at least one field", span);
            }
            Some(out)
        }
        Some((_, _, v, vs)) => {
            r.err(
                format!(
                    "[naming] key must be an array of field ids, found {}",
                    v.kind()
                ),
                *vs,
            );
            None
        }
    };
    if r.diags.len() != before {
        return None;
    }
    Some(Convention {
        pattern: pattern.to_string(),
        pieces,
        fields: fields.iter().map(|(f, _)| f.clone()).collect(),
        key,
    })
}

/// A name matched against a convention: each field's byte range in the name.
#[derive(Clone, Debug, PartialEq)]
pub struct Matched {
    pub fields: Vec<std::ops::Range<usize>>,
}

/// Why a name does not match: the byte range in the name and the message.
#[derive(Clone, Debug, PartialEq)]
pub struct Mismatch {
    pub at: std::ops::Range<usize>,
    pub message: String,
}

impl Convention {
    /// Match `name` piece by piece (see the module docs); every name is ASCII.
    pub fn matches(&self, name: &str) -> Result<Matched, Mismatch> {
        // Every plain name is ASCII; anything else (a hand-edited registry) never matches
        // — and is never sliced inside a character.
        if let Some((k, c)) = name.char_indices().find(|(_, c)| !c.is_ascii()) {
            return Err(Mismatch {
                at: k..k + c.len_utf8(),
                message: format!("`{c}` is no part-name character"),
            });
        }
        let mut ranges = vec![0..0; self.fields.len()];
        let mut pos = 0;
        let mut prev: Option<&str> = None;
        let after = |prev: Option<&str>| match prev {
            Some(t) => format!(" after `{t}`"),
            None => " at the start".to_string(),
        };
        for piece in &self.pieces {
            let rest = &name[pos..];
            match piece {
                Piece::Lit(l) => {
                    if !rest.starts_with(l.as_str()) {
                        let shown = rest
                            .chars()
                            .next()
                            .map(|c| format!("`{c}`"))
                            .unwrap_or_else(|| "the end of the name".into());
                        return Err(Mismatch {
                            at: pos..(pos + 1).min(name.len()).max(pos),
                            message: format!(
                                "expected `{l}`{} (pattern `{}`), found {shown}",
                                after(prev),
                                self.pattern
                            ),
                        });
                    }
                    pos += l.len();
                }
                Piece::Field(i) => {
                    let f = &self.fields[*i];
                    let width = match &f.rule {
                        Rule::Choice(cs) => {
                            match cs.iter().find(|c| rest.starts_with(c.code.as_str())) {
                                Some(c) => c.code.len(),
                                None => {
                                    let n = cs
                                        .iter()
                                        .map(|c| c.code.len())
                                        .max()
                                        .unwrap_or(1)
                                        .min(rest.len());
                                    let found = &rest[..n];
                                    let list: Vec<String> = cs
                                        .iter()
                                        .map(|c| match &c.meaning {
                                            Some(m) => format!("`{}` {m}", c.code),
                                            None => format!("`{}`", c.code),
                                        })
                                        .collect();
                                    return Err(Mismatch {
                                        at: pos..pos + n.max(1).min(name.len() - pos),
                                        message: format!(
                                            "field `{}` must be one of {}; found {}",
                                            f.title,
                                            list.join(", "),
                                            if found.is_empty() {
                                                "nothing".to_string()
                                            } else {
                                                format!("`{found}`")
                                            }
                                        ),
                                    });
                                }
                            }
                        }
                        Rule::Digits(n) => {
                            let take = rest.len().min(*n);
                            let found = &rest[..take];
                            if take < *n || !found.chars().all(|c| c.is_ascii_digit()) {
                                return Err(Mismatch {
                                    at: pos..pos + take.max(1).min(name.len() - pos),
                                    message: format!(
                                        "field `{}` must be {n} digit{}; found {}",
                                        f.title,
                                        if *n == 1 { "" } else { "s" },
                                        if found.is_empty() {
                                            "nothing".to_string()
                                        } else {
                                            format!("`{found}`")
                                        }
                                    ),
                                });
                            }
                            *n
                        }
                        Rule::Text { min, max } => {
                            if let Some((k, c)) = rest
                                .char_indices()
                                .find(|(_, c)| !(c.is_ascii_alphanumeric() || *c == '_'))
                            {
                                return Err(Mismatch {
                                    at: pos + k..pos + k + c.len_utf8(),
                                    message: format!(
                                        "field `{}` may hold only {TEXT_CHARS}, found `{c}`",
                                        f.title
                                    ),
                                });
                            }
                            if rest.len() < *min || rest.len() > *max {
                                return Err(Mismatch {
                                    at: pos..name.len().max(pos + 1).min(name.len()),
                                    message: format!(
                                        "field `{}` must be {min} to {max} characters, found {}",
                                        f.title,
                                        rest.len()
                                    ),
                                });
                            }
                            rest.len()
                        }
                    };
                    ranges[*i] = pos..pos + width;
                    prev = Some(&f.title);
                    pos += width;
                }
            }
        }
        if pos != name.len() {
            return Err(Mismatch {
                at: pos..name.len(),
                message: format!(
                    "unexpected `{}` after the last field (pattern `{}`)",
                    &name[pos..],
                    self.pattern
                ),
            });
        }
        Ok(Matched { fields: ranges })
    }

    /// The registry key of a matching name: its key fields' values joined by `|`, else
    /// the whole name.
    pub fn key_of(&self, name: &str) -> String {
        match (&self.key, self.matches(name)) {
            (Some(key), Ok(m)) => key
                .iter()
                .map(|&i| name.get(m.fields[i].clone()).unwrap_or(""))
                .collect::<Vec<_>>()
                .join("|"),
            _ => name.to_string(),
        }
    }

    /// The choice a matched name holds in field `i`.
    fn choice<'c>(&'c self, name: &str, m: &Matched, i: usize) -> Option<&'c Choice> {
        let Rule::Choice(cs) = &self.fields[i].rule else {
            return None;
        };
        let v = name.get(m.fields[i].clone())?;
        cs.iter().find(|c| c.code == v)
    }
}

// ---------------------------------------------------------------------------------------
// The registry
// ---------------------------------------------------------------------------------------

/// One registered name.
#[derive(Clone, Debug, PartialEq)]
pub struct Entry {
    pub name: String,
    /// The identity of its part: the naming site `<file>:<fn>:<binding>`.
    pub part: String,
    /// `false` = retired (also every renamed name).
    pub active: bool,
    /// The name it was renamed to.
    pub renamed_to: Option<String>,
    pub note: Option<String>,
    /// Where the entry stands in the registry file (combined-source span).
    pub span: Span,
}

/// Parse a registry's text placed at `base` (`E0207` for every error); the entries only
/// when there are none.
pub fn parse_registry(text: &str, base: usize) -> (Option<Vec<Entry>>, Vec<Diagnostic>) {
    let root = match parse_toml(text, base, "the name registry", "E0207") {
        Ok(t) => t,
        Err(d) => return (None, vec![d]),
    };
    let mut r = Reader {
        code: "E0207",
        what: "name registry",
        diags: Vec::new(),
    };
    r.only(&root, &["name"], "the name registry");
    let mut out: Vec<Entry> = Vec::new();
    if let Some((_, _, v, vs)) = get(&root, "name") {
        let Tv::Arr(xs) = v else {
            r.err(
                format!(
                    "`name` must be an array of tables (`[[name]]`), found {}",
                    v.kind()
                ),
                *vs,
            );
            return (None, r.diags);
        };
        for (x, s) in xs {
            let Tv::Table(t) = x else {
                r.err(
                    format!("a [[name]] entry must be a table, found {}", x.kind()),
                    *s,
                );
                continue;
            };
            r.only(
                t,
                &["name", "part", "status", "renamed_to", "note"],
                "a [[name]] entry",
            );
            let field = |r: &mut Reader, k: &str, need: bool| -> Option<String> {
                match get(t, k) {
                    Some((_, _, v, vs)) => r.str_of(v, *vs, k),
                    None => {
                        if need {
                            r.err(format!("a [[name]] entry needs `{k}`"), *s);
                        }
                        None
                    }
                }
            };
            let (Some(name), Some(part)) =
                (field(&mut r, "name", true), field(&mut r, "part", true))
            else {
                continue;
            };
            let active = match field(&mut r, "status", true).as_deref() {
                Some("active") => true,
                Some("retired") => false,
                Some(other) => {
                    let vs = get(t, "status").map(|e| e.3).unwrap_or(*s);
                    r.err(
                        format!("status must be \"active\" or \"retired\", found \"{other}\""),
                        vs,
                    );
                    continue;
                }
                None => continue,
            };
            let renamed_to = field(&mut r, "renamed_to", false);
            let note = field(&mut r, "note", false);
            if let Some(dup) = out.iter().find(|e| e.name == name) {
                let _ = dup;
                r.err(format!("the name `{name}` is listed twice"), *s);
                continue;
            }
            out.push(Entry {
                name,
                part,
                active,
                renamed_to,
                note,
                span: *s,
            });
        }
    }
    if r.diags.is_empty() {
        (Some(out), r.diags)
    } else {
        (None, r.diags)
    }
}

/// A string as a TOML basic string.
fn toml_str(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 || c == '\u{7f}' => {
                out.push_str(&format!("\\u{:04X}", c as u32))
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// The registry file's text: a fixed header, then every entry sorted by name —
/// byte-deterministic for a given set of entries.
pub fn write_registry(entries: &[Entry]) -> String {
    let mut sorted: Vec<&Entry> = entries.iter().collect();
    sorted.sort_by(|a, b| a.name.cmp(&b.name));
    let mut s = String::from(
        "# datum part-name registry (LANGUAGE.md §7.5): every name this project ever gave a part,\n\
         # with the part's identity (where it is named: <file>:<fn>:<binding>).\n\
         # Written by `datum names`; a name is never deleted — a renamed or retired name stays\n\
         # here as `retired`, so its number is never given to another part.\n",
    );
    for e in sorted {
        s.push_str("\n[[name]]\n");
        s.push_str(&format!("name = {}\n", toml_str(&e.name)));
        s.push_str(&format!("part = {}\n", toml_str(&e.part)));
        s.push_str(&format!(
            "status = {}\n",
            toml_str(if e.active { "active" } else { "retired" })
        ));
        if let Some(t) = &e.renamed_to {
            s.push_str(&format!("renamed_to = {}\n", toml_str(t)));
        }
        if let Some(n) = &e.note {
            s.push_str(&format!("note = {}\n", toml_str(n)));
        }
    }
    s
}

// ---------------------------------------------------------------------------------------
// Finding and loading the project (the only I/O here)
// ---------------------------------------------------------------------------------------

/// The project file that governs `entry` (a `.datum` file or a module directory): the
/// nearest `datum.toml` walking up from its directory, stopping after the first directory
/// that holds `.git` (the repository root) or at the file system root.
pub fn find_project(entry: &Path) -> Option<PathBuf> {
    let start = if entry.is_dir() {
        entry.to_path_buf()
    } else {
        entry.parent().map(Path::to_path_buf).unwrap_or_default()
    };
    let start = if start.as_os_str().is_empty() {
        PathBuf::from(".")
    } else {
        start
    };
    let mut dir = std::fs::canonicalize(&start).ok()?;
    for _ in 0..256 {
        let candidate = dir.join(PROJECT_FILE);
        if candidate.is_file() {
            return Some(candidate);
        }
        if dir.join(".git").exists() {
            return None;
        }
        dir = dir.parent()?.to_path_buf();
    }
    None
}

/// The project loaded for one compile: the parsed project file and registry (each `None`
/// when missing or broken — its errors are diagnostics already) and, per loaded source
/// file, its path relative to the project directory (for the naming sites).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LoadedProject {
    /// The project file as shown in messages.
    pub path: PathBuf,
    /// The directory holding it.
    pub dir: PathBuf,
    pub spec: Option<ProjectSpec>,
    /// Whether the project file parsed (a broken one disables the convention and registry
    /// checks — its own errors reject the compile).
    pub ok: bool,
    /// The registry's path.
    pub registry_path: PathBuf,
    /// Whether the registry file exists.
    pub registry_exists: bool,
    /// The registry's entries (`None` when it is broken).
    pub registry: Option<Vec<Entry>>,
    /// Each source file's combined range and its path relative to [`Self::dir`]
    /// (forward slashes; the canonical path when outside).
    pub files: Vec<(Span, String)>,
}

impl LoadedProject {
    /// The convention, when the project file parsed and has one.
    pub fn convention(&self) -> Option<&Convention> {
        self.spec.as_ref().and_then(|s| s.convention.as_ref())
    }

    /// The source file a span lies in (relative path).
    fn file_of(&self, span: Span) -> Option<&str> {
        self.files
            .iter()
            .rev()
            .find(|(r, _)| r.start <= span.start && span.start <= r.end)
            .map(|(_, p)| p.as_str())
    }
}

/// The registry path a project file names (`[naming] registry`, else
/// [`DEFAULT_REGISTRY`] next to it).
pub fn registry_path(project_file: &Path, spec: Option<&ProjectSpec>) -> PathBuf {
    let dir = project_file.parent().unwrap_or(Path::new("."));
    dir.join(
        spec.and_then(|s| s.registry.as_deref())
            .unwrap_or(DEFAULT_REGISTRY),
    )
}

/// `path` (absolute) relative to the working directory when it lies under it or in one of
/// its ancestors (`../datum.toml`); else as it is.
pub fn display_path(path: &Path) -> PathBuf {
    let Some(cwd) = std::env::current_dir()
        .ok()
        .and_then(|cwd| std::fs::canonicalize(cwd).ok())
    else {
        return path.to_path_buf();
    };
    if let Ok(rel) = path.strip_prefix(&cwd) {
        if !rel.as_os_str().is_empty() {
            return rel.to_path_buf();
        }
    }
    // A project file ABOVE the working directory: `../../datum.toml`.
    if let (Some(dir), Some(file)) = (path.parent(), path.file_name()) {
        if let Ok(up) = cwd.strip_prefix(dir) {
            let mut p = PathBuf::new();
            for _ in up.components() {
                p.push("..");
            }
            p.push(file);
            return p;
        }
    }
    path.to_path_buf()
}

/// A path relative to `dir` with forward slashes (the canonical path when outside it).
pub fn relative_to(dir: &Path, path: &Path) -> String {
    let canon = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    let rel = canon.strip_prefix(dir).unwrap_or(&canon);
    rel.components()
        .map(|c| c.as_os_str().to_string_lossy().into_owned())
        .collect::<Vec<_>>()
        .join("/")
}

/// Load the project governing `entry` into a compile: the project file and the registry
/// are appended to the combined `source` (and `files`, so their diagnostics render under
/// their own paths); their parse errors are returned. `None` when no project file
/// governs `entry`.
pub fn load_project(
    entry: &Path,
    source: &mut String,
    files: &mut Vec<SourceFile>,
) -> Option<(LoadedProject, Vec<Diagnostic>)> {
    let canonical = find_project(entry)?;
    let dir = canonical
        .parent()
        .map(Path::to_path_buf)
        .unwrap_or_default();
    // Shown relative to the working directory when under it (deterministic messages).
    let path = display_path(&canonical);
    let mut diags = Vec::new();
    let rel_files: Vec<(Span, String)> = files
        .iter()
        .map(|f| {
            (
                Span::new(f.start, f.start + f.len),
                relative_to(&dir, Path::new(&f.path)),
            )
        })
        .collect();
    let append =
        |source: &mut String, files: &mut Vec<SourceFile>, p: &Path, text: &str| -> usize {
            if !source.is_empty() && !source.ends_with('\n') {
                source.push('\n');
            }
            let base = source.len();
            source.push_str(text);
            files.push(SourceFile {
                path: p.display().to_string(),
                start: base,
                len: text.len(),
            });
            base
        };
    let shown = path.clone();
    let text = match std::fs::read_to_string(&path) {
        Ok(t) => t,
        Err(e) => {
            let base = append(source, files, &shown, "");
            diags.push(
                Diagnostic::error(
                    format!("cannot read the project file `{}`: {e}", shown.display()),
                    Span::new(base, base),
                )
                .with_code("E0204"),
            );
            return Some((
                LoadedProject {
                    path: shown,
                    dir,
                    files: rel_files,
                    ..LoadedProject::default()
                },
                diags,
            ));
        }
    };
    let base = append(source, files, &shown, &text);
    let (spec, d) = parse_project(&text, base);
    diags.extend(d);
    let ok = spec.is_some();
    let registry_path = registry_path(&path, spec.as_ref());
    let (registry_exists, registry) = if !ok {
        (registry_path.is_file(), None)
    } else {
        match std::fs::read_to_string(&registry_path) {
            Ok(rt) => {
                let base = append(source, files, &registry_path, &rt);
                let (entries, d) = parse_registry(&rt, base);
                diags.extend(d);
                (true, entries)
            }
            Err(_) if !registry_path.exists() => (false, Some(Vec::new())),
            Err(e) => {
                let base = append(source, files, &registry_path, "");
                diags.push(
                    Diagnostic::error(
                        format!(
                            "cannot read the name registry `{}`: {e}",
                            registry_path.display()
                        ),
                        Span::new(base, base),
                    )
                    .with_code("E0207"),
                );
                (true, None)
            }
        }
    };
    Some((
        LoadedProject {
            path: shown,
            dir,
            spec,
            ok,
            registry_path,
            registry_exists,
            registry,
            files: rel_files,
        },
        diags,
    ))
}

// ---------------------------------------------------------------------------------------
// The checks over a compiled design
// ---------------------------------------------------------------------------------------

/// What makes two named shapes the same distinct thing.
#[derive(Clone, Debug, PartialEq)]
enum Ident {
    /// A part with a print key (digest + resolved manufacturing).
    Print(Box<crate::part_plan::PrintKey>),
    /// A part without a digest: only itself (and its rigid copies).
    Shape(ShapeId),
    /// An assembly: its leaf members' identities, as a multiset.
    Assembly(Vec<Ident>),
}

fn same_multiset(a: &[Ident], b: &[Ident]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut used = vec![false; b.len()];
    a.iter().all(
        |x| match b.iter().enumerate().find(|(i, y)| !used[*i] && *y == x) {
            Some((i, _)) => {
                used[i] = true;
                true
            }
            None => false,
        },
    )
}

fn same_ident(a: &Ident, b: &Ident) -> bool {
    match (a, b) {
        (Ident::Assembly(x), Ident::Assembly(y)) => same_multiset(x, y),
        _ => a == b,
    }
}

/// One distinct named thing: the shapes, the name, the first site.
struct Named<'d> {
    name: &'d str,
    ident: Ident,
    assembly: bool,
    shapes: Vec<ShapeId>,
    /// The first site (smallest literal span) over all its shapes.
    first: &'d crate::ir::NameSite,
}

/// One named part as the tools list it (`datum names`, the BOM): the name, the identity of
/// its part (the naming site), whether it is an assembly, how many copies the design
/// holds and the literal's span.
#[derive(Clone, Debug, PartialEq)]
pub struct NamedPart {
    pub name: String,
    pub site: String,
    pub assembly: bool,
    pub copies: usize,
    pub literal: Span,
    /// The first named shape (the representative copy).
    pub shape: ShapeId,
}

fn enclosing_fn(program: &Program, span: Span) -> Option<String> {
    program.iter().find_map(|item| match item {
        Item::Fn(f) if f.span.start <= span.start && span.end <= f.span.end => {
            let n = f.name.node.as_str();
            Some(n.rsplit('\u{00B7}').next().unwrap_or(n).to_string())
        }
        _ => None,
    })
}

/// The identity of a part as the registry records it: `<file>:<fn>:<binding>` of its
/// first naming site (see the module docs).
fn site_identity(
    program: &Program,
    project: Option<&LoadedProject>,
    site: &crate::ir::NameSite,
) -> String {
    let file = project.and_then(|p| p.file_of(site.stmt)).unwrap_or("?");
    let func = enclosing_fn(program, site.stmt).unwrap_or_else(|| "?".into());
    format!("{file}:{func}:{}", site.binding)
}

/// Group the design's named shapes into distinct named things (deterministic: by first
/// appearance in shape order).
fn group<'d>(design: &'d Design) -> Vec<Named<'d>> {
    let keys = crate::part_plan::PrintKeys::new(design);
    let ident_of = |s: ShapeId| -> Ident {
        match keys.key(s) {
            Some(k) => Ident::Print(Box::new(k)),
            None => Ident::Shape(crate::history::strip_rigid_transforms(design, s)),
        }
    };
    let mut out: Vec<Named<'d>> = Vec::new();
    for (&shape, pn) in &design.part_names {
        let assembly = design.manufacturing.assemblies.contains(&shape);
        let ident = if assembly {
            // Environment geometry (`reference(…)`, imports) is no part of the product: the
            // same machine in another pose (its string built for that pose) is one assembly.
            let members = crate::assembly::leaf_members(design, shape);
            Ident::Assembly(
                members
                    .into_iter()
                    .filter(|&m| !design.is_reference(m))
                    .map(ident_of)
                    .collect(),
            )
        } else {
            ident_of(shape)
        };
        let first = pn
            .sites
            .iter()
            .min_by_key(|s| (s.literal.start, s.literal.end));
        let Some(first) = first else { continue };
        match out
            .iter_mut()
            .find(|n| n.name == pn.name && n.assembly == assembly && same_ident(&n.ident, &ident))
        {
            Some(n) => {
                n.shapes.push(shape);
                if (first.literal.start, first.literal.end)
                    < (n.first.literal.start, n.first.literal.end)
                {
                    n.first = first;
                }
            }
            None => out.push(Named {
                name: pn.name.as_str(),
                ident,
                assembly,
                shapes: vec![shape],
                first,
            }),
        }
    }
    out
}

/// Every distinct named part of `design` (see [`NamedPart`]), sorted by name.
pub fn named_parts(
    design: &Design,
    program: &Program,
    project: Option<&LoadedProject>,
) -> Vec<NamedPart> {
    let mut out: Vec<NamedPart> = group(design)
        .into_iter()
        .map(|n| NamedPart {
            name: n.name.to_string(),
            site: site_identity(program, project, n.first),
            assembly: n.assembly,
            copies: n.shapes.len(),
            literal: n.first.literal,
            shape: n.shapes[0],
        })
        .collect();
    out.sort_by(|a, b| {
        a.name
            .cmp(&b.name)
            .then(a.literal.start.cmp(&b.literal.start))
    });
    out
}

/// One line of the NAMED PARTS list (`datum bom`): a name, how many the emitted
/// deliverables hold, whether it is an assembly, the member name of its first copy.
#[derive(Clone, Debug, PartialEq)]
pub struct PartsLine {
    pub qty: usize,
    pub name: String,
    pub assembly: bool,
    pub member: Option<String>,
}

/// The named parts the emitted deliverables `roots` hold (each root once, each leaf member
/// once; a named root counts as one assembly), sorted by name — deterministic.
pub fn parts_list(design: &Design, roots: &[ShapeId]) -> Vec<PartsLine> {
    let mut out: BTreeMap<String, PartsLine> = BTreeMap::new();
    let mut seen: std::collections::BTreeSet<ShapeId> = std::collections::BTreeSet::new();
    let member_of = |s: ShapeId| -> Option<String> {
        design
            .member_names
            .iter()
            .chain(&design.spread_names)
            .rev()
            .find(|(x, _)| *x == s)
            .map(|(_, n)| crate::part_plan::base_name(n))
    };
    let add = |s: ShapeId, assembly: bool, out: &mut BTreeMap<String, PartsLine>| {
        if let Some(n) = design.part_name(s) {
            out.entry(n.to_string())
                .or_insert_with(|| PartsLine {
                    qty: 0,
                    name: n.to_string(),
                    assembly,
                    member: member_of(s),
                })
                .qty += 1;
        }
    };
    for &root in roots {
        if !seen.insert(root) {
            continue;
        }
        let members = crate::assembly::leaf_members(design, root);
        if members != [root] {
            add(
                root,
                design.manufacturing.assemblies.contains(&root),
                &mut out,
            );
        }
        for m in members {
            if seen.insert(m) || m == root {
                add(m, false, &mut out);
            }
        }
    }
    out.into_values().collect()
}

/// The literal span a field range of a name occupies (`+1`: the opening quote).
fn sub_span(literal: Span, r: &std::ops::Range<usize>) -> Span {
    let s = literal.start + 1 + r.start;
    let e = (literal.start + 1 + r.end)
        .max(s + 1)
        .min(literal.end.saturating_sub(1).max(s + 1));
    Span::new(s, e)
}

/// The registry's verdict on one name.
#[derive(Clone, Debug, PartialEq)]
pub enum Registered {
    /// Active, for this part.
    Yes,
    /// Not in the registry (and its key is free).
    New,
    /// A conflict (`E0208`): the message and the entry's span.
    Conflict(String, Span),
}

/// Judge `name` (named at `site`) against the registry entries.
pub fn judge(
    entries: &[Entry],
    conv: Option<&Convention>,
    name: &str,
    site: &str,
    rebind_hint: &str,
) -> Registered {
    let key_of = |n: &str| conv.map(|c| c.key_of(n)).unwrap_or_else(|| n.to_string());
    let key = key_of(name);
    if let Some(e) = entries.iter().find(|e| e.name == name) {
        if !e.active {
            let why = match &e.renamed_to {
                Some(t) => format!("it was renamed to `{t}` — use that name"),
                None => format!(
                    "{}a retired name and its number are never given again; pick a new number",
                    e.note
                        .as_ref()
                        .map(|n| format!("“{n}” — "))
                        .unwrap_or_default()
                ),
            };
            return Registered::Conflict(
                format!("the name `{name}` is retired in the registry: {why}"),
                e.span,
            );
        }
        if e.part != site {
            return Registered::Conflict(
                format!(
                    "the name `{name}` is registered for the part named at `{}`, not this one \
                     (`{site}`); if this IS that part, moved, record it with `{rebind_hint}`",
                    e.part
                ),
                e.span,
            );
        }
        return Registered::Yes;
    }
    let same_key: Vec<&Entry> = entries.iter().filter(|e| key_of(&e.name) == key).collect();
    let shown_key = if key == name {
        format!("`{name}`")
    } else {
        format!("`{}`", key.replace('|', ""))
    };
    if let Some(e) = same_key.iter().find(|e| e.active) {
        return Registered::Conflict(
            format!(
                "the number {shown_key} belongs to `{}` (the part named at `{}`) in the registry; \
                 a number names one part — rename that entry (`datum names rename <path> {} {name}`) \
                 if this is the same part, else pick a new number",
                e.name, e.part, e.name
            ),
            e.span,
        );
    }
    if let Some(e) = same_key.first() {
        return Registered::Conflict(
            format!(
                "the number {shown_key} was retired with `{}`{} — a number is never given again; \
                 pick a new one",
                e.name,
                e.renamed_to
                    .as_ref()
                    .map(|t| format!(" (renamed to `{t}`)"))
                    .unwrap_or_default()
            ),
            e.span,
        );
    }
    Registered::New
}

/// The naming checks of a compiled design (see the module docs): distinctness (`E0202`,
/// `E0203`), the convention (`E0206`, `W0201`, `W0202`) and the registry (`E0208`,
/// `W0200`).
pub fn check_design(
    design: &Design,
    program: &Program,
    project: Option<&LoadedProject>,
) -> Vec<Diagnostic> {
    let mut diags = Vec::new();
    if design.part_names.is_empty() {
        return diags;
    }
    let groups = group(design);
    // One distinct thing, two names (E0202).
    for (i, n) in groups.iter().enumerate() {
        if let Some(m) = groups[..i].iter().find(|m| {
            m.assembly == n.assembly && same_ident(&m.ident, &n.ident) && m.name != n.name
        }) {
            diags.push(
                Diagnostic::error(
                    format!(
                        "this part is named `{}`, but an identical {} (the same {}) is named `{}`; \
                         copies of one part share its name — give both one name, or make them \
                         differ (geometry, process, material, print orientation)",
                        n.name,
                        if n.assembly { "assembly" } else { "part" },
                        if n.assembly { "parts, as often" } else { "geometry, made and printed the same way" },
                        m.name
                    ),
                    n.first.literal,
                )
                .with_code("E0202")
                .with_label(Label::new(m.first.literal, format!("named `{}` here", m.name))),
            );
        }
    }
    // One name, two distinct things (E0203), also when the names differ only in case.
    for (i, n) in groups.iter().enumerate() {
        if let Some(m) = groups[..i].iter().find(|m| {
            m.name.eq_ignore_ascii_case(n.name)
                && !(m.name == n.name && m.assembly == n.assembly && same_ident(&m.ident, &n.ident))
        }) {
            let msg = if m.name == n.name {
                format!(
                    "the name `{}` is already given to a different {} — a name names one distinct \
                     part (copies — the same geometry, made and printed the same way — share it)",
                    n.name,
                    if m.assembly { "assembly" } else { "part" }
                )
            } else {
                format!(
                    "the name `{}` differs from `{}` only in case — their files would collide on \
                     a case-insensitive file system",
                    n.name, m.name
                )
            };
            diags.push(
                Diagnostic::error(msg, n.first.literal)
                    .with_code("E0203")
                    .with_label(Label::new(
                        m.first.literal,
                        format!("`{}` named here", m.name),
                    )),
            );
        }
    }
    let Some(project) = project.filter(|p| p.ok) else {
        return diags;
    };
    let resolver = design.manufacturing_resolver();
    let conv = project.convention();
    // Each distinct name once (its first site).
    let mut seen: Vec<&str> = Vec::new();
    let mut matched_ok: Vec<bool> = Vec::new();
    for n in &groups {
        let done = seen.contains(&n.name);
        if !done {
            seen.push(n.name);
        }
        let Some(conv) = conv else {
            matched_ok.push(true);
            continue;
        };
        match conv.matches(n.name) {
            Err(mm) => {
                matched_ok.push(false);
                if !done {
                    diags.push(
                        Diagnostic::error(
                            format!(
                                "`{}` does not follow the project's naming convention: {}",
                                n.name, mm.message
                            ),
                            sub_span(n.first.literal, &mm.at),
                        )
                        .with_code("E0206")
                        .with_label(Label::new(
                            n.first.literal,
                            format!("convention `{}` ({})", conv.pattern, project.path.display()),
                        )),
                    );
                }
            }
            Ok(m) => {
                matched_ok.push(true);
                // The cross-checks (warnings), on the representative copy.
                let shape = n.shapes[0];
                for (i, f) in conv.fields.iter().enumerate() {
                    let Some(c) = conv.choice(n.name, &m, i) else {
                        continue;
                    };
                    let at = sub_span(n.first.literal, &m.fields[i]);
                    let meaning = c
                        .meaning
                        .as_ref()
                        .map(|x| format!(" ({x})"))
                        .unwrap_or_default();
                    if let Some(k) = c.kind {
                        let is = if n.assembly {
                            Kind::Assembly
                        } else {
                            Kind::Part
                        };
                        if k != is {
                            diags.push(
                                Diagnostic::warning(
                                    format!(
                                        "`{}`: {} `{}`{meaning} names {}, but this is {}",
                                        n.name,
                                        f.title,
                                        c.code,
                                        k.word(),
                                        is.word()
                                    ),
                                    at,
                                )
                                .with_code("W0202"),
                            );
                        }
                    }
                    if let (Some(ps), false) = (&c.processes, n.assembly) {
                        let made = if design.is_reference(shape) {
                            "reference".to_string()
                        } else {
                            resolver
                                .part(shape)
                                .process
                                .map(|p| p.ident().to_string())
                                .unwrap_or_else(|| "none".to_string())
                        };
                        if !ps.contains(&made) {
                            diags.push(
                                Diagnostic::warning(
                                    format!(
                                        "`{}`: {} `{}`{meaning} is made by {}, but this part is {}",
                                        n.name,
                                        f.title,
                                        c.code,
                                        ps.join(" / "),
                                        if made == "reference" {
                                            "reference geometry (`reference(…)` / an import)"
                                                .to_string()
                                        } else {
                                            format!("made by `{made}`")
                                        }
                                    ),
                                    at,
                                )
                                .with_code("W0201"),
                            );
                        }
                    }
                }
            }
        }
    }
    // The registry, once per distinct name (a name that broke the convention is not judged).
    if let Some(entries) = &project.registry {
        let mut judged: Vec<&str> = Vec::new();
        for (n, ok) in groups.iter().zip(&matched_ok) {
            if !ok || judged.contains(&n.name) {
                continue;
            }
            judged.push(n.name);
            // The first site over every group of this name.
            let first = groups
                .iter()
                .filter(|g| g.name == n.name)
                .map(|g| g.first)
                .min_by_key(|s| (s.literal.start, s.literal.end))
                .unwrap_or(n.first);
            let site = site_identity(program, Some(project), first);
            match judge(
                entries,
                conv,
                n.name,
                &site,
                &format!("datum names rebind <path> {}", n.name),
            ) {
                Registered::Yes => {}
                Registered::New => diags.push(
                    Diagnostic::warning(
                        format!(
                            "the name `{}` is not in the project's name registry `{}` yet{} — \
                             record it with `datum names register <path>`",
                            n.name,
                            project.registry_path.display(),
                            if project.registry_exists {
                                ""
                            } else {
                                " (no such file)"
                            }
                        ),
                        first.literal,
                    )
                    .with_code("W0200"),
                ),
                Registered::Conflict(msg, at) => diags.push(
                    Diagnostic::error(msg, first.literal)
                        .with_code("E0208")
                        .with_label(Label::new(at, "the registry entry")),
                ),
            }
        }
    }
    diags
}

/// The `E0209` refusal of a writing command: every unregistered name (`W0200`) of a
/// compile, as one error each, or empty when there is none.
pub fn unregistered_refusals(diags: &[Diagnostic]) -> Vec<Diagnostic> {
    diags
        .iter()
        .filter(|d| d.code.as_deref() == Some("W0200"))
        .map(|d| {
            Diagnostic::error(
                "an unregistered part name reaches no file: record it first with `datum names \
                 register <path>` (the project's registry keeps every name ever given)",
                d.span,
            )
            .with_code("E0209")
        })
        .collect()
}

/// The registry entries of `names` that are not registered yet (`New` by [`judge`]); an
/// `Err` with the first conflict when one is not registrable.
pub fn entries_to_register(
    entries: &[Entry],
    conv: Option<&Convention>,
    names: &[NamedPart],
) -> Result<Vec<Entry>, String> {
    let mut out: Vec<Entry> = Vec::new();
    let mut all: Vec<Entry> = entries.to_vec();
    let mut by_name: BTreeMap<&str, &NamedPart> = BTreeMap::new();
    for n in names {
        by_name.entry(n.name.as_str()).or_insert(n);
    }
    for n in by_name.values() {
        match judge(&all, conv, &n.name, &n.site, "datum names rebind") {
            Registered::Yes => {}
            Registered::New => {
                let e = Entry {
                    name: n.name.clone(),
                    part: n.site.clone(),
                    active: true,
                    renamed_to: None,
                    note: None,
                    span: Span::new(0, 0),
                };
                all.push(e.clone());
                out.push(e);
            }
            Registered::Conflict(msg, _) => return Err(msg),
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    const PROJECT: &str = r#"
[project]
name = "Roboter"

[naming]
pattern = "{rang}-{gruppe}-{verfahren}-{person}{nummer}_{beschreibung}"
key = ["person", "nummer"]

[field.rang]
title = "Rang"
choices = [
  { code = "0", meaning = "System", kind = "assembly" },
  { code = "1", meaning = "Subsystem", kind = "assembly" },
  { code = "3", meaning = "Einzelteil", kind = "part" },
]

[field.gruppe]
title = "Gruppe"
choices = ["EX", "BS", "SK"]

[field.verfahren]
title = "Fertigungsverfahren"
choices = [
  { code = "A", meaning = "Additiv", processes = ["fdm", "sla"] },
  { code = "D", meaning = "Divers" },
]

[field.person]
title = "Person"
choices = ["1", "2", "9"]

[field.nummer]
title = "Laufnummer"
digits = 3

[field.beschreibung]
title = "Beschreibung"
text = true
"#;

    fn conv() -> Convention {
        let (spec, d) = parse_project(PROJECT, 0);
        assert!(d.is_empty(), "{d:?}");
        spec.unwrap().convention.unwrap()
    }

    #[test]
    fn plain_names() {
        assert!(check_plain("3-BS-A-2001_Kopf").is_ok());
        assert!(check_plain("kopf").is_ok());
        assert!(check_plain("").is_err());
        assert!(check_plain("Fadenführung").unwrap_err().contains("ue"));
        assert!(check_plain("a b").unwrap_err().contains("`_`"));
        assert!(check_plain("-x").is_err());
        assert!(check_plain("con").is_err());
        assert!(check_plain(&"a".repeat(MAX_NAME + 1)).is_err());
    }

    #[test]
    fn a_name_is_matched_field_by_field() {
        let c = conv();
        let m = c.matches("3-BS-A-2001_Kopf").unwrap();
        assert_eq!(m.fields[1], 2..4);
        assert_eq!(c.key_of("3-BS-A-2001_Kopf"), "2|001");
        let e = c.matches("3-XX-A-2001_Kopf").unwrap_err();
        assert_eq!(e.at, 2..4);
        assert!(
            e.message
                .contains("field `Gruppe` must be one of `EX`, `BS`, `SK`; found `XX`"),
            "{}",
            e.message
        );
        let e = c.matches("3-BS-A-5001_Kopf").unwrap_err();
        assert!(e.message.contains("field `Person`"), "{}", e.message);
        let e = c.matches("3-BS-A-20x1_Kopf").unwrap_err();
        assert!(e.message.contains("3 digits; found `0x1`"), "{}", e.message);
        let e = c.matches("3-BS-A-2001-Kopf").unwrap_err();
        assert!(
            e.message.contains("expected `_` after `Laufnummer`"),
            "{}",
            e.message
        );
        let e = c.matches("3-BS-A-2001_").unwrap_err();
        assert!(e.message.contains("1 to"), "{}", e.message);
        let e = c.matches("3-BS-A-2001_Ko-pf").unwrap_err();
        assert!(e.message.contains("found `-`"), "{}", e.message);
        assert!(c
            .matches("4-BS-A-2001_Kopf")
            .unwrap_err()
            .message
            .contains("`0` System"));
    }

    #[test]
    fn schema_errors_are_located() {
        let bad = |t: &str| -> Vec<String> {
            let (s, d) = parse_project(t, 0);
            assert!(s.is_none());
            d.iter()
                .map(|d| format!("{} {}", d.code.clone().unwrap_or_default(), d.message))
                .collect()
        };
        assert!(bad("[naming\n")[0].starts_with("E0204"));
        let e = bad("[naming]\npattern = \"{a}-{b}\"\n[field.a]\ndigits = 2\n");
        assert!(e[0].contains("no [field.b]"), "{e:?}");
        let e = bad("[naming]\npattern = \"{a}\"\n[field.a]\ndigit = 2\n");
        assert!(e.iter().any(|m| m.contains("unknown key `digit`")), "{e:?}");
        let e =
            bad("[naming]\npattern = \"{a}{b}\"\n[field.a]\ntext = true\n[field.b]\ndigits = 1\n");
        assert!(
            e.iter().any(|m| m.contains("must be the last piece")),
            "{e:?}"
        );
        let e = bad("[naming]\npattern = \"{a}\"\n[field.a]\nchoices = [\"A\", \"AB\"]\n");
        assert!(e.iter().any(|m| m.contains("prefix-free")), "{e:?}");
        let e = bad("[naming]\npattern = \"{a}\"\n[field.a]\nchoices = [{ code = \"A\", processes = [\"print\"] }]\n");
        assert!(
            e.iter().any(|m| m.contains("unknown process `print`")),
            "{e:?}"
        );
        let e =
            bad("[naming]\npattern = \"{a} {b}\"\n[field.a]\ndigits = 1\n[field.b]\ndigits = 1\n");
        assert!(e.iter().any(|m| m.contains("separator ` `")), "{e:?}");
        // A span points into the file (here at the unknown key).
        let (_, d) = parse_project("[naming]\npattern = \"{a}\"\n[field.a]\ndigit = 2\n", 100);
        let at = d
            .iter()
            .find(|d| d.message.contains("digit`"))
            .unwrap()
            .span;
        assert_eq!(at, Span::new(100 + 35, 100 + 40));
    }

    #[test]
    fn the_registry_round_trips_and_judges_by_key() {
        let entries = vec![
            Entry {
                name: "3-BS-A-2001_Kopf".into(),
                part: "lib/m.datum:kopf_t:teil".into(),
                active: true,
                renamed_to: None,
                note: None,
                span: Span::new(0, 0),
            },
            Entry {
                name: "3-BS-A-2002_Alt".into(),
                part: "lib/m.datum:alt:teil".into(),
                active: false,
                renamed_to: None,
                note: Some("weg \"alt\"".into()),
                span: Span::new(0, 0),
            },
        ];
        let text = write_registry(&entries);
        let (back, d) = parse_registry(&text, 0);
        assert!(d.is_empty(), "{d:?}");
        let back = back.unwrap();
        assert_eq!(back.len(), 2);
        assert_eq!(back[1].note.as_deref(), Some("weg \"alt\""));
        assert_eq!(write_registry(&back), text);
        let c = conv();
        let j = |n: &str, s: &str| judge(&back, Some(&c), n, s, "rebind");
        assert_eq!(
            j("3-BS-A-2001_Kopf", "lib/m.datum:kopf_t:teil"),
            Registered::Yes
        );
        assert!(
            matches!(j("3-BS-A-2001_Kopf", "x:y:z"), Registered::Conflict(m, _) if m.contains("rebind"))
        );
        assert!(
            matches!(j("3-BS-D-2001_Kopfplatte", "x:y:z"), Registered::Conflict(m, _) if m.contains("belongs to `3-BS-A-2001_Kopf`"))
        );
        assert!(
            matches!(j("3-BS-A-2002_Neu", "x:y:z"), Registered::Conflict(m, _) if m.contains("retired"))
        );
        assert!(
            matches!(j("3-BS-A-2002_Alt", "lib/m.datum:alt:teil"), Registered::Conflict(m, _) if m.contains("retired"))
        );
        assert_eq!(j("3-BS-A-2003_Neu", "x:y:z"), Registered::New);
    }

    fn compiled(src: &str) -> crate::pipeline::CompileResult {
        crate::pipeline::compile(src)
    }

    #[test]
    fn a_list_names_every_element_and_a_rigid_copy_carries_the_name() {
        let r = compiled(
            "fn main() { process fdm; let xs = [box(1mm, 1mm, 1mm), box(1mm, 1mm, 1mm)]; \
             xs.name = \"wuerfel\"; let m = move(xs[0], 5mm, 0mm, 0mm); \
             let s = assembly(m, xs[1]); emit s; }",
        );
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        assert_eq!(d.part_names.len(), 2);
        let root = r.emits[0].shape.unwrap();
        let members = crate::assembly::leaf_members(&d, root);
        assert!(members.iter().all(|&m| d.part_name(m) == Some("wuerfel")));
        assert_eq!(d.part_name(root), None);
        let parts = parts_list(&d, &[root]);
        assert_eq!(parts.len(), 1);
        assert_eq!((parts[0].qty, parts[0].name.as_str()), (2, "wuerfel"));
    }

    #[test]
    fn copies_named_in_their_builder_are_one_part_and_differing_ones_are_refused() {
        let ok = compiled(
            "fn p() -> Solid { let t = box(1mm, 1mm, 1mm); t.name = \"p\"; return t; } \
             fn main() { process fdm; emit assembly(p(), p()); }",
        );
        assert!(ok.accepted(), "{:?}", ok.diagnostics);
        // A print orientation makes the copies distinct: one name for two parts is E0203.
        let bad = compiled(
            "fn p() -> Solid { let t = box(1mm, 1mm, 1mm); t.name = \"p\"; return t; } \
             fn main() { process fdm; let a = p(); let b = p(); b.print_up = (0, 0, -1); \
             emit assembly(a, b); }",
        );
        let codes: Vec<String> = bad
            .diagnostics
            .iter()
            .filter_map(|d| d.code.clone())
            .collect();
        assert_eq!(codes, ["E0203"], "{:?}", bad.diagnostics);
        // Two names for one geometry through two bindings: E0202 at evaluation.
        let twice = compiled(
            "fn main() { process fdm; let a = box(1mm, 1mm, 1mm); a.name = \"x\"; \
             a.name = \"y\"; emit a; }",
        );
        assert!(twice
            .diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0202")));
        // The same name again is fine.
        let same = compiled(
            "fn main() { process fdm; let a = box(1mm, 1mm, 1mm); a.name = \"x\"; \
             a.name = \"x\"; emit a; }",
        );
        assert!(same.accepted(), "{:?}", same.diagnostics);
    }

    #[test]
    fn named_parts_report_their_naming_site() {
        let r = compiled(
            "fn p() -> Solid { let t = box(1mm, 1mm, 1mm); t.name = \"p\"; return t; } \
             fn main() { process fdm; let g = assembly(p(), p()); g.name = \"g\"; emit g; }",
        );
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        let n = named_parts(&d, &r.program, None);
        let got: Vec<(&str, &str, bool, usize)> = n
            .iter()
            .map(|n| (n.name.as_str(), n.site.as_str(), n.assembly, n.copies))
            .collect();
        assert_eq!(got, [("g", "?:main:g", true, 1), ("p", "?:p:t", false, 2)]);
    }

    #[test]
    fn registry_errors() {
        let (e, d) = parse_registry("[[name]]\nname = \"a\"\nstatus = \"active\"\n", 0);
        assert!(e.is_none());
        assert!(d[0].message.contains("needs `part`"), "{d:?}");
        let (_, d) = parse_registry(
            "[[name]]\nname = \"a\"\npart = \"p\"\nstatus = \"gone\"\n",
            0,
        );
        assert!(d[0].message.contains("\"active\" or \"retired\""), "{d:?}");
        let (_, d) = parse_registry(
            "[[name]]\nname = \"a\"\npart = \"p\"\nstatus = \"active\"\n[[name]]\nname = \"a\"\npart = \"q\"\nstatus = \"active\"\n",
            0,
        );
        assert!(d[0].message.contains("listed twice"), "{d:?}");
    }
}
