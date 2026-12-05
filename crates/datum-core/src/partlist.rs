//! The PART LIST of a project (LANGUAGE.md §7.5, `datum names csv`): one row per registered
//! name of the registry `datum-names.toml`, its columns laid out by the project file's
//! `[partlist]` section so a team can match its own spreadsheet.
//!
//! ```toml
//! [partlist]
//! columns = [
//!   { title = "Nr", value = "{number}" },        # the convention's key fields (the number)
//!   { title = "Rang", value = "{rang}" },        # a convention field
//!   { title = "Status", value = "{status}" },    # `status.active` / `status.retired`
//!   { title = "Dateiname", value = "{name}" },
//!   { title = "Rev" },                           # no value: always empty
//!   { title = "Datum", value = "{date}" },       # the day the name was registered
//! ]
//! status = { active = "A", retired = "V" }
//! date_format = "dd.mm.yyyy"                     # default `yyyy-mm-dd`
//! ```
//!
//! Placeholders: the convention's field ids and `{name}`, `{number}`, `{status}`, `{date}`,
//! `{retired_date}`, `{note}`, `{renamed_to}`, `{part}` (the naming site), `{creator}`
//! (`[partlist.creator]`: a field's code → a person's name). Literal text around them is
//! kept (a constant column is a value without placeholders). Errors in the section are
//! `E0965` with a caret into the file. The CSV is for a German Excel: `;`-separated (the
//! `separator` key), UTF-8 with a BOM, CRLF line ends, a field quoted only when needed.
//!
//! Nothing here reads a clock: a missing date is an empty cell (`W0966`), never invented.

use std::collections::BTreeMap;

use crate::diag::Diagnostic;
use crate::naming::{get, Convention, Entry, Reader, Tv};
use crate::span::Span;

/// The built-in placeholders (beside the convention's field ids).
pub const BUILTINS: &[&str] = &[
    "name",
    "number",
    "status",
    "date",
    "retired_date",
    "note",
    "renamed_to",
    "part",
    "creator",
];

/// One piece of a column's value template.
#[derive(Clone, Debug, PartialEq)]
pub enum Slot {
    Lit(String),
    /// A convention field, by index into [`Convention::fields`].
    Field(usize),
    Name,
    Number,
    Status,
    Date,
    RetiredDate,
    Note,
    RenamedTo,
    Part,
    Creator,
}

/// One column of the part list.
#[derive(Clone, Debug, PartialEq)]
pub struct Column {
    pub title: String,
    pub value: Vec<Slot>,
}

/// One piece of a date format.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DatePiece {
    Year,
    Month,
    Day,
    Lit(char),
}

/// `[partlist.creator]`: the field whose code says who made the part, and the names.
#[derive(Clone, Debug, PartialEq)]
pub struct Creator {
    pub field: usize,
    pub names: BTreeMap<String, String>,
}

/// A parsed `[partlist]` section.
#[derive(Clone, Debug, PartialEq)]
pub struct PartList {
    pub columns: Vec<Column>,
    /// The `{status}` of an active / a retired name.
    pub active: String,
    pub retired: String,
    pub date_format: Vec<DatePiece>,
    pub separator: char,
    pub creator: Option<Creator>,
}

fn iso_format() -> Vec<DatePiece> {
    vec![
        DatePiece::Year,
        DatePiece::Lit('-'),
        DatePiece::Month,
        DatePiece::Lit('-'),
        DatePiece::Day,
    ]
}

impl PartList {
    /// The layout without a `[partlist]` section: the name, each convention field (by its
    /// title), the status and the registration date (ISO).
    pub fn default_for(conv: Option<&Convention>) -> PartList {
        let mut columns = vec![Column {
            title: "Name".into(),
            value: vec![Slot::Name],
        }];
        if let Some(c) = conv {
            for (i, f) in c.fields.iter().enumerate() {
                columns.push(Column {
                    title: f.title.clone(),
                    value: vec![Slot::Field(i)],
                });
            }
        }
        columns.push(Column {
            title: "Status".into(),
            value: vec![Slot::Status],
        });
        columns.push(Column {
            title: "Registered".into(),
            value: vec![Slot::Date],
        });
        PartList {
            columns,
            active: "active".into(),
            retired: "retired".into(),
            date_format: iso_format(),
            separator: ';',
            creator: None,
        }
    }

    fn uses(&self, f: impl Fn(&Slot) -> bool) -> bool {
        self.columns.iter().any(|c| c.value.iter().any(&f))
    }
}

/// `YYYY-MM-DD` (a real calendar day) → `(year, month, day)`.
pub fn parse_iso_date(s: &str) -> Option<(u32, u32, u32)> {
    let b = s.as_bytes();
    if b.len() != 10 || b[4] != b'-' || b[7] != b'-' {
        return None;
    }
    let num = |r: std::ops::Range<usize>| -> Option<u32> {
        let t = s.get(r)?;
        if t.bytes().all(|c| c.is_ascii_digit()) {
            t.parse().ok()
        } else {
            None
        }
    };
    let (y, m, d) = (num(0..4)?, num(5..7)?, num(8..10)?);
    let leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    let days = match m {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 if leap => 29,
        2 => 28,
        _ => return None,
    };
    (1..=days).contains(&d).then_some((y, m, d))
}

/// The civil date (UTC) of a count of days since 1970-01-01, as `YYYY-MM-DD`
/// (H. Hinnant's `civil_from_days`).
pub fn iso_from_days(days: i64) -> String {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    format!("{y:04}-{m:02}-{d:02}")
}

fn format_date(fmt: &[DatePiece], iso: &str) -> String {
    let Some((y, m, d)) = parse_iso_date(iso) else {
        return String::new();
    };
    let mut out = String::new();
    for p in fmt {
        match p {
            DatePiece::Year => out.push_str(&format!("{y:04}")),
            DatePiece::Month => out.push_str(&format!("{m:02}")),
            DatePiece::Day => out.push_str(&format!("{d:02}")),
            DatePiece::Lit(c) => out.push(*c),
        }
    }
    out
}

fn parse_date_format(r: &mut Reader, f: &str, span: Span) -> Option<Vec<DatePiece>> {
    let mut out = Vec::new();
    let mut rest = f;
    while !rest.is_empty() {
        if let Some(t) = rest.strip_prefix("yyyy") {
            out.push(DatePiece::Year);
            rest = t;
        } else if let Some(t) = rest.strip_prefix("mm") {
            out.push(DatePiece::Month);
            rest = t;
        } else if let Some(t) = rest.strip_prefix("dd") {
            out.push(DatePiece::Day);
            rest = t;
        } else {
            let c = rest.chars().next()?;
            if !matches!(c, '.' | '-' | '/' | ' ') {
                r.err(
                    format!(
                        "date_format `{f}`: `{c}` is neither `yyyy`, `mm`, `dd` nor a separator \
                         (`.`, `-`, `/`, a blank)"
                    ),
                    span,
                );
                return None;
            }
            out.push(DatePiece::Lit(c));
            rest = &rest[c.len_utf8()..];
        }
    }
    for (p, w) in [
        (DatePiece::Year, "yyyy"),
        (DatePiece::Month, "mm"),
        (DatePiece::Day, "dd"),
    ] {
        if out.iter().filter(|x| **x == p).count() != 1 {
            r.err(
                format!("date_format `{f}` must hold `{w}` exactly once"),
                span,
            );
            return None;
        }
    }
    Some(out)
}

/// Parse a value template; `None` (reported) when it is broken.
fn parse_value(
    r: &mut Reader,
    t: &str,
    span: Span,
    conv: Option<&Convention>,
    naming_broken: bool,
) -> Option<Vec<Slot>> {
    let mut out = Vec::new();
    let mut rest = t;
    let mut ok = true;
    while !rest.is_empty() {
        if let Some(after) = rest.strip_prefix('{') {
            let Some(end) = after.find('}') else {
                r.err(format!("value `{t}`: a `{{` without its `}}`"), span);
                return None;
            };
            let id = &after[..end];
            let field = conv.and_then(|c| c.fields.iter().position(|f| f.id == id));
            let builtin = match id {
                "name" => Some(Slot::Name),
                "number" => Some(Slot::Number),
                "status" => Some(Slot::Status),
                "date" => Some(Slot::Date),
                "retired_date" => Some(Slot::RetiredDate),
                "note" => Some(Slot::Note),
                "renamed_to" => Some(Slot::RenamedTo),
                "part" => Some(Slot::Part),
                "creator" => Some(Slot::Creator),
                _ => None,
            };
            match (builtin, field) {
                (Some(_), Some(_)) => {
                    r.err(
                        format!(
                            "value `{t}`: `{{{id}}}` is both a built-in placeholder and a field of \
                             the convention — rename the field"
                        ),
                        span,
                    );
                    ok = false;
                }
                (Some(b), None) => out.push(b),
                (None, Some(i)) => out.push(Slot::Field(i)),
                (None, None) => {
                    if !naming_broken {
                        let fields: Vec<String> = conv
                            .map(|c| c.fields.iter().map(|f| format!("`{{{}}}`", f.id)).collect())
                            .unwrap_or_default();
                        let builtins: Vec<String> =
                            BUILTINS.iter().map(|b| format!("`{{{b}}}`")).collect();
                        r.err(
                            format!(
                                "value `{t}`: unknown placeholder `{{{id}}}` (known: {}{}{})",
                                builtins.join(", "),
                                if fields.is_empty() { "" } else { ", fields " },
                                fields.join(", ")
                            ),
                            span,
                        );
                    }
                    ok = false;
                }
            }
            rest = &after[end + 1..];
        } else {
            let end = rest.find('{').unwrap_or(rest.len());
            let lit = &rest[..end];
            if lit.contains('}') {
                r.err(format!("value `{t}`: a `}}` without its `{{`"), span);
                return None;
            }
            out.push(Slot::Lit(lit.to_string()));
            rest = &rest[end..];
        }
    }
    ok.then_some(out)
}

/// Parse `[partlist]` (errors `E0965` into `r`). `None` when it is broken.
pub(crate) fn parse(
    r: &mut Reader,
    v: &Tv,
    vs: Span,
    ks: Span,
    conv: Option<&Convention>,
    naming_broken: bool,
) -> Option<PartList> {
    let Tv::Table(t) = v else {
        r.err(
            format!("[partlist] must be a table, found {}", v.kind()),
            vs,
        );
        return None;
    };
    let before = r.diags.len();
    r.only(
        t,
        &["columns", "status", "date_format", "separator", "creator"],
        "[partlist]",
    );
    let mut pl = PartList::default_for(None);
    pl.columns.clear();
    if let Some((_, _, v, vs)) = get(t, "creator") {
        match v {
            Tv::Table(ct) => {
                r.only(ct, &["field", "names"], "[partlist.creator]");
                let field = match get(ct, "field") {
                    None => {
                        r.err("[partlist.creator] needs `field` (e.g. `\"person\"`)", *vs);
                        None
                    }
                    Some((_, _, fv, fs)) => r.str_of(fv, *fs, "[partlist.creator] field").and_then(
                        |id| match conv.and_then(|c| c.fields.iter().position(|f| f.id == id)) {
                            Some(i) => Some(i),
                            None => {
                                if !naming_broken {
                                    r.err(
                                        format!("[partlist.creator] field: no field `{id}` in the convention"),
                                        *fs,
                                    );
                                }
                                None
                            }
                        },
                    ),
                };
                let mut names = BTreeMap::new();
                if let Some((_, _, nv, ns)) = get(ct, "names") {
                    match nv {
                        Tv::Table(nt) => {
                            for (code, cks, x, xs) in nt {
                                if let (Some(c), Some(i)) = (conv, field) {
                                    if let crate::naming::Rule::Choice(cs) = &c.fields[i].rule {
                                        if !cs.iter().any(|ch| &ch.code == code) {
                                            r.err(
                                                format!(
                                                    "[partlist.creator] names: `{code}` is no code of the field `{}`",
                                                    c.fields[i].id
                                                ),
                                                *cks,
                                            );
                                        }
                                    }
                                }
                                if let Some(n) = r.str_of(x, *xs, "a creator name") {
                                    names.insert(code.clone(), n);
                                }
                            }
                        }
                        other => r.err(
                            format!(
                                "[partlist.creator] names must be a table (code = \"name\"), found {}",
                                other.kind()
                            ),
                            *ns,
                        ),
                    }
                }
                if let Some(field) = field {
                    pl.creator = Some(Creator { field, names });
                }
            }
            other => r.err(
                format!("[partlist.creator] must be a table, found {}", other.kind()),
                *vs,
            ),
        }
    }
    match get(t, "columns") {
        None => r.err(
            "[partlist] needs `columns` (e.g. `[{ title = \"Nr\", value = \"{number}\" }]`)",
            ks,
        ),
        Some((_, _, Tv::Arr(xs), cs)) => {
            if xs.is_empty() {
                r.err("[partlist] columns must not be empty", *cs);
            }
            for (x, xs) in xs {
                let Tv::Table(ct) = x else {
                    r.err(
                        format!(
                            "a column must be a table `{{ title = \"…\", value = \"…\" }}`, found {}",
                            x.kind()
                        ),
                        *xs,
                    );
                    continue;
                };
                r.only(ct, &["title", "value"], "a [partlist] column");
                let title = match get(ct, "title") {
                    Some((_, _, tv, ts)) => r.str_of(tv, *ts, "a column's title"),
                    None => {
                        r.err("a column needs a `title`", *xs);
                        None
                    }
                };
                let value = match get(ct, "value") {
                    None => Some(Vec::new()),
                    Some((_, _, vv, vs)) => r
                        .str_of(vv, *vs, "a column's value")
                        .and_then(|s| parse_value(r, &s, *vs, conv, naming_broken)),
                };
                if let (Some(title), Some(value)) = (title, value) {
                    if value.contains(&Slot::Creator) && get(t, "creator").is_none() {
                        let vs = get(ct, "value").map(|e| e.3).unwrap_or(*xs);
                        r.err(
                            "`{creator}` needs a [partlist.creator] section (field and names)",
                            vs,
                        );
                    }
                    pl.columns.push(Column { title, value });
                }
            }
        }
        Some((_, _, other, cs)) => r.err(
            format!(
                "[partlist] columns must be an array of tables, found {}",
                other.kind()
            ),
            *cs,
        ),
    }
    if let Some((_, _, v, vs)) = get(t, "status") {
        match v {
            Tv::Table(st) => {
                r.only(st, &["active", "retired"], "[partlist] status");
                if let Some((_, _, x, xs)) = get(st, "active") {
                    if let Some(s) = r.str_of(x, *xs, "status.active") {
                        pl.active = s;
                    }
                }
                if let Some((_, _, x, xs)) = get(st, "retired") {
                    if let Some(s) = r.str_of(x, *xs, "status.retired") {
                        pl.retired = s;
                    }
                }
            }
            other => r.err(
                format!(
                    "[partlist] status must be a table `{{ active = \"A\", retired = \"V\" }}`, found {}",
                    other.kind()
                ),
                *vs,
            ),
        }
    }
    if let Some((_, _, v, vs)) = get(t, "date_format") {
        if let Some(f) = r.str_of(v, *vs, "[partlist] date_format") {
            if let Some(p) = parse_date_format(r, &f, *vs) {
                pl.date_format = p;
            }
        }
    }
    if let Some((_, _, v, vs)) = get(t, "separator") {
        if let Some(s) = r.str_of(v, *vs, "[partlist] separator") {
            match s.as_str() {
                ";" => pl.separator = ';',
                "," => pl.separator = ',',
                "\t" => pl.separator = '\t',
                _ => r.err(
                    format!("[partlist] separator must be \";\", \",\" or \"\\t\", found \"{s}\""),
                    *vs,
                ),
            }
        }
    }
    (r.diags.len() == before && !naming_broken).then_some(pl)
}

/// The part list's header and rows.
#[derive(Clone, Debug, PartialEq)]
pub struct Sheet {
    pub header: Vec<String>,
    pub rows: Vec<Vec<String>>,
}

/// The rows of the registry `entries` (active ones; retired too with `include_retired`),
/// sorted by the number (the convention's key), then the name. Warnings: `W0965` a name
/// that does not follow the convention (its field cells are empty), `W0966` a row without
/// a registration date while a column shows it (the cell is empty).
pub fn sheet(
    pl: &PartList,
    conv: Option<&Convention>,
    entries: &[Entry],
    include_retired: bool,
) -> (Sheet, Vec<Diagnostic>) {
    let mut diags = Vec::new();
    let mut picked: Vec<(String, &Entry)> = entries
        .iter()
        .filter(|e| e.active || include_retired)
        .map(|e| (conv.map(|c| c.key_of(&e.name)).unwrap_or_default(), e))
        .collect();
    picked.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.name.cmp(&b.1.name)));
    let uses_fields = pl.uses(|s| matches!(s, Slot::Field(_) | Slot::Number | Slot::Creator));
    let uses_date = pl.uses(|s| *s == Slot::Date);
    let mut rows = Vec::new();
    for (_, e) in picked {
        let matched = conv.map(|c| c.matches(&e.name));
        if uses_fields {
            if let (Some(c), Some(Err(m))) = (conv, &matched) {
                diags.push(
                    Diagnostic::warning(
                        format!(
                            "`{}` does not follow the convention `{}` ({}): its field cells are empty",
                            e.name, c.pattern, m.message
                        ),
                        e.span,
                    )
                    .with_code("W0965"),
                );
            }
        }
        if uses_date && e.registered_on.is_none() {
            diags.push(
                Diagnostic::warning(
                    format!(
                        "`{}` has no `registered_on` date in the registry: its date cell is empty \
                         (`datum names backfill` records a known date)",
                        e.name
                    ),
                    e.span,
                )
                .with_code("W0966"),
            );
        }
        let field = |i: usize| -> String {
            match &matched {
                Some(Ok(m)) => e.name.get(m.fields[i].clone()).unwrap_or("").to_string(),
                _ => String::new(),
            }
        };
        let number = || -> String {
            match (conv, &matched) {
                (Some(c), Some(Ok(_))) => match &c.key {
                    Some(k) => k.iter().map(|&i| field(i)).collect(),
                    None => e.name.clone(),
                },
                (None, _) => e.name.clone(),
                _ => String::new(),
            }
        };
        let row = pl
            .columns
            .iter()
            .map(|col| {
                col.value
                    .iter()
                    .map(|s| match s {
                        Slot::Lit(l) => l.clone(),
                        Slot::Field(i) => field(*i),
                        Slot::Name => e.name.clone(),
                        Slot::Number => number(),
                        Slot::Status => {
                            if e.active {
                                pl.active.clone()
                            } else {
                                pl.retired.clone()
                            }
                        }
                        Slot::Date => e
                            .registered_on
                            .as_deref()
                            .map(|d| format_date(&pl.date_format, d))
                            .unwrap_or_default(),
                        Slot::RetiredDate => e
                            .retired_on
                            .as_deref()
                            .map(|d| format_date(&pl.date_format, d))
                            .unwrap_or_default(),
                        Slot::Note => e.note.clone().unwrap_or_default(),
                        Slot::RenamedTo => e.renamed_to.clone().unwrap_or_default(),
                        Slot::Part => e.part.clone(),
                        Slot::Creator => pl
                            .creator
                            .as_ref()
                            .and_then(|c| c.names.get(&field(c.field)).cloned())
                            .unwrap_or_default(),
                    })
                    .collect::<String>()
            })
            .collect();
        rows.push(row);
    }
    (
        Sheet {
            header: pl.columns.iter().map(|c| c.title.clone()).collect(),
            rows,
        },
        diags,
    )
}

/// One CSV field: quoted (quotes doubled) only when it holds the separator, a quote, a
/// line break or a blank at either end.
fn csv_field(s: &str, sep: char) -> String {
    let needs = s.contains(sep)
        || s.contains('"')
        || s.contains('\n')
        || s.contains('\r')
        || s.starts_with(' ')
        || s.ends_with(' ');
    if needs {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_string()
    }
}

/// The CSV text of a sheet: a UTF-8 BOM (Excel then reads umlauts right), the header and
/// every row, each line ended by CRLF.
pub fn to_csv(sheet: &Sheet, sep: char) -> String {
    let mut out = String::from('\u{feff}');
    for line in std::iter::once(&sheet.header).chain(&sheet.rows) {
        let cells: Vec<String> = line.iter().map(|c| csv_field(c, sep)).collect();
        out.push_str(&cells.join(&sep.to_string()));
        out.push_str("\r\n");
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::naming::parse_project;

    const CONV: &str = r#"
[naming]
pattern = "{rang}-{gruppe}-{verfahren}-{person}{nummer}_{beschreibung}"
key = ["person", "nummer"]

[field.rang]
choices = [{ code = "1", kind = "assembly" }, { code = "3", kind = "part" }]

[field.gruppe]
choices = ["EX", "BS"]

[field.verfahren]
choices = ["A", "D"]

[field.person]
choices = ["1", "2"]

[field.nummer]
digits = 3

[field.beschreibung]
text = true
"#;

    const SHEET: &str = r#"
[partlist]
columns = [
  { title = "Nr", value = "{number}" },
  { title = "Rang", value = "{rang}" },
  { title = "Status", value = "{status}" },
  { title = "Beschreibung", value = "{beschreibung}" },
  { title = "Dateiname", value = "{name}" },
  { title = "Rev" },
  { title = "Ersteller", value = "{creator}" },
  { title = "Datum", value = "{date}" },
  { title = "Bemerkung", value = "{note}" },
  { title = "Quelle", value = "datum" },
]
status = { active = "A", retired = "V" }
date_format = "dd.mm.yyyy"

[partlist.creator]
field = "person"
names = { "2" = "Mueller" }
"#;

    fn entry(name: &str, active: bool, date: Option<&str>, note: Option<&str>) -> Entry {
        Entry {
            name: name.into(),
            part: format!("m.datum:main:{name}"),
            active,
            renamed_to: None,
            note: note.map(Into::into),
            registered_on: date.map(Into::into),
            retired_on: None,
            span: Span::new(0, 0),
        }
    }

    fn errors(extra: &str) -> Vec<(String, String)> {
        let (_, d) = parse_project(&format!("{CONV}{extra}"), 0);
        d.iter()
            .map(|d| (d.code.clone().unwrap_or_default(), d.message.clone()))
            .collect()
    }

    fn spec_of(extra: &str) -> (PartList, Convention) {
        let (spec, d) = parse_project(&format!("{CONV}{extra}"), 0);
        assert!(d.is_empty(), "{d:?}");
        let spec = spec.expect("spec");
        let conv = spec.convention.expect("convention");
        let pl = spec
            .partlist
            .unwrap_or_else(|| PartList::default_for(Some(&conv)));
        (pl, conv)
    }

    #[test]
    fn the_columns_map_fields_status_dates_and_constants() {
        let (pl, conv) = spec_of(SHEET);
        let entries = vec![
            entry(
                "3-BS-A-2002_Deckel",
                true,
                Some("2026-12-03"),
                Some("a; \"b\""),
            ),
            entry("1-BS-D-2000_Kiste", true, Some("2026-12-04"), None),
            entry("3-BS-A-1001_Alt", false, Some("2026-11-14"), None),
            entry("3-BS-A-2003_Ohne", true, None, None),
        ];
        let (s, diags) = sheet(&pl, Some(&conv), &entries, false);
        // Active only, sorted by the number.
        assert_eq!(
            s.rows,
            vec![
                vec![
                    "2000",
                    "1",
                    "A",
                    "Kiste",
                    "1-BS-D-2000_Kiste",
                    "",
                    "Mueller",
                    "04.12.2026",
                    "",
                    "datum"
                ],
                vec![
                    "2002",
                    "3",
                    "A",
                    "Deckel",
                    "3-BS-A-2002_Deckel",
                    "",
                    "Mueller",
                    "03.12.2026",
                    "a; \"b\"",
                    "datum"
                ],
                vec![
                    "2003",
                    "3",
                    "A",
                    "Ohne",
                    "3-BS-A-2003_Ohne",
                    "",
                    "Mueller",
                    "",
                    "",
                    "datum"
                ],
            ]
        );
        // The missing date is an empty cell and a warning, never invented.
        let codes: Vec<_> = diags.iter().filter_map(|d| d.code.as_deref()).collect();
        assert_eq!(codes, ["W0966"]);
        // With retired: their own status; person 1 has no creator name.
        let (s, _) = sheet(&pl, Some(&conv), &entries, true);
        assert_eq!(s.rows.len(), 4);
        assert_eq!(s.rows[0][..4], ["1001", "3", "V", "Alt"]);
        assert_eq!(s.rows[0][6], "");
        assert_eq!(s.header[0], "Nr");
    }

    #[test]
    fn the_csv_is_for_a_german_excel() {
        let s = Sheet {
            header: vec!["Nr".into(), "Bemerkung".into()],
            rows: vec![
                vec!["1001".into(), "Größe; neu".into()],
                vec!["1002".into(), "sagt \"x\"".into()],
                vec!["1003".into(), " rand".into()],
                vec!["1004".into(), "zwei\nZeilen".into()],
                vec!["1005".into(), "".into()],
            ],
        };
        let csv = to_csv(&s, ';');
        assert_eq!(
            csv,
            "\u{feff}Nr;Bemerkung\r\n1001;\"Größe; neu\"\r\n1002;\"sagt \"\"x\"\"\"\r\n\
             1003;\" rand\"\r\n1004;\"zwei\nZeilen\"\r\n1005;\r\n"
        );
        assert!(csv.as_bytes().starts_with(&[0xef, 0xbb, 0xbf]));
        // Another separator: `;` needs no quotes then.
        assert!(to_csv(&s, ',').contains("\r\n1001,Größe; neu\r\n"));
    }

    #[test]
    fn a_name_off_the_convention_leaves_its_field_cells_empty() {
        let (pl, conv) = spec_of(SHEET);
        let entries = vec![entry("frei", true, Some("2026-12-03"), None)];
        let (s, diags) = sheet(&pl, Some(&conv), &entries, false);
        assert_eq!(s.rows[0][..5], ["", "", "A", "", "frei"]);
        assert_eq!(diags[0].code.as_deref(), Some("W0965"));
    }

    #[test]
    fn without_a_section_the_default_layout_is_used() {
        let (pl, conv) = spec_of("");
        let (s, _) = sheet(
            &pl,
            Some(&conv),
            &[entry("3-BS-A-2002_Deckel", true, Some("2026-12-03"), None)],
            false,
        );
        assert_eq!(
            s.header,
            [
                "Name",
                "rang",
                "gruppe",
                "verfahren",
                "person",
                "nummer",
                "beschreibung",
                "Status",
                "Registered"
            ]
        );
        assert_eq!(s.rows[0][7..], ["active", "2026-12-03"]);
    }

    #[test]
    fn a_broken_section_is_e0965() {
        for (extra, want) in [
            (
                "[partlist]\nstatus = { active = \"A\" }\n",
                "needs `columns`",
            ),
            (
                "[partlist]\ncolumns = [{ title = \"X\", value = \"{stufe}\" }]\n",
                "unknown placeholder `{stufe}`",
            ),
            (
                "[partlist]\ncolumns = [{ title = \"X\", value = \"{rang\" }]\n",
                "without its",
            ),
            (
                "[partlist]\ncolumns = [{ value = \"{rang}\" }]\n",
                "needs a `title`",
            ),
            (
                "[partlist]\ncolumns = [{ title = \"X\", wert = \"1\" }]\n",
                "unknown key `wert`",
            ),
            (
                "[partlist]\ncolumns = [{ title = \"X\" }]\ndate_format = \"dd.mm.yy\"\n",
                "date_format",
            ),
            (
                "[partlist]\ncolumns = [{ title = \"X\" }]\nseparator = \"|\"\n",
                "separator",
            ),
            (
                "[partlist]\ncolumns = [{ title = \"X\", value = \"{creator}\" }]\n",
                "[partlist.creator]",
            ),
            (
                "[partlist]\ncolumns = [{ title = \"X\" }]\n[partlist.creator]\nfield = \"person\"\n\
                 names = { \"7\" = \"Y\" }\n",
                "no code",
            ),
            (
                "[partlist]\nfarbe = 1\ncolumns = [{ title = \"X\" }]\n",
                "unknown key `farbe`",
            ),
        ] {
            let e = errors(extra);
            assert!(
                !e.is_empty()
                    && e.iter().all(|(c, _)| c == "E0965")
                    && e.iter().any(|(_, m)| m.contains(want)),
                "{extra}: {e:?}"
            );
        }
    }

    #[test]
    fn dates_are_real_calendar_days() {
        assert_eq!(parse_iso_date("2026-12-04"), Some((2026, 12, 4)));
        assert_eq!(parse_iso_date("2024-02-29"), Some((2024, 2, 29)));
        for bad in [
            "2026-02-29",
            "2026-13-01",
            "2026-1-01",
            "26-12-04",
            "2026-12-0x",
            "",
        ] {
            assert_eq!(parse_iso_date(bad), None, "{bad}");
        }
        assert_eq!(iso_from_days(0), "1970-01-01");
        assert_eq!(iso_from_days(20_791), "2026-12-04");
        assert_eq!(iso_from_days(-1), "1969-12-31");
        let de = [
            DatePiece::Day,
            DatePiece::Lit('.'),
            DatePiece::Month,
            DatePiece::Lit('.'),
            DatePiece::Year,
        ];
        assert_eq!(format_date(&de, "2026-11-14"), "14.11.2026");
    }

    #[test]
    fn registry_dates_round_trip_and_a_bad_one_is_e0207() {
        let mut e = entry("3-BS-A-2002_Deckel", false, Some("2026-12-03"), None);
        e.retired_on = Some("2026-12-04".into());
        let text = crate::naming::write_registry(&[e]);
        assert!(
            text.contains("registered_on = \"2026-12-03\"\nretired_on = \"2026-12-04\"\n"),
            "{text}"
        );
        let (back, d) = crate::naming::parse_registry(&text, 0);
        assert!(d.is_empty(), "{d:?}");
        let back = back.expect("entries");
        assert_eq!(back[0].registered_on.as_deref(), Some("2026-12-03"));
        assert_eq!(back[0].retired_on.as_deref(), Some("2026-12-04"));
        let (_, d) = crate::naming::parse_registry(&text.replace("2026-12-03", "3.12.2026"), 0);
        assert_eq!(d[0].code.as_deref(), Some("E0207"));
        assert!(d[0].message.contains("YYYY-MM-DD"), "{}", d[0].message);
    }
}
