//! `docs/ERRORS.md` SYNC (eng-review plan T2, decision D7 / record R5).
//!
//! ERRORS.md is the AI author's repair table: every diagnostic code the compiler can
//! emit must have an entry there, and a code ERRORS.md calls unused must really be
//! unused. This test fails the build on drift:
//!
//! - **(a) emitted but undocumented** — document the code in `docs/ERRORS.md` (the
//!   condition that fires it and the fix);
//! - **(b) emitted but listed as unused** — remove it from the §9 "unused codes" table;
//! - **(c) a stale allow-list entry** — [`MENTIONED_NOT_EMITTED`] names a code its file
//!   no longer mentions; drop the entry;
//! - **(d) documented but never emitted** — a code ERRORS.md documents that nothing
//!   emits and §9 does not list: add it to the §9 table (retired / reserved) or delete
//!   the stale entry. This keeps the repair table from advertising phantom codes.
//!
//! **Emitted** = the code (`E0xxx` / `W0xxx` / `D0xxx` / `N0xxx`) appears inside a string
//! literal of PRODUCTION Rust source: every `.rs` file under `crates/*/src/` (all crates,
//! so a new crate is covered automatically). That is how every code reaches a user:
//! `.with_code("E0100")`, `error_code(msg, span, "E0100")`, a CLI line printed as
//! `"[E0501] Error: …"`, or `coded_err(e, &["E0483"])` lifting a code the C++ shim throws
//! as an `"E0483: …"` prefix. The sources are TOKENIZED with `proc-macro2`, so `//` /
//! `/* */` comments and `///` / `//!` doc comments never count, and every `#[cfg(test)]` /
//! `#[test]` item (the unit-test modules) is skipped structurally; `tests/` directories
//! are never scanned. A production literal that mentions a code WITHOUT emitting it goes
//! in [`MENTIONED_NOT_EMITTED`] with a reason.
//!
//! The NATIVE sources are scanned too: every `.cpp` / `.cc` / `.h` / `.hpp` file under
//! `crates/*/src/` (today the OCCT shim). A code inside one of their string literals
//! (`throw std::runtime_error("E0451: …")`) reaches the user in the kernel's message even
//! when no Rust literal lifts it, so it must be documented as well. A small C/C++ lexer
//! ([`collect_native_codes`]) skips `//` and `/* */` comments and character literals and
//! reads ordinary and raw (`R"d(…)d"`) string literals.
//!
//! **Documented** = the code is named explicitly anywhere in ERRORS.md outside §9 (a
//! heading, a table row or a bullet). A range such as `E0410`–`E0414` documents only the
//! two codes it spells out.
//!
//! **Unused** = a code, or an expanded range, in the FIRST COLUMN of the table in the
//! ERRORS.md section whose `## ` heading contains `Non-codes and gaps` (§9). Prose in
//! that section is neither documentation nor the unused list.
//!
//! **Function names.** Where the prose names a function of the geometry lowering
//! (`lower_…`), that function must exist: [`errors_doc_sync_names_only_existing_lowering_functions`].
//!
//! Run it with `cargo test -p datum-core errors_doc_sync`.

use proc_macro2::{Delimiter, TokenStream, TokenTree};
use regex::Regex;
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::str::FromStr;

/// Production string literals that mention a code WITHOUT emitting it:
/// `(code, file relative to the workspace root, why)`. Only that file's mentions are
/// discounted. Comments, doc comments and test code are excluded structurally and need
/// no entry.
const MENTIONED_NOT_EMITTED: &[(&str, &str, &str)] = &[];

/// The heading fragment that identifies ERRORS.md's unused-codes section (§9).
const GAPS_HEADING: &str = "Non-codes and gaps";

fn code_re() -> Regex {
    Regex::new(r"\b[EWDN]0[0-9]{3}\b").expect("code regex")
}

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .expect("canonicalize the workspace root")
}

/// Every `.rs` file under `crates/*/src/`, recursively, sorted.
fn production_sources(root: &Path) -> Vec<PathBuf> {
    let out = sources_with(root, &["rs"]);
    assert!(
        !out.is_empty(),
        "no production sources found under crates/*/src"
    );
    out
}

/// Every C/C++ file under `crates/*/src/`, recursively, sorted.
fn native_sources(root: &Path) -> Vec<PathBuf> {
    sources_with(root, &["cpp", "cc", "h", "hpp"])
}

/// Every file with one of `exts` under `crates/*/src/`, recursively, sorted.
fn sources_with(root: &Path, exts: &[&str]) -> Vec<PathBuf> {
    fn walk(dir: &Path, exts: &[&str], out: &mut Vec<PathBuf>) {
        let mut entries: Vec<PathBuf> = std::fs::read_dir(dir)
            .unwrap_or_else(|e| panic!("cannot read {}: {e}", dir.display()))
            .map(|e| e.expect("read a directory entry").path())
            .collect();
        entries.sort();
        for p in entries {
            if p.is_dir() {
                walk(&p, exts, out);
            } else if p
                .extension()
                .and_then(|e| e.to_str())
                .is_some_and(|e| exts.contains(&e))
            {
                out.push(p);
            }
        }
    }
    let mut out = Vec::new();
    let crates = root.join("crates");
    let mut crate_dirs: Vec<PathBuf> = std::fs::read_dir(&crates)
        .expect("read crates/")
        .map(|e| e.expect("read a crates/ entry").path())
        .collect();
    crate_dirs.sort();
    for krate in crate_dirs {
        let src = krate.join("src");
        if src.is_dir() {
            walk(&src, exts, &mut out);
        }
    }
    out
}

/// What an outer/inner attribute means for the scan.
enum Attr {
    /// `#[doc = "…"]` — a `///` / `//!` doc comment: not emitted text.
    Doc,
    /// `#[cfg(test)]` / `#[test]` (or a `cfg(...)` that requires `test`): skip the item.
    TestOnly,
    /// Anything else (`#[arg(help = "…")]`, `#[derive]`, …): scanned like code.
    Other,
}

fn attr_kind(attr: &TokenStream) -> Attr {
    let mut tokens = attr.clone().into_iter();
    match tokens.next() {
        Some(TokenTree::Ident(id)) if id == "doc" => Attr::Doc,
        Some(TokenTree::Ident(id)) if id == "test" => Attr::TestOnly,
        Some(TokenTree::Ident(id)) if id == "cfg" => {
            // `cfg(test)`, `cfg(all(test, …))` — but not `cfg(not(test))`.
            fn idents(ts: TokenStream, out: &mut Vec<String>) {
                for t in ts {
                    match t {
                        TokenTree::Ident(i) => out.push(i.to_string()),
                        TokenTree::Group(g) => idents(g.stream(), out),
                        _ => {}
                    }
                }
            }
            let mut names = Vec::new();
            idents(tokens.collect(), &mut names);
            if names.iter().any(|n| n == "test") && !names.iter().any(|n| n == "not") {
                Attr::TestOnly
            } else {
                Attr::Other
            }
        }
        _ => Attr::Other,
    }
}

/// Index just past the item that starts at `start`: through its first `{ … }` body or
/// its terminating `;`, whichever comes first (stacked attributes are bracket groups and
/// are passed over).
fn skip_item(tokens: &[TokenTree], start: usize) -> usize {
    let mut i = start;
    while i < tokens.len() {
        match &tokens[i] {
            TokenTree::Group(g) if g.delimiter() == Delimiter::Brace => return i + 1,
            TokenTree::Punct(p) if p.as_char() == ';' => return i + 1,
            _ => i += 1,
        }
    }
    i
}

/// One code occurrence in a production string literal.
#[derive(Clone, Debug)]
struct Hit {
    code: String,
    file: String,
    line: usize,
}

/// Collect every code inside a string literal of `stream`, skipping doc comments and
/// test-only items.
fn collect_codes(stream: TokenStream, file: &str, re: &Regex, out: &mut Vec<Hit>) {
    let tokens: Vec<TokenTree> = stream.into_iter().collect();
    let mut i = 0;
    while i < tokens.len() {
        match &tokens[i] {
            TokenTree::Punct(p) if p.as_char() == '#' => {
                let mut j = i + 1;
                if matches!(tokens.get(j), Some(TokenTree::Punct(b)) if b.as_char() == '!') {
                    j += 1;
                }
                match tokens.get(j) {
                    Some(TokenTree::Group(g)) if g.delimiter() == Delimiter::Bracket => {
                        match attr_kind(&g.stream()) {
                            Attr::Doc => i = j + 1,
                            Attr::TestOnly => i = skip_item(&tokens, j + 1),
                            Attr::Other => {
                                collect_codes(g.stream(), file, re, out);
                                i = j + 1;
                            }
                        }
                    }
                    _ => i += 1,
                }
            }
            TokenTree::Group(g) => {
                collect_codes(g.stream(), file, re, out);
                i += 1;
            }
            TokenTree::Literal(lit) => {
                let text = lit.to_string();
                // Only string-ish literals ("…", r"…", b"…") can carry a code.
                if text.contains('"') {
                    for m in re.find_iter(&text) {
                        out.push(Hit {
                            code: m.as_str().to_string(),
                            file: file.to_string(),
                            line: lit.span().start().line,
                        });
                    }
                }
                i += 1;
            }
            _ => i += 1,
        }
    }
}

/// Collect every code inside a C/C++ string literal of `text`: `//` and `/* */` comments
/// and `'…'` character literals are skipped; `"…"` (with `\` escapes) and raw
/// `R"delim(…)delim"` literals (any encoding prefix) are read. Line numbers are 1-based.
fn collect_native_codes(text: &str, file: &str, re: &Regex, out: &mut Vec<Hit>) {
    let b = text.as_bytes();
    let line_at = |i: usize| text[..i].bytes().filter(|&c| c == b'\n').count() + 1;
    let mut push = |lit: &str, start: usize| {
        for m in re.find_iter(lit) {
            out.push(Hit {
                code: m.as_str().to_string(),
                file: file.to_string(),
                line: line_at(start),
            });
        }
    };
    let mut i = 0;
    while i < b.len() {
        match b[i] {
            b'/' if b.get(i + 1) == Some(&b'/') => {
                while i < b.len() && b[i] != b'\n' {
                    i += 1;
                }
            }
            b'/' if b.get(i + 1) == Some(&b'*') => {
                i += 2;
                while i < b.len() && !(b[i] == b'*' && b.get(i + 1) == Some(&b'/')) {
                    i += 1;
                }
                i += 2;
            }
            b'R' if b.get(i + 1) == Some(&b'"') => {
                // Raw string `R"delim( … )delim"`.
                let open = i + 2;
                let Some(paren) = text[open..].find('(').map(|p| open + p) else {
                    break;
                };
                let close = format!("){}\"", &text[open..paren]);
                let end = text[paren + 1..]
                    .find(&close)
                    .map(|p| paren + 1 + p)
                    .unwrap_or(b.len());
                push(&text[paren + 1..end], i);
                i = end + close.len();
            }
            b'"' => {
                let start = i;
                i += 1;
                while i < b.len() && b[i] != b'"' {
                    i += if b[i] == b'\\' { 2 } else { 1 };
                }
                push(&text[start + 1..i.min(b.len())], start);
                i += 1;
            }
            b'\'' => {
                i += 1;
                while i < b.len() && b[i] != b'\'' {
                    i += if b[i] == b'\\' { 2 } else { 1 };
                }
                i += 1;
            }
            _ => i += 1,
        }
    }
}

/// Every code-in-a-string occurrence in the production sources (Rust, then native), in
/// file order.
fn production_hits(root: &Path) -> Vec<Hit> {
    let re = code_re();
    let mut hits = Vec::new();
    for path in native_sources(root) {
        let rel = path
            .strip_prefix(root)
            .expect("source under the root")
            .to_string_lossy()
            .into_owned();
        let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("read {rel}: {e}"));
        collect_native_codes(&text, &rel, &re, &mut hits);
    }
    for path in production_sources(root) {
        let rel = path
            .strip_prefix(root)
            .expect("source under the root")
            .to_string_lossy()
            .into_owned();
        let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("read {rel}: {e}"));
        let stream = TokenStream::from_str(&text)
            .unwrap_or_else(|e| panic!("{rel} does not tokenize as Rust: {e:?}"));
        collect_codes(stream, &rel, &re, &mut hits);
    }
    hits
}

/// ERRORS.md: (documented code → first line, unused code → its §9 line).
fn parse_errors_md(text: &str) -> (BTreeMap<String, usize>, BTreeMap<String, usize>) {
    let re = code_re();
    let range = Regex::new(r"([EWDN])0([0-9]{3})`?\s*(?:–|-|—|\.\.)\s*`?([EWDN])0([0-9]{3})")
        .expect("range regex");
    let mut documented = BTreeMap::new();
    let mut unused = BTreeMap::new();
    let mut in_gaps = false;
    let mut saw_gaps = false;
    for (idx, line) in text.lines().enumerate() {
        let n = idx + 1;
        if line.starts_with("## ") {
            in_gaps = line.contains(GAPS_HEADING);
            saw_gaps |= in_gaps;
        }
        if in_gaps {
            let row = line.trim_start();
            if let Some(first) = row.strip_prefix('|').and_then(|r| r.split('|').next()) {
                for c in range.captures_iter(first) {
                    assert_eq!(&c[1], &c[3], "ERRORS.md:{n}: a range must stay in one band");
                    let lo: u32 = c[2].parse().expect("range start");
                    let hi: u32 = c[4].parse().expect("range end");
                    assert!(lo <= hi && hi - lo <= 100, "ERRORS.md:{n}: bad range");
                    for v in lo..=hi {
                        unused.entry(format!("{}0{v:03}", &c[1])).or_insert(n);
                    }
                }
                for m in re.find_iter(first) {
                    unused.entry(m.as_str().to_string()).or_insert(n);
                }
            }
            continue;
        }
        for m in re.find_iter(line) {
            documented.entry(m.as_str().to_string()).or_insert(n);
        }
    }
    assert!(
        saw_gaps,
        "docs/ERRORS.md has no `## … {GAPS_HEADING} …` section; this test reads the unused \
         codes from its table"
    );
    assert!(
        !unused.is_empty(),
        "the ERRORS.md §9 unused-codes table is empty or unparsed"
    );
    (documented, unused)
}

#[test]
fn errors_doc_sync() {
    let root = workspace_root();
    let doc = std::fs::read_to_string(root.join("docs/ERRORS.md")).expect("read docs/ERRORS.md");
    let (documented, unused) = parse_errors_md(&doc);
    let hits = production_hits(&root);
    let mut problems = Vec::new();

    // (c) every allow-list entry must still match a mention in its file.
    for (code, file, why) in MENTIONED_NOT_EMITTED {
        if !hits.iter().any(|h| h.code == *code && h.file == *file) {
            problems.push(format!(
                "(c) MENTIONED_NOT_EMITTED allows {code} in {file} ({why}), but that file no \
                 longer mentions it — drop the entry"
            ));
        }
    }
    let mut emitted: BTreeMap<&str, Vec<&Hit>> = BTreeMap::new();
    for h in &hits {
        let allowed = MENTIONED_NOT_EMITTED
            .iter()
            .any(|(code, file, _)| h.code == *code && h.file == *file);
        if !allowed {
            emitted.entry(h.code.as_str()).or_default().push(h);
        }
    }

    for (code, sites) in &emitted {
        let first = format!("{}:{}", sites[0].file, sites[0].line);
        let more = if sites.len() > 1 {
            format!(" (+{} more)", sites.len() - 1)
        } else {
            String::new()
        };
        if let Some(line) = unused.get(*code) {
            problems.push(format!(
                "(b) {code} is emitted at {first}{more} but docs/ERRORS.md:{line} lists it as \
                 UNUSED — remove it from the §9 unused-codes table (and document it)"
            ));
        }
        if !documented.contains_key(*code) {
            problems.push(format!(
                "(a) {code} is emitted at {first}{more} but has no docs/ERRORS.md entry — \
                 document the condition that fires it and the fix"
            ));
        }
    }

    for (code, line) in &documented {
        if !emitted.contains_key(code.as_str()) && !unused.contains_key(code) {
            problems.push(format!(
                "(d) {code} is documented at docs/ERRORS.md:{line} but nothing emits it — add \
                 it to the §9 unused-codes table (retired / reserved) or delete the entry"
            ));
        }
    }

    assert!(
        problems.is_empty(),
        "docs/ERRORS.md is out of sync with the emitted diagnostic codes ({} problem(s)):\n  {}\n\
         (A production string that only MENTIONS a code goes in MENTIONED_NOT_EMITTED in \
         crates/datum-core/tests/errors_doc_sync.rs.)",
        problems.len(),
        problems.join("\n  ")
    );
}

/// The scanner itself: comments, doc comments and test-only items never count; a code in
/// a multi-line string literal, an attribute argument or a nested block does.
#[test]
fn errors_doc_sync_scanner_skips_comments_docs_and_tests() {
    let src = r##"
        //! module doc mentions E0901
        /// item doc mentions E0902
        // line comment mentions E0903
        /* block comment mentions E0904 */
        fn f() {
            let d = Diagnostic::error("m", s).with_code("E0911");
            eprintln!(
                "[E0912] Error: a message that continues \
                 on the next line",
            );
            let raw = r#"W0913"#;
        }
        #[arg(help = "see N0914")]
        struct Args;
        #[cfg(test)]
        mod tests {
            fn t() { assert_eq!(code, "E0921"); }
        }
        #[test]
        fn top_level_test() { let _ = "E0922"; }
        #[cfg(all(test, feature = "x"))]
        const C: &str = "E0923";
        #[cfg(not(test))]
        const D: &str = "D0915";
        fn g() { let _ = "E0916"; }
    "##;
    let mut hits = Vec::new();
    collect_codes(
        TokenStream::from_str(src).expect("tokenize"),
        "x.rs",
        &code_re(),
        &mut hits,
    );
    let found: BTreeSet<&str> = hits.iter().map(|h| h.code.as_str()).collect();
    let want: BTreeSet<&str> = ["E0911", "E0912", "W0913", "N0914", "D0915", "E0916"]
        .into_iter()
        .collect();
    assert_eq!(found, want, "scanner hits: {hits:?}");
}

/// The native (C/C++) scanner: codes in comments and character literals never count; a
/// code in an ordinary or raw string literal does, with its line; an escaped quote does
/// not end a literal early.
#[test]
fn errors_doc_sync_native_scanner_reads_only_string_literals() {
    let src = r##"// line comment E0931
/* block comment
   E0932 */
#include "shim.h"
char q = '"'; // a quote char must not open a string: E0933
throw std::runtime_error("E0941: the mate feature is ambiguous");
const char* esc = "say \"E0942\" twice";
auto raw = R"x(raw E0943 with "quotes")x";
int i = 0; /* E0934 */ throw err("tail W0944");
"##;
    let mut hits = Vec::new();
    collect_native_codes(src, "x.cpp", &code_re(), &mut hits);
    let found: Vec<(&str, usize)> = hits.iter().map(|h| (h.code.as_str(), h.line)).collect();
    assert_eq!(
        found,
        [("E0941", 6), ("E0942", 7), ("E0943", 8), ("W0944", 9)],
        "native scanner hits: {hits:?}"
    );
}

/// The real tree: the OCCT shim's string-literal codes are found (so they are held to
/// the doc check above) — the native scan is not silently empty.
#[test]
fn errors_doc_sync_scans_the_occt_shim() {
    let root = workspace_root();
    let native = native_sources(&root);
    assert!(
        native
            .iter()
            .any(|p| p.ends_with("datum-occt/src/shim.cpp")),
        "the C++ shim is scanned: {native:?}"
    );
    let hits = production_hits(&root);
    assert!(
        hits.iter()
            .any(|h| h.file.ends_with("shim.cpp") && h.code == "E0451"),
        "the shim's `E0451: …` throw is an emitted code"
    );
}

/// The ERRORS.md parser: §9 table rows (ranges expanded) are the unused list; §9 prose
/// is ignored; every other explicit mention documents a code.
#[test]
fn errors_doc_sync_parser_reads_documented_and_unused() {
    let md = "\
# t
### E0100 — a heading
| E0200 | a table row |
- **`E0300`** in a bullet; also `E0410`–`E0414`.
## 9. Non-codes and gaps (x)
Prose here mentions `E0352`–`E0354` and `D0001` but lists nothing.
| unused code(s) | why |
|---|---|
| `E0115` | gap |
| `E0333`–`E0335` | gap |
## 10. Next
| E0500 | after the gaps section |
";
    let (documented, unused) = parse_errors_md(md);
    let d: BTreeSet<&str> = documented.keys().map(String::as_str).collect();
    let u: BTreeSet<&str> = unused.keys().map(String::as_str).collect();
    assert_eq!(
        d,
        ["E0100", "E0200", "E0300", "E0410", "E0414", "E0500"]
            .into_iter()
            .collect()
    );
    assert_eq!(
        u,
        ["E0115", "E0333", "E0334", "E0335"].into_iter().collect()
    );
}

/// Every `lower_…` name in `doc` that no `fn` of `sources` defines, as `(name, line)`.
fn unknown_lowering_functions(doc: &str, sources: &[String]) -> Vec<(String, usize)> {
    let definition = Regex::new(r"\bfn\s+(lower_[a-z0-9_]+)").expect("definition regex");
    let mention = Regex::new(r"\blower_[a-z0-9_]+").expect("mention regex");
    let defined: BTreeSet<&str> = sources
        .iter()
        .flat_map(|s| definition.captures_iter(s))
        .map(|c| c.get(1).expect("the name group").as_str())
        .collect();
    let mut unknown = Vec::new();
    for (idx, line) in doc.lines().enumerate() {
        for m in mention.find_iter(line) {
            if !defined.contains(m.as_str()) {
                unknown.push((m.as_str().to_string(), idx + 1));
            }
        }
    }
    unknown
}

// Value: protects=ERRORS.md explains a code with a lowering function that exists;
// fails_when=a `lower_…` function is renamed or removed and ERRORS.md still names it, as the
// entry of E0469 did; why_new=errors_doc_sync compares codes only, not the prose; seam=none;
// no_claim=what the prose says about the function is right
#[test]
fn errors_doc_sync_names_only_existing_lowering_functions() {
    let sample = ["impl L { fn lower_cut(&self) {} }".to_string()];
    assert_eq!(
        unknown_lowering_functions("`lower_cut` measures.\n`lower_gone` rejects.", &sample),
        [("lower_gone".to_string(), 2)],
        "the scan itself"
    );

    let root = workspace_root();
    let doc = std::fs::read_to_string(root.join("docs/ERRORS.md")).expect("read docs/ERRORS.md");
    let sources: Vec<String> = production_sources(&root)
        .iter()
        .map(|p| std::fs::read_to_string(p).expect("read a production source"))
        .collect();
    let unknown = unknown_lowering_functions(&doc, &sources);
    assert!(
        unknown.is_empty(),
        "docs/ERRORS.md names lowering functions that do not exist (name, line): {unknown:?} — \
         say what is rejected instead, or name the function that does it now"
    );
}
