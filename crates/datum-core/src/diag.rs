//! Diagnostics: the single error/warning currency of the whole compiler.
//!
//! Every phase that can reject a program produces [`Diagnostic`] values rather
//! than panicking. Malformed *input* must NEVER panic — it yields Diagnostics.
//! A diagnostic carries a primary [`Span`] plus optional secondary [`Label`]s,
//! and renders with `ariadne` (carets under the offending source).
//!
//! This type is FROZEN. Downstream stages construct Diagnostics; the CLI and
//! tests consume them.

use crate::span::Span;
use ariadne::{Color, Label as AriadneLabel, Report, ReportKind, Source};

/// Severity of a diagnostic.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    /// A hard compile error: rejects the program.
    Error,
    /// A non-fatal warning.
    Warning,
    /// Informational note (e.g. "3 obligations deferred to post-build").
    Note,
}

impl Severity {
    fn report_kind(self) -> ReportKind<'static> {
        match self {
            Severity::Error => ReportKind::Error,
            Severity::Warning => ReportKind::Warning,
            Severity::Note => ReportKind::Advice,
        }
    }

    fn color(self) -> Color {
        match self {
            Severity::Error => Color::Red,
            Severity::Warning => Color::Yellow,
            Severity::Note => Color::Blue,
        }
    }
}

/// A secondary annotation attached to a diagnostic, pointing at a related span
/// (e.g. "this interface declared here" alongside "...does not unify here").
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Label {
    pub span: Span,
    pub message: String,
}

impl Label {
    pub fn new(span: Span, message: impl Into<String>) -> Self {
        Label {
            span,
            message: message.into(),
        }
    }
}

/// The compiler's universal error/warning value.
///
/// `span` is the primary location the caret sits under; `labels` are secondary
/// related locations. `code` is an optional stable error code (e.g. "E0007")
/// useful for tests and documentation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Diagnostic {
    pub severity: Severity,
    pub message: String,
    pub span: Span,
    pub labels: Vec<Label>,
    pub code: Option<String>,
}

impl Diagnostic {
    /// Construct an error diagnostic at `span`.
    pub fn error(message: impl Into<String>, span: Span) -> Self {
        Diagnostic {
            severity: Severity::Error,
            message: message.into(),
            span,
            labels: Vec::new(),
            code: None,
        }
    }

    /// Construct a warning diagnostic at `span`.
    pub fn warning(message: impl Into<String>, span: Span) -> Self {
        Diagnostic {
            severity: Severity::Warning,
            message: message.into(),
            span,
            labels: Vec::new(),
            code: None,
        }
    }

    /// Construct a note diagnostic at `span`.
    pub fn note(message: impl Into<String>, span: Span) -> Self {
        Diagnostic {
            severity: Severity::Note,
            message: message.into(),
            span,
            labels: Vec::new(),
            code: None,
        }
    }

    /// Attach a stable error code (builder style).
    pub fn with_code(mut self, code: impl Into<String>) -> Self {
        self.code = Some(code.into());
        self
    }

    /// Attach a secondary label (builder style).
    pub fn with_label(mut self, label: Label) -> Self {
        self.labels.push(label);
        self
    }

    /// Render this diagnostic to a string using `ariadne`, with carets under the
    /// offending source. `filename` is used for the source header; `source` is
    /// the full original text the spans index into.
    ///
    /// This never panics on malformed spans: out-of-range spans are clamped to
    /// the source length so a bad span can't crash the renderer.
    pub fn render(&self, filename: &str, source: &str) -> String {
        // ariadne's named-source span type is `(SourceId, Range<usize>)`. We use
        // an owned `String` SourceId so the report builder owns its identifiers
        // (no borrow juggling) and the cache key matches.
        let id = filename.to_string();
        // Our spans are BYTE offsets (from logos / the parser), but ariadne's
        // `Source` indexes by CHARACTER offset. On any source with a multibyte
        // character before a span — e.g. an em-dash `—` in a comment — a byte span
        // would render one column too far right per extra UTF-8 byte (and bleed past
        // its true end). Convert byte → char so the caret lands exactly. Clamps to
        // the source and floors a mid-char byte to a boundary; never panics.
        let byte_to_char = |byte: usize| -> usize {
            let byte = byte.min(source.len());
            source.char_indices().take_while(|(i, _)| *i < byte).count()
        };
        let clamp = |s: Span| -> (String, std::ops::Range<usize>) {
            let start = byte_to_char(s.start);
            let end = byte_to_char(s.end).max(start);
            (id.clone(), start..end)
        };

        let primary = clamp(self.span);
        let mut report = Report::build(self.severity.report_kind(), primary.clone());
        report = report.with_message(&self.message);
        if let Some(code) = &self.code {
            report = report.with_code(code);
        }

        report = report.with_label(
            AriadneLabel::new(primary)
                .with_message(&self.message)
                .with_color(self.severity.color()),
        );

        for label in &self.labels {
            report = report.with_label(
                AriadneLabel::new(clamp(label.span))
                    .with_message(&label.message)
                    .with_color(Color::Cyan),
            );
        }

        let mut buf = Vec::new();
        // ariadne writes to a Write sink; a Vec<u8> cannot fail to write, so any
        // error here is unreachable for valid UTF-8 input. We fall back to a
        // plain rendering rather than unwrapping, to uphold the no-panic rule.
        if report
            .finish()
            .write((id, Source::from(source)), &mut buf)
            .is_err()
        {
            return self.render_plain(filename, source);
        }
        String::from_utf8(buf).unwrap_or_else(|_| self.render_plain(filename, source))
    }

    /// A dependency-free fallback rendering used only if ariadne fails.
    fn render_plain(&self, filename: &str, _source: &str) -> String {
        format!(
            "{:?}: {} ({}:{:?})",
            self.severity, self.message, filename, self.span
        )
    }
}

/// One FILE's slice of a combined (multi-file) module source.
///
/// The module loader ([`crate::module`]) concatenates every loaded file into ONE
/// combined source so the rest of the compiler indexes a single string; a
/// [`SourceFile`] records where each file's text sits in it, so a diagnostic span can
/// be mapped back to the file (and line) it actually came from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SourceFile {
    /// The path shown in a diagnostic header — the path the loader read the file by
    /// (the entry path as given, an imported file joined onto its importer's dir).
    pub path: String,
    /// Byte offset of the file's first byte in the combined source.
    pub start: usize,
    /// Byte length of the file's own text (the loader's newline guard excluded).
    pub len: usize,
}

/// The text diagnostic spans index into, plus the FILE TABLE that maps a combined
/// offset back to its file.
///
/// A single-source compile has an empty file table: every span renders against
/// `text` under `name`, exactly as [`render_all`] does. A module compile carries one
/// [`SourceFile`] per loaded file; [`render_all_mapped`] then shows each caret under
/// the IMPORTED file's own path and line — never the entry file's name with a line
/// number counted through the concatenation.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SourceMap {
    /// The fallback header name (the entry path) for a span no file covers.
    pub name: String,
    /// The (combined) source text every span indexes into.
    pub text: String,
    /// The files, in ascending `start` order (the loader's concatenation order).
    pub files: Vec<SourceFile>,
}

impl SourceMap {
    /// A single-file map: every span renders against `text` under `name`.
    pub fn single(name: impl Into<String>, text: impl Into<String>) -> Self {
        SourceMap {
            name: name.into(),
            text: text.into(),
            files: Vec::new(),
        }
    }

    /// A combined-source map with its file table (ascending `start`).
    pub fn new(name: impl Into<String>, text: impl Into<String>, files: Vec<SourceFile>) -> Self {
        SourceMap {
            name: name.into(),
            text: text.into(),
            files,
        }
    }

    /// Resolve a combined span to `(header path, that file's text, span local to it)`.
    ///
    /// The owning file is the LAST one starting at or before `span.start` (a span at
    /// a file's very end — "unexpected end of input" — still belongs to it). The local
    /// span is clamped into the file, so a malformed span can never index past it.
    /// With no file table (or a span before the first file) the whole text is used
    /// under the fallback name — the single-source behavior. Never panics.
    pub fn locate(&self, span: Span) -> (&str, &str, Span) {
        let idx = self.files.partition_point(|f| f.start <= span.start);
        let Some(file) = idx.checked_sub(1).and_then(|i| self.files.get(i)) else {
            return (&self.name, &self.text, span);
        };
        let end = (file.start + file.len).min(self.text.len());
        let start = file.start.min(end);
        // A span that is not on char boundaries (never produced by the lexer, but a
        // bad span must not panic) falls back to the whole text.
        let Some(text) = self.text.get(start..end) else {
            return (&self.name, &self.text, span);
        };
        let local_start = span.start.saturating_sub(start).min(text.len());
        let local_end = span
            .end
            .saturating_sub(start)
            .min(text.len())
            .max(local_start);
        (&file.path, text, Span::new(local_start, local_end))
    }
}

impl Diagnostic {
    /// Render this diagnostic against a [`SourceMap`]: the primary caret and every
    /// secondary label are shown in the FILE their span belongs to (a label may sit
    /// in a different file than the primary — ariadne renders each file's snippet
    /// under its own `path:line:col` header). With an empty file table this is
    /// exactly [`Diagnostic::render`].
    pub fn render_mapped(&self, map: &SourceMap) -> String {
        if map.files.is_empty() {
            return self.render(&map.name, &map.text);
        }
        // byte -> char offset within one file's text (ariadne indexes by char).
        fn to_chars(text: &str, s: Span) -> std::ops::Range<usize> {
            let conv = |byte: usize| -> usize {
                let byte = byte.min(text.len());
                text.char_indices().take_while(|(i, _)| *i < byte).count()
            };
            let start = conv(s.start);
            start..conv(s.end).max(start)
        }
        // Every file a span lands in, keyed by its header path (ordered, so the cache
        // contents are deterministic).
        let mut texts: std::collections::BTreeMap<String, String> =
            std::collections::BTreeMap::new();
        let mut place = |s: Span| -> (String, std::ops::Range<usize>) {
            let (path, text, local) = map.locate(s);
            texts
                .entry(path.to_string())
                .or_insert_with(|| text.to_string());
            (path.to_string(), to_chars(text, local))
        };

        let primary = place(self.span);
        let labels: Vec<((String, std::ops::Range<usize>), &str)> = self
            .labels
            .iter()
            .map(|l| (place(l.span), l.message.as_str()))
            .collect();

        let mut report =
            Report::build(self.severity.report_kind(), primary.clone()).with_message(&self.message);
        if let Some(code) = &self.code {
            report = report.with_code(code);
        }
        report = report.with_label(
            AriadneLabel::new(primary)
                .with_message(&self.message)
                .with_color(self.severity.color()),
        );
        for (span, message) in labels {
            report = report.with_label(
                AriadneLabel::new(span)
                    .with_message(message)
                    .with_color(Color::Cyan),
            );
        }

        let mut buf = Vec::new();
        if report
            .finish()
            .write(ariadne::sources(texts), &mut buf)
            .is_err()
        {
            let (path, _, local) = map.locate(self.span);
            return format!(
                "{:?}: {} ({}:{:?})",
                self.severity, self.message, path, local
            );
        }
        String::from_utf8(buf).unwrap_or_else(|_| {
            let (path, _, local) = map.locate(self.span);
            format!(
                "{:?}: {} ({}:{:?})",
                self.severity, self.message, path, local
            )
        })
    }
}

/// Render a batch of diagnostics against a [`SourceMap`], in source order
/// (deterministic — sorted by combined primary span, like [`render_all`]). Each
/// caret is shown under the path + line of the file its span came from, so an error
/// raised inside an IMPORTED module points at that module's file.
pub fn render_all_mapped(diags: &[Diagnostic], map: &SourceMap) -> String {
    let mut sorted: Vec<&Diagnostic> = diags.iter().collect();
    sorted.sort_by_key(|d| (d.span.start, d.span.end, d.severity));
    let mut out = String::new();
    for d in sorted {
        out.push_str(&d.render_mapped(map));
        out.push('\n');
    }
    out
}

/// Render a batch of diagnostics in source order (deterministic).
///
/// Diagnostics are sorted by primary span start so output never depends on
/// production order or hash iteration — satisfying the determinism requirement.
pub fn render_all(diags: &[Diagnostic], filename: &str, source: &str) -> String {
    let mut sorted: Vec<&Diagnostic> = diags.iter().collect();
    sorted.sort_by_key(|d| (d.span.start, d.span.end, d.severity));
    let mut out = String::new();
    for d in sorted {
        out.push_str(&d.render(filename, source));
        out.push('\n');
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Strip ANSI CSI sequences (ESC `[` … `m`) so a test can assert on plain text.
    fn strip_ansi(s: &str) -> String {
        let mut out = String::new();
        let mut chars = s.chars().peekable();
        while let Some(c) = chars.next() {
            if c == '\u{1b}' {
                for n in chars.by_ref() {
                    if n == 'm' {
                        break;
                    }
                }
            } else {
                out.push(c);
            }
        }
        out
    }

    #[test]
    fn the_caret_column_is_a_char_offset_not_a_byte_offset() {
        // Spans are BYTE offsets; ariadne indexes by CHAR. An em-dash `—` (3 bytes,
        // 1 char) before the span must not shift the reported column. In "x — yy zz"
        // the second `zz` is at CHAR column 8; its BYTE offset is 10 (the em-dash adds
        // 2 extra bytes), so without the byte→char conversion the caret would render
        // at column 10.
        let source = "x — yy zz";
        let start = source.find("zz").expect("zz present"); // a BYTE offset
        let d = Diagnostic::error("here", Span::new(start, start + 2));
        let plain = strip_ansi(&d.render("t.datum", source));
        assert!(
            plain.contains("t.datum:1:8"),
            "the caret should sit at CHAR column 8 (under `zz`), got:\n{plain}"
        );
        assert!(
            !plain.contains("t.datum:1:10"),
            "must not report the raw BYTE column, got:\n{plain}"
        );
    }

    /// A two-file combined source the way the module loader builds it: each file's
    /// text followed by a newline guard.
    fn two_files() -> SourceMap {
        let entry = "import \"lib.datum\";\nfn main() {\n    emit lib::f();\n}\n";
        let lib = "pub fn f() -> Solid {\n    // two\n    return nope;\n}\n";
        let text = format!("{entry}\n{lib}\n");
        SourceMap::new(
            "entry.datum",
            text,
            vec![
                SourceFile {
                    path: "entry.datum".into(),
                    start: 0,
                    len: entry.len(),
                },
                SourceFile {
                    path: "lib.datum".into(),
                    start: entry.len() + 1,
                    len: lib.len(),
                },
            ],
        )
    }

    #[test]
    fn locate_maps_a_combined_span_to_its_own_file_and_local_offset() {
        let map = two_files();
        let at = map.text.find("nope").expect("nope");
        let (path, text, local) = map.locate(Span::new(at, at + 4));
        assert_eq!(path, "lib.datum");
        assert_eq!(&text[local.start..local.end], "nope");
        // A span in the entry file stays there.
        let (path, _, local) = map.locate(Span::new(0, 6));
        assert_eq!((path, local.start, local.end), ("entry.datum", 0, 6));
        // An out-of-range span is clamped into the last file, never a panic.
        let (path, text, local) = map.locate(Span::new(10_000, 10_005));
        assert_eq!(path, "lib.datum");
        assert!(local.start <= text.len() && local.end <= text.len());
    }

    #[test]
    fn an_error_in_an_imported_file_renders_under_that_file_and_line() {
        let map = two_files();
        let at = map.text.find("nope").expect("nope");
        let d = Diagnostic::error("unknown name", Span::new(at, at + 4)).with_code("E0001");
        let plain = strip_ansi(&render_all_mapped(&[d], &map));
        assert!(
            plain.contains("lib.datum:3:12"),
            "expected lib.datum:3:12, got:\n{plain}"
        );
        assert!(
            !plain.contains("entry.datum:"),
            "must not name the entry file:\n{plain}"
        );
    }

    #[test]
    fn a_label_in_another_file_renders_under_its_own_file() {
        let map = two_files();
        let at = map.text.find("nope").expect("nope");
        let call = map.text.find("lib::f").expect("call");
        let d = Diagnostic::error("bad", Span::new(at, at + 4))
            .with_label(Label::new(Span::new(call, call + 6), "called here"));
        let plain = strip_ansi(&d.render_mapped(&map));
        assert!(
            plain.contains("lib.datum:3:12"),
            "primary in lib.datum:\n{plain}"
        );
        assert!(
            plain.contains("entry.datum:3:"),
            "label in entry.datum:\n{plain}"
        );
        assert!(plain.contains("called here"), "label text kept:\n{plain}");
    }

    #[test]
    fn without_a_file_table_the_mapped_render_is_the_classic_render() {
        let src = "fn main() { emit x; }";
        let d = Diagnostic::error("here", Span::new(17, 18));
        let map = SourceMap::single("t.datum", src);
        assert_eq!(d.render_mapped(&map), d.render("t.datum", src));
    }
}
