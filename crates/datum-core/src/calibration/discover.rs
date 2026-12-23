//! Finding and loading a design's PRINTER CALIBRATION (LANGUAGE.md §11.4) — the only I/O of
//! [`crate::calibration`].
//!
//! - **The file**: `datum-printer.toml`, the nearest one walking up from the design's
//!   directory, stopping after the first directory that holds `.git` (the repository root) —
//!   checked in with the designs it calibrates ([`find_file`]).
//! - **The default printer** ([`crate::calibration::Printers::choose_default`]): `--printer`
//!   (the caller's `flag`), else `[printer] default` of the project's `datum.toml` (found the
//!   same way), else the file's only printer. A part's own `fdm { printer: … }` comes before
//!   all of them (the evaluator).
//!
//! [`load`] returns the calibration and every diagnostic with its own combined source (the
//! printer file, then the project file when it names a default), so a caller renders a caret
//! into the file it came from. A broken printer file is `E0711`; a default naming no printer
//! of the file, or naming one when there is no file, is `E0713`; a `--printer` that names
//! none is [`Loaded::flag_error`] (a usage error).

use std::path::{Path, PathBuf};
use std::sync::Arc;

use crate::calibration::{parse, Calibration, DefaultFrom};
use crate::diag::{Diagnostic, Severity, SourceFile, SourceMap};
use crate::span::Span;

/// The printer calibration's file name.
pub const FILE: &str = "datum-printer.toml";

/// The printer calibration that governs `entry` (a `.datum` file or a module directory): the
/// nearest [`FILE`] walking up to the repository root ([`crate::naming::find_up`]).
pub fn find_file(entry: &Path) -> Option<PathBuf> {
    crate::naming::find_up(entry, FILE)
}

/// A file that decides about the calibration, whether or not it was there and of any use: with
/// another one the same design can have other threads.
#[derive(Clone, Debug)]
pub struct Sought {
    /// Looked for under this name on the way up from the design ([`crate::naming::find_up`]).
    pub name: &'static str,
    /// Canonical; `None`: not on the whole way.
    pub path: Option<PathBuf>,
    /// What was read; `None` when it is not there or no text.
    pub text: Option<String>,
}

/// What [`load`] found.
#[derive(Clone, Debug, Default)]
pub struct Loaded {
    /// The calibration (`None`: no [`FILE`] governs the design, or it is broken).
    pub calibration: Calibration,
    /// The file read, canonical (`None`: none found).
    pub path: Option<PathBuf>,
    /// `E0711` / `E0713`, their spans into [`Self::source`].
    pub diagnostics: Vec<Diagnostic>,
    /// The text the diagnostics point into: the files read, one after another.
    pub source: String,
    /// The file table of [`Self::source`].
    pub files: Vec<SourceFile>,
    /// `--printer` names no printer (or there is no file): the message, for a usage error.
    pub flag_error: Option<String>,
    /// The project file and [`FILE`].
    pub sought: Vec<Sought>,
}

impl Loaded {
    /// Whether loading failed (an error diagnostic or a bad `--printer`).
    pub fn has_errors(&self) -> bool {
        self.flag_error.is_some()
            || self
                .diagnostics
                .iter()
                .any(|d| d.severity == Severity::Error)
    }

    /// The source map to render [`Self::diagnostics`] with.
    pub fn source_map(&self) -> SourceMap {
        SourceMap::new(FILE, self.source.clone(), self.files.clone())
    }
}

/// Find and load the printer calibration of `entry`, choosing its default printer with
/// `flag` (`--printer`) over the project's `[printer] default` over the file's only printer.
pub fn load(entry: &Path, flag: Option<&str>) -> Loaded {
    let mut out = Loaded::default();
    let file = find_file(entry);
    // The project's default printer (a broken project file is reported by the compile).
    let mut project: Option<(String, Span, PathBuf)> = None;
    let project_file = crate::naming::find_project(entry);
    let read = |p: &PathBuf| std::fs::read_to_string(p).ok();
    let project_text = project_file.as_ref().and_then(read);
    if let (Some(p), Some(text)) = (&project_file, &project_text) {
        let (spec, _) = crate::naming::parse_project(text, 0);
        if let Some((id, _)) = spec.and_then(|s| s.printer_default) {
            // Placed in the combined source only when it is used, so its carets land.
            let shown = crate::naming::display_path(p);
            let base = append(&mut out, &shown, text);
            let (spec, _) = crate::naming::parse_project(text, base);
            let span = spec
                .and_then(|s| s.printer_default)
                .map(|(_, s)| s)
                .unwrap_or(Span::new(base, base));
            project = Some((id, span, shown));
        }
    }
    out.sought.push(Sought {
        name: crate::naming::PROJECT_FILE,
        path: project_file,
        text: project_text,
    });
    let text = file.as_ref().map(std::fs::read_to_string);
    out.sought.push(Sought {
        name: FILE,
        path: file.clone(),
        text: text.as_ref().and_then(|t| t.as_ref().ok().cloned()),
    });
    let Some((path, text)) = file.zip(text) else {
        if let Some(id) = flag {
            out.flag_error = Some(format!(
                "--printer `{id}`: no printer calibration `{FILE}` found walking up from `{}` \
                 (to the repository root) — record one with `datum calibrate record`",
                entry.display()
            ));
        }
        if let Some((id, span, shown)) = project {
            out.diagnostics.push(
                Diagnostic::error(
                    format!(
                        "`{}` names the default printer `{id}`, but no printer calibration \
                         `{FILE}` was found walking up from `{}` (to the repository root): \
                         record one (`datum calibrate record --printer {id} …`) or remove the \
                         default",
                        shown.display(),
                        entry.display()
                    ),
                    span,
                )
                .with_code("E0713"),
            );
        }
        return out;
    };
    let shown = crate::naming::display_path(&path);
    let label = shown.display().to_string();
    let text = match text {
        Ok(t) => t,
        Err(e) => {
            let base = append(&mut out, &shown, "");
            out.diagnostics.push(
                Diagnostic::error(
                    format!("cannot read the printer calibration `{label}`: {e}"),
                    Span::new(base, base),
                )
                .with_code("E0711"),
            );
            out.path = Some(path);
            return out;
        }
    };
    let base = append(&mut out, &shown, &text);
    out.path = Some(path);
    let (printers, diags) = parse(&text, base, &label);
    out.diagnostics.extend(diags);
    let Some(mut printers) = printers else {
        return out;
    };
    let project_id = project.as_ref().map(|(id, ..)| id.as_str());
    if let Err((from, msg)) = printers.choose_default(flag, project_id) {
        match from {
            DefaultFrom::Flag => out.flag_error = Some(format!("--printer: {msg}")),
            _ => {
                let span = project
                    .as_ref()
                    .map(|(_, s, _)| *s)
                    .unwrap_or(Span::new(base, base));
                out.diagnostics.push(
                    Diagnostic::error(
                        format!("`[printer] default`: {msg} — name one of them"),
                        span,
                    )
                    .with_code("E0713"),
                );
            }
        }
        return out;
    }
    out.calibration = Some(Arc::new(printers));
    out
}

/// Append `text` (the file `path`) to the loaded source; its base offset.
fn append(out: &mut Loaded, path: &Path, text: &str) -> usize {
    if !out.source.is_empty() && !out.source.ends_with('\n') {
        out.source.push('\n');
    }
    let base = out.source.len();
    out.source.push_str(text);
    out.files.push(SourceFile {
        path: path.display().to_string(),
        start: base,
        len: text.len(),
    });
    base
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// A throwaway repository (`.git` at its root) under the OS temp dir, removed on drop.
    struct Repo(PathBuf);

    impl Repo {
        fn new() -> Repo {
            static N: AtomicUsize = AtomicUsize::new(0);
            let root = std::env::temp_dir().join(format!(
                "datum_printer_discover_{}_{}",
                std::process::id(),
                N.fetch_add(1, Ordering::Relaxed)
            ));
            let _ = std::fs::remove_dir_all(&root);
            std::fs::create_dir_all(root.join(".git")).expect("temp repo");
            Repo(root)
        }

        fn write(&self, rel: &str, text: &str) -> PathBuf {
            let p = self.0.join(rel);
            std::fs::create_dir_all(p.parent().expect("a parent")).expect("dirs");
            std::fs::write(&p, text).expect("write");
            p
        }
    }

    impl Drop for Repo {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    const TWO: &str = "[printer.alt]\n[[printer.alt.thread]]\nsize = \"M8\"\n\
                       hole = { standing = \"0.05mm\" }\n[printer.neu]\n";

    fn default_of(l: &Loaded) -> Option<(String, DefaultFrom)> {
        let c = l.calibration.as_ref()?;
        c.default.map(|(i, from)| (c.profiles[i].id.clone(), from))
    }

    fn codes(l: &Loaded) -> Vec<&str> {
        l.diagnostics
            .iter()
            .filter_map(|d| d.code.as_deref())
            .collect()
    }

    // Value: protects=the owner's A+B+C decision end to end: the NEAREST datum-printer.toml
    // walking up from the design (a closer one shadows the project's), its default printer
    // from `--printer` over datum.toml's `[printer] default` over the only printer;
    // fails_when=a farther file wins, or the project default overrides the flag;
    // why_new=new; seam=naming::find_up, naming::parse_project; no_claim=a part's own
    // `printer:` (the evaluator).
    #[test]
    fn the_nearest_file_and_the_default_printer_are_found() {
        let repo = Repo::new();
        repo.write(FILE, TWO);
        repo.write("datum.toml", "[printer]\ndefault = \"alt\"\n");
        let design = repo.write("parts/kopf/main.datum", "fn main() {}\n");
        let l = load(&design, None);
        assert!(!l.has_errors(), "{:?}", l.diagnostics);
        assert_eq!(default_of(&l), Some(("alt".into(), DefaultFrom::Project)));
        let l = load(&design, Some("neu"));
        assert_eq!(default_of(&l), Some(("neu".into(), DefaultFrom::Flag)));
        // a nearer file (one printer) shadows the project's; the project default names a
        // printer it does not hold: E0713 at datum.toml's value
        let near = repo.write(
            "parts/kopf/datum-printer.toml",
            "[printer.neu]\nname = \"N\"\n",
        );
        let l = load(&design, None);
        assert_eq!(
            l.path.as_deref(),
            std::fs::canonicalize(&near).ok().as_deref()
        );
        assert_eq!(codes(&l), ["E0713"], "{:?}", l.diagnostics);
        let at = l.source.find("\"alt\"").expect("datum.toml in the source");
        assert_eq!(l.diagnostics[0].span.start, at);
        assert!(
            l.diagnostics[0]
                .message
                .contains("has no printer `alt` (it has `neu`)"),
            "{}",
            l.diagnostics[0].message
        );
        // the flag beats the project default: no E0713 then
        let l = load(&design, Some("neu"));
        assert!(!l.has_errors(), "{:?}", l.diagnostics);
        let l = load(&design, Some("prusa"));
        assert!(
            l.flag_error
                .as_deref()
                .is_some_and(|m| m.contains("no printer `prusa`")),
            "{:?}",
            l.flag_error
        );
    }

    // Value: protects=no file is no calibration (the compile is the uncalibrated one), but a
    // project default or a `--printer` without a file is an error, never silently ignored; a
    // broken file is E0711 with a caret into it; fails_when=a missing file is silent while
    // datum.toml names a printer; why_new=new; seam=none; no_claim=—.
    #[test]
    fn without_a_file_a_chosen_printer_is_an_error() {
        let repo = Repo::new();
        let design = repo.write("a/main.datum", "fn main() {}\n");
        let l = load(&design, None);
        assert!(l.calibration.is_none() && !l.has_errors() && l.path.is_none());
        assert!(load(&design, Some("neu")).flag_error.is_some());
        repo.write("datum.toml", "[printer]\ndefault = \"neu\"\n");
        let l = load(&design, None);
        assert_eq!(codes(&l), ["E0713"], "{:?}", l.diagnostics);
        assert!(l.diagnostics[0].message.contains("no printer calibration"));
        repo.write(FILE, "[printer.neu]\n[[printer.neu.thread]]\nsize = 6\n");
        let l = load(&design, None);
        assert_eq!(codes(&l), ["E0711"], "{:?}", l.diagnostics);
        assert!(l.calibration.is_none());
        assert_eq!(l.files.len(), 2, "datum.toml and the printer file");
    }
}
