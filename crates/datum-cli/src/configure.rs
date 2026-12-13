//! What `datum configure` knows about a part function, and the ONE way its wrapper is
//! written. `--headless` and the viewer's parameter panel (`src/serve/`) both go through
//! here, so a wrapper saved from the panel is the one the command line writes.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use datum_core::ast::Program;
use datum_core::configure::{
    discover_args, parse_generated_wrapper, parse_value, render_wrapper, resolve_target, ArgModel,
    GENERATED_HEADER,
};
use datum_core::diag::{render_all_mapped, SourceMap};
use datum_core::units::Quantity;

/// Why nothing was written.
#[derive(Debug)]
pub(crate) struct Fail {
    /// What the command prints on stderr: diagnostics with their carets, then one `error:`
    /// line. Ends with a newline.
    pub report: String,
    /// 1: the source is wrong; 2: the invocation is.
    pub exit: u8,
}

impl Fail {
    fn usage(line: String) -> Self {
        Fail {
            report: format!("error: {line}\n"),
            exit: 2,
        }
    }

    pub(crate) fn print(&self) -> ExitCode {
        eprint!("{}", self.report);
        ExitCode::from(self.exit)
    }
}

/// A part function ready to be tuned.
pub(crate) struct Target {
    pub program: Program,
    sources: SourceMap,
    filename: String,
    /// The function's name in `program` (mangled for an imported module).
    pub symbol: String,
    pub model: ArgModel,
}

/// Load `file` the way `build` does and find the part function: `fn_name` (`part` or
/// `alias::part`), else what `fn main` emits first.
pub(crate) fn load(file: &Path, fn_name: Option<&str>, output: &Path) -> Result<Target, Fail> {
    let filename = file.display().to_string();

    // The module loader: every `import` resolved, imported names mangled, cross-module
    // paths rewritten — the flat program `build` would evaluate. A PREVIOUS generated
    // wrapper at `-o` (a sibling inside the entry module) is left out of this load, so
    // a stale one (e.g. its `import` no longer resolves) can always be regenerated.
    let stale_wrapper = std::fs::read_to_string(output)
        .ok()
        .filter(|t| t.contains(GENERATED_HEADER))
        .is_some()
        && !same_file(output, file);
    let loaded = if stale_wrapper {
        datum_core::module::load_with_sibling(file, output, "")
    } else {
        datum_core::module::load(file)
    };
    let sources = SourceMap::new(
        filename.clone(),
        loaded.source.clone(),
        loaded.files.clone(),
    );
    if loaded.has_errors() {
        return Err(Fail {
            report: format!(
                "{}error: `{filename}` rejected at load/parse time\n",
                render_all_mapped(&loaded.diagnostics, &sources)
            ),
            exit: 1,
        });
    }
    let program = loaded.program;

    // Resolve the part function: `--fn` (local or `alias::name`), else the FIRST
    // `emit` in `fn main` (local or `alias::name`).
    let target = resolve_target(&program, &loaded.entry_imports, fn_name).map_err(|e| {
        Fail::usage(match fn_name {
            Some(_) => format!("[{}] {}", e.code(), e.message()),
            None => "[E0473] no `--fn <name>` given and the first `emit` in \
                     `fn main` does not name a user function to configure"
                .to_string(),
        })
    })?;
    let model = discover_args(&program, &target.symbol)
        .map_err(|e| Fail::usage(format!("[{}] {}", e.code(), e.message())))?
        .for_target(&target);
    Ok(Target {
        program,
        sources,
        filename,
        symbol: target.symbol,
        model,
    })
}

/// What the wrapper pins before the user says anything: the FREE rows at their defaults. A
/// DERIVED row stays out, so it follows its formula.
pub(crate) fn default_pins(model: &ArgModel) -> BTreeMap<String, Quantity> {
    model
        .rows
        .iter()
        .filter(|row| !row.derived)
        .filter_map(|row| Some((row.name.clone(), row.default?)))
        .collect()
}

/// One pin, `value` as typed (`62.5mm`, `90deg`, `4`, `20N`, `12mm²`): its unit must be one
/// of the argument's dimension. `Err`: the `E0477` message.
pub(crate) fn parse_pin(model: &ArgModel, name: &str, value: &str) -> Result<Quantity, String> {
    let row = model
        .rows
        .iter()
        .find(|r| r.name == name)
        .ok_or_else(|| format!("`{name}` is not a tunable argument of `{}`", model.fn_name))?;
    parse_value(name, value, row.dim)
}

/// The pins the wrapper at `output` holds: the only record of an earlier session. `None`
/// without a file; a file that is not one of our wrappers is refused (E0479), because saving
/// would destroy it.
pub(crate) fn existing_pins(
    output: &Path,
    model: &ArgModel,
) -> Result<Option<BTreeMap<String, Quantity>>, Fail> {
    let Ok(existing) = std::fs::read_to_string(output) else {
        return Ok(None);
    };
    match parse_generated_wrapper(&existing, model) {
        Some(pins) => Ok(Some(pins)),
        None => Err(Fail::usage(format!(
            "[E0479] `{}` already exists and is not a `datum configure` \
             generated wrapper — refusing to overwrite a hand-written file; \
             choose a different `-o`",
            output.display()
        ))),
    }
}

/// A wrapper that was written.
#[derive(Debug)]
pub(crate) struct Written {
    /// `OK: wrote …`
    pub line: String,
    /// Set when the file lies where its own call cannot resolve.
    pub note: Option<String>,
}

/// Check and write the wrapper: the free rows at their defaults, overridden by `sets`.
/// Nothing is written unless it compiles next to `file`.
pub(crate) fn write_wrapper(
    file: &Path,
    output: &Path,
    target: &Target,
    sets: &BTreeMap<String, Quantity>,
) -> Result<Written, Fail> {
    let Target {
        program,
        sources,
        filename,
        symbol,
        model,
    } = target;
    let mut pinned = default_pins(model);
    pinned.extend(sets.iter().map(|(name, q)| (name.clone(), *q)));

    // E0478: a REQUIRED parameter (no default at all, not derived) with no pinned
    // value has nothing to write — the old silent-0mm hole.
    if let Some(row) = model
        .rows
        .iter()
        .find(|row| row.is_required() && !pinned.contains_key(&row.name))
    {
        return Err(Fail::usage(format!(
            "[E0478] required parameter `{}` of `{}` has no value — pass \
             `--set {}=<value>` or set it in the parameter panel",
            row.name, model.fn_name, row.name
        )));
    }

    // V5: a default that FAILS to evaluate (divide-by-zero, unit mismatch, …) is a
    // SOURCE error (exit 1) with its real span — what `datum build` would say — not
    // a usage code. Validate the pinned + derived resolution BEFORE the E0476
    // wrapper compile-check. `evaluate_for_configure` is pure datum-core (no OCCT).
    let errors: Vec<datum_core::Diagnostic> =
        datum_core::eval::evaluate_for_configure(program, symbol, &pinned)
            .diagnostics
            .into_iter()
            .filter(|d| d.severity == datum_core::Severity::Error)
            .collect();
    if !errors.is_empty() {
        return Err(Fail {
            report: format!(
                "{}error: `{filename}` rejected — a parameter default failed to evaluate\n",
                render_all_mapped(&errors, sources)
            ),
            exit: 1,
        });
    }

    let text = render_wrapper(model, &pinned);

    // Never destroy a hand-written file (or the input source itself — `configure
    // part.datum -o part.datum`). Checked BEFORE the compile-check, which would
    // otherwise judge the wrapper standing in for that very file.
    existing_pins(output, model)?;

    // Compile-check the wrapper as a SIBLING file of the entry module (the Go-style
    // folder, through the same module loader): its call resolves the part and its
    // `import` (an imported part) resolves against the entry's directory. A wrapper
    // that cannot resolve the part is E0476.
    let check = datum_core::pipeline::compile_path_with_sibling(file, output, &text);
    if !check.accepted() {
        return Err(Fail {
            report: format!(
                "{}error: [E0476] the generated wrapper does not compile against `{filename}` — \
                 put the part in its own single-module directory so the Go-style sibling \
                 resolves it\n",
                render_all_mapped(&check.diagnostics, &check.source_map(filename))
            ),
            exit: 1,
        });
    }

    std::fs::write(output, &text)
        .map_err(|e| Fail::usage(format!("cannot write `{}`: {e}", output.display())))?;

    // The wrapper is a Go-style SIBLING: its call (and its `import`, written relative
    // to the entry module's directory) resolve only when it is saved in that folder.
    let module_dir = if file.is_dir() {
        Some(file.to_path_buf())
    } else {
        folder_of(file)
    };
    let note = match (module_dir, folder_of(output)) {
        (Some(module), Some(out)) if !same_file(&module, &out) => Some(format!(
            "note: `{}` is not in the entry module's folder `{}`: the wrapper is a Go-style \
             sibling — move it there for `{}_configured()` (and its import) to resolve",
            output.display(),
            module.display(),
            model.fn_name
        )),
        _ => None,
    };
    Ok(Written {
        line: format!(
            "OK: wrote {} — fn {}_configured() pins {} argument(s)",
            output.display(),
            model.fn_name,
            pinned.len()
        ),
        note,
    })
}

/// The folder a file lies in, `.` for a bare name.
fn folder_of(file: &Path) -> Option<PathBuf> {
    file.parent().map(|p| {
        if p.as_os_str().is_empty() {
            PathBuf::from(".")
        } else {
            p.to_path_buf()
        }
    })
}

/// Whether two paths name the same file / directory on disk (canonicalized; a path
/// that cannot be resolved is never "the same").
fn same_file(a: &Path, b: &Path) -> bool {
    match (std::fs::canonicalize(a), std::fs::canonicalize(b)) {
        (Ok(x), Ok(y)) => x == y,
        _ => false,
    }
}
