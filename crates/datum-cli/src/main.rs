//! The `datum` command-line compiler driver.
//!
//! Milestone 0 (zero OCCT): drive the full front end — lex → parse → typeck →
//! evaluate → static composition checks — over a `.datum` source file, and
//! render any diagnostics with `ariadne` (carets under the offending source).
//!
//! Subcommands:
//! - `datum check <FILE>` — compile and report. On success prints
//!   `OK: <part> compiled; N obligation(s) deferred to post-build` and exits `0`;
//!   on failure renders all diagnostics and exits `1`.
//! - `datum build <FILE>` — in M0, identical to `check` (no geometry export yet;
//!   Milestone 1 wires OCCT and produces a real solid file).
//! - `datum lex <FILE>` — print the token stream (front-end debugging).
//!
//! Exit codes: `0` if the program is accepted, `1` if it is rejected with hard
//! errors, `2` for usage / I/O problems (e.g. file not found). Malformed *input*
//! never panics — it is always reported as diagnostics.

use clap::{Parser, Subcommand};
use datum_core::diag::render_all;
use datum_core::pipeline::compile;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

/// datum cad — a compiler-style CAD DSL (Milestone 0: zero-OCCT front end).
#[derive(Parser, Debug)]
#[command(name = "datum", version, about)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand, Debug)]
enum Command {
    /// Type-check and compose-check a .datum source file (no output produced).
    ///
    /// Runs the full M0 pipeline and statically REJECTS malformed composition
    /// with localized errors. Geometry is stubbed; obligations are generated and
    /// deferred to post-build, not discharged.
    Check {
        /// The .datum source file to compile.
        file: PathBuf,

        /// Process target to compile against (e.g. `fdm`). Recorded for the
        /// static phase; obligation discharge against it is Milestone 2.
        #[arg(long)]
        target: Option<String>,
    },

    /// Build a .datum source file into a real solid and export it.
    ///
    /// Compiles the source (same checks as `check`), then lowers the IR to an
    /// OpenCascade b-rep and exports by the `-o` extension: `.stl` (mesh) or
    /// `.step`/`.stp` (b-rep). With no `-o`, behaves like `check`.
    Build {
        /// The .datum source file to compile.
        file: PathBuf,

        /// Output file. Extension selects the format: `.stl`, `.step`, `.stp`.
        #[arg(short, long)]
        output: Option<PathBuf>,

        /// STL meshing linear deflection in mm (smaller = finer). Ignored for STEP.
        #[arg(long, default_value_t = 0.1)]
        deflection: f64,

        /// Process target to compile against (e.g. `fdm`).
        #[arg(long)]
        target: Option<String>,
    },

    /// Print the token stream for a source file (front-end debugging).
    Lex {
        /// The .datum source file to tokenize.
        file: PathBuf,
    },
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    match cli.command {
        Command::Check { file, target: _ } => run_compile(&file),
        Command::Build {
            file,
            output,
            deflection,
            target: _,
        } => run_build(&file, output.as_deref(), deflection),
        Command::Lex { file } => run_lex(&file),
    }
}

/// Read a file to a string, reporting a clean error (no panic) on failure.
fn read_source(file: &PathBuf) -> Result<String, ExitCode> {
    match std::fs::read_to_string(file) {
        Ok(s) => Ok(s),
        Err(e) => {
            eprintln!("error: cannot read `{}`: {}", file.display(), e);
            Err(ExitCode::from(2))
        }
    }
}

/// Compile a source file through the full M0 pipeline and report the outcome.
///
/// On success: print `OK: <part> compiled; N obligation(s) deferred to
/// post-build` to stdout and exit `0`. On failure: render every diagnostic with
/// ariadne (carets) to stderr and exit `1`.
fn run_compile(file: &PathBuf) -> ExitCode {
    let source = match read_source(file) {
        Ok(s) => s,
        Err(code) => return code,
    };
    let filename = file.display().to_string();

    let result = compile(&source);

    if result.accepted() {
        // The deferral note (if any) is informational; the success line below is
        // the headline. We still surface any non-error diagnostics (e.g. the
        // "N obligations deferred" note rendered with its source caret) so the
        // user sees where the deferral originates.
        if !result.diagnostics.is_empty() {
            eprint!("{}", render_all(&result.diagnostics, &filename, &source));
        }
        let part = result.part_name().unwrap_or(&filename);
        let n = result.deferred_obligations;
        let plural = if n == 1 { "" } else { "s" };
        println!(
            "OK: {} compiled; {} obligation{} deferred to post-build",
            part, n, plural
        );
        ExitCode::SUCCESS
    } else {
        // Render all diagnostics (errors + any notes) in deterministic source
        // order with ariadne carets, to stderr.
        eprint!("{}", render_all(&result.diagnostics, &filename, &source));
        let errors = result
            .diagnostics
            .iter()
            .filter(|d| d.severity == datum_core::Severity::Error)
            .count();
        let plural = if errors == 1 { "" } else { "s" };
        eprintln!(
            "error: `{}` rejected with {} error{}",
            filename, errors, plural
        );
        ExitCode::FAILURE
    }
}

/// Compile, then (when `-o` is given) lower the IR to geometry and export it.
/// With no `-o`, this is exactly `check`.
fn run_build(file: &PathBuf, output: Option<&Path>, deflection: f64) -> ExitCode {
    let Some(output) = output else {
        return run_compile(file);
    };

    let source = match read_source(file) {
        Ok(s) => s,
        Err(code) => return code,
    };
    let filename = file.display().to_string();
    let result = compile(&source);

    if !result.accepted() {
        eprint!("{}", render_all(&result.diagnostics, &filename, &source));
        let errors = result
            .diagnostics
            .iter()
            .filter(|d| d.severity == datum_core::Severity::Error)
            .count();
        let plural = if errors == 1 { "" } else { "s" };
        eprintln!("error: `{}` rejected with {} error{}", filename, errors, plural);
        return ExitCode::FAILURE;
    }
    // Surface any non-error notes (e.g. the obligation-deferred note) with carets.
    if !result.diagnostics.is_empty() {
        eprint!("{}", render_all(&result.diagnostics, &filename, &source));
    }

    let Some(design) = result.design.as_ref() else {
        eprintln!("error: internal: compile succeeded but produced no IR to build");
        return ExitCode::from(2);
    };

    match export(design, output, deflection) {
        Ok(message) => {
            let n = result.deferred_obligations;
            let plural = if n == 1 { "" } else { "s" };
            println!("{message}");
            println!(
                "note: {} obligation{} deferred to post-build (discharge is Milestone 2)",
                n, plural
            );
            ExitCode::SUCCESS
        }
        Err(diags) => {
            if !diags.is_empty() {
                eprint!("{}", render_all(&diags, &filename, &source));
            }
            eprintln!("error: geometry build failed");
            ExitCode::FAILURE
        }
    }
}

/// Lower `design` and write it to `output`, choosing the format by extension.
/// Returns a human-readable success line, or diagnostics on failure.
#[cfg(feature = "occt")]
fn export(
    design: &datum_core::ir::Design,
    output: &Path,
    deflection: f64,
) -> Result<String, Vec<datum_core::Diagnostic>> {
    use datum_core::geom::{lower, GeometryBackend, GeometryError};
    use datum_occt::OcctBackend;

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend)?;

    let to_diag =
        |e: GeometryError| vec![e.into_diagnostic(datum_core::Span::new(0, 0))];
    let ext = output
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();

    match ext.as_str() {
        "stl" => {
            let tris = backend.write_stl(handle, output, deflection).map_err(to_diag)?;
            Ok(format!(
                "OK: wrote {} ({} triangles, {})",
                output.display(),
                tris,
                file_size(output)
            ))
        }
        "step" | "stp" => {
            backend.write_step(handle, output).map_err(to_diag)?;
            Ok(format!(
                "OK: wrote {} (STEP, {})",
                output.display(),
                file_size(output)
            ))
        }
        other => {
            eprintln!(
                "error: unsupported output extension `.{other}` (use .stl, .step, or .stp)"
            );
            Err(vec![])
        }
    }
}

/// Without the `occt` feature there is no kernel to build with.
#[cfg(not(feature = "occt"))]
fn export(
    _design: &datum_core::ir::Design,
    _output: &Path,
    _deflection: f64,
) -> Result<String, Vec<datum_core::Diagnostic>> {
    eprintln!(
        "error: this `datum` was built without OCCT (--no-default-features); \
         `build -o` needs the `occt` feature"
    );
    Err(vec![])
}

/// A human-readable byte size for `path`, or a fallback string.
#[cfg(feature = "occt")]
fn file_size(path: &Path) -> String {
    match std::fs::metadata(path) {
        Ok(m) => format!("{} bytes", m.len()),
        Err(_) => "size unknown".to_string(),
    }
}

fn run_lex(file: &PathBuf) -> ExitCode {
    let source = match read_source(file) {
        Ok(s) => s,
        Err(code) => return code,
    };
    let filename = file.display().to_string();

    let lexed = datum_core::lexer::lex(&source);
    for tok in &lexed.tokens {
        println!("{:?}", tok);
    }
    if !lexed.errors.is_empty() {
        eprint!("{}", render_all(&lexed.errors, &filename, &source));
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}
