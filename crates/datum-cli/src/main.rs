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
use std::path::PathBuf;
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

    /// Build a .datum source file. In M0 this is identical to `check`:
    /// geometry is stubbed and no file is exported (Milestone 1 wires OCCT and
    /// produces a real solid).
    Build {
        /// The .datum source file to compile.
        file: PathBuf,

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
        // `build` and `check` are the same in M0 (no export until Milestone 1).
        Command::Check { file, target: _ } => run_compile(&file),
        Command::Build { file, target: _ } => run_compile(&file),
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
