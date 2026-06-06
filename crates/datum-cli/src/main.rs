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
//! - `datum build <FILE>` — compile, lower to a real OCCT b-rep, and export by the
//!   `-o` extension (`.stl`/`.step`). After a successful build it ALSO discharges
//!   the deferred obligations against the built geometry (Milestone 2): each is
//!   reported PASS / FAIL / INDETERMINATE with a measured-vs-required caret, and a
//!   hard FAIL makes the command exit nonzero. The exported file is still written.
//! - `datum verify <FILE>` — compile and discharge obligations only (no export):
//!   build the geometry, MEASURE it, report per-obligation, exit nonzero on a hard
//!   FAIL.
//! - `datum lex <FILE>` — print the token stream (front-end debugging).
//!
//! Exit codes:
//!  - `0` — the program is accepted (and, where obligations are discharged, none
//!    hard-fails). An INDETERMINATE obligation is a SOFT fail: reported loudly, but
//!    still exit `0` by default (the export succeeded, nothing confidently violated).
//!  - `1` — the program is rejected with hard errors, OR an obligation HARD-fails.
//!  - `2` — a usage / I/O problem (file not found, an unknown `-o` extension), OR —
//!    with `build/verify --strict` — an INDETERMINATE obligation (a DISTINCT code
//!    from the hard-fail `1`, so CI can tell "unmeasured" from "violated").
//!
//! Malformed *input* never panics — it is always reported as diagnostics.

use clap::{Parser, Subcommand};
use datum_core::diag::render_all;
use datum_core::manufacture::{
    route_report, EmittedPart, PartReport, Reason, RouteReport, Verdict,
};
use datum_core::pipeline::{compile_path, CompileResult};
use datum_core::Diagnostic;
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
    /// `.step`/`.stp` (b-rep). After exporting, it discharges the deferred
    /// obligations against the built geometry (Milestone 2) and exits nonzero if
    /// any hard-FAILs. With no `-o`, behaves like `check`.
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

        /// Skip post-build obligation discharge (export only). By default `build`
        /// discharges obligations against the built geometry.
        #[arg(long)]
        no_check_obligations: bool,

        /// Flip the exit code to nonzero when any emitted part is NOT MANUFACTURABLE
        /// by its effective process (the static M10 classifier). Off by default (the
        /// manufacturability block is a non-fatal report).
        #[arg(long)]
        fail_on_unmanufacturable: bool,

        /// Treat an INDETERMINATE obligation as a failure: exit 2 (distinct from a
        /// hard-FAIL's exit 1) when any obligation could not be confidently measured.
        /// By default an indeterminate is a SOFT fail (reported loudly, exit 0 — the
        /// export still succeeded). Use this in CI so an unmeasured obligation cannot
        /// be silently green-lit.
        #[arg(long)]
        strict: bool,
    },

    /// Compile and discharge obligations against built geometry (no export).
    ///
    /// Runs the full front end, lowers the IR to a real OpenCascade b-rep, MEASURES
    /// it, and discharges each deferred obligation: reports PASS / FAIL /
    /// INDETERMINATE with measured-vs-required and a source caret. Exits nonzero if
    /// any obligation hard-FAILs.
    ///
    /// Also prints a NON-FATAL static manufacturability block (per-part: class +
    /// verdict). `--fail-on-unmanufacturable` flips the exit code to nonzero when any
    /// part is NOT MANUFACTURABLE.
    Verify {
        /// The .datum source file to verify.
        file: PathBuf,

        /// Process target to verify against (e.g. `fdm`).
        #[arg(long)]
        target: Option<String>,

        /// Flip the exit code to nonzero when any emitted part is NOT MANUFACTURABLE
        /// by its effective process (the static M10 classifier). Off by default (the
        /// manufacturability block is a non-fatal report).
        #[arg(long)]
        fail_on_unmanufacturable: bool,

        /// Treat an INDETERMINATE obligation as a failure: exit 2 (distinct from a
        /// hard-FAIL's exit 1) when any obligation could not be confidently measured.
        /// By default an indeterminate is a SOFT fail (reported loudly, exit 0). Use
        /// this in CI so an unmeasured obligation cannot be silently green-lit.
        #[arg(long)]
        strict: bool,
    },

    /// Statically analyze each emitted part's MANUFACTURABILITY by its process (M10).
    ///
    /// Kernel-FREE: compiles the source, classifies each emitted deliverable
    /// (Axisymmetric / Prismatic / Freeform) by its construction, and reports — per
    /// its effective process (fdm/sla/cnc_mill/turning/casting) — whether it is
    /// MANUFACTURABLE / NOT MANUFACTURABLE / INDETERMINATE, with a localized reason +
    /// a concrete fix for every NOT line. Exits nonzero IFF any part is NOT
    /// MANUFACTURABLE; an INDETERMINATE is a SOFT fail (reported loudly, exit 0),
    /// mirroring `verify`. The tool-reach and chuckability checks are conservative,
    /// clearly-labelled APPROXIMATIONS; an undecidable verdict is never a fabricated
    /// PASS.
    Manufacture {
        /// The .datum source file to analyze.
        file: PathBuf,
    },

    /// Solve the assembly and report its instructions, loose/collision verdicts,
    /// fastener ACCESSIBILITY, and collision-free INSERTION ORDER.
    ///
    /// Compiles the source (same checks as `check`), then derives every sub-part's
    /// position from the connector graph (propagated from the ground part), runs the
    /// no-loose-parts (DOF) check, the pairwise assembly-collision check, the
    /// fastener/tool ACCESSIBILITY check (per bolted fastener: REACHABLE /
    /// OBSTRUCTED-by-part), and the collision-free INSERTION-ORDER search (the
    /// ordered part list, or the blocked parts), all in the solved positions, and
    /// prints a deterministic, ordered assembly instruction sequence. Exits nonzero
    /// if any part is LOOSE, any pair COLLIDES, any fastener is OBSTRUCTED, or no
    /// insertion order exists.
    Assembly {
        /// The .datum source file to analyze.
        file: PathBuf,
    },

    /// Choose a design PARAM or a MATERIAL from declared constraints (Milestone 5).
    ///
    /// Two modes, selected by the flags:
    ///
    ///  - PARAM SEARCH (`--var <param> --range <lo>..<hi> --minimize|--maximize
    ///    <param|mass>`): vary the named param over the range and find the OPTIMAL
    ///    value that is FEASIBLE — i.e. the override compiles AND every obligation
    ///    discharges to PASS. A deterministic coarse-sample + bisection on the
    ///    feasible-interval boundary; an INDETERMINATE obligation is treated
    ///    conservatively as infeasible (we never ship an uncertain-thin wall) but
    ///    reported distinctly. Exits nonzero if no feasible value exists.
    ///
    ///  - MATERIAL SELECTION (`--material <mass-budget-grams>`): for the FIXED
    ///    geometry, pick the tabulated material that meets the mass budget while
    ///    minimizing relative cost. Exits nonzero if no material meets the budget.
    ///
    /// In-language `optimize` declarations are a v2 concern; the config lives here.
    Optimize {
        /// The .datum source file to optimize.
        file: PathBuf,

        /// PARAM SEARCH: the name of the top-level `param` to vary.
        #[arg(long, value_name = "PARAM", requires = "range")]
        var: Option<String>,

        /// PARAM SEARCH: the inclusive range `<lo>..<hi>` (param canonical unit, mm
        /// for a Length). E.g. `--range 4.0..12.0`.
        #[arg(long, value_name = "LO..HI", requires = "var")]
        range: Option<String>,

        /// PARAM SEARCH: minimize the objective — `param` (the param value itself,
        /// e.g. the thinnest wall) or `mass` (volume * density of `--material-name`).
        #[arg(long, value_name = "param|mass", conflicts_with = "maximize")]
        minimize: Option<String>,

        /// PARAM SEARCH: maximize the objective — `param` or `mass`.
        #[arg(long, value_name = "param|mass", conflicts_with = "minimize")]
        maximize: Option<String>,

        /// The material name for a `mass` objective or for material selection
        /// (e.g. `PLA`, `ABS`, `Aluminium 6061`, `Steel (mild)`). Defaults to PLA.
        #[arg(long, value_name = "NAME", default_value = "PLA")]
        material_name: String,

        /// MATERIAL SELECTION: a mass budget in GRAMS. Picks the cheapest tabulated
        /// material whose mass (volume * density) at the fixed geometry is within
        /// the budget. Mutually exclusive with the param-search flags.
        #[arg(
            long,
            value_name = "GRAMS",
            conflicts_with_all = ["var", "range", "minimize", "maximize"]
        )]
        material: Option<f64>,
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
            no_check_obligations,
            fail_on_unmanufacturable,
            strict,
        } => run_build(
            &file,
            output.as_deref(),
            deflection,
            !no_check_obligations,
            fail_on_unmanufacturable,
            strict,
        ),
        Command::Verify {
            file,
            target: _,
            fail_on_unmanufacturable,
            strict,
        } => run_verify(&file, fail_on_unmanufacturable, strict),
        Command::Manufacture { file } => run_manufacture(&file),
        Command::Assembly { file } => run_assembly(&file),
        Command::Optimize {
            file,
            var,
            range,
            minimize,
            maximize,
            material_name,
            material,
        } => run_optimize(
            &file,
            var.as_deref(),
            range.as_deref(),
            minimize.as_deref(),
            maximize.as_deref(),
            &material_name,
            material,
        ),
        Command::Lex { file } => run_lex(&file),
    }
}

/// Read a file to a string, reporting a clean error (no panic) on failure.
fn read_source(file: &Path) -> Result<String, ExitCode> {
    match std::fs::read_to_string(file) {
        Ok(s) => Ok(s),
        Err(e) => {
            eprintln!("error: cannot read `{}`: {}", file.display(), e);
            Err(ExitCode::from(2))
        }
    }
}

/// Compile a `.datum` FILE or a MODULE DIRECTORY (LANGUAGE v2) through the full
/// pipeline, returning the [`CompileResult`]. The result carries the COMBINED
/// source the module loader produced; every diagnostic span indexes into it, so the
/// caller renders against `result.source` (NOT a re-read of the entry file).
fn compile_input(file: &Path) -> CompileResult {
    compile_path(file)
}

/// Render the success headline listing EVERY emitted deliverable with its name and
/// EFFECTIVE fabrication process (the part's `process` if set, else `main`'s default
/// — exactly what [`datum_core::eval::EmittedDeliverable::process`] resolves to).
/// This makes the M6 per-part `process` feature observable: a build with two emits
/// of different processes prints both, not just the first.
///
/// - one deliverable:   `OK: <name> [<process>] compiled`
/// - many deliverables: `OK: compiled N deliverables: a [p1], b [p2]`
/// - none (a process default but no emit cannot reach here — the entry check rejects
///   it — so we keep a defensive fallback to the filename).
fn describe_deliverables(result: &CompileResult, filename: &str) -> String {
    let proc_of = |p: &Option<String>| p.as_deref().unwrap_or("(default)").to_string();
    // A composite Part (built by `assembly(...)`) is annotated with its make-up so
    // the connector-derived composition is visible at a glance; `datum assembly`
    // prints the derived positions. A plain solid / standard part gets no suffix.
    let compose_of = |e: &datum_core::eval::EmittedDeliverable| -> String {
        match (result.design.as_ref(), e.part) {
            (Some(design), Some(pid)) => {
                let part = &design.parts[pid.0];
                if part.is_leaf() {
                    String::new()
                } else {
                    format!(
                        " {{assembly: {} parts joined by {} connector(s); positions derived — see `datum assembly`}}",
                        part.children().len(),
                        part.connectors().len()
                    )
                }
            }
            _ => String::new(),
        }
    };
    match result.emits.as_slice() {
        [] => format!("OK: {} compiled", filename),
        [one] => format!(
            "OK: {} [{}]{} compiled",
            one.name,
            proc_of(&one.process),
            compose_of(one)
        ),
        many => {
            let list = many
                .iter()
                .map(|e| format!("{} [{}]{}", e.name, proc_of(&e.process), compose_of(e)))
                .collect::<Vec<_>>()
                .join(", ");
            format!("OK: compiled {} deliverables: {}", many.len(), list)
        }
    }
}

/// The trailing `; default process <p>` note, when `fn main` set a build default
/// process. Empty when none was set (every emit then carries its own resolved
/// process already shown by [`describe_deliverables`]).
fn describe_default_process(result: &CompileResult) -> String {
    match &result.default_process {
        Some(p) => format!("; default process {p}"),
        None => String::new(),
    }
}

/// Compile a source file through the full M0 pipeline and report the outcome.
///
/// On success: print `OK: <part> compiled; N obligation(s) deferred to
/// post-build` to stdout and exit `0`. On failure: render every diagnostic with
/// ariadne (carets) to stderr and exit `1`.
fn run_compile(file: &Path) -> ExitCode {
    let filename = file.display().to_string();
    let result = compile_input(file);
    let source = result.source.clone();

    if result.accepted() {
        // The deferral note (if any) is informational; the success line below is
        // the headline. We still surface any non-error diagnostics (e.g. the
        // "N obligations deferred" note rendered with its source caret) so the
        // user sees where the deferral originates.
        if !result.diagnostics.is_empty() {
            eprint!("{}", render_all(&result.diagnostics, &filename, &source));
        }
        // Report EVERY emitted deliverable with its name and EFFECTIVE process (the
        // per-part `process` if set, else `main`'s default), so the M6 per-part
        // process is observable, not just the first emit.
        let n = result.deferred_obligations;
        let plural = if n == 1 { "" } else { "s" };
        println!(
            "{}; {} obligation{} deferred to post-build{}",
            describe_deliverables(&result, &filename),
            n,
            plural,
            describe_default_process(&result),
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
/// With no `-o`, this is exactly `check`. When `check_obligations` is set (the
/// default), it ALSO discharges the deferred obligations against the built
/// geometry after exporting, exiting nonzero if any hard-FAILs (the export still
/// happens — a failed obligation reports a real, built solid that violates it).
fn run_build(
    file: &Path,
    output: Option<&Path>,
    deflection: f64,
    check_obligations: bool,
    fail_on_unmanufacturable: bool,
    strict: bool,
) -> ExitCode {
    let Some(output) = output else {
        return run_compile(file);
    };

    // Validate the `-o` extension BEFORE compiling/building so an unknown extension
    // is a clean USAGE error (exit 2), not a confusing kernel error after a full
    // build. (E0560 — a plain stderr usage message, no source span.)
    if let Err(code) = validate_output_extension(output) {
        return code;
    }

    let filename = file.display().to_string();
    let result = compile_input(file);
    let source = result.source.clone();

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

    // Surface every deliverable + its effective process (the M6 per-part process)
    // alongside the export.
    println!(
        "{}{}",
        describe_deliverables(&result, &filename),
        describe_default_process(&result)
    );

    // The exported STL/STEP carries the solved poses; if an even-driven gear chain
    // tilted the layout off-axis, warn BEFORE writing so the bent train isn't shipped
    // silently (the meshes are still interference-free — this is a pose, not a mesh,
    // defect).
    emit_layout_warnings(design, &filename, &source);

    // Pin the export to the FIRST emitted deliverable's shape when one is recorded
    // (the documented "first emit is the default deliverable"). The `assembly_root`
    // heuristic (last un-consumed shape) can pick the WRONG artifact when there are
    // multiple emits or a trailing shape, so we prefer the emit's recorded shape and
    // only fall back to assembly_root when no emit shape exists (e.g. a purchased
    // part). [E0560-adjacent: emit export control.]
    let export_shape = result.emits.iter().find_map(|e| e.shape);
    let build_exit = match export(design, output, deflection, export_shape) {
        Ok(message) => {
            println!("{message}");
            // Discharge obligations against the built geometry (Milestone 2). The
            // file is already written; a hard FAIL still flips the exit code.
            if check_obligations {
                discharge_obligations(design, &filename, &source, strict)
            } else {
                let n = result.deferred_obligations;
                let plural = if n == 1 { "" } else { "s" };
                println!(
                    "note: {} obligation{} not discharged (--no-check-obligations)",
                    n, plural
                );
                ExitCode::SUCCESS
            }
        }
        Err(diags) => {
            if !diags.is_empty() {
                eprint!("{}", render_all(&diags, &filename, &source));
            }
            eprintln!("error: geometry build failed");
            ExitCode::FAILURE
        }
    };

    // NON-FATAL static manufacturability report (M10): a short block, printed after
    // the build/discharge so it never interferes with the export. By default it does
    // not affect the exit code; `--fail-on-unmanufacturable` flips it to nonzero when
    // any part is NOT MANUFACTURABLE. (A geometry-build/discharge failure already
    // dominates; we only ESCALATE a successful build, never demote a failed one.)
    let any_unmanufacturable = report_manufacturability(&result, design, &filename, &source);
    fold_manufacturability(build_exit, any_unmanufacturable, fail_on_unmanufacturable)
}

/// Fold the static-manufacturability outcome into a base exit code: return FAILURE
/// when `--fail-on-unmanufacturable` is set AND some part is NOT MANUFACTURABLE,
/// otherwise pass `base` through unchanged. (This both ESCALATES a clean build to
/// failure and leaves an already-failed build failed; without the flag the
/// manufacturability block is a pure non-fatal report.)
fn fold_manufacturability(
    base: ExitCode,
    any_unmanufacturable: bool,
    fail_on_unmanufacturable: bool,
) -> ExitCode {
    if fail_on_unmanufacturable && any_unmanufacturable {
        ExitCode::FAILURE
    } else {
        base
    }
}

/// Compile, build geometry, and discharge obligations only (no export). Exits
/// nonzero on a rejected program or a hard-FAILing obligation. Also prints a
/// NON-FATAL static manufacturability block; `--fail-on-unmanufacturable` escalates
/// a NOT MANUFACTURABLE part to a nonzero exit.
fn run_verify(file: &Path, fail_on_unmanufacturable: bool, strict: bool) -> ExitCode {
    let filename = file.display().to_string();
    let result = compile_input(file);
    let source = result.source.clone();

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
    if !result.diagnostics.is_empty() {
        eprint!("{}", render_all(&result.diagnostics, &filename, &source));
    }
    // Surface every deliverable + its effective process before discharging, so the
    // M6 per-part process is visible in `verify` too.
    println!(
        "{}{}",
        describe_deliverables(&result, &filename),
        describe_default_process(&result)
    );

    let Some(design) = result.design.as_ref() else {
        eprintln!("error: internal: compile succeeded but produced no IR to verify");
        return ExitCode::from(2);
    };
    // A tilted gear chain still discharges (meshes are interference-free), so warn
    // about the off-axis layout here rather than let `verify` pass it silently.
    emit_layout_warnings(design, &filename, &source);
    let discharge_exit = discharge_obligations(design, &filename, &source, strict);

    // NON-FATAL static manufacturability report (M10), after discharge so it does not
    // interfere. By default it does not affect the exit code; the flag escalates a
    // NOT MANUFACTURABLE part to nonzero.
    let any_unmanufacturable = report_manufacturability(&result, design, &filename, &source);
    fold_manufacturability(discharge_exit, any_unmanufacturable, fail_on_unmanufacturable)
}

/// Build the [`EmittedPart`] driver inputs from a [`CompileResult`]'s emitted
/// deliverables — a dependency-free mirror of [`datum_core::eval::EmittedDeliverable`]
/// the static manufacturability classifier consumes. In deliverable (source) order,
/// so the report is deterministic.
fn emitted_parts(result: &CompileResult) -> Vec<EmittedPart> {
    result
        .emits
        .iter()
        .map(|e| EmittedPart {
            name: e.name.clone(),
            shape: e.shape,
            process: e.process.clone(),
            plan: e.plan.clone(),
            span: e.span,
        })
        .collect()
}

/// Map a part report to a localized diagnostic so its disqualifying builder gets an
/// ariadne caret: NOT MANUFACTURABLE -> error, INDETERMINATE -> warning, MANUFACTURABLE
/// -> note. The message is the headline reason; the span is the builder span (with the
/// deliverable/emit span as the fallback the report already resolved).
fn manufacture_diagnostic(r: &PartReport) -> Diagnostic {
    let head = r
        .reasons
        .first()
        .map(|x| x.text.clone())
        .unwrap_or_else(|| r.verdict.tag().to_string());
    let span = r.reasons.first().map(|x| x.span).unwrap_or(r.span);
    match r.verdict {
        Verdict::NotManufacturable => Diagnostic::error(head, span).with_code("E0500"),
        Verdict::Indeterminate => Diagnostic::warning(head, span).with_code("D0500"),
        Verdict::Manufacturable => Diagnostic::note(head, span).with_code("M0500"),
    }
}

/// The static manufacturability analysis for ONE emitted deliverable: either a
/// multi-step ROUTING (`part.process = route(...)`) carrying real per-step verdicts,
/// or a SINGLE-process report. Computed once via the SAME entry points the standalone
/// `datum manufacture` command uses ([`route_report`] for a plan, [`manufacture::report`]
/// otherwise), so the `build`/`verify` manufacturability block and the `manufacture`
/// command can never disagree — a multi-step-routed part gets a real per-step verdict
/// in BOTH paths, not a single-process verdict against the whole union.
enum EmitVerdict {
    /// A routed deliverable's full numbered routing report.
    Routed(RouteReport),
    /// A single-process deliverable's per-part report.
    Single(PartReport),
}

impl EmitVerdict {
    /// The overall verdict (a routing folds its member verdicts into one).
    fn verdict(&self) -> Verdict {
        match self {
            EmitVerdict::Routed(rr) => rr.verdict,
            EmitVerdict::Single(r) => r.verdict,
        }
    }

    /// The localized diagnostics (carets) for this deliverable.
    fn diagnostics(&self) -> Vec<Diagnostic> {
        match self {
            EmitVerdict::Routed(rr) => route_diagnostics(rr),
            EmitVerdict::Single(r) => vec![manufacture_diagnostic(r)],
        }
    }
}

/// Analyze ONE emitted deliverable for manufacturability, branching on whether it
/// declares a multi-step routing — EXACTLY as [`run_manufacture`] does. A part with a
/// plan is verified step-by-step (real chuckability / tool-reach per step, folded into
/// the route verdict); a part with no plan keeps the single-process verdict. This is
/// the ONE place the branch lives, so every caller (the `manufacture` command and the
/// `build`/`verify` block) stays consistent.
fn analyze_emit(design: &datum_core::ir::Design, emit: &EmittedPart) -> EmitVerdict {
    match &emit.plan {
        Some(steps) => EmitVerdict::Routed(route_report(
            design,
            &emit.name,
            emit.shape,
            steps,
            emit.span,
        )),
        None => EmitVerdict::Single(datum_core::manufacture::report(design, emit)),
    }
}

/// Print a SHORT, non-fatal manufacturability block for `build`/`verify` (a one-line
/// verdict per part + a tally), and return whether ANY part is NOT MANUFACTURABLE so
/// the caller can honor `--fail-on-unmanufacturable`. Routed deliverables are verified
/// step-by-step via [`analyze_emit`] (the SAME path the standalone `manufacture`
/// command uses) — so a correctly-routed turn->mill part is NOT false-failed against
/// its whole union by a single-process verdict. Never affects the exit code on its own.
fn report_manufacturability(
    result: &CompileResult,
    design: &datum_core::ir::Design,
    filename: &str,
    source: &str,
) -> bool {
    let emits = emitted_parts(result);
    if emits.is_empty() {
        return false;
    }

    let mut manufacturable = 0usize;
    let mut not = 0usize;
    let mut indeterminate = 0usize;
    let mut diags: Vec<Diagnostic> = Vec::new();
    println!("manufacturability (static, by process):");
    for emit in &emits {
        let ev = analyze_emit(design, emit);
        match ev.verdict() {
            Verdict::Manufacturable => manufacturable += 1,
            Verdict::NotManufacturable => not += 1,
            Verdict::Indeterminate => indeterminate += 1,
        }
        // One terse row per deliverable. A routed part names its routing (the
        // per-step detail is in the carets + the full `manufacture` command); a
        // single-process part keeps the M10 one-liner.
        match &ev {
            EmitVerdict::Routed(rr) => {
                println!(
                    "  {} | {} [route: {}] — {}",
                    rr.verdict.tag(),
                    rr.name,
                    rr.steps.join(" -> "),
                    route_headline(rr)
                );
            }
            EmitVerdict::Single(r) => {
                let head = r.reasons.first().map(|x| x.text.as_str()).unwrap_or("");
                println!("  {} | {} [{}] — {}", r.verdict.tag(), r.name, r.process, head);
            }
        }
        diags.extend(ev.diagnostics());
    }
    println!(
        "manufacture: {} part(s) manufacturable, {} not, {} indeterminate",
        manufacturable, not, indeterminate
    );
    if !diags.is_empty() {
        eprint!("{}", render_all(&diags, filename, source));
    }
    not > 0
}

/// A one-line headline for a routing's overall verdict, derived from the REAL per-step
/// results (not a fabricated "all chuckable" claim). Shared by the terse `build`/`verify`
/// block; the full numbered routing is printed by [`print_route_report`].
fn route_headline(rr: &RouteReport) -> String {
    let real_steps = rr
        .step_reports
        .iter()
        .filter(|s| s.process != "(verify)")
        .count();
    match rr.verdict {
        Verdict::Manufacturable => format!("route: {real_steps} step(s), OK"),
        Verdict::NotManufacturable => rr
            .step_reports
            .iter()
            .find(|s| s.verdict == Verdict::NotManufacturable)
            .map(|s| format!("route: step {} FAILED — {}", s.index, s.reason.text))
            .unwrap_or_else(|| "route: NOT MANUFACTURABLE".to_string()),
        Verdict::Indeterminate => rr
            .step_reports
            .iter()
            .find(|s| s.verdict == Verdict::Indeterminate)
            .map(|s| format!("route: INDETERMINATE — {}", s.reason.text))
            .unwrap_or_else(|| "route: INDETERMINATE (never a fabricated pass)".to_string()),
    }
}

/// Statically analyze each emitted part's MANUFACTURABILITY by its effective process
/// (Milestone 10). Kernel-FREE: compiles, classifies, and prints a per-part report.
/// Exits nonzero IFF any part is NOT MANUFACTURABLE; an INDETERMINATE is a soft fail
/// (reported loudly, exit 0), mirroring `verify`/discharge. Never fabricates a PASS.
fn run_manufacture(file: &Path) -> ExitCode {
    let filename = file.display().to_string();
    let result = compile_input(file);
    let source = result.source.clone();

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
    if !result.diagnostics.is_empty() {
        eprint!("{}", render_all(&result.diagnostics, &filename, &source));
    }

    let Some(design) = result.design.as_ref() else {
        eprintln!("error: internal: compile succeeded but produced no IR to analyze");
        return ExitCode::from(2);
    };

    let emits = emitted_parts(&result);
    if emits.is_empty() {
        println!("manufacture: no emitted parts to analyze");
        return ExitCode::SUCCESS;
    }

    // A deliverable that declares a multi-step routing (`part.process = route(...)`)
    // is reported as a NUMBERED routing (Milestone 11); a single-process deliverable
    // keeps the M10 per-part report byte-for-byte. We walk emits in source order so
    // both kinds interleave deterministically, then collect a tally + carets.
    let mut manufacturable = 0usize;
    let mut not = 0usize;
    let mut indeterminate = 0usize;
    let mut diags: Vec<Diagnostic> = Vec::new();

    for emit in &emits {
        // The SAME branch the `build`/`verify` block uses ([`analyze_emit`]): a routed
        // deliverable is verified step-by-step; a single-process one keeps the M10
        // report. One source of truth, so the two paths can never disagree.
        let ev = analyze_emit(design, emit);
        match ev.verdict() {
            Verdict::Manufacturable => manufacturable += 1,
            Verdict::NotManufacturable => not += 1,
            Verdict::Indeterminate => indeterminate += 1,
        }
        match &ev {
            EmitVerdict::Routed(rr) => print_route_report(rr),
            EmitVerdict::Single(report) => print_single_manufacture_report(report),
        }
        diags.extend(ev.diagnostics());
    }

    if !diags.is_empty() {
        eprint!("{}", render_all(&diags, &filename, &source));
    }
    println!(
        "manufacture: {} part(s) manufacturable, {} not, {} indeterminate",
        manufacturable, not, indeterminate
    );

    if not > 0 {
        eprintln!(
            "error: {} part(s) are NOT MANUFACTURABLE by their effective process",
            not
        );
        ExitCode::FAILURE
    } else {
        if indeterminate > 0 {
            eprintln!(
                "warning: {} part(s) could not be confidently classified manufacturable \
                 (indeterminate — never a fabricated pass)",
                indeterminate
            );
        }
        ExitCode::SUCCESS
    }
}

/// Print ONE single-process deliverable's manufacturability block (the M10 format),
/// factored out of [`print_manufacture_report`] so a routed deliverable can be
/// interleaved with single-process ones in source order.
fn print_single_manufacture_report(r: &PartReport) {
    println!("PROCESS {} | {}", r.process, r.name);
    println!("  class: {}", r.class.describe());
    if let Some(head) = r.reasons.first() {
        println!("  {}: {}", r.verdict.tag(), head.text);
        if let Some(fix) = &head.fix {
            println!("    fix: {fix}");
        }
    } else {
        println!("  {}", r.verdict.tag());
    }
    for extra in r.reasons.iter().skip(1) {
        println!("    note: {}", extra.text);
        if let Some(fix) = &extra.fix {
            println!("    fix: {fix}");
        }
    }
}

/// Print a multi-step ROUTING for a routed deliverable (Milestone 11), mirroring the
/// "Assembly instructions:" idiom: a header naming the route, then a numbered step
/// list (process: what it makes — verdict), then a summary line. Per-step
/// chuckability is explicit (turning grips the OD, milling clamps a flat / the
/// turned OD) — the whole point of multi-step verification.
fn print_route_report(rr: &RouteReport) {
    println!("Routing for {} [{}]:", rr.name, rr.steps.join(" -> "));
    // The real fabrication steps are those whose process is a routing step (the
    // trailing "(verify)" pseudo-step, if any, carries the undecomposable note).
    let real_steps: Vec<&_> = rr
        .step_reports
        .iter()
        .filter(|s| s.process != "(verify)")
        .collect();
    for s in &real_steps {
        let tag = match s.verdict {
            Verdict::Manufacturable => "OK",
            Verdict::NotManufacturable => "FAIL",
            Verdict::Indeterminate => "INDETERMINATE",
        };
        println!("  {}. {}: {} — {}", s.index, s.process, s.made, tag);
    }
    match rr.verdict {
        Verdict::Manufacturable => {
            // HONEST headline: state only what the per-step verdicts back. The route
            // is Manufacturable iff EVERY step was evaluated Manufacturable, which for
            // a physical-clamping step (turning grips the OD, milling clamps a flat /
            // the turned OD) means it was actually found chuckable by the per-step
            // `verdict_turning`/`verdict_cnc_mill` check route_report now runs. We do
            // NOT fabricate a grip/reach conclusion the RouteReport does not carry.
            println!("route: {} step(s), OK", real_steps.len());
        }
        Verdict::NotManufacturable => {
            // Name the first failing step.
            if let Some(fail) = rr
                .step_reports
                .iter()
                .find(|s| s.verdict == Verdict::NotManufacturable)
            {
                println!("route: step {} FAILED — {}", fail.index, fail.reason.text);
            } else {
                println!("route: NOT MANUFACTURABLE");
            }
        }
        Verdict::Indeterminate => {
            // Surface the undecomposable note (the trailing pseudo-step) if present.
            if let Some(note) = rr
                .step_reports
                .iter()
                .find(|s| s.verdict == Verdict::Indeterminate)
            {
                println!("route: INDETERMINATE — {}", note.reason.text);
            } else {
                println!("route: INDETERMINATE (never a fabricated pass)");
            }
        }
    }
}

/// Map a routing's steps to localized diagnostics for the carets: a FAILED step is
/// an error (E0521), the undecomposable Indeterminate note is a warning (D0520), a
/// clean route is a single note. In step order, so the carets are deterministic.
fn route_diagnostics(rr: &RouteReport) -> Vec<Diagnostic> {
    let reason_to_diag = |r: &Reason, verdict: Verdict| match verdict {
        Verdict::NotManufacturable => Diagnostic::error(r.text.clone(), r.span).with_code("E0521"),
        Verdict::Indeterminate => Diagnostic::warning(r.text.clone(), r.span).with_code("D0520"),
        Verdict::Manufacturable => Diagnostic::note(r.text.clone(), r.span).with_code("M0520"),
    };
    rr.step_reports
        .iter()
        .map(|s| reason_to_diag(&s.reason, s.verdict))
        .collect()
}

/// Compile, derive the connector-based assembly, and report it (Milestone 4):
/// print the deterministic assembly instructions, then the no-loose-parts (DOF)
/// verdict, the pairwise assembly-collision verdict, the fastener/tool
/// ACCESSIBILITY verdict (per bolted fastener: REACHABLE / OBSTRUCTED-by-part), and
/// the collision-free INSERTION ORDER (the ordered part list, or the blocked
/// parts). Exits:
///   - `1` if the program is rejected, OR any part is LOOSE, OR any pair COLLIDES,
///     OR any fastener is OBSTRUCTED, OR no insertion order exists;
///   - `0` otherwise (an indeterminate collision / accessibility / order result is a
///     soft fail — reported loudly, but does not on its own flip the exit code,
///     mirroring `verify`).
fn run_assembly(file: &Path) -> ExitCode {
    use datum_core::assembly::{build_graph, instructions, loose_parts, solve};

    let filename = file.display().to_string();
    let result = compile_input(file);
    let source = result.source.clone();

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
    if !result.diagnostics.is_empty() {
        eprint!("{}", render_all(&result.diagnostics, &filename, &source));
    }

    // Surface every deliverable + its effective process (the M6 per-part process).
    println!(
        "{}{}",
        describe_deliverables(&result, &filename),
        describe_default_process(&result)
    );

    let Some(design) = result.design.as_ref() else {
        eprintln!("error: internal: compile succeeded but produced no IR to assemble");
        return ExitCode::from(2);
    };

    // Derive the part graph and SOLVE positions from the connector graph.
    let graph = build_graph(design);

    // Reject a gear train the closed-form solver cannot place (3+ meshing gears —
    // the IR carries no mesh bearing angle). Producing collinearly-stacked geometry
    // would be silently wrong (false collisions / hidden ones), so we surface the
    // localized diagnostic and exit nonzero instead. A single gear pair is fine.
    let train_diags = datum_core::assembly::gear_train_diagnostics(design, &graph);
    if !train_diags.is_empty() {
        eprint!("{}", render_all(&train_diags, &filename, &source));
        eprintln!(
            "error: the assembly has a gear train that cannot be placed (needs an explicit \
             mesh bearing angle, not yet modeled)"
        );
        return ExitCode::FAILURE;
    }

    let solved = solve(design, &graph);

    // (4) Deterministic, ordered assembly instructions.
    let steps = instructions(design, &graph);
    println!("Assembly instructions:");
    print!("{}", steps.render());

    if graph.is_empty() {
        println!("note: no assembly members (a single-solid design has nothing to assemble)");
        return ExitCode::SUCCESS;
    }

    // Report redundant positioning edges (a part reachable by more than one
    // connector path). These do not re-position anything — the first derivation is
    // kept — but they still contribute to the DOF tally (a second bolt pins spin),
    // so this is an informational note, never an error or a loop.
    if !solved.redundant_connectors.is_empty() {
        let n = solved.redundant_connectors.len();
        let plural = if n == 1 { "" } else { "s" };
        println!(
            "note: {n} redundant positioning connector{plural} (a part reached by more than one \
             connector path); the first derivation is kept for placement"
        );
    }

    // (2) No-loose-parts (DOF) check.
    let loose = loose_parts(design, &graph, &solved);
    if loose.has_loose() {
        for l in &loose.loose {
            eprintln!(
                "LOOSE: part #{} ({}){}",
                l.member,
                l.reason.label(),
                if l.residual.is_empty() {
                    String::new()
                } else {
                    format!(": residual free DOF {}", l.residual.describe())
                }
            );
        }
    } else {
        println!("no loose parts: every sub-part is constrained to ground");
    }

    // (3) Assembly collision in the solved positions.
    let collision = collision_report(design, &graph);
    for p in &collision.pairs {
        println!(
            "{}: parts #{} / #{} — {}",
            p.status.tag(),
            p.a,
            p.b,
            p.detail
        );
    }
    println!(
        "collision: {} pair(s) clear, {} colliding, {} indeterminate",
        collision.passed(),
        collision.failed(),
        collision.indeterminate()
    );

    // (BUILD 1) Fastener / tool ACCESSIBILITY in the solved positions: per bolted
    // fastener, can a tool reach the head along the fastener axis from outside
    // without hitting another part? REACHABLE / OBSTRUCTED-by-part / indeterminate.
    let access = accessibility_report(design, &graph, &solved);
    if access.fasteners.is_empty() {
        println!("accessibility: no bolted fasteners to check");
    } else {
        for f in &access.fasteners {
            // Headline by the lattice STATUS (`tag()`), not by `reach.label()`:
            // an Indeterminate fastener must read INDETERMINATE, never a
            // self-contradictory "REACHABLE: … left indeterminate".
            println!(
                "{}: fastener at connector #{} — {}",
                f.tag(),
                f.connector,
                f.detail
            );
        }
        println!(
            "accessibility: {} fastener(s) reachable, {} obstructed, {} indeterminate",
            access.reachable(),
            access.obstructed(),
            access.indeterminate()
        );
    }

    // (BUILD 2) Collision-free INSERTION ORDER: does an order exist to add the parts
    // one by one, each slid into its seat along its insertion axis (+Z) without
    // colliding with the already-placed parts? Report the found order, or the
    // blocked parts.
    let order = insertion_order(design, &graph, &solved);
    println!("{}: {}", order.outcome.label(), order.detail);
    if order.is_ordered() {
        println!(
            "insertion order: {}",
            render_insertion_order(&order.order)
        );
    }

    // Exit nonzero on a loose part, a confident collision, an OBSTRUCTED fastener,
    // or no insertion order found. An indeterminate result of any check is a soft
    // fail (reported loudly, but does not on its own flip the exit code).
    if loose.has_loose() {
        eprintln!("error: the assembly has loose (under-constrained) part(s)");
        ExitCode::FAILURE
    } else if collision.has_collision() {
        eprintln!("error: the assembly has colliding part(s)");
        ExitCode::FAILURE
    } else if access.has_obstruction() {
        eprintln!("error: the assembly has OBSTRUCTED fastener(s) (a tool cannot reach the head)");
        ExitCode::FAILURE
    } else if order.has_no_order() {
        eprintln!("error: the assembly has no collision-free insertion order");
        ExitCode::FAILURE
    } else {
        let soft = collision.indeterminate() > 0
            || access.indeterminate() > 0
            || order.is_indeterminate();
        if soft {
            if collision.indeterminate() > 0 {
                eprintln!(
                    "warning: {} collision pair(s) could not be confidently measured (indeterminate)",
                    collision.indeterminate()
                );
            }
            if access.indeterminate() > 0 {
                eprintln!(
                    "warning: {} fastener(s) could not be confidently checked for accessibility \
                     (indeterminate)",
                    access.indeterminate()
                );
            }
            if order.is_indeterminate() {
                eprintln!(
                    "warning: the insertion order could not be confidently decided (indeterminate)"
                );
            }
        }
        println!(
            "OK: assembly is fully constrained, with no collisions, all fasteners reachable, \
             and a collision-free insertion order"
        );
        ExitCode::SUCCESS
    }
}

/// Run the Milestone-5 OPTIMIZER: either a PARAM search (`--var/--range/--minimize|
/// --maximize`) or a MATERIAL selection (`--material <budget>`). Reports the chosen
/// value/material, the objective, and the feasibility; exits nonzero if no feasible
/// solution exists.
///
/// The optimizer uses the param-override compile + the obligation-discharge engine
/// as the feasibility oracle, building geometry with a FRESH backend per probe (the
/// real OCCT kernel under the `occt` feature, else the dependency-free stub — which
/// makes every feasibility INDETERMINATE / every mass UNAVAILABLE, never a fabricated
/// answer).
fn run_optimize(
    file: &Path,
    var: Option<&str>,
    range: Option<&str>,
    minimize: Option<&str>,
    maximize: Option<&str>,
    material_name: &str,
    material_budget: Option<f64>,
) -> ExitCode {
    use datum_core::pipeline::CompileInput;

    // The optimizer recompiles the WHOLE input each probe; a `.datum` file and a
    // module directory both lower through the same path-aware pipeline, so we hand
    // it the entry path (file OR directory) rather than a pre-read source string.
    let input = CompileInput::Path(file);

    // MATERIAL SELECTION mode: `--material <budget grams>`.
    if let Some(budget) = material_budget {
        return run_material_selection(input, budget);
    }

    // PARAM SEARCH mode: requires --var, --range, and a direction.
    let (Some(var), Some(range)) = (var, range) else {
        eprintln!(
            "error: `optimize` needs either `--var <param> --range <lo>..<hi> \
             --minimize|--maximize <param|mass>` (param search) or `--material <grams>` \
             (material selection)"
        );
        return ExitCode::from(2);
    };
    let (lo, hi) = match parse_range(range) {
        Ok(r) => r,
        Err(msg) => {
            eprintln!("error: {msg}");
            return ExitCode::from(2);
        }
    };

    // Resolve the objective direction + kind.
    let (direction, obj_text) = match (minimize, maximize) {
        (Some(t), None) => (datum_core::optimize::Direction::Minimize, t),
        (None, Some(t)) => (datum_core::optimize::Direction::Maximize, t),
        _ => {
            eprintln!(
                "error: `optimize --var` needs exactly one of `--minimize <param|mass>` or \
                 `--maximize <param|mass>`"
            );
            return ExitCode::from(2);
        }
    };
    let objective = match obj_text {
        "param" => datum_core::optimize::Objective {
            direction,
            kind: datum_core::optimize::ObjectiveKind::ParamValue,
        },
        "mass" => {
            let Some(material) = datum_core::material::material_by_name(material_name) else {
                eprintln!(
                    "error: unknown material `{}` (try PLA, ABS, `Aluminium 6061`, `Steel (mild)`)",
                    material_name
                );
                return ExitCode::from(2);
            };
            datum_core::optimize::Objective {
                direction,
                kind: datum_core::optimize::ObjectiveKind::Mass(*material),
            }
        }
        other => {
            eprintln!("error: the objective must be `param` or `mass`, found `{other}`");
            return ExitCode::from(2);
        }
    };

    let config = datum_core::optimize::OptimizeConfig::from_input(input, var, lo, hi, objective);
    let outcome = run_param_search(&config);
    report_optimize_outcome(&config, &outcome)
}

/// Parse a `<lo>..<hi>` range string into `(lo, hi)`. A missing `..`, an
/// unparseable bound, or a non-finite bound is a clean error message (never a
/// panic).
fn parse_range(s: &str) -> Result<(f64, f64), String> {
    let (lo_s, hi_s) = s
        .split_once("..")
        .ok_or_else(|| format!("range `{s}` must be written `<lo>..<hi>` (e.g. 4.0..12.0)"))?;
    let lo: f64 = lo_s
        .trim()
        .parse()
        .map_err(|_| format!("range lower bound `{lo_s}` is not a number"))?;
    let hi: f64 = hi_s
        .trim()
        .parse()
        .map_err(|_| format!("range upper bound `{hi_s}` is not a number"))?;
    if !lo.is_finite() || !hi.is_finite() {
        return Err(format!("range bounds must be finite (got {lo}..{hi})"));
    }
    Ok((lo, hi))
}

/// Run the param search with the best available backend factory (a fresh OCCT
/// backend per probe under the `occt` feature, else a fresh stub).
#[cfg(feature = "occt")]
fn run_param_search(
    config: &datum_core::optimize::OptimizeConfig,
) -> datum_core::optimize::OptimizeOutcome {
    use datum_occt::OcctBackend;
    datum_core::optimize::optimize(config, &mut OcctBackend::new)
}

/// Without OCCT every probe measures with the stub (feasibility INDETERMINATE,
/// mass UNAVAILABLE), so the search reports no confident feasible value — never a
/// fabricated answer.
#[cfg(not(feature = "occt"))]
fn run_param_search(
    config: &datum_core::optimize::OptimizeConfig,
) -> datum_core::optimize::OptimizeOutcome {
    use datum_core::geom::StubBackend;
    datum_core::optimize::optimize(config, &mut StubBackend::new)
}

/// Report a param-search outcome and choose the exit code: success with the optimum
/// printed, or nonzero with the reason when no feasible value exists.
fn report_optimize_outcome(
    config: &datum_core::optimize::OptimizeConfig,
    outcome: &datum_core::optimize::OptimizeOutcome,
) -> ExitCode {
    use datum_core::optimize::{ObjectiveKind, OptimizeOutcome};

    let unit = match config.dimension {
        datum_core::units::Dimension::Length => "mm",
        datum_core::units::Dimension::Angle => "rad",
        _ => "",
    };
    match outcome {
        OptimizeOutcome::Found(p) => {
            println!(
                "OK: optimal {} = {}{} [{}] ({} {})",
                config.variable,
                fmt(p.value),
                unit,
                p.feasibility.tag(),
                config.objective.direction.name(),
                objective_label(&config.objective.kind),
            );
            match (&config.objective.kind, p.objective) {
                (ObjectiveKind::ParamValue, Some(v)) => {
                    println!("objective: param value = {}{}", fmt(v), unit);
                }
                (ObjectiveKind::Mass(m), Some(v)) => {
                    println!("objective: mass = {} g ({})", fmt(v), m.name);
                }
                (_, None) => {
                    println!("objective: (not measured)");
                }
            }
            ExitCode::SUCCESS
        }
        OptimizeOutcome::NoFeasible(reason) => {
            eprintln!("error: no feasible value for `{}` — {}", config.variable, reason.describe());
            ExitCode::FAILURE
        }
    }
}

/// A short label for an objective kind, for reports.
fn objective_label(kind: &datum_core::optimize::ObjectiveKind) -> String {
    match kind {
        datum_core::optimize::ObjectiveKind::ParamValue => "param value".to_string(),
        datum_core::optimize::ObjectiveKind::Mass(m) => format!("mass of {}", m.name),
    }
}

/// Run MATERIAL SELECTION (minimize relative cost under a mass budget) for the fixed
/// geometry, with the best available backend. The input is the entry path (a file or
/// a module directory), recompiled to measure the design's volume.
fn run_material_selection(
    input: datum_core::pipeline::CompileInput,
    budget_grams: f64,
) -> ExitCode {
    use datum_core::optimize::{MaterialConstraint, MaterialObjective, MaterialOutcome};

    let outcome = run_select_material(
        input,
        MaterialConstraint::MassBudgetGrams(budget_grams),
        MaterialObjective::MinCost,
    );
    match outcome {
        MaterialOutcome::Chosen(choice) => {
            println!(
                "OK: material = {} (density {} g/cm³; {})",
                choice.material.name,
                fmt(choice.material.density_g_cm3),
                choice.material.source,
            );
            if let Some(mass) = choice.mass_grams {
                println!(
                    "mass = {} g (<= {} g budget)",
                    fmt(mass),
                    fmt(budget_grams)
                );
            }
            if let Some(cost) = choice.relative_cost {
                println!("relative cost = {} (minimized)", fmt(cost));
            }
            ExitCode::SUCCESS
        }
        MaterialOutcome::None(reason) => {
            eprintln!("error: no material selected — {}", reason.describe());
            ExitCode::FAILURE
        }
    }
}

/// Material selection with the best available backend (OCCT measures the design's
/// volume; the stub cannot, so the result is VOLUME UNAVAILABLE — never a fabricated
/// choice).
#[cfg(feature = "occt")]
fn run_select_material(
    input: datum_core::pipeline::CompileInput,
    constraint: datum_core::optimize::MaterialConstraint,
    objective: datum_core::optimize::MaterialObjective,
) -> datum_core::optimize::MaterialOutcome {
    use datum_occt::OcctBackend;
    let mut backend = OcctBackend::new();
    datum_core::optimize::select_material(input, constraint, objective, &mut backend)
}

#[cfg(not(feature = "occt"))]
fn run_select_material(
    input: datum_core::pipeline::CompileInput,
    constraint: datum_core::optimize::MaterialConstraint,
    objective: datum_core::optimize::MaterialObjective,
) -> datum_core::optimize::MaterialOutcome {
    use datum_core::geom::StubBackend;
    let mut backend = StubBackend::new();
    datum_core::optimize::select_material(input, constraint, objective, &mut backend)
}

/// Render an f64 without a trailing `.0` when integral, for the optimizer reports.
fn fmt(v: f64) -> String {
    datum_core::ir::format_value(v)
}

/// Render an insertion order (member indices, in placement order) as a readable
/// arrow chain, e.g. `part #0 (ground) -> part #1 -> part #2`.
fn render_insertion_order(order: &[usize]) -> String {
    if order.is_empty() {
        return "(no members)".to_string();
    }
    order
        .iter()
        .enumerate()
        .map(|(pos, &m)| {
            if pos == 0 {
                format!("part #{m} (ground)")
            } else {
                format!("part #{m}")
            }
        })
        .collect::<Vec<_>>()
        .join(" -> ")
}

/// Run the pairwise assembly-collision check against the best available backend:
/// the real OCCT kernel under the `occt` feature, else the dependency-free stub
/// (every pair indeterminate — never a silent pass).
#[cfg(feature = "occt")]
fn collision_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
) -> datum_core::assembly_collision::CollisionReport {
    use datum_occt::OcctBackend;
    let mut backend = OcctBackend::new();
    datum_core::assembly_collision::check_collisions(design, graph, &mut backend)
}

/// Without OCCT there is no kernel to measure overlap, so every pair is
/// indeterminate (a soft fail), reported distinctly — never a silent pass.
#[cfg(not(feature = "occt"))]
fn collision_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
) -> datum_core::assembly_collision::CollisionReport {
    use datum_core::geom::StubBackend;
    let mut backend = StubBackend::new();
    datum_core::assembly_collision::check_collisions(design, graph, &mut backend)
}

/// Run the fastener/tool ACCESSIBILITY check against the best available backend:
/// the real OCCT kernel under the `occt` feature, else the dependency-free stub
/// (every scanned fastener indeterminate — never a silent pass).
#[cfg(feature = "occt")]
fn accessibility_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
) -> datum_core::accessibility::AccessibilityReport {
    use datum_occt::OcctBackend;
    let mut backend = OcctBackend::new();
    datum_core::accessibility::check_accessibility(design, graph, solved, &mut backend)
}

/// Without OCCT there is no kernel to measure the tool-clearance overlap, so a
/// fastener with another part to scan is indeterminate (a soft fail), never a
/// silent REACHABLE. A fastener with nothing else to scan is genuinely reachable.
#[cfg(not(feature = "occt"))]
fn accessibility_report(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
) -> datum_core::accessibility::AccessibilityReport {
    use datum_core::geom::StubBackend;
    let mut backend = StubBackend::new();
    datum_core::accessibility::check_accessibility(design, graph, solved, &mut backend)
}

/// Search for a collision-free INSERTION ORDER against the best available backend:
/// the real OCCT kernel under the `occt` feature, else the dependency-free stub
/// (the order indeterminate once a second part must be cleared — never a silent
/// "assemblable").
#[cfg(feature = "occt")]
fn insertion_order(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
) -> datum_core::insertion::InsertionOrder {
    use datum_occt::OcctBackend;
    let mut backend = OcctBackend::new();
    datum_core::insertion::solve_order(design, graph, solved, &mut backend)
}

/// Without OCCT there is no kernel to clear the insertion samples, so an order
/// involving a second part is indeterminate (a soft fail), never a silent
/// "assemblable". A single-part design is trivially ordered.
#[cfg(not(feature = "occt"))]
fn insertion_order(
    design: &datum_core::ir::Design,
    graph: &datum_core::assembly::AssemblyGraph,
    solved: &datum_core::assembly::SolveResult,
) -> datum_core::insertion::InsertionOrder {
    use datum_core::geom::StubBackend;
    let mut backend = StubBackend::new();
    datum_core::insertion::solve_order(design, graph, solved, &mut backend)
}

/// Lower `design` and write it to `output`, choosing the format by extension.
/// Returns a human-readable success line, or diagnostics on failure.
#[cfg(feature = "occt")]
fn export(
    design: &datum_core::ir::Design,
    output: &Path,
    deflection: f64,
    export_shape: Option<datum_core::ir::ShapeId>,
) -> Result<String, Vec<datum_core::Diagnostic>> {
    use datum_core::geom::{lower, lower_root, GeometryBackend, GeometryError};
    use datum_occt::OcctBackend;

    let mut backend = OcctBackend::new();
    // Export the FIRST emitted deliverable's shape when one is recorded (the
    // documented default deliverable); fall back to the assembly-root heuristic only
    // when no emit shape exists (a pure purchased part).
    let handle = match export_shape {
        Some(root) => lower_root(design, root, &mut backend)?,
        None => lower(design, &mut backend)?,
    };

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
        // The extension is validated up-front by `validate_output_extension`, so a
        // bogus one never reaches here; keep a defensive arm rather than a panic.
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
    _export_shape: Option<datum_core::ir::ShapeId>,
) -> Result<String, Vec<datum_core::Diagnostic>> {
    eprintln!(
        "error: this `datum` was built without OCCT (--no-default-features); \
         `build -o` needs the `occt` feature"
    );
    Err(vec![])
}

/// Validate the `-o` output extension is one of `stl` / `step` / `stp` BEFORE any
/// build, so an unknown extension is a clean USAGE error (exit 2, E0560) rather than
/// a confusing kernel error after a full build. A missing extension is rejected too
/// (we cannot pick a format). Returns `Ok(())` for a valid extension.
fn validate_output_extension(output: &Path) -> Result<(), ExitCode> {
    let ext = output
        .extension()
        .and_then(|e| e.to_str())
        .map(|e| e.to_ascii_lowercase());
    match ext.as_deref() {
        Some("stl") | Some("step") | Some("stp") => Ok(()),
        Some(other) => {
            eprintln!(
                "error [E0560]: unsupported output extension `.{other}` for `{}` \
                 (use .stl, .step, or .stp)",
                output.display()
            );
            Err(ExitCode::from(2))
        }
        None => {
            eprintln!(
                "error [E0560]: output `{}` has no extension; the format is selected by the \
                 extension (use .stl, .step, or .stp)",
                output.display()
            );
            Err(ExitCode::from(2))
        }
    }
}

/// Surface any TILTED gear-chain layout warning (W0420) from the solved assembly,
/// so `build`/`verify` no longer SILENTLY emit a bent train when an even-tooth
/// driven gear phases the closed-form layout off-axis (only `datum assembly`'s
/// insertion check noticed it before). Kernel-free; never flips the exit code (a
/// warning, not an error) — the meshes themselves stay interference-free.
fn emit_layout_warnings(design: &datum_core::ir::Design, filename: &str, source: &str) {
    use datum_core::assembly::{build_graph, layout_warnings, solve};
    let graph = build_graph(design);
    let solved = solve(design, &graph);
    let diags = layout_warnings(design, &graph, &solved);
    if !diags.is_empty() {
        eprint!("{}", render_all(&diags, filename, source));
    }
}

/// Discharge the design's deferred obligations against built OCCT geometry and
/// report each PASS / FAIL / INDETERMINATE with a measured-vs-required caret.
/// Returns [`ExitCode::FAILURE`] iff any obligation HARD-fails; an indeterminate
/// result is a soft fail (reported distinctly, but does not on its own flip the
/// exit code). STL/STEP export already happened; this only reports + sets status.
#[cfg(feature = "occt")]
fn discharge_obligations(
    design: &datum_core::ir::Design,
    filename: &str,
    source: &str,
    strict: bool,
) -> ExitCode {
    use datum_occt::OcctBackend;

    if design.obligations.is_empty() {
        println!("OK: no obligations to discharge");
        return ExitCode::SUCCESS;
    }

    let mut backend = OcctBackend::new();
    let report = datum_core::discharge::discharge(design, &mut backend);

    // Render each obligation result as a localized diagnostic (caret at the
    // predicate). A hard FAIL is an error, indeterminate a warning, pass a note.
    let diags = obligation_diagnostics(&report);
    if !diags.is_empty() {
        eprint!("{}", render_all(&diags, filename, source));
    }

    // A deterministic, machine-readable per-obligation summary on stdout.
    for r in &report.results {
        println!(
            "{}: {} [{}] — {}",
            r.status.tag(),
            r.description,
            r.target,
            r.detail
        );
    }
    println!(
        "obligations: {} passed, {} failed, {} indeterminate",
        report.passed(),
        report.failed(),
        report.indeterminate()
    );

    if report.has_hard_failure() {
        eprintln!("error: one or more obligations FAILED against the built geometry");
        ExitCode::FAILURE
    } else if report.indeterminate() > 0 {
        // Indeterminate is a soft fail. By default: exit 0 (export succeeded, nothing
        // confidently violated) but make the unresolved coverage loud. With --strict:
        // exit 2 — a DISTINCT code from a hard FAIL (exit 1) — so CI can tell an
        // unmeasured obligation apart from a violated one.
        eprintln!(
            "warning: {} obligation(s) could not be confidently discharged (indeterminate)",
            report.indeterminate()
        );
        strict_indeterminate_exit(strict, report.indeterminate())
    } else {
        println!("OK: all obligations discharged against the built geometry");
        ExitCode::SUCCESS
    }
}

/// Choose the exit code for a run that ended with INDETERMINATE obligations and no
/// hard fail: `0` by default (a soft fail — the export succeeded), or `2` under
/// `--strict` (distinct from the hard-fail `1`). Prints a clear note when `--strict`
/// escalates so the nonzero exit is never a surprise.
fn strict_indeterminate_exit(strict: bool, count: usize) -> ExitCode {
    if strict {
        let plural = if count == 1 { "" } else { "s" };
        eprintln!(
            "error: --strict: {} indeterminate obligation{} escalated to a failure (exit 2)",
            count, plural
        );
        ExitCode::from(2)
    } else {
        ExitCode::SUCCESS
    }
}

/// Map a discharge report's per-obligation results to localized diagnostics so
/// the predicate gets an ariadne caret: FAIL -> error, INDETERMINATE -> warning,
/// PASS -> note. Deterministic (results are already in IR order).
#[cfg(feature = "occt")]
fn obligation_diagnostics(
    report: &datum_core::discharge::DischargeReport,
) -> Vec<datum_core::Diagnostic> {
    use datum_core::discharge::Status;
    use datum_core::Diagnostic;

    report
        .results
        .iter()
        .map(|r| {
            let msg = r.detail.clone();
            match r.status {
                Status::Fail => Diagnostic::error(msg, r.span).with_code("D0001"),
                Status::Indeterminate => Diagnostic::warning(msg, r.span).with_code("D0002"),
                Status::Pass => Diagnostic::note(msg, r.span).with_code("D0003"),
            }
        })
        .collect()
}

/// Without the `occt` feature there is no kernel to measure geometry, so the
/// obligations cannot be discharged: report that clearly and treat the unresolved
/// coverage as a soft (indeterminate) outcome rather than a silent pass.
#[cfg(not(feature = "occt"))]
fn discharge_obligations(
    design: &datum_core::ir::Design,
    _filename: &str,
    _source: &str,
    strict: bool,
) -> ExitCode {
    let n = design.obligations.len();
    let (plural, verb) = if n == 1 { ("", "is") } else { ("s", "are") };
    eprintln!(
        "warning: this `datum` was built without OCCT (--no-default-features); \
         cannot measure geometry, so {} obligation{} {} left INDETERMINATE (not discharged)",
        n, plural, verb
    );
    // No kernel => every obligation is INDETERMINATE. By default that is a soft fail
    // (exit 0); with --strict it escalates to exit 2 (a design with obligations was
    // never actually measured). A design with NO obligations is unaffected.
    strict_indeterminate_exit(strict && n > 0, n)
}

/// A human-readable byte size for `path`, or a fallback string.
#[cfg(feature = "occt")]
fn file_size(path: &Path) -> String {
    match std::fs::metadata(path) {
        Ok(m) => format!("{} bytes", m.len()),
        Err(_) => "size unknown".to_string(),
    }
}

fn run_lex(file: &Path) -> ExitCode {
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
