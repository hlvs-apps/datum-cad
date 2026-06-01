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
//! Exit codes: `0` if the program is accepted (and, where obligations are
//! discharged, none hard-fails), `1` if it is rejected with hard errors OR an
//! obligation hard-fails, `2` for usage / I/O problems (e.g. file not found).
//! Malformed *input* never panics — it is always reported as diagnostics.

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
    },

    /// Compile and discharge obligations against built geometry (no export).
    ///
    /// Runs the full front end, lowers the IR to a real OpenCascade b-rep, MEASURES
    /// it, and discharges each deferred obligation: reports PASS / FAIL /
    /// INDETERMINATE with measured-vs-required and a source caret. Exits nonzero if
    /// any obligation hard-FAILs.
    Verify {
        /// The .datum source file to verify.
        file: PathBuf,

        /// Process target to verify against (e.g. `fdm`).
        #[arg(long)]
        target: Option<String>,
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
        } => run_build(&file, output.as_deref(), deflection, !no_check_obligations),
        Command::Verify { file, target: _ } => run_verify(&file),
        Command::Assembly { file } => run_assembly(&file),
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
/// With no `-o`, this is exactly `check`. When `check_obligations` is set (the
/// default), it ALSO discharges the deferred obligations against the built
/// geometry after exporting, exiting nonzero if any hard-FAILs (the export still
/// happens — a failed obligation reports a real, built solid that violates it).
fn run_build(
    file: &PathBuf,
    output: Option<&Path>,
    deflection: f64,
    check_obligations: bool,
) -> ExitCode {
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
            println!("{message}");
            // Discharge obligations against the built geometry (Milestone 2). The
            // file is already written; a hard FAIL still flips the exit code.
            if check_obligations {
                discharge_obligations(design, &filename, &source)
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
    }
}

/// Compile, build geometry, and discharge obligations only (no export). Exits
/// nonzero on a rejected program or a hard-FAILing obligation.
fn run_verify(file: &PathBuf) -> ExitCode {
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
    if !result.diagnostics.is_empty() {
        eprint!("{}", render_all(&result.diagnostics, &filename, &source));
    }

    let Some(design) = result.design.as_ref() else {
        eprintln!("error: internal: compile succeeded but produced no IR to verify");
        return ExitCode::from(2);
    };
    discharge_obligations(design, &filename, &source)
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
fn run_assembly(file: &PathBuf) -> ExitCode {
    use datum_core::assembly::{build_graph, instructions, loose_parts, solve};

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
    if !result.diagnostics.is_empty() {
        eprint!("{}", render_all(&result.diagnostics, &filename, &source));
    }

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
        // Indeterminate is a soft fail: exit 0 (export succeeded, nothing
        // confidently violated) but make the unresolved coverage loud.
        eprintln!(
            "warning: {} obligation(s) could not be confidently discharged (indeterminate)",
            report.indeterminate()
        );
        ExitCode::SUCCESS
    } else {
        println!("OK: all obligations discharged against the built geometry");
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
) -> ExitCode {
    let n = design.obligations.len();
    let (plural, verb) = if n == 1 { ("", "is") } else { ("s", "are") };
    eprintln!(
        "warning: this `datum` was built without OCCT (--no-default-features); \
         cannot measure geometry, so {} obligation{} {} left INDETERMINATE (not discharged)",
        n, plural, verb
    );
    ExitCode::SUCCESS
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
