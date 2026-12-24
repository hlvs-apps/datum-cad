//! The end-to-end compiler pipeline driver.
//!
//! Wires the phases in order:
//! ```text
//!   lex  →  parse  →  typeck  →  evaluate → IR  →  static check
//! ```
//! Each phase short-circuits on hard errors so later phases never run on a
//! malformed program. The driver collects all diagnostics and a final
//! accept/reject.
//!
//! All phases are fully implemented: the driver wires the working entry points
//! in [`crate::lexer`], [`crate::parser`], [`crate::typeck`], [`crate::eval`],
//! and [`crate::check`]. A caller may still drive the pipeline only as far as a
//! requested [`Phase`] — used by tooling/tests that want to stop early (e.g.
//! `datum lex`) — but the CLI's [`compile`] runs the full pipeline through
//! [`Phase::Check`].

use crate::ast::Program;
use crate::diag::Diagnostic;
use crate::units::Quantity;
use std::collections::BTreeMap;
use std::path::Path;

/// How far to run the pipeline. Lets a caller stop early at a chosen phase
/// (e.g. `datum lex` stops at [`Phase::Lex`]); the full pipeline runs through
/// [`Phase::Check`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Phase {
    /// Tokenize only.
    Lex,
    /// Tokenize + build the AST.
    Parse,
    /// ...through the dimensioned type checker.
    Typeck,
    /// ...through evaluation into the IR.
    Eval,
    /// ...through the static composition checks (the full M0 pipeline).
    Check,
}

/// The outcome of running the pipeline.
#[derive(Debug, Default)]
pub struct CompileResult {
    /// The parsed program (empty if parsing did not complete).
    pub program: Program,
    /// All diagnostics from every phase that ran, in production order. Render
    /// them in source order via [`crate::diag::render_all`].
    pub diagnostics: Vec<Diagnostic>,
    /// The number of obligations deferred to post-build (0 until the check
    /// phase runs).
    pub deferred_obligations: usize,
    /// The last phase that actually ran to completion.
    pub reached: Option<Phase>,
    /// The evaluated IR design, present once the eval phase completes with no
    /// hard errors. Geometry lowering ([`crate::geom::lower`]) consumes this.
    pub design: Option<crate::ir::Design>,
    /// The deliverables `fn main` declared via `emit <expr>;` (LANGUAGE v2), in
    /// source order. Empty until the eval phase runs; the first emit is the
    /// default deliverable the CLI reports.
    pub emits: Vec<crate::eval::EmittedDeliverable>,
    /// The build's DEFAULT process (the ident set by `process <ident>;` in
    /// `fn main`), or `None` if `main` set none. Present once eval runs.
    pub default_process: Option<String>,
    /// The SOURCE text the diagnostics' spans index into. For a single-source
    /// compile this is the input string; for a MODULE compile
    /// ([`compile_path`]) it is the loader's COMBINED source (every module's
    /// files concatenated). The CLI renders diagnostics against this so a module
    /// error still lands under the right bytes. Empty for the default result.
    pub source: String,
    /// The FILE TABLE of [`CompileResult::source`] for a module compile (one entry per
    /// loaded file, see [`crate::module::LoadedModule::files`]); empty for a
    /// single-source compile. Render through [`CompileResult::source_map`] so a caret
    /// raised inside an IMPORTED file shows that file's path and line.
    pub files: Vec<crate::diag::SourceFile>,
    /// Every module `context` and the functions that read it ([`crate::context`]).
    pub contexts: Vec<crate::context::ContextInfo>,
    /// The files a module compile imports ([`crate::module::LoadedModule::asset_paths`]).
    pub asset_paths: Vec<crate::module::AssetPath>,
    /// The PROJECT governing a module compile (`datum.toml`, found walking up from the
    /// entry, LANGUAGE.md §7.5): its naming convention and name registry, both appended to
    /// [`CompileResult::source`] / [`CompileResult::files`] so their diagnostics render
    /// under their own paths. `None` for a single-source compile or without a project file.
    pub project: Option<crate::naming::LoadedProject>,
    /// The PRINTER CALIBRATION the design is built with (LANGUAGE.md §11.4): every printed
    /// thread call without a clearance argument takes its clearance from it. `None`: datum's
    /// tested threads (the compile is exactly the uncalibrated one).
    pub calibration: crate::calibration::Calibration,
}

impl CompileResult {
    /// Whether any hard error was produced.
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error)
    }

    /// Whether the program was accepted (ran to the requested phase with no hard
    /// errors).
    pub fn accepted(&self) -> bool {
        !self.has_errors()
    }

    /// The [`crate::diag::SourceMap`] to render this result's diagnostics with
    /// ([`crate::diag::render_all_mapped`]): the combined source + its file table, so
    /// each caret lands in the file (and line) it came from. `name` is the fallback
    /// header for a single-source compile (no file table) — the entry path.
    pub fn source_map(&self, name: &str) -> crate::diag::SourceMap {
        crate::diag::SourceMap::new(name, self.source.clone(), self.files.clone())
    }

    /// The name of the compiled part: the FIRST deliverable `fn main` emitted
    /// (LANGUAGE v2), e.g. `gear_pair` from `emit gear_pair(...)`. Returns `None`
    /// if `main` emitted nothing (a program that builds no deliverable).
    ///
    /// This is what the CLI reports in `OK: <part> compiled; ...`. v2 replaces v1's
    /// "last zero-arg fn" convention: the deliverable is whatever `main`/`emit`
    /// declares.
    pub fn part_name(&self) -> Option<&str> {
        self.emits.first().map(|e| e.name.as_str())
    }
}

/// Run the pipeline over `source` up to and including `up_to`.
///
/// Every phase is implemented; each is delegated to its module entry point
/// ([`crate::lexer`], [`crate::parser`], [`crate::typeck`], [`crate::eval`],
/// [`crate::check`]). Requesting an earlier [`Phase`] simply stops the driver
/// at that point. The CLI's [`compile`] requests [`Phase::Check`] (the full
/// M0 pipeline).
pub fn compile_up_to(source: &str, up_to: Phase) -> CompileResult {
    let empty = BTreeMap::new();
    compile_up_to_with_overrides(source, up_to, &empty)
}

/// Run the pipeline over `source` up to `up_to`, with one or more top-level
/// `param` values OVERRIDDEN at runtime (Milestone 5).
///
/// Identical to [`compile_up_to`] except the eval phase binds the supplied
/// overrides over the params' source defaults (see
/// [`crate::eval::evaluate_with_overrides`]). This is the optimizer's recompile
/// primitive: it varies a design param and re-runs the full front end (so a
/// statically-rejected override — a wrong dimension, a non-existent param, or a
/// composition that now fails — is reported as a hard error and treated as
/// infeasible, never a panic).
///
/// Deterministic: the override map is a key-ordered [`BTreeMap`], so a given
/// (source, overrides) pair always produces the same [`CompileResult`].
pub fn compile_up_to_with_overrides(
    source: &str,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
) -> CompileResult {
    compile_up_to_calibrated(source, up_to, overrides, &None)
}

/// [`compile_up_to_with_overrides`] built with the printer calibration `calibration`
/// (LANGUAGE.md §11.4; `None` is exactly the uncalibrated compile).
pub fn compile_up_to_calibrated(
    source: &str,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
    calibration: &crate::calibration::Calibration,
) -> CompileResult {
    let mut result = CompileResult {
        source: source.to_string(),
        calibration: calibration.clone(),
        ..CompileResult::default()
    };

    // --- Phase: Lex ---
    let lexed = crate::lexer::lex(source);
    result.diagnostics.extend(lexed.errors);
    result.reached = Some(Phase::Lex);
    if up_to == Phase::Lex {
        return result;
    }
    // A lex error is fatal: don't try to parse a broken token stream further
    // than recovery allows. We still parse to surface structure, but lexical
    // garbage stays reported.

    // --- Phase: Parse ---
    let toks = crate::doc::toks(&lexed.tokens);
    let parsed = crate::parser::parse(lexed.tokens, source.len());
    result.program = parsed.program;
    result.diagnostics.extend(parsed.errors);
    // The `///` doc comments describe parameters, fields and contexts (LANGUAGE.md §1.1).
    result.diagnostics.extend(crate::doc::attach(
        &mut result.program,
        &toks,
        &lexed.comments,
    ));
    // Module contexts lower to ordinary parameters (the module loader does this for
    // a module compile; a single source is one module) — part of the front end, so a
    // `Parse`-phase compile hands on the lowered program like `module::load` does.
    if !result.has_errors() {
        let report = crate::context::lower(&mut result.program);
        result.diagnostics.extend(report.diagnostics);
        result.contexts = report.contexts;
    }
    result.reached = Some(Phase::Parse);
    if up_to == Phase::Parse || result.has_errors() {
        return result;
    }

    // The rest of the pipeline (typeck → eval → check) is shared with the MODULE
    // compile, which arrives with an already-flattened program. Drive it here.
    run_semantic_phases(&mut result, up_to, overrides);
    result
}

/// Run the typeck → eval → check phases over `result.program` (already lexed +
/// parsed, and — for a module compile — already flattened by the module loader).
/// Shared by [`compile_up_to_with_overrides`] (single source) and
/// [`compile_path_up_to_with_overrides`] (a module directory). Each phase short-
/// circuits on a hard error or when `up_to` is reached.
fn run_semantic_phases(
    result: &mut CompileResult,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
) {
    // --- Phase: Typeck ---
    let typeck = crate::typeck::check_program(&result.program);
    result.diagnostics.extend(typeck.diagnostics);
    result.reached = Some(Phase::Typeck);
    if up_to == Phase::Typeck || result.has_errors() {
        return;
    }

    // --- Phase: Eval ---
    // The ONLY phase that consumes the overrides: the eval phase binds them over
    // the params' source defaults, validating each (declared name, matching
    // dimension, finite). An empty map is exactly the ordinary compile. This is an
    // ENTRY compilation (the CLI / pipeline always build a deliverable), so a
    // missing `fn main` — or a `main` that emits nothing — is a HARD ERROR here, not
    // a silent "OK; 0 obligations".
    let eval =
        crate::eval::evaluate_entry_calibrated(&result.program, overrides, &result.calibration);
    result.diagnostics.extend(eval.diagnostics);
    result.emits = eval.emits;
    result.default_process = eval.default_process;
    result.reached = Some(Phase::Eval);
    if up_to == Phase::Eval || result.has_errors() {
        return;
    }

    // --- Phase: Check ---
    let check = crate::check::check_design_for_roots(
        &eval.design,
        result.emits.iter().filter_map(|emit| emit.shape),
    );
    result.deferred_obligations = check.deferred_obligations;
    result.diagnostics.extend(check.diagnostics);

    // Located-interface consistency (kernel-free): a mate frame that cannot be
    // carried into its member (E0364) or a redundant located connector whose frames
    // do not coincide in the solved pose (E0365) is rejected by `check` itself.
    {
        let graph = crate::assembly::build_graph(&eval.design);
        let solved = crate::assembly::solve(&eval.design, &graph);
        result
            .diagnostics
            .extend(crate::assembly::connector_frame_diagnostics(
                &eval.design,
                &graph,
                &solved,
            ));
        // B4: with several `emit`s, an EARLIER deliverable's located connectors are
        // checked in its own graph too (the root graph above is the last one's); a
        // diagnostic two deliverables share is reported once.
        let roots: Vec<crate::ir::ShapeId> = result.emits.iter().filter_map(|e| e.shape).collect();
        let graphs = crate::joint::deliverable_graphs(&eval.design, &roots);
        let mut checked = vec![&graph];
        for g in &graphs {
            if checked.contains(&g) {
                continue;
            }
            let solved = crate::assembly::solve(&eval.design, g);
            for d in crate::assembly::connector_frame_diagnostics(&eval.design, g, &solved) {
                if !result.diagnostics.contains(&d) {
                    result.diagnostics.push(d);
                }
            }
            checked.push(g);
        }
        // A missing chain stays an error even if an un-emitted inferred assembly
        // contains it. A purchased-only entry has no emitted geometry graph.
        let emitted_graphs = if roots.is_empty() {
            &[][..]
        } else {
            &graphs[..]
        };
        for d in crate::ride::emitted_diagnostics(&eval.design, emitted_graphs) {
            if !result.diagnostics.contains(&d) {
                result.diagnostics.push(d);
            }
        }
        // A `rack_drive` no emitted deliverable couples (its `rail_along` and `pivot` in no
        // one emitted assembly together) is E0526, never skipped.
        for d in crate::mechanism::split_drive_diagnostics(&eval.design, emitted_graphs) {
            if !result.diagnostics.contains(&d) {
                result.diagnostics.push(d);
            }
        }
        // Retained joints (W5): the ANALYTIC proofs (assembleable / retained / free,
        // worst-case tolerances, Lipschitz-certified) are geometry-free, so `check`
        // rejects a joint that can fall apart (E0725–E0733) and warns about a keyed
        // joint's conditional retention (W0720). The kernel parts run before writes.
        // Each joint is proven inside the EMITTED deliverable that holds it (B4: a
        // second `emit` made the inferred root — the last unconsumed shape — the only
        // graph, and every joint of an earlier deliverable read unjoined).
        // Mechanism joints (pivot / slide / rail / rest): the kernel-free fit warnings.
        result
            .diagnostics
            .extend(crate::mechanism::check_diagnostics(&eval.design));
        // Printed screws: which part turns, when the declaration looks like the wrong one
        // (W0772, a hint only).
        if !eval.design.screws.is_empty() {
            let graphs = crate::joint::deliverable_graphs(&eval.design, &roots);
            result
                .diagnostics
                .extend(crate::mechanism::screw_turning_hints(&eval.design, &graphs));
        }
        if !eval.design.joints.is_empty() {
            result
                .diagnostics
                .extend(crate::joint::analytic_diagnostics(&eval.design, &graphs));
        }
        // Dovetails: the analytic proofs (cannot pull apart, the fit, the tail's strength,
        // printable) with each half's resolved tolerance, material and print orientation;
        // the measured ones run in `datum assembly`.
        if !eval.design.dovetails.is_empty() {
            let graphs = crate::joint::deliverable_graphs(&eval.design, &roots);
            result
                .diagnostics
                .extend(crate::dovetail::analytic_diagnostics(&eval.design, &graphs));
        }
        // A connector from an emitted assembly's part to a shape in no emitted deliverable
        // (a second builder call, fused into nothing) is dropped by every graph — reject
        // it instead of solving the assembly without it (E0368). A connector whose own
        // proof already rejected it at the same call (a joint's E0723, a dovetail's
        // E0794) keeps that more specific error alone.
        for d in crate::assembly::orphan_connector_diagnostics(&eval.design, &roots, emitted_graphs)
        {
            let reported = result
                .diagnostics
                .iter()
                .any(|e| e.severity == crate::diag::Severity::Error && e.span == d.span);
            if !reported {
                result.diagnostics.push(d);
            }
        }
    }

    // --- Phase: Check / part names ---
    // LANGUAGE.md §7.5: every name names one distinct part, follows the project's
    // convention and agrees with its registry (kernel-free).
    result.diagnostics.extend(crate::naming::check_design(
        &eval.design,
        &result.program,
        result.project.as_ref(),
    ));

    // --- Phase: Check / DFM ---
    // Design-for-manufacture obligations (buildability pillar): measure each
    // emitted deliverable against its DECLARED process and reject an
    // unmanufacturable part (v1: a too-thin bored-cylinder wall) with a localized
    // E-code. Runs in the same `Check` phase as the static composition checks, so
    // `datum check`/`datum build` both honor it via `result.accepted()`. It reads
    // the effective per-emit process from `result.emits` (set above) and traverses
    // the evaluated IR deterministically.
    result
        .diagnostics
        .extend(crate::dfm::check_dfm(&eval.design, &result.emits));

    result.reached = Some(Phase::Check);
    // Hand the evaluated IR to the caller (geometry lowering needs it). The
    // borrow above is finished, so we can move it out of `eval`.
    result.design = Some(eval.design);
}

/// Run the full M0 pipeline (lex → check). Convenience wrapper.
pub fn compile(source: &str) -> CompileResult {
    compile_up_to(source, Phase::Check)
}

/// [`compile`] with the printer calibration `calibration` (LANGUAGE.md §11.4).
pub fn compile_calibrated(
    source: &str,
    calibration: &crate::calibration::Calibration,
) -> CompileResult {
    compile_up_to_calibrated(source, Phase::Check, &BTreeMap::new(), calibration)
}

// ---------------------------------------------------------------------------
// Module-aware entry points (LANGUAGE v2): compile a FILE or a DIRECTORY.
// ---------------------------------------------------------------------------

/// Compile a `.datum` FILE or a MODULE DIRECTORY through the full pipeline
/// (LANGUAGE v2).
///
/// Loads the entry (a single file is a self-contained module; a directory loads
/// all its `.datum` files into one shared scope) and every module it `import`s,
/// FLATTENS them into one program + combined source ([`crate::module::load`]),
/// then runs typeck → eval → check exactly as the single-source path does. The
/// returned [`CompileResult::source`] is the combined source the diagnostics index
/// into — the CLI renders against it.
pub fn compile_path(entry: &Path) -> CompileResult {
    let empty = BTreeMap::new();
    compile_path_up_to_with_overrides(entry, Phase::Check, &empty)
}

/// Compile a FILE or DIRECTORY with top-level argument OVERRIDES applied to
/// `main`'s emitted calls (the optimizer recompile hook over a module). See
/// [`compile_path`] and [`compile_with_overrides`].
pub fn compile_path_with_overrides(
    entry: &Path,
    overrides: &BTreeMap<String, Quantity>,
) -> CompileResult {
    compile_path_up_to_with_overrides(entry, Phase::Check, overrides)
}

/// The module-aware driver: load + flatten the module graph, then run the shared
/// semantic phases (typeck → eval → check) up to `up_to` with `overrides`.
///
/// A load/resolution error (cyclic import, a missing module, a private name used
/// across a boundary, a duplicate symbol) is surfaced exactly like a parse error:
/// it short-circuits before typeck and is reported with a caret against the
/// combined source. Determinism is inherited from the loader (sorted file order).
pub fn compile_path_up_to_with_overrides(
    entry: &Path,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
) -> CompileResult {
    compile_path_up_to_calibrated(entry, up_to, overrides, &None)
}

/// [`compile_path_up_to_with_overrides`] built with the printer calibration `calibration`
/// (LANGUAGE.md §11.4; `None` is exactly the uncalibrated compile).
pub fn compile_path_up_to_calibrated(
    entry: &Path,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
    calibration: &crate::calibration::Calibration,
) -> CompileResult {
    compile_loaded(
        crate::module::load(entry),
        entry,
        up_to,
        overrides,
        calibration,
    )
}

/// [`compile_path_up_to_calibrated`] of the module `loaded` from `entry`: what a caller
/// changed in it ([`crate::tune::apply`]) meets every check of the source on disk.
pub fn compile_loaded(
    loaded: crate::module::LoadedModule,
    entry: &Path,
    up_to: Phase,
    overrides: &BTreeMap<String, Quantity>,
    calibration: &crate::calibration::Calibration,
) -> CompileResult {
    let mut result = CompileResult {
        program: loaded.program,
        source: loaded.source,
        diagnostics: loaded.diagnostics,
        files: loaded.files,
        contexts: loaded.contexts,
        asset_paths: loaded.asset_paths,
        calibration: calibration.clone(),
        ..CompileResult::default()
    };
    // The loader has done lex + parse + flatten. Treat that as having reached the
    // Parse phase; a load error (or a requested early stop) short-circuits.
    result.reached = Some(Phase::Parse);
    if up_to == Phase::Lex || up_to == Phase::Parse || result.has_errors() {
        return result;
    }
    // The project file + name registry (LANGUAGE.md §7.5), for the full pipeline only.
    // Their own errors are reported AFTER the design's, so a broken project file never
    // hides the design's diagnostics.
    let mut project_diags = Vec::new();
    if up_to == Phase::Check {
        if let Some((project, diags)) =
            crate::naming::load_project(entry, &mut result.source, &mut result.files)
        {
            result.project = Some(project);
            project_diags = diags;
        }
    }
    run_semantic_phases(&mut result, up_to, overrides);
    result.diagnostics.extend(project_diags);
    result
}

/// Compile `entry` (a file or directory) through the full pipeline with ONE extra
/// in-memory file joined to the entry module as a sibling
/// ([`crate::module::load_with_sibling`]). `datum configure` uses it to
/// compile-check a generated wrapper against the module it will be saved into.
pub fn compile_path_with_sibling(entry: &Path, sibling: &Path, text: &str) -> CompileResult {
    compile_path_with_sibling_calibrated(entry, sibling, text, &None)
}

/// [`compile_path_with_sibling`] built with the printer calibration `calibration`
/// (LANGUAGE.md §11.4; `None` is exactly the uncalibrated compile).
pub fn compile_path_with_sibling_calibrated(
    entry: &Path,
    sibling: &Path,
    text: &str,
    calibration: &crate::calibration::Calibration,
) -> CompileResult {
    let loaded = crate::module::load_with_sibling(entry, sibling, text);
    let mut result = CompileResult {
        program: loaded.program,
        source: loaded.source,
        diagnostics: loaded.diagnostics,
        files: loaded.files,
        contexts: loaded.contexts,
        asset_paths: loaded.asset_paths,
        calibration: calibration.clone(),
        ..CompileResult::default()
    };
    result.reached = Some(Phase::Parse);
    if result.has_errors() {
        return result;
    }
    run_semantic_phases(&mut result, Phase::Check, &BTreeMap::new());
    result
}

/// Run the module-aware pipeline up to a chosen [`Phase`] (no overrides).
pub fn compile_path_up_to(entry: &Path, up_to: Phase) -> CompileResult {
    let empty = BTreeMap::new();
    compile_path_up_to_with_overrides(entry, up_to, &empty)
}

/// What a recompile-driven consumer (the optimizer) was handed: a bare SOURCE
/// string, or a module ENTRY path (a file or a directory). Both lower through the
/// same overrides-aware pipeline; this lets the optimizer vary a `main` argument
/// and recompile WHETHER the input is a single file or a multi-file module,
/// without itself knowing about the module loader.
#[derive(Clone, Copy, Debug)]
pub enum CompileInput<'a> {
    /// A single source string (the v2 single-file / embedded-test case).
    Source(&'a str),
    /// A module entry on disk — a `.datum` file or a module directory.
    Path(&'a Path),
    /// A module entry on disk built with its printer calibration (LANGUAGE.md §11.4), as
    /// `datum build` builds it: what `datum optimize` recompiles.
    CalibratedPath(&'a Path, &'a crate::calibration::Calibration),
}

impl<'a> CompileInput<'a> {
    /// Compile this input (source or module path) with `overrides` applied, through
    /// the full pipeline. The optimizer's single recompile primitive.
    pub fn compile_with_overrides(self, overrides: &BTreeMap<String, Quantity>) -> CompileResult {
        match self {
            CompileInput::Source(s) => compile_with_overrides(s, overrides),
            CompileInput::Path(p) => compile_path_with_overrides(p, overrides),
            CompileInput::CalibratedPath(p, calibration) => {
                compile_path_up_to_calibrated(p, Phase::Check, overrides, calibration)
            }
        }
    }
}

/// Run the full pipeline (lex → check) with top-level `param` OVERRIDES applied.
/// The optimizer's recompile entry point (Milestone 5); see
/// [`compile_up_to_with_overrides`].
pub fn compile_with_overrides(
    source: &str,
    overrides: &BTreeMap<String, Quantity>,
) -> CompileResult {
    compile_up_to_with_overrides(source, Phase::Check, overrides)
}
