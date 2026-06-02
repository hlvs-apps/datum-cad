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

    /// The name of the compiled part: the LAST top-level zero-argument function,
    /// which is the assembly entry point the evaluator builds (e.g. `gear_pair`,
    /// `press_fit`). Returns `None` if the program declares no such function.
    ///
    /// This is what the CLI reports in `OK: <part> compiled; ...`. The "last
    /// zero-arg fn" convention matches the evaluator, which builds every zero-arg
    /// function but treats the final assembly as the deliverable.
    pub fn part_name(&self) -> Option<&str> {
        self.program
            .iter()
            .rev()
            .find_map(|item| match item {
                crate::ast::Item::Fn(f) if f.params.is_empty() => Some(f.name.node.as_str()),
                _ => None,
            })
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
    let mut result = CompileResult::default();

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
    let parsed = crate::parser::parse(lexed.tokens, source.len());
    result.program = parsed.program;
    result.diagnostics.extend(parsed.errors);
    result.reached = Some(Phase::Parse);
    if up_to == Phase::Parse || result.has_errors() {
        return result;
    }

    // --- Phase: Typeck ---
    let typeck = crate::typeck::check_program(&result.program);
    result.diagnostics.extend(typeck.diagnostics);
    result.reached = Some(Phase::Typeck);
    if up_to == Phase::Typeck || result.has_errors() {
        return result;
    }

    // --- Phase: Eval ---
    // The ONLY phase that consumes the overrides: the eval phase binds them over
    // the params' source defaults, validating each (declared name, matching
    // dimension, finite). An empty map is exactly the ordinary compile.
    let eval = crate::eval::evaluate_with_overrides(&result.program, overrides);
    result.diagnostics.extend(eval.diagnostics);
    result.reached = Some(Phase::Eval);
    if up_to == Phase::Eval || result.has_errors() {
        return result;
    }

    // --- Phase: Check ---
    let check = crate::check::check_design(&eval.design);
    result.deferred_obligations = check.deferred_obligations;
    result.diagnostics.extend(check.diagnostics);
    result.reached = Some(Phase::Check);
    // Hand the evaluated IR to the caller (geometry lowering needs it). The
    // borrow above is finished, so we can move it out of `eval`.
    result.design = Some(eval.design);

    result
}

/// Run the full M0 pipeline (lex → check). Convenience wrapper.
pub fn compile(source: &str) -> CompileResult {
    compile_up_to(source, Phase::Check)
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
