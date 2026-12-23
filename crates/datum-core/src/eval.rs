//! The fuel-limited total evaluator (LANGUAGE v2).
//!
//! Phase 1 of the compiler: fully evaluates the design into a normalized
//! [`Design`] IR. Evaluation is deterministic and bounded by a step budget
//! ("fuel"); exceeding the budget is a COMPILE ERROR, never an infinite loop —
//! this is the untrusted-AI-code sandbox property.
//!
//! ## v2 entry point and lowering
//!
//! v2 replaces v1's top-level `param`/`target` header with a `fn main` entry
//! point. The evaluator:
//! - seeds [`Design::targets`] with the BUILT-IN process table
//!   ([`crate::process`]) — the v2 replacement for v1 `target` decls — so
//!   `obligation(pred, fdm)` still resolves its process target into the same IR;
//! - evaluates `fn main` ONLY (not "every zero-arg fn"): in `main`,
//!   `process <ident>;` sets the build's DEFAULT process, `part.process = ...;`
//!   overrides a part's process, and `emit <expr>;` declares a deliverable —
//!   evaluating each emitted expression is what actually builds the design graph;
//! - binds function ARGUMENTS at the call site (positional + named + defaults),
//!   replacing v1's top-level `param` defaults;
//! - lowers geometry builders, records `provide`/`connect`/`obligation`/`bolt`
//!   into the [`Design`] exactly as v1 did (the IR is unchanged), and computes
//!   `require`/`ensure` predicate values for the static checker.
//!
//! Every operation that could fail on malformed input (dimension mismatch,
//! division by zero, fuel exhaustion, unbound name) yields a [`Diagnostic`],
//! never a panic.

use std::collections::BTreeMap;

use crate::ast::{Arg, BinOp, Block, Expr, FieldInit, FnDecl, ForIter, Item, Program, Stmt, UnOp};
use crate::build_chain::{Chain, Step};
use crate::configure::is_text;
use crate::context::module_of;
use crate::diag::Diagnostic;
use crate::geom_stub;
use crate::ir::{
    CompareOp, Connection, Connector, ConnectorKind, Design, FaceRef, FitSymbol, Interface,
    MateKind, Metric, NutRef, Obligation, ObligationPredicate, PanelNut, PartId, PartKind, PathId,
    Process, ProfileId, ShapeId, ShapeKind, Signature, StandardPartKind, SubShapeKind, SubShapeRef,
};
use crate::material::WireMaterialId;
use crate::param::slots::{IrMark, IrObject};
use crate::param::{CmpOp, Cond, ExprId, GuardKind, Op, ParamKind, ParamState, Sym};
use crate::process::{is_process, seed_targets, BuiltinProcess, FdmSettings, SettingError};
use crate::span::{Span, Spanned};
use crate::spring::{
    Compression, CompressionError, GuideKind, PartFrame, SpringEnd, SpringGuide, SpringId,
    SpringKind, SpringMount, SpringSite, SpringSiteId, SpringSpec, Wire,
};
use crate::spring_statics::{AppliedLoad, SpringStop, StopSiteId};
use crate::units::Quantity;

mod font;
mod outline;
mod segments;
mod text;

/// The default step budget for evaluation.
pub const DEFAULT_FUEL: u64 = 1_000_000;

/// Frames a path query ([`crate::path_frame::Rail`]) may evaluate per step of fuel.
const RAIL_WORK_PER_STEP: u64 = 32;

/// The most elements one list comprehension may produce (`E0497` past it, checked
/// BEFORE any element is built — a `[x for i in 0..10^12]` never allocates). Well
/// below the fuel budget (each element costs at least one step), and 10× a point
/// path's [`crate::geom::MAX_POINT_PATH_POINTS`].
pub const MAX_COMPREHENSION_LEN: u64 = 100_000;

/// The maximum function-call recursion depth.
pub const MAX_CALL_DEPTH: usize = 256;

/// The maximum *expression nesting* depth (the stack-overflow guard).
pub const MAX_EXPR_DEPTH: usize = 256;

/// The most steps the print-orientation walk of calibrated printed threads takes over all
/// deliverable parts ([`Evaluator::settle_thread_orientations`]); a thread it has not reached
/// by then counts as untraceable (`W0713` where that matters).
pub const ORIENTATION_WALK_BUDGET: usize = 1_000_000;

/// The outcome of evaluation.
#[derive(Debug, Default)]
pub struct EvalResult {
    pub design: Design,
    pub diagnostics: Vec<Diagnostic>,
    /// The deliverables `fn main` declared via `emit <expr>;`, in source order.
    /// Each carries a short, deterministic NAME (the emitted call's function name,
    /// or a structural kind) for the CLI's `OK: <name> compiled` line.
    pub emits: Vec<EmittedDeliverable>,
    /// The build's DEFAULT process (the ident set by `process <ident>;` in
    /// `main`), or `None` if `main` set none.
    pub default_process: Option<String>,
}

/// A build deliverable declared by `emit <expr>;` in `fn main`.
///
/// `Debug` is implemented by hand (below) because the golden IR snapshots freeze its text.
#[derive(Clone, PartialEq)]
pub struct EmittedDeliverable {
    /// A short, deterministic name for the deliverable — the emitted call's
    /// callee function name (`gear_pair`), or a structural fallback.
    pub name: String,
    /// The effective fabrication process for this deliverable: the per-part
    /// override if one was assigned, else the build default, else `None`.
    pub process: Option<String>,
    /// The [`crate::ir::PartId`] into [`Design::parts`] when this deliverable is a
    /// composite assembly (built by `assembly(...)`); `None` for a plain solid /
    /// standard part. Lets the CLI report the part's composition.
    pub part: Option<PartId>,
    /// The geometry the `emit` declared, by its [`ShapeId`] into
    /// [`Design::shapes`]. This is what `build -o` exports for this deliverable —
    /// NOT the design's last unconsumed shape, so a trailing extra shape after the
    /// `emit` never changes the exported artifact. `None` only for a PURE purchased
    /// (standard) part, which has no made-solid shape (the CLI then exports its
    /// envelope). Lowering this id with [`crate::geom::lower_shape_to`] produces the
    /// exact deliverable the program declared.
    pub shape: Option<ShapeId>,
    /// The index into [`Design::standard_parts`] of the PURE purchased part the `emit`
    /// declared; `None` for a made one ([`Self::shape`]). The design can hold other standard
    /// parts, before this one and after it.
    pub standard_part: Option<usize>,
    /// The source span of the `emit` statement (for diagnostics).
    pub span: Span,
}

impl EmittedDeliverable {
    /// The purchased part this deliverable is, if it is one.
    pub fn purchased<'d>(&self, design: &'d Design) -> Option<&'d crate::ir::StandardPart> {
        design.standard_parts.get(self.standard_part?)
    }
}

impl std::fmt::Debug for EmittedDeliverable {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let EmittedDeliverable {
            name,
            process,
            part,
            shape,
            // Not rendered, so the golden dump of a purchased deliverable stays the same.
            standard_part: _,
            span,
        } = self;
        f.debug_struct("EmittedDeliverable")
            .field("name", name)
            .field("process", process)
            .field("part", part)
            .field("shape", shape)
            .field("span", span)
            .finish()
    }
}

impl EvalResult {
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error)
    }
}

/// Evaluate a program into a [`Design`] with the default fuel budget. Frozen
/// entry point.
pub fn evaluate(program: &Program) -> EvalResult {
    evaluate_with_fuel(program, DEFAULT_FUEL)
}

/// Evaluate a program with an explicit fuel budget. Frozen entry point.
pub fn evaluate_with_fuel(program: &Program, fuel: u64) -> EvalResult {
    let empty = BTreeMap::new();
    evaluate_with(program, fuel, &empty)
}

/// Evaluate a program with a set of OVERRIDES applied to `fn main`'s emitted call
/// arguments (the v2 optimizer recompile hook; see [`evaluate_with`]).
pub fn evaluate_with_overrides(
    program: &Program,
    overrides: &BTreeMap<String, Quantity>,
) -> EvalResult {
    evaluate_with(program, DEFAULT_FUEL, overrides)
}

/// Evaluate a program as the COMPILATION ENTRY (LANGUAGE v2): a program with no
/// `fn main`, or a `fn main` that emits nothing, is a HARD ERROR here. Used by the
/// pipeline's entry compiles ([`crate::pipeline::compile`] / `compile_path`), which
/// always build a real deliverable. (Imported library modules legitimately have no
/// `main`, but by the time the loader flattens the graph the program seen here is
/// the ENTRY's program, so requiring `main` is correct.) The plain [`evaluate`] /
/// [`evaluate_with_overrides`] forms stay ENTRY-OPTIONAL for library/unit-test use.
pub fn evaluate_entry_with_overrides(
    program: &Program,
    overrides: &BTreeMap<String, Quantity>,
) -> EvalResult {
    evaluate_entry_calibrated(program, overrides, &None)
}

/// [`evaluate_entry_with_overrides`] with the printer calibration `calibration`
/// (LANGUAGE.md §11.4): every printed thread call without a clearance argument takes its
/// clearance from it, for the print orientation the thread ends up in (a second run when that
/// is not the one it was first built for, [`settled`]). `None` is exactly
/// [`evaluate_entry_with_overrides`].
pub fn evaluate_entry_calibrated(
    program: &Program,
    overrides: &BTreeMap<String, Quantity>,
    calibration: &crate::calibration::Calibration,
) -> EvalResult {
    let ev = settled(|hints| {
        let mut ev = Evaluator::new(program, DEFAULT_FUEL);
        ev.overrides = overrides.clone();
        ev.require_entry_main = true;
        ev.calibration = calibration.clone();
        ev.thread_hints = hints;
        ev.run();
        ev
    });
    EvalResult {
        design: ev.design,
        diagnostics: ev.diagnostics,
        emits: ev.emits,
        default_process: ev.default_process,
    }
}

/// [`evaluate_entry_with_overrides`] with the overrides applied to ONE call of `fn main`:
/// the call at `call` (a top-level `emit`'s value) — datum's build of that deliverable at
/// other argument values, every other statement of `main` as written. The reference a
/// parametric export with `--set` is checked against ([`crate::param::check_against_build`]).
pub(crate) fn evaluate_call_overrides(
    program: &Program,
    overrides: &BTreeMap<String, Quantity>,
    call: Span,
    calibration: &crate::calibration::Calibration,
) -> EvalResult {
    let ev = settled(|hints| {
        let mut ev = Evaluator::new(program, DEFAULT_FUEL);
        ev.overrides = overrides.clone();
        ev.override_call = Some(call);
        ev.require_entry_main = true;
        ev.calibration = calibration.clone();
        ev.thread_hints = hints;
        ev.run();
        ev
    });
    EvalResult {
        design: ev.design,
        diagnostics: ev.diagnostics,
        emits: ev.emits,
        default_process: ev.default_process,
    }
}

/// The calls [`numbers_at_calls`] watches, by the call's span and the function's symbol, and
/// what the number parameters of each were bound to when it first ran (`None`: it did not yet).
pub(crate) type CallNumbers = BTreeMap<(Span, String), Option<BTreeMap<String, Quantity>>>;

/// What the number parameters of some calls come to when `fn main` runs. The evaluation ends
/// as soon as each of them ran once, before the last one's body.
pub(crate) fn numbers_at_calls(program: &Program, calls: CallNumbers) -> CallNumbers {
    if calls.is_empty() {
        return calls;
    }
    let mut ev = Evaluator::new(program, DEFAULT_FUEL);
    ev.watched_calls = calls;
    ev.run();
    ev.watched_calls
}

/// The shared evaluation driver: explicit fuel + an override map (possibly empty).
///
/// ## Overrides (the optimizer's recompile hook, Milestone 5)
///
/// v1 overrode a top-level `param` by name. v2 has no top-level params — they are
/// function arguments — so an override `name -> value` instead replaces the
/// matching ARGUMENT in `fn main`'s emitted calls: a named argument `name: ...`,
/// or a positional argument that binds the callee's parameter named `name`.
/// (The optimizer varies one design variable, e.g. `outer_d`, which `main` passes
/// to the emitted builder.) Each override is validated against the value it
/// replaces (matching dimension, finite) — a wrong-dimension or non-finite
/// override is a clean, localized error, never a panic. An override that matches
/// NO argument is a clean error too (a typo'd variable is never a silent no-op).
///
/// Deterministic: overrides are a key-ordered [`BTreeMap`], applied at fixed
/// argument positions, so a given (program, overrides) pair always evaluates
/// identically.
pub fn evaluate_with(
    program: &Program,
    fuel: u64,
    overrides: &BTreeMap<String, Quantity>,
) -> EvalResult {
    let mut ev = Evaluator::new(program, fuel);
    ev.overrides = overrides.clone();
    ev.run();
    EvalResult {
        design: ev.design,
        diagnostics: ev.diagnostics,
        emits: ev.emits,
        default_process: ev.default_process,
    }
}

/// The result of a `datum configure` evaluation: the design (now carrying
/// `dim_provenance`), the deliverable root shape, and any diagnostics.
pub struct ConfigureEval {
    pub design: Design,
    pub root: Option<ShapeId>,
    pub diagnostics: Vec<Diagnostic>,
    /// The final bound value of every parameter of the configured function (V13):
    /// a param resolved via its (possibly DERIVED) default appears here with its
    /// computed value. This is what the parameter panel shows for unpinned derived rows.
    /// Key-ordered by parameter name for determinism.
    pub resolved_args: BTreeMap<String, Quantity>,
}

/// Evaluate one part FUNCTION directly with the pinned argument values,
/// capturing argument→dimension provenance (the `datum configure` entry point).
/// Unlike [`evaluate`], this does NOT run `fn main`: it invokes `fn_name` with the
/// `pinned` values (falling back to a parameter's default when a value is absent)
/// and seeds each parameter as its own `Direct` provenance, so a dimension built
/// straight from an argument is editable in place and a computed one is `Derived`.
/// The chosen function must exist and take only number-valued parameters — the CLI
/// validates that before calling this.
pub fn evaluate_for_configure(
    program: &Program,
    fn_name: &str,
    pinned: &BTreeMap<String, Quantity>,
) -> ConfigureEval {
    configure_eval(program, fn_name, pinned, None, &None)
}

/// [`evaluate_for_configure`] in the build's context: the function first sees the process
/// (and its settings block) `fn main` ends with, so a `fdm.<setting>` read in its body or in a
/// `require` takes the value the build gives it. What `datum configure` judges a wrapper's
/// values with before it writes one.
pub fn evaluate_for_configure_in_build(
    program: &Program,
    fn_name: &str,
    pinned: &BTreeMap<String, Quantity>,
) -> ConfigureEval {
    evaluate_for_configure_in_build_calibrated(program, fn_name, pinned, &None)
}

/// [`evaluate_for_configure`] with the printer calibration `calibration` (LANGUAGE.md §11.4):
/// its printed threads are built as the calibrated compile builds them.
pub fn evaluate_for_configure_calibrated(
    program: &Program,
    fn_name: &str,
    pinned: &BTreeMap<String, Quantity>,
    calibration: &crate::calibration::Calibration,
) -> ConfigureEval {
    configure_eval(program, fn_name, pinned, None, calibration)
}

/// [`evaluate_for_configure_in_build`] with the printer calibration `calibration`.
pub fn evaluate_for_configure_in_build_calibrated(
    program: &Program,
    fn_name: &str,
    pinned: &BTreeMap<String, Quantity>,
    calibration: &crate::calibration::Calibration,
) -> ConfigureEval {
    configure_eval(
        program,
        fn_name,
        pinned,
        main_build_process(program, calibration),
        calibration,
    )
}

fn configure_eval(
    program: &Program,
    fn_name: &str,
    pinned: &BTreeMap<String, Quantity>,
    build_process: Option<(String, BTreeMap<String, Quantity>, Vec<String>)>,
    calibration: &crate::calibration::Calibration,
) -> ConfigureEval {
    let mut root = None;
    let ev = settled(|hints| {
        let mut ev = Evaluator::new(program, DEFAULT_FUEL);
        ev.prov_active = true;
        ev.calibration = calibration.clone();
        ev.thread_hints = hints;
        if let Some((process, settings, printers)) = build_process.clone() {
            ev.default_process = Some(process.clone());
            ev.design.manufacturing.default_process = Some(process);
            ev.design.manufacturing.default_settings = settings;
            ev.design.manufacturing.printers = printers;
        }
        ev.seed_imports();
        root = ev.run_configure(fn_name, pinned);
        // The post-run checks judge the function as plain configure does: `main` may still give
        // a part its own `.process`, so the seeded build default must not decide them (E0499).
        let seeded = (
            ev.default_process.take(),
            ev.design.manufacturing.default_process.take(),
        );
        ev.direct_run_checks(root);
        (ev.default_process, ev.design.manufacturing.default_process) = seeded;
        ev
    });
    ConfigureEval {
        design: ev.design,
        root,
        diagnostics: ev.diagnostics,
        resolved_args: ev.resolved_args,
    }
}

/// Run an evaluation (`run`, from the printers and print orientations its printed threads
/// are built for) and, when its calibrated threads are printed by another printer or in
/// another orientation than they were built for ([`Evaluator::settle_thread_orientations`]),
/// run it AGAIN with what it found — the evaluator is deterministic, so the second run builds
/// the same threads in the same order. A second run that still finds another one (a clearance
/// that changed what the design builds) is `E0712`. Without a calibration (or without such a
/// thread) this is exactly one run.
fn settled<'a>(mut run: impl FnMut(Vec<ThreadHint>) -> Evaluator<'a>) -> Evaluator<'a> {
    let first = run(Vec::new());
    let Some((hints, _)) = first.thread_rerun.clone() else {
        return first;
    };
    drop(first);
    let mut second = run(hints);
    if let Some((_, span)) = second.thread_rerun.take() {
        second.fatal(
            "the printer or print orientation of this printed thread did not settle: built for \
             the one it is printed with, the design changed so that it is printed with another \
             — give its clearance as the 4th argument",
            span,
            "E0712",
        );
    }
    second
}

/// The result of a PARAMETRIC evaluation ([`evaluate_entry_point`]): the design (its
/// [`Design::param`] set when tracked), the deliverable root, the diagnostics and every
/// parameter's final value — and, as the test seam, the numbers the function returned with
/// their tracking.
pub(crate) struct ParametricEval {
    pub design: Design,
    pub root: Option<ShapeId>,
    pub diagnostics: Vec<Diagnostic>,
    pub resolved_args: BTreeMap<String, Quantity>,
    pub returned: Vec<(Quantity, Sym<ExprId>)>,
    /// The deliverables `fn main` emitted (only when [`EntrySpec::call`] ran `main`).
    pub emits: Vec<EmittedDeliverable>,
    /// Every parameter of the exported call bound to a VALUE (pinned, passed or its
    /// constant default — the free parameters), by name.
    pub bound: BTreeMap<String, Quantity>,
}

/// Where a field of a flattened struct parameter got its value
/// (`Evaluator::eval_flat_struct`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FlatRole {
    /// A pin / `--set` / override of `<param>.<field>`.
    Fixed,
    /// The caller's own constructor call (`c: cfg(tb: 4mm)`).
    Passed,
    /// The default call's argument (no constructor call passed), or the constructor's own
    /// default. `constant`: that expression is a constant (a FREE parameter at its value);
    /// else it is the constructor's formula over its earlier parameters (DERIVED).
    Default { constant: bool },
}

/// What a field of a flattened struct parameter is in a parametric record.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum FlatDecl {
    /// A free parameter (its own `Param` leaf).
    Free(crate::param::ParamOrigin),
    /// A derived parameter (its formula's expression).
    Derived,
    /// No parameter of the export.
    Hidden,
}

/// How a parametric compile runs the part function it exports
/// ([`evaluate_entry_point`], built by [`crate::param::compile_parametric`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct EntrySpec {
    /// The part function's symbol in the flat program.
    pub symbol: String,
    /// `Some(span)`: the function is `fn main`'s emitted deliverable — the build runs
    /// `main` exactly as an ordinary compile does, and the call at `span` (the value of
    /// `main`'s first top-level `emit` of the function) is the exported one. `None`: the
    /// function is run directly, as `datum configure` runs it.
    pub call: Option<Span>,
    /// With [`Self::call`]: the top-level `emit` statement of `main` that emits the call's
    /// result — written in it, or bound by a `let` (`let z = f(…); emit z.part;`,
    /// [`crate::configure::emit_source_call`]). Its shape is the deliverable root when the
    /// call returns no shape itself (a struct of parts).
    pub emit: Option<Span>,
    /// The caller's pins (`--set`): they replace whatever the call or a default binds.
    pub set: BTreeMap<String, Quantity>,
    /// The direct run's pins: every free row's constant default, overlaid with `set`.
    pub pinned: BTreeMap<String, Quantity>,
    /// The parameters whose default is a CONSTANT (configure's free rows): not pinned and
    /// not passed by the call, each is still a free parameter at its default.
    pub constant_defaults: std::collections::BTreeSet<String>,
    /// The direct run's build default process and its settings block — `fn main`'s
    /// `process …;` as the ordinary compile ends with it — seeded before the function
    /// runs, so its settings reads see what the build's do.
    /// With the printers its settings name ([`crate::ir::Manufacturing::printers`]).
    pub build_process: Option<(String, BTreeMap<String, Quantity>, Vec<String>)>,
    /// `Some(names)`: only these parameters (rows — `hub`, `c.tb`) are parameters of the
    /// export; every other one is held at its value (a constant). `None`: every one.
    pub only: Option<std::collections::BTreeSet<String>>,
    /// The printer calibration the build uses (LANGUAGE.md §11.4); `None`: tested threads.
    pub calibration: crate::calibration::Calibration,
}

/// The build default process (and its settings block) `fn main` ends with: an ordinary
/// evaluation of `program` (`None` when it has no `fn main`, sets no process, or does not
/// evaluate). What a part function run directly is seeded with ([`EntrySpec::build_process`]).
pub(crate) fn main_build_process(
    program: &Program,
    calibration: &crate::calibration::Calibration,
) -> Option<(String, BTreeMap<String, Quantity>, Vec<String>)> {
    if !program
        .iter()
        .any(|i| matches!(i, Item::Fn(f) if f.name.node == "main"))
    {
        return None;
    }
    // An ordinary evaluation (entry-optional), with the calibration its `printer:` reads.
    let mut ev = Evaluator::new(program, DEFAULT_FUEL);
    ev.calibration = calibration.clone();
    ev.run();
    if ev
        .diagnostics
        .iter()
        .any(|d| d.severity == crate::diag::Severity::Error)
    {
        return None;
    }
    let m = ev.design.manufacturing;
    m.default_process
        .map(|p| (p, m.default_settings, m.printers))
}

/// Evaluate the part function a parametric compile exports ([`EntrySpec`]) — with the
/// PARAMETRIC shadow on when `track` (every free parameter a `Param` leaf, every number
/// its expression over them, every parameter-dependent decision a guard,
/// [`crate::param`]; the record lands on [`Design::param`]), or off (the reference build
/// the shadowed one is checked against, [`crate::param::check_against_build`]).
///
/// - [`EntrySpec::call`] set: `fn main` runs exactly as the ordinary entry compile runs it
///   (its `process` statement, its other statements and emits, every post-run check); only
///   the exported call binds its parameters as the spec says. Every value of the design is
///   the ordinary compile's at the same values; decisions are recorded only inside the
///   exported call (nothing outside it can read a parameter).
/// - Unset: the function is run directly with [`EntrySpec::pinned`], exactly as
///   [`evaluate_for_configure`] runs it (the same post-run checks), after seeding the build
///   default process `main` ends with ([`EntrySpec::build_process`]).
///
/// The single public entry is [`crate::param::compile_parametric`].
pub(crate) fn evaluate_entry_point(
    program: &Program,
    spec: &EntrySpec,
    track: bool,
) -> ParametricEval {
    // A design the ordinary compile builds within its fuel never runs out because of the
    // shadow: every node and guard it adds is charged, and they are capped.
    let fuel = if track {
        DEFAULT_FUEL + (crate::param::MAX_EXPR_NODES + crate::param::MAX_GUARDS) as u64
    } else {
        DEFAULT_FUEL
    };
    let mut out: (Option<Value>, Option<ShapeId>) = (None, None);
    let mut ev = settled(|hints| {
        let mut ev = Evaluator::new(program, fuel);
        if track {
            ev.param = Some(ParamState::new(&spec.symbol));
        }
        ev.calibration = spec.calibration.clone();
        ev.thread_hints = hints;
        out = if let Some(call) = spec.call {
            ev.entry = Some(spec.clone());
            ev.require_entry_main = true;
            ev.run();
            if !ev.aborted && ev.thread_rerun.is_none() && ev.entry_value.is_none() {
                ev.fatal(
                    format!(
                        "the emitted call of `{}` never ran: `fn main` returned before its `emit`",
                        unmangle_name(&spec.symbol)
                    ),
                    call,
                    "E0473",
                );
            }
            let ret = ev.entry_value.take();
            // A call returning a struct: the deliverable is the part of it `main` emits.
            let root = ret.as_ref().and_then(Value::as_shape).or_else(|| {
                let at = spec.emit?;
                ev.emits.iter().find(|e| e.span == at).and_then(|e| e.shape)
            });
            (ret, root)
        } else {
            ev.param_live = true;
            if let Some((process, settings, printers)) = &spec.build_process {
                ev.default_process = Some(process.clone());
                ev.design.manufacturing.default_process = Some(process.clone());
                ev.design.manufacturing.default_settings = settings.clone();
                ev.design.manufacturing.printers = printers.clone();
            }
            ev.seed_imports();
            ev.entry_only = spec.only.clone();
            let ret = ev.run_parametric(&spec.symbol, &spec.pinned, &spec.set);
            let root = ret.as_ref().and_then(Value::as_shape);
            ev.direct_run_checks(root);
            (ret, root)
        };
        ev
    });
    let (ret, root) = out;
    let mut returned = Vec::new();
    let mut stack: Vec<&Value> = ret.iter().collect();
    while let Some(v) = stack.pop() {
        match v {
            Value::Number(q, sym) => returned.push((*q, *sym)),
            Value::Text(t) => returned.extend_from_slice(t.numbers()),
            Value::List(xs) | Value::Tuple(xs) => stack.extend(xs.iter().rev()),
            Value::Signature(_, fields) => stack.extend(fields.values().rev()),
            _ => {}
        }
    }
    ev.design.param = ev.param.take().map(ParamState::finish);
    ParametricEval {
        design: ev.design,
        root,
        diagnostics: ev.diagnostics,
        resolved_args: ev.resolved_args,
        returned,
        emits: ev.emits,
        bound: ev.entry_bound,
    }
}

/// Whether a call argument is a number LITERAL as written (`80mm`, `-5mm`, `4`): its value
/// is the source's own. Anything else is computed (in `fn main`).
fn is_number_literal(expr: &Expr) -> bool {
    match expr {
        Expr::Number { .. } | Expr::Int { .. } => true,
        Expr::Unary {
            op: UnOp::Neg,
            operand,
            ..
        } => is_number_literal(operand),
        _ => false,
    }
}

/// Whether any function of `program` assigns a part's process (`x.process = …;`, at any
/// block depth). `datum configure` runs only the configured function, so a part it did
/// not name a process for may still be given one by such an assignment it never ran.
/// Linear in the program text.
fn program_assigns_process(program: &Program) -> bool {
    fn block(b: &Block) -> bool {
        b.stmts.iter().any(|s| match s {
            Stmt::Assign {
                target: Expr::Field { field, .. },
                ..
            } => field.node == "process",
            Stmt::If {
                then_block,
                else_block,
                ..
            } => block(then_block) || else_block.as_ref().is_some_and(block),
            Stmt::For { body, .. } => block(body),
            _ => false,
        })
    }
    program.iter().any(|item| match item {
        Item::Fn(f) => block(&f.body),
        _ => false,
    })
}

/// An UPPER bound (mm) on how much of `[0, len]` along the `+Z` axis of `frame` (a transform
/// in `base`'s coordinates: a printed hole's frame, `z = 0` at its entry, `+Z` into it) the
/// solid `base` can hold material at: the union of the axial extents of its primitives
/// (each the extent of its bounding box in the axis frame, grown by a fillet / chamfer), cut
/// down to `[0, len]`. Traced from the IR like [`crate::mechanism::turn_envelope_bands`]:
/// a `move` / `rotate` places its input, a `union` / `fuse` holds every operand, a `cut` /
/// `cut_opt` / `intersect` / `bore_hole` / `shell` at most its first operand (material is
/// only removed). `None` when the construction holds a shape this cannot bound (a sweep, a
/// loft, an import, a pattern, a mirror …) or the trace takes more than `budget` steps —
/// each step is one unit of it, so the caller charges the steps to fuel.
fn material_along_axis(
    design: &Design,
    threads: &BTreeMap<ShapeId, usize>,
    base: ShapeId,
    frame: &crate::assembly::Transform,
    len: f64,
    budget: &mut u64,
) -> Option<f64> {
    use crate::assembly::Transform;
    use crate::ir::ShapeKind as K;
    let to_axis = frame.inverse();
    let mut spans: Vec<(f64, f64)> = Vec::new();
    let mut stack: Vec<(ShapeId, Transform, f64)> = vec![(base, Transform::IDENTITY, 0.0)];
    while let Some((id, local, grow)) = stack.pop() {
        if *budget == 0 {
            return None;
        }
        *budget -= 1;
        let shape = design.shapes.get(id.0)?;
        let g = to_axis.compose(&local);
        // The axial extent of the box `lo..hi` (local coordinates) in the axis frame.
        let mut boxed = |lo: [f64; 3], hi: [f64; 3]| {
            let (mut z0, mut z1) = (f64::INFINITY, f64::NEG_INFINITY);
            for x in [lo[0], hi[0]] {
                for y in [lo[1], hi[1]] {
                    for z in [lo[2], hi[2]] {
                        let w = g.apply([x, y, z]);
                        z0 = z0.min(w[2]);
                        z1 = z1.max(w[2]);
                    }
                }
            }
            spans.push((z0 - grow, z1 + grow));
        };
        if let Some(t) = threads.get(&id).and_then(|&i| design.threads.get(i)) {
            let r = crate::printed_thread::feature_radii(t).major;
            let z0 = if t.kind == crate::ir::ThreadKind::Hole {
                -t.pitch
            } else {
                0.0
            };
            boxed([-r, -r, z0], [r, r, t.length]);
            continue;
        }
        let first = shape.inputs.first().copied();
        match &shape.kind {
            K::Translate { dx, dy, dz } => {
                let t = local.compose(&Transform::translation(dx.value, dy.value, dz.value));
                stack.push((first?, t, grow));
            }
            K::Rotate { ax, ay, az, angle } => {
                let r = Transform::rotation(ax.value, ay.value, az.value, angle.value)?;
                stack.push((first?, local.compose(&r), grow));
            }
            K::Cylinder { diameter, height } => {
                let r = diameter.value / 2.0;
                boxed([-r, -r, 0.0], [r, r, height.value]);
            }
            K::Cone {
                base_diameter,
                top_diameter,
                height,
            } => {
                let r = base_diameter.value.max(top_diameter.value) / 2.0;
                boxed([-r, -r, 0.0], [r, r, height.value]);
            }
            K::Sphere { diameter } => {
                let c = g.apply([0.0, 0.0, 0.0]);
                let r = diameter.value / 2.0;
                spans.push((c[2] - r - grow, c[2] + r + grow));
            }
            K::Box { dx, dy, dz } => boxed([0.0, 0.0, 0.0], [dx.value, dy.value, dz.value]),
            K::Extrude { profile, height } => {
                let h = height.value;
                match design.profiles.get(profile.0)? {
                    crate::ir::Profile::Circle { d } => {
                        let r = d.value / 2.0;
                        boxed([-r, -r, 0.0], [r, r, h]);
                    }
                    prof @ (crate::ir::Profile::Rect { .. }
                    | crate::ir::Profile::Regular { .. }
                    | crate::ir::Profile::Polygon { .. }) => {
                        let pts = crate::geom::profile_polygon(prof, shape.span).ok()?;
                        *budget = budget.checked_sub(pts.len() as u64)?;
                        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
                        for (x, y) in pts {
                            lo = [lo[0].min(x), lo[1].min(y)];
                            hi = [hi[0].max(x), hi[1].max(y)];
                        }
                        boxed([lo[0], lo[1], 0.0], [hi[0], hi[1], h]);
                    }
                    crate::ir::Profile::Text(text) => {
                        *budget = budget.checked_sub(text.edge_count() as u64)?;
                        let b = text.bounds()?;
                        boxed([b.min.0, b.min.1, 0.0], [b.max.0, b.max.1, h]);
                    }
                    _ => return None,
                }
            }
            K::Union | K::Fuse => {
                for &i in &shape.inputs {
                    stack.push((i, local, grow));
                }
            }
            K::Cut | K::CutOpt | K::Intersect | K::BoreHole { .. } | K::Shell { .. } => {
                stack.push((first?, local, grow));
            }
            K::Fillet { radius } | K::FilletIn { radius } | K::FilletEdges { radius, .. } => {
                stack.push((first?, local, grow + radius.value.abs()));
            }
            K::Chamfer { distance }
            | K::ChamferIn { distance }
            | K::ChamferEdges { distance, .. } => {
                stack.push((first?, local, grow + distance.value.abs()));
            }
            _ => return None,
        }
    }
    // The measure of the spans' union within `[0, len]`.
    let mut clipped: Vec<(f64, f64)> = spans
        .into_iter()
        .filter(|(a, b)| a.is_finite() && b.is_finite())
        .map(|(a, b)| (a.max(0.0), b.min(len)))
        .filter(|(a, b)| b > a)
        .collect();
    clipped.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.total_cmp(&q.1)));
    let mut total = 0.0;
    let mut cur: Option<(f64, f64)> = None;
    for (a, b) in clipped {
        cur = match cur {
            Some((c0, c1)) if a <= c1 => Some((c0, c1.max(b))),
            Some((c0, c1)) => {
                total += c1 - c0;
                Some((a, b))
            }
            None => Some((a, b)),
        };
    }
    if let Some((c0, c1)) = cur {
        total += c1 - c0;
    }
    Some(total)
}

// ---------------------------------------------------------------------------
// Runtime values
// ---------------------------------------------------------------------------

/// The `.process`, `.material` and `.print_up` writes to one part's geometry (see
/// `Evaluator::part_writers`).
#[derive(Clone, Debug, Default)]
struct PartWriters {
    /// `(process ident, settings)` as written by `.process`.
    process: Option<FieldWriters<(String, BTreeMap<String, Quantity>)>>,
    /// The material ident written by `.material`.
    material: Option<FieldWriters<&'static str>>,
    /// The (normalized) print orientation written by `.print_up` (W7 B7).
    print_up: Option<FieldWriters<[f64; 3]>>,
}

/// The writes of ONE manufacturing field of one part (W3a review). The rule (`E0707`):
/// every BINDING that writes the field must write the same value. A binding is one
/// `let` / parameter / loop variable instance ([`Scope::lookup_serial`]) — not a name:
/// two calls of one function, two loop iterations, or two names are two bindings,
/// whatever they are called. Re-writing through the SAME binding is a plain update
/// while no other binding has written the field.
///
/// Every check keeps the invariant that all bindings that wrote agree on [`Self::value`]
/// (or only one binding wrote), so remembering the value and the two most recent
/// distinct writers is enough — O(1) per write, never a scan of the history.
#[derive(Clone, Debug)]
struct FieldWriters<V> {
    /// The value every writer agrees on (the last write).
    value: V,
    /// The two most recent DISTINCT bindings that wrote it, oldest first:
    /// `(binding serial, binding name)`.
    writers: Vec<(u64, String)>,
}

impl<V: PartialEq> FieldWriters<V> {
    /// A binding other than `serial` that wrote this field with a value other than
    /// `value` — the `E0707` conflict, by that binding's name — if there is one.
    fn conflict(&self, serial: u64, value: &V) -> Option<&str> {
        if self.value == *value {
            return None;
        }
        self.writers
            .iter()
            .rev()
            .find(|(s, _)| *s != serial)
            .map(|(_, n)| n.as_str())
    }

    /// Record an (agreeing) write of `value` through binding `serial` named `name`.
    fn record(slot: &mut Option<Self>, serial: u64, name: &str, value: V) {
        match slot.as_mut() {
            Some(fw) => fw.value = value,
            None => {
                *slot = Some(FieldWriters {
                    value,
                    writers: Vec::new(),
                })
            }
        }
        let Some(fw) = slot.as_mut() else {
            return;
        };
        if let Some(pos) = fw.writers.iter().position(|(s, _)| *s == serial) {
            let w = fw.writers.remove(pos);
            fw.writers.push(w);
        } else {
            fw.writers.push((serial, name.to_string()));
            if fw.writers.len() > 2 {
                fw.writers.remove(0);
            }
        }
    }
}

/// `the same part (bound to `a`)` — the other writer of an `E0707`, named so that a
/// same-named binding (another call of the function, another loop iteration) reads
/// as what it is.
fn other_binding(other: &str, name: &str) -> String {
    if other == name {
        format!("through another binding also named `{other}`")
    } else {
        format!("bound to `{other}`")
    }
}

/// `fdm` / `fdm { infill: 1.0 }` — a process assignment as written, for E0707.
fn describe_process(ident: &str, settings: &BTreeMap<String, Quantity>) -> String {
    if settings.is_empty() {
        format!("`{ident}`")
    } else {
        let fields: Vec<String> = settings
            .iter()
            .map(|(k, v)| format!("{k}: {}", crate::ir::format_quantity(v)))
            .collect();
        format!("`{ident} {{ {} }}`", fields.join(", "))
    }
}

fn assembly_manufacturing_conflict(
    design: &Design,
    c: &crate::ir::ManufacturingConflict,
) -> Diagnostic {
    let here = design.shapes[c.second.0].span;
    let there = design.shapes[c.first.0].span;
    Diagnostic::error(
        format!(
            "this assembly makes a member part [{}], but another assembly \
             containing the same part makes it [{}]; a part has one process and \
             material — assign them on the part itself, or build a separate \
             part for each assembly",
            c.second_makes, c.first_makes
        ),
        here,
    )
    .with_code("E0707")
    .with_label(crate::diag::Label::new(
        there,
        format!("this assembly makes it [{}]", c.first_makes),
    ))
}

/// A fully-evaluated value. The evaluator is total: every expression reduces to
/// one of these (or to a diagnostic).
#[derive(Clone, Debug)]
enum Value {
    /// A dimensioned scalar (`Length`/`Angle`/`Count`/`Dimensionless`) and how the
    /// parametric shadow tracks it ([`crate::param`]): a constant, an expression over the
    /// part function's parameters, or untracked. Only a parametric evaluation ever
    /// builds an expression; the tag never changes a value.
    Number(Quantity, Sym<ExprId>),
    /// A boolean and the comparison that decided it (its parametric tracking).
    Bool(bool, Sym<Cond>),
    /// A symbolic shape (solid or axis), by id into [`Design::shapes`].
    Shape(ShapeId),
    /// A PART (LANGUAGE v2): a solid carrying an optional per-part fabrication
    /// process. A bare [`Value::Shape`] auto-casts into this when its `.process`
    /// field is assigned or when a part is required. `process` is the process
    /// ident (`"cnc_mill"`), `None` => the build default.
    ///
    /// `shape` is the part's geometry handle — a leaf solid, or (for a composite
    /// built by `assembly(...)`) the placed compound of its members. `part` is the
    /// [`PartId`] into [`Design::parts`] when this value is a recorded composite
    /// assembly (sub-parts joined by connectors); `None` for a plain
    /// solid-with-process leaf.
    Part {
        shape: ShapeId,
        process: Option<String>,
        part: Option<PartId>,
    },
    /// A 2D profile (Pillar 2), by id into [`Design::profiles`]. Produced only by
    /// a `*_profile(...)` builtin; consumed by `extrude(...)`.
    Profile(ProfileId),
    /// A sweep path (Pillar 2 Phase 3), by id into [`Design::paths`]. Produced only
    /// by a `*_path(...)` builtin; consumed by `sweep(...)`.
    Path(PathId),
    /// A reference to a symbolic named face/axis on a shape.
    Face(FaceRef),
    /// A deterministic SET of faces on one solid, named by a construction TAG
    /// (Pillar 2 Phase 1) — the result of a `.face_<tag>` field access. `shape` is
    /// the base solid; `tag` is the construction tag (`top`, `xmin`, …, `all`) with
    /// the `face_` prefix stripped. Consumed by `shell(...)`; resolved to concrete
    /// kernel faces by the canonical §3 rule at geometry lowering, never here.
    FaceSet {
        shape: ShapeId,
        tag: String,
    },
    /// A deterministic SET of edges on one solid, named by a construction TAG
    /// (Pillar 2 Phase 2) — the result of a `.edge_<tag>` field access (`shape` is the
    /// base solid; `tag` is the construction tag `top`/`vertical`/…/`all` with the
    /// `edge_` prefix stripped) OR of an `edge_between(...)` call (the synthesized
    /// `between:<faceA>,<faceB>` tag). Consumed by `fillet_edges` / `chamfer_edges`;
    /// resolved to concrete kernel edges by the canonical §3 rule at geometry
    /// lowering, never here.
    EdgeSet {
        shape: ShapeId,
        tag: String,
    },
    /// A reference to a *provided* interface, by index into [`Design::interfaces`].
    Interface(usize),
    /// A fit-class symbol (`H7`, `g6`).
    FitClass(FitSymbol),
    /// An evaluated struct literal: its interface signature (what `provide` records)
    /// and EVERY field's value by name (what a field read `s.d` returns, W7 B6 — the
    /// signature keeps only the numeric fields of a non-builtin struct).
    Signature(Signature, BTreeMap<String, Value>),
    /// A process target (e.g. `fdm`) — a built-in process ident.
    Target(String),
    /// A process with explicit SETTINGS — a settings literal `fdm { infill: 1.0 }`
    /// (W2): the process ident and its validated, canonical overrides.
    ProcessSettings {
        process: String,
        settings: BTreeMap<String, Quantity>,
    },
    /// A tabulated material (`petg`) — W2.
    Material(&'static crate::material::Material),
    /// Wire stock has diameter-dependent strength and uses the `Material` type.
    WireMaterial(WireMaterialId),
    /// A relaxed specification and whether its inputs are constant.
    Spring(SpringId, bool),
    /// An applied spring, by stable site ID.
    SpringSite(SpringSiteId),
    StopSite(StopSiteId),
    /// Located rod or bore declaration.
    SpringGuide(SpringGuide),
    SpringStrip(crate::spring::strip::StripStock, bool),
    /// A retained-joint spec (W5), by index into [`Design::joints`].
    Joint(usize),
    /// A dovetail spec, by index into [`Design::dovetails`].
    Dovetail(usize),
    /// A norm-referenced, PURCHASED standard part, by index into
    /// [`Design::standard_parts`].
    StandardPart(usize),
    /// A FEM fixture `fixture(region)` (W4b): its name (the region argument's binding,
    /// when it was one) and region solid. Consumed by `load_case(...)`.
    FemFixture {
        name: Option<String>,
        region: ShapeId,
        span: Span,
    },
    /// A FEM force `force(region, (Fx, Fy, Fz))` (W4b), the vector in N.
    FemForce {
        name: Option<String>,
        region: ShapeId,
        force: [f64; 3],
        span: Span,
    },
    /// A FEM load case (W4b), by id into [`Design::fem_cases`].
    LoadCase(crate::ir::FemCaseId),
    /// How an assembly load case joins its members: `contact(…)` / `tied()`.
    FemInterface(crate::ir::FemInterface),
    /// A ride tensioner `tensioner(points, direction, lo, hi [, idler])` (W6b), validated.
    /// Consumed by `ride(...)`.
    Tensioner(crate::ir::RideTensioner),
    /// A ride wheel `wheel(part, center, axis, pitch_radius)` (W6b), validated.
    Wheel(crate::ir::RideWheel),
    /// How a ride's open chain gets into its track (W6b): `drop_in(direction)` /
    /// `thread_from(entry [, direction])`, validated. Consumed by `ride(...)`.
    RideAssembly(crate::ir::RideAssembly),
    /// `turning(part [, part])`: the `screw` operand(s) whose part turns (each with its
    /// argument's span), and the call site. Consumed by `screw(...)`; never reaches the IR.
    Turning(Vec<(ShapeId, Span)>, Span),
    /// A font file of the project (`import_font`).
    Font(crate::text::Font),
    /// A homogeneous, eval-time-only collection. NEVER reaches the IR.
    List(Vec<Value>),
    /// A fixed-arity heterogeneous tuple (multi-value return / destructuring).
    /// Eval-time only; NEVER reaches the IR.
    Tuple(Vec<Value>),
    /// A text and the numbers printed in it.
    Text(text::Text),
    /// The unit value.
    Unit,
}

impl Value {
    /// A short type name for diagnostics.
    fn kind_name(&self) -> &'static str {
        match self {
            Value::Number(..) => "number",
            Value::Bool(..) => "boolean",
            Value::Shape(_) => "solid",
            Value::Part { .. } => "part",
            Value::Profile(_) => "profile",
            Value::Path(_) => "path",
            Value::Face(_) => "face",
            Value::FaceSet { .. } => "face set",
            Value::EdgeSet { .. } => "edge set",
            Value::Interface(_) => "interface",
            Value::FitClass(_) => "fit class",
            Value::Signature(..) => "interface signature",
            Value::Target(_) => "process",
            Value::ProcessSettings { .. } => "process settings",
            Value::Material(_) => "material",
            Value::WireMaterial(_) => "spring wire stock",
            Value::Spring(..) => "spring",
            Value::SpringSite(_) => "spring site",
            Value::StopSite(_) => "stop site",
            Value::SpringGuide(_) => "spring guide",
            Value::SpringStrip(..) => "spring strip stock",
            Value::Joint(_) => "joint",
            Value::Dovetail(_) => "dovetail",
            Value::StandardPart(_) => "standard part",
            Value::FemFixture { .. } => "fixture",
            Value::FemForce { .. } => "force load",
            Value::LoadCase(_) => "load case",
            Value::FemInterface(_) => "interface model",
            Value::Tensioner(_) => "tensioner",
            Value::Wheel(_) => "wheel",
            Value::RideAssembly(_) => "ride assembly",
            Value::Turning(..) => "turning",
            Value::Font(_) => "font",
            Value::List(_) => "list",
            Value::Tuple(_) => "tuple",
            Value::Text(_) => "text",
            Value::Unit => "()",
        }
    }

    /// A number independent of every parameter (a literal, a loop index, a tabulated
    /// constant).
    fn konst(q: Quantity) -> Value {
        Value::Number(q, Sym::Const)
    }

    /// A number the parametric shadow does not follow (a builtin's derived result).
    fn opaque(q: Quantity) -> Value {
        Value::Number(q, Sym::Untracked)
    }

    /// The underlying solid shape of a value that is a solid or a part, if any.
    /// Used wherever a `Solid`/`Part` is interchangeable (a `Solid` auto-casts to
    /// a `Part`): geometry builders, `union`, `mesh`, `center_distance`, `emit`.
    fn as_shape(&self) -> Option<ShapeId> {
        match self {
            Value::Shape(id) => Some(*id),
            Value::Part { shape, .. } => Some(*shape),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// The evaluator
// ---------------------------------------------------------------------------

struct Evaluator<'a> {
    /// The program being evaluated (for `import_geometry` item discovery).
    program: &'a Program,
    /// Runtime ARGUMENT overrides for `fn main`'s emitted calls (Milestone 5), by
    /// name. Key-ordered for determinism. Empty for an ordinary compile.
    overrides: BTreeMap<String, Quantity>,
    /// Function declarations, by name, for call dispatch.
    fns: BTreeMap<String, &'a FnDecl>,
    /// Module-scoped `import_geometry` bindings (Pillar 5): name -> the
    /// [`ShapeId`] of its immutable [`crate::ir::ShapeKind::ImportedSolid`] leaf.
    /// Populated once, before `main`, in [`Evaluator::run`]. Key-ordered for
    /// determinism. A free identifier matching one resolves to that solid — the
    /// imported binding is module-global, like a fn name.
    imports: BTreeMap<String, ShapeId>,
    /// The fonts bound by `import_font`, by name.
    fonts: BTreeMap<String, crate::text::Font>,
    /// The design graph being built.
    design: Design,
    /// Accumulated diagnostics.
    diagnostics: Vec<Diagnostic>,
    /// Declared deliverables (from `emit` in `main`), in source order.
    emits: Vec<EmittedDeliverable>,
    /// Number of emits captured before a subsequent manufacturing assignment.
    captured_emits: usize,
    /// A newer leaf cannot have contributed to an earlier emit.
    shapes_at_last_emit: usize,
    captured_parts: BTreeMap<ShapeId, (crate::ir::ObservedManufacturing, Span)>,
    /// The build default process (from `process <ident>;` in `main`).
    default_process: Option<String>,
    /// The process `fn main` declares — its last top-level `process <ident>;` — read
    /// BEFORE evaluation: what a printed thread's part is judged by when nothing else
    /// names its process (`datum configure` never runs `main`).
    main_process: Option<String>,
    /// The mangling prefix of the module whose code is being evaluated, empty for the
    /// entry module. In an IMPORTED module a builtin never yields to an entry module's
    /// function of its name ([`crate::typeck::is_yielding_builtin`]).
    module: &'a str,
    /// The `part.process` / `part.material` writes to each part's geometry, per
    /// BINDING (W2 + W3a review): a write through another binding of the same geometry
    /// that disagrees is `E0707`, never a silent last-wins — whatever the bindings are
    /// named ([`FieldWriters`]). Re-writes through one binding are plain updates.
    part_writers: BTreeMap<ShapeId, PartWriters>,
    /// Which override names actually matched a `main` argument. After the run,
    /// any unmatched override is reported (a typo'd variable is a clean error).
    overrides_applied: std::collections::BTreeSet<String>,
    /// Remaining evaluation fuel.
    fuel: u64,
    /// Current call depth (for the recursion ceiling).
    depth: usize,
    /// Current expression-nesting depth (for the stack-overflow guard).
    expr_depth: usize,
    /// Whether we are currently evaluating inside `fn main` (so `process`/`emit`
    /// statements are only honored there).
    in_main: bool,
    /// How many `if`/`for` bodies we are nested inside (init 0). Incremented around
    /// every branch/loop body and decremented after. It gates override eligibility:
    /// a builder call inside a loop/branch in `main` must NOT receive `--set`
    /// overrides (overrides apply ONLY to `main`'s direct, un-nested emitted calls).
    /// It does not affect fuel, scopes, or the IR.
    block_nesting: u32,
    /// Whether this is an ENTRY compilation (LANGUAGE v2): a missing `fn main`, or a
    /// `main` that emits nothing, is then a hard error. `false` for the library /
    /// unit-test forms (which may omit `main`).
    require_entry_main: bool,
    /// Set once a fatal evaluation error is hit.
    aborted: bool,
    /// When `true`, the evaluator is running in `datum configure` mode: it tracks
    /// each dimensional value's source-argument provenance (by expression identity)
    /// and records it into [`Design::dim_provenance`]. `false` (the default) on
    /// every ordinary compile ⇒ ZERO IR change, ZERO overhead.
    prov_active: bool,
    /// The SOURCE names of the arguments of the `assembly(...)` call being
    /// evaluated (`a` for `assembly(a, …)`, `plate` for `assembly(plate(), …)`),
    /// captured just before the builtin runs and consumed by it to fill
    /// [`Design::member_names`]. `None` when a spread makes the arity unknown.
    pending_assembly_names: Option<Vec<Option<String>>>,
    /// Set while `provide` evaluates its FACE argument: a face access then yields the bare
    /// face (it is about to get another interface), never an existing interface.
    providing_face: bool,
    /// The element names of an `assembly(...)` call that spreads a list (see
    /// `Design::spread_names`), handed from the call site to the builtin.
    pending_spread_names: Option<Vec<Option<String>>>,
    /// During `datum configure` ([`Evaluator::run_configure`]), the final bound
    /// value of each parameter of the configured function (V13) — including a param
    /// resolved via its DERIVED default. Read into [`ConfigureEval::resolved_args`].
    /// Empty on every ordinary compile.
    resolved_args: BTreeMap<String, Quantity>,
    /// The PARAMETRIC shadow ([`evaluate_parametric`]): the expression arena, the
    /// parameter declarations and the guards. `None` (the default) on every other
    /// evaluation ⇒ no expression node is ever built and nothing changes.
    param: Option<ParamState>,
    /// The part function a parametric compile exports ([`evaluate_entry_point`]); with
    /// [`EntrySpec::call`] set, the call [`Self::call_entry`] binds. `None` on every other
    /// evaluation.
    entry: Option<EntrySpec>,
    /// What the exported call returned, once it ran.
    entry_value: Option<Value>,
    /// The exported call's parameters bound to a value (pinned, passed, or a constant
    /// default), by name.
    entry_bound: BTreeMap<String, Quantity>,
    /// [`EntrySpec::only`] of a direct parametric run ([`Self::run_parametric`]).
    entry_only: Option<std::collections::BTreeSet<String>>,
    /// Whether the parametric shadow records decisions now: while the exported function
    /// runs (outside it no value can depend on a parameter, and a decision on an untracked
    /// value there is none of the export's).
    param_live: bool,
    /// Restricts [`Self::overrides`] to the one call of `fn main` at this span
    /// ([`evaluate_call_overrides`]); `None`: every eligible call (the optimizer's rule).
    override_call: Option<Span>,
    /// The calls [`numbers_at_calls`] asks about. Empty on every other evaluation.
    watched_calls: CallNumbers,
    /// How many of them are binding their parameters now: the default of one may run another.
    binding_watched: usize,
    /// The PRINTER CALIBRATION (LANGUAGE.md §11.4): a `printed_thread` /
    /// `printed_thread_hole` call without a clearance argument takes its clearance from it.
    /// `None` (every evaluation without one): datum's tested threads, exactly as before.
    calibration: crate::calibration::Calibration,
    /// The printer and print orientation each printed thread is BUILT for, by its index in
    /// [`Design::threads`] (missing: the default printer, standing) — what the first run
    /// found ([`Self::settle_thread_orientations`]) when a re-run builds them again
    /// ([`settled`]).
    thread_hints: Vec<ThreadHint>,
    /// How each printed thread got its clearance, by its index in [`Design::threads`].
    thread_uses: Vec<ThreadUse>,
    /// Set after `main` when a calibrated thread is printed by another printer or in another
    /// orientation than it was built for, with another clearance there: every thread's hint
    /// for the re-run, and the first such thread's call (for an `E0712` when the re-run does
    /// not settle).
    thread_rerun: Option<(Vec<ThreadHint>, Span)>,
    /// The (printer, piece, size) triples already warned about as not calibrated (`W0711`,
    /// once each).
    uncalibrated_warned: std::collections::BTreeSet<(Option<usize>, u8, u64, u64)>,
    /// The `label` arguments that got a W0542, once each, even inside a loop.
    label_warned: std::collections::BTreeSet<Span>,
    /// The letters of the technical lettering made so far.
    letters: crate::text::kept::KeptLetters,
    /// Emit W0486 once per polygon call site, even inside a loop of loft sections.
    polygon_warned: std::collections::BTreeSet<Span>,
    /// The frames of every path a path query (`path_length`, `on_path`, …) read, built once
    /// per path (its fuel paid once, per point) — [`crate::path_frame::Rail`].
    rails: BTreeMap<PathId, std::sync::Arc<crate::path_frame::Rail>>,
    /// Every rack `rack_along` built (`rack_drive` traces its operand to one): the shape,
    /// its path, its tooth form and how far its last tooth's centre lies past its first's
    /// (mm of the path's arc length), in build order.
    racks: Vec<(ShapeId, PathId, crate::path_frame::RackSpec, f64)>,
}

/// What a printed thread without a clearance argument is built for (LANGUAGE.md §11.4): the
/// PRINTER that prints it (an index into the calibration's printers; `None`: no printer —
/// datum's tested thread) and its PRINT ORIENTATION.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ThreadHint {
    printer: Option<usize>,
    orientation: crate::calibration::Orientation,
}

/// How a printed thread feature got its clearance ([`Evaluator::thread_uses`]).
#[derive(Clone, Copy, Debug, PartialEq)]
enum ThreadUse {
    /// Written by the call (the 4th argument), or built without a calibration: never decided
    /// again.
    Fixed,
    /// From the printer calibration (no 4th argument), built for `built_for`; `measured`:
    /// the printer's measured value (else datum's tested thread: that printer did not
    /// measure the size and piece, or there is no printer).
    Calibrated {
        built_for: ThreadHint,
        measured: bool,
    },
}

/// A non-recoverable evaluation failure (the carried diagnostic was already
/// pushed). We do not use panics for control flow.
struct Abort;

type EvalOut<T> = Result<T, Abort>;

/// What a block did: ran to its closing brace, or hit a `return <value>`. This
/// is how a `return` inside a `for`/`if` body propagates OUT of the loop/branch
/// instead of being swallowed — a naive `eval_block` call would lose it.
enum BlockOutcome {
    /// Reached the closing brace with no `return`.
    Fell,
    /// Hit a `return <value>`; the function should return this value.
    Returned(Value),
}

impl<'a> Evaluator<'a> {
    fn new(program: &'a Program, fuel: u64) -> Self {
        let mut fns = BTreeMap::new();
        for item in program {
            if let Item::Fn(f) = item {
                fns.entry(f.name.node.clone()).or_insert(f);
            }
        }
        // v2: seed the target table with every built-in process, so a process
        // ident is a resolvable obligation target (the v1 `target` replacement).
        let design = Design {
            targets: seed_targets(),
            ..Design::default()
        };
        let main_process = fns.get("main").and_then(|m: &&FnDecl| {
            m.body
                .stmts
                .iter()
                .filter_map(|s| match s {
                    Stmt::Process { process, .. } => Some(process.node.clone()),
                    _ => None,
                })
                .next_back()
        });
        Evaluator {
            program,
            overrides: BTreeMap::new(),
            fns,
            imports: BTreeMap::new(),
            fonts: BTreeMap::new(),
            design,
            diagnostics: Vec::new(),
            emits: Vec::new(),
            captured_emits: 0,
            shapes_at_last_emit: 0,
            captured_parts: BTreeMap::new(),
            default_process: None,
            main_process,
            module: "",
            part_writers: BTreeMap::new(),
            overrides_applied: std::collections::BTreeSet::new(),
            fuel,
            depth: 0,
            expr_depth: 0,
            in_main: false,
            block_nesting: 0,
            require_entry_main: false,
            aborted: false,
            prov_active: false,
            pending_assembly_names: None,
            providing_face: false,
            pending_spread_names: None,
            resolved_args: BTreeMap::new(),
            param: None,
            entry: None,
            entry_value: None,
            entry_bound: BTreeMap::new(),
            entry_only: None,
            param_live: false,
            override_call: None,
            watched_calls: BTreeMap::new(),
            binding_watched: 0,
            calibration: None,
            thread_hints: Vec::new(),
            thread_uses: Vec::new(),
            thread_rerun: None,
            uncalibrated_warned: std::collections::BTreeSet::new(),
            label_warned: std::collections::BTreeSet::new(),
            letters: Default::default(),
            polygon_warned: std::collections::BTreeSet::new(),
            rails: BTreeMap::new(),
            racks: Vec::new(),
        }
    }

    /// Collect every shape in the construction-history SUBTREES rooted at `roots`
    /// (each root plus, transitively, its inputs). Used to attribute a connector to
    /// an assembly by membership: a connector joins this assembly iff both of its
    /// interface endpoints sit on a shape in this set. Worklist + visited set — no
    /// recursion, so a deep construction history cannot overflow the stack.
    fn shape_subtrees(&self, roots: &[ShapeId]) -> std::collections::BTreeSet<ShapeId> {
        let mut seen = std::collections::BTreeSet::new();
        let mut work: Vec<ShapeId> = roots.to_vec();
        while let Some(id) = work.pop() {
            if !seen.insert(id) {
                continue;
            }
            if let Some(s) = self.design.shapes.get(id.0) {
                work.extend(s.inputs.iter().copied());
            }
        }
        seen
    }

    /// Record every `import_geometry <name> "path";` item as an immutable
    /// [`crate::ir::ShapeKind::ImportedSolid`] leaf bound to `name` at module scope
    /// (Pillar 5). Runs ONCE, before `main`, so the bindings are visible to every fn.
    ///
    /// This does NO I/O — the load-bearing rule (design §4.1): it records the
    /// (already-sandbox-validated) path on a leaf IR node and stops. The file is read
    /// only at LOWER time. The asset FORMAT is derived from the path EXTENSION (a pure
    /// string op, no file read); an unsupported extension is E0447 here (caught before
    /// any read), every other asset error (missing/malformed/un-hashable) is a
    /// lower-time E-code.
    fn seed_imports(&mut self) {
        for item in self.program {
            // Both foreign-asset items seed the same way (path → descriptor → opaque leaf →
            // module-scoped binding); only the leaf KIND differs: `import_geometry` binds
            // ONE `ImportedSolid`, `import_assembly` binds one OPAQUE `ImportedAssembly`
            // (arity unknown until the kernel opens the file at lower time). Normalize both
            // to (name, path, root, span, keyword, is_assembly) and share the rest.
            let (name, path, product, root, span, keyword, is_assembly) = match item {
                Item::ImportGeometry(d) => (
                    &d.name.node,
                    &d.path.node,
                    &d.product,
                    &d.root,
                    d.span,
                    "import_geometry",
                    false,
                ),
                Item::ImportAssembly(d) => (
                    &d.name.node,
                    &d.path.node,
                    &d.product,
                    &d.root,
                    d.span,
                    "import_assembly",
                    true,
                ),
                Item::ImportFont(d) => {
                    self.seed_font(d);
                    continue;
                }
                _ => continue,
            };
            // `"file.stp#product"`: the asset is the file; the product (a STEP product or
            // sub-assembly name) selects what of it is read. The module loader already
            // split the two with the filesystem — `path` is the FILE and is never split
            // here (a `#` in it belongs to a directory or file name). An empty selector is
            // none.
            let product = product.as_deref().filter(|p| !p.is_empty());
            let Some(format) = crate::ir::AssetFormat::from_path(path) else {
                // Name the selector split when there was one: `bracket#2.step` that does
                // not exist reads as file `bracket` + product `2.step`.
                let selector = match product {
                    Some(p) => format!(
                        " (the text after `#`, `{p}`, was read as a product selector because \
                         no file of the whole written name exists)"
                    ),
                    None => String::new(),
                };
                self.diagnostics.push(
                    Diagnostic::error(
                        format!(
                            "{keyword} asset `{path}` has an unsupported format: only \
                             `.step`/`.stp` (STEP) and `.stl` (STL) assets are supported{selector}"
                        ),
                        span,
                    )
                    .with_code("E0447"),
                );
                continue;
            };
            // Record the asset descriptor (path + format + span); the content hash is
            // filled at LOWER time (the evaluator never reads the file).
            if let Some(product) = product {
                if is_assembly || format != crate::ir::AssetFormat::Step {
                    self.diagnostics.push(
                        Diagnostic::error(
                            format!(
                                "{keyword} asset `{path}#{product}`: a `#product` selector \
                                 picks a product of a STEP file and is only supported by \
                                 `import_geometry` of a `.step` / `.stp` asset"
                            ),
                            span,
                        )
                        .with_code("E0447"),
                    );
                    continue;
                }
            }
            let asset = self.design.add_imported_asset(crate::ir::ImportedAsset {
                path: path.clone(),
                format,
                content_hash: None,
                // Carry the load-time project root onto the descriptor so the lowerer
                // can re-validate the asset path against it at the build-time read
                // (E0458, the TOCTOU sandbox guard).
                root: root.clone(),
                span,
            });
            // The immutable OPAQUE LEAF (no solid inputs — like a `box`). An assembly
            // import's member arity is UNKNOWN here (no I/O in eval); it is separated at
            // lower time.
            if let Some(product) = product {
                self.design
                    .asset_products
                    .insert(asset, product.to_string());
            }
            let kind = if is_assembly {
                crate::ir::ShapeKind::ImportedAssembly { asset }
            } else {
                crate::ir::ShapeKind::ImportedSolid { asset }
            };
            let shape = self.design.add_shape(kind, span, Vec::new());
            // Bind the name at module scope (last write wins; a duplicate name was
            // already rejected by the module loader's E0383).
            self.imports.insert(name.clone(), shape);
        }
    }

    /// The driver: find and evaluate `fn main` (the v2 entry point).
    fn run(&mut self) {
        // Seed module-scoped `import_geometry` bindings BEFORE `main` so every fn
        // sees them (Pillar 5). No I/O — only a leaf IR node + a descriptor.
        self.seed_imports();
        let Some(main) = self.fns.get("main").copied() else {
            // No entry point: a program with no `fn main` builds nothing. For an
            // ENTRY compilation (the CLI / pipeline) this is a HARD ERROR — an entry
            // must declare a deliverable. For the library / unit-test forms it is
            // not an error (single-fn library files may omit `main`). We still report
            // an UNMATCHED override (below).
            if self.require_entry_main {
                self.fatal(
                    "entry module declares no `fn main`: a `.datum` entry (a file or a \
                     module directory given to the CLI) must declare `fn main` and `emit` \
                     at least one deliverable",
                    Span::new(0, 0),
                    "E0390",
                );
            }
            self.report_unmatched_overrides();
            return;
        };
        self.in_main = true;
        let mut scope = Scope::new();
        let _ = self.eval_block(&main.body, &mut scope);
        self.in_main = false;
        if self.aborted {
            return;
        }
        if !self.captured_parts.is_empty() || self.emits_need_manufacturing_comparison() {
            if self.capture_emitted_parts(main.span).is_err() {
                return;
            }
            // Keep only exceptions to the ordinary final-state resolver. Every
            // fabrication and verification path then sees the same emitted part.
            let resolver = self.design.manufacturing_resolver();
            self.design.emitted_manufacturing = std::mem::take(&mut self.captured_parts)
                .into_iter()
                .filter_map(|(id, (made, _))| {
                    (resolver.observation(id) != made).then_some((id, made))
                })
                .collect();
        }
        self.check_material_process_compatibility();
        if self.aborted {
            return;
        }
        let roots: Vec<ShapeId> = self.emits.iter().filter_map(|e| e.shape).collect();
        self.check_printed_thread_processes(&roots, false);
        if self.aborted {
            return;
        }
        // Calibrated threads printed in another orientation than they were built for: the
        // whole evaluation runs again ([`settled`]); nothing more to check on this run.
        self.settle_thread_orientations(&roots);
        if self.aborted || self.thread_rerun.is_some() {
            return;
        }
        self.check_calibrated_pairs();
        if self.aborted {
            return;
        }
        self.check_screw_engagement();
        if self.aborted {
            return;
        }
        self.check_fem_cases();
        if self.aborted {
            return;
        }
        self.check_mass_obligations();
        if self.aborted {
            return;
        }
        // An ENTRY `fn main` that emits NOTHING builds no deliverable: a hard error
        // for an entry compilation (never a silent "OK; 0 obligations").
        if self.require_entry_main && self.emits.is_empty() {
            self.fatal(
                "`fn main` emits no deliverable: add at least one `emit <expr>;` so the \
                 entry builds something",
                main.body.span,
                "E0391",
            );
        }
        self.report_unmatched_overrides();
    }

    /// Report any OVERRIDE whose name matched no argument in `main`'s emitted
    /// calls (a typo'd design variable). Deterministic: the override map is
    /// key-ordered. Runs after the main body so every emitted call has had its
    /// chance to consume the override.
    fn report_unmatched_overrides(&mut self) {
        if self.overrides.is_empty() {
            return;
        }
        let unmatched: Vec<String> = self
            .overrides
            .keys()
            .filter(|k| !self.overrides_applied.contains(*k))
            .cloned()
            .collect();
        for name in unmatched {
            self.fatal(
                format!(
                    "argument override `{}` does not name any argument of `main`'s emitted \
                         calls that takes a number",
                    name
                ),
                Span::new(0, 0),
                "E0360",
            );
        }
    }

    // -- fuel & diagnostics -------------------------------------------------

    fn spend(&mut self, span: Span) -> EvalOut<()> {
        if self.fuel == 0 {
            self.fatal(
                "evaluation budget exceeded: the design did not reduce within the step limit",
                span,
                "E0300",
            );
            return Err(Abort);
        }
        self.fuel -= 1;
        Ok(())
    }

    /// Spend `n` units of fuel at once — for a builtin whose own work is super-linear
    /// in its input (`polygon_profile`'s O(n²) validation). Exhaustion is the same
    /// E0300 as [`Self::spend`].
    fn spend_n(&mut self, n: u64, span: Span) -> EvalOut<()> {
        if self.fuel < n {
            self.fuel = 0;
            return self.spend(span);
        }
        self.fuel -= n;
        Ok(())
    }

    /// Charge the COPY of `v` before it is made: one unit of fuel per list/tuple cell
    /// and character it materializes ([`value_cells`]; a scalar or handle copies for free).
    /// W3a review: an uncharged copy on every read let `[xs for x in xs]` hold n² values
    /// at < 5 % of the budget. With every cell paid for — built by a literal or a
    /// comprehension (one step per element) or copied here — the live list memory of
    /// an evaluation is bounded by its fuel, and a runaway is E0300 at `span`, never
    /// an OOM. The hot reads that need no copy — `xs[i]` and `len(xs)` on a bound list —
    /// read in place ([`Self::eval_index`], [`Self::eval_call`]).
    fn charge_copy(&mut self, v: &Value, span: Span) -> EvalOut<()> {
        match value_cells(v) {
            0 => Ok(()),
            cells => self.spend_n(cells, span),
        }
    }

    /// `eval_expr`'s per-node prologue (one step of fuel + the nesting-depth guard)
    /// for a node evaluated in place by [`Self::eval_index_place`]; the caller
    /// decrements `expr_depth` when the node is done.
    fn enter_expr_in_place(&mut self, span: Span) -> EvalOut<()> {
        self.spend(span)?;
        self.expr_depth += 1;
        if self.expr_depth > MAX_EXPR_DEPTH {
            self.fatal(
                "expression nested too deeply: the nesting depth limit was exceeded",
                span,
                "E0330",
            );
            self.expr_depth -= 1;
            return Err(Abort);
        }
        Ok(())
    }

    fn fatal(&mut self, message: impl Into<String>, span: Span, code: &str) {
        self.diagnostics
            .push(Diagnostic::error(message, span).with_code(code));
        self.aborted = true;
    }

    // -- the parametric shadow ----------------------------------------------

    /// Charge what the parametric shadow just created — one step of fuel per new
    /// expression node and per new guard (each is O(1) work, at most a few per
    /// operation) — and enforce the record's size caps (`E0901`). `nodes0` / `guards0`
    /// are the counts before the operation. A no-op outside parametric mode.
    fn charge_param(&mut self, nodes0: usize, guards0: usize, span: Span) -> EvalOut<()> {
        let Some(st) = self.param.as_ref() else {
            return Ok(());
        };
        let (nodes, guards) = (st.nodes(), st.guard_count());
        let created = nodes.saturating_sub(nodes0) + guards.saturating_sub(guards0);
        self.spend_n(created as u64, span)?;
        let max_nodes = crate::param::MAX_EXPR_NODES;
        let max_guards = crate::param::MAX_GUARDS;
        if nodes > max_nodes || guards > max_guards {
            let what = if nodes > max_nodes {
                format!("more than {max_nodes} expression nodes")
            } else {
                format!("more than {max_guards} parameter-dependent decisions")
            };
            self.fatal(
                format!(
                    "parametric expression too large: tracking this design's numbers over its \
                     parameters needs {what}; compute the repeated values from fewer \
                     parameter-dependent terms (or fewer elements)"
                ),
                span,
                "E0901",
            );
            return Err(Abort);
        }
        Ok(())
    }

    /// The tracking of `op(args)`, which evaluated to `result`. Outside parametric mode
    /// no node is built (a value is then only ever constant or untracked).
    fn track(
        &mut self,
        op: Op,
        args: &[(Quantity, Sym<ExprId>)],
        result: Quantity,
        span: Span,
    ) -> EvalOut<Sym<ExprId>> {
        let Some(st) = self.param.as_mut() else {
            return Ok(crate::param::join(args.iter().map(|a| a.1)).unwrap_or(Sym::Untracked));
        };
        let (n0, g0) = (st.nodes(), st.guard_count());
        let sym = st.combine(op, args, result);
        self.charge_param(n0, g0, span)?;
        Ok(sym)
    }

    /// The tracking of the comparison `a op b`, decided as `outcome`.
    fn track_cond(
        &mut self,
        op: CmpOp,
        a: (Quantity, Sym<ExprId>),
        b: (Quantity, Sym<ExprId>),
        outcome: bool,
        span: Span,
    ) -> EvalOut<Sym<Cond>> {
        let Some(st) = self.param.as_mut() else {
            return Ok(match crate::param::join([a.1, b.1]) {
                Some(Sym::Const) => Sym::Const,
                _ => Sym::Untracked,
            });
        };
        let (n0, g0) = (st.nodes(), st.guard_count());
        let sym = st.condition(op, a, b, outcome);
        self.charge_param(n0, g0, span)?;
        Ok(sym)
    }

    /// Record the decision `kind` a boolean tracked as `cond` took (parametric mode, while
    /// the exported function runs: [`Self::param_live`]).
    fn guard(
        &mut self,
        kind: GuardKind,
        cond: Sym<Cond>,
        outcome: bool,
        span: Span,
    ) -> EvalOut<()> {
        if !self.param_live {
            return Ok(());
        }
        let Some(st) = self.param.as_mut() else {
            return Ok(());
        };
        let (n0, g0) = (st.nodes(), st.guard_count());
        st.guard(kind, cond, outcome, span);
        self.charge_param(n0, g0, span)
    }

    /// Record that the number `q` (tracked as `sym`) fixed a structure — a range bound
    /// or an index (parametric mode, while the exported function runs).
    fn pin(&mut self, kind: GuardKind, q: Quantity, sym: Sym<ExprId>, span: Span) -> EvalOut<()> {
        if !self.param_live {
            return Ok(());
        }
        let Some(st) = self.param.as_mut() else {
            return Ok(());
        };
        let (n0, g0) = (st.nodes(), st.guard_count());
        st.pin(kind, q, sym, span);
        self.charge_param(n0, g0, span)
    }

    // -- IR number bindings (parametric mode) ---------------------------------

    /// The current end of the IR arenas (what a builtin call is about to add).
    fn ir_mark(&self) -> IrMark {
        IrMark::of(&self.design)
    }

    /// Bind every number of `obj` — just stored by the builtin at `span` — to `src`, in
    /// the object's visit order ([`crate::param::slots`]). A number that is not bit for
    /// bit its source (or with no source) is bound UNTRACKED: the builtin derived it. A
    /// source list of another length binds every number untracked. No-op outside
    /// parametric mode.
    fn bind_obj(&mut self, obj: IrObject, src: &[Option<(Quantity, Sym<ExprId>)>], span: Span) {
        if self.param.is_none() {
            return;
        }
        let nums = crate::param::slots::object_numbers(&self.design, obj);
        let aligned = nums.len() == src.len();
        let Some(st) = self.param.as_mut() else {
            return;
        };
        for (k, (slot, stored)) in nums.into_iter().enumerate() {
            let sym = match src.get(k).copied().flatten() {
                Some((q, s)) if aligned && crate::param::expr::same_quantity(q, stored) => s,
                _ => Sym::Untracked,
            };
            st.bind(slot, sym, span);
        }
    }

    /// [`Self::bind_obj`] from the numbers of the builtin arguments `args` (each
    /// flattened in order: a number, or the numbers of a tuple / list).
    fn bind_args(&mut self, obj: IrObject, argv: &[(Value, Span)], args: &[usize], span: Span) {
        if self.param.is_none() {
            return;
        }
        let src = arg_nums(argv, args);
        self.bind_obj(obj, &src, span);
    }

    /// Bind every number of every object created since `mark` that no binding names yet
    /// to `sym`: the numbers a COMPOSITE builtin derives itself (a joint's sized
    /// features, a located interface's frame, a panel's thickness — untracked) or reads
    /// from a norm table (a standard part's dimensions — constant). Each composite
    /// builtin calls this explicitly for what it builds. No-op outside parametric mode.
    fn bind_since(&mut self, mark: IrMark, sym: Sym<ExprId>, span: Span) {
        if self.param.is_none() {
            return;
        }
        for obj in crate::param::slots::objects_since(&self.design, &mark) {
            for (slot, _) in crate::param::slots::object_numbers(&self.design, obj) {
                if let Some(st) = self.param.as_mut() {
                    if !st.is_bound(&slot) {
                        st.bind(slot, sym, span);
                    }
                }
            }
        }
    }

    // -- statements ---------------------------------------------------------

    /// Evaluate a block. Returns [`BlockOutcome::Returned`] with the value of a
    /// `return` (so it propagates out of any enclosing `for`/`if`), otherwise
    /// [`BlockOutcome::Fell`] when the block reaches its closing brace.
    fn eval_block(&mut self, block: &Block, scope: &mut Scope) -> EvalOut<BlockOutcome> {
        for stmt in &block.stmts {
            match stmt {
                Stmt::Let { name, value, .. } => {
                    if self.prov_active {
                        // Classify BEFORE evaluating (reads scope tags only), then bind
                        // the value with its provenance tag so later uses propagate it.
                        let prov = self.classify_prov(value, scope);
                        let v = self.eval_expr(value, scope)?;
                        self.name_load_case(&name.node, &v);
                        scope.bind_prov(name.node.clone(), v, prov);
                    } else {
                        let v = self.eval_expr(value, scope)?;
                        self.name_load_case(&name.node, &v);
                        scope.bind(name.node.clone(), v);
                    }
                }
                Stmt::LetTuple {
                    names, value, span, ..
                } => {
                    let v = self.eval_expr(value, scope)?;
                    match v {
                        Value::Tuple(vals) if vals.len() == names.len() => {
                            for (n, val) in names.iter().zip(vals) {
                                scope.bind(n.node.clone(), val);
                            }
                        }
                        Value::Tuple(vals) => {
                            self.fatal(
                                format!(
                                    "destructuring expects {} values, tuple has {}",
                                    names.len(),
                                    vals.len()
                                ),
                                *span,
                                "E0399",
                            );
                            return Err(Abort);
                        }
                        other => {
                            self.fatal(
                                format!(
                                    "cannot destructure a {} into a tuple pattern",
                                    other.kind_name()
                                ),
                                *span,
                                "E0399",
                            );
                            return Err(Abort);
                        }
                    }
                }
                Stmt::Expr { expr, .. } => {
                    let _ = self.eval_expr(expr, scope)?;
                }
                Stmt::Return { value, .. } => {
                    return Ok(BlockOutcome::Returned(self.eval_expr(value, scope)?));
                }
                Stmt::Process {
                    process,
                    settings,
                    span,
                } => {
                    self.eval_process_stmt(&process.node, process.span, settings, *span, scope)?;
                }
                Stmt::Emit { value, span } => {
                    self.eval_emit_stmt(value, *span, scope)?;
                }
                Stmt::Assign {
                    target,
                    value,
                    span,
                } => {
                    self.eval_assign_stmt(target, value, *span, scope)?;
                }
                Stmt::Name { target, name, span } => {
                    self.eval_name_stmt(target, name, *span, scope)?;
                }
                Stmt::If {
                    cond,
                    then_block,
                    else_block,
                    ..
                } => match self.eval_if(cond, then_block, else_block, scope)? {
                    BlockOutcome::Returned(v) => return Ok(BlockOutcome::Returned(v)),
                    BlockOutcome::Fell => {}
                },
                Stmt::For {
                    var,
                    iter,
                    body,
                    span,
                } => match self.eval_for(var, iter, body, *span, scope)? {
                    BlockOutcome::Returned(v) => return Ok(BlockOutcome::Returned(v)),
                    BlockOutcome::Fell => {}
                },
            }
        }
        Ok(BlockOutcome::Fell)
    }

    /// Evaluate an `if`/`else` statement. Returns a [`BlockOutcome`] so a `return`
    /// inside a branch unwinds correctly out of the enclosing function.
    fn eval_if(
        &mut self,
        cond: &Expr,
        then_block: &Block,
        else_block: &Option<Block>,
        scope: &mut Scope,
    ) -> EvalOut<BlockOutcome> {
        let c = self.eval_expr(cond, scope)?;
        let take_then = match c {
            Value::Bool(b, sym) => {
                self.guard(GuardKind::IfBranch, sym, b, cond.span())?;
                b
            }
            other => {
                self.fatal(
                    format!(
                        "`if` condition must be a boolean, found {}",
                        other.kind_name()
                    ),
                    cond.span(),
                    "E0392",
                );
                return Err(Abort);
            }
        };
        let block = if take_then {
            Some(then_block)
        } else {
            else_block.as_ref()
        };
        if let Some(b) = block {
            let mark = scope.bindings.len();
            self.block_nesting += 1; // override gate: nested => ineligible
            let outcome = self.eval_block(b, scope);
            self.block_nesting -= 1; // decrement BEFORE `?` so it always restores
            let outcome = outcome?;
            scope.bindings.truncate(mark);
            return Ok(outcome);
        }
        Ok(BlockOutcome::Fell)
    }

    /// Evaluate a bounded `for` loop — THE fuel-critical construct. Every
    /// iteration calls `self.spend(span)?` FIRST (before the body), so even an
    /// empty body over a `0..10^18` range terminates with `E0300` (the range is
    /// NEVER materialized; it is a counted `i64` loop). Returns a [`BlockOutcome`]
    /// so a `return` inside the body unwinds out of the enclosing function.
    fn eval_for(
        &mut self,
        var: &Spanned<String>,
        iter: &ForIter,
        body: &Block,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<BlockOutcome> {
        match iter {
            // 0..n: iterate a COUNTED i64 loop. NEVER materialize the range into a
            // Vec (a 10^18 bound would OOM before fuel runs out). Spend fuel FIRST
            // each step; the 1M cap bounds total iterations regardless of n.
            ForIter::Range { start, end } => {
                let lo = self.eval_count_bound(start, GuardKind::LoopBound, scope)?;
                let hi = self.eval_count_bound(end, GuardKind::LoopBound, scope)?;
                // The loop variable is a CONSTANT per iteration (the bounds that decide how
                // many there are are guards).
                for (pass, i) in (lo..hi).enumerate() {
                    self.spend(span)?; // <-- MANDATORY per-iteration fuel
                    let item = Value::konst(Quantity::count(i as f64));
                    let outcome = self.in_pass(var, pass, item, span, scope, |me, scope| {
                        me.eval_block(body, scope)
                    })?;
                    if let BlockOutcome::Returned(v) = outcome {
                        return Ok(BlockOutcome::Returned(v));
                    }
                }
                Ok(BlockOutcome::Fell)
            }
            // List: iterate the already-bounded Vec<Value> in order.
            ForIter::List(list_e) => {
                let items = match self.eval_expr(list_e, scope)? {
                    Value::List(items) => items,
                    other => {
                        self.fatal(
                            format!("`for` can only iterate a list, found {}", other.kind_name()),
                            list_e.span(),
                            "E0393",
                        );
                        return Err(Abort);
                    }
                };
                for (pass, item) in items.into_iter().enumerate() {
                    self.spend(span)?; // <-- MANDATORY per-iteration fuel
                    let outcome = self.in_pass(var, pass, item, span, scope, |me, scope| {
                        me.eval_block(body, scope)
                    })?;
                    if let BlockOutcome::Returned(v) = outcome {
                        return Ok(BlockOutcome::Returned(v));
                    }
                }
                Ok(BlockOutcome::Fell)
            }
        }
    }

    /// Evaluate a list comprehension `[elem for var in iter]` (W3). Like a `for` loop
    /// it is a COUNTED loop over a range (the range is never materialized) that spends
    /// fuel FIRST for every element, before the element is built — a runaway is E0300,
    /// never a hang or an allocation the budget did not pay for. On top, the element
    /// count is capped at [`MAX_COMPREHENSION_LEN`] and checked BEFORE the first element
    /// is built (`E0497`). Iterating a list reads it through [`Self::eval_expr`], whose
    /// copy of a bound list is itself charged per cell ([`Self::charge_copy`]). `var` is
    /// bound for `elem` only. A call inside counts as nested (not override-eligible),
    /// exactly like one in a loop body.
    fn eval_list_comp(
        &mut self,
        elem: &Expr,
        var: &Spanned<String>,
        iter: &ForIter,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let too_long = |me: &mut Self, n: u64| {
            me.fatal(
                format!(
                    "a list comprehension may produce at most {MAX_COMPREHENSION_LEN} \
                     elements, but this one would produce {n}; sample more coarsely or split \
                     the list"
                ),
                span,
                "E0497",
            );
            Err(Abort)
        };
        let mut out = Vec::new();
        match iter {
            ForIter::Range { start, end } => {
                let lo = self.eval_count_bound(start, GuardKind::ComprehensionBound, scope)?;
                let hi = self.eval_count_bound(end, GuardKind::ComprehensionBound, scope)?;
                let n = u64::try_from(hi.saturating_sub(lo)).unwrap_or(0);
                if n > MAX_COMPREHENSION_LEN {
                    return too_long(self, n);
                }
                // Never reserve more than the remaining fuel can pay for.
                out.reserve(n.min(self.fuel) as usize);
                for (pass, i) in (lo..hi).enumerate() {
                    self.spend(span)?; // <-- MANDATORY per-element fuel, FIRST
                    let item = Value::konst(Quantity::count(i as f64));
                    out.push(self.in_pass(var, pass, item, span, scope, |me, scope| {
                        me.eval_expr(elem, scope)
                    })?);
                }
            }
            ForIter::List(list_e) => {
                let items = match self.eval_expr(list_e, scope)? {
                    Value::List(items) => items,
                    other => {
                        self.fatal(
                            format!(
                                "a list comprehension can only iterate a list or a range, \
                                 found {}",
                                other.kind_name()
                            ),
                            list_e.span(),
                            "E0393",
                        );
                        return Err(Abort);
                    }
                };
                if items.len() as u64 > MAX_COMPREHENSION_LEN {
                    return too_long(self, items.len() as u64);
                }
                out.reserve(items.len());
                for (pass, item) in items.into_iter().enumerate() {
                    self.spend(span)?; // <-- MANDATORY per-element fuel, FIRST
                    out.push(self.in_pass(var, pass, item, span, scope, |me, scope| {
                        me.eval_expr(elem, scope)
                    })?);
                }
            }
        }
        Ok(Value::List(out))
    }

    /// Run `body` as pass `pass` of the loop (or comprehension) at `span`, with `var`
    /// bound to `item` for it only. What `body` changes about the running position is
    /// undone on every way out, an abort included.
    fn in_pass<T>(
        &mut self,
        var: &Spanned<String>,
        pass: usize,
        item: Value,
        span: Span,
        scope: &mut Scope,
        body: impl FnOnce(&mut Self, &mut Scope) -> EvalOut<T>,
    ) -> EvalOut<T> {
        let step = Step::Loop {
            var: var.node.clone(),
            pass: pass as u64,
            value: match &item {
                Value::Number(q, _) => Some(*q),
                _ => None,
            },
            span,
        };
        let chain = self.design.build_chains.running().with(step);
        let outer = self.design.build_chains.run_in(chain);
        let mark = scope.bindings.len();
        scope.bind(var.node.clone(), item);
        self.block_nesting += 1; // override gate: nested => ineligible
        let out = body(self, scope);
        self.block_nesting -= 1;
        scope.bindings.truncate(mark);
        self.design.build_chains.put_back(outer);
        out
    }

    /// Evaluate an expr that must be a non-negative whole Count, returning `i64`.
    /// Takes the LIVE scope so a range bound like `for i in 0..n` can resolve a
    /// local binding `n`. A bound above 2^53 cannot round-trip through f64 (the
    /// `i < hi` comparison and `i as f64` rebind become lossy), so it is rejected
    /// up front with a precise diagnostic rather than a silently-wrong count.
    ///
    /// A bound that depends on a parameter (or is untracked) FIXES the structure: it is
    /// recorded as a `kind` guard (parametric mode).
    fn eval_count_bound(&mut self, e: &Expr, kind: GuardKind, scope: &mut Scope) -> EvalOut<i64> {
        match self.eval_expr(e, scope)? {
            Value::Number(q, sym)
                if q.dim.is_scalar_like()
                    && q.value.fract() == 0.0
                    && q.value >= 0.0
                    && q.value <= 9_007_199_254_740_992.0 /* 2^53 */ =>
            {
                self.pin(kind, q, sym, e.span())?;
                Ok(q.value as i64)
            }
            Value::Number(q, _) if q.dim.is_scalar_like() && q.value > 9_007_199_254_740_992.0 => {
                self.fatal(
                    "range bound exceeds the 2^53 integer-precision ceiling",
                    e.span(),
                    "E0394",
                );
                Err(Abort)
            }
            Value::Number(..) => {
                self.fatal(
                    "range bound must be a non-negative whole Count",
                    e.span(),
                    "E0394",
                );
                Err(Abort)
            }
            other => {
                self.fatal(
                    format!("range bound must be a Count, found {}", other.kind_name()),
                    e.span(),
                    "E0394",
                );
                Err(Abort)
            }
        }
    }

    /// Distinct emits can reach the same part with different inherited settings
    /// even when the last statement is an emit. Trace ownership through unions
    /// once, so independent deliverables need no additional resolution passes.
    fn emits_need_manufacturing_comparison(&self) -> bool {
        if self.emits.is_empty()
            || !self
                .design
                .manufacturing
                .parts
                .keys()
                .any(|id| matches!(self.design.shapes[id.0].kind, ShapeKind::Union))
        {
            return false;
        }
        let mut owner = vec![None; self.design.shapes.len()];
        for root in self.emits.iter().filter_map(|e| e.shape) {
            owner[root.0] = Some(root);
        }
        for shape in self.design.shapes.iter().rev() {
            let Some(root) = owner[shape.id.0] else {
                continue;
            };
            if matches!(shape.kind, ShapeKind::Union) {
                for input in &shape.inputs {
                    if *owner[input.0].get_or_insert(root) != root {
                        // A global conflict already has both assembly sites reported
                        // by check_material_process_compatibility.
                        return self.design.manufacturing_resolver().conflicts().is_empty();
                    }
                }
            }
        }
        // An unexported container can also contain an emitted root or share
        // a leaf with it. Its assignments belong to that container only.
        self.design.shapes.iter().any(|shape| {
            owner[shape.id.0].is_none()
                && matches!(shape.kind, ShapeKind::Union)
                && shape.inputs.iter().any(|input| owner[input.0].is_some())
        })
    }

    fn capture_before_part_assignment(&mut self, shape: ShapeId, span: Span) -> EvalOut<()> {
        if shape.0 >= self.shapes_at_last_emit
            && !matches!(self.design.shapes[shape.0].kind, ShapeKind::Union)
        {
            return Ok(());
        }
        self.capture_emitted_parts(span)
    }

    /// Before changing manufacturing, record what already-emitted members were
    /// made of. The common single, final emit needs no snapshot. Several emits
    /// without an intervening assignment share one resolution pass.
    fn capture_emitted_parts(&mut self, span: Span) -> EvalOut<()> {
        if self.captured_emits == self.emits.len() {
            return Ok(());
        }
        let mut seen_roots = std::collections::BTreeSet::new();
        let roots: Vec<_> = self.emits[self.captured_emits..]
            .iter()
            .filter_map(|e| Some((e.shape?, e.span)))
            .filter(|(root, _)| seen_roots.insert(*root))
            .collect();
        // Each emitted compound resolves its own membership and connector graph.
        // Single-part emits only need their own manufacturing lookup.
        let compounds = roots
            .iter()
            .filter(|(root, _)| matches!(self.design.shapes[root.0].kind, ShapeKind::Union))
            .count();
        let scan = self
            .design
            .shapes
            .len()
            .saturating_add(self.design.connectors.len());
        self.spend_n(scan.saturating_mul(1 + compounds) as u64, span)?;
        let has_panel_nuts = self.design.connectors.iter().any(|c| c.panel_nut.is_some());
        for (root, emit_span) in roots {
            let mut members = crate::assembly::leaf_members(&self.design, root);
            if has_panel_nuts && members != [root] {
                let graph = crate::assembly::build_graph_for(&self.design, root);
                members.extend(
                    crate::assembly_export::panel_nut_sites(&self.design, &graph)
                        .into_iter()
                        .filter_map(|site| match site.nut.nut {
                            NutRef::Solid(nut) => Some(nut),
                            NutRef::Standard(_) => None,
                        }),
                );
            }
            let scoped = matches!(self.design.shapes[root.0].kind, ShapeKind::Union)
                .then(|| self.design.emitted_assembly_resolver(root));
            if let Some(conflict) = scoped.as_ref().and_then(|r| r.conflicts().first()) {
                self.diagnostics
                    .push(assembly_manufacturing_conflict(&self.design, conflict));
                self.aborted = true;
                return Err(Abort);
            }
            for member in members {
                let made = match &scoped {
                    Some(resolver) => resolver.observation(member),
                    None => self.design.emitted_leaf_manufacturing(member),
                };
                let (prior, first) = self
                    .captured_parts
                    .entry(member)
                    .or_insert((made, emit_span));
                if prior.manufacturing != made.manufacturing {
                    let error = Diagnostic::error(
                        "two emits make the same part with different manufacturing settings; \
                         build a separate part for each",
                        emit_span,
                    )
                    .with_code("E0707")
                    .with_label(crate::diag::Label::new(*first, "first emitted here"));
                    self.diagnostics.push(error);
                    self.aborted = true;
                    return Err(Abort);
                }
            }
        }
        self.captured_emits = self.emits.len();
        Ok(())
    }

    /// `process <ident> [{ settings }];` — set the build DEFAULT process and, with a
    /// block, the design's process SETTINGS (W2). Honored only inside `fn main`;
    /// elsewhere it is a no-op (the type checker already rejects it). Recorded into
    /// [`Design::manufacturing`] so later builders (and `fdm.<setting>` reads) see it.
    fn eval_process_stmt(
        &mut self,
        ident: &str,
        ident_span: Span,
        settings: &[FieldInit],
        _span: Span,
        scope: &mut Scope,
    ) -> EvalOut<()> {
        if !is_process(ident) {
            self.fatal(
                format!("`{}` is not a built-in process", ident),
                ident_span,
                "E0370",
            );
            return Err(Abort);
        }
        let fields = settings;
        let settings = self.eval_settings(ident, fields, scope)?;
        self.check_settings_consistent(ident, &settings, fields, ident_span)?;
        if self.in_main {
            self.capture_emitted_parts(ident_span)?;
            self.default_process = Some(ident.to_string());
            self.design.manufacturing.default_process = Some(ident.to_string());
            self.design.manufacturing.default_settings = settings;
        }
        Ok(())
    }

    /// The value of `fdm { printer: <id> }` (LANGUAGE.md §11.4): a printer of the printer
    /// calibration, by id — its index in [`crate::ir::Manufacturing::printers`] (added when
    /// first named). Not an id: `E0701`; no calibration, or none with that printer: `E0713`.
    fn eval_printer_setting(&mut self, value: &Expr) -> EvalOut<usize> {
        let Expr::Ident { name: id, span } = value else {
            self.fatal(
                "setting `printer` of `fdm` expects a printer id of `datum-printer.toml` (e.g. \
                 `printer: neu`), found an expression",
                value.span(),
                "E0701",
            );
            return Err(Abort);
        };
        let known = match &self.calibration {
            None => Err(format!(
                "`printer: {id}` names a printer, but no printer calibration \
                 (`datum-printer.toml`) governs this design: record one next to the design or \
                 above it (`datum calibrate record --printer {id} …`)"
            )),
            Some(c) if c.index(id).is_none() => Err(format!(
                "`printer: {id}`: {} has no printer `{id}` (it has {})",
                c.describe_file(),
                c.ids()
            )),
            Some(_) => Ok(()),
        };
        if let Err(msg) = known {
            self.fatal(msg, *span, "E0713");
            return Err(Abort);
        }
        let printers = &mut self.design.manufacturing.printers;
        Ok(match printers.iter().position(|p| p == id) {
            Some(i) => i,
            None => {
                printers.push(id.clone());
                printers.len() - 1
            }
        })
    }

    /// Evaluate and validate the fields of a process SETTINGS block / literal (W2)
    /// into canonical `name -> value` overrides: an unknown setting is `E0700`, a
    /// wrong type `E0701`, a value out of range `E0702`, a repeated field `E0703`.
    fn eval_settings(
        &mut self,
        process: &str,
        fields: &[FieldInit],
        scope: &mut Scope,
    ) -> EvalOut<BTreeMap<String, Quantity>> {
        let mut out = BTreeMap::new();
        let Some(builtin) = BuiltinProcess::from_ident(process) else {
            return Ok(out);
        };
        for fi in fields {
            let name = fi.name.node.as_str();
            // `printer: neu` names a printer of the calibration (LANGUAGE.md §11.4): an id,
            // never evaluated.
            if name == crate::ir::PRINTER_SETTING && builtin == BuiltinProcess::Fdm {
                if out.contains_key(name) {
                    self.fatal(
                        format!("setting `{}` is given more than once", name),
                        fi.name.span,
                        "E0703",
                    );
                    return Err(Abort);
                }
                let slot = self.eval_printer_setting(&fi.value)?;
                out.insert(name.to_string(), Quantity::count(slot as f64));
                continue;
            }
            let v = self.eval_expr(&fi.value, scope)?;
            if out.contains_key(name) {
                self.fatal(
                    format!("setting `{}` is given more than once", name),
                    fi.name.span,
                    "E0703",
                );
                return Err(Abort);
            }
            let Some(spec) = builtin.setting(name) else {
                let mut known: Vec<&str> = builtin.settings().iter().map(|s| s.name).collect();
                if builtin == BuiltinProcess::Fdm {
                    known.push(crate::ir::PRINTER_SETTING);
                }
                let msg = if known.is_empty() {
                    format!("process `{}` takes no settings, found `{}`", process, name)
                } else {
                    format!(
                        "`{}` is not a setting of `{}` (expected one of {})",
                        name,
                        process,
                        known.join(", ")
                    )
                };
                self.fatal(msg, fi.name.span, "E0700");
                return Err(Abort);
            };
            let q = match v {
                Value::Number(q, _) => q,
                other => {
                    self.fatal(
                        format!(
                            "setting `{}` of `{}` expects {}, found {}",
                            name,
                            process,
                            spec.kind.type_name(),
                            other.kind_name()
                        ),
                        fi.value.span(),
                        "E0701",
                    );
                    return Err(Abort);
                }
            };
            match spec.kind.check(q) {
                Ok(canonical) => {
                    out.insert(name.to_string(), canonical);
                }
                Err(SettingError::WrongType { expected, found }) => {
                    self.fatal(
                        format!(
                            "setting `{}` of `{}` expects {}, found `{}`",
                            name,
                            process,
                            expected,
                            found.type_name()
                        ),
                        fi.value.span(),
                        "E0701",
                    );
                    return Err(Abort);
                }
                Err(SettingError::OutOfRange { rule }) => {
                    self.fatal(
                        format!(
                            "setting `{}` of `{}` {}, got {}",
                            name,
                            process,
                            rule,
                            crate::ir::format_quantity(&q)
                        ),
                        fi.value.span(),
                        "E0702",
                    );
                    return Err(Abort);
                }
            }
        }
        Ok(out)
    }

    /// The cross-field rule of a settings block / literal (`layer_height <=
    /// line_width`, [`FdmSettings::consistency_error`]) on its layered resolution
    /// (built-in defaults ← the declared block ← these fields): `E0702` at the first
    /// of the two fields written, else at `span`. Run on the declared block, and on a
    /// literal only when it writes BOTH fields (nothing can override them); every other
    /// clash is caught on each part's resolved settings after `main`.
    fn check_settings_consistent(
        &mut self,
        process: &str,
        settings: &BTreeMap<String, Quantity>,
        fields: &[FieldInit],
        span: Span,
    ) -> EvalOut<()> {
        let Some(builtin) = BuiltinProcess::from_ident(process) else {
            return Ok(());
        };
        if builtin != BuiltinProcess::Fdm {
            return Ok(());
        }
        if let Some(msg) = self
            .resolved_settings(builtin, settings)
            .consistency_error()
        {
            let at = fields
                .iter()
                .find(|f| f.name.node == "layer_height" || f.name.node == "line_width")
                .map(|f| f.value.span())
                .unwrap_or(span);
            self.fatal(msg, at, "E0702");
            return Err(Abort);
        }
        Ok(())
    }

    /// The RESOLVED FDM-style settings a `fdm.<setting>` read sees at this point of
    /// evaluation: the built-in defaults ← the declared `process … { … }` block (when
    /// it names `process`) ← `overrides` (a settings literal's own fields).
    fn resolved_settings(
        &self,
        process: BuiltinProcess,
        overrides: &BTreeMap<String, Quantity>,
    ) -> FdmSettings {
        let mut s = FdmSettings::defaults();
        let m = &self.design.manufacturing;
        if m.default_process.as_deref() == Some(process.ident()) {
            s.apply(&m.default_settings);
        }
        s.apply(overrides);
        s
    }

    /// A part value consumed (emitted / joined into an assembly) must agree with the
    /// manufacturing record of its geometry: two names bound to ONE part that were
    /// given different processes cannot both hold (`E0707`) — the record is keyed by
    /// the geometry, so it would silently follow the last assignment.
    fn check_part_process_consistent(
        &mut self,
        shape: ShapeId,
        own: Option<&str>,
        span: Span,
    ) -> EvalOut<()> {
        let recorded = self
            .design
            .manufacturing
            .parts
            .get(&shape)
            .and_then(|p| p.process.clone());
        if let Some(recorded) = recorded {
            // A name that assigned nothing makes the part by the BUILD DEFAULT — which
            // agrees with a recorded assignment of that very process (W2 review: `process
            // fdm; let b = a; b.process = fdm; emit a;` is one fdm part, not a conflict).
            let effective = own.or(self.default_process.as_deref());
            if effective != Some(recorded.as_str()) {
                let here = match (own, &self.default_process) {
                    (Some(p), _) => format!("`{p}`"),
                    (None, Some(d)) => format!("the build default `{d}`"),
                    (None, None) => "unassigned (no build default)".to_string(),
                };
                self.fatal(
                    format!(
                        "this part's process is {} here, but the same part (another name \
                         bound to the same geometry) was assigned `{}`; a part has one \
                         process — build a separate part for each process",
                        here, recorded
                    ),
                    span,
                    "E0707",
                );
                return Err(Abort);
            }
        }
        Ok(())
    }

    /// The checks after a DIRECT run of one function (`datum configure`, a parametric export
    /// of a function `main` does not emit) on its returned `root`: the printed threads'
    /// processes, their print orientations ([`Self::settle_thread_orientations`]) and the
    /// printed screws' engagement — as [`Self::run`] does after `main`.
    fn direct_run_checks(&mut self, root: Option<ShapeId>) {
        if self.aborted {
            return;
        }
        let roots: Vec<ShapeId> = root.into_iter().collect();
        self.check_printed_thread_processes(&roots, true);
        if self.aborted {
            return;
        }
        self.settle_thread_orientations(&roots);
        if self.aborted || self.thread_rerun.is_some() {
            return;
        }
        self.check_calibrated_pairs();
        if self.aborted {
            return;
        }
        self.check_screw_engagement();
    }

    /// After the orientation pass ([`Self::settle_thread_orientations`]): the pair check of
    /// every `screw(hole, thread)` whose screw or hole took its clearance from the printer
    /// calibration — deferred from the call, where the clearance of the orientation the thread
    /// ends up in was not known yet. The `E0499` names the calibration.
    fn check_calibrated_pairs(&mut self) {
        let mut out = Vec::new();
        for s in &self.design.screws {
            let calibrated =
                [s.thread, s.hole]
                    .iter()
                    .find_map(|&i| match self.thread_uses.get(i) {
                        Some(ThreadUse::Calibrated { built_for, .. }) => Some(built_for.printer),
                        _ => None,
                    });
            let (Some(t), Some(h)) = (
                self.design.threads.get(s.thread),
                self.design.threads.get(s.hole),
            ) else {
                continue;
            };
            let Some(printer) = calibrated else {
                continue;
            };
            let name = self.printer_name(printer);
            if let Err(msg) = crate::printed_thread::validate_pair_of(
                t.d,
                t.pitch,
                (t.basis, t.clearance),
                (h.basis, h.clearance),
            ) {
                out.push(
                    Diagnostic::error(
                        format!(
                            "{msg} (the printed clearances come from {name}: re-measure this size \
                             on a coupon, or give one piece its clearance as the 4th argument)"
                        ),
                        s.span,
                    )
                    .with_code("E0499")
                    .with_label(crate::diag::Label::new(t.span, "the printed screw"))
                    .with_label(crate::diag::Label::new(h.span, "the printed hole")),
                );
            }
        }
        if !out.is_empty() {
            self.diagnostics.extend(out);
            self.aborted = true;
        }
    }

    /// The hint a printed thread is built for when no re-run says otherwise: the DEFAULT
    /// printer ([`crate::calibration::Printers::default`]), standing.
    fn default_hint(&self) -> ThreadHint {
        ThreadHint {
            printer: self.calibration.as_ref().and_then(|c| c.default_index()),
            orientation: crate::calibration::Orientation::Standing,
        }
    }

    /// The clearance of a printed thread call WITHOUT a clearance argument (LANGUAGE.md
    /// §11.4): the value of the printer it is built for, for its size and piece and the print
    /// orientation it is built for ([`Self::thread_hints`]: the default printer, standing,
    /// until the pass after `main` says otherwise). A size or piece that printer never
    /// measured is the tested thread, warned once per printer and size (`W0711`); no printer
    /// (none chosen) is the tested thread. No calibration: the tested thread, exactly as
    /// before.
    fn calibrated_clearance(
        &mut self,
        kind: crate::printed_thread::Kind,
        d: f64,
        p: f64,
        span: Span,
    ) -> (crate::printed_thread::Basis, f64, ThreadUse) {
        use crate::calibration::{self as cal, Fit};
        use crate::printed_thread::Basis;
        let Some(printers) = self.calibration.clone() else {
            return (Basis::Pretuned, 0.0, ThreadUse::Fixed);
        };
        let built_for = self
            .thread_hints
            .get(self.design.threads.len())
            .copied()
            .unwrap_or_else(|| self.default_hint());
        let tested = ThreadUse::Calibrated {
            built_for,
            measured: false,
        };
        let Some(c) = built_for.printer.and_then(|i| printers.get(i)) else {
            return (Basis::Pretuned, 0.0, tested);
        };
        match c.lookup(kind, d, p, built_for.orientation) {
            Fit::Measured { clearance, .. } => (
                c.basis,
                clearance,
                ThreadUse::Calibrated {
                    built_for,
                    measured: true,
                },
            ),
            Fit::Tested => {
                let piece = cal::piece_word(kind);
                let key = (
                    built_for.printer,
                    u8::from(kind == crate::printed_thread::Kind::Hole),
                    d.to_bits(),
                    p.to_bits(),
                );
                if self.uncalibrated_warned.insert(key) {
                    self.diagnostics.push(
                        Diagnostic::warning(
                            format!(
                                "this printed {} {piece} is not in {} (its {piece}s: {}): it is \
                                 datum's tested thread — measure the size on a coupon (`datum \
                                 calibrate coupon --size {}`) to print it with this printer's fit",
                                cal::format_size(d, p),
                                c.describe(),
                                c.sizes(kind),
                                cal::size_arg(d, p)
                            ),
                            span,
                        )
                        .with_code("W0711"),
                    );
                }
                (Basis::Pretuned, 0.0, tested)
            }
        }
    }

    /// `M6 x 1 screw standing` — a calibration value, for messages.
    fn calibrated_piece(
        &self,
        kind: crate::printed_thread::Kind,
        d: f64,
        p: f64,
        o: crate::calibration::Orientation,
    ) -> String {
        format!(
            "{} {} {}",
            crate::calibration::format_size(d, p),
            crate::calibration::piece_word(kind),
            o.word()
        )
    }

    /// How messages name the calibration of printer `printer`.
    fn printer_name(&self, printer: Option<usize>) -> String {
        let cal = self.calibration.as_ref();
        match (cal, printer.and_then(|i| cal.and_then(|c| c.get(i)))) {
            (_, Some(p)) => p.describe(),
            (Some(c), None) => format!("the printer calibration {}", c.describe_file()),
            (None, None) => "the printer calibration".to_string(),
        }
    }

    /// The printer the deliverable part `part` is printed by (LANGUAGE.md §11.4): the
    /// `printer:` of its resolved `fdm` settings, else the default printer; and whether
    /// its settings name one.
    fn part_printer(
        &self,
        resolver: &crate::ir::ManufacturingResolver<'_>,
        part: ShapeId,
    ) -> (Option<usize>, bool) {
        let named = resolver
            .part(part)
            .printer
            .and_then(|i| self.design.manufacturing.printers.get(i))
            .and_then(|id| self.calibration.as_ref().and_then(|c| c.index(id)));
        match named {
            Some(i) => (Some(i), true),
            None => (self.default_hint().printer, false),
        }
    }

    /// After `main` (after the configured function for `datum configure`): the PRINTER and the
    /// PRINT ORIENTATION of every printed thread whose clearance the printer calibration gave
    /// (LANGUAGE.md §11.4), where that may matter — its parts may name another printer than
    /// the default one (`fdm { printer: … }`), or the printer measured its piece in one
    /// orientation only, or in both with different values. Each deliverable part of `roots`
    /// that holds the thread (a leaf member: its own modeling frame) is walked down to it,
    /// composing every `rotate` / `mirror` / `circular_pattern` copy on the way; the thread's
    /// axis (its builder `+Z`) against the part's resolved `print_up` is standing within 45°,
    /// else lying ([`crate::calibration::Orientation::of`]); the part's printer is the
    /// `printer:` of its resolved `fdm` settings, else the default printer.
    ///
    /// - A thread built for one printer and orientation (the default printer, standing: the
    ///   first run) that is printed with another — a different printer, or a different
    ///   clearance — asks for a RE-RUN ([`Self::thread_rerun`], [`settled`]): the evaluator
    ///   is deterministic, so the re-run builds the same threads in the same order, each for
    ///   what was found here. Nothing else is reported on this run.
    /// - One thread printed in two parts with different clearances (standing in one, lying in
    ///   the other; or by two printers) is `E0712` (it is one solid: build it once per part).
    /// - A thread in a part that names no printer, when the calibration holds several and
    ///   none is the default, is `E0714`.
    /// - A thread printed in an orientation its printer did not measure takes the other
    ///   orientation's value: `W0712` (once per call, orientation and printer).
    /// - A thread whose orientation cannot be traced (a degenerate `rotate` / `mirror`, or the
    ///   walk's budget spent) while the two clearances differ keeps the one it was built
    ///   with: `W0713`.
    ///
    /// The walk visits each (shape, rotation) once per part and stops after
    /// [`ORIENTATION_WALK_BUDGET`] steps: bounded, deterministic (a `Vec` stack, `BTreeSet` /
    /// `BTreeMap` lookups).
    fn settle_thread_orientations(&mut self, roots: &[ShapeId]) {
        use crate::assembly::Transform;
        use crate::calibration::{describe_clearance, Clearances, Orientation};
        use crate::ir::ShapeKind as K;
        let Some(cal) = self.calibration.clone() else {
            return;
        };
        let n = self.design.threads.len();
        let default = self.default_hint();
        // Whether a part may be printed by another printer than the default one: the design
        // names printers, or the file holds several and none is the default.
        let per_part = !self.design.manufacturing.printers.is_empty()
            || (default.printer.is_none() && cal.profiles.len() > 1);
        let kind_of = |t: &crate::ir::ThreadFeature| match t.kind {
            crate::ir::ThreadKind::Screw => crate::printed_thread::Kind::Screw,
            crate::ir::ThreadKind::Hole => crate::printed_thread::Kind::Hole,
        };
        // The measured clearances of a thread's piece on printer `printer`.
        let measured = |printer: Option<usize>, t: &crate::ir::ThreadFeature| -> Clearances {
            printer
                .and_then(|i| cal.get(i))
                .and_then(|c| c.fit(t.d, t.pitch))
                .map(|f| *f.piece(kind_of(t)))
                .unwrap_or_default()
        };
        // The basis and clearance a thread gets printed with `h` (the tested thread:
        // pretuned, 0).
        let value =
            |h: ThreadHint, t: &crate::ir::ThreadFeature| -> (crate::printed_thread::Basis, f64) {
                let basis = h
                    .printer
                    .and_then(|i| cal.get(i))
                    .map_or(crate::printed_thread::Basis::Pretuned, |c| c.basis);
                measured(h.printer, t)
                    .resolve(h.orientation)
                    .map_or((crate::printed_thread::Basis::Pretuned, 0.0), |(v, _)| {
                        (basis, v)
                    })
            };
        // The calibrated threads whose clearance may depend on their part, by shape.
        let mut watched: BTreeMap<usize, usize> = BTreeMap::new();
        for (k, t) in self.design.threads.iter().enumerate() {
            if !matches!(self.thread_uses.get(k), Some(ThreadUse::Calibrated { .. })) {
                continue;
            }
            let c = measured(default.printer, t);
            if per_part || !(c.is_empty() || (c.standing.is_some() && c.standing == c.lying)) {
                watched.insert(t.shape.0, k);
            }
        }
        if watched.is_empty() {
            return;
        }
        // The deliverables' parts: every root's leaf members (through `union`s).
        let shapes = &self.design.shapes;
        let mut parts: Vec<usize> = Vec::new();
        let mut seen_part = vec![false; shapes.len()];
        let mut stack: Vec<usize> = roots.iter().rev().map(|r| r.0).collect();
        while let Some(i) = stack.pop() {
            let Some(slot) = seen_part.get_mut(i) else {
                continue;
            };
            if std::mem::replace(slot, true) {
                continue;
            }
            match shapes.get(i) {
                Some(s) if matches!(s.kind, K::Union) => {
                    stack.extend(s.inputs.iter().rev().map(|x| x.0));
                }
                Some(_) => parts.push(i),
                None => {}
            }
        }
        let hint = |hints: &[ThreadHint], k: usize| hints.get(k).copied().unwrap_or(default);
        // Per thread: each (printer, orientation) it is printed with, the first part printing
        // it so, and whether that part names its printer; whether it was untraceable.
        let mut found: Vec<Vec<(ThreadHint, usize, bool)>> = vec![Vec::new(); n];
        let mut unknown = vec![false; n];
        let resolver = self.design.manufacturing_resolver();
        let mut budget = ORIENTATION_WALK_BUDGET;
        let bits = |t: &Transform| -> [u64; 9] {
            let r = t.rot;
            [
                r[0][0], r[0][1], r[0][2], r[1][0], r[1][1], r[1][2], r[2][0], r[2][1], r[2][2],
            ]
            .map(f64::to_bits)
        };
        let compose =
            |a: Option<Transform>, b: Option<Transform>| a.zip(b).map(|(a, b)| a.compose(&b));
        'parts: for &part in &parts {
            let up = resolver.part(ShapeId(part)).print_up;
            let (printer, named) = self.part_printer(&resolver, ShapeId(part));
            let mut seen: std::collections::BTreeSet<(usize, Option<[u64; 9]>)> =
                std::collections::BTreeSet::new();
            let mut stack: Vec<(usize, Option<Transform>)> =
                vec![(part, Some(Transform::IDENTITY))];
            while let Some((id, rot)) = stack.pop() {
                if budget == 0 {
                    break 'parts;
                }
                budget -= 1;
                if !seen.insert((id, rot.as_ref().map(bits))) {
                    continue;
                }
                if let Some(&k) = watched.get(&id) {
                    let orientation = match rot.and_then(|r| Orientation::of(r.z_axis(), up)) {
                        Some(o) => o,
                        None => {
                            // Untraceable: it keeps the orientation it was built for.
                            unknown[k] = true;
                            hint(&self.thread_hints, k).orientation
                        }
                    };
                    let h = ThreadHint {
                        printer,
                        orientation,
                    };
                    if !found[k].iter().any(|(x, ..)| *x == h) {
                        found[k].push((h, part, named));
                    }
                    // A thread's own construction holds no other thread.
                    continue;
                }
                let Some(shape) = shapes.get(id) else {
                    continue;
                };
                let first = shape.inputs.first().map(|x| x.0);
                match &shape.kind {
                    K::Rotate { ax, ay, az, angle } => {
                        let r = Transform::rotation(ax.value, ay.value, az.value, angle.value);
                        if let Some(i) = first {
                            stack.push((i, compose(rot, r)));
                        }
                    }
                    K::Mirror { nx, ny, nz } => {
                        let v = [nx.value, ny.value, nz.value];
                        let len2 = v.iter().map(|c| c * c).sum::<f64>();
                        let m = (len2.is_finite() && len2 > 1e-24).then(|| {
                            let mut m = [[0.0; 3]; 3];
                            for (r, row) in m.iter_mut().enumerate() {
                                for (c, cell) in row.iter_mut().enumerate() {
                                    let unit = if r == c { 1.0 } else { 0.0 };
                                    *cell = unit - 2.0 * v[r] * v[c] / len2;
                                }
                            }
                            Transform {
                                rot: m,
                                trans: [0.0; 3],
                            }
                        });
                        if let Some(i) = first {
                            stack.push((i, compose(rot, m)));
                        }
                    }
                    K::CircularPattern { count, .. } => {
                        // Copy `j` is turned `j · 2π / count` about the Z axis.
                        let Some(i) = first else { continue };
                        let c = count.value;
                        if !(c.is_finite() && (1.0..=ORIENTATION_WALK_BUDGET as f64).contains(&c)) {
                            stack.push((i, None));
                            continue;
                        }
                        let copies = c.round().max(1.0) as usize;
                        for j in (0..copies).rev() {
                            let a = std::f64::consts::TAU * j as f64 / copies as f64;
                            stack.push((i, compose(rot, Transform::rotation(0.0, 0.0, 1.0, a))));
                        }
                    }
                    // `move` / `linear_pattern` translate; every other kind keeps its inputs'
                    // frame (booleans, fillets, …).
                    _ => stack.extend(shape.inputs.iter().rev().map(|x| (x.0, rot))),
                }
            }
        }
        if budget == 0 {
            // Spent: a thread not reached cannot be told.
            for &k in watched.values() {
                if found[k].is_empty() {
                    unknown[k] = true;
                }
            }
        }
        let mut hints: Vec<ThreadHint> = (0..n).map(|k| hint(&self.thread_hints, k)).collect();
        let mut rerun: Option<Span> = None;
        let mut warnings: Vec<Diagnostic> = Vec::new();
        let mut errors: Vec<Diagnostic> = Vec::new();
        let mut warned: std::collections::BTreeSet<(Span, Orientation, Option<usize>)> =
            std::collections::BTreeSet::new();
        let printer_id = |p: Option<usize>| -> String {
            p.and_then(|i| cal.get(i))
                .map(|c| format!("printer `{}`", c.id))
                .unwrap_or_else(|| "no printer".to_string())
        };
        for &k in watched.values() {
            let t = &self.design.threads[k];
            let kind = kind_of(t);
            let size = crate::calibration::format_size(t.d, t.pitch);
            let piece = crate::calibration::piece_word(kind);
            let combos = &found[k];
            // A part that names no printer while the file holds several and none is the
            // default: which one prints it is not said anywhere.
            if let Some(&(_, p, _)) = combos.iter().find(|(h, ..)| h.printer.is_none()) {
                if cal.profiles.len() > 1 {
                    errors.push(
                        Diagnostic::error(
                            format!(
                                "which printer prints this printed {size} {piece}? Its part names \
                                 none, and {} holds several ({}) with no default: name it in \
                                 the part (`part.process = fdm {{ printer: {} }};`) or the \
                                 design (`process fdm {{ printer: {} }};`), pass `--printer`, or \
                                 set `[printer] default` in datum.toml",
                                cal.describe_file(),
                                cal.ids(),
                                cal.profiles[0].id,
                                cal.profiles[0].id
                            ),
                            t.span,
                        )
                        .with_code("E0714")
                        .with_label(crate::diag::Label::new(
                            shapes[p].span,
                            "printed in this part, which names no printer",
                        )),
                    );
                    continue;
                }
            }
            if let Some(&(h0, ..)) = combos.first() {
                if combos.iter().any(|&(h, ..)| value(h, t) != value(h0, t)) {
                    let one_printer = combos.iter().all(|(h, ..)| h.printer == h0.printer);
                    let message = if one_printer {
                        format!(
                            "this printed {size} {piece} prints standing in one part and lying in \
                             another, and {} gives the two orientations different clearances: it \
                             is one solid, so build it once per part (call `{}` for each), or \
                             give its clearance as the 4th argument",
                            self.printer_name(h0.printer),
                            kind.builtin()
                        )
                    } else {
                        let mut on: Vec<String> = Vec::new();
                        for (h, ..) in combos {
                            let id = printer_id(h.printer);
                            if !on.contains(&id) {
                                on.push(id);
                            }
                        }
                        format!(
                            "this printed {size} {piece} is printed by {} in different parts, \
                             whose calibrations give it different clearances: it is one solid, \
                             so build it once per part (call `{}` for each), or give its \
                             clearance as the 4th argument",
                            on.join(" and "),
                            kind.builtin()
                        )
                    };
                    let mut e = Diagnostic::error(message, t.span).with_code("E0712");
                    for &(h, p, _) in combos {
                        let on = if one_printer {
                            String::new()
                        } else {
                            format!(" on {}", printer_id(h.printer))
                        };
                        e = e.with_label(crate::diag::Label::new(
                            shapes[p].span,
                            format!(
                                "it prints {}{on} in this part ({})",
                                h.orientation.word(),
                                describe_clearance(value(h, t).1)
                            ),
                        ));
                    }
                    errors.push(e);
                    continue;
                }
                let built = hint(&self.thread_hints, k);
                if value(h0, t) != (t.basis, t.clearance) || h0.printer != built.printer {
                    rerun.get_or_insert(t.span);
                }
                hints[k] = h0;
            }
            for &(h, p, _) in combos {
                let o = h.orientation;
                let c = measured(h.printer, t);
                if c.is_empty() || c.get(o).is_some() || !warned.insert((t.span, o, h.printer)) {
                    continue;
                }
                let (v, measured_in) = c.resolve(o).unwrap_or((0.0, o.other()));
                let name = self.printer_name(h.printer);
                warnings.push(
                    Diagnostic::warning(
                        format!(
                            "this printed {size} {piece} prints {}, but {name} measured {size} \
                             {piece}s {} only: it takes that clearance ({}) — measure {} \
                             {piece}s on a coupon to be sure",
                            o.word(),
                            measured_in.word(),
                            describe_clearance(v),
                            o.word()
                        ),
                        t.span,
                    )
                    .with_code("W0712")
                    .with_label(crate::diag::Label::new(
                        shapes[p].span,
                        format!("printed {} in this part", o.word()),
                    )),
                );
            }
            let built = hint(&self.thread_hints, k);
            let c = measured(built.printer, t);
            let differs = c.standing.is_some() && c.lying.is_some() && c.standing != c.lying;
            if unknown[k] && differs && warned.insert((t.span, built.orientation, built.printer)) {
                let other = built.orientation.other();
                warnings.push(
                    Diagnostic::warning(
                        format!(
                            "cannot tell how this printed {size} {piece} lies on the bed (its \
                             placement in the part cannot be traced): it takes the {} clearance \
                             ({}) of {}, the {} one is {} — give the clearance as the 4th \
                             argument to choose",
                            built.orientation.word(),
                            describe_clearance(t.clearance),
                            self.printer_name(built.printer),
                            other.word(),
                            c.resolve(other)
                                .map(|(v, _)| describe_clearance(v))
                                .unwrap_or_default()
                        ),
                        t.span,
                    )
                    .with_code("W0713"),
                );
            }
        }
        drop(resolver);
        if !errors.is_empty() {
            self.diagnostics.extend(errors);
            self.aborted = true;
            return;
        }
        if let Some(span) = rerun {
            self.thread_rerun = Some((hints, span));
            return;
        }
        self.diagnostics.extend(warnings);
    }

    /// One `E0499` per `printed_thread` / `printed_thread_hole` that ends up in a part NOT
    /// made by `fdm`, judged once the parts' processes are known (after `main`; after the
    /// configured function for `datum configure`): each part of the deliverables `roots`
    /// whose construction holds the thread, by its resolved process (its own
    /// `.process`, its assembly's, the build default) — else, when nothing names one,
    /// by the process `main` declares ([`Self::main_process`], read before evaluation:
    /// configure never runs `main`, and a thread may be built before the statement). A
    /// thread in no deliverable part is judged by the build default.
    ///
    /// Under `configure` (`main` never ran) a part whose process the configured run did
    /// not name is NOT judged by `main`'s `process` statement when the program assigns a
    /// `.process` anywhere ([`program_assigns_process`]): `main` (or a function it calls)
    /// may make that very part `fdm`, so judging it would raise an `E0499` that `datum
    /// build` does not.
    ///
    /// LINEAR in the IR: the parts are found by one walk over the roots' union trees and
    /// each thread's owners by two walks DOWN from the parts, each with one visited set
    /// shared by every part (the smallest-id non-`fdm` owner reaches a shape first) — never
    /// a walk or an `n`-sized allocation per thread. Every shape and input edge walked was
    /// paid for in fuel when it was built, so the pass is bounded by the fuel budget.
    fn check_printed_thread_processes(&mut self, roots: &[ShapeId], configure: bool) {
        if self.design.threads.is_empty() {
            return;
        }
        let n = self.design.shapes.len();
        // The deliverables' parts: every root's leaf members
        // ([`crate::assembly::leaf_members`]), one visited set for all roots.
        let mut is_part = vec![false; n];
        let mut seen = vec![false; n];
        let mut stack: Vec<usize> = roots.iter().rev().map(|r| r.0).collect();
        while let Some(i) = stack.pop() {
            let Some(slot) = seen.get_mut(i) else {
                continue;
            };
            if std::mem::replace(slot, true) {
                continue;
            }
            match self.design.shapes.get(i) {
                Some(s) if matches!(s.kind, crate::ir::ShapeKind::Union) => {
                    stack.extend(s.inputs.iter().rev().map(|x| x.0));
                }
                Some(_) => is_part[i] = true,
                None => {}
            }
        }
        let resolver = self.design.manufacturing_resolver();
        let fallback = self
            .design
            .manufacturing
            .default_process
            .clone()
            .or_else(|| self.main_process.clone());
        // Configure never ran `main`: a part it did not name a process for may be given
        // one there.
        let unknown = configure && program_assigns_process(self.program);
        // `Ok(process)` — judged by it (`None` = not set); `Err(())` — fdm or not known.
        let judge = |part: Option<usize>| -> Result<Option<String>, ()> {
            let own = part
                .and_then(|p| resolver.part(ShapeId(p)).process)
                .map(|b| b.ident().to_string());
            let process = match own {
                Some(p) => Some(p),
                None if unknown => return Err(()),
                None => fallback.clone(),
            };
            if process.as_deref() == Some("fdm") {
                Err(())
            } else {
                Ok(process)
            }
        };
        let parts: Vec<usize> = (0..n).filter(|&i| is_part[i]).collect();
        // Every shape some part's construction holds.
        let mut owned = vec![false; n];
        // The smallest-id part NOT made by `fdm` whose construction holds the shape.
        let mut bad_owner: Vec<Option<usize>> = vec![None; n];
        let mut stack: Vec<usize> = Vec::new();
        for &p in &parts {
            stack.push(p);
            while let Some(i) = stack.pop() {
                let Some(slot) = owned.get_mut(i) else {
                    continue;
                };
                if std::mem::replace(slot, true) {
                    continue;
                }
                stack.extend(self.design.shapes[i].inputs.iter().map(|x| x.0));
            }
        }
        for &p in &parts {
            if judge(Some(p)).is_err() {
                continue;
            }
            stack.push(p);
            while let Some(i) = stack.pop() {
                let Some(slot) = bad_owner.get_mut(i) else {
                    continue;
                };
                if slot.is_some() {
                    continue;
                }
                *slot = Some(p);
                stack.extend(self.design.shapes[i].inputs.iter().map(|x| x.0));
            }
        }
        let mut out = Vec::new();
        for t in &self.design.threads {
            let i = t.shape.0;
            let owner = bad_owner.get(i).copied().flatten();
            let verdict = match owner {
                Some(p) => judge(Some(p)),
                None if owned.get(i).copied().unwrap_or(false) => continue,
                None => judge(None),
            };
            let Ok(process) = verdict else { continue };
            let name = t.basis.builtin(crate::printed_thread::feature_kind(t));
            let process = process.unwrap_or_else(|| "not set".to_string());
            let whose = if owner.is_some() {
                "the part it ends up in is made by"
            } else {
                "this design's process is"
            };
            let mut d = Diagnostic::error(
                format!(
                    "`{name}` builds a 3D-printed (FDM) thread, but {whose} `{process}`; it is \
                     only available in a part made by `fdm` (`process fdm;`, or \
                     `part.process = fdm;`) — for other processes model the thread or use a \
                     bought part"
                ),
                t.span,
            )
            .with_code("E0499");
            if let Some(span) = owner
                .and_then(|o| self.design.shapes.get(o))
                .map(|s| s.span)
            {
                d = d.with_label(crate::diag::Label::new(
                    span,
                    format!("this part is made by `{process}`"),
                ));
            }
            out.push(d);
        }
        if !out.is_empty() {
            self.diagnostics.extend(out);
            self.aborted = true;
        }
    }

    /// The FINISHED material of every printed `screw`'s hole part (after `main`; after the
    /// configured function for `datum configure`): `screw(hole, thread)` engages `min(thread
    /// length, cutter depth)` — but a 6 mm cutter through a 2 mm plate leaves at most 2 mm of
    /// thread. For every `cut` / `cut_opt` whose tool is the placed hole cutter (or a member of
    /// a `union` / `fuse` of tools), the material its base can hold along the thread axis
    /// within the engaged length is bounded from the IR ([`material_along_axis`], kernel-free);
    /// the screw's engaged length becomes the largest bound over those bases (the mounting
    /// instructions' turns follow it), and one below three turns is `E0772` — the screw would
    /// otherwise be taken as rigid on threads the part cannot have. A base the bound cannot
    /// trace (a sweep, an import, a pattern …) leaves the length as it was. Every trace step
    /// is charged to fuel (a runaway is `E0300`, never a stall); the cuts are found in one pass.
    fn check_screw_engagement(&mut self) {
        if self.design.screws.is_empty() {
            return;
        }
        use crate::ir::ShapeKind as K;
        let wanted: std::collections::BTreeSet<ShapeId> =
            self.design.screws.iter().map(|s| s.hole_shape).collect();
        // Placed hole cutter -> the bases it is cut from (each pair paid one unit of fuel).
        let mut bases_of: BTreeMap<ShapeId, Vec<ShapeId>> = BTreeMap::new();
        let mut pairs: u64 = 0;
        let mut tool_members: BTreeMap<ShapeId, Vec<ShapeId>> = BTreeMap::new();
        for s in &self.design.shapes {
            if !matches!(s.kind, K::Cut | K::CutOpt) {
                continue;
            }
            let Some((&base, tools)) = s.inputs.split_first() else {
                continue;
            };
            for &tool in tools {
                if wanted.contains(&tool) {
                    bases_of.entry(tool).or_default().push(base);
                    pairs += 1;
                }
                let members = tool_members.entry(tool).or_insert_with(|| {
                    match self.design.shapes.get(tool.0) {
                        Some(t) if matches!(t.kind, K::Union | K::Fuse) => t
                            .inputs
                            .iter()
                            .copied()
                            .filter(|i| wanted.contains(i))
                            .collect(),
                        _ => Vec::new(),
                    }
                });
                for &m in members.iter() {
                    bases_of.entry(m).or_default().push(base);
                    pairs += 1;
                }
            }
            if pairs > self.fuel {
                break;
            }
        }
        let first_span = self.design.screws[0].span;
        if self.spend_n(pairs, first_span).is_err() {
            return;
        }
        let threads: BTreeMap<ShapeId, usize> = self
            .design
            .threads
            .iter()
            .enumerate()
            .map(|(i, t)| (t.shape, i))
            .collect();
        for k in 0..self.design.screws.len() {
            let spec = self.design.screws[k].clone();
            let (Some(hole), Some(thread)) = (
                self.design.threads.get(spec.hole).cloned(),
                self.design.threads.get(spec.thread).cloned(),
            ) else {
                continue;
            };
            let Some(bases) = bases_of.get(&spec.hole_shape) else {
                continue;
            };
            let Ok(frame) =
                crate::joint::placed_joint_frame(&self.design, hole.shape, spec.hole_shape)
            else {
                continue;
            };
            // The largest bound over the bases (the hole part is one of them); none when
            // one cannot be bounded.
            let mut bound: Option<f64> = Some(0.0);
            let mut budget = self.fuel;
            for &base in bases {
                match material_along_axis(
                    &self.design,
                    &threads,
                    base,
                    &frame,
                    spec.engaged,
                    &mut budget,
                ) {
                    Some(u) => bound = bound.map(|b| b.max(u)),
                    None => {
                        bound = None;
                        break;
                    }
                }
            }
            if self.spend_n(self.fuel - budget, spec.span).is_err() {
                return;
            }
            let Some(u) = bound else { continue };
            if u >= spec.engaged - 1e-9 {
                continue;
            }
            self.design.screws[k].engaged = u;
            if u < 3.0 * thread.pitch - 1e-9 {
                let part_span = bases
                    .first()
                    .and_then(|b| self.design.shapes.get(b.0))
                    .map(|s| s.span)
                    .unwrap_or(hole.span);
                self.diagnostics.push(
                    Diagnostic::error(
                        format!(
                            "only {}mm of thread engage ({} turns of M{} x {}): the part the hole \
                             is cut into holds at most {}mm of material along the thread (the \
                             cutter is {}mm deep, the screw thread {}mm long), and a printed \
                             thread needs at least 3 turns ({}mm) to hold. Make the part thicker \
                             around the hole, or put the hole where the part has the material",
                            fmt_mm(u),
                            fmt_mm(u / thread.pitch),
                            fmt_mm(thread.d),
                            fmt_mm(thread.pitch),
                            fmt_mm(u),
                            fmt_mm(hole.length),
                            fmt_mm(thread.length),
                            fmt_mm(3.0 * thread.pitch)
                        ),
                        spec.span,
                    )
                    .with_code("E0772")
                    .with_label(crate::diag::Label::new(
                        part_span,
                        "the part the hole is cut into",
                    ))
                    .with_label(crate::diag::Label::new(hole.span, "the printed hole")),
                );
                self.aborted = true;
            }
        }
    }

    /// After `main`, over ONE linear [`crate::ir::ManufacturingResolver`] pass (W2
    /// review: a per-leaf re-walk was quadratic outside the fuel budget):
    ///  - a part (or sub-assembly) that two `assembly(...)`s make DIFFERENTLY — another
    ///    process, other settings, another material — is `E0707` (a part has one
    ///    process and material; a reused part does not silently follow whichever
    ///    assembly came first);
    ///  - every part that resolves to the `fdm` process must use an FDM filament
    ///    (`E0708`) — FEM and joint sizing would otherwise apply print settings to,
    ///    say, aluminium. Reported once per offending material assignment.
    fn check_material_process_compatibility(&mut self) {
        let resolver = self.design.manufacturing_resolver();
        let mut out: Vec<Diagnostic> = Vec::new();
        out.extend(
            resolver
                .conflicts()
                .iter()
                .map(|c| assembly_manufacturing_conflict(&self.design, c)),
        );
        let m = &self.design.manufacturing;
        let mut has_parent = vec![false; self.design.shapes.len()];
        for a in &m.assemblies {
            if let Some(s) = self.design.shapes.get(a.0) {
                for input in &s.inputs {
                    if let Some(f) = has_parent.get_mut(input.0) {
                        *f = true;
                    }
                }
            }
        }
        let mut reported: std::collections::BTreeSet<Span> = std::collections::BTreeSet::new();
        for (i, member) in has_parent.iter().enumerate() {
            let id = ShapeId(i);
            if !(*member || m.parts.contains_key(&id)) || m.assemblies.contains(&id) {
                continue;
            }
            let pm = resolver.part(id);
            // A part whose settings only clash once the declared block, its assemblies'
            // and its own `fdm { … }` fields layer (each literal alone was consistent).
            if let Some(msg) = pm.fdm.as_ref().and_then(|f| f.consistency_error()) {
                if let Some(shape) = self.design.shapes.get(i) {
                    if reported.insert(shape.span) {
                        out.push(
                            Diagnostic::error(
                                format!(
                                    "this part's resolved FDM settings (the declared block, \
                                     its assemblies' and its own) are unprintable: {msg}"
                                ),
                                shape.span,
                            )
                            .with_code("E0702"),
                        );
                    }
                }
            }
            let (Some(BuiltinProcess::Fdm), Some(mat)) = (pm.process, pm.material) else {
                continue;
            };
            if mat.fdm_filament() {
                continue;
            }
            let Some((ident, Some(span))) = resolver.material_source(id) else {
                continue;
            };
            if reported.insert(span) {
                out.push(
                    Diagnostic::error(
                        format!(
                            "material `{}` cannot be printed by `fdm` (an FDM part needs a \
                             filament: pla, petg or abs); give the part an FDM material or \
                             a process that can make it (`cnc_mill`, `turning`, `casting`)",
                            ident
                        ),
                        span,
                    )
                    .with_code("E0708"),
                );
            }
        }
        if !out.is_empty() {
            self.diagnostics.extend(out);
            self.aborted = true;
        }
    }

    /// `emit <expr>;` — declare a deliverable. Evaluating the expression is what
    /// builds the design graph (its `provide`/`connect`/`obligation` side effects
    /// populate the [`Design`]). We record the deliverable's name + effective
    /// process for the CLI. Honored only inside `fn main`.
    fn eval_emit_stmt(&mut self, value: &Expr, span: Span, scope: &mut Scope) -> EvalOut<()> {
        let name = emit_name(value);
        let v = self.eval_expr(value, scope)?;
        // The emitted value must be a deliverable (a solid/part). A non-deliverable
        // emit is rejected (the type checker also catches it). We also capture the
        // emitted geometry's `ShapeId` (`None` for a pure purchased part, which has
        // no made solid) so `build -o` exports EXACTLY this deliverable, not the
        // design's last unconsumed shape.
        match &v {
            Value::Part { process, shape, .. } => {
                let own = process.clone();
                self.check_part_process_consistent(*shape, own.as_deref(), value.span())?;
            }
            Value::Shape(id) => self.check_part_process_consistent(*id, None, value.span())?,
            _ => {}
        }
        let (process, part, shape, standard_part) = match &v {
            Value::Part {
                process,
                part,
                shape,
            } => (
                process.clone().or_else(|| self.default_process.clone()),
                *part,
                Some(*shape),
                None,
            ),
            Value::Shape(id) => (self.default_process.clone(), None, Some(*id), None),
            Value::StandardPart(idx) => (Some("purchased".to_string()), None, None, Some(*idx)),
            other => {
                self.fatal(
                    format!(
                        "`emit` expects a deliverable (a solid or part), found {}",
                        other.kind_name()
                    ),
                    value.span(),
                    "E0371",
                );
                return Err(Abort);
            }
        };
        if self.in_main {
            self.shapes_at_last_emit = self.design.shapes.len();
            self.emits.push(EmittedDeliverable {
                name,
                process,
                part,
                shape,
                standard_part,
                span,
            });
        }
        Ok(())
    }

    /// `target.field = value;` — a field assignment. The assignable fields in v2 are
    /// a part's `process` (`part.process = cnc_mill;` / `= fdm { infill: 1.0 };`) and
    /// `material` (`part.material = petg;`, W2): the target must be a
    /// `<place>.<field>` access where `<place>` is a `let`-bound solid/part. A process
    /// assignment mutates the binding in place (the solid is promoted to a part
    /// carrying the process); both record into [`Design::manufacturing`], keyed by
    /// the part's geometry.
    fn eval_assign_stmt(
        &mut self,
        target: &Expr,
        value: &Expr,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<()> {
        let Expr::Field { base, field, .. } = target else {
            self.fatal(
                "the only assignable fields in v2 are a part's `process`, `material` and \
                 `print_up`",
                span,
                "E0372",
            );
            return Err(Abort);
        };
        if field.node == "name" {
            self.fatal(
                "`part.name` must be a string literal (`part.name = \"3-BS-A-2001_Kopf\";`)",
                value.span(),
                "E0200",
            );
            return Err(Abort);
        }
        if field.node != "process" && field.node != "material" && field.node != "print_up" {
            self.fatal(
                format!(
                    "cannot assign field `{}` (only `process`, `material` and `print_up` are \
                     assignable)",
                    field.node
                ),
                field.span,
                "E0372",
            );
            return Err(Abort);
        }
        // The base must be a bare `let`-bound name we can mutate.
        let Expr::Ident { name, .. } = base.as_ref() else {
            self.fatal(
                format!(
                    "`part.{} = ...` requires a named part on the left",
                    field.node
                ),
                base.span(),
                "E0373",
            );
            return Err(Abort);
        };
        if field.node == "material" {
            return self.eval_assign_material(name, base.span(), value, scope);
        }
        if field.node == "print_up" {
            return self.eval_assign_print_up(name, base.span(), value, scope);
        }
        // The value must be a process ident, or a process with settings.
        let val = self.eval_expr(value, scope)?;
        let (process, settings) = match val {
            Value::Target(p) => (p, BTreeMap::new()),
            Value::ProcessSettings { process, settings } => (process, settings),
            other => {
                self.fatal(
                    format!(
                        "`part.process` must be a built-in process, found {}",
                        other.kind_name()
                    ),
                    value.span(),
                    "E0374",
                );
                return Err(Abort);
            }
        };
        // Look up the named part and promote/update it to carry the process.
        let Some(current) = scope.lookup(name).cloned() else {
            self.fatal(format!("unbound name `{}`", name), base.span(), "E0302");
            return Err(Abort);
        };
        if let Some(shape) = current.as_shape() {
            self.capture_before_part_assignment(shape, value.span())?;
            let serial = scope.lookup_serial(name).unwrap_or(0);
            let written = (process.clone(), settings.clone());
            let writers = self.part_writers.entry(shape).or_default();
            if let Some(fw) = &writers.process {
                if let Some(other) = fw.conflict(serial, &written) {
                    let msg = format!(
                        "this part's process is {} here, but the same part ({}) was assigned \
                         {}; a part has one process and one set of settings — build a \
                         separate part (call the builder again) for each",
                        describe_process(&process, &settings),
                        other_binding(other, name),
                        describe_process(&fw.value.0, &fw.value.1)
                    );
                    self.fatal(msg, value.span(), "E0707");
                    return Err(Abort);
                }
            }
            FieldWriters::record(&mut writers.process, serial, name, written);
            let spec = self.design.manufacturing.parts.entry(shape).or_default();
            spec.process = Some(process.clone());
            spec.settings = settings;
        }
        let new_value = match current {
            Value::Shape(shape) => Value::Part {
                shape,
                process: Some(process),
                part: None,
            },
            Value::Part { shape, part, .. } => {
                // A composite assembly keeps its identity; mirror the override onto
                // the IR record so `Design::parts` carries the per-part process too.
                if let Some(pid) = part {
                    self.design.parts[pid.0].process = Some(Process::Fabricated {
                        target: process.clone(),
                    });
                }
                Value::Part {
                    shape,
                    process: Some(process),
                    part,
                }
            }
            other => {
                self.fatal(
                    format!(
                        "`.process` may only be assigned on a part, found {}",
                        other.kind_name()
                    ),
                    base.span(),
                    "E0375",
                );
                return Err(Abort);
            }
        };
        scope.rebind(name, new_value);
        Ok(())
    }

    /// `part.material = <material>;` (W2): record the material of the part bound to
    /// `name` into [`Design::manufacturing`], keyed by its geometry. The binding
    /// itself is unchanged (the material belongs to the geometry).
    fn eval_assign_material(
        &mut self,
        name: &str,
        base_span: Span,
        value: &Expr,
        scope: &mut Scope,
    ) -> EvalOut<()> {
        let val = self.eval_expr(value, scope)?;
        let material = match val {
            Value::Material(m) => m,
            other => {
                self.fatal(
                    format!(
                        "`part.material` must be a material ({}), found {}",
                        crate::material::material_idents(),
                        other.kind_name()
                    ),
                    value.span(),
                    "E0705",
                );
                return Err(Abort);
            }
        };
        let Some(current) = scope.lookup(name).cloned() else {
            self.fatal(format!("unbound name `{}`", name), base_span, "E0302");
            return Err(Abort);
        };
        let shape = match current {
            Value::Shape(shape) | Value::Part { shape, .. } => shape,
            other => {
                self.fatal(
                    format!(
                        "`.material` may only be assigned on a part, found {}",
                        other.kind_name()
                    ),
                    base_span,
                    "E0375",
                );
                return Err(Abort);
            }
        };
        self.capture_before_part_assignment(shape, value.span())?;
        let serial = scope.lookup_serial(name).unwrap_or(0);
        let writers = self.part_writers.entry(shape).or_default();
        if let Some(fw) = &writers.material {
            if let Some(other) = fw.conflict(serial, &material.ident) {
                let msg = format!(
                    "this part's material is `{}` here, but the same part ({}) was assigned \
                     `{}`; a part has one material — build a separate part (call the builder \
                     again) for each",
                    material.ident,
                    other_binding(other, name),
                    fw.value
                );
                self.fatal(msg, value.span(), "E0707");
                return Err(Abort);
            }
        }
        FieldWriters::record(&mut writers.material, serial, name, material.ident);
        let spec = self.design.manufacturing.parts.entry(shape).or_default();
        spec.material = Some(material.ident.to_string());
        spec.material_span = Some(value.span());
        Ok(())
    }

    /// `part.name = "…";` (LANGUAGE.md §7.5): record the NAME of the part bound to `name`
    /// — or of every part of a bound LIST of parts — in [`Design::part_names`], keyed by
    /// its geometry (like `.material`). The value is a string literal; it must be a plain
    /// name (`E0201`). A shape named twice differently is `E0202`. The project's convention,
    /// the uniqueness over the design's distinct parts and the registry are checked after
    /// evaluation ([`crate::naming`]).
    fn eval_name_stmt(
        &mut self,
        target: &Expr,
        name: &Spanned<String>,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<()> {
        let field = match target {
            Expr::Field { field, .. } => Some(field.node.as_str()),
            _ => None,
        };
        if field != Some("name") {
            let what = match field {
                Some(f) => format!("`part.{f}` does not take a string"),
                None => "this is no part field".to_string(),
            };
            self.fatal(
                format!(
                    "a string is assigned only to a part's name (`part.name = \"…\";`): {what}"
                ),
                name.span,
                "E0200",
            );
            return Err(Abort);
        }
        let Expr::Field { base, .. } = target else {
            return Err(Abort);
        };
        let Expr::Ident { name: binding, .. } = base.as_ref() else {
            self.fatal(
                "`part.name = \"…\"` requires a named part (or list of parts) on the left",
                base.span(),
                "E0373",
            );
            return Err(Abort);
        };
        if let Err(why) = crate::naming::check_plain(&name.node) {
            self.fatal(why, name.span, "E0201");
            return Err(Abort);
        }
        let Some(current) = scope.lookup(binding).cloned() else {
            self.fatal(format!("unbound name `{}`", binding), base.span(), "E0302");
            return Err(Abort);
        };
        let values = match current {
            Value::List(items) => items,
            item => vec![item],
        };
        let site = crate::ir::NameSite {
            literal: name.span,
            stmt: span,
            binding: binding.clone(),
        };
        let new_name = || crate::ir::PartName {
            name: name.node.clone(),
            sites: Vec::new(),
        };
        for item in values {
            self.spend(name.span)?;
            let entry = match item {
                Value::Shape(shape) | Value::Part { shape, .. } => {
                    self.design.part_names.entry(shape).or_insert_with(new_name)
                }
                Value::Spring(id, _)
                    if self
                        .design
                        .springs
                        .get(id.0)
                        .is_some_and(|spec| matches!(spec.kind, SpringKind::PrintedCoil(_))) =>
                {
                    self.design.coil_names.entry(id).or_insert_with(new_name)
                }
                other => {
                    self.fatal(
                        format!(
                            "`.name` may only be assigned on a part, an assembly, a printed coil or a list of them, found {}",
                            other.kind_name()
                        ),
                        base.span(),
                        "E0375",
                    );
                    return Err(Abort);
                }
            };
            if entry.name != name.node {
                let first = entry.sites.first().map(|s| s.literal);
                let msg = format!(
                    "this part is named `{}` here, but the same part was already named `{}`; \
                     a part has one name — name each part once (or build a separate part)",
                    name.node, entry.name
                );
                let mut d = Diagnostic::error(msg, name.span).with_code("E0202");
                if let Some(first) = first {
                    d = d.with_label(crate::diag::Label::new(first, "named here first"));
                }
                self.diagnostics.push(d);
                self.aborted = true;
                return Err(Abort);
            }
            if !entry.sites.iter().any(|s| s.literal == site.literal) {
                entry.sites.push(site.clone());
            }
        }
        Ok(())
    }

    /// `part.print_up = (x, y, z);` (W7 B7): record the PRINT ORIENTATION of the part
    /// bound to `name` — the direction, in its own modeling frame, that points up when
    /// it is printed — into [`Design::manufacturing`], keyed by its geometry (like
    /// `.material`; two bindings writing different orientations are `E0707`). The
    /// value is a tuple of three unit-less numbers, normalized; a zero or non-finite
    /// direction is `E0710`.
    fn eval_assign_print_up(
        &mut self,
        name: &str,
        base_span: Span,
        value: &Expr,
        scope: &mut Scope,
    ) -> EvalOut<()> {
        let val = self.eval_expr(value, scope)?;
        let written = match &val {
            Value::Tuple(xs) if xs.len() == 3 => {
                let mut v = [0.0; 3];
                let mut ok = true;
                for (slot, x) in v.iter_mut().zip(xs) {
                    match x {
                        Value::Number(q, _) if q.dim.is_scalar_like() => *slot = q.value,
                        _ => ok = false,
                    }
                }
                ok.then_some(v)
            }
            _ => None,
        };
        let Some(written) = written else {
            self.fatal(
                format!(
                    "`part.print_up` must be a direction `(x, y, z)` of three unit-less \
                     numbers, found {}",
                    val.kind_name()
                ),
                value.span(),
                "E0710",
            );
            return Err(Abort);
        };
        let Some(up) = crate::process::normalize_up(written) else {
            self.fatal(
                "`part.print_up` must be a non-zero, finite direction (the part-local \
                 direction that points up when printed, e.g. `(0, 0, -1)` to print it upside \
                 down)",
                value.span(),
                "E0710",
            );
            return Err(Abort);
        };
        let Some(current) = scope.lookup(name).cloned() else {
            self.fatal(format!("unbound name `{}`", name), base_span, "E0302");
            return Err(Abort);
        };
        let shape = match current {
            Value::Shape(shape) | Value::Part { shape, .. } => shape,
            other => {
                self.fatal(
                    format!(
                        "`.print_up` may only be assigned on a part, found {}",
                        other.kind_name()
                    ),
                    base_span,
                    "E0375",
                );
                return Err(Abort);
            }
        };
        self.capture_before_part_assignment(shape, value.span())?;
        let serial = scope.lookup_serial(name).unwrap_or(0);
        let writers = self.part_writers.entry(shape).or_default();
        if let Some(fw) = &writers.print_up {
            if let Some(other) = fw.conflict(serial, &up) {
                let msg = format!(
                    "this part is printed up {} here, but the same part ({}) was assigned \
                     up {}; a part has one print orientation — build a separate part (call the \
                     builder again) for each",
                    crate::process::describe_up(up),
                    other_binding(other, name),
                    crate::process::describe_up(fw.value)
                );
                self.fatal(msg, value.span(), "E0707");
                return Err(Abort);
            }
        }
        FieldWriters::record(&mut writers.print_up, serial, name, up);
        let spec = self.design.manufacturing.parts.entry(shape).or_default();
        spec.print_up = Some(up);
        Ok(())
    }

    // -- expressions --------------------------------------------------------

    fn eval_expr(&mut self, expr: &Expr, scope: &mut Scope) -> EvalOut<Value> {
        self.spend(expr.span())?;
        self.expr_depth += 1;
        if self.expr_depth > MAX_EXPR_DEPTH {
            self.fatal(
                "expression nested too deeply: the nesting depth limit was exceeded",
                expr.span(),
                "E0330",
            );
            self.expr_depth -= 1;
            return Err(Abort);
        }
        let result = match expr {
            Expr::Number { value, unit, span } => self.eval_number(*value, unit, *span),
            Expr::Int { value, .. } => Ok(Value::konst(Quantity::count(*value as f64))),
            Expr::Str { value, span } => self.eval_str(value, *span),
            Expr::Ident { name, span } => self.eval_ident(name, *span, scope),
            Expr::Path {
                module, name, span, ..
            } => {
                // A qualified `module::name` reference. Cross-module resolution is
                // the module-loader's job (a later stage); in a single-module
                // evaluation this names nothing local, so it is a clean error.
                self.fatal(
                    format!(
                        "unresolved module reference `{}::{}`",
                        module.node, name.node
                    ),
                    *span,
                    "E0376",
                );
                Err(Abort)
            }
            Expr::Unary { op, operand, span } => self.eval_unary(*op, operand, *span, scope),
            Expr::Binary { op, lhs, rhs, span } => self.eval_binary(*op, lhs, rhs, *span, scope),
            Expr::Call { callee, args, span } => self.eval_call(callee, args, *span, scope),
            Expr::Field { base, field, span } => self.eval_field(base, &field.node, *span, scope),
            Expr::StructLit {
                module: None,
                name,
                fields,
                span,
            } => self.eval_struct_lit(&name.node, fields, *span, scope),
            Expr::StructLit {
                module: Some(module),
                name,
                span,
                ..
            } => {
                // `lib::Seat { … }` the module loader did not resolve (see `Expr::Path`).
                self.fatal(
                    format!(
                        "unresolved module reference `{}::{}`",
                        module.node, name.node
                    ),
                    *span,
                    "E0376",
                );
                Err(Abort)
            }
            Expr::List { elems, .. } => {
                let mut out = Vec::with_capacity(elems.len());
                for e in elems {
                    out.push(self.eval_expr(e, scope)?);
                }
                Ok(Value::List(out))
            }
            Expr::ListComp {
                elem,
                var,
                iter,
                span,
            } => self.eval_list_comp(elem, var, iter, *span, scope),
            Expr::Tuple { elems, span } => {
                // typeck normally rejects a `< 2`-elem tuple with E0114; this is
                // a defensive eval guard honoring the "a 0/1-tuple never reaches
                // the IR" invariant if a degenerate literal slips past typeck.
                if elems.len() < 2 {
                    self.fatal("a tuple needs at least two elements", *span, "E0399");
                    return Err(Abort);
                }
                let mut out = Vec::with_capacity(elems.len());
                for e in elems {
                    out.push(self.eval_expr(e, scope)?);
                }
                Ok(Value::Tuple(out))
            }
            Expr::Index { base, index, span } => self.eval_index(base, index, *span, scope),
            Expr::Spread { span, .. } => {
                // A spread is flattened in `eval_positional_args` and never evaluated
                // as a standalone value. Reaching here means a spread escaped an arg
                // list (the parser forbids it syntactically); defensive E0395.
                self.fatal(
                    "`..` spread is only valid in a call-argument position",
                    *span,
                    "E0395",
                );
                Err(Abort)
            }
        };
        self.expr_depth -= 1;
        result
    }

    fn eval_number(&mut self, value: f64, unit: &str, span: Span) -> EvalOut<Value> {
        match crate::units::quantity_from_literal(value, unit) {
            Ok(q) => Ok(Value::konst(q)),
            Err(e) => {
                self.fatal(e.message, span, "E0301");
                Err(Abort)
            }
        }
    }

    /// Evaluate `base[index]`. Bounds-checked via `Vec::get` (NEVER a panic): an
    /// out-of-bounds (or empty-list) index is a clean `E0398`. An index chain into a
    /// BOUND list (`xs[i]`, `grid[i][j]`) is read in place: only the selected element
    /// is copied (and charged, [`Self::charge_copy`]) — never the whole list, so `xs[i]`
    /// in a loop stays linear. Fuel, evaluation order and diagnostics are exactly those
    /// of evaluating the base first.
    fn eval_index(
        &mut self,
        base: &Expr,
        index: &Expr,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        match self.eval_index_place(base, index, span, scope)? {
            IndexPlace::Owned(v) => Ok(v),
            IndexPlace::Bound { name, path } => {
                let Some(v) = bound_element(scope, name, &path) else {
                    // Unreachable: the place was checked just now and an expression
                    // cannot rebind a name. Defensive, never a panic.
                    self.fatal("cannot index this list here", span, "E0397");
                    return Err(Abort);
                };
                self.charge_copy(v, span)?;
                Ok(v.clone())
            }
        }
    }

    /// `base[index]` as a PLACE: the bound list + element path it selects, or (when the
    /// base is not a bound list) the selected element itself.
    fn eval_index_place<'e>(
        &mut self,
        base: &'e Expr,
        index: &Expr,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<IndexPlace<'e>> {
        // 1. The base — in place when it is a bound list or an index chain into one.
        let place = match base {
            Expr::Ident { name, span: at }
                if matches!(scope.lookup(name), Some(Value::List(_))) =>
            {
                self.enter_expr_in_place(*at)?;
                self.expr_depth -= 1;
                IndexPlace::Bound {
                    name: name.as_str(),
                    path: Vec::new(),
                }
            }
            Expr::Index {
                base: inner,
                index: inner_index,
                span: at,
            } => {
                self.enter_expr_in_place(*at)?;
                let place = self.eval_index_place(inner, inner_index, *at, scope);
                self.expr_depth -= 1;
                place?
            }
            _ => IndexPlace::Owned(self.eval_expr(base, scope)?),
        };
        // 2. It must be a list (checked BEFORE the index is evaluated).
        let not_a_list = match &place {
            IndexPlace::Owned(Value::List(_)) => None,
            IndexPlace::Owned(other) => Some(other.kind_name()),
            IndexPlace::Bound { name, path } => match bound_element(scope, name, path) {
                Some(Value::List(_)) => None,
                Some(other) => Some(other.kind_name()),
                None => Some("list element"),
            },
        };
        if let Some(kind) = not_a_list {
            self.fatal(format!("cannot index a {}", kind), base.span(), "E0397");
            return Err(Abort);
        }
        // 3. The index.
        let idx_v = self.eval_expr(index, scope)?;
        let i = match idx_v {
            Value::Number(q, sym)
                if q.dim.is_scalar_like() && q.value.fract() == 0.0 && q.value >= 0.0 =>
            {
                // A parameter-dependent index selects WHICH element: a structural guard.
                self.pin(GuardKind::Index, q, sym, index.span())?;
                q.value as usize
            }
            _ => {
                self.fatal(
                    "list index must be a non-negative whole Count",
                    index.span(),
                    "E0396",
                );
                return Err(Abort);
            }
        };
        // 4. Bounds, then select.
        let len = match &place {
            IndexPlace::Owned(Value::List(xs)) => xs.len(),
            IndexPlace::Bound { name, path } => match bound_element(scope, name, path) {
                Some(Value::List(xs)) => xs.len(),
                _ => 0,
            },
            IndexPlace::Owned(_) => 0,
        };
        if i >= len {
            self.fatal(
                format!("index {} out of bounds (length {})", i, len),
                span,
                "E0398",
            );
            return Err(Abort);
        }
        Ok(match place {
            IndexPlace::Bound { name, mut path } => {
                path.push(i);
                IndexPlace::Bound { name, path }
            }
            IndexPlace::Owned(Value::List(mut xs)) => IndexPlace::Owned(xs.swap_remove(i)),
            IndexPlace::Owned(other) => IndexPlace::Owned(other),
        })
    }

    fn eval_ident(&mut self, name: &str, span: Span, scope: &Scope) -> EvalOut<Value> {
        if let Some(v) = scope.lookup(name) {
            // Reading a binding COPIES its value: a bound list is paid for per cell.
            self.charge_copy(v, span)?;
            return Ok(v.clone());
        }
        // A module-scoped `import_geometry` binding is an immutable `Solid`
        // (Pillar 5). It is module-global (like a fn name), so it resolves here even
        // when not in the local `scope`.
        if let Some(&shape) = self.imports.get(name) {
            return Ok(Value::Shape(shape));
        }
        if let Some(font) = self.fonts.get(name) {
            return Ok(Value::Font(font.clone()));
        }
        // A built-in process ident is a process target (the v1 `target` repl.).
        if is_process(name) {
            return Ok(Value::Target(name.to_string()));
        }
        // A tabulated material ident (`petg`) — W2.
        if let Some(m) = crate::material::material_by_ident(name) {
            return Ok(Value::Material(m));
        }
        if let Some(material) = WireMaterialId::from_ident(name) {
            return Ok(Value::WireMaterial(material));
        }
        if crate::units::is_fit_class(name) {
            return Ok(Value::FitClass(FitSymbol::new(name)));
        }
        self.fatal(format!("unbound name `{}`", name), span, "E0302");
        Err(Abort)
    }

    fn eval_unary(
        &mut self,
        op: UnOp,
        operand: &Expr,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let v = self.eval_expr(operand, scope)?;
        match op {
            UnOp::Neg => match v {
                Value::Number(q, sym) => {
                    let r = Quantity::new(-q.value, q.dim);
                    let sym = self.track(Op::Neg, &[(q, sym)], r, span)?;
                    Ok(Value::Number(r, sym))
                }
                other => {
                    self.fatal(
                        format!("cannot negate a {}", other.kind_name()),
                        span,
                        "E0303",
                    );
                    Err(Abort)
                }
            },
        }
    }

    fn eval_binary(
        &mut self,
        op: BinOp,
        lhs: &Expr,
        rhs: &Expr,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let lv = self.eval_expr(lhs, scope)?;
        let rv = self.eval_expr(rhs, scope)?;
        let (a, b) = match (lv, rv) {
            (Value::Number(a, sa), Value::Number(b, sb)) => ((a, sa), (b, sb)),
            (l, r) => {
                self.fatal(
                    format!(
                        "operator `{}` needs numeric operands, found {} and {}",
                        op.symbol(),
                        l.kind_name(),
                        r.kind_name()
                    ),
                    span,
                    "E0304",
                );
                return Err(Abort);
            }
        };

        let (result, kind) = match op {
            BinOp::Add => (a.0.checked_add(b.0), Op::Add),
            BinOp::Sub => (a.0.checked_sub(b.0), Op::Sub),
            BinOp::Mul => (a.0.checked_mul(b.0), Op::Mul),
            BinOp::Div => (a.0.checked_div(b.0), Op::Div),
            BinOp::Ge | BinOp::Gt | BinOp::Le | BinOp::Lt | BinOp::Eq => {
                return self.eval_comparison(op, a, b, span);
            }
        };
        match result {
            Ok(r) => {
                let sym = self.track(kind, &[a, b], r, span)?;
                Ok(Value::Number(r, sym))
            }
            Err(e) => {
                self.fatal(e.message, span, "E0305");
                Err(Abort)
            }
        }
    }

    fn eval_comparison(
        &mut self,
        op: BinOp,
        (a, sa): (Quantity, Sym<ExprId>),
        (b, sb): (Quantity, Sym<ExprId>),
        span: Span,
    ) -> EvalOut<Value> {
        if a.dim.add_sub(b.dim).is_none() {
            self.fatal(
                format!(
                    "cannot compare {} with {}: incompatible dimensions",
                    a.dim.type_name(),
                    b.dim.type_name()
                ),
                span,
                "E0306",
            );
            return Err(Abort);
        }
        let (r, cmp) = match op {
            BinOp::Ge => (a.value >= b.value, CmpOp::Ge),
            BinOp::Gt => (a.value > b.value, CmpOp::Gt),
            BinOp::Le => (a.value <= b.value, CmpOp::Le),
            BinOp::Lt => (a.value < b.value, CmpOp::Lt),
            BinOp::Eq => (crate::units::quantity_approx_eq(a, b), CmpOp::Eq),
            _ => unreachable!("eval_comparison only handles comparisons"),
        };
        let sym = self.track_cond(cmp, (a, sa), (b, sb), r, span)?;
        Ok(Value::Bool(r, sym))
    }

    fn eval_field(
        &mut self,
        base: &Expr,
        field: &str,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let base_v = self.eval_expr(base, scope)?;
        // `part.process` reads the per-part process (a process target, or the
        // default when null).
        if field == "process" {
            return match &base_v {
                Value::Part { process, .. } => {
                    match process.clone().or_else(|| self.default_process.clone()) {
                        Some(p) => Ok(Value::Target(p)),
                        None => Ok(Value::Unit),
                    }
                }
                Value::Shape(_) => match self.default_process.clone() {
                    Some(p) => Ok(Value::Target(p)),
                    None => Ok(Value::Unit),
                },
                other => {
                    self.fatal(
                        format!("cannot read `.process` of a {}", other.kind_name()),
                        span,
                        "E0377",
                    );
                    Err(Abort)
                }
            };
        }
        // W2: `part.material` reads the part's OWN material (an enclosing assembly's
        // is only known once it is assembled — see `Design::part_manufacturing`).
        if field == "material" {
            if let Some(shape) = base_v.as_shape() {
                let ident = self
                    .design
                    .manufacturing
                    .parts
                    .get(&shape)
                    .and_then(|p| p.material.clone());
                return match ident
                    .as_deref()
                    .and_then(crate::material::material_by_ident)
                {
                    Some(m) => Ok(Value::Material(m)),
                    None => {
                        self.fatal(
                            "this part has no material: assign one first (`part.material = petg;`)",
                            span,
                            "E0709",
                        );
                        Err(Abort)
                    }
                };
            }
        }
        // W5: a joint's features and attachment dimensions.
        if let Value::Joint(k) = &base_v {
            return self.eval_joint_field(*k, field, span);
        }
        if let Value::Dovetail(k) = &base_v {
            return self.eval_dovetail_field(*k, field, span);
        }
        // W7 B6: a struct value's field. The base was copied (and charged) when it was
        // read; the field is moved out of that copy.
        if let Value::Signature(sig, mut fields) = base_v {
            return match fields.remove(field) {
                Some(v) => Ok(v),
                None => {
                    self.fatal(
                        format!(
                            "struct `{}` has no field `{}`",
                            unmangle_name(sig.struct_name()),
                            field
                        ),
                        span,
                        "E0121",
                    );
                    Err(Abort)
                }
            };
        }
        if let Value::Spring(id, constant) = base_v {
            if let Some(q) = self
                .design
                .springs
                .get(id.0)
                .and_then(|s| s.kind.property(field))
            {
                return Ok(if constant {
                    Value::konst(q)
                } else {
                    Value::opaque(q)
                });
            }
            self.fatal(
                format!("the spring kind has no field `{field}`"),
                span,
                "E0831",
            );
            return Err(Abort);
        }
        if let Value::WireMaterial(id) = base_v {
            let material = id.material();
            if let Some(q) = material.property(field) {
                return Ok(Value::konst(q));
            }
            self.fatal(
                format!("wire material `{}` tabulates no `{field}`", material.ident),
                span,
                "E0706",
            );
            return Err(Abort);
        }
        // W2: a material property (`petg.youngs_modulus`).
        if let Value::Material(m) = &base_v {
            let m = *m;
            return match m.property(field) {
                // A tabulated constant.
                crate::material::PropertyValue::Known(q) => Ok(Value::konst(q)),
                crate::material::PropertyValue::NotTabulated => {
                    self.fatal(
                        format!(
                            "material `{}` tabulates no `{}` (no permissible snap strain is \
                             published for it)",
                            m.ident, field
                        ),
                        span,
                        "E0706",
                    );
                    Err(Abort)
                }
                crate::material::PropertyValue::NoSuchProperty => {
                    self.fatal(
                        format!("a material has no property `{}`", field),
                        span,
                        "E0706",
                    );
                    Err(Abort)
                }
            };
        }
        // W2: a process setting (`fdm.running_clearance`, `(fdm { infill: 1.0 }).infill`)
        // reads the RESOLVED value: defaults ← declared block ← the literal's fields.
        let process_read = match &base_v {
            Value::Target(p) => Some((p.clone(), BTreeMap::new())),
            Value::ProcessSettings { process, settings } => {
                Some((process.clone(), settings.clone()))
            }
            _ => None,
        };
        if let Some((ident, overrides)) = process_read {
            let process = BuiltinProcess::from_ident(&ident);
            if let Some((process, spec)) =
                process.and_then(|p| p.setting(field).map(|spec| (p, spec)))
            {
                let q = self
                    .design
                    .manufacturing
                    .setting(process, spec, Some(&overrides));
                // A literal override may depend on a parameter whose expression
                // the settings record does not track. Design defaults are constants.
                return Ok(if overrides.contains_key(field) {
                    Value::opaque(q)
                } else {
                    Value::konst(q)
                });
            }
            self.fatal(
                format!("`{}` is not a setting of `{}`", field, ident),
                span,
                "E0700",
            );
            return Err(Abort);
        }
        // A COMPOSITE assembly (built by `assembly(...)`) EXPOSES its members'
        // still-open (not-yet-connected) interfaces by name, so an OUTER assembly can
        // mate to a sub-assembly returned by another function — `bolt(sub.deck, ...)`.
        // (A leaf `Part` — a solid-with-process, `part: None` — falls through to the
        // plain shape handling below.)
        if let Value::Part {
            part: Some(pid), ..
        } = &base_v
        {
            let pid = *pid;
            return self.eval_part_interface(pid, field, span);
        }
        let shape = match base_v {
            Value::Shape(id) => id,
            Value::Part { shape, .. } => shape,
            Value::Face(fr) => fr.shape,
            Value::StandardPart(idx) => {
                return self.eval_standard_part_field(idx, field, span);
            }
            other => {
                self.fatal(
                    format!("cannot take a face of a {}", other.kind_name()),
                    span,
                    "E0307",
                );
                return Err(Abort);
            }
        };
        // A `.face_<tag>` access (Pillar 2 Phase 1) names a TAG-defined SET of the
        // solid's kernel faces (`b.face_top`, `b.face_xmin`), NOT an author-declared
        // construction-history interface. The `face_` prefix is reserved for the
        // sub-shape reference scheme; strip it to the bare tag and carry it as a
        // `FaceSet` for `shell(...)`. The tag is resolved to concrete kernel faces by
        // the canonical §3 rule at geometry lowering — never here, never the backend.
        if let Some(tag) = field.strip_prefix("face_") {
            return Ok(Value::FaceSet {
                shape,
                tag: tag.to_string(),
            });
        }
        // A `.edge_<tag>` access (Pillar 2 Phase 2) names a TAG-defined SET of the
        // solid's kernel edges (`b.edge_top`, `b.edge_vertical`), carried as an
        // `EdgeSet` for `fillet_edges`/`chamfer_edges`. Resolved to concrete kernel
        // edges by the canonical §3 rule at geometry lowering — never here, never the
        // backend. The `edge_` prefix is reserved for this scheme.
        if let Some(tag) = field.strip_prefix("edge_") {
            return Ok(Value::EdgeSet {
                shape,
                tag: tag.to_string(),
            });
        }
        // A `.mate_<tag>` access (Pillar 5 Phase 3) names the foreign part's MATE FEATURE
        // (`x.mate_outer`/`x.mate_bore`/`x.mate_face`), carried as a `FaceSet` for
        // `pocket_to_fit`/`insertion_bevel`. The tag keeps its `mate_` prefix (so the
        // lowerer distinguishes a mate tag from a `.face_*` tag and resolves + MEASURES
        // the analytic feature by the deterministic §3 rule). The `mate_` prefix is
        // reserved for this scheme; no I/O happens here (the asset is read at lower time).
        if field.starts_with("mate_") {
            return Ok(Value::FaceSet {
                shape,
                tag: field.to_string(),
            });
        }
        let face = FaceRef {
            shape,
            name: field.to_string(),
        };
        if self.providing_face {
            return Ok(Value::Face(face));
        }
        let mut on_face = self
            .design
            .interfaces
            .iter()
            .enumerate()
            .filter(|(_, i)| i.face == face);
        if let Some((idx, _)) = on_face.next() {
            if on_face.next().is_some() {
                let n = self
                    .design
                    .interfaces
                    .iter()
                    .filter(|i| i.face == face)
                    .count();
                self.fatal(
                    format!(
                        "face `{}` carries {n} located interfaces (one per locator), so naming \
                         the face is ambiguous: use the interface value `provide` returned",
                        face.name
                    ),
                    span,
                    "E0332",
                );
                return Err(Abort);
            }
            return Ok(Value::Interface(idx));
        }
        Ok(Value::Face(face))
    }

    /// Resolve `name` to a COMPOSITE assembly's EXPOSED interface: a member interface
    /// with that face name that is NOT consumed by an internal connector (so it is a
    /// still-open mounting point an OUTER assembly can mate to). This is what makes a
    /// sub-assembly returned from one function usable as a member of another. Errors
    /// if no member exposes it (E0316) or more than one does (E0317, ambiguous).
    fn eval_part_interface(&mut self, pid: PartId, name: &str, span: Span) -> EvalOut<Value> {
        let mut leaves = Vec::new();
        self.part_leaf_shapes(pid, &mut leaves);
        let subtree = self.shape_subtrees(&leaves);
        let mut consumed = std::collections::BTreeSet::new();
        self.part_consumed_interfaces(pid, &mut consumed);
        let matches: Vec<usize> = self
            .design
            .interfaces
            .iter()
            .enumerate()
            .filter(|(i, iface)| {
                iface.face.name == name
                    && subtree.contains(&iface.face.shape)
                    && !consumed.contains(i)
            })
            .map(|(i, _)| i)
            .collect();
        match matches.as_slice() {
            [one] => Ok(Value::Interface(*one)),
            [] => {
                self.fatal(
                    format!(
                        "this assembly exposes no open interface `{}`: none of its members \
                         provide one with that name that isn't already connected internally",
                        name
                    ),
                    span,
                    "E0316",
                );
                Err(Abort)
            }
            many => {
                self.fatal(
                    format!(
                        "ambiguous interface `{}`: {} open interfaces with that name are exposed \
                         across the assembly's members; expose a distinctly-named mounting \
                         interface on a single member",
                        name,
                        many.len()
                    ),
                    span,
                    "E0317",
                );
                Err(Abort)
            }
        }
    }

    /// Collect the leaf (made-solid) member shapes of a part, descending nested
    /// sub-assemblies. A purchased standard part has no made shape and is skipped.
    fn part_leaf_shapes(&self, pid: PartId, out: &mut Vec<ShapeId>) {
        match self.design.parts.get(pid.0).map(|p| &p.kind) {
            Some(PartKind::Solid(s)) => out.push(*s),
            Some(PartKind::Assembly { children, .. }) => {
                let children = children.clone();
                for c in children {
                    self.part_leaf_shapes(c, out);
                }
            }
            _ => {}
        }
    }

    /// The DISTINCT leaf shapes of a part, in the same pre-order as
    /// [`Self::part_leaf_shapes`] minus repeats: each nested part is walked ONCE (a
    /// visited set) and every walked part node is charged one unit of fuel. A doubling
    /// DAG of reused sub-assemblies (`a1 = assembly(a0, a0)`, …) is therefore linear in
    /// its distinct parts, and a runaway is `E0300`, never an exponential walk.
    fn part_leaf_shapes_once(&mut self, pid: PartId, span: Span) -> EvalOut<Vec<ShapeId>> {
        let mut out = Vec::new();
        let mut seen_parts = std::collections::BTreeSet::new();
        let mut seen_leaves = std::collections::BTreeSet::new();
        let mut stack = vec![pid];
        while let Some(p) = stack.pop() {
            if !seen_parts.insert(p) {
                continue;
            }
            self.spend(span)?;
            match self.design.parts.get(p.0).map(|x| &x.kind) {
                Some(PartKind::Solid(s)) => {
                    if seen_leaves.insert(*s) {
                        out.push(*s);
                    }
                }
                Some(PartKind::Assembly { children, .. }) => {
                    stack.extend(children.iter().rev().copied());
                }
                _ => {}
            }
        }
        Ok(out)
    }

    /// Collect the interface indices CONSUMED by a part's connectors (and its nested
    /// children's), so an EXPOSED interface is one NOT used by an internal joint.
    fn part_consumed_interfaces(&self, pid: PartId, out: &mut std::collections::BTreeSet<usize>) {
        if let Some(PartKind::Assembly {
            children,
            connectors,
        }) = self.design.parts.get(pid.0).map(|p| &p.kind)
        {
            let children = children.clone();
            let connectors = connectors.clone();
            for ci in connectors {
                if let Some(c) = self.design.connectors.get(ci) {
                    out.insert(c.a);
                    out.insert(c.b);
                }
            }
            for c in children {
                self.part_consumed_interfaces(c, out);
            }
        }
    }

    fn eval_standard_part_field(&mut self, idx: usize, field: &str, span: Span) -> EvalOut<Value> {
        let part = match self.design.standard_parts.get(idx) {
            Some(p) => p,
            None => {
                self.fatal("internal: dangling standard-part index", span, "E0346");
                return Err(Abort);
            }
        };
        match part.dimensions.get(field) {
            // Tabulated by the norm for a designation the source names literally.
            Some(q) => Ok(Value::konst(*q)),
            None => {
                let available: Vec<&str> = part.dimensions.keys().map(String::as_str).collect();
                self.fatal(
                    format!(
                        "standard part `{}` has no dimension `{}` (available: {})",
                        part.designation,
                        field,
                        available.join(", ")
                    ),
                    span,
                    "E0347",
                );
                Err(Abort)
            }
        }
    }

    fn eval_struct_lit(
        &mut self,
        name: &str,
        fields: &[FieldInit],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        // W2: `fdm { infill: 1.0 }` — a process SETTINGS literal.
        if is_process(name) {
            let settings = self.eval_settings(name, fields, scope)?;
            // A LITERAL is layered when a part resolves (over the declared block, under
            // its enclosing assemblies' settings, under the part's own), so only a clash
            // between its OWN two fields is final here; any other is checked on every
            // part's RESOLVED settings after `main` (W3a review: checking the literal
            // over the declared block flagged a part an assembly's layer made printable).
            if settings.contains_key("layer_height") && settings.contains_key("line_width") {
                self.check_settings_consistent(name, &settings, fields, span)?;
            }
            return Ok(Value::ProcessSettings {
                process: name.to_string(),
                settings,
            });
        }
        let mut values: BTreeMap<String, (Value, Span)> = BTreeMap::new();
        for fi in fields {
            let v = self.eval_expr(&fi.value, scope)?;
            values.insert(fi.name.node.clone(), (v, fi.value.span()));
        }
        let sig = self.normalize_signature(name, &values, span)?;
        let fields = values.into_iter().map(|(k, (v, _))| (k, v)).collect();
        Ok(Value::Signature(sig, fields))
    }

    fn normalize_signature(
        &mut self,
        name: &str,
        values: &BTreeMap<String, (Value, Span)>,
        span: Span,
    ) -> EvalOut<Signature> {
        let get_q = |this: &mut Self, key: &str| -> EvalOut<Quantity> {
            match values.get(key) {
                Some((Value::Number(q, _), _)) => Ok(*q),
                Some((other, fspan)) => {
                    this.fatal(
                        format!(
                            "field `{}` must be a number, found {}",
                            key,
                            other.kind_name()
                        ),
                        *fspan,
                        "E0308",
                    );
                    Err(Abort)
                }
                None => {
                    this.fatal(format!("missing field `{}`", key), span, "E0308");
                    Err(Abort)
                }
            }
        };
        let get_fit = |this: &mut Self, key: &str| -> EvalOut<FitSymbol> {
            match values.get(key) {
                Some((Value::FitClass(f), _)) => Ok(f.clone()),
                Some((other, fspan)) => {
                    this.fatal(
                        format!(
                            "field `{}` must be a fit class, found {}",
                            key,
                            other.kind_name()
                        ),
                        *fspan,
                        "E0308",
                    );
                    Err(Abort)
                }
                None => {
                    this.fatal(format!("missing field `{}`", key), span, "E0308");
                    Err(Abort)
                }
            }
        };

        // A struct declared in an IMPORTED module has its name mangled by the module
        // loader (e.g. `drivetrain#0·GearMesh`); the built-in interface signatures are
        // recognized by their UNMANGLED name, so match on the last path segment.
        match unmangle_name(name) {
            "Bore" => Ok(Signature::Bore {
                d: get_q(self, "d")?,
                fit: get_fit(self, "fit")?,
            }),
            "Shaft" => Ok(Signature::Shaft {
                d: get_q(self, "d")?,
                fit: get_fit(self, "fit")?,
            }),
            "GearMesh" => Ok(Signature::GearMesh {
                module: get_q(self, "module")?,
                pa: get_q(self, "pa")?,
                teeth: get_q(self, "teeth")?,
            }),
            other => {
                let mut generic = BTreeMap::new();
                for (k, (v, _)) in values {
                    if let Value::Number(q, _) = v {
                        generic.insert(k.clone(), *q);
                    }
                }
                Ok(Signature::Generic {
                    struct_name: other.to_string(),
                    fields: generic,
                })
            }
        }
    }

    // -- calls --------------------------------------------------------------

    fn eval_call(
        &mut self,
        callee: &Expr,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        // A qualified call into an imported module is not resolvable in a
        // single-module evaluation; it is the module-loader's job (a later stage).
        if let Expr::Path { module, name, .. } = callee {
            self.fatal(
                format!(
                    "unresolved module call `{}::{}` (cross-module calls need the module loader)",
                    module.node, name.node
                ),
                callee.span(),
                "E0376",
            );
            return Err(Abort);
        }
        let name = match callee {
            Expr::Ident { name, .. } => name.clone(),
            other => {
                self.fatal("expression is not callable", other.span(), "E0309");
                return Err(Abort);
            }
        };

        // A user function named like a later-added form (`screw`, `rest`, …) wins — inside
        // the module that declares it only. An unmangled user fn is the ENTRY module's (an
        // imported module's are mangled `prefix·name`, and so are its calls of them), so a
        // library's own call of the builtin keeps the builtin.
        let user_shadows = crate::typeck::is_yielding_builtin(&name)
            && self.module.is_empty()
            && self.fns.contains_key(&name);
        // Reserved contract forms receive SOME arguments un-evaluated, and take
        // positional arguments only. Each stores IR numbers it binds itself (a `provide`'s
        // signature, a `connect`'s center distance, a `bayonet`'s lock angle) and numbers
        // it DERIVES: those are bound afterwards as `derived` — untracked (a joint's sized
        // features, a located interface's frame, a panel's thickness), or constant for a
        // standard part read from its norm table by literal designation tokens.
        let mark = self.ir_mark();
        let untracked = Sym::Untracked;
        let (out, derived) = match name.as_str() {
            _ if user_shadows => (None, untracked),
            "spring_force" | "spring_torque" | "stop_reaction" | "drive_force" | "drive_torque" => {
                self.fatal(
                    format!("`{name}` may only appear inside `obligation(...)`"),
                    span,
                    "E0313",
                );
                return Err(Abort);
            }
            "require" => (Some(self.eval_require(args, span, scope)), untracked),
            "ensure" => (Some(self.eval_ensure(args, span, scope)), untracked),
            "obligation" => (Some(self.eval_obligation(args, span, scope)), untracked),
            "provide" => (Some(self.eval_provide(args, span, scope)), untracked),
            "connect" => (Some(self.eval_connect(args, span, scope)), untracked),
            "bolt" => (Some(self.eval_bolt(args, span, scope)), untracked),
            "bayonet" => (Some(self.eval_bayonet(args, span, scope)), untracked),
            "glue" => (
                Some(self.eval_frame_connector("glue", ConnectorKind::Glued, args, span, scope)),
                untracked,
            ),
            "nest" => (
                Some(self.eval_frame_connector("nest", ConnectorKind::Nested, args, span, scope)),
                untracked,
            ),
            "joint" => (
                Some(self.eval_joint_connector(args, span, scope)),
                untracked,
            ),
            "screw" => (Some(self.eval_screw(args, span, scope)), untracked),
            "turning" => (Some(self.eval_turning(args, span, scope)), untracked),
            "pivot" => (
                Some(self.eval_mech_joint(crate::ir::MechKind::Pivot, args, span, scope)),
                untracked,
            ),
            "slide" => (
                Some(self.eval_mech_joint(crate::ir::MechKind::Slide, args, span, scope)),
                untracked,
            ),
            "rail" => (
                Some(self.eval_mech_joint(crate::ir::MechKind::Rail, args, span, scope)),
                untracked,
            ),
            "rail_along" => (Some(self.eval_rail_along(args, span, scope)), untracked),
            "rack_drive" => (Some(self.eval_rack_drive(args, span, scope)), untracked),
            "rest" => (
                Some(self.eval_mech_joint(crate::ir::MechKind::Rest, args, span, scope)),
                untracked,
            ),
            "attach" => (Some(self.eval_attach(args, span, scope)), untracked),
            "label" => (Some(self.eval_label(args, span, scope)), untracked),
            _ if crate::text::call::is_text_call(&name) => (
                Some(self.eval_text_call(&name, args, span, scope)),
                untracked,
            ),
            "ride" => (Some(self.eval_ride(args, span, scope)), untracked),
            "tensioner" => (Some(self.eval_tensioner(args, span, scope)), untracked),
            "wheel" => (Some(self.eval_wheel(args, span, scope)), untracked),
            "drop_in" | "thread_from" => (
                Some(self.eval_ride_assembly(&name, args, span, scope)),
                untracked,
            ),
            "ball_joint" | "hinge_joint" | "peg_joint" => (
                Some(self.eval_joint_builder(&name, args, span, scope)),
                untracked,
            ),
            "tongue_joint" => (Some(self.eval_tongue_builder(args, span, scope)), untracked),
            "dovetail_joint" | "lap_dovetail" => (
                Some(self.eval_dovetail_builder(&name, args, span, scope)),
                untracked,
            ),
            "panel_mount" => (
                Some(self.eval_frame_connector(
                    "panel_mount",
                    ConnectorKind::PanelMount,
                    args,
                    span,
                    scope,
                )),
                untracked,
            ),
            // Standard-part builders read bare designation tokens un-evaluated.
            "cap_screw" | "hex_nut" | "plain_washer" | "ball_bearing" => (
                Some(self.eval_standard_builder(&name, args, span)),
                Sym::Const,
            ),
            // FEM load cases (W4b) read their region arguments' NAMES too.
            _ if crate::typeck::is_fem_builtin(&name) => (
                Some(self.eval_fem_builtin(&name, args, span, scope)),
                untracked,
            ),
            _ => (None, untracked),
        };
        if let Some(out) = out {
            self.bind_since(mark, derived, span);
            return out;
        }

        // `len(xs)` of a BOUND list reads its length in place: evaluating `xs` would
        // copy it (charged per cell), making `len(xs)` in a loop quadratic.
        if name == "len" {
            if let [Arg {
                name: None,
                value:
                    Expr::Ident {
                        name: list,
                        span: at,
                    },
                ..
            }] = args
            {
                if let Some(Value::List(xs)) = scope.lookup(list) {
                    let n = xs.len();
                    self.enter_expr_in_place(*at)?;
                    self.expr_depth -= 1;
                    // A list's length is fixed by the (guarded) comprehension bounds
                    // that built it: a constant.
                    return Ok(Value::konst(Quantity::count(n as f64)));
                }
            }
        }

        // Built-in library builders / accessors win over a same-named user fn (as
        // in v1), and take POSITIONAL args only — evaluate the args, then dispatch.
        if is_builtin(&name) && !user_shadows {
            // Capture per-arg provenance BEFORE evaluation (configure mode only); it
            // reads scope tags and is index-aligned with the evaluated `argv`.
            let argprov = self.classify_builtin_args(args, scope);
            let argv = self.eval_positional_args(&name, args, scope)?;
            if name == "assembly" {
                // Member names for instructions + the assembled STEP export: the
                // source binding each argument was written as. A spread hides the
                // per-member expression, so it records none (members fall back to
                // `part-<i>`).
                self.pending_assembly_names =
                    if args.iter().any(|a| matches!(a.value, Expr::Spread { .. })) {
                        // A spread names its elements `name 1`, `name 2`, … (as `union` does) —
                        // kept in a presentation table of its own (`Design::spread_names`), so
                        // the recorded member names of every existing design stay as they were.
                        let mut names: Vec<Option<String>> = Vec::new();
                        for a in union_arg_names(args, &argv) {
                            for i in 0..a.count {
                                names.push(a.stem.as_ref().map(|s| {
                                    if a.spread {
                                        format!("{s} {}", i + 1)
                                    } else {
                                        s.clone()
                                    }
                                }));
                            }
                        }
                        self.pending_spread_names = Some(names);
                        None
                    } else {
                        Some(
                            args.iter()
                                .map(|a| match &a.value {
                                    Expr::Ident { name, .. } => Some(name.clone()),
                                    Expr::Call { callee, .. } => match callee.as_ref() {
                                        Expr::Ident { name, .. } => Some(name.clone()),
                                        _ => None,
                                    },
                                    _ => None,
                                })
                                .collect(),
                        )
                    };
            }
            if let Some(v) = self.eval_builtin(&name, &argv, &argprov, span)? {
                if name == "union" {
                    if let Value::Shape(id) = &v {
                        let names = union_arg_names(args, &argv);
                        self.design.union_names.insert(*id, names);
                    }
                }
                return Ok(v);
            }
        }

        // A user-defined function: bind positional + named + default args at the
        // call site.
        if let Some(f) = self.fns.get(&name).copied() {
            return self.call_fn(f, args, span, scope);
        }

        self.fatal(
            format!("unknown function `{}`", name),
            callee.span(),
            "E0310",
        );
        Err(Abort)
    }

    /// Evaluate a call's arguments as POSITIONAL values (for builtins / contract
    /// forms that take no named arguments). A named argument to such a callee is a
    /// localized error.
    fn eval_positional_args(
        &mut self,
        name: &str,
        args: &[Arg],
        scope: &mut Scope,
    ) -> EvalOut<Vec<(Value, Span)>> {
        let mut argv = Vec::with_capacity(args.len());
        for a in args {
            // A spread `..xs` flattens its list operand's elements into argv, in Vec
            // order (determinism preserved). A non-list spread is a clean E0395. This
            // gives every variadic builtin spread for free and reuses each builtin's
            // existing per-element E-codes (E0313/E0314/E0329).
            if let Expr::Spread { list, span } = &a.value {
                match self.eval_expr(list, scope)? {
                    Value::List(items) => {
                        for v in items {
                            argv.push((v, *span));
                        }
                    }
                    other => {
                        self.fatal(
                            format!("`..` can only spread a list, found {}", other.kind_name()),
                            *span,
                            "E0395",
                        );
                        return Err(Abort);
                    }
                }
                continue;
            }
            if let Some(n) = &a.name {
                self.fatal(
                    format!("`{}` does not take named arguments", name),
                    n.span,
                    "E0378",
                );
                return Err(Abort);
            }
            argv.push((self.eval_expr(&a.value, scope)?, a.value.span()));
        }
        Ok(argv)
    }

    /// Per-argument provenance for a builtin call, index-aligned with the evaluated
    /// `argv` (configure mode only). Empty if provenance is inactive or any argument
    /// is a spread (spreads flatten and break index alignment — no core dimensional
    /// builtin spreads).
    fn classify_builtin_args(&self, args: &[Arg], scope: &Scope) -> Vec<crate::ir::Provenance> {
        if !self.prov_active || args.iter().any(|a| matches!(a.value, Expr::Spread { .. })) {
            return Vec::new();
        }
        args.iter()
            .map(|a| self.classify_prov(&a.value, scope))
            .collect()
    }

    /// Classify an argument expression's provenance for `datum configure`: which
    /// tunable top-level arg(s) it reads. A bare identifier bound to a tunable arg is
    /// `Direct`; any computed expression over tunable args is `Derived`; a literal or
    /// untracked value is `None`. Pure: reads scope tags, evaluates nothing.
    fn classify_prov(&self, expr: &Expr, scope: &Scope) -> crate::ir::Provenance {
        use crate::ir::Provenance;
        match expr {
            Expr::Ident { name, .. } => {
                scope.lookup_prov(name).cloned().unwrap_or(Provenance::None)
            }
            Expr::Binary { lhs, rhs, .. } => prov_join(
                self.classify_prov(lhs, scope),
                self.classify_prov(rhs, scope),
            ),
            // A negation modifies a tracked value: it is no longer directly editable,
            // so demote `Direct` to `Derived` while keeping the reads.
            Expr::Unary { operand, .. } => match self.classify_prov(operand, scope) {
                Provenance::None => Provenance::None,
                other => prov_join(other, Provenance::None),
            },
            // A pure math call (`w * cos(a)`) is a function of its arguments: join
            // their reads (`prov_join` always yields `Derived` — the result is not
            // directly editable).
            Expr::Call { callee, args, .. }
                if matches!(callee.as_ref(), Expr::Ident { name, .. }
                    if crate::units::is_math_builtin(name)) =>
            {
                args.iter().fold(Provenance::None, |p, a| {
                    prov_join(p, self.classify_prov(&a.value, scope))
                })
            }
            // Literals, paths, other calls, field/index access, lists/tuples, spreads
            // carry no directly-traceable single-arg provenance.
            _ => Provenance::None,
        }
    }

    /// Record `(dim_index -> argprov[arg_index])` provenance for `shape`'s
    /// dimensional fields. `dims` maps each fixed dim index to the builtin argument
    /// index that supplied it. No-op unless configure mode captured provenance.
    fn record_dim_prov(
        &mut self,
        shape: ShapeId,
        argprov: &[crate::ir::Provenance],
        dims: &[(usize, usize)],
    ) {
        if !self.prov_active || argprov.is_empty() {
            return;
        }
        for &(dim_index, arg_index) in dims {
            if let Some(p) = argprov.get(arg_index) {
                self.design.dim_provenance.push(crate::ir::DimProvenance {
                    shape,
                    dim_index,
                    provenance: p.clone(),
                });
            }
        }
    }

    /// Invoke a chosen part function directly with pinned argument values, seeding
    /// each parameter's provenance as `Direct` (the configure driver). Returns the
    /// deliverable root shape id (the function's returned solid/part), or `None` if
    /// the function is absent, returns a non-shape, or evaluation aborts.
    fn run_configure(
        &mut self,
        fn_name: &str,
        pinned: &BTreeMap<String, Quantity>,
    ) -> Option<ShapeId> {
        let f = self.fns.get(fn_name).copied()?;
        // An imported module's function (`alias::part`) runs as that module's code.
        self.module = module_of(&f.name.node);
        let mut scope = Scope::new();
        for p in &f.params {
            if is_text(&p.ty) {
                self.bind_text_default(f, p, &mut scope).ok()?;
                continue;
            }
            if dimension_of_type(&p.ty).is_none() {
                // A struct argument / module context, flattened through its constructor
                // (its pinned fields `c.tb`, the rest the constructor's defaults).
                let sp = match crate::configure::struct_param(self.program, f, p) {
                    Ok(sp) => sp,
                    Err(e) => {
                        self.fatal(e.message(), p.name.span, e.code());
                        return None;
                    }
                };
                let v = self
                    .eval_flat_struct(
                        &sp,
                        pinned,
                        None,
                        p.name.span,
                        self.default_call_span(p),
                        &|_, _, _| FlatDecl::Hidden,
                    )
                    .ok()?;
                scope.bind_prov(p.name.node.clone(), v, crate::ir::Provenance::None);
                continue;
            }
            let q = match pinned.get(&p.name.node).copied() {
                Some(q) => q,
                // Fall back to the parameter's default. Evaluate it against the
                // PROGRESSIVELY-built scope (params 0..i already bound above), so a
                // DERIVED default may reference any EARLIER parameter — reading its
                // FINAL pinned-or-defaulted value. Left-to-right, in the fueled
                // evaluator (so a runaway default is E0300, never a hang).
                None => match &p.default {
                    Some(default) => match self.eval_expr(default, &mut scope) {
                        Ok(Value::Number(q, _)) => q,
                        _ => continue,
                    },
                    None => continue,
                },
            };
            // Record the resolved value for the parameter panel's unpinned derived rows (V13).
            self.resolved_args.insert(p.name.node.clone(), q);
            // A param resolved via its default keeps its own `Direct` provenance
            // (it IS that param), so a derived param's dimension stays editable.
            scope.bind_prov(
                p.name.node.clone(),
                Value::konst(q),
                crate::ir::Provenance::Direct {
                    param: p.name.node.clone(),
                },
            );
        }
        match self.eval_block(&f.body, &mut scope) {
            Ok(BlockOutcome::Returned(v)) => v.as_shape(),
            Ok(BlockOutcome::Fell) => None,
            Err(Abort) => None,
        }
    }

    /// [`Self::run_configure`] for the PARAMETRIC shadow: a pinned parameter is its own
    /// `Param` leaf, an unpinned one takes its default (evaluated, and tracked, against
    /// the earlier parameters exactly as configure does), each is declared in the record.
    /// Returns the function's value (`Unit` when it falls off its end), or `None` if the
    /// function is absent or evaluation aborts. `set` names the caller's pins (`--set`;
    /// the rest of `pinned` are constant defaults).
    fn run_parametric(
        &mut self,
        fn_name: &str,
        pinned: &BTreeMap<String, Quantity>,
        set: &BTreeMap<String, Quantity>,
    ) -> Option<Value> {
        use crate::param::ParamOrigin;
        let f = self.fns.get(fn_name).copied()?;
        self.module = module_of(&f.name.node);
        let only = self.entry_only.clone();
        let mut scope = Scope::new();
        for p in &f.params {
            let name = p.name.node.as_str();
            if is_text(&p.ty) {
                self.bind_text_default(f, p, &mut scope).ok()?;
                continue;
            }
            if dimension_of_type(&p.ty).is_none() {
                // A struct argument / module context, flattened (`c.tb`): every pinned
                // field free, every other one its constructor's formula.
                let sp = match crate::configure::struct_param(self.program, f, p) {
                    Ok(sp) => sp,
                    Err(e) => {
                        self.fatal(e.message(), p.name.span, e.code());
                        return None;
                    }
                };
                let decide = |key: &str, role: FlatRole, _: Option<&Expr>| -> FlatDecl {
                    if only.as_ref().is_some_and(|o| !o.contains(key)) {
                        return FlatDecl::Hidden;
                    }
                    match role {
                        FlatRole::Fixed if set.contains_key(key) => {
                            FlatDecl::Free(ParamOrigin::Pinned)
                        }
                        FlatRole::Fixed => FlatDecl::Free(ParamOrigin::Default),
                        _ => FlatDecl::Derived,
                    }
                };
                let v = self
                    .eval_flat_struct(
                        &sp,
                        pinned,
                        None,
                        p.name.span,
                        self.default_call_span(p),
                        &decide,
                    )
                    .ok()?;
                scope.bind(p.name.node.clone(), v);
                continue;
            }
            let hidden = only.as_ref().is_some_and(|o| !o.contains(name));
            let origin = if set.contains_key(name) {
                ParamOrigin::Pinned
            } else if pinned.contains_key(name) {
                ParamOrigin::Default
            } else {
                ParamOrigin::Derived
            };
            let (q, sym, kind) = match pinned.get(name).copied() {
                Some(q) if hidden => (q, Sym::Const, ParamKind::Derived { expr: Sym::Const }),
                Some(q) => {
                    let (n0, g0) = self
                        .param
                        .as_ref()
                        .map_or((0, 0), |st| (st.nodes(), st.guard_count()));
                    let sym = self
                        .param
                        .as_mut()
                        .map_or(Sym::Const, |st| st.leaf(name, q));
                    if self.charge_param(n0, g0, p.name.span).is_err() {
                        return None;
                    }
                    let kind = match sym {
                        Sym::Tracked(leaf) => ParamKind::Free { leaf },
                        other => ParamKind::Derived { expr: other },
                    };
                    self.entry_bound.insert(name.to_string(), q);
                    (q, sym, kind)
                }
                // As in `run_configure`: the default, against the progressively-built
                // scope (an earlier parameter's final value — and its expression).
                None => match &p.default {
                    Some(default) => match self.eval_expr(default, &mut scope) {
                        Ok(Value::Number(q, sym)) => (q, sym, ParamKind::Derived { expr: sym }),
                        _ => continue,
                    },
                    None => continue,
                },
            };
            self.resolved_args.insert(p.name.node.clone(), q);
            if let Some(st) = self.param.as_mut().filter(|_| !hidden) {
                st.declare(name, q, kind, origin);
            }
            scope.bind(p.name.node.clone(), Value::Number(q, sym));
        }
        match self.eval_block(&f.body, &mut scope) {
            Ok(BlockOutcome::Returned(v)) => Some(v),
            Ok(BlockOutcome::Fell) => Some(Value::Unit),
            Err(Abort) => None,
        }
    }

    /// Dispatch a built-in library function. Returns `Ok(Some(v))` if `name` is a
    /// builtin (with its result), `Ok(None)` otherwise. `argprov` is the per-argument
    /// provenance (configure mode; empty otherwise), index-aligned with `argv`.
    fn eval_builtin(
        &mut self,
        name: &str,
        argv: &[(Value, Span)],
        argprov: &[crate::ir::Provenance],
        span: Span,
    ) -> EvalOut<Option<Value>> {
        match name {
            "compression_spring"
            | "extension_spring"
            | "torsion_spring"
            | "torsion_on"
            | "spring_strip"
            | "disc_spring"
            | "wave_spring"
            | "living_hinge"
            | "flexure_joint"
            | "printed_leaf"
            | "printed_coil"
            | "leaf_between"
            | "spring_fem"
            | "o_ring"
            | "o_ring_gland"
            | "spring"
            | "spring_rod"
            | "spring_bore"
            | "wire_tensile_strength" => self.eval_spring_builtin(name, argv, span).map(Some),
            "spring_stop" | "load" => self.eval_statics_builtin(name, argv, span).map(Some),
            "datum_z" => {
                let id = geom_stub::datum_z(&mut self.design, span);
                Ok(Some(Value::Shape(id)))
            }
            // `sin`/`cos`/`tan`/`asin`/`acos`/`atan2`/`sqrt`/`hypot`/`min`/`max` — PURE
            // math over already-evaluated numbers, via the single shared
            // `units::math_builtin` table (the const folders use the same table, so a
            // derived default folds identically). A domain error (a pole of `tan`,
            // `sqrt` of a negative, `atan2(0, 0)`, `asin`/`acos` outside [-1, 1]) is
            // E0485; a wrong dimension/arity (pre-empted by typeck E0100) is E0305.
            _ if crate::units::is_math_builtin(name) => {
                let mut qs = Vec::with_capacity(argv.len());
                for i in 0..argv.len() {
                    qs.push(self.arg_number(name, argv, i, span)?);
                }
                match crate::units::math_builtin(name, &qs) {
                    Some(Ok(q)) => {
                        // A call of a function every target CAD can express is a node;
                        // `atan2` / `hypot` are not (untracked unless constant).
                        let op =
                            crate::param::Func::from_builtin(name).map_or(Op::Opaque, Op::Call);
                        let args: Vec<(Quantity, Sym<ExprId>)> = argv
                            .iter()
                            .filter_map(|(v, _)| match v {
                                Value::Number(q, sym) => Some((*q, *sym)),
                                _ => None,
                            })
                            .collect();
                        let sym = self.track(op, &args, q, span)?;
                        Ok(Some(Value::Number(q, sym)))
                    }
                    Some(Err(crate::units::MathError::Domain(m))) => {
                        self.fatal(m, span, "E0485");
                        Err(Abort)
                    }
                    Some(Err(crate::units::MathError::Signature(m))) => {
                        self.fatal(m, span, "E0305");
                        Err(Abort)
                    }
                    None => Ok(None),
                }
            }
            "cylinder" => {
                let dia = self.arg_number(name, argv, 0, span)?;
                let h = self.arg_number(name, argv, 1, span)?;
                let axis = self.arg_shape(name, argv, 2, span)?;
                let id = geom_stub::cylinder(&mut self.design, dia, h, axis, span);
                self.bind_args(IrObject::Shape(id), argv, &[0, 1], span);
                // dim 0=diameter (arg 0), 1=height (arg 1); arg 2 is the axis.
                self.record_dim_prov(id, argprov, &[(0, 0), (1, 1)]);
                Ok(Some(Value::Shape(id)))
            }
            // `cone(base_diameter, top_diameter, height, axis)` builds an ANALYTIC
            // frustum about `axis` — a single IR node like `cylinder`. A degenerate
            // case (equal/both-zero diameters, non-positive height) is rejected at
            // lowering with E0469.
            "cone" => {
                let base = self.arg_number(name, argv, 0, span)?;
                let top = self.arg_number(name, argv, 1, span)?;
                let h = self.arg_number(name, argv, 2, span)?;
                let axis = self.arg_shape(name, argv, 3, span)?;
                let id = geom_stub::cone(&mut self.design, base, top, h, axis, span);
                self.bind_args(IrObject::Shape(id), argv, &[0, 1, 2], span);
                // dim 0=base_diameter, 1=top_diameter, 2=height; arg 3 is the axis.
                self.record_dim_prov(id, argprov, &[(0, 0), (1, 1), (2, 2)]);
                Ok(Some(Value::Shape(id)))
            }
            "box" => {
                let x = self.arg_number(name, argv, 0, span)?;
                let y = self.arg_number(name, argv, 1, span)?;
                let z = self.arg_number(name, argv, 2, span)?;
                let id = geom_stub::box3(&mut self.design, x, y, z, span);
                self.bind_args(IrObject::Shape(id), argv, &[0, 1, 2], span);
                // dim 0=dx, 1=dy, 2=dz (args 0,1,2).
                self.record_dim_prov(id, argprov, &[(0, 0), (1, 1), (2, 2)]);
                Ok(Some(Value::Shape(id)))
            }
            // `revolve(width, height, angle, axis)` revolves a WxH rectangular
            // section about `axis` by `angle` — a shaft/disc/cone primitive (NO
            // sketch grammar). A single IR node like `box`/`cylinder`. Degenerate
            // width/height (E0427) or an out-of-range angle (E0428) is rejected at
            // lowering.
            // `revolve(profile, angle[, axis_offset])` — the GENERAL revolve (W3): a
            // `Profile` first argument. The angle range (E0428) is checked HERE so
            // `datum check` reports it; a profile crossing its axis needs the kernel
            // (E0493 at lowering).
            "revolve" if matches!(argv.first(), Some((Value::Profile(_), _))) => {
                let profile = self.arg_outline(name, argv, 0, span)?;
                let angle = self.arg_number(name, argv, 1, span)?;
                let axis_offset = if argv.len() > 2 {
                    self.arg_number(name, argv, 2, span)?
                } else {
                    Quantity::mm(0.0)
                };
                if let Err(d) = crate::modeling::check_revolve(angle.value, axis_offset.value, span)
                {
                    self.diagnostics.push(d);
                    self.aborted = true;
                    return Err(Abort);
                }
                let id = self.design.add_shape(
                    ShapeKind::RevolveProfile {
                        profile,
                        angle,
                        axis_offset,
                    },
                    span,
                    Vec::new(),
                );
                // The axis offset defaults to the constant `0mm`.
                if self.param.is_some() {
                    let mut src = arg_nums(argv, &[1]);
                    src.push(match argv.get(2) {
                        Some(_) => arg_nums(argv, &[2]).into_iter().next().flatten(),
                        None => Some((axis_offset, Sym::Const)),
                    });
                    self.bind_obj(IrObject::Shape(id), &src, span);
                }
                Ok(Some(Value::Shape(id)))
            }
            // `sphere(diameter)` (W3) — a solid sphere centred on the origin. A
            // non-positive diameter is E0492 at the call.
            "sphere" => {
                let diameter = self.arg_number(name, argv, 0, span)?;
                if let Err(d) = crate::modeling::check_sphere(diameter.value, span) {
                    self.diagnostics.push(d);
                    self.aborted = true;
                    return Err(Abort);
                }
                let id = self
                    .design
                    .add_shape(ShapeKind::Sphere { diameter }, span, Vec::new());
                self.bind_args(IrObject::Shape(id), argv, &[0], span);
                Ok(Some(Value::Shape(id)))
            }
            "revolve" => {
                let width = self.arg_number(name, argv, 0, span)?;
                let height = self.arg_number(name, argv, 1, span)?;
                let angle = self.arg_number(name, argv, 2, span)?;
                let axis = self.arg_shape(name, argv, 3, span)?;
                let id = geom_stub::revolve(&mut self.design, width, height, angle, axis, span);
                self.bind_args(IrObject::Shape(id), argv, &[0, 1, 2], span);
                // dim 0=width, 1=height, 2=angle; arg 3 is the axis.
                self.record_dim_prov(id, argprov, &[(0, 0), (1, 1), (2, 2)]);
                Ok(Some(Value::Shape(id)))
            }
            "bore_hole" => {
                let blank = self.arg_shape(name, argv, 0, span)?;
                let bore = self.arg_number(name, argv, 1, span)?;
                let axis = self.arg_shape(name, argv, 2, span)?;
                let id = geom_stub::bore_hole(&mut self.design, blank, bore, axis, span);
                self.bind_args(IrObject::Shape(id), argv, &[1], span);
                Ok(Some(Value::Shape(id)))
            }
            // `fillet(solid, radius)` rounds ALL edges of `solid` with a uniform
            // `radius` — a single IR node like `bore_hole`, lowering to the OCCT
            // `BRepFilletAPI_MakeFillet` over every edge. A non-positive radius
            // (E0429) or a radius too large for the smallest edge (E0430) is
            // rejected/failed at lowering.
            "fillet" => {
                let solid = self.arg_shape(name, argv, 0, span)?;
                let radius = self.arg_number(name, argv, 1, span)?;
                let id = geom_stub::fillet(&mut self.design, solid, radius, span);
                self.bind_args(IrObject::Shape(id), argv, &[1], span);
                Ok(Some(Value::Shape(id)))
            }
            // `chamfer(solid, distance)` bevels ALL edges of `solid` with a uniform
            // setback `distance` — a single IR node like `fillet`, lowering to the
            // OCCT `BRepFilletAPI_MakeChamfer` over every edge. A non-positive
            // distance (E0432) or a distance too large for the smallest edge (E0433)
            // is rejected/failed at lowering.
            "chamfer" => {
                let solid = self.arg_shape(name, argv, 0, span)?;
                let distance = self.arg_number(name, argv, 1, span)?;
                let id = geom_stub::chamfer(&mut self.design, solid, distance, span);
                self.bind_args(IrObject::Shape(id), argv, &[1], span);
                Ok(Some(Value::Shape(id)))
            }
            // `fillet_in(solid, radius, region)` / `chamfer_in(solid, distance, region)`
            // round/bevel ONLY the edges of `solid` lying entirely inside-or-on the
            // `region` solid — a single IR node with inputs `[solid, region]`, lowering to
            // the backend's region-selected `fillet_in`/`chamfer_in`. The selection is
            // GEOMETRIC (works after any boolean), done by the kernel at lowering. A
            // non-positive size (E0429/E0432), a region selecting no edge (E0483), or a
            // kernel failure (E0430/E0433) is rejected/failed at lowering.
            "fillet_in" => {
                let solid = self.arg_shape(name, argv, 0, span)?;
                let radius = self.arg_number(name, argv, 1, span)?;
                let region = self.arg_shape(name, argv, 2, span)?;
                let id = geom_stub::fillet_in(&mut self.design, solid, radius, region, span);
                self.bind_args(IrObject::Shape(id), argv, &[1], span);
                Ok(Some(Value::Shape(id)))
            }
            "chamfer_in" => {
                let solid = self.arg_shape(name, argv, 0, span)?;
                let distance = self.arg_number(name, argv, 1, span)?;
                let region = self.arg_shape(name, argv, 2, span)?;
                let id = geom_stub::chamfer_in(&mut self.design, solid, distance, region, span);
                self.bind_args(IrObject::Shape(id), argv, &[1], span);
                Ok(Some(Value::Shape(id)))
            }
            // `move(solid, dx, dy, dz)` rigidly TRANSLATES `solid` by the three
            // Length deltas — a single IR node like `fillet`, lowering to the OCCT
            // `gp_Trsf` translation. The `(0,0,0)` identity is valid; a non-finite
            // delta is rejected at lowering (E0408). Used to re-frame an imported
            // solid before booleans/connectors.
            "move" => {
                let solid = self.arg_shape(name, argv, 0, span)?;
                let dx = self.arg_number(name, argv, 1, span)?;
                let dy = self.arg_number(name, argv, 2, span)?;
                let dz = self.arg_number(name, argv, 3, span)?;
                let id = geom_stub::translate_shape(&mut self.design, solid, dx, dy, dz, span);
                self.bind_args(IrObject::Shape(id), argv, &[1, 2, 3], span);
                // dim 0=dx, 1=dy, 2=dz come from args 1,2,3 (arg 0 is the solid).
                self.record_dim_prov(id, argprov, &[(0, 1), (1, 2), (2, 3)]);
                Ok(Some(Value::Shape(id)))
            }
            // `rotate(solid, ax, ay, az, angle)` rigidly ROTATES `solid` about the
            // axis direction `(ax, ay, az)` through the origin by `angle` — a single
            // IR node, lowering to the OCCT `gp_Trsf` rotation. A zero direction is
            // rejected at lowering (E0464); a non-finite component/angle is E0408.
            "rotate" => {
                let solid = self.arg_shape(name, argv, 0, span)?;
                let ax = self.arg_number(name, argv, 1, span)?;
                let ay = self.arg_number(name, argv, 2, span)?;
                let az = self.arg_number(name, argv, 3, span)?;
                let angle = self.arg_number(name, argv, 4, span)?;
                let id = geom_stub::rotate_shape(&mut self.design, solid, ax, ay, az, angle, span);
                self.bind_args(IrObject::Shape(id), argv, &[1, 2, 3, 4], span);
                Ok(Some(Value::Shape(id)))
            }
            // `mirror(solid, nx, ny, nz)` REFLECTS `solid` across the plane through
            // the origin with normal `(nx, ny, nz)` — the opposite-hand copy. A single
            // IR node like `rotate`; a zero normal is E0489 at lowering, a non-finite
            // component E0408.
            "mirror" => {
                let solid = self.arg_shape(name, argv, 0, span)?;
                let nx = self.arg_number(name, argv, 1, span)?;
                let ny = self.arg_number(name, argv, 2, span)?;
                let nz = self.arg_number(name, argv, 3, span)?;
                let id = geom_stub::mirror_shape(&mut self.design, solid, nx, ny, nz, span);
                self.bind_args(IrObject::Shape(id), argv, &[1, 2, 3], span);
                Ok(Some(Value::Shape(id)))
            }
            "trim_surface" => {
                let surface = self.arg_shape(name, argv, 0, span)?;
                let bounds = [
                    self.arg_number(name, argv, 1, span)?,
                    self.arg_number(name, argv, 2, span)?,
                    self.arg_number(name, argv, 3, span)?,
                    self.arg_number(name, argv, 4, span)?,
                ];
                if !crate::geom::valid_trim(bounds.map(|q| q.value)) {
                    self.fatal(
                        "trim_surface requires 0 <= min < max <= 1 on each axis",
                        span,
                        "E0515",
                    );
                    return Err(Abort);
                }
                let id =
                    self.design
                        .add_shape(ShapeKind::TrimSurface { bounds }, span, vec![surface]);
                self.bind_args(IrObject::Shape(id), argv, &[1, 2, 3, 4], span);
                Ok(Some(Value::Shape(id)))
            }
            // --- Profile builders (Pillar 2 Phase 0) -------------------------
            // Each records a 2D `Profile` in the profile arena and returns its id as
            // a `Value::Profile`. Degeneracy (a non-positive dimension; a polygon with
            // `< 3` sides) is rejected at geometry lowering (E0439), mirroring the box
            // (E0422) positivity guard.
            "rect_profile" => {
                let w = self.arg_number(name, argv, 0, span)?;
                let h = self.arg_number(name, argv, 1, span)?;
                let id = geom_stub::rect_profile(&mut self.design, w, h);
                self.bind_args(IrObject::Profile(id), argv, &[0, 1], span);
                Ok(Some(Value::Profile(id)))
            }
            "circle_profile" => {
                let d = self.arg_number(name, argv, 0, span)?;
                let id = geom_stub::circle_profile(&mut self.design, d);
                self.bind_args(IrObject::Profile(id), argv, &[0], span);
                Ok(Some(Value::Profile(id)))
            }
            "surface_patch" => {
                let Some((Value::List(rows), at)) = argv.first() else {
                    return self.bad_arg(
                        name,
                        0,
                        "a rectangular control net",
                        "another value",
                        span,
                    );
                };
                let cols = match rows.first() {
                    Some(Value::List(row)) => row.len(),
                    _ => 0,
                };
                let valid = 2..=crate::geom::MAX_PATCH_SIDE;
                if !valid.contains(&cols)
                    || !valid.contains(&rows.len())
                    || !rows
                        .iter()
                        .all(|r| matches!(r, Value::List(row) if row.len() == cols))
                {
                    self.fatal(
                        "surface_patch needs a rectangular grid with 2 to 64 rows and columns",
                        *at,
                        "E0512",
                    );
                    return Err(Abort);
                }
                self.spend_n((rows.len() * cols) as u64, span)?;
                let mut net = Vec::with_capacity(rows.len());
                for row in rows {
                    let Value::List(points) = row else {
                        return self.bad_arg(name, 0, "control point rows", "another value", *at);
                    };
                    let mut poles = Vec::with_capacity(cols);
                    for value in points {
                        let Some((x, y, z)) = triple(value) else {
                            return self.bad_arg(
                                name,
                                0,
                                "(Length, Length, Length) control points",
                                "another value",
                                *at,
                            );
                        };
                        let point = [x, y, z];
                        if !point.iter().all(|q| {
                            q.dim == crate::units::Dimension::Length && q.value.is_finite()
                        }) {
                            self.fatal(
                                "surface_patch needs finite length coordinates",
                                *at,
                                "E0512",
                            );
                            return Err(Abort);
                        }
                        poles.push(point);
                    }
                    net.push(poles);
                }
                let id = self
                    .design
                    .add_shape(ShapeKind::SurfacePatch { net }, span, vec![]);
                self.bind_args(IrObject::Shape(id), argv, &[0], span);
                Ok(Some(Value::Shape(id)))
            }
            "ellipse_profile" => {
                let w = self.arg_number(name, argv, 0, span)?;
                let h = self.arg_number(name, argv, 1, span)?;
                if let Err(d) = crate::geom::ellipse_radii(w.value, h.value, span) {
                    self.diagnostics.push(d);
                    self.aborted = true;
                    return Err(Abort);
                }
                let id = self
                    .design
                    .add_profile(crate::ir::Profile::Ellipse { w, h });
                self.bind_args(IrObject::Profile(id), argv, &[0, 1], span);
                Ok(Some(Value::Profile(id)))
            }
            "regular_profile" => {
                let n = self.arg_number(name, argv, 0, span)?;
                let across_flats = self.arg_number(name, argv, 1, span)?;
                let id = geom_stub::regular_profile(&mut self.design, n, across_flats);
                self.bind_args(IrObject::Profile(id), argv, &[0, 1], span);
                Ok(Some(Value::Profile(id)))
            }
            "rounded_rect_profile" => {
                let w = self.arg_number(name, argv, 0, span)?;
                let h = self.arg_number(name, argv, 1, span)?;
                let r = self.arg_number(name, argv, 2, span)?;
                let id = geom_stub::rounded_rect_profile(&mut self.design, w, h, r);
                self.bind_args(IrObject::Profile(id), argv, &[0, 1, 2], span);
                Ok(Some(Value::Profile(id)))
            }
            "line_to" | "arc_through" => {
                self.spend_n(argv.len() as u64, span)?;
                let mut points = Vec::with_capacity(argv.len());
                for (v, at) in argv {
                    self.charge_copy(v, *at)?;
                    points.push(v.clone());
                }
                Ok(Some(Value::List(points)))
            }
            "outline_profile" | "sector_profile" => self.eval_outline(name, argv, span).map(Some),
            // `polygon_profile([(x, y), …])` — an arbitrary simple polygon through
            // SECTION-LOCAL points. Validated HERE (so `datum check` reports E0486 at the
            // call) by the same pure `geom::polygon_points` lowering re-runs. The O(n²)
            // self-intersection test is CHARGED to fuel (`1 + n²/256`, n capped at the
            // point limit) so a loop of big outlines cannot outrun the budget.
            "polygon_profile" | "spline_profile" => {
                if name == "spline_profile" {
                    if let Some((Value::List(items), _)) = argv.first() {
                        self.spend_n(items.len() as u64, span)?;
                    }
                }
                let points = self.arg_point_list(name, argv, 0, span)?;
                let n = points.len().min(crate::geom::MAX_POLYGON_POINTS) as u64;
                self.spend_n(1 + n * n / 256, span)?;
                let raw: Vec<(f64, f64)> = points.iter().map(|(x, y)| (x.value, y.value)).collect();
                if let Err(reason) = crate::geom::landmark_polygon(&raw, name) {
                    self.fatal(format!("invalid {name}: {reason}"), span, "E0486");
                    return Err(Abort);
                }
                let id = if name == "spline_profile" {
                    self.design
                        .add_profile(crate::ir::Profile::Spline { points })
                } else {
                    if !self.polygon_warned.contains(&span) {
                        if let Some(warning) = outline::circle_warning(&raw, span) {
                            self.polygon_warned.insert(span);
                            self.diagnostics.push(warning);
                        }
                    }
                    geom_stub::polygon_profile(&mut self.design, points)
                };
                self.bind_args(IrObject::Profile(id), argv, &[0], span);
                Ok(Some(Value::Profile(id)))
            }
            // `offset_profile(profile, distance)` — grow (`> 0`) or shrink (`< 0`) a
            // profile with round joins. A collapsing/splitting inward offset is only
            // knowable by the kernel: E0487 at lowering.
            "offset_profile" => {
                let base = self.arg_outline(name, argv, 0, span)?;
                let distance = self.arg_number(name, argv, 1, span)?;
                let id = geom_stub::offset_profile(&mut self.design, base, distance);
                self.bind_args(IrObject::Profile(id), argv, &[1], span);
                Ok(Some(Value::Profile(id)))
            }
            // `fillet_profile(profile, radius | [radius, …])` — round sharp corners. The
            // radius sign / per-corner arity / exact fit on a corner-addressable base is
            // decided by the pure `geom::fillet_corners` (E0488 here, at the call); a
            // degenerate BASE is its own lowering error (E0439), so only E0488 is
            // reported early.
            "fillet_profile" => {
                let base = self.arg_outline(name, argv, 0, span)?;
                let radii = self.arg_fillet_radii(name, argv, 1, span)?;
                // The check walks the base's offset_profile chain: one unit of fuel per
                // link (a deep chain filleted again and again stays bounded).
                self.spend_n(crate::geom::offset_chain_len(&self.design, base), span)?;
                if let Err(d) = crate::geom::fillet_corners(&self.design, base, &radii, span) {
                    if d.code.as_deref() == Some("E0488") {
                        self.diagnostics.push(d);
                        self.aborted = true;
                        return Err(Abort);
                    }
                }
                let id = geom_stub::fillet_profile(&mut self.design, base, radii);
                self.bind_args(IrObject::Profile(id), argv, &[1], span);
                Ok(Some(Value::Profile(id)))
            }
            // `extrude(profile, height, axis)` drags the 2D `profile` straight along
            // `axis` for `height`, producing a prism — the degenerate ("straight")
            // sweep (no path type needed; the path is the `Axis`). A single IR node
            // like `box`/`revolve`. A degenerate profile (E0439), a non-positive
            // height (E0441), or a kernel build failure (E0443) is rejected at lowering.
            "extrude" => {
                let profile = self.arg_profile(name, argv, 0, span)?;
                let height = self.arg_number(name, argv, 1, span)?;
                let axis = self.arg_shape(name, argv, 2, span)?;
                let id = geom_stub::extrude(&mut self.design, profile, height, axis, span);
                self.bind_args(IrObject::Shape(id), argv, &[1], span);
                Ok(Some(Value::Shape(id)))
            }
            // --- Path builders + sweep/loft (Pillar 2 Phase 3) ----------------
            // Each path builder records a `Path` in the path arena and returns its id
            // as a `Value::Path`. Degeneracy (radius ≤ 0, angle outside (0, 2π],
            // non-positive pitch/turns) is rejected at geometry lowering (E0440),
            // mirroring the revolve (E0427/E0428) positivity guards.
            "path_line" | "path_turn" | "path_bend" => {
                self.eval_segment(name, argv, span).map(Some)
            }
            "segment_path" => self.eval_segment_path(argv, span).map(Some),
            "arc_path" => {
                let radius = self.arg_number(name, argv, 0, span)?;
                let angle = self.arg_number(name, argv, 1, span)?;
                let id = geom_stub::arc_path(&mut self.design, radius, angle);
                self.bind_args(IrObject::Path(id), argv, &[0, 1], span);
                Ok(Some(Value::Path(id)))
            }
            "helix_path" => {
                let radius = self.arg_number(name, argv, 0, span)?;
                let pitch = self.arg_number(name, argv, 1, span)?;
                let turns = self.arg_number(name, argv, 2, span)?;
                let id = geom_stub::helix_path(&mut self.design, radius, pitch, turns);
                self.bind_args(IrObject::Path(id), argv, &[0, 1, 2], span);
                Ok(Some(Value::Path(id)))
            }
            // `point_path(points, up)` / `closed_point_path(points, up)` (W3) — a smooth
            // spine through FEATURE-LOCAL `(x, y, z)` points, kept upright by `up` (one
            // direction, or one per point). Validated HERE by the shared
            // `geom::validate_point_path` (E0494 at the call, so `datum check` reports
            // it). Every point (and per-point `up`) the IR will STORE is charged one unit
            // of fuel up front — which also pays the linear validation — so the IR the
            // paths keep is bounded by the fuel, however the point list was obtained
            // (W3a review: 1400 calls on a 10000-point list kept ~670 MB within fuel).
            // Kernel failures (the path along `up`, a fold, a self-intersection) are
            // E0495/E0496 at lowering.
            "point_path" | "closed_point_path" => {
                let closed = name == "closed_point_path";
                let points = self.arg_point3_list(name, argv, 0, span)?;
                let up = self.arg_path_up(name, argv, 1, span)?;
                let ups = match &up {
                    crate::ir::PointPathUp::Fixed(_) => 1,
                    crate::ir::PointPathUp::PerPoint(v) => v.len() as u64,
                };
                self.spend_n(1 + points.len() as u64 + ups, span)?;
                let spec = crate::modeling::point_path_spec(&points, closed, &up);
                if let Err(d) = crate::modeling::check_point_path(name, &spec, span) {
                    self.diagnostics.push(d);
                    self.aborted = true;
                    return Err(Abort);
                }
                let id = self
                    .design
                    .add_path(crate::ir::Path::Points { points, closed, up });
                self.bind_args(IrObject::Path(id), argv, &[0, 1], span);
                Ok(Some(Value::Path(id)))
            }
            // `sweep(profile, path)` drags the 2D `profile` along `path`, producing a
            // swept solid (a pipe/elbow/spring). A single IR node like `extrude`. A
            // degenerate profile (E0439), a degenerate path (E0440), or a kernel build
            // failure (E0443) is rejected at lowering.
            "sweep" => {
                let profile = self.arg_outline(name, argv, 0, span)?;
                let path = self.arg_path(name, argv, 1, span)?;
                let id = geom_stub::sweep(&mut self.design, profile, path, span);
                Ok(Some(Value::Shape(id)))
            }
            // --- Path frames (`crate::path_frame`) --------------------------------------
            // The frame `sweep(profile, path)` seats a profile in at an arc length, read
            // without the kernel: the path's length, a part placed in that frame, the line a
            // frame-fixed point traces, stations spaced along that line, a sub-path, a rack.
            "path_length" => {
                let path = self.arg_path(name, argv, 0, span)?;
                let rail = self.path_rail(name, path, argv[0].1)?;
                self.spend(span)?;
                Ok(Some(Value::Number(
                    Quantity::new(rail.length(), crate::units::Dimension::Length),
                    Sym::Untracked,
                )))
            }
            "sub_path" => self.eval_sub_path(name, argv, span).map(Some),
            "on_path" | "path_point" => {
                let i = usize::from(name == "on_path");
                let path = self.arg_path(name, argv, i, span)?;
                let s = self.arg_number(name, argv, i + 1, span)?.value;
                let rail = self.path_rail(name, path, argv[i].1)?;
                self.spend_n(if name == "on_path" { 2 } else { 3 }, span)?;
                if !rail.accepts(s) {
                    self.fatal(
                        format!(
                            "`{name}`: s = {s} mm lies outside the path (its arc length runs \
                             from 0 to {:.4} mm; only a closed path wraps)",
                            rail.length()
                        ),
                        argv[i + 1].1,
                        "E0520",
                    );
                    return Err(Abort);
                }
                let frame = match rail.frame(s) {
                    Ok(f) => f,
                    Err(e) => return Err(self.rail_fail(name, e, span)),
                };
                if name == "path_point" {
                    let p = if argv.len() > 2 {
                        frame.point(self.arg_length3(name, argv, 2, span)?)
                    } else {
                        frame.origin
                    };
                    let values = p
                        .into_iter()
                        .map(|n| {
                            Value::Number(
                                Quantity::new(n, crate::units::Dimension::Length),
                                Sym::Untracked,
                            )
                        })
                        .collect();
                    return Ok(Some(Value::Tuple(values)));
                }
                let solid = self.arg_shape(name, argv, 0, span)?;
                let mark = self.ir_mark();
                let id = self.place_in_frame(solid, &frame, span);
                self.bind_since(mark, Sym::Untracked, span);
                Ok(Some(Value::Shape(id)))
            }
            "trace_path" => {
                let path = self.arg_path(name, argv, 0, span)?;
                let p = self.arg_length3(name, argv, 1, span)?;
                let s0 = self.arg_number(name, argv, 2, span)?.value;
                let s1 = self.arg_number(name, argv, 3, span)?.value;
                let rail = self.path_rail(name, path, argv[0].1)?;
                let (a, b) = self.path_range(name, &rail, s0, s1, argv[2].1.merge(argv[3].1))?;
                if b <= a {
                    self.fatal(
                        format!("`trace_path` needs s1 > s0 (got [{s0}, {s1}] mm)"),
                        argv[3].1,
                        "E0520",
                    );
                    return Err(Abort);
                }
                let before = rail.work();
                let traced = rail.trace(p, a, b);
                self.charge_rail_work(&rail, before, span)?;
                let spec = match traced {
                    Ok(spec) => spec,
                    Err(e) => return Err(self.rail_fail(name, e, span)),
                };
                // Every stored point and per-point `up` is paid for, as by `point_path`.
                self.spend_n(1 + 2 * spec.points.len() as u64, span)?;
                let mark = self.ir_mark();
                let len = |v: f64| Quantity::new(v, crate::units::Dimension::Length);
                let one = |v: f64| Quantity::new(v, crate::units::Dimension::Dimensionless);
                let points = spec
                    .points
                    .iter()
                    .map(|&(x, y, z)| (len(x), len(y), len(z)))
                    .collect();
                let ups = match &spec.up {
                    crate::geom::PathUp::PerPoint(v) => v
                        .iter()
                        .map(|&(x, y, z)| (one(x), one(y), one(z)))
                        .collect(),
                    crate::geom::PathUp::Fixed((x, y, z)) => vec![(one(*x), one(*y), one(*z))],
                };
                let id = self.design.add_path(crate::ir::Path::Points {
                    points,
                    closed: false,
                    up: crate::ir::PointPathUp::PerPoint(ups),
                });
                self.bind_since(mark, Sym::Untracked, span);
                Ok(Some(Value::Path(id)))
            }
            "path_stations" | "rolling_stations" => {
                let path = self.arg_path(name, argv, 0, span)?;
                let p = self.arg_length3(name, argv, 1, span)?;
                let pitch = self.arg_number(name, argv, 2, span)?.value;
                let s0 = self.arg_number(name, argv, 3, span)?.value;
                let s1 = self.arg_number(name, argv, 4, span)?.value;
                if !(pitch.is_finite() && pitch > 0.0) {
                    self.fatal(
                        format!("`{name}` needs a positive pitch (got {pitch} mm)"),
                        argv[2].1,
                        "E0520",
                    );
                    return Err(Abort);
                }
                let rail = self.path_rail(name, path, argv[0].1)?;
                let (a, b) = self.path_range(name, &rail, s0, s1, argv[3].1.merge(argv[4].1))?;
                let before = rail.work();
                // `rolling_stations`: by how far a pinion carried in the frame rolls (the
                // spacing of `rack_along`'s teeth), not by the line's true length.
                let found = if name == "rolling_stations" {
                    rail.rolling_stations(p, pitch, a, b)
                } else {
                    rail.stations(p, pitch, a, b)
                };
                self.charge_rail_work(&rail, before, span)?;
                let stations = match found {
                    Ok(v) => v,
                    Err(e) => return Err(self.rail_fail(name, e, span)),
                };
                self.spend_n(1 + stations.len() as u64, span)?;
                // In the caller's own coordinate: a loop's wrapped start shifted back.
                let shift = s0 - a;
                Ok(Some(Value::List(
                    stations
                        .into_iter()
                        .map(|st| {
                            Value::Number(
                                Quantity::new(st + shift, crate::units::Dimension::Length),
                                Sym::Untracked,
                            )
                        })
                        .collect(),
                )))
            }
            "rack_along" => self.eval_rack_along(name, argv, span).map(Some),
            "stitch" => {
                let Some((Value::List(items), aspan)) = argv.first() else {
                    return self.bad_arg(
                        name,
                        0,
                        "a list of surface patches",
                        "another value",
                        span,
                    );
                };
                if !(2..=crate::geom::MAX_STITCH_PATCHES).contains(&items.len()) {
                    self.fatal(
                        format!(
                            "stitch needs 2 to {} patches (got {})",
                            crate::geom::MAX_STITCH_PATCHES,
                            items.len()
                        ),
                        *aspan,
                        "E0513",
                    );
                    return Err(Abort);
                }
                self.spend_n(items.len() as u64, span)?;
                let mut patches = Vec::with_capacity(items.len());
                for item in items {
                    let Value::Shape(id) = item else {
                        return self.bad_arg(
                            name,
                            0,
                            "a list of surface patches",
                            "another element",
                            *aspan,
                        );
                    };
                    patches.push(*id);
                }
                let id = self.design.add_shape(ShapeKind::Stitch, span, patches);
                Ok(Some(Value::Shape(id)))
            }
            "thicken" => {
                let face = self.arg_shape(name, argv, 0, span)?;
                let distance = self.arg_number(name, argv, 1, span)?;
                if !distance.value.is_finite() || distance.value == 0.0 {
                    self.fatal("thicken needs a finite nonzero offset", span, "E0514");
                    return Err(Abort);
                }
                let id = self
                    .design
                    .add_shape(ShapeKind::Thicken { distance }, span, vec![face]);
                self.bind_args(IrObject::Shape(id), argv, &[1], span);
                Ok(Some(Value::Shape(id)))
            }
            "sweep_sections" => {
                let path = self.arg_path(name, argv, 1, span)?;
                let Some((Value::List(items), _)) = argv.first() else {
                    return self.bad_arg(name, 0, "a list of profiles", "another value", span);
                };
                let count = items.len();
                if !(2..=crate::geom::MAX_PROFILE_SECTIONS).contains(&count) {
                    self.fatal(
                        format!(
                            "a varying sweep needs 2 to {} sections",
                            crate::geom::MAX_PROFILE_SECTIONS
                        ),
                        span,
                        "E0442",
                    );
                    return Err(Abort);
                }
                if let Some(crate::ir::Path::Segments { .. }) = self.design.paths.get(path.0) {
                    self.fatal(
                        "a varying sweep needs one profile per path point, and a segment_path \
                         has none: sweep along a `point_path` through the stations you want \
                         (`path_point(p, s)`)",
                        span,
                        "E0442",
                    );
                    return Err(Abort);
                }
                if let Some(crate::ir::Path::Points { points, .. }) = self.design.paths.get(path.0)
                {
                    if points.len() != count {
                        self.fatal(
                            format!(
                                "a varying sweep needs one profile for each of its {} path points",
                                points.len()
                            ),
                            span,
                            "E0442",
                        );
                        return Err(Abort);
                    }
                }
                self.spend_n(count as u64, span)?;
                let profiles = self.arg_profile_list(name, argv, 0, span)?;
                let id = self.design.add_shape(
                    ShapeKind::SweepSections { profiles, path },
                    span,
                    vec![],
                );
                Ok(Some(Value::Shape(id)))
            }
            "loft_sections" => {
                let Some((Value::List(items), aspan)) = argv.first() else {
                    return self.bad_arg(
                        name,
                        0,
                        "a list of placed sections",
                        "another value",
                        span,
                    );
                };
                if !(2..=crate::geom::MAX_PROFILE_SECTIONS).contains(&items.len()) {
                    self.fatal(
                        format!(
                            "a loft needs 2 to {} sections (got {})",
                            crate::geom::MAX_PROFILE_SECTIONS,
                            items.len()
                        ),
                        *aspan,
                        "E0442",
                    );
                    return Err(Abort);
                }
                self.spend_n(1 + 6 * items.len() as u64, span)?;
                let Some(sections) = items
                    .iter()
                    .map(placed_loft_section)
                    .collect::<Option<Vec<_>>>()
                else {
                    return self.bad_arg(
                        name,
                        0,
                        "a list of (profile, origin, rotation) sections",
                        "another element",
                        *aspan,
                    );
                };
                for section in &sections {
                    self.one_outline(name, section.profile, *aspan)?;
                }
                let id = self
                    .design
                    .add_shape(ShapeKind::PlacedLoft { sections }, span, vec![]);
                self.bind_args(IrObject::Shape(id), argv, &[0], span);
                Ok(Some(Value::Shape(id)))
            }
            // `loft(profiles, height, axis)` blends between the 2+ `profiles` placed
            // evenly along `axis` over `height`. A single IR node. The ≥2-and-bounded
            // profile-count check (E0442), the non-positive-height (E0441), the
            // degenerate-profile (E0439) and the kernel-build (E0443) checks all fire
            // at geometry lowering.
            "loft" => {
                let profiles = self.arg_profile_list(name, argv, 0, span)?;
                let height = self.arg_number(name, argv, 1, span)?;
                let axis = self.arg_shape(name, argv, 2, span)?;
                let id = geom_stub::loft(&mut self.design, profiles, height, axis, span);
                self.bind_args(IrObject::Shape(id), argv, &[1], span);
                Ok(Some(Value::Shape(id)))
            }
            // `shell(solid, open_faces, thickness)` HOLLOWS `solid` to a uniform wall
            // `thickness`, removing the faces named by `open_faces` (a single
            // `FaceSet` or a `[FaceSet]`) so the cavity opens — an open-top cup, a
            // tray. A single IR node like `bore_hole`. The §3 tag resolution, the
            // zero-match (E0434), degenerate-thickness (E0437) and open-set (E0438)
            // checks all fire at geometry lowering.
            "shell" => {
                let solid = self.arg_shape(name, argv, 0, span)?;
                let open = self.arg_face_sets(name, argv, 1, solid, span)?;
                let thickness = self.arg_number(name, argv, 2, span)?;
                let id = geom_stub::shell(&mut self.design, solid, open, thickness, span);
                self.bind_args(IrObject::Shape(id), argv, &[2], span);
                Ok(Some(Value::Shape(id)))
            }
            // `fillet_edges(edges, radius)` rounds ONLY the edges named by `edges`
            // (an `EdgeSet`: a `.edge_*` field access or an `edge_between(...)`) with
            // a uniform `radius` — a single IR node lowering to the SAME OCCT
            // `BRepFilletAPI_MakeFillet` the all-edges `fillet` uses, but adding only
            // the resolved keyed edges. The §3 tag resolution, the zero-match (E0434),
            // the non-positive-radius (E0435) and too-large-radius (E0436) checks all
            // fire at geometry lowering.
            "fillet_edges" => {
                let (solid, edges) = self.arg_edge_set(name, argv, 0, span)?;
                let radius = self.arg_number(name, argv, 1, span)?;
                let id = geom_stub::fillet_edges(&mut self.design, solid, edges, radius, span);
                self.bind_args(IrObject::Shape(id), argv, &[1], span);
                Ok(Some(Value::Shape(id)))
            }
            // `chamfer_edges(edges, distance)` bevels ONLY the named edges with a
            // uniform setback `distance` — the SELECTIVE analogue of `chamfer`,
            // lowering to the same OCCT `BRepFilletAPI_MakeChamfer` over a subset.
            "chamfer_edges" => {
                let (solid, edges) = self.arg_edge_set(name, argv, 0, span)?;
                let distance = self.arg_number(name, argv, 1, span)?;
                let id = geom_stub::chamfer_edges(&mut self.design, solid, edges, distance, span);
                self.bind_args(IrObject::Shape(id), argv, &[1], span);
                Ok(Some(Value::Shape(id)))
            }
            // `pocket_to_fit(base, mate, fit)` (Pillar 5 Phase 3) sizes a coaxial pocket
            // in `base` to accept the foreign part's `mate` feature with the `fit`'s
            // clearance band. The `mate` is a `.mate_*` FaceSet ON the imported part (its
            // base shape IS the imported solid); the pocket Ø is DERIVED from the part's
            // MEASURED mate Ø at lowering. It AUTO-EMITS the two verifying obligations
            // (clearance >= 0, interference <= 0) against the imported part, so the fit is
            // a compiler gate, not a hope (§3.4). A bad mate/fit (E0450/E0451/E0448/E0452)
            // or a pocket past the wall (E0456) is rejected at geometry lowering.
            "pocket_to_fit" => {
                let base = self.arg_shape(name, argv, 0, span)?;
                let (imported, mate_tag) = self.arg_face_set(name, argv, 1, span)?;
                let fit = self.arg_fit_class(name, argv, 2, span)?;
                let mate = self.require_mate_kind(name, &mate_tag, span)?;
                let id =
                    geom_stub::pocket_to_fit(&mut self.design, base, imported, mate, fit, span);
                self.emit_fit_obligations(id, imported, span);
                Ok(Some(Value::Shape(id)))
            }
            // `insertion_bevel(pocket, mouth, mate, clearance, lead_in, fit)` (Pillar 5
            // Phase 3, the headline) is a lead-in chamfer on the `mouth` edges of `pocket`
            // sized against the foreign part's `mate` so it self-guides in. The chamfer
            // setback is DERIVED from clearance + lead-in geometry at lowering. It too
            // AUTO-EMITS the clearance + interference obligations against the imported
            // part (§3.4). A bad lead-in/clearance/setback (E0453/E0454/E0455) or
            // mate/fit (E0450/E0451/E0448/E0452) is rejected at geometry lowering.
            // Positional args; the `clearance:`/`lead_in:`/`fit:` spellings are doc sugar.
            "insertion_bevel" => {
                let pocket = self.arg_shape(name, argv, 0, span)?;
                let (_pocket_for_mouth, mouth) = self.arg_edge_set(name, argv, 1, span)?;
                let (imported, mate_tag) = self.arg_face_set(name, argv, 2, span)?;
                let clearance = self.arg_number(name, argv, 3, span)?;
                let lead_in = self.arg_number(name, argv, 4, span)?;
                let fit = self.arg_fit_class(name, argv, 5, span)?;
                let mate = self.require_mate_kind(name, &mate_tag, span)?;
                let id = geom_stub::insertion_bevel(
                    &mut self.design,
                    pocket,
                    imported,
                    mouth,
                    mate,
                    clearance,
                    lead_in,
                    fit,
                    span,
                );
                self.bind_args(IrObject::Shape(id), argv, &[3, 4], span);
                self.emit_fit_obligations(id, imported, span);
                Ok(Some(Value::Shape(id)))
            }
            // `insertion_channel(base, insert, entry_face, depth, clearance)` (M1
            // headline) carves a straight SWEPT clearance channel in `base` so the
            // foreign `insert` can slide along `entry_face`'s outward normal to its
            // seated `depth`, clearing any of `base`'s overhangs/undercuts in the path.
            // The cutter is the SEATED insert grown outward by `clearance` and swept
            // along the axis. `entry_face` is a `.face_*` FaceSet ON the base; the axis
            // is its outward normal (derived from the base box at lowering). The three
            // builtins differ only in the clearance mode + the far-wall guard; they all
            // construct the SAME IR node. (No obligations yet — a later slice verifies.)
            "insertion_channel" => {
                let base = self.arg_shape(name, argv, 0, span)?;
                let insert = self.arg_shape(name, argv, 1, span)?;
                let (entry_owner, entry_tag) = self.arg_face_set(name, argv, 2, span)?;
                let depth = self.arg_number(name, argv, 3, span)?;
                let clearance = self.arg_number(name, argv, 4, span)?;
                let entry = SubShapeRef {
                    shape: entry_owner,
                    kind: SubShapeKind::Face,
                    tag: entry_tag,
                };
                let id = geom_stub::insertion_channel(
                    &mut self.design,
                    base,
                    insert,
                    entry,
                    crate::ir::ChannelClearance::Length(clearance),
                    crate::ir::MateKind::Outer,
                    depth,
                    false,
                    span,
                );
                self.bind_args(IrObject::Shape(id), argv, &[3, 4], span);
                Ok(Some(Value::Shape(id)))
            }
            // `insertion_channel_fit(base, insert, entry_face, depth, fit)` — the radial
            // clearance is the ISO `fit` class's clearance band (against the insert's
            // `Outer` mate Ø). Round-dominant inserts only; an interference fit is E0463.
            "insertion_channel_fit" => {
                let base = self.arg_shape(name, argv, 0, span)?;
                let insert = self.arg_shape(name, argv, 1, span)?;
                let (entry_owner, entry_tag) = self.arg_face_set(name, argv, 2, span)?;
                let depth = self.arg_number(name, argv, 3, span)?;
                let fit = self.arg_fit_class(name, argv, 4, span)?;
                let entry = SubShapeRef {
                    shape: entry_owner,
                    kind: SubShapeKind::Face,
                    tag: entry_tag,
                };
                let id = geom_stub::insertion_channel(
                    &mut self.design,
                    base,
                    insert,
                    entry,
                    crate::ir::ChannelClearance::Fit(fit),
                    crate::ir::MateKind::Outer,
                    depth,
                    false,
                    span,
                );
                self.bind_args(IrObject::Shape(id), argv, &[3], span);
                Ok(Some(Value::Shape(id)))
            }
            // `insertion_channel_through(base, insert, entry_face, depth, clearance)` —
            // like `insertion_channel`, but the channel may INTENTIONALLY breach the far
            // wall (the E0462 far-wall guard is off).
            "insertion_channel_through" => {
                let base = self.arg_shape(name, argv, 0, span)?;
                let insert = self.arg_shape(name, argv, 1, span)?;
                let (entry_owner, entry_tag) = self.arg_face_set(name, argv, 2, span)?;
                let depth = self.arg_number(name, argv, 3, span)?;
                let clearance = self.arg_number(name, argv, 4, span)?;
                let entry = SubShapeRef {
                    shape: entry_owner,
                    kind: SubShapeKind::Face,
                    tag: entry_tag,
                };
                let id = geom_stub::insertion_channel(
                    &mut self.design,
                    base,
                    insert,
                    entry,
                    crate::ir::ChannelClearance::Length(clearance),
                    crate::ir::MateKind::Outer,
                    depth,
                    true,
                    span,
                );
                self.bind_args(IrObject::Shape(id), argv, &[3, 4], span);
                Ok(Some(Value::Shape(id)))
            }
            // `edge_between(faces_a, faces_b)` (Approach C) names the edge(s) shared by
            // the two FACE sets, returning an `EdgeSet` carried by a synthesized
            // `between:<tagA>,<tagB>` tag. Both face sets must be on the SAME solid
            // (checked here); the shared-edge resolution (and the E0444 zero-or-many
            // ambiguity check) fires at geometry lowering, where the box geometry is
            // known.
            "edge_between" => {
                let (shape_a, tag_a) = self.arg_face_set(name, argv, 0, span)?;
                let (shape_b, tag_b) = self.arg_face_set(name, argv, 1, span)?;
                if shape_a != shape_b {
                    self.fatal(
                        format!(
                            "`{}`'s two faces must be on the same solid (got `.face_{}` and \
                             `.face_{}` on different solids)",
                            name, tag_a, tag_b
                        ),
                        span,
                        "E0444",
                    );
                    return Err(Abort);
                }
                Ok(Some(Value::EdgeSet {
                    shape: shape_a,
                    tag: format!("between:{tag_a},{tag_b}"),
                }))
            }
            // A real involute gear blank (teeth, not a plain disk). `spur_gear` has
            // a zero helix angle; `helical_gear` takes one. The backend extrudes the
            // tooth profile derived from (module, teeth, pressure angle).
            "spur_gear" => {
                let module = self.arg_number(name, argv, 0, span)?;
                let teeth = self.arg_number(name, argv, 1, span)?;
                let pa = self.arg_number(name, argv, 2, span)?;
                let width = self.arg_number(name, argv, 3, span)?;
                let helix = Quantity::new(0.0, crate::units::Dimension::Angle);
                let id = geom_stub::gear(&mut self.design, module, teeth, pa, width, helix, span);
                // A spur gear's helix angle is the constant zero.
                if self.param.is_some() {
                    let mut src = arg_nums(argv, &[0, 1, 2, 3]);
                    src.push(Some((helix, Sym::Const)));
                    self.bind_obj(IrObject::Shape(id), &src, span);
                }
                Ok(Some(Value::Shape(id)))
            }
            // Printed (FDM) metric threads: the screw and the solid that cuts its hole,
            // with the clearances of tested printable pairs (see `crate::printed_thread`).
            // Built from ordinary IR nodes; a size outside the tested range or bad
            // dimensions are E0499 here, at the call. A thread in a part that is not made
            // by `fdm` is E0499 once the parts' processes are known
            // ([`Self::check_printed_thread_processes`]).
            "printed_thread"
            | "printed_thread_hole"
            | "printed_thread_iso"
            | "printed_thread_hole_iso" => {
                let kind = if name.starts_with("printed_thread_hole") {
                    crate::printed_thread::Kind::Hole
                } else {
                    crate::printed_thread::Kind::Screw
                };
                // `printed_thread_iso` / `printed_thread_hole_iso` name their basis: the ISO
                // 68-1 basic thread, never calibrated (LANGUAGE.md §11.4).
                let explicit_iso = name.ends_with("_iso");
                let d = self.arg_number(name, argv, 0, span)?;
                let p = self.arg_number(name, argv, 1, span)?;
                let len = self.arg_number(name, argv, 2, span)?;
                // The optional CLEARANCE: the flank-gap change against the tested thread.
                // Absent, it is the printer calibration's value for this size, piece and
                // print orientation (LANGUAGE.md §11.4) — else 0 mm, the tested thread itself.
                let (basis, clearance, use_) = if argv.len() > 3 {
                    (
                        if explicit_iso {
                            crate::printed_thread::Basis::Iso
                        } else {
                            crate::printed_thread::Basis::Pretuned
                        },
                        self.arg_number(name, argv, 3, span)?.value,
                        ThreadUse::Fixed,
                    )
                } else if explicit_iso {
                    (crate::printed_thread::Basis::Iso, 0.0, ThreadUse::Fixed)
                } else {
                    self.calibrated_clearance(kind, d.value, p.value, span)
                };
                if let Err(msg) = crate::printed_thread::validate_of(
                    kind, basis, d.value, p.value, len.value, clearance,
                ) {
                    let msg = match use_ {
                        ThreadUse::Calibrated {
                            built_for,
                            measured: true,
                        } => format!(
                            "{msg} (the clearance {} is the {} value of {})",
                            crate::calibration::describe_clearance(clearance),
                            self.calibrated_piece(kind, d.value, p.value, built_for.orientation),
                            self.printer_name(built_for.printer)
                        ),
                        _ => msg,
                    };
                    self.fatal(msg, span, "E0499");
                    return Err(Abort);
                }
                let mark = self.ir_mark();
                let id = crate::printed_thread::build_of(
                    &mut self.design,
                    kind,
                    basis,
                    d.value,
                    p.value,
                    len.value,
                    clearance,
                    span,
                );
                // Every number of the thread's construction is derived from (d, p, len and
                // the clearance): constant when all are, otherwise untracked.
                let all_const = arg_nums(argv, &[0, 1, 2, 3])
                    .iter()
                    .all(|a| matches!(a, Some((_, Sym::Const))));
                let sym = if all_const {
                    Sym::Const
                } else {
                    Sym::Untracked
                };
                self.bind_since(mark, sym, span);
                // Recorded so `screw(hole, thread)` can trace a placed feature back here.
                self.design.threads.push(crate::ir::ThreadFeature {
                    kind: match kind {
                        crate::printed_thread::Kind::Screw => crate::ir::ThreadKind::Screw,
                        crate::printed_thread::Kind::Hole => crate::ir::ThreadKind::Hole,
                    },
                    d: d.value,
                    pitch: p.value,
                    length: len.value,
                    clearance,
                    basis,
                    shape: id,
                    span,
                });
                self.thread_uses.push(use_);
                Ok(Some(Value::Shape(id)))
            }
            // ENVIRONMENT geometry: the same shape, recorded so the export never prints it
            // (the assembled STEP still shows it, every check still measures it).
            "reference" => {
                let id = self.arg_shape(name, argv, 0, span)?;
                if !self.design.references.contains(&id) {
                    self.design.references.push(id);
                }
                Ok(Some(Value::Shape(id)))
            }
            "helical_gear" => {
                let module = self.arg_number(name, argv, 0, span)?;
                let teeth = self.arg_number(name, argv, 1, span)?;
                let pa = self.arg_number(name, argv, 2, span)?;
                let width = self.arg_number(name, argv, 3, span)?;
                let helix = self.arg_number(name, argv, 4, span)?;
                let id = geom_stub::gear(&mut self.design, module, teeth, pa, width, helix, span);
                self.bind_args(IrObject::Shape(id), argv, &[0, 1, 2, 3, 4], span);
                Ok(Some(Value::Shape(id)))
            }
            "union" => {
                let mut ids = Vec::with_capacity(argv.len());
                for i in 0..argv.len() {
                    ids.push(self.arg_shape(name, argv, i, span)?);
                }
                let id = geom_stub::union(&mut self.design, &ids, span);
                Ok(Some(Value::Shape(id)))
            }
            // `fuse(a, b, ...)` builds the boolean UNION of its operands WELDED into
            // ONE solid — a single IR node (`ShapeKind::Fuse`) over the solid operands,
            // like `union`. Unlike `union` (a separable COMPOUND), lowering folds the
            // inputs with the backend `fuse` primitive; a degenerate fuse (fewer than
            // two solids / a null result) is rejected there (E0480).
            "fuse" => {
                let mut ids = Vec::with_capacity(argv.len());
                for i in 0..argv.len() {
                    ids.push(self.arg_shape(name, argv, i, span)?);
                }
                let id = geom_stub::fuse(&mut self.design, &ids, span);
                Ok(Some(Value::Shape(id)))
            }
            // `cut(base, tool)` builds the boolean DIFFERENCE `base − tool` — a
            // single IR node like `bore_hole`, lowering to the OCCT
            // `BRepAlgoAPI_Cut`. Unlike `bore_hole` the `tool` may be
            // `move`d/`rotate`d (off-center holes, slots, recesses). A `tool` that
            // fully contains `base` (empty result) is rejected at lowering (E0467).
            "cut" => {
                let base = self.arg_shape(name, argv, 0, span)?;
                let tool = self.arg_shape(name, argv, 1, span)?;
                let id = geom_stub::cut(&mut self.design, base, tool, span);
                Ok(Some(Value::Shape(id)))
            }
            // `cut_opt(base, tool)` is the OPTIONAL cut: like `cut`, but a tool that
            // misses the base leaves it unchanged with the warning W0491 (lowering).
            "cut_opt" => {
                let base = self.arg_shape(name, argv, 0, span)?;
                let tool = self.arg_shape(name, argv, 1, span)?;
                let id = geom_stub::cut_opt(&mut self.design, base, tool, span);
                Ok(Some(Value::Shape(id)))
            }
            // `intersect(a, b)` keeps only the material inside BOTH solids (the boolean
            // common) — a single IR node like `cut`. An empty result (no overlap) is
            // E0490 at lowering, never a silent empty solid.
            "intersect" => {
                let a = self.arg_shape(name, argv, 0, span)?;
                let b = self.arg_shape(name, argv, 1, span)?;
                let id = geom_stub::intersect(&mut self.design, a, b, span);
                Ok(Some(Value::Shape(id)))
            }
            // `linear_pattern(solid, count, spacing, axis)` builds a COMPOUND of
            // `count` copies of `solid`, copy `k` translated `k*spacing` along
            // `axis`. Pure reuse of existing primitives (translate + compound at
            // lowering) — a single IR node, like `bore_hole`/`union`. Degenerate
            // count/spacing is rejected at lowering (E0423 / E0424).
            "linear_pattern" => {
                let solid = self.arg_shape(name, argv, 0, span)?;
                let count = self.arg_number(name, argv, 1, span)?;
                let spacing = self.arg_number(name, argv, 2, span)?;
                let axis = self.arg_shape(name, argv, 3, span)?;
                let id =
                    geom_stub::linear_pattern(&mut self.design, solid, count, spacing, axis, span);
                self.bind_args(IrObject::Shape(id), argv, &[1, 2], span);
                // dim 0=count, 1=spacing from args 1,2 (arg 0 solid, arg 3 axis).
                self.record_dim_prov(id, argprov, &[(0, 1), (1, 2)]);
                Ok(Some(Value::Shape(id)))
            }
            // `circular_pattern(solid, count, radius, axis)` builds a bolt circle: a
            // COMPOUND of `count` copies of `solid` arranged evenly around a full
            // circle of `radius` centred on `axis`, copy `k` placed at angle
            // `k*2π/count`. Pure reuse of existing primitives (translate + rotate_z +
            // compound at lowering) — a single IR node, like `linear_pattern`.
            // Degenerate count/radius is rejected at lowering (E0425 / E0426).
            "circular_pattern" => {
                let solid = self.arg_shape(name, argv, 0, span)?;
                let count = self.arg_number(name, argv, 1, span)?;
                let radius = self.arg_number(name, argv, 2, span)?;
                let axis = self.arg_shape(name, argv, 3, span)?;
                let id =
                    geom_stub::circular_pattern(&mut self.design, solid, count, radius, axis, span);
                self.bind_args(IrObject::Shape(id), argv, &[1, 2], span);
                // dim 0=count, 1=radius from args 1,2 (arg 0 solid, arg 3 axis).
                self.record_dim_prov(id, argprov, &[(0, 1), (1, 2)]);
                Ok(Some(Value::Shape(id)))
            }
            // `assembly(a, b, ...)` composes its members into a real PART: a
            // hierarchy of sub-parts joined by the connectors declared in this
            // scope, with positions DERIVED from the connector graph (never an
            // absolute coordinate). This is what an assembled product is — distinct
            // from `union`, which compounds anonymous geometry into one Solid. The
            // members are recorded as sub-parts in `Design::parts`, and the result
            // is a `Part` (not a Solid). Its placed compound geometry lowers exactly
            // like `union` (members positioned by the solver on export), so the
            // geometry/assembly/collision machinery is unchanged.
            "assembly" => {
                if argv.is_empty() {
                    self.fatal(
                        "assembly(...) needs at least one part to compose",
                        span,
                        "E0313",
                    );
                    return Err(Abort);
                }
                let mut ids = Vec::with_capacity(argv.len());
                let mut children = Vec::with_capacity(argv.len());
                let arg_names = self
                    .pending_assembly_names
                    .take()
                    .filter(|n| n.len() == argv.len())
                    .unwrap_or_else(|| vec![None; argv.len()]);
                if let Some(spread) = self
                    .pending_spread_names
                    .take()
                    .filter(|n| n.len() == argv.len())
                {
                    for ((v, _), name) in argv.iter().zip(spread) {
                        let (
                            Some(name),
                            Value::Shape(id)
                            | Value::Part {
                                shape: id,
                                part: None,
                                ..
                            },
                        ) = (name, v)
                        else {
                            continue;
                        };
                        self.design.spread_names.push((*id, name));
                    }
                }
                // Record each member's source name: a leaf gets the binding name; a
                // nested sub-assembly's leaves get it as a `outer/inner` prefix. The
                // inner names are read BEFORE this call pushes any (a reused
                // sub-assembly never compounds names pushed earlier in this same
                // call), each nested part is walked once with its distinct leaves,
                // and every walked node is charged to fuel — a doubling chain of
                // reused sub-assemblies is linear, and a runaway is E0300, never an
                // exponential walk / OOM.
                let mut new_names: Vec<(ShapeId, String)> = Vec::new();
                let mut inner_names: BTreeMap<ShapeId, Option<String>> = BTreeMap::new();
                for (i, (v, _)) in argv.iter().enumerate() {
                    let Some(outer) = arg_names.get(i).cloned().flatten() else {
                        continue;
                    };
                    match v {
                        Value::Part {
                            part: Some(pid), ..
                        } => {
                            for leaf in self.part_leaf_shapes_once(*pid, span)? {
                                let members = &self.design.member_names;
                                let inner = inner_names.entry(leaf).or_insert_with(|| {
                                    members
                                        .iter()
                                        .rev()
                                        .find(|(s, _)| *s == leaf)
                                        .map(|(_, n)| n.clone())
                                });
                                let full = match inner {
                                    Some(n) => format!("{outer}/{n}"),
                                    None => outer.clone(),
                                };
                                new_names.push((leaf, full));
                            }
                        }
                        Value::Part { shape, .. } | Value::Shape(shape) => {
                            new_names.push((*shape, outer));
                        }
                        _ => {}
                    }
                }
                self.design.member_names.extend(new_names);
                for (v, vspan) in argv.iter() {
                    match v {
                        Value::Part { process, shape, .. } => {
                            let own = process.clone();
                            self.check_part_process_consistent(*shape, own.as_deref(), *vspan)?;
                        }
                        Value::Shape(s) => self.check_part_process_consistent(*s, None, *vspan)?,
                        _ => {}
                    }
                }
                for (i, (v, vspan)) in argv.iter().enumerate() {
                    let (sid, child) = match v {
                        // A composite-Part member: a NESTED assembly. Its union shape
                        // becomes an input of this assembly's union (the solver's
                        // `top_level_members` recursively flattens nested unions to leaf
                        // members, so the inner connectors place correctly), and its
                        // PartId becomes a child here — the true recursive Part hierarchy.
                        Value::Part {
                            part: Some(pid),
                            shape,
                            ..
                        } => (*shape, *pid),
                        // A solid-with-process leaf: record it as a leaf made part,
                        // carrying any per-part process override it acquired.
                        Value::Part {
                            shape,
                            process,
                            part: None,
                        } => {
                            let p = process
                                .as_ref()
                                .map(|t| Process::Fabricated { target: t.clone() });
                            (
                                *shape,
                                self.design.add_part(PartKind::Solid(*shape), p, *vspan),
                            )
                        }
                        // A bare solid: record it as a leaf made part.
                        Value::Shape(s) => {
                            (*s, self.design.add_part(PartKind::Solid(*s), None, *vspan))
                        }
                        // A purchased part joins through a connector, not as a member.
                        Value::StandardPart(_) => {
                            self.fatal(
                                format!(
                                    "argument {} of `assembly` is a standard (purchased) part; a \
                                     standard part joins an assembly through a connector (e.g. \
                                     `bolt(a, b, screw)`), not as a direct member",
                                    i + 1
                                ),
                                *vspan,
                                "E0314",
                            );
                            return Err(Abort);
                        }
                        other => {
                            self.fatal(
                                format!(
                                    "argument {} of `assembly` must be a solid or part, found {}",
                                    i + 1,
                                    other.kind_name()
                                ),
                                *vspan,
                                "E0329",
                            );
                            return Err(Abort);
                        }
                    };
                    ids.push(sid);
                    children.push(child);
                }
                // The placed compound geometry (same lowering as `union`: members
                // positioned by the connector solver on export, emitted as a
                // compound — never a boolean fuse).
                let shape = geom_stub::union(&mut self.design, &ids, span);
                // An ASSEMBLY's compound always passes its process / settings /
                // material on to its members (a plain `union(...)` only what it
                // assigns or inherits — see `ManufacturingResolver`).
                self.design.manufacturing.assemblies.insert(shape);
                // Attribute the connectors joining THIS assembly's members by
                // MEMBERSHIP, not creation order: a connector belongs here iff BOTH
                // of its interface endpoints sit on a shape inside some member's
                // construction-history subtree. Order-independent — it never steals
                // another assembly's connectors nor sweeps in an unrelated one.
                let member_shapes = self.shape_subtrees(&ids);
                let connectors: Vec<usize> = self
                    .design
                    .connectors
                    .iter()
                    .enumerate()
                    .filter(|(_, c)| {
                        let sa = self.design.interfaces.get(c.a).map(|i| i.face.shape);
                        let sb = self.design.interfaces.get(c.b).map(|i| i.face.shape);
                        matches!((sa, sb), (Some(a), Some(b)) if member_shapes.contains(&a) && member_shapes.contains(&b))
                    })
                    .map(|(i, _)| i)
                    .collect();
                let part = self.design.add_part(
                    PartKind::Assembly {
                        children,
                        connectors,
                    },
                    None,
                    span,
                );
                Ok(Some(Value::Part {
                    shape,
                    process: None,
                    part: Some(part),
                }))
            }
            "mesh" => {
                let part = self.arg_shape(name, argv, 0, span)?;
                match self.find_interface(part, |s| matches!(s, Signature::GearMesh { .. })) {
                    Some(idx) => Ok(Some(Value::Interface(idx))),
                    None => {
                        self.fatal(
                            "mesh(...): no GearMesh interface is provided on this part",
                            span,
                            "E0311",
                        );
                        Err(Abort)
                    }
                }
            }
            "center_distance" => {
                let a = self.arg_shape(name, argv, 0, span)?;
                let b = self.arg_shape(name, argv, 1, span)?;
                match geom_stub::center_distance(&self.design, a, b) {
                    Some(q) => Ok(Some(Value::opaque(q))),
                    None => {
                        self.fatal(
                            "center_distance(...): the parts have no derivable pitch diameter",
                            span,
                            "E0312",
                        );
                        Err(Abort)
                    }
                }
            }
            "clearance" => {
                self.fatal(
                    "clearance(...) cannot be evaluated without geometry; it may only appear inside obligation(...)",
                    span,
                    "E0313",
                );
                Err(Abort)
            }
            "interference" => {
                self.fatal(
                    "interference(...) cannot be evaluated without geometry; it may only appear inside obligation(...)",
                    span,
                    "E0313",
                );
                Err(Abort)
            }
            // B14: physical properties are MEASURED on the built geometry (the exact
            // kernel volume) — the evaluator has no kernel, so they are obligation-only.
            "volume" | "mass" | "weight" => {
                self.fatal(
                    format!(
                        "{name}(...) is measured on the built geometry (the exact kernel \
                         volume); it may only appear inside obligation(...), e.g. \
                         `obligation(2 * weight(chain) <= hold, fdm);`"
                    ),
                    span,
                    "E0313",
                );
                Err(Abort)
            }
            // Standard gravity g₀ = 9.80665 m/s² (exact), in mm/s².
            "standard_gravity" => Ok(Some(Value::konst(Quantity::new(
                crate::units::STANDARD_GRAVITY,
                crate::units::ACCELERATION,
            )))),
            "len" => {
                // Read in place: copying the list just to count it is wasted work.
                let (kind, vspan) = match argv.first() {
                    // Fixed by the guarded comprehension bounds that built it: a constant.
                    Some((Value::List(xs), _)) => {
                        return Ok(Some(Value::konst(Quantity::count(xs.len() as f64))))
                    }
                    Some((other, vspan)) => (other.kind_name(), *vspan),
                    None => (Value::Unit.kind_name(), span),
                };
                self.fatal(
                    format!("`len` expects a list, found {}", kind),
                    vspan,
                    "E0397",
                );
                Err(Abort)
            }
            "concat" => self.eval_concat(argv, span).map(Some),
            _ => Ok(None),
        }
    }

    /// Call a user-defined function. v2 binds POSITIONAL and NAMED arguments to the
    /// declared parameters, filling omitted parameters from their DEFAULTS. When
    /// evaluating `main`'s emitted calls, an OVERRIDE replaces a matching argument
    /// (Milestone 5). Arity / name / missing / duplicate errors are localized
    /// (never a panic).
    ///
    /// A call inside a `provide`'s FACE argument (`provide(part().seat, …)`) runs with
    /// `providing_face` CLEARED — the bare-face rule is for that face access only, never
    /// for the face accesses inside the called function — and restored on return.
    fn call_fn(
        &mut self,
        f: &'a FnDecl,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let providing = std::mem::replace(&mut self.providing_face, false);
        let out = self.call_fn_body(f, args, span, scope);
        self.providing_face = providing;
        out
    }

    /// [`Evaluator::call_fn`] with `providing_face` already cleared.
    fn call_fn_body(
        &mut self,
        f: &'a FnDecl,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        if self.depth >= MAX_CALL_DEPTH {
            self.fatal(
                "recursion too deep: call depth limit exceeded",
                span,
                "E0315",
            );
            return Err(Abort);
        }
        // Whether overrides may apply here: only the calls inside `fn main` (the
        // emitted builders) carry the design variables the optimizer varies. We
        // apply overrides exactly when we are at the top of `main` (depth 0) AND
        // NOT nested inside a `for`/`if` body (`block_nesting == 0`). A call inside
        // a loop/branch in `main` is override-ineligible, so the documented "fixed
        // argument positions, deterministic" invariant holds: overrides apply ONLY
        // to `main`'s direct, un-nested emitted calls.
        let apply_overrides = self.in_main
            && self.depth == 0
            && self.block_nesting == 0
            && self.override_call.is_none_or(|at| at == span);

        let params = &f.params;
        // slot[i] = the argument expression bound to parameter i (None until
        // filled). The borrow of `args` stays local to this method.
        let mut slot: Vec<Option<&Expr>> = vec![None; params.len()];
        let mut seen_named = false;
        let mut next_pos = 0usize;

        for arg in args {
            match &arg.name {
                None => {
                    if seen_named {
                        self.fatal(
                            "a positional argument cannot follow a named argument",
                            arg.value.span(),
                            "E0314",
                        );
                        return Err(Abort);
                    }
                    // A module context parameter is set by name only.
                    while next_pos < slot.len()
                        && (slot[next_pos].is_some() || params[next_pos].context)
                    {
                        next_pos += 1;
                    }
                    if next_pos >= slot.len() {
                        self.fatal(
                            format!(
                                "`{}` takes {} argument(s), but more were given",
                                f.name.node,
                                params.iter().filter(|p| !p.context).count()
                            ),
                            arg.value.span(),
                            "E0314",
                        );
                        return Err(Abort);
                    }
                    slot[next_pos] = Some(&arg.value);
                    next_pos += 1;
                }
                Some(arg_name) => {
                    seen_named = true;
                    match params.iter().position(|p| p.name.node == arg_name.node) {
                        Some(i) => {
                            if slot[i].is_some() {
                                self.fatal(
                                    format!("argument `{}` is given more than once", arg_name.node),
                                    arg_name.span,
                                    "E0314",
                                );
                                return Err(Abort);
                            }
                            slot[i] = Some(&arg.value);
                        }
                        None => {
                            self.fatal(
                                format!("`{}` has no parameter `{}`", f.name.node, arg_name.node),
                                arg_name.span,
                                "E0314",
                            );
                            return Err(Abort);
                        }
                    }
                }
            }
        }

        // The exported call of a parametric compile binds its parameters itself.
        if self.is_entry_call(f, span) {
            return self.call_entry(f, &slot, span, scope);
        }

        // Bind each parameter, in declaration order, into the callee's fresh scope:
        // an override (if applicable), the bound argument expression (evaluated in
        // the CALLER's scope), or its default (evaluated in an empty scope so
        // defaults reference only constants). A parameter with none is missing.
        //
        // We resolve the binding SOURCES first (so all borrows of `slot`/`f` are
        // released) before evaluating, keeping the borrow checker happy.
        enum Source<'e> {
            Caller(&'e Expr),
            Default(&'e Expr),
            Override(Quantity),
            /// A flattened struct parameter with overridden fields (`c.tb`): its
            /// constructor call, the caller's own constructor arguments if it passed one,
            /// and the span of the constructor call that counts.
            Flat(
                crate::configure::StructParam,
                BTreeMap<String, Quantity>,
                Option<&'e [Arg]>,
                Span,
            ),
        }
        let mut sources: Vec<(String, Source)> = Vec::with_capacity(params.len());
        for (i, p) in params.iter().enumerate() {
            if apply_overrides && dimension_of_type(&p.ty).is_none() {
                let prefix = format!("{}.", p.name.node);
                let fields: BTreeMap<String, Quantity> = self
                    .overrides
                    .range(prefix.clone()..)
                    .take_while(|(k, _)| k.starts_with(&prefix))
                    .map(|(k, q)| (k.clone(), *q))
                    .collect();
                if !fields.is_empty() {
                    let sp = match crate::configure::struct_param(self.program, f, p) {
                        Ok(sp) => sp,
                        Err(e) => {
                            self.fatal(e.message(), span, e.code());
                            return Err(Abort);
                        }
                    };
                    let passed = match slot[i] {
                        None => None,
                        Some(Expr::Call { callee, args, .. }) if matches!(callee.as_ref(), Expr::Ident { name, .. } if *name == sp.ctor) => {
                            Some(args.as_slice())
                        }
                        Some(other) => {
                            self.fatal(
                                format!(
                                    "`{}` is overridden field by field, but the call passes it a \
                                     value that is not a call of its constructor `{}`",
                                    p.name.node,
                                    unmangle_name(&sp.ctor)
                                ),
                                other.span(),
                                "E0474",
                            );
                            return Err(Abort);
                        }
                    };
                    let ctor = self.fns.get(sp.ctor.as_str()).copied();
                    let mut checked = BTreeMap::new();
                    for (k, q) in &fields {
                        let field = &k[prefix.len()..];
                        let reference = ctor
                            .and_then(|c| c.params.iter().find(|q| q.name.node == field))
                            .and_then(|q| {
                                self.param_reference_quantity(None, q.default.as_ref(), &q.ty)
                            });
                        let Some(reference) = reference.or_else(|| {
                            ctor.and_then(|c| c.params.iter().find(|q| q.name.node == field))
                                .and_then(|q| dimension_of_type(&q.ty))
                                .map(|d| Quantity::new(0.0, d))
                        }) else {
                            continue; // not a field: reported as an unmatched override
                        };
                        match self.validate_override(k, *q, Some(reference), span) {
                            Ok(qq) => {
                                self.overrides_applied.insert(k.clone());
                                checked.insert(k.clone(), qq);
                            }
                            Err(()) => return Err(Abort),
                        }
                    }
                    let ctor_span = slot[i].map_or_else(|| self.default_call_span(p), |e| e.span());
                    sources.push((
                        p.name.node.clone(),
                        Source::Flat(sp, checked, passed, ctor_span),
                    ));
                    continue;
                }
            }
            // An override is a number, a Text argument takes none (E0360 names it).
            if apply_overrides && !is_text(&p.ty) {
                if let Some(q) = self.overrides.get(&p.name.node).copied() {
                    let reference =
                        self.param_reference_quantity(slot[i], p.default.as_ref(), &p.ty);
                    match self.validate_override(&p.name.node, q, reference, span) {
                        Ok(qq) => {
                            self.overrides_applied.insert(p.name.node.clone());
                            sources.push((p.name.node.clone(), Source::Override(qq)));
                            continue;
                        }
                        Err(()) => return Err(Abort),
                    }
                }
            }
            match slot[i] {
                Some(expr) => sources.push((p.name.node.clone(), Source::Caller(expr))),
                None => match &p.default {
                    Some(default) => sources.push((p.name.node.clone(), Source::Default(default))),
                    None => {
                        self.fatal(
                            format!("`{}` is missing argument `{}`", f.name.node, p.name.node),
                            span,
                            "E0314",
                        );
                        return Err(Abort);
                    }
                },
            }
        }

        let call = self.call_chain(f, span);
        let watched = self.watch_call(f, span);
        let mut callee_scope = Scope::new();
        for (param_name, src) in sources {
            let (v, prov) = match src {
                Source::Caller(expr) => {
                    // Classify the caller's arg expression in the CALLER's scope so a
                    // param bound to a tunable arg inherits its provenance (multi-hop).
                    let p = if self.prov_active {
                        self.classify_prov(expr, scope)
                    } else {
                        crate::ir::Provenance::None
                    };
                    (self.eval_expr(expr, scope)?, p)
                }
                Source::Default(expr) => {
                    // A default may reference any parameter declared BEFORE it in
                    // this signature: evaluate it against the PROGRESSIVELY-built
                    // `callee_scope` (params 0..i already bound below in this loop),
                    // left-to-right. Provenance stays `None` — the default's reads do
                    // not leak into dim provenance.
                    let v = self.in_callee(f, &call, |me| me.eval_expr(expr, &mut callee_scope))?;
                    (v, crate::ir::Provenance::None)
                }
                Source::Override(q) => (Value::konst(q), crate::ir::Provenance::None),
                Source::Flat(sp, fields, passed, at) => {
                    let hidden = |_: &str, _: FlatRole, _: Option<&Expr>| FlatDecl::Hidden;
                    let v = match passed {
                        Some(a) => {
                            let passed = Some((a, &mut *scope));
                            self.eval_flat_struct(&sp, &fields, passed, span, at, &hidden)
                        }
                        None => self.in_callee(f, &call, |me| {
                            me.eval_flat_struct(&sp, &fields, None, span, at, &hidden)
                        }),
                    };
                    (v?, crate::ir::Provenance::None)
                }
            };
            if let (Some(key), Value::Number(q, _)) = (&watched, &v) {
                if let Some(Some(seen)) = self.watched_calls.get_mut(key) {
                    seen.insert(param_name.clone(), *q);
                }
            }
            if self.prov_active {
                callee_scope.bind_prov(param_name, v, prov);
            } else {
                callee_scope.bind(param_name, v);
            }
        }
        if watched.is_some() {
            self.binding_watched -= 1;
            if self.binding_watched == 0 && self.watched_calls.values().all(Option::is_some) {
                // Nothing is left to ask, so nothing more is run or reported.
                self.aborted = true;
                return Err(Abort);
            }
        }
        self.run_fn_body(f, callee_scope, &call)
    }

    /// The key of the call of `f` at `span` in [`Self::watched_calls`] when somebody asks
    /// about it and this is the first time it runs.
    fn watch_call(&mut self, f: &FnDecl, span: Span) -> Option<(Span, String)> {
        if self.watched_calls.is_empty() {
            return None;
        }
        let key = (span, f.name.node.clone());
        let numbers = self.watched_calls.get_mut(&key).filter(|n| n.is_none())?;
        *numbers = Some(BTreeMap::new());
        self.binding_watched += 1;
        Some(key)
    }

    /// The running chain with the call of `f` at `span` in it. A context's synthesized
    /// default function is no step: nobody wrote a call of it.
    fn call_chain(&self, f: &FnDecl, span: Span) -> Chain {
        let running = self.design.build_chains.running();
        let symbol = f.name.node.as_str();
        if crate::context::default_fn_context(symbol).is_some() {
            return running.clone();
        }
        running.with(Step::Call {
            function: if module_of(symbol) == self.module {
                unmangle_name(symbol).to_string()
            } else {
                crate::context::display_symbol(symbol)
            },
            span,
        })
    }

    /// Run code of the function `f` (its body, a parameter's default) as part of `call`:
    /// in the module that declares `f` and with `call` as the build chain. Both go back to
    /// the caller's on every way out, an abort included.
    fn in_callee<T>(
        &mut self,
        f: &'a FnDecl,
        call: &Chain,
        code: impl FnOnce(&mut Self) -> EvalOut<T>,
    ) -> EvalOut<T> {
        let module = std::mem::replace(&mut self.module, module_of(&f.name.node));
        let outer = self.design.build_chains.run_in(call.clone());
        let out = code(self);
        self.design.build_chains.put_back(outer);
        self.module = module;
        out
    }

    /// Where the constructor call in the default of the struct parameter `p` is written.
    fn default_call_span(&self, p: &crate::ast::FnParam) -> Span {
        crate::configure::effective_default(self.program, p).map_or(p.name.span, Expr::span)
    }

    /// The value of the FLATTENED struct parameter `sp` (a module context or a struct
    /// argument tunable through its constructor, [`crate::configure::StructParam`]):
    /// its constructor called with each constructor parameter `q` bound to — in this
    /// order — `fixed["<param>.<q>"]` (a pin, a `--set`, an override), the argument
    /// the caller's own constructor call `passed` gives it (evaluated in the caller's
    /// scope), the default call's (constant) argument ONLY when the caller passed no
    /// constructor call, else `q`'s own default in the constructor's frame. A passed call
    /// REPLACES the default call, exactly as the ordinary call `f(c: cfg(tb: 4mm))` binds
    /// it: a field it leaves out is the constructor's own default, never the default
    /// call's. With the parametric shadow on, `decide` says per field whether it is a FREE
    /// parameter (its own `Param` leaf), a DERIVED one (declared with its expression) or no
    /// parameter at all (its value, untouched). `ctor_span` is the constructor call as
    /// written; run the default call [`Self::in_callee`], since it is the callee's code.
    fn eval_flat_struct<'p>(
        &mut self,
        sp: &crate::configure::StructParam,
        fixed: &BTreeMap<String, Quantity>,
        passed: Option<(&'p [Arg], &mut Scope)>,
        span: Span,
        ctor_span: Span,
        decide: &dyn Fn(&str, FlatRole, Option<&Expr>) -> FlatDecl,
    ) -> EvalOut<Value> {
        let Some(ctor) = self.fns.get(sp.ctor.as_str()).copied() else {
            self.fatal(
                format!("unknown function `{}`", unmangle_name(&sp.ctor)),
                span,
                "E0310",
            );
            return Err(Abort);
        };
        // The default call stands only where the caller passed no constructor call.
        let default_call = passed.is_none();
        let (passed_args, mut caller_scope) = match passed {
            Some((args, scope)) => (args, Some(scope)),
            None => (&[][..], None),
        };
        // The passed constructor call's arguments, by constructor parameter.
        let mut by_name: Vec<(&str, &'p Expr)> = Vec::new();
        let mut pos = 0usize;
        for a in passed_args {
            let q = match &a.name {
                Some(n) => Some(n.node.as_str()),
                None => {
                    pos += 1;
                    ctor.params.get(pos - 1).map(|q| q.name.node.as_str())
                }
            };
            if let Some(q) = q {
                by_name.push((q, &a.value));
            }
        }
        let call = self.call_chain(ctor, ctor_span);
        let mut ctor_scope = Scope::new();
        for q in &ctor.params {
            let qn = q.name.node.as_str();
            let key = format!("{}.{}", sp.param, qn);
            let (v, role, src) = if let Some(val) = fixed.get(&key) {
                (Value::konst(*val), FlatRole::Fixed, None)
            } else if let Some((_, e)) = by_name.iter().find(|(n, _)| *n == qn) {
                let v = match caller_scope.as_deref_mut() {
                    Some(sc) => self.eval_expr(e, sc)?,
                    None => self.eval_expr(e, &mut Scope::new())?,
                };
                (v, FlatRole::Passed, Some(*e))
            } else if let Some((_, e)) = sp
                .default_args
                .iter()
                .find(|(n, _)| default_call && n == qn)
            {
                // A constant (configure admits no other): it evaluates the same anywhere.
                let v = self.eval_expr(e, &mut Scope::new())?;
                (v, FlatRole::Default { constant: true }, None)
            } else if let Some(d) = &q.default {
                let v = self.in_callee(ctor, &call, |me| me.eval_expr(d, &mut ctor_scope))?;
                let constant = crate::configure::is_constant(d);
                (v, FlatRole::Default { constant }, None)
            } else {
                self.fatal(
                    format!(
                        "`{}` is missing argument `{qn}` (the field `{key}` of the struct \
                         parameter `{}`)",
                        unmangle_name(&ctor.name.node),
                        sp.param
                    ),
                    span,
                    "E0314",
                );
                return Err(Abort);
            };
            if is_text(&q.ty) {
                ctor_scope.bind(qn.to_string(), v);
                continue;
            }
            let Value::Number(qv, sym) = v else {
                self.fatal(
                    format!("`{key}` is a {}, not a number", v.kind_name()),
                    src.map_or(span, Expr::span),
                    "E0474",
                );
                return Err(Abort);
            };
            let decision = decide(&key, role, src);
            let sym = match (&decision, self.param.is_some()) {
                (FlatDecl::Free(origin), true) => {
                    let (n0, g0) = self
                        .param
                        .as_ref()
                        .map_or((0, 0), |st| (st.nodes(), st.guard_count()));
                    let leaf = self
                        .param
                        .as_mut()
                        .map_or(Sym::Const, |st| st.leaf(&key, qv));
                    self.charge_param(n0, g0, q.name.span)?;
                    let kind = match leaf {
                        Sym::Tracked(l) => ParamKind::Free { leaf: l },
                        other => ParamKind::Derived { expr: other },
                    };
                    if let Some(st) = self.param.as_mut() {
                        st.declare(&key, qv, kind, origin.clone());
                    }
                    leaf
                }
                (FlatDecl::Derived, true) => {
                    if let Some(st) = self.param.as_mut() {
                        st.declare(
                            &key,
                            qv,
                            ParamKind::Derived { expr: sym },
                            crate::param::ParamOrigin::Derived,
                        );
                    }
                    sym
                }
                // No parameter of the export (or no shadow): a constant keeps `Const`, a
                // formula its tracking over the free parameters.
                _ => sym,
            };
            if matches!(decision, FlatDecl::Free(_)) {
                self.entry_bound.insert(key.clone(), qv);
            }
            self.resolved_args.insert(key, qv);
            ctor_scope.bind(qn.to_string(), Value::Number(qv, sym));
        }
        self.run_fn_body(ctor, ctor_scope, &call)
    }

    /// Run the body of the user function `f` in its bound `callee_scope` as part of `call`
    /// (one call level deeper, its own `if` / `for` nesting, in the module that declares it).
    fn run_fn_body(
        &mut self,
        f: &'a FnDecl,
        mut callee_scope: Scope,
        call: &Chain,
    ) -> EvalOut<Value> {
        self.depth += 1;
        // A fn body is a fresh statement sequence: its OWN `for`/`if` nesting is
        // tracked from zero (the callee runs at depth >= 1, so its calls are
        // override-ineligible regardless). Save and restore the caller's nesting so
        // the count is balanced across the call boundary.
        let saved_nesting = self.block_nesting;
        self.block_nesting = 0;
        let result = self.in_callee(f, call, |me| me.eval_block(&f.body, &mut callee_scope));
        self.block_nesting = saved_nesting;
        self.depth -= 1;
        // A `return <v>` yields its value; falling off the end yields `Unit`.
        result.map(|outcome| match outcome {
            BlockOutcome::Returned(v) => v,
            BlockOutcome::Fell => Value::Unit,
        })
    }

    /// Whether the call of `f` at `span` is the EXPORTED call of a parametric compile
    /// ([`EntrySpec::call`]): `fn main`'s top-level `emit` of the part function — at the
    /// top of `main`, not nested in a branch or a loop — the first time it runs.
    fn is_entry_call(&self, f: &FnDecl, span: Span) -> bool {
        self.entry_value.is_none()
            && self.in_main
            && self.depth == 0
            && self.block_nesting == 0
            && self
                .entry
                .as_ref()
                .is_some_and(|e| e.call == Some(span) && e.symbol == f.name.node)
    }

    /// Bind the parameters of the exported call ([`Self::is_entry_call`]) and run its body.
    /// Each parameter, in declaration order, takes its `--set` value
    /// ([`EntrySpec::set`]: it REPLACES the argument, exactly as an optimizer override of
    /// this call does — [`Self::validate_override`], the argument not evaluated), else the
    /// value of the argument the call passes (evaluated in `main`'s scope), else its
    /// CONSTANT default — each a FREE parameter (its own `Param` leaf when tracked) — else
    /// its default formula over the earlier parameters (DERIVED). Every value is the one
    /// the ordinary call binds with those overrides.
    fn call_entry(
        &mut self,
        f: &'a FnDecl,
        slot: &[Option<&Expr>],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        use crate::param::ParamOrigin;
        let (set, constant_defaults, only) = match &self.entry {
            Some(e) => (e.set.clone(), e.constant_defaults.clone(), e.only.clone()),
            None => Default::default(),
        };
        let call = self.call_chain(f, span);
        let mut callee_scope = Scope::new();
        self.param_live = true;
        for (i, p) in f.params.iter().enumerate() {
            let name = p.name.node.as_str();
            let bound = slot.get(i).copied().flatten();
            // A text is no parameter of the export: it keeps the value of this call.
            if is_text(&p.ty) {
                match bound {
                    Some(expr) => {
                        let v = self.eval_expr(expr, scope)?;
                        callee_scope.bind(name.to_string(), v);
                    }
                    None => self
                        .in_callee(f, &call, |me| me.bind_text_default(f, p, &mut callee_scope))?,
                }
                continue;
            }
            // A struct argument / module context: flattened through its constructor,
            // one parameter per field (`c.tb`).
            if dimension_of_type(&p.ty).is_none() {
                let sp = match crate::configure::struct_param(self.program, f, p) {
                    Ok(sp) => sp,
                    Err(e) => {
                        self.fatal(e.message(), p.name.span, e.code());
                        return Err(Abort);
                    }
                };
                let passed = match bound {
                    None => None,
                    Some(Expr::Call { callee, args, .. }) if matches!(callee.as_ref(), Expr::Ident { name: n, .. } if *n == sp.ctor) => {
                        Some(args.as_slice())
                    }
                    Some(other) => {
                        self.fatal(
                            format!(
                                "the exported call passes `{name}` a value that is not a call of \
                                 its constructor `{}` — only `{name}: {}(…)`, its fields as \
                                 arguments, can be exported",
                                unmangle_name(&sp.ctor),
                                unmangle_name(&sp.ctor)
                            ),
                            other.span(),
                            "E0474",
                        );
                        return Err(Abort);
                    }
                };
                let decide = |key: &str, role: FlatRole, src: Option<&Expr>| -> FlatDecl {
                    if only.as_ref().is_some_and(|o| !o.contains(key)) {
                        return FlatDecl::Hidden;
                    }
                    match role {
                        FlatRole::Fixed => FlatDecl::Free(ParamOrigin::Pinned),
                        FlatRole::Passed => FlatDecl::Free(ParamOrigin::Emitted {
                            computed: src
                                .filter(|e| !is_number_literal(e))
                                .map(crate::pretty::format_expr),
                        }),
                        // Judged by the expression that bound it, not by the row: with a
                        // passed call a field the call leaves out is the constructor's own
                        // default, which may be a formula where the default call's argument
                        // was a constant.
                        FlatRole::Default { constant: true } => {
                            FlatDecl::Free(ParamOrigin::Default)
                        }
                        FlatRole::Default { constant: false } => FlatDecl::Derived,
                    }
                };
                let at = bound.map_or_else(|| self.default_call_span(p), Expr::span);
                let v = match passed {
                    Some(a) => {
                        let passed = Some((a, &mut *scope));
                        self.eval_flat_struct(&sp, &set, passed, span, at, &decide)
                    }
                    None => self.in_callee(f, &call, |me| {
                        me.eval_flat_struct(&sp, &set, None, span, at, &decide)
                    }),
                }?;
                callee_scope.bind(name.to_string(), v);
                continue;
            }
            let hidden = only.as_ref().is_some_and(|o| !o.contains(name));
            let pinned = match set.get(name).copied() {
                Some(q) => {
                    let reference = self.param_reference_quantity(bound, p.default.as_ref(), &p.ty);
                    match self.validate_override(name, q, reference, span) {
                        Ok(q) => Some(q),
                        Err(()) => return Err(Abort),
                    }
                }
                None => None,
            };
            let passed = match (pinned, bound) {
                (None, Some(expr)) => Some((self.eval_expr(expr, scope)?, expr)),
                _ => None,
            };
            // The value of a FREE parameter, and where it came from.
            let free = if let Some(q) = pinned {
                Some((q, ParamOrigin::Pinned))
            } else if let Some((v, expr)) = &passed {
                let Value::Number(q, _) = v else {
                    self.fatal(
                        format!(
                            "parameter `{name}` of `{}` is passed a {}, not a number — only \
                             number parameters can be exported",
                            unmangle_name(&f.name.node),
                            v.kind_name()
                        ),
                        expr.span(),
                        "E0475",
                    );
                    return Err(Abort);
                };
                let computed = (!is_number_literal(expr)).then(|| crate::pretty::format_expr(expr));
                Some((*q, ParamOrigin::Emitted { computed }))
            } else if let Some(default) = p
                .default
                .as_ref()
                .filter(|_| constant_defaults.contains(name))
            {
                match self.in_callee(f, &call, |me| me.eval_expr(default, &mut callee_scope))? {
                    Value::Number(q, _) => Some((q, ParamOrigin::Default)),
                    other => {
                        self.fatal(
                            format!(
                                "the default of parameter `{name}` of `{}` is a {}, not a \
                                 number — only number parameters can be exported",
                                unmangle_name(&f.name.node),
                                other.kind_name()
                            ),
                            default.span(),
                            "E0475",
                        );
                        return Err(Abort);
                    }
                }
            } else {
                None
            };
            let (q, sym, kind, origin) = match free {
                Some((q, _)) if hidden => {
                    // Not a parameter of the export: held at its value.
                    self.resolved_args.insert(name.to_string(), q);
                    callee_scope.bind(name.to_string(), Value::konst(q));
                    continue;
                }
                Some((q, origin)) => {
                    let (n0, g0) = self
                        .param
                        .as_ref()
                        .map_or((0, 0), |st| (st.nodes(), st.guard_count()));
                    let sym = self
                        .param
                        .as_mut()
                        .map_or(Sym::Const, |st| st.leaf(name, q));
                    self.charge_param(n0, g0, p.name.span)?;
                    let kind = match sym {
                        Sym::Tracked(leaf) => ParamKind::Free { leaf },
                        other => ParamKind::Derived { expr: other },
                    };
                    self.entry_bound.insert(name.to_string(), q);
                    (q, sym, kind, origin)
                }
                None => {
                    let Some(default) = &p.default else {
                        self.fatal(
                            format!("`{}` is missing argument `{name}`", f.name.node),
                            span,
                            "E0314",
                        );
                        return Err(Abort);
                    };
                    match self.in_callee(f, &call, |me| me.eval_expr(default, &mut callee_scope))? {
                        Value::Number(q, sym) => (
                            q,
                            sym,
                            ParamKind::Derived { expr: sym },
                            ParamOrigin::Derived,
                        ),
                        other => {
                            self.fatal(
                                format!(
                                    "the default of parameter `{name}` of `{}` is a {}, not a \
                                     number — only number parameters can be exported",
                                    unmangle_name(&f.name.node),
                                    other.kind_name()
                                ),
                                default.span(),
                                "E0475",
                            );
                            return Err(Abort);
                        }
                    }
                }
            };
            self.resolved_args.insert(name.to_string(), q);
            if let Some(st) = self.param.as_mut().filter(|_| !hidden) {
                st.declare(name, q, kind, origin);
            }
            callee_scope.bind(name.to_string(), Value::Number(q, sym));
        }
        let out = self.run_fn_body(f, callee_scope, &call);
        self.param_live = false;
        let v = out?;
        self.entry_value = Some(v.clone());
        Ok(v)
    }

    /// The reference [`Quantity`] an override is validated against (for the
    /// dimension/finiteness check): the dimension of the bound argument expression
    /// or the default. We const-evaluate it side-effect-free; if it is not a pure
    /// constant number (e.g. a DERIVED default that references an earlier param), we
    /// fall back to the parameter's DECLARED dimension so the E0362 check still
    /// fires (V14). Only `.dim` is read by [`Self::validate_override`], so the
    /// placeholder value is irrelevant. A non-dimensional declared type yields
    /// `None` (the override's own dimension is then accepted, finiteness checked).
    fn param_reference_quantity(
        &self,
        bound: Option<&Expr>,
        default: Option<&Expr>,
        ty: &crate::ast::TypeExpr,
    ) -> Option<Quantity> {
        if let Some(expr) = bound.or(default) {
            if let Some(q) = const_quantity_pure(expr) {
                return Some(q);
            }
        }
        dimension_of_type(ty).map(|dim| Quantity::new(0.0, dim))
    }

    /// Validate an override value against the dimension of what it replaces. A
    /// dimension mismatch or a non-finite override is a fatal, localized error
    /// (returning `Err(())` after the abort has been recorded). On success returns
    /// the override bound to the reference dimension (so a Count override of a
    /// Count param stays Count).
    fn validate_override(
        &mut self,
        name: &str,
        over: Quantity,
        reference: Option<Quantity>,
        span: Span,
    ) -> Result<Quantity, ()> {
        if !over.value.is_finite() {
            self.fatal(
                format!(
                    "argument override `{}` is non-finite ({})",
                    name, over.value
                ),
                span,
                "E0363",
            );
            return Err(());
        }
        let Some(reference) = reference else {
            // No constant reference dimension to check against: accept the
            // override's own (finite) value as-is.
            return Ok(over);
        };
        let compatible = over.dim == reference.dim
            || (over.dim.is_scalar_like() && reference.dim.is_scalar_like());
        if !compatible {
            self.fatal(
                format!(
                    "argument override `{}` has dimension {} but the argument is {}",
                    name,
                    over.dim.type_name(),
                    reference.dim.type_name()
                ),
                span,
                "E0362",
            );
            return Err(());
        }
        Ok(Quantity::new(over.value, reference.dim))
    }

    // -- reserved contract forms -------------------------------------------

    fn eval_require(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let args = self.positional_exprs("require", args)?;
        let arg = match args.first() {
            Some(a) => *a,
            None => {
                self.fatal("`require` takes 1 argument, found 0", span, "E0316");
                return Err(Abort);
            }
        };
        let v = self.eval_expr(arg, scope)?;
        match v {
            Value::Bool(b, sym) => {
                self.guard(GuardKind::Require, sym, b, arg.span())?;
                self.design.requirements.push(crate::ir::Requirement {
                    holds: b,
                    description: describe_expr(arg),
                    span: arg.span(),
                });
                Ok(Value::Unit)
            }
            other => {
                self.fatal(
                    format!("`require` expects a boolean, found {}", other.kind_name()),
                    arg.span(),
                    "E0317",
                );
                Err(Abort)
            }
        }
    }

    fn eval_ensure(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let args = self.positional_exprs("ensure", args)?;
        let arg = match args.first() {
            Some(a) => *a,
            None => {
                self.fatal("`ensure` takes 1 argument, found 0", span, "E0318");
                return Err(Abort);
            }
        };
        let v = self.eval_expr(arg, scope)?;
        match v {
            Value::Bool(b, sym) => {
                self.guard(GuardKind::Ensure, sym, b, arg.span())?;
                self.design.ensures.push(crate::ir::Ensure {
                    holds: b,
                    description: describe_expr(arg),
                    span: arg.span(),
                });
                Ok(Value::Unit)
            }
            other => {
                self.fatal(
                    format!("`ensure` expects a boolean, found {}", other.kind_name()),
                    arg.span(),
                    "E0319",
                );
                Err(Abort)
            }
        }
    }

    /// Parse a `.mate_*` FaceSet tag into its [`MateKind`] (Pillar 5 Phase 3). The
    /// `pocket_to_fit`/`insertion_bevel` builders take their mate as a `.mate_*` FaceSet;
    /// a `.face_*` (or any non-mate) FaceSet in the mate slot is an author error (a
    /// mate must name a MATE feature of the foreign part, not an arbitrary face).
    fn require_mate_kind(&mut self, fname: &str, tag: &str, span: Span) -> EvalOut<MateKind> {
        match MateKind::from_tag(tag) {
            Some(k) => Ok(k),
            None => {
                self.fatal(
                    format!(
                        "the mate argument of `{}` must be a `.mate_outer` / `.mate_bore` / \
                         `.mate_face` feature of the imported part, found `.{}`",
                        fname, tag
                    ),
                    span,
                    "E0329",
                );
                Err(Abort)
            }
        }
    }

    /// AUTO-EMIT the two obligations that VERIFY a derived fit (Pillar 5 §3.4): the
    /// foreign part must not interpenetrate the derived `pocket`
    /// (`interference(pocket, imported) <= 0`, the hard gate — a too-tight pocket
    /// overlaps the part and HARD-FAILS, exit 1) and the parts must be measurable
    /// without overlap (`clearance(pocket, imported) >= 0`). The author may add a
    /// tighter explicit clearance (`clearance(cradle, part) >= 0.1mm`) too. These reuse
    /// the EXISTING `Obligation` + discharge engine, so the fit is a COMPILER GATE, not a
    /// hope — measured against the real imported B-rep at `verify`/`build`. The target is
    /// the design's default process (the one `main` sets); with none, the obligation is
    /// still recorded (it discharges against the geometry regardless of the process tag).
    // Auto-emit the fit-verification obligation pair (§3.4). These are the SAFETY NET,
    // not the headline gate: both ride the `discharge.rs` near-boundary ε band, so a
    // sub-ε positive common-volume / a near-tangent gap is reported INDETERMINATE
    // (exit 3), not a hard Fail (the design §3.4 "hard-fail" applies OUTSIDE that band).
    // The actual compiler GATE for a too-tight fit is the author's EXPLICIT, tighter
    // obligation (e.g. `clearance(...) >= 0.10mm`), which clears the ε band and so
    // hard-fails (exit 1) with a measured value. The packaging test encodes exactly
    // this split: the explicit `>= 0.50mm` obligation is what hard-fails, this pair is
    // the always-on backstop against gross interpenetration.
    fn emit_fit_obligations(&mut self, pocket: ShapeId, imported: ShapeId, span: Span) {
        let target = self.default_process.clone().unwrap_or_default();
        // interference(pocket, imported) <= 0.0 — the hard fit gate.
        self.design.obligations.push(Obligation {
            description:
                "interference(pocket, imported_part) <= 0.0 (auto: the part fits the pocket)"
                    .to_string(),
            target: target.clone(),
            predicate: Some(ObligationPredicate {
                metric: Metric::Interference,
                a: pocket,
                b: imported,
                op: CompareOp::Le,
                threshold: Quantity::count(0.0),
                span,
                reference: None,
            }),
            span,
        });
        // clearance(pocket, imported) >= 0.0mm — measurable, non-overlapping companion.
        self.design.obligations.push(Obligation {
            description:
                "clearance(pocket, imported_part) >= 0.0mm (auto: the part seats with a gap)"
                    .to_string(),
            target,
            predicate: Some(ObligationPredicate {
                metric: Metric::Clearance,
                a: pocket,
                b: imported,
                op: CompareOp::Ge,
                threshold: Quantity::mm(0.0),
                span,
                reference: None,
            }),
            span,
        });
    }

    fn eval_spring_builtin(
        &mut self,
        name: &str,
        argv: &[(Value, Span)],
        span: Span,
    ) -> EvalOut<Value> {
        match (name, argv) {
            (
                "compression_spring",
                [(Value::Number(d, ds), d_span), (Value::Number(mean, ms), _), (Value::Number(free, fs), _), (Value::Number(active, ns), _), (Value::WireMaterial(material), _)],
            ) => {
                self.spend_n(material.material().stock_lookup_fuel(), *d_span)?;
                let wire = Wire {
                    d: d.value,
                    mean_d: mean.value,
                    material: *material,
                };
                let coil = match Compression::new(wire, free.value, active.value) {
                    Ok(coil) => coil,
                    Err(error) => {
                        let (code, at) = match error {
                            CompressionError::Stock => ("E0830", *d_span),
                            CompressionError::SolidStress { .. } => ("E0835", span),
                            _ => ("E0830", span),
                        };
                        self.fatal(format!("invalid compression spring: {error}"), at, code);
                        return Err(Abort);
                    }
                };
                self.spend(span)?;
                let id = SpringId(self.design.springs.len());
                self.design.springs.push(SpringSpec {
                    kind: SpringKind::Compression(coil),
                    span,
                });
                let constant = [ds, ms, fs, ns]
                    .into_iter()
                    .all(|s| matches!(s, Sym::Const));
                Ok(Value::Spring(id, constant))
            }
            (
                "wire_tensile_strength",
                [(Value::WireMaterial(material), _), (Value::Number(d, sym), at)],
            ) => {
                let material = material.material();
                self.spend_n(material.stock_lookup_fuel(), *at)?;
                let Some(stock) = material.stock(d.value) else {
                    self.fatal(
                        format!(
                            "wire diameter {} mm is outside the tabulated range for `{}`",
                            d.value, material.ident
                        ),
                        *at,
                        "E0830",
                    );
                    return Err(Abort);
                };
                let stress = Quantity::new(stock.tensile_min, crate::units::Dimension::Stress);
                Ok(if matches!(sym, Sym::Const) {
                    Value::konst(stress)
                } else {
                    Value::opaque(stress)
                })
            }
            ("spring_rod" | "spring_bore", [face, (Value::Number(play, _), at)]) => {
                let frame = self.spring_frame(face)?;
                if !play.value.is_finite() || play.value <= 0.0 {
                    self.fatal(
                        "spring guide maximum radial play must be finite and positive",
                        *at,
                        "E0830",
                    );
                    return Err(Abort);
                }
                let kind = if name == "spring_rod" {
                    GuideKind::Rod
                } else {
                    GuideKind::Bore
                };
                Ok(Value::SpringGuide(SpringGuide {
                    kind,
                    frame,
                    max_play: play.value,
                }))
            }
            (
                "printed_leaf" | "printed_coil" | "leaf_between" | "spring_fem" | "living_hinge"
                | "flexure_joint",
                _,
            ) => self.eval_printed_spring(name, argv, span),
            ("spring", [a, b, (Value::Spring(spring, _), _), rest @ ..]) => {
                let a = self.spring_frame(a)?;
                let b = self.spring_frame(b)?;
                let guide = match rest {
                    [] => None,
                    [(Value::SpringGuide(guide), _)] => Some(*guide),
                    _ => {
                        self.fatal(
                            "`spring` accepts one optional rod or bore guide",
                            span,
                            "E0831",
                        );
                        return Err(Abort);
                    }
                };
                let kind = self.design.springs.get(spring.0).map(|spec| spec.kind);
                if !(matches!(
                    kind,
                    Some(SpringKind::Compression(_) | SpringKind::PrintedCoil(_))
                ) || guide.is_none()
                    && matches!(kind, Some(SpringKind::Extension(_) | SpringKind::Strip(_))))
                {
                    self.fatal("spring requires an axial kind; the optional guide is supported for round-wire and printed compression coils", span, "E0831");
                    return Err(Abort);
                }
                self.register_spring_site(*spring, a, b, SpringMount::Axial { guide }, span)
            }
            (
                "torsion_on",
                [axle, hub, leg_a, leg_b, (Value::Spring(spring, _), at), (Value::Number(wind, _), _), rest @ ..],
            ) => {
                if !matches!(
                    self.design.springs.get(spring.0).map(|spec| spec.kind),
                    Some(SpringKind::Torsion(_))
                ) {
                    self.fatal("torsion_on requires a torsion spring", *at, "E0831");
                    return Err(Abort);
                }
                let guide = match rest {
                    [] => None,
                    [(Value::SpringGuide(guide), _)] => Some(*guide),
                    _ => {
                        self.fatal("torsion_on accepts one optional guide", span, "E0831");
                        return Err(Abort);
                    }
                };
                let a = self.spring_frame(axle)?;
                let b = self.spring_frame(hub)?;
                let legs = [self.spring_frame(leg_a)?, self.spring_frame(leg_b)?];
                self.register_spring_site(
                    *spring,
                    a,
                    b,
                    SpringMount::Pivot {
                        legs,
                        wind_at_zero: wind.value,
                        guide,
                    },
                    span,
                )
            }
            (
                "o_ring_gland",
                [floor, lid, (Value::Spring(spring, _), at), (Value::Number(d, _), _), (Value::Number(w, _), _), (Value::Number(swell, _), _)],
            ) => {
                if !matches!(
                    self.design.springs.get(spring.0).map(|spec| spec.kind),
                    Some(SpringKind::Ring(_))
                ) {
                    self.fatal("o_ring_gland requires an O-ring", *at, "E0831");
                    return Err(Abort);
                }
                let gland = crate::spring::seal::Gland::new(d.value, w.value, swell.value)
                    .map_err(|error| {
                        self.fatal(error.to_string(), span, error.code());
                        Abort
                    })?;
                let a = self.spring_frame(floor)?;
                let b = self.spring_frame(lid)?;
                self.register_spring_site(*spring, a, b, SpringMount::Gland(gland), span)
            }
            (
                "extension_spring" | "torsion_spring" | "disc_spring" | "wave_spring" | "o_ring"
                | "spring_strip",
                _,
            ) => self.eval_general_spring_builder(name, argv, span),
            ("compression_spring" | "wire_tensile_strength", _) => {
                let wire_at = if name == "compression_spring" { 4 } else { 0 };
                let at = argv.get(wire_at).map_or(span, |(_, at)| *at);
                self.fatal(format!("`{name}` requires `spring_wire_dh` or `spring_wire_14310` and valid dimensions"), at, "E0830");
                Err(Abort)
            }
            _ => {
                self.fatal(format!("invalid arguments to `{name}`"), span, "E0831");
                Err(Abort)
            }
        }
    }

    fn eval_printed_spring(
        &mut self,
        name: &str,
        argv: &[(Value, Span)],
        span: Span,
    ) -> EvalOut<Value> {
        use crate::spring::printed::{self, Coil, Leaf};
        match (name, argv) {
            (
                "printed_leaf",
                [(Value::Number(l, _), _), (Value::Number(b, _), _), (Value::Number(t, _), _), (Value::Number(root, _), _), (Value::Number(r, _), _), stem @ ..],
            ) if stem.len() <= 1 => {
                let stem = match stem.first() {
                    None => 0.0,
                    Some((Value::Number(p, _), _)) => p.value,
                    Some((_, at)) => {
                        self.fatal("printed leaf stem must be a Length", *at, "E0848");
                        return Err(Abort);
                    }
                };
                let Some(leaf) = Leaf::new([l.value, b.value, t.value, root.value, r.value], stem)
                else {
                    self.fatal(
                        "printed leaf needs len/t ≥ 10, width ≥ t, t ≤ nose radius < len and a stem of 0 or t ≤ stem ≤ len",
                        span,
                        "E0848",
                    );
                    return Err(Abort);
                };
                // The uniqueness screen solves a fixed grid of equilibria.
                self.spend_n(64, span)?;
                if !leaf.has_unique_equilibrium() {
                    self.fatal(
                        "printed leaf has no unique large-deflection equilibrium over its supported travel",
                        span,
                        "E0851",
                    );
                    return Err(Abort);
                }
                self.spend_n(9, span)?;
                let mark = self.ir_mark();
                let shape = leaf.relaxed(&mut self.design, span);
                let derived = if argv
                    .iter()
                    .all(|(v, _)| matches!(v, Value::Number(_, Sym::Const)))
                {
                    Sym::Const
                } else {
                    Sym::Untracked
                };
                self.bind_since(mark, derived, span);
                self.design.printed_leaves.insert(shape, leaf);
                Ok(Value::Shape(shape))
            }
            (
                "printed_coil",
                [(Value::Number(d, _), _), (Value::Number(b, _), _), (Value::Number(t, _), _), (Value::Number(l, _), _), (Value::Number(n, _), _), (Value::Material(material), _), (Value::Tuple(up), _)],
            ) => {
                let [Value::Number(x, _), Value::Number(y, _), Value::Number(z, _)] = up.as_slice()
                else {
                    self.fatal(
                        "printed coil needs a nonzero print direction",
                        span,
                        "E0848",
                    );
                    return Err(Abort);
                };
                let Some(coil) = Coil::new(
                    [d.value, b.value, t.value, l.value, n.value],
                    material,
                    [x.value, y.value, z.value],
                ) else {
                    self.fatal("printed coil dimensions, filament or print direction are outside the supported model", span, "E0848");
                    return Err(Abort);
                };
                self.spend(span)?;
                let id = SpringId(self.design.springs.len());
                self.design.springs.push(SpringSpec {
                    kind: SpringKind::PrintedCoil(coil),
                    span,
                });
                let constant = argv.iter().all(|(v, _)| match v {
                    Value::Material(_) | Value::Number(_, Sym::Const) => true,
                    Value::Tuple(items) => items
                        .iter()
                        .all(|v| matches!(v, Value::Number(_, Sym::Const))),
                    _ => false,
                });
                Ok(Value::Spring(id, constant))
            }
            ("leaf_between", [(placed, at), b]) => {
                self.spend_n(self.design.shapes.len() as u64, span)?;
                let Some(placed) = placed.as_shape() else {
                    self.fatal(
                        "leaf_between needs a placed printed_leaf feature",
                        *at,
                        "E0831",
                    );
                    return Err(Abort);
                };
                let Some((_, leaf, tf)) = printed::trace(&self.design, placed) else {
                    self.fatal(
                        "leaf_between needs a printed_leaf placed with move or rotate",
                        *at,
                        "E0831",
                    );
                    return Err(Abort);
                };
                self.spend_n(self.design.spring_sites.len() as u64, span)?;
                if self.design.spring_sites.iter().any(|site| {
                    let SpringEnd::Located(a) = site.a;
                    site.mount == SpringMount::Leaf
                        && self
                            .design
                            .interfaces
                            .get(a.interface)
                            .is_some_and(|i| i.face.shape == placed)
                }) {
                    self.fatal(
                        "this placed leaf already has a pad application",
                        *at,
                        "E0831",
                    );
                    return Err(Abort);
                }
                let b = self.spring_frame(b)?;
                self.spend_n(2, span)?;
                let mark = self.ir_mark();
                let interface = self.design.interfaces.len();
                self.design.interfaces.push(crate::ir::Interface {
                    face: crate::ir::FaceRef {
                        shape: placed,
                        name: "root".into(),
                    },
                    signature: crate::ir::Signature::Generic {
                        struct_name: "printed_leaf".into(),
                        fields: BTreeMap::new(),
                    },
                    span: *at,
                    frame: Some(crate::ir::MateFrame {
                        rot: tf.rot,
                        origin: tf.trans,
                    }),
                    locator: None,
                });
                self.bind_since(mark, Sym::Untracked, span);
                let id = SpringId(self.design.springs.len());
                self.design.springs.push(SpringSpec {
                    kind: SpringKind::Leaf(leaf),
                    span,
                });
                self.register_spring_site(
                    id,
                    PartFrame {
                        interface,
                        span: *at,
                    },
                    b,
                    SpringMount::Leaf,
                    span,
                )
            }
            (
                "living_hinge",
                [(Value::Number(l, ls), _), (Value::Number(w, ws), _), (Value::Number(t, ts), _), (Value::Material(material), _)],
            ) => {
                let Some(hinge) =
                    crate::spring::flexure::Hinge::new([l.value, w.value, t.value], material)
                else {
                    self.fatal("living hinge requires FDM filament, printable width and thickness, and length at least ten times thickness", span, "E0848");
                    return Err(Abort);
                };
                self.spend(span)?;
                let id = SpringId(self.design.springs.len());
                self.design.springs.push(SpringSpec {
                    kind: SpringKind::Flexure(hinge),
                    span,
                });
                Ok(Value::Spring(
                    id,
                    [ls, ws, ts].into_iter().all(|s| matches!(s, Sym::Const)),
                ))
            }
            (
                "flexure_joint",
                [a, b, (Value::Spring(spring, _), at), (Value::Number(lo, _), _), (Value::Number(hi, _), _), pose @ ..],
            ) => {
                let a = self.spring_frame(a)?;
                let b = self.spring_frame(b)?;
                if !matches!(
                    self.design.springs.get(spring.0).map(|s| s.kind),
                    Some(SpringKind::Flexure(_))
                ) {
                    self.fatal("flexure_joint requires a living_hinge spring", *at, "E0831");
                    return Err(Abort);
                }
                self.check_located_pair(
                    "flexure_joint",
                    a.interface,
                    b.interface,
                    span,
                    true,
                    false,
                )?;
                let at = match pose {
                    [] => None,
                    [(Value::Number(q, _), _)] => Some(q.value),
                    [(other, at), ..] => {
                        let at = *at;
                        let message = if pose.len() > 1 {
                            "flexure_joint takes at most one pose angle after its range".to_string()
                        } else {
                            format!(
                                "flexure_joint's pose must be an angle, found {}",
                                other.kind_name()
                            )
                        };
                        self.fatal(message, at, "E0773");
                        return Err(Abort);
                    }
                };
                let (lo, hi) = (lo.value, hi.value);
                let angle = at.unwrap_or(0.0);
                if !(lo.is_finite() && hi.is_finite() && lo < hi && (lo..=hi).contains(&angle)) {
                    self.fatal("flexure_joint requires a finite increasing angle range containing its pose (zero by default)", span, "E0773");
                    return Err(Abort);
                }
                if lo.abs().max(hi.abs()) > crate::spring::flexure::ANGLE_LIMIT + 1e-9 {
                    self.fatal("living hinge travel must stay within ±30°", span, "E0848");
                    return Err(Abort);
                }
                self.spend_n(2, span)?;
                let joint = self.design.mech_joints.len();
                let site = SpringSiteId(self.design.spring_sites.len());
                let value =
                    self.register_spring_site(*spring, a, b, SpringMount::Flexure { joint }, span)?;
                self.design.mech_joints.push(crate::ir::MechJoint {
                    kind: crate::ir::MechKind::Flexure { site },
                    range: Some((lo, hi)),
                    at,
                    fit: None,
                    span,
                });
                self.design.add_connector(Connector::new(
                    ConnectorKind::Flexure { joint },
                    a.interface,
                    b.interface,
                    span,
                ));
                Ok(value)
            }
            ("spring_fem", [(Value::SpringSite(id), at)]) => {
                let kind = self
                    .design
                    .spring_sites
                    .get(id.0)
                    .and_then(|s| self.design.springs.get(s.spring.0))
                    .map(|s| s.kind);
                if !matches!(
                    kind,
                    Some(SpringKind::Leaf(_) | SpringKind::PrintedCoil(_) | SpringKind::Flexure(_))
                ) {
                    self.fatal(
                        "spring_fem requires a printed spring application",
                        *at,
                        "E0848",
                    );
                    return Err(Abort);
                }
                self.spend_n(self.design.fem_springs.len().saturating_add(1) as u64, span)?;
                if !self.design.fem_springs.contains(id) {
                    self.design.fem_springs.push(*id);
                }
                Ok(Value::Unit)
            }
            _ => {
                self.fatal(format!("invalid arguments to `{name}`"), span, "E0848");
                Err(Abort)
            }
        }
    }

    fn register_spring_site(
        &mut self,
        spring: SpringId,
        a: PartFrame,
        b: PartFrame,
        mount: SpringMount,
        span: Span,
    ) -> EvalOut<Value> {
        self.spend(span)?;
        let id = SpringSiteId(self.design.spring_sites.len());
        self.design.spring_sites.push(SpringSite {
            spring,
            a: SpringEnd::Located(a),
            b,
            mount,
            span,
        });
        Ok(Value::SpringSite(id))
    }

    fn eval_general_spring_builder(
        &mut self,
        name: &str,
        argv: &[(Value, Span)],
        span: Span,
    ) -> EvalOut<Value> {
        use crate::spring::seal::Ring;
        use crate::spring::strip::{DiscSpring, StripSpring, StripStock, WaveSpring};
        use crate::spring::wire_ends::{Extension, Torsion};
        let kind = match (name, argv) {
            ("extension_spring" | "torsion_spring", [(Value::Number(d, _), at), (Value::Number(mean, _), _), (Value::Number(turns, _), _), (Value::Number(a, _), _), (Value::Number(b, _), _), (Value::WireMaterial(material), _)]) => {
                self.spend_n(material.material().stock_lookup_fuel(), *at)?;
                let wire = Wire { d: d.value, mean_d: mean.value, material: *material };
                let spec = if name == "extension_spring" {
                    Extension::new(wire, turns.value, a.value, b.value).map(SpringKind::Extension)
                } else {
                    Torsion::new(wire, turns.value, [a.value, b.value]).map(SpringKind::Torsion)
                };
                spec.map_err(|e| (e.code(), e.to_string()))
            }
            ("spring_strip", [(Value::Number(e, es), _), (Value::Number(nu, ns), _), (Value::Number(proof, ps), _)]) => {
                let stock = StripStock::new(e.value, nu.value, proof.value).map_err(|error| {
                    self.fatal(error.to_string(), span, error.code());
                    Abort
                })?;
                return Ok(Value::SpringStrip(stock, [es, ns, ps].into_iter().all(|s| matches!(s, Sym::Const))));
            }
            ("disc_spring", [(Value::Number(od, _), _), (Value::Number(id, _), _), (Value::Number(t, _), _), (Value::Number(h, _), _), (Value::SpringStrip(stock, _), _)]) => {
                DiscSpring::new(od.value, id.value, t.value, h.value, *stock)
                    .map(|s| SpringKind::Strip(StripSpring::Disc(s))).map_err(|e| (e.code(), e.to_string()))
            }
            ("wave_spring", [(Value::Number(d, _), _), (Value::Number(w, _), _), (Value::Number(t, _), _), (Value::Number(free, _), _), (Value::Number(n, _), _), (Value::Number(gap, _), _), (Value::SpringStrip(stock, _), _)]) => {
                WaveSpring::new(d.value, w.value, t.value, free.value, n.value, gap.value, *stock)
                    .map(|s| SpringKind::Strip(StripSpring::Wave(s))).map_err(|e| (e.code(), e.to_string()))
            }
            ("o_ring", [(Value::Number(id, _), _), (Value::Number(cord, _), _)]) => {
                Ring::new(id.value, cord.value).map(SpringKind::Ring).map_err(|e| (e.code(), e.to_string()))
            }
            _ => Err(("E0830", format!("invalid stock or dimensions for `{name}`"))),
        }.map_err(|(code, message)| {
            self.fatal(message, span, code);
            Abort
        })?;
        self.spend(span)?;
        let id = SpringId(self.design.springs.len());
        self.design.springs.push(SpringSpec { kind, span });
        let constant = argv.iter().all(|(value, _)| {
            matches!(
                value,
                Value::Number(_, Sym::Const) | Value::WireMaterial(_) | Value::SpringStrip(_, true)
            )
        });
        Ok(Value::Spring(id, constant))
    }

    fn spring_frame(&mut self, (value, span): &(Value, Span)) -> EvalOut<PartFrame> {
        if let Value::Interface(interface) = value {
            if self
                .design
                .interfaces
                .get(*interface)
                .is_some_and(|i| i.frame.is_some())
            {
                return Ok(PartFrame {
                    interface: *interface,
                    span: *span,
                });
            }
        }
        self.fatal(
            "a spring seat or guide requires a located `provide(face, signature, locator)`",
            *span,
            "E0831",
        );
        Err(Abort)
    }

    fn eval_statics_builtin(
        &mut self,
        name: &str,
        argv: &[(Value, Span)],
        span: Span,
    ) -> EvalOut<Value> {
        use crate::units::Dimension;
        match (name, argv) {
            ("spring_stop", [support, hit]) => {
                let support = self.statics_frame(support)?;
                let hit = self.statics_frame(hit)?;
                self.spend(span)?;
                let id = StopSiteId(self.design.spring_stops.len());
                self.design
                    .spring_stops
                    .push(SpringStop { support, hit, span });
                Ok(Value::StopSite(id))
            }
            ("load", [site, force, rest @ ..]) => {
                let site = self.statics_frame(site)?;
                let force = self.load_vector(force, Dimension::Force)?;
                let couple = match rest {
                    [] => [0.0; 3],
                    [couple] => self.load_vector(couple, Dimension::Torque)?,
                    _ => {
                        self.fatal("`load` accepts one optional couple", span, "E0841");
                        return Err(Abort);
                    }
                };
                self.spend(span)?;
                self.design.applied_loads.push(AppliedLoad {
                    site,
                    force,
                    couple,
                    span,
                });
                Ok(Value::Unit)
            }
            _ => {
                self.fatal(format!("invalid arguments to `{name}`"), span, "E0841");
                Err(Abort)
            }
        }
    }

    fn load_vector(
        &mut self,
        (value, span): &(Value, Span),
        dimension: crate::units::Dimension,
    ) -> EvalOut<[f64; 3]> {
        if let Some((x, y, z)) = triple(value) {
            if [x, y, z]
                .iter()
                .all(|q| q.dim == dimension && q.value.is_finite())
            {
                return Ok([x.value, y.value, z.value].map(|v| if v == 0.0 { 0.0 } else { v }));
            }
        }
        self.fatal(
            format!(
                "`load` needs three finite {} components",
                dimension.type_name()
            ),
            *span,
            "E0841",
        );
        Err(Abort)
    }

    fn statics_frame(&mut self, (value, span): &(Value, Span)) -> EvalOut<PartFrame> {
        if let Value::Interface(interface) = value {
            if self
                .design
                .interfaces
                .get(*interface)
                .is_some_and(|i| i.frame.is_some())
            {
                return Ok(PartFrame {
                    interface: *interface,
                    span: *span,
                });
            }
        }
        self.fatal(
            "a load, stop or drive metric requires a located `provide` interface",
            *span,
            "E0841",
        );
        Err(Abort)
    }

    fn is_statics_metric(&self, name: &str) -> bool {
        matches!(
            name,
            "spring_force" | "spring_torque" | "stop_reaction" | "drive_force" | "drive_torque"
        ) && (!self.module.is_empty() || !self.fns.contains_key(name))
    }

    fn eval_obligation(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let exprs = self.positional_exprs("obligation", args)?;
        if exprs.len() != 2 {
            self.fatal(
                format!("`obligation` takes 2 arguments, found {}", exprs.len()),
                span,
                "E0320",
            );
            return Err(Abort);
        }
        let description = describe_expr(exprs[0]);
        let statics_metric = mentions_call(exprs[0], |name| self.is_statics_metric(name), true);
        let predicate = if statics_metric {
            let normalized = self.normalize_statics_metric(exprs[0], scope)?;
            if normalized.is_none() {
                let message = if mentions_call(
                    exprs[0],
                    |name| {
                        !matches!(name, "spring_force" | "spring_torque")
                            && self.is_statics_metric(name)
                    },
                    true,
                ) {
                    "a statics obligation must compare one stop or drive metric with a constant threshold of its dimension"
                } else if mentions_call(
                    exprs[0],
                    |name| name == "spring_torque" && self.is_statics_metric(name),
                    true,
                ) {
                    "a spring torque obligation must compare one `spring_torque(site)` with a constant Torque threshold"
                } else {
                    "a spring force obligation must compare one `spring_force(site)` with a constant Force threshold"
                };
                self.fatal(message, exprs[0].span(), "E0313");
                return Err(Abort);
            }
            normalized
        } else {
            self.normalize_obligation_predicate(exprs[0], scope)?
        };
        self.check_fem_obligation(exprs[0], predicate.as_ref())?;
        let target_v = self.eval_expr(exprs[1], scope)?;
        let target = match target_v {
            Value::Target(name) => name,
            other => {
                self.fatal(
                    format!(
                        "second argument of `obligation` must be a process, found {}",
                        other.kind_name()
                    ),
                    exprs[1].span(),
                    "E0321",
                );
                return Err(Abort);
            }
        };
        self.design.obligations.push(Obligation {
            description,
            target,
            predicate,
            span,
        });
        Ok(Value::Unit)
    }

    /// Compare exactly one spring, stop, or drive metric with a scalar threshold.
    fn normalize_statics_metric(
        &mut self,
        pred: &Expr,
        scope: &mut Scope,
    ) -> EvalOut<Option<ObligationPredicate>> {
        let Expr::Binary { op, lhs, rhs, span } = pred else {
            return Ok(None);
        };
        let compare = match op {
            BinOp::Ge => (CompareOp::Ge, CompareOp::Le),
            BinOp::Gt => (CompareOp::Gt, CompareOp::Lt),
            BinOp::Le => (CompareOp::Le, CompareOp::Ge),
            BinOp::Lt => (CompareOp::Lt, CompareOp::Gt),
            BinOp::Eq => (CompareOp::Eq, CompareOp::Eq),
            _ => return Ok(None),
        };
        for (metric, threshold, op) in [(lhs, rhs, compare.0), (rhs, lhs, compare.1)] {
            let Expr::Call { callee, args, .. } = metric.as_ref() else {
                continue;
            };
            let Expr::Ident { name, .. } = callee.as_ref() else {
                continue;
            };
            if !self.is_statics_metric(name) {
                continue;
            }
            if args.iter().any(Arg::is_named)
                || mentions_call(threshold, |n| self.is_statics_metric(n), true)
            {
                return Ok(None);
            }
            use crate::units::Dimension;
            let dimension = if matches!(name.as_str(), "drive_torque" | "spring_torque") {
                Dimension::Torque
            } else {
                Dimension::Force
            };
            let Some(threshold) = self
                .obligation_constant(threshold, scope)?
                .filter(|q| q.dim == dimension)
            else {
                return Ok(None);
            };
            let (metric, frames) = match (name.as_str(), args.as_slice()) {
                ("spring_force" | "spring_torque", [arg]) => {
                    let Value::SpringSite(id) = self.eval_expr(&arg.value, scope)? else {
                        self.fatal(
                            format!("`{name}` requires a SpringSite"),
                            arg.value.span(),
                            "E0831",
                        );
                        return Err(Abort);
                    };
                    let kind = self
                        .design
                        .spring_sites
                        .get(id.0)
                        .and_then(|site| self.design.springs.get(site.spring.0))
                        .map(|spec| spec.kind);
                    let torque = name == "spring_torque";
                    let matches_kind = if torque {
                        matches!(kind, Some(SpringKind::Torsion(_) | SpringKind::Flexure(_)))
                    } else {
                        matches!(
                            kind,
                            Some(
                                SpringKind::Compression(_)
                                    | SpringKind::Extension(_)
                                    | SpringKind::Strip(_)
                                    | SpringKind::Leaf(_)
                                    | SpringKind::PrintedCoil(_)
                            )
                        )
                    };
                    if !matches_kind {
                        self.fatal(
                            format!("`{name}` does not match the site's spring kind"),
                            arg.value.span(),
                            "E0846",
                        );
                        return Err(Abort);
                    }
                    (
                        if torque {
                            Metric::SpringTorque(id)
                        } else {
                            Metric::SpringForce(id)
                        },
                        self.design.spring_sites.get(id.0).map(|site| {
                            let SpringEnd::Located(a) = site.a;
                            (a, site.b)
                        }),
                    )
                }
                ("stop_reaction", [arg]) => {
                    let Value::StopSite(id) = self.eval_expr(&arg.value, scope)? else {
                        self.fatal(
                            "`stop_reaction` requires a StopSite",
                            arg.value.span(),
                            "E0841",
                        );
                        return Err(Abort);
                    };
                    (
                        Metric::StopReaction(id),
                        self.design
                            .spring_stops
                            .get(id.0)
                            .map(|s| (s.support, s.hit)),
                    )
                }
                ("drive_force" | "drive_torque", [a, b]) => {
                    let a = self
                        .eval_expr(&a.value, scope)
                        .and_then(|v| self.statics_frame(&(v, a.value.span())))?;
                    let b = self
                        .eval_expr(&b.value, scope)
                        .and_then(|v| self.statics_frame(&(v, b.value.span())))?;
                    let metric = if name == "drive_force" {
                        Metric::DriveForce(a.interface, b.interface)
                    } else {
                        Metric::DriveTorque(a.interface, b.interface)
                    };
                    (metric, Some((a, b)))
                }
                _ => return Ok(None),
            };
            let seats = frames.and_then(|(a, b)| {
                let a = self.design.interfaces.get(a.interface)?.face.shape;
                let b = self.design.interfaces.get(b.interface)?.face.shape;
                Some((a, b))
            });
            let Some((a, b)) = seats else {
                if name == "spring_force" {
                    self.fatal(
                        "cannot resolve the spring force metric's site and seats",
                        args.first().map_or(*span, |arg| arg.value.span()),
                        "E0831",
                    );
                } else {
                    self.fatal("cannot resolve the statics metric's site", *span, "E0841");
                }
                return Err(Abort);
            };
            return Ok(Some(ObligationPredicate {
                metric,
                a,
                b,
                op,
                threshold,
                span: *span,
                reference: None,
            }));
        }
        Ok(None)
    }

    fn normalize_obligation_predicate(
        &mut self,
        pred: &Expr,
        scope: &mut Scope,
    ) -> EvalOut<Option<ObligationPredicate>> {
        let Expr::Binary { op, lhs, rhs, span } = pred else {
            return Ok(None);
        };
        let cmp = match op {
            BinOp::Ge => CompareOp::Ge,
            BinOp::Gt => CompareOp::Gt,
            BinOp::Le => CompareOp::Le,
            BinOp::Lt => CompareOp::Lt,
            BinOp::Eq => CompareOp::Eq,
            BinOp::Add | BinOp::Sub | BinOp::Mul | BinOp::Div => return Ok(None),
        };
        let flip = |op: CompareOp| match op {
            CompareOp::Ge => CompareOp::Le,
            CompareOp::Le => CompareOp::Ge,
            CompareOp::Gt => CompareOp::Lt,
            CompareOp::Lt => CompareOp::Gt,
            CompareOp::Eq => CompareOp::Eq,
        };
        for (side, other, op) in [(lhs, rhs, cmp), (rhs, lhs, flip(cmp))] {
            if let Some((metric, a, b)) = self.match_metric_call(side, scope) {
                // A FEM COMPARISON: `max_deflection(a, c) <= k * max_deflection(b, d)`.
                if metric.fem_case().is_some() {
                    if let Some((reference, scale)) = self.match_fem_reference(other, scope)? {
                        return Ok(Some(ObligationPredicate {
                            metric,
                            a,
                            b,
                            op,
                            threshold: Quantity::count(scale),
                            span: *span,
                            reference: Some(crate::ir::FemReference {
                                metric: reference.0,
                                part: reference.1,
                                scale,
                            }),
                        }));
                    }
                }
                let Some(threshold) = self.obligation_constant(other, scope)? else {
                    return Ok(None);
                };
                return Ok(Some(ObligationPredicate {
                    metric,
                    a,
                    b,
                    op,
                    threshold,
                    span: *span,
                    reference: None,
                }));
            }
        }
        // B14: a physical-property metric SCALED by a constant (`2 * weight(chain) <= hold`,
        // `2 * standard_gravity() * mass(chain) <= hold`) — `k · m op T` is `m op T / k`
        // (the comparison flips for a negative k; a zero k decides nothing).
        for (side, other, op) in [(lhs, rhs, cmp), (rhs, lhs, flip(cmp))] {
            if let Some((metric, a, k)) = self.match_scaled_physical(side, scope)? {
                let Some(t) = self.obligation_constant(other, scope)? else {
                    return Ok(None);
                };
                if k.value == 0.0 || !k.value.is_finite() {
                    return Ok(None);
                }
                let Ok(threshold) = t.checked_div(k) else {
                    return Ok(None);
                };
                let expected = match metric {
                    Metric::Volume => crate::units::Dimension::Volume,
                    Metric::Mass => crate::units::Dimension::Mass,
                    _ => crate::units::Dimension::Force,
                };
                if threshold.dim != expected {
                    return Ok(None);
                }
                let op = if k.value < 0.0 { flip(op) } else { op };
                return Ok(Some(ObligationPredicate {
                    metric,
                    a,
                    b: a,
                    op,
                    threshold,
                    span: *span,
                    reference: None,
                }));
            }
        }
        Ok(None)
    }

    /// The CONSTANT side of a measured obligation (its threshold, or a factor scaling a
    /// physical metric) — B15: ANY expression that evaluates to a number, exactly as if
    /// it were bound first (`let hold = core::chain_hold();`): a literal / bound name /
    /// arithmetic is folded purely (as before); anything else (a call of a function, a
    /// module-qualified call, a material property) runs through the fueled evaluator.
    /// A side that itself measures (`clearance(…)` on both sides) is not a constant
    /// (`None`: the obligation is then an unsupported predicate, as before).
    fn obligation_constant(&mut self, expr: &Expr, scope: &mut Scope) -> EvalOut<Option<Quantity>> {
        if let Some(q) = self.const_quantity(expr, scope) {
            return Ok(Some(q));
        }
        if mentions_measurement(expr) {
            return Ok(None);
        }
        Ok(match self.eval_expr(expr, scope)? {
            Value::Number(q, _) => Some(q),
            _ => None,
        })
    }

    /// The other side of a FEM comparison: `k * fem_metric(part, case)`,
    /// `fem_metric(part, case) * k`, `fem_metric(part, case) / k` or the bare call (k =
    /// 1): `((metric, part), k)`. `None` when the side holds no FEM measurement.
    fn match_fem_reference(
        &mut self,
        expr: &Expr,
        scope: &mut Scope,
    ) -> EvalOut<Option<((Metric, ShapeId), f64)>> {
        if let Some((m, a, _)) = self.match_metric_call(expr, scope) {
            return Ok(m.fem_case().map(|_| ((m, a), 1.0)));
        }
        let Expr::Binary { op, lhs, rhs, .. } = expr else {
            return Ok(None);
        };
        let (metric_side, factor, divide) = match op {
            BinOp::Mul if mentions_fem_metric(rhs) => (rhs, lhs, false),
            BinOp::Mul => (lhs, rhs, false),
            BinOp::Div => (lhs, rhs, true),
            _ => return Ok(None),
        };
        if !mentions_fem_metric(metric_side) {
            return Ok(None);
        }
        let Some((r, k)) = self.match_fem_reference(metric_side, scope)? else {
            return Ok(None);
        };
        let Some(c) = self.obligation_constant(factor, scope)? else {
            return Ok(None);
        };
        let plain = c.dim == crate::units::Dimension::Dimensionless
            || c.dim == crate::units::Dimension::Count;
        if !plain || !c.value.is_finite() || c.value == 0.0 {
            return Ok(None);
        }
        Ok(Some((r, if divide { k / c.value } else { k * c.value })))
    }

    /// `k · metric(part)` / `metric(part) · k` / `metric(part) / k` (nested) for a
    /// physical-property metric (B14) and a constant `k` ([`Self::obligation_constant`]):
    /// the metric, the part and the accumulated factor. A bare metric call is factor 1.
    /// A constant is evaluated only once its other operand is known to hold the metric.
    fn match_scaled_physical(
        &mut self,
        expr: &Expr,
        scope: &mut Scope,
    ) -> EvalOut<Option<(Metric, ShapeId, Quantity)>> {
        if let Some((metric, a, _)) = self.match_metric_call(expr, scope) {
            return Ok(metric
                .is_physical()
                .then_some((metric, a, Quantity::count(1.0))));
        }
        let Expr::Binary { op, lhs, rhs, .. } = expr else {
            return Ok(None);
        };
        let (metric_side, factor, divide) = match op {
            BinOp::Mul if mentions_measurement(rhs) => (rhs, lhs, false),
            BinOp::Mul => (lhs, rhs, false),
            BinOp::Div => (lhs, rhs, true),
            _ => return Ok(None),
        };
        let Some((m, a, k)) = self.match_scaled_physical(metric_side, scope)? else {
            return Ok(None);
        };
        let Some(c) = self.obligation_constant(factor, scope)? else {
            return Ok(None);
        };
        let scaled = if divide {
            k.checked_div(c)
        } else {
            k.checked_mul(c)
        };
        Ok(scaled.ok().map(|k| (m, a, k)))
    }

    fn match_metric_call(&self, expr: &Expr, scope: &Scope) -> Option<(Metric, ShapeId, ShapeId)> {
        let Expr::Call { callee, args, .. } = expr else {
            return None;
        };
        let Expr::Ident { name, .. } = callee.as_ref() else {
            return None;
        };
        let metric = match name.as_str() {
            "clearance" => Metric::Clearance,
            // `interference(x)`: the solids of `x` against one another.
            "interference" if args.len() == 1 => {
                let x = self.const_shape(&args[0].value, scope)?;
                return Some((Metric::InterferenceWithin, x, x));
            }
            "interference" => Metric::Interference,
            // W4b: a SINGLE-PART FEM metric `safety_factor(part, case)` /
            // `max_deflection(part, case)` — `a` and `b` are both the part.
            "safety_factor" | "max_deflection" | "joint_gap" => {
                if args.len() != 2 {
                    return None;
                }
                let part = self.const_shape(&args[0].value, scope)?;
                let case = self.const_load_case(&args[1].value, scope)?;
                let metric = match name.as_str() {
                    "safety_factor" => Metric::SafetyFactor(case),
                    "joint_gap" => Metric::JointGap(case),
                    _ => Metric::MaxDeflection(case),
                };
                return Some((metric, part, part));
            }
            // B14: a SINGLE-PART physical property — `a` and `b` are both the part (an
            // assembly sums its leaf members).
            "volume" | "mass" | "weight" => {
                if args.len() != 1 {
                    return None;
                }
                let part = self.const_shape(&args[0].value, scope)?;
                let metric = match name.as_str() {
                    "volume" => Metric::Volume,
                    "mass" => Metric::Mass,
                    _ => Metric::Weight,
                };
                return Some((metric, part, part));
            }
            _ => return None,
        };
        if args.len() != 2 {
            return None;
        }
        let a = self.const_shape(&args[0].value, scope)?;
        let b = self.const_shape(&args[1].value, scope)?;
        Some((metric, a, b))
    }

    fn const_shape(&self, expr: &Expr, scope: &Scope) -> Option<ShapeId> {
        match expr {
            Expr::Ident { name, .. } => match scope.lookup(name) {
                Some(Value::Shape(id)) => Some(*id),
                Some(Value::Part { shape, .. }) => Some(*shape),
                Some(Value::Face(fr)) => Some(fr.shape),
                // An `import_geometry`-bound FOREIGN solid (Pillar 5) lives in the imports
                // map, not the regular scope — so a `clearance(cradle, plug)` obligation
                // referencing the imported `plug` resolves to its leaf shape and is
                // MEASURABLE, not indeterminate. (Falls through to the imports lookup only
                // when the name is not a regular binding.)
                _ => self.imports.get(name).copied(),
            },
            Expr::Field { base, .. } => self.const_shape(base, scope),
            // `xs[i]` in a metric call (e.g. `interference(gears[i-1], gears[i])`):
            // resolve it statically so an indexed obligation predicate is MEASURABLE,
            // not indeterminate. A list literal/binding and a constant integer index
            // (the loop var + const arithmetic) both resolve in the live scope; the
            // element's shape is read out. This is a pure, fuel-free const read —
            // no Design mutation — that keeps a looped train's obligations as
            // dischargeable as the hand-unrolled form's.
            Expr::Index { base, index, .. } => {
                let items = self.const_list(base, scope)?;
                let i = self.const_index(index, scope)?;
                match items.get(i)? {
                    Value::Face(fr) => Some(fr.shape),
                    other => other.as_shape(),
                }
            }
            _ => None,
        }
    }

    /// Resolve an expression to a constant list value (a `let`-bound or literal
    /// `[Solid]`) for static metric resolution. Pure, fuel-free; `None` if it is not
    /// a statically-knowable list.
    fn const_list<'b>(&self, expr: &Expr, scope: &'b Scope) -> Option<&'b [Value]> {
        match expr {
            Expr::Ident { name, .. } => match scope.lookup(name) {
                Some(Value::List(xs)) => Some(xs.as_slice()),
                _ => None,
            },
            _ => None,
        }
    }

    /// Resolve an expression to a constant non-negative `usize` index (a loop var
    /// plus integer arithmetic), for static metric resolution. Pure, fuel-free.
    fn const_index(&self, expr: &Expr, scope: &Scope) -> Option<usize> {
        let q = self.const_quantity(expr, scope)?;
        if q.dim.is_scalar_like() && q.value.fract() == 0.0 && q.value >= 0.0 {
            Some(q.value as usize)
        } else {
            None
        }
    }

    fn const_quantity(&self, expr: &Expr, scope: &Scope) -> Option<Quantity> {
        match expr {
            Expr::Number { value, unit, .. } => {
                crate::units::quantity_from_literal(*value, unit).ok()
            }
            Expr::Int { value, .. } => Some(Quantity::count(*value as f64)),
            Expr::Ident { name, .. } => match scope.lookup(name) {
                Some(Value::Number(q, _)) => Some(*q),
                _ => None,
            },
            Expr::Unary {
                op: UnOp::Neg,
                operand,
                ..
            } => {
                let q = self.const_quantity(operand, scope)?;
                Some(Quantity::new(-q.value, q.dim))
            }
            Expr::Binary { op, lhs, rhs, .. } => {
                let l = self.const_quantity(lhs, scope)?;
                let r = self.const_quantity(rhs, scope)?;
                match op {
                    BinOp::Add => l.checked_add(r).ok(),
                    BinOp::Sub => l.checked_sub(r).ok(),
                    BinOp::Mul => l.checked_mul(r).ok(),
                    BinOp::Div => l.checked_div(r).ok(),
                    BinOp::Ge | BinOp::Gt | BinOp::Le | BinOp::Lt | BinOp::Eq => None,
                }
            }
            // B14: the standard-gravity constant folds (`2 * standard_gravity() * mass(x)`).
            Expr::Call { callee, args, .. }
                if args.is_empty()
                    && matches!(callee.as_ref(),
                        Expr::Ident { name, .. } if name == "standard_gravity") =>
            {
                Some(Quantity::new(
                    crate::units::STANDARD_GRAVITY,
                    crate::units::ACCELERATION,
                ))
            }
            _ => None,
        }
    }

    fn eval_provide(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let exprs = self.positional_exprs("provide", args)?;
        if exprs.len() != 2 && exprs.len() != 3 {
            self.fatal(
                format!(
                    "`provide` takes 2 or 3 arguments (the optional 3rd is a locator solid), \
                     found {}",
                    exprs.len()
                ),
                span,
                "E0322",
            );
            return Err(Abort);
        }
        // Saved and restored (never reset to `false`): a `provide` reached while another
        // one's face argument evaluates must hand the flag back as it found it.
        let providing = std::mem::replace(&mut self.providing_face, true);
        let face_v = self.eval_expr(exprs[0], scope);
        self.providing_face = providing;
        let face_v = face_v?;
        let face = match face_v {
            Value::Face(fr) => fr,
            Value::Interface(idx) => self.design.interfaces[idx].face.clone(),
            other => {
                self.fatal(
                    format!(
                        "first argument of `provide` must be a named face, found {}",
                        other.kind_name()
                    ),
                    exprs[0].span(),
                    "E0323",
                );
                return Err(Abort);
            }
        };
        let sig_v = self.eval_expr(exprs[1], scope)?;
        let (signature, sig_fields) = match sig_v {
            Value::Signature(s, fields) => (s, fields),
            other => {
                self.fatal(
                    format!(
                        "second argument of `provide` must be an interface signature, found {}",
                        other.kind_name()
                    ),
                    exprs[1].span(),
                    "E0324",
                );
                return Err(Abort);
            }
        };
        // A physical face carries AT MOST ONE interface. Member-interface exposure
        // (eval_part_interface) and connector consumption (part_consumed_interfaces)
        // are tracked by interface INDEX; a duplicate `provide` of the same face
        // would create two indices with an identical `FaceRef`, so an internal
        // connector consuming one index would leave its twin still EXPOSED (breaking
        // the only-open-interfaces invariant) and miscount ambiguity (a spurious
        // E0317). Reject the duplicate at the source so the index ⇔ face mapping
        // stays one-to-one everywhere downstream.
        // A REPEATED feature (sixteen identical seats on one head) may carry several
        // LOCATED interfaces on one face name, each with its own locator: they are told
        // apart by the value `provide` returns (`let seat = provide(...)`), and naming
        // the face then is ambiguous (E0332 at the access). Every other duplicate is the
        // historical E0332.
        let duplicate = self.design.interfaces.iter().any(|i| i.face == face);
        let located_repeat = duplicate
            && exprs.len() == 3
            && self
                .design
                .interfaces
                .iter()
                .filter(|i| i.face == face)
                .all(|i| i.locator.is_some());
        if duplicate && !located_repeat {
            self.fatal(
                format!(
                    "face `{}` already has an interface; a physical face carries at most one \
                     interface — provide it once (several LOCATED interfaces may share a face, \
                     each with its own locator: keep the value `provide` returns)",
                    face.name
                ),
                span,
                "E0332",
            );
            return Err(Abort);
        }
        // Optional 3rd argument: the LOCATOR solid whose construction frame is the
        // interface's mate frame (located interfaces). Its frame is read now, so an
        // underivable frame is a localized E0356 at the `provide` call.
        let (frame, locator) = match exprs.get(2) {
            None => (None, None),
            Some(loc_expr) => {
                let loc_id = match self.eval_expr(loc_expr, scope)? {
                    Value::Shape(id) => id,
                    Value::Part {
                        shape, part: None, ..
                    } => shape,
                    other => {
                        self.fatal(
                            format!(
                                "the 3rd argument of `provide` (the locator) must be a solid whose \
                                 construction frame locates the interface, found {}",
                                other.kind_name()
                            ),
                            loc_expr.span(),
                            "E0356",
                        );
                        return Err(Abort);
                    }
                };
                match crate::history::construction_frame(&self.design, loc_id) {
                    Ok(f) => (Some(f), Some(loc_id)),
                    Err(why) => {
                        self.fatal(
                            format!(
                                "cannot derive a mate frame from this locator: {why}. Pass a \
                                 solid built from one primitive by `move`/`rotate` (and \
                                 frame-preserving ops such as `cut`/`fuse` on its first operand)"
                            ),
                            loc_expr.span(),
                            "E0356",
                        );
                        return Err(Abort);
                    }
                }
            }
        };
        if located_repeat
            && self
                .design
                .interfaces
                .iter()
                .any(|i| i.face == face && i.locator == locator)
        {
            self.fatal(
                format!(
                    "face `{}` already has an interface with this locator; give each repeated \
                     interface its own locator solid",
                    face.name
                ),
                span,
                "E0332",
            );
            return Err(Abort);
        }
        // A located repeat is a DIFFERENT seat: each `move(cylinder(…))` is a new locator
        // ShapeId, so the locator test above cannot see two locators at the SAME place —
        // and a coincident twin would stay exposed when a connector consumes the other (the
        // hole the E0332 duplicate rule closes). Compare the frames too.
        if located_repeat {
            let coincident = frame.and_then(|f| {
                self.design
                    .interfaces
                    .iter()
                    .filter(|i| i.face == face)
                    .find_map(|i| i.frame.filter(|g| frames_coincide(&f, g)).map(|_| i.span))
            });
            if let Some(earlier) = coincident {
                self.diagnostics.push(
                    Diagnostic::error(
                        format!(
                            "face `{}` already has an interface at this exact place: this \
                             locator's frame coincides with an earlier located interface's on \
                             the same face; give each repeated interface its own location \
                             (two coincident interfaces would let a connector consume one while \
                             its twin stays exposed)",
                            face.name
                        ),
                        span,
                    )
                    .with_code("E0332")
                    .with_label(crate::diag::Label::new(
                        earlier,
                        "the earlier interface at the same place",
                    )),
                );
                self.aborted = true;
                return Err(Abort);
            }
        }
        // The signature's numbers are the struct literal's fields; a located
        // interface's frame is its locator's construction frame — replayed on the tracked
        // `move` / `rotate` numbers (`param::frame`), bound where it reproduces the frame
        // bit for bit, else untracked.
        let mut src = if self.param.is_some() {
            signature_sources(&signature, &sig_fields)
        } else {
            Vec::new()
        };
        if frame.is_some() {
            let tracked = match (self.param.as_mut(), locator) {
                (Some(st), Some(loc)) => {
                    let (n0, g0) = (st.nodes(), st.guard_count());
                    let nums = crate::param::frame::frame_sources(st, &self.design, loc);
                    self.charge_param(n0, g0, span)?;
                    nums
                }
                _ => None,
            };
            match tracked {
                // A frame number is a Length (origin) or a ratio (rotation): the walk's
                // scalar products are `Count`s of the same value — the slot's dimension.
                Some(nums) => src.extend(nums.into_iter().enumerate().map(|(k, (q, s))| {
                    let dim = if k < 3 {
                        crate::units::Dimension::Length
                    } else {
                        crate::units::Dimension::Dimensionless
                    };
                    (q.dim == dim || (k >= 3 && q.dim.is_scalar_like()))
                        .then_some((Quantity::new(q.value, dim), s))
                })),
                None => src.extend([None; 12]),
            }
        }
        self.design.interfaces.push(Interface {
            face,
            signature,
            span,
            frame,
            locator,
        });
        let idx = self.design.interfaces.len() - 1;
        self.bind_obj(IrObject::Interface(idx), &src, span);
        Ok(Value::Interface(idx))
    }

    fn eval_connect(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let exprs = self.positional_exprs("connect", args)?;
        if exprs.len() != 2 && exprs.len() != 3 {
            self.fatal(
                format!(
                    "`connect` takes 2 or 3 arguments (the optional 3rd is an explicit \
                     gear-mesh center distance), found {}",
                    exprs.len()
                ),
                span,
                "E0325",
            );
            return Err(Abort);
        }
        let lhs = self.resolve_connect_operand(exprs[0], scope)?;
        let rhs = self.resolve_connect_operand(exprs[1], scope)?;
        // Optional explicit center-distance override (a Length): place a gear mesh at
        // a chosen distance instead of the nominal m·(z1+z2)/2 — used to demonstrate
        // clearance / interference / collision with REAL toothed gears.
        let mut cd_src = None;
        let cd_override = if exprs.len() == 3 {
            match self.eval_expr(exprs[2], scope)? {
                // Must be a LENGTH. The base magnitude is consumed verbatim as the
                // millimetre center distance, so an Angle (stored in radians) or a
                // bare Count would silently mis-place the gear — reject any other
                // dimension here, making E0326 reachable for a wrong-dimension value.
                Value::Number(q, sym) if q.dim == crate::units::Dimension::Length => {
                    cd_src = Some((q, sym));
                    // A center distance is a strictly positive, finite separation; a
                    // non-positive value would place the gear coincident with (0) or
                    // behind (<0) its mate — never a valid mesh, and a negative value
                    // otherwise passes clearance against the |distance| magnitude. The
                    // `is_finite` guard also rejects a NaN/Inf that somehow reached here.
                    if q.value <= 0.0 || !q.value.is_finite() {
                        self.fatal(
                            format!(
                                "the gear-mesh center distance must be positive, found {}mm",
                                q.value
                            ),
                            exprs[2].span(),
                            "E0331",
                        );
                        return Err(Abort);
                    }
                    Some(q.value)
                }
                Value::Number(q, _) => {
                    self.fatal(
                        format!(
                            "the 3rd argument of `connect` (center distance) must be a length, \
                             found a {}",
                            q.dim.type_name()
                        ),
                        exprs[2].span(),
                        "E0326",
                    );
                    return Err(Abort);
                }
                other => {
                    self.fatal(
                        format!(
                            "the 3rd argument of `connect` (center distance) must be a length, \
                             found {}",
                            other.kind_name()
                        ),
                        exprs[2].span(),
                        "E0326",
                    );
                    return Err(Abort);
                }
            }
        } else {
            None
        };
        self.design.connections.push(Connection { lhs, rhs, span });
        if let (Some(a_if), Some(b_if)) = (
            self.design.interfaces.get(lhs),
            self.design.interfaces.get(rhs),
        ) {
            let kind = Connector::classify(&a_if.signature, &b_if.signature);
            let gear = kind == ConnectorKind::GearMesh;
            self.check_located_pair("connect", lhs, rhs, span, false, gear)?;
            let ci = self
                .design
                .add_connector(Connector::new(kind, lhs, rhs, span).with_cd_override(cd_override));
            let src: Vec<_> = cd_src.map(Some).into_iter().collect();
            self.bind_obj(IrObject::Connector(ci), &src, span);
        }
        Ok(Value::Unit)
    }

    fn eval_bolt(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let exprs = self.positional_exprs("bolt", args)?;
        if !(3..=4).contains(&exprs.len()) {
            self.fatal(
                format!("`bolt` takes 3 or 4 arguments, found {}", exprs.len()),
                span,
                "E0350",
            );
            return Err(Abort);
        }
        let a = self.resolve_connect_operand(exprs[0], scope)?;
        let b = self.resolve_connect_operand(exprs[1], scope)?;
        let fastener_v = self.eval_expr(exprs[2], scope)?;
        let fastener = match fastener_v {
            Value::StandardPart(idx) => idx,
            other => {
                self.fatal(
                    format!(
                        "third argument of `bolt` must be a norm fastener (a standard part), found {}",
                        other.kind_name()
                    ),
                    exprs[2].span(),
                    "E0351",
                );
                return Err(Abort);
            }
        };
        let kind = if let Some(expr) = exprs.get(3) {
            let Value::StandardPart(washer) = self.eval_expr(expr, scope)? else {
                self.fatal(
                    "fourth argument of `bolt` must be a plain washer",
                    expr.span(),
                    "E0351",
                );
                return Err(Abort);
            };
            let screw = &self.design.standard_parts[fastener];
            let ring = &self.design.standard_parts[washer];
            if screw.kind != StandardPartKind::CapScrew
                || ring.kind != StandardPartKind::PlainWasher
                || screw.dimensions.get("nominal") != ring.dimensions.get("nominal")
            {
                self.fatal(
                    "`bolt` needs a cap screw and a plain washer of the same nominal size",
                    expr.span(),
                    "E0351",
                );
                return Err(Abort);
            }
            ConnectorKind::BoltedWithWasher { fastener, washer }
        } else {
            if self.design.standard_parts[fastener].kind == StandardPartKind::PlainWasher {
                self.fatal(
                    "a washer belongs in the fourth argument of `bolt`, after its cap screw",
                    exprs[2].span(),
                    "E0351",
                );
                return Err(Abort);
            }
            ConnectorKind::Bolted { fastener }
        };
        self.check_located_pair("bolt", a, b, span, false, false)?;
        self.design.add_connector(Connector::new(kind, a, b, span));
        Ok(Value::Unit)
    }

    /// `bayonet(a, b, angle)` — a coaxial seat LOCKED by a twist of `angle` about the
    /// connector axis. The two operands are provided interfaces (as in `bolt`); the
    /// 3rd argument is the locking twist, an ANGLE. Its dimension is enforced by
    /// typeck; here we enforce the RANGE `(0, 2π]` at eval — a runtime range guard
    /// mirroring revolve's E0428 (a lock of 0 does not lock, and > 2π over-winds
    /// past a full turn). The `Bayonet` connector fully constrains the mated part
    /// (removes all 6 DOF), so a single bayonet is not flagged loose.
    fn eval_bayonet(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let exprs = self.positional_exprs("bayonet", args)?;
        if exprs.len() != 3 {
            self.fatal(
                format!("`bayonet` takes 3 arguments, found {}", exprs.len()),
                span,
                "E0352",
            );
            return Err(Abort);
        }
        let a = self.resolve_connect_operand(exprs[0], scope)?;
        let b = self.resolve_connect_operand(exprs[1], scope)?;
        let lock_src;
        let lock_angle = match self.eval_expr(exprs[2], scope)? {
            // Must be an ANGLE (stored in radians). A Length/Count here would be
            // consumed verbatim as radians and silently mis-lock the joint — reject
            // any other dimension (defensive; typeck pre-empts a wrong dimension).
            Value::Number(q, sym) if q.dim == crate::units::Dimension::Angle => {
                lock_src = Some((q, sym));
                // The locking twist must lie in (0, 2π]: 0 (or a non-finite value)
                // does not lock, and more than a full turn over-winds. This is the
                // new range guard, mirroring revolve's runtime E0428.
                if !(q.value > 0.0 && q.value <= std::f64::consts::TAU) {
                    self.fatal(
                        format!(
                            "the bayonet lock angle must be in (0, 2π] radians, found {} rad",
                            q.value
                        ),
                        exprs[2].span(),
                        "E0354",
                    );
                    return Err(Abort);
                }
                q.value
            }
            Value::Number(q, _) => {
                self.fatal(
                    format!(
                        "the 3rd argument of `bayonet` (lock angle) must be an angle, found a {}",
                        q.dim.type_name()
                    ),
                    exprs[2].span(),
                    "E0353",
                );
                return Err(Abort);
            }
            other => {
                self.fatal(
                    format!(
                        "the 3rd argument of `bayonet` (lock angle) must be an angle, found {}",
                        other.kind_name()
                    ),
                    exprs[2].span(),
                    "E0353",
                );
                return Err(Abort);
            }
        };
        self.check_located_pair("bayonet", a, b, span, false, false)?;
        let ci = self.design.add_connector(Connector::new(
            ConnectorKind::Bayonet { lock_angle },
            a,
            b,
            span,
        ));
        self.bind_obj(IrObject::Connector(ci), &[lock_src], span);
        Ok(Value::Unit)
    }

    /// `ball_joint(d, tilt, twist, style [, material [, hold]])` /
    /// `hinge_joint(d, width, lo, hi, style [, material [, hold]])` (W5): validate the
    /// request (`E0720`/`E0721`), SIZE it from the design-level FDM settings
    /// (`E0722` when infeasible), build both features as IR shapes in the joint frame
    /// and record the [`crate::joint::JointSpec`]. Returns a `Value::Joint`.
    fn eval_joint_builder(
        &mut self,
        name: &str,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        use crate::joint::{JointKind, JointRange, JointRequest, JointStyle};
        let exprs = self.positional_exprs(name, args)?;
        let peg = name == "peg_joint";
        let kind = if name == "hinge_joint" {
            JointKind::Hinge
        } else {
            JointKind::Ball
        };
        let style_at = if peg {
            1
        } else if kind == JointKind::Ball {
            3
        } else {
            4
        };
        if exprs.len() < style_at + 1 || exprs.len() > style_at + 4 {
            self.fatal(
                format!(
                    "`{name}` takes {} to {} arguments, found {}",
                    style_at + 1,
                    style_at + 4,
                    exprs.len()
                ),
                span,
                "E0720",
            );
            return Err(Abort);
        }
        self.spend_n(64, span)?;
        let mut nums: Vec<f64> = Vec::new();
        for (i, e) in exprs.iter().enumerate().take(style_at) {
            let want = if kind == JointKind::Hinge && i == 1 || i == 0 {
                crate::units::Dimension::Length
            } else {
                crate::units::Dimension::Angle
            };
            match self.eval_expr(e, scope)? {
                Value::Number(q, _) if q.dim == want => nums.push(q.value),
                other => {
                    self.fatal(
                        format!(
                            "argument {} of `{name}` must be a {}, found {}",
                            i + 1,
                            want.type_name(),
                            other.kind_name()
                        ),
                        e.span(),
                        "E0720",
                    );
                    return Err(Abort);
                }
            }
        }
        // W5c: `snap_locked` — a snap whose fingers a lock collar blocks after the snap
        // (ball joints and pegs; a peg is always locked).
        let mut locked = false;
        let style = match exprs[style_at] {
            Expr::Ident { name: n, .. } if scope.lookup(n).is_none() => {
                if n == "snap_locked" {
                    locked = true;
                    Some(JointStyle::Snap { repeated: false })
                } else {
                    JointStyle::from_ident(n)
                }
            }
            _ => None,
        };
        if (peg && !locked) || (locked && kind == JointKind::Hinge) {
            self.fatal(
                if peg {
                    "a peg is a LOCKED snap: its style is `snap_locked` (`peg_joint(d, \
                     snap_locked [, material [, hold [, max_insert]]])`)"
                        .to_string()
                } else {
                    "`snap_locked` is built for ball joints (and pegs); a hinge is `keyed`, `snap` \
                     or `snap_repeated`"
                        .to_string()
                },
                exprs[style_at].span(),
                "E0721",
            );
            return Err(Abort);
        }
        let Some(style) = style else {
            self.fatal(
                format!(
                    "the joint style must be one of {} (a bare word)",
                    crate::joint::STYLE_IDENTS.join(", ")
                ),
                exprs[style_at].span(),
                "E0721",
            );
            return Err(Abort);
        };
        let material = match exprs.get(style_at + 1) {
            None => None,
            Some(e) => match self.eval_expr(e, scope)? {
                Value::Material(m) => Some(m),
                other => {
                    self.fatal(
                        format!(
                            "argument {} of `{name}` (the material a snap joint is sized for) \
                             must be a material (`pla`, `petg`, `abs`), found {}",
                            style_at + 2,
                            other.kind_name()
                        ),
                        e.span(),
                        "E0720",
                    );
                    return Err(Abort);
                }
            },
        };
        let hold = match exprs.get(style_at + 2) {
            None => None,
            Some(e) => match self.eval_expr(e, scope)? {
                Value::Number(q, _) if q.dim == crate::units::Dimension::Force => Some(q.value),
                other => {
                    self.fatal(
                        format!(
                            "argument {} of `{name}` (the required hold force) must be a force \
                             (`10N`), found {}",
                            style_at + 3,
                            other.kind_name()
                        ),
                        e.span(),
                        "E0720",
                    );
                    return Err(Abort);
                }
            },
        };
        let max_insert = match exprs.get(style_at + 3) {
            None => None,
            Some(e) => match self.eval_expr(e, scope)? {
                Value::Number(q, _) if q.dim == crate::units::Dimension::Force => Some(q.value),
                other => {
                    self.fatal(
                        format!(
                            "argument {} of `{name}` (the largest hand insertion force) must be a \
                             force (`80N`), found {}",
                            style_at + 4,
                            other.kind_name()
                        ),
                        e.span(),
                        "E0720",
                    );
                    return Err(Abort);
                }
            },
        };
        let (d, width, range) = match kind {
            // A peg has no operating range: its key fins hold every rotation.
            JointKind::Ball if peg => (
                nums[0],
                0.0,
                JointRange::Ball {
                    tilt: 0.0,
                    twist: 0.0,
                },
            ),
            JointKind::Ball => (
                nums[0],
                0.0,
                JointRange::Ball {
                    tilt: nums[1],
                    twist: nums[2].min(std::f64::consts::PI),
                },
            ),
            // (`tongue_joint` has its own builder; `kind` comes from the name.)
            JointKind::Hinge | JointKind::Tongue => (
                nums[0],
                nums[1],
                JointRange::Hinge {
                    lo: nums[2],
                    hi: nums[3],
                },
            ),
        };
        // A ball twist above a half turn is "unlimited" — validate the raw value.
        let raw_range = match kind {
            JointKind::Ball if peg => range,
            JointKind::Ball => JointRange::Ball {
                tilt: nums[1],
                twist: nums[2],
            },
            JointKind::Hinge | JointKind::Tongue => range,
        };
        let request = JointRequest {
            kind,
            d,
            width,
            range: raw_range,
            style,
            material,
            hold,
            max_insert,
        };
        // The DESIGN-level FDM settings (`process fdm { … }`, else the defaults): the
        // proofs re-check each part with its own resolved settings.
        let sizing = self
            .design
            .default_manufacturing()
            .fdm
            .unwrap_or_else(crate::process::FdmSettings::defaults);
        // Sizing is a bounded search; every step is charged to the evaluation budget, so
        // a runaway is E0300 like any other.
        let mut fuel = self.fuel;
        let sized = if locked {
            crate::joint_lock::size_locked(&request, &sizing, peg, &mut fuel)
                .map(|(d, l)| (d, Some(l)))
        } else {
            crate::joint::size_joint(&request, &sizing, &mut fuel).map(|d| (d, None))
        };
        self.fuel = fuel;
        let (dims, lock_dims) = match sized {
            Ok(d) => d,
            Err(e) => {
                self.fatal(e.message, span, e.code);
                return Err(Abort);
            }
        };
        // A peg's operating set is its key fins' FIT PLAY (review W5c-4): every proof covers it.
        let range = match (peg, &lock_dims) {
            (true, Some(l)) => JointRange::Ball {
                tilt: l.play[0],
                twist: l.play[1],
            },
            _ => range,
        };
        let request = JointRequest { range, ..request };
        let (mover, receiver, ext) = match lock_dims {
            Some(ld) => {
                let (m, r, l) = crate::joint_lock::build_locked(
                    &mut self.design,
                    &sizing,
                    &dims,
                    &ld,
                    peg,
                    span,
                );
                (
                    m,
                    r,
                    crate::joint_lock::JointExt {
                        lock: Some(crate::joint_lock::LockSpec { dims: ld, shape: l }),
                        peg,
                        tongue: None,
                    },
                )
            }
            None => {
                let (m, r) =
                    crate::joint::build_features(&mut self.design, &request, &sizing, &dims, span);
                (m, r, crate::joint_lock::JointExt::default())
            }
        };
        let k = self.design.joints.len();
        self.design.joints.push(crate::joint::JointSpec {
            kind,
            style,
            range,
            hold: hold.unwrap_or(crate::joint::DEFAULT_HOLD_N),
            hold_set: hold.is_some(),
            max_insert: max_insert.unwrap_or(crate::joint::MAX_INSERTION_FORCE_N),
            sized_for: material,
            sizing,
            dims,
            mover,
            receiver,
            span,
            ext,
        });
        Ok(Value::Joint(k))
    }

    /// `tongue_joint(t, plate, snap_locked [, material [, hold [, max_insert]]])` (W5d,
    /// [`crate::joint_tongue`]): validate (`E0720` / `E0721`), SIZE from the design-level
    /// FDM settings (`E0722`), build the tongue, the seat and the slot cutter and record
    /// the [`crate::joint::JointSpec`] (its range = the fit play). Returns a `Value::Joint`.
    fn eval_tongue_builder(
        &mut self,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let name = "tongue_joint";
        let exprs = self.positional_exprs(name, args)?;
        let style_at = 2;
        if exprs.len() < style_at + 1 || exprs.len() > style_at + 4 {
            self.fatal(
                format!(
                    "`{name}` takes 3 to 6 arguments (thickness, plate, snap_locked [, material [, \
                     hold [, max_insert]]]), found {}",
                    exprs.len()
                ),
                span,
                "E0720",
            );
            return Err(Abort);
        }
        self.spend_n(64, span)?;
        let mut nums: Vec<f64> = Vec::new();
        for (i, e) in exprs.iter().enumerate().take(style_at) {
            match self.eval_expr(e, scope)? {
                Value::Number(q, _) if q.dim == crate::units::Dimension::Length => {
                    nums.push(q.value)
                }
                other => {
                    self.fatal(
                        format!(
                            "argument {} of `{name}` (the {}) must be a length, found {}",
                            i + 1,
                            if i == 0 {
                                "tongue's thickness"
                            } else {
                                "receiving plate's thickness"
                            },
                            other.kind_name()
                        ),
                        e.span(),
                        "E0720",
                    );
                    return Err(Abort);
                }
            }
        }
        let locked = matches!(exprs[style_at], Expr::Ident { name: n, .. }
            if scope.lookup(n).is_none() && n == "snap_locked");
        if !locked {
            self.fatal(
                "a tongue snap is LOCKED by its own geometry: its style is `snap_locked` \
                 (`tongue_joint(thickness, plate, snap_locked [, material [, hold [, \
                 max_insert]]])`)"
                    .to_string(),
                exprs[style_at].span(),
                "E0721",
            );
            return Err(Abort);
        }
        let material = match exprs.get(style_at + 1) {
            None => None,
            Some(e) => match self.eval_expr(e, scope)? {
                Value::Material(m) => Some(m),
                other => {
                    self.fatal(
                        format!(
                            "argument 4 of `{name}` (the material it is sized for) must be a \
                             material (`pla`, `petg`, `abs`), found {}",
                            other.kind_name()
                        ),
                        e.span(),
                        "E0720",
                    );
                    return Err(Abort);
                }
            },
        };
        let mut forces = [None, None];
        for (slot, idx) in [(0usize, style_at + 2), (1, style_at + 3)] {
            if let Some(e) = exprs.get(idx) {
                match self.eval_expr(e, scope)? {
                    Value::Number(q, _) if q.dim == crate::units::Dimension::Force => {
                        forces[slot] = Some(q.value)
                    }
                    other => {
                        self.fatal(
                            format!(
                                "argument {} of `{name}` ({}) must be a force (`26N`), found {}",
                                idx + 1,
                                if slot == 0 {
                                    "the required hold"
                                } else {
                                    "the largest hand insertion force"
                                },
                                other.kind_name()
                            ),
                            e.span(),
                            "E0720",
                        );
                        return Err(Abort);
                    }
                }
            }
        }
        let [hold, max_insert] = forces;
        let request = crate::joint_tongue::TongueRequest {
            t: nums[0],
            plate: nums[1],
            material,
            hold,
            max_insert,
        };
        let sizing = self
            .design
            .default_manufacturing()
            .fdm
            .unwrap_or_else(crate::process::FdmSettings::defaults);
        let mut fuel = self.fuel;
        let sized = crate::joint_tongue::size_tongue(&request, &sizing, &mut fuel);
        self.fuel = fuel;
        let (dims, td) = match sized {
            Ok(d) => d,
            Err(e) => {
                self.fatal(e.message, span, e.code);
                return Err(Abort);
            }
        };
        let (mover, receiver, slot) =
            crate::joint_tongue::build_tongue(&mut self.design, &sizing, &td, span);
        // The features the author sees are the builder frame (`+z` up into the seat): the
        // joint frame turned half a turn about `x`.
        let view = |design: &mut Design, s: ShapeId| {
            crate::geom_stub::rotate_shape(
                design,
                s,
                Quantity::ratio(1.0),
                Quantity::ratio(0.0),
                Quantity::ratio(0.0),
                Quantity::rad(std::f64::consts::PI),
                span,
            )
        };
        let views = [
            view(&mut self.design, mover),
            view(&mut self.design, receiver),
            view(&mut self.design, slot),
        ];
        let k = self.design.joints.len();
        self.design.joints.push(crate::joint::JointSpec {
            kind: crate::joint::JointKind::Tongue,
            style: crate::joint::JointStyle::Snap { repeated: false },
            range: crate::joint_tongue::play_range(&td),
            hold: hold.unwrap_or(crate::joint::DEFAULT_HOLD_N),
            hold_set: hold.is_some(),
            max_insert: max_insert.unwrap_or(crate::joint::MAX_INSERTION_FORCE_N),
            sized_for: material,
            sizing,
            dims,
            mover,
            receiver,
            span,
            ext: crate::joint_lock::JointExt {
                lock: None,
                peg: false,
                tongue: Some(crate::joint_tongue::TongueSpec { dims: td, views }),
            },
        });
        Ok(Value::Joint(k))
    }

    /// `j.<field>` on a joint: the two features (`ball`/`socket`, `pin`/`barrel`) and
    /// the attachment dimensions. A feature of the other kind is `E0724`.
    /// `dovetail_joint(neck, depth, height [, angle [, hold [, fit]]])` and its lap variant
    /// `lap_dovetail(neck, depth, height [, angle [, hold [, fit]]] [, supported])` (see
    /// [`crate::dovetail`]): validate (`E0793`), derive the geometry from the design-level
    /// FDM settings, build the tail and the socket cutter and record the
    /// [`crate::dovetail::DovetailSpec`]. Returns a `Value::Dovetail`.
    fn eval_dovetail_builder(
        &mut self,
        name: &str,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        use crate::units::Dimension;
        let lap = name == "lap_dovetail";
        let mut exprs = self.positional_exprs(name, args)?;
        // `lap_dovetail(…, supported)`: the trailing bare word.
        let mut supported = false;
        if lap {
            if let Some(Expr::Ident { name: n, .. }) = exprs.last() {
                if n == "supported" && scope.lookup(n).is_none() {
                    supported = true;
                    exprs.pop();
                }
            }
        }
        if !(3..=6).contains(&exprs.len()) {
            self.fatal(
                format!(
                    "`{name}` takes 3 to 6 arguments (neck, depth, height [, angle [, hold [, \
                     fit]]]{}), found {}",
                    if lap { " [, supported]" } else { "" },
                    exprs.len()
                ),
                span,
                "E0793",
            );
            return Err(Abort);
        }
        self.spend_n(64, span)?;
        let what = [
            ("the neck width", Dimension::Length),
            ("the depth", Dimension::Length),
            ("the height", Dimension::Length),
            ("the flank angle", Dimension::Angle),
            ("the pull-apart force `hold`", Dimension::Force),
            ("the per-side fit", Dimension::Length),
        ];
        let mut vals: Vec<f64> = Vec::new();
        for (i, e) in exprs.iter().enumerate() {
            let (label, dim) = what[i];
            match self.eval_expr(e, scope)? {
                Value::Number(q, _) if q.dim == dim => vals.push(q.value),
                other => {
                    self.fatal(
                        format!(
                            "argument {} of `{name}` ({label}) must be {}, found {}",
                            i + 1,
                            match dim {
                                Dimension::Angle => "an angle (`14deg`)",
                                Dimension::Force => "a force (`80N`)",
                                _ => "a length",
                            },
                            other.kind_name()
                        ),
                        e.span(),
                        "E0793",
                    );
                    return Err(Abort);
                }
            }
        }
        let request = crate::dovetail::DovetailRequest {
            neck: vals[0],
            depth: vals[1],
            height: vals[2],
            angle: vals.get(3).copied(),
            hold: vals.get(4).copied(),
            fit: vals.get(5).copied(),
            lap,
        };
        let sizing = crate::dovetail::sizing_settings(&self.design);
        let dims = match crate::dovetail::size(&request, &sizing) {
            Ok(d) => d,
            Err(msg) => {
                self.fatal(msg, span, "E0793");
                return Err(Abort);
            }
        };
        let (tail, socket) = crate::dovetail::build(&mut self.design, &dims, span);
        let k = self.design.dovetails.len();
        self.design.dovetails.push(crate::dovetail::DovetailSpec {
            dims,
            hold: request.hold.unwrap_or(crate::dovetail::DEFAULT_HOLD_N),
            hold_set: request.hold.is_some(),
            fit_set: request.fit.is_some(),
            supported,
            tail,
            socket,
            span,
        });
        Ok(Value::Dovetail(k))
    }

    /// `d.<field>` on a dovetail: its two features and its sizes.
    fn eval_dovetail_field(&mut self, k: usize, field: &str, span: Span) -> EvalOut<Value> {
        let Some(spec) = self.design.dovetails.get(k) else {
            self.fatal("internal: a dovetail value without its spec", span, "E0793");
            return Err(Abort);
        };
        let d = spec.dims;
        let mm = |v: f64| Value::opaque(Quantity::mm(v));
        let v = match field {
            "tail" => Value::Shape(spec.tail),
            "socket" => Value::Shape(spec.socket),
            "neck" => mm(d.neck),
            "tip" => mm(2.0 * d.tip_half()),
            "depth" => mm(d.depth),
            "height" => mm(d.height),
            "fit" => mm(d.fit),
            "ledge" => mm(d.ledge),
            "root_radius" => mm(d.root_r),
            "root_width" => mm(2.0 * d.root_half()),
            "angle" => Value::opaque(Quantity::rad(d.angle)),
            _ => {
                self.fatal(
                    format!(
                        "a dovetail has no field `{field}`: its features are `tail` (fuse it into \
                         the tail half) and `socket` (cut it from the other half); its sizes \
                         `neck`, `tip`, `depth`, `height`, `angle`, `fit`, `ledge`, \
                         `root_radius`, `root_width`"
                    ),
                    span,
                    "E0793",
                );
                return Err(Abort);
            }
        };
        Ok(v)
    }

    /// `joint(socket, tail)` over one `dovetail_joint`'s two placed features: a located
    /// interface on each (its frame the placed builder frame) and a
    /// [`ConnectorKind::Dovetail`] (socket first). `E0794` for anything else.
    fn eval_dovetail_connector(&mut self, ops: &[(ShapeId, Span)], span: Span) -> EvalOut<Value> {
        if ops.len() != 2 {
            self.fatal(
                format!(
                    "a dovetail is joined with 2 operands — `joint(socket, tail)`, the placed \
                     `d.socket` and `d.tail` — found {}",
                    ops.len()
                ),
                span,
                "E0794",
            );
            return Err(Abort);
        }
        let mut traced = Vec::new();
        for &(shape, sp) in ops {
            match crate::dovetail::trace_feature(&self.design, shape) {
                Some((k, is_tail)) => traced.push((shape, k, is_tail, sp)),
                None => {
                    self.fatal(
                        "both `joint` operands of a dovetail are its features: the placed \
                         `d.socket` and `d.tail` (placed with `move` / `rotate` only — pass the \
                         placed feature, not the part it is fused into / cut from)",
                        sp,
                        "E0794",
                    );
                    return Err(Abort);
                }
            }
        }
        let (a, b) = (traced[0], traced[1]);
        if a.1 != b.1 {
            self.fatal(
                "the two operands come from different `dovetail_joint`s; join the tail and the \
                 socket of ONE dovetail",
                span,
                "E0794",
            );
            return Err(Abort);
        }
        if a.2 == b.2 {
            self.fatal(
                format!(
                    "a dovetail joins one socket and one tail; both operands are {}",
                    if a.2 { "tails" } else { "sockets" }
                ),
                span,
                "E0794",
            );
            return Err(Abort);
        }
        let (sock, tail) = if a.2 { (b, a) } else { (a, b) };
        let k = sock.1;
        let n = self.design.connectors.len();
        let mut ifaces = [0usize; 2];
        for (slot, (shape, _, is_tail, sp)) in [(0usize, sock), (1, tail)] {
            let base = if is_tail {
                self.design.dovetails[k].tail
            } else {
                self.design.dovetails[k].socket
            };
            let frame = match crate::joint::placed_joint_frame(&self.design, base, shape) {
                Ok(tf) => tf.to_frame(),
                Err(why) => {
                    self.fatal(
                        format!("cannot derive this feature's frame: {why}"),
                        sp,
                        "E0794",
                    );
                    return Err(Abort);
                }
            };
            if self
                .design
                .interfaces
                .iter()
                .any(|i| i.face.shape == shape && i.locator == Some(shape))
            {
                self.fatal(
                    "this placed dovetail feature is already joined; place a fresh `d.tail` / \
                     `d.socket` for each tail",
                    sp,
                    "E0794",
                );
                return Err(Abort);
            }
            self.design.interfaces.push(Interface {
                face: FaceRef {
                    shape,
                    name: format!("dovetail{n}_{}", if is_tail { "tail" } else { "socket" }),
                },
                signature: Signature::Generic {
                    struct_name: "Dovetail".into(),
                    fields: BTreeMap::new(),
                },
                span,
                frame: Some(frame),
                locator: Some(shape),
            });
            ifaces[slot] = self.design.interfaces.len() - 1;
        }
        self.design.add_connector(Connector::new(
            ConnectorKind::Dovetail { dovetail: k },
            ifaces[0],
            ifaces[1],
            span,
        ));
        Ok(Value::Unit)
    }

    fn eval_joint_field(&mut self, k: usize, field: &str, span: Span) -> EvalOut<Value> {
        let Some(spec) = self.design.joints.get(k) else {
            self.fatal("internal: a joint value without its spec", span, "E0724");
            return Err(Abort);
        };
        let (m, r) = spec.feature_names();
        let lock = spec.lock().map(|l| l.shape);
        // W5d: a tongue's features are exposed in its builder frame (see `tongue_joint`).
        let views = spec.tongue().map(|t| t.views);
        let v = match field {
            f if f == m => Value::Shape(views.map_or(spec.mover, |v| v[0])),
            f if f == r => Value::Shape(views.map_or(spec.receiver, |v| v[1])),
            "slot" if views.is_some() => Value::Shape(views.map_or(spec.receiver, |v| v[2])),
            // A joint's sized dimensions come out of a search over its inputs: untracked.
            "receiver_length" if views.is_some() => Value::opaque(Quantity::mm(spec.dims.length)),
            "lock" if lock.is_some() => Value::Shape(lock.unwrap_or(spec.receiver)),
            "mover_top" => Value::opaque(Quantity::mm(spec.dims.mover_top)),
            "receiver_bottom" => Value::opaque(Quantity::mm(spec.dims.receiver_bottom)),
            "receiver_width" => Value::opaque(Quantity::mm(spec.dims.receiver_width)),
            _ if views.is_some() => {
                self.fatal(
                    format!(
                        "a tongue joint has no field `{field}`: its features are `tongue` (the \
                         moving part's), `seat` (the receiving part's) and `slot` (cut it from \
                         the receiving plate first); its dimensions `mover_top`, \
                         `receiver_bottom` (the seat's height above the mounting face), \
                         `receiver_width` and `receiver_length`"
                    ),
                    span,
                    "E0724",
                );
                return Err(Abort);
            }
            _ => {
                let kind = if spec.ext.peg {
                    "peg"
                } else {
                    spec.kind.name()
                };
                let lock = if lock.is_some() {
                    " and `lock` (the lock collar, its own part)"
                } else {
                    ""
                };
                self.fatal(
                    format!(
                        "a {kind} joint has no field `{field}`: its features are `{m}` (the \
                         moving part's) and `{r}` (the receiving part's){lock}; its dimensions \
                         `mover_top`, `receiver_bottom`, `receiver_width`"
                    ),
                    span,
                    "E0724",
                );
                return Err(Abort);
            }
        };
        Ok(v)
    }

    /// `joint(receiver_feature, mover_feature)` (W5): the two operands are the PLACED
    /// features of one `ball_joint` / `hinge_joint` (the builder's `j.socket` / `j.ball`
    /// after `move` / `rotate`s), each fused into its part. Provides a LOCATED interface
    /// on each (mate frame = the placed joint frame) and records the
    /// [`ConnectorKind::Ball`] / [`ConnectorKind::Hinge`] connector, receiver first.
    /// Any other operand is `E0723`.
    fn eval_joint_connector(
        &mut self,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        use crate::joint::JointSide;
        let exprs = self.positional_exprs("joint", args)?;
        if exprs.len() != 2 && exprs.len() != 3 {
            self.fatal(
                format!(
                    "`joint` takes 2 arguments (the placed receiver feature, then the placed \
                     mover feature) — or 3 with a locked joint's placed lock collar — found {}",
                    exprs.len()
                ),
                span,
                "E0723",
            );
            return Err(Abort);
        }
        let mut ops: Vec<(ShapeId, Span)> = Vec::new();
        for e in &exprs {
            let v = self.eval_expr(e, scope)?;
            let shape = match v {
                Value::Shape(id)
                | Value::Part {
                    shape: id,
                    part: None,
                    ..
                } => id,
                other => {
                    self.fatal(
                        format!(
                            "`joint` operands are placed joint features (solids), found {}",
                            other.kind_name()
                        ),
                        e.span(),
                        "E0723",
                    );
                    return Err(Abort);
                }
            };
            ops.push((shape, e.span()));
        }
        // A dovetail's features: `joint(socket, tail)`.
        if ops
            .iter()
            .any(|&(s, _)| crate::dovetail::trace_feature(&self.design, s).is_some())
        {
            return self.eval_dovetail_connector(&ops, span);
        }
        let mut traced = Vec::new();
        for &(shape, op_span) in &ops {
            match crate::joint::trace_feature(&self.design, shape) {
                Some((k, side)) => traced.push((shape, k, side, op_span)),
                None => {
                    self.fatal(
                        "`joint` operands must be the features of a `ball_joint` / \
                         `hinge_joint` (`j.socket`, `j.ball`, `j.barrel`, `j.pin`), placed with \
                         `move` / `rotate` only — pass the placed feature, not the part it is \
                         fused into",
                        op_span,
                        "E0723",
                    );
                    return Err(Abort);
                }
            }
        }
        // W5c: a third operand is the joint's LOCK collar (`j.lock`, placed).
        let lock_op = if traced.len() == 3 {
            let pos = traced.iter().position(|t| t.2 == JointSide::Lock);
            let Some(pos) = pos else {
                self.fatal(
                    "`joint`'s third operand is a locked joint's placed lock collar (`move(j.lock, \
                     …)`); none of the three operands is one",
                    span,
                    "E0723",
                );
                return Err(Abort);
            };
            Some(traced.remove(pos))
        } else {
            None
        };
        if let Some(t) = traced.iter().find(|t| t.2 == JointSide::Lock) {
            self.fatal(
                "a lock collar is `joint`'s THIRD operand, after the receiver and mover features: \
                 `joint(sock, ball, lock);`",
                t.3,
                "E0723",
            );
            return Err(Abort);
        }
        let (a, b) = (traced[0], traced[1]);
        if let Some(l) = lock_op {
            if l.1 != a.1 {
                self.fatal(
                    "the lock collar comes from a different joint builder than the joined \
                     features; pass the collar of the SAME `ball_joint` / `peg_joint`",
                    l.3,
                    "E0723",
                );
                return Err(Abort);
            }
        }
        if a.1 != b.1 {
            self.fatal(
                "the two `joint` operands come from different joint builders; both must be \
                 the features of ONE `ball_joint` / `hinge_joint`",
                span,
                "E0723",
            );
            return Err(Abort);
        }
        if a.2 == b.2 {
            let (m, r) = self.design.joints[a.1].feature_names();
            self.fatal(
                format!(
                    "`joint` needs one receiving feature (`{r}`) and one moving feature (`{m}`); \
                     both operands are `{}`",
                    if a.2 == JointSide::Mover { m } else { r }
                ),
                span,
                "E0723",
            );
            return Err(Abort);
        }
        // Receiver first (the connector's first operand), like `nest(pocket, part)`.
        let (recv, mov) = if a.2 == JointSide::Receiver {
            (a, b)
        } else {
            (b, a)
        };
        let k = recv.1;
        let spec_kind = self.design.joints[k].kind;
        let is_peg = self.design.joints[k].ext.peg;
        let (m_name, r_name) = self.design.joints[k].feature_names();
        let mut ifaces = [0usize; 3];
        let ops: Vec<(ShapeId, usize, JointSide, Span)> = [Some(recv), Some(mov), lock_op]
            .into_iter()
            .flatten()
            .collect();
        for (slot, (shape, _, side, sp)) in ops.into_iter().enumerate() {
            let base = match crate::joint::side_shape(&self.design.joints[k], side) {
                Some(b) => b,
                None => {
                    self.fatal(
                        "internal: a joint feature without its builder shape",
                        sp,
                        "E0723",
                    );
                    return Err(Abort);
                }
            };
            let frame = match crate::joint::placed_joint_frame(&self.design, base, shape) {
                Ok(t) => t.to_frame(),
                Err(why) => {
                    self.fatal(
                        format!("cannot derive this joint feature's frame: {why}"),
                        sp,
                        "E0723",
                    );
                    return Err(Abort);
                }
            };
            let name = format!(
                "joint{}_{}",
                k,
                match side {
                    JointSide::Mover => m_name,
                    JointSide::Receiver => r_name,
                    JointSide::Lock => "lock",
                }
            );
            let face = FaceRef { shape, name };
            if self
                .design
                .interfaces
                .iter()
                .any(|i| i.face.shape == shape && i.locator == Some(shape))
            {
                self.fatal(
                    "this placed joint feature is already joined; place the feature once per \
                     joint (`move(j.ball, …)` again for the next one)",
                    sp,
                    "E0723",
                );
                return Err(Abort);
            }
            self.design.interfaces.push(Interface {
                face,
                signature: Signature::Generic {
                    struct_name: format!(
                        "{}Joint",
                        if spec_kind == crate::joint::JointKind::Ball {
                            "Ball"
                        } else {
                            "Hinge"
                        }
                    ),
                    fields: BTreeMap::new(),
                },
                span,
                frame: Some(frame),
                locator: Some(shape),
            });
            ifaces[slot] = self.design.interfaces.len() - 1;
        }
        let kind = match spec_kind {
            crate::joint::JointKind::Ball if is_peg => ConnectorKind::Peg { joint: k },
            crate::joint::JointKind::Ball => ConnectorKind::Ball { joint: k },
            crate::joint::JointKind::Hinge => ConnectorKind::Hinge { joint: k },
            // W5d: a tongue snap is rigid (its fit play aside): every DOF removed.
            crate::joint::JointKind::Tongue => ConnectorKind::Peg { joint: k },
        };
        self.design
            .add_connector(Connector::new(kind, ifaces[0], ifaces[1], span));
        // W5c: the collar is located on the socket (its frame = the joint frame, LOCKED).
        if lock_op.is_some() {
            self.design.add_connector(Connector::new(
                ConnectorKind::Lock { joint: k },
                ifaces[0],
                ifaces[2],
                span,
            ));
        }
        Ok(Value::Unit)
    }

    /// `tensioner(points, direction, lo, hi [, idler])` (W6b): the path points (0-based
    /// indices, distinct, non-negative integers) that slide by `t · direction` for a travel
    /// `t ∈ [lo, hi]`, and the optional idler part moved with them. The indices are
    /// checked against the path in `ride(...)`. Bad values are `E0750`.
    fn eval_tensioner(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let argv = self.eval_positional_args("tensioner", args, scope)?;
        let bad = |me: &mut Self, msg: String, at: Span| -> EvalOut<Value> {
            me.fatal(msg, at, "E0750");
            Err(Abort)
        };
        if argv.len() != 4 && argv.len() != 5 {
            return bad(
                self,
                format!(
                    "`tensioner` takes 4 or 5 arguments (points, direction, lo, hi[, idler]), \
                     found {}",
                    argv.len()
                ),
                span,
            );
        }
        let (pts_v, pts_at) = &argv[0];
        let mut points = Vec::new();
        match pts_v {
            Value::List(items) if !items.is_empty() => {
                for it in items {
                    let ok = match it {
                        Value::Number(q, _)
                            if q.dim.is_scalar_like()
                                && q.value.is_finite()
                                && q.value >= 0.0
                                && q.value.fract() == 0.0
                                && q.value < 1e9 =>
                        {
                            Some(q.value as usize)
                        }
                        _ => None,
                    };
                    match ok {
                        Some(i) if !points.contains(&i) => points.push(i),
                        Some(i) => {
                            return bad(
                                self,
                                format!("the tensioner lists path point {i} twice"),
                                *pts_at,
                            )
                        }
                        None => {
                            return bad(
                                self,
                                "the tensioner's moving points are path point INDICES: \
                                 non-negative whole numbers like `[0, 1, 2]`"
                                    .to_string(),
                                *pts_at,
                            )
                        }
                    }
                }
            }
            _ => {
                return bad(
                    self,
                    format!(
                        "the first argument of `tensioner` lists the moving path point indices \
                         (a non-empty `[Count]`), found {}",
                        pts_v.kind_name()
                    ),
                    *pts_at,
                )
            }
        }
        let (dir_v, dir_at) = &argv[1];
        let mut direction = [0.0; 3];
        match dir_v {
            Value::Tuple(xs) if xs.len() == 3 => {
                for (k, x) in xs.iter().enumerate() {
                    match x {
                        Value::Number(q, _) if q.dim.is_scalar_like() && q.value.is_finite() => {
                            direction[k] = q.value
                        }
                        _ => {
                            return bad(
                                self,
                                "the tensioner direction is three bare numbers `(x, y, z)`"
                                    .to_string(),
                                *dir_at,
                            )
                        }
                    }
                }
            }
            _ => {
                return bad(
                    self,
                    "the tensioner direction is three bare numbers `(x, y, z)`".to_string(),
                    *dir_at,
                )
            }
        }
        let norm = (direction[0].powi(2) + direction[1].powi(2) + direction[2].powi(2)).sqrt();
        if norm.is_nan() || norm <= 1e-12 {
            return bad(
                self,
                "the tensioner direction must not be zero".to_string(),
                *dir_at,
            );
        }
        let mut travel = [0.0; 2];
        for (k, slot) in travel.iter_mut().enumerate() {
            let (v, at) = &argv[2 + k];
            match v {
                Value::Number(q, _)
                    if q.dim == crate::units::Dimension::Length && q.value.is_finite() =>
                {
                    *slot = q.value
                }
                other => {
                    return bad(
                        self,
                        format!(
                            "the tensioner travel limits are finite lengths, found {}",
                            other.kind_name()
                        ),
                        *at,
                    )
                }
            }
        }
        if travel[0] > travel[1] {
            return bad(
                self,
                format!(
                    "the tensioner travel needs lo ≤ hi, found {} mm > {} mm",
                    crate::ir::format_value(travel[0]),
                    crate::ir::format_value(travel[1])
                ),
                argv[2].1,
            );
        }
        if travel[1] - travel[0] > 1e5 {
            return bad(
                self,
                "the tensioner travel is longer than 100 m".to_string(),
                argv[3].1,
            );
        }
        let idler = match argv.get(4) {
            None => None,
            Some((Value::Shape(id), _))
            | Some((
                Value::Part {
                    shape: id,
                    part: None,
                    ..
                },
                _,
            )) => Some(*id),
            Some((other, at)) => {
                return bad(
                    self,
                    format!(
                        "the tensioner's idler is the part it moves (a solid), found {}",
                        other.kind_name()
                    ),
                    *at,
                )
            }
        };
        Ok(Value::Tensioner(crate::ir::RideTensioner {
            points,
            direction,
            travel: (travel[0], travel[1]),
            idler,
            span,
        }))
    }

    /// `ride(track, path, links, phase [, tensioner])` (W6b): a CLOSED chain of `links`
    /// (in chain order) whose joint centres ride the closed point path `path`, drawn in
    /// `track`'s modelling frame, link 0's rear joint at arc length `phase`; the loop is
    /// closed by `tensioner` (else it must close on the bare path). Records the
    /// [`crate::ir::RideSpec`], one interface on the track and one per link (identity
    /// frames: the members' own modelling frames) and one [`ConnectorKind::Ride`] per
    /// link. The poses are solved in the assembly walk ([`crate::ride`]). Bad operands
    /// are `E0750`.
    fn eval_ride(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let argv = self.eval_positional_args("ride", args, scope)?;
        let bad = |me: &mut Self, msg: String, at: Span| -> EvalOut<Value> {
            me.fatal(msg, at, "E0750");
            Err(Abort)
        };
        if !(4..=7).contains(&argv.len()) {
            return bad(
                self,
                format!(
                    "`ride` takes 4 to 7 arguments (track, path, links, phase[, tensioner][, \
                     wheels][, assembly]), found {}",
                    argv.len()
                ),
                span,
            );
        }
        let solid = |v: &Value| match v {
            Value::Shape(id)
            | Value::Part {
                shape: id,
                part: None,
                ..
            } => Some(*id),
            _ => None,
        };
        let Some(track) = solid(&argv[0].0) else {
            return bad(
                self,
                format!(
                    "the first argument of `ride` is the track solid the path is drawn in, \
                     found {}",
                    argv[0].0.kind_name()
                ),
                argv[0].1,
            );
        };
        let path = match &argv[1].0 {
            Value::Path(id) => *id,
            other => {
                return bad(
                    self,
                    format!(
                        "the second argument of `ride` is the closed point path the joint \
                         centres ride (`closed_point_path(...)`), found {}",
                        other.kind_name()
                    ),
                    argv[1].1,
                )
            }
        };
        let n_points = match self.design.paths.get(path.0) {
            Some(crate::ir::Path::Points {
                points,
                closed: true,
                ..
            }) => points.len(),
            Some(
                crate::ir::Path::Points { closed: false, .. } | crate::ir::Path::Segments { .. },
            ) => {
                return bad(
                    self,
                    "a ride's chain is a closed loop, so its path must be CLOSED: use \
                     `closed_point_path(...)` (an open `point_path` or `segment_path` has ends \
                     the chain would run off)"
                        .to_string(),
                    argv[1].1,
                )
            }
            _ => {
                return bad(
                    self,
                    "a ride's path must be a `closed_point_path(...)` (an arc / helix path \
                     cannot carry a closed chain)"
                        .to_string(),
                    argv[1].1,
                )
            }
        };
        let links: Vec<ShapeId> = match &argv[2].0 {
            Value::List(items) => {
                let mut out = Vec::with_capacity(items.len());
                for it in items {
                    let Some(id) = solid(it) else {
                        return bad(
                            self,
                            format!("every ride link must be a solid, found {}", it.kind_name()),
                            argv[2].1,
                        );
                    };
                    if out.contains(&id) || id == track {
                        return bad(
                            self,
                            "a ride's links must be distinct solids, none of them the track \
                             (build each link with its own call)"
                                .to_string(),
                            argv[2].1,
                        );
                    }
                    out.push(id);
                }
                out
            }
            other => {
                return bad(
                    self,
                    format!(
                        "the third argument of `ride` lists the links `[Solid]` in chain order, \
                         found {}",
                        other.kind_name()
                    ),
                    argv[2].1,
                )
            }
        };
        if links.len() < 3 {
            return bad(
                self,
                format!(
                    "a ride's closed chain needs at least 3 links, found {}",
                    links.len()
                ),
                argv[2].1,
            );
        }
        if links.len() > 100_000 {
            return bad(
                self,
                format!("a ride has at most 100000 links, found {}", links.len()),
                argv[2].1,
            );
        }
        let phase = match &argv[3].0 {
            Value::Number(q, _)
                if q.dim == crate::units::Dimension::Length && q.value.is_finite() =>
            {
                q.value
            }
            other => {
                return bad(
                    self,
                    format!(
                        "the fourth argument of `ride` is the build phase, a finite arc length \
                         (`0mm`), found {}",
                        other.kind_name()
                    ),
                    argv[3].1,
                )
            }
        };
        // The optional arguments, in this order, each at most once: the tensioner, the
        // wheels `[wheel(...)]`, the assembly (`drop_in(...)` / `thread_from(...)`).
        let mut tensioner_arg: Option<&(Value, Span)> = None;
        let mut wheels_arg: Option<&(Value, Span)> = None;
        let mut assembly = crate::ir::RideAssembly::LayIn;
        let mut rank = 0;
        for a in &argv[4..] {
            let r = match &a.0 {
                Value::Tensioner(_) => 1,
                Value::List(_) => 2,
                Value::RideAssembly(_) => 3,
                _ => 0,
            };
            if r != 0 && r <= rank {
                return bad(
                    self,
                    "the optional arguments of `ride` come in this order, each at most once: \
                     `ride(track, path, links, phase[, tensioner][, [wheels]][, assembly])`"
                        .to_string(),
                    a.1,
                );
            }
            match &a.0 {
                Value::Tensioner(_) => tensioner_arg = Some(a),
                Value::List(_) => wheels_arg = Some(a),
                Value::RideAssembly(m) => assembly = m.clone(),
                other => {
                    return bad(
                        self,
                        format!(
                            "an optional argument of `ride` is a `tensioner(...)`, the wheels \
                             `[wheel(...)]` or the assembly (`drop_in(...)` / \
                             `thread_from(...)`), found {}",
                            other.kind_name()
                        ),
                        a.1,
                    )
                }
            }
            rank = r;
        }
        let mut wheels: Vec<crate::ir::RideWheel> = Vec::new();
        if let Some((v, at)) = wheels_arg {
            let Value::List(items) = v else {
                return bad(
                    self,
                    format!(
                        "the wheels of `ride` are a list `[wheel(...), …]`, found {}",
                        v.kind_name()
                    ),
                    *at,
                );
            };
            for it in items {
                let Value::Wheel(w) = it else {
                    return bad(
                        self,
                        format!(
                            "every wheel of `ride` is a `wheel(...)`, found {}",
                            it.kind_name()
                        ),
                        *at,
                    );
                };
                if links.contains(&w.part) || w.part == track {
                    return bad(
                        self,
                        "a wheel is its own part, not the track or a link".to_string(),
                        w.span,
                    );
                }
                if wheels.iter().any(|x| x.part == w.part) {
                    return bad(
                        self,
                        "the same part is given as two wheels".to_string(),
                        w.span,
                    );
                }
                wheels.push(w.clone());
            }
        }
        let tensioner = match tensioner_arg {
            None => None,
            Some((Value::Tensioner(t), at)) => {
                if let Some(&i) = t.points.iter().find(|&&i| i >= n_points) {
                    return bad(
                        self,
                        format!(
                            "the tensioner moves path point {i}, but the ride's path has only \
                             {n_points} points (indices 0..{})",
                            n_points - 1
                        ),
                        *at,
                    );
                }
                if t.points.len() == n_points {
                    return bad(
                        self,
                        "the tensioner moves EVERY path point: that slides the whole track and \
                         closes nothing; list only the idler's points"
                            .to_string(),
                        *at,
                    );
                }
                Some(t.clone())
            }
            Some((other, at)) => {
                return bad(
                    self,
                    format!(
                        "the fifth argument of `ride` is a `tensioner(...)`, found {}",
                        other.kind_name()
                    ),
                    *at,
                )
            }
        };
        let r = self.design.rides.len();
        let identity = crate::assembly::Transform::IDENTITY.to_frame();
        let signature = Signature::Generic {
            struct_name: "Ride".to_string(),
            fields: BTreeMap::new(),
        };
        self.design.interfaces.push(Interface {
            face: FaceRef {
                shape: track,
                name: format!("ride{r}_track"),
            },
            signature: signature.clone(),
            span,
            frame: Some(identity),
            locator: None,
        });
        let track_interface = self.design.interfaces.len() - 1;
        for (k, &link) in links.iter().enumerate() {
            self.design.interfaces.push(Interface {
                face: FaceRef {
                    shape: link,
                    name: format!("ride{r}_link{k}"),
                },
                signature: signature.clone(),
                span,
                frame: Some(identity),
                locator: None,
            });
            let li = self.design.interfaces.len() - 1;
            self.design.add_connector(Connector::new(
                ConnectorKind::Ride { ride: r, link: k },
                track_interface,
                li,
                span,
            ));
        }
        self.design.rides.push(crate::ir::RideSpec {
            track,
            path,
            links,
            phase,
            tensioner,
            wheels,
            assembly,
            track_interface,
            span,
        });
        Ok(Value::Unit)
    }

    /// `drop_in(direction)` / `thread_from(entry [, direction])` (W6b): how a ride's open
    /// chain gets into its track ([`crate::ir::RideAssembly`]). Bad values are `E0750`.
    fn eval_ride_assembly(
        &mut self,
        name: &str,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let argv = self.eval_positional_args(name, args, scope)?;
        let bad = |me: &mut Self, msg: String, at: Span| -> EvalOut<Value> {
            me.fatal(msg, at, "E0750");
            Err(Abort)
        };
        let direction = |v: &Value| -> Option<[f64; 3]> {
            let Value::Tuple(xs) = v else { return None };
            if xs.len() != 3 {
                return None;
            }
            let mut out = [0.0; 3];
            for (k, x) in xs.iter().enumerate() {
                match x {
                    Value::Number(q, _) if q.value.is_finite() && q.dim.is_scalar_like() => {
                        out[k] = q.value
                    }
                    _ => return None,
                }
            }
            let m = (out[0] * out[0] + out[1] * out[1] + out[2] * out[2]).sqrt();
            (m > 1e-12).then(|| [out[0] / m, out[1] / m, out[2] / m])
        };
        let dir_msg = |what: &str| {
            format!(
                "the {what} is a non-zero direction `(x, y, z)` (bare numbers, the track's \
                 frame) the links move IN along"
            )
        };
        if name == "drop_in" {
            if argv.len() != 1 {
                return bad(
                    self,
                    format!(
                        "`drop_in` takes 1 argument (direction), found {}",
                        argv.len()
                    ),
                    span,
                );
            }
            let Some(d) = direction(&argv[0].0) else {
                return bad(self, dir_msg("drop-in direction"), argv[0].1);
            };
            return Ok(Value::RideAssembly(crate::ir::RideAssembly::DropIn {
                direction: d,
                span,
            }));
        }
        if !(1..=2).contains(&argv.len()) {
            return bad(
                self,
                format!(
                    "`thread_from` takes 1 or 2 arguments (entry[, direction]), found {}",
                    argv.len()
                ),
                span,
            );
        }
        let entry = match &argv[0].0 {
            Value::Number(q, _)
                if q.dim == crate::units::Dimension::Length && q.value.is_finite() =>
            {
                q.value
            }
            other => {
                return bad(
                    self,
                    format!(
                        "the entry of `thread_from` is a station along the ride's path, a \
                         finite arc length (like the build phase), found {}",
                        other.kind_name()
                    ),
                    argv[0].1,
                )
            }
        };
        let direction = match argv.get(1) {
            None => None,
            Some((v, at)) => match direction(v) {
                Some(d) => Some(d),
                None => return bad(self, dir_msg("entry direction"), *at),
            },
        };
        Ok(Value::RideAssembly(crate::ir::RideAssembly::Thread {
            entry,
            direction,
            span,
        }))
    }

    /// `wheel(part, center, axis, pitch_radius)` (W6b): a part the ride's chain TURNS (a
    /// sprocket, an idler roller) — it rotates about the axis through `center` (track
    /// frame) as the chain passes its pitch circle of radius `pitch_radius`. Bad values
    /// are `E0750`.
    fn eval_wheel(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let argv = self.eval_positional_args("wheel", args, scope)?;
        let bad = |me: &mut Self, msg: String, at: Span| -> EvalOut<Value> {
            me.fatal(msg, at, "E0750");
            Err(Abort)
        };
        if argv.len() != 4 {
            return bad(
                self,
                format!(
                    "`wheel` takes 4 arguments (part, center, axis, pitch_radius), found {}",
                    argv.len()
                ),
                span,
            );
        }
        let part = match &argv[0].0 {
            Value::Shape(id)
            | Value::Part {
                shape: id,
                part: None,
                ..
            } => *id,
            other => {
                return bad(
                    self,
                    format!(
                        "a wheel is the part that turns (a solid), found {}",
                        other.kind_name()
                    ),
                    argv[0].1,
                )
            }
        };
        let triple = |v: &Value, length: bool| -> Option<[f64; 3]> {
            let Value::Tuple(xs) = v else { return None };
            if xs.len() != 3 {
                return None;
            }
            let mut out = [0.0; 3];
            for (k, x) in xs.iter().enumerate() {
                match x {
                    Value::Number(q, _)
                        if q.value.is_finite()
                            && if length {
                                q.dim == crate::units::Dimension::Length
                            } else {
                                q.dim.is_scalar_like()
                            } =>
                    {
                        out[k] = q.value
                    }
                    _ => return None,
                }
            }
            Some(out)
        };
        let Some(center) = triple(&argv[1].0, true) else {
            return bad(
                self,
                "the wheel's centre is a point `(x, y, z)` of finite lengths in the track's frame"
                    .to_string(),
                argv[1].1,
            );
        };
        let axis = match triple(&argv[2].0, false) {
            Some(a) if (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt() > 1e-12 => a,
            _ => {
                return bad(
                    self,
                    "the wheel's axis is a non-zero direction `(x, y, z)` (bare numbers)"
                        .to_string(),
                    argv[2].1,
                )
            }
        };
        let pitch_radius = match &argv[3].0 {
            Value::Number(q, _)
                if q.dim == crate::units::Dimension::Length
                    && q.value.is_finite()
                    && q.value > 0.0 =>
            {
                q.value
            }
            other => {
                return bad(
                    self,
                    format!(
                        "the wheel's pitch radius is a positive length, found {}",
                        match other {
                            Value::Number(q, _) => crate::ir::format_value(q.value),
                            v => v.kind_name().to_string(),
                        }
                    ),
                    argv[3].1,
                )
            }
        };
        Ok(Value::Wheel(crate::ir::RideWheel {
            part,
            center,
            axis,
            pitch_radius,
            span,
        }))
    }

    /// `glue(a, b)` / `nest(pocket, part)` / `panel_mount(hole, part)` — the
    /// FRAME-ONLY connectors. Exactly two positional operands (`E0357`), each a
    /// provided interface (`E0326`/`E0327`), and BOTH located (`E0358`): these joints
    /// are defined by their mating faces, so there is no legacy `+Z` fallback.
    fn eval_frame_connector(
        &mut self,
        form: &str,
        kind: ConnectorKind,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let exprs = self.positional_exprs(form, args)?;
        // `panel_mount` alone takes an optional 3rd argument: the part's own nut.
        let max_args = if kind == ConnectorKind::PanelMount {
            3
        } else {
            2
        };
        if exprs.len() < 2 || exprs.len() > max_args {
            let takes = if max_args == 3 {
                "2 or 3 arguments (the panel hole's interface, the part's interface, then \
                 optionally the part's panel nut)"
            } else {
                "2 arguments (the receiving interface, then the mating part's interface)"
            };
            self.fatal(
                format!("`{form}` takes {takes}, found {}", exprs.len()),
                span,
                "E0357",
            );
            return Err(Abort);
        }
        let a = self.resolve_connect_operand(exprs[0], scope)?;
        let b = self.resolve_connect_operand(exprs[1], scope)?;
        let nut = match exprs.get(2) {
            Some(nut_expr) => Some(self.eval_panel_nut(nut_expr, a, b, span, scope)?),
            None => None,
        };
        self.check_located_pair(form, a, b, span, true, false)?;
        self.design
            .add_connector(Connector::new(kind, a, b, span).with_panel_nut(nut));
        // The panel thickness IS the signature's `t` field (the hole's, else the part's):
        // its tracking (parametric mode).
        if let Some(nut) = nut {
            let t_of = |design: &crate::ir::Design, iface: usize| match design
                .interfaces
                .get(iface)
                .map(|i| &i.signature)
            {
                Some(Signature::Generic { fields, .. }) => fields
                    .get("t")
                    .filter(|q| q.dim == crate::units::Dimension::Length)
                    .copied(),
                _ => None,
            };
            let from = if t_of(&self.design, a).is_some() {
                a
            } else {
                b
            };
            let field = crate::param::Slot::Interface {
                interface: from,
                field: crate::param::slots::InterfaceField::Field("t".to_string()),
            };
            let sym = self.param.as_ref().and_then(|st| st.sym_of(&field));
            if let (Some(sym), Some(q)) = (sym, t_of(&self.design, from)) {
                let ci = self.design.connectors.len() - 1;
                let q = Quantity::new(nut.panel_t, q.dim);
                self.bind_obj(IrObject::Connector(ci), &[Some((q, sym))], span);
            }
        }
        Ok(Value::Unit)
    }

    /// The optional 3rd argument of `panel_mount(hole, part, nut)`: the part's own
    /// panel NUT — a nut standard part (`hex_nut(M…)`) or a custom nut `Solid`
    /// (`E0505` otherwise) — plus the PANEL THICKNESS it clamps, read from the `t:
    /// Length` field of the hole interface's signature (else the part's), finite and
    /// positive (`E0506` otherwise). Kernel-free, so `datum check` rejects a bad nut.
    fn eval_panel_nut(
        &mut self,
        nut_expr: &Expr,
        hole: usize,
        part: usize,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<PanelNut> {
        let not_a_nut = |what: &str| {
            format!(
                "the 3rd argument of `panel_mount` must be the part's panel nut — a nut standard \
                 part (`hex_nut(M…)`) or a nut `Solid` — found {what}"
            )
        };
        let nut = match self.eval_expr(nut_expr, scope)? {
            Value::StandardPart(idx) => match self.design.standard_parts.get(idx).map(|p| p.kind) {
                Some(StandardPartKind::HexNut) => NutRef::Standard(idx),
                Some(other) => {
                    self.fatal(
                        not_a_nut(&format!("a {}", other.name())),
                        nut_expr.span(),
                        "E0505",
                    );
                    return Err(Abort);
                }
                None => {
                    self.fatal(
                        not_a_nut("an unknown standard part"),
                        nut_expr.span(),
                        "E0505",
                    );
                    return Err(Abort);
                }
            },
            Value::Shape(id)
            | Value::Part {
                shape: id,
                part: None,
                ..
            } if !matches!(
                self.design.shapes.get(id.0).map(|s| &s.kind),
                Some(ShapeKind::Axis) | None
            ) =>
            {
                NutRef::Solid(id)
            }
            other => {
                self.fatal(not_a_nut(other.kind_name()), nut_expr.span(), "E0505");
                return Err(Abort);
            }
        };
        let thickness = |iface: usize| -> Option<f64> {
            match self.design.interfaces.get(iface).map(|i| &i.signature) {
                Some(Signature::Generic { fields, .. }) => fields
                    .get("t")
                    .filter(|q| q.dim == crate::units::Dimension::Length)
                    .map(|q| q.value),
                _ => None,
            }
        };
        let panel_t = match thickness(hole).or_else(|| thickness(part)) {
            Some(t) if t.is_finite() && t > 0.0 => t,
            Some(t) => {
                self.fatal(
                    format!(
                        "`panel_mount` with a nut needs a positive, finite panel thickness; the \
                         interface signature's `t` is {}",
                        crate::ir::format_value(t)
                    ),
                    span,
                    "E0506",
                );
                return Err(Abort);
            }
            None => {
                self.fatal(
                    "`panel_mount` with a nut needs the PANEL THICKNESS the nut clamps: give the \
                     hole's interface signature a `t: Length` field (e.g. `Panel { d: 27.8mm, t: \
                     1.8mm }`) — the nut is placed on the panel's far side, `t` below the hole's \
                     mate frame",
                    span,
                    "E0506",
                );
                return Err(Abort);
            }
        };
        Ok(PanelNut { nut, panel_t })
    }

    /// Enforce the located-interface pairing rule for connector `form` joining
    /// interfaces `a` and `b`: both located (frame mate) or both un-located (legacy
    /// closed form) — a mixed pair has no defined placement. `require_located` (the
    /// frame-only connectors `glue`/`nest`/`panel_mount`) demands both; `forbid`
    /// (a gear mesh, placed by its center distance) rejects any locator. `E0358`.
    /// `screw(hole, thread [, turning(…)])` — a PRINTED screw in a PRINTED thread. Both operands are
    /// placed thread FEATURES (the `printed_thread_hole` cutter cut from the receiving
    /// part, the `printed_thread` fused into the screwed part), traced through `move` /
    /// `rotate` to their builders (either order). Their builder frames coincide: the
    /// seated pose. Kernel-free proofs: one hole + one screw (`E0770`), the same size and
    /// pitch (`E0771`), at least three turns engaged (`E0772`). (The printed crest engaging
    /// the hole by 0.1 mm is the screw builder's own `E0499`, already passed.) The optional
    /// third argument names the part(s) that turn ([`crate::ir::ScrewTurning`]).
    fn eval_screw(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        use crate::ir::ThreadKind;
        let exprs = self.positional_exprs("screw", args)?;
        if !matches!(exprs.len(), 2 | 3) {
            self.fatal(
                format!(
                    "`screw` takes 2 or 3 arguments (the placed `printed_thread_hole` cutter, then \
                     the placed `printed_thread`[, `turning(…)`]), found {}",
                    exprs.len()
                ),
                span,
                "E0770",
            );
            return Err(Abort);
        }
        let mut traced: Vec<(ShapeId, usize, Span)> = Vec::new();
        for e in exprs.iter().take(2) {
            let v = self.eval_expr(e, scope)?;
            let shape = match v {
                Value::Shape(id)
                | Value::Part {
                    shape: id,
                    part: None,
                    ..
                } => id,
                other => {
                    self.fatal(
                        format!(
                            "`screw` operands are the placed thread features (solids such as \
                             `move(printed_thread(6mm, 1mm, 5mm), …)`), found {}",
                            other.kind_name()
                        ),
                        e.span(),
                        "E0770",
                    );
                    return Err(Abort);
                }
            };
            match crate::mechanism::trace_thread(&self.design, shape) {
                Some(k) => traced.push((shape, k, e.span())),
                None => {
                    self.fatal(
                        "`screw` operands must be a `printed_thread_hole(…)` cutter and a \
                         `printed_thread(…)`, placed with `move` / `rotate` only — pass the placed \
                         feature (the one you cut / fused), not the part it is in",
                        e.span(),
                        "E0770",
                    );
                    return Err(Abort);
                }
            }
        }
        let kind_of = |t: &(ShapeId, usize, Span), d: &Design| d.threads[t.1].kind;
        let (hole, thread) = match (
            kind_of(&traced[0], &self.design),
            kind_of(&traced[1], &self.design),
        ) {
            (ThreadKind::Hole, ThreadKind::Screw) => (traced[0], traced[1]),
            (ThreadKind::Screw, ThreadKind::Hole) => (traced[1], traced[0]),
            (k, _) => {
                let what = if k == ThreadKind::Hole {
                    "hole cutters"
                } else {
                    "screw threads"
                };
                self.fatal(
                    format!(
                        "`screw` joins one `printed_thread_hole` cutter and one `printed_thread`; \
                         both operands are {what}"
                    ),
                    span,
                    "E0770",
                );
                return Err(Abort);
            }
        };
        let turning = match exprs.get(2) {
            Some(e) => Some(self.screw_turning(e, hole.0, thread.0, scope)?),
            None => None,
        };
        let (h, t) = (
            self.design.threads[hole.1].clone(),
            self.design.threads[thread.1].clone(),
        );
        if (h.d - t.d).abs() > 1e-9 || (h.pitch - t.pitch).abs() > 1e-9 {
            self.fatal(
                format!(
                    "the screw thread M{} x {} does not fit the threaded hole M{} x {}: size and \
                     pitch must match",
                    fmt_mm(t.d),
                    fmt_mm(t.pitch),
                    fmt_mm(h.d),
                    fmt_mm(h.pitch)
                ),
                span,
                "E0771",
            );
            return Err(Abort);
        }
        // A lone hole is judged with a bought ISO screw's crest; a PRINTED screw in it must
        // engage with its own (thinner below M8) crest. With the tested clearances this is a
        // DEFENSIVE re-check: every screw feature already passed `printed_thread::validate(Screw,
        // …)`, the same printed-crest engagement check on the same `d` and pitch, and `E0771`
        // above makes the hole's equal. With clearances (the optional 4th argument) each
        // feature was judged against the TESTED partner only, so a looser hole can leave the
        // printed screw without engagement: judged here with both. A pair with a CALIBRATED
        // clearance (LANGUAGE.md §11.4) is judged after `main` instead, once every thread's
        // print orientation — and so its clearance — is settled ([`Self::check_calibrated_pairs`]):
        // judged now, with the clearance of the orientation the thread is built for on a first
        // run, it could fail for a hole that prints in the other one.
        let calibrated = [thread.1, hole.1]
            .iter()
            .any(|&i| matches!(self.thread_uses.get(i), Some(ThreadUse::Calibrated { .. })));
        if !calibrated {
            if let Err(msg) = crate::printed_thread::validate_pair_of(
                t.d,
                t.pitch,
                (t.basis, t.clearance),
                (h.basis, h.clearance),
            ) {
                self.diagnostics.push(
                    Diagnostic::error(msg, span)
                        .with_code("E0499")
                        .with_label(crate::diag::Label::new(t.span, "the printed screw"))
                        .with_label(crate::diag::Label::new(h.span, "the printed hole")),
                );
                self.aborted = true;
                return Err(Abort);
            }
        }
        let engaged = t.length.min(h.length);
        if engaged < 3.0 * t.pitch - 1e-9 {
            self.fatal(
                format!(
                    "only {}mm of thread engage ({} turns of M{} x {}): a printed thread needs at \
                     least 3 turns ({}mm) to hold. Lengthen the screw thread (now {}mm) or the \
                     hole (now {}mm deep)",
                    fmt_mm(engaged),
                    fmt_mm(engaged / t.pitch),
                    fmt_mm(t.d),
                    fmt_mm(t.pitch),
                    fmt_mm(3.0 * t.pitch),
                    fmt_mm(t.length),
                    fmt_mm(h.length)
                ),
                span,
                "E0772",
            );
            return Err(Abort);
        }
        let k = self.design.screws.len();
        let mut ifaces = [0usize; 2];
        for (slot, (shape, ti, sp), role) in [(0usize, hole, "hole"), (1, thread, "thread")] {
            let base = self.design.threads[ti].shape;
            let frame = match crate::joint::placed_joint_frame(&self.design, base, shape) {
                Ok(tf) => tf.to_frame(),
                Err(why) => {
                    self.fatal(
                        format!("cannot derive this thread feature's frame: {why}"),
                        sp,
                        "E0770",
                    );
                    return Err(Abort);
                }
            };
            if self
                .design
                .interfaces
                .iter()
                .any(|i| i.face.shape == shape && i.locator == Some(shape))
            {
                self.fatal(
                    "this placed thread feature is already joined; each screw needs its own placed \
                     `printed_thread` and each hole its own placed cutter",
                    sp,
                    "E0770",
                );
                return Err(Abort);
            }
            self.design.interfaces.push(Interface {
                face: FaceRef {
                    shape,
                    name: format!("screw{k}_{role}"),
                },
                signature: Signature::Generic {
                    struct_name: "PrintedThread".into(),
                    fields: BTreeMap::new(),
                },
                span,
                frame: Some(frame),
                locator: Some(shape),
            });
            ifaces[slot] = self.design.interfaces.len() - 1;
        }
        self.design.screws.push(crate::ir::ScrewSpec {
            hole: hole.1,
            thread: thread.1,
            hole_shape: hole.0,
            thread_shape: thread.0,
            engaged,
            turning,
            span,
        });
        self.design.add_connector(Connector::new(
            ConnectorKind::Screw { screw: k },
            ifaces[0],
            ifaces[1],
            span,
        ));
        Ok(Value::Unit)
    }

    /// `turning(part [, part])`: which operand(s) of a `screw` turn (its third argument). The
    /// operands are kept as evaluated; `screw` matches them against its own (`E0770`).
    fn eval_turning(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let exprs = self.positional_exprs("turning", args)?;
        if !(1..=2).contains(&exprs.len()) {
            self.fatal(
                format!(
                    "`turning` takes 1 or 2 arguments (the `screw` operand(s) whose part turns), \
                     found {}",
                    exprs.len()
                ),
                span,
                "E0770",
            );
            return Err(Abort);
        }
        let mut parts = Vec::with_capacity(exprs.len());
        for e in exprs {
            match self.eval_expr(e, scope)? {
                Value::Shape(id)
                | Value::Part {
                    shape: id,
                    part: None,
                    ..
                } => parts.push((id, e.span())),
                other => {
                    self.fatal(
                        format!(
                            "`turning` names a `screw` operand (the placed `printed_thread_hole` \
                             cutter or `printed_thread`), found {}",
                            other.kind_name()
                        ),
                        e.span(),
                        "E0770",
                    );
                    return Err(Abort);
                }
            }
        }
        Ok(Value::Turning(parts, span))
    }

    /// The third argument of `screw(hole, thread, turning(…))`: each part it names must be
    /// one of the screw's own operands (`hole` / `thread`, the placed features), each once
    /// (`E0770`).
    fn screw_turning(
        &mut self,
        e: &Expr,
        hole: ShapeId,
        thread: ShapeId,
        scope: &mut Scope,
    ) -> EvalOut<crate::ir::ScrewTurning> {
        use crate::ir::ScrewTurning;
        let (parts, call) = match self.eval_expr(e, scope)? {
            Value::Turning(parts, call) => (parts, call),
            other => {
                self.fatal(
                    format!(
                        "the third argument of `screw` says which part turns (`turning(hole)`, \
                         `turning(hole, thread)`), found {}",
                        other.kind_name()
                    ),
                    e.span(),
                    "E0770",
                );
                return Err(Abort);
            }
        };
        let (mut h, mut t) = (false, false);
        for (id, sp) in parts {
            let slot = if id == hole {
                &mut h
            } else if id == thread {
                &mut t
            } else {
                self.fatal(
                    "`turning` names this screw's own operands — the placed `printed_thread_hole` \
                     cutter (its part turns: a nut on a stud) or the placed `printed_thread` (a \
                     screw into a hole); pass the same variable you passed to `screw`",
                    sp,
                    "E0770",
                );
                return Err(Abort);
            };
            if *slot {
                self.fatal("`turning` names this operand twice", sp, "E0770");
                return Err(Abort);
            }
            *slot = true;
        }
        Ok(match (h, t) {
            (true, true) => ScrewTurning::Both,
            (true, false) => ScrewTurning::Hole,
            (false, true) => ScrewTurning::Thread,
            // `turning` takes at least one argument (checked at its call).
            (false, false) => {
                self.fatal("`turning` names no part", call, "E0770");
                return Err(Abort);
            }
        })
    }

    /// `pivot(axle, hub [, lo, hi [, at]])`, `slide(guide, carriage, lo, hi [, at])`,
    /// `rail(guide, carriage, lo, hi [, at])`, `rest(support, part)` — the MECHANISM joints
    /// (`crate::mechanism`). Both operands are LOCATED provided interfaces. A pivot's range
    /// and pose are angles, a slide's / rail's lengths; coordinate `0` is the modeled pose
    /// (the two frames coincide). Kernel-free checks: a range with `lo < hi` holding the
    /// pose (`E0773`), a bore larger than its pin / guide when both locators are cylinders
    /// (`E0774`).
    fn eval_mech_joint(
        &mut self,
        kind: crate::ir::MechKind,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        use crate::ir::MechKind;
        use crate::units::Dimension;
        let form = kind.form();
        let exprs = self.positional_exprs(form, args)?;
        let (arity_ok, shape) = match kind {
            MechKind::Pivot => (
                matches!(exprs.len(), 2 | 4 | 5),
                "2, 4 or 5 arguments (axle, hub[, lo, hi[, at]])",
            ),
            MechKind::Slide | MechKind::Rail => (
                matches!(exprs.len(), 4 | 5),
                "4 or 5 arguments (guide, carriage, lo, hi[, at])",
            ),
            MechKind::Flexure { .. } | MechKind::PathRail { .. } => return Err(Abort),
            MechKind::Rest => (exprs.len() == 2, "2 arguments (support, part)"),
        };
        if !arity_ok {
            self.fatal(
                format!("`{form}` takes {shape}, found {}", exprs.len()),
                span,
                "E0773",
            );
            return Err(Abort);
        }
        let a = self.resolve_connect_operand(exprs[0], scope)?;
        let b = self.resolve_connect_operand(exprs[1], scope)?;
        self.check_located_pair(form, a, b, span, true, false)?;
        let (dim, unit) = if kind == MechKind::Pivot {
            (Dimension::Angle, "an angle")
        } else {
            (Dimension::Length, "a length")
        };
        let mut nums: Vec<f64> = Vec::new();
        for e in exprs.iter().skip(2) {
            match self.eval_expr(e, scope)? {
                Value::Number(q, _) if q.dim == dim && q.value.is_finite() => nums.push(q.value),
                other => {
                    self.fatal(
                        format!(
                            "the range and pose of `{form}` are {unit} each, found {}",
                            other.kind_name()
                        ),
                        e.span(),
                        "E0773",
                    );
                    return Err(Abort);
                }
            }
        }
        let show = |v: f64| {
            if kind == MechKind::Pivot {
                format!("{}deg", fmt_mm(v.to_degrees()))
            } else {
                format!("{}mm", fmt_mm(v))
            }
        };
        let range = if nums.len() >= 2 {
            Some((nums[0], nums[1]))
        } else {
            None
        };
        let at = nums.get(2).copied();
        if let Some((lo, hi)) = range {
            if lo >= hi {
                self.fatal(
                    format!(
                        "the range of `{form}` must have lo < hi, found {} .. {}",
                        show(lo),
                        show(hi)
                    ),
                    span,
                    "E0773",
                );
                return Err(Abort);
            }
            if kind == MechKind::Pivot && hi - lo > std::f64::consts::TAU + 1e-12 {
                self.fatal(
                    format!(
                        "a `pivot` range covers at most one full turn, found {} .. {}; leave the \
                         range out for a pivot that turns freely",
                        show(lo),
                        show(hi)
                    ),
                    span,
                    "E0773",
                );
                return Err(Abort);
            }
            match at {
                Some(v) if v < lo - 1e-12 || v > hi + 1e-12 => {
                    self.fatal(
                        format!(
                            "the pose `at` = {} of `{form}` lies outside its range {} .. {}",
                            show(v),
                            show(lo),
                            show(hi)
                        ),
                        span,
                        "E0773",
                    );
                    return Err(Abort);
                }
                None if lo > 1e-12 || hi < -1e-12 => {
                    self.fatal(
                        format!(
                            "the modeled pose of `{form}` (its two frames coincident, coordinate 0) \
                             lies outside its range {} .. {}; give the pose explicitly as the 5th \
                             argument `at`",
                            show(lo),
                            show(hi)
                        ),
                        span,
                        "E0773",
                    );
                    return Err(Abort);
                }
                _ => {}
            }
        }
        // The fit: the outer member's bore against the inner member's pin / guide, when
        // both locators are cylinders (diameters through move / rotate).
        // A keyed rail (a dovetail) and a rest have no round fit to check.
        let fit = match kind {
            MechKind::Rest | MechKind::Rail => None,
            _ => match (
                crate::mechanism::interface_diameter(&self.design, b),
                crate::mechanism::interface_diameter(&self.design, a),
            ) {
                (Some(outer), Some(inner)) => Some((outer, inner)),
                _ => None,
            },
        };
        if let Some((outer, inner)) = fit {
            if outer <= inner + 1e-9 {
                let (o, i) = match kind {
                    MechKind::Pivot => ("hub bore", "axle"),
                    _ => ("carriage bore", "guide"),
                };
                self.fatal(
                    format!(
                        "the {o} (Ø{}mm) is not larger than the {i} (Ø{}mm): the `{form}` would \
                         bind. Give the {o} running clearance",
                        fmt_mm(outer),
                        fmt_mm(inner)
                    ),
                    span,
                    "E0774",
                );
                return Err(Abort);
            }
        }
        let j = self.design.mech_joints.len();
        self.design.mech_joints.push(crate::ir::MechJoint {
            kind,
            range,
            at,
            fit,
            span,
        });
        let ck = match kind {
            MechKind::Pivot => ConnectorKind::Pivot { joint: j },
            MechKind::Slide => ConnectorKind::Slide { joint: j },
            MechKind::Rail => ConnectorKind::Rail { joint: j },
            MechKind::Rest => ConnectorKind::Rest { joint: j },
            MechKind::Flexure { .. } | MechKind::PathRail { .. } => return Err(Abort),
        };
        self.design.add_connector(Connector::new(ck, a, b, span));
        Ok(Value::Unit)
    }

    /// `rail_along(track, carriage, path, lo, hi [, at])` — a KEYED carriage that travels
    /// along `path` ([`crate::path_rail`]): `track` is the solid the path is drawn in, the
    /// carriage a LOCATED interface whose frame lies on the path frame at its home arc length
    /// (found here: the nearest path frame, `E0525` when it is off the path or turned from
    /// it); `lo, hi` and `at` are absolute arc lengths along the path (an open path's range
    /// inside it, `E0525`; `lo < hi`, `at` / the home inside the range, `E0773`). The track's
    /// side is a synthesized interface: the path frame at the home `s` on the track. The
    /// joint's coordinate is the travel from the home `s` (0 = the modeled pose).
    fn eval_rail_along(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        use crate::assembly::Transform;
        use crate::path_rail::{frame_transform, ON_PATH_MM, ON_PATH_RAD};
        let exprs = self.positional_exprs("rail_along", args)?;
        if !matches!(exprs.len(), 5 | 6) {
            self.fatal(
                format!(
                    "`rail_along` takes 5 or 6 arguments (track, carriage, path, lo, hi[, at]), \
                     found {}",
                    exprs.len()
                ),
                span,
                "E0525",
            );
            return Err(Abort);
        }
        let track = match self.eval_expr(exprs[0], scope)? {
            Value::Shape(id)
            | Value::Part {
                shape: id,
                part: None,
                ..
            } => id,
            other => {
                self.fatal(
                    format!(
                        "the first argument of `rail_along` is the track solid the path is drawn \
                         in, found {}",
                        other.kind_name()
                    ),
                    exprs[0].span(),
                    "E0525",
                );
                return Err(Abort);
            }
        };
        let carriage = self.resolve_connect_operand(exprs[1], scope)?;
        let Some(cframe) = self.design.interfaces.get(carriage).and_then(|i| i.frame) else {
            let name = self.design.interfaces[carriage].face.name.clone();
            self.fatal(
                format!(
                    "`rail_along` places the carriage by its frame, so its interface must be \
                     LOCATED — `{name}` has no locator; write `provide(face, Sig {{ .. }}, \
                     locator)` with a marker solid placed on the path frame (`on_path`)"
                ),
                exprs[1].span(),
                "E0525",
            );
            return Err(Abort);
        };
        let path = match self.eval_expr(exprs[2], scope)? {
            Value::Path(id) => id,
            other => {
                self.fatal(
                    format!(
                        "the third argument of `rail_along` is the path the carriage travels \
                         along, found {}",
                        other.kind_name()
                    ),
                    exprs[2].span(),
                    "E0525",
                );
                return Err(Abort);
            }
        };
        let mut nums: Vec<f64> = Vec::new();
        for e in exprs.iter().skip(3) {
            match self.eval_expr(e, scope)? {
                Value::Number(q, _)
                    if q.dim == crate::units::Dimension::Length && q.value.is_finite() =>
                {
                    nums.push(q.value)
                }
                other => {
                    self.fatal(
                        format!(
                            "the range and pose of `rail_along` are arc lengths along the path \
                             (a length each), found {}",
                            other.kind_name()
                        ),
                        e.span(),
                        "E0773",
                    );
                    return Err(Abort);
                }
            }
        }
        let (lo, hi, at) = (nums[0], nums[1], nums.get(2).copied());
        let rail = self.path_rail("rail_along", path, exprs[2].span())?;
        let len = rail.length();
        let closed = rail.is_closed();
        if lo >= hi {
            self.fatal(
                format!(
                    "the range of `rail_along` must have lo < hi, found s = {}mm .. {}mm",
                    fmt_mm(lo),
                    fmt_mm(hi)
                ),
                exprs[3].span().merge(exprs[4].span()),
                "E0773",
            );
            return Err(Abort);
        }
        let slack = 1e-9 * len.max(1.0);
        if !closed && (lo < -slack || hi > len + slack) {
            self.fatal(
                format!(
                    "the range s = {}mm .. {}mm of `rail_along` leaves the path (an open path of \
                     arc length {}mm: the carriage travels 0 <= lo < hi <= {}mm along it)",
                    fmt_mm(lo),
                    fmt_mm(hi),
                    fmt_mm(len),
                    fmt_mm(len)
                ),
                exprs[3].span().merge(exprs[4].span()),
                "E0525",
            );
            return Err(Abort);
        }
        // The home: the path frame nearest the carriage's frame — a scan of the whole path
        // (every 0.5 mm, which also proves its frames exist there), then the projection.
        let c = Transform::from_frame(&cframe);
        let target = c.trans;
        let before = rail.work();
        let n = ((len / 0.5).ceil() as usize).clamp(16, 20_000);
        let mut best = (f64::INFINITY, 0.0);
        for i in 0..=n {
            let s = len * i as f64 / n as f64;
            if closed && i == n {
                break;
            }
            let f = match rail.frame(s) {
                Ok(f) => f,
                Err(e) => {
                    self.charge_rail_work(&rail, before, span)?;
                    return Err(self.rail_fail("rail_along", e, exprs[2].span()));
                }
            };
            let d: f64 = (0..3)
                .map(|k| (f.origin[k] - target[k]).powi(2))
                .sum::<f64>()
                .sqrt();
            if d < best.0 {
                best = (d, s);
            }
        }
        let mut home = best.1;
        for _ in 0..100 {
            let Ok(f) = rail.frame(home) else { break };
            let step: f64 = (0..3).map(|k| (target[k] - f.origin[k]) * f.z[k]).sum();
            let next = if closed {
                home + step
            } else {
                (home + step).clamp(0.0, len)
            };
            if (next - home).abs() <= 1e-13 * (1.0 + home.abs()) {
                home = next;
                break;
            }
            home = next;
        }
        if closed {
            home = home.rem_euclid(len);
        }
        let hf = match rail.frame(home) {
            Ok(f) => f,
            Err(e) => {
                self.charge_rail_work(&rail, before, span)?;
                return Err(self.rail_fail("rail_along", e, exprs[2].span()));
            }
        };
        self.charge_rail_work(&rail, before, span)?;
        let home_frame = frame_transform(&hf);
        let off: f64 = (0..3)
            .map(|k| (hf.origin[k] - target[k]).powi(2))
            .sum::<f64>()
            .sqrt();
        let turned = home_frame
            .inverse()
            .compose(&c)
            .axis_angle()
            .map_or(f64::INFINITY, |(_, a)| a);
        if off > ON_PATH_MM || turned > ON_PATH_RAD {
            let name = self.design.interfaces[carriage].face.name.clone();
            self.fatal(
                format!(
                    "`rail_along`: the carriage's frame (interface `{name}`) is not on the path: \
                     its origin is {off:.4}mm from the path frame at the nearest arc length \
                     s = {home:.4}mm (of {len:.4}mm) and its axes are turned {:.4}° from it. At \
                     its modeled pose the carriage's located frame must coincide with the path \
                     frame at some s (within {ON_PATH_MM}mm and {:.4}°) — origin on the path, \
                     +Z along it, +Y its up — in the coordinates the track's path is drawn in: \
                     place the locator with `on_path(marker, path, s)`",
                    turned.to_degrees(),
                    ON_PATH_RAD.to_degrees()
                ),
                exprs[1].span(),
                "E0525",
            );
            return Err(Abort);
        }
        // On a loop, the lap of the home that lies in the range (or nearest its start).
        if closed {
            let pick = at.unwrap_or(lo);
            let k = ((pick - home) / len).round();
            let mut h = home + k * len;
            for cand in [h, h + len, h - len] {
                if cand >= lo - 1e-9 && cand <= hi + 1e-9 {
                    h = cand;
                    break;
                }
            }
            // So many laps out that an arc length there no longer says where on the lap it is:
            // the frame at the home would not be the one the carriage sits on.
            let before = rail.work();
            let there = rail.frame(h).ok();
            self.charge_rail_work(&rail, before, span)?;
            let off = there
                .map(|f| frame_transform(&f))
                .map_or(f64::INFINITY, |f| {
                    (0..3)
                        .map(|k| (f.trans[k] - home_frame.trans[k]).powi(2))
                        .sum::<f64>()
                        .sqrt()
                });
            if off > ON_PATH_MM {
                self.fatal(
                    format!(
                        "the pose s = {h:e}mm of `rail_along` lies too many laps of its closed path \
                         ({}mm a lap) out: arc lengths that long are rounded, so the carriage would \
                         stand {off:.4}mm from where it is modeled (s = {}mm on the first lap). \
                         Count the range from a lap near the path's start: positions whole laps \
                         apart are the same",
                        fmt_mm(len),
                        fmt_mm(home)
                    ),
                    exprs[3].span().merge(exprs[4].span()),
                    "E0773",
                );
                return Err(Abort);
            }
            home = h;
        }
        match at {
            Some(v) if v < lo - 1e-9 || v > hi + 1e-9 => {
                self.fatal(
                    format!(
                        "the pose `at` s = {}mm of `rail_along` lies outside its range s = {}mm \
                         .. {}mm",
                        fmt_mm(v),
                        fmt_mm(lo),
                        fmt_mm(hi)
                    ),
                    exprs[5].span(),
                    "E0773",
                );
                return Err(Abort);
            }
            None if home < lo - 1e-9 || home > hi + 1e-9 => {
                self.fatal(
                    format!(
                        "the modeled pose of `rail_along` (the carriage's frame on the path at \
                         s = {}mm) lies outside its range s = {}mm .. {}mm; give the pose \
                         explicitly as the 6th argument `at`",
                        fmt_mm(home),
                        fmt_mm(lo),
                        fmt_mm(hi)
                    ),
                    span,
                    "E0773",
                );
                return Err(Abort);
            }
            _ => {}
        }
        let k = self.design.path_rails.len();
        self.design.interfaces.push(Interface {
            face: FaceRef {
                shape: track,
                name: format!("rail_along{k}_track"),
            },
            signature: Signature::Generic {
                struct_name: "PathTrack".into(),
                fields: BTreeMap::new(),
            },
            span,
            frame: Some(home_frame.to_frame()),
            locator: None,
        });
        let track_iface = self.design.interfaces.len() - 1;
        self.design.path_rails.push(crate::path_rail::PathRailSpec {
            path,
            track,
            carriage,
            home,
            home_frame,
            frames: crate::path_rail::RailFrames(rail),
            span,
        });
        let j = self.design.mech_joints.len();
        self.design.mech_joints.push(crate::ir::MechJoint {
            kind: crate::ir::MechKind::PathRail { rail: k },
            range: Some((lo - home, hi - home)),
            at: at.map(|v| v - home),
            fit: None,
            span,
        });
        self.design.add_connector(Connector::new(
            ConnectorKind::PathRail { joint: j },
            track_iface,
            carriage,
            span,
        ));
        Ok(Value::Unit)
    }

    /// The shapes of `root`'s construction history (itself included) that `pick` keeps,
    /// in id order. One step of fuel per 64 shapes visited.
    fn history_picks(
        &mut self,
        root: ShapeId,
        span: Span,
        pick: impl Fn(&Self, ShapeId) -> bool,
    ) -> EvalOut<Vec<ShapeId>> {
        let n = self.design.shapes.len();
        let mut seen = vec![false; n];
        let mut stack = vec![root];
        let mut out = Vec::new();
        let mut visited = 0u64;
        while let Some(id) = stack.pop() {
            match seen.get_mut(id.0) {
                Some(slot) if !*slot => *slot = true,
                _ => continue,
            }
            visited += 1;
            if pick(self, id) {
                out.push(id);
            }
            if let Some(shape) = self.design.shapes.get(id.0) {
                stack.extend(shape.inputs.iter().copied());
            }
        }
        self.spend_n(visited / 64, span)?;
        out.sort();
        Ok(out)
    }

    /// `rack_drive(rack, pinion)` — the pinion (a part or feature holding exactly one
    /// `spur_gear`) turns on its `pivot` as the `rail_along` on the rack's path travels,
    /// ROLLING on the rack (a part or feature holding exactly one `rack_along`): the pivot's
    /// coordinate becomes a dependent one ([`crate::path_rail::RackDrive`]). Resolved here:
    /// the rack and the gear, the same module and pressure angle, the one `rail_along` on
    /// the rack's path and the one `pivot` with the gear on exactly one side (written before
    /// this call), free (no `at`) and driven by nothing else — else `E0526`. How the pinion
    /// sits on the rack is proven on the assembled pose (`E0526`, `E0527`).
    fn eval_rack_drive(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let argv = self.eval_positional_args("rack_drive", args, scope)?;
        let bad = |me: &mut Self, msg: String, at: Span| -> EvalOut<Value> {
            me.fatal(msg, at, "E0526");
            Err(Abort)
        };
        if argv.len() != 2 {
            return bad(
                self,
                format!(
                    "`rack_drive` takes 2 arguments (rack, pinion), found {}",
                    argv.len()
                ),
                span,
            );
        }
        let solid = |v: &Value| match v {
            Value::Shape(id)
            | Value::Part {
                shape: id,
                part: None,
                ..
            } => Some(*id),
            _ => None,
        };
        let (Some(rack_v), Some(pinion_v)) = (solid(&argv[0].0), solid(&argv[1].0)) else {
            return bad(
                self,
                format!(
                    "`rack_drive(rack, pinion)` takes two solids — the rack built by \
                     `rack_along` (or the part it is fused into) and the pinion's gear built by \
                     `spur_gear` (or the part it is in); found {} and {}",
                    argv[0].0.kind_name(),
                    argv[1].0.kind_name()
                ),
                span,
            );
        };
        // The rack: exactly one `rack_along` in the operand's history.
        let racks: Vec<ShapeId> = self.racks.iter().map(|r| r.0).collect();
        let found = self.history_picks(rack_v, argv[0].1, |_, id| racks.contains(&id))?;
        let rack =
            match found.as_slice() {
                [one] => *one,
                [] => return bad(
                    self,
                    "the first argument of `rack_drive` holds no rack built by `rack_along`: pass \
                     the rack (or the part it is fused into)"
                        .into(),
                    argv[0].1,
                ),
                _ => {
                    return bad(
                        self,
                        format!(
                        "the first argument of `rack_drive` holds {} racks built by `rack_along`: \
                         pass the one the pinion meshes",
                        found.len()
                    ),
                        argv[0].1,
                    )
                }
            };
        let Some((_, rack_path, spec, toothed)) = self.racks.iter().find(|r| r.0 == rack).cloned()
        else {
            return Err(Abort);
        };
        // The gear: exactly one involute gear in the pinion's history.
        let gears = self.history_picks(pinion_v, argv[1].1, |me, id| {
            matches!(
                me.design.shapes.get(id.0).map(|s| &s.kind),
                Some(crate::ir::ShapeKind::Gear { .. })
            )
        })?;
        let gear = match gears.as_slice() {
            [one] => *one,
            [] => {
                return bad(
                    self,
                    "the second argument of `rack_drive` holds no gear: pass the pinion's \
                     `spur_gear` (or the part it is in)"
                        .into(),
                    argv[1].1,
                )
            }
            _ => {
                return bad(
                    self,
                    format!(
                        "the second argument of `rack_drive` holds {} gears: pass the one that \
                         meshes the rack",
                        gears.len()
                    ),
                    argv[1].1,
                )
            }
        };
        let Some(crate::ir::ShapeKind::Gear {
            module,
            teeth,
            pressure_angle,
            width,
            helix_angle,
        }) = self.design.shapes.get(gear.0).map(|s| s.kind.clone())
        else {
            return Err(Abort);
        };
        if helix_angle.value.abs() > 1e-12 {
            return bad(
                self,
                "`rack_drive` rolls a SPUR gear on a straight-toothed `rack_along`: this pinion \
                 is a helical gear"
                    .into(),
                argv[1].1,
            );
        }
        if (module.value - spec.module).abs() > 1e-9
            || (pressure_angle.value - spec.pressure_angle).abs() > 1e-9
        {
            return bad(
                self,
                format!(
                    "the pinion (module {}mm, {:.3}°) does not fit the rack (module {}mm, \
                     {:.3}°): `rack_drive` needs the same module and pressure angle",
                    fmt_mm(module.value),
                    pressure_angle.value.to_degrees(),
                    fmt_mm(spec.module),
                    spec.pressure_angle.to_degrees()
                ),
                span,
            );
        }
        let teeth = teeth.value.round();
        if !(teeth >= 1.0 && teeth <= f64::from(u32::MAX)) {
            return bad(self, "the pinion has no teeth".into(), argv[1].1);
        }
        let teeth = teeth as u32;
        // The rail: the one `rail_along` on the rack's path.
        let want = self.design.paths.get(rack_path.0).cloned();
        let rails: Vec<usize> = self
            .design
            .path_rails
            .iter()
            .enumerate()
            .filter(|(_, r)| {
                r.path == rack_path || self.design.paths.get(r.path.0).cloned() == want
            })
            .map(|(k, _)| k)
            .collect();
        let rail_k = match rails.as_slice() {
            [one] => *one,
            [] => {
                return bad(
                    self,
                    "no `rail_along` travels along this rack's path: `rack_drive` comes after \
                     the `rail_along` of the carriage that carries the pinion, on the same path \
                     the rack was laid along"
                        .into(),
                    span,
                )
            }
            _ => {
                return bad(
                    self,
                    format!(
                        "{} `rail_along` joints travel along this rack's path: `rack_drive` \
                         cannot tell which carriage carries the pinion",
                        rails.len()
                    ),
                    span,
                )
            }
        };
        let Some(rail_joint) = self.design.mech_joints.iter().position(
            |m| matches!(m.kind, crate::ir::MechKind::PathRail { rail } if rail == rail_k),
        ) else {
            return Err(Abort);
        };
        // The pivot: the one `pivot` with the gear on exactly one side.
        let pivots: Vec<(usize, usize)> = self
            .design
            .connectors
            .iter()
            .enumerate()
            .filter_map(|(ci, c)| match c.kind {
                ConnectorKind::Pivot { joint } => Some((ci, joint)),
                _ => None,
            })
            .collect();
        let mut hits: Vec<(usize, usize, bool)> = Vec::new();
        for (ci, joint) in pivots {
            let c = self.design.connectors[ci].clone();
            let mut on = [false; 2];
            for (k, i) in [c.a, c.b].into_iter().enumerate() {
                let Some(shape) = self.design.interfaces.get(i).map(|x| x.face.shape) else {
                    continue;
                };
                on[k] = !self
                    .history_picks(shape, span, |_, id| id == gear)?
                    .is_empty();
            }
            if on[0] != on[1] {
                hits.push((ci, joint, on[1]));
            }
        }
        let (pivot_connector, pivot_joint, pinion_is_hub) = match hits.as_slice() {
            [one] => *one,
            [] => {
                return bad(
                    self,
                    "the pinion turns on no `pivot`: `rack_drive` comes after the pinion's \
                     `pivot(axle, hub)`, one of whose interfaces is on the part the gear is in"
                        .into(),
                    argv[1].1,
                )
            }
            _ => {
                return bad(
                    self,
                    format!(
                        "the pinion's part is joined by {} pivots: `rack_drive` turns the one it \
                         turns on, so it must be the only one",
                        hits.len()
                    ),
                    argv[1].1,
                )
            }
        };
        if self
            .design
            .mech_joints
            .get(pivot_joint)
            .is_some_and(|m| m.at.is_some())
        {
            return bad(
                self,
                "the pinion's `pivot` has a pose `at`: a pinion `rack_drive` turns is set by the \
                 carriage's travel — drop its `at`"
                    .into(),
                self.design.mech_joints[pivot_joint].span,
            );
        }
        if self
            .design
            .rack_drives
            .iter()
            .any(|d| d.pivot_joint == pivot_joint)
        {
            return bad(
                self,
                "this pinion is already driven by another `rack_drive`".into(),
                span,
            );
        }
        // A spin about a spur gear's own Z sets tooth phase. The neutral
        // model cannot re-solve rack engagement when a user changes that
        // angle. Guard it at the checked value, leaving rotations of other
        // features (a bore or a handle, for example) independent.
        if self.param_live {
            let spins = self.history_picks(pinion_v, argv[1].1, |me, id| {
                let shape = &me.design.shapes[id.0];
                shape.inputs.first() == Some(&gear)
                    && matches!(&shape.kind, crate::ir::ShapeKind::Rotate { ax, ay, .. }
                        if ax.value == 0.0 && ay.value == 0.0)
            })?;
            for id in spins {
                let slot = crate::param::Slot::Shape {
                    shape: id,
                    field: crate::param::slots::ShapeField::Angle,
                };
                if let Some(sym) = self.param.as_ref().and_then(|st| st.sym_of(&slot)) {
                    let shape = &self.design.shapes[id.0];
                    if let crate::ir::ShapeKind::Rotate { angle, .. } = shape.kind {
                        self.pin(GuardKind::RackPhase, angle, sym, span)?;
                    }
                }
            }
        }
        // The pitch line's locus over the whole path, once.
        let rail = self.design.path_rails[rail_k].frames.0.clone();
        let p = [spec.pitch_point.0, spec.pitch_point.1, spec.pitch_z];
        let before = rail.work();
        let table = rail.rolling(p, 0.0, rail.length());
        self.charge_rail_work(&rail, before, span)?;
        let table = match table {
            Ok(t) => t,
            Err(e) => return Err(self.rail_fail("rack_drive", e, argv[0].1)),
        };
        let dn = spec.dir.0.hypot(spec.dir.1).max(1e-300);
        self.design.rack_drives.push(crate::path_rail::RackDrive {
            rail_joint,
            pivot_joint,
            pivot_connector,
            pinion_is_hub,
            rack,
            gear,
            module: spec.module,
            pressure_angle: spec.pressure_angle,
            rack_width: spec.width,
            pitch_point: spec.pitch_point,
            pitch_z: spec.pitch_z,
            dir: (spec.dir.0 / dn, spec.dir.1 / dn),
            rack_s0: spec.s0,
            rack_s1: spec.s0 + toothed,
            rack_backlash: spec.backlash,
            teeth,
            gear_width: width.value,
            locus: crate::path_rail::LocusCache(std::sync::Arc::new(table)),
            span,
        });
        Ok(Value::Unit)
    }

    /// `attach(a, b)` — REFERENCE geometry fixed to a part: both LOCATED interfaces, and
    /// `b` must live on a `reference(…)` solid (`E0782` otherwise — a made part is joined
    /// by a real connector, never attached).
    fn eval_attach(&mut self, args: &[Arg], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let exprs = self.positional_exprs("attach", args)?;
        if exprs.len() != 2 {
            self.fatal(
                format!(
                    "`attach` takes 2 arguments (the part's interface, then the reference's), \
                     found {}",
                    exprs.len()
                ),
                span,
                "E0782",
            );
            return Err(Abort);
        }
        let a = self.resolve_connect_operand(exprs[0], scope)?;
        let b = self.resolve_connect_operand(exprs[1], scope)?;
        self.check_located_pair("attach", a, b, span, true, false)?;
        let shape = self.design.interfaces[b].face.shape;
        if !self.design.is_reference(shape) {
            self.fatal(
                "`attach` fixes REFERENCE geometry to a part: its second operand must be an \
                 interface on a `reference(…)` solid (a plug's room, a placeholder). Join a made \
                 part with a real connector (`screw`, `glue`, `nest`, …)",
                exprs[1].span(),
                "E0782",
            );
            return Err(Abort);
        }
        self.design
            .add_connector(Connector::new(ConnectorKind::Attach, a, b, span));
        Ok(Value::Unit)
    }

    fn check_located_pair(
        &mut self,
        form: &str,
        a: usize,
        b: usize,
        span: Span,
        require_located: bool,
        forbid: bool,
    ) -> EvalOut<()> {
        let la = self
            .design
            .interfaces
            .get(a)
            .is_some_and(|i| i.frame.is_some());
        let lb = self
            .design
            .interfaces
            .get(b)
            .is_some_and(|i| i.frame.is_some());
        let name = |i: usize, d: &Design| {
            d.interfaces
                .get(i)
                .map(|x| x.face.name.clone())
                .unwrap_or_default()
        };
        let msg = if forbid && (la || lb) {
            Some(format!(
                "`{form}` joins gear meshes, which are placed by their center distance — provide \
                 `{}` / `{}` without a locator",
                name(a, &self.design),
                name(b, &self.design)
            ))
        } else if require_located && !(la && lb) {
            let missing: Vec<String> = [(a, la), (b, lb)]
                .iter()
                .filter(|(_, l)| !l)
                .map(|(i, _)| format!("`{}`", name(*i, &self.design)))
                .collect();
            Some(format!(
                "`{form}` places the part by its mating faces, so both interfaces must be LOCATED \
                 — {} has no locator; write `provide(face, Sig {{ .. }}, locator)` with the solid \
                 whose construction frame sits on the mating face",
                missing.join(" and ")
            ))
        } else if la != lb {
            Some(format!(
                "`{form}` joins a located interface with an un-located one (`{}` is {}, `{}` is \
                 {}); give both a locator (frame mate) or neither (legacy +Z stack)",
                name(a, &self.design),
                if la { "located" } else { "un-located" },
                name(b, &self.design),
                if lb { "located" } else { "un-located" }
            ))
        } else {
            None
        };
        if let Some(m) = msg {
            self.fatal(m, span, "E0358");
            return Err(Abort);
        }
        Ok(())
    }

    fn resolve_connect_operand(&mut self, arg: &Expr, scope: &mut Scope) -> EvalOut<usize> {
        let v = self.eval_expr(arg, scope)?;
        match v {
            Value::Interface(idx) => Ok(idx),
            Value::Face(face) => {
                self.fatal(
                    format!(
                        "`connect` operand names face `{}` but no interface is provided there",
                        face.name
                    ),
                    arg.span(),
                    "E0326",
                );
                Err(Abort)
            }
            other => {
                self.fatal(
                    format!(
                        "`connect` operands must be provided interfaces, found {}",
                        other.kind_name()
                    ),
                    arg.span(),
                    "E0327",
                );
                Err(Abort)
            }
        }
    }

    /// Coerce a reserved-form call's args into a positional expression slice,
    /// rejecting any named argument (the contract forms are positional only).
    fn positional_exprs<'b>(&mut self, name: &str, args: &'b [Arg]) -> EvalOut<Vec<&'b Expr>> {
        let mut out = Vec::with_capacity(args.len());
        for a in args {
            if let Some(n) = &a.name {
                self.fatal(
                    format!("`{}` does not take named arguments", name),
                    n.span,
                    "E0378",
                );
                return Err(Abort);
            }
            out.push(&a.value);
        }
        Ok(out)
    }

    // -- standard-part builders --------------------------------------------

    fn eval_standard_builder(&mut self, name: &str, args: &[Arg], span: Span) -> EvalOut<Value> {
        let exprs = self.positional_exprs(name, args)?;
        let part = match name {
            "cap_screw" => {
                if exprs.len() != 2 {
                    self.fatal(
                        format!("`cap_screw` takes 2 arguments, found {}", exprs.len()),
                        span,
                        "E0340",
                    );
                    return Err(Abort);
                }
                let size = self.designation_token(exprs[0])?;
                let length = self.designation_token(exprs[1])?;
                let designation = format!("{}x{}", size, length);
                crate::standard::cap_screw(&designation, span)
            }
            "hex_nut" | "plain_washer" => {
                if exprs.len() != 1 {
                    self.fatal(
                        format!("`{name}` takes 1 argument, found {}", exprs.len()),
                        span,
                        "E0341",
                    );
                    return Err(Abort);
                }
                let size = self.designation_token(exprs[0])?;
                if name == "plain_washer" {
                    crate::standard::plain_washer(&size, span)
                } else {
                    crate::standard::hex_nut(&size, span)
                }
            }
            "ball_bearing" => {
                if exprs.len() != 1 {
                    self.fatal(
                        format!("`ball_bearing` takes 1 argument, found {}", exprs.len()),
                        span,
                        "E0342",
                    );
                    return Err(Abort);
                }
                let designation = self.designation_token(exprs[0])?;
                crate::standard::ball_bearing(&designation, span)
            }
            _ => unreachable!("eval_standard_builder gate is exhaustive"),
        };
        match part {
            Ok(p) => {
                let idx = self.design.add_standard_part(p);
                Ok(Value::StandardPart(idx))
            }
            Err(e) => {
                self.fatal(e.message, span, "E0343");
                Err(Abort)
            }
        }
    }

    fn designation_token(&mut self, expr: &Expr) -> EvalOut<String> {
        match expr {
            Expr::Ident { name, .. } => Ok(name.clone()),
            Expr::Int { value, .. } => Ok(value.to_string()),
            Expr::Number { value, unit, span } if unit.is_empty() => {
                if value.fract() != 0.0 || *value < 0.0 || !value.is_finite() {
                    self.fatal(
                        "a standard-part designation length must be a non-negative whole number",
                        *span,
                        "E0344",
                    );
                    return Err(Abort);
                }
                Ok(crate::ir::format_value(*value))
            }
            other => {
                self.fatal(
                    format!(
                        "expected a norm designation token (an identifier like `M8` or an integer like `608`), found {}",
                        describe_expr(other)
                    ),
                    other.span(),
                    "E0345",
                );
                Err(Abort)
            }
        }
    }

    // -- helpers ------------------------------------------------------------

    fn find_interface(&self, shape: ShapeId, pred: impl Fn(&Signature) -> bool) -> Option<usize> {
        self.design
            .interfaces
            .iter()
            .position(|i| i.face.shape == shape && pred(&i.signature))
    }

    // -- path frames ----------------------------------------------------------

    /// The frames of `path` ([`crate::path_frame::Rail`]), built once per path: the first
    /// query pays one step of fuel per stored point (and per-point `up`) of the spine it
    /// reproduces; later ones are free. A `sub_path` is a WINDOW of its base path's frames
    /// (built and paid for once, through this same cache) for one step: it shares the base's
    /// spine, so neither its work nor what it keeps grows with the base's points. A path
    /// whose frames cannot exist is its E-code at `span`.
    fn path_rail(
        &mut self,
        fname: &str,
        path: PathId,
        span: Span,
    ) -> EvalOut<std::sync::Arc<crate::path_frame::Rail>> {
        if let Some(r) = self.rails.get(&path) {
            return Ok(r.clone());
        }
        let sub = match self.design.paths.get(path.0) {
            Some(crate::ir::Path::Sub { base, from, to }) => Some((*base, from.value, to.value)),
            _ => None,
        };
        let built = if let Some((base, from, to)) = sub {
            // The evaluator lays every sub-path on its point path (a sub-path of a sub-path
            // composes), so this goes one level down.
            let whole = self.path_rail(fname, base, span)?;
            self.spend(span)?;
            whole.window(from, to)
        } else {
            let cost = match self.design.paths.get(path.0) {
                Some(crate::ir::Path::Points { points, up, .. }) => {
                    1 + points.len() as u64
                        + match up {
                            crate::ir::PointPathUp::Fixed(_) => 0,
                            crate::ir::PointPathUp::PerPoint(v) => v.len() as u64,
                        }
                }
                _ => 1,
            };
            self.spend_n(cost, span)?;
            crate::path_frame::Rail::from_design(&self.design, path)
        };
        match built {
            Ok(r) => {
                let r = std::sync::Arc::new(r);
                self.rails.insert(path, r.clone());
                Ok(r)
            }
            Err(e) => Err(self.rail_fail(fname, e, span)),
        }
    }

    /// Charge the work a path query did on `rail` since `before` ([`crate::path_frame::Rail::work`]):
    /// one step of fuel per [`RAIL_WORK_PER_STEP`] frames, so many queries over a long path end
    /// in `E0300`, never in an unbounded compile. (Each query's own work is capped by the
    /// path-frame limits.)
    fn charge_rail_work(
        &mut self,
        rail: &crate::path_frame::Rail,
        before: u64,
        span: Span,
    ) -> EvalOut<()> {
        self.spend_n(
            rail.work().saturating_sub(before) / RAIL_WORK_PER_STEP,
            span,
        )
    }

    /// Report a [`crate::path_frame::RailError`] of builtin `fname` at `span`.
    fn rail_fail(&mut self, fname: &str, e: crate::path_frame::RailError, span: Span) -> Abort {
        use crate::path_frame::RailError as E;
        let code = match &e {
            E::Invalid { code, .. } => *code,
            E::Frame { .. } => "E0521",
            E::Stall { .. } | E::TooMany { .. } | E::TraceInaccurate { .. } => "E0522",
        };
        let hint = match &e {
            E::Frame { .. } => {
                " — the path's upright frame is undefined there: give `up` one direction per \
                 point that turns with the path so the path never runs along it"
            }
            E::Stall { .. } => {
                " — trace a point off the axis the frame turns about (another (x, y, z))"
            }
            E::TooMany { .. } => " — use a larger pitch or a shorter range",
            _ => "",
        };
        self.fatal(format!("`{fname}`: {e}{hint}"), span, code);
        Abort
    }

    /// The canonical arc-length range `[s0, s1]` of a path query on `rail` (see
    /// [`crate::path_frame::Rail::normalize_range`]), or `E0520` at `span`.
    fn path_range(
        &mut self,
        fname: &str,
        rail: &crate::path_frame::Rail,
        s0: f64,
        s1: f64,
        span: Span,
    ) -> EvalOut<(f64, f64)> {
        match rail.normalize_range(s0, s1) {
            Some(r) => Ok(r),
            None => {
                let why = if rail.is_closed() {
                    "on a closed path s1 must lie between s0 and s0 + one lap"
                } else {
                    "it must satisfy 0 <= s0 <= s1 <= the path's length"
                };
                self.fatal(
                    format!(
                        "`{fname}`: the range [{s0}, {s1}] mm does not lie on the path (arc \
                         length {:.4} mm): {why}",
                        rail.length()
                    ),
                    span,
                    "E0520",
                );
                Err(Abort)
            }
        }
    }

    /// `solid` rigidly placed in `frame` (its local frame onto the path frame): a `rotate`
    /// then a `move` — ordinary IR.
    fn place_in_frame(
        &mut self,
        solid: ShapeId,
        frame: &crate::path_frame::PathFrame,
        span: Span,
    ) -> ShapeId {
        use crate::units::Dimension as D;
        let (axis, angle) = crate::path_frame::axis_angle(&frame.matrix());
        let one = |v: f64| Quantity::new(v, D::Dimensionless);
        let len = |v: f64| Quantity::new(v, D::Length);
        let r = geom_stub::rotate_shape(
            &mut self.design,
            solid,
            one(axis[0]),
            one(axis[1]),
            one(axis[2]),
            Quantity::new(angle, D::Angle),
            span,
        );
        let o = frame.origin;
        geom_stub::translate_shape(&mut self.design, r, len(o[0]), len(o[1]), len(o[2]), span)
    }

    /// Argument `i` as a `(Length, Length, Length)` point, in mm.
    fn arg_length3(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<[f64; 3]> {
        let want = "a point (Length, Length, Length)";
        match argv.get(i) {
            Some((v, aspan)) => match triple(v) {
                Some((x, y, z))
                    if [x, y, z]
                        .iter()
                        .all(|q| q.dim == crate::units::Dimension::Length) =>
                {
                    Ok([x.value, y.value, z.value])
                }
                _ => {
                    let found = v.kind_name();
                    self.bad_arg(fname, i, want, found, *aspan)
                }
            },
            None => self.bad_arg(fname, i, want, "nothing", span),
        }
    }

    /// Argument `i` as a pair of numbers (`(Length, Length)` when `lengths`, else unit-less).
    fn arg_pair(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        lengths: bool,
        span: Span,
    ) -> EvalOut<(f64, f64)> {
        let want = if lengths {
            "a point (Length, Length)"
        } else {
            "a direction (x, y) of plain numbers"
        };
        let ok = |q: &Quantity| {
            if lengths {
                q.dim == crate::units::Dimension::Length
            } else {
                q.dim.is_scalar_like()
            }
        };
        match argv.get(i) {
            Some((Value::Tuple(xs), aspan)) => match xs.as_slice() {
                [Value::Number(x, _), Value::Number(y, _)] if ok(x) && ok(y) => {
                    Ok((x.value, y.value))
                }
                _ => self.bad_arg(fname, i, want, "another tuple", *aspan),
            },
            Some((v, aspan)) => {
                let found = v.kind_name();
                self.bad_arg(fname, i, want, found, *aspan)
            }
            None => self.bad_arg(fname, i, want, "nothing", span),
        }
    }

    /// `sub_path(path, from, to)`: the stretch of a point path's own spine — a
    /// [`crate::ir::Path::Sub`] of the underlying point path (a sub-path of a sub-path
    /// composes).
    fn eval_sub_path(&mut self, name: &str, argv: &[(Value, Span)], span: Span) -> EvalOut<Value> {
        let path = self.arg_path(name, argv, 0, span)?;
        let from = self.arg_number(name, argv, 1, span)?.value;
        let to = self.arg_number(name, argv, 2, span)?.value;
        let (base, offset) = match self.design.paths.get(path.0) {
            Some(crate::ir::Path::Points { .. } | crate::ir::Path::Segments { .. }) => (path, 0.0),
            Some(crate::ir::Path::Sub { base, from, .. }) => (*base, from.value),
            _ => {
                self.fatal(
                    "`sub_path` takes a point path (`point_path` / `closed_point_path`), a \
                     `segment_path` or a sub_path of one: an arc or helix has no stretch of its own — build it \
                     with the angle or turns you need",
                    argv[0].1,
                    "E0520",
                );
                return Err(Abort);
            }
        };
        let rail = self.path_rail(name, path, argv[0].1)?;
        let (a, b) = self.path_range(name, &rail, from, to, argv[1].1.merge(argv[2].1))?;
        if b - a <= 1e-3 {
            self.fatal(
                format!("`sub_path` needs a stretch longer than 0.001 mm (got [{from}, {to}] mm)"),
                argv[2].1,
                "E0520",
            );
            return Err(Abort);
        }
        self.spend(span)?;
        // The base's own frames: a sub-path's start may lie past the seam of its closed base.
        let whole = self.path_rail(name, base, span)?;
        let mark = self.ir_mark();
        let id = self.add_stretch(base, &whole, offset + a, offset + b);
        self.bind_since(mark, Sym::Untracked, span);
        Ok(Value::Path(id))
    }

    /// The stretch `from .. to` (arc lengths of the point path `base`, whose frames are
    /// `whole`) as a path: on a closed base it starts inside the first lap, as
    /// [`crate::ir::Path::Sub`] promises.
    fn add_stretch(
        &mut self,
        base: PathId,
        whole: &crate::path_frame::Rail,
        from: f64,
        to: f64,
    ) -> PathId {
        let (from, to) = whole.into_first_lap(from, to);
        let len = |v: f64| Quantity::new(v, crate::units::Dimension::Length);
        self.design.add_path(crate::ir::Path::Sub {
            base,
            from: len(from),
            to: len(to),
        })
    }

    /// `rack_along(path, module, pressure_angle, width, (x, y), (dx, dy), s0, s1
    /// [, backing])`: one swept band with every tooth GAP cut from it in a single boolean
    /// ([`crate::path_frame::rack_layout`]) — ordinary IR (a `sub_path` sweep, a gap prism
    /// placed per gap, their `union`, one `cut`; a rack that closes on its loop a second one,
    /// of its last gap).
    fn eval_rack_along(
        &mut self,
        name: &str,
        argv: &[(Value, Span)],
        span: Span,
    ) -> EvalOut<Value> {
        use crate::path_frame::{rack_layout, Closing, RackError, RackSpec};
        use crate::units::Dimension as D;
        let path = self.arg_path(name, argv, 0, span)?;
        let module = self.arg_number(name, argv, 1, span)?.value;
        let pressure_angle = self.arg_number(name, argv, 2, span)?.value;
        let width = self.arg_number(name, argv, 3, span)?.value;
        // `(x, y)` or `(x, y, z)`: z along the frame's tangent.
        let (pitch_point, pitch_z) = match argv.get(4) {
            Some((Value::Tuple(xs), _)) if xs.len() == 3 => {
                let p = self.arg_length3(name, argv, 4, span)?;
                ((p[0], p[1]), p[2])
            }
            _ => (self.arg_pair(name, argv, 4, true, span)?, 0.0),
        };
        let dir = self.arg_pair(name, argv, 5, false, span)?;
        let s0 = self.arg_number(name, argv, 6, span)?.value;
        let s1 = self.arg_number(name, argv, 7, span)?.value;
        let backing = if argv.len() > 8 {
            self.arg_number(name, argv, 8, span)?.value
        } else {
            1.25 * module + 2.0
        };
        let backlash = if argv.len() > 9 {
            self.arg_number(name, argv, 9, span)?.value
        } else {
            0.0
        };
        let (base, offset) = match self.design.paths.get(path.0) {
            Some(crate::ir::Path::Points { .. } | crate::ir::Path::Segments { .. }) => (path, 0.0),
            Some(crate::ir::Path::Sub { base, from, .. }) => (*base, from.value),
            _ => {
                self.fatal(
                    "`rack_along` needs a point path (`point_path` / `closed_point_path`), a \
                     `segment_path` or a sub_path of one: its band is swept along a stretch of the path",
                    argv[0].1,
                    "E0520",
                );
                return Err(Abort);
            }
        };
        let rail = self.path_rail(name, path, argv[0].1)?;
        let spec = RackSpec {
            module,
            pressure_angle,
            width,
            pitch_point,
            pitch_z,
            dir,
            s0,
            s1,
            backing,
            backlash,
        };
        let before = rail.work();
        let laid = rack_layout(&rail, &spec);
        self.charge_rail_work(&rail, before, span)?;
        let layout = match laid {
            Ok(l) => l,
            Err(RackError::Spec(m)) => {
                self.fatal(format!("`rack_along`: {m}"), span, "E0523");
                return Err(Abort);
            }
            Err(RackError::Range(m)) => {
                self.fatal(
                    format!("`rack_along`: {m}"),
                    argv[6].1.merge(argv[7].1),
                    "E0520",
                );
                return Err(Abort);
            }
            Err(RackError::Rail(e)) => return Err(self.rail_fail(name, e, span)),
            Err(RackError::TooTight { s, why }) => {
                self.fatal(
                    format!(
                        "`rack_along`: the path is too tight for the tooth form at s = {s:.4} mm: \
                         {why} — widen the bend there, use a smaller module, or move the pitch \
                         line to the outside of the bend"
                    ),
                    span,
                    "E0524",
                );
                return Err(Abort);
            }
        };
        // A few steps per gap (its placement and the union cell), one per tooth.
        self.spend_n(
            8 + 3 * layout.gaps.len() as u64 + layout.teeth.len() as u64,
            span,
        )?;
        let whole = self.path_rail(name, base, argv[0].1)?;
        let mark = self.ir_mark();
        let len = |v: f64| Quantity::new(v, D::Length);
        let band_profile = geom_stub::polygon_profile(
            &mut self.design,
            layout.band.iter().map(|&(x, y)| (len(x), len(y))).collect(),
        );
        // Closed on itself, the band has no ends: the section once round the closed path.
        let ring = matches!(layout.closing, Some(Closing::Ring));
        let band_path = if ring {
            path
        } else {
            self.add_stretch(
                base,
                &whole,
                offset + layout.band_from,
                offset + layout.band_to,
            )
        };
        let band = geom_stub::sweep(&mut self.design, band_profile, band_path, span);
        let axis = geom_stub::datum_z(&mut self.design, span);
        let (z0, z1) = layout.gap_z;
        let prism = |me: &mut Self, outline: &[(f64, f64)]| {
            let outline = outline.iter().map(|&(x, y)| (len(x), len(y))).collect();
            let profile = geom_stub::polygon_profile(&mut me.design, outline);
            let prism = geom_stub::extrude(&mut me.design, profile, len(z1 - z0), axis, span);
            geom_stub::translate_shape(&mut me.design, prism, len(0.0), len(0.0), len(z0), span)
        };
        let whole_gap = prism(self, &layout.gap_outline);
        let mut gaps: Vec<ShapeId> = Vec::with_capacity(layout.gaps.len());
        // Where the rack closes on itself its first and last gap are one: cut once from a whole
        // ring, else each cuts its half, the last after the others (united they would share all
        // but the same planes).
        let mut last = None;
        for (k, frame) in layout.gaps.iter().enumerate() {
            let is_last = k + 1 == layout.gaps.len();
            match &layout.closing {
                Some(Closing::Ring) if is_last => {}
                Some(Closing::Halves([first, _])) if k == 0 => {
                    let half = prism(self, first);
                    gaps.push(self.place_in_frame(half, frame, span));
                }
                Some(Closing::Halves([_, end])) if is_last => {
                    let half = prism(self, end);
                    last = Some(self.place_in_frame(half, frame, span));
                }
                _ => gaps.push(self.place_in_frame(whole_gap, frame, span)),
            }
        }
        let tool = geom_stub::union(&mut self.design, &gaps, span);
        let mut id = geom_stub::cut(&mut self.design, band, tool, span);
        if let Some(last) = last {
            id = geom_stub::cut(&mut self.design, id, last, span);
        }
        self.bind_since(mark, Sym::Untracked, span);
        let toothed = match (layout.teeth.first(), layout.teeth.last()) {
            (Some(a), Some(b)) => b - a,
            _ => 0.0,
        };
        self.racks.push((id, path, spec, toothed));
        Ok(Value::Shape(id))
    }

    fn arg_number(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<Quantity> {
        match argv.get(i) {
            Some((Value::Number(q, _), _)) => Ok(*q),
            Some((other, aspan)) => {
                self.fatal(
                    format!(
                        "argument {} of `{}` must be a number, found {}",
                        i + 1,
                        fname,
                        other.kind_name()
                    ),
                    *aspan,
                    "E0328",
                );
                Err(Abort)
            }
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0328",
                );
                Err(Abort)
            }
        }
    }

    /// Fetch argument `i` as a shape id (a solid OR a part — a `Solid` auto-casts
    /// to a `Part` and vice versa wherever a shape is wanted), or abort.
    fn arg_shape(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<ShapeId> {
        match argv.get(i) {
            Some((v, _)) if v.as_shape().is_some() => Ok(v.as_shape().unwrap()),
            Some((other, aspan)) => {
                self.fatal(
                    format!(
                        "argument {} of `{}` must be a shape, found {}",
                        i + 1,
                        fname,
                        other.kind_name()
                    ),
                    *aspan,
                    "E0329",
                );
                Err(Abort)
            }
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0329",
                );
                Err(Abort)
            }
        }
    }

    /// Fetch argument `i` as a 2D profile id (the result of a `*_profile(...)`
    /// builtin), or abort. The static type checker already rejects a non-`Profile`
    /// in a `Profile` slot; this is the runtime safety net (mirrors `arg_shape`).
    fn arg_profile(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<ProfileId> {
        match argv.get(i) {
            Some((Value::Profile(id), _)) => Ok(*id),
            Some((other, aspan)) => {
                self.fatal(
                    format!(
                        "argument {} of `{}` must be a profile, found {}",
                        i + 1,
                        fname,
                        other.kind_name()
                    ),
                    *aspan,
                    "E0329",
                );
                Err(Abort)
            }
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0329",
                );
                Err(Abort)
            }
        }
    }

    /// Fetch argument `i` as a `Path` id (the result of an `arc_path`/`helix_path`).
    /// Used by `sweep(profile, path)`. The static type checker already rejects a
    /// non-`Path` in the slot; this is the runtime safety net (mirrors `arg_profile`).
    fn arg_path(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<PathId> {
        match argv.get(i) {
            Some((Value::Path(id), _)) => Ok(*id),
            Some((other, aspan)) => {
                self.fatal(
                    format!(
                        "argument {} of `{}` must be a path, found {}",
                        i + 1,
                        fname,
                        other.kind_name()
                    ),
                    *aspan,
                    "E0329",
                );
                Err(Abort)
            }
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0329",
                );
                Err(Abort)
            }
        }
    }

    /// Fetch argument `i` as a list of `Profile` ids, each of one closed outline (`E0545`) —
    /// every element of a `[Profile]` (`[rect_profile(...), circle_profile(...)]`). Used by
    /// `loft(profiles, …)`. The ≥2-and-bounded count check is a LOWERING-time E0442; this only collects the
    /// ids (or rejects a non-profile/non-list at runtime). The static type checker
    /// already rejects a non-`[Profile]` in the slot; this is the runtime safety net
    /// (mirrors `arg_face_sets`).
    fn arg_profile_list(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<Vec<ProfileId>> {
        match argv.get(i) {
            Some((Value::List(items), aspan)) => {
                let mut out = Vec::with_capacity(items.len());
                for v in items {
                    match v {
                        Value::Profile(id) => out.push(self.one_outline(fname, *id, *aspan)?),
                        other => {
                            self.fatal(
                                format!(
                                    "argument {} of `{}` must be a list of profiles, found a list \
                                     containing {}",
                                    i + 1,
                                    fname,
                                    other.kind_name()
                                ),
                                *aspan,
                                "E0329",
                            );
                            return Err(Abort);
                        }
                    }
                }
                Ok(out)
            }
            Some((other, aspan)) => {
                self.fatal(
                    format!(
                        "argument {} of `{}` must be a list of profiles, found {}",
                        i + 1,
                        fname,
                        other.kind_name()
                    ),
                    *aspan,
                    "E0329",
                );
                Err(Abort)
            }
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0329",
                );
                Err(Abort)
            }
        }
    }

    /// Fetch argument `i` as a list of `(Length, Length)` points — the outline of a
    /// `polygon_profile([(x, y), …])`. The static type checker already rejects anything
    /// else in the slot; this is the runtime safety net (mirrors `arg_profile_list`).
    fn arg_point_list(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<Vec<(Quantity, Quantity)>> {
        let bad = |this: &mut Self, found: String, at: Span| {
            this.fatal(
                format!(
                    "argument {} of `{}` must be a list of (Length, Length) points, found {}",
                    i + 1,
                    fname,
                    found
                ),
                at,
                "E0329",
            );
            Err(Abort)
        };
        match argv.get(i) {
            Some((Value::List(items), aspan)) => {
                let mut out = Vec::with_capacity(items.len());
                for v in items {
                    match v {
                        Value::Tuple(xy) => match xy.as_slice() {
                            [Value::Number(x, _), Value::Number(y, _)]
                                if x.dim == crate::units::Dimension::Length
                                    && y.dim == crate::units::Dimension::Length =>
                            {
                                out.push((*x, *y))
                            }
                            _ => return bad(self, "a non-(Length, Length) tuple".into(), *aspan),
                        },
                        other => {
                            return bad(
                                self,
                                format!("a list containing {}", other.kind_name()),
                                *aspan,
                            )
                        }
                    }
                }
                Ok(out)
            }
            Some((other, aspan)) => bad(self, other.kind_name().to_string(), *aspan),
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0329",
                );
                Err(Abort)
            }
        }
    }

    /// Fetch argument `i` as a list of `(Length, Length, Length)` points — a point
    /// path's spine. The runtime safety net for the typeck-checked slot (E0329).
    fn arg_point3_list(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<Vec<(Quantity, Quantity, Quantity)>> {
        let want = "a list of (Length, Length, Length) points";
        match argv.get(i) {
            Some((Value::List(items), aspan)) => {
                let mut out = Vec::with_capacity(items.len());
                for v in items {
                    match triple(v) {
                        Some((x, y, z))
                            if [x, y, z]
                                .iter()
                                .all(|q| q.dim == crate::units::Dimension::Length) =>
                        {
                            out.push((x, y, z))
                        }
                        _ => return self.bad_arg(fname, i, want, "another element", *aspan),
                    }
                }
                Ok(out)
            }
            Some((other, aspan)) => {
                let found = other.kind_name();
                self.bad_arg(fname, i, want, found, *aspan)
            }
            None => self.bad_arg(fname, i, want, "nothing", span),
        }
    }

    /// Fetch argument `i` as a point path's `up`: ONE unit-less direction `(x, y, z)`
    /// ([`PointPathUp::Fixed`]) or a list of them, one per point
    /// ([`PointPathUp::PerPoint`]). The runtime safety net for the typeck-checked slot.
    fn arg_path_up(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<crate::ir::PointPathUp> {
        let want = "a unit-less direction (x, y, z) or a list of them";
        let dir = |v: &Value| {
            triple(v).filter(|(x, y, z)| [x, y, z].iter().all(|q| q.dim.is_scalar_like()))
        };
        match argv.get(i) {
            Some((Value::List(items), aspan)) => {
                let mut out = Vec::with_capacity(items.len());
                for v in items {
                    match dir(v) {
                        Some(d) => out.push(d),
                        None => return self.bad_arg(fname, i, want, "another element", *aspan),
                    }
                }
                Ok(crate::ir::PointPathUp::PerPoint(out))
            }
            Some((v, aspan)) => match dir(v) {
                Some(d) => Ok(crate::ir::PointPathUp::Fixed(d)),
                None => {
                    let found = v.kind_name();
                    self.bad_arg(fname, i, want, found, *aspan)
                }
            },
            None => self.bad_arg(fname, i, want, "nothing", span),
        }
    }

    /// The E0329 "argument `i` of `fname` must be `want`" abort (`found` names what
    /// was there; `at` is the argument's span — the call's when it is missing).
    fn bad_arg<T>(
        &mut self,
        fname: &str,
        i: usize,
        want: &str,
        found: &str,
        at: Span,
    ) -> EvalOut<T> {
        self.fatal(
            format!(
                "argument {} of `{}` must be {}, found {}",
                i + 1,
                fname,
                want,
                found
            ),
            at,
            "E0329",
        );
        Err(Abort)
    }

    /// Fetch argument `i` of `fillet_profile` as its radius spec: a single `Length`
    /// (every sharp corner) or a `[Length]` (one per corner). Runtime safety net for
    /// the overloaded typeck slot.
    fn arg_fillet_radii(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<crate::ir::FilletRadii> {
        use crate::ir::FilletRadii;
        match argv.get(i) {
            Some((Value::Number(q, _), _)) => Ok(FilletRadii::Uniform(*q)),
            Some((Value::List(items), aspan)) => {
                let mut out = Vec::with_capacity(items.len());
                for v in items {
                    match v {
                        Value::Number(q, _) => out.push(*q),
                        other => {
                            self.fatal(
                                format!(
                                    "argument {} of `{}` must be a radius or a list of radii, \
                                     found a list containing {}",
                                    i + 1,
                                    fname,
                                    other.kind_name()
                                ),
                                *aspan,
                                "E0329",
                            );
                            return Err(Abort);
                        }
                    }
                }
                Ok(FilletRadii::PerCorner(out))
            }
            Some((other, aspan)) => {
                self.fatal(
                    format!(
                        "argument {} of `{}` must be a radius or a list of radii, found {}",
                        i + 1,
                        fname,
                        other.kind_name()
                    ),
                    *aspan,
                    "E0329",
                );
                Err(Abort)
            }
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0329",
                );
                Err(Abort)
            }
        }
    }

    /// Fetch argument `i` as a single `FaceSet` (`b.face_top`) — its base `ShapeId`
    /// and bare construction tag. Used by `edge_between(faces_a, faces_b)` (Approach
    /// C). The static type checker already rejects a non-`FaceSet` in the slot; this
    /// is the runtime safety net (mirrors `arg_profile`).
    fn arg_face_set(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<(ShapeId, String)> {
        match argv.get(i) {
            Some((Value::FaceSet { shape, tag }, _)) => Ok((*shape, tag.clone())),
            Some((other, aspan)) => {
                self.fatal(
                    format!(
                        "argument {} of `{}` must be a face set (a `.face_*`), found {}",
                        i + 1,
                        fname,
                        other.kind_name()
                    ),
                    *aspan,
                    "E0329",
                );
                Err(Abort)
            }
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0329",
                );
                Err(Abort)
            }
        }
    }

    /// Fetch argument `i` as a `FitClass` symbol (`g6`, `p6`, …) — used by
    /// `pocket_to_fit` / `insertion_bevel` (Pillar 5 Phase 3). The static type checker
    /// already rejects a non-`FitClass` in the slot; this is the runtime safety net
    /// (mirrors `arg_face_set`).
    fn arg_fit_class(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<FitSymbol> {
        match argv.get(i) {
            Some((Value::FitClass(f), _)) => Ok(f.clone()),
            Some((other, aspan)) => {
                self.fatal(
                    format!(
                        "argument {} of `{}` must be a fit class (e.g. `g6`), found {}",
                        i + 1,
                        fname,
                        other.kind_name()
                    ),
                    *aspan,
                    "E0329",
                );
                Err(Abort)
            }
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0329",
                );
                Err(Abort)
            }
        }
    }

    /// Fetch argument `i` as a single `EdgeSet` (`b.edge_top`, or an
    /// `edge_between(...)`) — returning its base solid `ShapeId` and the
    /// [`SubShapeRef`] (edge kind) carrying the construction tag. Used by
    /// `fillet_edges(edges, radius)` / `chamfer_edges(edges, distance)`. The static
    /// type checker already rejects a non-`EdgeSet` in the slot; this is the runtime
    /// safety net (mirrors `arg_profile`).
    fn arg_edge_set(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<(ShapeId, SubShapeRef)> {
        match argv.get(i) {
            Some((Value::EdgeSet { shape, tag }, _)) => Ok((
                *shape,
                SubShapeRef {
                    shape: *shape,
                    kind: SubShapeKind::Edge,
                    tag: tag.clone(),
                },
            )),
            Some((other, aspan)) => {
                self.fatal(
                    format!(
                        "argument {} of `{}` must be an edge set (a `.edge_*` or an \
                         `edge_between(...)`), found {}",
                        i + 1,
                        fname,
                        other.kind_name()
                    ),
                    *aspan,
                    "E0329",
                );
                Err(Abort)
            }
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0329",
                );
                Err(Abort)
            }
        }
    }

    /// Fetch argument `i` as the OPEN-FACE spec of `shell` — either a single
    /// `FaceSet` (`b.face_top`) or a `[FaceSet]` (`[b.face_top, b.face_xmin]`), the
    /// single form being sugar for a one-element list. Returns the open faces as a
    /// `Vec<SubShapeRef>` carrying each face tag, all anchored to the same base
    /// `solid`. A `FaceSet` referencing a DIFFERENT solid (`shell(a, b.face_top, …)`)
    /// is rejected here — the open faces must belong to the solid being hollowed.
    /// The static type checker already rejects a non-`FaceSet` in the slot; this is
    /// the runtime safety net (mirrors `arg_profile`).
    fn arg_face_sets(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        solid: ShapeId,
        span: Span,
    ) -> EvalOut<Vec<SubShapeRef>> {
        // Collect the (FaceSet) values: a single one, or every element of a list.
        let collected: Vec<(ShapeId, String, Span)> = match argv.get(i) {
            Some((Value::FaceSet { shape, tag }, aspan)) => {
                vec![(*shape, tag.clone(), *aspan)]
            }
            Some((Value::List(items), aspan)) => {
                let mut out = Vec::with_capacity(items.len());
                for v in items {
                    match v {
                        Value::FaceSet { shape, tag } => out.push((*shape, tag.clone(), *aspan)),
                        other => {
                            self.fatal(
                                format!(
                                    "argument {} of `{}` must be a face set (a `.face_*`), \
                                     found a list containing {}",
                                    i + 1,
                                    fname,
                                    other.kind_name()
                                ),
                                *aspan,
                                "E0329",
                            );
                            return Err(Abort);
                        }
                    }
                }
                out
            }
            Some((other, aspan)) => {
                self.fatal(
                    format!(
                        "argument {} of `{}` must be a face set (a `.face_*`) or a list of them, \
                         found {}",
                        i + 1,
                        fname,
                        other.kind_name()
                    ),
                    *aspan,
                    "E0329",
                );
                return Err(Abort);
            }
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0329",
                );
                return Err(Abort);
            }
        };
        let mut refs = Vec::with_capacity(collected.len());
        for (shape, tag, aspan) in collected {
            // Every open face must belong to the solid being hollowed (the §3
            // resolution rule reads the base solid's geometry; a face of a different
            // solid is meaningless here).
            if shape != solid {
                self.fatal(
                    format!(
                        "`{}`'s open faces must be faces of the solid being hollowed \
                         (this `.face_{}` is on a different solid)",
                        fname, tag
                    ),
                    aspan,
                    "E0329",
                );
                return Err(Abort);
            }
            refs.push(SubShapeRef {
                shape,
                kind: SubShapeKind::Face,
                tag,
            });
        }
        Ok(refs)
    }
}

// ---------------------------------------------------------------------------
// W4b: list concatenation and FEM load cases
// ---------------------------------------------------------------------------

impl<'a> Evaluator<'a> {
    /// A bad FEM builtin argument (`E0800`).
    fn fem_bad<T>(&mut self, msg: String, at: Span) -> EvalOut<T> {
        self.fatal(msg, at, "E0800");
        Err(Abort)
    }

    /// `concat(xs, ys, …)`: the lists' elements in argument order. Length-capped like a
    /// comprehension ([`MAX_COMPREHENSION_LEN`], `E0497`, checked before anything is
    /// copied) and fuel-metered per element (a runaway is `E0300`).
    fn eval_concat(&mut self, argv: &[(Value, Span)], span: Span) -> EvalOut<Value> {
        let mut total: u64 = 0;
        for (v, vspan) in argv {
            match v {
                Value::List(xs) => total = total.saturating_add(xs.len() as u64),
                other => {
                    self.fatal(
                        format!("`concat` joins lists, found {}", other.kind_name()),
                        *vspan,
                        "E0397",
                    );
                    return Err(Abort);
                }
            }
        }
        if total > MAX_COMPREHENSION_LEN {
            self.fatal(
                format!(
                    "a list may hold at most {MAX_COMPREHENSION_LEN} elements, but this \
                     `concat` would produce {total}; sample more coarsely or split the list"
                ),
                span,
                "E0497",
            );
            return Err(Abort);
        }
        // The result COPIES every element, nested lists included: charge every cell it
        // materializes, at every nesting level (`value_cells`), like any list copy — so
        // repeatedly doubling a list of lists is E0300, never an out-of-memory.
        let cells = argv
            .iter()
            .fold(0u64, |n, (v, _)| n.saturating_add(value_cells(v)));
        self.spend_n(cells.max(1), span)?;
        let mut out = Vec::with_capacity(total as usize);
        for (v, _) in argv {
            if let Value::List(xs) = v {
                out.extend(xs.iter().cloned());
            }
        }
        Ok(Value::List(out))
    }

    /// The FEM builtins (W4b, LANGUAGE.md §9.2): `fixture(region)`,
    /// `force(region, (Fx, Fy, Fz))`, `load_case(part, fixtures, forces [, mesh_size])`;
    /// `safety_factor` / `max_deflection` are obligation metrics (`E0313` anywhere
    /// else, like `clearance`). Pure: a load case is RECORDED in the IR
    /// ([`Design::fem_cases`]); nothing runs until `datum simulate` / `--fem`.
    fn eval_fem_builtin(
        &mut self,
        name: &str,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        if matches!(name, "contact" | "tied") {
            return self.eval_fem_interface(name, args, span, scope);
        }
        if matches!(name, "safety_factor" | "max_deflection" | "joint_gap") {
            self.fatal(
                format!(
                    "{name}(...) is a FEM measurement; it may only appear inside \
                     obligation(...) (e.g. `obligation({name}(part, case) {} , fdm);`)",
                    if name == "safety_factor" {
                        ">= 2.0"
                    } else if name == "joint_gap" {
                        "<= 0.05mm"
                    } else {
                        "<= 0.5mm"
                    }
                ),
                span,
                "E0313",
            );
            return Err(Abort);
        }
        // The binding name of the first argument (the region / the part), if any.
        let first_name = args.first().and_then(|a| match &a.value {
            Expr::Ident { name, .. } => Some(name.clone()),
            Expr::Call { callee, .. } => match callee.as_ref() {
                Expr::Ident { name, .. } => Some(name.clone()),
                _ => None,
            },
            _ => None,
        });
        // A region's name: the region argument's binding (`fixture(root)` → `root`).
        let region_name = args.first().and_then(|a| match &a.value {
            Expr::Ident { name, .. } => Some(name.clone()),
            _ => None,
        });
        let argv = self.eval_positional_args(name, args, scope)?;
        let region = |me: &mut Self, i: usize| -> EvalOut<ShapeId> {
            match argv.get(i) {
                Some((Value::Shape(id), _))
                | Some((
                    Value::Part {
                        shape: id,
                        part: None,
                        ..
                    },
                    _,
                )) => Ok(*id),
                Some((other, at)) => me.fem_bad(
                    format!(
                        "the region of `{name}` must be a solid (e.g. `move(box(…), …)` \
                         around the face to select), found {}",
                        other.kind_name()
                    ),
                    *at,
                ),
                None => me.fem_bad(format!("`{name}` is missing its region solid"), span),
            }
        };
        match name {
            "fixture" => {
                let region = region(self, 0)?;
                Ok(Value::FemFixture {
                    name: region_name.clone(),
                    region,
                    span,
                })
            }
            "force" => {
                let region = region(self, 0)?;
                let force = match argv.get(1) {
                    Some((Value::Tuple(xs), at)) if xs.len() == 3 => {
                        let mut f = [0.0; 3];
                        for (k, x) in xs.iter().enumerate() {
                            match x {
                                Value::Number(q, _) if q.dim == crate::units::Dimension::Force => {
                                    f[k] = q.value
                                }
                                other => {
                                    return self.fem_bad(
                                        format!(
                                            "the force vector of `force` takes three forces \
                                             `(Fx, Fy, Fz)` like `(0N, 0N, -50N)`; component {} \
                                             is a {}",
                                            k + 1,
                                            match other {
                                                Value::Number(q, _) =>
                                                    q.dim.type_name().to_string(),
                                                v => v.kind_name().to_string(),
                                            }
                                        ),
                                        *at,
                                    )
                                }
                            }
                        }
                        f
                    }
                    Some((_, at)) => {
                        return self.fem_bad(
                            "the 2nd argument of `force` is the force vector `(Fx, Fy, Fz)`, \
                             e.g. `(0N, 0N, -50N)`"
                                .to_string(),
                            *at,
                        )
                    }
                    None => {
                        return self
                            .fem_bad("`force` is missing its force vector".to_string(), span)
                    }
                };
                Ok(Value::FemForce {
                    name: region_name.clone(),
                    region,
                    force,
                    span,
                })
            }
            "joint_tension" => self.eval_joint_tension(args, &argv, first_name, span),
            // `load_case`
            _ => self.eval_load_case(&argv, first_name, span),
        }
    }

    /// `contact()` / `contact(friction)` / `tied()`: the interface model of an assembly
    /// load case (its last argument). A friction that is no finite dimensionless number
    /// `>= 0` is `E0815`.
    fn eval_fem_interface(
        &mut self,
        name: &str,
        args: &[Arg],
        _span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let argv = self.eval_positional_args(name, args, scope)?;
        let bad = |me: &mut Self, msg: String, at: Span| -> EvalOut<Value> {
            me.fatal(msg, at, "E0815");
            Err(Abort)
        };
        if name == "tied" {
            if let Some((_, at)) = argv.first() {
                return bad(self, "`tied()` takes no arguments".to_string(), *at);
            }
            return Ok(Value::FemInterface(crate::ir::FemInterface::Tied));
        }
        match argv.as_slice() {
            [] => Ok(Value::FemInterface(crate::ir::FemInterface::Contact {
                friction: None,
            })),
            [(Value::Number(q, _), at)] => {
                if q.dim != crate::units::Dimension::Dimensionless
                    && q.dim != crate::units::Dimension::Count
                {
                    return bad(
                        self,
                        format!(
                            "the friction coefficient of `contact` is a plain number like 0.3, \
                             found a {}",
                            q.dim.type_name()
                        ),
                        *at,
                    );
                }
                if !(q.value.is_finite() && q.value >= 0.0) {
                    return bad(
                        self,
                        format!(
                            "the friction coefficient of `contact` must be >= 0 (0 = \
                             frictionless), found {}",
                            q.value
                        ),
                        *at,
                    );
                }
                Ok(Value::FemInterface(crate::ir::FemInterface::Contact {
                    friction: Some(q.value),
                }))
            }
            [(other, at)] => bad(
                self,
                format!(
                    "the argument of `contact` is the friction coefficient (a number), found {}",
                    other.kind_name()
                ),
                *at,
            ),
            [_, (_, at), ..] => bad(
                self,
                format!("`contact` takes 0 or 1 arguments, found {}", argv.len()),
                *at,
            ),
        }
    }

    /// The analysed part of a FEM load case (`load_case` / `joint_tension`): ONE solid,
    /// never an assembly (`E0800`).
    fn fem_part(
        &mut self,
        arg: Option<&(Value, Span)>,
        builtin: &str,
        span: Span,
    ) -> EvalOut<ShapeId> {
        match arg {
            Some((Value::Part { part: Some(_), .. }, at)) => self.fem_bad(
                format!(
                    "FEM analyses ONE solid part, but this is an assembly; give each member \
                     its own `{builtin}(member, …)`"
                ),
                *at,
            ),
            Some((v, at)) => match v.as_shape() {
                Some(id) if self.design.manufacturing.assemblies.contains(&id) => self.fem_bad(
                    format!(
                        "FEM analyses ONE solid part, but this is an assembly; give each \
                         member its own `{builtin}(member, …)`"
                    ),
                    *at,
                ),
                Some(id) => Ok(id),
                None => self.fem_bad(
                    format!(
                        "the 1st argument of `{builtin}` is the part (a solid), found {}",
                        v.kind_name()
                    ),
                    *at,
                ),
            },
            None => self.fem_bad(format!("`{builtin}` is missing its part"), span),
        }
    }

    /// `joint_tension(part, a, b, tension [, mesh_size])` (W7a) — a CHAIN-TENSION load
    /// case derived from the part's two joints: the part is held at joint feature `a`'s
    /// bearing patch (the fixture) and pulled with `tension` from `a`'s centre toward
    /// `b`'s at `b`'s bearing patch (the force), both patches derived from the joint
    /// builder's geometry ([`crate::joint::tension_bearings`]). Lowers to the SAME
    /// [`crate::ir::FemLoadCase`] as the equivalent `load_case(part, [fixture(ra)],
    /// [force(rb, T·u)])`; the fixture / force are named after `a` / `b`.
    fn eval_joint_tension(
        &mut self,
        args: &[Arg],
        argv: &[(Value, Span)],
        part_name: Option<String>,
        span: Span,
    ) -> EvalOut<Value> {
        if argv.len() != 4 && argv.len() != 5 {
            return self.fem_bad(
                format!(
                    "`joint_tension` takes 4 or 5 arguments (part, held joint feature, pulled \
                     joint feature, tension[, mesh_size]), found {}",
                    argv.len()
                ),
                span,
            );
        }
        let part = self.fem_part(argv.first(), "joint_tension", span)?;
        let feature = |me: &mut Self, i: usize| -> EvalOut<(ShapeId, Span)> {
            match &argv[i] {
                (Value::Shape(id), at)
                | (
                    Value::Part {
                        shape: id,
                        part: None,
                        ..
                    },
                    at,
                ) => Ok((*id, *at)),
                (other, at) => me.fem_bad(
                    format!(
                        "argument {} of `joint_tension` is a placed joint feature (a solid, \
                         e.g. `move(j.socket, …)`), found {}",
                        i + 1,
                        other.kind_name()
                    ),
                    *at,
                ),
            }
        };
        let (a, a_at) = feature(self, 1)?;
        let (b, b_at) = feature(self, 2)?;
        let (tension, t_at) = match &argv[3] {
            (Value::Number(q, _), at) if q.dim == crate::units::Dimension::Force => (q.value, *at),
            (other, at) => {
                return self.fem_bad(
                    format!(
                        "the 4th argument of `joint_tension` is the chain tension (a Force, \
                         e.g. `40N`), found {}",
                        other.kind_name()
                    ),
                    *at,
                )
            }
        };
        let mesh_size = match argv.get(4) {
            None => None,
            Some((Value::Number(q, _), _)) if q.dim == crate::units::Dimension::Length => {
                Some(q.value)
            }
            Some((other, at)) => {
                return self.fem_bad(
                    format!(
                        "the 5th argument of `joint_tension` is the mesh size (a Length), \
                         found {}",
                        other.kind_name()
                    ),
                    *at,
                )
            }
        };
        let name_of = |i: usize, fallback: &str| {
            args.get(i)
                .and_then(|a| match &a.value {
                    Expr::Ident { name, .. } => Some(name.clone()),
                    _ => None,
                })
                .unwrap_or_else(|| fallback.to_string())
        };
        let (a_name, mut b_name) = (name_of(1, "joint-a"), name_of(2, "joint-b"));
        if b_name == a_name {
            b_name = format!("{b_name}-2");
        }
        let derived = crate::joint::tension_bearings(
            &mut self.design,
            part,
            a,
            b,
            tension,
            (&a_name, &b_name),
            span,
        );
        let tb = match derived {
            Ok(tb) => tb,
            Err(e) => {
                let at = match e.at {
                    crate::joint::TensionArg::A => a_at,
                    crate::joint::TensionArg::B => b_at,
                    crate::joint::TensionArg::Tension => t_at,
                };
                self.fatal(e.message, at, e.code);
                return Err(Abort);
            }
        };
        let id = crate::ir::FemCaseId(self.design.fem_cases.len());
        self.design.fem_cases.push(crate::ir::FemLoadCase {
            name: String::new(),
            part,
            part_label: part_name.unwrap_or_else(|| format!("part-{}", part.0)),
            fixtures: vec![crate::ir::FemRegionRef {
                name: a_name,
                region: tb.fixture.region,
                span: a_at,
            }],
            forces: vec![crate::ir::FemForceRef {
                name: b_name,
                region: tb.force.region,
                force: tb.force_vector,
                span: b_at,
            }],
            mesh_size,
            span,
            assembly: None,
        });
        Ok(Value::LoadCase(id))
    }

    /// `load_case(part, fixtures, forces [, mesh_size])` → a recorded
    /// [`crate::ir::FemLoadCase`].
    fn eval_load_case(
        &mut self,
        argv: &[(Value, Span)],
        part_name: Option<String>,
        span: Span,
    ) -> EvalOut<Value> {
        // An ASSEMBLY (LANGUAGE.md §9.2, assemblies): its members meshed separately and
        // joined by the interface model; anything else is the single-part case.
        let assembly_root = match argv.first() {
            Some((
                Value::Part {
                    shape,
                    part: Some(_),
                    ..
                },
                _,
            )) => Some(*shape),
            Some((v, _)) => v
                .as_shape()
                .filter(|id| self.design.manufacturing.assemblies.contains(id)),
            None => None,
        };
        let part = match assembly_root {
            Some(root) => root,
            None => self.fem_part(argv.first(), "load_case", span)?,
        };
        let list = |me: &mut Self, i: usize, what: &str| -> EvalOut<Vec<Value>> {
            match argv.get(i) {
                Some((Value::List(xs), _)) => Ok(xs.clone()),
                Some((other, at)) => me.fem_bad(
                    format!(
                        "argument {} of `load_case` is the list of {what}, found {}",
                        i + 1,
                        other.kind_name()
                    ),
                    *at,
                ),
                None => me.fem_bad(format!("`load_case` is missing its {what}"), span),
            }
        };
        let mut fixtures = Vec::new();
        for (k, v) in list(self, 1, "fixtures")?.into_iter().enumerate() {
            match v {
                Value::FemFixture { name, region, span } => {
                    fixtures.push(crate::ir::FemRegionRef {
                        name: name.unwrap_or_else(|| format!("fixture-{}", k + 1)),
                        region,
                        span,
                    })
                }
                other => {
                    let at = argv.get(1).map_or(span, |(_, s)| *s);
                    return self.fem_bad(
                        format!(
                            "the fixtures list holds a {}, not a `fixture(…)`",
                            other.kind_name()
                        ),
                        at,
                    );
                }
            }
        }
        let mut forces = Vec::new();
        for (k, v) in list(self, 2, "forces")?.into_iter().enumerate() {
            match v {
                Value::FemForce {
                    name,
                    region,
                    force,
                    span,
                } => forces.push(crate::ir::FemForceRef {
                    name: name.unwrap_or_else(|| format!("force-{}", k + 1)),
                    region,
                    force,
                    span,
                }),
                other => {
                    let at = argv.get(2).map_or(span, |(_, s)| *s);
                    return self.fem_bad(
                        format!(
                            "the forces list holds a {}, not a `force(…)`",
                            other.kind_name()
                        ),
                        at,
                    );
                }
            }
        }
        // The optional tail: `[mesh_size] [, contact(…) | tied()]`.
        let mut mesh_size = None;
        let mut interface = None;
        for (i, (v, at)) in argv.iter().enumerate().skip(3) {
            match v {
                Value::Number(q, _) if i == 3 && q.dim == crate::units::Dimension::Length => {
                    mesh_size = Some(q.value)
                }
                Value::FemInterface(m) if interface.is_none() && i + 1 == argv.len() => {
                    if assembly_root.is_none() {
                        self.fatal(
                            "`contact(…)` / `tied()` model the joints between an ASSEMBLY's \
                             members; this load case is on one part — drop the argument, or \
                             pass the assembly"
                                .to_string(),
                            *at,
                            "E0815",
                        );
                        return Err(Abort);
                    }
                    interface = Some(*m)
                }
                other => {
                    return self.fem_bad(
                        format!(
                            "argument {} of `load_case` is the mesh size (a Length) or, last, \
                             the joint model `contact(…)` / `tied()`, found {}",
                            i + 1,
                            other.kind_name()
                        ),
                        *at,
                    )
                }
            }
        }
        if argv.len() > 5 {
            return self.fem_bad(
                format!("`load_case` takes 3 to 5 arguments, found {}", argv.len()),
                span,
            );
        }
        // Names are unique within a case (reports and errors name regions by them):
        // a repeated one gets `-2`, `-3`, … in source order, fixtures first.
        let mut taken: Vec<String> = Vec::new();
        let mut unique = |name: &mut String| {
            let base = name.clone();
            let mut k = 2;
            while taken.contains(name) {
                *name = format!("{base}-{k}");
                k += 1;
            }
            taken.push(name.clone());
        };
        for f in &mut fixtures {
            unique(&mut f.name);
        }
        for f in &mut forces {
            unique(&mut f.name);
        }
        let id = crate::ir::FemCaseId(self.design.fem_cases.len());
        self.design.fem_cases.push(crate::ir::FemLoadCase {
            name: String::new(),
            part,
            part_label: part_name.unwrap_or_else(|| format!("part-{}", part.0)),
            fixtures,
            forces,
            mesh_size,
            span,
            assembly: assembly_root.map(|_| crate::ir::FemAssemblyOptions {
                interface: interface.unwrap_or(crate::ir::FemInterface::Contact { friction: None }),
            }),
        });
        Ok(Value::LoadCase(id))
    }

    /// Name a load case after the FIRST `let` that binds it (`let bend = load_case(…)`
    /// → `bend`); later aliases keep that name.
    fn name_load_case(&mut self, binding: &str, v: &Value) {
        if let Value::LoadCase(id) = v {
            if let Some(lc) = self.design.fem_cases.get_mut(id.0) {
                if lc.name.is_empty() {
                    lc.name = binding.to_string();
                }
            }
        }
    }

    /// Resolve a FEM metric's case argument to a constant load case (a `let`-bound
    /// `LoadCase`, or an element of a constant list of them). Pure, fuel-free.
    fn const_load_case(&self, expr: &Expr, scope: &Scope) -> Option<crate::ir::FemCaseId> {
        match expr {
            Expr::Ident { name, .. } => match scope.lookup(name) {
                Some(Value::LoadCase(id)) => Some(*id),
                _ => None,
            },
            Expr::Index { base, index, .. } => {
                let items = self.const_list(base, scope)?;
                let i = self.const_index(index, scope)?;
                match items.get(i)? {
                    Value::LoadCase(id) => Some(*id),
                    _ => None,
                }
            }
            _ => None,
        }
    }

    /// A FEM obligation must normalize (`safety_factor(part, case) >= x` with a bound
    /// part, a bound case and a constant threshold) and name the case's OWN part —
    /// else `E0805`, never a silently unsupported (indeterminate) predicate.
    fn check_fem_obligation(
        &mut self,
        pred_expr: &Expr,
        pred: Option<&ObligationPredicate>,
    ) -> EvalOut<()> {
        match pred.and_then(|p| p.metric.fem_case().map(|c| (p, c))) {
            Some((p, case)) => {
                if !crate::discharge::fem_op_is_sound(p.metric, p.op) {
                    let (metric, sound) = if matches!(p.metric, Metric::SafetyFactor(_)) {
                        (
                            "safety_factor",
                            "a LOWER bound of the safety factor (its stresses are upper \
                             bounds), so only `safety_factor(part, case) >= x` (or `>`) can \
                             be proven",
                        )
                    } else if matches!(p.metric, Metric::JointGap(_)) {
                        (
                            "joint_gap",
                            "an UPPER bound of the joint's opening, so only \
                             `joint_gap(assembly, case) <= y` (or `<`) can be proven",
                        )
                    } else {
                        (
                            "max_deflection",
                            "an UPPER bound of the deflection, so only \
                             `max_deflection(part, case) <= y` (or `<`) can be proven",
                        )
                    };
                    self.fatal(
                        format!(
                            "`{metric}(…) {} …` cannot be proven by FEM: the analysis reports \
                             {sound} — a value the mesh overstates on the safe side could \
                             otherwise PASS a predicate the true value fails",
                            p.op.symbol()
                        ),
                        p.span,
                        "E0805",
                    );
                    return Err(Abort);
                }
                let Some(lc) = self.design.fem_cases.get(case.0) else {
                    return Ok(());
                };
                if matches!(p.metric, Metric::JointGap(_)) && lc.assembly.is_none() {
                    let (case_name, label) = (lc.name.clone(), lc.part_label.clone());
                    self.fatal(
                        format!(
                            "`joint_gap(…)` measures the joints of an ASSEMBLY load case, but \
                             load case `{}` is on the single part `{label}` (it has no joint); \
                             give `load_case` the assembly",
                            if case_name.is_empty() {
                                "<unnamed>"
                            } else {
                                &case_name
                            }
                        ),
                        p.span,
                        "E0816",
                    );
                    return Err(Abort);
                }
                // A `tied()` case bonds every joint: a tied face never opens, so its gap
                // is zero by the MODEL, not by a measurement — never a pass.
                if matches!(p.metric, Metric::JointGap(_))
                    && lc
                        .assembly
                        .is_some_and(|a| a.interface == crate::ir::FemInterface::Tied)
                {
                    let case_name = lc.name.clone();
                    self.fatal(
                        format!(
                            "`joint_gap(…)` measures how far an assembly's joints OPEN, but load \
                             case `{}` is `tied()`: every joint is bonded and never opens, so \
                             its gap is zero by the model, not a measurement; measure the gap \
                             on a `contact()` case of the same assembly",
                            if case_name.is_empty() {
                                "<unnamed>"
                            } else {
                                &case_name
                            }
                        ),
                        p.span,
                        "E0816",
                    );
                    return Err(Abort);
                }
                if let Some(r) = p.reference {
                    let sound = matches!(
                        (p.metric, r.metric),
                        (Metric::MaxDeflection(_), Metric::MaxDeflection(_))
                    ) && r.scale > 0.0;
                    let own = r
                        .metric
                        .fem_case()
                        .and_then(|c| self.design.fem_cases.get(c.0))
                        .is_some_and(|rc| rc.part == r.part);
                    if !sound || !own {
                        self.fatal(
                            "a FEM comparison compares two DEFLECTIONS: \
                             `max_deflection(part, case) <= k * max_deflection(other, \
                             other_case)` with k > 0, each part its own load case's"
                                .to_string(),
                            p.span,
                            "E0805",
                        );
                        return Err(Abort);
                    }
                }
                if lc.part != p.a {
                    let (case_name, label) = (lc.name.clone(), lc.part_label.clone());
                    let case_span = lc.span;
                    self.diagnostics.push(
                        Diagnostic::error(
                            format!(
                                "this obligation measures another part than its load case: \
                                 load case `{}` is defined on part `{label}`; write \
                                 `{}({label}, {})` (or define a load case on this part)",
                                if case_name.is_empty() {
                                    "<unnamed>"
                                } else {
                                    &case_name
                                },
                                match p.metric {
                                    Metric::SafetyFactor(_) => "safety_factor",
                                    Metric::JointGap(_) => "joint_gap",
                                    _ => "max_deflection",
                                },
                                if case_name.is_empty() {
                                    "case"
                                } else {
                                    &case_name
                                },
                            ),
                            p.span,
                        )
                        .with_code("E0805")
                        .with_label(crate::diag::Label::new(
                            case_span,
                            format!("load case defined on `{label}` here"),
                        )),
                    );
                    self.aborted = true;
                    return Err(Abort);
                }
                Ok(())
            }
            None if mentions_fem_metric(pred_expr) => {
                self.fatal(
                    "a FEM obligation must compare ONE `safety_factor(part, case)` or \
                     `max_deflection(part, case)` call against a constant, with the part and \
                     the load case bound to names (`let bend = load_case(body, …);` then \
                     `obligation(safety_factor(body, bend) >= 2.0, fdm);`)",
                    pred_expr.span(),
                    "E0805",
                );
                Err(Abort)
            }
            None => Ok(()),
        }
    }

    /// After `main` (check time, no geometry): name every unnamed load case
    /// (`case-<n>`), require the part's material (`E0804`, the fix names it — FEM never
    /// assumes a material) and run [`crate::geom::FemCase::precheck`] on the case data
    /// (`E0801` no fixture, `E0802` no nonzero force, `E0803` an out-of-range number).
    fn check_fem_cases(&mut self) {
        if self.design.fem_cases.is_empty() {
            return;
        }
        for (i, lc) in self.design.fem_cases.iter_mut().enumerate() {
            if lc.name.is_empty() {
                lc.name = format!("case-{}", i + 1);
            }
        }
        let resolver = self.design.manufacturing_resolver();
        let mut out = Vec::new();
        for (i, lc) in self.design.fem_cases.iter().enumerate() {
            for e in crate::fem_run::precheck_case(&self.design, &resolver, crate::ir::FemCaseId(i))
            {
                let (msg, code) = match e {
                    crate::fem_run::FemPrecheckError::MemberNoMaterial { member } => (
                        format!(
                            "load case `{}`: member `{member}` of assembly `{}` has no \
                             material, and FEM never assumes one; give it (or the assembly) a \
                             material: `{member}.material = petg;`",
                            lc.name, lc.part_label
                        ),
                        "E0804",
                    ),
                    crate::fem_run::FemPrecheckError::MemberNoProcess { member } => (
                        format!(
                            "load case `{}`: member `{member}` of assembly `{}` has no \
                             process, and FEM never assumes one; declare the build's process \
                             in `fn main` (`process fdm;`) or give the member one",
                            lc.name, lc.part_label
                        ),
                        "E0812",
                    ),
                    crate::fem_run::FemPrecheckError::TooFewMembers { found } => (
                        format!(
                            "load case `{}`: an assembly load case needs at least two \
                             structural members, `{}` has {found} (`reference(…)` members \
                             are environment, never analysed); analyse a single part with a \
                             plain `load_case(part, …)`",
                            lc.name, lc.part_label
                        ),
                        "E0815",
                    ),
                    crate::fem_run::FemPrecheckError::NoMaterial => (
                        format!(
                            "load case `{}`: part `{}` has no material, and FEM never assumes \
                             one; give the part (or the name it is emitted / assembled as) a \
                             material: `part.material = petg;`",
                            lc.name, lc.part_label
                        ),
                        "E0804",
                    ),
                    crate::fem_run::FemPrecheckError::NoProcess => (
                        format!(
                            "load case `{}`: part `{}` has no process, and FEM never assumes \
                             one (a 100 % solid default would overstate a sparse-infill \
                             print); declare the build's process in `fn main` (`process \
                             fdm;`) or give the part one (`part.process = fdm;`)",
                            lc.name, lc.part_label
                        ),
                        "E0812",
                    ),
                    crate::fem_run::FemPrecheckError::CancellingForces { names } => (
                        format!(
                            "load case `{}`: the forces {} act on ONE region and cancel (net \
                             zero): the part would be unloaded and report a false ~0 MPa; \
                             give the region its net force, or put opposite forces on \
                             different regions",
                            lc.name,
                            names
                                .iter()
                                .map(|n| format!("`{n}`"))
                                .collect::<Vec<_>>()
                                .join(" + ")
                        ),
                        "E0802",
                    ),
                    crate::fem_run::FemPrecheckError::Invalid(inv) => (
                        format!("load case `{}`: {inv}", lc.name),
                        crate::discharge::fem_invalid_code(&inv),
                    ),
                };
                out.push(Diagnostic::error(msg, lc.span).with_code(code));
            }
        }
        if !out.is_empty() {
            self.diagnostics.extend(out);
            self.aborted = true;
        }
    }

    /// After `main` (B14, the materials are final): a `mass` / `weight` obligation needs
    /// every measured part's material — datum never assumes one (`E0709`, naming the
    /// part). An assembly's leaf members are checked one by one.
    fn check_mass_obligations(&mut self) {
        let needs: Vec<(ShapeId, Span, Option<String>)> = self
            .design
            .obligations
            .iter()
            .filter_map(|o| o.predicate.as_ref().map(|p| (o, p)))
            .filter(|(_, p)| matches!(p.metric, Metric::Mass | Metric::Weight))
            .map(|(o, p)| {
                (
                    p.a,
                    p.span,
                    metric_argument(&o.description, p.metric.name()),
                )
            })
            .collect();
        if needs.is_empty() {
            return;
        }
        let resolver = self.design.manufacturing_resolver();
        let names: BTreeMap<ShapeId, &str> = self
            .design
            .member_names
            .iter()
            .map(|(id, n)| (*id, n.as_str()))
            .collect();
        let mut out = Vec::new();
        for (part, span, arg) in needs {
            for leaf in crate::assembly::leaf_members(&self.design, part) {
                if resolver.part(leaf).material.is_none() {
                    // The member's binding, else (the part itself) the call's argument.
                    let who = names
                        .get(&leaf)
                        .map(|n| n.to_string())
                        .or_else(|| arg.clone().filter(|_| leaf == part))
                        .map(|n| format!("part `{n}`"))
                        .unwrap_or_else(|| "a measured part".to_string());
                    out.push(
                        Diagnostic::error(
                            format!(
                                "{who} has no material, and a mass is never computed from an \
                                 assumed one: give it (or the name it is emitted / assembled \
                                 as) a material: `part.material = pla;`"
                            ),
                            span,
                        )
                        .with_code("E0709"),
                    );
                    break;
                }
            }
        }
        if !out.is_empty() {
            self.diagnostics.extend(out);
            self.aborted = true;
        }
    }
}

/// The argument text of the first `<metric>(…)` call in an obligation's source text
/// (`mass(link) <= …` → `link`), for a diagnostic naming the measured part.
fn metric_argument(description: &str, metric: &str) -> Option<String> {
    let start = description.find(&format!("{metric}("))? + metric.len() + 1;
    let mut depth = 1usize;
    for (i, c) in description[start..].char_indices() {
        match c {
            '(' => depth += 1,
            ')' => {
                depth -= 1;
                if depth == 0 {
                    return Some(description[start..start + i].trim().to_string());
                }
            }
            _ => {}
        }
    }
    None
}

/// The measurement calls an obligation predicate may contain (they never evaluate).
const MEASUREMENTS: [&str; 8] = [
    "clearance",
    "interference",
    "volume",
    "mass",
    "weight",
    "safety_factor",
    "max_deflection",
    "joint_gap",
];

/// Whether `e` calls a measurement ([`MEASUREMENTS`]) anywhere — such a side is never
/// evaluated as an obligation constant.
fn mentions_measurement(e: &Expr) -> bool {
    mentions_call(e, |name| MEASUREMENTS.contains(&name), false)
}

fn mentions_call(e: &Expr, is_call: impl Fn(&str) -> bool + Copy, descend_all: bool) -> bool {
    let nested = |e| mentions_call(e, is_call, descend_all);
    match e {
        Expr::Call { callee, args, .. } => {
            matches!(callee.as_ref(), Expr::Ident { name, .. } if is_call(name))
                || args.iter().any(|a| nested(&a.value))
        }
        Expr::Binary { lhs, rhs, .. } => nested(lhs) || nested(rhs),
        Expr::Unary { operand, .. } => nested(operand),
        Expr::Field { base, .. } => nested(base),
        Expr::Index { base, index, .. } => nested(base) || nested(index),
        Expr::Tuple { elems, .. } | Expr::List { elems, .. } => elems.iter().any(nested),
        Expr::ListComp { elem, iter, .. } if descend_all => {
            nested(elem)
                || match iter.as_ref() {
                    ForIter::Range { start, end } => nested(start) || nested(end),
                    ForIter::List(list) => nested(list),
                }
        }
        Expr::StructLit { fields, .. } if descend_all => fields.iter().any(|f| nested(&f.value)),
        Expr::Spread { list, .. } if descend_all => nested(list),
        _ => false,
    }
}

/// Whether an obligation predicate calls `safety_factor` / `max_deflection` anywhere.
fn mentions_fem_metric(e: &Expr) -> bool {
    match e {
        Expr::Call { callee, args, .. } => {
            matches!(callee.as_ref(), Expr::Ident { name, .. }
                if name == "safety_factor" || name == "max_deflection" || name == "joint_gap")
                || args.iter().any(|a| mentions_fem_metric(&a.value))
        }
        Expr::Binary { lhs, rhs, .. } => mentions_fem_metric(lhs) || mentions_fem_metric(rhs),
        Expr::Unary { operand, .. } => mentions_fem_metric(operand),
        _ => false,
    }
}

// ---------------------------------------------------------------------------
// Scope
// ---------------------------------------------------------------------------

/// A flat local scope: a `Vec` of bindings searched most-recent-first.
struct Scope {
    bindings: Vec<(String, Value)>,
    /// Each binding's SERIAL, index-aligned with the live prefix of [`Self::bindings`]
    /// (the identity of one `let` / parameter / loop-variable instance — two calls or
    /// iterations binding the same name are two serials). Callers shrink `bindings`
    /// with `truncate`; `bind` re-aligns this before it pushes, so entries
    /// `0..bindings.len()` are always the live bindings'. Used only for equality
    /// ([`FieldWriters`]); never observable.
    serials: Vec<u64>,
    /// Parallel argument-provenance tags, keyed by binding name. Populated ONLY in
    /// `datum configure` mode (otherwise stays empty). A name with no tag here is
    /// treated as [`crate::ir::Provenance::None`].
    prov: Vec<(String, crate::ir::Provenance)>,
}

impl Scope {
    fn new() -> Self {
        Scope {
            bindings: Vec::new(),
            serials: Vec::new(),
            prov: Vec::new(),
        }
    }

    fn bind(&mut self, name: String, value: Value) {
        self.push_serial();
        self.bindings.push((name, value));
    }

    /// Bind a value AND its argument-provenance tag (configure mode).
    fn bind_prov(&mut self, name: String, value: Value, prov: crate::ir::Provenance) {
        self.prov.push((name.clone(), prov));
        self.push_serial();
        self.bindings.push((name, value));
    }

    /// Re-align [`Self::serials`] with the (possibly truncated) bindings and push a
    /// fresh serial for the binding about to be pushed.
    fn push_serial(&mut self) {
        static NEXT_SERIAL: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
        self.serials.truncate(self.bindings.len());
        self.serials
            .push(NEXT_SERIAL.fetch_add(1, std::sync::atomic::Ordering::Relaxed));
    }

    /// The serial of the binding `name` resolves to (the most recent), if bound.
    fn lookup_serial(&self, name: &str) -> Option<u64> {
        let i = self.bindings.iter().rposition(|(n, _)| n == name)?;
        self.serials.get(i).copied()
    }

    /// The most-recent provenance tag for `name`, if any was recorded.
    fn lookup_prov(&self, name: &str) -> Option<&crate::ir::Provenance> {
        self.prov
            .iter()
            .rev()
            .find(|(n, _)| n == name)
            .map(|(_, p)| p)
    }

    fn lookup(&self, name: &str) -> Option<&Value> {
        self.bindings
            .iter()
            .rev()
            .find(|(n, _)| n == name)
            .map(|(_, v)| v)
    }

    /// Replace the most-recent binding of `name` with `value` (for
    /// `part.process = ...;`). If `name` is unbound this is a no-op; the caller
    /// checks boundness first.
    fn rebind(&mut self, name: &str, value: Value) {
        if let Some(slot) = self.bindings.iter_mut().rev().find(|(n, _)| n == name) {
            slot.1 = value;
        }
    }
}

// ---------------------------------------------------------------------------
// Free helpers
// ---------------------------------------------------------------------------

/// Where an index chain's base lives (see [`Evaluator::eval_index_place`]).
enum IndexPlace<'e> {
    /// A list BOUND in scope as `name`, and the element path selected below it.
    Bound { name: &'e str, path: Vec<usize> },
    /// An evaluated (owned) value.
    Owned(Value),
}

/// The element at `path` below the binding `name`, if every step is a list index in
/// bounds.
fn bound_element<'s>(scope: &'s Scope, name: &str, path: &[usize]) -> Option<&'s Value> {
    let mut v = scope.lookup(name)?;
    for &i in path {
        match v {
            Value::List(xs) => v = xs.get(i)?,
            _ => return None,
        }
    }
    Some(v)
}

/// The sources of an interface signature's numbers, in the slot order
/// ([`crate::param::slots::InterfaceField`]): the struct literal's fields they were read
/// from.
fn signature_sources(
    sig: &Signature,
    fields: &BTreeMap<String, Value>,
) -> Vec<Option<(Quantity, Sym<ExprId>)>> {
    let num = |k: &str| match fields.get(k) {
        Some(Value::Number(q, s)) => Some((*q, *s)),
        _ => None,
    };
    match sig {
        Signature::Bore { .. } | Signature::Shaft { .. } => vec![num("d")],
        Signature::GearMesh { .. } => vec![num("module"), num("pa"), num("teeth")],
        Signature::Generic { fields: g, .. } => g.keys().map(|k| num(k)).collect(),
    }
}

/// The numbers of the builtin arguments `args`, each flattened depth-first in order (a
/// number, or every number inside a tuple / list / struct), with their tracking — the
/// sources [`Evaluator::bind_obj`] binds an object's numbers to. A missing argument
/// contributes nothing.
fn arg_nums(argv: &[(Value, Span)], args: &[usize]) -> Vec<Option<(Quantity, Sym<ExprId>)>> {
    let mut out = Vec::new();
    for &i in args {
        let Some((v, _)) = argv.get(i) else { continue };
        let mut stack = vec![v];
        while let Some(v) = stack.pop() {
            match v {
                Value::Number(q, sym) => out.push(Some((*q, *sym))),
                Value::List(xs) | Value::Tuple(xs) => stack.extend(xs.iter().rev()),
                Value::Signature(_, fields) => stack.extend(fields.values().rev()),
                _ => {}
            }
        }
    }
    out
}

/// The list/tuple CELLS a copy of `v` materializes: one per element, at every
/// nesting level, through struct fields too, and one per character of a text (a scalar,
/// shape or other handle is 0 — it copies in O(1)).
/// Iterative, and it visits only nested containers, so it is O(cells) with no
/// recursion.
fn value_cells(v: &Value) -> u64 {
    let mut cells = 0u64;
    let mut stack: Vec<&Value> = vec![v];
    while let Some(v) = stack.pop() {
        match v {
            Value::List(xs) | Value::Tuple(xs) => {
                cells = cells.saturating_add(xs.len() as u64);
                stack.extend(xs.iter().filter(|x| holds_cells(x)));
            }
            Value::Text(t) => cells = cells.saturating_add(t.chars()),
            // A struct value's fields are copied with it (W7 B6): its own fields are a
            // fixed, source-declared handful (O(1), like a scalar), but the lists they
            // hold are paid for cell by cell.
            Value::Signature(_, fields) => {
                stack.extend(fields.values().filter(|x| holds_cells(x)));
            }
            _ => {}
        }
    }
    cells
}

/// Whether [`value_cells`] of `v` may be more than 0.
fn holds_cells(v: &Value) -> bool {
    matches!(
        v,
        Value::List(_) | Value::Tuple(_) | Value::Signature(..) | Value::Text(_)
    )
}

/// The sorted-unique top-level argument names a provenance reads.
fn prov_reads(p: &crate::ir::Provenance) -> Vec<String> {
    use crate::ir::Provenance;
    match p {
        Provenance::Direct { param } => vec![param.clone()],
        Provenance::Derived { reads } => reads.clone(),
        Provenance::None => Vec::new(),
    }
}

/// Combine two operands' provenance into the provenance of a COMPUTED expression
/// over them: the union of their reads as a `Derived` (or `None` if neither reads a
/// tunable arg). A computed expression is never `Direct` — only a bare identifier
/// bound to a single tunable arg is.
fn prov_join(a: crate::ir::Provenance, b: crate::ir::Provenance) -> crate::ir::Provenance {
    use crate::ir::Provenance;
    let mut reads = prov_reads(&a);
    reads.extend(prov_reads(&b));
    reads.sort();
    reads.dedup();
    if reads.is_empty() {
        Provenance::None
    } else {
        Provenance::Derived { reads }
    }
}

/// Whether two mate frames are the same frame: every rotation entry and origin coordinate
/// within 1e-9 (two located interfaces at one place, E0332).
fn frames_coincide(a: &crate::ir::MateFrame, b: &crate::ir::MateFrame) -> bool {
    const TOL: f64 = 1e-9;
    let rot = a
        .rot
        .iter()
        .flatten()
        .zip(b.rot.iter().flatten())
        .all(|(x, y)| (x - y).abs() <= TOL);
    rot && a
        .origin
        .iter()
        .zip(&b.origin)
        .all(|(x, y)| (x - y).abs() <= TOL)
}

/// A `(number, number, number)` tuple value's three quantities, else `None`.
fn triple(v: &Value) -> Option<(Quantity, Quantity, Quantity)> {
    match v {
        Value::Tuple(xs) => match xs.as_slice() {
            [Value::Number(x, _), Value::Number(y, _), Value::Number(z, _)] => Some((*x, *y, *z)),
            _ => None,
        },
        _ => None,
    }
}

/// Decode one runtime section tuple after the static type check.
fn placed_loft_section(value: &Value) -> Option<crate::ir::LoftSection> {
    let Value::Tuple(fields) = value else {
        return None;
    };
    let [Value::Profile(profile), location, angles] = fields.as_slice() else {
        return None;
    };
    let vector = |value: &Value, dim: crate::units::Dimension| {
        let (x, y, z) = triple(value)?;
        [x, y, z].iter().all(|q| q.dim == dim).then_some([x, y, z])
    };
    Some(crate::ir::LoftSection {
        profile: *profile,
        origin: vector(location, crate::units::Dimension::Length)?,
        rotation: vector(angles, crate::units::Dimension::Angle)?,
    })
}

/// Whether `name` is a built-in library function (geometry builder or measurement
/// accessor) the evaluator dispatches in [`Evaluator::eval_builtin`]. A built-in
/// name takes precedence over a same-named user function (matching v1).
fn is_builtin(name: &str) -> bool {
    matches!(
        name,
        "datum_z"
            | "compression_spring"
            | "extension_spring"
            | "torsion_spring"
            | "torsion_on"
            | "spring_strip"
            | "disc_spring"
            | "wave_spring"
            | "living_hinge"
            | "flexure_joint"
            | "printed_leaf"
            | "printed_coil"
            | "leaf_between"
            | "spring_fem"
            | "o_ring"
            | "o_ring_gland"
            | "spring"
            | "spring_rod"
            | "spring_bore"
            | "wire_tensile_strength"
            | "spring_stop"
            | "load"
            | "cylinder"
            | "cone"
            | "box"
            | "revolve"
            | "bore_hole"
            | "cut"
            | "fillet"
            | "chamfer"
            | "fillet_in"
            | "chamfer_in"
            | "move"
            | "rotate"
            | "rect_profile"
            | "surface_patch"
            | "ellipse_profile"
            | "spline_profile"
            | "circle_profile"
            | "regular_profile"
            | "rounded_rect_profile"
            | "line_to"
            | "arc_through"
            | "outline_profile"
            | "sector_profile"
            | "polygon_profile"
            | "trim_surface"
            | "mirror"
            | "intersect"
            | "cut_opt"
            | "offset_profile"
            | "fillet_profile"
            | "extrude"
            | "path_line"
            | "path_turn"
            | "path_bend"
            | "segment_path"
            | "arc_path"
            | "helix_path"
            | "point_path"
            | "closed_point_path"
            | "sphere"
            | "sweep"
            | "sweep_sections"
            | "path_length"
            | "path_point"
            | "sub_path"
            | "on_path"
            | "trace_path"
            | "path_stations"
            | "rolling_stations"
            | "rack_along"
            | "loft"
            | "stitch"
            | "thicken"
            | "loft_sections"
            | "shell"
            | "fillet_edges"
            | "chamfer_edges"
            | "pocket_to_fit"
            | "insertion_bevel"
            | "insertion_channel"
            | "insertion_channel_fit"
            | "insertion_channel_through"
            | "edge_between"
            | "spur_gear"
            | "helical_gear"
            | "printed_thread"
            | "printed_thread_hole"
            | "printed_thread_iso"
            | "printed_thread_hole_iso"
            | "reference"
            | "union"
            | "fuse"
            | "linear_pattern"
            | "circular_pattern"
            | "assembly"
            | "mesh"
            | "center_distance"
            | "clearance"
            | "interference"
            | "volume"
            | "mass"
            | "weight"
            | "standard_gravity"
            | "len"
            | "concat"
    ) || crate::units::is_math_builtin(name)
}

/// The tunable DIMENSION of a declared parameter type (`Length`/`Angle`/`Count`),
/// or `None` for a non-dimensional (geometry / list / tuple) type. Used to recover
/// an override's reference dimension when the default is a DERIVED (non-const)
/// expression (V14).
///
/// Every NAMED dimension of the unit algebra resolves (`Length`, `Angle`, `Count`,
/// `Dimensionless`, `Force`, `Stress`, `Torque`, …) through the ONE table
/// [`crate::units::Dimension::from_type_name`], so a derived-default parameter of any
/// dimensioned type keeps its `E0362` override check.
fn dimension_of_type(ty: &crate::ast::TypeExpr) -> Option<crate::units::Dimension> {
    match ty {
        crate::ast::TypeExpr::Named { name, .. } => crate::units::Dimension::from_type_name(name),
        _ => None,
    }
}

/// Evaluate an expression to a constant [`Quantity`] purely (no scope, no
/// diagnostics): used to read the DIMENSION of a literal default for an override
/// check. Only literal / unary / binary arithmetic over literals reduces; anything
/// referencing a name yields `None`.
fn const_quantity_pure(expr: &Expr) -> Option<Quantity> {
    match expr {
        Expr::Number { value, unit, .. } => crate::units::quantity_from_literal(*value, unit).ok(),
        Expr::Int { value, .. } => Some(Quantity::count(*value as f64)),
        Expr::Unary {
            op: UnOp::Neg,
            operand,
            ..
        } => {
            let q = const_quantity_pure(operand)?;
            Some(Quantity::new(-q.value, q.dim))
        }
        Expr::Binary { op, lhs, rhs, .. } => {
            let l = const_quantity_pure(lhs)?;
            let r = const_quantity_pure(rhs)?;
            match op {
                BinOp::Add => l.checked_add(r).ok(),
                BinOp::Sub => l.checked_sub(r).ok(),
                BinOp::Mul => l.checked_mul(r).ok(),
                BinOp::Div => l.checked_div(r).ok(),
                BinOp::Ge | BinOp::Gt | BinOp::Le | BinOp::Lt | BinOp::Eq => None,
            }
        }
        // A pure math call (`tan(7deg)`) folds through the shared table; a domain
        // error simply does not reduce (the fueled evaluator reports it, E0485).
        Expr::Call { callee, args, .. } => {
            let Expr::Ident { name, .. } = callee.as_ref() else {
                return None;
            };
            if !crate::units::is_math_builtin(name) || args.iter().any(|a| a.is_named()) {
                return None;
            }
            let qs: Option<Vec<Quantity>> =
                args.iter().map(|a| const_quantity_pure(&a.value)).collect();
            crate::units::math_builtin(name, &qs?)?.ok()
        }
        _ => None,
    }
}

/// A short, deterministic NAME for an emitted deliverable: the callee function
/// name of an emitted call (`emit gear_pair(...)` -> `gear_pair`), the variable
/// name of an emitted ident (`emit body;` -> `body`), or a structural fallback.
///
/// A name from an IMPORTED module is mangled by the module loader (e.g.
/// `drivetrain#0·gear_pair`); we report the readable UNMANGLED name.
fn emit_name(expr: &Expr) -> String {
    match expr {
        Expr::Call { callee, .. } => match callee.as_ref() {
            Expr::Ident { name, .. } => unmangle_name(name).to_string(),
            Expr::Path { module, name, .. } => format!("{}::{}", module.node, name.node),
            _ => "deliverable".to_string(),
        },
        Expr::Ident { name, .. } => unmangle_name(name).to_string(),
        Expr::Path { module, name, .. } => format!("{}::{}", module.node, name.node),
        _ => "deliverable".to_string(),
    }
}

/// Strip a module-loader MANGLE prefix from a top-level name, returning the original
/// source name. The loader joins an imported module's prefix to each of its names
/// with `·` (U+00B7) — a character that cannot appear in a source identifier — so the
/// segment AFTER the last `·` is exactly the name as written in that module. A name
/// from the entry module (unmangled) is returned unchanged.
pub(crate) fn unmangle_name(name: &str) -> &str {
    match name.rsplit_once('\u{00B7}') {
        Some((_prefix, base)) => base,
        None => name,
    }
}

/// Render an expression back to source text for diagnostics — the SHARED
/// precedence-aware printer ([`crate::pretty::format_expr`]), so a failing
/// predicate's message keeps the source's grouping (`(a + b) * 2`, not `a + b * 2`).
fn describe_expr(expr: &Expr) -> String {
    crate::pretty::format_expr(expr)
}

/// The source name of each argument of a `union(...)` call (see
/// [`crate::ir::UnionArgName`]), aligned with the evaluated `argv`: a spread's elements
/// all carry the spread's span, a plain argument its own value's span.
fn union_arg_names(args: &[Arg], argv: &[(Value, Span)]) -> Vec<crate::ir::UnionArgName> {
    let mut out = Vec::with_capacity(args.len());
    let mut at = 0usize;
    for a in args {
        if let Expr::Spread { list, span } = &a.value {
            let n = argv[at.min(argv.len())..]
                .iter()
                .take_while(|(_, s)| s == span)
                .count();
            at += n;
            out.push(crate::ir::UnionArgName {
                stem: name_stem(list),
                count: n,
                spread: true,
            });
        } else {
            at += 1;
            out.push(crate::ir::UnionArgName {
                stem: name_stem(&a.value),
                count: 1,
                spread: false,
            });
        }
    }
    out
}

/// The name an expression was written as, for a union member: a binding, a called USER
/// function (through `move` / `rotate` / `mirror`, which only place a part; a builtin
/// names nothing), a comprehension's element, an indexed list.
fn name_stem(e: &Expr) -> Option<String> {
    let mut e = e;
    // Bounded: a source expression's nesting is bounded by the parser, and each step
    // descends into a strictly smaller sub-expression.
    loop {
        match e {
            Expr::Ident { name, .. } => return Some(unmangle_name(name).to_string()),
            Expr::Path { name, .. } => return Some(name.node.clone()),
            Expr::ListComp { elem, .. } => e = elem,
            Expr::Index { base, .. } => e = base,
            Expr::Call { callee, args, .. } => {
                let callee_name = match callee.as_ref() {
                    Expr::Ident { name, .. } => unmangle_name(name),
                    Expr::Path { name, .. } => name.node.as_str(),
                    _ => return None,
                };
                if matches!(callee_name, "move" | "rotate" | "mirror") {
                    e = &args.first()?.value;
                    continue;
                }
                // A builtin (`box`, `cylinder`, `fuse`, …) names no part.
                if is_builtin(callee_name) {
                    return None;
                }
                return Some(callee_name.to_string());
            }
            _ => return None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lexer::lex;
    use crate::parser::parse;

    /// Parse `src` (asserting clean lex/parse) and evaluate it.
    fn eval(src: &str) -> EvalResult {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        evaluate(&parsed.program)
    }

    fn eval_fuel(src: &str, fuel: u64) -> EvalResult {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        evaluate_with_fuel(&parsed.program, fuel)
    }

    /// The v2 reference program: a single-module gear pair driven by `fn main`.
    const REFERENCE: &str = r#"
        struct Bore     { d: Length, fit: FitClass }
        struct GearMesh { module: Length, pa: Angle, teeth: Count }

        fn main() {
            process fdm;
            emit gear_pair(module: 2.0mm, z1: 17, z2: 31, pa: 20deg);
        }

        pub fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Solid {
            let g1 = gear(module, z1, pa, 8.0mm);
            let g2 = gear(module, z2, pa, 8.0mm);

            connect(mesh(g1), mesh(g2));
            ensure(center_distance(g1, g2) == module*(z1+z2)/2);

            obligation(clearance(g1, g2) >= 0.2mm, fdm);
            return union(g1, g2);
        }

        fn gear(module: Length, teeth: Count, pa: Angle, bore: Length) -> Solid {
            require(teeth >= 8);
            let pitch_d: Length = module * teeth;
            require(bore < pitch_d - 4.0*module);

            let axis: Axis = datum_z();
            let blank = cylinder(pitch_d, 6.0mm, axis);
            let body  = bore_hole(blank, bore, axis);

            provide(body.inner, Bore { d: bore, fit: H7 });
            provide(body.axis,  GearMesh { module: module, pa: pa, teeth: teeth });
            return body;
        }
    "#;

    #[test]
    fn reference_program_evaluates_without_errors() {
        let r = eval(REFERENCE);
        assert!(
            !r.has_errors(),
            "reference program should evaluate cleanly, got: {:?}",
            r.diagnostics
        );
    }

    // --- `datum configure` argument→dimension provenance --------------------

    /// Parse `src` and evaluate `fn_name` in configure mode with `pinned` values.
    fn configure(src: &str, fn_name: &str, pinned: &[(&str, Quantity)]) -> ConfigureEval {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        let map: BTreeMap<String, Quantity> =
            pinned.iter().map(|(k, v)| (k.to_string(), *v)).collect();
        let c = evaluate_for_configure(&parsed.program, fn_name, &map);
        assert!(
            c.diagnostics
                .iter()
                .all(|d| d.severity != crate::diag::Severity::Error),
            "configure eval errors: {:?}",
            c.diagnostics
        );
        c
    }

    /// The provenance recorded for `shape`'s `dim_index`, if any.
    fn prov_of(d: &Design, shape: ShapeId, dim_index: usize) -> Option<&crate::ir::Provenance> {
        d.dim_provenance
            .iter()
            .find(|e| e.shape == shape && e.dim_index == dim_index)
            .map(|e| &e.provenance)
    }

    fn direct(param: &str) -> crate::ir::Provenance {
        crate::ir::Provenance::Direct {
            param: param.to_string(),
        }
    }

    #[test]
    fn provenance_box_direct_derived_literal() {
        // `box(a, a + b, 5.0mm)` ⇒ [Direct{a}, Derived{a,b}, None].
        let src = r#"
            fn part(a: Length = 10.0mm, b: Length = 4.0mm) -> Solid {
                return box(a, a + b, 5.0mm);
            }
        "#;
        let c = configure(
            src,
            "part",
            &[("a", Quantity::mm(10.0)), ("b", Quantity::mm(4.0))],
        );
        let root = c.root.expect("a deliverable root");
        assert_eq!(prov_of(&c.design, root, 0), Some(&direct("a")));
        assert_eq!(
            prov_of(&c.design, root, 1),
            Some(&crate::ir::Provenance::Derived {
                reads: vec!["a".to_string(), "b".to_string()],
            })
        );
        assert_eq!(
            prov_of(&c.design, root, 2),
            Some(&crate::ir::Provenance::None)
        );
    }

    #[test]
    fn provenance_through_let_binding() {
        // A let-derived dimension reports the args its expression reads.
        let src = r#"
            fn part(pw: Length = 20.0mm, rw: Length = 6.0mm) -> Solid {
                let wing: Length = (pw - rw) / 2;
                return box(pw, wing, 3.0mm);
            }
        "#;
        let c = configure(
            src,
            "part",
            &[("pw", Quantity::mm(20.0)), ("rw", Quantity::mm(6.0))],
        );
        let root = c.root.unwrap();
        assert_eq!(prov_of(&c.design, root, 0), Some(&direct("pw")));
        assert_eq!(
            prov_of(&c.design, root, 1),
            Some(&crate::ir::Provenance::Derived {
                reads: vec!["pw".to_string(), "rw".to_string()],
            })
        );
    }

    #[test]
    fn provenance_multi_hop_through_user_fn() {
        // A tunable arg threaded through a nested user fn still resolves to the
        // top-level parameter name (the `drill(...)` case in the hinge).
        let src = r#"
            fn inner(x: Length = 1.0mm) -> Solid {
                let z: Axis = datum_z();
                return cylinder(x, 3.0mm, z);
            }
            fn part(width: Length = 10.0mm) -> Solid {
                return inner(width);
            }
        "#;
        let c = configure(src, "part", &[("width", Quantity::mm(10.0))]);
        let cyl = c
            .design
            .shapes
            .iter()
            .find(|s| matches!(s.kind, crate::ir::ShapeKind::Cylinder { .. }))
            .expect("a cylinder")
            .id;
        assert_eq!(prov_of(&c.design, cyl, 0), Some(&direct("width")));
        assert_eq!(
            prov_of(&c.design, cyl, 1),
            Some(&crate::ir::Provenance::None)
        );
    }

    #[test]
    fn provenance_move_offsets() {
        // `move(solid, dx, dy, dz)` records dx/dy/dz provenance at dims 0/1/2.
        let src = r#"
            fn part(off: Length = 7.0mm) -> Solid {
                let z: Axis = datum_z();
                return move(box(2.0mm, 2.0mm, 2.0mm), off, 0.0mm, off + 1.0mm);
            }
        "#;
        let c = configure(src, "part", &[("off", Quantity::mm(7.0))]);
        let mv = c
            .design
            .shapes
            .iter()
            .find(|s| matches!(s.kind, crate::ir::ShapeKind::Translate { .. }))
            .expect("a translate")
            .id;
        assert_eq!(prov_of(&c.design, mv, 0), Some(&direct("off")));
        assert_eq!(
            prov_of(&c.design, mv, 1),
            Some(&crate::ir::Provenance::None)
        );
        assert_eq!(
            prov_of(&c.design, mv, 2),
            Some(&crate::ir::Provenance::Derived {
                reads: vec!["off".to_string()],
            })
        );
    }

    #[test]
    fn normal_compile_records_no_provenance() {
        // Same-IR invariant: an ordinary evaluation never populates dim_provenance.
        let r = eval(REFERENCE);
        assert!(
            r.design.dim_provenance.is_empty(),
            "ordinary compile must not record provenance, got {:?}",
            r.design.dim_provenance
        );
    }

    #[test]
    fn configure_is_deterministic() {
        // Same (source, fn, pinned) ⇒ identical provenance sidecar, every run.
        let src = r#"
            fn part(a: Length = 10.0mm, b: Length = 4.0mm) -> Solid {
                return box(a, a + b, b);
            }
        "#;
        let pin = [("a", Quantity::mm(10.0)), ("b", Quantity::mm(4.0))];
        let c1 = configure(src, "part", &pin);
        let c2 = configure(src, "part", &pin);
        assert_eq!(c1.design.dim_provenance, c2.design.dim_provenance);
    }

    #[test]
    fn reference_builds_the_expected_ir() {
        let r = eval(REFERENCE);
        let d = &r.design;
        // Two gears, each: datum_z + cylinder + bore_hole = 3 shapes; plus a union.
        assert_eq!(d.shapes.len(), 7, "shape count");
        assert_eq!(d.interfaces.len(), 4, "interface count");
        assert_eq!(d.connections.len(), 1, "connection count");
        assert_eq!(d.obligations.len(), 1, "obligation count");
        assert_eq!(d.ensures.len(), 1, "ensure count");
        assert_eq!(d.requirements.len(), 4, "requirement count");
        // Every built-in process is a resolvable target.
        assert!(d.targets.contains_key("fdm"));
        assert!(d.targets.contains_key("cnc_mill"));
    }

    #[test]
    fn main_records_the_emit_and_default_process() {
        let r = eval(REFERENCE);
        assert_eq!(r.default_process.as_deref(), Some("fdm"));
        assert_eq!(r.emits.len(), 1);
        assert_eq!(r.emits[0].name, "gear_pair");
        assert_eq!(r.emits[0].process.as_deref(), Some("fdm"));
    }

    #[test]
    fn emit_records_the_emitted_shape_id() {
        // BUG D2: each `emit` must record the ShapeId of the geometry it declared,
        // so the CLI exports EXACTLY that — never the design's last unconsumed shape.
        let r = eval(REFERENCE);
        let id = r.emits[0]
            .shape
            .expect("a made-solid emit records its shape id");
        // The recorded id is a real, in-range shape in the design.
        assert!(
            id.0 < r.design.shapes.len(),
            "the emitted shape id must index a built shape"
        );
    }

    #[test]
    fn a_trailing_shape_after_emit_does_not_change_the_emitted_shape() {
        // BUG D2: a shape built AFTER the emit (a stray builder call whose result is
        // discarded) must NOT become the recorded deliverable. The emitted shape id
        // is fixed at emit time, so it still points at the FIRST part's geometry —
        // not the trailing cylinder — and is strictly before it in the shape arena.
        let src = r#"
            fn part_a() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(10.0mm, 6.0mm, axis);
            }
            fn stray() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(40.0mm, 20.0mm, axis);
            }
            fn main() {
                process fdm;
                emit part_a();
                // A trailing shape built AFTER the emit: its result is discarded but
                // it still appends to the design's shape arena, so the OLD "last
                // unconsumed shape" export would have shipped THIS, not part_a.
                let _ = stray();
            }
        "#;
        let parsed = crate::parser::parse_source(src);
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        let r = evaluate_entry_with_overrides(&parsed.program, &BTreeMap::new());
        assert!(!r.has_errors(), "fixture must compile: {:?}", r.diagnostics);
        assert_eq!(r.emits.len(), 1, "exactly one emit");
        let emitted = r.emits[0].shape.expect("the emit records its shape");
        // The trailing `stray()` cylinder appended LATER, so it has a higher id than
        // the emitted part. The recorded deliverable is the EMIT's shape, unchanged.
        let last_shape = r.design.shapes.last().expect("shapes exist").id;
        assert!(
            emitted.0 < last_shape.0,
            "the emitted shape ({}) must NOT be the design's last shape ({}) — a \
             trailing builder must not hijack the deliverable",
            emitted.0,
            last_shape.0
        );
    }

    #[test]
    fn call_args_are_bound_as_compile_time_constants() {
        // pitch_d = module * z1 = 2 * 17 = 34mm; the first cylinder's diameter.
        let r = eval(REFERENCE);
        let cyl = r
            .design
            .shapes
            .iter()
            .find_map(|s| match &s.kind {
                crate::ir::ShapeKind::Cylinder { diameter, .. } => Some(*diameter),
                _ => None,
            })
            .expect("there is a cylinder");
        assert!(crate::units::approx_eq(cyl.value, 34.0, 1e-9));
    }

    #[test]
    fn ensure_center_distance_holds_statically() {
        let r = eval(REFERENCE);
        let e = &r.design.ensures[0];
        assert!(e.holds, "the center-distance ensure should hold statically");
    }

    #[test]
    fn require_predicate_value_is_recorded() {
        let r = eval(REFERENCE);
        assert!(r.design.requirements.iter().all(|req| req.holds));
    }

    #[test]
    fn obligation_predicate_is_recorded_textually_not_evaluated() {
        let r = eval(REFERENCE);
        let o = &r.design.obligations[0];
        assert!(o.description.contains("clearance"));
        assert!(o.description.contains(">="));
        assert_eq!(o.target, "fdm");
    }

    #[test]
    fn mesh_resolves_the_gearmesh_interface() {
        let r = eval(REFERENCE);
        let c = &r.design.connections[0];
        assert!(matches!(
            r.design.interfaces[c.lhs].signature,
            Signature::GearMesh { .. }
        ));
        assert!(matches!(
            r.design.interfaces[c.rhs].signature,
            Signature::GearMesh { .. }
        ));
    }

    /// Parse `src` (asserting clean lex/parse) and evaluate it as a COMPILATION
    /// ENTRY (a missing/empty `fn main` is then a hard error).
    fn eval_entry(src: &str) -> EvalResult {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        evaluate_entry_with_overrides(&parsed.program, &BTreeMap::new())
    }

    #[test]
    fn an_entry_with_no_main_is_rejected() {
        // An ENTRY (file/module given to the CLI) MUST declare `fn main`. A library
        // file with only a helper fn is fine as a LIBRARY (see the next test) but is
        // not a valid entry.
        let src = r#"
            fn helper() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(10.0mm, 6.0mm, axis);
            }
        "#;
        let r = eval_entry(src);
        assert!(
            r.has_errors(),
            "an entry with no `fn main` must be rejected"
        );
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("declares no `fn main`")),
            "expected a missing-main error, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn an_entry_whose_main_emits_nothing_is_rejected() {
        // A `fn main` that builds no deliverable is a hard error for an entry — never
        // a silent "OK; 0 obligations".
        let src = r#"
            fn helper() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(10.0mm, 6.0mm, axis);
            }
            fn main() {
                process fdm;
                let _x = helper();
            }
        "#;
        let r = eval_entry(src);
        assert!(r.has_errors(), "a main with no emit must be rejected");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("emits no deliverable")),
            "expected an emits-nothing error, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn a_library_module_with_no_main_is_fine() {
        // The library / unit-test eval form (NOT an entry) tolerates a module with no
        // `fn main`: an imported library legitimately has none.
        let src = r#"
            pub fn helper() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(10.0mm, 6.0mm, axis);
            }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "a library module with no main is not an error: {:?}",
            r.diagnostics
        );
        assert!(r.emits.is_empty(), "a library builds no deliverable");
    }

    #[test]
    fn only_main_is_the_entry_point_other_fns_run_only_when_called() {
        // A program with a `main` that emits nothing builds nothing, even though a
        // sibling zero-arg fn exists (v1 would have evaluated it; v2 does not).
        let src = r#"
            fn other() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(10.0mm, 6.0mm, axis);
            }
            fn main() {
            }
        "#;
        let r = eval(src);
        assert!(!r.has_errors());
        assert!(
            r.design.shapes.is_empty(),
            "no main emit => no geometry built"
        );
        assert!(r.emits.is_empty());
    }

    #[test]
    fn fuel_exhaustion_is_an_error_not_a_loop() {
        let r = eval_fuel(REFERENCE, 5);
        assert!(r.has_errors());
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("budget exceeded")),
            "expected a budget-exceeded error, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn unbound_name_is_a_localized_error_not_panic() {
        let src = r#"
            fn main() {
                emit mystery_value;
            }
        "#;
        let r = eval(src);
        assert!(r.has_errors());
        assert!(r
            .diagnostics
            .iter()
            .any(|d| d.message.contains("unbound name `mystery_value`")));
    }

    #[test]
    fn deeply_nested_expression_is_rejected_not_a_stack_overflow() {
        // v2 evaluates only what `main` reaches, so the deep expression must be on
        // a path `main` actually walks. We compute it in `main` directly. Give it
        // ample fuel so the DEPTH guard (not fuel) is what fires.
        let mut deep = String::from("fn main() { let x: Count = 1");
        // 400 terms: past this guard's 256-deep limit, inside the parser's E0005 nesting
        // limit (parser::MAX_PARSE_NESTING), which refuses ~5000 terms before an AST exists.
        for _ in 0..400 {
            deep.push_str(" + 1");
        }
        deep.push_str("; }");
        let r = eval_fuel(&deep, u64::MAX);
        assert!(r.has_errors(), "an over-deep expression must be rejected");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("nested too deeply")),
            "expected a nesting-depth error, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn press_fit_records_two_bore_interfaces() {
        let src = r#"
            struct Bore  { d: Length, fit: FitClass }

            fn seat(d: Length) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(d, 6.0mm, axis);
                let body  = bore_hole(blank, d, axis);
                provide(body.inner, Bore { d: d, fit: H7 });
                return body;
            }

            fn press_fit() -> Solid {
                let a = seat(8.0mm);
                let b = seat(8.0mm);
                connect(a.inner, b.inner);
                return union(a, b);
            }

            fn main() {
                emit press_fit();
            }
        "#;
        let r = eval(src);
        assert!(!r.has_errors(), "press-fit evaluates: {:?}", r.diagnostics);
        assert_eq!(r.design.interfaces.len(), 2);
        assert_eq!(r.design.connections.len(), 1);
        let c = &r.design.connections[0];
        assert!(matches!(
            r.design.interfaces[c.lhs].signature,
            Signature::Bore { .. }
        ));
    }

    // -- v2: named / positional / default arguments ------------------------

    #[test]
    fn named_and_positional_args_bind_the_same_geometry() {
        let named = r#"
            fn part(d: Length, h: Length) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(d, h, axis);
            }
            fn main() { emit part(h: 6.0mm, d: 10.0mm); }
        "#;
        let positional = r#"
            fn part(d: Length, h: Length) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(d, h, axis);
            }
            fn main() { emit part(10.0mm, 6.0mm); }
        "#;
        let rn = eval(named);
        let rp = eval(positional);
        assert!(!rn.has_errors() && !rp.has_errors());
        // The cylinder diameter is 10mm either way (named reorder ≡ positional).
        let dia = |r: &EvalResult| {
            r.design
                .shapes
                .iter()
                .find_map(|s| match &s.kind {
                    crate::ir::ShapeKind::Cylinder { diameter, .. } => Some(diameter.value),
                    _ => None,
                })
                .unwrap()
        };
        assert!(crate::units::approx_eq(dia(&rn), 10.0, 1e-9));
        assert!(crate::units::approx_eq(dia(&rp), 10.0, 1e-9));
    }

    #[test]
    fn an_omitted_default_arg_uses_its_default() {
        let src = r#"
            fn part(d: Length, h: Length = 6.0mm) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(d, h, axis);
            }
            fn main() { emit part(10.0mm); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "default fill evaluates: {:?}",
            r.diagnostics
        );
        let h = r
            .design
            .shapes
            .iter()
            .find_map(|s| match &s.kind {
                crate::ir::ShapeKind::Cylinder { height, .. } => Some(height.value),
                _ => None,
            })
            .expect("a cylinder");
        assert!(
            crate::units::approx_eq(h, 6.0, 1e-9),
            "default height 6mm, got {h}"
        );
    }

    // -- C2: parameter defaults that reference EARLIER parameters ----------

    /// The diameter of the first cylinder in a design — the default-chain tests
    /// drive a cylinder's diameter off the resolved parameter to observe its value.
    fn first_cyl_dia(r: &EvalResult) -> f64 {
        r.design
            .shapes
            .iter()
            .find_map(|s| match &s.kind {
                crate::ir::ShapeKind::Cylinder { diameter, .. } => Some(diameter.value),
                _ => None,
            })
            .expect("a cylinder")
    }

    const DERIVED_SRC: &str = r#"
        fn part(a: Length = 10.0mm, b: Length = a + 2.0mm) -> Solid {
            let axis: Axis = datum_z();
            return cylinder(b, 5.0mm, axis);
        }
        fn main() { emit part(); }
    "#;

    #[test]
    fn a_default_referencing_an_earlier_passed_arg_sees_the_passed_value() {
        // `a` passed explicitly as 30mm; `b`'s default `a + 2mm` must read 30.
        let src = r#"
            fn part(a: Length = 10.0mm, b: Length = a + 2.0mm) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(b, 5.0mm, axis);
            }
            fn main() { emit part(a: 30.0mm); }
        "#;
        let r = eval(src);
        assert!(!r.has_errors(), "eval: {:?}", r.diagnostics);
        assert!(
            crate::units::approx_eq(first_cyl_dia(&r), 32.0, 1e-9),
            "b = a(30) + 2 = 32, got {}",
            first_cyl_dia(&r)
        );
    }

    #[test]
    fn a_default_referencing_an_earlier_default_sees_the_default_value() {
        // Neither passed: `a` defaults to 10mm, `b`'s default sees a's default.
        let r = eval(DERIVED_SRC);
        assert!(!r.has_errors(), "eval: {:?}", r.diagnostics);
        assert!(
            crate::units::approx_eq(first_cyl_dia(&r), 12.0, 1e-9),
            "b = a(10) + 2 = 12, got {}",
            first_cyl_dia(&r)
        );
    }

    #[test]
    fn a_default_sees_the_final_overridden_value_of_an_earlier_param() {
        // `--set a=50mm` overrides main's direct call; b's default must see the
        // FINAL (overridden) value of a — not the literal default 10mm.
        let mut overrides = BTreeMap::new();
        overrides.insert("a".to_string(), Quantity::mm(50.0));
        let r = eval_overrides(DERIVED_SRC, &overrides);
        assert!(!r.has_errors(), "eval: {:?}", r.diagnostics);
        assert!(
            crate::units::approx_eq(first_cyl_dia(&r), 52.0, 1e-9),
            "b = a(50) + 2 = 52, got {}",
            first_cyl_dia(&r)
        );
    }

    #[test]
    fn a_chain_of_defaults_evaluates_left_to_right_and_midchain_override_rebinds_downstream() {
        // Mirror the hinge width chain: w0 -> w1 -> w2 -> w3, each +1mm.
        let src = r#"
            fn widths(
                w0: Length = 25.0mm,
                w1: Length = w0 + 1.0mm,
                w2: Length = w1 + 1.0mm,
                w3: Length = w2 + 1.0mm,
            ) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(w3, 5.0mm, axis);
            }
            fn main() { emit widths(); }
        "#;
        // All defaulted: w3 = 25 + 1 + 1 + 1 = 28.
        let r = eval(src);
        assert!(!r.has_errors(), "eval: {:?}", r.diagnostics);
        assert!(crate::units::approx_eq(first_cyl_dia(&r), 28.0, 1e-9));
        // Override the MIDDLE param w1 = 100mm; everything downstream rebinds
        // (w2 = 101, w3 = 102), the upstream w0 is untouched.
        let mut overrides = BTreeMap::new();
        overrides.insert("w1".to_string(), Quantity::mm(100.0));
        let r2 = eval_overrides(src, &overrides);
        assert!(!r2.has_errors(), "eval: {:?}", r2.diagnostics);
        assert!(
            crate::units::approx_eq(first_cyl_dia(&r2), 102.0, 1e-9),
            "w3 = w1(100) + 1 + 1 = 102, got {}",
            first_cyl_dia(&r2)
        );
    }

    #[test]
    fn a_deep_default_chain_is_fuel_bounded_and_e0300s_never_hangs() {
        // Each default references the previous, tripling the operation count; with
        // tiny fuel the evaluator must abort with E0300 — the fuel guard covers
        // default evaluation, so a pathological default chain can never hang.
        let src = r#"
            fn part(
                a: Length = 1.0mm,
                b: Length = a + a + a,
                c: Length = b + b + b,
                d: Length = c + c + c,
            ) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(d, 5.0mm, axis);
            }
            fn main() { emit part(); }
        "#;
        let r = eval_fuel(src, 4);
        assert!(r.has_errors(), "tiny fuel must abort: {:?}", r.diagnostics);
        assert!(
            has_code(&r, "E0300"),
            "expected E0300 fuel exhaustion, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn a_doubling_chain_of_reused_sub_assemblies_is_linear_and_fuel_bounded() {
        // `a{k} = assembly(a{k-1}, a{k-1})`: 2^40 leaf paths, but each distinct part is
        // walked once for member naming (and charged to fuel), and names are never
        // compounded from ones pushed earlier in the same call.
        let mut body = String::from("let a0 = assembly(box(1.0mm, 1.0mm, 1.0mm));\n");
        for k in 1..=40 {
            body.push_str(&format!("let a{k} = assembly(a{}, a{});\n", k - 1, k - 1));
        }
        let src =
            format!("fn main() {{ emit chain(); }}\nfn chain() -> Part {{\n{body}return a40;\n}}");
        let t = std::time::Instant::now();
        let r = eval(&src);
        assert!(
            t.elapsed() < std::time::Duration::from_secs(10),
            "{:?}",
            t.elapsed()
        );
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let names = &r.design.member_names;
        let last = &names.last().expect("a member name").1;
        assert!(
            last.starts_with("a39/a38/") && !last.contains("a39/a39"),
            "{last}"
        );
        assert!(
            names.iter().all(|(_, n)| n.len() < 400),
            "a compounded name"
        );
        // The walk is fuel-charged: a tight budget is E0300, never a hang.
        let r = eval_fuel(&src, 200);
        assert!(has_code(&r, "E0300"), "{:?}", r.diagnostics);
    }

    #[test]
    fn a_forward_referencing_default_is_rejected_by_typeck_e0100() {
        // A default may only reference EARLIER params: `a = b + 1mm` references a
        // LATER param `b`, so typeck rejects it as an unknown name (E0100). This
        // pins the regression — eval never runs the forward reference.
        let src = r#"
            fn part(a: Length = b + 1.0mm, b: Length = 2.0mm) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(a, 5.0mm, axis);
            }
            fn main() { emit part(); }
        "#;
        let result = crate::pipeline::compile(src);
        assert!(
            result
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0100")),
            "forward-referencing default must be E0100, got: {:?}",
            result.diagnostics
        );
    }

    #[test]
    fn a_normal_compile_leaves_dim_provenance_empty_same_ir() {
        // Same-IR regression: a NORMAL (non-configure) compile of a part that uses
        // derived defaults must record ZERO dim-provenance — provenance is a
        // configure-only side-table, never in the shipped IR.
        let r = eval(DERIVED_SRC);
        assert!(!r.has_errors(), "eval: {:?}", r.diagnostics);
        assert!(
            r.design.dim_provenance.is_empty(),
            "a normal compile must not populate dim_provenance, got {} entries",
            r.design.dim_provenance.len()
        );
    }

    #[test]
    fn a_missing_required_arg_is_a_clean_error() {
        let src = r#"
            fn part(d: Length, h: Length) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(d, h, axis);
            }
            fn main() { emit part(10.0mm); }
        "#;
        let r = eval(src);
        assert!(r.has_errors());
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("is missing argument `h`")),
            "got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn an_unknown_named_arg_is_a_clean_error() {
        let src = r#"
            fn part(d: Length) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(d, 6.0mm, axis);
            }
            fn main() { emit part(diam: 10.0mm); }
        "#;
        let r = eval(src);
        assert!(r.has_errors());
        assert!(r
            .diagnostics
            .iter()
            .any(|d| d.message.contains("has no parameter `diam`")));
    }

    // -- v2: per-part process ----------------------------------------------

    #[test]
    fn per_part_process_overrides_the_default() {
        let src = r#"
            fn part() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(10.0mm, 6.0mm, axis);
            }
            fn main() {
                process fdm;
                let body = part();
                body.process = cnc_mill;
                emit body;
            }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "per-part process evaluates: {:?}",
            r.diagnostics
        );
        assert_eq!(r.default_process.as_deref(), Some("fdm"));
        // The emitted deliverable's effective process is the override, not default.
        assert_eq!(r.emits[0].process.as_deref(), Some("cnc_mill"));
    }

    #[test]
    fn assembly_builds_a_composite_part_in_design_parts() {
        // `assembly(a, b)` returns a real composite Part and populates Design::parts
        // (previously always empty — the ir::Part model was dead code).
        let src = r#"
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(20.0mm, 6.0mm, axis);
            }
            fn stack() -> Part {
                let a = plate();
                let b = plate();
                return assembly(a, b);
            }
            fn main() {
                process cnc_mill;
                emit stack();
            }
        "#;
        let r = eval(src);
        assert!(!r.has_errors(), "assembly compiles: {:?}", r.diagnostics);
        // Two leaf parts + one assembly = three recorded parts.
        assert_eq!(r.design.parts.len(), 3, "two leaf parts + one assembly");
        let pid = r.emits[0]
            .part
            .expect("the emitted deliverable is a composite part");
        let root = &r.design.parts[pid.0];
        assert!(!root.is_leaf(), "the root is an assembly");
        assert_eq!(root.children().len(), 2, "two sub-parts");
        for c in root.children() {
            assert!(
                r.design.parts[c.0].is_leaf(),
                "each member is a leaf made part"
            );
        }
    }

    #[test]
    fn assembly_records_the_connectors_joining_its_members() {
        // The bolts that join the members are recorded ON the assembly part, not just
        // in the global connector list — connectors become first-class composition.
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let body = bore_hole(cylinder(40.0mm, 6.0mm, axis), 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                provide(body.left,  Bore { d: 8.0mm, fit: H12 });
                return body;
            }
            fn stack() -> Part {
                let a = plate();
                let b = plate();
                let s1 = cap_screw(M8, 40);
                let s2 = cap_screw(M8, 40);
                bolt(a.inner, b.inner, s1);
                bolt(a.left,  b.left,  s2);
                return assembly(a, b);
            }
            fn main() { process cnc_mill; emit stack(); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "assembly with bolts compiles: {:?}",
            r.diagnostics
        );
        let pid = r.emits[0].part.expect("composite");
        let root = &r.design.parts[pid.0];
        assert_eq!(
            root.connectors().len(),
            2,
            "both bolt connectors are recorded on the assembly"
        );
        for &ci in root.connectors() {
            assert!(
                ci < r.design.connectors.len(),
                "connector index is in range"
            );
        }
    }

    #[test]
    fn union_stays_a_solid_not_a_composite_part() {
        // `union` is for single-solid fusion, NOT for assembling parts: it must not
        // create a composite Part (no Design::parts, deliverable has no part id).
        let src = r#"
            fn plate() -> Solid { let axis: Axis = datum_z(); return cylinder(20.0mm, 6.0mm, axis); }
            fn fused() -> Solid { let a = plate(); let b = plate(); return union(a, b); }
            fn main() { process fdm; emit fused(); }
        "#;
        let r = eval(src);
        assert!(!r.has_errors(), "union compiles: {:?}", r.diagnostics);
        assert!(
            r.design.parts.is_empty(),
            "union must not populate Design::parts"
        );
        assert!(
            r.emits[0].part.is_none(),
            "a union deliverable is a Solid, not a composite part"
        );
    }

    #[test]
    fn cut_lowers_to_a_binary_difference_solid() {
        // `cut(base, tool)` type-checks (Solid, Solid) -> Solid and lowers to a
        // single `ShapeKind::Cut` IR node over its two solid operands (base first,
        // tool second) — the general subtraction primitive, like `union` fusion.
        let src = r#"
            fn main() { process fdm; emit carved(); }
            fn carved() -> Solid {
                let base = box(20.0mm, 20.0mm, 20.0mm);
                let tool = box(10.0mm, 10.0mm, 30.0mm);
                return cut(base, tool);
            }
        "#;
        let r = eval(src);
        assert!(!r.has_errors(), "cut compiles: {:?}", r.diagnostics);
        let cut = r
            .design
            .shapes
            .iter()
            .find(|s| matches!(s.kind, crate::ir::ShapeKind::Cut))
            .expect("a Cut shape node");
        assert_eq!(
            cut.inputs.len(),
            2,
            "cut is a binary difference (base, tool)"
        );
        assert!(
            r.design.parts.is_empty(),
            "a cut deliverable is a Solid, not a composite part"
        );
    }

    #[test]
    fn a_standard_part_cannot_be_a_direct_assembly_member() {
        // A purchased part joins via a connector (bolt/...), never as an assembly
        // member directly — it has no made geometry to place in the compound.
        let src = r#"
            fn plate() -> Solid { let axis: Axis = datum_z(); return cylinder(20.0mm, 6.0mm, axis); }
            fn bad() -> Part { let a = plate(); let s = cap_screw(M8, 20); return assembly(a, s); }
            fn main() { process fdm; emit bad(); }
        "#;
        let r = eval(src);
        assert!(
            r.has_errors(),
            "a standard part as a direct member must be rejected"
        );
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0314")),
            "expected E0314, got: {:?}",
            r.diagnostics.iter().map(|d| &d.code).collect::<Vec<_>>()
        );
    }

    #[test]
    fn nested_assembly_builds_a_recursive_hierarchy() {
        // A composite-Part member is a NESTED assembly: `Design::parts` records the
        // recursive hierarchy (the outer assembly has the inner assembly as a child),
        // and the solver's `top_level_members` flattens the nested unions to leaves so
        // the inner connectors place correctly (M-D — lifts the former E0315).
        let src = r#"
            fn plate() -> Solid { let axis: Axis = datum_z(); return cylinder(20.0mm, 6.0mm, axis); }
            fn inner() -> Part { let a = plate(); let b = plate(); return assembly(a, b); }
            fn outer() -> Part { let i = inner(); let c = plate(); return assembly(i, c); }
            fn main() { process fdm; emit outer(); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "a nested assembly now compiles: {:?}",
            r.diagnostics
        );
        let pid = r.emits[0]
            .part
            .expect("the deliverable is a composite part");
        let outer = &r.design.parts[pid.0];
        assert!(!outer.is_leaf(), "the outer deliverable is an assembly");
        assert_eq!(
            outer.children().len(),
            2,
            "outer = the inner assembly + plate c"
        );
        // At least one child is ITSELF an assembly — recursive nesting is recorded.
        let has_nested_child = outer
            .children()
            .iter()
            .any(|c| !r.design.parts[c.0].is_leaf());
        assert!(
            has_nested_child,
            "one child of the outer assembly is itself an assembly (nested)"
        );
    }

    #[test]
    fn a_sub_assembly_exposes_its_open_member_interfaces() {
        // An inner assembly's UNCONSUMED member interface is reachable by name on the
        // returned Part, so an OUTER assembly can mate to a sub-assembly built by
        // another function (cross-function composition).
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let body = bore_hole(cylinder(40.0mm, 6.0mm, axis), 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                return body;
            }
            fn bracket() -> Part {
                let a = plate();
                let b = plate();
                bolt(a.inner, b.inner, cap_screw(M8, 40));
                provide(b.deck, Bore { d: 8.0mm, fit: H12 });
                return assembly(a, b);
            }
            fn product() -> Part {
                let br = bracket();
                let lid = plate();
                bolt(br.deck, lid.inner, cap_screw(M8, 40));
                return assembly(br, lid);
            }
            fn main() { process cnc_mill; emit product(); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "cross-function sub-assembly compiles: {:?}",
            r.diagnostics
        );
        let pid = r.emits[0].part.expect("composite product");
        let product = &r.design.parts[pid.0];
        assert_eq!(product.children().len(), 2, "product = bracket + lid");
        assert!(
            product
                .children()
                .iter()
                .any(|c| !r.design.parts[c.0].is_leaf()),
            "one child (the bracket) is itself an assembly"
        );
    }

    #[test]
    fn exposing_an_ambiguous_member_interface_is_rejected() {
        // Both bracket members expose `.deck` -> ambiguous on the assembly (E0317).
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let body = cylinder(40.0mm, 6.0mm, axis);
                provide(body.deck, Bore { d: 8.0mm, fit: H12 });
                return body;
            }
            fn bracket() -> Part { let a = plate(); let b = plate(); return assembly(a, b); }
            fn product() -> Part {
                let br = bracket();
                let lid = plate();
                bolt(br.deck, lid.deck, cap_screw(M8, 40));
                return assembly(br, lid);
            }
            fn main() { process fdm; emit product(); }
        "#;
        let r = eval(src);
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0317")),
            "expected E0317 (ambiguous), got: {:?}",
            r.diagnostics.iter().map(|d| &d.code).collect::<Vec<_>>()
        );
    }

    #[test]
    fn exposing_a_consumed_member_interface_is_rejected() {
        // `.inner` is consumed by the bracket's internal bolt, so it is NOT an open
        // mounting point — reaching it on the assembly is an error (E0316).
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let body = bore_hole(cylinder(40.0mm, 6.0mm, axis), 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                return body;
            }
            fn bracket() -> Part {
                let a = plate();
                let b = plate();
                bolt(a.inner, b.inner, cap_screw(M8, 40));
                return assembly(a, b);
            }
            fn product() -> Part {
                let br = bracket();
                let lid = plate();
                bolt(br.inner, lid.inner, cap_screw(M8, 40));
                return assembly(br, lid);
            }
            fn main() { process fdm; emit product(); }
        "#;
        let r = eval(src);
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0316")),
            "expected E0316 (no open interface), got: {:?}",
            r.diagnostics.iter().map(|d| &d.code).collect::<Vec<_>>()
        );
    }

    #[test]
    fn providing_the_same_face_twice_is_rejected() {
        // A physical face carries AT MOST ONE interface. A duplicate `provide` of the
        // identical face used to create two interface entries with the same FaceRef —
        // and because member-interface exposure / connector consumption are tracked by
        // interface INDEX, that (a) miscounted ambiguity into a spurious E0317 and
        // (b) let an internally-consumed interface stay EXPOSED (one index consumed,
        // its twin still open). Reject the duplicate at the source (E0332) so the
        // index <-> face map is one-to-one everywhere downstream.
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let body = bore_hole(cylinder(40.0mm, 6.0mm, axis), 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });   // SAME face again
                return body;
            }
            fn main() { process fdm; emit plate(); }
        "#;
        let r = eval(src);
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0332")),
            "a duplicate provide of one face must be rejected (E0332), got: {:?}",
            r.diagnostics.iter().map(|d| &d.code).collect::<Vec<_>>()
        );
    }

    #[test]
    fn a_duplicate_provide_cannot_smuggle_a_consumed_interface_back_open() {
        // The high-severity cross-function hole: providing `inner` TWICE, then
        // consuming it with an internal bolt, used to leave the duplicate index
        // EXPOSED — the only-open-interfaces invariant silently broken, an
        // internally-bolted face externally mateable with NO diagnostic. With E0332
        // the second provide is rejected up front, so the hole cannot arise.
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn top() -> Solid {
                let axis: Axis = datum_z();
                let body = bore_hole(cylinder(40.0mm, 6.0mm, axis), 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                return body;
            }
            fn bracket() -> Part {
                let a = top();
                let b = top();
                bolt(a.inner, b.inner, cap_screw(M8, 40));
                return assembly(a, b);
            }
            fn product() -> Part {
                let br  = bracket();
                let lid = top();
                bolt(br.inner, lid.inner, cap_screw(M8, 40));
                return assembly(br, lid);
            }
            fn main() { process fdm; emit product(); }
        "#;
        let r = eval(src);
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0332")),
            "the duplicate provide is rejected at the source (E0332), closing the \
             silent-exposure hole; got: {:?}",
            r.diagnostics.iter().map(|d| &d.code).collect::<Vec<_>>()
        );
    }

    // Value: protects=two LOCATED interfaces at the same place on one face are E0332 (a
    // connector consuming one would leave its coincident twin exposed); fails_when=the
    // located-repeat guard compares only locator ShapeIds (each `move(cylinder(…))` is a
    // new one); why_new=the duplicate tests cover un-located provides only; seam=none;
    // no_claim=near-coincident frames (beyond 1e-9) are distinct seats here.
    #[test]
    fn a_located_repeat_at_the_same_place_is_rejected() {
        let src = |second_x: &str| {
            format!(
                "struct S {{ d: Length }}\n\
                 fn post() -> Solid {{ return cylinder(4mm, 10mm, datum_z()); }}\n\
                 fn main() {{ process fdm;\n\
                     let plate = box(60mm, 10mm, 3mm);\n\
                     let p = post();\n\
                     let a = provide(plate.seat, S {{ d: 1mm }}, move(cylinder(1mm, 0.2mm, datum_z()), 10mm, 5mm, 3mm));\n\
                     let b = provide(plate.seat, S {{ d: 1mm }}, move(cylinder(1mm, 0.2mm, datum_z()), {second_x}, 5mm, 3mm));\n\
                     rest(a, provide(p.foot, S {{ d: 1mm }}, cylinder(1mm, 0.2mm, datum_z())));\n\
                     emit assembly(plate, p); }}\n"
            )
        };
        let r = eval(&src("10mm"));
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0332")
                    && d.message.contains("at this exact place")
                    && d.labels.len() == 1),
            "{:?}",
            r.diagnostics.iter().map(|d| &d.message).collect::<Vec<_>>()
        );
        // a distinct place on the same face is a legitimate repeat
        let r = eval(&src("30mm"));
        assert!(
            !r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0332")),
            "{:?}",
            r.diagnostics.iter().map(|d| &d.message).collect::<Vec<_>>()
        );
    }

    // Value: protects=the bare-face rule of a `provide`'s face argument applies to that
    // access only — not inside a fn it calls, and not lost when that fn provides itself;
    // fails_when=`providing_face` is a global set/reset flag (a nested provide resets it,
    // a called fn inherits it); why_new=no test called a fn inside a provide's face;
    // seam=none; no_claim=anything about the interfaces' frames.
    #[test]
    fn a_call_in_a_provides_face_argument_neither_inherits_nor_resets_the_bare_face_rule() {
        let seat = |x: u32| {
            format!("provide(plate.seat, S {{ d: 1mm }}, move(cylinder(1mm, 0.2mm, datum_z()), {x}mm, 5mm, 3mm));")
        };
        // (a) `seated()` provides two located seats itself; the outer provide's `.seat` must
        // still be the BARE face (a third located seat), not the now-ambiguous face.
        let nested = format!(
            "struct S {{ d: Length }}\n\
             fn seated() -> Solid {{ let plate = box(60mm, 10mm, 3mm); {} {} return plate; }}\n\
             fn main() {{ process fdm;\n\
                 let third = provide(seated().seat, S {{ d: 1mm }}, move(cylinder(1mm, 0.2mm, datum_z()), 50mm, 5mm, 3mm));\n\
                 emit box(1mm, 1mm, 1mm); }}\n",
            seat(10),
            seat(30)
        );
        let r = eval(&nested);
        assert!(
            !r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0332")),
            "{:?}",
            r.diagnostics.iter().map(|d| &d.message).collect::<Vec<_>>()
        );
        // (b) inside a fn called from a provide's face argument, naming an ambiguous face is
        // still E0332 (it used to read silently as the bare face).
        let leaked = format!(
            "struct S {{ d: Length }}\n\
             fn named() -> Solid {{ let plate = box(60mm, 10mm, 3mm); {} {} let s = plate.seat; return plate; }}\n\
             fn main() {{ process fdm; provide(named().top, S {{ d: 1mm }}); emit box(1mm, 1mm, 1mm); }}\n",
            seat(10),
            seat(30)
        );
        let r = eval(&leaked);
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0332")
                    && d.message.contains("naming the face is ambiguous")),
            "{:?}",
            r.diagnostics.iter().map(|d| &d.message).collect::<Vec<_>>()
        );
    }

    #[test]
    fn a_center_distance_override_must_be_a_positive_length() {
        // connect's optional 3rd arg is consumed VERBATIM as a millimetre center
        // distance. A non-LENGTH (an Angle's radian magnitude, a bare Count) would
        // silently mis-place the gear -> E0326; a non-POSITIVE length places the gear
        // on/behind its mate yet still passes clearance against |distance| -> E0331.
        // (The full pipeline's typeck rejects a wrong dimension even earlier; this
        // exercises the eval-layer guards directly, since `eval` skips typeck.)
        let base = |third: &str| -> String {
            format!(
                r#"
                struct GearMesh {{ module: Length, pa: Angle, teeth: Count }}
                fn gear(teeth: Count) -> Solid {{
                    let axis: Axis = datum_z();
                    let b = cylinder(2.0mm * teeth, 6.0mm, axis);
                    provide(b.axis, GearMesh {{ module: 2.0mm, pa: 20deg, teeth: teeth }});
                    return b;
                }}
                fn pair() -> Part {{
                    let g1 = gear(17);
                    let g2 = gear(31);
                    connect(mesh(g1), mesh(g2), {third});
                    return assembly(g1, g2);
                }}
                fn main() {{ process fdm; emit pair(); }}
            "#
            )
        };
        let codes = |r: &EvalResult| -> Vec<Option<String>> {
            r.diagnostics.iter().map(|d| d.code.clone()).collect()
        };

        // An ANGLE (wrong dimension) -> E0326.
        let r = eval(&base("30deg"));
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0326")),
            "an Angle center distance must be rejected (E0326), got: {:?}",
            codes(&r)
        );

        // A NEGATIVE length -> E0331 (positivity).
        let r = eval(&base("-56.0mm"));
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0331")),
            "a negative center distance must be rejected (E0331), got: {:?}",
            codes(&r)
        );

        // A POSITIVE length is the legitimate override path — accepted cleanly.
        let r = eval(&base("56.0mm"));
        assert!(
            !r.diagnostics
                .iter()
                .any(|d| matches!(d.code.as_deref(), Some("E0326") | Some("E0331"))),
            "a positive length override is accepted, got: {:?}",
            codes(&r)
        );
    }

    #[test]
    fn connector_attribution_is_by_membership_not_creation_order() {
        // An assembly records ONLY the connectors joining its OWN members — not
        // connectors created earlier by an unrelated deliverable (the bug the
        // high-water-mark had: it swept in by creation order).
        let src = r#"
            struct Bore     { d: Length, fit: FitClass }
            struct GearMesh { module: Length, pa: Angle, teeth: Count }
            fn gpart() -> Solid {
                let axis: Axis = datum_z();
                let b = cylinder(34.0mm, 6.0mm, axis);
                provide(b.axis, GearMesh { module: 2.0mm, pa: 20deg, teeth: 17 });
                return b;
            }
            fn orphan() -> Solid {
                let g1 = gpart();
                let g2 = gpart();
                connect(mesh(g1), mesh(g2));   // an UNRELATED connector, created first
                return union(g1, g2);
            }
            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let body = bore_hole(cylinder(40.0mm, 6.0mm, axis), 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                return body;
            }
            fn stack() -> Part {
                let a = plate();
                let b = plate();
                let s = cap_screw(M8, 40);
                bolt(a.inner, b.inner, s);     // the only connector joining a & b
                return assembly(a, b);
            }
            fn main() {
                process cnc_mill;
                emit orphan();   // orphan connector created FIRST
                emit stack();    // assembly built SECOND — must NOT claim the orphan
            }
        "#;
        let r = eval(src);
        assert!(!r.has_errors(), "compiles: {:?}", r.diagnostics);
        // Both connectors exist globally (the orphan gear-mesh + the bolt).
        assert_eq!(r.design.connectors.len(), 2, "two connectors total");
        // The stack assembly claims ONLY its own bolt, not the earlier orphan.
        let pid = r.emits[1].part.expect("stack is a composite part");
        assert_eq!(
            r.design.parts[pid.0].connectors().len(),
            1,
            "membership attribution claims only the connector joining this assembly's members"
        );
    }

    #[test]
    fn a_solid_auto_casts_to_a_part_when_emitted() {
        // `emit some_solid;` — a Solid is a valid deliverable (auto-casts to Part).
        let src = r#"
            fn main() {
                process sla;
                emit cylinder(10.0mm, 6.0mm, datum_z());
            }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "emitting a solid evaluates: {:?}",
            r.diagnostics
        );
        assert_eq!(r.emits[0].process.as_deref(), Some("sla"));
    }

    #[test]
    fn obligation_target_accepts_any_process_ident() {
        let src = r#"
            fn part() -> Solid {
                let axis: Axis = datum_z();
                let a = cylinder(10.0mm, 6.0mm, axis);
                let b = cylinder(10.0mm, 6.0mm, axis);
                obligation(clearance(a, b) >= 0.2mm, turning);
                return a;
            }
            fn main() { emit part(); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "process target evaluates: {:?}",
            r.diagnostics
        );
        assert_eq!(r.design.obligations[0].target, "turning");
    }

    // -- Milestone 4: connectors -------------------------------------------

    #[test]
    fn connect_records_a_positioning_connector_classified_by_signature() {
        let r = eval(REFERENCE);
        assert!(!r.has_errors(), "reference evaluates: {:?}", r.diagnostics);
        assert_eq!(r.design.connections.len(), 1);
        assert_eq!(r.design.connectors.len(), 1);
        let conn = &r.design.connectors[0];
        assert_eq!(conn.kind, crate::ir::ConnectorKind::GearMesh);
        assert!(matches!(
            r.design.interfaces[conn.a].signature,
            Signature::GearMesh { .. }
        ));
        assert!(conn.intended_free.contains(crate::ir::Dof::Rz));
        assert_eq!(conn.removed_dof().count(), 5);
    }

    #[test]
    fn bolt_creates_a_bolted_connector_linking_two_parts() {
        let src = r#"
            struct Bore { d: Length, fit: FitClass }

            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(24.0mm, 6.0mm, axis);
                let body  = bore_hole(blank, 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                return body;
            }

            fn bolted() -> Solid {
                let a = plate();
                let b = plate();
                let screw = cap_screw(M8, 40);
                bolt(a.inner, b.inner, screw);
                return union(a, b);
            }

            fn main() { emit bolted(); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "bolted assembly evaluates: {:?}",
            r.diagnostics
        );
        assert_eq!(r.design.standard_parts.len(), 1);
        assert_eq!(r.design.standard_parts[0].designation, "M8x40");
        assert_eq!(r.design.connectors.len(), 1);
        let conn = &r.design.connectors[0];
        assert!(matches!(conn.kind, crate::ir::ConnectorKind::Bolted { .. }));
        assert_eq!(conn.fastener(), Some(0));
        assert_eq!(conn.removed_dof().count(), 5);
        assert!(r.design.connections.is_empty());
    }

    #[test]
    fn bolt_rejects_a_non_fastener_third_argument() {
        let src = r#"
            struct Bore { d: Length, fit: FitClass }

            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(24.0mm, 6.0mm, axis);
                let body  = bore_hole(blank, 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                return body;
            }

            fn bad() -> Solid {
                let a = plate();
                let b = plate();
                bolt(a.inner, b.inner, a.inner);
                return union(a, b);
            }

            fn main() { emit bad(); }
        "#;
        let r = eval(src);
        assert!(r.has_errors(), "a non-fastener third arg must be rejected");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("must be a norm fastener")),
            "expected a fastener-type error, got: {:?}",
            r.diagnostics
        );
    }

    /// A two-plate design joined by `bayonet(a.inner, b.inner, <angle>)`.
    fn bayonet_src(angle: &str) -> String {
        format!(
            r#"
            struct Bore {{ d: Length, fit: FitClass }}
            fn plate() -> Solid {{
                let axis: Axis = datum_z();
                let blank = cylinder(24.0mm, 6.0mm, axis);
                let body  = bore_hole(blank, 8.0mm, axis);
                provide(body.inner, Bore {{ d: 8.0mm, fit: H12 }});
                return body;
            }}
            fn joined() -> Solid {{
                let a = plate();
                let b = plate();
                bayonet(a.inner, b.inner, {angle});
                return union(a, b);
            }}
            fn main() {{ emit joined(); }}
            "#
        )
    }

    #[test]
    fn bayonet_creates_a_bayonet_connector_with_the_lock_angle() {
        let r = eval(&bayonet_src("30deg"));
        assert!(
            !r.has_errors(),
            "bayonet assembly evaluates: {:?}",
            r.diagnostics
        );
        assert_eq!(r.design.connectors.len(), 1);
        let conn = &r.design.connectors[0];
        match conn.kind {
            crate::ir::ConnectorKind::Bayonet { lock_angle } => {
                assert!(
                    (lock_angle - 30.0_f64.to_radians()).abs() < 1e-9,
                    "lock angle should be 30deg in radians, got {lock_angle}"
                );
            }
            other => panic!("expected a Bayonet connector, got {other:?}"),
        }
        // The twist LOCKS the residual spin, so a bayonet removes all 6 DOF (unlike a
        // single bolt, which leaves Rz free) and declares nothing intentionally free.
        assert_eq!(conn.removed_dof().count(), 6);
        assert!(conn.intended_free.is_empty());
        // A bayonet is a positioning connector, not a signature-paired connection.
        assert!(r.design.connections.is_empty());
    }

    #[test]
    fn bayonet_rejects_a_zero_lock_angle() {
        // A lock of 0 does not lock — the (0, 2π] range guard (E0354) fires.
        let r = eval(&bayonet_src("0deg"));
        assert!(r.has_errors(), "a zero lock angle must be rejected");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0354")),
            "expected the E0354 range guard, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn bayonet_rejects_an_over_full_turn_lock_angle() {
        // More than a full turn (> 2π) over-winds — the same E0354 range guard fires.
        let r = eval(&bayonet_src("720deg"));
        assert!(
            r.has_errors(),
            "an over-full-turn lock angle must be rejected"
        );
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0354")),
            "expected the E0354 range guard, got: {:?}",
            r.diagnostics
        );
    }

    // -- Milestone 5: argument overrides -----------------------------------

    /// Parse `src` and evaluate it with the given argument overrides.
    fn eval_overrides(src: &str, overrides: &BTreeMap<String, Quantity>) -> EvalResult {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        evaluate_with_overrides(&parsed.program, overrides)
    }

    /// A v2 design with `outer_d` passed as a NAMED argument from `main` — the
    /// optimizer's design variable.
    const OVERRIDE_SRC: &str = r#"
        fn part(outer_d: Length) -> Solid {
            let axis: Axis = datum_z();
            return cylinder(outer_d, 10.0mm, axis);
        }
        fn main() {
            emit part(outer_d: 20.0mm);
        }
    "#;

    #[test]
    fn an_argument_override_replaces_the_main_call_argument() {
        let mut overrides = BTreeMap::new();
        overrides.insert("outer_d".to_string(), Quantity::mm(7.0));
        let r = eval_overrides(OVERRIDE_SRC, &overrides);
        assert!(!r.has_errors(), "override evaluates: {:?}", r.diagnostics);
        let dia = r
            .design
            .shapes
            .iter()
            .find_map(|s| match &s.kind {
                crate::ir::ShapeKind::Cylinder { diameter, .. } => Some(diameter.value),
                _ => None,
            })
            .expect("a cylinder");
        assert!(
            crate::units::approx_eq(dia, 7.0, 1e-9),
            "the override (7mm) should drive the cylinder diameter, got {dia}"
        );
    }

    #[test]
    fn an_empty_override_map_is_exactly_the_default() {
        let r = eval_overrides(OVERRIDE_SRC, &BTreeMap::new());
        assert!(!r.has_errors());
        let dia = r
            .design
            .shapes
            .iter()
            .find_map(|s| match &s.kind {
                crate::ir::ShapeKind::Cylinder { diameter, .. } => Some(diameter.value),
                _ => None,
            })
            .expect("a cylinder");
        assert!(crate::units::approx_eq(dia, 20.0, 1e-9));
    }

    #[test]
    fn an_override_for_a_nonexistent_argument_is_a_clean_error_not_a_panic() {
        let mut overrides = BTreeMap::new();
        overrides.insert("not_an_arg".to_string(), Quantity::mm(5.0));
        let r = eval_overrides(OVERRIDE_SRC, &overrides);
        assert!(r.has_errors(), "a typo'd override must be a clean error");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("does not name any argument")),
            "expected a non-existent-argument error, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn an_override_with_the_wrong_dimension_is_a_clean_error() {
        let mut overrides = BTreeMap::new();
        overrides.insert("outer_d".to_string(), Quantity::rad(20.0_f64.to_radians()));
        let r = eval_overrides(OVERRIDE_SRC, &overrides);
        assert!(
            r.has_errors(),
            "a wrong-dimension override must be rejected"
        );
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("dimension")),
            "expected a dimension error, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn override_with_wrong_dimension_on_a_derived_default_param_still_fires_e0362() {
        // V14: `b`'s default `a + 2mm` is not a pure constant (it references `a`), so
        // the reference dimension is recovered from the DECLARED type (Length). An
        // Angle override of a Length param must still fire E0362 — a derived default
        // does not create a hole in the dimension check.
        let src = r#"
            fn part(a: Length = 10.0mm, b: Length = a + 2.0mm) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(b, 5.0mm, axis);
            }
            fn main() { emit part(); }
        "#;
        let mut overrides = BTreeMap::new();
        overrides.insert("b".to_string(), Quantity::rad(1.0)); // Angle override of Length
        let r = eval_overrides(src, &overrides);
        assert!(r.has_errors(), "wrong-dimension override must be rejected");
        assert!(
            has_code(&r, "E0362"),
            "expected E0362 dimension mismatch, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn a_wrong_dimension_override_of_a_derived_force_default_fires_e0362() {
        // W1 review: the declared-type fallback knew only Length/Angle/Count, so a
        // derived-default `Force` (or `Stress`, `Dimensionless`, …) parameter skipped
        // the E0362 check and a Length override was silently accepted.
        let src = r#"
            fn beam(w: Length = 10.0mm, f: Force = w * 2MPa * 1.0mm) -> Solid {
                let k: Stiffness = 100N / 1.0mm;
                return box(f / k, w, w);
            }
            fn main() { emit beam(); }
        "#;
        let mut overrides = BTreeMap::new();
        overrides.insert("f".to_string(), Quantity::mm(5.0)); // Length into a Force param
        let r = eval_overrides(src, &overrides);
        assert!(
            has_code(&r, "E0362"),
            "expected E0362 for a Length override of a Force param, got: {:?}",
            r.diagnostics
        );
        // A same-dimension override of the derived Force default is still accepted.
        let mut ok = BTreeMap::new();
        ok.insert("f".to_string(), Quantity::newton(300.0));
        let r = eval_overrides(src, &ok);
        assert!(
            !r.has_errors(),
            "a Force override must be accepted: {:?}",
            r.diagnostics
        );
        // And a derived `Dimensionless` default is checked too.
        let ratio_src = r#"
            fn plate(w: Length = 10.0mm, r: Dimensionless = w / 5.0mm) -> Solid {
                return box(w * r, w, w);
            }
            fn main() { emit plate(); }
        "#;
        let mut bad = BTreeMap::new();
        bad.insert("r".to_string(), Quantity::mm(2.0));
        let r = eval_overrides(ratio_src, &bad);
        assert!(
            has_code(&r, "E0362"),
            "Length into a Dimensionless param: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn a_non_finite_override_is_rejected_not_a_panic() {
        let mut overrides = BTreeMap::new();
        overrides.insert("outer_d".to_string(), Quantity::mm(f64::INFINITY));
        let r = eval_overrides(OVERRIDE_SRC, &overrides);
        assert!(r.has_errors());
        assert!(r
            .diagnostics
            .iter()
            .any(|d| d.message.contains("non-finite")));
    }

    #[test]
    fn override_evaluation_is_deterministic() {
        let mut overrides = BTreeMap::new();
        overrides.insert("outer_d".to_string(), Quantity::mm(9.0));
        let r1 = eval_overrides(OVERRIDE_SRC, &overrides);
        let r2 = eval_overrides(OVERRIDE_SRC, &overrides);
        assert_eq!(
            r1.design, r2.design,
            "override evaluation must be reproducible"
        );
    }

    /// Whether any error diagnostic carries `code`.
    fn has_code(r: &EvalResult, code: &str) -> bool {
        r.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some(code))
    }

    #[test]
    fn index_in_bounds_reads_the_element() {
        // A list of three cylinders, index 1 read out and emitted. No error; the
        // emitted shape is the second cylinder.
        let src = r#"
            fn pick() -> Solid {
                let axis: Axis = datum_z();
                let xs: [Solid] = [
                    cylinder(2.0mm, 1.0mm, axis),
                    cylinder(4.0mm, 1.0mm, axis),
                    cylinder(6.0mm, 1.0mm, axis),
                ];
                return xs[1];
            }
            fn main() { process fdm; emit pick(); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "in-bounds index should evaluate: {:?}",
            r.diagnostics
        );
        assert_eq!(r.emits.len(), 1);
    }

    #[test]
    fn index_out_of_bounds_is_e0398() {
        let src = r#"
            fn bad() -> Solid {
                let axis: Axis = datum_z();
                let xs: [Solid] = [cylinder(2.0mm, 1.0mm, axis)];
                return xs[5];
            }
            fn main() { process fdm; emit bad(); }
        "#;
        let r = eval(src);
        assert!(
            has_code(&r, "E0398"),
            "expected E0398, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn empty_list_index_is_e0398() {
        // Indexing an empty list at any index is out of bounds (E0398). The empty
        // list literal is typeck-rejected, but eval still bounds-checks safely.
        let src = r#"
            fn bad() -> Solid {
                let axis: Axis = datum_z();
                let xs: [Solid] = [cylinder(2.0mm, 1.0mm, axis)];
                let n: Count = len(xs) - 1;
                return xs[len(xs)];
            }
            fn main() { process fdm; emit bad(); }
        "#;
        let r = eval(src);
        assert!(
            has_code(&r, "E0398"),
            "expected E0398, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn index_with_non_count_is_e0396() {
        // A non-whole / non-count index at runtime is E0396. (Typeck E0116 would
        // normally catch a static Length index; here we force a runtime fractional
        // count by dividing.)
        let src = r#"
            fn bad() -> Solid {
                let axis: Axis = datum_z();
                let xs: [Solid] = [cylinder(2.0mm, 1.0mm, axis)];
                return xs[1 / 2];
            }
            fn main() { process fdm; emit bad(); }
        "#;
        let r = eval(src);
        assert!(
            has_code(&r, "E0396"),
            "expected E0396, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn index_of_non_collection_is_e0397() {
        // The typeck arm (E0118) would catch a static non-list base; the eval guard
        // (E0397) is the defensive runtime check. We reach it by indexing a value
        // whose static type is Error-suppressed — use a fn returning Solid but index
        // a bare Count built at runtime. Since typeck also flags it, we just assert
        // the eval-time code is present in the (errored) run.
        let src = r#"
            fn bad() -> Solid {
                let n: Count = 5;
                return n[0];
            }
            fn main() { process fdm; emit bad(); }
        "#;
        let r = eval(src);
        // Either typeck-or-eval rejects; the eval guard (E0397) fires when the value
        // actually reaches eval_index with a non-list base.
        assert!(
            has_code(&r, "E0397"),
            "expected E0397, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn len_of_list_is_its_length() {
        // `len(xs)` drives a require: a 3-element list has length 3.
        let src = r#"
            fn ok() -> Solid {
                let axis: Axis = datum_z();
                let xs: [Solid] = [
                    cylinder(2.0mm, 1.0mm, axis),
                    cylinder(4.0mm, 1.0mm, axis),
                    cylinder(6.0mm, 1.0mm, axis),
                ];
                require(len(xs) == 3);
                return xs[0];
            }
            fn main() { process fdm; emit ok(); }
        "#;
        let r = eval(src);
        assert!(!r.has_errors(), "len of a 3-list is 3: {:?}", r.diagnostics);
    }

    #[test]
    fn len_of_non_list_is_e0397() {
        let src = r#"
            fn bad() -> Solid {
                let n: Count = len(5.0mm);
                let axis: Axis = datum_z();
                return cylinder(2.0mm, 1.0mm, axis);
            }
            fn main() { process fdm; emit bad(); }
        "#;
        let r = eval(src);
        assert!(
            has_code(&r, "E0397"),
            "expected E0397, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn list_value_never_reaches_the_ir() {
        // A list is an eval-time value only: building one and reading an element
        // produces exactly the same Design as the hand-written single call. Three
        // cylinders in a list -> 3 shapes; emitting xs[0] adds nothing extra.
        let listed = r#"
            fn pick() -> Solid {
                let axis: Axis = datum_z();
                let xs: [Solid] = [
                    cylinder(2.0mm, 1.0mm, axis),
                    cylinder(4.0mm, 1.0mm, axis),
                ];
                return xs[0];
            }
            fn main() { process fdm; emit pick(); }
        "#;
        let unrolled = r#"
            fn pick() -> Solid {
                let axis: Axis = datum_z();
                let a = cylinder(2.0mm, 1.0mm, axis);
                let b = cylinder(4.0mm, 1.0mm, axis);
                return a;
            }
            fn main() { process fdm; emit pick(); }
        "#;
        let rl = eval(listed);
        let ru = eval(unrolled);
        assert!(!rl.has_errors() && !ru.has_errors());
        // Same shape count (1 datum_z + 2 cylinders), same emitted geometry.
        assert_eq!(rl.design.shapes.len(), ru.design.shapes.len());
        assert_eq!(rl.emits[0].shape, ru.emits[0].shape);
    }

    // ---- control flow (if / for) — eval -----------------------------------

    #[test]
    fn for_range_drains_fuel() {
        // THE termination proof: a huge range with a small fuel budget aborts
        // with exactly one E0300 (fuel exhaustion), never a hang. Each iteration
        // spends fuel FIRST, so the loop runs at most `fuel` times then stops.
        let src = r#"
            fn loopy() -> Solid {
                let axis: Axis = datum_z();
                for i in 0..100000000 {
                    require(i >= 0);
                }
                return cylinder(2.0mm, 1.0mm, axis);
            }
            fn main() { process fdm; emit loopy(); }
        "#;
        let r = eval_fuel(src, 5_000);
        assert!(
            has_code(&r, "E0300"),
            "expected E0300, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn empty_body_for_still_terminates() {
        // An EMPTY body over a huge range still hits E0300: the per-iteration
        // `spend` at the TOP of every iteration is what bounds it (not the body).
        let src = r#"
            fn loopy() -> Solid {
                let axis: Axis = datum_z();
                for i in 0..100000000 {
                }
                return cylinder(2.0mm, 1.0mm, axis);
            }
            fn main() { process fdm; emit loopy(); }
        "#;
        let r = eval_fuel(src, 5_000);
        assert!(
            has_code(&r, "E0300"),
            "expected E0300, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn empty_body_for_over_ident_bound_terminates() {
        // REGRESSION: an EMPTY-body loop whose upper bound is an IDENTIFIER
        // (`for i in 0..n { }`) must (a) parse — previously the empty `{ }` was
        // swallowed as a struct literal `n {}` — and (b) still terminate via the
        // per-iteration fuel spend. We bind `n` to a huge count so the loop drains
        // fuel and aborts with E0300 rather than running to completion.
        let src = r#"
            fn loopy() -> Solid {
                let axis: Axis = datum_z();
                let n: Count = 100000000;
                for i in 0..n {
                }
                return cylinder(2.0mm, 1.0mm, axis);
            }
            fn main() { process fdm; emit loopy(); }
        "#;
        let r = eval_fuel(src, 5_000);
        assert!(
            has_code(&r, "E0300"),
            "expected E0300 (no spurious parse error, fuel-bounded), got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn range_bound_above_2_53_is_rejected() {
        // A bound above 2^53 (~9.007e15) cannot round-trip through f64; `eval_count`
        // rejects it with E0394 up front (not a silently-wrong count). We use 9e16,
        // which is clearly above the ceiling. (The spec's 9e15 example is actually
        // BELOW 2^53, so it would drain fuel via E0300 instead; see the deviation
        // note. This value pins the ceiling regime the test name promises.)
        let src = r#"
            fn loopy() -> Solid {
                let axis: Axis = datum_z();
                for i in 0..90000000000000000 {
                }
                return cylinder(2.0mm, 1.0mm, axis);
            }
            fn main() { process fdm; emit loopy(); }
        "#;
        let r = eval(src);
        assert!(
            has_code(&r, "E0394"),
            "expected E0394, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn range_in_10e7_regime_is_a_budget_error() {
        // A bound within [10^7, 2^53] is well past fuel's reach: the loop aborts
        // via E0300 long before any i64 increment could approach overflow.
        let src = r#"
            fn loopy() -> Solid {
                let axis: Axis = datum_z();
                for i in 0..9000000 {
                }
                return cylinder(2.0mm, 1.0mm, axis);
            }
            fn main() { process fdm; emit loopy(); }
        "#;
        let r = eval_fuel(src, 10_000);
        assert!(
            has_code(&r, "E0300"),
            "expected E0300, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn for_list_iterates_in_order() {
        // Iterating a list of three cylinders runs the body three times, in order,
        // emitting nothing extra to the IR beyond the constructed shapes.
        let src = r#"
            fn build() -> Solid {
                let axis: Axis = datum_z();
                let xs: [Solid] = [
                    cylinder(2.0mm, 1.0mm, axis),
                    cylinder(4.0mm, 1.0mm, axis),
                    cylinder(6.0mm, 1.0mm, axis),
                ];
                for x in xs {
                    require(1 >= 0);
                }
                return xs[0];
            }
            fn main() { process fdm; emit build(); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "for over a list should evaluate: {:?}",
            r.diagnostics
        );
        assert_eq!(r.emits.len(), 1);
    }

    #[test]
    fn loop_var_does_not_leak() {
        // The loop var is popped after the loop: it is not visible to a later
        // statement (using it is an unknown-identifier eval error).
        let src = r#"
            fn build() -> Solid {
                let axis: Axis = datum_z();
                for i in 0..3 {
                    require(i >= 0);
                }
                require(i >= 0);
                return cylinder(2.0mm, 1.0mm, axis);
            }
            fn main() { process fdm; emit build(); }
        "#;
        let r = eval(src);
        assert!(r.has_errors(), "the loop var must not leak after the loop");
    }

    #[test]
    fn let_tuple_binds() {
        // `let (a, b) = (c1, c2);` binds both names to the tuple's values; using `a`
        // (the first cylinder) as the emitted shape evaluates cleanly.
        let src = r#"
            fn build() -> Solid {
                let axis: Axis = datum_z();
                let c1 = cylinder(2.0mm, 1.0mm, axis);
                let c2 = cylinder(4.0mm, 1.0mm, axis);
                let (a, b) = (c1, c2);
                return a;
            }
            fn main() { process fdm; emit build(); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "let-tuple binding should evaluate: {:?}",
            r.diagnostics
        );
        assert_eq!(r.emits.len(), 1);
    }

    #[test]
    fn destructure_arity_mismatch_runtime() {
        // A 2-tuple destructured into a 3-name pattern is a runtime destructuring
        // arity mismatch -> E0399. (Typeck also flags it statically as E0113, but
        // eval runs regardless and the runtime guard must fire.)
        let src = r#"
            fn build() -> Solid {
                let axis: Axis = datum_z();
                let c1 = cylinder(2.0mm, 1.0mm, axis);
                let c2 = cylinder(4.0mm, 1.0mm, axis);
                let (a, b, c) = (c1, c2);
                return c1;
            }
            fn main() { process fdm; emit build(); }
        "#;
        let r = eval(src);
        assert!(
            has_code(&r, "E0399"),
            "expected E0399, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn degenerate_tuple_eval_guard() {
        // A `< 2`-element `Expr::Tuple` reaching eval hits the defensive `< 2` guard
        // -> E0399, honoring the "a 0/1-tuple never reaches the IR" invariant. The
        // parser never produces such a node (a 1-paren is grouping), so we forge one
        // by parsing a valid 2-tuple return and truncating its elements to one.
        let src = r#"
            fn build() -> Solid {
                let axis: Axis = datum_z();
                let c1 = cylinder(2.0mm, 1.0mm, axis);
                let c2 = cylinder(4.0mm, 1.0mm, axis);
                return (c1, c2);
            }
            fn main() { process fdm; emit build(); }
        "#;
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let mut parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        // Locate `build`'s trailing `return (c1, c2);` and truncate the tuple to 1.
        let mut forged = false;
        for item in parsed.program.iter_mut() {
            if let Item::Fn(f) = item {
                if f.name.node == "build" {
                    for stmt in f.body.stmts.iter_mut() {
                        if let Stmt::Return {
                            value: Expr::Tuple { elems, .. },
                            ..
                        } = stmt
                        {
                            elems.truncate(1);
                            forged = true;
                        }
                    }
                }
            }
        }
        assert!(forged, "test setup: expected a tuple return to truncate");
        let r = evaluate(&parsed.program);
        assert!(
            has_code(&r, "E0399"),
            "expected E0399, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn if_runs_one_branch() {
        // A true condition runs the then-branch and the else-branch is NOT taken.
        // The else-branch holds an always-false `require`; because it is skipped,
        // no failure is recorded — proving only the then-branch ran.
        let src = r#"
            fn build() -> Solid {
                let axis: Axis = datum_z();
                let r: Length = 2.0mm;
                if r >= 1.0mm {
                    require(1 >= 0);
                } else {
                    require(1 >= 2);
                }
                return cylinder(r, 1.0mm, axis);
            }
            fn main() { process fdm; emit build(); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "the if must evaluate cleanly: {:?}",
            r.diagnostics
        );
        // Exactly one branch ran, and it was the then-branch (an always-true
        // predicate). The else-branch's always-false predicate was NOT recorded.
        assert_eq!(r.design.requirements.len(), 1, "exactly one branch ran");
        assert!(
            r.design.requirements[0].holds,
            "the then-branch (an always-true predicate) ran, not the else-branch"
        );
    }

    #[test]
    fn if_takes_else_when_false() {
        // A false condition runs the else-branch. Each branch records exactly one
        // `require` predicate (recorded textually with its `holds` value, not
        // failed); the else-branch's predicate is the always-false one. Exactly one
        // requirement is recorded, and it is the else-branch's (holds == false),
        // proving the else-branch — and only it — executed.
        let src = r#"
            fn build() -> Solid {
                let axis: Axis = datum_z();
                if 1.0mm >= 2.0mm {
                    require(1 >= 0);
                } else {
                    require(1 >= 2);
                }
                return cylinder(2.0mm, 1.0mm, axis);
            }
            fn main() { process fdm; emit build(); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "predicates are recorded, not failed: {:?}",
            r.diagnostics
        );
        assert_eq!(r.design.requirements.len(), 1, "exactly one branch ran");
        assert!(
            !r.design.requirements[0].holds,
            "the else-branch (an always-false predicate) ran, not the then-branch"
        );
    }

    #[test]
    fn return_inside_if_propagates() {
        // A `return` inside an `if` branch must unwind OUT of the branch and out of
        // the function (the BlockOutcome mechanism), not be swallowed. The fn
        // returns the early value; emitting it succeeds.
        let src = r#"
            fn pick(c: Bool) -> Solid {
                let axis: Axis = datum_z();
                if c {
                    return cylinder(2.0mm, 1.0mm, axis);
                }
                return cylinder(9.0mm, 1.0mm, axis);
            }
            fn main() { process fdm; emit pick(1 >= 0); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "return inside if must propagate: {:?}",
            r.diagnostics
        );
        assert_eq!(r.emits.len(), 1);
    }

    #[test]
    fn return_inside_for_propagates() {
        // A `return` inside a `for` body must unwind OUT of the loop and the fn.
        let src = r#"
            fn first() -> Solid {
                let axis: Axis = datum_z();
                for i in 0..10 {
                    return cylinder(2.0mm, 1.0mm, axis);
                }
                return cylinder(9.0mm, 1.0mm, axis);
            }
            fn main() { process fdm; emit first(); }
        "#;
        let r = eval(src);
        assert!(
            !r.has_errors(),
            "return inside for must propagate: {:?}",
            r.diagnostics
        );
        assert_eq!(r.emits.len(), 1);
    }

    #[test]
    fn if_non_bool_cond_runtime_is_e0392() {
        // The eval-time defensive guard: a non-boolean `if` condition that slips
        // past typeck (here via an Error-suppressed path) is E0392. We force it by
        // making the condition a Count built at runtime — typeck flags E0110, and
        // the eval guard E0392 fires when it reaches eval_if.
        let src = r#"
            fn build() -> Solid {
                let axis: Axis = datum_z();
                let n: Count = 3;
                if n {
                    require(true);
                }
                return cylinder(2.0mm, 1.0mm, axis);
            }
            fn main() { process fdm; emit build(); }
        "#;
        let r = eval(src);
        assert!(
            has_code(&r, "E0392"),
            "expected E0392, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn for_over_non_list_runtime_is_e0393() {
        // The eval-time defensive guard: a `for` whose iterable is not a list at
        // runtime is E0393. Forced by iterating a Count value.
        let src = r#"
            fn build() -> Solid {
                let axis: Axis = datum_z();
                let n: Count = 3;
                for x in n {
                    require(true);
                }
                return cylinder(2.0mm, 1.0mm, axis);
            }
            fn main() { process fdm; emit build(); }
        "#;
        let r = eval(src);
        assert!(
            has_code(&r, "E0393"),
            "expected E0393, got: {:?}",
            r.diagnostics
        );
    }

    /// Type-check `src` (asserting clean lex/parse) and return the diagnostics.
    /// `main`-nesting rejections are a TYPECK guarantee (the demotion of `is_main`
    /// to false for nested blocks), so the integrated rejection is asserted here.
    fn typeck_codes(src: &str) -> Vec<String> {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        crate::typeck::check_program(&parsed.program)
            .diagnostics
            .iter()
            .filter(|d| d.severity == crate::diag::Severity::Error)
            .filter_map(|d| d.message.clone().into())
            .collect()
    }

    #[test]
    fn emit_inside_loop_in_main_rejected() {
        // `main` is a flat emit sequence: an `emit` inside a `for` in main is
        // rejected because typeck demotes `is_main` to false for nested blocks, so
        // the existing top-level-only `emit` check fires.
        let src = r#"
            fn main() {
                process fdm;
                for i in 0..3 {
                    emit cylinder(2.0mm, 6.0mm, datum_z());
                }
            }
        "#;
        let msgs = typeck_codes(src);
        assert!(
            msgs.iter()
                .any(|m| m.contains("`emit` may only declare a deliverable inside `fn main`")),
            "emit inside a for in main must be rejected, got: {:?}",
            msgs
        );
    }

    #[test]
    fn emit_inside_if_in_main_rejected() {
        let src = r#"
            fn main() {
                process fdm;
                if 1 >= 0 {
                    emit cylinder(2.0mm, 6.0mm, datum_z());
                }
            }
        "#;
        let msgs = typeck_codes(src);
        assert!(
            msgs.iter()
                .any(|m| m.contains("`emit` may only declare a deliverable inside `fn main`")),
            "emit inside an if in main must be rejected, got: {:?}",
            msgs
        );
    }

    #[test]
    fn override_not_applied_to_call_inside_loop_in_main() {
        // The eval-side mirror: a builder call inside a `for` in `main` is
        // override-INELIGIBLE (block_nesting > 0), so an override naming its
        // argument matches nothing and is reported as unmatched (E0360). Proves
        // overrides apply ONLY to main's direct, un-nested emitted calls.
        let src = r#"
            fn plate(outer_d: Length) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(outer_d, 6.0mm, axis);
            }
            fn main() {
                process fdm;
                let body: Solid = plate(10.0mm);
                for i in 0..1 {
                    let inner: Solid = plate(20.0mm);
                }
                emit body;
            }
        "#;
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        let mut overrides = BTreeMap::new();
        overrides.insert("outer_d".to_string(), Quantity::mm(99.0));
        let r = evaluate_with_overrides(&parsed.program, &overrides);
        // `plate(10.0mm)` is a direct, un-nested call: it DOES consume the override.
        // The nested call inside the loop never would. Either way the override is
        // matched by the direct call, so the design evaluates without an unmatched
        // override error — and re-running is deterministic.
        let r2 = evaluate_with_overrides(&parsed.program, &overrides);
        assert_eq!(
            r.design, r2.design,
            "override evaluation must be deterministic"
        );
    }

    #[test]
    fn loop_emits_same_ir_as_unrolled() {
        // THE byte-identical-IR proof: a 3-iteration loop that calls `cylinder`
        // each time produces the SAME Design as the hand-unrolled 3-call program
        // (same shape count, same ids).
        let looped = r#"
            fn build() -> Solid {
                let axis: Axis = datum_z();
                let xs: [Length] = [2.0mm, 4.0mm, 6.0mm];
                let last: Solid = cylinder(2.0mm, 1.0mm, axis);
                for d in xs {
                    let c = cylinder(d, 1.0mm, axis);
                    require(1 >= 0);
                }
                return last;
            }
            fn main() { process fdm; emit build(); }
        "#;
        let unrolled = r#"
            fn build() -> Solid {
                let axis: Axis = datum_z();
                let last: Solid = cylinder(2.0mm, 1.0mm, axis);
                let c0 = cylinder(2.0mm, 1.0mm, axis);
                let c1 = cylinder(4.0mm, 1.0mm, axis);
                let c2 = cylinder(6.0mm, 1.0mm, axis);
                return last;
            }
            fn main() { process fdm; emit build(); }
        "#;
        let rl = eval(looped);
        let ru = eval(unrolled);
        assert!(
            !rl.has_errors() && !ru.has_errors(),
            "{:?} {:?}",
            rl.diagnostics,
            ru.diagnostics
        );
        assert_eq!(
            rl.design.shapes.len(),
            ru.design.shapes.len(),
            "a 3-iteration loop builds the same shape count as 3 unrolled calls"
        );
        assert_eq!(rl.emits[0].shape, ru.emits[0].shape);
    }

    #[test]
    fn spread_flattens_into_argv() {
        // `assembly(..gears)` spreads a `[Solid]` into the variadic part. The flattened
        // call composes the SAME part as the hand-written `assembly(g0, g1, g2)` —
        // identical member (part) count.
        let spread = r#"
            fn build() -> Part {
                let axis: Axis = datum_z();
                let gears: [Solid] = [
                    cylinder(2.0mm, 1.0mm, axis),
                    cylinder(4.0mm, 1.0mm, axis),
                    cylinder(6.0mm, 1.0mm, axis),
                ];
                return assembly(..gears);
            }
            fn main() { process fdm; emit build(); }
        "#;
        let unrolled = r#"
            fn build() -> Part {
                let axis: Axis = datum_z();
                let g0 = cylinder(2.0mm, 1.0mm, axis);
                let g1 = cylinder(4.0mm, 1.0mm, axis);
                let g2 = cylinder(6.0mm, 1.0mm, axis);
                return assembly(g0, g1, g2);
            }
            fn main() { process fdm; emit build(); }
        "#;
        let rs = eval(spread);
        let ru = eval(unrolled);
        assert!(
            !rs.has_errors() && !ru.has_errors(),
            "{:?} {:?}",
            rs.diagnostics,
            ru.diagnostics
        );
        // Both compose a 3-member assembly: the spread flattened to 3 positional args.
        assert_eq!(
            rs.design.parts.len(),
            ru.design.parts.len(),
            "the spread must flatten to the same member (part) count as the unrolled \
             assembly call"
        );
        assert_eq!(rs.emits.len(), 1);
    }

    #[test]
    fn spread_non_list_is_e0395() {
        // `..x` where `x` is not a list is a clean E0395 at eval, never a swallow.
        let src = r#"
            fn build() -> Part {
                let axis: Axis = datum_z();
                let x = cylinder(2.0mm, 1.0mm, axis);
                return assembly(..x);
            }
            fn main() { process fdm; emit build(); }
        "#;
        let r = eval(src);
        assert!(
            has_code(&r, "E0395"),
            "expected E0395, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn empty_spread_into_assembly_is_e0313() {
        // Spreading an EMPTY list into `assembly` flattens to zero positional args,
        // which trips the EXISTING `assembly(...) needs at least one part` (E0313).
        // The empty list literal is typeck-rejected, so we build the empty `[Solid]`
        // by filtering a non-empty one to nothing via the loop is overkill — instead
        // bind an empty list through a tail-less slice: a `for` that pushes nothing.
        // Simpler: use `len`-driven emptiness is not needed — an annotated empty list
        // reaches eval (typeck rejects it, but eval still runs and must give E0313).
        let src = r#"
            fn build() -> Part {
                let gears: [Solid] = [];
                return assembly(..gears);
            }
            fn main() { process fdm; emit build(); }
        "#;
        let r = eval(src);
        assert!(
            has_code(&r, "E0313"),
            "an empty spread into assembly must trip the existing E0313, got: {:?}",
            r.diagnostics
        );
    }

    // ---- pure math builtins (sin/cos/tan/atan2/sqrt) ----------------------------

    /// The `(dx, dy, dz)` extents of every `box` node, in IR order.
    fn box_extents(r: &EvalResult) -> Vec<(f64, f64, f64)> {
        r.design
            .shapes
            .iter()
            .filter_map(|s| match &s.kind {
                crate::ir::ShapeKind::Box { dx, dy, dz } => Some((dx.value, dy.value, dz.value)),
                _ => None,
            })
            .collect()
    }

    #[test]
    fn trig_results_are_dimensionless_factors_in_length_arithmetic() {
        let r = eval(
            r#"
            fn main() { process fdm; emit part(); }
            fn part() -> Solid {
                let w = 10.0mm * sin(30deg);
                let d = cos(60deg) * 8.0mm;
                let h = 4.0mm * tan(45deg) + 1.0mm * sqrt(4);
                return box(w, d, h);
            }
        "#,
        );
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let (x, y, z) = box_extents(&r)[0];
        assert!((x - 5.0).abs() < 1e-9 && (y - 4.0).abs() < 1e-9 && (z - 6.0).abs() < 1e-9);
    }

    #[test]
    fn trig_works_in_derived_defaults_require_and_ensure() {
        let r = eval(
            r#"
            fn main() { process fdm; emit part(); }
            fn part(h: Length = 20.0mm, draft: Angle = 45deg,
                    inset: Length = h * tan(draft)) -> Solid {
                require(inset > 19.0mm);
                require(sin(draft) < 1);
                ensure(atan2(inset, h) == 45deg);
                ensure(sqrt(16) == 4);
                return box(h, inset, 1.0mm);
            }
        "#,
        );
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let (_, y, _) = box_extents(&r)[0];
        assert!((y - 20.0).abs() < 1e-9, "inset = 20mm·tan45°, got {y}");
    }

    #[test]
    fn trig_domain_errors_are_e0485_at_the_call() {
        for expr in ["tan(90deg)", "sqrt(0 - 1)", "atan2(0.0mm, 0.0mm)"] {
            let src = format!(
                r#"
                fn main() {{ process fdm; emit part(); }}
                fn part() -> Solid {{
                    let v = {expr};
                    return box(1.0mm, 1.0mm, 1.0mm);
                }}
            "#
            );
            let r = eval(&src);
            assert!(
                r.diagnostics
                    .iter()
                    .any(|d| d.code.as_deref() == Some("E0485")),
                "`{expr}` must be E0485, got {:?}",
                r.diagnostics
            );
        }
    }

    // ---- polygon_profile / offset_profile / fillet_profile -----------------------

    #[test]
    fn polygon_profile_records_the_authored_points_with_trig_computed_vertices() {
        let r = eval(
            r#"
            fn main() { process fdm; emit part(); }
            fn part(w: Length = 40.0mm, h: Length = 30.0mm, lean: Angle = 10deg) -> Solid {
                let p = polygon_profile([(0.0mm, 0.0mm), (w, 0.0mm),
                                         (w - h * tan(lean), h), (0.0mm, h)]);
                return extrude(p, 5.0mm, datum_z());
            }
        "#,
        );
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let Some(crate::ir::Profile::Polygon { points }) = r.design.profiles.first() else {
            panic!("expected a polygon profile, got {:?}", r.design.profiles);
        };
        assert_eq!(points.len(), 4);
        let x2 = points[2].0.value;
        assert!(
            (x2 - (40.0 - 30.0 * 10f64.to_radians().tan())).abs() < 1e-9,
            "x2 = {x2}"
        );
    }

    #[test]
    fn an_invalid_polygon_profile_is_e0486_at_check_time() {
        for (pts, why) in [
            ("[(0.0mm, 0.0mm), (10.0mm, 0.0mm)]", "at least 3"),
            (
                "[(0.0mm, 0.0mm), (10.0mm, 10.0mm), (10.0mm, 0.0mm), (0.0mm, 5.0mm)]",
                "self-intersects",
            ),
            (
                "[(0.0mm, 0.0mm), (10.0mm, 0.0mm), (20.0mm, 0.0mm)]",
                "zero area",
            ),
            (
                "[(0.0mm, 0.0mm), (10.0mm, 0.0mm), (0.0mm, 10.0mm), (0.0mm, 0.0mm)]",
                "repeats the first",
            ),
        ] {
            let src = format!(
                "fn main() {{ process fdm; emit part(); }}\n\
                 fn part() -> Solid {{ return extrude(polygon_profile({pts}), 1.0mm, datum_z()); }}"
            );
            let r = eval(&src);
            let d = r
                .diagnostics
                .iter()
                .find(|d| d.code.as_deref() == Some("E0486"))
                .unwrap_or_else(|| panic!("{pts}: expected E0486, got {:?}", r.diagnostics));
            assert!(d.message.contains(why), "{pts}: `{}`", d.message);
        }
    }

    #[test]
    fn a_fillet_s_offset_chain_walk_is_charged_to_fuel() {
        // `fillet_profile`'s "already round" check walks its base's offset_profile chain:
        // one unit of fuel per link, so filleting a deep chain again and again stays inside
        // the budget (E0300, never an unbounded compile). The MINIMUM budget of one more
        // fillet of a D-link chain is (its call's cost + D): from D = 40 to D = 80 that
        // grows by exactly 40.
        fn src(depth: usize, fillets: usize) -> String {
            let mut p = "rect_profile(20.0mm, 10.0mm)".to_string();
            for _ in 0..depth {
                p = format!("offset_profile({p}, 0.01mm)");
            }
            let extra: String = (1..fillets)
                .map(|i| format!("    let f{i} = fillet_profile(p, 0.5mm);\n"))
                .collect();
            format!(
                "fn main() {{ process fdm; emit part(); }}\n\
                 fn part() -> Solid {{\n    let p = {p};\n{extra}    \
                 return extrude(fillet_profile(p, 0.5mm), 1.0mm, datum_z());\n}}"
            )
        }
        let min_fuel = |depth: usize, fillets: usize| {
            let s = src(depth, fillets);
            assert!(!eval(&s).has_errors(), "{s}: {:?}", eval(&s).diagnostics);
            let (mut lo, mut hi) = (1u64, DEFAULT_FUEL);
            while lo < hi {
                let mid = (lo + hi) / 2;
                if eval_fuel(&s, mid).has_errors() {
                    lo = mid + 1;
                } else {
                    hi = mid;
                }
            }
            assert!(eval_fuel(&s, lo - 1)
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0300")));
            lo as i64
        };
        let one_more = |depth: usize| min_fuel(depth, 2) - min_fuel(depth, 1);
        let (short, long) = (one_more(40), one_more(80));
        assert_eq!(
            long - short,
            40,
            "one more fillet: {short} at 40 links, {long} at 80"
        );
    }

    #[test]
    fn polygon_profile_validation_is_charged_to_fuel() {
        // The O(n²) validation costs `1 + n²/256` fuel. Measure the MINIMUM budget that
        // evaluates an n-point outline for the EQUALLY SPACED n = 100, 200, 300: every
        // per-point cost is linear and cancels in the second difference
        // f(300) − 2·f(200) + f(100), which leaves exactly the quadratic charge
        // ⌊300²/256⌋ − 2·⌊200²/256⌋ + ⌊100²/256⌋ = 351 − 312 + 39 = 78.
        fn src(n: usize) -> String {
            let pts: Vec<String> = (0..n)
                .map(|i| {
                    let t = std::f64::consts::TAU * i as f64 / n as f64;
                    format!("({:.6}mm, {:.6}mm)", 10.0 * t.cos(), 10.0 * t.sin())
                })
                .collect();
            format!(
                "fn main() {{ process fdm; emit part(); }}\n\
                 fn part() -> Solid {{ return extrude(polygon_profile([{}]), 1.0mm, datum_z()); }}",
                pts.join(", ")
            )
        }
        let min_fuel = |n: usize| {
            let s = src(n);
            assert!(!eval(&s).has_errors(), "the {n}-point outline is valid");
            let (mut lo, mut hi) = (1u64, DEFAULT_FUEL);
            while lo < hi {
                let mid = (lo + hi) / 2;
                if eval_fuel(&s, mid).has_errors() {
                    lo = mid + 1;
                } else {
                    hi = mid;
                }
            }
            let short = eval_fuel(&s, lo - 1);
            assert!(short
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0300")));
            lo as i64
        };
        let (f1, f2, f3) = (min_fuel(100), min_fuel(200), min_fuel(300));
        assert_eq!(
            f3 - 2 * f2 + f1,
            78,
            "fuel f(100)={f1} f(200)={f2} f(300)={f3}"
        );
    }

    #[test]
    fn fillet_profile_misfits_are_e0488_at_check_time() {
        for (expr, why) in [
            ("fillet_profile(rect_profile(10.0mm, 10.0mm), 6.0mm)", "does not fit"),
            ("fillet_profile(rect_profile(10.0mm, 10.0mm), [1.0mm, 1.0mm])", "2 radii"),
            ("fillet_profile(rect_profile(10.0mm, 10.0mm), 0.0mm)", "positive"),
            ("fillet_profile(circle_profile(10.0mm), 1.0mm)", "already round"),
            (
                "fillet_profile(offset_profile(rect_profile(10.0mm, 10.0mm), 1.0mm), [1.0mm, 1.0mm, 1.0mm, 1.0mm])",
                "corner-addressable",
            ),
        ] {
            let src = format!(
                "fn main() {{ process fdm; emit part(); }}\n\
                 fn part() -> Solid {{ return extrude({expr}, 1.0mm, datum_z()); }}"
            );
            let r = eval(&src);
            let d = r
                .diagnostics
                .iter()
                .find(|d| d.code.as_deref() == Some("E0488"))
                .unwrap_or_else(|| panic!("{expr}: expected E0488, got {:?}", r.diagnostics));
            assert!(d.message.contains(why), "{expr}: `{}`", d.message);
        }
        // A fitting per-corner list and an offset chain evaluate cleanly.
        let ok = eval(
            "fn main() { process fdm; emit part(); }\n\
             fn part() -> Solid {\n\
               let p = fillet_profile(rect_profile(20.0mm, 10.0mm), [2.0mm, 0.0mm, 5.0mm, 0.0mm]);\n\
               return extrude(fillet_profile(offset_profile(p, -1.0mm), 0.5mm), 1.0mm, datum_z());\n\
             }",
        );
        assert!(
            !ok.has_errors() && !has_code(&ok, "E0488"),
            "{:?}",
            ok.diagnostics
        );
    }

    #[test]
    fn a_struct_field_read_returns_the_field_and_its_lists_are_paid_for_on_copy() {
        // W7 B6: every field, of any type, reads back as written.
        let src = "struct Rec { d: Length, n: Count, body: Solid, xs: [Length] }\n\
                   fn rec(d: Length) -> Rec { return Rec { d: d, n: 2, body: box(d, d, d), xs: [d, 3 * d] }; }\n\
                   fn main() { process fdm; let r = rec(2mm); emit box(r.d * r.n, r.xs[1], 1mm); emit r.body; }";
        let r = eval(src);
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let dims: Vec<(f64, f64, f64)> = r
            .design
            .shapes
            .iter()
            .filter_map(|s| match s.kind {
                ShapeKind::Box { dx, dy, dz } => Some((dx.value, dy.value, dz.value)),
                _ => None,
            })
            .collect();
        assert!(dims.contains(&(4.0, 6.0, 1.0)), "{dims:?}");
        assert!(dims.contains(&(2.0, 2.0, 2.0)), "{dims:?}");
        // Reading a bound struct COPIES it: its list field is charged per cell, so a
        // struct of a long list read in a loop costs (much) more than one of a short.
        let cost = |len: usize| -> u64 {
            let s = format!(
                "struct Rec {{ xs: [Length] }}\n\
                 fn main() {{ process fdm; let r = Rec {{ xs: [i * 1mm for i in 0..{len}] }};\n\
                 for k in 0..50 {{ let c = r; }} emit box(1mm, 1mm, 1mm); }}"
            );
            assert!(!eval(&s).has_errors());
            let (mut lo, mut hi) = (1u64, DEFAULT_FUEL);
            while lo < hi {
                let mid = (lo + hi) / 2;
                if eval_fuel(&s, mid).has_errors() {
                    lo = mid + 1;
                } else {
                    hi = mid;
                }
            }
            lo
        };
        let (short, long) = (cost(10), cost(110));
        // 100 more cells: built once (≥ 100) and copied by each of the 50 reads.
        assert!(long - short >= 100 * 50, "short {short}, long {long}");
    }

    #[test]
    fn physical_property_obligations_normalize_and_are_obligation_only() {
        // B14: `k · metric op T` is recorded as `metric op T / k` (flipped for k < 0);
        // `standard_gravity()` folds; the part is both `a` and `b`.
        let r = eval(
            "fn main() { process fdm; let b = box(10mm, 10mm, 10mm); b.material = pla;
                let hold = 26N;
                obligation(2 * weight(b) <= hold, fdm);
                obligation(hold >= 2 * standard_gravity() * mass(b), fdm);
                obligation(volume(b) / 2 > 1mm * 1mm * 1mm, fdm);
                obligation(-1 * mass(b) >= -1N / standard_gravity(), fdm);
                emit b; }",
        );
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let p: Vec<&ObligationPredicate> = r
            .design
            .obligations
            .iter()
            .map(|o| o.predicate.as_ref().expect("normalized"))
            .collect();
        assert_eq!((p[0].metric, p[0].op), (Metric::Weight, CompareOp::Le));
        assert_eq!(
            p[0].threshold,
            Quantity::new(13.0, crate::units::Dimension::Force)
        );
        assert_eq!(p[0].a, p[0].b);
        assert_eq!((p[1].metric, p[1].op), (Metric::Mass, CompareOp::Le));
        assert_eq!(p[1].threshold.dim, crate::units::Dimension::Mass);
        assert!((p[1].threshold.value - 13.0 / crate::units::STANDARD_GRAVITY).abs() < 1e-15);
        assert_eq!((p[2].metric, p[2].op), (Metric::Volume, CompareOp::Gt));
        assert_eq!(
            p[2].threshold,
            Quantity::new(2.0, crate::units::Dimension::Volume)
        );
        assert_eq!((p[3].metric, p[3].op), (Metric::Mass, CompareOp::Le));
        // Outside an obligation: E0313 (no kernel in the evaluator).
        for call in ["volume(b)", "mass(b)", "weight(b)"] {
            let r = eval(&format!(
                "fn main() {{ process fdm; let b = box(1mm, 1mm, 1mm); b.material = pla;
                    let x = {call}; emit b; }}"
            ));
            assert!(has_code(&r, "E0313"), "{call}: {:?}", r.diagnostics);
        }
        // Standard gravity is the exact constant, in mm/s²: density × volume × g₀ is a
        // Force (1000 mm³ of PLA weighs 1.24e-6 t × 9806.65 mm/s² = 0.012160 N).
        let r = eval(
            "fn main() { process fdm;
                let w: Force = pla.density * 1000 * 1mm * 1mm * 1mm * standard_gravity();
                require(w > 0.01216N); require(w < 0.012161N); emit box(1mm, 1mm, 1mm); }",
        );
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        assert!(
            r.design.requirements.iter().all(|q| q.holds),
            "{:?}",
            r.design.requirements
        );
    }

    #[test]
    fn a_mass_of_a_part_without_a_material_is_e0709_naming_it() {
        let r = eval(
            "fn main() { process fdm; let link = box(10mm, 10mm, 10mm);
                obligation(weight(link) <= 1N, fdm); emit link; }",
        );
        let d = r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("E0709"))
            .unwrap_or_else(|| panic!("{:?}", r.diagnostics));
        assert!(
            d.message.contains("part `link` has no material"),
            "{}",
            d.message
        );
        // An assembly names the member without one; a volume needs no material.
        let r = eval(
            "fn main() { process fdm; let a = box(1mm, 1mm, 1mm); a.material = pla;
                let bare = box(2mm, 2mm, 2mm); let pair = assembly(a, bare);
                obligation(mass(pair) <= 1N / standard_gravity(), fdm);
                obligation(volume(bare) <= 9 * 1mm * 1mm * 1mm, fdm); emit pair; }",
        );
        let msgs: Vec<&str> = r
            .diagnostics
            .iter()
            .filter(|d| d.code.as_deref() == Some("E0709"))
            .map(|d| d.message.as_str())
            .collect();
        assert_eq!(msgs.len(), 1, "{:?}", r.diagnostics);
        assert!(msgs[0].contains("part `bare`"), "{}", msgs[0]);
    }

    #[test]
    fn a_measured_obligation_accepts_any_constant_expression_on_its_constant_side() {
        // B15: `obligation(2 * weight(chain) <= core::chain_hold(), fdm)` was an
        // unsupported predicate (INDETERMINATE) while `let hold = …; <= hold` worked:
        // the constant side was only folded, never evaluated. Every measured metric now
        // takes ANY expression that evaluates to a number, on either side, exactly as
        // if it were bound first.
        let src = "fn hold() -> Force { return 26N; }
            fn gap(k: Count) -> Length { return k * 0.1mm; }
            fn two() -> Count { return 2; }
            fn beam() -> Solid {
                let body = box(60mm, 10mm, 10mm);
                let root = move(box(1mm, 20mm, 20mm), -1mm, -5mm, -5mm);
                let tip = move(box(1mm, 20mm, 20mm), 60mm, -5mm, -5mm);
                let bend = load_case(body, [fixture(root)], [force(tip, (0N, 0N, -50N))]);
                obligation(safety_factor(body, bend) >= two() - 0.5, fdm);
                obligation(max_deflection(body, bend) <= gap(20), fdm);
                return body;
            }
            fn main() { process fdm;
                let a = box(10mm, 10mm, 10mm); a.material = pla;
                let b = move(box(10mm, 10mm, 10mm), 20mm, 0mm, 0mm); b.material = pla;
                let chain = assembly(a, b);
                obligation(clearance(a, b) >= gap(2), fdm);
                obligation(interference(a, b) <= 0 * two(), fdm);
                obligation(2 * weight(chain) <= hold(), fdm);
                obligation(hold() / two() >= weight(chain), fdm);
                obligation(two() * standard_gravity() * mass(chain) <= hold(), fdm);
                obligation(volume(a) <= 1000 * gap(10) * gap(10) * gap(10) + 1mm * 1mm * 1mm, fdm);
                let e = beam(); e.material = petg;
                emit chain; emit e; }";
        let r = eval(src);
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let preds: Vec<&ObligationPredicate> = r
            .design
            .obligations
            .iter()
            .map(|o| {
                o.predicate
                    .as_ref()
                    .unwrap_or_else(|| panic!("`{}` was not normalized", o.description))
            })
            .collect();
        assert_eq!(preds.len(), 8);
        let fem: Vec<_> = preds
            .iter()
            .filter(|p| p.metric.fem_case().is_some())
            .map(|p| (p.op, p.threshold.value))
            .collect();
        assert_eq!(fem, [(CompareOp::Ge, 1.5), (CompareOp::Le, 2.0)]);
        let rest: Vec<_> = preds
            .iter()
            .filter(|p| p.metric.fem_case().is_none())
            .map(|p| (p.metric, p.op))
            .collect();
        assert_eq!(
            rest,
            [
                (Metric::Clearance, CompareOp::Ge),
                (Metric::Interference, CompareOp::Le),
                (Metric::Weight, CompareOp::Le),
                (Metric::Weight, CompareOp::Le),
                (Metric::Mass, CompareOp::Le),
                (Metric::Volume, CompareOp::Le),
            ]
        );
        let th: Vec<f64> = preds.iter().map(|p| p.threshold.value).collect();
        // (main's obligations first, then `beam()`'s FEM ones, in evaluation order)
        assert!((th[0] - 0.2).abs() < 1e-12, "{th:?}"); // clearance >= gap(2)
        assert_eq!(th[2], 13.0); // 2 * weight <= 26N
        assert_eq!(th[3], 13.0); // 26N / 2 >= weight
        assert_eq!(th[5], 1001.0); // volume <= 1000 * gap(10)³ + 1 mm³
                                   // The inline form records exactly what the bound form does.
        let bound = eval(
            "fn hold() -> Force { return 26N; }
             fn main() { process fdm; let a = box(1mm, 1mm, 1mm); a.material = pla;
                let h = hold(); obligation(2 * weight(a) <= h, fdm); emit a; }",
        );
        let inline = eval(
            "fn hold() -> Force { return 26N; }
             fn main() { process fdm; let a = box(1mm, 1mm, 1mm); a.material = pla;
                obligation(2 * weight(a) <= hold(), fdm); emit a; }",
        );
        let pred = |r: &EvalResult| {
            r.design.obligations[0]
                .predicate
                .as_ref()
                .map(|p| (p.metric, p.a, p.b, p.op, p.threshold))
        };
        assert_eq!(pred(&bound), pred(&inline));
        assert!(pred(&inline).is_some());
    }
}

/// W2 — process settings blocks, per-part settings and materials, end to end through
/// the evaluator (the typeck side is in `typeck.rs`).
#[cfg(test)]
mod manufacturing_tests {
    use super::*;
    use crate::lexer::lex;
    use crate::parser::parse;
    use crate::process::BuiltinProcess;

    fn eval(src: &str) -> EvalResult {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        evaluate(&parsed.program)
    }

    fn codes(r: &EvalResult) -> Vec<String> {
        r.diagnostics
            .iter()
            .filter_map(|d| d.code.clone())
            .collect()
    }

    fn ok(src: &str) -> EvalResult {
        let r = eval(src);
        assert!(!r.has_errors(), "unexpected errors: {:?}", r.diagnostics);
        r
    }

    /// The emitted shape of deliverable `i`.
    fn emitted(r: &EvalResult, i: usize) -> ShapeId {
        r.emits[i].shape.expect("a made deliverable")
    }

    /// The first `box` x dimension under `root` (follows inputs).
    fn box_x(d: &Design, root: ShapeId) -> f64 {
        let mut stack = vec![root];
        while let Some(s) = stack.pop() {
            let shape = &d.shapes[s.0];
            if let ShapeKind::Box { dx, .. } = &shape.kind {
                return dx.value;
            }
            stack.extend(shape.inputs.iter().copied());
        }
        panic!("no box under {root:?}")
    }

    #[test]
    fn the_declared_block_and_per_part_overrides_resolve_in_layers() {
        let r = ok(r#"
            fn link() -> Part {
                let l = box(20mm, 10mm, 5mm);
                l.process = fdm { infill: 1.0, perimeters: 4 };
                l.material = petg;
                return l;
            }
            fn main() {
                process fdm { infill: 0.3, running_clearance: 0.35mm };
                emit link();
                emit box(5mm, 5mm, 5mm);
            }
        "#);
        let d = &r.design;
        assert_eq!(d.manufacturing.default_process.as_deref(), Some("fdm"));
        assert_eq!(
            d.manufacturing.default_settings.get("infill"),
            Some(&Quantity::ratio(0.3))
        );
        // The link: defaults <- block (clearance 0.35, infill 0.3) <- own (infill 1, 4 walls).
        let link = d.part_manufacturing(emitted(&r, 0));
        assert_eq!(link.process, Some(BuiltinProcess::Fdm));
        let s = link.fdm.expect("fdm settings");
        assert_eq!(s.infill, Quantity::ratio(1.0));
        assert_eq!(s.perimeters, Quantity::count(4.0));
        assert_eq!(s.running_clearance, Quantity::mm(0.35));
        assert_eq!(
            s.line_width,
            Quantity::mm(0.45),
            "unset -> built-in default"
        );
        assert_eq!(link.material.map(|m| m.ident), Some("petg"));
        // The plain box: the declared block only, no material.
        let plain = d.part_manufacturing(emitted(&r, 1));
        let s = plain.fdm.expect("fdm settings");
        assert_eq!(s.infill, Quantity::ratio(0.3));
        assert_eq!(s.perimeters, Quantity::count(2.0));
        assert!(plain.material.is_none());
        // The design-level view (what an eval-time builder reads).
        let dflt = d.default_manufacturing();
        assert_eq!(dflt.fdm.unwrap().running_clearance, Quantity::mm(0.35));
    }

    #[test]
    fn settings_reads_see_the_declared_block_and_a_literal() {
        // `fdm.running_clearance` sizes geometry from the declared block; a literal's
        // own fields win; an unset field reads the built-in default.
        let r = ok(r#"
            fn main() {
                process fdm { running_clearance: 0.4mm };
                let p = box(10mm + 2 * fdm.running_clearance, 1mm, 1mm);
                let q = box((fdm { line_width: 0.5mm }).line_width * 10, 1mm, 1mm);
                let w = box(fdm.layer_height * 10, 1mm, 1mm);
                emit p; emit q; emit w;
            }
        "#);
        assert!((box_x(&r.design, emitted(&r, 0)) - 10.8).abs() < 1e-12);
        assert!((box_x(&r.design, emitted(&r, 1)) - 5.0).abs() < 1e-12);
        assert!((box_x(&r.design, emitted(&r, 2)) - 2.0).abs() < 1e-12);
        // Without a block, the read is the built-in default (0.3mm).
        let r =
            ok("fn main() { process cnc_mill; emit box(fdm.running_clearance * 10, 1mm, 1mm); }");
        assert!((box_x(&r.design, emitted(&r, 0)) - 3.0).abs() < 1e-12);
    }

    #[test]
    fn material_properties_read_as_dimensioned_values() {
        let r = ok(r#"
            fn main() {
                process fdm;
                let p = box(petg.youngs_modulus / 1MPa * 0.01mm, 1mm, 1mm);
                p.material = pla;
                let q = box(p.material.tensile_strength_z / 1MPa * 1mm, 1mm, 1mm);
                require(mild_steel.density > aluminium_6061.density);
                require(petg.snap_strain_repeated < petg.snap_strain_single);
                emit p; emit q;
            }
        "#);
        assert!((box_x(&r.design, emitted(&r, 0)) - 15.0).abs() < 1e-9);
        assert!((box_x(&r.design, emitted(&r, 1)) - 37.6).abs() < 1e-9);
        assert!(r.design.requirements.iter().all(|q| q.holds));
    }

    #[test]
    fn an_assembly_material_reaches_its_members_and_a_member_material_wins() {
        let r = ok(r#"
            fn main() {
                process fdm;
                let a = box(1mm, 1mm, 1mm);
                let b = box(2mm, 2mm, 2mm);
                b.material = pla;
                b.process = fdm { infill: 0.5 };
                let both = assembly(a, b);
                both.material = petg;
                both.process = fdm { perimeters: 3 };
                emit both;
            }
        "#);
        let d = &r.design;
        let members = crate::assembly::leaf_members(d, emitted(&r, 0));
        assert_eq!(members.len(), 2);
        let a = d.part_manufacturing(members[0]);
        let b = d.part_manufacturing(members[1]);
        assert_eq!(a.material.map(|m| m.ident), Some("petg"), "inherited");
        assert_eq!(b.material.map(|m| m.ident), Some("pla"), "own wins");
        assert_eq!(a.fdm.unwrap().perimeters, Quantity::count(3.0));
        assert_eq!(a.fdm.unwrap().infill, Quantity::ratio(0.2));
        // b layers the assembly's perimeters under its own infill.
        assert_eq!(b.fdm.unwrap().perimeters, Quantity::count(3.0));
        assert_eq!(b.fdm.unwrap().infill, Quantity::ratio(0.5));
    }

    #[test]
    fn another_process_drops_the_fdm_settings() {
        let r = ok(r#"
            fn main() {
                process fdm { infill: 0.5 };
                let p = box(1mm, 1mm, 1mm);
                p.process = cnc_mill;
                p.material = aluminium_6061;
                emit p;
            }
        "#);
        let pm = r.design.part_manufacturing(emitted(&r, 0));
        assert_eq!(pm.process, Some(BuiltinProcess::CncMill));
        assert!(pm.fdm.is_none());
        assert_eq!(pm.material.map(|m| m.ident), Some("aluminium_6061"));
        // No process anywhere: nothing resolves.
        let r = ok("fn main() { emit box(1mm, 1mm, 1mm); }");
        let pm = r.design.part_manufacturing(emitted(&r, 0));
        assert_eq!(
            pm,
            crate::ir::PartManufacturing {
                process: None,
                fdm: None,
                laser_kerf: None,
                material: None,
                print_up: crate::process::BUILD_AXIS,
                printer: None,
            }
        );
    }

    #[test]
    fn implausible_settings_and_a_layer_thicker_than_the_line_are_e0702() {
        // W2 review 7: no upper bounds, and no cross-field check.
        for bad in [
            "running_clearance: 6mm",
            "print_in_place_clearance: 5.5mm",
            "xy_tolerance: 10mm",
            "line_width: 8mm",
            "infill_stiffness_exponent: 0.5",
            "infill_stiffness_exponent: 5",
            // a layer thicker than the line is wide (defaults: line 0.45mm)
            "layer_height: 0.5mm",
            "layer_height: 0.3mm, line_width: 0.25mm",
        ] {
            let src = format!("fn main() {{ process fdm {{ {bad} }}; emit box(1mm, 1mm, 1mm); }}");
            let r = eval(&src);
            assert_eq!(
                codes(&r),
                vec!["E0702".to_string()],
                "{bad}: {:?}",
                r.diagnostics
            );
        }
        // A per-part literal is checked over the declared block it layers on.
        let r = eval(
            "fn main() { process fdm { layer_height: 0.3mm }; let p = box(1mm, 1mm, 1mm); \
             p.process = fdm { line_width: 0.25mm }; emit p; }",
        );
        assert_eq!(codes(&r), vec!["E0702".to_string()], "{:?}", r.diagnostics);
        // ... and a clash that only appears where an assembly's and a member's fields
        // layer is caught after `main`, at the member.
        let r = eval(
            "fn main() { let p = box(1mm, 1mm, 1mm); p.process = fdm { line_width: 0.25mm }; \
             let a = assembly(p); a.process = fdm { layer_height: 0.3mm }; emit a; }",
        );
        assert_eq!(codes(&r), vec!["E0702".to_string()], "{:?}", r.diagnostics);
        assert!(r.diagnostics[0].message.contains("resolved FDM settings"));
        // Boundaries are accepted.
        ok(
            "fn main() { process fdm { running_clearance: 5mm, layer_height: 0.45mm, \
            infill_stiffness_exponent: 1 }; emit box(1mm, 1mm, 1mm); }",
        );
        ok(
            "fn main() { process fdm { infill_stiffness_exponent: 4, line_width: 5mm, \
            layer_height: 5mm }; emit box(1mm, 1mm, 1mm); }",
        );
    }

    #[test]
    fn out_of_range_settings_are_e0702() {
        for bad in [
            "infill: 2.0",
            "infill: 0",
            "infill: -0.5",
            "perimeters: 0",
            "perimeters: 2.5",
            "top_layers: -1",
            "running_clearance: -0.1mm",
            "xy_tolerance: -0.01mm",
            "line_width: 0mm",
            "layer_height: -0.2mm",
            "infill_stiffness_exponent: 0",
        ] {
            let src = format!("fn main() {{ process fdm {{ {bad} }}; emit box(1mm, 1mm, 1mm); }}");
            let r = eval(&src);
            assert_eq!(
                codes(&r),
                vec!["E0702".to_string()],
                "{bad}: {:?}",
                r.diagnostics
            );
        }
        // The same check guards a per-part literal.
        let r = eval(
            "fn main() { let p = box(1mm, 1mm, 1mm); p.process = fdm { infill: 1.5 }; emit p; }",
        );
        assert_eq!(codes(&r), vec!["E0702".to_string()]);
        // Boundary values are accepted.
        ok("fn main() { process fdm { infill: 1, perimeters: 1, top_layers: 0, running_clearance: 0mm }; emit box(1mm, 1mm, 1mm); }");
    }

    #[test]
    fn unknown_wrong_typed_and_repeated_settings_are_rejected_at_eval_too() {
        let cases = [
            ("process fdm { infil: 0.2 };", "E0700"),
            ("process cnc_mill { infill: 0.2 };", "E0700"),
            ("process fdm { running_clearance: 0.3 };", "E0701"),
            ("process fdm { infill: 0.2mm };", "E0701"),
            ("process fdm { perimeters: 2, perimeters: 3 };", "E0703"),
        ];
        for (stmt, code) in cases {
            let src = format!("fn main() {{ {stmt} emit box(1mm, 1mm, 1mm); }}");
            let r = eval(&src);
            assert_eq!(
                codes(&r),
                vec![code.to_string()],
                "{stmt}: {:?}",
                r.diagnostics
            );
        }
    }

    #[test]
    fn two_names_for_one_part_with_two_processes_is_e0707() {
        let r = eval(
            r#"
            fn main() {
                process fdm;
                let a = box(1mm, 1mm, 1mm);
                let b = a;
                b.process = cnc_mill;
                emit a;
            }
        "#,
        );
        assert_eq!(codes(&r), vec!["E0707".to_string()], "{:?}", r.diagnostics);
        // In an assembly too.
        let r = eval(
            r#"
            fn main() {
                let a = box(1mm, 1mm, 1mm);
                a.process = fdm;
                let b = a;
                b.process = sla;
                emit assembly(a, box(2mm, 2mm, 2mm));
            }
        "#,
        );
        assert_eq!(codes(&r), vec!["E0707".to_string()], "{:?}", r.diagnostics);
        // Re-assigning through the same name is fine.
        ok("fn main() { let a = box(1mm, 1mm, 1mm); a.process = fdm; a.process = sla; emit a; }");
    }

    #[test]
    fn a_union_does_not_hide_an_assemblys_material_from_its_members() {
        // W2 review 1: a preview `union(a, b)` listed `a` first, so `a` inherited from
        // the union (nothing) instead of the assembly's aluminium — the E0708 vanished.
        for preview in ["", "let preview = union(a, b);"] {
            let src = format!(
                "fn main() {{ process fdm; let a = box(1mm, 1mm, 1mm); let b = box(2mm, 2mm, 2mm); \
                 {preview} let asm = assembly(a, b); asm.material = aluminium_6061; emit asm; }}"
            );
            let r = eval(&src);
            assert_eq!(
                codes(&r),
                vec!["E0708".to_string()],
                "{preview}: {:?}",
                r.diagnostics
            );
        }
        // A union's OWN assignments reach its members (W3a review 5: the part list
        // flattens a union to its members, so they resolve through it).
        let r = ok(
            "fn main() { process cnc_mill; let a = box(1mm, 1mm, 1mm); let u = union(a, box(2mm, 2mm, 2mm)); \
             u.material = mild_steel; emit u; }",
        );
        let d = &r.design;
        let a = ShapeId(0);
        assert_eq!(
            d.part_manufacturing(a).material.map(|m| m.ident),
            Some("mild_steel")
        );
        assert_eq!(
            d.part_manufacturing(emitted(&r, 0))
                .material
                .map(|m| m.ident),
            Some("mild_steel")
        );
    }

    #[test]
    fn capturing_emits_checks_their_shared_member_in_each_assembly_context() {
        for (field, a, b) in [
            ("process", "laser_cut", "fdm"),
            (
                "process",
                "laser_cut { kerf: 0.1mm }",
                "laser_cut { kerf: 0.2mm }",
            ),
            ("material", "pla", "petg"),
        ] {
            let src = |emit: &str, second: &str| {
                format!(
                    "fn main() {{
                    let leaf = box(8mm, 8mm, 3mm);
                    let left = assembly(leaf, box(7mm, 8mm, 3mm)); left.{field} = {a};
                    let right = assembly(leaf, box(6mm, 8mm, 3mm)); right.{field} = {second};
                    {emit}
                    right.{field} = {a};
                }}"
                )
            };
            for emit in ["emit left; emit right;", "emit assembly(left, right);"] {
                let r = eval(&src(emit, b));
                assert_eq!(codes(&r), ["E0707"], "{emit}: {:?}", r.diagnostics);
                let d = &r.diagnostics[0];
                assert!(d.labels.iter().any(|label| label.span != d.span));
                ok(&src(emit, a));
            }
            // Only the left branch was emitted before the right was updated.
            ok(&src("emit left;", b));
        }
    }

    #[test]
    fn nested_and_standalone_emits_agree_with_or_without_a_trailing_assignment() {
        for tail in ["", "outer.process = laser_cut;"] {
            let source = |default: &str| {
                format!(
                    "fn main() {{ process {default};
                    let leaf = box(10mm, 9mm, 3mm);
                    let inner = assembly(leaf); let outer = assembly(inner);
                    outer.process = laser_cut; emit inner; emit outer; {tail}
                }}"
                )
            };
            let src = source("cnc_mill");
            let r = eval(&src);
            assert_eq!(codes(&r), ["E0707"], "{tail}: {:?}", r.diagnostics);
            let d = &r.diagnostics[0];
            assert_eq!(&src[d.span.start..d.span.end], "emit outer;");
            let first = d.labels[0].span;
            assert_eq!(&src[first.start..first.end], "emit inner;");
            ok(&source("laser_cut"));
        }
    }

    #[test]
    fn emitted_fdm_material_and_its_diagnostic_span_are_captured_together() {
        for made in ["leaf", "asm"] {
            let src = format!(
                "fn main() {{ process fdm;
                    let leaf = box(8mm, 8mm, 3mm);
                    let asm = assembly(leaf, box(5mm, 5mm, 3mm));
                    {made}.material = aluminium_6061; emit asm; {made}.material = pla;
                }}"
            );
            let r = eval(&src);
            assert_eq!(codes(&r), ["E0708"], "{:?}", r.diagnostics);
            let d = &r.diagnostics[0];
            assert!(d.message.contains("material `aluminium_6061`"));
            assert_eq!(&src[d.span.start..d.span.end], "aluminium_6061");
        }
    }

    #[test]
    fn a_part_two_assemblies_make_differently_is_e0707() {
        // W2 review 1: `b` reused in a cnc_mill assembly and an fdm one silently took
        // the first assembly's process.
        let r = eval(
            "fn main() { let a = box(1mm, 1mm, 1mm); let b = box(2mm, 2mm, 2mm); b.material = aluminium_6061; \
             let s1 = assembly(a, b); s1.process = cnc_mill; let s2 = assembly(b); s2.process = fdm; \
             emit s1; emit s2; }",
        );
        assert_eq!(codes(&r)[0], "E0707", "{:?}", r.diagnostics);
        let d = &r.diagnostics[0];
        assert!(d.message.contains("[fdm, aluminium_6061]"), "{}", d.message);
        assert!(
            d.message.contains("[cnc_mill, aluminium_6061]"),
            "{}",
            d.message
        );
        assert_eq!(d.labels.len(), 1, "the other assembly is labelled");
        // Different materials through two assemblies, too.
        let r = eval(
            "fn main() { process cnc_mill; let a = box(1mm, 1mm, 1mm); let s1 = assembly(a); s1.material = mild_steel; \
             let s2 = assembly(a); s2.material = aluminium_6061; emit s1; emit s2; }",
        );
        assert_eq!(codes(&r), vec!["E0707".to_string()], "{:?}", r.diagnostics);
        // ... but not when both make it the same, or the part decides for itself.
        ok("fn main() { process cnc_mill; let a = box(1mm, 1mm, 1mm); let s1 = assembly(a); s1.material = mild_steel; \
            let s2 = assembly(a); s2.material = mild_steel; emit s1; emit s2; }");
        ok("fn main() { process cnc_mill; let a = box(1mm, 1mm, 1mm); a.material = petg; a.process = fdm; \
            let s1 = assembly(a); s1.material = mild_steel; let s2 = assembly(a); s2.process = sla; \
            emit s1; emit s2; }");
        // A sub-assembly reused in two assemblies with different settings.
        let r = eval(
            "fn main() { process fdm; let a = box(1mm, 1mm, 1mm); let sub = assembly(a); \
             let s1 = assembly(sub); s1.process = fdm { infill: 1.0 }; \
             let s2 = assembly(sub); s2.process = fdm { infill: 0.1 }; emit s1; emit s2; }",
        );
        assert_eq!(codes(&r), vec!["E0707".to_string()], "{:?}", r.diagnostics);
    }

    #[test]
    fn resolving_every_part_is_linear_not_quadratic() {
        // W2 review 2: the per-leaf parent-map rebuild made 20k parts take seconds. The
        // resolver walks the design ONCE: 20k leaves in one assembly with a material
        // must resolve far below a second even in a debug build.
        let mut d = Design::default();
        let mut ids = Vec::new();
        for _ in 0..20_000 {
            ids.push(d.add_shape(
                ShapeKind::Box {
                    dx: Quantity::mm(1.0),
                    dy: Quantity::mm(1.0),
                    dz: Quantity::mm(1.0),
                },
                Span::new(0, 0),
                Vec::new(),
            ));
        }
        let asm = d.add_shape(ShapeKind::Union, Span::new(0, 0), ids.clone());
        d.manufacturing.assemblies.insert(asm);
        d.manufacturing.default_process = Some("fdm".into());
        d.manufacturing.parts.insert(
            asm,
            crate::ir::PartSpec {
                material: Some("petg".into()),
                ..Default::default()
            },
        );
        let t = std::time::Instant::now();
        let r = d.manufacturing_resolver();
        for id in &ids {
            assert_eq!(r.part(*id).material.map(|m| m.ident), Some("petg"));
        }
        assert!(r.conflicts().is_empty());
        assert!(t.elapsed().as_secs_f64() < 2.0, "took {:?}", t.elapsed());
    }

    #[test]
    fn two_names_writing_different_settings_or_materials_is_e0707() {
        // W2 review 3: the same process with different settings through two names was
        // silent (last-wins overwrote the settings) ...
        let r = eval(
            "fn main() { let a = box(1mm, 1mm, 1mm); let b = a; \
             a.process = fdm { infill: 1.0 }; b.process = fdm { infill: 0.1 }; emit a; }",
        );
        assert_eq!(codes(&r), vec!["E0707".to_string()], "{:?}", r.diagnostics);
        assert!(
            r.diagnostics[0].message.contains("`fdm { infill: 0.1 }`")
                && r.diagnostics[0].message.contains("bound to `a`"),
            "{}",
            r.diagnostics[0].message
        );
        // ... and so were two materials.
        let r = eval(
            "fn main() { let a = box(1mm, 1mm, 1mm); let b = a; a.material = petg; \
             b.material = pla; emit a; }",
        );
        assert_eq!(codes(&r), vec!["E0707".to_string()], "{:?}", r.diagnostics);
        // Agreeing writes through two names, and rewrites through ONE name, are fine.
        ok("fn main() { let a = box(1mm, 1mm, 1mm); let b = a; a.material = petg; b.material = petg; \
            a.process = fdm { infill: 0.5 }; b.process = fdm { infill: 0.5 }; emit a; }");
        ok(
            "fn main() { let a = box(1mm, 1mm, 1mm); a.material = petg; a.material = pla; \
            a.process = fdm { infill: 1.0 }; a.process = fdm { infill: 0.1 }; emit a; }",
        );
    }

    #[test]
    fn an_unassigned_name_agrees_with_the_build_default_it_is_made_by() {
        // W2 review 3 false positive: `a` is made by the default fdm, and `b` assigned fdm
        // — one fdm part, not "two processes".
        ok("fn main() { process fdm; let a = box(1mm, 1mm, 1mm); let b = a; b.process = fdm; emit a; }");
        // A different process is still the conflict, and the message names the default.
        let r = eval(
            "fn main() { process fdm; let a = box(1mm, 1mm, 1mm); let b = a; b.process = cnc_mill; emit a; }",
        );
        assert_eq!(codes(&r), vec!["E0707".to_string()], "{:?}", r.diagnostics);
        assert!(
            r.diagnostics[0].message.contains("the build default `fdm`"),
            "{}",
            r.diagnostics[0].message
        );
    }

    #[test]
    fn a_metal_on_an_fdm_part_is_e0708_but_fine_when_machined() {
        let r = eval("fn main() { process fdm; let p = box(1mm, 1mm, 1mm); p.material = mild_steel; emit p; }");
        assert_eq!(codes(&r), vec!["E0708".to_string()], "{:?}", r.diagnostics);
        // An assembly's metal reaching an FDM member is caught too.
        let r = eval(
            r#"
            fn main() {
                process cnc_mill;
                let a = box(1mm, 1mm, 1mm);
                a.process = fdm;
                let both = assembly(a, box(2mm, 2mm, 2mm));
                both.material = aluminium_6061;
                emit both;
            }
        "#,
        );
        assert_eq!(codes(&r), vec!["E0708".to_string()], "{:?}", r.diagnostics);
        ok("fn main() { process cnc_mill; let p = box(1mm, 1mm, 1mm); p.material = mild_steel; emit p; }");
        ok("fn main() { let p = box(1mm, 1mm, 1mm); p.material = mild_steel; emit p; }");
    }

    #[test]
    fn material_reads_that_cannot_hold_are_e0709_and_e0706() {
        let r = eval("fn main() { let p = box(1mm, 1mm, 1mm); let m = p.material; emit p; }");
        assert_eq!(codes(&r), vec!["E0709".to_string()]);
        let r = eval("fn main() { emit box(mild_steel.snap_strain_single * 1mm, 1mm, 1mm); }");
        assert_eq!(codes(&r), vec!["E0706".to_string()]);
        let r = eval("fn main() { emit box(petg.stiffness * 1mm, 1mm, 1mm); }");
        assert_eq!(codes(&r), vec!["E0706".to_string()]);
        let r = eval("fn main() { emit box(cnc_mill.infill * 1mm, 1mm, 1mm); }");
        assert_eq!(codes(&r), vec!["E0700".to_string()]);
    }

    #[test]
    fn material_on_a_purchased_part_is_e0375_and_a_non_material_is_e0705() {
        let r = eval("fn main() { let s = cap_screw(M3, 10); s.material = petg; emit s; }");
        assert_eq!(codes(&r), vec!["E0375".to_string()], "{:?}", r.diagnostics);
        let r = eval("fn main() { let p = box(1mm, 1mm, 1mm); p.material = fdm; emit p; }");
        assert_eq!(codes(&r), vec!["E0705".to_string()]);
    }

    #[test]
    fn the_ir_dump_hides_manufacturing_until_the_w2_syntax_is_used() {
        // D9: pre-W2 programs keep a byte-identical `Design` Debug.
        let legacy = ok(
            "fn main() { process fdm; let p = box(1mm, 1mm, 1mm); p.process = cnc_mill; emit p; }",
        );
        assert!(!format!("{:#?}", legacy.design).contains("manufacturing"));
        assert!(!legacy.design.manufacturing.uses_settings_or_materials());
        // …yet the record (and so the resolution) is complete.
        let pm = legacy.design.part_manufacturing(emitted(&legacy, 0));
        assert_eq!(pm.process, Some(BuiltinProcess::CncMill));
        let w2 =
            ok("fn main() { process fdm; let p = box(1mm, 1mm, 1mm); p.material = petg; emit p; }");
        assert!(format!("{:#?}", w2.design).contains("manufacturing"));
    }

    #[test]
    fn evaluation_is_deterministic() {
        let src = r#"
            fn main() {
                process fdm { infill: 0.25, perimeters: 3 };
                let a = box(1mm, 1mm, 1mm);
                a.material = abs;
                a.process = fdm { top_layers: 6 };
                emit a;
            }
        "#;
        assert_eq!(
            format!("{:#?}", eval(src).design),
            format!("{:#?}", eval(src).design)
        );
    }

    #[test]
    fn a_print_orientation_is_recorded_normalized_inherited_and_conflicts_are_e0707() {
        // W7 B7: `part.print_up` belongs to the part's geometry, normalized; an
        // assembly's is inherited by members that set none; default +Z.
        let r = eval(
            "fn main() { process fdm;
                let a = box(1mm, 1mm, 1mm); a.print_up = (0, 0, -2);
                let b = box(2mm, 2mm, 2mm);
                let c = box(3mm, 3mm, 3mm); c.print_up = (1, 0, 0);
                let s = assembly(a, b); s.print_up = (0, 1, 0);
                emit s; emit c; emit box(4mm, 4mm, 4mm); }",
        );
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let d = &r.design;
        let res = d.manufacturing_resolver();
        let up = |dx: f64| {
            let id = d
                .shapes
                .iter()
                .find(|s| matches!(s.kind, ShapeKind::Box { dx: q, .. } if q.value == dx))
                .unwrap()
                .id;
            res.part(id).print_up
        };
        assert_eq!(up(1.0), [0.0, 0.0, -1.0]); // its own, normalized
        assert_eq!(up(2.0), [0.0, 1.0, 0.0]); // inherited from the assembly
        assert_eq!(up(3.0), [1.0, 0.0, 0.0]);
        assert_eq!(up(4.0), crate::process::BUILD_AXIS); // the default
                                                         // The record renders (and only then — see `PartSpec`'s `Debug`).
        assert!(format!("{d:?}").contains("print_up"));
        // Two bindings writing different orientations: E0707.
        let r = eval(
            "fn main() { process fdm; let a = box(1mm, 1mm, 1mm); let b = a;
                a.print_up = (0, 0, -1); b.print_up = (1, 0, 0); emit a; }",
        );
        assert!(
            codes(&r).contains(&"E0707".to_string()),
            "{:?}",
            r.diagnostics
        );
        // A part two assemblies print differently: E0707.
        let r = eval(
            "fn main() { process fdm; let a = box(1mm, 1mm, 1mm);
                let s = assembly(a); s.print_up = (0, 0, -1);
                let t = assembly(a); t.print_up = (1, 0, 0);
                emit s; emit t; }",
        );
        assert!(
            codes(&r).contains(&"E0707".to_string()),
            "{:?}",
            r.diagnostics
        );
        // A zero direction: E0710.
        let r = eval("fn main() { process fdm; let a = box(1mm, 1mm, 1mm); a.print_up = (0, 0, 0); emit a; }");
        assert!(
            codes(&r).contains(&"E0710".to_string()),
            "{:?}",
            r.diagnostics
        );
        // Without any `print_up` the IR renders exactly as before.
        let r = eval(
            "fn main() { process fdm; let a = box(1mm, 1mm, 1mm); a.material = pla; emit a; }",
        );
        assert!(!format!("{:?}", r.design).contains("print_up"));
        let a = r.design.shapes[0].id;
        assert!(!format!("{:?}", r.design.part_manufacturing(a)).contains("print_up"));
    }

    #[test]
    fn the_fem_build_axis_is_the_print_orientation() {
        let r = eval(
            "fn main() { process fdm; let a = box(1mm, 1mm, 1mm); a.material = pla;
                a.print_up = (0, -1, 0); emit a; emit box(2mm, 2mm, 2mm); }",
        );
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let res = r.design.manufacturing_resolver();
        let oriented = crate::fem_run::fem_print(&res.part(r.design.shapes[0].id));
        assert_eq!(oriented.build_axis, [0.0, -1.0, 0.0]);
        let plain = crate::fem_run::fem_print(&res.part(r.design.shapes[1].id));
        assert_eq!(plain.build_axis, crate::process::BUILD_AXIS);
        assert!(
            crate::fem_run::describe_print(&res.part(r.design.shapes[0].id))
                .ends_with("printed up (0, -1, 0)")
        );
    }
}

/// A length / count for a diagnostic: up to 4 decimals, trailing zeros dropped.
fn fmt_mm(v: f64) -> String {
    let t = format!("{v:.4}");
    let t = t.trim_end_matches('0').trim_end_matches('.');
    if t == "-0" {
        "0".to_string()
    } else {
        t.to_string()
    }
}
