//! The Milestone-5 constraint-driven OPTIMIZER engine.
//!
//! A 1-D optimizer that CHOOSES a design parameter (or a material) from declared
//! CONSTRAINTS, using the obligation-discharge engine ([`crate::discharge`]) as a
//! feasibility / "simulation feedback" oracle. CAE/FEA feedback is (per the design
//! doc) initially STUBBED — feasibility here is the geometric obligation set, not a
//! stress solve.
//!
//! ## What it does
//!
//! Given a design VARIABLE (the name of a top-level `param`), a closed RANGE
//! `[lo, hi]`, and an OBJECTIVE (minimize|maximize a measurable quantity — the
//! param value itself, or a mass `volume * density`), the optimizer SEARCHES the
//! range and returns the OPTIMAL value that is FEASIBLE — or "no feasible value"
//! with a reason. It NEVER returns an infeasible point (the dangerous direction:
//! shipping a part that violates an obligation).
//!
//! ## Feasibility (the oracle)
//!
//! A candidate param value is FEASIBLE iff:
//!  1. the override COMPILES — [`crate::pipeline::compile_with_overrides`] accepts
//!     it (no static rejection: a `require(...)` that now fails, a dimension error,
//!     a composition error all make the point infeasible), AND
//!  2. every deferred obligation DISCHARGES to [`Status::Pass`] against the built
//!     geometry, by the function `datum verify` calls on the same deliverables, AND
//!  3. everything the design emits can be BUILT, also what no obligation asks for, AND
//!  4. whatever else `datum verify` proves (joints, springs, laser-cut plates) holds
//!     ([`optimize_verified`]).
//!
//! The result lattice of the oracle is [`Feasibility`]:
//!  - [`Feasibility::Feasible`] — compiled and every obligation PASSED.
//!  - [`Feasibility::Infeasible`] — compiled but an obligation hard-FAILED, OR the
//!    override did not compile. A confident "no".
//!  - [`Feasibility::Indeterminate`] — compiled, no hard fail, but at least one
//!    obligation is INDETERMINATE (a near-boundary measurement, an unsupported
//!    predicate, or — with the dependency-free stub backend — every measurement is a
//!    backend error), or the design could not be built. We treat indeterminate
//!    CONSERVATIVELY as NOT feasible for the search (we must not ship an uncertain-thin
//!    wall), but report it DISTINCTLY so the user knows the answer is "unknown", not
//!    "violated".
//!
//! ## The search (deterministic)
//!
//! We ASSUME the feasible set is an INTERVAL in the variable — which holds for the
//! monotone constraints this targets (a min-wall / clearance obligation gets
//! *easier* to satisfy as a wall thickens, and *harder* as it thins; an
//! interference obligation likewise has a monotone boundary). Concretely we assume
//! one of the two monotone shapes the milestone cares about:
//!  - feasibility increases toward `hi` (thicker = feasible) — the "thinnest
//!    feasible wall" search ([`Objective`] minimizing the param), OR
//!  - feasibility increases toward `lo`.
//!
//! The optimizer detects which end is feasible from a COARSE SAMPLE of the range
//! (a fixed number of evenly-spaced points, deterministic), then BISECTS on the
//! feasibility BOUNDARY to refine the optimum to a tolerance. If the coarse sample
//! finds NO feasible point, it reports "no feasible value in range" (never a false
//! feasible). The whole search is float-deterministic: the same inputs always
//! yield the same sample points, the same boundary, and the same answer.
//!
//! A MASS objective assumes nothing of how the mass depends on the variable: the design is weighed at
//! every feasible point of the coarse sample, and closer beside the best one ([`mass`]).
//!
//! ## Kernel-agnostic
//!
//! The engine is generic over any [`crate::geom::GeometryBackend`]. With OCCT it
//! measures real geometry; with the dependency-free [`crate::geom::StubBackend`]
//! every measurement is a backend error, so every obligation is indeterminate and
//! the optimizer reports the variable's feasibility as INDETERMINATE (never a
//! fabricated feasible point). A mass objective likewise needs a real `volume`, so
//! on the stub it is UNAVAILABLE. `datum-core` therefore builds and tests the
//! optimizer with no OCCT; the OCCT-backed search lives in `datum-occt`.
//!
//! ## What is checked and weighed
//!
//! What the design EMITS, all deliverables together ([`emitted`]): a shape nobody emits is neither
//! built nor weighed. Where there is more than one, the outcome says what was weighed.
//!
//! ## Scope note
//!
//! Per the milestone, there is NO new in-language `optimize` keyword: the optimizer
//! config (variable, range, objective) is expressed in Rust / the CLI. In-language
//! `optimize` declarations are a v2 concern.

use std::collections::BTreeMap;

use crate::discharge::{is_alike, Status};
use crate::geom::GeometryBackend;
use crate::material::Material;
use crate::pipeline::{CompileInput, CompileResult};
use crate::units::{Dimension, Quantity};

mod emitted;
mod mass;
use emitted::Emitted;
use mass::{MassSearch, Masses};

/// How many evenly-spaced points to probe in the initial COARSE SAMPLE of the
/// range. Enough to find the feasible sub-interval for the monotone constraints
/// this targets, while keeping the recompile count bounded and deterministic.
pub const COARSE_SAMPLES: usize = 16;

/// The maximum number of BISECTION refinement steps on the feasibility boundary.
/// Each step halves the bracketing interval, so `40` steps resolve the boundary to
/// `~range / 2^40` — far finer than any engineering tolerance — while bounding the
/// recompile count.
pub const MAX_BISECTION_STEPS: usize = 40;

/// The default absolute tolerance (in the param's canonical unit, e.g. mm) to which
/// the feasibility boundary is resolved. Once the bracketing interval is this
/// narrow, bisection stops. Chosen well below an engineering-meaningful length.
pub const DEFAULT_TOLERANCE: f64 = 1e-4;

/// The feasibility verdict for ONE candidate param value — the oracle's lattice.
/// See the module docs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Feasibility {
    /// Compiled with no static rejection AND every obligation PASSED. A confident
    /// "yes".
    Feasible,
    /// Compiled but an obligation HARD-failed, OR the override did not compile. A
    /// confident "no".
    Infeasible,
    /// Compiled with no hard fail, but at least one obligation is INDETERMINATE
    /// (near-boundary / unsupported / backend error). Treated CONSERVATIVELY as not
    /// feasible for the search, but reported distinctly (the answer is "unknown",
    /// not "violated").
    Indeterminate,
}

impl Feasibility {
    /// The uppercase tag for reports.
    pub fn tag(self) -> &'static str {
        match self {
            Feasibility::Feasible => "FEASIBLE",
            Feasibility::Infeasible => "INFEASIBLE",
            Feasibility::Indeterminate => "INDETERMINATE",
        }
    }

    /// Whether this verdict counts as feasible for the SEARCH. Only a confident
    /// [`Feasibility::Feasible`] does — an [`Feasibility::Indeterminate`] is treated
    /// conservatively as NOT feasible (we must not ship an uncertain-thin wall).
    pub fn is_feasible_for_search(self) -> bool {
        matches!(self, Feasibility::Feasible)
    }
}

/// Which direction the objective optimizes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Minimize the objective (e.g. the thinnest wall, the least material).
    Minimize,
    /// Maximize the objective.
    Maximize,
}

impl Direction {
    /// A short name for reports.
    pub fn name(self) -> &'static str {
        match self {
            Direction::Minimize => "minimize",
            Direction::Maximize => "maximize",
        }
    }
}

/// What measurable quantity the objective scores at a candidate param value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ObjectiveKind {
    /// The param's own value (in its canonical unit). The simplest objective:
    /// "find the smallest/largest feasible param value" (e.g. the thinnest wall).
    ParamValue,
    /// The design's MASS in grams, `volume * density`, for the given [`Material`].
    /// Needs a real `volume` measurement; UNAVAILABLE on the stub backend (the
    /// optimizer never fabricates a mass). The volume is that of the `volume` obligation:
    /// what the solids of one part share counts once. Everything the design emits counts.
    Mass(Material),
}

/// A full optimizer objective: a [`Direction`] over an [`ObjectiveKind`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Objective {
    pub direction: Direction,
    pub kind: ObjectiveKind,
}

impl Objective {
    /// Minimize the param's own value (the "thinnest feasible wall" search).
    pub fn minimize_param() -> Objective {
        Objective {
            direction: Direction::Minimize,
            kind: ObjectiveKind::ParamValue,
        }
    }

    /// Maximize the param's own value.
    pub fn maximize_param() -> Objective {
        Objective {
            direction: Direction::Maximize,
            kind: ObjectiveKind::ParamValue,
        }
    }

    /// Minimize the design's mass for `material` (the least-material search).
    pub fn minimize_mass(material: Material) -> Objective {
        Objective {
            direction: Direction::Minimize,
            kind: ObjectiveKind::Mass(material),
        }
    }
}

/// The optimizer's configuration: the source, the variable, the range, and the
/// objective. Borrows the source so the optimizer can recompile it under varying
/// overrides. Not `Copy` — it carries an owned `variable` name; every consumer
/// takes it by reference.
#[derive(Clone, Debug)]
pub struct OptimizeConfig<'a> {
    /// The input to recompile under overrides: a source string or a module path
    /// (a `.datum` file or a directory). The optimizer varies one `main` argument
    /// and recompiles this WHOLE input each probe, so a multi-file module
    /// optimizes exactly like a single file.
    pub input: CompileInput<'a>,
    /// The name of the top-level `param` to vary (the design VARIABLE).
    pub variable: String,
    /// The inclusive lower bound of the search range (param canonical unit).
    pub lo: f64,
    /// The inclusive upper bound of the search range (param canonical unit).
    pub hi: f64,
    /// The objective to optimize.
    pub objective: Objective,
    /// The dimension to interpret `lo`/`hi`/the override as. Usually
    /// [`Dimension::Length`] (a wall thickness, a diameter). The dimension-check at
    /// the override boundary still rejects a wrong dimension against the param's
    /// declared default.
    pub dimension: Dimension,
}

impl<'a> OptimizeConfig<'a> {
    /// Build a config for varying `variable` over `[lo, hi]` (a [`Dimension::Length`]
    /// param by default) with `objective`, recompiling a SOURCE string each probe.
    pub fn new(
        source: &'a str,
        variable: impl Into<String>,
        lo: f64,
        hi: f64,
        objective: Objective,
    ) -> Self {
        Self::from_input(CompileInput::Source(source), variable, lo, hi, objective)
    }

    /// Build a config that recompiles an arbitrary [`CompileInput`] (a source
    /// string OR a module path) each probe. The CLI uses the path form so
    /// `optimize` accepts a file or a directory like every other subcommand.
    pub fn from_input(
        input: CompileInput<'a>,
        variable: impl Into<String>,
        lo: f64,
        hi: f64,
        objective: Objective,
    ) -> Self {
        OptimizeConfig {
            input,
            variable: variable.into(),
            lo,
            hi,
            objective,
            dimension: Dimension::Length,
        }
    }

    /// The source with the variable set to `value`.
    pub fn compile_at(&self, value: f64) -> CompileResult {
        let value = Quantity::new(value, self.dimension);
        let overrides = BTreeMap::from([(self.variable.clone(), value)]);
        self.input.compile_with_overrides(&overrides)
    }

    /// Override the dimension the range/override values are interpreted as.
    pub fn with_dimension(mut self, dimension: Dimension) -> Self {
        self.dimension = dimension;
        self
    }
}

/// The reason an optimizer search returned NO feasible value, for a clear report.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum NoFeasibleReason {
    /// The coarse sample found no FEASIBLE point in the range (every probe was
    /// infeasible or indeterminate). Carries whether at least one probe was
    /// indeterminate (so the caller can distinguish "everything violated" from
    /// "everything unknown — e.g. no kernel").
    NoneInRange {
        /// Whether at least one probed value was INDETERMINATE (not a confident
        /// infeasible). With the stub backend this is always true: the answer is
        /// "unknown", not "violated".
        any_indeterminate: bool,
    },
    /// The compiler rejects the design at each of the values that were `tried`, the lower bound among
    /// them. (What lies between them is not known.) Carries its first error there.
    NoneCompiles { tried: usize, why: String },
    /// The configuration itself was invalid (e.g. `lo > hi`, a non-finite bound,
    /// the objective needs a measurement the backend cannot supply). Carries a
    /// message.
    InvalidConfig(String),
    /// There are feasible values, but which of them is the best cannot be told: a mass is known
    /// only between two bounds, or not at all. Carries why.
    Undecided(String),
}

impl NoFeasibleReason {
    /// A human-readable explanation for a report.
    pub fn describe(&self) -> String {
        match self {
            NoFeasibleReason::NoneInRange { any_indeterminate } => {
                if *any_indeterminate {
                    "no FEASIBLE value found in the range (some candidates were INDETERMINATE — \
                     e.g. they could not be asked, or were measured without a real geometry \
                     kernel; the answer is unknown, not a confident violation)"
                        .to_string()
                } else {
                    "no feasible value found in the range (every candidate FAILED an obligation, a \
                     `require` or another check of `datum verify`)"
                        .to_string()
                }
            }
            NoFeasibleReason::NoneCompiles { tried: 1, why } => {
                format!("the design does not compile at the one value of the range: {why}")
            }
            NoFeasibleReason::NoneCompiles { tried, why } => format!(
                "the design does not compile at any of the {tried} evenly spaced values of the range \
                 that were tried (one that lies between two of them may; a narrower range tells): {why}"
            ),
            NoFeasibleReason::InvalidConfig(msg) => {
                format!("the optimizer configuration is invalid: {msg}")
            }
            NoFeasibleReason::Undecided(msg) => {
                format!("which feasible value is the best is INDETERMINATE: {msg}")
            }
        }
    }
}

/// The outcome of an optimizer search: either an OPTIMAL feasible value (with its
/// objective and verdict), or NO feasible value (with the reason). The optimal
/// value is ALWAYS feasible — an infeasible point is never returned as the answer.
#[derive(Clone, Debug, PartialEq)]
pub enum OptimizeOutcome {
    /// An optimal, FEASIBLE value was found.
    Found(OptimumPoint),
    /// No feasible value exists in the range (or the config was invalid).
    NoFeasible(NoFeasibleReason),
}

/// An optimal, feasible point: the param value, the objective value there, and the
/// (feasible) verdict.
#[derive(Clone, Debug, PartialEq)]
pub struct OptimumPoint {
    /// The optimal param value (canonical unit). Guaranteed FEASIBLE.
    pub value: f64,
    /// The objective measured at `value` (the param value itself, or the mass in
    /// grams). `None` when the objective is a mass the backend could measure for
    /// the optimum (it always can if the point is feasible, but we stay total), and where that
    /// mass is known only between two bounds.
    pub objective: Option<f64>,
    /// Those bounds.
    pub objective_between: Option<(f64, f64)>,
    /// What the mass is of, where the design emits several things or `reference(…)` geometry.
    pub weighed: Option<String>,
    /// For a mass: among how many values this is the best one.
    pub searched: Option<Searched>,
    /// A value of which it is not known whether it is feasible, and which is better or may be. The
    /// answer is then the best one that is known, not the best one there is.
    pub open: Option<OpenValue>,
    /// The feasibility verdict at `value` — always [`Feasibility::Feasible`] for a
    /// `Found` outcome (carried for an explicit, auditable report).
    pub feasibility: Feasibility,
}

/// A value of the variable at which the design is INDETERMINATE.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OpenValue {
    pub value: f64,
    /// Whether it would be better than the answer. If not, that is not known either: a mass may be known
    /// only between two bounds, or not at all.
    pub better: bool,
}

/// At how many values of the variable a design was weighed to find the best mass. What lies between them
/// is not known.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Searched {
    /// Over the feasible range, its ends included.
    pub values: usize,
    /// Closer beside the best one of these.
    pub beside: usize,
}

impl OptimizeOutcome {
    /// Whether a feasible optimum was found.
    pub fn is_found(&self) -> bool {
        matches!(self, OptimizeOutcome::Found(_))
    }

    /// The found optimum point, if any.
    pub fn point(&self) -> Option<&OptimumPoint> {
        match self {
            OptimizeOutcome::Found(p) => Some(p),
            OptimizeOutcome::NoFeasible(_) => None,
        }
    }
}

/// Evaluate the FEASIBILITY of a single candidate param `value` (in `config`'s
/// dimension) by recompiling the source with that one param overridden and
/// discharging its obligations against geometry built by a FRESH backend.
///
/// `make_backend` is a factory that produces a NEW backend each call — the
/// optimizer recompiles and rebuilds geometry many times, and a stateful backend
/// (OCCT's shape arena, or a recording stub) must start clean for each evaluation
/// so one probe's geometry never leaks into another's measurement. (The CLI's
/// other checks already create a fresh `OcctBackend` per run for the same reason.)
///
/// This is the optimizer's oracle. It is the single source of truth for "is this
/// value shippable", and it NEVER returns a fabricated verdict: a non-compiling
/// override is [`Feasibility::Infeasible`], a hard-failing obligation is
/// `Infeasible`, an indeterminate obligation or a design that the backend cannot build is
/// [`Feasibility::Indeterminate`] (conservatively not feasible), and only an all-PASS
/// discharge is [`Feasibility::Feasible`].
pub fn feasibility_at<B, F>(
    config: &OptimizeConfig,
    value: f64,
    make_backend: &mut F,
) -> Feasibility
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    feasibility(config, value, Asked::All(None), make_backend)
}

/// What `datum verify` says of a compiled design, obligations included: more is proven there than this
/// crate can call for.
pub type Verify<'a> = &'a dyn Fn(&CompileResult) -> Status;

/// What a value has to pass to be feasible.
#[derive(Clone, Copy)]
enum Asked<'a> {
    /// The obligations. A design is built only to discharge them.
    Obligations,
    /// Everything: it can be asked, and passes `datum verify` where the caller has that, else its
    /// obligations.
    All(Option<Verify<'a>>),
}

/// [`feasibility_at`], where this much is `asked`.
fn feasibility<B, F>(
    config: &OptimizeConfig,
    value: f64,
    asked: Asked<'_>,
    make_backend: &mut F,
) -> Feasibility
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    probe(config, value, asked, make_backend).unwrap_or(Feasibility::Infeasible)
}

/// [`feasibility`]; `None` where the compiler rejects the design: a `require` that fails for this
/// value, a dimension or a composition error.
fn probe<B, F>(
    config: &OptimizeConfig,
    value: f64,
    asked: Asked<'_>,
    make_backend: &mut F,
) -> Option<Feasibility>
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    if !value.is_finite() {
        return Some(Feasibility::Infeasible);
    }
    let result = config.compile_at(value);
    let accepted = result.accepted();
    accepted.then(|| judge(&result, asked, make_backend))
}

/// Whether a design that the compiler accepts passes what is `asked`.
fn judge<B, F>(result: &CompileResult, asked: Asked<'_>, make_backend: &mut F) -> Feasibility
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    let Some(emitted) = Emitted::of(result) else {
        // Compiled clean but produced no IR: nothing to build/measure. Treat as
        // indeterminate (we cannot confirm feasibility), never a silent feasible.
        return Feasibility::Indeterminate;
    };
    let all = matches!(asked, Asked::All(_));
    if !all && !emitted.has_obligations() {
        return Feasibility::Feasible;
    }
    let mut backend = make_backend();
    let verdict = match asked {
        Asked::All(Some(verify)) => verify(result),
        Asked::All(None) | Asked::Obligations => emitted.discharge(&mut backend).status(),
    };
    match verdict {
        Status::Fail => Feasibility::Infeasible,
        Status::Pass if !all || emitted.build(&mut backend).is_ok() => Feasibility::Feasible,
        Status::Pass | Status::Indeterminate => Feasibility::Indeterminate,
    }
}

/// If `config.variable` does NOT name an overridable argument of `main`'s emitted
/// call, return a clear CONFIG-error reason; otherwise `None`.
///
/// We probe ONCE with the variable overridden (at `lo`) and inspect the compile
/// diagnostics: the evaluator reports an override that matches no `main` argument
/// with code `E0360` ("does not name any argument"). That is a distinct signal from
/// a genuine static rejection (a `require` that fails for this value) — a value-
/// dependent rejection still binds the argument, so it never carries `E0360`. This
/// keeps a typo'd `--var` reported as an invalid config, not as "no feasible value".
fn unknown_variable_reason(config: &OptimizeConfig) -> Option<String> {
    /// The eval diagnostic code for "override does not name any argument".
    const UNMATCHED_OVERRIDE: &str = "E0360";
    let result = config.compile_at(config.lo);
    let names_no_arg = result
        .diagnostics
        .iter()
        .any(|d| d.code.as_deref() == Some(UNMATCHED_OVERRIDE));
    if names_no_arg {
        Some(format!(
            "--var `{}` names no argument of `main`'s emitted call (check the spelling, and \
             that `main` passes `{}` to the builder it emits)",
            config.variable, config.variable
        ))
    } else {
        None
    }
}

/// A measured figure: one number, or two bounds it lies between. (A volume is known only
/// between two where three solids may share one place, or the kernel loses what two share.)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Figure {
    pub low: f64,
    pub high: f64,
}

impl Figure {
    fn one(value: f64) -> Figure {
        Figure {
            low: value,
            high: value,
        }
    }

    /// To be shown: one number, or its bounds where that would say too much. (Never to decide by.)
    fn shown(self) -> (Option<f64>, Option<(f64, f64)>) {
        let bounds = (self.low, self.high);
        match crate::discharge::shown_as_one(bounds) {
            Some(one) => (Some(one), None),
            None => (None, Some(bounds)),
        }
    }

    /// Whether the two are the same as `==` has it for a mass, wherever between its bounds each lies.
    fn is_like(self, other: Figure) -> bool {
        is_alike(self.high, other.low) && is_alike(other.high, self.low)
    }

    /// Both ends through `f`, which must not fall.
    fn map(self, f: impl Fn(f64) -> Option<f64>) -> Option<Figure> {
        Some(Figure {
            low: f(self.low)?,
            high: f(self.high)?,
        })
    }

    fn describe(self, unit: &str) -> String {
        match self.shown() {
            (Some(one), _) => format!("{} {unit}", crate::ir::format_value(one)),
            _ => self.describe_exactly(unit),
        }
    }

    /// Both bounds with every digit: why something could not be decided.
    fn describe_exactly(self, unit: &str) -> String {
        let [low, high] = [self.low, self.high].map(crate::ir::format_value);
        if low == high {
            format!("{low} {unit}")
        } else {
            format!("between {low} and {high} {unit}")
        }
    }
}

/// A measured objective.
#[derive(Clone, Debug, PartialEq)]
pub struct Score {
    pub figure: Figure,
    /// What a mass is of, where the design emits several things or `reference(…)`
    /// geometry.
    pub weighed: Option<String>,
}

/// Measure the OBJECTIVE at a feasible param `value`: the param value itself, or
/// the design mass (`volume * density`). Fails when the objective is a
/// mass the backend cannot measure (the stub backend, or a build failure) — the
/// optimizer never fabricates a mass. `make_backend` is the fresh-backend factory
/// (see [`feasibility_at`]).
pub fn objective_at<B, F>(
    config: &OptimizeConfig,
    value: f64,
    make_backend: &mut F,
) -> Result<Score, NoVolume>
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    match &config.objective.kind {
        ObjectiveKind::ParamValue => Ok(Score {
            figure: Figure::one(value),
            weighed: None,
        }),
        ObjectiveKind::Mass(material) => mass_at(config, value, material, make_backend),
    }
}

/// Measure the design MASS (grams) at param `value` for `material`: recompile with
/// the override, measure what its solids hold on a FRESH backend ([`DesignVolume`], mm³),
/// and apply `mass = volume * density`. It is the mass of the solid part, whatever its infill.
/// Fails if the override does not compile, the design does not build, or its volume cannot
/// be measured — the optimizer never fabricates a mass.
pub fn mass_at<B, F>(
    config: &OptimizeConfig,
    value: f64,
    material: &Material,
    make_backend: &mut F,
) -> Result<Score, NoVolume>
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    if !value.is_finite() {
        return Err(NoVolume::BuildFailed("the value is not finite".to_string()));
    }
    let mut overrides: BTreeMap<String, Quantity> = BTreeMap::new();
    overrides.insert(
        config.variable.clone(),
        Quantity::new(value, config.dimension),
    );
    let volume = measure_design_volume(config.input, &overrides, &mut make_backend())?;
    let Some(figure) = volume.solid.map(|v| material.mass_grams(v)) else {
        let why = "the kernel reported no usable volume".to_string();
        return Err(NoVolume::Unmeasured(why));
    };
    Ok(Score {
        figure,
        weighed: volume.weighed,
    })
}

/// Run the constraint-driven 1-D search and return the OPTIMAL FEASIBLE value (or
/// "no feasible value" with a reason). See the module docs for the algorithm.
///
/// The result's optimum, when present, is ALWAYS feasible: the search bisects the
/// feasibility boundary and returns a point it has CONFIRMED feasible, never an
/// infeasible point.
///
/// Building a design that no obligation asks for can take most of the time, so that is done for the
/// answer alone. Where it cannot be asked, the search starts again and builds at every value.
pub fn optimize<B, F>(config: &OptimizeConfig, make_backend: &mut F) -> OptimizeOutcome
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    optimize_asking(config, Asked::All(None), make_backend)
}

/// [`optimize`], where only a value is feasible that `verify` passes. That is asked for the answer, and
/// where it does not pass at every value of a second search, as building is.
pub fn optimize_verified<B, F>(
    config: &OptimizeConfig,
    verify: Verify<'_>,
    make_backend: &mut F,
) -> OptimizeOutcome
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    optimize_asking(config, Asked::All(Some(verify)), make_backend)
}

fn optimize_asking<B, F>(
    config: &OptimizeConfig,
    all: Asked<'_>,
    make_backend: &mut F,
) -> OptimizeOutcome
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    let mut masses = Masses::new();
    let quick = search(config, Asked::Obligations, all, &mut masses, make_backend);
    let stands = match &quick {
        OptimizeOutcome::Found(p) => {
            feasibility(config, p.value, all, make_backend).is_feasible_for_search()
        }
        // (Also where there is no mass because there is no part. And a value that the obligations leave open
        // may fail the rest.)
        OptimizeOutcome::NoFeasible(
            NoFeasibleReason::Undecided(_)
            | NoFeasibleReason::NoneInRange {
                any_indeterminate: true,
            },
        ) => false,
        OptimizeOutcome::NoFeasible(_) => true,
    };
    if stands {
        quick
    } else {
        search(config, all, all, &mut masses, make_backend)
    }
}

/// The search of [`optimize`], over the values that pass what is `asked`: at most `all`.
fn search<B, F>(
    config: &OptimizeConfig,
    asked: Asked<'_>,
    all: Asked<'_>,
    masses: &mut Masses,
    make_backend: &mut F,
) -> OptimizeOutcome
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    // -- (0) Validate the configuration -----------------------------------
    if !config.lo.is_finite() || !config.hi.is_finite() {
        return OptimizeOutcome::NoFeasible(NoFeasibleReason::InvalidConfig(
            "the range bounds must be finite".to_string(),
        ));
    }
    if config.lo > config.hi {
        return OptimizeOutcome::NoFeasible(NoFeasibleReason::InvalidConfig(format!(
            "lo ({}) must not exceed hi ({})",
            crate::ir::format_value(config.lo),
            crate::ir::format_value(config.hi)
        )));
    }

    // -- (0b) Validate that `--var` names a real overridable argument ------
    // A typo'd variable (one that names NO argument of `main`'s emitted call) is a
    // CONFIG error, distinct from "no feasible value in range". Without this, a typo
    // makes every probe a non-compiling override => every point INFEASIBLE => the
    // misleading "every candidate FAILED an obligation". We probe once at `lo` and
    // look for the eval's unmatched-override diagnostic (E0360).
    if let Some(reason) = unknown_variable_reason(config) {
        return OptimizeOutcome::NoFeasible(NoFeasibleReason::InvalidConfig(reason));
    }

    // -- (1) Coarse sample of the range -----------------------------------
    // A fixed number of evenly-spaced probe points, deterministic. We record each
    // point's feasibility so we can (a) find the feasible end of the interval, or weigh
    // the feasible ones, and (b) report whether any probe was indeterminate (the
    // "unknown, not violated" distinction the stub backend needs).
    let samples = sample_points(config.lo, config.hi, COARSE_SAMPLES);
    let mut unknown: Vec<f64> = Vec::new();
    let mut feasible: Vec<usize> = Vec::new();
    let mut compiled = false;
    for (i, &v) in samples.iter().enumerate() {
        let f = probe(config, v, asked, make_backend);
        compiled |= f.is_some();
        match f {
            Some(Feasibility::Feasible) => feasible.push(i),
            Some(Feasibility::Indeterminate) => unknown.push(v),
            Some(Feasibility::Infeasible) | None => {}
        }
    }

    let (Some(&first_idx), Some(&last_idx)) = (feasible.first(), feasible.last()) else {
        // No feasible probe at all.
        return OptimizeOutcome::NoFeasible(match first_error(&config.compile_at(config.lo)) {
            Some(why) if !compiled => NoFeasibleReason::NoneCompiles {
                tried: samples.len(),
                why,
            },
            _ => NoFeasibleReason::NoneInRange {
                any_indeterminate: !unknown.is_empty(),
            },
        });
    };

    // -- (2) Locate the feasibility boundary by bisection -----------------
    // Under the interval assumption, the feasible probes form a contiguous block
    // `[first_idx, last_idx]`. The OPTIMUM (per the objective direction over the
    // param value) is at the FEASIBLE end nearest the optimized direction; the
    // boundary to refine is between that feasible end and the adjacent INFEASIBLE
    // probe (if any). We refine toward the true boundary so we report the tightest
    // feasible value, not a coarse sample point.
    let optimum_value = match (config.objective.direction, &config.objective.kind) {
        // Minimizing the param value: the optimum is the SMALLEST feasible value,
        // i.e. push the lower boundary down toward the largest infeasible value
        // just below `first_idx`.
        (Direction::Minimize, ObjectiveKind::ParamValue) => refine_lower_boundary(
            config,
            asked,
            &samples,
            first_idx,
            &mut unknown,
            make_backend,
        ),
        // Maximizing the param value: the optimum is the LARGEST feasible value,
        // refining the upper boundary up from `last_idx`.
        (Direction::Maximize, ObjectiveKind::ParamValue) => refine_upper_boundary(
            config,
            asked,
            &samples,
            last_idx,
            &mut unknown,
            make_backend,
        ),
        (_, ObjectiveKind::Mass(material)) => {
            let mut search = MassSearch {
                config,
                material,
                asked,
                all,
                masses,
                make_backend,
            };
            return search.best(&samples, &feasible, unknown);
        }
    };

    // -- (3) Confirm the refined optimum is feasible (never ship infeasible) --
    let mut outcome = finalize(config, asked, optimum_value, make_backend);
    if let OptimizeOutcome::Found(point) = &mut outcome {
        let (better, side) = match config.objective.direction {
            Direction::Minimize => (config.lo, -1.0),
            Direction::Maximize => (config.hi, 1.0),
        };
        let beside = unknown_beside(config, asked, point.value, better, make_backend);
        unknown.extend(beside);
        unknown.retain(|&at| (at - point.value) * side > 0.0);
        let ends = [point.value];
        far_ones_first(&mut unknown, &ends);
        let mut unknown = unknown.into_iter();
        let open = unknown.find(|&at| is_open(config, asked, all, at, &ends, make_backend));
        point.open = open.map(|value| OpenValue {
            value,
            better: true,
        });
    }
    outcome
}

/// The first error of a design that the compiler rejects, with its code.
fn first_error(result: &CompileResult) -> Option<String> {
    let error = |d: &&crate::diag::Diagnostic| d.severity == crate::diag::Severity::Error;
    let first = result.diagnostics.iter().find(error)?;
    Some(match &first.code {
        Some(code) => format!("[{code}] {}", first.message),
        None => first.message.clone(),
    })
}

/// How far beside the end of the feasible values it is asked whether what comes next is feasible or not
/// known. (Right beside it an obligation is near its threshold, which is never decided.)
const BESIDE_THE_ANSWER: f64 = 100.0 * DEFAULT_TOLERANCE;

/// Whether the value lies so near beside one of the `ends` of the feasible values that an obligation may
/// be near its threshold there.
fn is_beside(at: f64, ends: &[f64]) -> bool {
    let near = |end: &f64| (at - end).abs() + DEFAULT_TOLERANCE < BESIDE_THE_ANSWER;
    ends.iter().any(near)
}

/// The values in the order in which [`is_open`] is asked of them: those that are not beside one of the
/// `ends` and need the least for that, each kind from the one that tells the most.
fn far_ones_first(unknown: &mut [f64], ends: &[f64]) {
    let far = |at: f64| {
        let far = ends.iter().map(|end| (at - end).abs());
        far.fold(f64::INFINITY, f64::min)
    };
    unknown.sort_by(|&a, &b| match (is_beside(a, ends), is_beside(b, ends)) {
        (false, false) => far(a).total_cmp(&far(b)),
        (true, true) => far(b).total_cmp(&far(a)),
        (a, b) => a.cmp(&b),
    });
}

/// Whether the value `at`, INDETERMINATE for what is `asked`, leaves the answer open. Not where it fails
/// `all` the rest. And not where it is beside one of the `ends` of the feasible values and nothing but an
/// obligation near its threshold leaves it undecided: so it is beside nearly every end.
fn is_open<B, F>(
    config: &OptimizeConfig,
    asked: Asked<'_>,
    all: Asked<'_>,
    at: f64,
    ends: &[f64],
    make_backend: &mut F,
) -> bool
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    if is_beside(at, ends) && is_at_a_threshold(config, all, at, make_backend) {
        return false;
    }
    matches!(asked, Asked::All(_))
        || feasibility(config, at, all, make_backend) != Feasibility::Infeasible
}

/// Whether nothing leaves this value INDETERMINATE but that something an obligation measures there is as good as
/// its threshold: at least one is so, and without those the design passes `all`.
fn is_at_a_threshold<B, F>(
    config: &OptimizeConfig,
    all: Asked<'_>,
    at: f64,
    make_backend: &mut F,
) -> bool
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    let mut result = config.compile_at(at);
    let Some(emitted) = Emitted::of(&result) else {
        return false;
    };
    let report = emitted.discharge(&mut make_backend());
    let mut at_threshold = report.results.iter().map(|r| r.is_at_threshold());
    let Some(design) = result.design.as_mut() else {
        return false;
    };
    let obligations = design.obligations.len();
    // (One result for each obligation, in their order.)
    design
        .obligations
        .retain(|_| at_threshold.next() != Some(true));
    design.obligations.len() < obligations
        && judge(&result, all, make_backend) == Feasibility::Feasible
}

/// The value a little further than the feasible one `from`, on the way to the end `to` of the range, if
/// it is INDETERMINATE there.
fn unknown_beside<B, F>(
    config: &OptimizeConfig,
    asked: Asked<'_>,
    from: f64,
    to: f64,
    make_backend: &mut F,
) -> Option<f64>
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    let way = to - from;
    let at = from + way.signum() * BESIDE_THE_ANSWER;
    if way.abs() <= BESIDE_THE_ANSWER {
        return None;
    }
    let f = feasibility(config, at, asked, make_backend);
    (f == Feasibility::Indeterminate).then_some(at)
}

/// The optimum `value` with its measured `objective`.
fn optimum(value: f64, objective: Option<Score>, feasibility: Feasibility) -> OptimumPoint {
    let shown = objective.as_ref().map(|o| o.figure.shown());
    let (objective_one, objective_between) = shown.unwrap_or((None, None));
    OptimumPoint {
        value,
        objective: objective_one,
        objective_between,
        weighed: objective.and_then(|o| o.weighed),
        searched: None,
        open: None,
        feasibility,
    }
}

/// What was weighed, at the end of a reason.
fn also(weighed: &Option<String>) -> String {
    let said = weighed.as_ref().map(|w| format!("; {w}"));
    said.unwrap_or_default()
}

/// Finalize a refined param-value optimum: CONFIRM it is feasible (re-running the
/// oracle), and if so return it; otherwise fall back to the nearest confirmed
/// feasible sample so the answer is NEVER infeasible.
fn finalize<B, F>(
    config: &OptimizeConfig,
    asked: Asked<'_>,
    value: f64,
    make_backend: &mut F,
) -> OptimizeOutcome
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    let f = feasibility(config, value, asked, make_backend);
    if f.is_feasible_for_search() {
        let objective = objective_at(config, value, make_backend);
        return OptimizeOutcome::Found(optimum(value, objective.ok(), f));
    }
    // The refined value landed just on the infeasible side of the boundary (within
    // tolerance). Re-sample the range and return the best CONFIRMED-feasible point
    // per the direction — never an infeasible answer.
    let samples = sample_points(config.lo, config.hi, COARSE_SAMPLES);
    let mut best: Option<f64> = None;
    let mut any_indeterminate = f == Feasibility::Indeterminate;
    for &v in &samples {
        let f = feasibility(config, v, asked, make_backend);
        any_indeterminate |= f == Feasibility::Indeterminate;
        if f.is_feasible_for_search() {
            best = Some(match (best, config.objective.direction) {
                (None, _) => v,
                (Some(b), Direction::Minimize) => b.min(v),
                (Some(b), Direction::Maximize) => b.max(v),
            });
        }
    }
    match best {
        Some(v) => {
            let objective = objective_at(config, v, make_backend);
            let f = feasibility(config, v, asked, make_backend);
            OptimizeOutcome::Found(optimum(v, objective.ok(), f))
        }
        None => OptimizeOutcome::NoFeasible(NoFeasibleReason::NoneInRange { any_indeterminate }),
    }
}

/// Refine the LOWER feasibility boundary: given that `samples[first_idx]` is
/// feasible, bisect between it and the adjacent lower INFEASIBLE sample (or the
/// range floor) to find the SMALLEST feasible value to within
/// [`DEFAULT_TOLERANCE`]. Returns the smallest CONFIRMED-feasible value found, and adds the
/// INDETERMINATE ones on the way to `unknown`.
fn refine_lower_boundary<B, F>(
    config: &OptimizeConfig,
    asked: Asked<'_>,
    samples: &[f64],
    first_idx: usize,
    unknown: &mut Vec<f64>,
    make_backend: &mut F,
) -> f64
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    let feasible = samples[first_idx];
    // The infeasible bracket end: the sample just below the first feasible one. If
    // the first feasible sample IS the range floor, there is nothing below it — the
    // floor is the smallest value, so return it.
    let Some(infeasible) = first_idx.checked_sub(1).map(|i| samples[i]) else {
        return feasible;
    };
    // Bisect: `infeasible` is below (or at) the boundary, `feasible` above it. We
    // converge the two toward the boundary and return the feasible side.
    bisect_boundary(config, asked, infeasible, feasible, unknown, make_backend)
}

/// Refine the UPPER feasibility boundary: symmetric to [`refine_lower_boundary`]
/// but bracketing between `samples[last_idx]` (feasible) and the adjacent higher
/// INFEASIBLE sample (or the range ceiling), returning the LARGEST confirmed
/// feasible value.
fn refine_upper_boundary<B, F>(
    config: &OptimizeConfig,
    asked: Asked<'_>,
    samples: &[f64],
    last_idx: usize,
    unknown: &mut Vec<f64>,
    make_backend: &mut F,
) -> f64
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    let feasible = samples[last_idx];
    let Some(infeasible) = samples.get(last_idx + 1).copied() else {
        return feasible;
    };
    bisect_boundary(config, asked, infeasible, feasible, unknown, make_backend)
}

/// Bisect the feasibility boundary between an `infeasible` value and a `feasible`
/// value (in either order along the axis), returning the FEASIBLE-side value at
/// the resolved boundary (to within [`DEFAULT_TOLERANCE`]). The invariant
/// maintained every step: `feasible` is confirmed feasible, `infeasible` is
/// confirmed NOT feasible, so the returned `feasible` is always a confirmed
/// feasible value — the search never returns an infeasible point. The INDETERMINATE values that
/// it comes by are added to `unknown`.
fn bisect_boundary<B, F>(
    config: &OptimizeConfig,
    asked: Asked<'_>,
    mut infeasible: f64,
    mut feasible: f64,
    unknown: &mut Vec<f64>,
    make_backend: &mut F,
) -> f64
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    for _ in 0..MAX_BISECTION_STEPS {
        if (feasible - infeasible).abs() <= DEFAULT_TOLERANCE {
            break;
        }
        let mid = 0.5 * (feasible + infeasible);
        // A degenerate midpoint (no progress) stops the loop.
        if mid == feasible || mid == infeasible {
            break;
        }
        match feasibility(config, mid, asked, make_backend) {
            Feasibility::Feasible => {
                feasible = mid;
                continue;
            }
            Feasibility::Indeterminate => unknown.push(mid),
            Feasibility::Infeasible => {}
        }
        infeasible = mid;
    }
    feasible
}

/// Generate `n` evenly-spaced sample points across the inclusive range `[lo, hi]`,
/// deterministically. For `n == 1` (or a degenerate `lo == hi`) returns just `lo`.
/// The endpoints are always included so the search probes the range extremes.
fn sample_points(lo: f64, hi: f64, n: usize) -> Vec<f64> {
    if n <= 1 || lo == hi {
        return vec![lo];
    }
    let mut v = Vec::with_capacity(n);
    let step = (hi - lo) / (n as f64 - 1.0);
    for i in 0..n {
        // Compute from the index (not by repeated addition) so float error does not
        // accumulate; clamp the last point exactly to `hi`.
        let x = if i + 1 == n {
            hi
        } else {
            lo + step * (i as f64)
        };
        v.push(x);
    }
    v
}

// ---------------------------------------------------------------------------
// BUILD 5: MATERIAL SELECTION
// ---------------------------------------------------------------------------

/// A constraint a candidate material must satisfy, for [`select_material`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MaterialConstraint {
    /// The design's mass (`volume * density`) must be `<= budget` grams, or alike
    /// ([`is_alike`]): a budget that is exactly the mass is kept. The
    /// HONEST, geometry-grounded constraint: a real measured volume drives it.
    MassBudgetGrams(f64),
    /// A STUBBED minimum-strength proxy: the material's density must be `>= min`
    /// g/cm³. This is explicitly a STUB (a crude "denser ⇒ stronger" proxy standing
    /// in for a yield-strength requirement until CAE feedback exists, per the design
    /// doc) — NOT a real strength model. Kept distinct and clearly labeled so it is
    /// never mistaken for a validated yield check.
    MinDensityGCm3(f64),
}

impl MaterialConstraint {
    /// A short description of the constraint for reports.
    pub fn describe(&self) -> String {
        match self {
            MaterialConstraint::MassBudgetGrams(b) => {
                format!("mass <= {} g", crate::ir::format_value(*b))
            }
            MaterialConstraint::MinDensityGCm3(d) => format!(
                "density >= {} g/cm³ (STUB strength proxy — not a validated yield check)",
                crate::ir::format_value(*d)
            ),
        }
    }
}

/// What [`select_material`] optimizes among the materials that MEET the constraint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MaterialObjective {
    /// Minimize the relative material COST (`mass * cost_factor`).
    MinCost,
    /// Minimize the MASS (grams) — the lightest meeting material.
    MinMass,
}

impl MaterialObjective {
    /// A short name for reports.
    pub fn name(self) -> &'static str {
        match self {
            MaterialObjective::MinCost => "minimum relative cost",
            MaterialObjective::MinMass => "minimum mass",
        }
    }
}

/// The chosen material and the figures that justified the choice.
#[derive(Clone, Debug, PartialEq)]
pub struct MaterialChoice {
    /// The selected material.
    pub material: Material,
    /// The design's mass in grams with this material (`None` if the design has no
    /// measurable volume — only possible for a pure density-proxy constraint with a
    /// non-mass objective, which never reaches here), or where it is known only between two
    /// bounds.
    pub mass_grams: Option<f64>,
    /// Those bounds, in grams.
    pub mass_between: Option<(f64, f64)>,
    /// The relative material cost with this material (`mass * cost_factor`), when there is one
    /// mass.
    pub relative_cost: Option<f64>,
    /// What the mass is of, where the design emits several things or `reference(…)`
    /// geometry.
    pub weighed: Option<String>,
}

/// Why material selection returned no material.
#[derive(Clone, Debug, PartialEq)]
pub enum NoMaterialReason {
    /// No tabulated material meets the constraint.
    NoneMeetsConstraint(String),
    /// The constraint needs a design MASS but the backend could not measure a
    /// volume (the stub backend / a build failure). Mass is never fabricated, so we
    /// report this distinctly rather than pretending a material qualifies.
    VolumeUnavailable,
    /// The design did not compile / build at the fixed geometry.
    BuildFailed(String),
    /// Which material is the best cannot be told: the design's volume is known only between two
    /// bounds, or the kernel could not measure it. Carries why.
    Undecided(String),
}

impl NoMaterialReason {
    /// A human-readable explanation for a report.
    pub fn describe(&self) -> String {
        match self {
            NoMaterialReason::NoneMeetsConstraint(c) => {
                format!("no tabulated material meets the constraint ({c})")
            }
            NoMaterialReason::VolumeUnavailable => {
                "the mass constraint is unavailable: the geometry backend could not measure a \
                 volume (built without OCCT, or a build failure). Mass is never fabricated."
                    .to_string()
            }
            NoMaterialReason::BuildFailed(msg) => {
                format!("the design did not build at the fixed geometry: {msg}")
            }
            NoMaterialReason::Undecided(msg) => format!("INDETERMINATE: {msg}"),
        }
    }
}

/// The outcome of a material selection.
#[derive(Clone, Debug, PartialEq)]
pub enum MaterialOutcome {
    /// A material meeting the constraint was chosen.
    Chosen(MaterialChoice),
    /// No material meets the constraint (or the constraint could not be evaluated).
    None(NoMaterialReason),
}

impl MaterialOutcome {
    /// Whether a material was chosen.
    pub fn is_chosen(&self) -> bool {
        matches!(self, MaterialOutcome::Chosen(_))
    }

    /// The chosen material, if any.
    pub fn choice(&self) -> Option<&MaterialChoice> {
        match self {
            MaterialOutcome::Chosen(c) => Some(c),
            MaterialOutcome::None(_) => None,
        }
    }
}

/// Select the material from [`crate::material::MATERIALS`] that MEETS `constraint`
/// while OPTIMIZING `objective` (minimizing cost or mass), for the FIXED geometry
/// of the (already-built) `source`. Reports the chosen material + the figures, or
/// "no material meets the constraint" with a clear reason.
///
/// Honesty contract:
///  - a [`MaterialConstraint::MassBudgetGrams`] constraint (and the cost/mass
///    objective) both need the design's measured VOLUME; if the backend cannot
///    measure it (the stub, or a build failure), the result is
///    [`NoMaterialReason::VolumeUnavailable`] — never a fabricated qualifying
///    material;
///  - the [`MaterialConstraint::MinDensityGCm3`] strength proxy is explicitly a
///    STUB (a denser-⇒-stronger placeholder), labeled as such everywhere.
///
/// Deterministic: iterates the materials in table order and breaks ties by table
/// order, so the same (source, constraint, objective) always picks the same
/// material.
pub fn select_material(
    input: CompileInput,
    constraint: MaterialConstraint,
    objective: MaterialObjective,
    backend: &mut impl GeometryBackend,
) -> MaterialOutcome {
    // Measure the design's volume ONCE (the geometry is fixed). A mass constraint
    // or a mass/cost objective needs it; a pure density-proxy constraint with a
    // cost/mass objective ALSO reports mass/cost for the human, so we always try.
    let measured = match measure_design_volume(input, &BTreeMap::new(), backend) {
        Ok(v) => Some(v),
        Err(NoVolume::BuildFailed(msg)) => {
            return MaterialOutcome::None(NoMaterialReason::BuildFailed(msg))
        }
        Err(NoVolume::Unmeasured(why)) => {
            return MaterialOutcome::None(NoMaterialReason::Undecided(format!(
                "the volume of the design could not be measured: {why}"
            )))
        }
        Err(NoVolume::Unavailable) => None,
    };
    let volume = measured.as_ref().map(|m| m.solid);
    let weighed = measured.as_ref().and_then(|m| m.weighed.clone());

    // If the constraint or objective needs a mass and there is no volume, we cannot
    // honestly select — report it distinctly.
    let needs_volume = matches!(constraint, MaterialConstraint::MassBudgetGrams(_))
        || matches!(objective, MaterialObjective::MinMass)
        || matches!(objective, MaterialObjective::MinCost);
    if needs_volume && volume.is_none() {
        return MaterialOutcome::None(NoMaterialReason::VolumeUnavailable);
    }

    // Score each material that MEETS the constraint, then pick the best by the
    // objective. Table order is the deterministic tie-break.
    let mut best: Option<(MaterialChoice, f64)> = None;
    // The best one that may meet it: its mass lies on both sides of the budget.
    let mut open: Option<(&Material, Figure, f64)> = None;
    for material in crate::material::MATERIALS {
        let mass = volume.and_then(|v| v.map(|v| material.mass_grams(v)));
        // (a) constraint filter: whether it meets the constraint, and whether it may. (What sparse
        // infill leaves out is not known, so the mass of the solid part refuses nothing.)
        let least = measured
            .as_ref()
            .and_then(|m| material.mass_grams(m.least_made));
        let (meets, may_meet) = match constraint {
            MaterialConstraint::MassBudgetGrams(budget) => {
                let keeps = |mass: f64| mass <= budget || is_alike(mass, budget);
                (
                    mass.is_some_and(|m| keeps(m.high)),
                    least.is_some_and(keeps),
                )
            }
            MaterialConstraint::MinDensityGCm3(min) => {
                let meets = material.density_g_cm3 >= min;
                (meets, meets)
            }
        };
        if !may_meet {
            continue;
        }

        // (b) objective score (lower is better for both MinCost and MinMass). The volume is the
        // same for every material, so any one of it ranks them.
        let score = volume.and_then(|v| match objective {
            MaterialObjective::MinCost => material.relative_cost(v.high),
            MaterialObjective::MinMass => material.mass_grams(v.high),
        });
        // The objective needs a figure we could not compute for this material;
        // skip it rather than ranking it with a fabricated value.
        let (Some(score), Some(mass)) = (score, mass) else {
            continue;
        };

        // Strictly-less wins; an equal score keeps the earlier (table-order)
        // material, the deterministic tie-break.
        if !meets {
            if open.is_none_or(|(_, _, least)| score < least) {
                open = Some((material, mass, score));
            }
        } else if best.as_ref().is_none_or(|(_, least)| score < *least) {
            let (mass_grams, mass_between) = mass.shown();
            let choice = MaterialChoice {
                material: *material,
                mass_grams,
                mass_between,
                relative_cost: mass_grams.map(|m| m * material.cost_factor),
                weighed: weighed.clone(),
            };
            best = Some((choice, score));
        }
    }

    if let Some((material, mass, score)) = open {
        if best.as_ref().is_none_or(|(_, least)| score < *least) {
            let meets = match &best {
                Some((choice, _)) => format!("{} meets it for sure", choice.material.name),
                None => "no other material meets it for sure".to_string(),
            };
            let what = match measured.as_ref().and_then(|m| m.infill) {
                Some(infill) => format!(
                    "the SOLID design would be {}; printed with {} % infill it is lighter, and by \
                     how much is not known",
                    mass.describe("g"),
                    crate::ir::format_value(infill * 100.0),
                ),
                None => format!(
                    "the design would be {}, because what its solids share is known no closer",
                    mass.describe_exactly("g"),
                ),
            };
            return MaterialOutcome::None(NoMaterialReason::Undecided(format!(
                "whether {} meets the constraint ({}) is not known: {what}; {meets}{}",
                material.name,
                constraint.describe(),
                also(&weighed),
            )));
        }
    }
    match best {
        Some((choice, _)) => MaterialOutcome::Chosen(choice),
        None => MaterialOutcome::None(NoMaterialReason::NoneMeetsConstraint(format!(
            "{}{}",
            constraint.describe(),
            also(&weighed)
        ))),
    }
}

/// Why the volume of a design is not known.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum NoVolume {
    /// The design did not compile / build (carries a message).
    BuildFailed(String),
    /// The backend could not measure the volume (the stub).
    Unavailable,
    /// The kernel measures volumes, but not this one (carries why).
    Unmeasured(String),
}

/// What a design emits holds (mm³), a place in several solids of one part once, as the `volume`
/// obligation has it ([`crate::discharge::part_volume`]).
struct DesignVolume {
    /// Where every part is solid.
    solid: Figure,
    /// As it is made, at least: what is printed with sparse infill holds something, but nobody knows
    /// how much.
    least_made: f64,
    /// The least infill, where one is sparse.
    infill: Option<f64>,
    /// What was weighed, where the design emits several things or `reference(…)`
    /// geometry.
    weighed: Option<String>,
}

/// Compile + lower `input` with `overrides` and measure its volume ([`Emitted::volume`]).
/// Distinguishes a BUILD failure (the design is wrong) from an UNAVAILABLE measurement (the backend
/// has no kernel) so the caller can report each honestly.
fn measure_design_volume(
    input: CompileInput,
    overrides: &BTreeMap<String, Quantity>,
    backend: &mut impl GeometryBackend,
) -> Result<DesignVolume, NoVolume> {
    let result = input.compile_with_overrides(overrides);
    if !result.accepted() {
        let msg = result
            .diagnostics
            .iter()
            .find(|d| d.severity == crate::diag::Severity::Error)
            .map(|d| d.message.clone())
            .unwrap_or_else(|| "the source was rejected".to_string());
        return Err(NoVolume::BuildFailed(msg));
    }
    let Some(emitted) = Emitted::of(&result) else {
        return Err(NoVolume::BuildFailed(
            "the source produced no IR to build".to_string(),
        ));
    };
    emitted.volume(backend)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{GeometryBackend, GeometryError, GeometryResult, Handle, StubBackend};

    // -- Scriptable fake backends -----------------------------------------
    //
    // The optimizer is generic over a GeometryBackend; the StubBackend's
    // distance/common_volume/volume all error (no kernel), which is itself a
    // tested path (the mass objective is then unavailable / feasibility is
    // indeterminate). To exercise the SEARCH and material-selection logic
    // deterministically WITHOUT OCCT, we wrap a StubBackend (so lowering and handle
    // bookkeeping behave exactly as the real path) and override the measurement
    // primitives: the [`ScriptBackend`] returns a FIXED volume (the bushing geometry
    // is fixed in the material tests), and the [`WallBackend`] computes a
    // `clearance`-style distance from the recorded wall thickness so a min-clearance
    // obligation has a real, monotone feasibility boundary. The OCCT-measured
    // optimize tests (real kernel) live in datum-occt.

    /// A backend that returns a FIXED scripted volume (for the material-selection
    /// tests over a fixed geometry). Its other measurements stay unmeasurable, so a
    /// mass/cost objective is driven solely by the scripted volume.
    struct ScriptBackend {
        inner: StubBackend,
        /// The fixed volume `volume()` returns (mm³), and how far it may be off.
        volume: f64,
        error: f64,
    }

    impl ScriptBackend {
        fn with_volume(volume: f64) -> Self {
            ScriptBackend {
                inner: StubBackend::new(),
                volume,
                error: 0.0,
            }
        }
    }

    impl GeometryBackend for ScriptBackend {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.common_volume(a, b)
        }
        fn volume(&mut self, _h: Handle) -> GeometryResult<f64> {
            Ok(self.volume)
        }
        fn volume_error(&mut self, _h: Handle) -> GeometryResult<f64> {
            Ok(self.error)
        }
        fn volume_overlaps(
            &mut self,
            _h: Handle,
        ) -> GeometryResult<Vec<crate::geom::SolidOverlap>> {
            Ok(Vec::new())
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    /// A backend whose `distance` is computed from the bushing's WALL THICKNESS:
    /// for a tube of `outer_d` over a fixed bore, a bigger `outer_d` is a thicker
    /// wall, so we model a monotone "clearance"-style measurement that PASSES once
    /// the wall is thick enough. This gives the optimizer a real boundary to find,
    /// deterministically and without OCCT.
    ///
    /// We derive the measurement from the recorded cylinder nodes in the stub graph:
    /// the wall half-thickness is `(outer_d - bore_d) / 2`. The fixture program
    /// below makes the obligation `clearance(a, b) >= 1.0mm` discharge against this.
    struct WallBackend {
        inner: StubBackend,
    }

    impl WallBackend {
        fn new() -> Self {
            WallBackend {
                inner: StubBackend::new(),
            }
        }

        /// The wall half-thickness implied by the largest and smallest cylinder
        /// diameters recorded so far: `(max_d - min_d) / 2`. For the bushing fixture
        /// the recorded cylinders are the outer blank (`outer_d`) and the bore cutter
        /// (`bore_d`), so this is exactly the radial wall thickness.
        fn wall_thickness(&self) -> Option<f64> {
            let mut min_d = f64::INFINITY;
            let mut max_d = f64::NEG_INFINITY;
            for node in self.inner.nodes() {
                if let crate::geom::StubNode::Cylinder { diameter, .. } = node {
                    min_d = min_d.min(*diameter);
                    max_d = max_d.max(*diameter);
                }
            }
            if min_d.is_finite() && max_d.is_finite() && max_d >= min_d {
                Some((max_d - min_d) / 2.0)
            } else {
                None
            }
        }
    }

    impl GeometryBackend for WallBackend {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            // The "clearance" the obligation measures is the wall thickness: a
            // thicker wall is a larger clearance. Monotone in `outer_d`.
            self.wall_thickness()
                .ok_or_else(|| GeometryError::new("wall backend: no cylinders to measure"))
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            Err(GeometryError::new("wall backend: no common_volume"))
        }
        fn volume(&mut self, _h: Handle) -> GeometryResult<f64> {
            Err(GeometryError::new("wall backend: no volume"))
        }
        fn bounding_extent(
            &mut self,
            _h: Handle,
            _dx: f64,
            _dy: f64,
            _dz: f64,
        ) -> GeometryResult<f64> {
            Err(GeometryError::new("wall backend: no bounding_extent"))
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    /// A bushing fixture with a clearance obligation that PASSES once the wall is
    /// thick enough. The obligation `clearance(a, b) >= threshold` is discharged by
    /// the [`WallBackend`], whose `distance` IS the wall thickness — so feasibility
    /// is monotone in `outer_d`: thin wall fails, thick wall passes.
    ///
    /// Two coaxial seats are unioned so the discharge engine has two distinct parts
    /// (`a`, `b`) to reference. Each seat is `cylinder(outer_d) − bore`, so the
    /// recorded cylinders are `outer_d` (blank) and a fixed bore — the WallBackend
    /// reads exactly those.
    fn wall_fixture(threshold_mm: f64) -> String {
        // v2: the v1 top-level `param outer_d` is now a `part` ARGUMENT (with a
        // default); `fn main` sets the build process and emits `part(outer_d: ...)`.
        // The optimizer's `--var outer_d` overrides that emitted argument each probe.
        format!(
            r#"
            struct Seat {{ d: Length, fit: FitClass }}

            fn main() {{
                process fdm;
                emit part(outer_d: 10.0mm);
            }}

            fn seat(outer: Length) -> Solid {{
                let axis: Axis = datum_z();
                let blank = cylinder(outer, 6.0mm, axis);
                let body  = bore_hole(blank, 4.0mm, axis);
                provide(body.inner, Seat {{ d: 4.0mm, fit: H7 }});
                return body;
            }}

            fn part(outer_d: Length = 10.0mm) -> Solid {{
                let a = seat(outer_d);
                let b = seat(outer_d);
                obligation(clearance(a, b) >= {threshold_mm}mm, fdm);
                return union(a, b);
            }}
            "#
        )
    }

    /// A fixed-geometry bushing (no obligations) for the material-selection tests.
    /// v2: `fn main` emits the deliverable; the geometry is fixed, so the picker
    /// measures the same volume every run.
    fn material_fixture() -> &'static str {
        r#"
            fn main() {
                process fdm;
                emit bushing();
            }
            fn bushing() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(12.0mm, 10.0mm, axis);
                let body  = bore_hole(blank, 6.0mm, axis);
                return body;
            }
        "#
    }

    // -- BUILD 1: param override (via the optimizer's oracle) --------------

    #[test]
    fn override_a_nonexistent_param_is_a_clean_infeasible_not_a_panic() {
        // An override naming a param the program does not declare is a clean compile
        // error => infeasible (never a panic), exercised through the oracle.
        let src = wall_fixture(1.0);
        let config = OptimizeConfig::new(
            &src,
            "does_not_exist",
            1.0,
            10.0,
            Objective::minimize_param(),
        );
        let mut make = WallBackend::new;
        // Any probe is infeasible (the override does not name a real param).
        assert_eq!(
            feasibility_at(&config, 5.0, &mut make),
            Feasibility::Infeasible
        );
    }

    #[test]
    fn override_with_a_wrong_dimension_is_a_clean_infeasible() {
        // `outer_d` is a Length; overriding it with an Angle is a dimension error
        // (a clean compile rejection => infeasible), never a panic.
        let src = wall_fixture(1.0);
        let config = OptimizeConfig::new(&src, "outer_d", 1.0, 10.0, Objective::minimize_param())
            .with_dimension(Dimension::Angle);
        let mut make = WallBackend::new;
        assert_eq!(
            feasibility_at(&config, 5.0, &mut make),
            Feasibility::Infeasible
        );
    }

    #[test]
    fn override_changes_the_compiled_geometry() {
        // Overriding `outer_d` re-derives the geometry: the recorded outer-blank
        // cylinder diameter equals the override, proving the override reaches eval.
        use crate::geom::StubNode;
        let src = wall_fixture(1.0);
        let mut overrides = BTreeMap::new();
        overrides.insert("outer_d".to_string(), Quantity::mm(7.0));
        let result = crate::pipeline::compile_with_overrides(&src, &overrides);
        assert!(
            result.accepted(),
            "override compiles: {:?}",
            result.diagnostics
        );
        let design = result.design.expect("IR");
        let mut b = StubBackend::new();
        crate::geom::lower(&design, &mut b).expect("lowers");
        let has_7mm = b.nodes().iter().any(
            |n| matches!(n, StubNode::Cylinder { diameter, .. } if (*diameter - 7.0).abs() < 1e-9),
        );
        assert!(
            has_7mm,
            "the overridden outer_d (7mm) should appear as a cylinder"
        );
    }

    // -- BUILD 4: the optimizer search ------------------------------------

    #[test]
    fn finds_the_thinnest_feasible_wall_at_the_boundary() {
        // The fixture has TWO feasibility constraints on the wall = (outer_d - 4)/2:
        //   - the obligation `clearance(a, b) >= 1.0mm` (wall >= 1.0 => outer_d >= 6.0);
        //   - the DFM min-wall rule: fdm needs a 1.2mm wall (`process fdm`), so
        //     wall >= 1.2 => outer_d >= 6.4mm, rejected at COMPILE time below that.
        // The DFM rule is the STRICTER (buildability) boundary, so the thinnest
        // MANUFACTURABLE wall is outer_d = 6.4mm (wall = 1.2mm, exactly fdm's
        // minimum — `>=` passes). Minimizing outer_d over [4, 12] lands at ~6.4mm;
        // anything thinner fails DFM (a too-thin wall is not just unmeasured — it is
        // a hard compile rejection).
        let src = wall_fixture(1.0);
        let config = OptimizeConfig::new(&src, "outer_d", 4.0, 12.0, Objective::minimize_param());
        let mut make = WallBackend::new;
        let outcome = optimize(&config, &mut make);
        let p = outcome.point().expect("a feasible optimum");
        // The buildability boundary is outer_d = 6.4 (a 1.2mm fdm-min wall). The
        // optimum is close to it.
        assert!(
            (p.value - 6.4).abs() < 0.05,
            "thinnest manufacturable outer_d should be ~6.4mm (fdm min-wall), got {}",
            p.value
        );
        assert_eq!(p.feasibility, Feasibility::Feasible);
        // The returned optimum is FEASIBLE; a value just below it is NOT (it fails
        // the DFM min-wall check, an Infeasible compile rejection).
        assert!(feasibility_at(&config, p.value, &mut make).is_feasible_for_search());
        assert!(
            !feasibility_at(&config, p.value - 0.2, &mut make).is_feasible_for_search(),
            "a value 0.2mm below the optimum must be infeasible (too thin to manufacture)"
        );
    }

    #[test]
    fn the_returned_optimum_is_never_infeasible() {
        // Re-confirm: whatever the optimizer returns, the oracle agrees it is
        // feasible. The dangerous direction (shipping an infeasible point) must
        // never happen.
        let src = wall_fixture(1.0);
        let config = OptimizeConfig::new(&src, "outer_d", 4.0, 12.0, Objective::minimize_param());
        let mut make = WallBackend::new;
        let outcome = optimize(&config, &mut make);
        let p = outcome.point().expect("a feasible optimum");
        assert_eq!(
            feasibility_at(&config, p.value, &mut make),
            Feasibility::Feasible
        );
    }

    #[test]
    fn an_infeasible_everywhere_range_reports_no_solution_never_a_false_feasible() {
        // Require an impossibly-thick wall: clearance >= 100mm, which (outer_d - 4)/2
        // cannot reach over [4, 12]. The optimizer must report NO feasible value —
        // never a false feasible.
        let src = wall_fixture(100.0);
        let config = OptimizeConfig::new(&src, "outer_d", 4.0, 12.0, Objective::minimize_param());
        let mut make = WallBackend::new;
        let outcome = optimize(&config, &mut make);
        assert!(
            !outcome.is_found(),
            "an impossible constraint must yield no solution"
        );
        match outcome {
            OptimizeOutcome::NoFeasible(NoFeasibleReason::NoneInRange { any_indeterminate }) => {
                // Every probe was a confident FAIL (not indeterminate): the wall
                // backend measures a real value, so the verdict is "violated", not
                // "unknown".
                assert!(
                    !any_indeterminate,
                    "the failures are confident, not indeterminate"
                );
            }
            other => panic!("expected NoneInRange, got {other:?}"),
        }
    }

    #[test]
    fn maximize_param_finds_the_largest_feasible_value() {
        // Flip the constraint sense by maximizing: with clearance >= 1.0 feasible
        // for outer_d >= 6, the LARGEST feasible value over [4, 12] is the ceiling,
        // 12.0mm (feasibility increases toward hi, so the whole [6, 12] is feasible).
        let src = wall_fixture(1.0);
        let config = OptimizeConfig::new(&src, "outer_d", 4.0, 12.0, Objective::maximize_param());
        let mut make = WallBackend::new;
        let outcome = optimize(&config, &mut make);
        let p = outcome.point().expect("a feasible optimum");
        assert!(
            (p.value - 12.0).abs() < 1e-9,
            "largest feasible should be hi=12, got {}",
            p.value
        );
    }

    #[test]
    fn a_typoed_var_is_an_invalid_config_not_no_feasible_in_range() {
        // `--var outer_dd` (a typo for `outer_d`) names NO argument of `main`'s
        // emitted call. The optimizer must report a CONFIG error naming the bad
        // variable — NOT the misleading "every candidate FAILED an obligation".
        let src = wall_fixture(1.0);
        let config = OptimizeConfig::new(&src, "outer_dd", 4.0, 12.0, Objective::minimize_param());
        let mut make = WallBackend::new;
        match optimize(&config, &mut make) {
            OptimizeOutcome::NoFeasible(NoFeasibleReason::InvalidConfig(msg)) => {
                assert!(
                    msg.contains("outer_dd") && msg.contains("names no argument"),
                    "expected a typo'd-var config error, got: {msg}"
                );
            }
            other => panic!("expected an InvalidConfig for a typo'd var, got {other:?}"),
        }
    }

    #[test]
    fn invalid_range_lo_above_hi_is_a_clean_invalid_config() {
        let src = wall_fixture(1.0);
        let config = OptimizeConfig::new(&src, "outer_d", 12.0, 4.0, Objective::minimize_param());
        let mut make = WallBackend::new;
        match optimize(&config, &mut make) {
            OptimizeOutcome::NoFeasible(NoFeasibleReason::InvalidConfig(_)) => {}
            other => panic!("expected InvalidConfig, got {other:?}"),
        }
    }

    // -- stub backend => feasibility is INDETERMINATE, never fabricated ----

    #[test]
    fn stub_backend_makes_feasibility_indeterminate_not_a_silent_feasible() {
        // With the dependency-free StubBackend (no kernel), the clearance
        // measurement is a backend error => every obligation is indeterminate =>
        // feasibility is INDETERMINATE (treated conservatively as not feasible for
        // the search), NEVER a fabricated feasible point.
        let src = wall_fixture(1.0);
        let config = OptimizeConfig::new(&src, "outer_d", 4.0, 12.0, Objective::minimize_param());
        let mut make = StubBackend::new;
        assert_eq!(
            feasibility_at(&config, 8.0, &mut make),
            Feasibility::Indeterminate
        );
        // The whole search then reports NO feasible value, with any_indeterminate
        // set (the answer is "unknown", not "violated").
        let outcome = optimize(&config, &mut make);
        match outcome {
            OptimizeOutcome::NoFeasible(NoFeasibleReason::NoneInRange { any_indeterminate }) => {
                assert!(any_indeterminate, "the stub yields unknown, not violated");
            }
            other => panic!("expected NoneInRange (indeterminate), got {other:?}"),
        }
    }

    #[test]
    fn mass_objective_is_unavailable_on_a_backend_without_volume() {
        // A mass objective needs a real `volume`. A feasible design whose backend
        // cannot measure volume (the WallBackend errors on volume) reports the mass
        // optimum UNAVAILABLE — never a fabricated mass.
        let src = wall_fixture(1.0);
        let pla = *crate::material::material_by_name("PLA").unwrap();
        let config = OptimizeConfig::new(&src, "outer_d", 4.0, 12.0, Objective::minimize_mass(pla));
        let mut make = WallBackend::new;
        let outcome = optimize(&config, &mut make);
        // Feasible points exist (the wall obligation passes for outer_d >= 6), but
        // the mass cannot be measured => no MASS optimum, reported distinctly.
        match outcome {
            OptimizeOutcome::NoFeasible(NoFeasibleReason::InvalidConfig(msg)) => {
                assert!(msg.contains("mass objective is unavailable"));
            }
            other => panic!("expected an unavailable-mass InvalidConfig, got {other:?}"),
        }
    }

    #[test]
    fn no_obligations_means_any_compiling_override_is_feasible() {
        // A design with no obligations: an override that compiles and can be built is
        // feasible (nothing can be violated). The bushing example has no obligation.
        let src = r#"
            fn main() {
                process fdm;
                emit bushing(outer_d: 20.0mm, bore_d: 8.0mm, height: 12.0mm);
            }
            fn bushing(outer_d: Length = 20.0mm, bore_d: Length = 8.0mm, height: Length = 12.0mm) -> Solid {
                require(bore_d < outer_d);
                let axis: Axis = datum_z();
                let blank = cylinder(outer_d, height, axis);
                let body  = bore_hole(blank, bore_d, axis);
                return body;
            }
        "#;
        let config = OptimizeConfig::new(src, "outer_d", 10.0, 30.0, Objective::minimize_param());
        let mut make = StubBackend::new;
        // outer_d = 20 (> bore_d = 8) compiles and has no obligation => feasible.
        assert_eq!(
            feasibility_at(&config, 20.0, &mut make),
            Feasibility::Feasible
        );
        // outer_d = 5 violates `require(bore_d < outer_d)` (5 < 8) => infeasible
        // (a static rejection), never a panic.
        assert_eq!(
            feasibility_at(&config, 5.0, &mut make),
            Feasibility::Infeasible
        );
    }

    #[test]
    fn the_search_is_deterministic() {
        // The same inputs always yield the same optimum (no HashMap in the path).
        let src = wall_fixture(1.0);
        let config = OptimizeConfig::new(&src, "outer_d", 4.0, 12.0, Objective::minimize_param());
        let mut make1 = WallBackend::new;
        let o1 = optimize(&config, &mut make1);
        let mut make2 = WallBackend::new;
        let o2 = optimize(&config, &mut make2);
        assert_eq!(o1, o2, "the optimizer must be reproducible");
    }

    // -- BUILD 5: material selection --------------------------------------

    #[test]
    fn material_selection_picks_the_cheapest_meeting_a_mass_budget() {
        // A fixed bushing geometry with a scripted volume of 1000 mm³ (= 1 cm³).
        // Masses: ABS 1.04 g, PLA 1.24 g, Al 2.70 g, Steel 7.85 g. With a 3 g mass
        // budget, ABS/PLA/Al qualify (steel is 7.85 > 3). Minimizing relative COST
        // (mass * cost_factor): ABS 1.04*1=1.04, PLA 1.24*1=1.24, Al 2.70*6=16.2 —
        // so ABS wins.
        let src = material_fixture();
        let mut b = ScriptBackend::with_volume(1000.0);
        let outcome = select_material(
            CompileInput::Source(src),
            MaterialConstraint::MassBudgetGrams(3.0),
            MaterialObjective::MinCost,
            &mut b,
        );
        let choice = outcome.choice().expect("a material meets the 3g budget");
        assert_eq!(
            choice.material.name, "ABS",
            "cheapest meeting the budget is ABS"
        );
        // Its mass is ~1.04 g (1 cm³ * 1.04 g/cm³).
        assert!((choice.mass_grams.unwrap() - 1.04).abs() < 1e-9);
    }

    #[test]
    fn material_selection_min_mass_picks_the_lightest_meeting_material() {
        // Same geometry/volume; minimize MASS with a generous budget. The lightest
        // material overall is ABS (1.04 g/cm³).
        let src = material_fixture();
        let mut b = ScriptBackend::with_volume(1000.0);
        let outcome = select_material(
            CompileInput::Source(src),
            MaterialConstraint::MassBudgetGrams(100.0),
            MaterialObjective::MinMass,
            &mut b,
        );
        assert_eq!(outcome.choice().unwrap().material.name, "ABS");
    }

    #[test]
    fn material_selection_reports_no_material_when_none_meets_the_budget() {
        // A 0.5 g budget on a 1 cm³ part that is printed solid: even the lightest (ABS, 1.04 g)
        // exceeds it. (With sparse infill that is open, below.)
        let src = material_fixture().replace("process fdm;", "process fdm { infill: 1.0 };");
        let mut b = ScriptBackend::with_volume(1000.0);
        let outcome = select_material(
            CompileInput::Source(&src),
            MaterialConstraint::MassBudgetGrams(0.5),
            MaterialObjective::MinMass,
            &mut b,
        );
        match outcome {
            MaterialOutcome::None(NoMaterialReason::NoneMeetsConstraint(_)) => {}
            other => panic!("expected NoneMeetsConstraint, got {other:?}"),
        }
    }

    // Value: protects=the mass of the solid part refuses no budget where the part is printed with sparse
    // infill, as in a `mass` obligation (issue #69); what is not printed so counts whole, and a budget
    // the solid part keeps is kept; fails_when=a budget below the solid mass is refused outright, or a
    // material is chosen that may be too heavy; why_new=the other parts are solid; seam=
    // select_material, part_volume; no_claim=how much a printed part weighs
    #[test]
    fn a_budget_below_the_solid_mass_of_a_sparse_print_is_open() {
        // Each cube holds 1 cm³, 1.04 g of the lightest material; `b` is printed solid.
        let sparse = "process fdm { infill: 0.2 }; let a = box(10mm, 10mm, 10mm);";
        let one = format!("fn main() {{ {sparse} emit a; }}");
        let two = format!(
            "fn main() {{ {sparse} let b = move(box(10mm, 10mm, 10mm), 20mm, 0mm, 0mm);
             b.process = fdm {{ infill: 1.0 }}; emit assembly(a, b); }}"
        );
        let select = |source: &str, budget: f64| {
            select_material(
                CompileInput::Source(source),
                MaterialConstraint::MassBudgetGrams(budget),
                MaterialObjective::MinCost,
                &mut ScriptBackend::with_volume(1000.0),
            )
        };
        for (source, budget) in [(&one, 1.0), (&two, 2.0)] {
            match select(source, budget) {
                MaterialOutcome::None(NoMaterialReason::Undecided(why)) => assert!(
                    why.contains("ABS") && why.contains("20 % infill") && why.contains("SOLID"),
                    "{why}"
                ),
                other => panic!("{budget}: {other:?}"),
            }
        }
        for (source, budget) in [(&one, 1.1), (&two, 2.1)] {
            let chosen = select(source, budget);
            assert_eq!(chosen.choice().unwrap().material.name, "ABS");
        }
        assert!(matches!(
            select(&two, 1.0),
            MaterialOutcome::None(NoMaterialReason::NoneMeetsConstraint(_))
        ));
    }

    // Value: protects=a budget is held against a mass as an `==` on a mass is: one that is the mass to a
    // millionth is kept, whatever the kernel's own error in it, and one that is less is not; fails_when=
    // rounding refuses a budget of exactly the mass (issue #100), or the error of a measurement decides
    // about a budget; why_new=the budgets above are far from the mass; seam=is_alike; no_claim=-
    #[test]
    fn a_budget_that_is_exactly_the_mass_is_kept() {
        let solid = material_fixture().replace("process fdm;", "process fdm { infill: 1.0 };");
        for volume in [0.37, 1000.0, 1234.5678, 3.1e7] {
            for error in [0.0, 5e-7 * volume, 1e-6 * volume] {
                for (share, kept) in [
                    (1.0 + 1e-3, true),
                    (1.0, true),
                    (1.0 - 9e-7, true),
                    (1.0 - 1.1e-6, false),
                    (1.0 - 1e-3, false),
                ] {
                    // The mass of the lightest material, ABS.
                    let budget = 1.04 * volume / 1000.0 * share;
                    let mut backend = ScriptBackend::with_volume(volume);
                    backend.error = error;
                    let outcome = select_material(
                        CompileInput::Source(&solid),
                        MaterialConstraint::MassBudgetGrams(budget),
                        MaterialObjective::MinCost,
                        &mut backend,
                    );
                    let chosen = outcome.choice().map(|c| c.material.name);
                    assert_eq!(chosen, kept.then_some("ABS"), "{volume} {error} {share}");
                }
            }
        }
    }

    #[test]
    fn material_selection_min_density_strength_proxy_meets_with_a_dense_material() {
        // The STUB strength proxy: require density >= 2.0 g/cm³. Only Al (2.70) and
        // Steel (7.85) qualify. Minimizing mass among them (volume 1000 mm³): Al
        // 2.70 g < Steel 7.85 g => Al wins.
        let src = material_fixture();
        let mut b = ScriptBackend::with_volume(1000.0);
        let outcome = select_material(
            CompileInput::Source(src),
            MaterialConstraint::MinDensityGCm3(2.0),
            MaterialObjective::MinMass,
            &mut b,
        );
        assert_eq!(outcome.choice().unwrap().material.name, "Aluminium 6061");
    }

    #[test]
    fn material_selection_min_density_between_pla_and_petg_picks_petg() {
        // W2 review: the stub density proxy is process-blind; since W2 a minimum of
        // 1.25 g/cm³ admits PETG (1.27), the lightest and cheapest that qualifies —
        // before W2 only the metals did. Pinned so the change stays deliberate.
        let src = material_fixture();
        for objective in [MaterialObjective::MinMass, MaterialObjective::MinCost] {
            let mut b = ScriptBackend::with_volume(1000.0);
            let outcome = select_material(
                CompileInput::Source(src),
                MaterialConstraint::MinDensityGCm3(1.25),
                objective,
                &mut b,
            );
            assert_eq!(
                outcome.choice().unwrap().material.name,
                "PETG",
                "{objective:?}"
            );
        }
    }

    #[test]
    fn material_selection_volume_unavailable_is_not_a_fabricated_choice() {
        // With the stub backend (no volume measurement), a mass-budget constraint
        // cannot be evaluated: report VOLUME UNAVAILABLE, never a fabricated
        // qualifying material.
        let src = material_fixture();
        let mut b = StubBackend::new();
        let outcome = select_material(
            CompileInput::Source(src),
            MaterialConstraint::MassBudgetGrams(3.0),
            MaterialObjective::MinCost,
            &mut b,
        );
        match outcome {
            MaterialOutcome::None(NoMaterialReason::VolumeUnavailable) => {}
            other => panic!("expected VolumeUnavailable, got {other:?}"),
        }
    }

    #[test]
    fn material_selection_is_deterministic_with_table_order_tie_break() {
        // Two runs pick the same material; ties break by table order.
        let src = material_fixture();
        let mut b1 = ScriptBackend::with_volume(1000.0);
        let o1 = select_material(
            CompileInput::Source(src),
            MaterialConstraint::MassBudgetGrams(50.0),
            MaterialObjective::MinCost,
            &mut b1,
        );
        let mut b2 = ScriptBackend::with_volume(1000.0);
        let o2 = select_material(
            CompileInput::Source(src),
            MaterialConstraint::MassBudgetGrams(50.0),
            MaterialObjective::MinCost,
            &mut b2,
        );
        assert_eq!(o1, o2);
    }

    // -- sample-point determinism -----------------------------------------

    #[test]
    fn sample_points_are_evenly_spaced_and_include_endpoints() {
        let pts = sample_points(0.0, 10.0, 11);
        assert_eq!(pts.len(), 11);
        assert_eq!(pts[0], 0.0);
        assert_eq!(pts[10], 10.0);
        // Evenly spaced by 1.0.
        for (i, p) in pts.iter().enumerate() {
            assert!(
                (p - i as f64).abs() < 1e-9,
                "point {i} should be {i}, got {p}"
            );
        }
        // A degenerate range yields a single point.
        assert_eq!(sample_points(5.0, 5.0, 16), vec![5.0]);
    }
}
