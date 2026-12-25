//! The obligation discharge engine — Milestone 2's detail checkers.
//!
//! Milestone 0 GENERATES obligations (deferred to post-build) but cannot check
//! them: an obligation like `clearance(g1, g2) >= 0.2mm` is a claim about REAL
//! geometry, and M0 has none. Milestone 1 wired a real b-rep kernel behind the
//! kernel-agnostic [`crate::geom::GeometryBackend`] trait. This module closes the
//! coverage loop: it BUILDS the geometry, MEASURES it, and discharges each
//! deferred obligation against the measurement.
//!
//! ## The result lattice
//!
//! Each obligation discharges to exactly one [`Status`]:
//!
//!  - [`Status::Pass`] — the measurement satisfies the predicate, comfortably
//!    (outside the near-boundary band).
//!  - [`Status::Fail`] — the measurement violates the predicate, comfortably. A
//!    HARD fail: the CLI exits nonzero.
//!  - [`Status::Indeterminate`] — we could not deliver a confident pass/fail. A
//!    SOFT fail: it blocks a *clean* pass and is reported distinctly, but it is
//!    not the same as a hard `Fail`. Indeterminate covers three cases, none of
//!    which may EVER be reported as a silent pass:
//!      1. an UNSUPPORTED predicate (one with no structured form, e.g. a
//!         min-wall obligation, which is out of M2 scope);
//!      2. a NEAR-BOUNDARY measurement — within a small epsilon of the threshold.
//!         OCCT geometry is not guaranteed bit-reproducible across platforms (the
//!         design doc's determinism caveat), so a measurement that lands on the
//!         knife-edge cannot be called pass or fail with confidence;
//!      3. a BACKEND ERROR — the kernel could not measure (e.g. the dependency-free
//!         [`crate::geom::StubBackend`], or a genuine OCCT failure).
//!
//! ## Determinism
//!
//! Obligations discharge in IR (source) order — [`Design::obligations`] is a
//! `Vec`, never a `HashMap` — so a [`DischargeReport`] is reproducible. Measured
//! values are NOT bit-reproducible across kernels/platforms, so the engine
//! compares against a tolerance band (the near-boundary epsilon) and reports the
//! measured value for the human, but never asserts bit-exact equality.
//!
//! ## Kernel-agnostic
//!
//! The engine is generic over any [`GeometryBackend`]. With the real OCCT backend
//! it measures real geometry; with the [`crate::geom::StubBackend`] (no OCCT)
//! every measurement is a backend error, so every measurable obligation is
//! `Indeterminate` — exercising the soft-fail path without a kernel. `datum-core`
//! therefore builds and tests this engine with NO OCCT dependency.

use crate::diag::Diagnostic;
use crate::fem_run::{FemCaseRun, FemRunOptions, FemRunOutcome};
use crate::geom::{
    lower_with_placements, lower_with_placements_with_warnings, placement_of, FemBound,
    FemIndeterminate, FemInvalid, FemOutcome, FemRegionKind, FemReport, FemStressMode,
    GeometryBackend, GeometryError, GeometryResult, Handle, Placements, SolidOverlap,
};
use crate::ir::{CompareOp, Design, FemCaseId, Metric, Obligation, ObligationPredicate, ShapeId};
use crate::span::Span;
use crate::spring::SpringSiteId;
use crate::units::approx_eq;

/// The near-boundary half-band, in canonical base units (mm for a distance, mm³
/// for a volume). A measurement within this much of the threshold is
/// [`Status::Indeterminate`] rather than a confident pass/fail, because OCCT
/// geometry is not bit-reproducible across platforms (the determinism caveat): a
/// knife-edge result could flip with float noise, so we refuse to call it.
///
/// Chosen well above float round-off (`DEFAULT_EPSILON` is `1e-6`) but far below
/// any engineering-meaningful clearance, so a genuinely-satisfied or
/// genuinely-violated obligation is still decided confidently.
pub const NEAR_BOUNDARY_EPSILON: f64 = 1e-4;

/// The lattice of an obligation's discharge outcome. See the module docs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// The predicate is satisfied, comfortably (outside the near-boundary band).
    Pass,
    /// The predicate is violated, comfortably. A HARD fail (nonzero exit).
    Fail,
    /// Neither a confident pass nor fail: an unsupported predicate, a
    /// near-boundary measurement, or a backend error. A SOFT fail — it blocks a
    /// clean pass but is reported distinctly from [`Status::Fail`].
    Indeterminate,
}

impl Status {
    /// The uppercase tag used in reports (`PASS` / `FAIL` / `INDETERMINATE`).
    pub fn tag(self) -> &'static str {
        match self {
            Status::Pass => "PASS",
            Status::Fail => "FAIL",
            Status::Indeterminate => "INDETERMINATE",
        }
    }

    /// Whether this status is a HARD failure (a confident violation). Only
    /// [`Status::Fail`] is hard; [`Status::Indeterminate`] is a soft fail.
    pub fn is_hard_fail(self) -> bool {
        matches!(self, Status::Fail)
    }
}

/// The discharge outcome for a single obligation. Carries the measured value (when
/// one was obtained), the threshold it was compared against, and the source span
/// so the CLI can render an ariadne caret.
#[derive(Clone, Debug, PartialEq)]
pub struct ObligationResult {
    /// The result lattice value.
    pub status: Status,
    /// The obligation's human-readable predicate (e.g. `clearance(g1, g2) >= 0.2mm`).
    pub description: String,
    /// The target this obligation was checked against (e.g. `fdm`).
    pub target: String,
    /// The measured value in the metric's canonical unit, when a measurement was
    /// obtained. Where only a range is known, the end of it nearer to the threshold if that decides.
    /// `None` for an unsupported predicate, a backend error or a range that does not decide. (On a
    /// part with sparse infill, a claim that is INDETERMINATE for its infill still has it, of the
    /// solid part.)
    pub measured: Option<f64>,
    /// The threshold the measurement was compared against (canonical units),
    /// when the predicate had a structured form. `None` for an unsupported
    /// predicate.
    pub threshold: Option<f64>,
    /// The metric measured, when the predicate was structured.
    pub metric: Option<Metric>,
    /// A human-readable detail line explaining the verdict (e.g.
    /// "measured clearance 0mm < required 0.2mm").
    pub detail: String,
    /// The source span of the predicate (for a localized caret) — for a defective FEM
    /// load case, the region or `load_case(...)` call to fix.
    pub span: Span,
    /// The specific diagnostic code of this result, when it has one beyond the generic
    /// `D0001` / `D0002` / `D0003`: the FEM codes (W4b) — `E08xx` for a defective load
    /// case (a [`Status::Fail`]), `W08xx` for an unmeasurable / not-run FEM obligation
    /// (a [`Status::Indeterminate`]). `None` for every geometric obligation.
    pub code: Option<&'static str>,
}

/// The full discharge report over a design's obligations, in IR (source) order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DischargeReport {
    /// Per-obligation results, in the order obligations appear in the IR.
    pub results: Vec<ObligationResult>,
    /// NON-FATAL warnings raised while building the geometry the obligations were
    /// measured on (W0491 — a `cut_opt` whose tool removed nothing), in lowering
    /// order. They never change any obligation's status.
    pub warnings: Vec<crate::diag::Diagnostic>,
    /// Informational notes of the FEM runs (W4b): a result that could not be stored in
    /// the result cache (`case: why`). They never change any obligation's status.
    pub notes: Vec<String>,
    /// Why an emitted deliverable could not be built, one error for each. The design is not
    /// verified then, whatever its obligations say of the other deliverables.
    pub unbuilt: Vec<Diagnostic>,
}

impl DischargeOptions {
    /// Measured on the emitted deliverables with these root shapes (a bought part has none).
    pub fn on_emitted(roots: Vec<ShapeId>) -> Self {
        DischargeOptions {
            nothing_made: roots.is_empty(),
            roots,
            ..DischargeOptions::default()
        }
    }
}

impl DischargeReport {
    /// How many obligations passed confidently.
    pub fn passed(&self) -> usize {
        self.count(Status::Pass)
    }

    /// How many obligations HARD-failed (confident violations).
    pub fn failed(&self) -> usize {
        self.count(Status::Fail)
    }

    /// How many obligations were indeterminate (soft fails).
    pub fn indeterminate(&self) -> usize {
        self.count(Status::Indeterminate)
    }

    fn count(&self, status: Status) -> usize {
        self.results.iter().filter(|r| r.status == status).count()
    }

    /// Whether ANY obligation hard-failed. The CLI exits nonzero iff this holds —
    /// an indeterminate result is a soft fail and does NOT force a nonzero exit by
    /// itself (it is reported distinctly so the user can act on it).
    pub fn has_hard_failure(&self) -> bool {
        self.results.iter().any(|r| r.status.is_hard_fail())
    }

    /// Whether the design discharged completely cleanly: every obligation passed
    /// (no hard fails, no indeterminate). This is the strong, all-green outcome.
    pub fn is_all_pass(&self) -> bool {
        self.status() == Status::Pass
    }

    /// The verdict on the design: FAIL if an obligation is violated, else INDETERMINATE if one could
    /// not be decided or an emitted deliverable not be built. The one rule for `datum verify` and
    /// for what `datum optimize` calls feasible.
    pub fn status(&self) -> Status {
        if self.has_hard_failure() {
            Status::Fail
        } else if self.indeterminate() > 0 || !self.unbuilt.is_empty() {
            Status::Indeterminate
        } else {
            Status::Pass
        }
    }
}

/// Discharge every deferred obligation in `design` by building and measuring its
/// referenced geometry with `backend`.
///
/// Generic over any [`GeometryBackend`]: with the OCCT backend it measures real
/// b-reps; with the [`crate::geom::StubBackend`] every measurement is a backend
/// error, so every measurable obligation is [`Status::Indeterminate`] (the
/// no-kernel path), never a silent pass.
///
/// Obligations are discharged in IR order, so the report is deterministic. Each
/// deliverable is lowered ONCE (with placements) and shared across all obligations.
/// If one cannot be built, every obligation on it is reported indeterminate with the
/// lowering error as its detail (never a panic).
pub fn discharge(design: &Design, backend: &mut impl GeometryBackend) -> DischargeReport {
    discharge_with(design, backend, &DischargeOptions::default())
}

/// How [`discharge_with`] treats the FEM obligations (W4b, decision D5).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DischargeOptions {
    /// `Some` runs every FEM obligation's load case (once per case, on the same
    /// backend) — `datum build/verify --fem`. `None` (the default, plain
    /// `build`/`verify`) reports each FEM obligation INDETERMINATE with
    /// [`FEM_NOT_RUN`] (`W0800`): it is never measured, never a pass.
    pub fem: Option<FemRunOptions>,
    /// The emitted deliverables' root shapes: what the obligations are measured on ([`Poses`]).
    /// Nothing else that stands in the source changes a verdict. Empty = the design's own root
    /// (the last shape that nothing uses), or none at all with [`Self::nothing_made`].
    pub roots: Vec<crate::ir::ShapeId>,
    /// The design emits bought parts alone, so no shape of it is a deliverable.
    pub nothing_made: bool,
    /// Build only the deliverables that an obligation asks for. That another one cannot be built
    /// is not told then ([`DischargeReport::unbuilt`]).
    pub asked_only: bool,
}

/// The detail of a FEM obligation that plain `build`/`verify` did not run (D5).
pub const FEM_NOT_RUN: &str = "FEM obligations not run (datum simulate or --fem)";

/// [`discharge`] with options: whether the FEM obligations run (see
/// [`DischargeOptions`]). The geometric obligations discharge exactly as in
/// [`discharge`]; a FEM obligation's case runs at most once however many obligations
/// read it.
pub fn discharge_with(
    design: &Design,
    backend: &mut impl GeometryBackend,
    opts: &DischargeOptions,
) -> DischargeReport {
    let design = &*scoped_to_emitted(design, &opts.roots);
    let mut spring_forces = SpringMetrics::collect(design, &opts.roots, backend);
    if design.obligations.iter().all(is_spring_metric) && !design.obligations.is_empty() {
        return DischargeReport {
            results: design
                .obligations
                .iter()
                .enumerate()
                .map(|(i, o)| spring_forces.discharge(i, o))
                .collect(),
            warnings: spring_forces.warnings,
            ..DischargeReport::default()
        };
    }
    // Every emitted deliverable is lowered on its own, and each obligation is measured within one
    // of them ([`Poses`]).
    let (mut warnings, mut untraced) = (Vec::new(), Vec::new());
    let mut poses = Poses::lower(design, backend, opts, &mut warnings, &mut untraced);
    let unbuilt = std::mem::take(&mut poses.unbuilt);

    let mut fem_runs: std::collections::BTreeMap<FemCaseId, FemCaseRun> =
        std::collections::BTreeMap::new();
    let fem_names = crate::fem_run::fem_run_names(design, &[]);
    let resolver = design.manufacturing_resolver();
    let mut volumes = VolumeMemo::new(design, &opts.roots);
    let mut results = Vec::with_capacity(design.obligations.len());
    for (i, obligation) in design.obligations.iter().enumerate() {
        if is_spring_metric(obligation) {
            results.push(spring_forces.discharge(i, obligation));
            continue;
        }
        // An assembly view's screwed part it could not turn (W0771) stands at its modeled
        // angle only: an obligation measured on it is not measured at every angle.
        let on_untraced = obligation
            .predicate
            .as_ref()
            .filter(|p| !p.metric.is_physical() && p.metric.fem_case().is_none())
            .and_then(|p| {
                let reads = |id: crate::ir::ShapeId, s: crate::ir::ShapeId| {
                    id == s || crate::assembly::leaf_members(design, id).contains(&s)
                };
                untraced
                    .iter()
                    .find(|u| reads(p.a, u.shape) || reads(p.b, u.shape))
            });
        if let Some(u) = on_untraced {
            let detail = format!(
                "{}: not measured at every angle; left indeterminate",
                u.note()
            );
            results.push(indeterminate_obligation(obligation, &detail));
            continue;
        }
        // B14: a physical property is measured part by part, not on the placements.
        let physical = obligation
            .predicate
            .as_ref()
            .filter(|p| p.metric.is_physical());
        if let Some(pred) = physical {
            results.push(discharge_physical(
                design,
                obligation,
                pred,
                &resolver,
                backend,
                &mut volumes,
            ));
            continue;
        }
        let fem_case = obligation
            .predicate
            .as_ref()
            .and_then(|p| p.metric.fem_case().map(|c| (p, c)));
        let result = match (fem_case, &opts.fem) {
            (Some((pred, _)), None) => fem_not_run(obligation, pred),
            (Some((pred, id)), Some(fem)) => {
                let reference = pred.reference.and_then(|r| r.metric.fem_case());
                for case in std::iter::once(id).chain(reference) {
                    if let std::collections::btree_map::Entry::Vacant(slot) = fem_runs.entry(case) {
                        let names = fem_names.get(case.0).cloned().unwrap_or_default();
                        slot.insert(crate::fem_run::run_fem_case(
                            design, backend, &resolver, case, &names, fem,
                        ));
                    }
                }
                match fem_runs.get(&id) {
                    Some(run) => fem_obligation_result(
                        design,
                        obligation,
                        pred,
                        run,
                        reference.and_then(|r| fem_runs.get(&r)),
                    ),
                    None => fem_indeterminate(
                        obligation,
                        pred,
                        "W0804",
                        "internal: the load case was not run".to_string(),
                    ),
                }
            }
            (None, _) => match obligation.predicate.as_ref() {
                Some(pred) => poses.discharge(design, obligation, pred, backend),
                None => discharge_one(obligation, &Placements::new(), backend),
            },
        };
        results.push(result);
    }
    let notes = fem_runs
        .values()
        .filter_map(|r| {
            fem_cache_note(r).map(|w| format!("load case `{}`: result cache: {w}", r.case))
        })
        .collect();
    warnings.append(&mut spring_forces.warnings);
    // Singular edge peaks of the measured cases (W0816): reported, never a status.
    warnings.extend(
        fem_runs
            .values()
            .filter_map(|r| fem_edge_peak_warning(design, r)),
    );
    DischargeReport {
        results,
        warnings,
        notes,
        unbuilt,
    }
}

/// The design with one of its emitted deliverables (`roots`) as its root, so that what is lowered or
/// asked without naming a deliverable never means a shape that nobody emits. Of several it is the one
/// made last: an assembly comes after its parts, whichever of them is emitted first.
fn scoped_to_emitted<'d>(design: &'d Design, roots: &[ShapeId]) -> std::borrow::Cow<'d, Design> {
    crate::joint::scoped_design(design, roots.iter().max().copied())
}

/// Whether this obligation reads the axial force of a spring at its emitted poses.
pub fn is_spring_force(obligation: &Obligation) -> bool {
    obligation
        .predicate
        .as_ref()
        .is_some_and(|p| matches!(p.metric, Metric::SpringForce(_) | Metric::SpringTorque(_)))
}

/// Whether an obligation must be discharged before a geometry write.
pub fn is_spring_metric(obligation: &Obligation) -> bool {
    is_spring_force(obligation)
        || obligation.predicate.as_ref().is_some_and(|p| {
            matches!(
                p.metric,
                Metric::StopReaction(_) | Metric::DriveForce(..) | Metric::DriveTorque(..)
            )
        })
}

/// Discharge the spring and statics obligations against the finished pose of
/// each applicable emitted assembly.
pub fn discharge_spring_forces(
    design: &Design,
    roots: &[crate::ir::ShapeId],
    backend: &mut impl GeometryBackend,
) -> DischargeReport {
    let forces = SpringMetrics::collect(design, roots, backend);
    DischargeReport {
        results: design
            .obligations
            .iter()
            .enumerate()
            .filter(|(_, o)| is_spring_metric(o))
            .map(|(i, o)| forces.discharge(i, o))
            .collect(),
        warnings: forces.warnings,
        ..DischargeReport::default()
    }
}

struct SpringMetrics {
    forces: SpringForces,
    statics: std::collections::BTreeMap<usize, Vec<(usize, ObligationResult)>>,
    warnings: Vec<Diagnostic>,
}

impl SpringMetrics {
    fn collect(
        design: &Design,
        roots: &[crate::ir::ShapeId],
        backend: &mut impl GeometryBackend,
    ) -> Self {
        use crate::spring::{Owner, SpringBindings};
        use crate::spring_statics::{self, FinishedStatics};

        let mut metrics = Self {
            forces: SpringForces::collect(design, roots, backend),
            statics: Default::default(),
            warnings: Vec::new(),
        };
        let statics: Vec<_> = design
            .obligations
            .iter()
            .enumerate()
            .filter(|(_, o)| is_spring_metric(o) && !is_spring_force(o))
            .filter_map(|(i, o)| Some((i, o, o.predicate.as_ref()?)))
            .collect();
        if statics.is_empty() {
            return metrics;
        }
        let roots = if roots.is_empty() {
            vec![None]
        } else {
            roots.iter().copied().map(Some).collect()
        };
        let mut seen = std::collections::BTreeSet::new();
        for (root_id, root) in roots
            .into_iter()
            .enumerate()
            .filter(|(_, r)| seen.insert(*r))
        {
            let scoped = crate::joint::scoped_design(design, root);
            let graph = crate::assembly::build_graph(&scoped);
            let bindings = SpringBindings::new(&scoped, &graph);
            let applicable: Vec<_> = statics
                .iter()
                .filter_map(|&(i, o, p)| {
                    let driver = match p.metric {
                        Metric::StopReaction(id) => {
                            let stop = scoped.spring_stops.get(id.0)?;
                            if [stop.support, stop.hit]
                                .iter()
                                .any(|&f| bindings.owner(f) == Owner::Missing)
                            {
                                return None;
                            }
                            None
                        }
                        _ => Some(
                            spring_statics::drive_joint(&scoped, &graph, p.metric, p.span)
                                .ok()??,
                        ),
                    };
                    Some((i, o, p, driver))
                })
                .collect();
            if applicable.is_empty() {
                continue;
            }

            let mark = backend.arena_mark();
            let proof = lower_with_placements(&scoped, backend)
                .ok()
                .map(|(_, placements)| {
                    let base = crate::assembly::solve(&scoped, &graph);
                    let members: Vec<_> = graph
                        .parts
                        .iter()
                        .map(|p| placement_of(&placements, p.shape))
                        .collect();
                    FinishedStatics::measure(&scoped, &graph, &base, &members, backend).1
                });
            let arena_ok = backend.arena_truncate(mark).is_ok();
            for (i, o, p, driver) in applicable {
                let mut result = None;
                if let Some(eq) = proof
                    .as_ref()
                    .and_then(|p| p.equilibrium.as_ref())
                    .filter(|_| arena_ok)
                {
                    result = match p.metric {
                        Metric::StopReaction(id) => eq
                            .stops
                            .iter()
                            .find(|s| s.site == id)
                            .map(|s| bounded_reaction(o, p, s.bounds, s.reaction.value())),
                        _ => eq
                            .drivers
                            .iter()
                            .find(|d| Some(d.joint) == driver && d.component == 0)
                            .and_then(|d| d.effort.value())
                            .map(|value| measured_obligation(o, p, value)),
                    };
                    if result
                        .as_ref()
                        .is_none_or(|r| r.status == Status::Indeterminate && r.measured.is_none())
                    {
                        metrics.warnings.push(Diagnostic::warning(
                            format!("{} has no unique effort or decisive reaction bound in emitted pose #{}", p.metric.name(), root_id + 1),
                            p.span,
                        ).with_code("W0833"));
                    }
                }
                let result = result.unwrap_or_else(|| {
                    indeterminate_obligation(
                        o,
                        "could not measure the effort at the verified settled pose",
                    )
                });
                metrics
                    .statics
                    .entry(i)
                    .or_default()
                    .push((root_id + 1, result));
            }
        }
        metrics
    }

    fn discharge(&self, index: usize, obligation: &Obligation) -> ObligationResult {
        if is_spring_force(obligation) {
            return self.forces.discharge(obligation);
        }
        if let Some(poses) = self.statics.get(&index) {
            if let Some((i, result)) = poses.iter().max_by_key(|(_, r)| match r.status {
                Status::Pass => 0,
                Status::Indeterminate => 1,
                Status::Fail => 2,
            }) {
                let mut result = result.clone();
                if poses.len() > 1 {
                    result.detail.push_str(&format!(" (emitted pose #{i})"));
                }
                return result;
            }
        }
        indeterminate_obligation(obligation, "no emitted pose resolves this effort metric")
    }
}

fn bounded_reaction(
    obligation: &Obligation,
    pred: &ObligationPredicate,
    bounds: crate::spring_statics::ReactionBounds,
    estimate: Option<f64>,
) -> ObligationResult {
    if bounds.upper.is_none() {
        if let Some(value) = estimate {
            return measured_obligation(obligation, pred, value);
        }
    }
    let mut result =
        indeterminate_obligation(obligation, "the reaction interval straddles the threshold");
    let lower = evaluate_predicate(bounds.lower, pred);
    let upper = bounds.upper.map(|v| evaluate_predicate(v, pred));
    result.status = match pred.op {
        CompareOp::Ge | CompareOp::Gt if lower == Status::Pass => Status::Pass,
        CompareOp::Ge | CompareOp::Gt if upper == Some(Status::Fail) => Status::Fail,
        CompareOp::Le | CompareOp::Lt if upper == Some(Status::Pass) => Status::Pass,
        CompareOp::Le | CompareOp::Lt if lower == Status::Fail => Status::Fail,
        CompareOp::Eq if lower == Status::Pass && upper == Some(Status::Pass) => Status::Pass,
        CompareOp::Eq
            if bounds.lower > pred.threshold.value + NEAR_BOUNDARY_EPSILON
                || bounds
                    .upper
                    .is_some_and(|v| v < pred.threshold.value - NEAR_BOUNDARY_EPSILON) =>
        {
            Status::Fail
        }
        _ => Status::Indeterminate,
    };
    result.measured = estimate;
    let upper = bounds
        .upper
        .map_or_else(|| "unbounded".into(), |v| format!("{v:.6} N"));
    result.detail = format!(
        "certified stop reaction interval [{:.6} N, {upper}] against required {} {}N",
        bounds.lower,
        pred.op.symbol(),
        trim(pred.threshold.value),
    );
    result
}

#[derive(Default)]
struct SpringForces(std::collections::BTreeMap<SpringSiteId, Vec<(usize, Option<f64>)>>);

/// A leaf's point force needs its finished root and bearing pad. Lower those
/// actual members at the assembly's solved poses, sharing a pad used by several
/// leaves. Other spring types and stop contacts use the full assembly view.
fn force_members(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    bindings: &crate::spring::SpringBindings<'_>,
    sites: &[SpringSiteId],
    backend: &mut impl GeometryBackend,
) -> Option<Vec<Option<Handle>>> {
    if !design.check_view
        && design.spring_stops.is_empty()
        && sites.iter().all(|id| {
            design
                .spring_sites
                .get(id.0)
                .is_some_and(|s| s.mount == crate::spring::SpringMount::Leaf)
        })
    {
        let mut members = vec![None; graph.parts.len()];
        for id in sites {
            let owners = bindings.resolve(design.spring_sites.get(id.0)?).ok()??;
            for m in [owners.a, owners.b] {
                let member = members.get_mut(m)?;
                if member.is_none() {
                    let local =
                        crate::geom::lower_shape_to(design, backend, graph.parts.get(m)?.shape)
                            .ok()?
                            .0;
                    *member =
                        Some(crate::mechanism::place(backend, local, &solved.placement(m)?).ok()?);
                }
            }
        }
        return Some(members);
    }
    let (_, placements) = lower_with_placements(design, backend).ok()?;
    Some(
        graph
            .parts
            .iter()
            .map(|p| placement_of(&placements, p.shape))
            .collect(),
    )
}

impl SpringForces {
    fn collect(
        design: &Design,
        roots: &[crate::ir::ShapeId],
        backend: &mut impl GeometryBackend,
    ) -> Self {
        use crate::spring_pose::{measure_pose, resolve_finished_poses, Effort};

        let mut forces = Self::default();
        if !design.obligations.iter().any(is_spring_force) {
            return forces;
        }
        let mut seen = std::collections::BTreeSet::new();
        let roots = if roots.is_empty() {
            vec![None]
        } else {
            roots.iter().copied().map(Some).collect()
        };
        for (i, root) in roots
            .into_iter()
            .enumerate()
            .filter(|(_, r)| seen.insert(*r))
        {
            let scoped = crate::joint::scoped_design(design, root);
            let graph = crate::assembly::build_graph(&scoped);
            let bindings = crate::spring::SpringBindings::new(&scoped, &graph);
            let sites: Vec<_> = scoped
                .spring_sites
                .iter()
                .enumerate()
                .filter(|(_, site)| !matches!(bindings.resolve(site), Ok(None)))
                .map(|(i, _)| SpringSiteId(i))
                .collect();
            if sites.is_empty() {
                continue;
            }
            let solved = crate::assembly::solve(&scoped, &graph);
            let mut values = std::collections::BTreeMap::new();
            let mark = backend.arena_mark();
            if let Some(members) =
                force_members(&scoped, &graph, &solved, &bindings, &sites, backend)
            {
                let statics_verified = !crate::spring_statics::requested(&scoped)
                    || crate::spring_statics::FinishedStatics::measure(
                        &scoped, &graph, &solved, &members, backend,
                    )
                    .1
                    .status()
                        == Status::Pass;
                let poses = resolve_finished_poses(&scoped, &graph, &solved, &members, backend);
                for p in &poses.elements {
                    let Effort::Force(force) = p.effort else {
                        continue;
                    };
                    if statics_verified
                        && force.is_finite()
                        && measure_pose(&scoped, p, &members, backend).status() == Status::Pass
                    {
                        values.insert(p.site, force);
                    }
                }
                if statics_verified {
                    let roots_intact = crate::spring_pose::printed::leaf_views(
                        &scoped,
                        &solved.placements,
                        &poses.general,
                        &members,
                        backend,
                    )
                    .is_ok();
                    for p in &poses.general {
                        if crate::spring_pose::printed::is_leaf(p) && !roots_intact {
                            continue;
                        }
                        let value = match p.effort {
                            Effort::Force(v) | Effort::Torque(v) => v,
                            Effort::GeometryOnly => continue,
                        };
                        if value.is_finite()
                            && p.lower_world(&scoped, backend)
                                .and_then(|body| p.bearing(&scoped, body, &members, backend))
                                .is_ok()
                        {
                            values.insert(p.site, value);
                        }
                    }
                }
            }
            if backend.arena_truncate(mark).is_err() {
                values.clear();
            }
            for id in sites {
                forces
                    .0
                    .entry(id)
                    .or_default()
                    .push((i + 1, values.get(&id).copied()));
            }
        }
        forces
    }

    fn discharge(&self, obligation: &Obligation) -> ObligationResult {
        let Some(pred) = &obligation.predicate else {
            return indeterminate_obligation(obligation, "spring force predicate is missing");
        };
        let (Metric::SpringForce(id) | Metric::SpringTorque(id)) = pred.metric else {
            return indeterminate_obligation(obligation, "expected a spring force predicate");
        };
        let Some(poses) = self.0.get(&id) else {
            return indeterminate_obligation(
                obligation,
                "no emitted pose resolves this spring site",
            );
        };
        poses
            .iter()
            .map(|(i, force)| {
                let mut result = match force {
                    Some(force) => measured_obligation(obligation, pred, *force),
                    None => indeterminate_obligation(
                        obligation,
                        if matches!(pred.metric, Metric::SpringTorque(_)) {
                            "could not measure the spring torque at the solved pivot"
                        } else {
                            "could not measure the spring force at the solved seats"
                        },
                    ),
                };
                if poses.len() > 1 {
                    result
                        .detail
                        .push_str(&format!(" (spring #{} in emitted pose #{i})", id.0));
                }
                result
            })
            .reduce(|a, b| {
                let worst = crate::joint::worst(a.status, b.status);
                // Among equal verdicts, report the least favorable measurement.
                let b_worse = a
                    .measured
                    .zip(b.measured)
                    .is_some_and(|(x, y)| match pred.op {
                        CompareOp::Ge | CompareOp::Gt => y < x,
                        CompareOp::Le | CompareOp::Lt => y > x,
                        CompareOp::Eq => {
                            (y - pred.threshold.value).abs() > (x - pred.threshold.value).abs()
                        }
                    });
                if a.status != worst || (b.status == worst && b_worse) {
                    b
                } else {
                    a
                }
            })
            .unwrap_or_else(|| {
                indeterminate_obligation(obligation, "no emitted pose resolves this spring site")
            })
    }
}

/// The detail of an obligation of a mechanism design whose two operands are members of
/// different emitted deliverables and of no one deliverable together ([`Poses`]).
pub const NO_COMMON_POSE: &str = "the two operands are members of different emitted deliverables and of no one deliverable together, so they never stand together: not measured; left indeterminate, never reported between two poses (emit an assembly that holds both)";

/// The detail of an obligation with an operand whose place in a deliverable is not known ([`Poses`]).
const UNRESOLVED: &str =
    "could not resolve a referenced part to built geometry; left indeterminate";

/// One emitted deliverable — of a mechanism, one pose of the machine — lowered on its own
/// ([`Poses`]).
struct Pose {
    /// The design scoped to the root (its assembly graph is the pose's).
    scoped: Design,
    /// The placed handle of every member (and of the root, nested unions, fit operands).
    placements: Placements,
    /// Every shape in the construction of one of the pose's members, and the root.
    owned: Vec<bool>,
    /// Where the deliverable puts every shape, relative to where the lowering recorded it.
    frames: Vec<Frame>,
    /// Why the pose's geometry could not be built.
    error: Option<String>,
    /// The assembly graph and its solution, built on first use (the thread exemptions).
    solved: Option<(crate::assembly::AssemblyGraph, crate::assembly::SolveResult)>,
    /// `(hole member, screwed member, connector)` of every `screw` of the pose.
    screws: Vec<(crate::ir::ShapeId, crate::ir::ShapeId, usize)>,
    /// The thread exemptions built so far, by connector (`None`: it cannot be built).
    exemptions: std::collections::BTreeMap<usize, Option<crate::mechanism::ThreadExemption>>,
    /// The flat member compounds built so far (`None`: a member does not resolve).
    compounds: std::collections::BTreeMap<crate::ir::ShapeId, Option<Handle>>,
}

impl Pose {
    fn new(
        design: &Design,
        scoped: Design,
        root: Option<crate::ir::ShapeId>,
        lowered: Result<Placements, String>,
    ) -> Pose {
        let frames = deliverable_frames(design, root.as_slice());
        let owned = owned_by(design, root);
        let mut screws = Vec::new();
        if !design.screws.is_empty() {
            let graph = crate::assembly::build_graph(&scoped);
            for e in &graph.edges {
                if !design
                    .connectors
                    .get(e.connector)
                    .is_some_and(|c| c.kind.screw().is_some())
                {
                    continue;
                }
                if let (Some(h), Some(s)) = (graph.parts.get(e.a), graph.parts.get(e.b)) {
                    screws.push((h.shape, s.shape, e.connector));
                }
            }
        }
        let (placements, error) = match lowered {
            Ok(p) => (p, None),
            Err(e) => (Vec::new(), Some(e)),
        };
        Pose {
            scoped,
            placements,
            owned,
            frames,
            error,
            solved: None,
            screws,
            exemptions: std::collections::BTreeMap::new(),
            compounds: std::collections::BTreeMap::new(),
        }
    }

    /// Whether `id` stands in this pose: the root, a shape in a member's construction, or a
    /// `union` of (some of) its members.
    fn holds(&self, design: &Design, id: crate::ir::ShapeId) -> bool {
        holds_operand(design, &self.owned, id)
    }

    /// Whether the operand `id` can be measured here: this pose [`Self::holds`] it, or its lowering
    /// put it somewhere (the part that a fit pocket is made for).
    fn places(&self, design: &Design, id: crate::ir::ShapeId) -> bool {
        self.holds(design, id) || placement_of(&self.placements, id).is_some()
    }

    /// Whether the two operands stand here as the lowering placed them to each other. A union that is no
    /// part of the deliverable stands where its members do, which have to be moved alike themselves.
    fn keeps(&self, design: &Design, pred: &ObligationPredicate) -> bool {
        let stands = |id: ShapeId| match is_seen(&self.frames, id) {
            true => vec![id],
            false => crate::assembly::leaf_members(design, id),
        };
        let (a, b) = (stands(pred.a), stands(pred.b));
        // (One shape by itself is as it is, wherever it stands.)
        (a.len() == 1 && a == b)
            || a.iter()
                .chain(&b)
                .all(|&id| same_frame(&self.frames, a[0], id))
    }

    /// The thread exemption of `screw` connector `ci` in this pose (built once).
    fn exemption(
        &mut self,
        ci: usize,
        backend: &mut impl GeometryBackend,
    ) -> Option<crate::mechanism::ThreadExemption> {
        if let Some(ex) = self.exemptions.get(&ci) {
            return ex.clone();
        }
        let scoped = &self.scoped;
        let (graph, solved) = self.solved.get_or_insert_with(|| {
            let graph = crate::assembly::build_graph(scoped);
            let solved = crate::assembly::solve(scoped, &graph);
            (graph, solved)
        });
        let ex = crate::mechanism::thread_exemption(scoped, graph, solved, backend, ci);
        self.exemptions.insert(ci, ex.clone());
        ex
    }
}

/// Every shape in the construction of one of the members of deliverable `root`, and the root.
fn owned_by(design: &Design, root: Option<ShapeId>) -> Vec<bool> {
    let members = root.map(|r| crate::assembly::leaf_members(design, r));
    let owner = crate::assembly::member_owner_map(design, &members.unwrap_or_default());
    let mut owned: Vec<bool> = owner.iter().map(Option::is_some).collect();
    if let Some(slot) = root.and_then(|r| owned.get_mut(r.0)) {
        *slot = true;
    }
    owned
}

/// Whether the deliverable that has these shapes holds operand `id`: it is one of them, or a `union` of
/// (some of) its members.
fn holds_operand(design: &Design, owned: &[bool], id: ShapeId) -> bool {
    let owned = |i: ShapeId| owned.get(i.0).copied().unwrap_or(false);
    if owned(id) {
        return true;
    }
    matches!(
        design.shapes.get(id.0).map(|s| &s.kind),
        Some(crate::ir::ShapeKind::Union)
    ) && crate::assembly::leaf_members(design, id)
        .into_iter()
        .any(owned)
}

/// Whether an obligation is measured on the deliverable `root`.
fn is_asked_for(design: &Design, root: ShapeId) -> bool {
    let owned = owned_by(design, Some(root));
    let predicates = design
        .obligations
        .iter()
        .filter_map(|o| o.predicate.as_ref());
    let mut operands = predicates.flat_map(|p| [p.a, p.b]);
    operands.any(|id| holds_operand(design, &owned, id))
}

/// The emitted deliverables of a design, each lowered on its own: every obligation is measured
/// WITHIN one of them, never a member of one against a member of another (`assembly(base, a, b)`
/// and `assembly(a, base)` place `a` differently). It is measured in EVERY deliverable that holds
/// both operands, and the worst verdict is reported ([`worst_of`]); two operands held only by
/// different ones are INDETERMINATE ([`NO_COMMON_POSE`]). A deliverable that moves the two
/// differently (one of them in a union below a `move`) does not hold them where they are lowered:
/// INDETERMINATE too ([`UNFRAMED_OPERANDS`]).
///
/// Where nothing is placed by a connector ([`Poses::as_built`]) all deliverables build a shape in the
/// same place, so an operand is measured there whichever of them holds it, or none does.
///
/// In a MECHANISM design an operand that stands in no pose (a reference, a free-standing union) is
/// measured where it was built, in every pose. On an assembly CHECK VIEW, the two parts of a `screw`
/// are measured outside the screw's thread exemption ([`Poses::screw_pair_result`],
/// [`Poses::within`]), as the collision check measures them.
struct Poses {
    poses: Vec<Pose>,
    /// Why deliverables could not be built.
    unbuilt: Vec<Diagnostic>,
    /// The shapes in no pose, lowered where they were built (`None`: they cannot be).
    free: std::collections::BTreeMap<crate::ir::ShapeId, Option<Handle>>,
    /// Printed screws, mechanism joints or printed springs.
    mechanism: bool,
    /// Of a design in which every shape stays where it was built: every shape's frame in all of the
    /// deliverables.
    built: Option<Vec<Frame>>,
}

/// Whether no connector of the design moves a shape from where it was built. (A `move` in the
/// deliverable does: [`deliverable_frames`].)
fn stays_as_built(design: &Design) -> bool {
    design.connectors.is_empty()
        && design.connections.is_empty()
        && design.joints.is_empty()
        && design.rides.is_empty()
}

/// Whether the shape is a pocket that is made for a part of its own: the lowering seats that part in
/// it, wherever else the design has it.
fn is_fit_pocket(design: &Design, id: ShapeId) -> bool {
    matches!(
        design.shapes.get(id.0).map(|s| &s.kind),
        Some(
            crate::ir::ShapeKind::PocketToFit { .. } | crate::ir::ShapeKind::InsertionBevel { .. }
        )
    )
}

fn working_placements(
    design: &Design,
    mut placements: Placements,
    backend: &mut impl GeometryBackend,
) -> Result<Placements, String> {
    if !design.printed_leaves.is_empty() {
        let graph = crate::assembly::build_graph(design);
        let solved = crate::assembly::solve(design, &graph);
        crate::spring_pose::printed::apply_working_members(
            design,
            &graph,
            &solved,
            &mut placements,
            true,
            backend,
        )
        .map_err(|d| format!("[{}] {}", d.code.as_deref().unwrap_or("W0831"), d.message))?;
    }
    if design
        .spring_sites
        .iter()
        .any(|s| matches!(s.mount, crate::spring::SpringMount::Flexure { .. }))
    {
        if let Some(root) = crate::history::assembly_root(design) {
            let graph = crate::assembly::build_graph_for(design, root);
            let solved = crate::assembly::solve(design, &graph);
            let groups = crate::part_plan::hinge_prints(design, &graph);
            if !groups.is_empty() {
                let members: Vec<_> = graph
                    .parts
                    .iter()
                    .map(|p| placement_of(&placements, p.shape))
                    .collect();
                let poses = crate::spring_pose::resolve_poses(design, &graph, &solved);
                let mut assembly = members
                    .iter()
                    .copied()
                    .collect::<Option<Vec<_>>>()
                    .ok_or("a finished living-hinge assembly member is unavailable")?;
                for group in groups {
                    let p = poses
                        .general
                        .iter()
                        .find(|p| p.site == group.site)
                        .ok_or("the living-hinge web does not resolve at this pose")?;
                    let body = p
                        .lower_world(design, backend)
                        .and_then(|body| p.bearing(design, body, &members, backend).map(|()| body))
                        .map_err(|d| d.message)?;
                    assembly.push(body);
                }
                let body = backend.compound(&assembly).map_err(|e| e.message)?;
                placements.retain(|(shape, _)| *shape != root);
                placements.push((root, body));
            }
        }
    }
    Ok(placements)
}

impl Poses {
    /// Lower every emitted deliverable of `opts` (the design's inferred root when it names none),
    /// collecting the warnings, and each pose's screwed parts its view could not turn (W0771) once
    /// into `untraced`.
    fn lower(
        design: &Design,
        backend: &mut impl GeometryBackend,
        opts: &DischargeOptions,
        warnings: &mut Vec<Diagnostic>,
        untraced: &mut Vec<crate::mechanism::UntracedTurn>,
    ) -> Poses {
        let scoped: Vec<(Option<ShapeId>, Design)> = if opts.nothing_made {
            Vec::new()
        } else if opts.roots.is_empty() {
            vec![(crate::history::assembly_root(design), design.clone())]
        } else {
            let mut seen = std::collections::BTreeSet::new();
            let distinct = opts.roots.iter().filter(|r| seen.insert(**r));
            let distinct = distinct.filter(|&&r| !opts.asked_only || is_asked_for(design, r));
            distinct
                .map(|&root| (Some(root), design.scoped_to(root)))
                .collect()
        };
        let mut poses = Vec::new();
        let mut unbuilt: Vec<Diagnostic> = Vec::new();
        for (root, scoped) in scoped {
            let lowered = match lower_with_placements_with_warnings(&scoped, backend) {
                Ok(l) => {
                    for w in l.warnings {
                        if !warnings.contains(&w) {
                            warnings.push(w);
                        }
                    }
                    for u in l.untraced {
                        if !untraced.iter().any(|v| v.shape == u.shape) {
                            untraced.push(u);
                        }
                    }
                    working_placements(&scoped, l.placements, backend)
                }
                Err(diags) => {
                    let why = diags.first().map(|d| d.message.clone());
                    for d in diags {
                        if !unbuilt.contains(&d) {
                            unbuilt.push(d);
                        }
                    }
                    Err(why.unwrap_or_else(|| "it could not be lowered".to_string()))
                }
            };
            poses.push(Pose::new(design, scoped, root, lowered));
        }
        let mechanism = crate::mounting::applies(design) || !design.printed_leaves.is_empty();
        Poses {
            poses,
            unbuilt,
            free: std::collections::BTreeMap::new(),
            mechanism,
            built: (!mechanism && stays_as_built(design)).then(|| match opts.nothing_made {
                true => vec![Frame::Unseen; design.shapes.len()],
                false => deliverable_frames(design, &opts.roots),
            }),
        }
    }

    /// Discharge an obligation of a design in which every shape stays where it was built
    /// ([`stays_as_built`]). An operand that is no member of a deliverable (the layout inside
    /// `emit move(layout, …)`, a part of a sub-assembly) IS its own placed geometry. Every operand is
    /// measured at its BUILT pose, which is where the deliverables put the two only if they move both
    /// alike.
    fn as_built(
        &mut self,
        design: &Design,
        frames: &[Frame],
        obligation: &Obligation,
        pred: &ObligationPredicate,
        backend: &mut impl GeometryBackend,
    ) -> ObligationResult {
        // (A fit pocket's foreign part is seated in the pocket as built.)
        let fit = is_fit_pocket(design, pred.a);
        // In every deliverable that holds both; where none does, by where each of them is moved to.
        let holds_both = |f: &&Vec<Frame>| is_seen(f, pred.a) && is_seen(f, pred.b);
        let together: Vec<_> = self
            .poses
            .iter()
            .map(|p| &p.frames)
            .filter(holds_both)
            .collect();
        let alike = match together.is_empty() {
            true => same_frame(frames, pred.a, pred.b),
            false => together.iter().all(|f| same_frame(f, pred.a, pred.b)),
        };
        if pred.a != pred.b && !fit && !alike {
            return indeterminate_obligation(obligation, UNFRAMED_OPERANDS);
        }
        let both = |placed: &Placements| -> Option<Placements> {
            let of = |id| placement_of(placed, id).map(|h| (id, h));
            Some(vec![of(pred.a)?, of(pred.b)?])
        };
        let mut placed: Vec<Placements> = Vec::new();
        for pose in &self.poses {
            placed.extend(both(&pose.placements));
        }
        if !fit {
            placed.truncate(1);
        } else if placed.is_empty() {
            let alone = crate::geom::lower_shape_to(design, backend, pred.a);
            placed.extend(alone.ok().and_then(|(_, p)| both(&p)));
        }
        if placed.is_empty() && !fit {
            let mut one_by_one = Placements::new();
            for id in [pred.a, pred.b] {
                let mut places = self.poses.iter().map(|p| placement_of(&p.placements, id));
                let handle = match places.find_map(|h| h) {
                    Some(h) => Some(h),
                    None => {
                        let failed = |p: &&Pose| p.error.is_some() && p.holds(design, id);
                        if let Some(e) = self
                            .poses
                            .iter()
                            .find(failed)
                            .and_then(|p| p.error.as_ref())
                        {
                            return unbuilt_obligation(obligation, e);
                        }
                        self.alone(design, id, backend)
                    }
                };
                one_by_one.extend(handle.map(|h| (id, h)));
            }
            placed.push(one_by_one);
        }
        let results = placed
            .iter()
            .map(|p| match placement_of(p, pred.a) {
                Some(h) if pred.metric == Metric::InterferenceWithin => {
                    layout_result(design, obligation, pred, h, backend)
                }
                _ => discharge_one(obligation, p, backend),
            })
            .collect();
        worst_of(results, obligation, pred, &in_each(placed.len()))
    }

    /// Discharge one geometric obligation (see [`Poses`]). A pass says so where a deliverable that holds
    /// both operands also moves a copy of one to somewhere else.
    fn discharge(
        &mut self,
        design: &Design,
        obligation: &Obligation,
        pred: &ObligationPredicate,
        backend: &mut impl GeometryBackend,
    ) -> ObligationResult {
        let mut result = self.pose_by_pose(design, obligation, pred, backend);
        let copied = |pose: &Pose| {
            is_seen(&pose.frames, pred.a)
                && is_seen(&pose.frames, pred.b)
                && (is_copied(design, pose, pred.a, pred.b)
                    || is_copied(design, pose, pred.b, pred.a))
        };
        if result.status == Status::Pass && self.poses.iter().any(copied) {
            result.detail += COPIED;
        }
        result
    }

    fn pose_by_pose(
        &mut self,
        design: &Design,
        obligation: &Obligation,
        pred: &ObligationPredicate,
        backend: &mut impl GeometryBackend,
    ) -> ObligationResult {
        if let Some(frames) = self.built.take() {
            let result = self.as_built(design, &frames, obligation, pred, backend);
            self.built = Some(frames);
            return result;
        }
        let within = pred.metric == Metric::InterferenceWithin;
        let holding = |id: crate::ir::ShapeId| -> Vec<usize> {
            (0..self.poses.len())
                .filter(|&i| self.poses[i].places(design, id))
                .collect()
        };
        let in_a = holding(pred.a);
        let in_b = if within {
            in_a.clone()
        } else {
            holding(pred.b)
        };
        let candidates: Vec<Option<usize>> = match (in_a.is_empty(), in_b.is_empty()) {
            // (Where connectors place the members, nothing says where another shape stands.)
            (true, _) | (_, true) if !self.mechanism => {
                return indeterminate_obligation(obligation, UNRESOLVED);
            }
            (true, true) => vec![None],
            (true, false) => in_b.into_iter().map(Some).collect(),
            (false, true) => in_a.into_iter().map(Some).collect(),
            (false, false) => {
                let both: Vec<Option<usize>> = in_a
                    .into_iter()
                    .filter(|i| in_b.contains(i))
                    .map(Some)
                    .collect();
                if both.is_empty() {
                    return indeterminate_obligation(obligation, NO_COMMON_POSE);
                }
                both
            }
        };
        let n = candidates.len();
        let results: Vec<ObligationResult> = candidates
            .into_iter()
            .map(|pose| self.measure(design, obligation, pred, pose, backend))
            .collect();
        worst_of(results, obligation, pred, &in_each(n))
    }

    /// Measure the obligation in pose `pose` (`None`: both operands stand in no pose).
    fn measure(
        &mut self,
        design: &Design,
        obligation: &Obligation,
        pred: &ObligationPredicate,
        pose: Option<usize>,
        backend: &mut impl GeometryBackend,
    ) -> ObligationResult {
        if let Some(pose) = pose.map(|i| &self.poses[i]) {
            if let Some(e) = &pose.error {
                return unbuilt_obligation(obligation, e);
            }
            if !pose.keeps(design, pred) && !is_fit_pocket(design, pred.a) {
                return indeterminate_obligation(obligation, UNFRAMED_OPERANDS);
            }
        }
        if pred.metric == Metric::InterferenceWithin {
            return self.within(design, obligation, pred, pose, backend);
        }
        if design.check_view {
            if let Some(i) = pose {
                if let Some(r) = self.screw_pair_result(design, obligation, pred, i, backend) {
                    return r;
                }
            }
        }
        let mut mini: Placements = Vec::new();
        for id in [pred.a, pred.b] {
            if let Some(h) = self.resolve(design, pose, id, backend) {
                mini.push((id, h));
            }
        }
        discharge_one(obligation, &mini, backend)
    }

    /// `id`'s placed handle in pose `pose`: its own placement there, else (a `union` of
    /// members) the FLAT compound of its leaf members; a shape no pose holds, where it was
    /// built. `None` when it does not resolve.
    fn resolve(
        &mut self,
        design: &Design,
        pose: Option<usize>,
        id: crate::ir::ShapeId,
        backend: &mut impl GeometryBackend,
    ) -> Option<Handle> {
        if let Some(i) = pose {
            if let Some(h) = placement_of(&self.poses[i].placements, id) {
                return Some(h);
            }
            if self.poses[i].holds(design, id) {
                return self.member_compound(design, i, id, backend);
            }
        }
        self.free_handle(design, id, backend)
    }

    /// The flat compound of `union` `id`'s leaf members in pose `i` (built once).
    fn member_compound(
        &mut self,
        design: &Design,
        i: usize,
        id: crate::ir::ShapeId,
        backend: &mut impl GeometryBackend,
    ) -> Option<Handle> {
        if let Some(c) = self.poses[i].compounds.get(&id) {
            return *c;
        }
        let c = if matches!(
            design.shapes.get(id.0).map(|s| &s.kind),
            Some(crate::ir::ShapeKind::Union)
        ) {
            self.leaf_handles(design, Some(i), id, backend)
                .filter(|hs| !hs.is_empty())
                .and_then(|hs| backend.compound(&hs).ok())
        } else {
            None
        };
        self.poses[i].compounds.insert(id, c);
        c
    }

    /// The handles of `id`'s leaf members ([`crate::assembly::leaf_members`]) in pose
    /// `pose`, in order (a leaf no pose holds, where it was built); `None` when one does
    /// not resolve.
    fn leaf_handles(
        &mut self,
        design: &Design,
        pose: Option<usize>,
        id: crate::ir::ShapeId,
        backend: &mut impl GeometryBackend,
    ) -> Option<Vec<Handle>> {
        crate::assembly::leaf_members(design, id)
            .into_iter()
            .map(
                |l| match pose.and_then(|i| placement_of(&self.poses[i].placements, l)) {
                    Some(h) => Some(h),
                    None => self.free_handle(design, l, backend),
                },
            )
            .collect()
    }

    /// A shape that stands in NO pose, lowered on its own where it was built (once).
    fn free_handle(
        &mut self,
        design: &Design,
        id: crate::ir::ShapeId,
        backend: &mut impl GeometryBackend,
    ) -> Option<Handle> {
        if let Some(h) = self.free.get(&id) {
            return *h;
        }
        if !self.mechanism || self.poses.iter().any(|p| p.holds(design, id)) {
            return None;
        }
        self.alone(design, id, backend)
    }

    /// A shape lowered on its own where it was built (once).
    fn alone(
        &mut self,
        design: &Design,
        id: crate::ir::ShapeId,
        backend: &mut impl GeometryBackend,
    ) -> Option<Handle> {
        if let Some(h) = self.free.get(&id) {
            return *h;
        }
        let h = crate::geom::lower_shape_to(design, backend, id)
            .ok()
            .map(|(h, _)| h);
        self.free.insert(id, h);
        h
    }

    /// `interference(x)` in pose `pose`: a `union` as the FLAT compound of its leaf
    /// members (named leaf by leaf, [`crate::step_names::flat_tree`]), any other shape as
    /// its own handle. On an assembly check view a `screw`'s two parts among the leaves
    /// count only their overlap OUTSIDE the screw's thread exemption (the region its thread
    /// may engage, [`crate::mechanism::thread_exemption`]) — the engaged thread is the
    /// connector's own proof — exactly as the collision check measures the pair.
    fn within(
        &mut self,
        design: &Design,
        obligation: &Obligation,
        pred: &ObligationPredicate,
        pose: Option<usize>,
        backend: &mut impl GeometryBackend,
    ) -> ObligationResult {
        let x = pred.a;
        let is_union = matches!(
            design.shapes.get(x.0).map(|s| &s.kind),
            Some(crate::ir::ShapeKind::Union)
        );
        let unmeasured = |why: String| indeterminate_obligation(obligation, &why);
        if !is_union {
            return match self.resolve(design, pose, x, backend) {
                Some(h) => layout_result(design, obligation, pred, h, backend),
                None => unmeasured(UNRESOLVED.to_string()),
            };
        }
        // (Only a mechanism's screwed parts need the members one by one.)
        let placed = pose.filter(|_| !self.mechanism);
        if let Some(h) = placed.and_then(|i| placement_of(&self.poses[i].placements, x)) {
            return layout_result(design, obligation, pred, h, backend);
        }
        let Some(handles) = self.leaf_handles(design, pose, x, backend) else {
            return unmeasured(UNRESOLVED.to_string());
        };
        let leaves = crate::assembly::leaf_members(design, x);
        let measured = (|| -> Result<(Vec<crate::geom::SolidOverlap>, Option<String>), String> {
            let c = backend.compound(&handles).map_err(|e| e.message)?;
            let mut pairs = backend.interference_within(c).map_err(|e| e.message)?;
            let mut unproven = None;
            let Some(i) = pose.filter(|_| design.check_view) else {
                return Ok((pairs, unproven));
            };
            let screws = self.poses[i].screws.clone();
            for (h, s, ci) in screws {
                let (Some(li), Some(lj)) = (
                    leaves.iter().position(|&l| l == h),
                    leaves.iter().position(|&l| l == s),
                ) else {
                    continue;
                };
                let between = |p: &crate::geom::SolidOverlap| {
                    let (a, b) = (p.a.first().copied(), p.b.first().copied());
                    let (li, lj) = (Some(li as u32), Some(lj as u32));
                    (a == li && b == lj) || (a == lj && b == li)
                };
                if !pairs.iter().any(between) {
                    continue;
                }
                let ex = self.poses[i]
                    .exemption(ci, backend)
                    .ok_or_else(|| screw_zone_unbuilt(ci))?;
                let outside = backend.cut(handles[lj], ex.region).map_err(|e| e.message)?;
                let v = backend
                    .common_volume(outside, handles[li])
                    .map_err(|e| e.message)?;
                let mut first = true;
                for p in pairs.iter_mut().filter(|p| between(p)) {
                    p.volume = if std::mem::take(&mut first) { v } else { 0.0 };
                    p.error = 0.0;
                }
                if let Some(why) = &ex.unbounded {
                    unproven.get_or_insert_with(|| unbounded_screw(ci, why));
                }
            }
            pairs.retain(|p| p.volume > 0.0);
            Ok((pairs, unproven))
        })();
        match measured {
            Ok((pairs, unproven)) => {
                let tree = crate::step_names::flat_tree(design, x, "");
                within_result(obligation, pred, &pairs, Some(&tree), unproven.as_deref())
            }
            Err(e) => unmeasured(format!(
                "could not measure {}: {e}; left indeterminate, not silently passed",
                pred.metric.name()
            )),
        }
    }

    /// On an assembly check view, `clearance(a, b)` / `interference(a, b)` where one operand
    /// holds a `screw`'s hole part and the other its screwed part (`None` when none does):
    /// the screwed part is its turn envelope OUTSIDE the screw's thread zone (clearance) /
    /// exemption region (interference, as the collision check) — inside it the screw's
    /// envelope cylinder overlaps its hole by construction — and that inside piece is still
    /// measured against every OTHER part of the hole's side. The thread inside the zone is
    /// the connector's own proof; a clearance is also measured on the real parts
    /// ([`discharge_with_check_view`]: the thread's own gap, at every angle alike).
    fn screw_pair_result(
        &mut self,
        design: &Design,
        obligation: &Obligation,
        pred: &ObligationPredicate,
        i: usize,
        backend: &mut impl GeometryBackend,
    ) -> Option<ObligationResult> {
        if !matches!(pred.metric, Metric::Clearance | Metric::Interference) {
            return None;
        }
        let (la, lb) = (
            crate::assembly::leaf_members(design, pred.a),
            crate::assembly::leaf_members(design, pred.b),
        );
        let pairs: Vec<(crate::ir::ShapeId, crate::ir::ShapeId, usize)> = self.poses[i]
            .screws
            .iter()
            .copied()
            .filter(|(h, s, _)| {
                (la.contains(h) && lb.contains(s)) || (la.contains(s) && lb.contains(h))
            })
            .collect();
        if pairs.is_empty() {
            return None;
        }
        let clearance = pred.metric == Metric::Clearance;
        let measured = (|| -> Result<(f64, Option<String>), String> {
            let unresolved = || "could not resolve a referenced part to built geometry".to_string();
            let mut ha = self
                .leaf_handles(design, Some(i), pred.a, backend)
                .ok_or_else(unresolved)?;
            let mut hb = self
                .leaf_handles(design, Some(i), pred.b, backend)
                .ok_or_else(unresolved)?;
            let (oa, ob) = (ha.clone(), hb.clone());
            let mut pieces: Vec<(bool, usize, Handle)> = Vec::new();
            let mut unproven = None;
            for &(h, s, ci) in &pairs {
                let ex = self.poses[i]
                    .exemption(ci, backend)
                    .ok_or_else(|| screw_zone_unbuilt(ci))?;
                let keep_out = if clearance { ex.zone } else { ex.region };
                if !clearance {
                    if let Some(why) = &ex.unbounded {
                        unproven.get_or_insert_with(|| unbounded_screw(ci, why));
                    }
                }
                // The screwed part on its side, less the zone; its inside piece is measured
                // against the hole side's other parts.
                let s_on_a = la.contains(&s) && lb.contains(&h);
                let (side, orig, leaves) = if s_on_a {
                    (&mut ha, &oa, &la)
                } else {
                    (&mut hb, &ob, &lb)
                };
                let k = leaves.iter().position(|&l| l == s).ok_or_else(unresolved)?;
                side[k] = backend.cut(side[k], keep_out).map_err(|e| e.message)?;
                let inside = backend
                    .intersect(orig[k], keep_out)
                    .map_err(|e| e.message)?;
                let hole_leaves = if s_on_a { &lb } else { &la };
                let hk = hole_leaves
                    .iter()
                    .position(|&l| l == h)
                    .ok_or_else(unresolved)?;
                pieces.push((s_on_a, hk, inside));
            }
            let a = if ha.len() == 1 {
                ha[0]
            } else {
                backend.compound(&ha).map_err(|e| e.message)?
            };
            let b = if hb.len() == 1 {
                hb[0]
            } else {
                backend.compound(&hb).map_err(|e| e.message)?
            };
            let mut v = measure(pred.metric, a, b, backend).map_err(|e| e.message)?;
            for (s_on_a, hk, inside) in pieces {
                // Every part of the hole's side but the hole part itself.
                let others: Vec<Handle> = if s_on_a { &hb } else { &ha }
                    .iter()
                    .enumerate()
                    .filter(|(k, _)| *k != hk)
                    .map(|(_, h)| *h)
                    .collect();
                if others.is_empty() {
                    continue;
                }
                let o = backend.compound(&others).map_err(|e| e.message)?;
                let w = measure(pred.metric, o, inside, backend).map_err(|e| e.message)?;
                v = if clearance { v.min(w) } else { v + w };
            }
            Ok((v, unproven))
        })();
        Some(match measured {
            Ok((v, unproven)) => {
                let mut status = evaluate_predicate(v, pred);
                let mut detail = format!(
                    "{}; the screwed part of {} `screw` pair{} measured as its turn envelope \
                     outside the screw's thread {} (the engaged thread is the connector's own \
                     proof)",
                    verdict_detail(status, [v; 2], pred),
                    pairs.len(),
                    if pairs.len() == 1 { "" } else { "s" },
                    if clearance { "zone" } else { "exemption" },
                );
                if let (Status::Pass, Some(why)) = (status, unproven) {
                    status = Status::Indeterminate;
                    detail = format!("{detail}; but {why}: not proven, left indeterminate");
                }
                ObligationResult {
                    status,
                    description: obligation.description.clone(),
                    target: obligation.target.clone(),
                    measured: Some(v),
                    threshold: Some(pred.threshold.value),
                    metric: Some(pred.metric),
                    detail,
                    span: pred.span,
                    code: None,
                }
            }
            Err(e) => indeterminate_obligation(
                obligation,
                &format!(
                    "could not measure {}: {e}; left indeterminate, not silently passed",
                    pred.metric.name()
                ),
            ),
        })
    }
}

/// An obligation on a deliverable that could not be built.
fn unbuilt_obligation(obligation: &Obligation, why: &str) -> ObligationResult {
    let detail =
        format!("the deliverable's geometry could not be built: {why}; left indeterminate");
    indeterminate_obligation(obligation, &detail)
}

/// Where an obligation was measured that `n` deliverables hold.
fn in_each(n: usize) -> String {
    format!(
        "measured in each of the {n} emitted deliverables that hold the operands, the closest shown"
    )
}

/// Why a `screw`'s thread exemption is missing.
fn screw_zone_unbuilt(ci: usize) -> String {
    format!("the thread zone of `screw` connector #{ci} could not be built")
}

/// Why an overlap inside `screw` connector `ci`'s thread zone is not proven to be its thread's.
fn unbounded_screw(ci: usize, why: &str) -> String {
    format!(
        "the screwed part of `screw` connector #{ci} overlaps its hole part inside the thread \
         zone, and its material besides the thread cannot be bounded ({why}), so that overlap \
         is not proven to be the thread's"
    )
}

/// The WORST of the results of one obligation measured several times (in several poses,
/// or on the check view and the real parts): a FAIL before an INDETERMINATE before a PASS,
/// among equals the one with the least margin, the first on a tie. `note` is appended to
/// its detail when there is more than one.
fn worst_of(
    mut results: Vec<ObligationResult>,
    obligation: &Obligation,
    pred: &ObligationPredicate,
    note: &str,
) -> ObligationResult {
    if results.len() <= 1 {
        return results.pop().unwrap_or_else(|| {
            indeterminate_obligation(obligation, "not measured; left indeterminate")
        });
    }
    let rank = |s: Status| match s {
        Status::Fail => 0,
        Status::Indeterminate => 1,
        Status::Pass => 2,
    };
    let margin = |r: &ObligationResult| match (r.measured, pred.op) {
        (Some(m), CompareOp::Ge | CompareOp::Gt) => m - pred.threshold.value,
        (Some(m), CompareOp::Le | CompareOp::Lt) => pred.threshold.value - m,
        (Some(m), _) => -(m - pred.threshold.value).abs(),
        (None, _) => f64::INFINITY,
    };
    let mut best = 0;
    for k in 1..results.len() {
        let (a, b) = (&results[k], &results[best]);
        let better = rank(a.status)
            .cmp(&rank(b.status))
            .then(margin(a).total_cmp(&margin(b)))
            .is_lt();
        if better {
            best = k;
        }
    }
    let mut r = results.swap_remove(best);
    r.detail = format!("{}; {note}", r.detail);
    r
}

/// The detail of an obligation whose two operands the emitted deliverable moves differently
/// ([`deliverable_frames`]).
pub const UNFRAMED_OPERANDS: &str = "the emitted deliverable places the two operands differently (a `move` / `rotate` / `mirror` or a pattern applies to one and not to the other), and each is measured where it was before that: not measured; left indeterminate, never reported where they are not";

/// Where the emitted deliverable puts a shape, relative to where it was built, or to where the
/// connectors of its union place it: the chain of PLACING shapes above it on its way down from the
/// deliverable roots.
#[derive(Clone, Debug, PartialEq)]
enum Frame {
    /// In no deliverable: it stands where it was built.
    Unseen,
    /// Under this one chain of `move` / `rotate` / `mirror` shapes (outermost first)
    /// wherever it occurs.
    One(Vec<usize>),
    /// Under different chains, or copied by a pattern: no one frame.
    Many,
    /// Under none: a member of the deliverable, or in one. Copies of it that the deliverable also moves
    /// (`assembly(a, move(a, …))`) are parts of their own.
    Member,
}

/// Whether the shape is another one, put somewhere else.
fn moves(kind: &crate::ir::ShapeKind) -> bool {
    use crate::ir::ShapeKind;
    matches!(
        kind,
        ShapeKind::Translate { .. } | ShapeKind::Rotate { .. } | ShapeKind::Mirror { .. }
    )
}

/// Whether the shape is another one several times.
fn copies(kind: &crate::ir::ShapeKind) -> bool {
    use crate::ir::ShapeKind;
    matches!(
        kind,
        ShapeKind::LinearPattern { .. } | ShapeKind::CircularPattern { .. }
    )
}

/// Every shape's [`Frame`] in the deliverables `roots` (the design's inferred root when
/// empty): first the members, then what the placing shapes among them carry. The frame of
/// what they carry only ever goes `Unseen → One → Many`, so the walk ends; deterministic.
fn deliverable_frames(design: &Design, roots: &[ShapeId]) -> Vec<Frame> {
    let mut frames = vec![Frame::Unseen; design.shapes.len()];
    let mut open: Vec<ShapeId> = if roots.is_empty() {
        crate::history::assembly_root(design).into_iter().collect()
    } else {
        roots.to_vec()
    };
    let mut work: Vec<usize> = Vec::new();
    while let Some(id) = open.pop() {
        let Some(shape) = design.shapes.get(id.0) else {
            continue;
        };
        if frames[id.0] == Frame::Member {
            continue;
        }
        frames[id.0] = Frame::Member;
        if copies(&shape.kind) || moves(&shape.kind) {
            work.push(id.0);
        } else {
            open.extend(&shape.inputs);
        }
    }
    while let Some(id) = work.pop() {
        let Some(shape) = design.shapes.get(id) else {
            continue;
        };
        let mut child = frames[id].clone();
        if copies(&shape.kind) {
            child = Frame::Many;
        } else if moves(&shape.kind) {
            child = match child {
                Frame::One(mut chain) => {
                    chain.push(id);
                    Frame::One(chain)
                }
                Frame::Member => Frame::One(vec![id]),
                other => other,
            };
        }
        for input in &shape.inputs {
            let Some(slot) = frames.get_mut(input.0) else {
                continue;
            };
            let next = match slot {
                Frame::Member | Frame::Many => continue,
                Frame::Unseen => child.clone(),
                Frame::One(_) if *slot == child => continue,
                Frame::One(_) => Frame::Many,
            };
            *slot = next;
            work.push(input.0);
        }
    }
    frames
}

/// The end of a verdict on a member of which there are copies ([`Frame::Member`]).
const COPIED: &str = "; the deliverable also holds a copy of an operand that it moves elsewhere, \
                      which is a part of its own and not measured here";

/// Whether the deliverable moves a copy of its member `id` elsewhere, other than as `other` or a part
/// of it.
fn is_copied(design: &Design, pose: &Pose, id: ShapeId, other: ShapeId) -> bool {
    if pose.frames.get(id.0) != Some(&Frame::Member) {
        return false;
    }
    let root = crate::history::assembly_root(&pose.scoped);
    let mut open: Vec<(ShapeId, bool)> = root.into_iter().map(|root| (root, false)).collect();
    let mut seen = std::collections::BTreeSet::new();
    while let Some((at, moved)) = open.pop() {
        if at == id && moved {
            return true;
        }
        if at == id || at == other || !seen.insert((at, moved)) {
            continue;
        }
        if let Some(shape) = design.shapes.get(at.0) {
            let moved = moved || moves(&shape.kind) || copies(&shape.kind);
            open.extend(shape.inputs.iter().map(|&input| (input, moved)));
        }
    }
    false
}

/// The one chain that shape `id` stands under; a shape in no deliverable stands where it was built, as
/// a member does. `None`: there is no such one.
fn chain(frames: &[Frame], id: ShapeId) -> Option<&[usize]> {
    match frames.get(id.0) {
        None | Some(Frame::Unseen | Frame::Member) => Some(&[]),
        Some(Frame::One(chain)) => Some(chain),
        Some(Frame::Many) => None,
    }
}

/// Whether the deliverable moves `a` and `b` alike.
fn same_frame(frames: &[Frame], a: ShapeId, b: ShapeId) -> bool {
    let of_a = chain(frames, a);
    of_a.is_some() && of_a == chain(frames, b)
}

/// Whether one of the deliverables holds the shape.
fn is_seen(frames: &[Frame], id: ShapeId) -> bool {
    !matches!(frames.get(id.0), None | Some(Frame::Unseen))
}

/// Whether obligation `o` is CONSERVATIVE when measured on a mechanism's assembly CHECK
/// VIEW ([`crate::mechanism::check_view`]: printed threads as their major / root
/// cylinders, screwed parts as their turn envelopes — never less material than the real
/// parts, at every angle of a screwed part at once). Exactly three forms are:
///
/// - a LOWER bound on a clearance, `clearance(a, b) >= x` (or `> x`): more material only
///   shrinks the gap, so a pass on the view is a pass on the real parts;
/// - an UPPER bound on a PAIR's interference, `interference(a, b) <= v` (or `< v`): more
///   material only grows the overlap;
/// - an UPPER bound on a layout's interference, `interference(x) <= v` (or `< v`): the same,
///   pair by pair.
///
/// A `screw`'s two parts overlap on the view by construction (the screw's envelope cylinder
/// in its hole's minor bore): there they are measured outside the screw's thread exemption,
/// as the collision check measures them ([`Poses`]). Every other obligation — the opposite
/// bounds, `==`, `volume` / `mass` / `weight` (they would measure the wrong solid), every
/// FEM metric (a thread-less cylinder is stiffer than the real screw), an unstructured
/// predicate — could pass on the view and fail on the real parts, so it is measured on the
/// real design.
pub fn conservative_on_check_view(o: &Obligation) -> bool {
    o.predicate.as_ref().is_some_and(|p| match p.metric {
        Metric::Clearance => matches!(p.op, CompareOp::Ge | CompareOp::Gt),
        Metric::Interference | Metric::InterferenceWithin => {
            matches!(p.op, CompareOp::Le | CompareOp::Lt)
        }
        _ => false,
    })
}

/// Where [`discharge_with_check_view`] measures an obligation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Side {
    /// On the check view only.
    View,
    /// On the real parts only.
    Real,
    /// On both, the worse verdict reported: a `clearance(a, b) >= x` between a `screw`'s
    /// two parts — the view measures the screwed part at every angle outside its thread
    /// zone, the real parts the thread's own gap (the same at every angle).
    Both,
}

/// The `(hole part, screwed part)` member shapes of every `screw` connector in the
/// deliverables `roots` (the design's one inferred root when empty), deduplicated.
fn screw_member_pairs(
    design: &Design,
    roots: &[crate::ir::ShapeId],
) -> Vec<(crate::ir::ShapeId, crate::ir::ShapeId)> {
    let graphs: Vec<crate::assembly::AssemblyGraph> = if roots.is_empty() {
        vec![crate::assembly::build_graph(design)]
    } else {
        roots
            .iter()
            .map(|&r| crate::assembly::build_graph(&design.scoped_to(r)))
            .collect()
    };
    let mut out: Vec<(crate::ir::ShapeId, crate::ir::ShapeId)> = Vec::new();
    for g in &graphs {
        for e in &g.edges {
            if !design
                .connectors
                .get(e.connector)
                .is_some_and(|c| c.kind.screw().is_some())
            {
                continue;
            }
            if let (Some(a), Some(b)) = (g.parts.get(e.a), g.parts.get(e.b)) {
                if !out.contains(&(a.shape, b.shape)) {
                    out.push((a.shape, b.shape));
                }
            }
        }
    }
    out
}

/// Whether obligation `o` measures a `screw` connector's two parts against each other (one
/// operand holds the hole part, the other the screwed part; `pairs` from
/// [`screw_member_pairs`]). On the check view the screw is its major cylinder and its hole
/// the minor bore — they overlap by construction — so the view measures them outside the
/// screw's thread zone, and a clearance between them is also measured on the real parts
/// ([`Side::Both`]).
fn reads_a_screw_pair(
    design: &Design,
    pairs: &[(crate::ir::ShapeId, crate::ir::ShapeId)],
    o: &Obligation,
) -> bool {
    let Some(p) = &o.predicate else {
        return false;
    };
    let (la, lb) = (
        crate::assembly::leaf_members(design, p.a),
        crate::assembly::leaf_members(design, p.b),
    );
    pairs
        .iter()
        .any(|(h, s)| (la.contains(h) && lb.contains(s)) || (la.contains(s) && lb.contains(h)))
}

/// [`discharge_with`] for any design, a MECHANISM design included
/// ([`crate::mounting::applies`]: printed screws or mechanism joints). There, each
/// obligation [`conservative_on_check_view`] is measured on the assembly CHECK VIEW (no
/// helical thread booleaned, every angle of a screwed part at once; a `screw`'s two parts
/// outside its thread zone) — a clearance between a `screw` connector's two parts
/// ([`reads_a_screw_pair`]) on the real parts as well, the worse verdict reported — and
/// every other one on the REAL design — the same parts `datum simulate` measures. One
/// report: the results in the obligations' IR order, the build warnings of both lowerings
/// (each once) and the FEM notes. Any other design, or one whose check view is the design
/// itself (no printed thread), is exactly [`discharge_with`].
pub fn discharge_with_check_view(
    design: &Design,
    backend: &mut impl GeometryBackend,
    opts: &DischargeOptions,
) -> DischargeReport {
    if !crate::mounting::applies(design) {
        return discharge_with(design, backend, opts);
    }
    let design = &*scoped_to_emitted(design, &opts.roots);
    let view = crate::mechanism::check_view(design);
    if view == *design {
        return discharge_with(design, backend, opts);
    }
    let screws = screw_member_pairs(design, &opts.roots);
    let sides: Vec<Side> = design
        .obligations
        .iter()
        .map(|o| {
            if !conservative_on_check_view(o) {
                Side::Real
            } else if o
                .predicate
                .as_ref()
                .is_some_and(|p| p.metric == Metric::Clearance)
                && reads_a_screw_pair(design, &screws, o)
            {
                Side::Both
            } else {
                Side::View
            }
        })
        .collect();
    if sides.iter().all(|&v| v == Side::View) {
        return discharge_with(&view, backend, opts);
    }
    if sides.iter().all(|&v| v == Side::Real) {
        return discharge_with(design, backend, opts);
    }
    let pick = |from: &Design, side: Side| -> Design {
        let mut d = from.clone();
        d.obligations = from
            .obligations
            .iter()
            .zip(&sides)
            .filter(|(_, &v)| v == side || v == Side::Both)
            .map(|(o, _)| o.clone())
            .collect();
        d
    };
    let viewed = discharge_with(&pick(&view, Side::View), backend, opts);
    let real = discharge_with(&pick(design, Side::Real), backend, opts);
    merge_in_order(design, &sides, viewed, real)
}

/// Merge the reports of [`discharge_with_check_view`]'s two halves back into one, in the
/// original order: result `i` is the next one of `viewed` on [`Side::View`], of `real` on
/// [`Side::Real`], and the worse of the next one of each on [`Side::Both`] ([`worst_of`]).
/// Warnings: the view's, then each of the real lowering's not already reported.
fn merge_in_order(
    design: &Design,
    sides: &[Side],
    viewed: DischargeReport,
    real: DischargeReport,
) -> DischargeReport {
    let mut from_view = viewed.results.into_iter();
    let mut from_real = real.results.into_iter();
    let results = sides
        .iter()
        .zip(&design.obligations)
        .filter_map(|(&v, o)| match v {
            Side::View => from_view.next(),
            Side::Real => from_real.next(),
            Side::Both => {
                let both: Vec<ObligationResult> = [from_view.next(), from_real.next()]
                    .into_iter()
                    .flatten()
                    .collect();
                match &o.predicate {
                    Some(pred) => Some(worst_of(
                        both,
                        o,
                        pred,
                        "the worse of the check view (the screwed part at every angle, outside its \
                         thread zone) and the real parts (its thread)",
                    )),
                    None => both.into_iter().next(),
                }
            }
        })
        .collect();
    let mut warnings = viewed.warnings;
    for w in real.warnings {
        if !warnings.contains(&w) {
            warnings.push(w);
        }
    }
    let mut notes = viewed.notes;
    notes.extend(real.notes);
    let mut unbuilt = viewed.unbuilt;
    for why in real.unbuilt {
        if !unbuilt.contains(&why) {
            unbuilt.push(why);
        }
    }
    DischargeReport {
        results,
        warnings,
        notes,
        unbuilt,
    }
}

/// The result-cache warning of a FEM run (best effort: never a failure).
fn fem_cache_note(run: &FemCaseRun) -> Option<&str> {
    match &run.outcome {
        FemRunOutcome::Outcome(FemOutcome::Measured(r)) => r.run.cache_warning.as_deref(),
        FemRunOutcome::Outcome(FemOutcome::Indeterminate(i)) => match i.as_ref() {
            FemIndeterminate::NonConverged { run, .. } => run.cache_warning.as_deref(),
            _ => None,
        },
        _ => None,
    }
}

/// `v` with 3 significant figures (display only).
fn sig3(v: f64) -> String {
    if !v.is_finite() {
        return crate::ir::format_value(v);
    }
    crate::ir::format_value(round_sig(v, 3))
}

/// One singular edge peak in words: `member `low`: joint edge at (…) mm, 23.4 MPa vs
/// 50 MPa (xy check), implies safety factor 0.56 (grew 27 % under refinement)`.
pub fn fem_edge_peak_text(p: &crate::geom::FemEdgePeak) -> String {
    let sf = &p.safety_factor;
    format!(
        "{}{} at {}, {} MPa vs {} MPa ({} check), implies safety factor {} (grew {} % \
         under mesh refinement)",
        p.member
            .as_ref()
            .map_or(String::new(), |m| format!("member `{m}`: ")),
        p.edge.label(),
        fmt_point(&sf.location),
        sig3(sf.stress),
        sig3(sf.strength),
        sf.mode.label(),
        sig3(sf.value),
        sig3(100.0 * p.growth)
    )
}

/// `; governed at a fixture edge (its peak settled under refinement)` /
/// `; governed at a joint edge (hot-spot stress: …)` — where a governing value next to
/// an edge came from.
pub fn fem_governing_edge_text(g: crate::geom::FemGoverningEdge) -> String {
    if g.hot_spot {
        format!(
            "; governed at a {} (hot-spot stress: the field outside its singular peak \
             extrapolated to the edge)",
            g.edge.label()
        )
    } else {
        format!(
            "; governed at a {} (its peak settled under mesh refinement)",
            g.edge.label()
        )
    }
}

/// `W0816` — a MEASURED case's singular edge peaks (stress peaks at an idealized clamp /
/// tie / contact edge or a sharp re-entrant corner that GREW under mesh refinement):
/// they do not govern the safety factor (evaluated away from them, the usual
/// engineering practice), but each one that implies a lower safety factor is reported
/// with its location and value. A warning that never changes a status or the exit code.
pub fn fem_edge_peak_warning(design: &Design, run: &FemCaseRun) -> Option<crate::diag::Diagnostic> {
    let FemRunOutcome::Outcome(FemOutcome::Measured(r)) = &run.outcome else {
        return None;
    };
    if r.edge_peaks.is_empty() {
        return None;
    }
    let span = design.fem_cases.get(run.id.0)?.span;
    let peaks: Vec<String> = r.edge_peaks.iter().map(fem_edge_peak_text).collect();
    let n = peaks.len();
    Some(
        crate::diag::Diagnostic::warning(
            format!(
                "load case `{}` (part `{}`): {n} singular edge peak{} not counted in the \
                 safety factor {} (it is evaluated away from them): {} — the stress at such \
                 an edge grows without bound as the mesh is refined, so its value is the \
                 mesh's, not the part's; fillet a sharp corner (its finite peak then counts) \
                 or check the real support / joint there",
                run.case,
                run.part,
                if n == 1 { "" } else { "s" },
                sig3(r.safety_factor.value),
                peaks.join("; ")
            ),
            span,
        )
        .with_code("W0816"),
    )
}

/// Discharge ONLY the FEM obligations of `design` against already-run load cases
/// (`datum simulate`, which runs every case once for its table), in IR order. An
/// obligation whose case has no run is INDETERMINATE (`W0804`), never a pass.
pub fn discharge_fem(design: &Design, runs: &[FemCaseRun]) -> DischargeReport {
    let results = design
        .obligations
        .iter()
        .filter_map(|o| {
            let pred = o.predicate.as_ref()?;
            let id = pred.metric.fem_case()?;
            let reference = pred
                .reference
                .and_then(|r| r.metric.fem_case())
                .and_then(|rid| runs.iter().find(|r| r.id == rid));
            Some(match runs.iter().find(|r| r.id == id) {
                Some(run) => fem_obligation_result(design, o, pred, run, reference),
                None => fem_indeterminate(
                    o,
                    pred,
                    "W0804",
                    "internal: the load case was not run".to_string(),
                ),
            })
        })
        .collect();
    DischargeReport {
        results,
        warnings: Vec::new(),
        notes: Vec::new(),
        ..DischargeReport::default()
    }
}

/// Whether `design` has any FEM obligation (a structured `safety_factor` /
/// `max_deflection` predicate) — the condition for plain `build`/`verify` to exit 3.
pub fn has_fem_obligations(design: &Design) -> bool {
    design.obligations.iter().any(|o| {
        o.predicate
            .as_ref()
            .is_some_and(|p| p.metric.fem_case().is_some())
    })
}

/// A FEM obligation plain `build`/`verify` did not run (D5): INDETERMINATE, `W0800`.
fn fem_not_run(obligation: &Obligation, pred: &ObligationPredicate) -> ObligationResult {
    fem_indeterminate(obligation, pred, "W0800", FEM_NOT_RUN.to_string())
}

fn fem_indeterminate(
    obligation: &Obligation,
    pred: &ObligationPredicate,
    code: &'static str,
    detail: String,
) -> ObligationResult {
    ObligationResult {
        status: Status::Indeterminate,
        description: obligation.description.clone(),
        target: obligation.target.clone(),
        measured: None,
        threshold: Some(pred.threshold.value),
        metric: Some(pred.metric),
        detail,
        span: pred.span,
        code: Some(code),
    }
}

/// The code of an INDETERMINATE FEM outcome (`W0801`–`W0804`, `W0806`, `W0807`,
/// `W0809`).
pub fn fem_indeterminate_code(i: &FemIndeterminate) -> &'static str {
    match i {
        FemIndeterminate::NoKernel { .. }
        | FemIndeterminate::ToolMissing { .. }
        | FemIndeterminate::ToolUnusable { .. } => "W0801",
        FemIndeterminate::NonConverged { .. } => "W0802",
        FemIndeterminate::Timeout { .. } | FemIndeterminate::ElementCap { .. } => "W0803",
        FemIndeterminate::MeshFailed { .. }
        | FemIndeterminate::SolverFailed { .. }
        | FemIndeterminate::Failed { .. } => "W0804",
        // A real region (positive exact overlap) the mesh cannot resolve: the mesh
        // size, not the case, is at fault.
        FemIndeterminate::RegionUnderResolved { .. } => "W0806",
        // An assembly's contact solve that never settled: not a source defect.
        FemIndeterminate::ContactNotConverged { .. } => "W0807",
        // A fastener the mesh could not preload: the mesh size, not the case, is at
        // fault — and a joint without its clamping is no measurement.
        FemIndeterminate::PreloadNotApplied { .. } => "W0809",
    }
}

/// The reason + fix of an INDETERMINATE FEM outcome in one line (the tool variants'
/// messages carry their install hint already).
pub fn fem_indeterminate_detail(i: &FemIndeterminate) -> String {
    match i {
        FemIndeterminate::ToolMissing { .. } | FemIndeterminate::ToolUnusable { .. } => {
            i.to_string()
        }
        _ => format!("{i}; fix: {}", i.hint()),
    }
}

/// The code of a defective FEM case (`E0801`–`E0810`).
pub fn fem_invalid_code(e: &FemInvalid) -> &'static str {
    match e {
        FemInvalid::NoFixture => "E0801",
        FemInvalid::NoLoad => "E0802",
        FemInvalid::InvalidInput { .. } => "E0803",
        FemInvalid::EmptyRegion { .. } => "E0806",
        FemInvalid::BadRegion { .. } => "E0807",
        FemInvalid::LoadAbsorbedByFixture { .. } => "E0808",
        FemInvalid::Unconstrained { .. } => "E0809",
        FemInvalid::ExclusionCoversModel { .. } => "E0810",
        FemInvalid::Fastener { .. } => "E0817",
    }
}

/// The `fixture(...)` / `force(...)` call of the region `name` of load case `id`.
pub fn fem_region_span(
    design: &Design,
    id: FemCaseId,
    kind: FemRegionKind,
    name: &str,
) -> Option<Span> {
    let lc = design.fem_cases.get(id.0)?;
    match kind {
        FemRegionKind::Fixture => lc.fixtures.iter().find(|f| f.name == name).map(|f| f.span),
        FemRegionKind::Force => lc.forces.iter().find(|f| f.name == name).map(|f| f.span),
    }
}

/// Where a defective FEM case is fixed: the named region's `fixture(...)` /
/// `force(...)` call for a region defect, else the `load_case(...)` call.
pub fn fem_invalid_span(design: &Design, id: FemCaseId, e: &FemInvalid) -> Option<Span> {
    let lc = design.fem_cases.get(id.0)?;
    let span = match e {
        FemInvalid::EmptyRegion { kind, name } | FemInvalid::BadRegion { kind, name, .. } => {
            fem_region_span(design, id, *kind, name)
        }
        FemInvalid::LoadAbsorbedByFixture { name, .. } => {
            fem_region_span(design, id, FemRegionKind::Force, name)
        }
        _ => None,
    };
    Some(span.unwrap_or(lc.span))
}

/// Where an INDETERMINATE FEM case points: the under-resolved region's call
/// (`W0806`), else the `load_case(...)` call.
pub fn fem_indeterminate_span(
    design: &Design,
    id: FemCaseId,
    i: &FemIndeterminate,
) -> Option<Span> {
    let lc = design.fem_cases.get(id.0)?;
    let span = match i {
        FemIndeterminate::RegionUnderResolved { kind, name, .. } => {
            fem_region_span(design, id, *kind, name)
        }
        _ => None,
    };
    Some(span.unwrap_or(lc.span))
}

/// Whether `op` bounds `metric` from the side FEM can PROVE. Every FEM value is a
/// safe-side envelope — the stress an upper bound, so the safety factor a LOWER bound;
/// the deflection an UPPER bound — which proves `safety_factor >= x` (`>`) and
/// `max_deflection <= y` (`<`) and nothing else: `safety_factor <= x`, `==`, or
/// `max_deflection >= y` could PASS on a value the refined mesh contradicts. The
/// evaluator rejects the other directions (`E0805`); discharge never passes them.
pub fn fem_op_is_sound(metric: Metric, op: CompareOp) -> bool {
    match metric {
        Metric::SafetyFactor(_) => matches!(op, CompareOp::Ge | CompareOp::Gt),
        Metric::MaxDeflection(_) | Metric::JointGap(_) => {
            matches!(op, CompareOp::Le | CompareOp::Lt)
        }
        Metric::Clearance
        | Metric::Interference
        | Metric::InterferenceWithin
        | Metric::SpringForce(_)
        | Metric::SpringTorque(_)
        | Metric::StopReaction(_)
        | Metric::DriveForce(..)
        | Metric::DriveTorque(..) => true,
        // (Physical properties are judged per part at discharge: a sparse-infill FDM
        // part's solid mass is only an upper bound — see `discharge_physical`.)
        Metric::Volume | Metric::Mass | Metric::Weight => true,
    }
}

/// A MEASURED case whose response is numerically ZERO under a nonzero load — loads
/// that cancel each other in a way the check-time `E0802` cannot see (two coincident
/// regions pushing against each other): `Some(why)`. Such a case is never a measurement
/// (A8: a ~0 MPa result never passes). Judged against the largest applied traction
/// `|F| / area` of the case's forces: the stresses are at least of that order where the
/// load acts, so a peak below a millionth of it is numerical noise.
pub fn fem_null_response(r: &FemReport) -> Option<String> {
    let norm = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if r.run.forces.is_empty() {
        return None;
    }
    let total: f64 = r.run.forces.iter().map(|f| norm(f.applied)).sum();
    if total <= 0.0 {
        return Some("no force reached the part (every applied force is zero)".to_string());
    }
    let traction = r
        .run
        .forces
        .iter()
        .filter(|f| f.area > 0.0)
        .map(|f| norm(f.applied) / f.area)
        .fold(0.0, f64::max);
    let floor = 1e-6 * traction;
    if traction > 0.0 && r.max_von_mises.value <= floor && r.max_interlayer.value <= floor {
        return Some(format!(
            "the stress is numerically zero (max von Mises {:e} MPa) under an applied traction \
             of {} MPa: the loads cancel each other (e.g. opposite forces on coincident \
             regions) — never a measurement",
            r.max_von_mises.value,
            trim(traction)
        ));
    }
    None
}

/// The deflection of a case from its two mesh levels (`coarse` at `h`, `refined` at
/// `0.6 h`): `None` when it grows beyond [`crate::geom::FEM_DEFLECTION_TOLERANCE`] (not
/// converged), else the envelope (the larger level) and whether it is a mesh-limited
/// UPPER bound (it shrank beyond the tolerance).
fn deflection_envelope(coarse: f64, refined: f64) -> Option<(f64, bool)> {
    let tol = crate::geom::FEM_DEFLECTION_TOLERANCE;
    if !(coarse > 0.0 && refined.is_finite() && refined <= coarse * (1.0 + tol)) {
        return None;
    }
    Some((coarse.max(refined), refined < coarse * (1.0 - tol)))
}

/// A `max_deflection <=` obligation on a case whose STRESS did not converge (a sharp
/// corner) but whose deflection did: decided on the envelope of both mesh levels.
fn fem_deflection_despite_stress(
    obligation: &Obligation,
    pred: &ObligationPredicate,
    case: &str,
    levels: &crate::geom::FemRun,
) -> ObligationResult {
    let (c, f) = (levels.coarse.max_deflection, levels.refined.max_deflection);
    let Some((measured, upper)) = deflection_envelope(c, f) else {
        return fem_indeterminate(
            obligation,
            pred,
            "W0802",
            format!(
                "load case `{case}`: its stress did not converge and its max deflection grows \
                 under mesh refinement ({} -> {} mm); give it a smaller mesh size",
                trim(c),
                trim(f)
            ),
        );
    };
    let mut status = evaluate_predicate(measured, pred);
    let mut code = None;
    let mut detail = verdict_detail(status, [measured; 2], pred);
    if status == Status::Fail && upper {
        status = Status::Indeterminate;
        code = Some("W0805");
        detail = format!(
            "measured max deflection {}mm is a mesh-limited UPPER bound (it shrank under mesh \
             refinement) that violates the required {} {}mm: give `load_case` a smaller mesh \
             size to decide",
            trim(measured),
            pred.op.symbol(),
            trim(pred.threshold.value)
        );
    }
    ObligationResult {
        status,
        description: obligation.description.clone(),
        target: obligation.target.clone(),
        measured: Some(measured),
        threshold: Some(pred.threshold.value),
        metric: Some(pred.metric),
        detail: format!(
            "{detail} — load case `{case}` (the envelope of {} mm at h = {} mm and {} mm at h = \
             {} mm; its STRESS did not converge — a sharp corner — so no safety factor is \
             claimed)",
            trim(c),
            trim(levels.coarse.mesh_size),
            trim(f),
            trim(levels.refined.mesh_size)
        ),
        span: pred.span,
        code,
    }
}

/// Decide one FEM obligation against its case's run (see the module docs' lattice and
/// [`crate::geom::fem`]): MEASURED → PASS / FAIL on the safety factor or the max
/// deflection (a FAIL whose value is a mesh-limited bound is INDETERMINATE `W0805`: the
/// bound is on the safe side for a PASS only; a numerically zero response is
/// INDETERMINATE `W0804`; only the provable directions `safety_factor >=` /
/// `max_deflection <=` ever decide, [`fem_op_is_sound`]); INDETERMINATE →
/// INDETERMINATE with the reason (`W0801`–`W0804`, `W0806`); a defective case → FAIL
/// with its `E08xx` at the region / load case to fix (never a ~0 MPa pass, A8).
pub fn fem_obligation_result(
    design: &Design,
    obligation: &Obligation,
    pred: &ObligationPredicate,
    run: &FemCaseRun,
    reference: Option<&FemCaseRun>,
) -> ObligationResult {
    let case = &run.case;
    // A FEM COMPARISON: the threshold is `scale ×` the reference case's measurement —
    // its SMALLER mesh level (a lower estimate of its deflection), so a compared value
    // the mesh overstates can never pass against a reference the mesh understates.
    let resolved;
    let pred = match pred.reference {
        None => pred,
        Some(r) => {
            let why = |detail: String| fem_indeterminate(obligation, pred, "W0804", detail);
            let Some(ref_run) = reference else {
                return why("internal: the reference load case was not run".to_string());
            };
            // The reference needs only its DEFLECTION: a stress that did not converge
            // (a sharp corner of the one-piece part) does not stop a stiffness comparison.
            let levels = match &ref_run.outcome {
                FemRunOutcome::Outcome(FemOutcome::Measured(rep)) => &rep.run,
                FemRunOutcome::Outcome(FemOutcome::Indeterminate(i)) => match i.as_ref() {
                    FemIndeterminate::NonConverged { quantity, run, .. }
                        if *quantity != crate::geom::FemQuantity::MaxDeflection =>
                    {
                        run.as_ref()
                    }
                    other => {
                        return fem_indeterminate(
                            obligation,
                            pred,
                            fem_indeterminate_code(other),
                            format!(
                                "the reference load case `{}`: {}; left indeterminate",
                                ref_run.case,
                                fem_indeterminate_detail(other)
                            ),
                        );
                    }
                },
                FemRunOutcome::Outcome(FemOutcome::Invalid(e)) => {
                    return why(format!(
                        "the reference load case `{}` is defective: {e} ({})",
                        ref_run.case,
                        fem_invalid_code(e)
                    ))
                }
                FemRunOutcome::Failed(msg) => {
                    return why(format!(
                        "the reference load case `{}` could not run: {msg}",
                        ref_run.case
                    ))
                }
            };
            let (c, f) = (levels.coarse.max_deflection, levels.refined.max_deflection);
            // The reference's deflection must have converged (it grows ≤ 5 %).
            if !(c > 0.0 && f <= c * (1.0 + crate::geom::FEM_DEFLECTION_TOLERANCE)) {
                return fem_indeterminate(
                    obligation,
                    pred,
                    "W0802",
                    format!(
                        "the reference load case `{}`: its max deflection grows under mesh \
                         refinement ({} -> {} mm); give it a smaller mesh size",
                        ref_run.case,
                        trim(c),
                        trim(f)
                    ),
                );
            }
            let base = c.min(f);
            let mut p = pred.clone();
            p.threshold = crate::units::Quantity::mm(r.scale * base);
            p.reference = None;
            resolved = p;
            &resolved
        }
    };
    if !fem_op_is_sound(pred.metric, pred.op) {
        // The evaluator rejects these (E0805); never decide one here.
        return fem_indeterminate(
            obligation,
            pred,
            "W0804",
            format!(
                "load case `{case}`: `{} {}` cannot be proven by FEM (a safe-side bound only \
                 proves `safety_factor >=` / `max_deflection <=`, E0805); left indeterminate",
                pred.metric.name(),
                pred.op.symbol()
            ),
        );
    }
    let outcome = match &run.outcome {
        FemRunOutcome::Failed(msg) => {
            return fem_indeterminate(
                obligation,
                pred,
                "W0804",
                format!("load case `{case}`: FEM could not run: {msg}; left indeterminate"),
            )
        }
        FemRunOutcome::Outcome(o) => o,
    };
    // A DEFLECTION needs only the deflection: a stress that did not converge (a sharp
    // corner — infinite in theory, finite deflection) does not stop a `max_deflection <=`
    // obligation, as it does not stop the reference of a comparison. Its value is the
    // envelope of both mesh levels and must itself have converged (it grows ≤ 5 %).
    if let FemOutcome::Indeterminate(i) = outcome {
        if let FemIndeterminate::NonConverged {
            quantity,
            run: levels,
            ..
        } = i.as_ref()
        {
            if matches!(pred.metric, Metric::MaxDeflection(_))
                && *quantity != crate::geom::FemQuantity::MaxDeflection
            {
                return fem_deflection_despite_stress(obligation, pred, case, levels);
            }
        }
    }
    let report = match outcome {
        FemOutcome::Indeterminate(i) => {
            let mut r = fem_indeterminate(
                obligation,
                pred,
                fem_indeterminate_code(i),
                format!(
                    "load case `{case}`: {}; left indeterminate, not silently passed",
                    fem_indeterminate_detail(i)
                ),
            );
            // An under-resolved region points at the region to resize.
            if let FemIndeterminate::RegionUnderResolved { kind, name, .. } = i.as_ref() {
                if let Some(span) = fem_region_span(design, run.id, *kind, name) {
                    r.span = span;
                }
            }
            return r;
        }
        FemOutcome::Invalid(e) => {
            return ObligationResult {
                status: Status::Fail,
                description: obligation.description.clone(),
                target: obligation.target.clone(),
                measured: None,
                threshold: Some(pred.threshold.value),
                metric: Some(pred.metric),
                detail: format!("load case `{case}`: {e}"),
                span: fem_invalid_span(design, run.id, e).unwrap_or(pred.span),
                code: Some(fem_invalid_code(e)),
            }
        }
        FemOutcome::Measured(r) => r,
    };
    if let Some(why) = fem_null_response(report) {
        return fem_indeterminate(
            obligation,
            pred,
            "W0804",
            format!("load case `{case}`: {why}; left indeterminate, not silently passed"),
        );
    }
    let (measured, upper, at) = match pred.metric {
        Metric::JointGap(_) => {
            let Some(asm) = report.assembly.as_ref() else {
                return fem_indeterminate(
                    obligation,
                    pred,
                    "W0804",
                    format!("load case `{case}` is not an assembly case: it has no joint (E0816)"),
                );
            };
            // A gap nothing measured is no `0 mm`: no contact joint has faces that
            // touch in the design on both levels (more play than the closed gap, nothing
            // within the contact distance, or every joint tied — a tied face never opens).
            let Some(g) = asm.joint_gap.as_ref() else {
                let contact = asm.joints.iter().filter(|j| !j.tied).count();
                return fem_indeterminate(
                    obligation,
                    pred,
                    "W0808",
                    format!(
                        "load case `{case}`: no joint gap was measured — {}; `joint_gap` \
                         measures how far faces that TOUCH in the design (a modelled play of \
                         at most 0.1 mm, or a third of the contact distance when less) open, \
                         so there was nothing to measure; left indeterminate, \
                         not silently passed (model the joint's faces touching, or drop the \
                         obligation)",
                        if asm.joints.is_empty() {
                            "no faces of two members lie within the contact distance (no \
                             joint was found)"
                                .to_string()
                        } else if contact == 0 {
                            "every joint is tied (a tied face never opens)".to_string()
                        } else {
                            format!(
                                "no face of its {contact} contact joint{} touches in the \
                                 design on both mesh levels (every face pair has more play)",
                                if contact == 1 { "" } else { "s" }
                            )
                        }
                    ),
                );
            };
            (
                g.value,
                matches!(
                    report.bound,
                    FemBound::MeshLimitedUpperBound {
                        deflection: true,
                        ..
                    }
                ),
                format!("at {}", fmt_point(&g.location)),
            )
        }
        Metric::MaxDeflection(_) => (
            report.max_deflection.value,
            matches!(
                report.bound,
                FemBound::MeshLimitedUpperBound {
                    deflection: true,
                    ..
                }
            ),
            format!("at {}", fmt_point(&report.max_deflection.location)),
        ),
        _ => {
            let sf = &report.safety_factor;
            let upper = match (report.bound, sf.mode) {
                (FemBound::MeshLimitedUpperBound { von_mises, .. }, FemStressMode::InPlane) => {
                    von_mises
                }
                (FemBound::MeshLimitedUpperBound { interlayer, .. }, _) => interlayer,
                (FemBound::Settled, _) => false,
            };
            (
                sf.value,
                upper,
                format!(
                    "{} check, {} MPa vs {} MPa at {}, {} zone",
                    sf.mode.label(),
                    trim(sf.stress),
                    trim(sf.strength),
                    fmt_point(&sf.location),
                    match sf.zone {
                        crate::geom::FemZone::Shell => "shell",
                        crate::geom::FemZone::Infill => "infill",
                    }
                ),
            )
        }
    };
    let mut status = evaluate_predicate(measured, pred);
    let mut code = None;
    let mut detail = verdict_detail(status, [measured; 2], pred);
    if status == Status::Fail && upper {
        status = Status::Indeterminate;
        code = Some("W0805");
        // A safety factor from an upper-bound stress is a LOWER bound; a deflection
        // envelope is an UPPER bound. Either way the true value may still satisfy it.
        let bound = match pred.metric {
            Metric::SafetyFactor(_) => "LOWER bound (its stress shrank under mesh refinement",
            _ => "UPPER bound (it shrank under mesh refinement",
        };
        detail = format!(
            "measured {} {}{} is a mesh-limited {bound}, so the larger base-mesh value was \
             used) that violates the required {} {}{}: it may still pass on a finer mesh — \
             give `load_case` a smaller mesh size to decide",
            pred.metric.name(),
            trim(measured),
            pred.metric.unit(),
            pred.op.symbol(),
            trim(pred.threshold.value),
            pred.metric.unit()
        );
    }
    let mut notes = format!(" — load case `{case}` ({at}");
    if report.bound.is_upper_bound() {
        notes.push_str("; mesh-limited upper bound");
    }
    if matches!(pred.metric, Metric::SafetyFactor(_)) {
        if let Some(g) = report.governing_edge {
            notes.push_str(&fem_governing_edge_text(g));
        }
        let n = report.edge_peaks.len();
        if n > 0 {
            notes.push_str(&format!(
                "; {n} singular edge peak{} not counted (W0816), the lowest implying {}",
                if n == 1 { "" } else { "s" },
                sig3(
                    report
                        .edge_peaks
                        .iter()
                        .map(|p| p.safety_factor.value)
                        .fold(f64::INFINITY, f64::min)
                )
            ));
        }
    }
    notes.push(')');
    detail.push_str(&notes);
    ObligationResult {
        status,
        description: obligation.description.clone(),
        target: obligation.target.clone(),
        measured: Some(measured),
        threshold: Some(pred.threshold.value),
        metric: Some(pred.metric),
        detail,
        span: pred.span,
        code,
    }
}

/// `(x, y, z) mm` with three decimals (deterministic).
fn fmt_point(p: &[f64; 3]) -> String {
    format!("({:.3}, {:.3}, {:.3}) mm", p[0], p[1], p[2])
}

/// Discharge a single obligation against the (already-built) placed geometry.
fn discharge_one(
    obligation: &Obligation,
    placements: &Placements,
    backend: &mut impl GeometryBackend,
) -> ObligationResult {
    // (1) Unsupported predicate (no structured form): indeterminate, never pass.
    let Some(pred) = &obligation.predicate else {
        return ObligationResult {
            status: Status::Indeterminate,
            description: obligation.description.clone(),
            target: obligation.target.clone(),
            measured: None,
            threshold: None,
            metric: None,
            detail: format!(
                "unsupported obligation predicate (no measurement defined for `{}`); \
                 left indeterminate, not silently passed",
                obligation.description
            ),
            span: obligation.span,
            code: None,
        };
    };

    // (2) Resolve each referenced part to its PLACED handle.
    let (Some(ha), Some(hb)) = (
        placement_of(placements, pred.a),
        placement_of(placements, pred.b),
    ) else {
        return ObligationResult {
            status: Status::Indeterminate,
            description: obligation.description.clone(),
            target: obligation.target.clone(),
            measured: None,
            threshold: Some(pred.threshold.value),
            metric: Some(pred.metric),
            detail: "could not resolve a referenced part to built geometry; left indeterminate"
                .to_string(),
            span: pred.span,
            code: None,
        };
    };

    // (3) Measure with the metric's backend primitive.
    let measurement = measure(pred.metric, ha, hb, backend);
    let (measured, status) = match decided(measurement, |v| evaluate_between(v, pred)) {
        Ok(decided) => decided,
        Err(GeometryError { message, .. }) => {
            // (3a) Backend error (incl. the no-OCCT stub): indeterminate.
            return ObligationResult {
                status: Status::Indeterminate,
                description: obligation.description.clone(),
                target: obligation.target.clone(),
                measured: None,
                threshold: Some(pred.threshold.value),
                metric: Some(pred.metric),
                detail: format!(
                    "could not measure {}: {}; left indeterminate, not silently passed",
                    pred.metric.name(),
                    message
                ),
                span: pred.span,
                code: None,
            };
        }
    };

    decided_obligation(obligation, pred, measured, status)
}

/// Decide pass/fail/near-boundary for a pose or a kernel measurement.
fn measured_obligation(
    obligation: &Obligation,
    pred: &ObligationPredicate,
    measured: f64,
) -> ObligationResult {
    let status = evaluate_predicate(measured, pred);
    decided_obligation(obligation, pred, [measured; 2], status)
}

/// The result of an obligation that a value between two others decides.
fn decided_obligation(
    obligation: &Obligation,
    pred: &ObligationPredicate,
    measured: [f64; 2],
    status: Status,
) -> ObligationResult {
    let detail = verdict_detail(status, measured, pred);
    ObligationResult {
        status,
        description: obligation.description.clone(),
        target: obligation.target.clone(),
        measured: Some(nearer_end(measured, pred.threshold.value)),
        threshold: Some(pred.threshold.value),
        metric: Some(pred.metric),
        detail,
        span: pred.span,
        code: None,
    }
}

/// How many overlapping pairs a report lists.
const WITHIN_PAIRS_LISTED: usize = 5;

/// Discharge `interference(x) <op> threshold` on `x`'s placed handle `h` (the lowering's own
/// compound, nested like the union tree): the volume the solids of `x` share pair by pair, and —
/// when any do — the largest overlapping pairs BY NAME (the members of the union they lie in,
/// [`crate::step_names`]) and where they meet.
fn layout_result(
    design: &Design,
    obligation: &Obligation,
    pred: &ObligationPredicate,
    h: Handle,
    backend: &mut impl GeometryBackend,
) -> ObligationResult {
    match backend.interference_within(h) {
        Ok(pairs) => {
            let tree = crate::step_names::named_tree(design, pred.a, "");
            within_result(obligation, pred, &pairs, tree.as_ref(), None)
        }
        Err(e) => indeterminate_obligation(
            obligation,
            &format!(
                "could not measure {}: {}; left indeterminate, not silently passed",
                pred.metric.name(),
                e.message
            ),
        ),
    }
}

/// The result of `interference(x) <op> threshold` from its overlapping solid pairs (`tree`
/// names their compound paths; `None` numbers them). `unproven`: why a PASS is not proven
/// (a screw's overlap inside its thread zone that cannot be shown to be its thread's) — the
/// PASS is then INDETERMINATE.
fn within_result(
    obligation: &Obligation,
    pred: &ObligationPredicate,
    pairs: &[crate::geom::SolidOverlap],
    tree: Option<&crate::step_names::NamedNode>,
    unproven: Option<&str>,
) -> ObligationResult {
    let volume: f64 = pairs.iter().map(|p| p.volume).sum();
    let error: f64 = pairs.iter().map(|p| p.error).sum();
    let measured @ [low, high] = match error > 0.0 {
        true => [(volume - error).max(0.0), volume + error],
        false => [volume; 2],
    };
    let mut status = evaluate_between(measured, pred);
    let mut detail = verdict_detail(status, measured, pred);
    let one_number = trim(low) == trim(high);
    if status == Status::Indeterminate && !one_number {
        detail = format!(
            "{} is only known to lie between {} and {}{unit}, on both sides of the required {} \
             {}{unit}; left indeterminate, not silently passed",
            pred.metric.name(),
            trim(low),
            trim(high),
            pred.op.symbol(),
            trim(pred.threshold.value),
            unit = pred.metric.unit(),
        );
    }
    let known = one_number || status != Status::Indeterminate;
    if !pairs.is_empty() {
        detail = format!("{detail}; {}", pairs_text(pairs, tree));
    }
    if let (Status::Pass, Some(why)) = (status, unproven) {
        status = Status::Indeterminate;
        detail = format!("{detail}; but {why}: not proven, left indeterminate");
    }
    ObligationResult {
        status,
        description: obligation.description.clone(),
        target: obligation.target.clone(),
        measured: known.then(|| nearer_end(measured, pred.threshold.value)),
        threshold: Some(pred.threshold.value),
        metric: Some(pred.metric),
        detail,
        span: pred.span,
        code: None,
    }
}

/// The overlapping `pairs` in words, the largest ones by name (`tree`, or numbered without it)
/// and place. Solids of one member have its name, so they are numbered as well.
fn pairs_text(pairs: &[SolidOverlap], tree: Option<&crate::step_names::NamedNode>) -> String {
    let number = |path: &[u32]| {
        let steps: Vec<String> = path.iter().map(|i| (i + 1).to_string()).collect();
        format!("solid {}", steps.join("."))
    };
    let names = |p: &SolidOverlap| match tree {
        None => [number(&p.a), number(&p.b)],
        Some(t) => {
            let [(a, in_a), (b, in_b)] = [t.path_split(&p.a), t.path_split(&p.b)];
            if a == b && in_a != in_b {
                [(a, in_a), (b, in_b)].map(|(name, below)| format!("{name} ({})", number(below)))
            } else {
                [a, b]
            }
        }
    };
    let mut order: Vec<usize> = (0..pairs.len()).collect();
    // Largest first; ties keep the kernel's (deterministic) pair order.
    order.sort_by(|&i, &j| pairs[j].volume.total_cmp(&pairs[i].volume).then(i.cmp(&j)));
    let listed: Vec<String> = order
        .iter()
        .take(WITHIN_PAIRS_LISTED)
        .map(|&i| {
            let p = &pairs[i];
            let [a, b] = names(p);
            // (Where a common is not sure, neither is its place.)
            if p.error > NEAR_BOUNDARY_EPSILON.max(1e-5 * p.volume) {
                let (low, high) = ((p.volume - p.error).max(0.0), p.volume + p.error);
                return format!("{a} <-> {b}: {} to {}mm³", trim(low), trim(high));
            }
            format!(
                "{a} <-> {b}: {}mm³ at ({}, {}, {})",
                trim(p.volume),
                trim(p.at[0]),
                trim(p.at[1]),
                trim(p.at[2])
            )
        })
        .collect();
    let more = pairs.len().saturating_sub(WITHIN_PAIRS_LISTED);
    format!(
        "{} overlapping pair{}: {}{}",
        pairs.len(),
        if pairs.len() == 1 { "" } else { "s" },
        listed.join("; "),
        if more > 0 {
            format!("; and {more} more")
        } else {
            String::new()
        }
    )
}

/// The verdict on a value that is only known to lie between two others: `verdict`, where it says the same of
/// both ends and of all between them. (Two ends that miss an `==` on either side do not: between them the
/// threshold is met. Every other verdict changes at the threshold alone.)
pub(crate) fn verdict_between(
    [low, high]: [f64; 2],
    threshold: f64,
    verdict: impl Fn(f64) -> Status,
) -> Status {
    let (at_low, at_high) = (verdict(low), verdict(high));
    let around = at_low == Status::Fail && low < threshold && threshold < high;
    if at_low == at_high && !around {
        at_low
    } else {
        Status::Indeterminate
    }
}

/// [`evaluate_predicate`] of a value between two others.
fn evaluate_between(measured: [f64; 2], pred: &ObligationPredicate) -> Status {
    verdict_between(measured, pred.threshold.value, |v| {
        evaluate_predicate(v, pred)
    })
}

/// What was measured, as the two values it lies between (twice the one, where that is known), and the
/// `verdict` on it. An error where that failed, unless what it could still tell decides
/// ([`GeometryError::between`]).
pub(crate) fn decided(
    measured: GeometryResult<f64>,
    verdict: impl Fn([f64; 2]) -> Status,
) -> GeometryResult<([f64; 2], Status)> {
    let (range, failed) = match measured {
        Ok(v) => ([v; 2], None),
        Err(e) => match e.between {
            Some(range) => (range, Some(e)),
            None => return Err(e),
        },
    };
    match (verdict(range), failed) {
        (Status::Indeterminate, Some(e)) => Err(e),
        (status, _) => Ok((range, status)),
    }
}

/// The end of a range that is nearer to the threshold: the one number that stands for it in a report. It
/// was measured, as a bound. The middle never was.
pub(crate) fn nearer_end([low, high]: [f64; 2], threshold: f64) -> f64 {
    if (low - threshold).abs() <= (high - threshold).abs() {
        low
    } else {
        high
    }
}

/// A value between two others in words: one number, where both read the same.
pub(crate) fn shown_between(measured: [f64; 2], show: impl Fn(f64) -> String) -> String {
    let [low, high] = measured.map(show);
    if low == high {
        low
    } else {
        format!("between {low} and {high}")
    }
}

/// Run the metric's backend measurement (a failure becomes an indeterminate result).
fn measure(
    metric: Metric,
    a: Handle,
    b: Handle,
    backend: &mut impl GeometryBackend,
) -> GeometryResult<f64> {
    let refuse = |why: &str| Err(GeometryError::new(why));
    match metric {
        // The SEPARATION, not the boundary distance: a body wholly inside the other has
        // no clearance (the boundary gap would read positive and pass the obligation).
        Metric::Clearance => backend.separation(a, b),
        Metric::Interference => backend.common_volume(a, b),
        // Measured pair by pair (with the pairs' names) by `discharge_within`.
        Metric::InterferenceWithin => {
            let pairs = backend.interference_within(a)?;
            let volume: f64 = pairs.iter().map(|p| p.volume).sum();
            let error: f64 = pairs.iter().map(|p| p.error).sum();
            if error > 0.0 {
                let why = "no boolean could tell how much is shared";
                Err(GeometryError::new(why).with_between([volume - error, volume + error]))
            } else {
                Ok(volume)
            }
        }
        // FEM metrics never reach here: `discharge_with` routes them to the load-case
        // run. Defensive, never a number.
        Metric::SafetyFactor(_) | Metric::MaxDeflection(_) | Metric::JointGap(_) => {
            refuse("a FEM metric is measured by its load case, not here")
        }
        Metric::SpringForce(_) | Metric::SpringTorque(_) => {
            refuse("spring force requires a spring pose proof")
        }
        Metric::StopReaction(_) | Metric::DriveForce(..) | Metric::DriveTorque(..) => {
            refuse("this metric requires a settled statics proof")
        }
        // Physical properties never reach here: `discharge_with` measures each leaf
        // member on its own (`discharge_physical`). Defensive, never a number.
        Metric::Volume | Metric::Mass | Metric::Weight => {
            refuse("a physical property is measured per part, not here")
        }
    }
}

/// The RELATIVE determinism band of a physical-property measurement (B14): the exact
/// kernel volume is reproducible to far better than one part in a million, and a mass
/// in tonnes is far below the absolute [`NEAR_BOUNDARY_EPSILON`].
pub const PHYSICAL_RELATIVE_EPSILON: f64 = 1e-6;

/// Whether two physical properties are EQUAL: nearer to each other than such a figure is told
/// ([`PHYSICAL_RELATIVE_EPSILON`]). The one rule for a threshold of a `volume`, `mass` or `weight`
/// obligation, for a budget and for two masses held against each other. Nothing equals what is no
/// finite number.
pub fn is_alike(a: f64, b: f64) -> bool {
    let finite = a.is_finite() && b.is_finite();
    finite && (a - b).abs() <= PHYSICAL_RELATIVE_EPSILON * a.abs().max(b.abs())
}

/// The one number to SHOW for a figure that lies between two bounds, where they are alike
/// ([`is_alike`]). Whatever is decided is decided by both bounds.
pub fn shown_as_one((low, high): (f64, f64)) -> Option<f64> {
    is_alike(low, high).then_some(low + 0.5 * (high - low))
}

/// What one discharge has measured for its physical properties, each once. Deterministic
/// (`BTreeMap`s).
struct VolumeMemo {
    /// The emitted deliverables, in the order of their shapes.
    roots: Vec<ShapeId>,
    /// Which shapes are the same geometry ([`same_geometry`]).
    same: Option<Vec<usize>>,
    /// The leaf members, by `same`.
    leaves: std::collections::BTreeMap<usize, Result<Leaf, String>>,
    /// What the members of a body share, by their `same` and where they stand to each other.
    shared: std::collections::BTreeMap<String, Result<Vec<SolidOverlap>, String>>,
    /// The unions of a deliverable, or of a part by itself.
    layouts: std::collections::BTreeMap<ShapeId, std::rc::Rc<Layout>>,
    /// Whether a leaf with unions inside stands in every deliverable as it is measured.
    settled: std::collections::BTreeMap<ShapeId, Result<(), String>>,
}

/// A leaf member by itself.
#[derive(Clone)]
struct Leaf {
    /// The volume of its solids added up (mm³), and how far that may be off.
    volume: f64,
    error: f64,
    /// What its solids share with one another. (The paths start with a 0, for the leaf.)
    pairs: Vec<SolidOverlap>,
}

/// Where the lowering of one shape puts the members of the unions in it.
struct Layout {
    poses: Result<crate::geom::MemberTransforms, String>,
    /// The outermost unions of several members, each as its leaf members.
    unions: Vec<std::collections::BTreeSet<ShapeId>>,
    /// Every shape the lowering builds.
    built: std::collections::BTreeSet<ShapeId>,
}

impl Layout {
    fn new(design: &Design, root: ShapeId) -> Self {
        let mut unions = Vec::new();
        let mut built = std::collections::BTreeSet::new();
        let mut open = vec![root];
        while let Some(id) = open.pop() {
            let Some(shape) = design.shapes.get(id.0).filter(|_| built.insert(id)) else {
                continue;
            };
            if matches!(shape.kind, crate::ir::ShapeKind::Union) {
                let members = crate::assembly::leaf_members(design, id);
                open.extend(&members);
                if members.len() > 1 {
                    unions.push(members.into_iter().collect());
                }
            } else {
                open.extend(&shape.inputs);
            }
        }
        // (Where nothing is placed there is nothing to solve, and nothing that can fail.)
        let poses = if unions.is_empty() || crate::geom::design_is_unplaced(design) {
            Ok(crate::geom::MemberTransforms::default())
        } else {
            crate::geom::MemberTransforms::of_unions(design, Some(root)).map_err(|d| d.message)
        };
        Layout {
            poses,
            unions,
            built,
        }
    }

    /// How `members` stand to the first of them, and where that one stands.
    fn arrangement(&self, members: &[ShapeId]) -> Result<Arrangement, String> {
        use crate::assembly::Transform;
        let poses = self.poses.as_ref().map_err(String::clone)?;
        let at: Vec<Transform> = members.iter().map(|&m| poses.get(m)).collect();
        let first = at.first().copied().unwrap_or(Transform::IDENTITY);
        let back = first.inverse();
        let to_first = |t: Transform| match t == first {
            true => Transform::IDENTITY,
            false => back.compose(&t),
        };
        Ok(Arrangement {
            first,
            to_first: at.into_iter().map(to_first).collect(),
        })
    }
}

struct Arrangement {
    first: crate::assembly::Transform,
    to_first: Vec<crate::assembly::Transform>,
}

impl Arrangement {
    /// Whether the members stand to each other as in `other`, to within the rounding of a solve.
    fn is_like(&self, other: &Arrangement) -> bool {
        let numbers = |a: &Arrangement| -> Vec<f64> {
            let of = |t: &crate::assembly::Transform| [t.rot[0], t.rot[1], t.rot[2], t.trans];
            a.to_first.iter().flat_map(of).flatten().collect()
        };
        let (a, b) = (numbers(self), numbers(other));
        a.len() == b.len() && a.iter().zip(&b).all(|(x, y)| (x - y).abs() <= 1e-9)
    }
}

/// Equal numbers for shapes that are the same geometry when each is lowered by itself: those
/// written alike ([`crate::joint::Canon`]), unless a connector moves the members of a union or a
/// fuse inside one of them.
fn same_geometry(design: &Design) -> Vec<usize> {
    use crate::ir::ShapeKind;
    let canon = crate::joint::Canon::new(design);
    let poses = (!crate::geom::design_is_unplaced(design))
        .then(|| crate::geom::MemberTransforms::new(design, None, false));
    let mut moved: Vec<bool> = Vec::with_capacity(design.shapes.len());
    let mut same = Vec::with_capacity(design.shapes.len());
    for (i, shape) in design.shapes.iter().enumerate() {
        let placed = |id: &ShapeId| {
            let at = poses.as_ref().map(|p| p.get(*id));
            at.is_some_and(|at| at != crate::assembly::Transform::IDENTITY)
        };
        // (An input after its user is not known yet.)
        let here = design.check_view
            || shape.inputs.iter().any(|x| moved.get(x.0) != Some(&false))
            || matches!(shape.kind, ShapeKind::Union | ShapeKind::Fuse)
                && shape.inputs.iter().any(placed);
        moved.push(here);
        same.push(match canon.id(ShapeId(i)) {
            Some(id) if !here => id,
            _ => design.shapes.len() + i,
        });
    }
    same
}

impl VolumeMemo {
    fn new(design: &Design, roots: &[ShapeId]) -> Self {
        let mut roots: Vec<ShapeId> = if roots.is_empty() {
            crate::history::assembly_root(design).into_iter().collect()
        } else {
            roots.to_vec()
        };
        roots.sort_unstable();
        roots.dedup();
        VolumeMemo {
            roots,
            same: None,
            leaves: std::collections::BTreeMap::new(),
            shared: std::collections::BTreeMap::new(),
            layouts: std::collections::BTreeMap::new(),
            settled: std::collections::BTreeMap::new(),
        }
    }

    fn same(&mut self, design: &Design, shape: ShapeId) -> usize {
        let same = self.same.get_or_insert_with(|| same_geometry(design));
        same.get(shape.0)
            .copied()
            .unwrap_or(design.shapes.len() + shape.0)
    }

    fn layout(&mut self, design: &Design, root: ShapeId) -> std::rc::Rc<Layout> {
        self.layouts
            .entry(root)
            .or_insert_with(|| std::rc::Rc::new(Layout::new(design, root)))
            .clone()
    }

    /// The exact kernel volume of the leaf member `shape`, lowered on its own (a volume does not
    /// depend on the placement). An open surface has none.
    fn leaf(
        &mut self,
        design: &Design,
        backend: &mut impl GeometryBackend,
        shape: ShapeId,
    ) -> Result<Leaf, String> {
        self.settled(design, shape)?;
        let key = self.same(design, shape);
        if let Some(hit) = self.leaves.get(&key) {
            return hit.clone();
        }
        let mark = backend.arena_mark();
        let measured = measure_leaf(design, backend, shape);
        let _ = backend.arena_truncate(mark);
        self.leaves.insert(key, measured.clone());
        measured
    }

    /// A leaf is measured as it is lowered by itself. A union inside it (below a `move`) must
    /// then stand as in the deliverables that build the leaf.
    fn settled(&mut self, design: &Design, leaf: ShapeId) -> Result<(), String> {
        if let Some(hit) = self.settled.get(&leaf) {
            return hit.clone();
        }
        let alone = self.layout(design, leaf);
        let mut settled = Ok(());
        for inner in &alone.unions {
            let members: Vec<ShapeId> = inner.iter().copied().collect();
            for root in self.roots.clone() {
                let there = self.layout(design, root);
                if settled.is_ok() && there.built.contains(&leaf) {
                    settled = alone.arrangement(&members).and_then(|here| {
                        if here.is_like(&there.arrangement(&members)?) {
                            Ok(())
                        } else {
                            Err(UNSETTLED_UNION.to_string())
                        }
                    });
                }
            }
        }
        self.settled.insert(leaf, settled.clone());
        settled
    }

    /// How the `members` (two or more) of one body of `parts` stand to each other: as in the
    /// emitted deliverables that put all of them into one union, each arrangement once, and in
    /// none as the part that holds them places them. (A deliverable that holds only some of them
    /// says nothing about how they stand to the others.)
    fn arrangements(
        &mut self,
        design: &Design,
        parts: &[ShapeId],
        members: &[ShapeId],
    ) -> Result<Vec<Arrangement>, String> {
        let mut out: Vec<Arrangement> = Vec::new();
        for root in self.roots.clone() {
            let layout = self.layout(design, root);
            let holds = |u: &std::collections::BTreeSet<_>| members.iter().all(|m| u.contains(m));
            if layout.unions.iter().any(holds) {
                let here = layout.arrangement(members)?;
                if !out.iter().any(|a| a.is_like(&here)) {
                    out.push(here);
                }
            }
        }
        if out.is_empty() {
            let mut layouts = parts.iter().map(|&part| self.layout(design, part));
            let holder = layouts.find(|l| members.iter().all(|m| l.built.contains(m)));
            out.push(holder.ok_or(SPLIT_BODY)?.arrangement(members)?);
        }
        Ok(out)
    }

    /// What the solids of `members` share with one another, in each of the ways they stand to
    /// each other ([`Self::arrangements`]).
    fn shared_ways(
        &mut self,
        design: &Design,
        backend: &mut impl GeometryBackend,
        parts: &[ShapeId],
        members: &[ShapeId],
    ) -> Result<Vec<Vec<SolidOverlap>>, String> {
        self.arrangements(design, parts, members)?
            .iter()
            .map(|at| self.shared(design, backend, members, at))
            .collect()
    }

    /// What the solids of `members` share with one another where they stand as in `at`. The
    /// pairs' paths start with the index of the member.
    fn shared(
        &mut self,
        design: &Design,
        backend: &mut impl GeometryBackend,
        members: &[ShapeId],
        at: &Arrangement,
    ) -> Result<Vec<SolidOverlap>, String> {
        let same: Vec<usize> = members.iter().map(|&m| self.same(design, m)).collect();
        let key = format!("{same:?} {:?}", at.to_first);
        let measured = match self.shared.get(&key) {
            Some(hit) => hit.clone(),
            None => {
                let mark = backend.arena_mark();
                let measured = measure_shared(design, backend, members, &at.to_first);
                let _ = backend.arena_truncate(mark);
                self.shared.insert(key, measured.clone());
                measured
            }
        };
        measured.map(|mut pairs| {
            for p in &mut pairs {
                p.at = at.first.apply(p.at);
            }
            pairs
        })
    }
}

/// Why a part is not measured whose lowering by itself is not what a deliverable holds.
const UNSETTLED_UNION: &str = "connectors place the members of a union inside it, and an emitted \
                               deliverable that holds it places them differently";

/// Why it is not known what the unions of several deliverables share that have a solid in common.
const SPLIT_BODY: &str =
    "two emitted unions have a solid in common, and no deliverable holds all of \
                          their solids";

fn measure_leaf(
    design: &Design,
    backend: &mut impl GeometryBackend,
    shape: ShapeId,
) -> Result<Leaf, String> {
    let (h, _) = crate::geom::lower_shape_to(design, backend, shape).map_err(first_message)?;
    let kernel = |e: crate::geom::GeometryError| e.message;
    let (sum, error) = added_up(backend, h).map_err(kernel)?;
    let mut pairs = backend.volume_overlaps(h).map_err(kernel)?;
    for p in &mut pairs {
        p.a.insert(0, 0);
        p.b.insert(0, 0);
    }
    Ok(Leaf {
        volume: sum,
        error,
        pairs,
    })
}

/// The volume (mm³) of the solids of `h`, added up, and how far it may be off. An error where an open
/// surface in it may add anything. That a mesh which faces inwards adds less than nothing, only
/// [`GeometryBackend::volume_overlaps`] and [`GeometryBackend::volume_adds_up`] say: no volume is known
/// without one of them.
fn added_up(
    backend: &mut (impl GeometryBackend + ?Sized),
    h: Handle,
) -> crate::geom::GeometryResult<(f64, f64)> {
    let no = |why: String| Err(crate::geom::GeometryError::new(why));
    if backend.has_open_surface(h)? {
        return no(
            "it has an open surface (a sheet, or a mesh with a hole), which encloses no volume"
                .to_string(),
        );
    }
    let sum = backend.volume(h)?;
    let error = backend.volume_error(h)?;
    if !(sum.is_finite() && sum >= 0.0) {
        return no(format!("the kernel reported a volume of {sum}"));
    }
    if error.is_nan() || error > PHYSICAL_RELATIVE_EPSILON * sum {
        backend.volume_adds_up(h)?; // (says more, of a mesh that takes all of the sum away)
        return no("it could not be measured closely enough".to_string());
    }
    Ok((sum, error))
}

fn measure_shared(
    design: &Design,
    backend: &mut impl GeometryBackend,
    members: &[ShapeId],
    at: &[crate::assembly::Transform],
) -> Result<Vec<SolidOverlap>, String> {
    let kernel = |e: crate::geom::GeometryError| e.message;
    let mut placed = Vec::with_capacity(members.len());
    for (&member, at) in members.iter().zip(at) {
        let (h, _) = crate::geom::lower_shape_to(design, backend, member).map_err(first_message)?;
        placed.push(if *at == crate::assembly::Transform::IDENTITY {
            h
        } else {
            crate::mechanism::place(backend, h, at).map_err(kernel)?
        });
    }
    let all = backend.compound(&placed).map_err(kernel)?;
    let pairs = backend.volume_overlaps(all).map_err(kernel)?;
    let named = |path: &[u32]| path.first().is_some_and(|&m| (m as usize) < members.len());
    if pairs.iter().all(|p| named(&p.a) && named(&p.b)) {
        Ok(pairs)
    } else {
        Err("the kernel named a member that is none".to_string())
    }
}

/// The first message of a failed lowering.
pub(crate) fn first_message(diags: Vec<crate::diag::Diagnostic>) -> String {
    diags
        .first()
        .map(|d| d.message.clone())
        .unwrap_or_else(|| "the part could not be built".to_string())
}

/// The bodies of `parts`, each as its leaf members: the parts of an `assembly` keep their whole
/// volume (whether they collide is what `interference` and the collision check answer), and
/// anything else is one body. A solid counts once however often an assembly, or several of the
/// `parts`, name it: at one place it is one part, as the assembled STEP and the exported files have
/// it. So unions that share a solid are one body.
pub fn bodies(design: &Design, parts: &[ShapeId]) -> Vec<Vec<ShapeId>> {
    let mut open: std::collections::BTreeSet<ShapeId> = parts.iter().copied().collect();
    let mut bodies: Vec<Vec<ShapeId>> = Vec::new();
    while let Some(id) = open.pop_last() {
        let parts = design.shapes.get(id.0).filter(|shape| {
            matches!(shape.kind, crate::ir::ShapeKind::Union)
                && design.manufacturing.assemblies.contains(&id)
                && shape.inputs.iter().all(|&input| input < id)
        });
        match parts {
            Some(assembly) => open.extend(&assembly.inputs),
            None => {
                let mut body = crate::assembly::leaf_members(design, id);
                let (joined, apart): (Vec<_>, Vec<_>) = bodies
                    .into_iter()
                    .partition(|b| b.iter().any(|m| body.contains(m)));
                for m in joined.into_iter().flatten() {
                    if !body.contains(&m) {
                        body.push(m);
                    }
                }
                bodies = apart;
                bodies.push(body);
            }
        }
    }
    bodies
}

/// How much too much it is to add up solids that overlap, one by one, when each place in them
/// counts once: at least and at most. `pairs` is what they share two by two and `density` that
/// of the solid at a path. A place that solids of different density share is made of one of them:
/// at least the lightest, at most the heaviest.
///
/// Solids that overlap directly or through others are one cluster, and the clusters add up. In
/// each, two bounds hold from either side and the better one counts:
/// - What the pairs share is too much only where three solids share one place, and by no more
///   than the least that two of the three share. (There is no such place when the boxes of the
///   three commons do not meet.)
/// - The pairs along a tree that has no ring count no place too often (Hunter): of the solids
///   that hold a place, a tree joins at most one less.
/// - From above, what every pair shares is enough, and the largest solid stays.
fn counted_twice(pairs: &[SolidOverlap], density: impl Fn(&[u32]) -> f64) -> (f64, f64) {
    use std::collections::BTreeMap;
    #[derive(Clone, Default)]
    struct Cluster {
        weight: f64,  // of its solids, one by one
        largest: f64, // of them, as light as a partner may make it
        every: f64,   // what the pairs share, at the heavier density
        some: f64,    // the same at the lighter one, less the places of three
        tree: f64,
    }
    fn root(of: &mut [usize], mut i: usize) -> usize {
        while of[i] != i {
            of[i] = of[of[i]];
            i = of[i];
        }
        i
    }
    let mut index: BTreeMap<&[u32], usize> = BTreeMap::new();
    let mut solids: Vec<(f64, f64, f64)> = Vec::new(); // volume, density, the lightest there
    let mut shared: BTreeMap<(usize, usize), &SolidOverlap> = BTreeMap::new();
    for p in pairs {
        let [a, b] = [(&p.a, p.of[0]), (&p.b, p.of[1])].map(|(path, volume)| {
            *index.entry(path).or_insert_with(|| {
                let d = density(path);
                solids.push((volume, d, d));
                solids.len() - 1
            })
        });
        let lighter = solids[a].1.min(solids[b].1);
        solids[a].2 = solids[a].2.min(lighter);
        solids[b].2 = solids[b].2.min(lighter);
        shared.insert((a.min(b), a.max(b)), p);
    }
    let least = |(a, b): (usize, usize), p: &SolidOverlap| {
        solids[a].1.min(solids[b].1) * (p.volume - p.error).max(0.0)
    };
    // The tree takes the pairs that share most first (ties in the order of the solids).
    let mut order: Vec<(&(usize, usize), &&SolidOverlap)> = shared.iter().collect();
    order.sort_by(|x, y| least(*y.0, y.1).total_cmp(&least(*x.0, x.1)));
    let mut of: Vec<usize> = (0..solids.len()).collect();
    let mut in_tree = Vec::new();
    for (&(a, b), p) in order {
        let (ra, rb) = (root(&mut of, a), root(&mut of, b));
        if ra != rb {
            of[ra] = rb;
            in_tree.push((a, least((a, b), p)));
        }
    }
    let mut clusters = vec![Cluster::default(); solids.len()];
    for (i, &(volume, density, lightest)) in solids.iter().enumerate() {
        let c = &mut clusters[root(&mut of, i)];
        c.weight += density * volume;
        c.largest = c.largest.max(lightest * volume);
    }
    for (a, share) in in_tree {
        clusters[root(&mut of, a)].tree += share;
    }
    for (&(a, b), p) in &shared {
        let c = &mut clusters[root(&mut of, a)];
        c.every += solids[a].1.max(solids[b].1) * (p.volume + p.error);
        c.some += least((a, b), p);
        // The solids after `b` that overlap both.
        for (&(_, z), bz) in shared.range((b, b + 1)..(b + 1, 0)) {
            let Some(az) = shared.get(&(a, z)) else {
                continue;
            };
            let meet = (0..3).all(|k| {
                let low = p.within[0][k].max(bz.within[0][k]).max(az.within[0][k]);
                let high = p.within[1][k].min(bz.within[1][k]).min(az.within[1][k]);
                low <= high
            });
            if meet {
                let most = [*p, *bz, *az].map(|p| p.volume + p.error);
                let lightest = solids[a].1.min(solids[b].1).min(solids[z].1);
                c.some -= lightest * most.into_iter().fold(f64::INFINITY, f64::min);
            }
        }
    }
    clusters.iter().fold((0.0, 0.0), |(low, high), c| {
        (
            low + c.some.max(c.tree),
            high + c.every.min(c.weight - c.largest),
        )
    })
}

/// The solids of a part, or of several together, measured. What they hold together lies between two
/// bounds ([`PartSolids::bounds`]).
struct PartSolids {
    parts: Vec<ShapeId>,
    leaves: Vec<ShapeId>,
    /// Each leaf by itself. The paths of its pairs start with its place in `leaves`.
    alone: std::collections::BTreeMap<ShapeId, Leaf>,
    /// The bodies of the part ([`bodies`]).
    bodies: Vec<Body>,
    /// Why what the members of a body share is not known.
    unknown: Option<String>,
}

/// One of the [`bodies`] of a part.
struct Body {
    members: Vec<ShapeId>,
    /// What its solids share with one another, in each of the ways its members stand to each other;
    /// `None` until somebody asks ([`PartSolids::look_closer`]), and where it cannot be measured.
    shared: Option<Vec<Vec<SolidOverlap>>>,
}

impl PartSolids {
    /// Every leaf member of the `parts` by itself, without those that are in `but`.
    fn measure(
        design: &Design,
        backend: &mut impl GeometryBackend,
        memo: &mut VolumeMemo,
        parts: &[ShapeId],
        but: &std::collections::BTreeSet<ShapeId>,
    ) -> Result<Self, String> {
        let mut leaves: Vec<ShapeId> = Vec::new();
        let mut seen = but.clone();
        for &part in parts {
            let of_part = crate::assembly::leaf_members(design, part);
            leaves.extend(of_part.into_iter().filter(|&leaf| seen.insert(leaf)));
        }
        let mut alone = std::collections::BTreeMap::new();
        for (i, &leaf) in leaves.iter().enumerate() {
            let mut measured = memo.leaf(design, backend, leaf)?;
            for p in &mut measured.pairs {
                (p.a[0], p.b[0]) = (i as u32, i as u32);
            }
            alone.insert(leaf, measured);
        }
        let mut bodies = bodies(design, parts);
        for members in &mut bodies {
            members.retain(|member| !but.contains(member));
        }
        bodies.retain(|members| !members.is_empty());
        let body = |members| Body {
            members,
            shared: None,
        };
        Ok(PartSolids {
            parts: parts.to_vec(),
            leaves,
            alone,
            bodies: bodies.into_iter().map(body).collect(),
            unknown: None,
        })
    }

    /// Measure what the solids of every body share with one another. Without it only what holds
    /// whatever they share is known.
    fn look_closer(
        &mut self,
        design: &Design,
        backend: &mut impl GeometryBackend,
        memo: &mut VolumeMemo,
    ) {
        for body in &mut self.bodies {
            let members = &body.members;
            if let [one] = members[..] {
                body.shared = Some(vec![self.alone[&one].pairs.clone()]);
                continue;
            }
            match memo.shared_ways(design, backend, &self.parts, members) {
                Ok(mut ways) => {
                    let at = |m: u32| self.leaves.iter().position(|l| *l == members[m as usize]);
                    for p in ways.iter_mut().flatten() {
                        for path in [&mut p.a, &mut p.b] {
                            path[0] = at(path[0]).unwrap_or_default() as u32;
                        }
                    }
                    body.shared = Some(ways);
                }
                Err(message) => {
                    self.unknown.get_or_insert(message);
                }
            }
        }
    }

    /// What the part holds, at least and at most, where each leaf has this density. Whatever the
    /// solids of a body share, it holds no more than all of them together and no less than the
    /// largest one.
    fn bounds(&self, density: impl Fn(ShapeId) -> f64) -> (f64, f64) {
        let at_path = |path: &[u32]| density(self.leaves[path[0] as usize]);
        let (mut sum, mut error) = (0.0, 0.0);
        // What adding up the solids of each body counts too much, at least and at most.
        let (mut least, mut most) = (0.0, 0.0);
        for Body { members, shared } in &self.bodies {
            let lightest = members
                .iter()
                .fold(f64::INFINITY, |d, &m| d.min(density(m)));
            let (mut whole, mut within, mut largest) = (0.0, 0.0, 0.0_f64);
            let mut one = (0.0, 0.0);
            for &m in members {
                let (leaf, density) = (&self.alone[&m], density(m));
                one = counted_twice(&leaf.pairs, |_| 1.0);
                whole += density * leaf.volume;
                error += density * leaf.error;
                within += density * one.0;
                largest = largest.max(lightest * (leaf.volume - one.1));
            }
            sum += whole;
            let twice = match (shared, members.len()) {
                (Some(ways), _) => ways
                    .iter()
                    .map(|pairs| counted_twice(pairs, at_path))
                    .fold((f64::INFINITY, 0.0_f64), |x, y| {
                        (x.0.min(y.0), x.1.max(y.1))
                    }),
                (None, 1) => (lightest * one.0, lightest * one.1),
                (None, _) => (within, whole - largest),
            };
            (least, most) = (least + twice.0, most + twice.1);
        }
        // (An error within the band of [`is_alike`] decides nothing.)
        let error = if most == 0.0 && is_alike(sum, sum + error) {
            0.0
        } else {
            error
        };
        ((sum - most - error).max(0.0), sum - least + error)
    }

    /// The pairs of solids that share a place, as far as it was asked: those within the leaves, or
    /// all, and of a body that stands in several ways those of the one where most overlap.
    fn pairs(&self) -> Vec<SolidOverlap> {
        let looked = self.unknown.is_some() || self.bodies.iter().any(|b| b.shared.is_some());
        let mut pairs: Vec<SolidOverlap> = Vec::new();
        for Body { members, shared } in &self.bodies {
            if !looked {
                pairs.extend(
                    members
                        .iter()
                        .flat_map(|m| self.alone[m].pairs.iter().cloned()),
                );
            }
            let ways = shared.iter().flatten().rev();
            pairs.extend(ways.max_by_key(|w| w.len()).into_iter().flatten().cloned());
        }
        pairs
    }
}

/// What [`part_volume`] knows of a part, or of several together.
pub(crate) struct PartVolume {
    /// Its volume (mm³) where it is solid, at least and at most.
    pub solid: (f64, f64),
    /// What it holds as it is made, at least: of a member with sparse infill nothing is counted.
    pub least_made: f64,
    /// The least infill of its members, where one is sparse.
    pub infill: Option<f64>,
}

/// The volume of the deliverables `parts` (one or more) together, without the leaf members `but`: what
/// the solids of one body share counts once, as in a `volume` obligation, and so does a solid that
/// several of them name. `Err` says why it cannot be measured.
pub(crate) fn part_volume(
    design: &Design,
    parts: &[ShapeId],
    but: &std::collections::BTreeSet<ShapeId>,
    backend: &mut impl GeometryBackend,
) -> Result<PartVolume, String> {
    let mut memo = VolumeMemo::new(design, parts);
    let mut solids = PartSolids::measure(design, backend, &mut memo, parts, but)?;
    solids.look_closer(design, backend, &mut memo);
    let resolver = design.manufacturing_resolver();
    let sparse = |leaf| sparse_infill(&resolver.part(leaf));
    let made = |leaf| f64::from(u8::from(sparse(leaf).is_none()));
    Ok(PartVolume {
        solid: solids.bounds(|_| 1.0),
        least_made: solids.bounds(made).0,
        infill: (solids.leaves.iter().copied().filter_map(sparse)).reduce(f64::min),
    })
}

/// The infill of a part that is printed with less than a full one. How much of its volume it then
/// holds is not known.
fn sparse_infill(part: &crate::ir::PartManufacturing) -> Option<f64> {
    let infill = part.fdm.map(|fdm| fdm.infill.value);
    infill.filter(|infill| *infill < 1.0)
}

/// The volume (mm³) that the solids of `h`, one body that is built already, hold together, at least
/// and at most: a place in several of them counts once. [`GeometryBackend::volume`] adds them up;
/// use this wherever a volume is held against another measurement, such as a common volume
/// ([`fills_own_place`]), or shown. Both ends are the same number where no two solids share anything.
pub fn body_volume(
    backend: &mut (impl GeometryBackend + ?Sized),
    h: Handle,
) -> crate::geom::GeometryResult<(f64, f64)> {
    let (sum, error) = added_up(backend, h)?;
    let pairs = backend.volume_overlaps(h)?;
    if pairs.is_empty() {
        return Ok((sum, sum));
    }
    let (least, most) = counted_twice(&pairs, |_| 1.0);
    Ok(((sum - most - error).max(0.0), sum - least + error))
}

/// Whether the body `h` shares so much with each of `copies`, itself somewhere else, that `enough`
/// holds: of the volume they share and that of the body. (`enough` may only become true as they share
/// more, and false as the body holds more.) `None` where the volume of the body is not known closely
/// enough to tell.
pub(crate) fn fills_own_place(
    backend: &mut impl GeometryBackend,
    h: Handle,
    copies: &[Handle],
    enough: impl Fn(f64, f64) -> bool,
) -> crate::geom::GeometryResult<Option<bool>> {
    let (sum, _) = added_up(backend, h)?;
    let mut shared = f64::INFINITY;
    for &copy in copies {
        let v = backend.common_volume(h, copy)?;
        if !(v.is_finite() && sum > 0.0) {
            let why = format!("a body of {sum} mm³ shares {v} mm³ with its copy");
            return Err(crate::geom::GeometryError::new(why));
        }
        shared = shared.min(v);
    }
    // The solids together hold no more than one by one. (Looking for what they share takes long.)
    if enough(shared, sum) {
        backend.volume_adds_up(h)?;
        return Ok(Some(true));
    }
    let (low, high) = body_volume(backend, h)?;
    if enough(shared, low) == enough(shared, high) {
        return Ok(Some(enough(shared, high)));
    }
    // What the body shares with itself is its volume, found in the way `shared` was: a copy that
    // shares less does not fill its place. (It is not believed for a yes: the kernel may lose some of
    // it.)
    let own = backend.common_volume(h, h)?;
    Ok((own.is_finite() && !enough(shared, own)).then_some(false))
}

/// Discharge a `volume` / `mass` / `weight` obligation (B14): every leaf member of the
/// part (an assembly sums its members; a plain part is its own only member) is lowered
/// on its own and measured with the kernel's exact volume; a mass multiplies each by its
/// RESOLVED material's density, a weight by standard gravity too. Solids of ONE part that
/// overlap — the members of a `union`, the solids of an import — hold what they share once
/// ([`counted_twice`]). A measurement the backend cannot make (the no-kernel stub) is
/// INDETERMINATE, never a number.
///
/// The mass is the SOLID mass (density × volume): an UPPER bound for an FDM part printed
/// with sparse infill. How much lighter the print is, is not known, so the part weighs something
/// between what its members without sparse infill hold and that: an obligation is decided where
/// both say the same, else INDETERMINATE (named).
///
/// `reference(…)` geometry in the part is not made, but the obligation names a part that holds it. So
/// the part is measured without it and with it, both are told, and again both have to say the same.
/// A part that is nothing but reference geometry is what was asked for.
fn discharge_physical(
    design: &Design,
    obligation: &Obligation,
    pred: &ObligationPredicate,
    resolver: &crate::ir::ManufacturingResolver<'_>,
    backend: &mut impl GeometryBackend,
    memo: &mut VolumeMemo,
) -> ObligationResult {
    let references = not_made(design, memo.roots.iter().copied().chain([pred.a]));
    let (names, nothing_else) = references_in(design, pred.a, &references);
    let nothing = Default::default();
    let mut of = |but| physical_without(design, obligation, pred, resolver, backend, memo, but);
    let all = of(&nothing);
    if names.is_empty() || nothing_else {
        return all;
    }
    let made = of(&references);
    let names: Vec<String> = names.iter().map(|n| format!("`{n}`")).collect();
    let mut detail = format!(
        "without its reference geometry ({}), which is not made: {}; with it: {}",
        names.join(", "),
        made.detail,
        all.detail
    );
    let status = if made.status == all.status {
        made.status
    } else {
        detail +=
            "; the two do not say the same: left indeterminate (ask for the part without its \
                   reference geometry, or for each by itself)";
        Status::Indeterminate
    };
    ObligationResult {
        status,
        detail,
        ..made
    }
}

/// The leaf members of the emitted `roots` that are `reference(…)` geometry (in a design with printed
/// screws or mechanism joints imports too) in all of them: they are not made.
pub(crate) fn not_made(
    design: &Design,
    roots: impl Iterator<Item = ShapeId>,
) -> std::collections::BTreeSet<ShapeId> {
    if design.references.is_empty() && design.imported_assets.is_empty() {
        return Default::default();
    }
    crate::part_plan::reference_only(design, roots, |shape| design.is_environment(shape))
}

/// The names of those of the `references` that the part `root` holds, copies of one part under one
/// name, and whether it holds nothing else.
pub(crate) fn references_in(
    design: &Design,
    root: ShapeId,
    references: &std::collections::BTreeSet<ShapeId>,
) -> (std::collections::BTreeSet<String>, bool) {
    if references.is_empty() {
        return (Default::default(), false);
    }
    let graph = crate::assembly::build_graph_for(design, root);
    let names = crate::assembly::member_display_names(design, &graph);
    let is_reference = |shape: ShapeId| references.contains(&shape);
    let inside = graph.parts.iter().zip(names);
    let inside = inside.filter(|(part, _)| is_reference(part.shape));
    (
        inside
            .map(|(_, name)| crate::part_plan::base_name(&name))
            .collect(),
        graph.parts.iter().all(|part| is_reference(part.shape)),
    )
}

/// [`discharge_physical`] of the part without the leaf members `but`.
fn physical_without(
    design: &Design,
    obligation: &Obligation,
    pred: &ObligationPredicate,
    resolver: &crate::ir::ManufacturingResolver<'_>,
    backend: &mut impl GeometryBackend,
    memo: &mut VolumeMemo,
    but: &std::collections::BTreeSet<ShapeId>,
) -> ObligationResult {
    let metric = pred.metric.name();
    let indeterminate = |detail: String| ObligationResult {
        status: Status::Indeterminate,
        description: obligation.description.clone(),
        target: obligation.target.clone(),
        measured: None,
        threshold: Some(pred.threshold.value),
        metric: Some(pred.metric),
        detail,
        span: pred.span,
        code: None,
    };
    let unmeasured = |message: String| {
        indeterminate(format!(
            "could not measure the {metric} (the part's volume): {message}; left indeterminate, \
             not silently passed"
        ))
    };
    let mut solids = match PartSolids::measure(design, backend, memo, &[pred.a], but) {
        Ok(solids) => solids,
        Err(message) => return unmeasured(message),
    };
    // Of each leaf, at least and at most: the density is 1 where only the volume is asked for, and
    // what is printed with sparse infill holds something, but nobody knows how much.
    let mut densities: std::collections::BTreeMap<ShapeId, (f64, f64)> = Default::default();
    let mut sparse: Option<f64> = None;
    for &leaf in &solids.leaves {
        if pred.metric == Metric::Volume {
            densities.insert(leaf, (1.0, 1.0));
            continue;
        }
        let pm = resolver.part(leaf);
        let Some(material) = pm.material else {
            // `check` rejects this (E0709); defensive, never an assumed density.
            return indeterminate(format!(
                "a measured part has no material, and a {metric} is never computed from an \
                 assumed one (E0709)"
            ));
        };
        let solid = material.density().value;
        let least = match sparse_infill(&pm) {
            Some(infill) => {
                sparse = Some(sparse.map_or(infill, |s: f64| s.min(infill)));
                0.0
            }
            None => solid,
        };
        densities.insert(leaf, (least, solid));
    }
    let force = match pred.metric {
        Metric::Weight => crate::units::STANDARD_GRAVITY,
        _ => 1.0,
    };
    let threshold = pred.threshold.value;
    // Of the solid part, and of the one that is made.
    let of_solid = |solids: &PartSolids| {
        let (low, high) = solids.bounds(|leaf| densities[&leaf].1);
        (low * force, high * force)
    };
    let of_made = |solids: &PartSolids| {
        let (low, high) = of_solid(solids);
        match sparse {
            Some(_) => (solids.bounds(|leaf| densities[&leaf].0).0 * force, high),
            None => (low, high),
        }
    };
    let decide = |(low, high): (f64, f64)| {
        verdict_between([low, high], threshold, |v| evaluate_physical(v, pred))
    };
    // Only what lies between the two needs a look at what the members share. (Where all of the part is
    // printed with sparse infill, and even the least its solids can hold leaves it open, that says no
    // more.)
    let mut whatever = "";
    let all_sparse = densities.values().all(|(least, _)| *least == 0.0);
    let open = all_sparse && decide((0.0, of_solid(&solids).0)) == Status::Indeterminate;
    if open || decide(of_made(&solids)) != Status::Indeterminate {
        if solids.bodies.iter().any(|b| b.members.len() > 1) {
            whatever = " whatever its solids share";
        }
    } else {
        solids.look_closer(design, backend, memo);
    }
    let mut pairs = solids.pairs();
    let unknown = (solids.unknown.take()).or_else(|| pairs.iter().find_map(|p| p.unknown.clone()));
    let (low, high) = of_solid(&solids);
    let (at_least, _) = of_made(&solids);
    let status = decide((at_least, high));
    let nearer = nearer_end([low, high], threshold);
    let show = |v: f64| physical_display(pred.metric, v);
    let one_number = show(low) == show(high);
    let unit = physical_unit(pred.metric);
    let m = format!(
        "{}{unit}{}",
        shown_between([low, high], show),
        if one_number { "" } else { whatever }
    );
    let t = show(threshold);
    let op = pred.op.symbol();
    // (Less is what a touching contact leaves.)
    pairs.retain(|p| p.volume > 1e-6 && p.unknown.is_none());
    pairs.sort_by(|x, y| (&x.a, &x.b).cmp(&(&y.a, &y.b)));
    // (A part that stands twice has its pairs once.)
    pairs.dedup_by(|x, y| (&x.a, &x.b) == (&y.a, &y.b));
    let overlaps = if pairs.is_empty() {
        String::new()
    } else {
        let mut tree = Some(crate::step_names::flat_tree(design, pred.a, "member"));
        if solids.leaves == [pred.a] {
            // One leaf: its solids need no name of the part before them.
            tree = crate::step_names::named_tree(design, pred.a, "member");
            for p in &mut pairs {
                p.a.remove(0);
                p.b.remove(0);
            }
        }
        format!(
            "; what its solids share counts once, {}",
            pairs_text(&pairs, tree.as_ref())
        )
    };
    let solid = if sparse.is_some() {
        " (solid part: an upper bound of the printed one)"
    } else {
        ""
    };
    // What the lighter end decides, of a part with sparse infill.
    let alone = match sparse.is_some() && evaluate_physical(at_least, pred) == status {
        true if at_least > threshold => format!(
            ": what of it is printed solid or not printed holds {}{unit} alone",
            show(at_least)
        ),
        _ => String::new(),
    };
    let detail = match status {
        Status::Pass => {
            format!("measured {metric} {m}{solid} satisfies required {op} {t}{unit}{alone}")
        }
        Status::Fail => {
            format!("measured {metric} {m}{solid} violates required {op} {t}{unit}{alone}")
        }
        // (The solid part would decide it.)
        Status::Indeterminate if sparse.is_some() && decide((low, high)) != status => {
            let over = match decide((low, high)) {
                Status::Fail if low > threshold => ", over",
                _ => ", for",
            };
            format!(
                "the {metric} is of the SOLID part ({m}){over} the required {op} {t}{unit}; printed \
                 with {} % infill it is lower, and by how much is not known: left indeterminate",
                trim(sparse.unwrap_or(1.0) * 100.0),
            )
        }
        Status::Indeterminate if one_number => format!(
            "measured {metric} {m} is within the determinism band of the required {op} \
             {t}{unit} threshold; cannot confidently decide (indeterminate)"
        ),
        Status::Indeterminate if unknown.is_some() => format!(
            "measured {metric} {m} does not decide the required {op} {t}{unit}: what its \
             solids share could not be measured: {}; left indeterminate, not silently passed",
            unknown.unwrap_or_default()
        ),
        Status::Indeterminate => format!(
            "measured {metric} {m} does not decide the required {op} {t}{unit}: what its solids \
             hold together is known no closer where three or more of them may share one place, \
             where two of different materials share one, where two overlap by less than a \
             micrometre or the kernel loses a part of what they share, or where the deliverables \
             place them differently (indeterminate)"
        ),
    };
    ObligationResult {
        status,
        description: obligation.description.clone(),
        target: obligation.target.clone(),
        measured: (one_number || sparse.is_some() || status != Status::Indeterminate)
            .then_some(nearer),
        threshold: Some(threshold),
        metric: Some(pred.metric),
        detail: format!("{detail}{overlaps}"),
        span: pred.span,
        code: None,
    }
}

/// [`evaluate_predicate`] with the RELATIVE band of a physical property ([`is_alike`]).
fn evaluate_physical(measured: f64, pred: &ObligationPredicate) -> Status {
    let threshold = pred.threshold.value;
    if !measured.is_finite() || !threshold.is_finite() {
        return Status::Indeterminate;
    }
    let near = is_alike(measured, threshold);
    if pred.op == CompareOp::Eq {
        return if near { Status::Pass } else { Status::Fail };
    }
    if near {
        return Status::Indeterminate;
    }
    if predicate_holds(measured, threshold, pred.op) {
        Status::Pass
    } else {
        Status::Fail
    }
}

/// A physical-property value in its REPORT unit: a mass in grams (the canonical tonne
/// reads badly), a volume in mm³, a weight in N — 6 significant figures (display only).
fn physical_display(metric: Metric, v: f64) -> String {
    match metric {
        Metric::Mass => trim(v * 1e6),
        _ => trim(v),
    }
}

/// The report unit of [`physical_display`].
fn physical_unit(metric: Metric) -> &'static str {
    match metric {
        Metric::Mass => "g",
        Metric::Weight => "N",
        _ => "mm³",
    }
}

/// Decide a [`Status`] for a measured value against a structured predicate,
/// honoring the near-boundary band (the determinism caveat): a measurement within
/// [`NEAR_BOUNDARY_EPSILON`] of the threshold is [`Status::Indeterminate`].
fn evaluate_predicate(measured: f64, pred: &ObligationPredicate) -> Status {
    let threshold = pred.threshold.value;
    let eps = NEAR_BOUNDARY_EPSILON;

    // A non-finite measurement is never a confident verdict.
    if !measured.is_finite() {
        return Status::Indeterminate;
    }

    // For `==` the band IS the satisfied region, so handle it separately.
    if pred.op == CompareOp::Eq {
        return if approx_eq(measured, threshold, eps) {
            Status::Pass
        } else {
            Status::Fail
        };
    }

    // Special case: a degenerate boundary AT the origin (both the measured value
    // and the threshold within epsilon of zero). This is the canonical
    // "no interference" / "exactly tangent" result, which the kernel clamps to a
    // robust zero — a value that is ALREADY on the satisfied side of a zero
    // threshold (e.g. a common-volume clamped to exactly 0 for `<= 0`) does NOT
    // flip under float noise, so it is a CONFIDENT verdict, not near-boundary.
    // (Without this, `interference(a,b) <= 0` could never confidently pass for a
    // non-interfering assembly.)
    //
    // But a STRICTLY-POSITIVE sub-epsilon measured value against a zero threshold
    // (e.g. a 5e-5 mm³ sliver from a fuzzy boolean on two merely-tangent solids)
    // is exactly the cross-platform kernel noise the determinism caveat warns
    // about: confidently FAILing `5e-5 <= 0` would flip the CLI exit code on noise
    // that another kernel/platform reports as a clean 0. So we only let the
    // near-zero band bypass the indeterminate check when the measured value
    // already satisfies the predicate (a confident pass); a near-zero value on the
    // VIOLATING side stays in the band and is reported Indeterminate, never a hard
    // Fail.
    let both_near_zero = measured.abs() <= eps && threshold.abs() <= eps;
    let near_zero_confident_pass = both_near_zero && predicate_holds(measured, threshold, pred.op);
    if !near_zero_confident_pass && (measured - threshold).abs() <= eps {
        // Near-boundary (or a near-zero value on the violating side) against a
        // threshold => cannot confidently call FAIL, because OCCT geometry is not
        // bit-reproducible across platforms.
        return Status::Indeterminate;
    }

    if predicate_holds(measured, threshold, pred.op) {
        Status::Pass
    } else {
        Status::Fail
    }
}

/// Whether `measured <op> threshold` holds, as a raw inequality (no band). The
/// `Eq` case is handled by [`evaluate_predicate`] before this is reached and is
/// treated conservatively as not-holding here (an indeterminate is always safe).
fn predicate_holds(measured: f64, threshold: f64, op: CompareOp) -> bool {
    match op {
        CompareOp::Ge => measured >= threshold,
        CompareOp::Gt => measured > threshold,
        CompareOp::Le => measured <= threshold,
        CompareOp::Lt => measured < threshold,
        // `Eq` is fully handled in `evaluate_predicate`; if it ever reaches here,
        // report not-holding rather than panicking (never `unreachable!` on a
        // value path).
        CompareOp::Eq => false,
    }
}

/// A human-readable detail line for a decided obligation, e.g.
/// "measured clearance 9mm satisfies required >= 0.2mm".
fn verdict_detail(status: Status, measured: [f64; 2], pred: &ObligationPredicate) -> String {
    let unit = pred.metric.unit();
    let metric = pred.metric.name();
    let m = shown_between(measured, |v| match pred.metric {
        Metric::SpringForce(_) | Metric::SpringTorque(_) => format!("{v:.6}"),
        _ => trim(v),
    });
    let t = trim(pred.threshold.value);
    let op = pred.op.symbol();
    match status {
        Status::Pass => {
            format!("measured {metric} {m}{unit} satisfies required {op} {t}{unit}")
        }
        Status::Fail => {
            format!("measured {metric} {m}{unit} violates required {op} {t}{unit}")
        }
        // A near-boundary measurement: the value sits within the determinism band
        // of the threshold, so the verdict cannot be confidently called.
        Status::Indeterminate => format!(
            "measured {metric} {m}{unit} is within the determinism band of the required \
             {op} {t}{unit} threshold; cannot confidently decide (indeterminate)"
        ),
    }
}

/// Build an indeterminate result for an obligation whose geometry could not be
/// built at all (a lowering failure). Shared by [`discharge`].
fn indeterminate_obligation(obligation: &Obligation, detail: &str) -> ObligationResult {
    ObligationResult {
        status: Status::Indeterminate,
        description: obligation.description.clone(),
        target: obligation.target.clone(),
        measured: None,
        threshold: obligation.predicate.as_ref().map(|p| p.threshold.value),
        metric: obligation.predicate.as_ref().map(|p| p.metric),
        detail: detail.to_string(),
        span: obligation
            .predicate
            .as_ref()
            .map(|p| p.span)
            .unwrap_or(obligation.span),
        code: None,
    }
}

/// Render a measured magnitude for a human-readable report: integral values print
/// without a trailing ".0"; otherwise the value is rounded to a few significant
/// digits so kernel float-noise (e.g. a `7.96e-15` tangent distance) reads as a
/// clean `0` rather than a precision dump. Deterministic and locale-independent.
///
/// This rounding is for DISPLAY ONLY — the pass/fail decision and the
/// machine-readable `measured` field use the full-precision value; we never
/// decide a verdict from the rounded text.
fn trim(v: f64) -> String {
    if !v.is_finite() {
        return crate::ir::format_value(v);
    }
    if v.fract() == 0.0 {
        return crate::ir::format_value(v);
    }
    // Display floor: a magnitude this tiny is kernel float-noise (a tangent
    // distance of ~7.96e-15 mm, a degenerate common-volume of ~1e-13 mm³), far
    // below any engineering-meaningful length or volume. Render it as a clean "0"
    // so the report reads `0mm`/`0mm³` rather than a precision dump. DISPLAY ONLY
    // — the verdict and the machine-readable `measured` field keep full precision.
    const DISPLAY_FLOOR: f64 = 1e-9;
    if v.abs() < DISPLAY_FLOOR {
        return "0".to_string();
    }
    // Round to 6 significant figures, then drop trailing zeros. Values that round
    // to zero (kernel noise) print as a clean "0".
    let rounded = round_sig(v, 6);
    if rounded == 0.0 {
        return "0".to_string();
    }
    crate::ir::format_value(rounded)
}

/// Round `v` to `sig` significant decimal figures (deterministic). Used only for
/// human-readable measured-value display, never for a verdict.
fn round_sig(v: f64, sig: i32) -> f64 {
    if v == 0.0 || !v.is_finite() {
        return v;
    }
    let d = (sig - 1) - v.abs().log10().floor() as i32;
    let factor = 10f64.powi(d);
    (v * factor).round() / factor
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{GeometryBackend, GeometryError, GeometryResult, Handle, StubBackend};

    #[test]
    fn a_deflection_decides_despite_a_stress_singularity_only_when_it_converged() {
        // Settled: the larger level, not a bound.
        assert_eq!(deflection_envelope(1.0, 1.03), Some((1.03, false)));
        // Shrinking (the print-shell model converges from above): the larger, an upper bound.
        assert_eq!(deflection_envelope(4.4, 3.99), Some((4.4, true)));
        // Growing beyond 5 %: no number.
        assert_eq!(deflection_envelope(1.43, 1.71), None);
        assert_eq!(deflection_envelope(0.0, 0.0), None);
        assert_eq!(deflection_envelope(1.0, f64::NAN), None);
    }
    use crate::pipeline::compile;
    use crate::units::Quantity;

    /// Compile `src` (asserting a clean front end) and return the IR design.
    fn design_of(src: &str) -> Design {
        let result = compile(src);
        assert!(
            result.accepted(),
            "front end rejected the program: {:?}",
            result.diagnostics
        );
        result.design.expect("a compiled program yields an IR")
    }

    // ---- A scriptable fake backend ---------------------------------------
    //
    // The StubBackend's measurements always error (no kernel). To exercise the
    // PASS / FAIL / near-boundary decision logic WITHOUT OCCT, we wrap a
    // StubBackend (so lowering and handle bookkeeping behave exactly as the real
    // path) and override only the two measurement primitives with scripted
    // values. The OCCT-measured discharge tests (real kernel) live in datum-occt.

    struct FakeBackend {
        inner: StubBackend,
        distance: Option<f64>,
        common_volume: Option<f64>,
        /// The two values it lies between, when no more is known of it.
        common_between: Option<[f64; 2]>,
        /// A scripted `volume` (B14) and how often it was asked.
        volume: Option<f64>,
        volume_calls: usize,
        /// How far that volume may be off.
        volume_error: f64,
        /// The compounds built with how many members, and what those share (`None`: cannot say).
        compounds: Vec<(Handle, u32)>,
        overlaps: Option<Vec<SolidOverlap>>,
        /// Whether a compound of several members fails (their solids do not).
        compounds_fail: bool,
        overlap_calls: usize,
    }

    impl FakeBackend {
        fn with_distance(distance: f64) -> Self {
            FakeBackend {
                inner: StubBackend::new(),
                distance: Some(distance),
                common_volume: None,
                common_between: None,
                volume: None,
                volume_calls: 0,
                volume_error: 0.0,
                compounds: Vec::new(),
                overlaps: Some(Vec::new()),
                compounds_fail: false,
                overlap_calls: 0,
            }
        }
        fn with_common_volume(volume: f64) -> Self {
            FakeBackend {
                inner: StubBackend::new(),
                distance: None,
                common_volume: Some(volume),
                common_between: None,
                volume: None,
                volume_calls: 0,
                volume_error: 0.0,
                compounds: Vec::new(),
                overlaps: Some(Vec::new()),
                compounds_fail: false,
                overlap_calls: 0,
            }
        }
        fn with_volume(volume: f64) -> Self {
            FakeBackend {
                inner: StubBackend::new(),
                distance: None,
                common_volume: None,
                common_between: None,
                volume: Some(volume),
                volume_calls: 0,
                volume_error: 0.0,
                compounds: Vec::new(),
                overlaps: Some(Vec::new()),
                compounds_fail: false,
                overlap_calls: 0,
            }
        }
    }

    impl GeometryBackend for FakeBackend {
        fn cylinder(&mut self, diameter: f64, height: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(diameter, height)
        }
        fn cone(&mut self, base: f64, top: f64, height: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, height)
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
            let h = self.inner.compound(parts)?;
            self.compounds.push((h, parts.len() as u32));
            Ok(h)
        }
        fn volume_overlaps(&mut self, h: Handle) -> GeometryResult<Vec<SolidOverlap>> {
            self.overlap_calls += 1;
            let members = self.compounds.iter().find(|c| c.0 == h).map_or(0, |c| c.1);
            match &self.overlaps {
                Some(_) if members > 1 && self.compounds_fail => {
                    Err(GeometryError::new("fake backend: a compound fails"))
                }
                Some(pairs) => Ok(pairs
                    .iter()
                    .filter(|p| p.a[0].max(p.b[0]) < members)
                    .cloned()
                    .collect()),
                None => Err(GeometryError::new("fake backend: overlaps not measured")),
            }
        }
        fn distance(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            self.distance
                .ok_or_else(|| GeometryError::new("fake backend: no scripted distance"))
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            if let Some(between) = self.common_between {
                return Err(GeometryError::new("no boolean tells").with_between(between));
            }
            self.common_volume
                .ok_or_else(|| GeometryError::new("fake backend: no scripted common_volume"))
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.volume_calls += 1;
            match self.volume {
                Some(v) => Ok(v),
                None => self.inner.volume(h),
            }
        }
        fn volume_error(&mut self, _h: Handle) -> GeometryResult<f64> {
            Ok(self.volume_error)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, path: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, path)
        }
        fn write_stl(
            &mut self,
            h: Handle,
            path: &std::path::Path,
            d: f64,
        ) -> GeometryResult<usize> {
            self.inner.write_stl(h, path, d)
        }
    }

    /// A two-gear assembly with one clearance obligation. The `pred` argument is
    /// the obligation predicate text inserted verbatim.
    fn two_gear_program(pred: &str) -> String {
        format!(
            r#"
            struct GearMesh {{ module: Length, pa: Angle, teeth: Count }}
            fn main() {{
                process fdm;
                emit pair();
            }}
            fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {{
                let axis: Axis = datum_z();
                let blank = cylinder(module * teeth, 6.0mm, axis);
                provide(blank.axis, GearMesh {{ module: module, pa: pa, teeth: teeth }});
                return blank;
            }}
            fn pair(module: Length = 2.0mm, pa: Angle = 20deg) -> Solid {{
                let g1 = gear(module, 17, pa);
                let g2 = gear(module, 31, pa);
                connect(mesh(g1), mesh(g2));
                obligation({pred}, fdm);
                return union(g1, g2);
            }}
            "#
        )
    }

    // ---- the predicate normalization (in the evaluator) -------------------

    #[test]
    fn clearance_obligation_is_normalized_into_a_structured_predicate() {
        let d = design_of(&two_gear_program("clearance(g1, g2) >= 0.2mm"));
        let o = &d.obligations[0];
        let p = o.predicate.as_ref().expect("a structured predicate");
        assert_eq!(p.metric, Metric::Clearance);
        assert_eq!(p.op, CompareOp::Ge);
        assert!(approx_eq(p.threshold.value, 0.2, 1e-9));
        // The two parts resolve to distinct shapes.
        assert_ne!(p.a, p.b);
    }

    #[test]
    fn flipped_predicate_is_canonicalized_metric_on_left() {
        // `0.2mm <= clearance(g1, g2)` must canonicalize to `clearance >= 0.2mm`.
        let d = design_of(&two_gear_program("0.2mm <= clearance(g1, g2)"));
        let p = d.obligations[0]
            .predicate
            .as_ref()
            .expect("structured predicate");
        assert_eq!(p.metric, Metric::Clearance);
        assert_eq!(p.op, CompareOp::Ge, "operator flipped to metric-on-left");
        assert!(approx_eq(p.threshold.value, 0.2, 1e-9));
    }

    // ---- the discharge lattice (FakeBackend-driven) ----------------------

    #[test]
    fn passing_clearance_obligation_discharges_to_pass_with_measured_value() {
        // Parts comfortably separated: scripted distance 9mm satisfies >= 0.2mm.
        let d = design_of(&two_gear_program("clearance(g1, g2) >= 0.2mm"));
        let mut b = FakeBackend::with_distance(9.0);
        let report = discharge(&d, &mut b);
        assert_eq!(report.results.len(), 1);
        let r = &report.results[0];
        assert_eq!(r.status, Status::Pass);
        // The measured value is carried, within a tolerance band (determinism
        // caveat) — NEVER asserted bit-exact.
        let measured = r.measured.expect("a measured value");
        assert!(approx_eq(measured, 9.0, 1e-9));
        assert_eq!(r.threshold, Some(0.2));
        assert!(report.is_all_pass());
        assert!(!report.has_hard_failure());
    }

    #[test]
    fn violated_clearance_obligation_discharges_to_hard_fail() {
        // Scripted distance 0.05mm violates >= 0.2mm (and is outside the
        // near-boundary band, so it is a confident FAIL).
        let d = design_of(&two_gear_program("clearance(g1, g2) >= 0.2mm"));
        let mut b = FakeBackend::with_distance(0.05);
        let report = discharge(&d, &mut b);
        let r = &report.results[0];
        assert_eq!(r.status, Status::Fail);
        assert!(report.has_hard_failure());
        assert!(!report.is_all_pass());
    }

    #[test]
    fn near_tangent_clearance_is_indeterminate_not_a_silent_pass() {
        // The gear-pair reality: tangent blanks measure ~0 clearance. With a
        // measured value right at the threshold (within the near-boundary band),
        // the verdict must be INDETERMINATE — explicitly NOT a silent pass, and
        // not a confident fail either.
        let d = design_of(&two_gear_program("clearance(g1, g2) >= 0.2mm"));
        // Exactly at the threshold: 0.2mm. Within NEAR_BOUNDARY_EPSILON.
        let mut b = FakeBackend::with_distance(0.2);
        let report = discharge(&d, &mut b);
        let r = &report.results[0];
        assert_eq!(
            r.status,
            Status::Indeterminate,
            "a knife-edge measurement must be indeterminate, not a silent pass"
        );
        assert_ne!(r.status, Status::Pass);
    }

    #[test]
    fn zero_clearance_tangent_blanks_do_not_silently_pass() {
        // The literal gear_pair case: tangent blanks => measured clearance 0,
        // which is well below the 0.2mm floor => a confident FAIL (never a pass).
        let d = design_of(&two_gear_program("clearance(g1, g2) >= 0.2mm"));
        let mut b = FakeBackend::with_distance(0.0);
        let report = discharge(&d, &mut b);
        assert_eq!(report.results[0].status, Status::Fail);
        assert!(!report.is_all_pass(), "tangent blanks must not pass clean");
    }

    #[test]
    fn interference_obligation_passes_when_common_volume_is_zero() {
        // `interference(g1, g2) <= 0`: no interpenetration => common volume 0 =>
        // satisfied. A zero-volume intersection is the canonical "no interference"
        // and must be a confident PASS, never flagged near-boundary (a clamped 0
        // does not flip under float noise).
        let d = design_of(&two_gear_program("interference(g1, g2) <= 0.0"));
        let mut b = FakeBackend::with_common_volume(0.0);
        let report = discharge(&d, &mut b);
        let r = &report.results[0];
        assert_eq!(r.metric, Some(Metric::Interference));
        assert_eq!(r.status, Status::Pass);
    }

    #[test]
    fn interference_obligation_fails_when_common_volume_is_positive() {
        let d = design_of(&two_gear_program("interference(g1, g2) <= 0.0"));
        let mut b = FakeBackend::with_common_volume(125.0);
        let report = discharge(&d, &mut b);
        assert_eq!(report.results[0].status, Status::Fail);
        assert!(report.has_hard_failure());
    }

    // Value: protects=an interference that is only known to lie between two values passes or fails only where
    // both and all between them do, and the report names the two; fails_when=the middle of the two is taken
    // for the measurement (0.992 to 1.004 mm³ passed an allowance of 1 mm³), or `==` is left open where the
    // whole range meets it; why_new=no measurement had a range before; seam=verdict_between, decided,
    // within_result; no_claim=how such a range is measured
    #[test]
    fn an_interference_between_two_values_decides_only_where_both_agree() {
        for (allowed, between, want) in [
            ("<= 1.0", [0.992, 1.004], Status::Indeterminate),
            ("<= 1.0", [0.95, 0.97], Status::Pass),
            ("<= 1.0", [1.2, 1.3], Status::Fail),
            ("<= 0.0", [61.8, 61.94], Status::Fail),
            ("< 1.0", [0.95, 0.97], Status::Pass),
            ("< 1.0", [0.9, 1.1], Status::Indeterminate),
            ("< 1.0", [1.2, 1.3], Status::Fail),
            (">= 1.0", [1.2, 1.3], Status::Pass),
            (">= 1.0", [0.9, 1.1], Status::Indeterminate),
            (">= 1.0", [0.95, 0.97], Status::Fail),
            ("> 1.0", [1.2, 1.3], Status::Pass),
            ("> 1.0", [0.9, 1.1], Status::Indeterminate),
            ("> 1.0", [0.95, 0.97], Status::Fail),
            ("== 1.0", [0.99995, 1.00005], Status::Pass),
            ("== 1.0", [0.99995, 1.1], Status::Indeterminate),
            ("== 1.0", [0.9, 1.00005], Status::Indeterminate),
            ("== 1.0", [0.9, 1.1], Status::Indeterminate),
            ("== 1.0", [1.1, 1.2], Status::Fail),
            ("== 1.0", [0.8, 0.9], Status::Fail),
        ] {
            let d = design_of(&two_gear_program(&format!(
                "interference(g1, g2) {allowed}"
            )));
            let mut b = FakeBackend::with_common_volume(1.0);
            b.common_between = Some(between);
            let result = &discharge(&d, &mut b).results[0];
            assert_eq!(
                result.status, want,
                "{between:?} {allowed}: {}",
                result.detail
            );
            // The pairs of one body, one of them known only so.
            let pred = result_predicate(&d);
            let pair = SolidOverlap {
                error: 0.5 * (between[1] - between[0]),
                ..shares(0, 1, 0.5 * (between[0] + between[1]))
            };
            let within = within_result(&d.obligations[0], &pred, &[pair], None, None);
            assert_eq!(
                within.status, want,
                "{between:?} {allowed}: {}",
                within.detail
            );
            let both = format!("between {} and {}", trim(between[0]), trim(between[1]));
            assert!(within.detail.contains(&both), "{}", within.detail);
            for r in [result, &within] {
                let told = want != Status::Indeterminate;
                assert!(!told || r.detail.contains(&both), "{}", r.detail);
                // (One of the two that were measured.)
                let shown = r
                    .measured
                    .map(|m| between.map(|end| (m - end).abs() < 1e-12));
                assert_eq!(shown.is_some_and(|[low, high]| low || high), told, "{r:?}");
            }
        }
    }

    fn result_predicate(d: &Design) -> ObligationPredicate {
        d.obligations[0].predicate.clone().expect("a predicate")
    }

    #[test]
    fn positive_sub_epsilon_interference_sliver_is_indeterminate_not_fail() {
        // A 5e-5 mm³ sliver from a fuzzy boolean on two merely-TANGENT solids is
        // kernel noise within NEAR_BOUNDARY_EPSILON of zero. Confidently FAILing
        // `5e-5 <= 0` would flip the CLI exit code on noise that another platform
        // reports as a clean 0 — exactly the non-reproducibility the determinism
        // caveat warns about. The policy: a strictly-positive sub-epsilon volume on
        // the VIOLATING side of a zero threshold is INDETERMINATE, never a hard
        // FAIL (and still never a silent pass).
        let pred = ObligationPredicate {
            metric: Metric::Interference,
            a: crate::ir::ShapeId(0),
            b: crate::ir::ShapeId(1),
            op: CompareOp::Le,
            threshold: Quantity::mm(0.0),
            span: Span::new(0, 0),
            reference: None,
        };
        for sliver in [1e-10, 1e-6, 5e-5] {
            assert_eq!(
                evaluate_predicate(sliver, &pred),
                Status::Indeterminate,
                "a positive sub-epsilon sliver ({sliver}) vs `<= 0` must be \
                 Indeterminate, not a confident FAIL"
            );
        }
        // A clamped-to-exactly-zero common volume still confidently PASSES `<= 0`
        // (the canonical "no interference" result — does not flip under noise).
        assert_eq!(evaluate_predicate(0.0, &pred), Status::Pass);
        // A clearly-positive volume well outside the band is still a confident FAIL.
        assert_eq!(evaluate_predicate(125.0, &pred), Status::Fail);
    }

    #[test]
    fn unsupported_predicate_is_indeterminate_never_pass() {
        // `center_distance(...)` is a valid builtin but NOT a measurable detail
        // metric (it is a static derivation, out of the M2 measurement scope): the
        // predicate has no structured discharge form, so it normalizes to None and
        // must discharge to INDETERMINATE — never a silent pass.
        let d = design_of(&two_gear_program("center_distance(g1, g2) >= 0.2mm"));
        assert!(
            d.obligations[0].predicate.is_none(),
            "an unsupported predicate must not be structured"
        );
        let mut b = FakeBackend::with_distance(9.0);
        let report = discharge(&d, &mut b);
        let r = &report.results[0];
        assert_eq!(r.status, Status::Indeterminate);
        assert_ne!(r.status, Status::Pass);
        assert!(
            r.measured.is_none(),
            "no measurement for an unsupported predicate"
        );
    }

    #[test]
    fn stub_backend_makes_every_measurable_obligation_indeterminate() {
        // With the dependency-free stub (no kernel), the measurement is a backend
        // error => the obligation is Indeterminate (a soft fail), NEVER a silent
        // pass. This is the no-OCCT path datum-core must support.
        let d = design_of(&two_gear_program("clearance(g1, g2) >= 0.2mm"));
        let mut b = StubBackend::new();
        let report = discharge(&d, &mut b);
        let r = &report.results[0];
        assert_eq!(r.status, Status::Indeterminate);
        assert!(r.measured.is_none());
        assert!(
            !report.has_hard_failure(),
            "indeterminate is a soft, not hard, fail"
        );
        assert!(!report.is_all_pass());
    }

    #[test]
    fn discharge_is_deterministic_in_iteration_order() {
        // Two obligations: the report lists them in source order, every run.
        let src = r#"
            struct GearMesh { module: Length, pa: Angle, teeth: Count }
            fn main() {
                process fdm;
                emit pair();
            }
            fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(module * teeth, 6.0mm, axis);
                provide(blank.axis, GearMesh { module: module, pa: pa, teeth: teeth });
                return blank;
            }
            fn pair(module: Length = 2.0mm, pa: Angle = 20deg) -> Solid {
                let g1 = gear(module, 17, pa);
                let g2 = gear(module, 31, pa);
                connect(mesh(g1), mesh(g2));
                obligation(clearance(g1, g2) >= 0.2mm, fdm);
                obligation(interference(g1, g2) <= 0.0, fdm);
                return union(g1, g2);
            }
        "#;
        let d = design_of(src);
        let mut b = FakeBackend::with_distance(9.0);
        let r1 = discharge(&d, &mut b);
        let mut b2 = FakeBackend::with_distance(9.0);
        let r2 = discharge(&d, &mut b2);
        // The first obligation is the clearance, the second the interference, in
        // both runs (source order, reproducible).
        assert_eq!(r1.results.len(), 2);
        assert_eq!(r1.results[0].metric, Some(Metric::Clearance));
        assert_eq!(r1.results[1].metric, Some(Metric::Interference));
        assert_eq!(r1, r2, "discharge must be reproducible");
    }

    #[test]
    fn near_boundary_band_is_a_band_not_exact_equality() {
        // A value just inside the band is indeterminate; a value just outside is
        // a confident verdict. We must never use exact float `==` at the boundary.
        let pred = ObligationPredicate {
            metric: Metric::Clearance,
            a: crate::ir::ShapeId(0),
            b: crate::ir::ShapeId(1),
            op: CompareOp::Ge,
            threshold: Quantity::mm(0.2),
            span: Span::new(0, 0),
            reference: None,
        };
        // Just inside the band (0.2 + half-epsilon): indeterminate.
        assert_eq!(
            evaluate_predicate(0.2 + NEAR_BOUNDARY_EPSILON / 2.0, &pred),
            Status::Indeterminate
        );
        // Comfortably above: pass.
        assert_eq!(evaluate_predicate(0.2 + 1.0, &pred), Status::Pass);
        // Comfortably below: fail.
        assert_eq!(evaluate_predicate(0.2 - 1.0, &pred), Status::Fail);
    }

    /// A 10 mm PLA cube `b` (solid infill) and a second identical PLA cube `c` in an
    /// assembly `pair`, plus `obligations`.
    fn mass_program(infill: &str, obligations: &str) -> String {
        format!(
            "fn main() {{
                process fdm {{ infill: {infill} }};
                let b = box(10mm, 10mm, 10mm);
                b.material = pla;
                let c = box(10mm, 10mm, 10mm);
                c.material = pla;
                let pair = assembly(b, c);
                let hold = 1N;
                {obligations}
                emit b;
            }}"
        )
    }

    // Value: protects=the one rule for equal figures holds on both sides of zero, and is the one that a
    // `mass` obligation is decided by; fails_when=an exact negative number is no number of its own
    // (`between -5 and -5`), or the rule and the obligation part; why_new=the measured figures are all
    // positive; seam=is_alike, shown_as_one, evaluate_physical; no_claim=-
    #[test]
    fn equal_figures_are_told_as_one_number() {
        for one in [-5.0, -1e-9, 0.0, 1e-9, 5.0, 3.1e7] {
            assert_eq!(shown_as_one((one, one)), Some(one));
            let mut pred = ObligationPredicate {
                metric: Metric::Mass,
                a: ShapeId(0),
                b: ShapeId(0),
                op: CompareOp::Eq,
                threshold: Quantity::mm(0.0),
                span: Span::new(0, 0),
                reference: None,
            };
            for (share, alike) in [(9e-7, true), (1.1e-6, one == 0.0)] {
                let more: f64 = one + one.abs() * share;
                assert_eq!(is_alike(one, more), alike, "{one} {more}");
                assert_eq!(is_alike(more, one), alike, "{one} {more}");
                assert_eq!(shown_as_one((one, more)).is_some(), alike, "{one} {more}");
                pred.threshold.value = more;
                let status = evaluate_physical(one, &pred);
                assert_eq!(status == Status::Pass, alike, "{one} {more}");
            }
        }
        assert!(!is_alike(-5.0, 5.0) && !is_alike(f64::NAN, f64::NAN));
        let endless = [f64::INFINITY, f64::NEG_INFINITY, f64::NAN];
        for other in [endless[0], endless[1], endless[2], -5.0, 0.0, 5.0] {
            for none in endless {
                assert!(!is_alike(none, other) && !is_alike(other, none));
            }
        }
    }

    #[test]
    fn physical_properties_are_indeterminate_without_the_kernel() {
        // B14: the stub backend measures nothing — never a number, never a pass.
        let d = design_of(&mass_program(
            "1.0",
            "obligation(volume(b) <= 2000 * 1mm * 1mm * 1mm, fdm);
             obligation(mass(b) <= hold / standard_gravity(), fdm);
             obligation(2 * weight(pair) <= hold, fdm);",
        ));
        let report = discharge(&d, &mut StubBackend::new());
        assert_eq!(report.results.len(), 3);
        for r in &report.results {
            assert_eq!(r.status, Status::Indeterminate, "{r:?}");
            assert!(r.measured.is_none());
            assert!(r.detail.contains("could not measure"), "{}", r.detail);
        }
    }

    #[test]
    fn volume_mass_and_weight_come_from_the_kernel_volume_and_the_material() {
        // A scripted kernel volume of 1000 mm³ per part; PLA is 1.24 g/cm³.
        let d = design_of(&mass_program(
            "1.0",
            "obligation(volume(b) <= 1000.5 * 1mm * 1mm * 1mm, fdm);
             obligation(mass(b) <= hold / standard_gravity(), fdm);
             obligation(2 * weight(pair) <= hold, fdm);
             obligation(weight(pair) >= 1N, fdm);",
        ));
        let mut b = FakeBackend::with_volume(1000.0);
        let report = discharge(&d, &mut b);
        let r = &report.results;
        assert_eq!(r[0].status, Status::Pass, "{:?}", r[0]);
        assert_eq!(r[0].measured, Some(1000.0));
        // 1000 mm³ × 1.24e-9 t/mm³ = 1.24e-6 t = 1.24 g.
        let m = r[1].measured.unwrap();
        assert!((m - 1.24e-6).abs() < 1e-18, "{m}");
        assert!(r[1].detail.contains("1.24g"), "{}", r[1].detail);
        // The pair: 2.48 g × g₀ = 0.024320 N; `2 * weight <= 1N` is `weight <= 0.5N`.
        let w = r[2].measured.unwrap();
        assert!(
            (w - 2.48e-6 * crate::units::STANDARD_GRAVITY).abs() < 1e-12,
            "{w}"
        );
        assert_eq!(r[2].threshold, Some(0.5));
        assert_eq!(r[2].status, Status::Pass);
        assert_eq!(r[3].status, Status::Fail);
        assert!(
            r[3].detail.contains("violates required >= 1N"),
            "{}",
            r[3].detail
        );
        // The two cubes are the same construction: measured ONCE for the whole run.
        assert_eq!(b.volume_calls, 1);
    }

    #[test]
    fn a_sparse_infill_solid_mass_proves_only_an_upper_bound() {
        let d = design_of(&mass_program(
            "0.2",
            "obligation(mass(b) <= hold / standard_gravity(), fdm);
             obligation(weight(b) >= 0.001N, fdm);",
        ));
        let report = discharge(&d, &mut FakeBackend::with_volume(1000.0));
        let r = &report.results;
        assert_eq!(r[0].status, Status::Pass);
        assert!(
            r[0].detail.contains("upper bound of the printed one"),
            "{}",
            r[0].detail
        );
        assert_eq!(r[1].status, Status::Indeterminate);
        assert!(r[1].detail.contains("20 % infill"), "{}", r[1].detail);
    }

    // Value: protects=the solid weight of a part printed with sparse infill violates no upper bound, and
    // only what is not printed so does (issue #69); fails_when=`<=` below the solid weight is a hard
    // FAIL, or passes, or an assembly whose solid member alone is too heavy is left open; why_new=
    // the test above asks for a bound the solid part meets; seam=discharge_physical,
    // PartSolids::bounds; no_claim=how much a printed part weighs
    #[test]
    fn a_sparse_infill_solid_mass_violates_no_upper_bound() {
        // Each cube weighs 1.24 g solid, 0.01216 N; `c` is printed solid.
        let d = design_of(&mass_program(
            "0.2",
            "c.process = fdm { infill: 1.0 };
             obligation(weight(b) <= 0.01N, fdm);
             obligation(weight(b) < 0.0122N, fdm);
             obligation(weight(b) >= 0.01N, fdm);
             obligation(weight(pair) <= 0.02N, fdm);
             obligation(weight(pair) <= 0.0245N, fdm);
             obligation(weight(pair) <= 0.01N, fdm);
             obligation(weight(c) <= 0.01N, fdm);
             obligation(volume(b) <= 900 * 1mm * 1mm * 1mm, fdm);",
        ));
        let report = discharge(&d, &mut FakeBackend::with_volume(1000.0));
        use Status::{Fail, Indeterminate, Pass};
        let status: Vec<Status> = report.results.iter().map(|r| r.status).collect();
        let want = [
            Indeterminate,
            Pass,
            Indeterminate,
            Indeterminate,
            Pass,
            Fail,
            Fail,
            Fail,
        ];
        assert_eq!(status, want, "{:#?}", report.results);
        let r = &report.results;
        assert!(
            r[0].detail
                .contains("SOLID part (0.0121602N), over the required <= 0.01N")
                && r[0].detail.contains("20 % infill"),
            "{}",
            r[0].detail
        );
        assert!((r[0].measured.unwrap() - 0.0121602).abs() < 1e-6);
        assert!(
            r[5].detail
                .contains("printed solid or not printed holds 0.0121602N alone"),
            "{}",
            r[5].detail
        );
    }

    // Value: protects=what is known of a part with sparse infill decides a lower bound: not even the solid
    // part is heavy enough, or what is printed solid is alone; fails_when=every `>=` on such a part is
    // INDETERMINATE (issue #102), or the solid weight passes one; why_new=the tests above ask for upper
    // bounds, and for a lower one the solid part meets; seam=physical_without; no_claim=as above
    #[test]
    fn what_a_sparse_part_cannot_weigh_violates_a_lower_bound() {
        // As above: `b` weighs up to 0.01216 N, and `c` just that.
        let d = design_of(&mass_program(
            "0.2",
            "c.process = fdm { infill: 1.0 };
             obligation(weight(b) >= 0.02N, fdm);
             obligation(weight(b) > 0.0121N, fdm);
             obligation(weight(b) == 0.02N, fdm);
             obligation(weight(b) == 0.01N, fdm);
             obligation(weight(pair) >= 0.012N, fdm);
             obligation(weight(pair) >= 0.013N, fdm);
             obligation(weight(pair) >= 0.025N, fdm);
             obligation(weight(pair) == 0.012N, fdm);",
        ));
        let r = discharge(&d, &mut FakeBackend::with_volume(1000.0)).results;
        use Status::{Fail, Indeterminate, Pass};
        let status: Vec<Status> = r.iter().map(|r| r.status).collect();
        let want = [
            Fail,
            Indeterminate,
            Fail,
            Indeterminate,
            Pass,
            Indeterminate,
            Fail,
            Fail,
        ];
        assert_eq!(status, want, "{r:#?}");
        let told = "printed solid or not printed holds 0.0121602N alone";
        assert!(r[4].detail.contains(told), "{}", r[4].detail);
        assert!(r[7].detail.contains(told), "{}", r[7].detail);
        assert!(!r[0].detail.contains("alone"), "{}", r[0].detail);
    }

    #[test]
    fn a_physical_measurement_on_its_threshold_is_indeterminate() {
        // Within one part in a million of the threshold: the relative band.
        let d = design_of(&mass_program(
            "1.0",
            "obligation(volume(b) <= 1000 * 1mm * 1mm * 1mm, fdm);",
        ));
        let report = discharge(&d, &mut FakeBackend::with_volume(1000.0004));
        assert_eq!(report.results[0].status, Status::Indeterminate);
    }

    // Value: protects=a volume the kernel could not bound decides no obligation; fails_when=the
    // error it reports beside the volume (infinite where a face fell back to the fixed rule) is
    // dropped and the number is compared as if it were exact; why_new=only the check of a boolean
    // read that error; seam=GeometryBackend::volume_error; no_claim=which faces fall back
    #[test]
    fn a_volume_of_unknown_error_decides_nothing() {
        let d = design_of(&mass_program(
            "1.0",
            "obligation(volume(b) <= 2000 * 1mm * 1mm * 1mm, fdm);
             obligation(mass(b) <= hold / standard_gravity(), fdm);",
        ));
        let with = |volume_error: f64| {
            let mut b = FakeBackend::with_volume(1000.0);
            b.volume_error = volume_error;
            discharge(&d, &mut b).results
        };
        assert!(with(1e-4).iter().all(|r| r.status == Status::Pass));
        for off in [0.1, f64::INFINITY] {
            for r in with(off) {
                assert_eq!(r.status, Status::Indeterminate, "{off}: {r:?}");
                assert!(r.detail.contains("closely enough"), "{}", r.detail);
            }
        }
    }

    /// Members `a` and `b` of a compound, 1000 mm³ each, share `volume` mm³.
    fn shares(a: u32, b: u32, volume: f64) -> SolidOverlap {
        SolidOverlap {
            volume,
            error: 0.0,
            at: [0.0; 3],
            within: [[0.0; 3]; 2],
            of: [1000.0; 2],
            unknown: None,
            a: vec![a],
            b: vec![b],
        }
    }

    // Value: protects=what the members of one `union` share counts once in its volume and mass,
    // while the parts of an `assembly` keep theirs, also a union that is one of them;
    // fails_when=the members' volumes are added up (2000 mm³ where 1500 are: `>= 1900` passed),
    // the assembly's parts are taken for one part, or a union inside it is not looked at;
    // why_new=every other test measures parts that share nothing; seam=GeometryBackend::
    // volume_overlaps; no_claim=what the kernel finds shared (datum-occt discharge.rs)
    #[test]
    fn what_the_members_of_a_union_share_counts_once() {
        let mm3 = "* 1mm * 1mm * 1mm, fdm);";
        let d = design_of(&mass_program(
            "1.0",
            &format!(
                "let u = union(b, move(c, 5mm, 0mm, 0mm));
                 u.material = pla;
                 let both = assembly(u, box(10mm, 10mm, 10mm));
                 both.material = pla;
                 obligation(volume(u) >= 1900 {mm3}
                 obligation(volume(u) >= 1499 {mm3}
                 obligation(volume(u) <= 1501 {mm3}
                 obligation(volume(u) == 1500 {mm3}
                 obligation(volume(both) == 2500 {mm3}
                 obligation(volume(pair) == 2000 {mm3}
                 obligation(70 * mass(u) >= hold / standard_gravity(), fdm);"
            ),
        ));
        let mut b = FakeBackend::with_volume(1000.0);
        b.overlaps = Some(vec![shares(0, 1, 500.0)]);
        let r = discharge(&d, &mut b).results;
        let status: Vec<Status> = r.iter().map(|r| r.status).collect();
        use Status::{Fail, Pass};
        assert_eq!(status, [Fail, Pass, Pass, Pass, Pass, Pass, Pass], "{r:#?}");
        assert_eq!(r[0].measured, Some(1500.0));
        assert!(
            r[0].detail.contains("1 overlapping pair: b <-> c: 500mm³"),
            "{}",
            r[0].detail
        );
        assert!((r[6].measured.unwrap() - 1.86e-6).abs() < 1e-18, "{r:?}");
    }

    // Value: protects=parts that are the same are measured once, a union of several members too, and
    // also when they are imported; fails_when=each of 40 equal links lowers the chain and measures
    // what its members share again (240 of them: 38 s and 2 GB instead of 1 s), or a shape that is
    // not the same takes the volume of another; why_new=the pair above counts one plain part;
    // seam=same_geometry, VolumeMemo::shared; no_claim=members that connectors move (datum-occt
    // discharge.rs)
    #[test]
    fn equal_parts_are_measured_once() {
        let mm3 = "* 1mm * 1mm * 1mm, fdm);";
        let links: String = (0..40)
            .map(|i| {
                format!(
                    "let k{i} = union(box(10mm, 10mm, 10mm), box(5mm, 9mm, 9mm));
                     obligation(volume(k{i}) <= 1501 {mm3}"
                )
            })
            .collect();
        let all: Vec<String> = (0..40).map(|i| format!("k{i}")).collect();
        let d = design_of(&format!(
            "fn main() {{ process fdm; {links} emit assembly({}); }}",
            all.join(", ")
        ));
        let mut b = FakeBackend::with_volume(1000.0);
        b.overlaps = Some(vec![shares(0, 1, 500.0)]);
        let r = discharge(&d, &mut b).results;
        assert!(r.iter().all(|r| r.measured == Some(1500.0)), "{r:#?}");
        // The two boxes are different parts, each looked at by itself; what they share is one more
        // measurement.
        assert_eq!((b.volume_calls, b.overlap_calls), (2, 3));

        let d = design_of(
            "import_geometry screw \"screw.step\";
             import_geometry nut \"nut.step\";
             fn main() {
                 let a = move(screw, 1mm, 0mm, 0mm);
                 let b = move(screw, 1mm, 0mm, 0mm);
                 let c = move(screw, 2mm, 0mm, 0mm);
                 let d = move(nut, 1mm, 0mm, 0mm);
                 emit union(a, b, c, d);
             }",
        );
        let same = same_geometry(&d);
        let of: Vec<usize> = d.shapes[d.shapes.len() - 1]
            .inputs
            .iter()
            .map(|i| same[i.0])
            .collect();
        assert_eq!(of[0], of[1], "{same:?}");
        assert!(of[0] != of[2] && of[0] != of[3], "{same:?}");
    }

    // Value: protects=a report tells which solids of one member overlap; fails_when=both have the
    // member's name (`member 1 <-> member 1`); why_new=the pairs above are of two members;
    // seam=NamedNode::path_split; no_claim=solids of different members (named by those)
    #[test]
    fn overlapping_solids_of_one_member_are_numbered() {
        let d = design_of(
            "fn main() {
                 let a = box(10mm, 10mm, 10mm);
                 emit union(linear_pattern(a, 3, 8mm, datum_z()), a);
             }",
        );
        let root = ShapeId(d.shapes.len() - 1);
        let tree = crate::step_names::named_tree(&d, root, "member");
        let mut p = shares(0, 0, 200.0);
        p.a.push(0);
        p.b.push(1);
        let text = pairs_text(&[p, shares(0, 1, 100.0)], tree.as_ref());
        assert!(
            text.contains("member 1 (solid 1) <-> member 1 (solid 2): 200mm³"),
            "{text}"
        );
        assert!(text.contains("member 1 <-> a: 100mm³"), "{text}");
    }

    // Value: protects=an obligation that holds, or fails, for all solids added up and for the largest
    // one alone is decided without a look at what they share, and says so; fails_when=the members are
    // measured against each other all the same (an O-ring STL in its groove: 192 s instead of 2.5 s),
    // one of the two is reported as the volume, or a part that shares nothing by itself loses its
    // number; why_new=the tests above need the shared volume; seam=discharge_physical; no_claim=
    // what lies between the two
    #[test]
    fn what_the_sum_and_the_largest_solid_decide_needs_no_look() {
        let d = design_of(&mass_program(
            "0.2",
            "let u = union(b, move(c, 5mm, 0mm, 0mm));
             u.material = pla;
             obligation(volume(u) <= 2001 * 1mm * 1mm * 1mm, fdm);
             obligation(volume(u) >= 2001 * 1mm * 1mm * 1mm, fdm);
             obligation(volume(u) == 999 * 1mm * 1mm * 1mm, fdm);
             obligation(weight(u) <= hold, fdm);
             obligation(volume(pair) <= 2001 * 1mm * 1mm * 1mm, fdm);",
        ));
        let mut b = FakeBackend::with_volume(1000.0);
        b.overlaps = Some(vec![shares(0, 1, 500.0)]);
        let r = discharge(&d, &mut b).results;
        let status: Vec<Status> = r.iter().map(|r| r.status).collect();
        use Status::{Fail, Pass};
        assert_eq!(status, [Pass, Fail, Fail, Pass, Pass], "{r:#?}");
        for r in &r[..4] {
            assert!(r.detail.contains("whatever its solids share"), "{r:?}");
        }
        assert!(r[0].detail.contains("between 1000 and 2000mm³"), "{r:?}");
        assert!(r[4].detail.contains("volume 2000mm³"), "{r:?}");
        // Each box by itself, and nothing about the two together.
        assert_eq!(b.overlap_calls, 2);
    }

    // Value: protects=a solid an assembly names twice, by itself or as a member of two of its parts,
    // counts once, as the assembled STEP and the exported files hold it once; fails_when=each naming
    // counts (`assembly(a, a)` of 1000 mm³ passes `volume >= 1500`), or what two unions share with a
    // common solid is not taken off; why_new=every other assembly holds different parts;
    // seam=bodies; no_claim=whether the parts collide
    #[test]
    fn a_solid_an_assembly_names_twice_counts_once() {
        let d = design_of(&mass_program(
            "1.0",
            "let twice = assembly(b, b, c);
             let nested = assembly(twice, assembly(twice, b));
             let common = assembly(union(b, c), union(b, move(c, 5mm, 0mm, 0mm)));
             obligation(volume(twice) == 2000 * 1mm * 1mm * 1mm, fdm);
             obligation(volume(nested) == 2000 * 1mm * 1mm * 1mm, fdm);
             obligation(volume(common) == 2500 * 1mm * 1mm * 1mm, fdm);",
        ));
        let mut b = FakeBackend::with_volume(1000.0);
        b.overlaps = Some(vec![shares(0, 1, 500.0)]);
        for r in discharge(&d, &mut b).results {
            assert_eq!(r.status, Status::Pass, "{r:?}");
        }
    }

    // Value: protects=what solids share may stay unknown without losing what holds anyway: they hold no
    // more than all of them added up and no less than one; fails_when=`weight <= 1N` of a part of
    // 0.03 N is INDETERMINATE because one boolean went wrong, a bound beyond those two is decided, or
    // the report does not say why it is not; why_new=every other test knows the shared volume;
    // seam=SolidOverlap::unknown, discharge_physical; no_claim=which pairs the kernel cannot
    // measure (datum-occt discharge.rs)
    #[test]
    fn an_unknown_shared_volume_leaves_what_holds_anyway() {
        let lost = || SolidOverlap {
            error: 500.0,
            unknown: Some("a boolean went wrong".to_string()),
            ..shares(0, 1, 500.0)
        };
        for (op, status) in [
            (">= 999", Status::Pass),
            (">= 1001", Status::Indeterminate),
            ("<= 1999", Status::Indeterminate),
            ("<= 2001", Status::Pass),
            (">= 2001", Status::Fail),
            ("== 1500", Status::Indeterminate),
        ] {
            let d = design_of(&mass_program(
                "1.0",
                &format!(
                    "let u = union(b, move(c, 5mm, 0mm, 0mm));
                     obligation(volume(u) {op} * 1mm * 1mm * 1mm, fdm);"
                ),
            ));
            // One pair is not known, or nothing about the members together.
            for compounds_fail in [false, true] {
                let mut b = FakeBackend::with_volume(1000.0);
                b.overlaps = Some(vec![lost()]);
                b.compounds_fail = compounds_fail;
                let r = discharge(&d, &mut b).results.remove(0);
                assert_eq!(r.status, status, "{op}: {r:?}");
                let why = if compounds_fail {
                    "a compound fails"
                } else {
                    "a boolean went wrong"
                };
                assert_eq!(
                    r.detail.contains(why),
                    status == Status::Indeterminate,
                    "{op}: {r:?}"
                );
            }
        }
    }

    // Value: protects=a volume that the shared volumes leave open is decided only outside what
    // they leave open; fails_when=one end of it stands for the volume, or two ends that miss an
    // `==` on either side make a FAIL; why_new=two solids always give one number; seam=
    // counted_twice; no_claim=the bounds themselves (the test below)
    #[test]
    fn three_solids_in_one_place_are_decided_outside_what_they_leave_open() {
        // 3000 - 1250 = 1750 at least, and 250 more at most.
        let program = |op: &str| {
            mass_program(
                "1.0",
                &format!(
                    "let u = union(b, move(c, 5mm, 0mm, 0mm), move(c, 0mm, 5mm, 0mm));
                     obligation(volume(u) {op} * 1mm * 1mm * 1mm, fdm);"
                ),
            )
        };
        let verdict = |op: &str| {
            let mut b = FakeBackend::with_volume(1000.0);
            b.overlaps = Some(vec![
                shares(0, 1, 500.0),
                shares(0, 2, 500.0),
                shares(1, 2, 250.0),
            ]);
            discharge(&design_of(&program(op)), &mut b)
                .results
                .remove(0)
        };
        for (op, status, measured) in [
            (">= 1700", Status::Pass, Some(1750.0)),
            (">= 2100", Status::Fail, Some(2000.0)),
            ("<= 2100", Status::Pass, Some(2000.0)),
            ("<= 1700", Status::Fail, Some(1750.0)),
            (">= 1900", Status::Indeterminate, None),
            ("<= 1900", Status::Indeterminate, None),
            ("== 1900", Status::Indeterminate, None),
            ("== 2100", Status::Fail, Some(2000.0)),
        ] {
            let r = verdict(op);
            assert_eq!((r.status, r.measured), (status, measured), "{op}: {r:?}");
            assert!(r.detail.contains("between 1750 and 2000mm³"), "{r:?}");
        }
    }

    // Value: protects=a backend that cannot say whether solids overlap decides no volume;
    // fails_when=its error counts as "they share nothing"; why_new=the stub fails on the volume
    // itself, before that; seam=the default of GeometryBackend::volume_overlaps errs too;
    // no_claim=parts whose volume fails
    #[test]
    fn a_volume_is_not_decided_without_knowing_what_solids_share() {
        let d = design_of(&mass_program(
            "1.0",
            "obligation(volume(b) >= 1mm * 1mm * 1mm, fdm);
             obligation(volume(b) <= 2000 * 1mm * 1mm * 1mm, fdm);",
        ));
        let mut b = FakeBackend::with_volume(1000.0);
        b.overlaps = None;
        for r in discharge(&d, &mut b).results {
            assert_eq!(r.status, Status::Indeterminate, "{r:?}");
            assert!(r.detail.contains("overlaps not measured"), "{}", r.detail);
        }
        let h = StubBackend::new().box3(1.0, 1.0, 1.0).expect("box");
        assert!(StubBackend::new().volume_overlaps(h).is_err());
    }

    // Value: protects=the two ends `counted_twice` gives hold what solids weigh together, as close
    // as the pairs tell; fails_when=a shared place is taken off too often or not often enough
    // (three solids in one place), a denser solid's share is taken off at the lighter one's
    // density, solids that overlap only two by two give no single number (also three around a ring,
    // where no place lies in all of them), or many in one place come out below the largest of them;
    // why_new=the obligations above script a few pairs; seam=none; no_claim=how far apart the ends
    // are where many solids meet
    #[test]
    fn counting_shared_places_once_holds_the_true_weight() {
        // Solids of cells of 1 mm³ in a row of 24, each with a density.
        let ends = |solids: &[(u32, f64)], flip: &mut dyn FnMut() -> bool| {
            let mut pairs = Vec::new();
            for i in 0..solids.len() {
                for j in i + 1..solids.len() {
                    let both = solids[i].0 & solids[j].0;
                    if both == 0 {
                        continue;
                    }
                    // (In either order, as two kernel calls may name them.)
                    let (a, b) = if flip() { (i, j) } else { (j, i) };
                    let mut p = shares(a as u32, b as u32, f64::from(both.count_ones()));
                    p.of = [a, b].map(|k| f64::from(solids[k].0.count_ones()));
                    p.within[0][0] = f64::from(both.trailing_zeros()) + 0.1;
                    p.within[1][0] = f64::from(31 - both.leading_zeros()) + 0.9;
                    pairs.push(p);
                }
            }
            let sum: f64 = solids
                .iter()
                .map(|(c, d)| d * f64::from(c.count_ones()))
                .sum();
            let (least, most) = counted_twice(&pairs, |p| solids[p[0] as usize].1);
            (sum - most, sum - least)
        };
        let mut state = 1u64;
        let mut roll = move |n: u64| {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (state >> 33) % n
        };
        let mut single = 0;
        for case in 0..8000 {
            let n = 2 + roll(5) as usize;
            let solids: Vec<(u32, f64)> = (0..n)
                .map(|_| {
                    let mut run = || {
                        let (from, len) = (roll(20), 1 + roll(12));
                        (((1u64 << len) - 1) << from) as u32 & 0xff_ffff
                    };
                    // (In one piece, or in two.)
                    let cells = if case % 4 < 2 { run() } else { run() | run() };
                    let density = if case % 2 == 0 {
                        1.0
                    } else {
                        1.0 + roll(3) as f64
                    };
                    (cells, density)
                })
                .collect();
            let (least, most) = ends(&solids, &mut || roll(2) == 0);
            // A shared cell is made of one of the solids there.
            let (mut lightest, mut heaviest) = (0.0, 0.0);
            let mut in_three = false;
            for cell in 0..24 {
                let there: Vec<f64> = solids
                    .iter()
                    .filter(|(c, _)| c >> cell & 1 == 1)
                    .map(|s| s.1)
                    .collect();
                in_three |= there.len() > 2;
                lightest += there.iter().copied().reduce(f64::min).unwrap_or(0.0);
                heaviest += there.iter().copied().reduce(f64::max).unwrap_or(0.0);
            }
            assert!(
                least <= lightest + 1e-9 && heaviest <= most + 1e-9,
                "{solids:?}: {least} to {most}, holds {lightest} to {heaviest}"
            );
            if !in_three && case % 4 < 2 {
                single += 1;
                assert!((least - lightest).abs() < 1e-9, "{solids:?}: {least}");
                assert!((most - heaviest).abs() < 1e-9, "{solids:?}: {most}");
            }
        }
        assert!(single > 500, "{single}");
        let of = |solids: &[u32]| {
            let solids: Vec<(u32, f64)> = solids.iter().map(|&c| (c, 1.0)).collect();
            ends(&solids, &mut || true)
        };
        // Four in one place; four each one cell further; three around a ring.
        assert_eq!(of(&[0xff; 4]), (8.0, 8.0));
        assert_eq!(of(&[0x3ff, 0x7fe, 0xffc, 0x1ff8]), (10.0, 13.0));
        assert_eq!(of(&[0x0003, 0x0006, 0x0005]), (3.0, 3.0));
        // Two clusters: what is not clear in one leaves the other as it is.
        assert_eq!(of(&[0xff, 0xff, 0xff, 0x30_0000, 0x60_0000]), (11.0, 11.0));
    }

    // Value: protects=the rule of which obligations a mechanism may measure on its superset
    // check view; fails_when=an optimistic form (an upper-bound clearance, a lower-bound
    // interference, a physical property) is admitted to the view, or a conservative one — a
    // lower-bound clearance, an upper-bound pair or layout interference — dropped (a layout's
    // interference on the real parts reads a screwed part at its modeled angle only);
    // why_new=the rule is new; seam=none; no_claim=the kernel measurements themselves
    // (cli_mechanism_views, cli_discharge_poses)
    #[test]
    fn only_lower_bound_clearances_and_upper_bound_interferences_use_the_check_view() {
        let d = design_of(&mass_program(
            "1.0",
            "let layout = union(b, c);
             obligation(clearance(b, c) >= 0.2mm, fdm);
             obligation(clearance(b, c) > 0.2mm, fdm);
             obligation(interference(b, c) <= 0.0, fdm);
             obligation(interference(b, c) < 1.0, fdm);
             obligation(clearance(b, c) <= 5mm, fdm);
             obligation(clearance(b, c) == 5mm, fdm);
             obligation(interference(b, c) >= 1.0, fdm);
             obligation(interference(layout) <= 0.0, fdm);
             obligation(volume(b) <= 2000 * 1mm * 1mm * 1mm, fdm);
             obligation(mass(b) <= hold / standard_gravity(), fdm);",
        ));
        let got: Vec<bool> = d
            .obligations
            .iter()
            .map(conservative_on_check_view)
            .collect();
        assert_eq!(
            got,
            [true, true, true, true, false, false, false, true, false, false],
            "{:?}",
            d.obligations
                .iter()
                .map(|o| &o.description)
                .collect::<Vec<_>>()
        );
    }
}
