//! The parametric EXPORT pipeline: a datum design → a [`ParamModel`] → a target's files.
//!
//! 1. [`prepare`]: [`compile_parametric`] of the part function (`--fn`, else the first
//!    `emit` of `fn main`) as the build runs it — for `fn main`'s emitted deliverable `main`
//!    itself runs and the emitted call's arguments are the parameters' values (its
//!    `process` settings block included); a function `main` does not emit runs directly,
//!    pinned as `datum configure` pins it, with the build's process — `--set` overriding
//!    either; then the BUILD CHECK ([`check_against_build`], `E0924`: the exported design is
//!    exactly what datum builds at the same values, or nothing is written) and
//!    [`check_bindings`] — the perturbation check every number's binding is held against.
//! 2. [`lower`]: a [`LowerCx`] over both; the deliverable (the function's returned solid
//!    or part) planned by datum's own assembly rules
//!    ([`crate::lower::assembly::plan_deliverable`]: one component per distinct part,
//!    occurrences at the solved poses, sub-assemblies, purchased / reference parts,
//!    connectors), every pose checked against the design re-run with each parameter moved
//!    (`W0920` for a pose that moves), each distinct part filled by
//!    [`crate::lower::part::lower_part`], then [`LowerCx::finish`].
//! 3. [`emit`]: the target's files; a component the target reports it cannot build is
//!    lowered again as ONE frozen body (`W0921`) and emitted again — never dropped.
//!
//! [`lower_design`] is steps 1–2 in one call. Everything is deterministic: the same design,
//! pins and options give the same model and the same bytes.
//!
//! Diagnostics (docs/ERRORS.md §4e): the compile's own; `W0901` / `W0910`–`W0912` of the
//! lowering; `W0920` (a fixed pose that depends on a parameter), `W0921` (a component frozen
//! because the target cannot build it), `E0921` (a pose that cannot be derived), `E0922`
//! (the target cannot build the model at all), `E0924` (the parametric compile does not
//! build what datum builds), `E0509` (the function returns no solid or part).

use std::collections::{BTreeMap, BTreeSet};

use datum_core::diag::{Diagnostic, Severity};
use datum_core::geom::GeometryBackend;
use datum_core::ir::{Design, ShapeId};
use datum_core::param::check::{check_compiled_bindings, DependencyReport};
use datum_core::param::{
    check_against_build, compile_parametric_calibrated, compile_parametric_only, ParametricCompile,
};
use datum_core::pipeline::CompileInput;
use datum_core::span::Span;
use datum_core::units::Quantity;

use crate::lower::assembly::{
    lower_deliverable, plan_deliverable, plan_poses, AssemblyPlan, DeliverableOptions,
    LoweredDeliverable,
};
use crate::lower::cx::{LowerCx, PartMeasurements};
use crate::lower::joints::MovedPlan;
use crate::model::ParamModel;
use crate::target::{EmitError, EmitOptions, OutputFile, ParamTarget};

/// A compiled and checked part function, ready to lower ([`prepare`]).
#[derive(Debug)]
pub struct Prepared<'a> {
    /// The design input (re-compiled at moved parameters for the pose check).
    pub input: CompileInput<'a>,
    /// The part function asked for (`None`: the first `emit` of `fn main`).
    pub target: Option<String>,
    /// The caller's pins.
    pub pinned: BTreeMap<String, Quantity>,
    /// The parameters exported (`None`: every one; [`compile_parametric_only`]).
    pub only: Option<BTreeSet<String>>,
    /// The parametric compile (its design is the exported one).
    pub compile: ParametricCompile,
    /// Its perturbation check.
    pub report: DependencyReport,
    /// Lower printed threads as datum builds them — the printed helix solid
    /// (`--printed-threads`) — instead of the target's own ISO thread on the plain cylinder /
    /// bore (the default, LANGUAGE.md §11.4). The checks before the export always run on the
    /// printed design ([`Self::design`]).
    pub printed_threads: bool,
}

/// Every diagnostic of `ds` that is an error.
fn errors(ds: &[Diagnostic]) -> Vec<Diagnostic> {
    ds.iter()
        .filter(|d| d.severity == Severity::Error)
        .cloned()
        .collect()
}

/// Step 1 (see the module docs): compile the part function of `input` parametrically, check
/// it against datum's build and check its bindings. `Err` holds every diagnostic of a
/// compile that failed (the usage codes `E0473` / `E0475` / `E0477` / `E0478` included),
/// `E0509` for a function that returns no solid or part, the build check's `E0924`, or the
/// binding check's internal errors (`E0902` / `E0903`).
pub fn prepare<'a>(
    input: CompileInput<'a>,
    target: Option<&str>,
    pinned: &BTreeMap<String, Quantity>,
) -> Result<Prepared<'a>, Vec<Diagnostic>> {
    prepare_only(input, target, pinned, None)
}

/// [`prepare`] exporting only the parameters `only` names (rows: `hub`, `c.tb`); every
/// other one is held at its value, a constant of the model (`None`: every one).
pub fn prepare_only<'a>(
    input: CompileInput<'a>,
    target: Option<&str>,
    pinned: &BTreeMap<String, Quantity>,
    only: Option<&BTreeSet<String>>,
) -> Result<Prepared<'a>, Vec<Diagnostic>> {
    let compile = compile_parametric_only(input, target, pinned, only);
    prepare_compile(input, target, pinned, only, compile)
}

/// [`prepare_only`] built with the printer calibration `calibration` (LANGUAGE.md §11.4):
/// the exported design, its reference build and every re-compile at moved parameters print
/// the calibrated threads.
pub fn prepare_calibrated<'a>(
    input: CompileInput<'a>,
    target: Option<&str>,
    pinned: &BTreeMap<String, Quantity>,
    only: Option<&BTreeSet<String>>,
    calibration: &datum_core::calibration::Calibration,
) -> Result<Prepared<'a>, Vec<Diagnostic>> {
    let compile = compile_parametric_calibrated(input, target, pinned, only, calibration);
    prepare_compile(input, target, pinned, only, compile)
}

fn prepare_compile<'a>(
    input: CompileInput<'a>,
    target: Option<&str>,
    pinned: &BTreeMap<String, Quantity>,
    only: Option<&BTreeSet<String>>,
    compile: ParametricCompile,
) -> Result<Prepared<'a>, Vec<Diagnostic>> {
    if compile.has_errors() || compile.design.is_none() {
        let mut d = compile.diagnostics;
        if errors(&d).is_empty() {
            d.push(
                Diagnostic::error(
                    "internal error: the parametric compile produced no design",
                    Span::new(0, 0),
                )
                .with_code("E0910"),
            );
        }
        return Err(d);
    }
    if compile.root.is_none() {
        let name = compile
            .model
            .as_ref()
            .map(|m| m.fn_name.clone())
            .unwrap_or_else(|| "the part function".to_string());
        let mut d = compile.diagnostics;
        d.push(
            Diagnostic::error(
                format!(
                    "nothing to export: `{name}` returns no solid or part (a purchased \
                     standard part is not fabricated — `datum bom` lists it)"
                ),
                Span::new(0, 0),
            )
            .with_code("E0509"),
        );
        return Err(d);
    }
    if let Err(mut errors) = check_against_build(&compile) {
        let mut d: Vec<Diagnostic> = compile
            .diagnostics
            .iter()
            .filter(|d| d.severity != Severity::Error)
            .cloned()
            .collect();
        d.append(&mut errors);
        return Err(d);
    }
    let report = check_compiled_bindings(&compile, only);
    if report.has_internal_errors() || report.function.is_none() {
        return Err(report.diagnostics);
    }
    Ok(Prepared {
        input,
        target: target.map(str::to_string),
        pinned: pinned.clone(),
        only: only.cloned(),
        compile,
        report,
        printed_threads: false,
    })
}

impl<'a> Prepared<'a> {
    /// Repeat preparation at different pins on this export's source snapshot.
    pub fn at_pins(
        &self,
        pins: &BTreeMap<String, Quantity>,
    ) -> Result<Prepared<'a>, Vec<Diagnostic>> {
        let only = self.only.as_ref();
        prepare_compile(
            self.input,
            self.target.as_deref(),
            pins,
            only,
            self.compile.at_pins(pins, only),
        )
        .map(|p| Prepared {
            printed_threads: self.printed_threads,
            ..p
        })
    }

    /// The exported design (the parametric compile's).
    pub fn design(&self) -> &Design {
        self.compile
            .design
            .as_ref()
            .expect("a prepared compile has a design")
    }

    /// The deliverable: the function's returned solid / part.
    pub fn root(&self) -> ShapeId {
        self.compile.root.expect("a prepared compile has a root")
    }

    /// The model's name: the deliverable's part NAME when it has one (LANGUAGE.md §7.5;
    /// the Fusion assembly / part document is named by it), else the part function's
    /// (`product`).
    pub fn model_name(&self) -> String {
        let named = match (self.compile.design.as_ref(), self.compile.root) {
            (Some(d), Some(r)) => d.part_name(r).map(str::to_string),
            _ => None,
        };
        if let Some(n) = named {
            return n;
        }
        self.compile
            .model
            .as_ref()
            .map(|m| m.fn_name.clone())
            .or_else(|| self.compile.target.as_ref().map(|t| t.callee.clone()))
            .unwrap_or_else(|| "design".to_string())
    }
}

/// How [`lower`] builds the model.
#[derive(Clone, Debug, PartialEq)]
pub struct LowerOptions {
    /// Components (by name) to build as ONE frozen body each (a target could not build
    /// them, see [`emit`]).
    pub freeze: BTreeSet<String>,
    /// Re-run the design with each parameter moved and warn (`W0920`) for every pose its
    /// joints do not follow there (on by default).
    pub check_poses: bool,
    /// Leave the environment out: every reference occurrence (`reference(…)`, an imported
    /// part) and what only it needs ([`ParamModel::drop_references`]). [`Lowered::plan`] and
    /// [`Lowered::deliverable`] still describe the whole deliverable.
    pub drop_references: bool,
    /// MOTION check points `(parameter, value)`: the deliverable re-planned there, each a
    /// [`crate::model::MotionCheck`] (`docs/targets/JOINTS.md` §6).
    pub motions: Vec<(String, Quantity)>,
}

impl Default for LowerOptions {
    fn default() -> Self {
        LowerOptions {
            freeze: BTreeSet::new(),
            check_poses: true,
            drop_references: false,
            motions: Vec::new(),
        }
    }
}

/// A lowered design.
#[derive(Clone, Debug)]
pub struct Lowered {
    pub model: ParamModel,
    /// Every warning of the lowering, in order.
    pub diagnostics: Vec<Diagnostic>,
    /// The deliverable's plan (components, occurrences at their solved poses).
    pub plan: AssemblyPlan,
    /// Where each planned component / occurrence went in the model.
    pub deliverable: LoweredDeliverable,
}

/// The deliverable planned with the caller's pins and `param = value` (a run that fails to
/// plan: a plan with no occurrence).
fn plan_at<B: GeometryBackend>(
    prepared: &Prepared<'_>,
    name: &str,
    backend: &mut B,
    param: &str,
    value: Quantity,
) -> MovedPlan {
    let mut pins = prepared.compile.set.clone();
    pins.insert(param.to_string(), value);
    let moved = prepared.compile.at_pins(&pins, prepared.only.as_ref());
    let plan = match (moved.design.as_ref(), moved.root) {
        (Some(d), Some(root)) => plan_poses(d, root, name, backend).ok(),
        _ => None,
    };
    MovedPlan {
        param: param.to_string(),
        value,
        plan: plan.unwrap_or_else(|| AssemblyPlan {
            root: ShapeId(0),
            members: Vec::new(),
            single: false,
            components: Vec::new(),
            occurrences: Vec::new(),
            connectors: Vec::new(),
        }),
    }
}

/// The plans of the deliverable re-run with each free, non-structural parameter moved by
/// the step its perturbation check took (declaration order). A run that fails to plan is a
/// plan with no occurrence (so no pose that moved can be confirmed — never a silent fixed
/// pose).
fn moved_plans<B: GeometryBackend>(
    prepared: &Prepared<'_>,
    name: &str,
    backend: &mut B,
) -> Vec<MovedPlan> {
    let mut out = Vec::new();
    let Some(record) = prepared.design().param.as_ref() else {
        return out;
    };
    for check in &prepared.report.params {
        let Some(step) = check.step else { continue };
        if prepared.report.structural_param(&check.name).is_some() {
            continue;
        }
        let Some(decl) = record.param(&check.name) else {
            continue;
        };
        let value = Quantity::new(decl.value.value + step, decl.value.dim);
        out.push(plan_at(prepared, name, backend, &check.name, value));
    }
    out
}

/// A Fusion export and all its sampled parameter checks on one backend.
/// Successful content-keyed measurements live only for this run.
pub struct ExportRun<'run, 'src, B: GeometryBackend> {
    prepared: &'run Prepared<'src>,
    backend: &'run mut B,
    measurements: Option<PartMeasurements>,
}

impl<'run, 'src, B: GeometryBackend> ExportRun<'run, 'src, B> {
    pub fn new(prepared: &'run Prepared<'src>, backend: &'run mut B, sample_checks: bool) -> Self {
        let reuse = sample_checks && measurement_memo_enabled(backend);
        Self {
            prepared,
            backend,
            measurements: reuse.then(PartMeasurements::new),
        }
    }

    pub fn emit(
        &mut self,
        target: &dyn ParamTarget,
        options: &EmitOptions,
        scope_of: &dyn Fn(&ParamModel) -> Result<crate::target::Scope, Vec<Diagnostic>>,
        opts: &LowerOptions,
    ) -> Result<(Lowered, Vec<OutputFile>), Vec<Diagnostic>> {
        emit_impl(
            self.prepared,
            self.backend,
            target,
            options,
            scope_of,
            opts,
            self.measurements.as_mut(),
        )
    }

    pub fn parameter_check(
        &mut self,
        pins: &BTreeMap<String, Quantity>,
        drop_references: bool,
    ) -> Result<ParamModel, Vec<Diagnostic>> {
        let prepared = self.prepared.at_pins(pins)?;
        let arena = self.backend.arena_mark();
        let result = lower_parameter_check_impl(
            &prepared,
            self.backend,
            drop_references,
            self.measurements.as_mut(),
        );
        // Sample models and their cached measurements own their data. Preserve
        // the base export's handles and release only the sample's scratch shapes.
        let _ = self.backend.arena_truncate(arena);
        result
    }
}

fn measurement_memo_enabled<B: GeometryBackend>(backend: &mut B) -> bool {
    use datum_core::geom::{memo::GEOM_MEMO_ENV, LoweringMemo, LOWERING_MEMO_ENV};
    [GEOM_MEMO_ENV, LOWERING_MEMO_ENV]
        .into_iter()
        .all(|env| LoweringMemo::from_env_value(std::env::var(env).ok().as_deref()).enabled())
        && backend.geom_memo().is_none_or(|memo| memo.enabled())
        && backend.lowering_memo().is_none_or(|memo| memo.enabled())
}

/// Step 2 (see the module docs): the prepared design as a [`ParamModel`], with every
/// warning the lowering raised.
pub fn lower<B: GeometryBackend>(
    prepared: &Prepared<'_>,
    backend: &mut B,
    opts: &LowerOptions,
) -> Result<Lowered, Vec<Diagnostic>> {
    lower_impl(prepared, backend, opts, true, None)
}

/// Lower a sampled value for a Fusion parameter check. The check compares default
/// poses and part measurements, so there is no need to find joint anchor faces or edges.
pub fn lower_for_parameter_check<B: GeometryBackend>(
    prepared: &Prepared<'_>,
    backend: &mut B,
    drop_references: bool,
) -> Result<ParamModel, Vec<Diagnostic>> {
    lower_parameter_check_impl(prepared, backend, drop_references, None)
}

fn lower_parameter_check_impl<B: GeometryBackend>(
    prepared: &Prepared<'_>,
    backend: &mut B,
    drop_references: bool,
    measurements: Option<&mut PartMeasurements>,
) -> Result<ParamModel, Vec<Diagnostic>> {
    let opts = LowerOptions {
        check_poses: false,
        drop_references,
        ..LowerOptions::default()
    };
    lower_impl(prepared, backend, &opts, false, measurements).map(|lowered| lowered.model)
}

fn lower_impl<B: GeometryBackend>(
    prepared: &Prepared<'_>,
    backend: &mut B,
    opts: &LowerOptions,
    anchor_joints: bool,
    measurements: Option<&mut PartMeasurements>,
) -> Result<Lowered, Vec<Diagnostic>> {
    let name = prepared.model_name();
    let plan = plan_deliverable(
        prepared.design(),
        Some(&prepared.report),
        prepared.root(),
        &name,
        backend,
    )?;
    let moved = if opts.check_poses && !plan.single {
        moved_plans(prepared, &name, backend)
    } else {
        Vec::new()
    };
    let motions: Vec<MovedPlan> = opts
        .motions
        .iter()
        .map(|(p, v)| plan_at(prepared, &name, backend, p, *v))
        .collect();
    // Declared before the context that borrows it.
    let plain: Design;
    let mut cx = LowerCx::new(&prepared.compile, &prepared.report, backend, &name)?;
    if !prepared.printed_threads && !prepared.design().threads.is_empty() {
        plain = datum_core::printed_thread::plain_view(prepared.design());
        cx.use_native_threads(&plain);
    }
    cx.anchor_joints = anchor_joints;
    cx.measure_references = !opts.drop_references;
    if let Some(measurements) = measurements {
        cx.reuse_measurements(measurements);
    }
    let deliverable = lower_deliverable(
        &mut cx,
        &plan,
        &DeliverableOptions {
            freeze: opts.freeze.clone(),
            moved,
            motions,
        },
    )?;
    let (mut model, diagnostics) = cx.finish()?;
    model.threads = match (
        prepared.design().threads.is_empty(),
        prepared.printed_threads,
    ) {
        (true, _) => crate::model::ThreadMode::None,
        (false, false) => crate::model::ThreadMode::Iso,
        (false, true) => crate::model::ThreadMode::Printed,
    };
    if opts.drop_references {
        model.drop_references();
    }
    Ok(Lowered {
        model,
        diagnostics,
        plan,
        deliverable,
    })
}

/// Steps 1–2 in one call: the design `input`'s part function `target_fn` (`None`: the first
/// `emit` of `fn main`) at `pinned` as a [`ParamModel`], with every warning raised (the
/// compile's included).
pub fn lower_design<B: GeometryBackend>(
    input: CompileInput<'_>,
    target_fn: Option<&str>,
    pinned: &BTreeMap<String, Quantity>,
    backend: &mut B,
    opts: &LowerOptions,
) -> Result<(ParamModel, Vec<Diagnostic>), Vec<Diagnostic>> {
    let prepared = prepare(input, target_fn, pinned)?;
    let mut diagnostics = prepared.compile.diagnostics.clone();
    let lowered = lower(&prepared, backend, opts)?;
    diagnostics.extend(lowered.diagnostics);
    Ok((lowered.model, diagnostics))
}

/// The component of an unsupported site (`component/feature` → `component`), when the
/// model has a component of that name.
fn component_of_site<'m>(model: &'m ParamModel, site: &str) -> Option<&'m str> {
    let head = site.split('/').next()?;
    model
        .components
        .iter()
        .find(|c| c.name == head)
        .map(|c| c.name.as_str())
}

/// Step 3 (see the module docs): lower and emit with `target`. A component holding a
/// construct the target reports it cannot build is lowered again as ONE frozen body
/// (`W0921`, added to the returned lowering's diagnostics) and the model emitted again; a
/// report naming no component that could still be frozen — or an invalid model — is
/// `E0922`. `scope_of` picks the emit scope from the lowered model (a named part, `--part`).
pub fn emit<B: GeometryBackend>(
    prepared: &Prepared<'_>,
    backend: &mut B,
    target: &dyn ParamTarget,
    options: &EmitOptions,
    scope_of: &dyn Fn(&ParamModel) -> Result<crate::target::Scope, Vec<Diagnostic>>,
    opts: &LowerOptions,
) -> Result<(Lowered, Vec<OutputFile>), Vec<Diagnostic>> {
    emit_impl(prepared, backend, target, options, scope_of, opts, None)
}

fn emit_impl<B: GeometryBackend>(
    prepared: &Prepared<'_>,
    backend: &mut B,
    target: &dyn ParamTarget,
    options: &EmitOptions,
    scope_of: &dyn Fn(&ParamModel) -> Result<crate::target::Scope, Vec<Diagnostic>>,
    opts: &LowerOptions,
    mut measurements: Option<&mut PartMeasurements>,
) -> Result<(Lowered, Vec<OutputFile>), Vec<Diagnostic>> {
    let mut opts = opts.clone();
    let mut refrozen: Vec<Diagnostic> = Vec::new();
    loop {
        let mut lowered = lower_impl(prepared, backend, &opts, true, measurements.as_deref_mut())?;
        let options = EmitOptions {
            scope: scope_of(&lowered.model)?,
            ..options.clone()
        };
        let fail =
            |message: String| vec![Diagnostic::error(message, Span::new(0, 0)).with_code("E0922")];
        match target.emit(&lowered.model, &options) {
            Ok(files) => {
                let mut d = refrozen;
                d.extend(lowered.diagnostics);
                lowered.diagnostics = d;
                return Ok((lowered, files));
            }
            Err(EmitError::Unsupported(list)) => {
                let mut fresh: BTreeMap<String, Vec<String>> = BTreeMap::new();
                let mut stuck: Vec<String> = Vec::new();
                for u in &list {
                    let what = format!("{} ({}): {}", u.site, u.construct.name(), u.reason);
                    match component_of_site(&lowered.model, &u.site) {
                        Some(c) if !opts.freeze.contains(c) => {
                            fresh.entry(c.to_string()).or_default().push(what)
                        }
                        _ => stuck.push(what),
                    }
                }
                if !stuck.is_empty() || fresh.is_empty() {
                    return Err(fail(format!(
                        "the {} target cannot build the exported model: {}",
                        target.name(),
                        if stuck.is_empty() {
                            list.iter()
                                .map(|u| format!("{} ({})", u.site, u.reason))
                                .collect::<Vec<_>>()
                                .join("; ")
                        } else {
                            stuck.join("; ")
                        }
                    )));
                }
                for (component, whats) in fresh {
                    refrozen.push(
                        Diagnostic::warning(
                            format!(
                                "component `{component}` is exported as ONE frozen body (its \
                                 exact geometry at export): the {} target cannot build {} — it \
                                 follows no parameter until the target can",
                                target.name(),
                                whats.join("; ")
                            ),
                            Span::new(0, 0),
                        )
                        .with_code("W0921"),
                    );
                    opts.freeze.insert(component);
                }
            }
            Err(EmitError::Invalid(errs)) => {
                let l: Vec<String> = errs.iter().map(|e| e.to_string()).collect();
                return Err(fail(format!(
                    "internal error: the lowered model is invalid for the {} target: {} — \
                     please report this",
                    target.name(),
                    l.join("; ")
                )));
            }
            Err(EmitError::Options(m)) => return Err(fail(m)),
        }
    }
}
