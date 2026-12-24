//! [`LowerCx`]: the state of one IR → [`ParamModel`] lowering — the parametric compile
//! and its perturbation report it reads, the [`ModelBuilder`] it fills, the geometry
//! backend frozen bodies are built with, and the diagnostics it raises.
//!
//! - **Parameters** ([`LowerCx::new`]): every parameter of the [`ParamRecord`] becomes a
//!   model [`crate::model::Parameter`] — a free one its own leaf (declared dimension,
//!   the run's value as its default), a derived one its formula's expression; the
//!   structural flag is the record's OR the report's (a structural parameter is BUILT IN
//!   by every target: no CAD parameter can follow it). Every recorded decision with a
//!   condition becomes a [`ModelGuard`]; [`ModelBuilder::finish`] derives the ranges.
//! - **Numbers** ([`LowerCx::slot_expr`]): an IR number's model expression from its
//!   binding — `Tracked` its expression (datum's arena carried over node by node, the
//!   values bit for bit the same), `Const` / an `Untracked` number that never moved a
//!   constant, a FROZEN one (it moved with a parameter, no expression says how: `W0901`)
//!   a constant plus a [`crate::model::FixedNumber`].
//! - **Frozen bodies** ([`LowerCx::freeze`]): a subtree built by the backend in the part's
//!   own modeling frame and described exactly (`GeometryBackend::describe_brep`).
//!
//! Diagnostics of the lowering (docs/ERRORS.md §4e): `W0901` (a frozen number), `W0910`
//! (a frozen body that ignores parameters), `W0911` (a derived parameter no expression
//! records), `W0912` (decisions no expression records), `E0910` (an internal error of the
//! lowering — never a source error).

use std::collections::{BTreeMap, BTreeSet};

use datum_core::assembly::Transform;
use datum_core::diag::Diagnostic;
use datum_core::geom::memo::GeomDigest;
use datum_core::geom::{ArenaMark, BrepDesc, GeometryBackend, Handle, MemberTransforms};
use datum_core::ir::{Design, PathId, Profile, ProfileId, ShapeId, ShapeKind};
use datum_core::param::check::{DependencyReport, Frozen as FrozenNumber};
use datum_core::param::slots::{ir_numbers, IrObject};
use datum_core::param::{
    Binding, ExprId as DatumExprId, GuardKind, ParamKind, ParamOrigin, ParamRecord,
    ParametricCompile, Slot, Sym,
};
use datum_core::span::Span;
use datum_core::units::Quantity;

use crate::model::{
    BodyId, BuilderMark, ComponentId, ExprId, FeatureKind, Frozen, FrozenRef, ModelBuilder,
    ModelGuard, Node, ParamModel, ParamRole, PartExpect,
};

/// The mesh deflection (mm) the surface turning of a part is measured at
/// ([`crate::model::PartExpect::turning`]): fine enough for a printed thread's flanks.
const TURNING_DEFLECTION_MM: f64 = 0.01;

pub(crate) type PartMeasurements = BTreeMap<GeomDigest, PartExpect>;

struct MeasurementAccess<'a> {
    keys: Vec<Option<GeomDigest>>,
    memo: &'a mut PartMeasurements,
}

/// The state of one lowering (see the module docs).
pub struct LowerCx<'a, B: GeometryBackend> {
    /// The parametric compile (its design carries `param: Some`).
    pub compile: &'a ParametricCompile,
    /// Its perturbation check (`check_bindings` of the same function and pins).
    pub report: &'a DependencyReport,
    /// The model being built.
    pub builder: ModelBuilder,
    /// The geometry backend frozen bodies (and, later, key points) are built with.
    pub backend: &'a mut B,
    /// Every diagnostic the lowering raised, in order.
    pub diagnostics: Vec<Diagnostic>,
    design: &'a Design,
    record: &'a ParamRecord,
    /// datum arena node → model arena node.
    memo: Vec<Option<ExprId>>,
    /// IR slot → its model expression, once built (a frozen number is reported once).
    slots: BTreeMap<Slot, ExprId>,
    /// Every IR number at the default point.
    values: BTreeMap<Slot, Quantity>,
    /// The report's frozen numbers, by slot.
    frozen: BTreeMap<Slot, usize>,
    /// The record's bindings, by slot.
    bindings: BTreeMap<&'a Slot, &'a Binding>,
    /// The slots of [`Self::slots`] in the order they were added (a rollback forgets
    /// the later ones).
    slot_log: Vec<Slot>,
    /// Discover anchors only for models whose joints will be exported.
    pub(crate) anchor_joints: bool,
    /// Whether reference shapes need the measurements emitted in reference documents.
    pub(crate) measure_references: bool,
    /// Printed threads are lowered as the target's own ISO thread on their plain cylinder /
    /// bore ([`Self::use_native_threads`]); else as datum builds them (the helix sweep).
    pub(crate) native_threads: bool,
    /// Connector poses for the global graph, or an explicit union deliverable's graph.
    member_transforms: BTreeMap<Option<ShapeId>, MemberTransforms>,
    /// Built geometry in the modeling frame, shared by checks and B-rep descriptions.
    built: BTreeMap<ShapeId, (Handle, ArenaMark)>,
    /// Content keys and successful measurements shared within this export.
    measurement_memo: Option<MeasurementAccess<'a>>,
    /// Roots whose builds must validate imported geometry again.
    external_geometry: Vec<bool>,
    /// Every subtree described for a frozen body so far (a subtree frozen at several
    /// places is built and described once).
    described: BTreeMap<ShapeId, Box<BrepDesc>>,
}

/// A point of a lowering to return to ([`LowerCx::checkpoint`]): the component's
/// features and bodies, the fixed numbers, the diagnostics and the slot memo.
#[derive(Clone, Copy, Debug)]
pub struct Checkpoint {
    builder: BuilderMark,
    diagnostics: usize,
    slots: usize,
}

/// An internal error of the lowering (`E0910`).
pub(crate) fn internal(message: impl std::fmt::Display, span: Span) -> Diagnostic {
    Diagnostic::error(
        format!("internal error in the parametric lowering: {message} — please report this"),
        span,
    )
    .with_code("E0910")
}

fn guard_kind_name(k: GuardKind) -> &'static str {
    match k {
        GuardKind::IfBranch => "if",
        GuardKind::LoopBound => "for range bound",
        GuardKind::ComprehensionBound => "comprehension range bound",
        GuardKind::Index => "list index",
        GuardKind::SegmentShape => "path segment shape",
        GuardKind::RackPhase => "rack drive tooth phase",
        GuardKind::Require => "require",
        GuardKind::Ensure => "ensure",
    }
}

impl<'a, B: GeometryBackend> LowerCx<'a, B> {
    /// Start a lowering of `compile` (checked by `report`) into a model named
    /// `model_name`: the parameters and guards are created here (see the module docs).
    /// Fails when the compile has no design / record, the report is of another function
    /// or found an internal error (`E0902` / `E0903`: the bindings cannot be trusted).
    pub fn new(
        compile: &'a ParametricCompile,
        report: &'a DependencyReport,
        backend: &'a mut B,
        model_name: &str,
    ) -> Result<Self, Vec<Diagnostic>> {
        let Some(design) = compile.design.as_ref() else {
            let mut d: Vec<Diagnostic> = compile
                .diagnostics
                .iter()
                .filter(|d| d.severity == datum_core::diag::Severity::Error)
                .cloned()
                .collect();
            if d.is_empty() {
                d.push(internal(
                    "the parametric compile produced no design",
                    Span::new(0, 0),
                ));
            }
            return Err(d);
        };
        let Some(record) = design.param.as_ref() else {
            return Err(vec![internal(
                "the design carries no parametric record (not a parametric compile)",
                Span::new(0, 0),
            )]);
        };
        if report.function.as_deref() != Some(record.function.as_str()) {
            return Err(vec![internal(
                format!(
                    "the dependency report checks `{}`, the compile ran `{}`",
                    report.function.as_deref().unwrap_or("nothing"),
                    record.function
                ),
                Span::new(0, 0),
            )]);
        }
        if report.has_internal_errors() {
            return Err(report
                .diagnostics
                .iter()
                .filter(|d| d.severity == datum_core::diag::Severity::Error)
                .cloned()
                .collect());
        }
        let mut cx = LowerCx {
            compile,
            report,
            builder: ModelBuilder::new(model_name),
            backend,
            diagnostics: Vec::new(),
            design,
            record,
            memo: vec![None; record.arena.len()],
            slots: BTreeMap::new(),
            values: ir_numbers(design).into_iter().collect(),
            frozen: report
                .frozen
                .iter()
                .enumerate()
                .map(|(i, f)| (f.slot.clone(), i))
                .collect(),
            bindings: record.binding_map(),
            slot_log: Vec::new(),
            anchor_joints: true,
            measure_references: true,
            native_threads: false,
            member_transforms: BTreeMap::new(),
            built: BTreeMap::new(),
            measurement_memo: None,
            external_geometry: import_dependent_shapes(design),
            described: BTreeMap::new(),
        };
        cx.params().map_err(|d| vec![d])?;
        cx.guards().map_err(|d| vec![d])?;
        Ok(cx)
    }

    /// The compiled design.
    pub fn design(&self) -> &'a Design {
        self.design
    }

    /// Lower every printed thread as the target's own ISO thread (LANGUAGE.md §11.4): from
    /// here on the design is `plain` — the compiled design's
    /// [`datum_core::printed_thread::plain_view`], its threads the plain cylinders / bores
    /// (the same ids, every other number the same) — which frozen bodies, anchors and the
    /// check's measurements are built from; each thread then gets a [`crate::model::Thread`]
    /// feature.
    pub fn use_native_threads(&mut self, plain: &'a Design) {
        self.design = plain;
        self.external_geometry = import_dependent_shapes(plain);
        self.native_threads = true;
    }

    pub(crate) fn member_transforms(
        &mut self,
        root: ShapeId,
        id: ShapeId,
    ) -> impl Iterator<Item = Transform> + '_ {
        let shape = &self.design.shapes[id.0];
        let explicit_union = (matches!(shape.kind, ShapeKind::Union)
            && matches!(self.design.shapes[root.0].kind, ShapeKind::Union))
        .then_some(root);
        let transforms = self
            .member_transforms
            .entry(explicit_union)
            .or_insert_with(|| {
                MemberTransforms::new(self.design, explicit_union, explicit_union.is_some())
            });
        shape.inputs.iter().map(|&input| transforms.get(input))
    }

    /// Its parametric record.
    pub fn record(&self) -> &'a ParamRecord {
        self.record
    }

    fn params(&mut self) -> Result<(), Diagnostic> {
        let record = self.record;
        for decl in &record.params {
            let structural = decl.structural || self.report.structural_param(&decl.name).is_some();
            let made = match decl.kind {
                ParamKind::Free { .. } => self
                    .builder
                    .param(&decl.name, decl.value)
                    .map(|_| ())
                    .and_then(|_| self.builder.declared_dim(&decl.name, decl.dim)),
                ParamKind::Derived {
                    expr: Sym::Tracked(e),
                } => {
                    let id = self.translate(e)?;
                    self.builder.derived_expr(&decl.name, id).map(|_| ())
                }
                // (what a constant would drive are constants: `ParamKind::Derived`)
                ParamKind::Derived { expr: Sym::Const } => {
                    let why = format!("the derived parameter `{}` follows nothing", decl.name);
                    return Err(internal(why, Span::new(0, 0)));
                }
                ParamKind::Derived {
                    expr: Sym::Untracked | Sym::WithLetters(_),
                } => {
                    self.diagnostics.push(
                        Diagnostic::warning(
                            format!(
                                "derived parameter `{}` (= {}) is computed by a formula no \
                                 expression over the parameters records: the exported model \
                                 has no such parameter, and the numbers computed from it are \
                                 held at their values at export",
                                decl.name,
                                datum_core::ir::format_quantity(&decl.value)
                            ),
                            Span::new(0, 0),
                        )
                        .with_code("W0911"),
                    );
                    continue;
                }
            };
            made.map_err(|e| internal(format!("parameter `{}`: {e}", decl.name), Span::new(0, 0)))?;
            self.builder
                .describe(
                    &decl.name,
                    decl.description.as_deref(),
                    decl.group.as_deref(),
                    decl.declared_at,
                )
                .map_err(|e| {
                    internal(format!("parameter `{}`: {e}", decl.name), Span::new(0, 0))
                })?;
            // A value `fn main` computed for the emitted call: the model holds the value,
            // not the formula — said in the parameter's comment.
            if let ParamOrigin::Emitted {
                computed: Some(src),
            } = &decl.origin
            {
                self.builder
                    .comment(
                        &decl.name,
                        &format!(
                            "computed in fn main: `{src}` = {} at export (the formula is not \
                             exported)",
                            datum_core::ir::format_quantity(&decl.value)
                        ),
                    )
                    .map_err(|e| {
                        internal(format!("parameter `{}`: {e}", decl.name), Span::new(0, 0))
                    })?;
            }
            if structural {
                self.builder
                    .structural(&decl.name)
                    .map_err(|e| internal(e, Span::new(0, 0)))?;
            }
        }
        Ok(())
    }

    fn guards(&mut self) -> Result<(), Diagnostic> {
        let record = self.record;
        let mut untracked: Vec<Span> = Vec::new();
        for g in &record.guards {
            let Some(cond) = g.cond else {
                untracked.push(g.span);
                continue;
            };
            let lhs = self.translate(cond.lhs)?;
            let rhs = self.translate(cond.rhs)?;
            self.builder.push_guard(ModelGuard {
                cond: crate::model::Cond {
                    op: cond.op,
                    lhs,
                    rhs,
                },
                outcome: g.outcome,
                structural: g.kind.is_structural(),
                note: format!(
                    "{}: {}{}{}",
                    guard_kind_name(g.kind),
                    cond.display(&record.arena),
                    if g.outcome { "" } else { " is false" },
                    if g.text_width {
                        " (the text as wide as at export)"
                    } else {
                        ""
                    }
                ),
                span: Some(g.span),
            });
        }
        self.unsaid_widths();
        if let Some(first) = untracked.first() {
            self.diagnostics.push(
                Diagnostic::warning(
                    format!(
                        "{} decision{} of the design {} on a value no expression over the \
                         parameters records: the exported model cannot check {} at another \
                         parameter point (a change that flips {} needs a re-export)",
                        untracked.len(),
                        if untracked.len() == 1 { "" } else { "s" },
                        if untracked.len() == 1 {
                            "depends"
                        } else {
                            "depend"
                        },
                        if untracked.len() == 1 { "it" } else { "them" },
                        if untracked.len() == 1 { "it" } else { "one" },
                    ),
                    *first,
                )
                .with_code("W0912"),
            );
        }
        Ok(())
    }

    /// The `W0912` of a condition on the width of a text that a parameter changes. The model draws the
    /// letters as they are, so the condition holds for them; but where nothing drawn or measured
    /// into the part depends on that parameter, no `W0910` says that the text has changed.
    fn unsaid_widths(&mut self) {
        let Some(guard) = self.record.guards.iter().find(|g| g.text_width) else {
            return;
        };
        let texts = self.report.texts.iter().map(|t| &t.depends_on);
        let sizes = self.report.frozen.iter().filter(|f| f.text_width);
        let said: BTreeSet<&String> = texts
            .chain(sizes.map(|f| &f.depends_on))
            .flatten()
            .collect();
        let unsaid = self.report.measured.iter().filter(|n| !said.contains(n));
        let names: Vec<String> = unsaid.map(|n| format!("`{n}`")).collect();
        if names.is_empty() {
            return;
        }
        let (s, it) = match names.len() {
            1 => ("", "it"),
            _ => ("s", "them"),
        };
        let message = format!(
            "a condition compares the width of a text, which is fixed at the export: it does not \
             follow parameter{s} {} — a change of {it} needs a re-export",
            names.join(", ")
        );
        let warning = Diagnostic::warning(message, guard.span).with_code("W0912");
        self.diagnostics.push(warning);
    }

    /// A model constant.
    pub fn constant(&mut self, q: Quantity) -> Result<ExprId, Diagnostic> {
        self.builder
            .c(q)
            .map_err(|e| internal(format!("constant: {e}"), Span::new(0, 0)))
    }

    /// The model expression of the datum arena node `id` (memoized; its value at the
    /// default point is checked to be the datum node's bit for bit).
    pub fn translate(&mut self, id: DatumExprId) -> Result<ExprId, Diagnostic> {
        if let Some(Some(m)) = self.memo.get(id.index()) {
            return Ok(*m);
        }
        let arena = &self.record.arena;
        // Every node `id` reaches that is not translated yet; the arena is topological
        // (operands before users), so ascending order translates operands first.
        let mut need: BTreeSet<usize> = BTreeSet::new();
        let mut stack = vec![id];
        while let Some(n) = stack.pop() {
            let i = n.index();
            if matches!(self.memo.get(i), Some(Some(_))) || !need.insert(i) {
                continue;
            }
            let node = arena.get(n).ok_or_else(|| {
                internal(format!("no datum expression node #{i}"), Span::new(0, 0))
            })?;
            node.node.for_each_operand(|c| stack.push(c));
        }
        let ids: Vec<DatumExprId> = arena.ids().collect();
        for i in need {
            let did = ids.get(i).copied().ok_or_else(|| {
                internal(format!("no datum expression node #{i}"), Span::new(0, 0))
            })?;
            let node = arena.get(did).ok_or_else(|| {
                internal(format!("no datum expression node #{i}"), Span::new(0, 0))
            })?;
            let op = |m: &Vec<Option<ExprId>>, o: DatumExprId| -> Result<ExprId, Diagnostic> {
                m.get(o.index()).copied().flatten().ok_or_else(|| {
                    internal(
                        format!("operand #{} of node #{i} not translated", o.index()),
                        Span::new(0, 0),
                    )
                })
            };
            let built = match &node.node {
                Node::Param { name, .. } => {
                    match self.builder.model().param(name).map(|p| p.role) {
                        Some(ParamRole::Free { leaf }) => Ok(leaf),
                        _ => {
                            return Err(internal(
                                format!(
                                    "expression leaf `{name}` is no free parameter of the model"
                                ),
                                Span::new(0, 0),
                            ))
                        }
                    }
                }
                Node::Const(q) => self.builder.arena().constant(*q),
                Node::Add(a, b) => {
                    let (a, b) = (op(&self.memo, *a)?, op(&self.memo, *b)?);
                    self.builder.arena().add(a, b)
                }
                Node::Sub(a, b) => {
                    let (a, b) = (op(&self.memo, *a)?, op(&self.memo, *b)?);
                    self.builder.arena().sub(a, b)
                }
                Node::Mul(a, b) => {
                    let (a, b) = (op(&self.memo, *a)?, op(&self.memo, *b)?);
                    self.builder.arena().mul(a, b)
                }
                Node::Div(a, b) => {
                    let (a, b) = (op(&self.memo, *a)?, op(&self.memo, *b)?);
                    self.builder.arena().div(a, b)
                }
                Node::Neg(a) => {
                    let a = op(&self.memo, *a)?;
                    self.builder.arena().neg(a)
                }
                Node::Call { func, args } => {
                    let mut xs = Vec::with_capacity(args.len());
                    for a in args {
                        xs.push(op(&self.memo, *a)?);
                    }
                    self.builder.arena().call(*func, &xs)
                }
            };
            let m = built.map_err(|e| internal(format!("node #{i}: {e}"), Span::new(0, 0)))?;
            let same = match (self.builder.model().arena.value(m), arena.value(did)) {
                (Some(a), Some(b)) => a.dim == b.dim && a.value.to_bits() == b.value.to_bits(),
                _ => false,
            };
            if !same {
                return Err(internal(
                    format!(
                        "the model's copy of expression node #{i} (`{}`) does not reproduce \
                         its value",
                        arena.display(did)
                    ),
                    Span::new(0, 0),
                ));
            }
            if let Some(s) = self.memo.get_mut(i) {
                *s = Some(m);
            }
        }
        self.memo
            .get(id.index())
            .copied()
            .flatten()
            .ok_or_else(|| internal("an expression was not translated", Span::new(0, 0)))
    }

    /// Every IR number the lowering carried into the model so far, with its expression
    /// (the map a check holds the model against the IR with).
    pub fn slot_exprs(&self) -> &BTreeMap<Slot, ExprId> {
        &self.slots
    }

    /// The IR number `slot` at the default point.
    pub fn slot_value(&self, slot: &Slot) -> Option<Quantity> {
        self.values.get(slot).copied()
    }

    /// The report's frozen number at `slot`, if it is one.
    pub fn frozen_number(&self, slot: &Slot) -> Option<&'a FrozenNumber> {
        let report = self.report;
        self.frozen.get(slot).and_then(|&i| report.frozen.get(i))
    }

    /// The model expression of the IR number `slot` (see the module docs). A FROZEN
    /// number is a constant and a [`crate::model::FixedNumber`] — each once, however often
    /// the slot is asked for — and a field of its object's ONE `W0901` ([`Self::finish`]).
    pub fn slot_expr(&mut self, slot: &Slot) -> Result<ExprId, Diagnostic> {
        if let Some(id) = self.slots.get(slot) {
            return Ok(*id);
        }
        let value = self.slot_value(slot).ok_or_else(|| {
            internal(
                format!("the design has no number {}", slot.describe(self.design)),
                Span::new(0, 0),
            )
        })?;
        let binding = self.bindings.get(slot).map(|b| b.sym);
        let id = if let Some(f) = self.frozen_number(slot) {
            let id = self.constant(value)?;
            let deps: Vec<&str> = f.depends_on.iter().map(String::as_str).collect();
            let note = if f.constant {
                "recorded as a constant"
            } else {
                "no expression over the parameters records it"
            };
            self.builder.fixed(&slot.describe(self.design), &deps, note);
            id
        } else {
            match binding {
                Some(Sym::Tracked(e)) => self.translate(e)?,
                Some(Sym::Const | Sym::Untracked | Sym::WithLetters(_)) => self.constant(value)?,
                None => {
                    return Err(internal(
                        format!("the number {} has no binding", slot.describe(self.design)),
                        Span::new(0, 0),
                    ))
                }
            }
        };
        self.slots.insert(slot.clone(), id);
        self.slot_log.push(slot.clone());
        Ok(id)
    }

    /// The parameters the subtree `root` depends on, in declaration order: every free
    /// parameter a tracked number under it reads, and every one a frozen number or a text under it
    /// moved with.
    pub fn subtree_params(&self, root: ShapeId) -> Vec<String> {
        self.subtrees_params(&[root])
    }

    /// There is no analytic binding for the coil and both solved seats yet.
    /// Keep every free parameter at its export value, including any upstream
    /// driver of a derived parameter.
    pub(crate) fn guard_spring_parameters(
        &mut self,
        span: Span,
    ) -> Result<Vec<String>, Vec<Diagnostic>> {
        let mut depends_on = Vec::new();
        let params = self.builder.model().params.clone();
        for p in params {
            let ParamRole::Free { leaf } = p.role else {
                continue;
            };
            if !p.structural {
                let fixed = self.constant(p.default).map_err(|d| vec![d])?;
                self.builder.push_guard(ModelGuard {
                    cond: crate::model::Cond { op: crate::model::CmpOp::Exact, lhs: leaf, rhs: fixed },
                    outcome: true,
                    structural: false,
                    note: format!("frozen spring pose requires `{}` at its export value; re-export to change it", p.name),
                    span: Some(span),
                });
            }
            depends_on.push(p.name);
        }
        Ok(depends_on)
    }

    /// [`LowerCx::subtree_params`] of several subtrees together (each free parameter once,
    /// in declaration order).
    pub fn subtrees_params(&self, roots: &[ShapeId]) -> Vec<String> {
        let mut objects = BTreeSet::new();
        for &root in roots {
            objects.extend(subtree_objects(self.design, root));
        }
        let binding = &self.bindings;
        let arena = &self.record.arena;
        let mut names: BTreeSet<String> = BTreeSet::new();
        for (slot, _) in self.values.range(..) {
            if !objects.contains(&slot.object()) {
                continue;
            }
            if let Some(b) = binding.get(slot) {
                if let Sym::Tracked(e) = b.sym {
                    names.extend(arena.reads(e));
                }
            }
            if let Some(f) = self.frozen_number(slot) {
                names.extend(f.depends_on.iter().cloned());
            }
        }
        for text in &self.report.texts {
            if objects.contains(&IrObject::Profile(text.profile)) {
                names.extend(text.depends_on.iter().cloned());
            }
        }
        self.record
            .params
            .iter()
            .filter(|p| matches!(p.kind, ParamKind::Free { .. }) && names.contains(&p.name))
            .map(|p| p.name.clone())
            .collect()
    }

    /// A body / feature name unique in `component` (`base`, `base_2`, …).
    pub fn unique_name(&self, component: ComponentId, base: &str, feature: bool) -> String {
        let taken: BTreeSet<&str> = match self.builder.model().component(component) {
            Some(c) if feature => c.features.iter().map(|f| f.name.as_str()).collect(),
            Some(c) => c.bodies.iter().map(String::as_str).collect(),
            None => BTreeSet::new(),
        };
        let base = if base.is_empty() { "body" } else { base };
        if !taken.contains(base) {
            return base.to_string();
        }
        (2..)
            .map(|k| format!("{base}_{k}"))
            .find(|n| !taken.contains(n.as_str()))
            .unwrap_or_else(|| base.to_string())
    }

    /// Build the subtree `root` with the backend in the part's own modeling frame
    /// (`geom::lower_shape_to`), describe it exactly (`describe_brep`) and add it to
    /// `component` as a new body slot named `name` made by a `Frozen` feature. Its `W0910`
    /// names the parameters the frozen body does not follow.
    pub fn freeze(
        &mut self,
        component: ComponentId,
        root: ShapeId,
        name: &str,
    ) -> Result<BodyId, Vec<Diagnostic>> {
        self.freeze_because(component, root, name, None)
    }

    /// The current state of `component`'s build, to [`Self::rollback`] to.
    pub fn checkpoint(&self, component: ComponentId) -> Checkpoint {
        Checkpoint {
            builder: self.builder.mark(component),
            diagnostics: self.diagnostics.len(),
            slots: self.slot_log.len(),
        }
    }

    /// Forget everything added to the component since `cp`: its features and body
    /// slots, the fixed numbers and diagnostics, and the slot expressions built since
    /// (a frozen number asked for again is reported again).
    pub fn rollback(&mut self, cp: &Checkpoint) {
        self.builder.truncate(&cp.builder);
        self.diagnostics.truncate(cp.diagnostics);
        for slot in self.slot_log.drain(cp.slots..) {
            self.slots.remove(&slot);
        }
    }

    /// The kernel's exact default boundary geometry, shared by fixed bodies and sheets.
    pub fn describe_shape(
        &mut self,
        root: ShapeId,
        span: Span,
    ) -> Result<Box<BrepDesc>, Vec<Diagnostic>> {
        if let Some(desc) = self.described.get(&root) {
            return Ok(desc.clone());
        }
        let desc = Box::new(self.read_shape_description(root, span)?);
        self.described.insert(root, desc.clone());
        Ok(desc)
    }

    /// Anchor matching keeps only circles and planes. Other B-rep data can be
    /// released immediately if it was not needed for a frozen feature.
    pub(super) fn anchor_candidates(
        &mut self,
        root: ShapeId,
        span: Span,
    ) -> Result<super::anchor::Candidates, Vec<Diagnostic>> {
        if let Some(desc) = self.described.get(&root) {
            Ok(super::anchor::Candidates::new(desc))
        } else {
            Ok(super::anchor::Candidates::new(
                &self.read_shape_description(root, span)?,
            ))
        }
    }

    fn read_shape_description(
        &mut self,
        root: ShapeId,
        span: Span,
    ) -> Result<BrepDesc, Vec<Diagnostic>> {
        let handle = self.build_shape(root)?;
        self.backend
            .describe_brep(handle)
            .map_err(|e| vec![e.into_diagnostic(span)])
    }

    pub(super) fn build_shape(&mut self, root: ShapeId) -> Result<Handle, Vec<Diagnostic>> {
        if let Some(&(handle, mark)) = self.built.get(&root) {
            if self.backend.arena_mark_live(mark) {
                return Ok(handle);
            }
        }
        let (handle, _) = datum_core::geom::lower_shape_to(self.design, self.backend, root)?;
        // Imported geometry keeps its per-build file validation.
        if !self.external_geometry.get(root.0).copied().unwrap_or(false) {
            self.built.insert(root, (handle, self.backend.arena_mark()));
        }
        Ok(handle)
    }

    pub(crate) fn reuse_measurements(&mut self, memo: &'a mut PartMeasurements) {
        let digests = datum_core::geom::part_measurement_digests(self.design);
        self.measurement_memo = Some(MeasurementAccess {
            keys: digests,
            memo,
        });
    }

    /// datum's own build of shape `root` measured as a [`PartExpect`] (`None`: the backend
    /// cannot build or measure it — the stub backend).
    pub fn measure_shape(&mut self, root: ShapeId) -> Option<PartExpect> {
        let digest = if self.external_geometry.get(root.0).copied().unwrap_or(false) {
            None
        } else {
            self.measurement_memo
                .as_ref()
                .and_then(|access| access.keys.get(root.0).copied().flatten())
        };
        if let (Some(key), Some(access)) = (digest, &self.measurement_memo) {
            if let Some(expect) = access.memo.get(&key) {
                return Some(expect.clone());
            }
        }
        let h = self.build_shape(root).ok()?;
        let expect = self.measure_handle(h)?;
        if let (Some(key), Some(access)) = (digest, &mut self.measurement_memo) {
            access.memo.insert(key, expect.clone());
        }
        Some(expect)
    }

    /// A built shape measured as a [`PartExpect`] (`None`: the backend cannot measure it).
    pub fn measure_handle(&mut self, h: datum_core::geom::Handle) -> Option<PartExpect> {
        let b = &mut *self.backend;
        let (volume, area) = (b.volume(h).ok()?, b.surface_area(h).ok()?);
        let bbox = b.measure_bbox_tight(h).ok()?;
        let solids = b.solids_of(h).ok()?.len();
        let finite = bbox
            .min
            .iter()
            .chain(bbox.max.iter())
            .all(|v| v.is_finite());
        // The surface's turning (the area bound of the check, `PartExpect::tolerances`),
        // on a mesh fine enough for a thread's flanks.
        let turning = b
            .triangulate(h, TURNING_DEFLECTION_MM)
            .map(|m| crate::model::mesh_turning(&m.positions, &m.tris))
            .ok()?;
        (volume.is_finite() && area.is_finite() && finite && turning.is_finite()).then_some(
            PartExpect {
                solids,
                volume,
                area,
                min: bbox.min,
                max: bbox.max,
                turning,
                threads: 0,
            },
        )
    }

    /// [`Self::freeze`], with the reason the subtree has no parametric form (said in the
    /// `W0910`).
    pub fn freeze_because(
        &mut self,
        component: ComponentId,
        root: ShapeId,
        name: &str,
        why: Option<&str>,
    ) -> Result<BodyId, Vec<Diagnostic>> {
        let design = self.design;
        let Some(shape) = design.shapes.get(root.0) else {
            return Err(vec![internal(
                format!("no shape #{} to freeze", root.0),
                Span::new(0, 0),
            )]);
        };
        if self.builder.model().component(component).is_none() {
            return Err(vec![internal(
                format!("no component #{} to freeze into", component.0),
                shape.span,
            )]);
        }
        let desc = self.describe_shape(root, shape.span)?;
        // A flattened spring assembly also freezes connector-driven member poses.
        // Shape slots alone cannot account for changes to those poses.
        let ignores = if datum_core::assembly_export::spring_assembly_graph(design, root).is_some()
        {
            self.guard_spring_parameters(shape.span)?
        } else {
            self.subtree_params(root)
        };
        let what = shape_kind_name(&shape.kind);
        if !ignores.is_empty() {
            let names: Vec<String> = ignores.iter().map(|n| format!("`{n}`")).collect();
            self.diagnostics.push(
                Diagnostic::warning(
                    format!(
                        "{what} #{} is exported as a FROZEN body (its exact geometry at \
                         export{}): it does not follow parameter{} {} — a change of {} needs a \
                         re-export",
                        root.0,
                        why.map(|w| format!("; {w}")).unwrap_or_default(),
                        if names.len() == 1 { "" } else { "s" },
                        names.join(", "),
                        if names.len() == 1 { "it" } else { "them" }
                    ),
                    shape.span,
                )
                .with_code("W0910"),
            );
        }
        Ok(self.add_frozen_body(
            component,
            name,
            FrozenRef {
                id: format!("{what} #{}", root.0),
                brep: Some(desc),
            },
            ignores,
            why.unwrap_or(""),
        ))
    }

    pub(crate) fn add_frozen_body(
        &mut self,
        component: ComponentId,
        name: &str,
        geometry: FrozenRef,
        ignores: Vec<String>,
        reason: &str,
    ) -> BodyId {
        let body_name = self.unique_name(component, name, false);
        let body = self.builder.body(component, &body_name);
        let feature_name = self.unique_name(component, &format!("frozen_{body_name}"), true);
        self.builder.feature(
            component,
            &feature_name,
            FeatureKind::Frozen(Frozen {
                body,
                geometry,
                ignores,
                reason: reason.to_string(),
            }),
        );
        body
    }

    /// Derive the ranges, validate and return the model with every diagnostic raised.
    pub fn finish(self) -> Result<(ParamModel, Vec<Diagnostic>), Vec<Diagnostic>> {
        let mut diagnostics = self.diagnostics;
        // The frozen numbers the model holds, ONE `W0901` per IR object (in the order the
        // lowering first used each).
        let used: Vec<&FrozenNumber> = self
            .slot_log
            .iter()
            .filter_map(|s| self.frozen.get(s).and_then(|&i| self.report.frozen.get(i)))
            .collect();
        diagnostics.extend(datum_core::param::check::frozen_diagnostics(
            &used,
            self.design,
        ));
        match self.builder.finish() {
            Ok(m) => Ok((m, diagnostics)),
            Err(e) => {
                diagnostics.push(internal(
                    format!("the lowered model is invalid: {e}"),
                    Span::new(0, 0),
                ));
                Err(diagnostics)
            }
        }
    }
}

/// The lower-case name of a shape kind (`box`, `fillet_edges`, …), for messages and ids.
pub fn shape_kind_name(kind: &ShapeKind) -> String {
    let dbg = format!("{kind:?}");
    let head = dbg.split([' ', '{', '(']).next().unwrap_or("shape");
    let mut out = String::new();
    for (i, c) in head.chars().enumerate() {
        if c.is_uppercase() {
            if i > 0 {
                out.push('_');
            }
            out.extend(c.to_lowercase());
        } else {
            out.push(c);
        }
    }
    out
}

fn import_dependent_shapes(design: &Design) -> Vec<bool> {
    if design.imported_assets.is_empty() {
        return Vec::new();
    }
    // Fit obligations can read imports outside the requested root, and check views
    // may recompose its geometry from other views' placed members.
    if design.check_view
        || design.obligations.iter().any(|o| {
            o.predicate.as_ref().is_some_and(|p| {
                matches!(
                    design.shapes.get(p.a.0).map(|s| &s.kind),
                    Some(ShapeKind::PocketToFit { .. } | ShapeKind::InsertionBevel { .. })
                )
            })
        })
    {
        return vec![true; design.shapes.len()];
    }
    let mut external = Vec::with_capacity(design.shapes.len());
    for shape in &design.shapes {
        let uses_asset = matches!(
            shape.kind,
            ShapeKind::ImportedSolid { .. } | ShapeKind::ImportedAssembly { .. }
        ) || shape
            .inputs
            .iter()
            .any(|id| external.get(id.0).copied().unwrap_or(true));
        external.push(uses_asset);
    }
    external
}

/// Every IR object the subtree `root` is built from: its shapes (inputs, recursively),
/// their profiles (through offset / fillet chains) and paths.
pub fn subtree_objects(design: &Design, root: ShapeId) -> BTreeSet<IrObject> {
    let mut out = BTreeSet::new();
    let mut stack = vec![root];
    let mut profiles: Vec<ProfileId> = Vec::new();
    let mut paths: Vec<PathId> = Vec::new();
    while let Some(id) = stack.pop() {
        if !out.insert(IrObject::Shape(id)) {
            continue;
        }
        let Some(s) = design.shapes.get(id.0) else {
            continue;
        };
        stack.extend(s.inputs.iter().copied());
        match &s.kind {
            ShapeKind::RevolveProfile { profile, .. } | ShapeKind::Extrude { profile, .. } => {
                profiles.push(*profile)
            }
            ShapeKind::Sweep { profile, path } => {
                profiles.push(*profile);
                paths.push(*path);
            }
            ShapeKind::SweepSections { profiles: ps, path } => {
                profiles.extend(ps.iter().copied());
                paths.push(*path);
            }
            ShapeKind::PlacedLoft { sections } => {
                profiles.extend(sections.iter().map(|s| s.profile))
            }
            ShapeKind::Loft { profiles: ps, .. } => profiles.extend(ps.iter().copied()),
            _ => {}
        }
    }
    while let Some(p) = profiles.pop() {
        if !out.insert(IrObject::Profile(p)) {
            continue;
        }
        if let Some(Profile::Offset { base, .. } | Profile::Fillet { base, .. }) =
            design.profiles.get(p.0)
        {
            profiles.push(*base);
        }
    }
    while let Some(p) = paths.pop() {
        if !out.insert(IrObject::Path(p)) {
            continue;
        }
        // A `sub_path` reads its base path's numbers too.
        if let Some(datum_core::ir::Path::Sub { base, .. }) = design.paths.get(p.0) {
            paths.push(*base);
        }
    }
    out
}
