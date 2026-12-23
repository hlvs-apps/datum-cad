//! The PERTURBATION check ([`check_bindings`]): re-run the evaluator with one free
//! parameter moved by a small step and hold every binding against the re-run — no
//! geometry, only the evaluator.
//!
//! For each FREE parameter `p` (in declaration order):
//!
//! 1. A step `δ` is chosen so the run takes the same decisions: the recorded guards are
//!    evaluated at `p + δ` first, the re-run must record the same decisions, and its IR
//!    must have the same STRUCTURE ([`super::slots::skeleton`]: the same objects, kinds,
//!    inputs and point counts). A continuous parameter tries `±10⁻³·max(|p|, 1)`, then
//!    `/32`, then `/1024`; a whole `Count` parameter tries `±1`. When no step keeps the
//!    decisions and the structure, the parameter is STRUCTURAL (observed), with the
//!    reasons the steps were rejected for.
//! 2. Every TRACKED slot's expression, evaluated at `p + δ`, must equal the re-run's
//!    number within [`REL_TOL`] (relative). A difference is a [`Mismatch`] — an internal
//!    error (`E0902`); there must never be one.
//! 3. A CONSTANT or UNTRACKED slot whose number moved is [`Frozen`]: it depends on `p`
//!    but no expression says how (`W0901`).
//! 4. The letters of a text follow no parameter. What moves them is read from the numbers the
//!    text was made from ([`super::ParamRecord::texts`]), not from the letters: a label prints
//!    rounded numbers, which a small step may leave as they are ([`TextDependence`]).
//!
//! A parameter the record already calls structural (it reaches a range bound or an
//! index) is reported structural whether or not a step was found. A tracked COUNT slot
//! (a pattern's copies, a gear's teeth) is listed in [`DependencyReport::counts`]: a
//! parametric integer the model may drive, unlike a structural loop bound.

use std::collections::{BTreeMap, BTreeSet};

use super::slots::{ir_numbers, skeleton, Slot};
use super::{coverage, Coverage, ExprEval, GuardKind, ParamKind, ParamRecord, Sym};
use crate::diag::Diagnostic;
use crate::ir::{Design, ProfileId};
use crate::pipeline::CompileInput;
use crate::span::Span;
use crate::units::{Dimension, Quantity};

/// The relative tolerance of a prediction (and of "the number moved").
pub const REL_TOL: f64 = 1e-9;

/// Below this magnitude two numbers are equal regardless of [`REL_TOL`] (a frame
/// rotation entry of `6e-17` is a zero).
pub const ABS_FLOOR: f64 = 1e-12;

/// Why a parameter is structural.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum StructuralReason {
    /// The record says so: the parameter reaches a range bound or a list index.
    Recorded,
    /// A tried step flipped a decision (a recorded guard, or one the re-run took
    /// otherwise).
    GuardFlip,
    /// A tried step kept every decision but the IR's structure changed.
    StructureChanged,
    /// The evaluation failed at a tried step.
    EvaluationFailed,
}

/// A structural parameter and why.
#[derive(Clone, Debug, PartialEq)]
pub struct StructuralParam {
    pub name: String,
    /// Sorted, each once.
    pub reasons: Vec<StructuralReason>,
}

/// How one free parameter was checked.
#[derive(Clone, Debug, PartialEq)]
pub struct ParamCheck {
    pub name: String,
    /// The step (in the parameter's canonical unit) the numbers were checked at;
    /// `None` when no tried step kept the decisions and the structure.
    pub step: Option<f64>,
    /// How many tried steps were rejected before it.
    pub rejected_steps: usize,
}

/// A number that depends on parameters no expression of it reads.
#[derive(Clone, Debug, PartialEq)]
pub struct Frozen {
    pub slot: Slot,
    /// Its value at the checked point.
    pub value: Quantity,
    /// Whether it was bound as a constant (else untracked).
    pub constant: bool,
    /// The parameters moving which moved it, in declaration order.
    pub depends_on: Vec<String>,
    /// The builtin call that stored it.
    pub span: Span,
}

/// A tracked number whose expression did not predict the re-run (an internal error).
#[derive(Clone, Debug, PartialEq)]
pub struct Mismatch {
    pub slot: Slot,
    /// The parameter that was moved.
    pub param: String,
    /// The recorded expression, printed.
    pub expr: String,
    /// What the expression evaluated to at the moved point (`Err`: it failed).
    pub predicted: Result<Quantity, String>,
    /// What the re-run computed.
    pub actual: Quantity,
    pub span: Span,
}

/// A tracked count slot: a parametric integer.
#[derive(Clone, Debug, PartialEq)]
pub struct CountSlot {
    pub slot: Slot,
    pub expr: String,
    /// The parameters it reads.
    pub reads: Vec<String>,
}

/// A text whose letters depend on parameters: no expression says how, whether or not the step the
/// check took changed the printed text.
#[derive(Clone, Debug, PartialEq)]
pub struct TextDependence {
    pub profile: ProfileId,
    /// The parameters, in declaration order.
    pub depends_on: Vec<String>,
    /// The builtin call that made the profile.
    pub span: Span,
}

/// The outcome of [`check_bindings`]. Deterministic: everything is in IR / declaration
/// order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DependencyReport {
    /// The part function checked (its flat-program symbol); `None` when it did not
    /// compile ([`Self::diagnostics`] says why).
    pub function: Option<String>,
    /// How many IR numbers there are, and how they are bound.
    pub slots: usize,
    pub tracked: usize,
    pub constant: usize,
    pub untracked: usize,
    /// One entry per free parameter, in declaration order.
    pub params: Vec<ParamCheck>,
    /// The structural parameters, in declaration order.
    pub structural: Vec<StructuralParam>,
    /// The frozen numbers, in slot order.
    pub frozen: Vec<Frozen>,
    /// The wrong predictions — always empty unless the tracker has a bug.
    pub mismatches: Vec<Mismatch>,
    /// The tracked count slots, in slot order.
    pub counts: Vec<CountSlot>,
    /// The texts a parameter changes, in the order they were made.
    pub texts: Vec<TextDependence>,
    /// Slots without exactly one binding — always complete unless a builtin forgot one.
    pub coverage: Coverage,
    /// The compile's errors when it failed; otherwise one `W0901` per IR object holding
    /// frozen numbers ([`frozen_diagnostics`]), one `E0902` per mismatch and one `E0903`
    /// per coverage problem.
    pub diagnostics: Vec<Diagnostic>,
}

impl DependencyReport {
    /// Whether the check found an internal error (a mismatch or a coverage problem).
    pub fn has_internal_errors(&self) -> bool {
        !self.mismatches.is_empty() || !self.coverage.is_complete()
    }

    /// The structural parameter `name`, if it is one.
    pub fn structural_param(&self, name: &str) -> Option<&StructuralParam> {
        self.structural.iter().find(|s| s.name == name)
    }
}

impl Frozen {
    /// The `W0901` warning for this number.
    pub fn diagnostic(&self, design: &Design) -> Diagnostic {
        let names: Vec<String> = self.depends_on.iter().map(|n| format!("`{n}`")).collect();
        let why = if self.constant {
            "it was recorded as a constant"
        } else {
            "no expression over the parameters records it (the builtin derives it, or it \
             was computed from an untracked value)"
        };
        Diagnostic::warning(
            format!(
                "value {} (= {}) depends on parameter{} {} but is not expressible: {why}",
                self.slot.describe(design),
                crate::ir::format_quantity(&self.value),
                if names.len() == 1 { "" } else { "s" },
                names.join(", ")
            ),
            self.span,
        )
        .with_code("W0901")
    }
}

/// The `W0901` warnings of `frozen` — ONE per IR object (a shape, a profile, a path, an
/// interface, a connector, a standard part): a located interface's 12 frame numbers are one
/// warning, not twelve. Each lists the object's frozen fields with their values, grouped by
/// the parameters they depend on; an object with one frozen field reads as
/// [`Frozen::diagnostic`]. Deterministic: objects in the order of their first slot in
/// `frozen` (slot order for the report's list), fields in that order. The per-slot list
/// stays [`DependencyReport::frozen`].
pub fn frozen_diagnostics(frozen: &[&Frozen], design: &Design) -> Vec<Diagnostic> {
    let mut objects: Vec<(super::slots::IrObject, Vec<&Frozen>)> = Vec::new();
    for f in frozen {
        let obj = f.slot.object();
        match objects.iter_mut().find(|(o, _)| *o == obj) {
            Some((_, fs)) => fs.push(f),
            None => objects.push((obj, vec![f])),
        }
    }
    let quoted = |names: &[String]| -> String {
        names
            .iter()
            .map(|n| format!("`{n}`"))
            .collect::<Vec<_>>()
            .join(", ")
    };
    objects
        .into_iter()
        .map(|(obj, fs)| {
            if let [one] = fs.as_slice() {
                return one.diagnostic(design);
            }
            // Every parameter any field depends on, in the order first seen (each field's
            // list is in declaration order).
            let mut all: Vec<String> = Vec::new();
            for f in &fs {
                for n in &f.depends_on {
                    if !all.contains(n) {
                        all.push(n.clone());
                    }
                }
            }
            // The fields grouped by the parameters they depend on.
            let mut groups: Vec<(&[String], Vec<String>)> = Vec::new();
            for f in &fs {
                let field = format!(
                    "{} (= {})",
                    f.slot.field_label(),
                    crate::ir::format_quantity(&f.value)
                );
                match groups
                    .iter_mut()
                    .find(|(d, _)| *d == f.depends_on.as_slice())
                {
                    Some((_, v)) => v.push(field),
                    None => groups.push((f.depends_on.as_slice(), vec![field])),
                }
            }
            let fields = if groups.len() == 1 {
                groups[0].1.join(", ")
            } else {
                groups
                    .iter()
                    .map(|(d, v)| format!("{} on {}", v.join(", "), quoted(d)))
                    .collect::<Vec<_>>()
                    .join("; ")
            };
            let why = if fs.iter().all(|f| f.constant) {
                "they were recorded as constants"
            } else {
                "no expression over the parameters records them (the builtin derives them, \
                 or they were computed from an untracked value)"
            };
            Diagnostic::warning(
                format!(
                    "{} values of {} depend on parameter{} {} but are not expressible: \
                     {fields} — {why}",
                    fs.len(),
                    obj.describe(design),
                    if all.len() == 1 { "" } else { "s" },
                    quoted(&all)
                ),
                fs[0].span,
            )
            .with_code("W0901")
        })
        .collect()
}

impl Mismatch {
    /// The `E0902` internal error for this prediction.
    pub fn diagnostic(&self, design: &Design) -> Diagnostic {
        let predicted = match &self.predicted {
            Ok(q) => crate::ir::format_quantity(q),
            Err(e) => format!("an error ({e})"),
        };
        Diagnostic::error(
            format!(
                "internal error: the parametric expression `{}` of {} predicts {predicted} \
                 when `{}` moves, but the evaluator computed {} — please report this",
                self.expr,
                self.slot.describe(design),
                self.param,
                crate::ir::format_quantity(&self.actual)
            ),
            self.span,
        )
        .with_code("E0902")
    }
}

/// The `E0903` internal errors of a coverage problem.
pub fn coverage_diagnostics(c: &Coverage, design: &Design) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    let mut push = |slot: &Slot, what: &str| {
        out.push(
            Diagnostic::error(
                format!(
                    "internal error: IR number {} {what} — please report this",
                    slot.describe(design)
                ),
                Span::new(0, 0),
            )
            .with_code("E0903"),
        );
    };
    for s in &c.unbound {
        push(s, "has no parametric binding");
    }
    for s in &c.duplicate {
        push(s, "is bound more than once");
    }
    for s in &c.stray {
        push(s, "is bound but does not exist");
    }
    out
}

/// `a` and `b` agree within [`REL_TOL`] (or [`ABS_FLOOR`]).
fn close(a: f64, b: f64) -> bool {
    let d = (a - b).abs();
    d <= ABS_FLOOR || d <= REL_TOL * a.abs().max(b.abs())
}

/// The steps to try for a parameter declared `dim` with value `v`.
fn steps(dim: Dimension, v: Quantity) -> Vec<f64> {
    if dim == Dimension::Count && v.value.fract() == 0.0 {
        return vec![1.0, -1.0];
    }
    let d = 1e-3 * v.value.abs().max(1.0);
    [d, -d, d / 32.0, -d / 32.0, d / 1024.0, -d / 1024.0].to_vec()
}

/// The decisions a run took, comparable across runs (the conditions live in each
/// run's own arena, so only their presence is compared).
fn decisions(rec: &ParamRecord) -> Vec<(GuardKind, Span, bool, bool)> {
    rec.guards
        .iter()
        .map(|g| (g.kind, g.span, g.outcome, g.cond.is_some()))
        .collect()
}

/// Check every binding of the part function `target` of `input` (pinned like
/// [`compile_parametric`]) by moving each free parameter (see the module docs).
pub fn check_bindings(
    input: CompileInput<'_>,
    target: Option<&str>,
    pinned: &BTreeMap<String, Quantity>,
) -> DependencyReport {
    check_bindings_only(input, target, pinned, None)
}

/// [`check_bindings`] of a compile that exports only the parameters `only` names
/// ([`super::compile_parametric_only`]).
pub fn check_bindings_only(
    input: CompileInput<'_>,
    target: Option<&str>,
    pinned: &BTreeMap<String, Quantity>,
    only: Option<&BTreeSet<String>>,
) -> DependencyReport {
    let base = super::compile_parametric_only(input, target, pinned, only);
    check_compiled_bindings(&base, only)
}

/// Check a previously compiled design, evaluating perturbations in its checked program.
pub fn check_compiled_bindings(
    base: &super::ParametricCompile,
    only: Option<&BTreeSet<String>>,
) -> DependencyReport {
    let mut rep = DependencyReport::default();
    let (Some(design), Some(rec)) = (base.design.as_ref(), base.record()) else {
        rep.diagnostics = base.diagnostics.clone();
        return rep;
    };
    rep.function = Some(rec.function.clone());
    let numbers = ir_numbers(design);
    let bindings = rec.binding_map();
    rep.coverage = coverage(design);
    rep.slots = numbers.len();
    for (slot, _) in &numbers {
        match bindings.get(slot).map(|b| b.sym) {
            Some(Sym::Tracked(e)) => {
                rep.tracked += 1;
                if slot.is_count() {
                    rep.counts.push(CountSlot {
                        slot: slot.clone(),
                        expr: rec.arena.display(e),
                        reads: rec.arena.reads(e).into_iter().collect(),
                    });
                }
            }
            Some(Sym::Const) => rep.constant += 1,
            Some(Sym::Untracked) | None => rep.untracked += 1,
        }
    }
    let base_skeleton = skeleton(design).without_letters();
    let base_decisions = decisions(rec);
    let base_point = rec.point();
    let mut frozen: BTreeMap<Slot, Vec<String>> = BTreeMap::new();
    let mut text_drivers: Vec<BTreeSet<String>> =
        rec.texts.iter().map(|t| rec.text_reads(t)).collect();
    for decl in &rec.params {
        if !matches!(decl.kind, ParamKind::Free { .. }) {
            continue;
        }
        let mut check = ParamCheck {
            name: decl.name.clone(),
            step: None,
            rejected_steps: 0,
        };
        let mut observed = BTreeSet::new();
        for delta in steps(decl.dim, decl.value) {
            let moved = Quantity::new(decl.value.value + delta, decl.value.dim);
            let mut point = base_point.clone();
            point.insert(decl.name.clone(), moved);
            // The recorded decisions, at the moved point, before any re-run.
            let mut ev = ExprEval::new(&rec.arena, &point);
            let flips = rec
                .guards
                .iter()
                .filter_map(|g| g.cond.map(|c| (c, g.outcome)))
                .any(|(c, outcome)| c.evaluate(&mut ev) != Ok(outcome));
            if flips {
                observed.insert(StructuralReason::GuardFlip);
                check.rejected_steps += 1;
                continue;
            }
            // The caller's pins and the moved parameter: every other parameter binds as in
            // the base run (the emitted call's argument, its default).
            let mut pins = base.set.clone();
            pins.insert(decl.name.clone(), moved);
            let rerun = base.at_pins(&pins, only);
            let (Some(d2), Some(rec2)) = (rerun.design.as_ref(), rerun.record()) else {
                observed.insert(StructuralReason::EvaluationFailed);
                check.rejected_steps += 1;
                continue;
            };
            if decisions(rec2) != base_decisions {
                observed.insert(StructuralReason::GuardFlip);
                check.rejected_steps += 1;
                continue;
            }
            if skeleton(d2).without_letters() != base_skeleton {
                observed.insert(StructuralReason::StructureChanged);
                check.rejected_steps += 1;
                continue;
            }
            check.step = Some(delta);
            for ((text, drivers), moved) in rec.texts.iter().zip(&mut text_drivers).zip(&rec2.texts)
            {
                let mut numbers = text.numbers.iter().zip(&moved.numbers);
                if numbers
                    .any(|((a, sym), (b, _))| *sym == Sym::Untracked && !close(a.value, b.value))
                {
                    drivers.insert(decl.name.clone());
                }
            }
            for ((slot, q0), (_, q1)) in numbers.iter().zip(ir_numbers(d2)) {
                match bindings.get(slot).map(|b| b.sym) {
                    Some(Sym::Tracked(e)) => {
                        let predicted = ev.value(e);
                        if !matches!(&predicted, Ok(p) if close(p.value, q1.value)) {
                            rep.mismatches.push(Mismatch {
                                slot: slot.clone(),
                                param: decl.name.clone(),
                                expr: rec.arena.display(e),
                                predicted: predicted.map_err(|e| e.to_string()),
                                actual: q1,
                                span: bindings.get(slot).map_or(Span::new(0, 0), |b| b.span),
                            });
                        }
                    }
                    _ if !close(q0.value, q1.value) => {
                        frozen
                            .entry(slot.clone())
                            .or_default()
                            .push(decl.name.clone());
                    }
                    _ => {}
                }
            }
            break;
        }
        let mut reasons: Vec<StructuralReason> = Vec::new();
        if decl.structural {
            reasons.push(StructuralReason::Recorded);
        }
        if check.step.is_none() {
            reasons.extend(observed);
        }
        if !reasons.is_empty() {
            reasons.sort();
            reasons.dedup();
            rep.structural.push(StructuralParam {
                name: decl.name.clone(),
                reasons,
            });
        }
        rep.params.push(check);
    }
    let values: BTreeMap<&Slot, Quantity> = numbers.iter().map(|(s, q)| (s, *q)).collect();
    rep.frozen = frozen
        .into_iter()
        .map(|(slot, depends_on)| {
            let b = bindings.get(&slot);
            Frozen {
                value: values.get(&slot).copied().unwrap_or(Quantity::mm(0.0)),
                constant: matches!(b.map(|b| b.sym), Some(Sym::Const)),
                span: b.map_or(Span::new(0, 0), |b| b.span),
                depends_on,
                slot,
            }
        })
        .collect();
    rep.texts = rec
        .texts
        .iter()
        .zip(&text_drivers)
        .filter(|(_, drivers)| !drivers.is_empty())
        .map(|(text, drivers)| TextDependence {
            profile: text.profile,
            depends_on: rec
                .params
                .iter()
                .filter(|p| drivers.contains(&p.name))
                .map(|p| p.name.clone())
                .collect(),
            span: text.span,
        })
        .collect();
    let frozen: Vec<&Frozen> = rep.frozen.iter().collect();
    rep.diagnostics.extend(frozen_diagnostics(&frozen, design));
    rep.diagnostics
        .extend(rep.mismatches.iter().map(|m| m.diagnostic(design)));
    rep.diagnostics
        .extend(coverage_diagnostics(&rep.coverage, design));
    rep
}
