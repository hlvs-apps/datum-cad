//! The BUILD CHECK of a parametric compile ([`check_against_build`], `E0924`): the
//! exported design must be exactly what datum builds at the same values.
//!
//! The reference is computed without the parametric machinery ([`super::reference_build`]:
//! the ordinary entry compile, `--set` applied as optimizer overrides of the exported call),
//! so a parametric compile that runs another call, binds other values (a default instead of
//! the emitted argument), misses a statement of `fn main` (its `process` settings block) or
//! whose shadow changed a number cannot agree with it. Compared, in this order: the
//! deliverable root, the IR STRUCTURE ([`super::slots::skeleton`]: every shape, profile, path,
//! interface, connector, standard part and part, numbers zeroed), every IR NUMBER
//! ([`super::slots::ir_numbers`], bit for bit), the manufacturing record (the build default
//! process, its settings, every part's assignments) and the member names. The first
//! difference is the error; it names the slot or object and the likely cause.

use super::slots::{ir_numbers, skeleton};
use super::{ParamKind, ParametricCompile, Sym};
use crate::diag::Diagnostic;
use crate::ir::{format_quantity, Design};
use crate::span::Span;

/// The first index at which `a` and `b` differ (an element, or the shorter length).
fn first_difference<T: PartialEq>(a: &[T], b: &[T]) -> Option<usize> {
    a.iter()
        .zip(b)
        .position(|(x, y)| x != y)
        .or_else(|| (a.len() != b.len()).then(|| a.len().min(b.len())))
}

/// The head of a value's `Debug` form (`Box`, `Polygon`, …), lower-cased.
fn head<T: std::fmt::Debug>(v: &T) -> String {
    let d = format!("{v:?}");
    d.split([' ', '{', '(']).next().unwrap_or("").to_lowercase()
}

/// One arena's first structural difference, as a phrase.
fn arena_difference<T: PartialEq + std::fmt::Debug>(
    what: &str,
    plural: &str,
    exported: &[T],
    built: &[T],
) -> Option<String> {
    let i = first_difference(exported, built)?;
    Some(match (exported.get(i), built.get(i)) {
        (Some(a), Some(b)) => {
            let (ha, hb) = (head(a), head(b));
            if ha == hb {
                format!("{what} #{i} (a `{ha}`) is built differently than in datum's build")
            } else {
                format!("{what} #{i} is a `{ha}` in the export but a `{hb}` in datum's build")
            }
        }
        _ => format!(
            "the export has {} {}, datum's build {}",
            exported.len(),
            if exported.len() == 1 { what } else { plural },
            built.len()
        ),
    })
}

/// The `E0924` error.
fn mismatch(function: &str, difference: &str, cause: &str, span: Span) -> Diagnostic {
    Diagnostic::error(
        format!(
            "the parametric export of `{function}` does not build what datum builds: \
             {difference} — likely cause: {cause}; nothing is written"
        ),
        span,
    )
    .with_code("E0924")
}

/// Check `compile`'s design against datum's build at the same values (see the module
/// docs). `Ok` for a compile without a design (its own errors say why). `Err` is one
/// `E0924` naming the first difference — or the reference's errors when datum's build does
/// not evaluate at those values.
pub fn check_against_build(compile: &ParametricCompile) -> Result<(), Vec<Diagnostic>> {
    let Some(design) = compile.design.as_ref() else {
        return Ok(());
    };
    let function = compile
        .model
        .as_ref()
        .map(|m| m.fn_name.clone())
        .unwrap_or_else(|| "the part function".to_string());
    let at = compile.entry.as_ref().map_or(Span::new(0, 0), |e| e.span);
    let (built, built_root) = match super::reference_build(compile) {
        Ok(b) => b,
        Err(mut errors) => {
            errors.push(mismatch(
                &function,
                "datum's build at the same values does not evaluate (above)",
                "the values are outside what the design accepts",
                at,
            ));
            return Err(errors);
        }
    };
    let fail = |difference: String, cause: &str, span: Span| {
        Err(vec![mismatch(&function, &difference, cause, span)])
    };
    if compile.root != built_root {
        let id = |r: Option<crate::ir::ShapeId>| {
            r.map_or("nothing".to_string(), |r| format!("shape #{}", r.0))
        };
        return fail(
            format!(
                "the exported deliverable is {}, datum's build emits {}",
                id(compile.root),
                id(built_root)
            ),
            "the export runs another call than the deliverable `fn main` emits",
            at,
        );
    }
    // Structure.
    let (se, sb) = (skeleton(design), skeleton(&built));
    let structure = arena_difference("shape", "shapes", &se.shapes, &sb.shapes)
        .map(|d| {
            let i = first_difference(&se.shapes, &sb.shapes).unwrap_or(0);
            let span = sb.shapes.get(i).or(se.shapes.get(i)).map_or(at, |s| s.span);
            (d, span)
        })
        .or_else(|| {
            [
                arena_difference("profile", "profiles", &se.profiles, &sb.profiles),
                arena_difference("path", "paths", &se.paths, &sb.paths),
                arena_difference("interface", "interfaces", &se.interfaces, &sb.interfaces),
                arena_difference("connector", "connectors", &se.connectors, &sb.connectors),
                arena_difference(
                    "standard part",
                    "standard parts",
                    &se.standard_parts,
                    &sb.standard_parts,
                ),
                arena_difference("part", "parts", &se.parts, &sb.parts),
            ]
            .into_iter()
            .flatten()
            .next()
            .map(|d| (d, at))
        });
    if let Some((d, span)) = structure {
        return fail(
            d,
            "the export took other decisions than datum's build (a parameter bound to \
             another value than the build's — the emitted call's argument, a `--set` —, a \
             `fn main` statement it did not run, or an internal error: please report it)",
            span,
        );
    }
    // Numbers (the skeletons agree, so the slot lists do).
    let record = design.param.as_ref();
    let bindings = record.map(|r| r.binding_map()).unwrap_or_default();
    for ((slot, a), (_, b)) in ir_numbers(design).into_iter().zip(ir_numbers(&built)) {
        if crate::param::expr::same_quantity(a, b) {
            continue;
        }
        let binding = bindings.get(&slot);
        let span = binding.map_or(at, |b| b.span);
        let reads: Vec<String> = match (binding.map(|b| b.sym), record) {
            (Some(Sym::Tracked(e)), Some(r)) => r.arena.reads(e).into_iter().collect(),
            _ => Vec::new(),
        };
        let cause = if reads.is_empty() {
            "a value the export computes from something datum's build sets otherwise (a \
             `fn main` statement such as its `process … { … }` settings block), or an \
             internal error of the parametric compile: please report it"
                .to_string()
        } else {
            let values: Vec<String> = reads
                .iter()
                .map(|n| {
                    let v = record
                        .and_then(|r| r.param(n))
                        .map_or("?".to_string(), |p| format_quantity(&p.value));
                    format!("`{n}` = {v}")
                })
                .collect();
            let free = record.is_some_and(|r| {
                reads.iter().all(|n| {
                    r.param(n)
                        .is_some_and(|p| matches!(p.kind, ParamKind::Free { .. }))
                })
            });
            format!(
                "it follows {} {}, which the export binds otherwise than datum's build (the \
                 emitted call's argument, a `--set`){}",
                if reads.len() == 1 {
                    "parameter"
                } else {
                    "parameters"
                },
                values.join(", "),
                if free {
                    ""
                } else {
                    ", or an internal error: please report it"
                }
            )
        };
        return fail(
            format!(
                "{} is {} in the export but {} in datum's build",
                slot.describe(design),
                format_quantity(&a),
                format_quantity(&b)
            ),
            &cause,
            span,
        );
    }
    // Manufacturing and member names.
    let (me, mb) = (&design.manufacturing, &built.manufacturing);
    if me != mb {
        let show = |p: &Option<String>| p.clone().unwrap_or_else(|| "none".to_string());
        let difference = if me.default_process != mb.default_process {
            format!(
                "the build default process is `{}` in the export but `{}` in datum's build",
                show(&me.default_process),
                show(&mb.default_process)
            )
        } else if me.default_settings != mb.default_settings {
            "the build's process settings block differs from datum's build".to_string()
        } else {
            "a part's process / material / print orientation differs from datum's build".to_string()
        };
        return fail(
            difference,
            "the export does not run `fn main`'s `process` statement or part assignments as \
             datum's build does",
            at,
        );
    }
    if design.member_names != built.member_names {
        let i = first_difference(&design.member_names, &built.member_names).unwrap_or(0);
        let name = |d: &Design| {
            d.member_names
                .get(i)
                .map_or("none".to_string(), |(_, n)| format!("`{n}`"))
        };
        return fail(
            format!(
                "member name #{i} is {} in the export but {} in datum's build",
                name(design),
                name(&built)
            ),
            "the export names its assembly members otherwise than datum's build (an internal \
             error: please report it)",
            at,
        );
    }
    Ok(())
}
