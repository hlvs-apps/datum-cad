//! Design-for-manufacture (DFM) checks — the first step of the buildability
//! pillar (VISION.md Pillar 6).
//!
//! Where the M2 obligation engine MEASURES a built b-rep and the static checker
//! (`check.rs`) verifies the symbolic composition, the DFM checker MEASURES a
//! manufacturability obligation directly off the symbolic IR and REJECTS a part
//! that its DECLARED fabrication process cannot make. This plays to the
//! compiler-as-judge strength: a thin wall is not a runtime surprise, it is a
//! localized compile error the author repairs in source.
//!
//! ## v1 scope — MIN WALL of a bored cylinder
//!
//! The single, deterministic, low-false-positive rule shipped here is the
//! minimum-wall obligation for the canonical *bored cylinder*: a
//! `bore_hole(cylinder(outer_d, …), bore_d, …)`. Its remaining wall is
//!
//! ```text
//!     wall = (outer_d - bore_d) / 2
//! ```
//!
//! If a part is emitted for a process that declares a `min_wall` threshold
//! ([`crate::process::BuiltinProcess::min_wall`]) and `wall` is below it, the
//! part is unmanufacturable for that process and the bore is rejected with
//! **E0500**, localized to the `bore_hole(...)` call.
//!
//! ## Why this rule is false-positive-free
//!
//! - It fires ONLY when the deliverable's effective process is a KNOWN built-in
//!   that DECLARES a `min_wall`. A program that names no process (`default_process
//!   == None`) is never touched — so existing examples that declare no process do
//!   not regress.
//! - It measures ONLY the robust symbolic pattern *bore drilled into a plain
//!   cylinder* (`BoreHole` whose `inputs[0]` is a `Cylinder`). A gear blank's bore,
//!   a pattern, or a union is NOT a plain wall and is deliberately skipped — the
//!   "outer diameter" of those is ambiguous, so measuring them would risk a false
//!   reject. The conservative thresholds in the process table pass every current
//!   example.
//!
//! ## Determinism & invariants
//!
//! Traversal is a depth-first walk over each emit's reachable shapes using the
//! IR's `Vec<ShapeId>` inputs and a `BTreeSet` visited set — no `HashMap`, so the
//! diagnostic order is a stable function of the source. The check reads only the
//! already-evaluated IR (no I/O, no kernel), is bounded by the shape count (which
//! the fuel-limited evaluator already bounded), and reports every violation as a
//! localized E-code with a source span — never a panic.

use std::collections::{BTreeMap, BTreeSet};

use crate::diag::{Diagnostic, Label};
use crate::eval::EmittedDeliverable;
use crate::ir::{format_quantity, Design, ShapeId, ShapeKind};
use crate::process::BuiltinProcess;
use crate::units::{Quantity, DEFAULT_EPSILON};

/// Run every v1 DFM rule over the evaluated design's deliverables.
///
/// Check the construction history of each fabricated member against its resolved
/// process. Shared geometry used by several members of the same deliverable and
/// process is measured once, in shape order.
pub fn check_dfm(design: &Design, emits: &[EmittedDeliverable]) -> Vec<Diagnostic> {
    let mut diagnostics = Vec::new();
    let resolver = design
        .manufacturing
        .parts
        .values()
        .any(|spec| spec.process.is_some())
        .then(|| design.manufacturing_resolver());
    for emit in emits {
        let Some(root) = emit.shape else {
            continue;
        };
        let default = emit.process.as_deref().and_then(BuiltinProcess::from_ident);
        // Without any member overrides the emit's process covers the entire tree.
        let Some(resolver) = &resolver else {
            if let Some(process) = default {
                check_min_wall(design, &[root], process, &mut diagnostics);
            }
            continue;
        };
        let mut members = BTreeMap::<BuiltinProcess, Vec<ShapeId>>::new();
        for part in crate::assembly::leaf_members(design, root) {
            if let Some(process) = resolver.part(part).process.or(default) {
                members.entry(process).or_default().push(part);
            }
        }
        for (process, parts) in members {
            check_min_wall(design, &parts, process, &mut diagnostics);
        }
    }
    diagnostics
}

/// Apply the minimum-wall rule to the members made by one process.
fn check_min_wall(
    design: &Design,
    roots: &[ShapeId],
    process: BuiltinProcess,
    diagnostics: &mut Vec<Diagnostic>,
) {
    let Some(min_wall) = process.min_wall() else {
        return;
    };
    for shape_id in reachable(design, roots) {
        let shape = &design.shapes[shape_id.0];
        let ShapeKind::BoreHole { bore } = &shape.kind else {
            continue;
        };
        // The wall is only well-defined for a bore drilled into a PLAIN cylinder
        // (inputs[0]). Anything else (a gear blank, a pattern, a union) has no
        // unambiguous outer wall, so we conservatively do not measure it.
        let Some(outer) = bored_cylinder_outer_diameter(design, shape_id) else {
            continue;
        };
        let wall = wall_thickness(outer, *bore);
        // Strictly below the threshold, beyond float noise. A wall exactly at the
        // threshold is acceptable (>= passes), matching the obligation engine's
        // band semantics.
        if wall.value + DEFAULT_EPSILON < min_wall.value {
            diagnostics.push(min_wall_violation(wall, min_wall, process, &shape.span));
        }
    }
}

/// The remaining wall of a bored cylinder: `(outer_d - bore_d) / 2`, as a
/// [`Quantity`] in mm. Both inputs are Lengths; the result is a Length.
fn wall_thickness(outer_diameter: Quantity, bore_diameter: Quantity) -> Quantity {
    Quantity::mm((outer_diameter.value - bore_diameter.value) / 2.0)
}

/// The outer diameter of the cylinder a `BoreHole` (`shape_id`) was drilled into,
/// or `None` if its blank (`inputs[0]`) is not a plain [`ShapeKind::Cylinder`].
///
/// Restricting to a plain cylinder blank is what keeps the rule false-positive-
/// free: a gear blank or a compound has no single "outer wall" diameter.
fn bored_cylinder_outer_diameter(design: &Design, shape_id: ShapeId) -> Option<Quantity> {
    let shape = &design.shapes[shape_id.0];
    let blank = *shape.inputs.first()?;
    match &design.shapes[blank.0].kind {
        ShapeKind::Cylinder { diameter, .. } => Some(*diameter),
        _ => None,
    }
}

/// Build the E0500 diagnostic for a too-thin wall, localized to the `bore_hole`
/// call's span. Deterministic, unit-suffixed message.
fn min_wall_violation(
    wall: Quantity,
    min_wall: Quantity,
    process: BuiltinProcess,
    span: &crate::span::Span,
) -> Diagnostic {
    Diagnostic::error(
        format!(
            "minimum wall {} is below {} min_wall {}",
            format_quantity(&wall),
            process.ident(),
            format_quantity(&min_wall),
        ),
        *span,
    )
    .with_code("E0500")
    .with_label(Label::new(
        *span,
        format!(
            "this bored cylinder leaves a {} wall; {} needs at least {} — widen the outer diameter or shrink the bore",
            format_quantity(&wall),
            process.ident(),
            format_quantity(&min_wall),
        ),
    ))
}

/// Every shape reachable from the roots through construction-history inputs,
/// including the roots themselves, in a deterministic order.
///
/// A depth-first walk over the `Vec<ShapeId>` inputs with a `BTreeSet` visited
/// set (never a `HashMap`). The IR's shape graph is acyclic and the evaluator
/// already bounded its size, so this terminates; the `BTreeSet` guard makes a
/// shared sub-shape safe to revisit at most once. Out-of-range ids (which the
/// well-formedness check rejects upstream) are skipped defensively.
pub(crate) fn reachable(design: &Design, roots: &[ShapeId]) -> Vec<ShapeId> {
    let mut order = Vec::new();
    let mut visited = BTreeSet::new();
    let mut stack = roots.to_vec();
    while let Some(id) = stack.pop() {
        if id.0 >= design.shapes.len() || !visited.insert(id) {
            continue;
        }
        order.push(id);
        // Push inputs; the BTreeSet guard dedupes shared sub-shapes.
        for input in &design.shapes[id.0].inputs {
            stack.push(*input);
        }
    }
    // Sort by id for a fully source-stable diagnostic order independent of the
    // DFS push order (ids are assigned in build order, so this is build order).
    order.sort();
    order
}

/// A deterministic, key-ordered summary of which deliverables a DFM run measured
/// and the process it measured them against — `emit name -> process ident`, for
/// the emits whose process is a known built-in. The CLI uses this to report DFM
/// coverage (the buildability counterpart of the "N obligations deferred" line),
/// so an author can see that a part WAS judged for manufacturability and against
/// which process. Deterministic (`BTreeMap`, source-stable).
pub fn measured_processes(emits: &[EmittedDeliverable]) -> BTreeMap<String, String> {
    let mut m = BTreeMap::new();
    for emit in emits {
        if let Some(p) = emit
            .process
            .as_deref()
            .and_then(BuiltinProcess::from_ident)
            .filter(|p| *p != BuiltinProcess::LaserCut)
        {
            m.insert(emit.name.clone(), p.ident().to_string());
        }
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom_stub;
    use crate::ir::Design;
    use crate::span::Span;
    use crate::units::approx_eq;

    fn span() -> Span {
        Span::new(0, 0)
    }

    /// Build an emit naming `process` with root shape `shape`.
    fn emit_for(name: &str, process: Option<&str>, shape: ShapeId) -> EmittedDeliverable {
        EmittedDeliverable {
            name: name.to_string(),
            process: process.map(str::to_string),
            part: None,
            shape: Some(shape),
            standard_part: None,
            span: span(),
        }
    }

    /// A bored cylinder: cylinder(outer) then bore_hole(bore). Returns the design
    /// and the bore_hole shape id (the deliverable root).
    fn bored_cylinder(outer_mm: f64, bore_mm: f64) -> (Design, ShapeId) {
        let mut d = Design::default();
        let axis = geom_stub::datum_z(&mut d, span());
        let blank = geom_stub::cylinder(
            &mut d,
            Quantity::mm(outer_mm),
            Quantity::mm(10.0),
            axis,
            span(),
        );
        let body = geom_stub::bore_hole(&mut d, blank, Quantity::mm(bore_mm), axis, span());
        (d, body)
    }

    #[test]
    fn wall_thickness_is_half_the_diameter_difference() {
        let w = wall_thickness(Quantity::mm(20.0), Quantity::mm(8.0));
        assert!(approx_eq(w.value, 6.0, 1e-12));
    }

    #[test]
    fn thin_wall_for_a_declared_process_is_rejected_with_e0500() {
        // outer 10, bore 8 => wall 1.0mm; fdm min_wall is 1.2mm => REJECT.
        let (d, body) = bored_cylinder(10.0, 8.0);
        let diags = check_dfm(&d, &[emit_for("tube", Some("fdm"), body)]);
        assert_eq!(diags.len(), 1, "exactly one min-wall violation");
        assert_eq!(diags[0].code.as_deref(), Some("E0500"));
        assert!(
            diags[0].message.contains("1mm")
                && diags[0].message.contains("fdm")
                && diags[0].message.contains("1.2mm"),
            "message should name the measured wall, process, and threshold: {}",
            diags[0].message
        );
        // It localizes to the bore_hole span (the body shape's span).
        assert_eq!(diags[0].span, d.shapes[body.0].span);
    }

    #[test]
    fn adequate_wall_for_the_declared_process_passes() {
        // outer 20, bore 8 => wall 6.0mm >> fdm 1.2mm => OK.
        let (d, body) = bored_cylinder(20.0, 8.0);
        let diags = check_dfm(&d, &[emit_for("bushing", Some("fdm"), body)]);
        assert!(diags.is_empty(), "a 6mm wall passes fdm: {diags:?}");
    }

    #[test]
    fn wall_exactly_at_the_threshold_passes() {
        // outer 11.2, bore 8.8 => wall 1.2mm == fdm min_wall => PASS (>= semantics).
        let (d, body) = bored_cylinder(11.2, 8.8);
        let diags = check_dfm(&d, &[emit_for("tube", Some("fdm"), body)]);
        assert!(
            diags.is_empty(),
            "a wall exactly at the threshold passes: {diags:?}"
        );
    }

    #[test]
    fn no_declared_process_means_the_rule_never_fires() {
        // The SAME thin wall, but no process named => not measurable => no reject.
        let (d, body) = bored_cylinder(10.0, 8.0);
        let diags = check_dfm(&d, &[emit_for("tube", None, body)]);
        assert!(
            diags.is_empty(),
            "a process-less emit is never DFM-rejected"
        );
        // ...and an unknown process name is likewise skipped.
        let diags = check_dfm(&d, &[emit_for("tube", Some("not_a_process"), body)]);
        assert!(diags.is_empty());
    }

    #[test]
    fn threshold_is_per_process() {
        // outer 10, bore 8 => wall 1.0mm. Below fdm (1.2) but above sla (0.6).
        let (d, body) = bored_cylinder(10.0, 8.0);
        assert_eq!(
            check_dfm(&d, &[emit_for("t", Some("fdm"), body)]).len(),
            1,
            "1mm wall fails fdm (1.2mm)"
        );
        assert!(
            check_dfm(&d, &[emit_for("t", Some("sla"), body)]).is_empty(),
            "1mm wall passes sla (0.6mm)"
        );
        // casting needs a 3mm wall, so even a 2mm wall (outer 12, bore 8) fails it.
        let (d2, body2) = bored_cylinder(12.0, 8.0);
        assert_eq!(
            check_dfm(&d2, &[emit_for("c", Some("casting"), body2)]).len(),
            1,
            "2mm wall fails casting (3mm)"
        );
    }

    #[test]
    fn a_gear_blank_bore_is_not_measured() {
        // A bore drilled into a GEAR blank has no plain outer wall, so the rule
        // must not fire (no false positive on the gear examples).
        let mut d = Design::default();
        let axis = geom_stub::datum_z(&mut d, span());
        let gear = geom_stub::gear(
            &mut d,
            Quantity::mm(2.0), // module
            Quantity::new(8.0, crate::units::Dimension::Count),
            Quantity::new(20.0_f64.to_radians(), crate::units::Dimension::Angle),
            Quantity::mm(6.0),                                  // width
            Quantity::new(0.0, crate::units::Dimension::Angle), // spur => zero helix
            span(),
        );
        // A huge bore that would be a "thin wall" if we (wrongly) used the pitch
        // diameter as the outer wall.
        let body = geom_stub::bore_hole(&mut d, gear, Quantity::mm(15.0), axis, span());
        let diags = check_dfm(&d, &[emit_for("gear", Some("fdm"), body)]);
        assert!(
            diags.is_empty(),
            "a gear-blank bore is conservatively not measured: {diags:?}"
        );
    }

    #[test]
    fn traversal_reaches_a_bore_nested_in_a_union() {
        // union(boredCylinder, plainCylinder): the thin-walled bore is REACHED
        // through the union and rejected, proving deterministic traversal through
        // a compound.
        let (mut d, body) = bored_cylinder(10.0, 8.0); // wall 1.0mm
        let axis = geom_stub::datum_z(&mut d, span());
        let other =
            geom_stub::cylinder(&mut d, Quantity::mm(30.0), Quantity::mm(5.0), axis, span());
        let u = geom_stub::union(&mut d, &[body, other], span());
        let diags = check_dfm(&d, &[emit_for("combo", Some("fdm"), u)]);
        assert_eq!(
            diags.len(),
            1,
            "the nested thin-walled bore is found: {diags:?}"
        );
        assert_eq!(diags[0].code.as_deref(), Some("E0500"));
    }

    #[test]
    fn mixed_assembly_uses_each_members_resolved_process() {
        for override_target in ["ring", "stack"] {
            let source = |default: &str, process: &str| {
                format!(
                    "fn main() {{
                        process {default};
                        let ring = bore_hole(cylinder(12mm, 3mm, datum_z()), 10mm, datum_z());
                        let plate = box(8mm, 8mm, 3mm);
                        let stack = assembly(ring, plate);
                        {override_target}.process = {process};
                        let block = box(20mm, 10mm, 3mm);
                        emit assembly(stack, block);
                    }}"
                )
            };
            let valid = crate::pipeline::compile(&source("fdm", "laser_cut"));
            assert!(valid.accepted(), "{:?}", valid.diagnostics);

            let invalid = source("laser_cut", "fdm");
            let result = crate::pipeline::compile(&invalid);
            let errors: Vec<_> = result
                .diagnostics
                .iter()
                .filter(|d| d.severity == crate::Severity::Error)
                .collect();
            assert_eq!(errors.len(), 1, "{:?}", result.diagnostics);
            assert_eq!(errors[0].code.as_deref(), Some("E0500"));
            let span = errors[0].span;
            assert_eq!(
                &invalid[span.start..span.end],
                "bore_hole(cylinder(12mm, 3mm, datum_z()), 10mm, datum_z())"
            );
        }
    }

    #[test]
    fn later_process_changes_preserve_emitted_minimum_walls() {
        for (initial, later, rejects) in [("fdm", "laser_cut", true), ("laser_cut", "fdm", false)] {
            let ring = "let ring = bore_hole(cylinder(12mm, 3mm, datum_z()), 10mm, datum_z());";
            for body in [
                format!(
                    "process {initial}; {ring} emit ring; process {later};
                         let plate = box(8mm, 8mm, 3mm); plate.process = {later}; emit plate;"
                ),
                format!("{ring} ring.process = {initial}; emit ring; ring.process = {later};"),
                format!(
                    "{ring} ring.process = {initial};
                         emit assembly(ring, box(8mm, 8mm, 3mm)); ring.process = {later};"
                ),
            ] {
                let src = format!("fn main() {{ {body} }}");
                let result = crate::pipeline::compile(&src);
                assert_eq!(
                    result.accepted(),
                    !rejects,
                    "{src}: {:?}",
                    result.diagnostics
                );
                if rejects {
                    let d = result
                        .diagnostics
                        .iter()
                        .find(|d| d.code.as_deref() == Some("E0500"))
                        .expect("E0500 at the bore");
                    assert!(src[d.span.start..d.span.end].starts_with("bore_hole("));
                }
            }
        }
    }

    #[test]
    fn each_thin_bore_under_a_root_is_reported_once_in_order() {
        // Two thin-walled bores joined by a union -> two violations, in shape
        // (build) order, each reported exactly once.
        let (mut d, b1) = bored_cylinder(10.0, 8.0); // wall 1.0mm
        let axis = geom_stub::datum_z(&mut d, span());
        let c2 = geom_stub::cylinder(&mut d, Quantity::mm(9.0), Quantity::mm(5.0), axis, span());
        let b2 = geom_stub::bore_hole(&mut d, c2, Quantity::mm(8.0), axis, span()); // wall 0.5mm
        let u = geom_stub::union(&mut d, &[b1, b2], span());
        let diags = check_dfm(&d, &[emit_for("combo", Some("fdm"), u)]);
        assert_eq!(diags.len(), 2, "both thin bores reported: {diags:?}");
        // Deterministic order: the earlier-built bore (b1) first.
        assert_eq!(diags[0].span, d.shapes[b1.0].span);
        assert_eq!(diags[1].span, d.shapes[b2.0].span);
    }

    #[test]
    fn measured_processes_summary_is_key_ordered() {
        let (_d, body) = bored_cylinder(20.0, 8.0);
        let m = measured_processes(&[
            emit_for("zeta", Some("fdm"), body),
            emit_for("alpha", Some("cnc_mill"), body),
            emit_for("nope", None, body),
        ]);
        // Only the two process-bearing emits, BTreeMap-ordered by name.
        let keys: Vec<&str> = m.keys().map(String::as_str).collect();
        assert_eq!(keys, vec!["alpha", "zeta"]);
        assert_eq!(m.get("alpha").map(String::as_str), Some("cnc_mill"));
    }
}
