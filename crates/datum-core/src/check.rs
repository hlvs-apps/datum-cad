//! The static composition checker — phase 2b, over the evaluated IR.
//!
//! This is where the two static-rejection mechanisms live (do not conflate):
//!  1. **Signature unification** — `connect(a, b)` of two provided interfaces.
//!     `GearMesh` unifies only if module AND pressure angle are equal; a
//!     press-fit pairs a `Bore` with a `Shaft` (or two seats) and unifies on
//!     compatible nominal diameter. Mismatch -> localized rejection.
//!  2. **Fit-class arithmetic** (delegated to [`crate::fit`]) — a bore pairing
//!     consults the ISO table; `H7/H7` is rejected ("no interference defined").
//!
//! It also discharges the reserved built-in callees the evaluator recorded into
//! the IR:
//!  - `require(expr)` — statically evaluated by the evaluator; reject (localized)
//!    if it did not hold.
//!  - `ensure(expr)` — both sides were compile-time-known; the evaluator checked
//!    it with `approx_eq` (never exact float `==`); report a localized failure if
//!    it did not hold.
//!  - `obligation(pred, target)` — RECORDED as deferred (we do NOT fail M0 on
//!    it); the checker reports "N obligation(s) deferred to post-build".
//!
//! And it holds the primitives of each deliverable to the value rules of the lowering
//! (a `box` or `cylinder` with a side that is not positive), so that `check` does not accept
//! what `build` must reject.
//!
//! Determinism: the IR uses only `Vec`/`BTreeMap`, so every iteration here is in
//! a stable (source / key) order. No `HashMap` in any output path.

use std::collections::BTreeSet;

use crate::diag::{Diagnostic, Label};
use crate::fit::{self, FitClassKind};
use crate::ir::{Connection, Design, Interface, ShapeId, Signature};
use crate::span::Span;
use crate::spring::{
    AxialGap, SpringBindings, SpringEnd, SpringKind, BUCKLING_MARGIN, SEAT_ANGLE_TOLERANCE,
    SEAT_LINEAR_TOLERANCE,
};
use crate::units::{Dimension, Quantity};

/// The result of static checking.
#[derive(Debug, Default)]
pub struct CheckResult {
    /// Hard errors and any notes (e.g. the "N obligations deferred" note).
    pub diagnostics: Vec<Diagnostic>,
    /// The number of obligations recorded as deferred to post-build. Reported to
    /// the user as the obligation-coverage half of the guarantee.
    pub deferred_obligations: usize,
}

impl CheckResult {
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error)
    }
}

/// Run all static composition checks over the evaluated design. Frozen entry
/// point.
pub fn check_design(design: &Design) -> CheckResult {
    let root = if design.spring_sites.is_empty() && !crate::spring_statics::requested(design) {
        None
    } else {
        crate::history::assembly_root(design)
    };
    check_design_for_roots(design, root)
}

/// Check a compiled entry, or a part function evaluated at given values, against its explicit
/// deliverable roots.
pub fn check_design_for_roots(
    design: &Design,
    roots: impl IntoIterator<Item = ShapeId>,
) -> CheckResult {
    let mut cx = Checker {
        design,
        diagnostics: Vec::new(),
    };
    let mut visited = BTreeSet::new();
    let roots: Vec<_> = roots
        .into_iter()
        .filter(|root| visited.insert(*root))
        .collect();
    cx.check_datum_wellformedness();
    cx.check_requirements();
    cx.check_ensures();
    cx.check_dimensions(&roots);
    cx.check_connections();
    if cx.diagnostics.is_empty()
        && (!design.spring_sites.is_empty() || crate::spring_statics::requested(design))
    {
        let statics = crate::spring_statics::check_roots(design, &roots);
        cx.diagnostics.extend(statics.diagnostics);
        if !design.spring_sites.is_empty() {
            cx.check_spring_sites(roots, &statics.poses);
        }
    }
    let deferred = cx.report_obligations();
    CheckResult {
        diagnostics: cx.diagnostics,
        deferred_obligations: deferred,
    }
}

struct Checker<'a> {
    design: &'a Design,
    diagnostics: Vec<Diagnostic>,
}

impl Checker<'_> {
    fn error(&mut self, message: impl Into<String>, span: Span, code: &str) {
        self.diagnostics
            .push(Diagnostic::error(message, span).with_code(code));
    }

    fn error_labeled(&mut self, message: impl Into<String>, span: Span, label: Label, code: &str) {
        self.diagnostics.push(
            Diagnostic::error(message, span)
                .with_code(code)
                .with_label(label),
        );
    }

    /// Check every force element in each emit that contains both seats. Partial
    /// views are valid when a complete emit exists. Each root uses its own solve.
    fn check_spring_sites(
        &mut self,
        roots: Vec<ShapeId>,
        settled: &std::collections::BTreeMap<ShapeId, Option<crate::assembly::SolveResult>>,
    ) {
        let design = self.design;
        let mut found = vec![false; design.spring_sites.len()];
        for root in roots {
            let graph = crate::assembly::build_graph_for(design, root);
            let bindings = SpringBindings::new(design, &graph);
            let mut solved = None;
            let mut printed = BTreeSet::new();
            for (site_index, (site, found)) in
                design.spring_sites.iter().zip(&mut found).enumerate()
            {
                let members = match bindings.resolve(site) {
                    Ok(None) => continue,
                    Ok(Some(members)) => members,
                    Err(diagnostic) => {
                        *found = true;
                        if !self.diagnostics.contains(&diagnostic) {
                            self.diagnostics.push(diagnostic);
                        }
                        continue;
                    }
                };
                *found = true;
                if matches!(site.mount, crate::spring::SpringMount::Flexure { .. })
                    && (!printed.insert(members.a) | !printed.insert(members.b))
                {
                    self.diagnostics.push(site.diagnostic(
                        design,
                        "a member belongs to more than one living-hinge print group",
                        "E0831",
                    ));
                    continue;
                }
                let solved = match settled.get(&root) {
                    Some(Some(pose)) => pose,
                    Some(None) => continue,
                    None => solved.get_or_insert_with(|| crate::assembly::solve(design, &graph)),
                };
                let SpringEnd::Located(a) = site.a;
                let guide = site.mount.guide();
                let err = |message, code| site.diagnostic(design, message, code);
                let (Some(a), Some(b)) = (
                    bindings.world_frame(solved, a, members.a),
                    bindings.world_frame(solved, site.b, members.b),
                ) else {
                    self.diagnostics.push(err(
                        "both spring seats need unambiguous frames placed by the connector graph"
                            .to_owned(),
                        "E0831",
                    ));
                    continue;
                };
                if let Some((guide, member)) = guide.zip(members.guide) {
                    if bindings.world_frame(solved, guide.frame, member).is_none() {
                        self.diagnostics.push(err(
                            "the spring guide needs an unambiguous placed frame".to_owned(),
                            "E0831",
                        ));
                        continue;
                    }
                }
                let Some(spec) = design.springs.get(site.spring.0) else {
                    self.diagnostics.push(err(
                        "the spring site does not resolve to a specification".to_owned(),
                        "E0831",
                    ));
                    continue;
                };
                let SpringKind::Compression(coil) = spec.kind else {
                    let result = crate::spring_pose::general::resolve(
                        design,
                        solved,
                        &bindings,
                        crate::spring::SpringSiteId(site_index),
                        site,
                        members,
                    )
                    .and_then(|pose| {
                        crate::spring_pose::general::static_limits(design, spec.kind, pose.as_ref())
                    });
                    if let Err(diagnostic) = result {
                        self.diagnostics.push(diagnostic);
                    }
                    continue;
                };
                let gap = AxialGap::between(a, b);
                let length = gap.length;
                let min_possible = length - 2.0 * SEAT_LINEAR_TOLERANCE;
                let max_possible = length + 2.0 * SEAT_LINEAR_TOLERANCE;
                let root_label = || {
                    let pose = if settled.contains_key(&root) {
                        "settled"
                    } else {
                        "modeled"
                    };
                    format!("at the {pose} pose of emit shape #{}", root.0)
                };
                let failure = if !(AxialGap {
                    length: max_possible,
                    ..gap
                })
                .is_aligned()
                {
                    Some(("E0832", format!(
                        "spring seat gap {length:.6} mm, lateral offset {:.6} mm, tilt {:.6}° {}: require positive gap, lateral offset ≤ {SEAT_LINEAR_TOLERANCE} mm and tilt ≤ {}°",
                        gap.lateral, gap.tilt.to_degrees(), root_label(), SEAT_ANGLE_TOLERANCE.to_degrees())))
                } else if max_possible < coil.min_length() {
                    Some((
                        "E0833",
                        format!(
                            "maximum possible spring length {max_possible:.6} mm {} is below the working minimum {:.6} mm",
                            root_label(),
                            coil.min_length()
                        ),
                    ))
                } else if min_possible > coil.max_operating_length() {
                    Some(("E0834", format!("minimum possible spring length {min_possible:.6} mm {} exceeds the preloaded maximum {:.6} mm", root_label(), coil.max_operating_length())))
                } else {
                    let stress = coil.corrected_stress(max_possible);
                    let deflection = coil.free_length() - max_possible;
                    if stress > coil.operating_stress_limit() {
                        Some(("E0835", format!("corrected spring stress {stress:.6} MPa {} exceeds the operating limit {:.6} MPa", root_label(), coil.operating_stress_limit())))
                    } else {
                        let play_limit = coil.guided_play_limit();
                        coil.critical_deflection()
                            .filter(|critical| {
                                BUCKLING_MARGIN * deflection >= *critical
                                    && guide.is_none_or(|guide| guide.max_play > play_limit)
                            })
                            .map(|critical| ("E0836", format!(
                                "spring deflection {deflection:.6} mm {} with margin ×{BUCKLING_MARGIN} reaches the critical buckling deflection {critical:.6} mm. Reduce compression or declare a guide with maximum radial play ≤ {play_limit:.6} mm",
                                root_label(),
                            )))
                    }
                };
                if let Some((code, message)) = failure {
                    self.diagnostics.push(err(message, code));
                }
            }
        }
        for (site, found) in design.spring_sites.iter().zip(found) {
            if !found {
                self.diagnostics.push(site.diagnostic(
                    design,
                    "no emitted deliverable contains both spring seats",
                    "E0831",
                ));
            }
        }
    }

    // -- (a) datum / shape-graph well-formedness ---------------------------

    /// Construction-history graph well-formedness: every shape input must
    /// reference an existing, earlier shape (no dangling refs), and the graph
    /// must be acyclic. The evaluator allocates ids in build order so this holds
    /// by construction; we verify it defensively so a future IR producer cannot
    /// silently introduce a dangling ref or a cycle.
    ///
    /// SCOPE NOTE (M0): the design doc's full datum-reference well-formedness is
    /// the 3-2-1 rule (all 6 DOF constrained, no over/under-definition). That
    /// requires datum-frame declaration syntax the M0 grammar does not have, so
    /// the full 3-2-1 / six-DOF analysis is deferred to a later milestone; here
    /// we check only the construction-history graph the M0 builders produce. The
    /// M0 reference programs declare no datum frames, so there is no false-PASS.
    fn check_datum_wellformedness(&mut self) {
        let n = self.design.shapes.len();
        for shape in &self.design.shapes {
            for input in &shape.inputs {
                if input.0 >= n {
                    self.error(
                        format!(
                            "shape #{} references non-existent shape #{}",
                            shape.id.0, input.0
                        ),
                        shape.span,
                        "E0400",
                    );
                }
            }
        }
        // Cycle detection over the (small) shape DAG. A back-or-self reference is
        // a cycle; with build-order ids any `input >= own id` is suspicious, but
        // we run a proper DFS so the check does not depend on id monotonicity.
        if self.has_cycle() {
            // Localize to the first shape that closes a cycle.
            if let Some(s) = self.design.shapes.first() {
                self.error(
                    "construction-history graph contains a cycle",
                    s.span,
                    "E0401",
                );
            }
        }
    }

    /// DFS cycle check over `shape.inputs`. Returns true if any cycle exists.
    fn has_cycle(&self) -> bool {
        #[derive(Clone, Copy, PartialEq)]
        enum Mark {
            Unvisited,
            InProgress,
            Done,
        }
        let n = self.design.shapes.len();
        let mut marks = vec![Mark::Unvisited; n];
        // Iterative DFS to avoid stack growth on deep graphs.
        for start in 0..n {
            if marks[start] != Mark::Unvisited {
                continue;
            }
            // Stack of (node, next-input-index).
            let mut stack: Vec<(usize, usize)> = vec![(start, 0)];
            marks[start] = Mark::InProgress;
            while let Some(&mut (node, ref mut idx)) = stack.last_mut() {
                let inputs = &self.design.shapes[node].inputs;
                if *idx < inputs.len() {
                    let next = inputs[*idx].0;
                    *idx += 1;
                    if next >= n {
                        // Dangling ref already reported; skip.
                        continue;
                    }
                    match marks[next] {
                        Mark::InProgress => return true,
                        Mark::Unvisited => {
                            marks[next] = Mark::InProgress;
                            stack.push((next, 0));
                        }
                        Mark::Done => {}
                    }
                } else {
                    marks[node] = Mark::Done;
                    stack.pop();
                }
            }
        }
        false
    }

    // -- (b) require rejection ---------------------------------------------

    /// Reject the design if any statically-evaluated `require(...)` did not hold.
    fn check_requirements(&mut self) {
        for req in &self.design.requirements {
            if !req.holds {
                self.error(
                    format!("requirement `{}` does not hold", req.description),
                    req.span,
                    "E0402",
                );
            }
        }
    }

    // -- (e) ensure discharge ----------------------------------------------

    /// Report a localized failure for any statically-discharged `ensure(...)`
    /// that did not hold. (Equality used a tolerance band, never exact float.)
    fn check_ensures(&mut self) {
        for e in &self.design.ensures {
            if !e.holds {
                self.error(
                    format!(
                        "ensure `{}` does not hold (checked with approx_eq)",
                        e.description
                    ),
                    e.span,
                    "E0403",
                );
            }
        }
    }

    // -- (f) primitive dimensions ------------------------------------------

    /// Reject a primitive that no build could make, a `cylinder` of negative height among
    /// them: the rule the lowering applies ([`crate::geom::check_dimensions`]), asked without
    /// a kernel. Only what `roots` are BUILT from is judged, as a build does: a shape that a
    /// design computes and then leaves out may be degenerate. A call that makes several shapes
    /// (a list, a helper called twice) is reported once.
    fn check_dimensions(&mut self, roots: &[ShapeId]) {
        for id in crate::dfm::reachable(self.design, roots) {
            let shape = &self.design.shapes[id.0];
            if let Err(d) = crate::geom::check_dimensions(&shape.kind, shape.span) {
                if !self.diagnostics.contains(&d) {
                    self.diagnostics.push(d);
                }
            }
        }
    }

    // -- (c)+(d) connect: signature unification + fit arithmetic -----------

    fn check_connections(&mut self) {
        for conn in &self.design.connections {
            self.check_one_connection(conn);
        }
    }

    fn check_one_connection(&mut self, conn: &Connection) {
        // Resolve both interface indices (the evaluator guarantees they are
        // in-range, but stay defensive).
        let lhs = match self.design.interfaces.get(conn.lhs) {
            Some(i) => i,
            None => return,
        };
        let rhs = match self.design.interfaces.get(conn.rhs) {
            Some(i) => i,
            None => return,
        };

        match (&lhs.signature, &rhs.signature) {
            // Mechanism 1: gear-mesh signature unification.
            (Signature::GearMesh { .. }, Signature::GearMesh { .. }) => {
                self.unify_gear_mesh(conn, lhs, rhs);
            }
            // Press-fit: a Bore/Shaft pairing. Mechanism 1 (diameter) AND
            // mechanism 2 (fit-class arithmetic) both apply.
            (l, r) if l.fit_symbol().is_some() && r.fit_symbol().is_some() => {
                self.unify_press_fit(conn, lhs, rhs);
            }
            // A generic interface pair: unify field-by-field on the numbers and
            // texts they share (no special semantics).
            (Signature::Generic { .. }, Signature::Generic { .. }) => {
                self.unify_generic(conn, lhs, rhs);
            }
            // Mismatched signature *kinds* never unify.
            (l, r) => {
                self.error_labeled(
                    format!(
                        "cannot connect a `{}` interface to a `{}` interface: their signatures do not unify",
                        l.struct_name(),
                        r.struct_name()
                    ),
                    conn.span,
                    Label::new(
                        rhs.span,
                        format!("this provides `{}`", r.struct_name()),
                    ),
                    "E0404",
                );
            }
        }
    }

    /// Mechanism 1 for gears: a `GearMesh` unifies with another `GearMesh` iff
    /// the module AND pressure angle are equal (teeth may differ — that is the
    /// whole point of a gear *ratio*).
    fn unify_gear_mesh(&mut self, conn: &Connection, lhs: &Interface, rhs: &Interface) {
        let (lm, lpa) = match &lhs.signature {
            Signature::GearMesh { module, pa, .. } => (*module, *pa),
            _ => return,
        };
        let (rm, rpa) = match &rhs.signature {
            Signature::GearMesh { module, pa, .. } => (*module, *pa),
            _ => return,
        };

        if !quantity_eq(lm, rm) {
            self.error_labeled(
                format!(
                    "gear meshes do not unify: module `{}` ≠ `{}`",
                    crate::ir::format_quantity(&lm),
                    crate::ir::format_quantity(&rm)
                ),
                conn.span,
                Label::new(rhs.span, "second mesh declared here"),
                "E0405",
            );
        }
        if !quantity_eq(lpa, rpa) {
            self.error_labeled(
                format!(
                    "gear meshes do not unify: pressure angle `{}` ≠ `{}`",
                    crate::ir::format_quantity(&lpa),
                    crate::ir::format_quantity(&rpa)
                ),
                conn.span,
                Label::new(rhs.span, "second mesh declared here"),
                "E0406",
            );
        }
    }

    /// Press-fit unification: mechanism 1 checks the nominal diameters are
    /// compatible (equal within tolerance); mechanism 2 consults the ISO fit
    /// table and rejects pairings with no defined interference (e.g. `H7/H7`).
    fn unify_press_fit(&mut self, conn: &Connection, lhs: &Interface, rhs: &Interface) {
        // -- mechanism 1: nominal diameter compatibility --
        if let (Some(ld), Some(rd)) = (
            lhs.signature.nominal_diameter(),
            rhs.signature.nominal_diameter(),
        ) {
            if !quantity_eq(ld, rd) {
                self.error_labeled(
                    format!(
                        "press fit does not unify: nominal diameter `{}` ≠ `{}`",
                        crate::ir::format_quantity(&ld),
                        crate::ir::format_quantity(&rd)
                    ),
                    conn.span,
                    Label::new(rhs.span, "this seat declared here"),
                    "E0407",
                );
            }
        }

        // -- mechanism 2: fit-class arithmetic --
        let (lf, rf) = match (lhs.signature.fit_symbol(), rhs.signature.fit_symbol()) {
            (Some(a), Some(b)) => (a, b),
            _ => return,
        };
        match fit::classify_pair(lf, rf) {
            Ok(result) => {
                // A valid hole/shaft fit. `Invalid` is surfaced as an Err by
                // classify_pair, so anything here is an accepted fit. We could
                // warn on a clearance fit used as a press fit, but M0 accepts any
                // defined fit.
                debug_assert_ne!(result.kind, FitClassKind::Invalid);
            }
            Err(e) => {
                // The headline mechanism-2 rejection (e.g. "no interference
                // defined for H7/H7"), localized to the connect call, with the
                // offending fit symbols labeled at the provide sites.
                self.error_labeled(
                    e.message,
                    conn.span,
                    Label::new(lhs.span, format!("fit `{}` provided here", lf.as_str())),
                    "E0408",
                );
            }
        }
    }

    /// Unify two generic interfaces field-by-field: every field they share must
    /// be equal (within tolerance); a field present on one but not the other is a
    /// shape mismatch.
    fn unify_generic(&mut self, conn: &Connection, lhs: &Interface, rhs: &Interface) {
        let (ln, lf) = match &lhs.signature {
            Signature::Generic {
                struct_name,
                fields,
            } => (struct_name, fields),
            _ => return,
        };
        let (rn, rf) = match &rhs.signature {
            Signature::Generic {
                struct_name,
                fields,
            } => (struct_name, fields),
            _ => return,
        };
        if ln != rn {
            self.error_labeled(
                format!("cannot connect `{}` to `{}`: different interfaces", ln, rn),
                conn.span,
                Label::new(rhs.span, format!("`{}` provided here", rn)),
                "E0409",
            );
            return;
        }
        // The fields that are not the same: what is on the first side, and on the other.
        let number = crate::ir::format_quantity;
        let mut differing: Vec<(&String, String, Option<String>)> = lf
            .iter()
            .filter(|(key, lv)| !rf.get(*key).is_some_and(|rv| quantity_eq(**lv, *rv)))
            .map(|(key, lv)| (key, number(lv), rf.get(key).map(number)))
            .collect();
        let quote = |t: &String| crate::string_lit::quote(t);
        let texts = |i: usize| self.design.interface_texts.get(&i);
        for (key, lt) in texts(conn.lhs).into_iter().flatten() {
            let rt = texts(conn.rhs).and_then(|t| t.get(key));
            if rt != Some(lt) {
                differing.push((key, quote(lt), rt.map(quote)));
            }
        }
        for (key, lv, rv) in differing {
            match rv {
                Some(rv) => {
                    self.error_labeled(
                        format!(
                            "`{}` interfaces do not unify: field `{}` is `{}` ≠ `{}`",
                            ln, key, lv, rv
                        ),
                        conn.span,
                        Label::new(rhs.span, "second interface declared here"),
                        "E0410",
                    );
                }
                None => {
                    self.error(
                        format!(
                            "`{}` interfaces do not unify: field `{}` missing on the other side",
                            ln, key
                        ),
                        conn.span,
                        "E0410",
                    );
                }
            }
        }
    }

    // -- (f) obligation reporting ------------------------------------------

    /// Report the deferred obligations as a single Note ("N obligation(s)
    /// deferred to post-build") and return the count. Deferred obligations are
    /// NOT failures in M0 — this is the obligation-GENERATION half of the
    /// coverage guarantee.
    fn report_obligations(&mut self) -> usize {
        let count = self.design.obligations.len();
        if count > 0 {
            // Localize the note to the first obligation so the user sees where
            // the deferral originates; the message states the total.
            let first = self.design.obligations[0].span;
            let plural = if count == 1 { "" } else { "s" };
            self.diagnostics.push(
                Diagnostic::note(
                    format!("{} obligation{} deferred to post-build", count, plural),
                    first,
                )
                .with_code("N0001"),
            );
        }
        count
    }
}

/// Tolerance-band equality for two dimensioned quantities. Dimensions must
/// match; magnitudes compare with `approx_eq` (NEVER exact float `==`). The
/// epsilon scales mildly with magnitude so large diameters still compare sanely.
fn quantity_eq(a: Quantity, b: Quantity) -> bool {
    if !dimensions_comparable(a.dim, b.dim) {
        return false;
    }
    // A relative-aware band: epsilon grows with the larger magnitude so that, say,
    // two 62mm pitch diameters are not split by float noise, while sub-micron
    // differences at small sizes still register. The SAME band as the language's
    // `==` ([`crate::units::quantity_approx_eq`]).
    crate::units::quantity_approx_eq(a, b)
}

/// Whether two dimensions may be compared for equality (same additive group).
fn dimensions_comparable(a: Dimension, b: Dimension) -> bool {
    a.add_sub(b).is_some()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::eval::evaluate;
    use crate::lexer::lex;
    use crate::parser::parse;

    /// Parse + evaluate + static-check `src`. Asserts clean lex/parse/eval so a
    /// check failure is unambiguous.
    fn check(src: &str) -> CheckResult {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        let ev = evaluate(&parsed.program);
        assert!(!ev.has_errors(), "eval errors: {:?}", ev.diagnostics);
        check_design(&ev.design)
    }

    fn error_messages(r: &CheckResult) -> Vec<String> {
        r.diagnostics
            .iter()
            .filter(|d| d.severity == crate::diag::Severity::Error)
            .map(|d| d.message.clone())
            .collect()
    }

    const REFERENCE: &str = r#"
        struct Bore     { d: Length, fit: FitClass }
        struct GearMesh { module: Length, pa: Angle, teeth: Count }

        fn main() {
            process fdm;
            emit gear_pair(module: 2.0mm, z1: 17, z2: 31, pa: 20deg);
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

        fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Solid {
            let g1 = gear(module, z1, pa, 8.0mm);
            let g2 = gear(module, z2, pa, 8.0mm);

            connect(mesh(g1), mesh(g2));
            ensure(center_distance(g1, g2) == module*(z1+z2)/2);

            obligation(clearance(g1, g2) >= 0.2mm, fdm);
            return union(g1, g2);
        }
    "#;

    #[test]
    fn reference_program_passes_all_static_checks() {
        let r = check(REFERENCE);
        assert!(
            !r.has_errors(),
            "reference program must pass static checks, got: {:?}",
            error_messages(&r)
        );
        // Exactly one obligation deferred.
        assert_eq!(r.deferred_obligations, 1);
    }

    #[test]
    fn deferred_obligation_is_reported_as_a_note_not_a_failure() {
        let r = check(REFERENCE);
        let notes: Vec<_> = r
            .diagnostics
            .iter()
            .filter(|d| d.severity == crate::diag::Severity::Note)
            .collect();
        assert_eq!(notes.len(), 1, "one deferral note");
        assert!(notes[0]
            .message
            .contains("1 obligation deferred to post-build"));
    }

    // Value: protects=two interfaces fit together only when their texts are the same too, however
    // they were made; fails_when=a `Text` field is dropped on the way to the check; why_new=a
    // struct can hold a text now; no_claim=lists in an interface
    #[test]
    fn a_text_of_an_interface_is_compared() {
        let said = |a: &str, b: &str| {
            let r = check(&format!(
                "struct Seat {{ d: Length, name: Text }}
                 fn main() {{
                     process fdm;
                     let (a, b) = (cylinder(9mm, 9mm, datum_z()), cylinder(9mm, 9mm, datum_z()));
                     provide(a.axis, Seat {{ name: {a}, d: 9mm }});
                     provide(b.axis, Seat {{ name: {b}, d: 9mm }});
                     connect(a.axis, b.axis);
                     emit assembly(a, b);
                 }}"
            ));
            let codes = r.diagnostics.iter().filter_map(|d| d.code.as_deref());
            (codes.collect::<Vec<_>>().join(" "), error_messages(&r))
        };
        assert_eq!(said("\"M6\"", "label(\"M\", 6)"), (String::new(), vec![]));
        let (code, message) = said("\"A\"", "\"2\\\"\"");
        assert_eq!(code, "E0410");
        assert_eq!(
            message,
            ["`Seat` interfaces do not unify: field `name` is `\"A\"` ≠ `\"2\\\"\"`"]
        );
    }

    #[test]
    fn mismatched_module_is_rejected_by_unification() {
        // bad_module.datum: two gears with different modules connected.
        let src = r#"
            struct GearMesh { module: Length, pa: Angle, teeth: Count }
            fn main() { emit gear_pair(); }
            fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(module * teeth, 6.0mm, axis);
                provide(blank.axis, GearMesh { module: module, pa: pa, teeth: teeth });
                return blank;
            }
            fn gear_pair(pa: Angle = 20deg) -> Solid {
                let g1 = gear(2.0mm, 17, pa);
                let g2 = gear(3.0mm, 31, pa);
                connect(mesh(g1), mesh(g2));
                return union(g1, g2);
            }
        "#;
        let r = check(src);
        assert!(r.has_errors(), "mismatched module must be rejected");
        assert!(
            error_messages(&r).iter().any(|m| m.contains("module")),
            "expected a module-unification error, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn matching_module_unifies() {
        // Same module + pa, different teeth: must unify (a gear ratio).
        let src = r#"
            struct GearMesh { module: Length, pa: Angle, teeth: Count }
            fn main() { emit gear_pair(); }
            fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(module * teeth, 6.0mm, axis);
                provide(blank.axis, GearMesh { module: module, pa: pa, teeth: teeth });
                return blank;
            }
            fn gear_pair(pa: Angle = 20deg) -> Solid {
                let g1 = gear(2.0mm, 17, pa);
                let g2 = gear(2.0mm, 31, pa);
                connect(mesh(g1), mesh(g2));
                return union(g1, g2);
            }
        "#;
        let r = check(src);
        assert!(
            !r.has_errors(),
            "equal module + pa with differing teeth must unify, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn mismatched_pressure_angle_is_rejected() {
        let src = r#"
            struct GearMesh { module: Length, pa: Angle, teeth: Count }
            fn main() { emit gear_pair(); }
            fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(module * teeth, 6.0mm, axis);
                provide(blank.axis, GearMesh { module: module, pa: pa, teeth: teeth });
                return blank;
            }
            fn gear_pair() -> Solid {
                let g1 = gear(2.0mm, 17, 20deg);
                let g2 = gear(2.0mm, 31, 25deg);
                connect(mesh(g1), mesh(g2));
                return union(g1, g2);
            }
        "#;
        let r = check(src);
        assert!(r.has_errors());
        assert!(error_messages(&r)
            .iter()
            .any(|m| m.contains("pressure angle")));
    }

    #[test]
    fn h7_h7_press_fit_is_rejected_by_fit_arithmetic() {
        // bad_fit.datum: two H7 bores connected. No defined interference.
        let src = r#"
            struct Bore  { d: Length, fit: FitClass }
            fn main() { emit press_fit(); }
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
        "#;
        let r = check(src);
        assert!(r.has_errors(), "H7/H7 must be rejected");
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("no interference defined for H7/H7")),
            "expected the canonical H7/H7 message, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn valid_h7_g6_press_fit_is_accepted() {
        // A Bore H7 mated with a Shaft g6: a defined clearance fit. Must pass.
        let src = r#"
            struct Bore  { d: Length, fit: FitClass }
            struct Shaft { d: Length, fit: FitClass }
            fn main() { emit press_fit(); }
            fn bore_seat(d: Length) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(d, 6.0mm, axis);
                let body  = bore_hole(blank, d, axis);
                provide(body.inner, Bore { d: d, fit: H7 });
                return body;
            }
            fn shaft(d: Length) -> Solid {
                let axis: Axis = datum_z();
                let body = cylinder(d, 6.0mm, axis);
                provide(body.axis, Shaft { d: d, fit: g6 });
                return body;
            }
            fn press_fit() -> Solid {
                let a = bore_seat(8.0mm);
                let b = shaft(8.0mm);
                connect(a.inner, b.axis);
                return union(a, b);
            }
        "#;
        let r = check(src);
        assert!(
            !r.has_errors(),
            "H7/g6 is a defined fit and must be accepted, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn h7_p6_interference_fit_is_accepted() {
        let src = r#"
            struct Bore  { d: Length, fit: FitClass }
            struct Shaft { d: Length, fit: FitClass }
            fn main() { emit press_fit(); }
            fn bore_seat(d: Length) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(d, 6.0mm, axis);
                let body  = bore_hole(blank, d, axis);
                provide(body.inner, Bore { d: d, fit: H7 });
                return body;
            }
            fn shaft(d: Length) -> Solid {
                let axis: Axis = datum_z();
                let body = cylinder(d, 6.0mm, axis);
                provide(body.axis, Shaft { d: d, fit: p6 });
                return body;
            }
            fn press_fit() -> Solid {
                let a = bore_seat(8.0mm);
                let b = shaft(8.0mm);
                connect(a.inner, b.axis);
                return union(a, b);
            }
        "#;
        let r = check(src);
        assert!(
            !r.has_errors(),
            "H7/p6 is a defined interference fit, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn mismatched_press_fit_diameter_is_rejected() {
        // A bore at 8mm and a shaft at 10mm cannot press-fit.
        let src = r#"
            struct Bore  { d: Length, fit: FitClass }
            struct Shaft { d: Length, fit: FitClass }
            fn main() { emit press_fit(); }
            fn bore_seat(d: Length) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(d, 6.0mm, axis);
                let body  = bore_hole(blank, d, axis);
                provide(body.inner, Bore { d: d, fit: H7 });
                return body;
            }
            fn shaft(d: Length) -> Solid {
                let axis: Axis = datum_z();
                let body = cylinder(d, 6.0mm, axis);
                provide(body.axis, Shaft { d: d, fit: g6 });
                return body;
            }
            fn press_fit() -> Solid {
                let a = bore_seat(8.0mm);
                let b = shaft(10.0mm);
                connect(a.inner, b.axis);
                return union(a, b);
            }
        "#;
        let r = check(src);
        assert!(r.has_errors(), "diameter mismatch must be rejected");
        assert!(error_messages(&r)
            .iter()
            .any(|m| m.contains("nominal diameter")));
    }

    #[test]
    fn false_require_is_rejected_and_localized() {
        // teeth = 4 < 8 fails require(teeth >= 8).
        let src = r#"
            struct GearMesh { module: Length, pa: Angle, teeth: Count }
            fn gear(teeth: Count) -> Solid {
                require(teeth >= 8);
                let axis: Axis = datum_z();
                return cylinder(2.0mm, 6.0mm, axis);
            }
            fn main() { emit gear(4); }
        "#;
        let r = check(src);
        assert!(r.has_errors(), "a false require must be rejected");
        let diag = r
            .diagnostics
            .iter()
            .find(|d| d.message.contains("requirement"))
            .expect("a requirement error");
        // It must localize to the predicate, which mentions `teeth >= 8`.
        assert!(diag.message.contains("teeth >= 8"));
        assert!(
            !diag.span.is_empty(),
            "require error must carry a real span"
        );
    }

    #[test]
    fn satisfied_require_passes() {
        let src = r#"
            fn gear(teeth: Count) -> Solid {
                require(teeth >= 8);
                let axis: Axis = datum_z();
                return cylinder(2.0mm, 6.0mm, axis);
            }
            fn main() { emit gear(17); }
        "#;
        let r = check(src);
        assert!(
            !r.has_errors(),
            "a satisfied require must pass: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn false_ensure_is_rejected() {
        // center_distance is 48mm but we ensure it equals a wrong value.
        let src = r#"
            fn pitchcyl(d: Length) -> Solid {
                let axis: Axis = datum_z();
                return cylinder(d, 6.0mm, axis);
            }
            fn main() {
                let g1 = pitchcyl(34.0mm);
                let g2 = pitchcyl(62.0mm);
                ensure(center_distance(g1, g2) == 50.0mm);
                emit union(g1, g2);
            }
        "#;
        let r = check(src);
        assert!(r.has_errors(), "a false ensure must be rejected");
        assert!(error_messages(&r).iter().any(|m| m.contains("ensure")));
    }

    #[test]
    fn empty_design_has_no_errors_and_no_obligations() {
        let r = check_design(&Design::default());
        assert!(!r.has_errors());
        assert_eq!(r.deferred_obligations, 0);
    }
}
