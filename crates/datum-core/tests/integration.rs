//! End-to-end integration tests for the Milestone-0 datum cad compiler.
//!
//! These drive the public `datum_core::compile` pipeline (lex → parse → typeck →
//! evaluate → static composition checks) over whole programs — including the
//! shipped `examples/*.datum` files — and assert the M0 thesis:
//!
//!  - the valid reference program (`gear_pair`) COMPILES and its clearance
//!    obligation is DEFERRED (not failed);
//!  - `bad_module` is REJECTED by signature non-unification (mechanism 1) with a
//!    localized error that mentions the module mismatch and points at the
//!    `connect(mesh, mesh)`;
//!  - `bad_fit` is REJECTED by fit-class arithmetic (mechanism 2) with an error
//!    that mentions the fit class (`H7/H7`);
//!  - a unit mismatch (`2.0mm + 20deg`) is REJECTED with a dimension error;
//!  - TOTAL RE-DERIVATION: changing `module` re-derives the whole assembly and
//!    the derived `center_distance` changes accordingly — both variants compile;
//!  - malformed / garbage input returns diagnostics and does NOT panic.
//!
//! Every error must localize: we assert the diagnostic's source span actually
//! covers the offending construct, not just that *an* error exists.

use datum_core::diag::{render_all, Severity};
use datum_core::eval::evaluate;
use datum_core::geom_stub::{center_distance, pitch_diameter};
use datum_core::ir::{ShapeId, ShapeKind};
use datum_core::lexer::lex;
use datum_core::parser::parse;
use datum_core::pipeline::compile_path;
use datum_core::{compile, CompileResult};
use std::path::PathBuf;

// ---------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------

/// Read a shipped single-FILE example by file name (relative to the workspace
/// `examples/` directory). `CARGO_MANIFEST_DIR` points at the `datum-core` crate, so
/// the examples sit two directories up.
fn example(name: &str) -> String {
    let path = format!("{}/../../examples/{}", env!("CARGO_MANIFEST_DIR"), name);
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("cannot read {path}: {e}"))
}

/// The on-disk path of a shipped example entry — a single `.datum` FILE or a module
/// DIRECTORY (LANGUAGE v2). Used with [`compile_path`] so a multi-file module example
/// (e.g. `gear_pair/`) compiles exactly like a single file.
fn example_path(name: &str) -> PathBuf {
    PathBuf::from(format!(
        "{}/../../examples/{}",
        env!("CARGO_MANIFEST_DIR"),
        name
    ))
}

/// Compile a shipped example ENTRY (a file or a module directory) through the full
/// module-aware pipeline. Returns the result; `result.source` is the combined source
/// the diagnostics index into.
fn compile_example(name: &str) -> CompileResult {
    compile_path(&example_path(name))
}

/// Compile a SOURCE STRING that needs to live INSIDE the repo (e.g. it `import_geometry`s
/// a committed `examples/vendor/*.step` fixture, which the E0389 sandbox requires to be
/// under the project root: the parent of the file's directory). Writes the source to a
/// uniquely-named temp `.datum` file in `crates/`, where no test lists designs, compiles it
/// through the module-aware pipeline, then removes the temp file.
fn compile_source_in_repo(src: &str) -> CompileResult {
    let dir = format!("{}/..", env!("CARGO_MANIFEST_DIR"));
    let name = format!(
        "_p5p3_probe_{}_{}.datum",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0)
    );
    let path = PathBuf::from(format!("{dir}/{name}"));
    std::fs::write(&path, src).expect("write the temp probe source");
    let result = compile_path(&path);
    let _ = std::fs::remove_file(&path);
    result
}

/// The error messages from a compile result, in production order.
fn error_messages(r: &CompileResult) -> Vec<String> {
    r.diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| d.message.clone())
        .collect()
}

/// The first error diagnostic, or `None` if the program was accepted.
fn first_error(r: &CompileResult) -> Option<&datum_core::Diagnostic> {
    r.diagnostics.iter().find(|d| d.severity == Severity::Error)
}

/// The source text covered by a span (the construct the caret sits under).
fn span_text<'a>(src: &'a str, d: &datum_core::Diagnostic) -> &'a str {
    let start = d.span.start.min(src.len());
    let end = d.span.end.min(src.len()).max(start);
    &src[start..end]
}

// ---------------------------------------------------------------------------
// 1. the valid reference program compiles; the obligation is deferred
// ---------------------------------------------------------------------------

#[test]
fn gear_pair_compiles_and_defers_the_clearance_obligation() {
    // `gear_pair/` is a MULTI-FILE module (main.datum + gears.datum) in v2.
    let r = compile_example("gear_pair");

    assert!(
        r.accepted(),
        "the reference gear_pair must compile, got errors: {:?}",
        error_messages(&r)
    );
    // The clearance obligation needs real geometry, so M0 GENERATES it and
    // defers it — it must NOT fail the build, and there must be at least one.
    assert!(
        r.deferred_obligations >= 1,
        "expected >= 1 deferred obligation, got {}",
        r.deferred_obligations
    );
    // The compiled part is the assembly entry point.
    assert_eq!(r.part_name(), Some("gear_pair"));
}

#[test]
fn gear_pair_obligation_normalizes_into_a_dischargeable_predicate() {
    // M2/M8: the deferred obligation is captured not just textually but as a
    // STRUCTURED predicate (metric + two parts + op + threshold) the discharge engine
    // can measure post-build. With REAL involute teeth, gear_pair asserts the meshing
    // property `interference(g1, g2) <= 0` (conjugate teeth do not interpenetrate).
    use datum_core::ir::{CompareOp, Metric};
    let design = compile_example("gear_pair")
        .design
        .expect("gear_pair compiles to IR");
    let o = &design.obligations[0];
    let p = o
        .predicate
        .as_ref()
        .expect("the interference obligation must carry a structured predicate");
    assert_eq!(p.metric, Metric::Interference);
    assert_eq!(p.op, CompareOp::Le);
    assert!(p.threshold.value.abs() < 1e-9, "threshold 0mm³");
    assert_ne!(p.a, p.b, "the two referenced gears are distinct shapes");
}

#[test]
fn discharge_without_a_kernel_is_indeterminate_never_a_silent_pass() {
    // The discharge engine is kernel-agnostic: run over the shipped gear_pair with
    // the dependency-free StubBackend (no OCCT). Every measurable obligation must
    // come back INDETERMINATE (a soft fail) — NEVER a silent pass — because the
    // stub cannot measure. This is the no-OCCT path datum-core must support.
    use datum_core::discharge::{discharge, Status};
    use datum_core::geom::StubBackend;
    let design = compile_example("gear_pair")
        .design
        .expect("gear_pair compiles to IR");
    let mut backend = StubBackend::new();
    let report = discharge(&design, &mut backend);
    assert_eq!(report.results.len(), 1);
    assert_eq!(report.results[0].status, Status::Indeterminate);
    assert_ne!(report.results[0].status, Status::Pass);
    assert!(
        !report.has_hard_failure(),
        "indeterminate is a soft, not hard, fail"
    );
    assert!(
        report.results[0].measured.is_none(),
        "no kernel, no measurement"
    );
}

#[test]
fn shipped_pass_and_interference_examples_compile_and_carry_predicates() {
    // Both new M2 demonstration examples compile and expose a structured,
    // dischargeable obligation predicate.
    use datum_core::ir::Metric;
    for (file, metric) in [
        ("spaced_gears.datum", Metric::Clearance),
        ("interference_demo.datum", Metric::Interference),
    ] {
        let src = example(file);
        let r = compile(&src);
        assert!(
            r.accepted(),
            "{file} must compile: {:?}",
            error_messages(&r)
        );
        let design = r.design.expect("IR");
        let p = design.obligations[0]
            .predicate
            .as_ref()
            .unwrap_or_else(|| panic!("{file} obligation must be structured"));
        assert_eq!(p.metric, metric, "{file} metric");
    }
}

#[test]
fn indeterminate_example_compiles_with_an_unmeasurable_obligation() {
    // BUG D1 fixture guard: the shipped `indeterminate_obligation.datum` must
    // COMPILE (so geometry builds + exports) yet carry an obligation with NO
    // structured predicate — the metric-vs-metric form the discharge engine cannot
    // measure, so it reports INDETERMINATE and the CLI exits 3. (The CLI test asserts
    // the exit code; this asserts the IR shape the fixture relies on.)
    let r = compile_example("indeterminate_obligation.datum");
    assert!(
        r.accepted(),
        "the indeterminate example must compile: {:?}",
        error_messages(&r)
    );
    let design = r.design.expect("IR");
    assert_eq!(design.obligations.len(), 1, "one obligation");
    assert!(
        design.obligations[0].predicate.is_none(),
        "the metric-vs-metric obligation must have NO structured predicate, so it \
         discharges INDETERMINATE (never a silent pass)"
    );
}

#[test]
fn deferred_obligation_is_reported_as_a_note_not_an_error() {
    let r = compile_example("gear_pair");
    let notes: Vec<_> = r
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Note)
        .collect();
    assert_eq!(notes.len(), 1, "exactly one deferral note");
    assert!(
        notes[0].message.contains("deferred to post-build"),
        "note should announce the deferral, got: {:?}",
        notes[0].message
    );
    // A deferral is informational only — it never makes the program fail.
    assert!(r.accepted());
}

// ---------------------------------------------------------------------------
// 2. bad_module: signature non-unification (mechanism 1)
// ---------------------------------------------------------------------------

#[test]
fn bad_module_is_rejected_with_a_localized_module_mismatch() {
    let src = example("bad_module.datum");
    let r = compile(&src);

    assert!(
        !r.accepted(),
        "bad_module must be rejected (modules do not unify)"
    );

    // The headline error must mention the module mismatch.
    assert!(
        error_messages(&r)
            .iter()
            .any(|m| m.contains("module") && (m.contains("unify") || m.contains("≠"))),
        "expected a module-unification error, got: {:?}",
        error_messages(&r)
    );

    // ...and it must localize to the `connect(mesh(g1), mesh(g2))` construct.
    let err = first_error(&r).expect("a hard error");
    let text = span_text(&src, err);
    assert!(
        text.contains("connect") || text.contains("mesh"),
        "module-mismatch error must point at the mesh/connect, got span text: {:?}",
        text
    );
}

// ---------------------------------------------------------------------------
// 3. bad_fit: fit-class arithmetic (mechanism 2)
// ---------------------------------------------------------------------------

#[test]
fn bad_fit_is_rejected_with_a_fit_class_error() {
    let src = example("bad_fit.datum");
    let r = compile(&src);

    assert!(!r.accepted(), "bad_fit (H7/H7) must be rejected");

    // The error must mention the fit class and the absence of a defined fit.
    assert!(
        error_messages(&r)
            .iter()
            .any(|m| m.contains("H7/H7") && m.contains("no interference defined")),
        "expected the canonical H7/H7 fit-class error, got: {:?}",
        error_messages(&r)
    );

    // It must localize to the `connect(a.inner, b.inner)` pairing.
    let err = first_error(&r).expect("a hard error");
    let text = span_text(&src, err);
    assert!(
        text.contains("connect"),
        "fit error must point at the connect, got span text: {:?}",
        text
    );
}

// ---------------------------------------------------------------------------
// 4. unit/dimension mismatch: 2.0mm + 20deg
// ---------------------------------------------------------------------------

#[test]
fn length_plus_angle_is_a_dimension_error() {
    let src = r#"
        fn f() -> Length {
            let x: Length = 2.0mm + 20deg;
            return x;
        }
    "#;
    let r = compile(src);

    assert!(!r.accepted(), "Length + Angle must be rejected");
    assert!(
        error_messages(&r)
            .iter()
            .any(|m| m.contains("incompatible dimensions")),
        "expected a dimension-mismatch error, got: {:?}",
        error_messages(&r)
    );

    // The error localizes to the `2.0mm + 20deg` operation.
    let err = first_error(&r).expect("a dimension error");
    let text = span_text(src, err);
    assert!(
        text.contains("2.0mm") && text.contains("20deg"),
        "dimension error must localize to the bad operation, got span text: {:?}",
        text
    );
}

// ---------------------------------------------------------------------------
// 5. TOTAL RE-DERIVATION: change `module`, the whole assembly re-derives
// ---------------------------------------------------------------------------

/// Evaluate a program and return the derived center distance (mm) between its
/// first two pitch cylinders. This reads the parametric IR — exactly what the
/// re-derivation guarantee is about: one number changes, every dependent
/// dimension re-derives deterministically.
fn derived_center_distance_mm(src: &str) -> f64 {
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

    // The first two cylinders are the two gear pitch blanks (in build order).
    let cylinders: Vec<ShapeId> = ev
        .design
        .shapes
        .iter()
        .filter(|s| matches!(s.kind, ShapeKind::Cylinder { .. }))
        .map(|s| s.id)
        .collect();
    assert!(
        cylinders.len() >= 2,
        "expected at least two pitch cylinders, found {}",
        cylinders.len()
    );

    // Sanity: each cylinder really does expose a pitch diameter from the IR.
    assert!(pitch_diameter(&ev.design, cylinders[0]).is_some());

    let cd = center_distance(&ev.design, cylinders[0], cylinders[1])
        .expect("center distance is derivable from the parametric IR");
    cd.value
}

/// The reference program, parameterized on the `module` literal so the test can
/// re-derive it at two different module values.
fn gear_pair_with_module(module_literal: &str) -> String {
    format!(
        r#"
        struct Bore     {{ d: Length, fit: FitClass }}
        struct GearMesh {{ module: Length, pa: Angle, teeth: Count }}

        fn main() {{
            process fdm;
            emit gear_pair(module: {module_literal}, z1: 17, z2: 31, pa: 20deg);
        }}

        fn gear(module: Length, teeth: Count, pa: Angle, bore: Length) -> Solid {{
            require(teeth >= 8);
            let pitch_d: Length = module * teeth;
            require(bore < pitch_d - 4.0*module);

            let axis: Axis = datum_z();
            let blank = cylinder(pitch_d, 6.0mm, axis);
            let body  = bore_hole(blank, bore, axis);

            provide(body.inner, Bore {{ d: bore, fit: H7 }});
            provide(body.axis,  GearMesh {{ module: module, pa: pa, teeth: teeth }});
            return body;
        }}

        fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Solid {{
            let g1 = gear(module, z1, pa, 8.0mm);
            let g2 = gear(module, z2, pa, 8.0mm);

            connect(mesh(g1), mesh(g2));
            ensure(center_distance(g1, g2) == module*(z1+z2)/2);

            obligation(clearance(g1, g2) >= 0.2mm, fdm);
            return union(g1, g2);
        }}
    "#
    )
}

#[test]
fn changing_module_re_derives_the_whole_assembly() {
    // Base: module 2.0mm => d1 = 2*17 = 34, d2 = 2*31 = 62, cd = (34+62)/2 = 48mm.
    let base = gear_pair_with_module("2.0mm");
    let base_compiled = compile(&base);
    assert!(
        base_compiled.accepted(),
        "base variant must compile, got: {:?}",
        error_messages(&base_compiled)
    );
    let cd_base = derived_center_distance_mm(&base);
    assert!(
        (cd_base - 48.0).abs() < 1e-9,
        "base center distance should be 48mm, got {cd_base}"
    );

    // Variant: module 2.25mm => d1 = 2.25*17 = 38.25, d2 = 2.25*31 = 69.75,
    // cd = (38.25 + 69.75)/2 = 54mm. BOTH variants must compile, and the derived
    // center distance must change accordingly — no manual edits, total re-derive.
    let variant = gear_pair_with_module("2.25mm");
    let variant_compiled = compile(&variant);
    assert!(
        variant_compiled.accepted(),
        "module=2.25mm variant must also compile, got: {:?}",
        error_messages(&variant_compiled)
    );
    let cd_variant = derived_center_distance_mm(&variant);
    assert!(
        (cd_variant - 54.0).abs() < 1e-9,
        "variant center distance should re-derive to 54mm, got {cd_variant}"
    );

    // The whole point: the derived dimension actually CHANGED with the param.
    assert!(
        (cd_variant - cd_base).abs() > 1.0,
        "center distance must differ after changing module ({cd_base} vs {cd_variant})"
    );

    // And the static `ensure(center_distance == module*(z1+z2)/2)` still holds in
    // BOTH derivations — proving the derived value tracks the param consistently.
    let base_ev = {
        let l = lex(&base);
        let p = parse(l.tokens, base.len());
        evaluate(&p.program)
    };
    let var_ev = {
        let l = lex(&variant);
        let p = parse(l.tokens, variant.len());
        evaluate(&p.program)
    };
    assert!(base_ev.design.ensures.iter().all(|e| e.holds));
    assert!(var_ev.design.ensures.iter().all(|e| e.holds));
}

// ---------------------------------------------------------------------------
// 6. fuzz-ish: malformed / garbage input returns diagnostics, never panics
// ---------------------------------------------------------------------------

#[test]
fn garbage_input_returns_diagnostics_and_does_not_panic() {
    // A grab-bag of malformed sources: lexical garbage, truncated declarations,
    // unbalanced delimiters, nonsense tokens. None may panic; each must either be
    // rejected with at least one diagnostic, or (for trivially empty inputs) be
    // cleanly accepted. The contract under test is "no panic on malformed input".
    let garbage = [
        "@#$%^&*",
        "fn",
        "fn (",
        "param x: =",
        "struct {",
        "fn f() -> { return",
        "let let let",
        "1 + + + 2",
        "}{}{}{",
        "fn f() -> Solid { return cylinder( }",
        "require(((((",
        "param module: Length = 2.0mm",     // missing semicolon
        "fn f() { connect(mesh(, ), ) ; }", // malformed args
        "🦀 not even ascii 🦀",
        "\u{0}\u{1}\u{2}", // control characters
        "",                // empty input
        "   \n\t  ",       // whitespace only
        "// just a comment",
        "fn f() -> Length { return 9999999999999999999999999999999; }",
        "param p: Count = -;",
        "fn f() { for }",              // truncated for
        "fn f() { if {} }",            // if with no condition
        "fn f() { for i in 0.. { } }", // range missing upper bound
        "fn f() { if a { } else }",    // else with no block
        "fn f() { let (a) = x; }",     // 1-name tuple destructuring
        "fn f() { let x = (1,,2); }",  // empty element in tuple literal
        "fn f() { let x = [ ; }",      // truncated list literal
        "fn f() { let x = ..xs; }",    // spread outside an arg list
        "fn f() { let x = [..xs]; }",  // spread inside a list literal
    ];

    for (i, src) in garbage.iter().enumerate() {
        // The whole point: this call must return, not unwind. `compile` is total.
        let r = compile(src);

        // Whatever the verdict, rendering must also be panic-free (the CLI path).
        let rendered = render_all(&r.diagnostics, "fuzz.datum", src);
        // Touch the rendered output so the call is not optimized away. (We make
        // no claim about its contents here — only that rendering completes
        // without panicking; the `if r.has_errors()` block below is the real
        // assertion for this case.)
        let _ = std::hint::black_box(rendered.len());

        // A rejected program must carry at least one diagnostic explaining why —
        // nothing may fail silently.
        if r.has_errors() {
            assert!(
                !r.diagnostics.is_empty(),
                "case {i} ({src:?}) was rejected but produced no diagnostics"
            );
        }
    }
}

// ---------------------------------------------------------------------------
// 7. Milestone 3: norm-referenced STANDARD (purchased) parts
// ---------------------------------------------------------------------------

#[test]
fn cap_screw_example_compiles_as_a_purchased_part_requiring_a_clearance_hole() {
    // The shipped cap-screw example compiles end-to-end through the language
    // builder, records a PURCHASED standard part, and exposes its clearance-hole
    // mounting requirement.
    use datum_core::ir::{MountingRole, Process, Signature, StandardPartKind};

    let src = example("cap_screw.datum");
    let r = compile(&src);
    assert!(
        r.accepted(),
        "cap_screw.datum must compile: {:?}",
        error_messages(&r)
    );
    let design = r.design.expect("cap_screw compiles to IR");
    assert_eq!(design.standard_parts.len(), 1, "one cap screw recorded");
    let screw = &design.standard_parts[0];

    // It is the M8x20 cap screw, and it is PURCHASED (no fabrication process).
    assert_eq!(screw.kind, StandardPartKind::CapScrew);
    assert_eq!(screw.designation, "M8x20");
    assert!(screw.is_purchased(), "a standard part is bought, not made");
    assert!(matches!(&screw.process, Process::Purchased { norm } if norm == "ISO 4762"));
    assert!(!matches!(screw.process, Process::Fabricated { .. }));

    // Its mounting REQUIREMENT (the complement a made part must provide) is exposed.
    let reqs: Vec<_> = screw.requirements().collect();
    assert_eq!(reqs.len(), 1, "exactly the clearance hole");
    assert_eq!(reqs[0].role, MountingRole::Requires);
    assert_eq!(reqs[0].label, "clearance_hole");
    match &reqs[0].signature {
        Signature::Bore { d, .. } => assert!((d.value - 8.0).abs() < 1e-9, "M8 clearance hole"),
        other => panic!("clearance hole should be a Bore, got {other:?}"),
    }
    // And it PROVIDES a clamp.
    assert!(screw.provisions().any(|m| m.label == "clamp"));
}

#[test]
fn ball_bearing_example_requires_a_shaft_seat_and_a_housing_bore() {
    // The shipped ball-bearing example compiles and exposes BOTH mounting
    // requirements: a shaft seat (d) and a housing bore (D).
    use datum_core::ir::{Process, Signature, StandardPartKind};

    let src = example("ball_bearing.datum");
    let r = compile(&src);
    assert!(
        r.accepted(),
        "ball_bearing.datum must compile: {:?}",
        error_messages(&r)
    );
    let design = r.design.expect("ball_bearing compiles to IR");
    assert_eq!(design.standard_parts.len(), 1);
    let bearing = &design.standard_parts[0];

    assert_eq!(bearing.kind, StandardPartKind::BallBearing);
    assert_eq!(bearing.designation, "608");
    assert!(bearing.is_purchased());
    assert!(matches!(&bearing.process, Process::Purchased { norm } if norm == "ISO 15 / DIN 625"));

    let reqs: Vec<_> = bearing.requirements().collect();
    assert_eq!(reqs.len(), 2, "shaft seat + housing bore");
    let seat = reqs
        .iter()
        .find(|m| m.label == "shaft_seat")
        .expect("a shaft seat");
    match &seat.signature {
        Signature::Shaft { d, .. } => assert!((d.value - 8.0).abs() < 1e-9, "608 bore = d8"),
        other => panic!("shaft seat should be a Shaft, got {other:?}"),
    }
    let housing = reqs
        .iter()
        .find(|m| m.label == "housing_bore")
        .expect("a housing bore");
    match &housing.signature {
        Signature::Bore { d, .. } => assert!((d.value - 22.0).abs() < 1e-9, "608 OD = D22"),
        other => panic!("housing bore should be a Bore, got {other:?}"),
    }
    // The bearing provides rotation.
    assert!(bearing.provisions().any(|m| m.label == "rotation"));
}

#[test]
fn bolted_plate_pairs_a_made_part_with_a_norm_part() {
    // The pairing example: a MADE plate (real geometry) plus a PURCHASED cap screw
    // whose nominal diameter drives the drilled clearance hole. Demonstrates a made
    // part carrying the complement of a norm part's mounting requirement.
    let src = example("bolted_plate.datum");
    let r = compile(&src);
    assert!(
        r.accepted(),
        "bolted_plate.datum must compile: {:?}",
        error_messages(&r)
    );
    let design = r.design.expect("bolted_plate compiles to IR");

    // Exactly one purchased part (the screw) and real solid geometry (the plate).
    assert_eq!(design.standard_parts.len(), 1, "one cap screw");
    assert!(design.standard_parts[0].is_purchased());
    assert!(
        design
            .shapes
            .iter()
            .any(|s| matches!(s.kind, ShapeKind::BoreHole { .. })),
        "the made plate must carry a bored clearance hole"
    );
    // The plate is a real, lowerable solid: lower it through the dependency-free
    // stub (no OCCT) to prove the made geometry exists end-to-end.
    use datum_core::geom::{lower, StubBackend};
    let mut backend = StubBackend::new();
    let root = lower(&design, &mut backend).expect("the made plate lowers to geometry");
    // The plate's root is the bored body: a cut of two cylinders.
    assert!(
        backend.node(root).is_some(),
        "the lowered plate has a root handle"
    );
}

#[test]
fn standard_part_envelope_lowers_through_the_stub_no_occt() {
    // The simplified envelope of every standard-part kind lowers via the
    // dependency-free StubBackend (datum-core builds + tests with NO OCCT). This is
    // the no-kernel half of the "envelope lowers + exports" obligation; the OCCT
    // crate covers real STL/STEP export.
    use datum_core::geom::{lower_standard_part, StubBackend};
    use datum_core::span::Span;
    use datum_core::standard;

    let span = Span::new(0, 0);
    let parts = [
        standard::cap_screw("M8x20", span).expect("M8x20"),
        standard::hex_nut("M8", span).expect("M8 nut"),
        standard::ball_bearing("608", span).expect("608"),
    ];
    for part in &parts {
        let mut backend = StubBackend::new();
        let h = lower_standard_part(part, &mut backend)
            .unwrap_or_else(|e| panic!("{} envelope must lower: {e}", part.designation));
        // The envelope produced at least one backend node and a valid root handle.
        assert!(
            backend.node(h).is_some(),
            "{} envelope root handle is valid",
            part.designation
        );
        assert!(!backend.nodes().is_empty());
    }
}

#[test]
fn standard_part_dimension_field_reads_a_norm_dimension() {
    // `part.<dimension>` reads a cited norm dimension off a standard part. The
    // bolted_plate example uses `screw.nominal` to drive its hole; assert the read
    // resolves to the M8 nominal (8mm) and an unknown name is a localized error.
    let ok = r#"
        fn main() { emit f(); }
        fn f() -> StandardPart {
            let s = cap_screw(M8, 20);
            let _d: Length = s.head_diameter;
            return s;
        }
    "#;
    let r = compile(ok);
    assert!(
        r.accepted(),
        "reading a known dimension compiles: {:?}",
        error_messages(&r)
    );

    let bad = r#"
        fn main() { emit f(); }
        fn f() -> StandardPart {
            let s = cap_screw(M8, 20);
            let _d: Length = s.no_such_dimension;
            return s;
        }
    "#;
    let r = compile(bad);
    assert!(!r.accepted(), "an unknown dimension name must be rejected");
    assert!(
        error_messages(&r)
            .iter()
            .any(|m| m.contains("no dimension `no_such_dimension`")),
        "expected an unknown-dimension error, got: {:?}",
        error_messages(&r)
    );
}

#[test]
fn small_metric_sizes_compile_from_source_tokens() {
    // M2 and M2.5 cap screws / nuts are reachable from source; M2.5 is spelled
    // `M2_5` (one identifier token) and canonicalizes to the `M2.5` designation.
    let src = r#"
        fn main() { emit f(); }
        fn f() -> StandardPart {
            let a = cap_screw(M2, 6);
            let n = hex_nut(M2_5);
            let _k: Length = n.thickness;
            return cap_screw(M2_5, 10);
        }
    "#;
    let r = compile(src);
    assert!(r.accepted(), "M2 / M2_5 compile: {:?}", error_messages(&r));
    let d = r.design.expect("an IR");
    let desig: Vec<&str> = d
        .standard_parts
        .iter()
        .map(|p| p.designation.as_str())
        .collect();
    assert_eq!(desig, vec!["M2x6", "M2.5", "M2.5x10"]);
}

#[test]
fn unknown_norm_designation_is_a_localized_error_not_a_panic() {
    // An out-of-table designation is rejected with a localized diagnostic pointing
    // at the builder call — never a panic, never a fabricated part.
    let src = r#"
        fn main() { emit f(); }
        fn f() -> StandardPart {
            return cap_screw(M7, 20);
        }
    "#;
    let r = compile(src);
    assert!(!r.accepted(), "M7 is not in the modeled subset");
    let err = first_error(&r).expect("a hard error");
    assert!(
        err.message.contains("M7") && err.message.contains("ISO 4762"),
        "expected an unknown-size error citing the norm, got: {:?}",
        err.message
    );
    let text = span_text(src, err);
    assert!(
        text.contains("cap_screw"),
        "the error must localize to the builder call, got span text: {text:?}"
    );
}

#[test]
fn deeply_nested_input_is_bounded_not_a_hang() {
    // A pathologically deep expression must be rejected by the fuel budget (or
    // accepted), but must never hang or overflow the stack. This guards the
    // untrusted-AI sandbox property end to end.
    let mut deep = String::from("fn f() -> Count { return 1");
    for _ in 0..5000 {
        deep.push_str(" + 1");
    }
    deep.push_str("; }");

    // Must terminate and return a result; we do not care about the verdict, only
    // that the call completes without panicking or looping.
    let r = compile(&deep);
    let _ = r.accepted();
}

#[test]
fn for_over_huge_range_is_budget_error_not_hang() {
    // A `for` over a range far larger than the fuel budget must compile to a clean
    // budget error (E0300), never a real hang. This is the end-to-end CI guard for
    // the termination guarantee: each iteration spends fuel FIRST, so the loop runs
    // at most ~fuel times then aborts.
    let src = r#"
        fn loopy() -> Solid {
            let axis: Axis = datum_z();
            for i in 0..2000000 {
            }
            return cylinder(2.0mm, 1.0mm, axis);
        }
        fn main() { process fdm; emit loopy(); }
    "#;
    let r = compile(src);
    assert!(
        r.has_errors(),
        "a 2M-iteration loop must exhaust the budget"
    );
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0300")),
        "expected the budget error E0300, got: {:?}",
        r.diagnostics
    );
}

// ---------------------------------------------------------------------------
// 9. Gear guard rejection paths (E0404, E0421) — fire at geometry lowering
// ---------------------------------------------------------------------------

#[test]
fn spur_gear_with_zero_module_is_rejected_e0404() {
    // E0404 fires in `lower()` as in `compile()`: a zero-module gear records a
    // Gear IR node fine but the lowering pass rejects it before calling gear_prism.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            return spur_gear(0.0mm, 17, 20deg, 6.0mm);
        }
    "#;
    let r = compile(src);
    // compile() accepts the program (the guard fires later in lower())
    let design = match r.design {
        Some(d) => d,
        None => return, // if compile itself rejected it, the guard is stricter than expected — also fine
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject a zero-module gear");
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0404") || d.message.contains("positive")),
        "expected E0404 or 'positive' message, got: {:?}",
        diags
    );
}

#[test]
fn spur_gear_with_zero_tooth_count_is_rejected_e0404() {
    // E0404 fires in `lower()` for a zero-tooth gear.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            return spur_gear(2.0mm, 0, 20deg, 6.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject a zero-tooth gear");
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0404")
            || d.message.contains("tooth")
            || d.message.contains("positive")),
        "expected E0404 or teeth/positive message, got: {:?}",
        diags
    );
}

#[test]
fn helical_gear_with_steep_helix_angle_is_rejected_e0421() {
    // E0421 fires in `lower()` when helix angle > 45°.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            return helical_gear(2.0mm, 17, 20deg, 6.0mm, 60deg);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject helix angle > 45°");
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0421")
            || d.message.contains("helix")
            || d.message.contains("45")),
        "expected E0421 or helix/45 message, got: {:?}",
        diags
    );
}

#[test]
fn box_with_zero_extent_is_rejected_e0422() {
    // E0422 fires in `lower()` as in `compile()`: a zero-extent box type-checks and
    // records a Box IR node fine, but the lowering pass rejects the degenerate
    // (zero-volume) solid before calling the backend — mirroring the gear
    // positivity guards (E0404).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            return box(10.0mm, 0.0mm, 5.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return, // a stricter compile-time rejection is also acceptable
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject a zero-extent box");
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0422") || d.message.contains("positive")),
        "expected E0422 or 'positive' message, got: {:?}",
        diags
    );
}

#[test]
fn cone_frustum_typechecks_and_lowers_through_the_stub() {
    // A well-formed `cone(base_diameter, top_diameter, height, axis)` type-checks
    // (three Lengths + an Axis -> Solid) AND lowers cleanly through the
    // dependency-free StubBackend (datum-core builds + tests with NO OCCT) — the
    // positivity guard accepts a proper frustum (base Ø != top Ø, both positive).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit c(); }
        fn c() -> Solid {
            let axis: Axis = datum_z();
            return cone(4.0mm, 8.0mm, 3.0mm, axis);
        }
    "#;
    let r = compile(src);
    assert!(
        r.accepted(),
        "a well-formed cone must type-check, got: {:?}",
        error_messages(&r)
    );
    let design = r.design.expect("cone program produced IR");
    let mut backend = StubBackend::new();
    assert!(
        lower(&design, &mut backend).is_ok(),
        "a proper frustum must lower through the stub"
    );
}

#[test]
fn cone_point_tip_is_accepted_through_the_stub() {
    // Exactly ONE zero diameter is a VALID true cone (a point-tipped cone, e.g. a
    // countersink tip) — the E0469 guard must NOT reject it.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit c(); }
        fn c() -> Solid {
            let axis: Axis = datum_z();
            return cone(8.0mm, 0.0mm, 4.0mm, axis);
        }
    "#;
    let r = compile(src);
    let design = r.design.expect("point-tip cone produces IR");
    let mut backend = StubBackend::new();
    assert!(
        lower(&design, &mut backend).is_ok(),
        "a point-tipped cone (one zero diameter) must be accepted"
    );
}

#[test]
fn cone_with_equal_diameters_is_rejected_e0469() {
    // E0469 fires in `lower()` as in `compile()`: a cone with EQUAL base and top
    // diameters is just a cylinder, so the lowering pass rejects it (so authors
    // reach for `cylinder`), mirroring the box (E0422) positivity guard.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let axis: Axis = datum_z();
            return cone(5.0mm, 5.0mm, 3.0mm, axis);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return, // a stricter compile-time rejection is also acceptable
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject an equal-diameter cone (it is a cylinder)"
    );
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0469") || d.message.contains("cylinder")),
        "expected E0469 or a 'cylinder' message, got: {:?}",
        diags
    );
}

#[test]
fn cone_with_zero_height_is_rejected_e0469() {
    // The same E0469 guard rejects a non-positive height (a zero-volume disc).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let axis: Axis = datum_z();
            return cone(4.0mm, 8.0mm, 0.0mm, axis);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject a zero-height cone");
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0469") || d.message.contains("positive")),
        "expected E0469 or a 'positive' message, got: {:?}",
        diags
    );
}

#[test]
fn cone_with_both_diameters_zero_is_rejected_e0469() {
    // A DISTINCT E0469 branch from the equal-diameter case: base AND top both zero is
    // a line, not a solid. The point-tip cone (one end zero) is legal, so this guards
    // only the both-zero degeneracy.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let axis: Axis = datum_z();
            return cone(0.0mm, 0.0mm, 3.0mm, axis);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return, // a stricter compile-time rejection is also acceptable
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject a both-zero-diameter cone (it is a line)"
    );
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0469")),
        "expected E0469, got: {:?}",
        diags
    );
}

// Value: protects=the static check and the lowering reject a primitive no kernel can build
// alike: the same code, message and call span, for each primitive and each of its rules;
// fails_when=a rule is held by only one of the two (`datum check` said OK to a cylinder of
// negative height, and the build failed without a code); why_new=no test asked both phases
// for one answer; seam=the stub backend; no_claim=the operators (`fillet`, `extrude`, the
// patterns), whose sizes only the build judges
#[test]
fn a_degenerate_primitive_is_rejected_alike_by_check_and_lowering() {
    use datum_core::geom::{lower, StubBackend};
    for (call, code) in [
        ("cylinder(10mm, -5mm, z)", "E0422"),
        ("cylinder(0mm, 5mm, z)", "E0422"),
        ("bore_hole(cylinder(20mm, 5mm, z), -3mm, z)", "E0422"),
        ("bore_hole(cylinder(20mm, 5mm, z), 0mm, z)", "E0422"),
        ("box(10mm, -5mm, 3mm)", "E0422"),
        ("cone(10mm, 5mm, -3mm, z)", "E0469"),
        ("cone(-10mm, 5mm, 3mm, z)", "E0469"),
        ("cone(5mm, 5mm, 3mm, z)", "E0469"),
        ("revolve(-3mm, 2mm, 360deg, z)", "E0427"),
        ("revolve(3mm, 2mm, 400deg, z)", "E0428"),
        ("spur_gear(-2mm, 17, 20deg, 6mm)", "E0404"),
        ("helical_gear(2mm, 17, 20deg, 6mm, 60deg)", "E0421"),
    ] {
        let src = format!("fn main() {{ process fdm; let z = datum_z(); emit {call}; }}");
        let r = compile(&src);
        let errors: Vec<_> = r
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .collect();
        assert_eq!(errors.len(), 1, "{call}: {:?}", r.diagnostics);
        assert_eq!(errors[0].code.as_deref(), Some(code), "{call}");
        assert_eq!(
            &src[errors[0].span.start..errors[0].span.end],
            call,
            "the whole call is marked"
        );
        let design = r.design.as_ref().expect("the IR is kept");
        let built = lower(design, &mut StubBackend::new()).expect_err(call);
        assert_eq!(built, vec![errors[0].clone()], "{call}");
    }
}

// Value: protects=`check` judges the primitives a deliverable is BUILT from, each call once: a
// rib computed and then left out may be degenerate, as the build never makes it, and a list of
// bad cylinders is one error; fails_when=the check reads every shape of the design (a design
// that builds is rejected) or reports a call per copy; why_new=the rule is new in `check`;
// seam=none; no_claim=-
#[test]
fn only_the_primitives_of_a_deliverable_are_judged_and_each_call_once() {
    let unused = compile(
        "fn main() { process fdm; emit plate(8mm); }\n\
         fn plate(w: Length) -> Solid {\n\
             let rib = box(w - 10mm, 2mm, 2mm);\n\
             if w > 10mm { return fuse(box(w, w, 2mm), rib); }\n\
             return box(w, w, 2mm);\n\
         }",
    );
    assert!(unused.accepted(), "{:?}", unused.diagnostics);
    let many = compile(
        "fn main() { process fdm; emit union(..[cylinder(-4mm, 5mm, datum_z()) for i in 0..5]); }",
    );
    assert_eq!(
        error_messages(&many),
        ["a cylinder's diameter and height must both be positive"]
    );
}

#[test]
fn box_with_negative_extent_is_rejected_e0422() {
    // The same positivity guard rejects a negative extent (an inverted solid).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            return box(10.0mm, 8.0mm, -3.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject a negative-extent box");
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0422") || d.message.contains("positive")),
        "expected E0422 or 'positive' message, got: {:?}",
        diags
    );
}

#[test]
fn shell_with_zero_thickness_is_rejected_e0437() {
    // E0437 fires in `lower()`, not `compile()`: a zero-thickness shell type-checks
    // and records a Shell IR node fine, but the lowering pass rejects the degenerate
    // wall before calling the backend — mirroring the box positivity guard (E0422).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return shell(block, block.face_top, 0.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject a zero-thickness shell"
    );
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0437")),
        "expected E0437, got: {:?}",
        diags
    );
}

#[test]
fn shell_opening_all_faces_is_rejected_e0438() {
    // Opening the universal `all` set leaves no closed wall to hollow against — E0438
    // at lowering, never a silent degenerate shell.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return shell(block, block.face_all, 2.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject opening all faces");
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0438")),
        "expected E0438, got: {:?}",
        diags
    );
}

#[test]
fn shell_face_tag_on_a_non_box_is_rejected_e0434() {
    // A `.face_top` on a cylinder names no face under the §3 rule → E0434, never a
    // silent empty open set (a zero-match tag is always a localized error).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let cyl = cylinder(34.0mm, 20.0mm, datum_z());
            return shell(cyl, cyl.face_top, 2.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject a zero-match face tag");
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0434")),
        "expected E0434, got: {:?}",
        diags
    );
}

#[test]
fn fillet_with_zero_radius_is_rejected_e0429() {
    // E0429 fires in `lower()`, not `compile()`: a zero-radius fillet type-checks
    // and records a Fillet IR node fine, but the lowering pass rejects the
    // degenerate round before calling the backend — mirroring the box positivity
    // guard (E0422).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return fillet(block, 0.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return, // a stricter compile-time rejection is also acceptable
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject a zero-radius fillet");
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0429") || d.message.contains("positive")),
        "expected E0429 or 'positive' message, got: {:?}",
        diags
    );
}

#[test]
fn fillet_with_negative_radius_is_rejected_e0429() {
    // The same positivity guard rejects a negative radius.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return fillet(block, -2.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject a negative-radius fillet"
    );
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0429") || d.message.contains("positive")),
        "expected E0429 or 'positive' message, got: {:?}",
        diags
    );
}

#[test]
fn chamfer_with_zero_distance_is_rejected_e0432() {
    // E0432 fires in `lower()`, not `compile()`: a zero-distance chamfer type-checks
    // and records a Chamfer IR node fine, but the lowering pass rejects the
    // degenerate bevel before calling the backend — mirroring the fillet positivity
    // guard (E0429).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return chamfer(block, 0.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return, // a stricter compile-time rejection is also acceptable
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject a zero-distance chamfer"
    );
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0432") || d.message.contains("positive")),
        "expected E0432 or 'positive' message, got: {:?}",
        diags
    );
}

#[test]
fn chamfer_with_negative_distance_is_rejected_e0432() {
    // The same positivity guard rejects a negative distance.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return chamfer(block, -2.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject a negative-distance chamfer"
    );
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0432") || d.message.contains("positive")),
        "expected E0432 or 'positive' message, got: {:?}",
        diags
    );
}

// ---- Rigid-body transforms: move / rotate -----------------------------------

#[test]
fn move_and_rotate_compile_and_lower_cleanly() {
    // `move` and `rotate` are Solid -> Solid rigid motions (like fillet/chamfer):
    // they type-check, record a Translate/Rotate IR node, and lower on the stub
    // backend to a valid handle. They chain and compose with booleans.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block   = box(20.0mm, 20.0mm, 20.0mm);
            let turned  = rotate(block, 1, 0, 0, 90deg);
            let stacked = move(turned, 0mm, 0mm, 30.0mm);
            return union(block, stacked);
        }
    "#;
    let r = compile(src);
    assert!(
        first_error(&r).is_none(),
        "move/rotate must compile cleanly, got: {:?}",
        error_messages(&r)
    );
    let design = r.design.expect("a clean compile yields a design");
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_ok(),
        "move/rotate must lower on the stub backend, got: {:?}",
        result.err()
    );
}

#[test]
fn rotate_with_zero_axis_is_rejected_e0464() {
    // E0464 fires in `lower()`, not `compile()`: a zero direction `(0,0,0)` names no
    // rotation axis. It type-checks (three scalars + an angle) and records a Rotate
    // IR node, but the lowering pass rejects the degenerate axis before the backend —
    // mirroring the box positivity guard (E0422). Enforced in datum-core so EVERY
    // backend (the stub here, the OCCT kernel in prod) rejects it identically.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(20.0mm, 20.0mm, 20.0mm);
            return rotate(block, 0, 0, 0, 90deg);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return, // a stricter compile-time rejection is also acceptable
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject a zero rotation axis");
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0464") || d.message.contains("non-zero")),
        "expected E0464 or 'non-zero' message, got: {:?}",
        diags
    );
}

#[test]
fn bore_hole_on_a_non_z_rotated_blank_is_rejected_e0465() {
    // E0465 fires in `lower()`: a `bore_hole` drills along +Z and sizes its cutter
    // from the blank's axial height. A blank rotated OFF +Z (here 90° about +X) no
    // longer presents a readable Z-height, so the cutter cannot be sized to punch
    // through — formerly a SILENT 2mm shallow pocket (the wrong geometry). The
    // transform-aware reader now returns None and the lowerer rejects loudly.
    // Backend-independent (datum-core), so the stub here proves EVERY backend rejects
    // it identically — mirroring the E0464 zero-axis guard above.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let blank  = cylinder(20.0mm, 40.0mm, datum_z());
            let tilted = rotate(blank, 1, 0, 0, 90deg);
            return bore_hole(tilted, 8.0mm, datum_z());
        }
    "#;
    let r = compile(src);
    let design = r.design.expect("a clean compile yields a design");
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject boring a blank rotated off the +Z bore axis"
    );
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0465")),
        "expected E0465 (no readable axial height), got: {:?}",
        diags
    );
}

#[test]
fn bore_hole_on_an_xy_moved_blank_is_rejected_e0465() {
    // REGRESSION (round-2 CRITICAL #1): `bore_hole` drills a fixed `+Z` hole at the
    // origin. A pure-`+Z` move is fine (the cutter follows it), but an XY move takes the
    // blank OFF the bore axis (x=y=0) — `shape_z_interval` returns None and the lowerer
    // rejects loudly with E0465 rather than building an origin-anchored cutter that would
    // miss the blank (the former SILENT no-hole). Backend-independent (StubBackend).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let blank = cylinder(20.0mm, 40.0mm, datum_z());
            let moved = move(blank, 50.0mm, 0mm, 0mm);
            return bore_hole(moved, 8.0mm, datum_z());
        }
    "#;
    let r = compile(src);
    let design = r.design.expect("a clean compile yields a design");
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject boring a blank moved off the +Z bore axis"
    );
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0465")),
        "expected E0465 (blank off the bore axis), got: {:?}",
        diags
    );
}

#[test]
fn move_zero_delta_and_rotate_zero_angle_are_valid_identities() {
    // Unlike fillet/box, a rigid transform has NO positivity guard: a (0,0,0) move and
    // a 0deg rotation are legitimate identity motions and must lower cleanly.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(20.0mm, 20.0mm, 20.0mm);
            let a = move(block, 0mm, 0mm, 0mm);
            return rotate(a, 0, 0, 1, 0deg);
        }
    "#;
    let r = compile(src);
    assert!(
        first_error(&r).is_none(),
        "identity move/rotate must compile, got: {:?}",
        error_messages(&r)
    );
    let design = r.design.expect("a clean compile yields a design");
    let mut backend = StubBackend::new();
    assert!(
        lower(&design, &mut backend).is_ok(),
        "identity move/rotate must lower cleanly"
    );
}

#[test]
fn move_requires_length_deltas_not_bare_numbers() {
    // `move`'s deltas are Lengths (like `box`): a bare `5` is a Count, a dimension
    // mismatch the type checker rejects — you must write `5mm`.
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(20.0mm, 20.0mm, 20.0mm);
            return move(block, 5, 0mm, 0mm);
        }
    "#;
    let r = compile(src);
    assert!(
        first_error(&r).is_some(),
        "move with a bare-number delta must be a type error"
    );
}

#[test]
fn rotate_requires_an_angle_not_a_bare_number() {
    // `rotate`'s last argument is an Angle: a bare `90` is a Count, rejected — you must
    // write `90deg`/`1.57rad`. (The axis components, by contrast, are bare scalars.)
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(20.0mm, 20.0mm, 20.0mm);
            return rotate(block, 1, 0, 0, 90);
        }
    "#;
    let r = compile(src);
    assert!(
        first_error(&r).is_some(),
        "rotate with a bare-number angle must be a type error"
    );
}

#[test]
fn pitch_diameter_sees_through_a_moved_cylinder() {
    // A rigid `move`/`rotate` is volume- and shape-preserving, so the intrinsic
    // (pitch) diameter a solid presents is unchanged through it — `pitch_diameter`
    // follows `inputs[0]` like it does through a fillet/bore_hole.
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let shaft = cylinder(12.0mm, 40.0mm, datum_z());
            return move(shaft, 5.0mm, 0mm, 0mm);
        }
    "#;
    let r = compile(src);
    let design = r.design.expect("a clean compile yields a design");
    // The emitted solid is the last shape recorded (the `move`); walk it for the Ø.
    let moved = ShapeId(design.shapes.len() - 1);
    assert!(
        matches!(design.shapes[moved.0].kind, ShapeKind::Translate { .. }),
        "the last shape should be the Translate node"
    );
    let pd = pitch_diameter(&design, moved).expect("a moved cylinder still presents its Ø");
    assert!(
        (pd.value - 12.0).abs() < 1e-9,
        "expected the cylinder's 12mm Ø through the move, got {}",
        pd.value
    );
}

// ---- Selective fillet/chamfer + edge tags (Pillar 2 Phase 2) ----------------

#[test]
fn fillet_edges_compiles_and_lowers_a_selective_fillet() {
    // The selective fillet of a box's vertical edges compiles, type-checks, and
    // lowers to a FilletEdges node — the full front-to-IR path through the example's
    // shape.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return fillet_edges(block.edge_vertical, 4.0mm);
        }
    "#;
    let r = compile(src);
    assert!(
        r.accepted(),
        "selective fillet must compile: {:?}",
        r.diagnostics
    );
    let design = r.design.expect("a design");
    let mut backend = StubBackend::new();
    lower(&design, &mut backend).expect("the selective fillet lowers");
}

#[test]
fn fillet_edges_with_unknown_tag_is_rejected_e0434() {
    // A `.edge_diagonal` tag is not in the box catalog → a zero-match → E0434 at
    // lowering, never a silent empty edge set.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return fillet_edges(block.edge_diagonal, 3.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject an unknown edge tag");
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0434")),
        "expected E0434, got: {:?}",
        diags
    );
}

#[test]
fn fillet_edges_with_zero_radius_is_rejected_e0435() {
    // A zero radius rounds nothing: degenerate → E0435 at lowering (the selective
    // analogue of E0429).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return fillet_edges(block.edge_vertical, 0.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject a zero-radius selective fillet"
    );
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0435") || d.message.contains("positive")),
        "expected E0435 or 'positive' message, got: {:?}",
        diags
    );
}

#[test]
fn chamfer_edges_with_negative_distance_is_rejected_e0435() {
    // A negative distance bevels nothing: degenerate → E0435 at lowering.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return chamfer_edges(block.edge_top, -1.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject a negative-distance selective chamfer"
    );
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0435") || d.message.contains("positive")),
        "expected E0435 or 'positive' message, got: {:?}",
        diags
    );
}

#[test]
fn edge_between_naming_one_edge_compiles_and_lowers() {
    // `edge_between(face_top, face_xmin)` names exactly one edge → fillet_edges over it
    // compiles and lowers.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            let e = edge_between(block.face_top, block.face_xmin);
            return fillet_edges(e, 3.0mm);
        }
    "#;
    let r = compile(src);
    assert!(
        r.accepted(),
        "edge_between fillet must compile: {:?}",
        r.diagnostics
    );
    let design = r.design.expect("a design");
    let mut backend = StubBackend::new();
    lower(&design, &mut backend).expect("the edge_between fillet lowers");
}

#[test]
fn edge_between_of_opposite_faces_is_rejected_e0444() {
    // top + bottom are OPPOSITE faces — they share no edge → E0444 at lowering
    // (ambiguous/empty), never a silent empty pick.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            let e = edge_between(block.face_top, block.face_bottom);
            return fillet_edges(e, 3.0mm);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject an opposite-faces edge_between"
    );
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0444")),
        "expected E0444, got: {:?}",
        diags
    );
}

#[test]
fn edge_between_on_different_solids_is_rejected_e0444() {
    // The two faces of edge_between must be on the SAME solid — faces of two different
    // boxes are rejected (E0444) at evaluation.
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let a = box(50.0mm, 30.0mm, 20.0mm);
            let b = box(10.0mm, 10.0mm, 10.0mm);
            let e = edge_between(a.face_top, b.face_xmin);
            return fillet_edges(e, 2.0mm);
        }
    "#;
    let r = compile(src);
    // The mismatch is caught at evaluation (a fatal E0444), so the design is rejected.
    assert!(
        !r.accepted(),
        "edge_between across two solids must be rejected"
    );
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0444")),
        "expected E0444, got: {:?}",
        r.diagnostics
    );
}

#[test]
fn extrude_with_zero_height_is_rejected_e0441() {
    // E0441 fires in `lower()`, not `compile()`: a zero-height extrude type-checks and
    // records an Extrude IR node fine, but the lowering pass rejects the degenerate
    // prism before calling the backend — mirroring the box positivity guard (E0422).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            return extrude(rect_profile(40.0mm, 20.0mm), 0.0mm, datum_z());
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return, // a stricter compile-time rejection is also acceptable
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject a zero-height extrude");
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0441") || d.message.contains("positive")),
        "expected E0441 or 'positive' message, got: {:?}",
        diags
    );
}

#[test]
fn extrude_of_a_degenerate_rect_profile_is_rejected_e0439() {
    // A zero-width rectangle has no area: degenerate. The profile discretization (in
    // `lower()`) rejects it with E0439, mirroring the box positivity guard (E0422).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            return extrude(rect_profile(0.0mm, 20.0mm), 25.0mm, datum_z());
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject a degenerate rect_profile"
    );
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0439")),
        "expected E0439, got: {:?}",
        diags
    );
}

#[test]
fn extrude_of_a_two_sided_regular_profile_is_rejected_e0439() {
    // A polygon needs at least 3 sides; `regular_profile(2, …)` is rejected with E0439
    // (a polygon is a triangle or more) at lowering.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            return extrude(regular_profile(2, 12.0mm), 25.0mm, datum_z());
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject a 2-sided regular_profile"
    );
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0439")),
        "expected E0439, got: {:?}",
        diags
    );
}

#[test]
fn circle_profile_with_an_angle_is_a_dimension_error() {
    // A `circle_profile(20deg)` (Angle where a Length is wanted) is the SAME static
    // dimension error an author already gets for `box(20deg, …)` — caught at compile,
    // never the runtime E0439.
    let src = r#"
        fn main() { process fdm; emit extrude(circle_profile(20deg), 10.0mm, datum_z()); }
    "#;
    let r = compile(src);
    assert!(
        !r.accepted(),
        "an Angle in circle_profile's diameter slot must be a compile error"
    );
}

#[test]
fn revolve_with_zero_height_is_rejected_e0427() {
    // E0427 fires in `lower()` as in `compile()`: a zero-height revolve type-checks
    // and records a Revolve IR node fine, but the lowering pass rejects the
    // degenerate (zero-area) section before calling the backend — mirroring the box
    // positivity guard (E0422).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let axis: Axis = datum_z();
            return revolve(20.0mm, 0.0mm, 360deg, axis);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return, // a stricter compile-time rejection is also acceptable
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject a zero-height revolve");
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0427") || d.message.contains("positive")),
        "expected E0427 or 'positive' message, got: {:?}",
        diags
    );
}

#[test]
fn revolve_with_negative_width_is_rejected_e0427() {
    // The same positivity guard rejects a negative width (an inverted section).
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let axis: Axis = datum_z();
            return revolve(-5.0mm, 6.0mm, 360deg, axis);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject a negative-width revolve"
    );
    let diags = result.unwrap_err();
    assert!(
        diags
            .iter()
            .any(|d| d.code.as_deref() == Some("E0427") || d.message.contains("positive")),
        "expected E0427 or 'positive' message, got: {:?}",
        diags
    );
}

#[test]
fn revolve_with_zero_angle_is_rejected_e0428() {
    // A zero (or negative) revolve angle sweeps nothing — rejected at the kernel
    // boundary with E0428, mirroring the box (E0422) / revolve-section (E0427)
    // positivity guards.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let axis: Axis = datum_z();
            return revolve(20.0mm, 6.0mm, 0deg, axis);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(result.is_err(), "lower() must reject a zero-angle revolve");
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0428")),
        "expected E0428, got: {:?}",
        diags
    );
}

#[test]
fn revolve_with_angle_over_two_pi_is_rejected_e0428() {
    // Beyond a full turn the revolved section would self-overlap into a
    // non-manifold solid; an angle greater than 2π is rejected with E0428.
    use datum_core::geom::{lower, StubBackend};
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Solid {
            let axis: Axis = datum_z();
            return revolve(20.0mm, 6.0mm, 540deg, axis);
        }
    "#;
    let r = compile(src);
    let design = match r.design {
        Some(d) => d,
        None => return,
    };
    let mut backend = StubBackend::new();
    let result = lower(&design, &mut backend);
    assert!(
        result.is_err(),
        "lower() must reject a revolve angle over 2π"
    );
    let diags = result.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0428")),
        "expected E0428, got: {:?}",
        diags
    );
}

// ---------------------------------------------------------------------------
// 10. Empty assembly() is rejected (E0313)
// ---------------------------------------------------------------------------

#[test]
fn empty_assembly_call_is_rejected_e0313() {
    // `assembly()` with zero arguments has no members to position — E0313.
    let src = r#"
        fn main() { process fdm; emit f(); }
        fn f() -> Part {
            return assembly();
        }
    "#;
    let r = compile(src);
    assert!(!r.accepted(), "assembly() with no args must be rejected");
    assert!(
        error_messages(&r)
            .iter()
            .any(|m| m.contains("E0313") || m.contains("argument") || m.contains("member")),
        "expected E0313 or argument-count error, got: {:?}",
        error_messages(&r)
    );
}

// ---------------------------------------------------------------------------
// 11. E0331 boundary: zero center distance is also rejected
// ---------------------------------------------------------------------------

#[test]
fn zero_center_distance_override_is_rejected_e0331() {
    // connect(a, b, distance) requires a POSITIVE (> 0) length; 0.0mm is also
    // rejected by the `<= 0.0` guard, not just negative values.
    let src = r#"
        struct GearMesh { module: Length, pa: Angle, teeth: Count }
        fn g(module: Length, teeth: Count) -> Solid {
            let p: Length = module * teeth;
            let ax = datum_z();
            let blank = cylinder(p, 6.0mm, ax);
            provide(blank.axis, GearMesh { module: module, pa: 20deg, teeth: teeth });
            return blank;
        }
        fn main() {
            let g1 = g(2.0mm, 17);
            let g2 = g(2.0mm, 31);
            connect(mesh(g1), mesh(g2), 0.0mm);
        }
    "#;
    let r = compile(src);
    assert!(!r.accepted(), "zero center distance must be rejected");
    assert!(
        error_messages(&r)
            .iter()
            .any(|m| m.contains("E0331") || m.contains("positive") || m.contains("distance")),
        "expected E0331 or a positive-distance error, got: {:?}",
        error_messages(&r)
    );
}

// ---------------------------------------------------------------------------
// 12. LANGUAGE DEPTH (Feature 4): the stdlib-in-datum proof — loops + lists +
//     spread write real stdlib. The two new examples compile, type-check, emit
//     a deliverable, and lower to the SAME flat IR as the hand-unrolled form.
// ---------------------------------------------------------------------------

/// The pitch centre distances between CONSECUTIVE gear shapes of a compiled design,
/// in build order. Filters the `Gear` shapes (each gear is built `spur_gear` then
/// bored), so this returns one distance per adjacent gear pair — the derived geometry
/// the assembly solver places the chain at.
fn consecutive_gear_center_distances(design: &datum_core::ir::Design) -> Vec<f64> {
    let gears: Vec<ShapeId> = design
        .shapes
        .iter()
        .filter(|s| matches!(s.kind, ShapeKind::Gear { .. }))
        .map(|s| s.id)
        .collect();
    gears
        .windows(2)
        .map(|w| {
            datum_core::geom_stub::center_distance(design, w[0], w[1])
                .expect("center distance is derivable from the parametric IR")
                .value
        })
        .collect()
}

#[test]
fn bolt_circle_compiles_and_emits() {
    // The looped bolt-circle helper compiles end to end, type-checks, and emits
    // exactly one deliverable — proving a `for` loop over a count drives real stdlib
    // emission (one drilled hole + one bolted connector per iteration).
    let r = compile_example("bolt_circle.datum");
    assert!(
        r.accepted(),
        "bolt_circle must compile, got errors: {:?}",
        error_messages(&r)
    );
    assert_eq!(
        r.emits.len(),
        1,
        "bolt_circle emits exactly one deliverable"
    );
    assert_eq!(r.part_name(), Some("bolt_circle"));
}

#[test]
fn bolt_circle_connector_count_scales_with_holes() {
    // The byte-identical-IR claim for the LOOP: N iterations push N bolted
    // connectors, so a 4-hole circle has strictly fewer connectors than a 6-hole one
    // — the loop emits the same flat IR as the hand-unrolled equivalent. We drive the
    // count via the `holes` override on `main`'s emitted call.
    use datum_core::ir::Quantity;
    use std::collections::BTreeMap;

    let src = example("bolt_circle.datum");
    let count_connectors = |holes: i64| -> usize {
        let mut ov: BTreeMap<String, Quantity> = BTreeMap::new();
        ov.insert("holes".to_string(), Quantity::count(holes as f64));
        let r = datum_core::compile_with_overrides(&src, &ov);
        assert!(
            r.accepted(),
            "bolt_circle(holes: {holes}) must compile, got: {:?}",
            error_messages(&r)
        );
        r.design.expect("bolt_circle lowers to IR").connectors.len()
    };

    let c4 = count_connectors(4);
    let c6 = count_connectors(6);
    assert_eq!(c4, 4, "4 holes => 4 bolted connectors (one per iteration)");
    assert_eq!(c6, 6, "6 holes => 6 bolted connectors (one per iteration)");
    assert!(
        c6 > c4,
        "the connector count must scale with the screw count, got {c4} vs {c6}"
    );
}

#[test]
fn bayonet_mount_example_composes_two_parts_via_one_bayonet() {
    // The shipped hackathon test case: a socket (a bored tube slotted with `cut`) and a
    // plug (a shaft with `circular_pattern` lugs), joined by ONE `bayonet(...)`. It must
    // compose clean (static — no kernel), emit a single 2-member assembly, and carry
    // exactly one connector whose kind is `Bayonet` with the authored 30° lock angle.
    use datum_core::ir::ConnectorKind;

    let r = compile_example("bayonet_mount.datum");
    assert!(
        r.accepted(),
        "bayonet_mount.datum must compose clean, got errors: {:?}",
        error_messages(&r)
    );
    assert_eq!(
        r.emits.len(),
        1,
        "bayonet_mount emits exactly one deliverable"
    );
    assert_eq!(r.part_name(), Some("bayonet_mount"));

    let design = r.design.expect("bayonet_mount lowers to IR");
    assert_eq!(
        design.connectors.len(),
        1,
        "the plug is located by exactly one bayonet connector"
    );
    match design.connectors[0].kind {
        ConnectorKind::Bayonet { lock_angle } => assert!(
            (lock_angle - std::f64::consts::FRAC_PI_6).abs() < 1e-9,
            "the lock angle is the authored 30° (π/6 rad), got {lock_angle}"
        ),
        ref other => panic!("the joint must be a bayonet, got {other:?}"),
    }
}

#[test]
fn gear_chain_compiles_and_emits() {
    // The list + loop + spread gear chain compiles, type-checks, and emits one Part.
    let r = compile_example("gear_chain.datum");
    assert!(
        r.accepted(),
        "gear_chain must compile, got errors: {:?}",
        error_messages(&r)
    );
    assert_eq!(
        r.emits.len(),
        1,
        "gear_chain emits exactly one Part deliverable"
    );
    assert_eq!(r.part_name(), Some("gear_chain"));
}

#[test]
fn gear_chain_matches_hand_unrolled_gear_train() {
    // THE byte-identical-IR proof for lists + spread: the list-driven `gear_chain`
    // (a `[Solid]` meshed in a loop and spread into `assembly(..gears)`) lowers to the
    // SAME flat IR as the hand-unrolled `gear_train` — the same number of connectors
    // (2) and the same derived centre distances at each joint.
    let chain = compile_example("gear_chain.datum");
    let train = compile_example("gear_train.datum");
    assert!(
        chain.accepted(),
        "gear_chain must compile, got: {:?}",
        error_messages(&chain)
    );
    assert!(
        train.accepted(),
        "gear_train must compile, got: {:?}",
        error_messages(&train)
    );

    let dchain = chain.design.expect("gear_chain IR");
    let dtrain = train.design.expect("gear_train IR");

    // Same number of mesh connectors (2 joints in a 3-gear idler chain).
    assert_eq!(
        dchain.connectors.len(),
        dtrain.connectors.len(),
        "the looped chain must emit the SAME connector count as the unrolled train"
    );
    assert_eq!(
        dchain.connectors.len(),
        2,
        "a 3-gear chain has exactly 2 mesh joints"
    );

    // Same derived centre distances at each consecutive joint, byte-for-byte.
    let cds_chain = consecutive_gear_center_distances(&dchain);
    let cds_train = consecutive_gear_center_distances(&dtrain);
    assert_eq!(
        cds_chain.len(),
        cds_train.len(),
        "the same number of gear pairs must be placed"
    );
    for (a, b) in cds_chain.iter().zip(&cds_train) {
        assert!(
            (a - b).abs() < 1e-9,
            "the looped chain must derive the SAME centre distance as the unrolled \
             train: {a} vs {b}"
        );
    }
}

// ---------------------------------------------------------------------------
// DFM (buildability pillar): process-aware min-wall manufacturability checks
// ---------------------------------------------------------------------------

/// The shipped OK example PASSES — a 3mm wall clears fdm's 1.2mm threshold, so
/// the part is accepted with no DFM error.
#[test]
fn dfm_min_wall_ok_example_is_accepted() {
    let r = compile_example("dfm_min_wall_ok.datum");
    assert!(
        r.accepted(),
        "dfm_min_wall_ok must compile (3mm wall clears fdm's 1.2mm), got: {:?}",
        error_messages(&r)
    );
    // No E0500 in the diagnostics.
    assert!(
        !r.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0500")),
        "the ok example must not raise any min-wall violation"
    );
}

/// The shipped BAD example is REJECTED by the min-wall DFM rule with E0500,
/// localized to the `bore_hole(...)` call.
#[test]
fn bad_dfm_min_wall_example_is_rejected_with_e0500() {
    let src = example("bad_dfm_min_wall.datum");
    let r = compile(&src);

    assert!(!r.accepted(), "a 1mm wall on fdm (1.2mm) must be rejected");

    let dfm_err = r
        .diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some("E0500"))
        .expect("an E0500 min-wall violation");
    assert_eq!(dfm_err.severity, Severity::Error);
    // The message names the measured wall, the process, and the threshold.
    assert!(
        dfm_err.message.contains("1mm")
            && dfm_err.message.contains("fdm")
            && dfm_err.message.contains("1.2mm"),
        "E0500 message should name the wall/process/threshold, got: {}",
        dfm_err.message
    );
    // It localizes to the `bore_hole(...)` call.
    let text = span_text(&src, dfm_err);
    assert!(
        text.contains("bore_hole"),
        "the min-wall error must point at the bore_hole call, got span text: {text:?}"
    );
}

/// The DFM rule fires ONLY when a process is declared: every shipped example that
/// names no process (or whose bored shapes are gear blanks / non-cylinders) is
/// untouched. Concretely, no PRE-EXISTING example regresses to an E0500.
#[test]
fn no_existing_example_regresses_to_a_min_wall_violation() {
    // Every shipped single-file example EXCEPT the intentionally-bad new one.
    let names = [
        "ball_bearing.datum",
        "blocked_screw.datum",
        "bolt_circle.datum",
        "bolted_plate.datum",
        "box_plate.datum",
        "bushing.datum",
        "cap_screw.datum",
        "chamfer_box.datum",
        "circular_pattern.datum",
        "colliding_gears.datum",
        "dfm_min_wall_ok.datum",
        "fillet_box.datum",
        "gear_chain.datum",
        "gear_train.datum",
        "helical_gear.datum",
        "indeterminate_obligation.datum",
        "interference_demo.datum",
        "linear_pattern.datum",
        "loose_bracket.datum",
        "optimize_clearance.datum",
        "optimize_material.datum",
        "per_part_process.datum",
        "revolve_disc.datum",
        "spaced_gears.datum",
        "sub_assembly.datum",
    ];
    for name in names {
        let r = compile(&example(name));
        assert!(
            !r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0500")),
            "{name} must not raise a min-wall (E0500) violation — DFM regressed it"
        );
    }
    // Module-directory examples too (compiled through the module-aware path).
    for dir in ["gear_pair", "drivetrain", "gearbox", "bolted_assembly"] {
        let r = compile_example(dir);
        assert!(
            !r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0500")),
            "module example {dir} must not raise a min-wall (E0500) violation"
        );
    }
}

// ---------------------------------------------------------------------------
// Pillar 5 Phase 1: import_geometry — an immutable foreign-solid reference
// ---------------------------------------------------------------------------

#[cfg(test)]
mod import_geometry {
    use super::*;
    use datum_core::geom::{lower, StubBackend, StubNode};
    use datum_core::ir::{AssetFormat, Design, ImportedAsset, ShapeKind};
    use datum_core::span::Span;

    /// A throwaway temp directory under the OS temp dir, cleaned on drop, used to
    /// stage a module file whose `import_geometry` path escapes the project root
    /// (the E0389 sandbox test). The module file lives here; only the ASSET path is
    /// what the sandbox bounds.
    struct TempDir {
        path: std::path::PathBuf,
    }
    impl TempDir {
        fn new(tag: &str) -> Self {
            let mut path = std::env::temp_dir();
            let nonce = format!(
                "datum_import_test_{tag}_{}_{}",
                std::process::id(),
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .unwrap()
                    .as_nanos()
            );
            path.push(nonce);
            std::fs::create_dir_all(&path).expect("create temp dir");
            TempDir { path }
        }
        fn write(&self, name: &str, contents: &str) -> std::path::PathBuf {
            let p = self.path.join(name);
            if let Some(parent) = p.parent() {
                std::fs::create_dir_all(parent).expect("create parent");
            }
            std::fs::write(&p, contents).expect("write file");
            p
        }
    }
    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.path);
        }
    }

    // (i) parse + typeck: import_geometry binds a Solid; the name is usable.
    #[test]
    fn import_geometry_binds_a_solid_usable_as_a_solid() {
        // The bound name is a Solid: `emit cube;` and a `Solid`-typed let both
        // type-check. A bad use (treating it as a number) is a type error.
        let r = compile(
            r#"
            import_geometry cube "vendor/part.step";
            fn main() {
                process fdm;
                let s: Solid = cube;
                emit s;
            }
            "#,
        );
        assert!(
            r.accepted(),
            "import_geometry must bind a Solid usable as a Solid, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn import_geometry_name_is_not_a_number() {
        // The imported name is a Solid, NOT a scalar: using it where a Length is
        // wanted is a dimension/type error (no special-casing — same-IR).
        let r = compile(
            r#"
            import_geometry cube "vendor/part.step";
            fn main() {
                process fdm;
                let bad: Length = cube;
                emit cube;
            }
            "#,
        );
        assert!(
            !r.accepted(),
            "binding the imported Solid to a Length must be rejected"
        );
    }

    // (i) the E0389 sandbox rejects an asset path that escapes the project root.
    #[test]
    fn import_geometry_path_escaping_the_root_is_e0389() {
        // A `../../..`-style climb out of the project tree is rejected by the SAME
        // E0389 sandbox `import` uses — never loaded, never read.
        let dir = TempDir::new("escape");
        let entry = dir.write(
            "main.datum",
            "import_geometry secret \"../../../../../../etc/passwd\";\n\
             fn main() { process fdm; emit secret; }\n",
        );
        let r = compile_path(&entry);
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0389")),
            "an asset path escaping the project root must be E0389, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn import_geometry_absolute_path_is_e0389() {
        // An absolute asset path is never project-relative: rejected with E0389.
        let dir = TempDir::new("abs");
        let entry = dir.write(
            "main.datum",
            "import_geometry secret \"/etc/passwd\";\n\
             fn main() { process fdm; emit secret; }\n",
        );
        let r = compile_path(&entry);
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0389")),
            "an absolute asset path must be E0389, got: {:?}",
            error_messages(&r)
        );
    }

    // (iv) an unsupported extension is E0447 (caught in eval, no file read).
    #[test]
    fn import_geometry_unsupported_extension_is_e0447() {
        let r = compile(
            r#"
            import_geometry data "vendor/notes.txt";
            fn main() { process fdm; emit data; }
            "#,
        );
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0447")),
            "a `.txt` asset must be E0447, got: {:?}",
            error_messages(&r)
        );
    }

    // (ii) the CRITICAL no-I/O property: `check` (compile to Check) reads NO asset.
    // The committed fixture exists, but even pointing at a MISSING in-tree asset,
    // `compile` (static) accepts — only `lower` (build) would read it.
    #[test]
    fn check_reads_no_asset_even_when_missing() {
        // A missing-but-in-tree asset still type-checks (the evaluator records the
        // path on a leaf and stops — it never reads the file). The shipped example
        // points at a real fixture; here we use a string compile to assert the
        // STATIC pipeline never touches the filesystem for the asset.
        let r = compile(
            r#"
            import_geometry cube "vendor/this_asset_does_not_exist.step";
            fn main() { process fdm; emit cube; }
            "#,
        );
        assert!(
            r.accepted(),
            "static check must NOT read the asset (a missing asset still checks), got: {:?}",
            error_messages(&r)
        );
        // The leaf IR node exists with NO solid inputs (an immutable leaf, like Box).
        let design = r.design.as_ref().expect("IR");
        let imported: Vec<_> = design
            .shapes
            .iter()
            .filter(|s| matches!(s.kind, ShapeKind::ImportedSolid { .. }))
            .collect();
        assert_eq!(imported.len(), 1, "exactly one ImportedSolid leaf");
        assert!(
            imported[0].inputs.is_empty(),
            "an ImportedSolid is a LEAF — no solid inputs"
        );
        assert_eq!(design.imported_assets.len(), 1, "one asset descriptor");
        assert_eq!(design.imported_assets[0].format, AssetFormat::Step);
        assert!(
            design.imported_assets[0].content_hash.is_none(),
            "the content hash is None pre-build (eval does NO I/O)"
        );
    }

    // `import_assembly` seeds ONE OPAQUE `ImportedAssembly` leaf (assembly-motion inference
    // M0) with arity UNKNOWN at eval time — the evaluator does NO I/O, so `check` accepts a
    // missing-but-in-tree asset and never reads it. The member count is separated only at
    // lower time.
    #[test]
    fn import_assembly_seeds_one_opaque_leaf_no_io() {
        let r = compile(
            r#"
            import_assembly asm "vendor/this_assembly_does_not_exist.step";
            fn main() { process fdm; emit asm; }
            "#,
        );
        assert!(
            r.accepted(),
            "static check must NOT read the asset (a missing asset still checks), got: {:?}",
            error_messages(&r)
        );
        let design = r.design.as_ref().expect("IR");
        let imported: Vec<_> = design
            .shapes
            .iter()
            .filter(|s| matches!(s.kind, ShapeKind::ImportedAssembly { .. }))
            .collect();
        assert_eq!(imported.len(), 1, "exactly one ImportedAssembly leaf");
        assert!(
            imported[0].inputs.is_empty(),
            "an ImportedAssembly is an OPAQUE LEAF — no solid inputs (arity unknown in eval)"
        );
        assert_eq!(design.imported_assets.len(), 1, "one asset descriptor");
        assert_eq!(design.imported_assets[0].format, AssetFormat::Step);
    }

    // Lower-time E-codes reuse the SAME build-time read gate as `import_geometry`: an
    // `ImportedAssembly` leaf whose asset path is MISSING fails to LOWER with E0445 (through
    // the StubBackend, no OCCT).
    #[test]
    fn lowering_a_missing_assembly_asset_is_e0445() {
        let mut design = Design::default();
        let asset = design.add_imported_asset(ImportedAsset {
            path: "/this/path/does/not/exist/assembly.step".to_string(),
            format: AssetFormat::Step,
            content_hash: None,
            root: None,
            span: Span::new(0, 0),
        });
        design.add_shape(
            ShapeKind::ImportedAssembly { asset },
            Span::new(0, 0),
            Vec::new(),
        );
        let mut backend = StubBackend::new();
        let err = lower(&design, &mut backend).expect_err("a missing asset must not lower");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0445")),
            "a missing assembly asset must be E0445 at lower, got: {err:?}"
        );
    }

    // The committed example compiles through the module-aware path (sandbox OK).
    #[test]
    fn import_demo_example_compiles() {
        let r = compile_example("import_demo.datum");
        assert!(
            r.accepted(),
            "the import_demo example must compile, got: {:?}",
            error_messages(&r)
        );
    }

    // (iii)/(iv) lower-time E-codes through the StubBackend (no OCCT). A design with
    // an ImportedSolid leaf whose asset path is MISSING fails to LOWER with E0445.
    #[test]
    fn lowering_a_missing_asset_is_e0445() {
        let mut design = Design::default();
        let asset = design.add_imported_asset(ImportedAsset {
            path: "/this/path/does/not/exist/part.step".to_string(),
            format: AssetFormat::Step,
            content_hash: None,
            root: None,
            span: Span::new(0, 0),
        });
        design.add_shape(
            ShapeKind::ImportedSolid { asset },
            Span::new(0, 0),
            Vec::new(),
        );
        let mut backend = StubBackend::new();
        let err = lower(&design, &mut backend).expect_err("a missing asset must not lower");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0445")),
            "a missing asset must be E0445 at lower, got: {err:?}"
        );
    }

    // SECURITY (E0458, TOCTOU sandbox escape). The asset path is sandbox-validated at
    // module-LOAD time, but the file is only READ at BUILD time (the no-I/O-in-eval
    // rule). Between the two, a MISSING in-tree intermediate directory that PASSED the
    // load-time check can be replaced by a SYMLINK pointing OUTSIDE the project root, so
    // the build-time read would follow it out of the sandbox. We simulate exactly that
    // post-check filesystem state — an `<root>/main/vendor` symlink to an out-of-tree
    // dir holding the real `secret.step` — on a descriptor carrying the load-time root,
    // and assert the lowerer RE-CANONICALIZES the now-existing file and REFUSES it with
    // E0458 (it is `is_file()` through the symlink, so the old `is_file()`-only check
    // would have read it). Gated `#[cfg(unix)]` like the loader's symlink tests, since
    // it needs `std::os::unix::fs::symlink`.
    #[cfg(unix)]
    #[test]
    fn lowering_an_asset_swapped_to_an_out_of_tree_symlink_is_e0458() {
        let t = TempDir::new("toctou");
        // The project root the asset must stay inside. Canonicalize it so it matches
        // the symlink-resolved form the real loader records (a temp dir may live under
        // a symlinked `/var`->`/private/var` on macOS).
        std::fs::create_dir_all(t.path.join("project")).expect("create project root");
        let root = std::fs::canonicalize(t.path.join("project")).expect("canonicalize root");
        let module_dir = root.join("main");
        std::fs::create_dir_all(&module_dir).expect("create module dir");

        // A real directory OUTSIDE the root, holding the secret target file.
        std::fs::create_dir_all(t.path.join("outside_secret")).expect("create outside dir");
        let outside = std::fs::canonicalize(t.path.join("outside_secret")).expect("canon outside");
        std::fs::write(outside.join("secret.step"), b"ISO-10303-21; out-of-tree")
            .expect("write secret");

        // The POST-CHECK swap: `vendor` (a then-missing in-tree intermediate dir at
        // load time) is now a symlink to the out-of-tree directory.
        let link = module_dir.join("vendor");
        std::os::unix::fs::symlink(&outside, &link).expect("create symlink");

        // The descriptor as the rooted loader recorded it: a canonical-looking in-tree
        // path (`<root>/main/vendor/secret.step`) plus the load-time project root. The
        // file IS reachable (is_file() true) THROUGH the swapped symlink.
        let asset_path = module_dir.join("vendor").join("secret.step");
        assert!(
            asset_path.is_file(),
            "the asset is reachable through the symlink"
        );
        // The real (symlink-resolved) target must indeed be outside the project root —
        // exactly the escape the lowerer's E0458 re-check must catch before reading.
        let real = std::fs::canonicalize(&asset_path).expect("canon real");
        assert!(
            !real.starts_with(&root),
            "the real target must be outside the project root, got: {real:?}"
        );

        let mut design = Design::default();
        let asset = design.add_imported_asset(ImportedAsset {
            path: asset_path.to_string_lossy().into_owned(),
            format: AssetFormat::Step,
            content_hash: None,
            root: Some(root.to_string_lossy().into_owned()),
            span: Span::new(0, 0),
        });
        design.add_shape(
            ShapeKind::ImportedSolid { asset },
            Span::new(0, 0),
            Vec::new(),
        );
        let mut backend = StubBackend::new();
        let err = lower(&design, &mut backend)
            .expect_err("a symlink-swapped out-of-tree asset must NOT lower");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0458")),
            "a TOCTOU symlink swap out of the project root must be E0458 at lower, got: {err:?}"
        );
    }

    // Positive control for the E0458 guard: a GENUINELY in-tree asset (a real file
    // inside the recorded project root) still lowers — the build-time re-check must not
    // over-reject the normal case.
    #[cfg(unix)]
    #[test]
    fn lowering_a_genuinely_in_tree_asset_still_lowers_under_the_e0458_guard() {
        let t = TempDir::new("intree");
        std::fs::create_dir_all(t.path.join("project")).expect("create project root");
        let root = std::fs::canonicalize(t.path.join("project")).expect("canonicalize root");
        let module_dir = root.join("main");
        std::fs::create_dir_all(module_dir.join("vendor")).expect("create vendor dir");
        let asset_path = module_dir.join("vendor").join("part.step");
        std::fs::write(&asset_path, b"ISO-10303-21; in-tree").expect("write in-tree asset");

        let mut design = Design::default();
        let asset = design.add_imported_asset(ImportedAsset {
            path: asset_path.to_string_lossy().into_owned(),
            format: AssetFormat::Step,
            content_hash: None,
            root: Some(root.to_string_lossy().into_owned()),
            span: Span::new(0, 0),
        });
        design.add_shape(
            ShapeKind::ImportedSolid { asset },
            Span::new(0, 0),
            Vec::new(),
        );
        let mut backend = StubBackend::new();
        let h = lower(&design, &mut backend)
            .expect("a genuinely in-tree asset must lower under the E0458 guard");
        assert!(
            matches!(backend.node(h), Some(StubNode::Imported { .. })),
            "the in-tree asset lowers to a recorded Imported node"
        );
    }

    // The committed fixture lowers through the stub: it records an Imported node and
    // synthesizes a deterministic content hash (no OCCT needed).
    #[test]
    fn lowering_the_fixture_records_an_imported_node_with_a_hash() {
        let fixture = format!(
            "{}/../../examples/vendor/cube.step",
            env!("CARGO_MANIFEST_DIR")
        );
        let mut design = Design::default();
        let asset = design.add_imported_asset(ImportedAsset {
            path: fixture,
            format: AssetFormat::Step,
            content_hash: None,
            root: None,
            span: Span::new(0, 0),
        });
        let root = design.add_shape(
            ShapeKind::ImportedSolid { asset },
            Span::new(0, 0),
            Vec::new(),
        );
        let _ = root;
        let mut backend = StubBackend::new();
        let h = lower(&design, &mut backend).expect("the fixture lowers through the stub");
        match backend.node(h) {
            Some(StubNode::Imported { hash, .. }) => {
                assert!(
                    !hash.is_empty(),
                    "the stub synthesizes a non-empty content hash"
                );
            }
            other => panic!("the imported root must be an Imported node, got {other:?}"),
        }
    }

    // (v) DETERMINISM: the synthesized content hash is identical across two lowers of
    // the SAME asset (the deterministic content-addressing rule §4.2 — never a
    // randomly-seeded hasher).
    #[test]
    fn content_hash_is_deterministic_across_two_lowers() {
        // Use the committed fixture's absolute path so the lower-time `is_file()`
        // guard passes and the stub reaches the hash synthesis (the stub computes a
        // DETERMINISTIC hash from the path bytes — no file read — so two lowers of
        // the same asset yield the same hash).
        let fixture = format!(
            "{}/../../examples/vendor/cube.step",
            env!("CARGO_MANIFEST_DIR")
        );
        let make_design = || {
            let mut design = Design::default();
            let asset = design.add_imported_asset(ImportedAsset {
                path: fixture.clone(),
                format: AssetFormat::Step,
                content_hash: None,
                root: None,
                span: Span::new(0, 0),
            });
            design.add_shape(
                ShapeKind::ImportedSolid { asset },
                Span::new(0, 0),
                Vec::new(),
            );
            design
        };
        let hash_of = || {
            let design = make_design();
            let mut backend = StubBackend::new();
            let h = lower(&design, &mut backend).expect("lowers");
            match backend.node(h) {
                Some(StubNode::Imported { hash, .. }) => hash.clone(),
                other => panic!("expected an Imported node, got {other:?}"),
            }
        };
        let a = hash_of();
        let b = hash_of();
        assert_eq!(a, b, "the content hash must be deterministic across reads");
        assert_eq!(a.len(), 16, "FNV-1a 64-bit renders as 16 hex chars");
    }
}

// ---------------------------------------------------------------------------
// Pillar 5 Phase 2: the imported solid as a first-class BOOLEAN + CONNECT operand
// ---------------------------------------------------------------------------
//
// An `import_geometry` solid is immutable, but it is a FULL first-class `Solid`: a
// `union`/`bore_hole` operand (the foreign part stays untouched; the boolean RESULT is
// ours and is freely editable), and a connector endpoint that flows through the
// assembly solver. The ONE illegal move is editing the bought part's construction
// history in place — a tagged `shell`/selective fillet over a bare imported base is
// E0449, never a generic zero-match. These tests prove all four without OCCT (the
// StubBackend lowers + the committed `vendor/cube.step` fixture stands in for the
// foreign B-rep).
#[cfg(test)]
mod import_geometry_phase2 {
    use super::*;
    use datum_core::geom::{lower, StubBackend, StubNode};
    use datum_core::ir::{
        AssetFormat, Design, ImportedAsset, Quantity, ShapeKind, SubShapeKind, SubShapeRef,
    };
    use datum_core::span::Span;

    /// The committed in-tree fixture (a 20mm cube exported by the STEP writer). The
    /// lower-time `is_file()` guard requires a real path, so success-path tests point
    /// the asset at it; E0449 fires BEFORE any read, so the illegal-edit tests can use
    /// any path.
    fn fixture_path() -> String {
        format!(
            "{}/../../examples/vendor/cube.step",
            env!("CARGO_MANIFEST_DIR")
        )
    }

    /// Build a design with a single `ImportedSolid` leaf over the given asset path and
    /// return `(design, leaf_id)` so a test can hang a boolean / editor / connector off
    /// it. The path is read only at lower time (and only on the success paths).
    fn design_with_imported(path: String) -> (Design, datum_core::ir::ShapeId) {
        let mut design = Design::default();
        let asset = design.add_imported_asset(ImportedAsset {
            path,
            format: AssetFormat::Step,
            content_hash: None,
            root: None,
            span: Span::new(0, 0),
        });
        let leaf = design.add_shape(
            ShapeKind::ImportedSolid { asset },
            Span::new(0, 0),
            Vec::new(),
        );
        (design, leaf)
    }

    // (2.1) BOOLEAN: union(box, imported) lowers to a COMPOUND of its placed operands
    // (the foreign solid is an ordinary operand; no special-casing). `union` GROUPS its
    // members WITHOUT welding — they stay SEPARABLE (many bodies, exported as many
    // solids), which multi-body deliverables need. To weld overlapping solids into one
    // cuttable body use `fuse`, not `union`.
    #[test]
    fn union_of_a_box_and_an_imported_solid_lowers() {
        let (mut design, imported) = design_with_imported(fixture_path());
        let blank = datum_core::geom_stub::box3(
            &mut design,
            Quantity::mm(40.0),
            Quantity::mm(40.0),
            Quantity::mm(12.0),
            Span::new(0, 0),
        );
        let _root = datum_core::geom_stub::union(&mut design, &[blank, imported], Span::new(0, 0));
        let mut backend = StubBackend::new();
        let root = lower(&design, &mut backend).expect("union(box, imported) must lower");
        assert!(
            matches!(backend.node(root), Some(StubNode::Compound { .. })),
            "union lowers to a compound of its separable operands (not a boolean fuse), got {:?}",
            backend.node(root)
        );
    }

    // (2.1) BOOLEAN: bore_hole DIRECTLY into an imported B-rep is E0465 — an imported
    // solid carries no IR-readable axial height, so the through-cutter cannot be sized.
    // This was formerly a SILENT 2mm shallow pocket (the wrong geometry the
    // transform-aware reader closes); a real through-bore of a bought part needs the
    // blank to be a cylinder/box/gear, or to first `cut`/`union` it into a derived
    // solid whose height the IR knows.
    #[test]
    fn bore_hole_directly_into_an_imported_solid_is_e0465() {
        let (mut design, imported) = design_with_imported(fixture_path());
        let axis = design.add_shape(ShapeKind::Axis, Span::new(0, 0), Vec::new());
        // bore_hole's IR carries the blank + axis as inputs (the geom_stub builder).
        let _root = datum_core::geom_stub::bore_hole(
            &mut design,
            imported,
            Quantity::mm(8.0),
            axis,
            Span::new(0, 0),
        );
        let mut backend = StubBackend::new();
        let diags = lower(&design, &mut backend)
            .expect_err("boring a heightless imported B-rep must be rejected");
        assert!(
            diags.iter().any(|d| d.code.as_deref() == Some("E0465")),
            "boring an imported B-rep directly must be E0465, got: {diags:?}"
        );
    }

    // (2.1) BOOLEAN: bore_hole into a union that CONTAINS an imported B-rep is E0465 — a
    // union has no IR-knowable `+Z` through-extent (the fused foreign cube's true Z is
    // unknown to the IR), so the through-cutter cannot be sized to punch through it. This
    // was formerly a SILENT BLIND POCKET (the union read its first operand's height and
    // ignored the deeper fused solid). The correct pattern is to bore the heightable
    // plate BEFORE the union (see `examples/import_boolean.datum`).
    #[test]
    fn bore_hole_into_a_union_containing_an_import_is_e0465() {
        let (mut design, imported) = design_with_imported(fixture_path());
        let blank = datum_core::geom_stub::box3(
            &mut design,
            Quantity::mm(40.0),
            Quantity::mm(40.0),
            Quantity::mm(12.0),
            Span::new(0, 0),
        );
        let fused = datum_core::geom_stub::union(&mut design, &[blank, imported], Span::new(0, 0));
        let axis = design.add_shape(ShapeKind::Axis, Span::new(0, 0), Vec::new());
        let _root = datum_core::geom_stub::bore_hole(
            &mut design,
            fused,
            Quantity::mm(6.0),
            axis,
            Span::new(0, 0),
        );
        let mut backend = StubBackend::new();
        let diags = lower(&design, &mut backend)
            .expect_err("boring a union with no IR-knowable through-extent must be rejected");
        assert!(
            diags.iter().any(|d| d.code.as_deref() == Some("E0465")),
            "boring a union(box, import) must be E0465 (unknowable through-extent), got: {diags:?}"
        );
    }

    // (2.2) E0449: shelling a bought part in place is the illegal in-place edit — even
    // the universal `all` tag (you cannot hollow a foreign part's history). Fires BEFORE
    // the asset is read, so a nonexistent path still yields E0449 (not E0445).
    #[test]
    fn shell_of_a_bare_imported_solid_is_e0449() {
        let (mut design, imported) =
            design_with_imported("/no/such/asset/should/be/read.step".to_string());
        let open = vec![SubShapeRef {
            shape: imported,
            kind: SubShapeKind::Face,
            tag: "top".to_string(),
        }];
        let _root = datum_core::geom_stub::shell(
            &mut design,
            imported,
            open,
            Quantity::mm(2.0),
            Span::new(0, 0),
        );
        let mut backend = StubBackend::new();
        let err = lower(&design, &mut backend).expect_err("shelling a bought part must fail");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0449")),
            "a tagged shell of an imported solid must be E0449 (not E0445/E0434), got: {err:?}"
        );
    }

    // (2.2) E0449: a SELECTIVE fillet referencing a NAMED edge tag the bought part never
    // built is the illegal in-place edit — never the generic zero-match E0434.
    #[test]
    fn selective_fillet_of_a_named_imported_edge_is_e0449() {
        let (mut design, imported) =
            design_with_imported("/no/such/asset/should/be/read.step".to_string());
        let edges = SubShapeRef {
            shape: imported,
            kind: SubShapeKind::Edge,
            tag: "top".to_string(),
        };
        let _root = datum_core::geom_stub::fillet_edges(
            &mut design,
            imported,
            edges,
            Quantity::mm(2.0),
            Span::new(0, 0),
        );
        let mut backend = StubBackend::new();
        let err = lower(&design, &mut backend).expect_err("a named-tag fillet must fail");
        let codes: Vec<_> = err.iter().filter_map(|d| d.code.as_deref()).collect();
        assert!(
            codes.contains(&"E0449"),
            "a named-tag selective fillet of an imported solid must be E0449, got: {codes:?}"
        );
        assert!(
            !codes.contains(&"E0434"),
            "E0449 must REPLACE the generic zero-match E0434 for an imported base: {codes:?}"
        );
    }

    // (2.2) ALLOWED: the universal `edge_all` rounds the WHOLE foreign body — no
    // construction history needed — so it lowers (routes to the all-edges fillet). This
    // is the explicit "all-edges fillet/chamfer via edge_all is fine" carve-out.
    #[test]
    fn all_edges_fillet_of_an_imported_solid_lowers() {
        let (mut design, imported) = design_with_imported(fixture_path());
        let edges = SubShapeRef {
            shape: imported,
            kind: SubShapeKind::Edge,
            tag: "all".to_string(),
        };
        let _root = datum_core::geom_stub::fillet_edges(
            &mut design,
            imported,
            edges,
            Quantity::mm(1.0),
            Span::new(0, 0),
        );
        let mut backend = StubBackend::new();
        let root = lower(&design, &mut backend).expect("edge_all fillet of imported must lower");
        assert!(
            matches!(backend.node(root), Some(StubNode::Fillet { .. })),
            "edge_all over an imported base routes to the all-edges fillet, got {:?}",
            backend.node(root)
        );
    }

    // The two shipped Phase-2 examples compile through the module-aware (sandboxed) path.
    #[test]
    fn import_boolean_example_compiles() {
        let r = compile_example("import_boolean.datum");
        assert!(
            r.accepted(),
            "import_boolean.datum must compile, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn import_move_rotate_example_compiles() {
        // The rigid-transform showcase: `rotate`/`move` re-frame the imported cube
        // before it is unioned onto a base plate.
        let r = compile_example("import_move_rotate.datum");
        assert!(
            r.accepted(),
            "import_move_rotate.datum must compile, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn import_connect_example_compiles_and_places_via_a_connector() {
        let r = compile_example("import_connect.datum");
        assert!(
            r.accepted(),
            "import_connect.datum must compile, got: {:?}",
            error_messages(&r)
        );
        // The imported solid flows through the assembly solver: the design records an
        // assembly part joined by exactly the one connector that places the foreign pin.
        let design = r.design.expect("import_connect compiles to IR");
        assert_eq!(
            design.connectors.len(),
            1,
            "the imported solid is placed by exactly one connector"
        );
        assert!(
            design
                .shapes
                .iter()
                .any(|s| matches!(s.kind, ShapeKind::ImportedSolid { .. })),
            "the placed assembly contains the imported solid as a node"
        );
    }
}

// ---------------------------------------------------------------------------
// Pillar 5 Phase 3: insertion_bevel + pocket_to_fit + VERIFIED fit
// ---------------------------------------------------------------------------
//
// The headline use case: design packaging AGAINST a bought part. `pocket_to_fit` sizes a
// pocket from the part's MEASURED mate Ø + a fit band; `insertion_bevel` ramps the mouth;
// both AUTO-EMIT the clearance/interference obligations that VERIFY the fit against the
// real B-rep. These tests run kernel-free (the StubBackend's deterministic placeholder
// `measure_mate` exercises the lowering math + the E-code negatives without OCCT); the
// real-kernel measurement + the verification exit codes are exercised in the CLI tests.
#[cfg(test)]
mod import_geometry_phase3 {
    use super::*;
    use datum_core::geom::{lower, StubBackend, StubNode};
    use datum_core::ir::{
        AssetFormat, Design, ImportedAsset, MateKind, Metric, Quantity, ShapeId, ShapeKind,
        SubShapeKind, SubShapeRef,
    };
    use datum_core::span::Span;

    fn fixture_path() -> String {
        format!(
            "{}/../../examples/vendor/plug.step",
            env!("CARGO_MANIFEST_DIR")
        )
    }

    fn span() -> Span {
        Span::new(0, 0)
    }

    /// A design with a `box` base + an `ImportedSolid` plug leaf, returning
    /// `(design, base_id, imported_id)`.
    fn design_with_base_and_plug(path: String) -> (Design, ShapeId, ShapeId) {
        let mut design = Design::default();
        let base = datum_core::geom_stub::box3(
            &mut design,
            Quantity::mm(60.0),
            Quantity::mm(40.0),
            Quantity::mm(25.0),
            span(),
        );
        let asset = design.add_imported_asset(ImportedAsset {
            path,
            format: AssetFormat::Step,
            content_hash: None,
            root: None,
            span: span(),
        });
        let plug = design.add_shape(ShapeKind::ImportedSolid { asset }, span(), Vec::new());
        (design, base, plug)
    }

    fn shaft(sym: &str) -> datum_core::ir::FitSymbol {
        datum_core::ir::FitSymbol::new(sym)
    }

    // pocket_to_fit lowers to a CUT (the pocket cutter), sized from the MEASURED mate Ø —
    // SAME-IR (no new kernel op), the way bore_hole lowers.
    #[test]
    fn pocket_to_fit_lowers_to_a_cut_sized_from_the_measured_mate() {
        let (mut design, base, plug) = design_with_base_and_plug(fixture_path());
        let _pocket = datum_core::geom_stub::pocket_to_fit(
            &mut design,
            base,
            plug,
            MateKind::Outer,
            shaft("g6"),
            span(),
        );
        let mut backend = StubBackend::new();
        let root = lower(&design, &mut backend).expect("pocket_to_fit must lower");
        assert!(
            matches!(backend.node(root), Some(StubNode::Cut { .. })),
            "pocket_to_fit lowers to a cut (a coaxial pocket), got {:?}",
            backend.node(root)
        );
    }

    // DETERMINISM: the SAME fixture measured twice yields the SAME resolved mate Ø, so the
    // pocket cutter diameter is identical across two lowers (the §3 canonical rule, never
    // OCCT order). The stub derives the Ø deterministically from the content hash.
    #[test]
    fn pocket_diameter_is_deterministic_across_two_lowers() {
        let cutter_d = || {
            let (mut design, base, plug) = design_with_base_and_plug(fixture_path());
            let _ = datum_core::geom_stub::pocket_to_fit(
                &mut design,
                base,
                plug,
                MateKind::Outer,
                shaft("g6"),
                span(),
            );
            let mut backend = StubBackend::new();
            let root = lower(&design, &mut backend).expect("lowers");
            // The cut's cutter (b) is a translated cylinder; walk to its diameter.
            let Some(StubNode::Cut { b, .. }) = backend.node(root) else {
                panic!("expected a cut");
            };
            let Some(StubNode::Translate { inner, .. }) = backend.node(*b) else {
                panic!("expected a translated cutter");
            };
            let Some(StubNode::Cylinder { diameter, .. }) = backend.node(*inner) else {
                panic!("expected a cylinder cutter");
            };
            *diameter
        };
        let a = cutter_d();
        let b = cutter_d();
        assert_eq!(
            a, b,
            "the same part must size the same pocket Ø across lowers"
        );
        assert!(a > 0.0, "the derived pocket Ø is positive");
    }

    // insertion_bevel lowers to a CHAMFER (SAME-IR — the existing chamfer op), reducing
    // material at the pocket mouth.
    #[test]
    fn insertion_bevel_lowers_to_a_chamfer_at_the_mouth() {
        let (mut design, base, plug) = design_with_base_and_plug(fixture_path());
        let pocket = datum_core::geom_stub::pocket_to_fit(
            &mut design,
            base,
            plug,
            MateKind::Outer,
            shaft("g6"),
            span(),
        );
        let mouth = SubShapeRef {
            shape: pocket,
            kind: SubShapeKind::Edge,
            tag: "top".to_string(),
        };
        let _bevel = datum_core::geom_stub::insertion_bevel(
            &mut design,
            pocket,
            plug,
            mouth,
            MateKind::Outer,
            Quantity::mm(0.15),
            Quantity::mm(3.0),
            shaft("g6"),
            span(),
        );
        let mut backend = StubBackend::new();
        let root = lower(&design, &mut backend).expect("insertion_bevel must lower");
        // The bevel lowers to the selective chamfer over the resolved mouth edge.
        assert!(
            matches!(backend.node(root), Some(StubNode::ChamferEdges { .. })),
            "insertion_bevel lowers to a (selective) chamfer, got {:?}",
            backend.node(root)
        );
    }

    // The auto-emitted obligations: pocket_to_fit / insertion_bevel each push the
    // interference + clearance obligations against the imported part (§3.4 — the fit is a
    // compiler gate). Driven through the full evaluator on a compiled source.
    #[test]
    fn pocket_to_fit_auto_emits_the_two_fit_obligations() {
        let src = r#"
            struct Seat { d: Length, fit: FitClass }
            import_geometry plug "examples/vendor/plug.step";
            fn main() {
                process fdm;
                let tray = box(60.0mm, 40.0mm, 25.0mm);
                let pocket = pocket_to_fit(tray, plug.mate_outer, g6);
                emit assembly(pocket);
            }
        "#;
        let r = compile_source_in_repo(src);
        let design = r.design.expect("compiles");
        // Two auto-emitted obligations: an interference gate + a clearance companion.
        assert_eq!(
            design.obligations.len(),
            2,
            "pocket_to_fit emits 2 obligations"
        );
        assert!(
            design.obligations.iter().any(|o| matches!(
                o.predicate.as_ref().map(|p| p.metric),
                Some(Metric::Interference)
            )),
            "an interference obligation is auto-emitted"
        );
        assert!(
            design.obligations.iter().any(|o| matches!(
                o.predicate.as_ref().map(|p| p.metric),
                Some(Metric::Clearance)
            )),
            "a clearance obligation is auto-emitted"
        );
    }

    // E0452: an INVALID fit class (a hole `H7` where a SHAFT is wanted — no defined
    // interference against the H7 datum hole) is a clean lowering E-code.
    #[test]
    fn invalid_fit_class_is_e0452() {
        let (mut design, base, plug) = design_with_base_and_plug(fixture_path());
        let _ = datum_core::geom_stub::pocket_to_fit(
            &mut design,
            base,
            plug,
            MateKind::Outer,
            shaft("H7"), // a second hole — no defined interference
            span(),
        );
        let mut backend = StubBackend::new();
        let err = lower(&design, &mut backend).expect_err("H7 (a hole) is an invalid pocket fit");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0452")),
            "an invalid fit class must be E0452, got: {err:?}"
        );
    }

    // E0450: a `.mate_*` on a NON-imported solid (a plain box has no mate feature) is a
    // clean lowering E-code — a mate is only defined on a foreign part.
    #[test]
    fn mate_on_a_non_imported_solid_is_e0450() {
        let mut design = Design::default();
        let base = datum_core::geom_stub::box3(
            &mut design,
            Quantity::mm(60.0),
            Quantity::mm(40.0),
            Quantity::mm(25.0),
            span(),
        );
        // Use the BOX itself as the "imported" operand — it is not an ImportedSolid.
        let _ = datum_core::geom_stub::pocket_to_fit(
            &mut design,
            base,
            base,
            MateKind::Outer,
            shaft("g6"),
            span(),
        );
        let mut backend = StubBackend::new();
        let err = lower(&design, &mut backend).expect_err("a mate on a non-imported solid fails");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0450")),
            "a mate on a non-imported solid must be E0450, got: {err:?}"
        );
    }

    // A `.mate_*` on a MOVED/ROTATED import must RESOLVE (no misleading E0450):
    // imported-solid identity is invariant under rigid motion, so `pocket_to_fit`
    // against a `move`d plug measures the mate on the transformed handle and lowers
    // to a cut — formerly the transform wrapper made `is_imported_solid` return false
    // and the design was wrongly rejected with E0450 ("not an imported solid").
    #[test]
    fn mate_on_a_moved_import_resolves_no_e0450() {
        let (mut design, base, plug) = design_with_base_and_plug(fixture_path());
        // Re-frame the bought part: move + rotate it before fitting a pocket to it.
        let rotated = datum_core::geom_stub::rotate_shape(
            &mut design,
            plug,
            Quantity::ratio(0.0),
            Quantity::ratio(0.0),
            Quantity::ratio(1.0),
            Quantity::rad(std::f64::consts::FRAC_PI_2),
            span(),
        );
        let moved = datum_core::geom_stub::translate_shape(
            &mut design,
            rotated,
            Quantity::mm(4.0),
            Quantity::mm(0.0),
            Quantity::mm(0.0),
            span(),
        );
        let _pocket = datum_core::geom_stub::pocket_to_fit(
            &mut design,
            base,
            moved,
            MateKind::Outer,
            shaft("g6"),
            span(),
        );
        let mut backend = StubBackend::new();
        let root = lower(&design, &mut backend)
            .expect("a pocket fit to a MOVED import must lower (no E0450)");
        assert!(
            matches!(backend.node(root), Some(StubNode::Cut { .. })),
            "pocket_to_fit against a moved import lowers to a cut, got {:?}",
            backend.node(root)
        );
    }

    // E0453: a non-positive lead-in (the bevel ramp spans nothing) is a clean E-code.
    #[test]
    fn non_positive_lead_in_is_e0453() {
        let (mut design, base, plug) = design_with_base_and_plug(fixture_path());
        let pocket = datum_core::geom_stub::pocket_to_fit(
            &mut design,
            base,
            plug,
            MateKind::Outer,
            shaft("g6"),
            span(),
        );
        let mouth = SubShapeRef {
            shape: pocket,
            kind: SubShapeKind::Edge,
            tag: "top".to_string(),
        };
        let _ = datum_core::geom_stub::insertion_bevel(
            &mut design,
            pocket,
            plug,
            mouth,
            MateKind::Outer,
            Quantity::mm(0.15),
            Quantity::mm(0.0), // non-positive lead-in
            shaft("g6"),
            span(),
        );
        let mut backend = StubBackend::new();
        let err = lower(&design, &mut backend).expect_err("a zero lead-in fails");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0453")),
            "a non-positive lead-in must be E0453, got: {err:?}"
        );
    }

    // E0454: a non-positive clearance opens no ramp — a clean E-code.
    #[test]
    fn non_positive_clearance_is_e0454() {
        let (mut design, base, plug) = design_with_base_and_plug(fixture_path());
        let pocket = datum_core::geom_stub::pocket_to_fit(
            &mut design,
            base,
            plug,
            MateKind::Outer,
            shaft("g6"),
            span(),
        );
        let mouth = SubShapeRef {
            shape: pocket,
            kind: SubShapeKind::Edge,
            tag: "top".to_string(),
        };
        let _ = datum_core::geom_stub::insertion_bevel(
            &mut design,
            pocket,
            plug,
            mouth,
            MateKind::Outer,
            Quantity::mm(0.0), // non-positive clearance
            Quantity::mm(3.0),
            shaft("g6"),
            span(),
        );
        let mut backend = StubBackend::new();
        let err = lower(&design, &mut backend).expect_err("a zero clearance fails");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0454")),
            "a non-positive clearance must be E0454, got: {err:?}"
        );
    }

    // E0454: a clearance >= the lead-in is too large to form a ramp (a step, not a chamfer).
    #[test]
    fn clearance_wider_than_lead_in_is_e0454() {
        let (mut design, base, plug) = design_with_base_and_plug(fixture_path());
        let pocket = datum_core::geom_stub::pocket_to_fit(
            &mut design,
            base,
            plug,
            MateKind::Outer,
            shaft("g6"),
            span(),
        );
        let mouth = SubShapeRef {
            shape: pocket,
            kind: SubShapeKind::Edge,
            tag: "top".to_string(),
        };
        let _ = datum_core::geom_stub::insertion_bevel(
            &mut design,
            pocket,
            plug,
            mouth,
            MateKind::Outer,
            Quantity::mm(4.0), // clearance > lead_in
            Quantity::mm(3.0),
            shaft("g6"),
            span(),
        );
        let mut backend = StubBackend::new();
        let err = lower(&design, &mut backend).expect_err("clearance wider than lead-in fails");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0454")),
            "a clearance >= the lead-in must be E0454, got: {err:?}"
        );
    }

    // E0456: a pocket as wide as the base footprint leaves no wall — a clean E-code. The
    // stub's deterministic mate Ø is in [8, 24)mm; a tiny base footprint forces the
    // pocket past the wall.
    #[test]
    fn pocket_wider_than_the_wall_is_e0456() {
        let mut design = Design::default();
        // A 4mm-square base: any plug pocket (≥ 8mm Ø) exceeds it.
        let base = datum_core::geom_stub::box3(
            &mut design,
            Quantity::mm(4.0),
            Quantity::mm(4.0),
            Quantity::mm(25.0),
            span(),
        );
        let asset = design.add_imported_asset(ImportedAsset {
            path: fixture_path(),
            format: AssetFormat::Step,
            content_hash: None,
            root: None,
            span: span(),
        });
        let plug = design.add_shape(ShapeKind::ImportedSolid { asset }, span(), Vec::new());
        let _ = datum_core::geom_stub::pocket_to_fit(
            &mut design,
            base,
            plug,
            MateKind::Outer,
            shaft("g6"),
            span(),
        );
        let mut backend = StubBackend::new();
        let err = lower(&design, &mut backend).expect_err("a pocket past the wall fails");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0456")),
            "a pocket wider than the base wall must be E0456, got: {err:?}"
        );
    }

    // The shipped packaging example compiles through the module-aware (sandboxed) path.
    #[test]
    fn packaging_tray_example_compiles() {
        let r = compile_example("packaging_tray.datum");
        assert!(
            r.accepted(),
            "packaging_tray.datum must compile, got: {:?}",
            error_messages(&r)
        );
        // It auto-emits the verifying obligations (a clearance + an interference gate per
        // builder): pocket_to_fit + insertion_bevel = 4 obligations.
        let design = r.design.expect("compiles to IR");
        assert_eq!(
            design.obligations.len(),
            4,
            "pocket_to_fit + insertion_bevel auto-emit 4 verifying obligations"
        );
    }
}

// ---------------------------------------------------------------------------
// `cut(base, tool)` — general boolean subtraction (M10 keystone). These tests run
// on the dependency-free StubBackend (no OCCT). The volume-based E0467 empty-result
// guard needs a REAL kernel to measure, so it lives in the OCCT-gated
// `datum-occt/tests/export.rs`; here we cover the front-end wiring: type-check
// acceptance, stub lowering to a `Cut` node, and determinism of the IR graph.
// ---------------------------------------------------------------------------
mod cut_builtin {
    use super::*;
    use datum_core::geom::{lower, StubBackend, StubNode};
    use datum_core::ir::ShapeKind;

    // POSITIVE (datum-check level): a `cut(box, box)` program type-checks and is
    // accepted (exit 0). The `(Solid, Solid)` signature is registered in typeck.
    #[test]
    fn cut_of_two_boxes_compiles() {
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let base = box(40.0mm, 40.0mm, 10.0mm);
                let tool = move(box(20.0mm, 12.0mm, 6.0mm), 10.0mm, 14.0mm, 4.0mm);
                return cut(base, tool);
            }
        "#;
        let r = compile(src);
        assert!(
            r.accepted(),
            "cut(box, box) must type-check and be accepted, got: {:?}",
            error_messages(&r)
        );
        // The IR records a single Cut node carrying [base, tool] as its inputs.
        let design = r.design.as_ref().expect("cut program produced IR");
        assert!(
            design
                .shapes
                .iter()
                .any(|s| matches!(s.kind, ShapeKind::Cut) && s.inputs.len() == 2),
            "the design must contain one Cut node over two operands"
        );
    }

    // STUB LOWERING: `cut` lowers to a `StubNode::Cut` over both operands (the same
    // BOP_Cut path `bore_hole`/`pocket_to_fit` already use). The stub's `volume()`
    // returns Err, so the empty-result/no-op guards are skipped — lowering succeeds.
    #[test]
    fn cut_lowers_to_a_cut_node_on_the_stub() {
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let base = box(40.0mm, 40.0mm, 40.0mm);
                let tool = move(box(20.0mm, 20.0mm, 30.0mm), 10.0mm, 10.0mm, 10.0mm);
                return cut(base, tool);
            }
        "#;
        let design = compile(src).design.expect("cut compiles to IR");
        let mut backend = StubBackend::new();
        let root = lower(&design, &mut backend).expect("cut must lower on the stub");
        assert!(
            matches!(backend.node(root), Some(StubNode::Cut { .. })),
            "cut lowers to a Cut node, got {:?}",
            backend.node(root)
        );
    }

    // DETERMINISM: the SAME source compiled TWICE produces an IDENTICAL IR shape
    // graph (the kind of every shape and its input edges, in order). Iteration is
    // over `Vec`, never `HashMap`, so the graph is reproducible.
    #[test]
    fn cut_produces_an_identical_ir_graph_across_two_compiles() {
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let base = box(40.0mm, 40.0mm, 10.0mm);
                let tool = move(cylinder(16.0mm, 10.0mm, datum_z()), 10.0mm, 10.0mm, 0.0mm);
                return cut(base, tool);
            }
        "#;
        let graph = || {
            let design = compile(src).design.expect("cut compiles to IR");
            design
                .shapes
                .iter()
                .map(|s| (format!("{:?}", s.kind), s.inputs.clone()))
                .collect::<Vec<_>>()
        };
        let a = graph();
        let b = graph();
        assert_eq!(
            a, b,
            "the same source must produce an identical IR shape graph (determinism)"
        );
        // Sanity: the graph actually contains the Cut keystone.
        assert!(
            a.iter()
                .any(|(kind, inputs)| kind == "Cut" && inputs.len() == 2),
            "the deterministic graph must contain the Cut node"
        );
    }
}

// ---------------------------------------------------------------------------
// Lane C — the hinge's DERIVED width chain resolves to the old literals (V17)
// ---------------------------------------------------------------------------

/// The rewritten `cabinet_hinge_mount` encodes its five width/countersink params as
/// backward-referencing DERIVED defaults. Evaluating the part with NO pins must
/// resolve each derived param to the value the old all-literal signature pinned —
/// within 1e-9 (`25.1mm + 0.4mm` is not bit-identical to the literal `25.5mm` in
/// f64). This pins the equivalence in CI and exercises the C2 default-scope fix.
#[test]
fn the_hinge_derived_defaults_resolve_to_the_old_literals() {
    use datum_core::eval::evaluate_for_configure;
    use std::collections::BTreeMap;

    let src = example("cabinet_hinge_mount.datum");
    let program = datum_core::parser::parse_source(&src).program;
    let cfg = evaluate_for_configure(&program, "cabinet_hinge_mount", &BTreeMap::new());
    assert!(
        cfg.diagnostics
            .iter()
            .all(|d| d.severity != Severity::Error),
        "the hinge must evaluate cleanly in configure mode: {:?}",
        cfg.diagnostics
    );

    let got = |name: &str| -> f64 {
        cfg.resolved_args
            .get(name)
            .unwrap_or_else(|| panic!("resolved_args is missing `{name}`: {:?}", cfg.resolved_args))
            .value
    };
    // (name, expected mm) — the derived chain against its old literal values.
    for (name, want) in [
        ("cav_w", 25.5),
        ("mouth_width", 19.5),
        ("rib_width", 31.0),
        ("plate_width", 56.0),
        ("cs_depth", 2.0),
    ] {
        assert!(
            datum_core::units::approx_eq(got(name), want, 1e-9),
            "derived `{name}` = {} should equal the old literal {want} (±1e-9)",
            got(name)
        );
    }
    // A free driver row keeps its literal default in the resolved map, too.
    assert!(datum_core::units::approx_eq(got("plate_len"), 60.0, 1e-9));
    assert!(datum_core::units::approx_eq(got("bp_width"), 25.1, 1e-9));
}

/// The shipped `profiles_trig_mirror.datum` (FIX-1 vocabulary end to end) compiles
/// clean and its IR carries every new construct: a trig-computed polygon outline, a
/// per-corner fillet and an inward offset of it, an `intersect`, a `cut_opt`, and the
/// emitted `mirror`.
#[test]
fn profiles_trig_mirror_example_compiles_with_every_new_construct() {
    use datum_core::ir::{FilletRadii, Profile};
    let r = compile_example("profiles_trig_mirror.datum");
    assert!(r.accepted(), "{:?}", error_messages(&r));
    let design = r.design.as_ref().expect("IR");
    let has = |f: &dyn Fn(&ShapeKind) -> bool| design.shapes.iter().any(|s| f(&s.kind));
    assert!(has(&|k| matches!(k, ShapeKind::Mirror { .. })), "mirror");
    assert!(has(&|k| matches!(k, ShapeKind::Intersect)), "intersect");
    assert!(has(&|k| matches!(k, ShapeKind::CutOpt)), "cut_opt");
    let Some(Profile::Polygon { points }) = design.profiles.first() else {
        panic!(
            "the first profile is the sketched outline: {:?}",
            design.profiles
        );
    };
    // The leaning front vertex: len − h·tan(lean) = 60 − 24·tan(12°).
    let want = 60.0 - 24.0 * 12f64.to_radians().tan();
    assert!(
        (points[2].0.value - want).abs() < 1e-9,
        "x2 = {}",
        points[2].0.value
    );
    assert!(design.profiles.iter().any(|p| matches!(
        p,
        Profile::Fillet { radii: FilletRadii::PerCorner(rs), .. } if rs.len() == 4
    )));
    assert!(design
        .profiles
        .iter()
        .any(|p| matches!(p, Profile::Offset { distance, .. } if distance.value == -5.0)));
    // The deliverable is the mirror (the left-hand cleat).
    let root = r.emits[0].shape.expect("a made solid");
    assert!(matches!(
        design.shapes[root.0].kind,
        ShapeKind::Mirror { .. }
    ));
}

#[test]
fn a_failed_require_message_keeps_the_source_grouping_parentheses() {
    // G5: `(a + b) * 2` must not print as `a + b * 2` (which means something else).
    let src = r#"
        fn main() { process fdm; emit part(); }
        fn part(a: Length = 1.0mm, b: Length = 2.0mm, lean: Angle = 30deg) -> Solid {
            require((a + b) * 2 <= 5.0mm);
            ensure((a + b / 2) * cos(lean) - 1.0mm >= 0.0mm);
            return box(10.0mm, 10.0mm, 10.0mm);
        }
    "#;
    let r = compile(src);
    assert!(!r.accepted(), "(1+2)*2 = 6 > 5: the requirement fails");
    let msgs: Vec<&str> = r.diagnostics.iter().map(|d| d.message.as_str()).collect();
    assert!(
        msgs.iter().any(|m| m.contains("`(a + b) * 2 <= 5mm`")),
        "the predicate prints with its parentheses: {msgs:?}"
    );
    assert!(
        !msgs.iter().any(|m| m.contains("a + b * 2")),
        "never the regrouped form: {msgs:?}"
    );
}

#[test]
fn a_file_with_its_own_fn_main_is_importable_and_its_main_is_inert() {
    // G1: a deliverable file (its own `fn main` + `pub fn`) is also a library. The
    // imported main neither runs nor raises E0100; only the entry's emit counts.
    let dir = std::env::temp_dir().join(format!("datum_g1_inert_main_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(
        dir.join("part_with_main.datum"),
        "fn main() {\n    process cnc_mill;\n    emit plate(w: 5.0mm);\n}\n\
         pub fn plate(w: Length = 20.0mm) -> Solid {\n    return box(w, w, 2.0mm);\n}\n",
    )
    .unwrap();
    std::fs::write(
        dir.join("uses_part.datum"),
        "import \"part_with_main.datum\";\nfn main() {\n    process fdm;\n    \
         emit part_with_main::plate(w: 30.0mm);\n}\n",
    )
    .unwrap();

    let r = compile_path(&dir.join("uses_part.datum"));
    assert!(r.accepted(), "the importer compiles: {:?}", r.diagnostics);
    assert_eq!(r.emits.len(), 1, "only the entry's emit is a deliverable");
    assert_eq!(r.emits[0].name, "plate");
    assert_eq!(
        r.default_process.as_deref(),
        Some("fdm"),
        "only the entry's process"
    );

    // The imported file still builds on its own (its main is the entry there).
    let own = compile_path(&dir.join("part_with_main.datum"));
    assert!(
        own.accepted(),
        "the part file builds alone: {:?}",
        own.diagnostics
    );
    assert_eq!(own.emits.len(), 1);
    assert_eq!(own.default_process.as_deref(), Some("cnc_mill"));

    // An imported `main` is not a nameable item.
    std::fs::write(
        dir.join("uses_part.datum"),
        "import \"part_with_main.datum\";\nfn main() {\n    process fdm;\n    \
         part_with_main::main();\n    emit part_with_main::plate();\n}\n",
    )
    .unwrap();
    let bad = compile_path(&dir.join("uses_part.datum"));
    assert!(!bad.accepted(), "`alias::main` names nothing");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn configure_resolves_a_part_in_an_imported_module_through_the_loader() {
    // G3: `datum configure` loads through the module loader, so a part that lives in
    // (and calls into) an imported module resolves, and its wrapper carries the ONE
    // import it needs.
    use datum_core::configure::{
        discover_args, parse_generated_wrapper, render_wrapper, resolve_target,
    };
    use datum_core::units::Quantity;
    let dir = std::env::temp_dir().join(format!("datum_g3_cfg_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("lib")).unwrap();
    std::fs::write(
        dir.join("lib").join("parts.datum"),
        "pub fn widget(w: Length = 20.0mm, h: Length = w / 2) -> Solid {\n    \
         return slab(w, h);\n}\n\
         fn slab(w: Length, h: Length) -> Solid { return box(w, w, h); }\n",
    )
    .unwrap();
    let entry = dir.join("main.datum");
    std::fs::write(
        &entry,
        "import \"lib/parts.datum\";\nfn main() {\n    process fdm;\n    emit parts::widget();\n}\n\
         fn local_part(t: Length = 3.0mm) -> Solid { return box(t, t, t); }\n",
    )
    .unwrap();

    let loaded = datum_core::module::load(&entry);
    assert!(!loaded.has_errors(), "{:?}", loaded.diagnostics);
    let program = &loaded.program;
    let imports = &loaded.entry_imports;

    // The default target is the first emit, mapped back to the entry's spelling.
    let t = resolve_target(program, imports, None).expect("default target");
    assert_eq!(t.callee, "parts::widget");
    assert_eq!(t.import.as_deref(), Some("lib/parts.datum"));
    assert_ne!(t.symbol, "widget", "the evaluator runs the mangled symbol");
    // `--fn alias::name` resolves the same function; a private one does not.
    assert_eq!(
        resolve_target(program, imports, Some("parts::widget")).unwrap(),
        t
    );
    assert!(resolve_target(program, imports, Some("parts::slab")).is_err());
    assert!(resolve_target(program, imports, Some("nope::widget")).is_err());
    let local = resolve_target(program, imports, Some("local_part")).unwrap();
    assert_eq!(
        (local.callee.as_str(), local.import.as_deref()),
        ("local_part", None)
    );

    // Discover + render: the wrapper names `widget_configured`, calls `parts::widget`
    // and carries exactly its import; it round-trips and compiles as a sibling.
    let model = discover_args(program, &t.symbol)
        .expect("tunable")
        .for_target(&t);
    assert_eq!(model.fn_name, "widget");
    let mut pins = std::collections::BTreeMap::new();
    pins.insert("w".to_string(), Quantity::mm(25.0));
    let text = render_wrapper(&model, &pins);
    assert!(text.contains("import \"lib/parts.datum\";\n"), "{text}");
    assert!(text.contains("fn widget_configured() -> Solid {"), "{text}");
    assert!(
        text.contains("    return parts::widget(\n        w: 25mm,\n"),
        "{text}"
    );
    assert!(
        !text.contains("pub ") && !text.contains("fn main"),
        "{text}"
    );
    assert_eq!(parse_generated_wrapper(&text, &model), Some(pins));
    let eval = datum_core::eval::evaluate_for_configure(program, &t.symbol, &Default::default());
    assert!(
        eval.diagnostics
            .iter()
            .all(|d| d.severity != Severity::Error),
        "the imported part evaluates (no E0376): {:?}",
        eval.diagnostics
    );
    let wrapper = dir.join("tuned.gen.datum");
    let check = datum_core::pipeline::compile_path_with_sibling(&entry, &wrapper, &text);
    assert!(
        check.accepted(),
        "the wrapper compiles as a sibling: {:?}",
        check.diagnostics
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// A fresh module folder `datum_<tag>_<pid>` holding `main.datum` = `src`; its entry file.
fn module_dir_with(tag: &str, src: &str) -> (PathBuf, PathBuf) {
    let dir = std::env::temp_dir().join(format!("datum_{tag}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let entry = dir.join("main.datum");
    std::fs::write(&entry, src).unwrap();
    (dir, entry)
}

/// The configure model of the module at `entry`'s first emitted part, as the CLI builds it.
fn configure_model(
    entry: &std::path::Path,
) -> (
    datum_core::module::LoadedModule,
    String,
    datum_core::configure::ArgModel,
) {
    use datum_core::configure::{discover_args, resolve_target};
    let loaded = datum_core::module::load(entry);
    assert!(!loaded.has_errors(), "{:?}", loaded.diagnostics);
    let t = resolve_target(&loaded.program, &loaded.entry_imports, None).expect("the emit");
    let model = discover_args(&loaded.program, &t.symbol)
        .expect("tunable")
        .for_target(&t);
    (loaded, t.symbol, model)
}

/// A design's shapes without their spans / ids: what two builds of one model agree on.
fn shape_kinds(d: &datum_core::ir::Design) -> Vec<(ShapeKind, Vec<ShapeId>)> {
    d.shapes
        .iter()
        .map(|s| (s.kind.clone(), s.inputs.clone()))
        .collect()
}

// claim=the wrapper `datum configure` writes for a part reading its OWN (entry) module's
// context — a struct one flattened through its constructor, and a number one — compiles as
// a sibling and the folder builds with `fn main` emitting it: the generated
// `<part>_configured` enters the module like `fn main`; a hand-written function setting the
// context inside the module is still E0123; fails_when=context::lower judges the generated
// wrapper as code inside the module (E0123 on every build of the folder, E0476 for
// `configure --headless`); seam=render_wrapper + compile_path_with_sibling + compile_path
#[test]
fn configure_wrapper_sets_its_entry_modules_context() {
    use datum_core::configure::{render_wrapper, GENERATED_HEADER};
    let cases = [
        (
            "struct",
            "struct Cfg { tb: Length, n: Count }\n\
             fn cfg(tb: Length = 3mm, n: Count = 2) -> Cfg { return Cfg { tb: tb, n: n }; }\n\
             context c: Cfg = cfg(n: 4);\n\
             fn board() -> Solid { return box(10mm * c.n, 10mm, c.tb); }\n\
             fn main() { process fdm; emit board(); }\n",
            "        c: cfg(tb: 3mm, n: 4),\n",
        ),
        (
            "number",
            "context c: Length = 3mm;\n\
             fn board() -> Solid { return box(10mm, 10mm, c); }\n\
             fn main() { process fdm; emit board(); }\n",
            "        c: 3mm,\n",
        ),
    ];
    for (name, src, written) in cases {
        let (dir, entry) = module_dir_with(&format!("ctx_wrapper_{name}"), src);
        let (loaded, symbol, model) = configure_model(&entry);
        // The CLI seeds every free row pinned at its default — the context included.
        let pins: std::collections::BTreeMap<String, datum_core::units::Quantity> = model
            .rows
            .iter()
            .filter(|r| !r.derived)
            .filter_map(|r| r.default.map(|d| (r.name.clone(), d)))
            .collect();
        let text = render_wrapper(&model, &pins);
        assert!(text.contains(written), "{name}: {text}");
        let wrapper = dir.join("board.gen.datum");
        let check = datum_core::pipeline::compile_path_with_sibling(&entry, &wrapper, &text);
        assert!(
            check.accepted(),
            "{name}: the wrapper compiles\n{text}\n{:?}",
            check.diagnostics
        );

        // Saved beside the entry, the folder builds with `fn main` emitting the wrapper —
        // and builds the configure preview.
        std::fs::write(&wrapper, &text).unwrap();
        std::fs::write(
            &entry,
            src.replace("emit board();", "emit board_configured();"),
        )
        .unwrap();
        let built = compile_path(&dir);
        assert!(
            built.accepted(),
            "{name}: the folder builds\n{:?}",
            built.diagnostics
        );
        let preview = datum_core::eval::evaluate_for_configure(&loaded.program, &symbol, &pins);
        assert!(preview
            .diagnostics
            .iter()
            .all(|d| d.severity != Severity::Error));
        assert_eq!(
            shape_kinds(&built.design.unwrap()),
            shape_kinds(&preview.design),
            "{name}"
        );
        std::fs::write(&entry, src).unwrap();
        std::fs::remove_file(&wrapper).unwrap();

        // The same function written by hand is code INSIDE the module: E0123.
        let hand = text.replace(GENERATED_HEADER, "// hand-written");
        let hand_file = dir.join("hand.datum");
        let check = datum_core::pipeline::compile_path_with_sibling(&entry, &hand_file, &hand);
        assert!(
            check
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0123")),
            "{name}: {:?}",
            check.diagnostics
        );
        let _ = std::fs::remove_dir_all(&dir);
    }
}

// claim=the wrapper of a flattened struct with one field pinned and one UNPINNED field its
// default call sets writes the default call with the pin applied (`cfg(tb: 4mm, n: 4)`), so
// the written wrapper builds the preview; parsed back it re-renders the same call;
// fails_when=render_wrapper writes only the pinned fields (the constructor's own default
// `n = 2` replaces the default call's `n: 4`); seam=render_wrapper + load_with_sibling +
// evaluate_for_configure
#[test]
fn configure_wrapper_keeps_the_default_calls_argument_of_an_unpinned_field() {
    use datum_core::configure::{parse_generated_wrapper, render_wrapper};
    use datum_core::units::Quantity;
    let context = "struct Cfg { tb: Length, n: Count }\n\
        fn cfg(tb: Length = 3mm, n: Count = 2) -> Cfg { return Cfg { tb: tb, n: n }; }\n\
        context c: Cfg = cfg(n: 4);\n\
        fn board() -> Solid { return box(10mm * c.n, 10mm, c.tb); }\n\
        fn main() { process fdm; emit board(); }\n";
    let param = context
        .replace("context c: Cfg = cfg(n: 4);\n", "")
        .replace(
            "fn board() -> Solid",
            "fn board(c: Cfg = cfg(n: 4)) -> Solid",
        );
    for (name, src) in [("context", context.to_string()), ("param", param)] {
        let (dir, entry) = module_dir_with(&format!("ctx_unpinned_{name}"), &src);
        let (loaded, symbol, model) = configure_model(&entry);
        // `c.tb` pinned, `c.n` unpinned: the preview binds n = 4 (the default call's).
        let mut pins = std::collections::BTreeMap::new();
        pins.insert("c.tb".to_string(), Quantity::mm(4.0));
        let preview = datum_core::eval::evaluate_for_configure(&loaded.program, &symbol, &pins);
        assert!(preview
            .diagnostics
            .iter()
            .all(|d| d.severity != Severity::Error));
        assert_eq!(
            preview.resolved_args.get("c.n"),
            Some(&Quantity::count(4.0)),
            "{name}"
        );

        let text = render_wrapper(&model, &pins);
        assert!(
            text.contains("        c: cfg(tb: 4mm, n: 4),\n"),
            "{name}: {text}"
        );
        let wrapper = dir.join("board.gen.datum");
        let with = datum_core::module::load_with_sibling(&entry, &wrapper, &text);
        assert!(!with.has_errors(), "{name}: {:?}", with.diagnostics);
        let built = datum_core::eval::evaluate_for_configure(
            &with.program,
            "board_configured",
            &std::collections::BTreeMap::new(),
        );
        assert!(
            built
                .diagnostics
                .iter()
                .all(|d| d.severity != Severity::Error),
            "{name}"
        );
        assert_eq!(
            shape_kinds(&built.design),
            shape_kinds(&preview.design),
            "{name}"
        );

        // Parsed back: the pin, and the written default-call field at its value — which
        // renders the same call again.
        let back = parse_generated_wrapper(&text, &model).expect("our own wrapper");
        assert_eq!(back.get("c.tb"), Some(&Quantity::mm(4.0)), "{name}");
        assert_eq!(back.get("c.n"), Some(&Quantity::count(4.0)), "{name}");
        assert_eq!(render_wrapper(&model, &back), text, "{name}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}

/// A panel + socket with `panel_mount(plate.hole, socket.flange, <nut>)`; `sig` is
/// the hole's signature literal, `nut` the third argument (empty = 2-argument form).
fn panel_nut_src(sig: &str, nut: &str) -> String {
    let third = if nut.is_empty() {
        String::new()
    } else {
        format!(", {nut}")
    };
    format!(
        r#"
        struct Panel {{ d: Length, t: Length }}
        struct Hole {{ d: Length }}
        fn main() {{ emit a(); }}
        fn a() -> Part {{
            let z: Axis = datum_z();
            let plate = cut(box(40.0mm, 40.0mm, 2.0mm), move(cylinder(8.4mm, 4.0mm, z), 20.0mm, 20.0mm, -1.0mm));
            provide(plate.hole, {sig}, move(cylinder(8.4mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
            let socket = fuse(cylinder(14.0mm, 1.5mm, z), move(cylinder(8.0mm, 15.0mm, z), 0.0mm, 0.0mm, -15.0mm));
            provide(socket.flange, Hole {{ d: 8.4mm }}, cylinder(14.0mm, 1.5mm, z));
            let nut_solid = cut(extrude(regular_profile(6, 13.0mm), 6.0mm, z), move(cylinder(8.0mm, 8.0mm, z), 0.0mm, 0.0mm, -1.0mm));
            panel_mount(plate.hole, socket.flange{third});
            return assembly(plate, socket);
        }}
    "#
    )
}

#[test]
fn panel_mount_carries_an_optional_nut_and_the_panel_thickness() {
    use datum_core::ir::{ConnectorKind, NutRef};
    // A norm nut: recorded on the connector with the hole signature's `t`.
    let r = compile(&panel_nut_src(
        "Panel { d: 8.4mm, t: 2.0mm }",
        "hex_nut(M8)",
    ));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.unwrap();
    let c = d
        .connectors
        .iter()
        .find(|c| c.kind == ConnectorKind::PanelMount)
        .expect("a panel mount");
    let nut = c.panel_nut.expect("the nut is recorded");
    assert!(matches!(nut.nut, NutRef::Standard(_)));
    assert_eq!(nut.panel_t, 2.0);
    // A custom nut SOLID works too, and never becomes the deliverable root.
    let r = compile(&panel_nut_src("Panel { d: 8.4mm, t: 2.0mm }", "nut_solid"));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.unwrap();
    let c = d
        .connectors
        .iter()
        .find(|c| c.kind == ConnectorKind::PanelMount)
        .unwrap();
    let NutRef::Solid(nut_id) = c.panel_nut.unwrap().nut else {
        panic!("a solid nut");
    };
    assert_ne!(
        r.emits[0].shape,
        Some(nut_id),
        "the nut is not the deliverable"
    );
    // The 2-argument form is unchanged (no nut).
    let r = compile(&panel_nut_src("Panel { d: 8.4mm, t: 2.0mm }", ""));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.unwrap();
    assert!(d.connectors.iter().all(|c| c.panel_nut.is_none()));
}

#[test]
fn a_panel_nut_that_is_not_a_nut_is_e0505_and_a_missing_thickness_is_e0506() {
    let codes = |src: String| -> Vec<String> {
        compile(&src)
            .diagnostics
            .iter()
            .filter_map(|d| d.code.clone())
            .collect()
    };
    // A screw is not a nut (eval), a number is not a nut (typeck).
    let c = codes(panel_nut_src(
        "Panel { d: 8.4mm, t: 2.0mm }",
        "cap_screw(M8, 20)",
    ));
    assert!(c.contains(&"E0505".to_string()), "{c:?}");
    let c = codes(panel_nut_src("Panel { d: 8.4mm, t: 2.0mm }", "3.0mm"));
    assert!(c.contains(&"E0505".to_string()), "{c:?}");
    // No `t` on either signature: the nut cannot be placed under the panel.
    let c = codes(panel_nut_src("Hole { d: 8.4mm }", "hex_nut(M8)"));
    assert!(c.contains(&"E0506".to_string()), "{c:?}");
    // A zero thickness is rejected too.
    let c = codes(panel_nut_src("Panel { d: 8.4mm, t: 0.0mm }", "hex_nut(M8)"));
    assert!(c.contains(&"E0506".to_string()), "{c:?}");
    // Four arguments: an arity error.
    let c = codes(panel_nut_src(
        "Panel { d: 8.4mm, t: 2.0mm }",
        "hex_nut(M8), hex_nut(M8)",
    ));
    assert!(!c.is_empty(), "four arguments are rejected");
}
