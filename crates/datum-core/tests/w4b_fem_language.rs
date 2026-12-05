//! The FEM LANGUAGE half (wave W4b, T8), kernel-free: the load-case syntax and its IR,
//! the check-time E-codes (`E0800`–`E0805`, `E0313`), the `safety_factor` /
//! `max_deflection` obligation predicates, and their discharge lattice against a
//! SCRIPTED backend (every `FemOutcome` → PASS / FAIL / INDETERMINATE with its code),
//! plus `concat`. The real Gmsh + FieldCraft runs are `datum-cli/tests/cli_simulate.rs`.

use std::cell::Cell;
use std::time::Duration;

use datum_core::discharge::{
    discharge, discharge_fem, discharge_with, has_fem_obligations, DischargeOptions, Status,
    FEM_NOT_RUN,
};
use datum_core::fem_run::{run_fem_cases, FemRunOptions, FemRunOutcome};
use datum_core::geom::{
    FemAssemblyReport, FemBound, FemCase, FemChanges, FemEdgeKind, FemEdgePeak, FemExtremum,
    FemForceReport, FemGoverningEdge, FemIndeterminate, FemInvalid, FemJointReport, FemLayerPeak,
    FemLevel, FemOutcome, FemRegionKind, FemReport, FemRun, FemSafetyFactor, FemStressMode,
    FemTimings, FemTool, FemZone, GeometryBackend, GeometryError, GeometryResult, Handle,
    StubBackend,
};
use datum_core::ir::{CompareOp, Design, FemCaseId, Metric};
use datum_core::pipeline::{compile, CompileResult};

// ---- sources ----------------------------------------------------------------------

/// A PETG cantilever with one load case and the two FEM obligations; `extra` is
/// spliced into `beam()` before its `return`, `main_extra` into `main` before `emit`.
fn beam_src(extra: &str, main_extra: &str) -> String {
    format!(
        r#"
fn main() {{
    process fdm {{ infill: 0.4, perimeters: 3 }};
    let b = beam();
    b.material = petg;
    {main_extra}
    emit b;
}}

fn beam() -> Solid {{
    let body = box(60mm, 10mm, 10mm);
    let root = move(box(1mm, 20mm, 20mm), -1mm, -5mm, -5mm);
    let tip = move(box(1mm, 20mm, 20mm), 60mm, -5mm, -5mm);
    let bend = load_case(body, [fixture(root)], [force(tip, (0N, 0N, -50N))]);
    obligation(safety_factor(body, bend) >= 2.0, fdm);
    obligation(max_deflection(body, bend) <= 1.5mm, fdm);
    {extra}
    return body;
}}
"#
    )
}

fn accepted(src: &str) -> Design {
    let r = compile(src);
    assert!(r.accepted(), "rejected: {:#?}", r.diagnostics);
    r.design.expect("a design")
}

fn codes(r: &CompileResult) -> Vec<String> {
    r.diagnostics
        .iter()
        .filter_map(|d| d.code.clone())
        .collect()
}

fn rejected_with(src: &str, code: &str) -> CompileResult {
    let r = compile(src);
    assert!(!r.accepted(), "expected {code}, but it compiled");
    assert!(
        codes(&r).iter().any(|c| c == code),
        "expected {code}, got {:#?}",
        r.diagnostics
    );
    r
}

// ---- the IR -----------------------------------------------------------------------

#[test]
fn a_load_case_is_recorded_with_its_names_vectors_and_part() {
    let d = accepted(&beam_src("", ""));
    assert_eq!(d.fem_cases.len(), 1);
    let c = &d.fem_cases[0];
    assert_eq!(c.name, "bend", "named by its first `let`");
    assert_eq!(c.part_label, "body");
    assert_eq!(c.fixtures.len(), 1);
    assert_eq!(c.fixtures[0].name, "root");
    assert_eq!(c.forces.len(), 1);
    assert_eq!(c.forces[0].name, "tip");
    assert_eq!(c.forces[0].force, [0.0, 0.0, -50.0]);
    assert_eq!(c.mesh_size, None);
    // The regions are separate solids, not the part.
    assert_ne!(c.fixtures[0].region, c.part);
    assert_ne!(c.forces[0].region, c.part);

    // Both obligations are structured single-part predicates on that case.
    assert_eq!(d.obligations.len(), 2);
    let sf = d.obligations[0].predicate.as_ref().expect("structured");
    assert_eq!(sf.metric, Metric::SafetyFactor(FemCaseId(0)));
    assert_eq!((sf.a, sf.b), (c.part, c.part));
    assert_eq!(sf.op, CompareOp::Ge);
    assert_eq!(sf.threshold.value, 2.0);
    let df = d.obligations[1].predicate.as_ref().expect("structured");
    assert_eq!(df.metric, Metric::MaxDeflection(FemCaseId(0)));
    assert_eq!(df.op, CompareOp::Le);
    assert_eq!(df.threshold.value, 1.5);
    assert!(has_fem_obligations(&d));
}

#[test]
fn kilonewtons_inline_regions_mesh_size_and_fallback_names() {
    // An inline region gets a positional name, an unbound case `case-<n>`, and kN
    // converts to N; the mesh size is kept.
    let src = beam_src(
        "let c2 = load_case(body, [fixture(move(box(1mm, 20mm, 20mm), -1mm, -5mm, -5mm))], \
         [force(tip, (0.1kN, 0N, 0N)), force(tip, (0N, 1N, 0N))], 1.5mm);\n    \
         let alias = c2;\n    \
         let unbound = [load_case(body, [fixture(root)], [force(tip, (0N, 2N, 0N))])];",
        "",
    );
    let d = accepted(&src);
    assert_eq!(d.fem_cases.len(), 3);
    let c2 = &d.fem_cases[1];
    assert_eq!(c2.name, "c2", "an alias does not rename it");
    assert_eq!(c2.fixtures[0].name, "fixture-1");
    assert_eq!(c2.forces[0].name, "tip");
    assert_eq!(c2.forces[0].force, [100.0, 0.0, 0.0]);
    assert_eq!(c2.forces[1].name, "tip-2", "names are unique within a case");
    assert_eq!(c2.mesh_size, Some(1.5));
    assert_eq!(d.fem_cases[2].name, "case-3");
}

#[test]
fn a_design_without_load_cases_keeps_its_ir_dump_unchanged() {
    // The golden contract (D9): `fem_cases` is rendered only when non-empty.
    let d = accepted("fn main() { emit box(1mm, 2mm, 3mm); }");
    assert!(d.fem_cases.is_empty());
    assert!(!format!("{d:#?}").contains("fem_cases"));
    let d = accepted(&beam_src("", ""));
    assert!(format!("{d:#?}").contains("fem_cases"));
}

// ---- check-time E-codes -------------------------------------------------------------

#[test]
fn a_part_without_a_material_is_e0804_with_the_fix() {
    let src = beam_src("", "").replace("b.material = petg;", "");
    let r = rejected_with(&src, "E0804");
    let d = r
        .diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some("E0804"))
        .unwrap();
    assert!(
        d.message.contains("`part.material = petg;`"),
        "{}",
        d.message
    );
    assert!(d.message.contains("load case `bend`"), "{}", d.message);
}

#[test]
fn an_assembly_material_is_inherited_by_its_member() {
    let src = r#"
fn main() {
    process fdm;
    let a = arm();
    let base = box(5mm, 5mm, 5mm);
    let asm = assembly(base, a);
    asm.material = pla;
    emit asm;
}
fn arm() -> Solid {
    let body = box(40mm, 6mm, 6mm);
    let root = move(box(1mm, 10mm, 10mm), -1mm, -2mm, -2mm);
    let tip = move(box(1mm, 10mm, 10mm), 40mm, -2mm, -2mm);
    let c = load_case(body, [fixture(root)], [force(tip, (0N, 5N, 0N))]);
    obligation(safety_factor(body, c) >= 2.0, fdm);
    return body;
}
"#;
    let d = accepted(src);
    let pm = d.part_manufacturing(d.fem_cases[0].part);
    assert_eq!(pm.material.map(|m| m.ident), Some("pla"));
}

#[test]
fn no_fixture_no_load_and_a_bad_mesh_size_are_e_codes() {
    // An empty fixture list (a comprehension over an empty range).
    let src = beam_src("", "").replace("[fixture(root)]", "[fixture(root) for i in 0..0]");
    rejected_with(&src, "E0801");
    // Every force zero.
    let src = beam_src("", "").replace("(0N, 0N, -50N)", "(0N, 0N, 0N)");
    rejected_with(&src, "E0802");
    // A non-positive mesh size.
    let src = beam_src("", "").replace(
        "[force(tip, (0N, 0N, -50N))]);",
        "[force(tip, (0N, 0N, -50N))], 0mm);",
    );
    rejected_with(&src, "E0803");
}

/// Two blocks stacked by a `rest` connector, one load case on the assembly; `tail` is
/// spliced after the load case's forces (`, 2mm, tied()`), `extra` before the emit.
fn two_block_src(tail: &str, extra: &str) -> String {
    format!(
        r#"
struct Seat {{ w: Length }}
fn main() {{
    process fdm;
    let low = box(40mm, 10mm, 10mm);
    provide(low.top, Seat {{ w: 10mm }}, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm));
    let up = box(40mm, 10mm, 10mm);
    provide(up.bottom, Seat {{ w: 10mm }}, up);
    rest(low.top, up.bottom);
    let both = assembly(low, up);
    both.material = petg;
    let whole = box(40mm, 10mm, 20mm);
    whole.material = petg;
    let r = move(box(1mm, 20mm, 30mm), -1mm, -5mm, -5mm);
    let t = move(box(1mm, 20mm, 30mm), 40mm, -5mm, -5mm);
    let c = load_case(both, [fixture(r)], [force(t, (0N, 0N, -5N))]{tail});
    let one = load_case(whole, [fixture(r)], [force(t, (0N, 0N, -5N))]);
    {extra}
    emit both;
}}
"#
    )
}

#[test]
fn an_assembly_load_case_records_its_joint_model() {
    use datum_core::ir::FemInterface;
    // The default: contact with the default friction.
    let d = accepted(&two_block_src("", ""));
    let c = &d.fem_cases[0];
    assert_eq!(
        c.assembly.map(|a| a.interface),
        Some(FemInterface::Contact { friction: None })
    );
    assert!(
        d.fem_cases[1].assembly.is_none(),
        "the one-piece case is a part's"
    );
    assert!(format!("{:?}", d.fem_cases[1]).find("assembly").is_none());
    // tied(), a mesh size and a friction.
    let d = accepted(&two_block_src(", 2mm, tied()", ""));
    assert_eq!(d.fem_cases[0].mesh_size, Some(2.0));
    assert_eq!(
        d.fem_cases[0].assembly.map(|a| a.interface),
        Some(FemInterface::Tied)
    );
    let d = accepted(&two_block_src(", contact(0.2)", ""));
    assert_eq!(
        d.fem_cases[0].assembly.map(|a| a.interface),
        Some(FemInterface::Contact {
            friction: Some(0.2)
        })
    );
    // joint_gap and a stiffness comparison against the one-piece part.
    let d = accepted(&two_block_src(
        "",
        "obligation(joint_gap(both, c) <= 0.05mm, fdm);\n    \
         obligation(max_deflection(both, c) <= 1.2 * max_deflection(whole, one), fdm);",
    ));
    let preds: Vec<_> = d
        .obligations
        .iter()
        .filter_map(|o| o.predicate.as_ref())
        .collect();
    assert_eq!(preds[0].metric, Metric::JointGap(FemCaseId(0)));
    let r = preds[1].reference.expect("a FEM comparison");
    assert_eq!(r.metric, Metric::MaxDeflection(FemCaseId(1)));
    assert_eq!(r.scale, 1.2);
    assert!(has_fem_obligations(&d));
}

#[test]
fn bad_joint_models_and_a_single_part_joint_gap_are_e0815_e0816() {
    // A joint model on a single part.
    let src = beam_src("", "").replace(
        "[force(tip, (0N, 0N, -50N))]);",
        "[force(tip, (0N, 0N, -50N))], tied());",
    );
    rejected_with(&src, "E0815");
    // A negative friction.
    rejected_with(&two_block_src(", contact(-0.2)", ""), "E0815");
    // joint_gap on a single-part case.
    rejected_with(
        &beam_src("obligation(joint_gap(body, bend) <= 0.05mm, fdm);", ""),
        "E0816",
    );
    // joint_gap on a `tied()` case: every joint bonded, its gap zero by the MODEL — a
    // pass that measured nothing (review finding 1c).
    let r = rejected_with(
        &two_block_src(", tied()", "obligation(joint_gap(both, c) <= 0.05mm, fdm);"),
        "E0816",
    );
    assert!(
        r.diagnostics.iter().any(|d| d
            .message
            .contains("is `tied()`: every joint is bonded and never opens")),
        "{:#?}",
        r.diagnostics
    );
    // joint_gap is an upper bound: only `<=` proves anything.
    rejected_with(
        &two_block_src("", "obligation(joint_gap(both, c) >= 0.05mm, fdm);"),
        "E0805",
    );
    // A comparison must compare two deflections.
    rejected_with(
        &two_block_src(
            "",
            "obligation(safety_factor(both, c) >= 0.8 * safety_factor(whole, one), fdm);",
        ),
        "E0805",
    );
}

#[test]
fn a_stiffness_comparison_reads_the_reference_s_smaller_level() {
    let d = accepted(&two_block_src(
        "",
        "obligation(max_deflection(both, c) <= 1.2 * max_deflection(whole, one), fdm);",
    ));
    // The reference's levels are 1.0 (base) and 0.95 mm (refined): the threshold is
    // 1.2 × its smaller level = 1.14 mm, so 1.0 passes and 1.2 fails.
    let with_levels = |defl: f64, base: f64, refined: f64| {
        let mut out = report(3.0, defl, FemBound::Settled, false);
        if let FemOutcome::Measured(r) = &mut out {
            r.run.coarse.max_deflection = base;
            r.run.refined.max_deflection = refined;
        }
        let mut b = Scripted::new(out);
        discharge_with(&d, &mut b, &fem_opts())
    };
    let r = with_levels(1.0, 1.0, 0.95);
    assert!(r.is_all_pass(), "{:#?}", r.results);
    assert!((r.results[0].threshold.unwrap() - 1.14).abs() < 1e-12);
    let r = with_levels(1.2, 1.0, 0.95);
    assert_eq!(r.failed(), 1, "{:#?}", r.results);
    // A reference whose deflection GROWS under refinement (0.9 → 1.0 mm, 11 %) is no
    // measurement: INDETERMINATE W0802, never a threshold.
    let r = with_levels(1.0, 0.9, 1.0);
    assert_eq!(r.results[0].status, Status::Indeterminate);
    assert_eq!(r.results[0].code, Some("W0802"));
}

/// A scripted ASSEMBLY report: [`report`]'s headline plus `joints` and the joint gap.
fn assembly_outcome(joint_gap: Option<f64>, joints: Vec<FemJointReport>) -> FemOutcome {
    let mut out = report(3.0, 1.0, FemBound::Settled, false);
    if let FemOutcome::Measured(r) = &mut out {
        r.assembly = Some(Box::new(FemAssemblyReport {
            members: Vec::new(),
            governing: 0,
            deflection_member: 0,
            joint_gap: joint_gap.map(|value| FemExtremum {
                value,
                location: [40.0, 5.0, 10.0],
                zone: None,
            }),
            joints,
            fasteners: Vec::new(),
        }));
    }
    out
}

/// One joint between the two blocks: contact (or tied), `closed` mm² touching in the
/// design, its gap when it measured one.
fn joint(tied: bool, closed: f64, gap: Option<f64>) -> FemJointReport {
    FemJointReport {
        a: 0,
        b: 1,
        tied,
        area: 400.0,
        closed_area: closed,
        max_gap: gap.map(|value| FemExtremum {
            value,
            location: [40.0, 5.0, 10.0],
            zone: None,
        }),
        max_slip: 0.0,
        max_pressure: 0.0,
    }
}

// Value: protects=`joint_gap` decides only on a gap that was measured; fails_when=an
// assembly whose joints all have play over the closed gap, or no joint within the contact
// distance, reports a 0 mm gap and `joint_gap <= x` PASSES on nothing; why_new=review
// finding 1; seam=datum-occt assembly_report → discharge; no_claim=the solver (scripted).
#[test]
fn a_joint_gap_nothing_measured_is_indeterminate_w0808_never_a_pass() {
    let d = accepted(&two_block_src(
        "",
        "obligation(joint_gap(both, c) <= 0.05mm, fdm);",
    ));
    let run = |outcome: FemOutcome| {
        let mut b = Scripted::new(outcome);
        discharge_with(&d, &mut b, &fem_opts())
    };
    // A contact joint with only play (nothing touches in the design): not measured.
    let r = run(assembly_outcome(None, vec![joint(false, 0.0, None)]));
    let o = &r.results[0];
    assert_eq!(o.status, Status::Indeterminate, "{}", o.detail);
    assert_eq!(o.code, Some("W0808"));
    assert!(o.measured.is_none());
    assert!(
        o.detail
            .contains("no face of its 1 contact joint touches in the design"),
        "{}",
        o.detail
    );
    // No joint at all (nothing within the contact distance), or only tied ones.
    let r = run(assembly_outcome(None, Vec::new()));
    assert_eq!(r.results[0].code, Some("W0808"));
    assert!(r.results[0].detail.contains("no joint was found"));
    let r = run(assembly_outcome(None, vec![joint(true, 400.0, None)]));
    assert_eq!(r.results[0].code, Some("W0808"));
    assert!(r.results[0].detail.contains("every joint is tied"));
    assert!(!r.is_all_pass() && !r.has_hard_failure());
    // A MEASURED gap decides: 0.01 mm passes, 0.08 mm fails.
    let r = run(assembly_outcome(
        Some(0.01),
        vec![joint(false, 400.0, Some(0.01))],
    ));
    assert!(r.is_all_pass(), "{:#?}", r.results);
    assert_eq!(r.results[0].measured, Some(0.01));
    let r = run(assembly_outcome(
        Some(0.08),
        vec![joint(false, 400.0, Some(0.08))],
    ));
    assert_eq!(r.failed(), 1, "{:#?}", r.results);
}

#[test]
fn malformed_fem_obligations_are_e0805() {
    // Another part than the case's.
    let src = beam_src(
        "let other = box(5mm, 5mm, 5mm);\n    obligation(safety_factor(other, bend) >= 2.0, fdm);",
        "",
    );
    let r = rejected_with(&src, "E0805");
    assert!(
        r.diagnostics.iter().any(|d| d
            .message
            .contains("load case `bend` is defined on part `body`")),
        "{:#?}",
        r.diagnostics
    );
    // Not one metric call against a constant.
    let src = beam_src(
        "obligation(2.0 * safety_factor(body, bend) >= 4.0, fdm);",
        "",
    );
    rejected_with(&src, "E0805");
}

#[test]
fn fem_metrics_outside_an_obligation_are_e0313() {
    rejected_with(&beam_src("let s = safety_factor(body, bend);", ""), "E0313");
    rejected_with(
        &beam_src("let d = max_deflection(body, bend);", ""),
        "E0313",
    );
}

#[test]
fn shape_errors_are_typeck_e0100() {
    // A force vector in mm, a fixture on a number, a mesh size in degrees, a threshold
    // with a unit, an annotation of the wrong type.
    for bad in [
        "let x = force(tip, (0mm, 0mm, 1mm));",
        "let x = fixture(5mm);",
        "let x = load_case(body, [fixture(root)], [force(tip, (0N, 0N, 1N))], 5deg);",
        "obligation(safety_factor(body, bend) >= 2mm, fdm);",
        "let x: LoadCase = fixture(root);",
        "let x = load_case(body, [force(tip, (0N, 0N, 1N))], [fixture(root)]);",
    ] {
        rejected_with(&beam_src(bad, ""), "E0100");
    }
    // The types are annotatable.
    let d = accepted(&beam_src(
        "let f: Fixture = fixture(root);\n    let l: ForceLoad = force(tip, (1N, 0N, 0N));\n    \
         let c: LoadCase = load_case(body, [f], [l]);",
        "",
    ));
    assert_eq!(d.fem_cases.len(), 2);
}

// ---- discharge (scripted backend) ----------------------------------------------------

/// A stub backend whose `structural` returns a scripted outcome and counts its calls.
struct Scripted {
    inner: StubBackend,
    outcome: FemOutcome,
    calls: Cell<usize>,
    seen: Vec<FemCase>,
}

impl Scripted {
    fn new(outcome: FemOutcome) -> Self {
        Scripted {
            inner: StubBackend::new(),
            outcome,
            calls: Cell::new(0),
            seen: Vec::new(),
        }
    }
}

impl GeometryBackend for Scripted {
    fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
        self.inner.cylinder(d, h)
    }
    fn cone(&mut self, a: f64, b: f64, h: f64) -> GeometryResult<Handle> {
        self.inner.cone(a, b, h)
    }
    fn box3(&mut self, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
        self.inner.box3(x, y, z)
    }
    fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.inner.cut(a, b)
    }
    fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.inner.fuse(a, b)
    }
    fn translate(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
        self.inner.translate(h, x, y, z)
    }
    fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        self.inner.compound(parts)
    }
    fn distance(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
        Err(GeometryError::new("scripted: no distance"))
    }
    fn common_volume(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
        Err(GeometryError::new("scripted: no common volume"))
    }
    fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
        self.inner.volume(h)
    }
    fn bounding_extent(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<f64> {
        self.inner.bounding_extent(h, x, y, z)
    }
    fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
        self.inner.write_step(h, p)
    }
    fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
        self.inner.write_stl(h, p, d)
    }
    fn structural(&mut self, case: &FemCase) -> GeometryResult<FemOutcome> {
        self.calls.set(self.calls.get() + 1);
        self.seen.push(case.clone());
        Ok(self.outcome.clone())
    }
    fn structural_assembly(
        &mut self,
        _case: &datum_core::geom::FemAssemblyCase,
    ) -> GeometryResult<FemOutcome> {
        self.calls.set(self.calls.get() + 1);
        Ok(self.outcome.clone())
    }
}

fn level() -> FemLevel {
    FemLevel {
        mesh_size: 2.0,
        nodes: 100,
        elements: 300,
        shell_elements: 100,
        infill_elements: 150,
        mixed_elements: 50,
        excluded_nodes: 4,
        max_deflection: 1.0,
        timings: FemTimings {
            mesh: Duration::ZERO,
            setup: Duration::ZERO,
            solve: Duration::ZERO,
            post: Duration::ZERO,
        },
    }
}

fn report(sf: f64, defl: f64, bound: FemBound, rim: bool) -> FemOutcome {
    let ex = |v| FemExtremum {
        value: v,
        location: [1.0, 2.0, 3.0],
        zone: Some(FemZone::Shell),
    };
    FemOutcome::Measured(Box::new(FemReport {
        case: "bend".into(),
        max_von_mises: ex(10.0),
        max_interlayer: FemLayerPeak {
            value: 5.0,
            normal: 4.0,
            shear: 1.0,
            location: [0.0; 3],
            zone: FemZone::Shell,
            mode: FemStressMode::LayerNormal,
        },
        max_layer_normal: ex(4.0),
        max_layer_shear: ex(1.0),
        safety_factor: FemSafetyFactor {
            value: sf,
            location: [0.0, 5.0, 10.0],
            zone: FemZone::Shell,
            mode: FemStressMode::InPlane,
            stress: 50.0 / sf,
            strength: 50.0,
        },
        max_deflection: FemExtremum {
            value: defl,
            location: [60.0, 5.0, 10.0],
            zone: None,
        },
        bound,
        changes: FemChanges {
            von_mises: 0.0,
            interlayer: 0.0,
            deflection: 0.0,
        },
        // `rim`: the governing value is a settled stress next to the clamp, and the
        // clamp's singular edge peak (62.5 MPa, SF 0.8) is listed, not counted.
        governing_edge: rim.then_some(FemGoverningEdge {
            edge: FemEdgeKind::FixtureRim,
            hot_spot: false,
        }),
        edge_peaks: if rim {
            vec![FemEdgePeak {
                member: None,
                edge: FemEdgeKind::FixtureRim,
                safety_factor: FemSafetyFactor {
                    value: 0.8,
                    location: [0.0, 0.0, 10.0],
                    zone: FemZone::Shell,
                    mode: FemStressMode::InPlane,
                    stress: 62.5,
                    strength: 50.0,
                },
                growth: 0.25,
            }]
        } else {
            Vec::new()
        },
        assembly: None,
        run: FemRun {
            coarse: level(),
            refined: level(),
            auto_mesh_size: true,
            exclusion_distance: 2.0,
            fixtures: Vec::new(),
            // The 50 N tip load over the 10 × 10 mm end face (0.5 MPa traction).
            forces: vec![FemForceReport {
                name: "tip".into(),
                facets: 10,
                area: 100.0,
                exact_area: 100.0,
                requested: [0.0, 0.0, -50.0],
                applied: [0.0, 0.0, -50.0],
                fixture_share: 0.0,
            }],
            gmsh_version: "4.12.1".into(),
            solver_version: "FieldCraft".into(),
            solver_work: "2 CPU solves".into(),
            elapsed: Duration::ZERO,
            from_cache: false,
            vtu: None,
            cache_warning: None,
        },
    }))
}

fn fem_opts() -> DischargeOptions {
    DischargeOptions {
        fem: Some(FemRunOptions::default()),
        ..DischargeOptions::default()
    }
}

#[test]
fn without_fem_every_fem_obligation_is_indeterminate_not_run() {
    let d = accepted(&beam_src("", ""));
    let mut b = Scripted::new(report(3.0, 1.0, FemBound::Settled, false));
    let r = discharge(&d, &mut b);
    assert_eq!(b.calls.get(), 0, "plain discharge never runs FEM (D5)");
    assert_eq!(r.results.len(), 2);
    for o in &r.results {
        assert_eq!(o.status, Status::Indeterminate);
        assert_eq!(o.code, Some("W0800"));
        assert_eq!(o.detail, FEM_NOT_RUN);
        assert!(o.measured.is_none());
    }
    assert!(!r.is_all_pass() && !r.has_hard_failure());
}

#[test]
fn with_fem_a_measured_case_passes_or_fails_and_runs_once() {
    let d = accepted(&beam_src("", ""));
    // SF 3.0 >= 2 passes; deflection 1.0 <= 1.5 passes.
    let mut b = Scripted::new(report(3.0, 1.0, FemBound::Settled, false));
    let r = discharge_with(&d, &mut b, &fem_opts());
    assert_eq!(
        b.calls.get(),
        1,
        "two obligations on one case: ONE analysis"
    );
    assert!(r.is_all_pass(), "{:#?}", r.results);
    assert_eq!(r.results[0].measured, Some(3.0));
    assert!(r.results[0].detail.contains("load case `bend`"));
    assert_eq!(r.results[1].measured, Some(1.0));

    // The case handed to the backend: PETG (resolved), the declared FDM settings
    // (3 perimeters, 40 % infill, the default 0.45 mm line width), build axis +Z.
    let c = &b.seen[0];
    assert_eq!(c.name, "bend");
    assert_eq!(c.material.name, "PETG");
    assert_eq!(c.print.perimeters, 3);
    assert_eq!(c.print.infill, 0.4);
    assert_eq!(c.print.line_width, 0.45);
    assert_eq!(c.print.build_axis, [0.0, 0.0, 1.0]);
    assert_eq!(c.fixtures[0].name, "root");
    assert_eq!(c.forces[0].force, [0.0, 0.0, -50.0]);
    assert_eq!(c.mesh.size, None);
    assert!(c.precheck().is_ok());

    // SF 1.5 < 2 fails (hard), deflection 2.0 > 1.5 fails.
    let mut b = Scripted::new(report(1.5, 2.0, FemBound::Settled, true));
    let r = discharge_with(&d, &mut b, &fem_opts());
    assert_eq!(r.failed(), 2, "{:#?}", r.results);
    assert!(r.results.iter().all(|o| o.code.is_none()));
    // The safety factor (1.5) is the one away from the clamp's singular peak: the
    // obligation says where it governs and that a peak was not counted …
    let detail = &r.results[0].detail;
    assert!(detail.contains("measured safety factor 1.5"), "{detail}");
    assert!(
        detail.contains("; governed at a fixture edge (its peak settled under mesh refinement)"),
        "{detail}"
    );
    assert!(
        detail.contains("; 1 singular edge peak not counted (W0816), the lowest implying 0.8"),
        "{detail}"
    );
    // … and the peak itself is a W0816 warning at the load case, with its location,
    // stress and the safety factor it would imply — never a status.
    let w: Vec<_> = r
        .warnings
        .iter()
        .filter(|w| w.code.as_deref() == Some("W0816"))
        .collect();
    assert_eq!(w.len(), 1, "{:#?}", r.warnings);
    assert!(
        w[0].message.contains(
            "fixture edge at (0.000, 0.000, 10.000) mm, 62.5 MPa vs 50 MPa (xy check), \
             implies safety factor 0.8 (grew 25 % under mesh refinement)"
        ),
        "{}",
        w[0].message
    );
}

#[test]
fn a_fail_on_a_mesh_limited_upper_bound_is_indeterminate_w0805() {
    let d = accepted(&beam_src("", ""));
    let bound = FemBound::MeshLimitedUpperBound {
        von_mises: true,
        interlayer: false,
        deflection: true,
    };
    // Failing on upper bounds: INDETERMINATE (refine the mesh), never a hard FAIL.
    let mut b = Scripted::new(report(1.5, 2.0, bound, false));
    let r = discharge_with(&d, &mut b, &fem_opts());
    for o in &r.results {
        assert_eq!(o.status, Status::Indeterminate, "{}", o.detail);
        assert_eq!(o.code, Some("W0805"));
        assert!(
            !o.detail.contains("  "),
            "no leaked indentation: {}",
            o.detail
        );
    }
    // A safety factor from an upper-bound stress is a LOWER bound; the deflection an
    // UPPER bound (review finding 4).
    assert!(
        r.results[0].detail.contains("mesh-limited LOWER bound"),
        "{}",
        r.results[0].detail
    );
    assert!(
        r.results[1].detail.contains("mesh-limited UPPER bound"),
        "{}",
        r.results[1].detail
    );
    // Passing on an upper bound is a sound PASS (the bound is on the safe side).
    let mut b = Scripted::new(report(3.0, 1.0, bound, false));
    let r = discharge_with(&d, &mut b, &fem_opts());
    assert!(r.is_all_pass(), "{:#?}", r.results);
    assert!(r.results[0].detail.contains("mesh-limited upper bound"));
}

#[test]
fn an_indeterminate_case_carries_its_reason_and_code() {
    let d = accepted(&beam_src("", ""));
    let cases: Vec<(FemIndeterminate, &str, &str)> = vec![
        (
            FemIndeterminate::ToolMissing {
                tool: FemTool::Gmsh,
                searched: "DATUM_GMSH=/nonexistent".into(),
                hint: "apt install libgmsh-dev".into(),
            },
            "W0801",
            "apt install libgmsh-dev",
        ),
        (
            FemIndeterminate::Timeout {
                stage: datum_core::geom::FemStage::Solve,
                limit: Duration::from_secs(600),
            },
            "W0803",
            "larger mesh size",
        ),
        (
            FemIndeterminate::ElementCap {
                count: 2_000_000,
                cap: 1_000_000,
                estimated: true,
            },
            "W0803",
            "element cap",
        ),
        (
            FemIndeterminate::MeshFailed {
                detail: "boom".into(),
            },
            "W0804",
            "gmsh meshing failed",
        ),
        (
            FemIndeterminate::NoKernel {
                detail: "no OCCT".into(),
            },
            "W0801",
            "OCCT",
        ),
        (
            FemIndeterminate::RegionUnderResolved {
                kind: FemRegionKind::Force,
                name: "tip".into(),
                member: None,
                exact_area: 4.0,
                selected_area: None,
                mesh_size: 2.5,
            },
            "W0806",
            "a mesh size below about a third of the region's width",
        ),
        // An assembly member's share of a region the mesh misses names the member.
        (
            FemIndeterminate::RegionUnderResolved {
                kind: FemRegionKind::Force,
                name: "tip".into(),
                member: Some("up".into()),
                exact_area: 0.06,
                selected_area: None,
                mesh_size: 5.0,
            },
            "W0806",
            "force region `tip` covers 0.060 mm² of member `up` but the mesh (h = 5.000 mm) \
             has no surface facet in it",
        ),
        // A fastener the mesh could not preload: nothing of the case is a measurement.
        (
            FemIndeterminate::PreloadNotApplied {
                fastener: "screw-1".into(),
                detail: "the free shank (1.600 mm between the head and the hole) is shorter \
                         than half an element"
                    .into(),
                mesh_size: 4.0,
            },
            "W0809",
            "fastener `screw-1` got no preload at h = 4.000 mm",
        ),
    ];
    for (i, code, needle) in cases {
        let mut b = Scripted::new(FemOutcome::Indeterminate(Box::new(i)));
        let r = discharge_with(&d, &mut b, &fem_opts());
        for o in &r.results {
            assert_eq!(o.status, Status::Indeterminate);
            assert_eq!(o.code, Some(code), "{}", o.detail);
            assert!(o.detail.contains(needle), "{} lacks {needle}", o.detail);
        }
    }
}

#[test]
fn an_under_resolved_region_is_indeterminate_w0806_at_the_region() {
    let d = accepted(&beam_src("", ""));
    let tip_span = d.fem_cases[0].forces[0].span;
    let mut b = Scripted::new(FemOutcome::Indeterminate(Box::new(
        FemIndeterminate::RegionUnderResolved {
            kind: FemRegionKind::Force,
            name: "tip".into(),
            member: None,
            exact_area: 100.0,
            selected_area: Some(20.0),
            mesh_size: 4.0,
        },
    )));
    let r = discharge_with(&d, &mut b, &fem_opts());
    assert!(!r.has_hard_failure(), "a real region is never a hard FAIL");
    for o in &r.results {
        assert_eq!(o.status, Status::Indeterminate);
        assert_eq!(o.code, Some("W0806"));
        assert_eq!(o.span, tip_span, "the caret sits on the region to resolve");
        assert!(
            o.detail
                .contains("20.000 mm² for an exact overlap of 100.000 mm²"),
            "{}",
            o.detail
        );
    }
}

#[test]
fn a_cache_warning_is_a_note_never_a_failure() {
    let d = accepted(&beam_src("", ""));
    let mut outcome = report(3.0, 1.0, FemBound::Settled, false);
    if let FemOutcome::Measured(r) = &mut outcome {
        r.run.cache_warning = Some("cannot write /ro/cache: read-only file system".into());
    }
    let mut b = Scripted::new(outcome);
    let r = discharge_with(&d, &mut b, &fem_opts());
    assert!(r.is_all_pass(), "{:#?}", r.results);
    assert_eq!(
        r.notes,
        vec!["load case `bend`: result cache: cannot write /ro/cache: read-only file system"]
    );
}

#[test]
fn an_invalid_case_is_a_hard_fail_with_its_e_code_at_the_region() {
    let src = beam_src("", "");
    let d = accepted(&src);
    let tip_span = d.fem_cases[0].forces[0].span;
    let invalid: Vec<(FemInvalid, &str)> = vec![
        (
            FemInvalid::EmptyRegion {
                kind: FemRegionKind::Force,
                name: "tip".into(),
            },
            "E0806",
        ),
        (
            FemInvalid::BadRegion {
                kind: FemRegionKind::Force,
                name: "tip".into(),
                detail: "open".into(),
            },
            "E0807",
        ),
        (
            FemInvalid::LoadAbsorbedByFixture {
                name: "tip".into(),
                applied_fraction: 0.5,
            },
            "E0808",
        ),
        (
            FemInvalid::Unconstrained {
                component: 1,
                elements: 10,
                location: [0.0; 3],
            },
            "E0809",
        ),
        (FemInvalid::ExclusionCoversModel { distance: 9.0 }, "E0810"),
    ];
    for (e, code) in invalid {
        let region_defect = matches!(
            e,
            FemInvalid::EmptyRegion { .. }
                | FemInvalid::BadRegion { .. }
                | FemInvalid::LoadAbsorbedByFixture { .. }
        );
        let mut b = Scripted::new(FemOutcome::Invalid(e));
        let r = discharge_with(&d, &mut b, &fem_opts());
        assert!(r.has_hard_failure());
        for o in &r.results {
            assert_eq!(o.status, Status::Fail);
            assert_eq!(o.code, Some(code));
            assert!(o.measured.is_none(), "never a number for a defective case");
            if region_defect {
                assert_eq!(o.span, tip_span, "the caret sits on the region to fix");
            } else {
                assert_eq!(o.span, d.fem_cases[0].span);
            }
        }
    }
}

#[test]
fn simulate_runs_every_case_once_and_discharges_from_the_runs() {
    let d = accepted(&beam_src(
        "let twist = load_case(body, [fixture(root)], [force(tip, (0N, 5N, 0N))], 2mm);",
        "",
    ));
    let mut b = Scripted::new(report(3.0, 1.0, FemBound::Settled, false));
    let runs = run_fem_cases(&d, &mut b, &[], &FemRunOptions::default());
    assert_eq!(runs.len(), 2);
    assert_eq!(b.calls.get(), 2);
    assert_eq!(runs[0].case, "bend");
    assert_eq!(runs[1].case, "twist");
    assert_eq!(runs[0].part, "body");
    assert_eq!(runs[0].material, "PETG");
    assert!(
        runs[0]
            .print
            .starts_with("fdm: 3 × 0.45 mm walls, 40 % infill"),
        "{}",
        runs[0].print
    );
    assert!(matches!(
        runs[0].outcome,
        FemRunOutcome::Outcome(FemOutcome::Measured(_))
    ));
    assert_eq!(b.seen[1].mesh.size, Some(2.0));
    let r = discharge_fem(&d, &runs);
    assert_eq!(r.results.len(), 2, "only the FEM obligations");
    assert!(r.is_all_pass());
}

#[test]
fn the_stub_backend_is_indeterminate_never_a_number() {
    let d = accepted(&beam_src("", ""));
    let mut b = StubBackend::new();
    let r = discharge_with(&d, &mut b, &fem_opts());
    for o in &r.results {
        assert_eq!(o.status, Status::Indeterminate);
        assert_eq!(o.code, Some("W0801"), "{}", o.detail);
    }
}

// ---- concat -------------------------------------------------------------------------

#[test]
fn concat_joins_lists_in_order() {
    let d = accepted(
        "fn main() {\n    let a = [1mm, 2mm];\n    let c = concat(a, [3mm], [i * 1mm for i in 4..6]);\n    \
         emit box(c[4], len(c) * 1mm, c[0] + c[2]);\n}\n",
    );
    let dump = format!("{:?}", d.shapes[0].kind);
    assert!(dump.contains("value: 5.0"), "{dump}");
    assert!(dump.contains("value: 4.0"), "{dump}");
}

#[test]
fn concat_errors_are_localized() {
    let wrap =
        |e: &str| format!("fn main() {{\n    let x = {e};\n    emit box(1mm, 1mm, 1mm);\n}}\n");
    rejected_with(&wrap("concat([1mm])"), "E0118");
    rejected_with(&wrap("concat([1mm], 2mm)"), "E0118");
    rejected_with(&wrap("concat([1mm], [2deg])"), "E0114");
    rejected_with(
        &wrap("concat([i for i in 0..60000], [i for i in 0..60000])"),
        "E0497",
    );
    // A list of solids joins with a list of parts.
    let d = accepted(
        "fn main() {\n    let a = box(1mm, 1mm, 1mm);\n    let b = box(2mm, 2mm, 2mm);\n    \
         let parts = concat([a], [assembly(b)]);\n    emit assembly(..parts);\n}\n",
    );
    assert!(!d.parts.is_empty());
}

// ---- W4b review: false-PASS paths --------------------------------------------------

#[test]
fn only_the_provable_comparison_directions_are_accepted() {
    // A safe-side envelope proves `safety_factor >=` and `max_deflection <=` only. The
    // probe: `max_deflection >= 4.1mm` PASSed on a 4.22 mm upper bound the refined mesh
    // (3.97 mm) contradicts; `==` and `safety_factor <=` had the same hole.
    for bad in [
        "obligation(max_deflection(body, bend) >= 4.1mm, fdm);",
        "obligation(max_deflection(body, bend) > 4.1mm, fdm);",
        "obligation(max_deflection(body, bend) == 4.22mm, fdm);",
        "obligation(safety_factor(body, bend) <= 3.0, fdm);",
        "obligation(safety_factor(body, bend) < 3.0, fdm);",
        "obligation(safety_factor(body, bend) == 2.5, fdm);",
        "obligation(4.1mm <= max_deflection(body, bend), fdm);",
        "obligation(3.0 >= safety_factor(body, bend), fdm);",
    ] {
        let r = rejected_with(&beam_src(bad, ""), "E0805");
        let d = r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("E0805"))
            .unwrap();
        assert!(
            d.message.contains("cannot be proven by FEM"),
            "{bad}: {}",
            d.message
        );
        assert!(
            d.message.contains("LOWER bound") || d.message.contains("UPPER bound"),
            "{bad}: {}",
            d.message
        );
    }
    // The provable forms, either way round, compile.
    accepted(&beam_src(
        "obligation(safety_factor(body, bend) > 1.5, fdm);\n    \
         obligation(2.0 <= safety_factor(body, bend), fdm);\n    \
         obligation(max_deflection(body, bend) < 3mm, fdm);\n    \
         obligation(3mm >= max_deflection(body, bend), fdm);",
        "",
    ));
}

#[test]
fn discharge_never_decides_an_unprovable_direction() {
    // Defense in depth behind E0805: a predicate built around the evaluator (here by
    // editing the IR) is INDETERMINATE, never a PASS.
    let mut d = accepted(&beam_src("", ""));
    for o in &mut d.obligations {
        let p = o.predicate.as_mut().unwrap();
        p.op = match p.op {
            CompareOp::Ge => CompareOp::Le,
            _ => CompareOp::Ge,
        };
    }
    let mut b = Scripted::new(report(3.0, 1.0, FemBound::Settled, false));
    let r = discharge_with(&d, &mut b, &fem_opts());
    for o in &r.results {
        assert_eq!(o.status, Status::Indeterminate, "{}", o.detail);
        assert!(o.detail.contains("cannot be proven by FEM"), "{}", o.detail);
    }
}

#[test]
fn forces_cancelling_on_one_region_are_e0802_but_not_across_regions() {
    // The probe: ±500 N on `tip` gave SF 2.26e16 and zero deflection — both PASS.
    let src = beam_src("", "").replace(
        "[force(tip, (0N, 0N, -50N))]",
        "[force(tip, (0N, 0N, -500N)), force(tip, (0N, 0N, 500N))]",
    );
    let r = rejected_with(&src, "E0802");
    assert!(
        r.diagnostics.iter().any(|d| d
            .message
            .contains("`tip` + `tip-2` act on ONE region and cancel")),
        "{:#?}",
        r.diagnostics
    );
    // Opposite forces on DIFFERENT regions are a legal (self-equilibrated) case.
    accepted(&beam_src(
        "let mid = move(box(1mm, 20mm, 20mm), 30mm, -5mm, -5mm);\n    \
         let squeeze = load_case(body, [fixture(root)], \
         [force(tip, (0N, 0N, -50N)), force(mid, (0N, 0N, 50N))]);",
        "",
    ));
}

#[test]
fn a_numerically_zero_response_under_load_is_indeterminate_never_a_pass() {
    // Cancelling loads the check cannot see (coincident regions): the analysis measures
    // ~0 stress and ~0 deflection under a 0.5 MPa traction — never a PASS.
    let d = accepted(&beam_src("", ""));
    let mut outcome = report(2.26e16, 0.0, FemBound::Settled, false);
    if let FemOutcome::Measured(r) = &mut outcome {
        r.max_von_mises.value = 2.2e-15;
        r.max_interlayer.value = 1.0e-15;
    }
    let mut b = Scripted::new(outcome);
    let r = discharge_with(&d, &mut b, &fem_opts());
    assert!(!r.is_all_pass());
    for o in &r.results {
        assert_eq!(o.status, Status::Indeterminate, "{}", o.detail);
        assert_eq!(o.code, Some("W0804"));
        assert!(o.detail.contains("numerically zero"), "{}", o.detail);
    }
}

#[test]
fn a_loaded_part_without_a_process_is_e0812_a_machined_one_is_solid() {
    // The probe: without `process fdm;` the beam was analysed 100 % solid (SF 1.32
    // instead of 0.87, the unsafe side).
    let src = beam_src("", "").replace("process fdm { infill: 0.4, perimeters: 3 };", "");
    let r = rejected_with(&src, "E0812");
    let d = r
        .diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some("E0812"))
        .unwrap();
    assert!(d.message.contains("`process fdm;`"), "{}", d.message);
    assert!(d.message.contains("`part.process = fdm;`"), "{}", d.message);
    // A part given its process directly is fine.
    let src =
        beam_src("", "b.process = fdm;").replace("process fdm { infill: 0.4, perimeters: 3 };", "");
    accepted(&src);
    // A resolved non-FDM process is analysed as fully solid.
    let src = beam_src("", "b.process = cnc_mill;")
        .replace("process fdm { infill: 0.4, perimeters: 3 };", "")
        .replace("b.material = petg;", "b.material = aluminium_6061;");
    let d = accepted(&src);
    let mut b = Scripted::new(report(3.0, 1.0, FemBound::Settled, false));
    let runs = run_fem_cases(&d, &mut b, &[], &FemRunOptions::default());
    assert_eq!(runs[0].print, "solid (cnc_mill)");
    assert_eq!(b.seen[0].print.infill, 1.0);
}

#[test]
fn doubling_nested_lists_with_concat_is_e0300_fast() {
    // W3a review probe on the merged tree: every copied cell is fuel, at every nesting
    // level, so repeated doubling of a list of 4000-element lists, and a comprehension
    // copying a big list per element, stop at E0300 long before memory runs out.
    let mut body = String::from("let a = [i for i in 0..4000];\n    let l0 = [a, a];\n");
    for k in 1..25 {
        body.push_str(&format!("    let l{k} = concat(l{}, l{});\n", k - 1, k - 1));
    }
    for src in [
        format!("fn main() {{\n    {body}    emit box(1mm, 1mm, 1mm);\n}}\n"),
        "fn main() {\n    let a = [i for i in 0..60000];\n    let big = [a for j in 0..4096];\n    \
         emit box(1mm, 1mm, 1mm);\n}\n"
            .to_string(),
        "fn main() {\n    let a = [i for i in 0..4000];\n    let big = [a for j in 0..100];\n    \
         let x = concat(big, big, big, big, big, big, big, big);\n    \
         emit box(1mm, 1mm, 1mm);\n}\n"
            .to_string(),
    ] {
        let start = std::time::Instant::now();
        rejected_with(&src, "E0300");
        assert!(
            start.elapsed() < std::time::Duration::from_secs(30),
            "E0300 must be fast: {:?}",
            start.elapsed()
        );
    }
}
