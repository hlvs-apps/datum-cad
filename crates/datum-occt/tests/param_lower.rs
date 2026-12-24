//! The PART lowering (`datum_param::lower`) over the whole example corpus: every
//! configurable function of every example that returns a solid is lowered on the OCCT
//! backend, and
//!
//! - the lowering succeeds and the model validates;
//! - every IR number the model carries evaluates, at the default point and at every point
//!   `check_bindings` moved a parameter to, to the re-compiled IR's number (a tracked one
//!   within 1e-9 relative; a constant / frozen one at the default point);
//! - the lowering is deterministic (lowered twice: the same model);
//! - the model's geometry (`datum_param::replay`) equals datum's own build of the part
//!   (volume, area, tight box, centroid within 1e-6 relative) at the default point and at
//!   a point that moves every parameter the model follows. No construct has an allowance:
//!   a `circle_profile` is the exact circle and a `rounded_rect_profile` its exact lines
//!   and quarter arcs in datum and in the model alike (the rounded rectangle, which no
//!   example uses parametrically, has its own inline cases).
//!
//! `--nocapture` prints the per-case table.

#[macro_use]
#[path = "../../datum-cli/tests/in_parts/mod.rs"]
mod in_parts;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use datum_core::param::check::{check_bindings, DependencyReport};
use datum_core::param::slots::slot_value;
use datum_core::param::{compile_parametric, ExprEval, ParamKind, ParametricCompile};
use datum_core::pipeline::CompileInput;
use datum_core::units::Quantity;
use datum_occt::OcctBackend;
use datum_param::lower::cx::LowerCx;
use datum_param::lower::part::lower_part;
use datum_param::model::*;
use datum_param::replay::{
    check_against_datum, DatumMapping, DatumSource, Measures, REPLAY_TOLERANCE,
};

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn backend() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    b
}

/// Every `.datum` file and module directory under `dir`, sorted.
fn inputs_under(dir: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    let mut work = vec![dir.to_path_buf()];
    while let Some(dir) = work.pop() {
        let Ok(rd) = std::fs::read_dir(&dir) else {
            continue;
        };
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                out.push(p.clone());
                work.push(p);
            } else if p.extension().is_some_and(|x| x == "datum") {
                out.push(p);
            }
        }
    }
    out.sort();
    out
}

/// Every function of `path` `datum configure` can run without a pin.
fn configurable_fns(path: &Path) -> Vec<String> {
    let loaded = datum_core::module::load(path);
    if loaded.has_errors() {
        return Vec::new();
    }
    loaded
        .program
        .iter()
        .filter_map(|item| match item {
            datum_core::ast::Item::Fn(f) => Some(f.name.node.clone()),
            _ => None,
        })
        .filter(|name| {
            datum_core::configure::discover_args(&loaded.program, name)
                .is_ok_and(|m| !m.rows.iter().any(|r| r.is_required()))
        })
        .collect()
}

/// One lowered case.
struct Lowered {
    model: ParamModel,
    slots: BTreeMap<datum_core::param::Slot, ExprId>,
    diagnostics: Vec<datum_core::diag::Diagnostic>,
}

fn lower(c: &ParametricCompile, r: &DependencyReport, name: &str) -> Result<Lowered, String> {
    let mut b = backend();
    let root = c.root.ok_or("no root")?;
    let mut cx = LowerCx::new(c, r, &mut b, name).map_err(|d| format!("{d:?}"))?;
    let comp = cx.builder.component(name, ComponentRole::Made);
    lower_part(&mut cx, comp, root).map_err(|d| {
        d.iter()
            .map(|d| format!("{:?}: {}", d.code, d.message))
            .collect::<Vec<_>>()
            .join("; ")
    })?;
    let slots = cx.slot_exprs().clone();
    let (model, diagnostics) = cx.finish().map_err(|d| format!("{d:?}"))?;
    Ok(Lowered {
        model,
        slots,
        diagnostics,
    })
}

/// The points `check_bindings` moved each free parameter to.
fn moved_points(
    c: &ParametricCompile,
    r: &DependencyReport,
) -> Vec<(String, BTreeMap<String, Quantity>)> {
    let Some(rec) = c.record() else {
        return Vec::new();
    };
    let base = rec.point();
    let mut out = Vec::new();
    for p in &r.params {
        let (Some(step), Some(decl)) = (p.step, rec.param(&p.name)) else {
            continue;
        };
        if !matches!(decl.kind, ParamKind::Free { .. }) {
            continue;
        }
        let mut pt = base.clone();
        pt.insert(
            p.name.clone(),
            Quantity::new(decl.value.value + step, decl.value.dim),
        );
        out.push((p.name.clone(), pt));
    }
    out
}

/// The model's carried numbers against the re-compiled IR at `point` (tracked ones
/// only away from the default point).
fn check_numbers(
    input: CompileInput<'_>,
    f: &str,
    low: &Lowered,
    point: &BTreeMap<String, Quantity>,
    default: bool,
) -> Result<usize, String> {
    let c = compile_parametric(input, Some(f), point);
    let design = c.design.as_ref().ok_or("does not recompile")?;
    let mut ev = ExprEval::new(&low.model.arena, point);
    let mut n = 0;
    for (slot, id) in &low.slots {
        let tracked = !low.model.arena.reads(*id).is_empty();
        if !default && !tracked {
            continue;
        }
        let want = slot_value(design, slot).ok_or_else(|| format!("{slot} missing"))?;
        let got = ev.value(*id).map_err(|e| format!("{slot}: {e}"))?;
        let d = (got.value - want.value).abs();
        if d > 1e-12 && d > 1e-9 * want.value.abs().max(got.value.abs()) {
            return Err(format!(
                "{slot}: model {} vs IR {} ({})",
                got.value,
                want.value,
                low.model.arena.display(*id)
            ));
        }
        n += 1;
    }
    Ok(n)
}

/// The free parameters the model FOLLOWS (no frozen body ignores it, no fixed number
/// depends on it, not structural).
fn followed(model: &ParamModel) -> Vec<String> {
    let mut ignored: Vec<&str> = Vec::new();
    for c in &model.components {
        for f in &c.features {
            if let FeatureKind::Frozen(fz) = &f.kind {
                ignored.extend(fz.ignores.iter().map(String::as_str));
            }
        }
    }
    for fx in &model.fixed {
        ignored.extend(fx.depends_on.iter().map(String::as_str));
    }
    model
        .params
        .iter()
        .filter(|p| {
            matches!(p.role, ParamRole::Free { .. })
                && !p.structural
                && !ignored.contains(&p.name.as_str())
        })
        .map(|p| p.name.clone())
        .collect()
}

/// The quantities of `replay` that differ from `datum` beyond [`REPLAY_TOLERANCE`]
/// (1e-6 relative).
fn differences(datum: &Measures, replay: &Measures) -> Vec<String> {
    datum
        .differences(replay)
        .into_iter()
        .filter(|(.., rel)| rel.is_nan() || *rel > REPLAY_TOLERANCE)
        .map(|(name, d, r, rel)| format!("{name}: datum {d} vs model {r} (relative {rel:.3e})"))
        .collect()
}

/// Whether datum compiles and builds function `f` at `point`.
fn datum_builds(input: CompileInput<'_>, f: &str, point: &BTreeMap<String, Quantity>) -> bool {
    let c = compile_parametric(input, Some(f), point);
    match (c.design.as_ref(), c.root) {
        (Some(d), Some(root)) => datum_core::geom::lower_shape_to(d, &mut backend(), root).is_ok(),
        _ => false,
    }
}

fn model_counts(m: &ParamModel) -> (usize, usize, usize) {
    let mut features = 0;
    let mut frozen = 0;
    for c in &m.components {
        for f in &c.features {
            if matches!(f.kind, FeatureKind::Frozen(_)) {
                frozen += 1;
            } else if !matches!(f.kind, FeatureKind::Sketch(_)) {
                features += 1;
            }
        }
    }
    (features, frozen, m.fixed.len())
}

/// The model's geometry (`datum_param::replay`) against datum's own build of `f` at the
/// default point and at a point that moves every parameter the model follows (by its
/// checked step, else against it — a point datum itself must build), 1e-6 relative; a
/// difference or a failed comparison is a problem. Returns the comparisons made.
#[allow(clippy::too_many_arguments)]
fn check_geometry(
    input: CompileInput<'_>,
    f: &str,
    c: &ParametricCompile,
    r: &DependencyReport,
    low: &Lowered,
    root: datum_core::ir::ShapeId,
    case: &str,
    problems: &mut Vec<String>,
) -> usize {
    let default = c.record().map(|r| r.point()).unwrap_or_default();
    let follow = followed(&low.model);
    let mut points = vec![default.clone()];
    let moved: Vec<(String, BTreeMap<String, Quantity>)> = moved_points(c, r)
        .into_iter()
        .filter(|(p, _)| follow.contains(p))
        .collect();
    // Candidates: all at once (with, then against the steps), then one at a time — the
    // first inside the model's region (its guards hold) that datum builds.
    let mut candidates = Vec::new();
    for sign in [1.0, -1.0] {
        if moved.is_empty() {
            break;
        }
        let mut all = default.clone();
        for (p, pt) in &moved {
            let (d, m) = (default[p], pt[p]);
            all.insert(
                p.clone(),
                Quantity::new(d.value + sign * (m.value - d.value), d.dim),
            );
        }
        candidates.push(all);
    }
    candidates.extend(moved.iter().map(|(_, pt)| pt.clone()));
    if let Some(pt) = candidates
        .into_iter()
        .find(|pt| low.model.evaluate(pt).is_valid() && datum_builds(input, f, pt))
    {
        points.push(pt);
    }
    let mapping = DatumMapping {
        components: vec![(ComponentId(0), root)],
        occurrences: Vec::new(),
        ..DatumMapping::default()
    };
    let mut b = backend();
    let source = DatumSource {
        input,
        function: Some(f),
    };
    let mut geometry = 0;
    for cmp in check_against_datum(&low.model, source, &mapping, &points, &mut b) {
        match &cmp.outcome {
            Ok((d, m)) => {
                geometry += 1;
                let diffs = differences(d, m);
                if !diffs.is_empty() {
                    problems.push(format!(
                        "{case}: point {} {}: {}",
                        cmp.point,
                        cmp.site,
                        diffs.join("; ")
                    ));
                }
            }
            Err(e) if cmp.point > 0 && e.contains("structural") => {}
            // A design whose own shape datum cannot measure (an empty compound of a
            // rejected assembly) is no part to compare.
            Err(e) if e.starts_with("measuring datum's shape") => {
                println!("{case}: skipped: {e}");
            }
            Err(e) => problems.push(format!("{case}: point {} {}: {e}", cmp.point, cmp.site)),
        }
    }
    geometry
}

/// How many parts certainly lower in some of the files.
const PARTS_OF: [(&str, usize); 9] = [
    ("examples/bayonet_mount.datum", 5),
    ("examples/glued_assembly.datum", 3),
    ("examples/path_rail_drive.datum", 1),
    ("examples/stand_in_chain.datum", 1),
    ("examples/sub_assembly.datum", 4),
    (
        "crates/datum-cli/tests/golden/positive/w3a_modeling_vocabulary.datum",
        5,
    ),
    ("crates/datum-param/tests/acceptance/loft.datum", 1),
    ("crates/datum-param/tests/acceptance/pegboard.datum", 1),
    (
        "crates/datum-param/tests/acceptance/raised_letters.datum",
        1,
    ),
];

/// Every example, every accepted golden fixture, every Fusion acceptance source.
fn lowers_and_reproduces(part: usize, parts: usize) {
    let mut cases = inputs_under(&workspace().join("examples"));
    cases.extend(inputs_under(
        &workspace().join("crates/datum-cli/tests/golden/positive"),
    ));
    cases.extend(inputs_under(
        &workspace().join("crates/datum-param/tests/acceptance"),
    ));
    for (file, _) in PARTS_OF {
        assert!(cases.contains(&workspace().join(file)), "{file} is no case");
    }
    in_parts::check_part("part lowering", &cases, part, parts, |_, path| {
        let mut problems = Vec::new();
        let lowered = parts_of(path, &mut problems);
        let known = PARTS_OF.iter().find(|(f, _)| workspace().join(f) == path);
        let least = known.map_or(0, |k| k.1);
        if lowered < least {
            problems.push(format!("only {lowered} of {least} parts lowered"));
        }
        problems
    });
}

check_in_parts!(
    every_example_part_lowers_to_a_model_that_reproduces_datum,
    lowers_and_reproduces
);

/// Lowers every part `path` can configure and checks its model; returns how many there are.
fn parts_of(path: &Path, problems: &mut Vec<String>) -> usize {
    let mut parts = 0;
    let rel = path.strip_prefix(workspace()).unwrap_or(path).display();
    for f in configurable_fns(path) {
        let input = CompileInput::Path(path);
        let c = compile_parametric(input, Some(&f), &BTreeMap::new());
        let Some(root) = c.root else {
            continue;
        };
        if c.design.is_none() {
            continue;
        }
        // datum must build the part itself (a fragment that only an assembly
        // completes is no part).
        {
            let mut b = backend();
            let design = c.design.as_ref().unwrap();
            if datum_core::geom::lower_shape_to(design, &mut b, root).is_err() {
                continue;
            }
        }
        let r = check_bindings(input, Some(&f), &BTreeMap::new());
        if r.has_internal_errors() || r.function.is_none() {
            continue;
        }
        let case = format!("{rel} :: {f}");
        let low = match lower(&c, &r, &f) {
            Ok(l) => l,
            Err(e) => {
                problems.push(format!("{case}: lowering failed: {e}"));
                continue;
            }
        };
        parts += 1;
        let (nf, nz, nx) = model_counts(&low.model);
        // The Fusion writer builds every lowered model.
        {
            use datum_param::target::{EmitOptions, ParamTarget, Scope};
            let options = EmitOptions {
                scope: Scope::Component(ComponentId(0)),
                ..EmitOptions::default()
            };
            if let Err(e) = datum_param::targets::fusion::FusionTarget.emit(&low.model, &options) {
                problems.push(format!("{case}: the Fusion writer refuses the model: {e}"));
            }
        }
        // Deterministic: the same model again.
        match lower(&c, &r, &f) {
            Ok(again) if again.model == low.model && again.diagnostics == low.diagnostics => {}
            Ok(_) => problems.push(format!("{case}: a second lowering differs")),
            Err(e) => problems.push(format!("{case}: the second lowering failed: {e}")),
        }
        // Numbers: the default point and every moved point.
        let mut numbers = 0;
        let default = c.record().map(|r| r.point()).unwrap_or_default();
        match check_numbers(input, &f, &low, &default, true) {
            Ok(n) => numbers = n,
            Err(e) => problems.push(format!("{case}: at the default point: {e}")),
        }
        for (p, pt) in moved_points(&c, &r) {
            if let Err(e) = check_numbers(input, &f, &low, &pt, false) {
                problems.push(format!("{case}: `{p}` moved: {e}"));
            }
        }
        let follow = followed(&low.model);
        let compared = check_geometry(input, &f, &c, &r, &low, root, &case, problems);
        let why: Vec<&str> = low
            .diagnostics
            .iter()
            .filter(|d| d.code.as_deref() == Some("W0910"))
            .map(|d| d.message.as_str())
            .collect();
        println!(
            "{case}: {nf} features, {nz} frozen, {nx} fixed, {numbers} numbers checked, \
             {compared} geometry comparisons, follows [{}]{}",
            follow.join(", "),
            if why.is_empty() {
                String::new()
            } else {
                format!("\n    {}", why.join("\n    "))
            }
        );
    }
    parts
}

/// `rounded_rect_profile` through every consumer the lowering makes parametric — the
/// model sketches the exact lines and quarter arcs and datum's kernel builds the same
/// exact outline, so they agree within the plain 1e-6 at the default point and at a moved
/// one (no example in the corpus uses one parametrically).
#[test]
fn a_rounded_rect_profile_lowers_to_the_exact_outline_datum_builds() {
    const SOURCES: &[(&str, &str)] = &[
        (
            "slot",
            "fn slot(w: Length = 40mm, h: Length = 20mm, r: Length = 9mm, t: Length = 10mm) \
             -> Solid { return extrude(rounded_rect_profile(w, h, r), t, datum_z()); }",
        ),
        (
            "stadium",
            "fn stadium(w: Length = 40mm, h: Length = 20mm, t: Length = 4mm) -> Solid { \
             return extrude(rounded_rect_profile(w, h, h / 2), t, datum_z()); }",
        ),
        (
            "grown",
            "fn grown(w: Length = 40mm, r: Length = 3mm, d: Length = 1.5mm) -> Solid { \
             return extrude(offset_profile(rounded_rect_profile(w, 20mm, r), d), 2mm, \
             datum_z()); }",
        ),
        (
            "ring",
            "fn ring(w: Length = 10mm, r: Length = 2mm, off: Length = 20mm) -> Solid { \
             return revolve(rounded_rect_profile(w, 6mm, r), 360deg, off); }",
        ),
        (
            "elbow",
            "fn elbow(w: Length = 6mm, bend: Length = 30mm) -> Solid { \
             return sweep(rounded_rect_profile(w, 3mm, 1mm), arc_path(bend, 90deg)); }",
        ),
    ];
    let mut problems = Vec::new();
    for (f, body) in SOURCES {
        let src = format!("fn main() {{ process fdm; emit {f}(); }}\n{body}\n");
        let input = CompileInput::Source(&src);
        let c = compile_parametric(input, Some(f), &BTreeMap::new());
        let root = c
            .root
            .unwrap_or_else(|| panic!("{f}: no root: {:?}", c.diagnostics));
        let r = check_bindings(input, Some(f), &BTreeMap::new());
        let low = lower(&c, &r, f).unwrap_or_else(|e| panic!("{f}: lowering failed: {e}"));
        assert_eq!(model_counts(&low.model).1, 0, "{f}: a frozen body");
        assert!(
            !followed(&low.model).is_empty(),
            "{f}: follows no parameter"
        );
        let n = check_geometry(input, f, &c, &r, &low, root, f, &mut problems);
        assert_eq!(n, 2, "{f}: the default and a moved point are compared");
    }
    assert!(problems.is_empty(), "{}", problems.join("\n"));
}

/// One segment-path case: (function, planar runs, source, the changed parameters).
type PathCase = (
    &'static str,
    usize,
    &'static str,
    Vec<(&'static str, Quantity)>,
);

fn path_cases() -> Vec<PathCase> {
    let (mm, deg) = (Quantity::mm, |a: f64| Quantity::rad(a.to_radians()));
    vec![
        (
            "level",
            1,
            "fn level(l: Length = 20mm, r: Length = 15mm, a: Angle = 70deg, w: Length = 4mm) \
             -> Solid { let p = segment_path((5mm, l / 4, 3mm), 25deg, [path_line(l), \
             path_turn(r, a), path_line(12mm)]); return sweep(rect_profile(w, 2mm), p); }",
            vec![
                ("l", mm(33.0)),
                ("r", mm(9.0)),
                ("a", deg(195.0)),
                ("w", mm(6.0)),
            ],
        ),
        (
            "right",
            1,
            "fn right(r: Length = 15mm, a: Angle = 200deg, h: Angle = -30deg) -> Solid { \
             let p = segment_path((0mm, 0mm, 0mm), h, [path_line(9mm), path_turn(r, -a), \
             path_turn(2 * r, 40deg)]); return sweep(polygon_profile([(0mm, 0mm), (3mm, 0mm), \
             (0mm, 2mm)]), p); }",
            vec![("r", mm(21.0)), ("a", deg(75.0)), ("h", deg(100.0))],
        ),
        (
            "ramp",
            1,
            "fn ramp(r: Length = 30mm, a: Angle = 35deg, l: Length = 25mm) -> Solid { \
             let p = segment_path((1mm, 2mm, 3mm), 50deg, [path_bend(r, a), path_line(l), \
             path_bend(r, -a), path_line(6mm)]); \
             return sweep(rounded_rect_profile(6mm, 4mm, 1mm), p); }",
            vec![("r", mm(18.0)), ("a", deg(80.0)), ("l", mm(4.0))],
        ),
        (
            "helter",
            4,
            "fn helter(r: Length = 20mm, a: Angle = 80deg, up: Angle = 25deg, l: Length = 18mm) \
             -> Solid { let p = segment_path((0mm, l, 0mm), -90deg, [path_line(l), \
             path_turn(r, a), path_line(5mm), path_bend(40mm, up), path_line(l), \
             path_bend(35mm, -up), path_turn(r, -a / 2), path_bend(40mm, -20deg), \
             path_bend(40mm, 20deg)]); return sweep(polygon_profile([(-2mm, 1mm), (3mm, 1mm), \
             (3mm, 4mm)]), p); }",
            vec![
                ("r", mm(31.0)),
                ("a", deg(130.0)),
                ("up", deg(50.0)),
                ("l", mm(7.0)),
            ],
        ),
    ]
}

/// A sweep along a `segment_path` without transitions is one sweep per planar run, turned and
/// moved into place and joined: the replayed solid is datum's own at the default point and at
/// one far from it — on level ground (to the right too), in a vertical plane and across both,
/// the section off the path, the start off the origin.
#[test]
fn a_segment_path_sweep_replays_datums_solid() {
    let mut problems = Vec::new();
    for (f, runs, body, changes) in path_cases() {
        let src = format!("fn main() {{ process fdm; emit {f}(); }}\n{body}\n");
        let input = CompileInput::Source(&src);
        let c = compile_parametric(input, Some(f), &BTreeMap::new());
        let root = c
            .root
            .unwrap_or_else(|| panic!("{f}: no root: {:?}", c.diagnostics));
        let r = check_bindings(input, Some(f), &BTreeMap::new());
        let low = lower(&c, &r, f).unwrap_or_else(|e| panic!("{f}: lowering failed: {e}"));
        assert!(low.diagnostics.is_empty(), "{f}: {:?}", low.diagnostics);
        let sweeps = low.model.components[0]
            .features
            .iter()
            .filter(|f| matches!(f.kind, FeatureKind::Sweep { .. }))
            .count();
        assert_eq!(sweeps, runs, "{f}");
        let default = c.record().map(|r| r.point()).unwrap_or_default();
        let mut moved = default.clone();
        for (name, value) in changes {
            assert!(moved.insert(name.to_string(), value).is_some(), "{name}");
        }
        let mapping = DatumMapping {
            components: vec![(ComponentId(0), root)],
            ..DatumMapping::default()
        };
        let source = DatumSource {
            input,
            function: Some(f),
        };
        let points = [default, moved];
        let compared = check_against_datum(&low.model, source, &mapping, &points, &mut backend());
        assert_eq!(compared.len(), 2, "{f}");
        for cmp in compared {
            match cmp.outcome {
                Ok((d, m)) => problems.extend(
                    differences(&d, &m)
                        .into_iter()
                        .map(|x| format!("{f}: point {}: {x}", cmp.point)),
                ),
                Err(e) => problems.push(format!("{f}: point {}: {e}", cmp.point)),
            }
        }
    }
    assert!(problems.is_empty(), "{}", problems.join("\n"));
}

/// Every native ellipse consumer retains the two source diameters and matches
/// datum before and after parameter edits, including a Y-major ellipse.
#[test]
fn ellipse_profiles_replay_and_emit_driving_fusion_dimensions() {
    use datum_param::target::{EmitOptions, ParamTarget, Scope};
    use datum_param::targets::fusion::{set_parameters_script, FusionTarget};

    let cases = [
        (
            "extrusion",
            "extrude(ellipse_profile(w, h), 8mm, datum_z())",
        ),
        ("ring", "revolve(ellipse_profile(h, w), 160deg, 23mm)"),
        (
            "elbow",
            "sweep(ellipse_profile(w, h), arc_path(32mm, 75deg))",
        ),
        (
            "blend",
            "loft([ellipse_profile(w, h), ellipse_profile(0.7 * w,h)], 7mm, datum_z())",
        ),
    ];
    let mut problems = Vec::new();
    for (name, body) in cases {
        let src = format!("fn main() {{ emit {name}(); }} fn {name}(w: Length = 13mm, h: Length = 7mm) -> Solid {{ return {body}; }}");
        let input = CompileInput::Source(&src);
        let args = BTreeMap::new();
        let c = compile_parametric(input, Some(name), &args);
        let r = check_bindings(input, Some(name), &args);
        let low = lower(&c, &r, name).expect("native parametric ellipse");
        assert_eq!(model_counts(&low.model).1, 0, "{name} frozen");
        assert!(
            low.model.fixed.is_empty() && low.diagnostics.is_empty(),
            "{:?}",
            low.diagnostics
        );
        assert_eq!(
            check_geometry(
                input,
                name,
                &c,
                &r,
                &low,
                c.root.unwrap(),
                name,
                &mut problems
            ),
            2
        );
        let scope = Scope::Component(ComponentId(0));
        let ts = FusionTarget
            .emit(
                &low.model,
                &EmitOptions {
                    scope: scope.clone(),
                    ..Default::default()
                },
            )
            .unwrap()
            .remove(0)
            .contents;
        for needle in [
            "sketchEllipses.add(",
            "addEllipseMajorRadiusDimension",
            "addEllipseMinorRadiusDimension",
            "majorAxisLine",
            "if((",
        ] {
            assert!(ts.contains(needle), "{name}: missing {needle}");
        }
        let set = set_parameters_script(&low.model, &args, &scope, name).unwrap();
        assert!(set.contains("ellipse major axis must remain as exported"));
        assert!(set.contains("checkGuards(GUARDS, AT"));
    }
    assert!(problems.is_empty(), "{}", problems.join("\n"));
}

/// Equal exported diameters use one circle. Independent drivers still require
/// the axis-order guard, whereas an intrinsically circular profile has no branch.
#[test]
fn circular_ellipse_exports_guard_independent_diameters() {
    use datum_param::target::Scope;
    use datum_param::targets::fusion::set_parameters_script;

    for (profile, guarded) in [
        ("ellipse_profile(w, h)", true),
        ("ellipse_profile(w, w)", false),
    ] {
        let src = format!(
            "fn main() {{ emit plate(); }}
            fn plate(w: Length = 8mm, h: Length = 8mm) -> Solid {{
                return extrude({profile}, 4mm, datum_z());
            }}"
        );
        let input = CompileInput::Source(&src);
        let args = BTreeMap::new();
        let c = compile_parametric(input, Some("plate"), &args);
        let r = check_bindings(input, Some("plate"), &args);
        let low = lower(&c, &r, "plate").expect("equal diameters");
        assert_eq!(model_counts(&low.model).1, 0);
        let ts = set_parameters_script(
            &low.model,
            &args,
            &Scope::Component(ComponentId(0)),
            "plate",
        )
        .unwrap();
        assert_eq!(
            ts.contains("ellipse major axis must remain as exported"),
            guarded
        );
        if guarded {
            assert!(ts.contains("if(({w}) == ({h}); 1; 0)"));
        }
    }
}

/// One real-Fusion acceptance case: (case, example, function, the changed parameters).
type FusionCase = (
    &'static str,
    &'static str,
    &'static str,
    Vec<(&'static str, Quantity)>,
);

/// The real-Fusion acceptance cases.
fn fusion_cases() -> Vec<FusionCase> {
    vec![
        (
            "cleat",
            "examples/profiles_trig_mirror.datum",
            "right_cleat",
            vec![
                ("lean", Quantity::rad(15f64.to_radians())),
                ("r", Quantity::mm(4.0)),
                ("depth", Quantity::mm(18.0)),
            ],
        ),
        (
            "bosses",
            "examples/circular_pattern.datum",
            "boss_circle",
            vec![
                ("count", Quantity::count(8.0)),
                ("radius", Quantity::mm(30.0)),
            ],
        ),
        (
            "bushing",
            "examples/bushing.datum",
            "bushing",
            vec![
                ("outer_d", Quantity::mm(24.0)),
                ("bore_d", Quantity::mm(10.0)),
                ("height", Quantity::mm(15.0)),
            ],
        ),
        (
            "uprights",
            "examples/fillet_edges_box.datum",
            "rounded_uprights",
            vec![("width", Quantity::mm(60.0)), ("radius", Quantity::mm(4.0))],
        ),
    ]
}

/// Writes, per real-Fusion acceptance case, into `$DATUM_FUSION_OUT`: `<case>.ts` (the
/// lowered model's build script), `<case>.set.ts` (the changed parameters), and datum's
/// own STEP of the part at the default point and at the changed values
/// (`<case>.datum.step`, `<case>.datum.set.step`) — measured with `datum inspect` against
/// Fusion's STEP exports (docs/targets/MODEL.md §6).
#[test]
#[ignore = "writes the Fusion acceptance scripts into $DATUM_FUSION_OUT"]
fn write_the_lowered_fusion_acceptance_scripts() {
    use datum_core::geom::GeometryBackend;
    use datum_param::target::{EmitOptions, ParamTarget, Scope};
    let out = PathBuf::from(std::env::var("DATUM_FUSION_OUT").expect("set DATUM_FUSION_OUT"));
    std::fs::create_dir_all(&out).expect("create the output directory");
    for (case, rel, f, changes) in fusion_cases() {
        let path = workspace().join(rel);
        let input = CompileInput::Path(&path);
        let c = compile_parametric(input, Some(f), &BTreeMap::new());
        let r = check_bindings(input, Some(f), &BTreeMap::new());
        let low = lower(&c, &r, f).unwrap_or_else(|e| panic!("{case}: {e}"));
        let scope = Scope::Component(ComponentId(0));
        let options = EmitOptions {
            stem: case.to_string(),
            scope: scope.clone(),
            report: true,
            parameters: None,
        };
        let files = datum_param::targets::fusion::FusionTarget
            .emit(&low.model, &options)
            .unwrap_or_else(|e| panic!("{case}: {e}"));
        for file in files {
            std::fs::write(out.join(&file.path), &file.contents).expect("write the script");
            println!("{case}: {} ({} bytes)", file.path, file.contents.len());
        }
        let values: BTreeMap<String, Quantity> =
            changes.iter().map(|(n, q)| (n.to_string(), *q)).collect();
        let set =
            datum_param::targets::fusion::set_parameters_script(&low.model, &values, &scope, case)
                .unwrap_or_else(|e| panic!("{case}: {e}"));
        std::fs::write(out.join(format!("{case}.set.ts")), set).expect("write the set script");
        for (suffix, point) in [("datum", BTreeMap::new()), ("datum.set", values.clone())] {
            let pc = compile_parametric(input, Some(f), &point);
            let design = pc.design.as_ref().expect("compiles");
            let mut b = backend();
            let (h, _) = datum_core::geom::lower_shape_to(design, &mut b, pc.root.expect("root"))
                .expect("lowers");
            b.write_step(h, &out.join(format!("{case}.{suffix}.step")))
                .expect("write the STEP");
        }
    }
}

#[test]
fn the_fusion_thicken_feature_tracks_a_signed_thickness_on_a_curved_patch() {
    use datum_param::target::{EmitOptions, ParamTarget};
    use datum_param::targets::fusion::FusionTarget;

    let src = "fn main() { process fdm; emit plate(); }
        fn plate(thickness: Length = 1mm) -> Solid {
            let sheet = surface_patch([
                [(0mm,0mm,0mm), (5mm,0mm,3mm), (10mm,0mm,0mm)],
                [(0mm,8mm,0mm), (5mm,8mm,3mm), (10mm,8mm,0mm)]]);
            return thicken(sheet, thickness);
        }";
    let input = CompileInput::Source(src);
    let args = BTreeMap::new();
    let c = compile_parametric(input, Some("plate"), &args);
    let report = check_bindings(input, Some("plate"), &args);
    let low = lower(&c, &report, "plate").expect("lower curved sheet and thicken separately");
    assert!(matches!(
        low.model.components[0].features.last().map(|f| &f.kind),
        Some(FeatureKind::Thicken { .. })
    ));
    let mut invalid = low.model.clone();
    let FeatureKind::Thicken {
        sheet, thickness, ..
    } = invalid.components[0].features[1].kind
    else {
        panic!("missing thicken");
    };
    invalid.components[0].features[0].kind = FeatureKind::Primitive {
        body: sheet,
        shape: Primitive::Box {
            x: thickness,
            y: thickness,
            z: thickness,
        },
    };
    assert!(invalid
        .validate()
        .unwrap_err()
        .iter()
        .any(|e| e.message.contains("surface sheet")));
    assert!(followed(&low.model).iter().any(|name| name == "thickness"));
    let script = FusionTarget
        .emit(
            &low.model,
            &EmitOptions {
                scope: datum_param::target::Scope::Component(ComponentId(0)),
                ..EmitOptions::default()
            },
        )
        .unwrap()
        .remove(0)
        .contents;
    assert!(script.contains(".features.thickenFeatures"), "{script}");
    assert!(script.contains("feature.thickness!.expression = expression;"));
    assert!(
        script.contains("thicken(root, b0_0[0], '{thickness}')"),
        "{script}"
    );
    let points =
        [1., 2., -1.].map(|d| BTreeMap::from([("thickness".to_string(), Quantity::mm(d))]));
    let mapping = DatumMapping {
        components: vec![(ComponentId(0), c.root.unwrap())],
        ..DatumMapping::default()
    };
    let source = DatumSource {
        input,
        function: Some("plate"),
    };
    let comparisons = check_against_datum(&low.model, source, &mapping, &points, &mut backend());
    assert_eq!(comparisons.len(), points.len());
    for cmp in comparisons {
        let (expected, replayed) = cmp.outcome.expect("compare the single finished body");
        let delta = differences(&expected, &replayed);
        assert!(delta.is_empty(), "{delta:?}");
    }
}

#[test]
fn patch_control_net_and_nested_uv_trims_replay_but_fusion_reports_the_base_sheet_drivers() {
    use datum_param::target::{EmitOptions, ParamTarget, Scope};
    use datum_param::targets::fusion::FusionTarget;

    let src = "fn main() { emit tile(); }
        fn tile(w: Length = 20mm, inset: Dimensionless = 0.1, wall: Length = 1mm, half: Length = w / 2) -> Solid {
            let patch = surface_patch([
                [(0mm,0mm,0mm), (half,0mm,2mm), (w,0mm,0mm)],
                [(0mm,8mm,0mm), (half,8mm,2mm), (w,8mm,0mm)]]);
            let narrow = trim_surface(patch, inset, 0.9, 0, 1);
            return thicken(trim_surface(narrow, 0.25, 0.75, 0.1, 0.8), wall);
        }";
    let args = BTreeMap::new();
    let input = CompileInput::Source(src);
    let c = compile_parametric(input, Some("tile"), &args);
    let r = check_bindings(input, Some("tile"), &args);
    let mut low = lower(&c, &r, "tile").expect("lower nested trims into one sheet");
    let features = &low.model.components[0].features;
    assert_eq!(features.len(), 2);
    let FeatureKind::SurfacePatch {
        net,
        trims,
        default_sheet,
        ..
    } = &features[0].kind
    else {
        panic!("missing sheet feature");
    };
    assert_eq!((net.len(), net[0].len(), trims.len()), (2, 3, 2));
    assert_eq!(default_sheet.loose_faces.len(), 1);
    assert_eq!(default_sheet.faces.len(), 1);
    let warning = low
        .diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some("W0910"))
        .unwrap();
    assert!(
        warning.message.contains("w, inset") && !warning.message.contains("wall"),
        "{warning:?}"
    );

    let script = FusionTarget
        .emit(
            &low.model,
            &EmitOptions {
                scope: Scope::Component(ComponentId(0)),
                ..Default::default()
            },
        )
        .expect("export trimmed NURBS sheet")
        .remove(0)
        .contents;
    assert!(script.contains(".NurbsSurface.create("));
    assert!(script.contains("faces.count !== 1"));
    assert!(script.contains("thicken(root, b0_0[0], '{wall}')"));
    // A proposed edit to a driven wall is legal; a changed pole/trim driver
    // must stop the same script before it assigns *any* of the requested edits.
    use datum_param::targets::fusion::set_parameters_script;
    let values = BTreeMap::from([
        ("wall".to_string(), Quantity::mm(2.)),
        ("w".to_string(), Quantity::mm(24.)),
        ("inset".to_string(), Quantity::ratio(0.2)),
    ]);
    let set = set_parameters_script(
        &low.model,
        &values,
        &Scope::Component(ComponentId(0)),
        "tile",
    )
    .unwrap();
    let guards = set
        .lines()
        .find(|line| line.contains("const GUARDS:"))
        .unwrap();
    for (name, value) in [("w", "20 mm"), ("inset", "0.1"), ("half", "10 mm")] {
        assert!(
            guards.contains(&format!("abs(({{{name}}}) - ({value}))")),
            "{guards}"
        );
    }
    assert!(
        !guards.contains("{wall}"),
        "the thicken distance remains editable"
    );
    assert!(
        set.find("checkGuards(GUARDS, AT").unwrap() < set.find("expression = NEW[N(d)]").unwrap()
    );

    // A second component without sheets shares this design's parameters. Exporting it
    // alone must allow their edits, independently of the sheet in the other component.
    low.model.components.push(Component {
        name: "unrelated".into(),
        role: ComponentRole::Made,
        bodies: vec![],
        features: vec![],
        occurrences: vec![],
        expect: None,
    });
    let other = set_parameters_script(
        &low.model,
        &values,
        &Scope::Component(ComponentId(1)),
        "other",
    )
    .unwrap();
    assert!(!other.contains("requires re-export of its fixed NURBS sheet"));
    low.model.components.pop();

    let points = [
        BTreeMap::new(),
        BTreeMap::from([
            ("w".to_string(), Quantity::mm(24.)),
            ("inset".to_string(), Quantity::ratio(0.18)),
            ("wall".to_string(), Quantity::mm(0.6)),
        ]),
    ];
    let mapping = DatumMapping {
        components: vec![(ComponentId(0), c.root.unwrap())],
        ..Default::default()
    };
    let copies = check_against_datum(
        &low.model,
        DatumSource {
            input,
            function: Some("tile"),
        },
        &mapping,
        &points,
        &mut backend(),
    );
    assert_eq!(copies.len(), 2);
    for cmp in copies {
        let (expected, replayed) = cmp.outcome.unwrap();
        assert!(differences(&expected, &replayed).is_empty());
    }
}
