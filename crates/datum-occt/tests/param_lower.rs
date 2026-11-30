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
//!   a point that moves every parameter the model follows. The ONE allowed difference is
//!   the exact circle: the model carries `circle_profile` (and `rounded_rect_profile`'s
//!   corners) as true arcs where datum's kernel builds the inscribed 64-gon — bounded per
//!   feature by the 64-gon's analytic area / perimeter defect (docs/targets/MODEL.md §7).
//!
//! `--nocapture` prints the per-case table and the totals.

use std::collections::BTreeMap;
use std::f64::consts::PI;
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
use datum_param::replay::{check_against_datum, DatumMapping, DatumSource, Measures};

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

/// The exact-circle allowance of a component at `point`: per feature whose profile holds
/// an exact circle (or a rounded rectangle's quarter arcs), the inscribed 64-gon's area /
/// perimeter defect times the feature's length — `(volume, area, coordinate)` absolute.
fn circle_allowance(model: &ParamModel, point: &BTreeMap<String, Quantity>) -> (f64, f64, f64) {
    const N: f64 = 64.0;
    let area_defect = |r: f64| r * r / 2.0 * (2.0 * PI - N * (2.0 * PI / N).sin());
    let perim_defect = |r: f64| 2.0 * PI * r - 2.0 * N * r * (PI / N).sin();
    let mut ev = ExprEval::new(&model.arena, point);
    let mut val = |id: ExprId| ev.value(id).map(|q| q.value).unwrap_or(0.0);
    let (mut dv, mut da, mut dc) = (0.0, 0.0, 0.0);
    for c in &model.components {
        // The round radii of every sketch, by feature index.
        let mut radii: BTreeMap<usize, Vec<(f64, f64)>> = BTreeMap::new();
        for (i, f) in c.features.iter().enumerate() {
            let FeatureKind::Sketch(s) = &f.kind else {
                continue;
            };
            for curve in &s.curves {
                if let Curve::Circle { center, diameter } = curve {
                    let r = val(*diameter) / 2.0;
                    // The radius, and the circle centre's distance from a revolve axis.
                    radii.entry(i).or_default().push((r, val(center.u).abs()));
                }
            }
        }
        for f in &c.features {
            let (sections, length): (Vec<usize>, f64) = match &f.kind {
                FeatureKind::Extrude {
                    profile, distance, ..
                } => (vec![profile.0], val(*distance)),
                // Pappus: the defect (centred on the circle's centre) travels the centre's
                // arc; the sketch frame's u is the distance from the revolve axis.
                FeatureKind::Revolve { profile, angle, .. } => {
                    let reach = radii
                        .get(&profile.0)
                        .map_or(0.0, |v| v.iter().map(|x| x.1).fold(0.0, f64::max));
                    (vec![profile.0], reach * val(*angle))
                }
                FeatureKind::Sweep { profile, path, .. } => {
                    let len = match c.features.get(path.0).map(|f| &f.kind) {
                        Some(FeatureKind::Sketch(s)) => match s.curves.first() {
                            // The path's length: each line, each arc through its three
                            // points (radius × swept angle).
                            Some(Curve::Chain { start, segments }) => {
                                let mut from = (val(start.u), val(start.v));
                                let mut len = 0.0;
                                for sg in segments {
                                    let to = match sg {
                                        Segment::Line { to } => {
                                            let t = (val(to.u), val(to.v));
                                            len += (t.0 - from.0).hypot(t.1 - from.1);
                                            t
                                        }
                                        Segment::Arc { mid, to, .. } => {
                                            let m = (val(mid.u), val(mid.v));
                                            let t = (val(to.u), val(to.v));
                                            if let Some((_, r, _, sweep)) =
                                                datum_core::geom::arc_through(from, m, t)
                                            {
                                                len += r * sweep.abs();
                                            }
                                            t
                                        }
                                    };
                                    from = to;
                                }
                                len
                            }
                            _ => 0.0,
                        },
                        _ => 0.0,
                    };
                    (vec![profile.0], len)
                }
                FeatureKind::Loft { sections, .. } => {
                    let h = sections
                        .iter()
                        .filter_map(|s| match c.features.get(s.0).map(|f| &f.kind) {
                            Some(FeatureKind::Sketch(Sketch {
                                plane: SketchPlane::Offset { distance, .. },
                                ..
                            })) => Some(val(*distance)),
                            _ => None,
                        })
                        .fold(0.0, f64::max);
                    (sections.iter().map(|s| s.0).collect(), h)
                }
                _ => continue,
            };
            for s in sections {
                for &(r, _) in radii.get(&s).map(Vec::as_slice).unwrap_or(&[]) {
                    // The solid's volume / area change by the section defect along the
                    // feature (+ the two end caps); a coordinate by the 64-gon's sagitta.
                    dv += area_defect(r) * length;
                    da += perim_defect(r) * length + 2.0 * area_defect(r);
                    dc += r * (1.0 - (PI / N).cos());
                }
            }
        }
    }
    (dv, da, dc)
}

/// The quantities of `replay` that differ from `datum` beyond 1e-6 relative plus the
/// exact-circle allowance.
fn differences(datum: &Measures, replay: &Measures, allow: (f64, f64, f64)) -> Vec<String> {
    let diag = datum.diagonal().max(1e-12);
    let vol = datum.volume.abs().max(1e-12);
    let mut out = Vec::new();
    for (name, d, r, rel) in datum.differences(replay) {
        let allowance = match name {
            "volume" => allow.0 / vol,
            "area" => allow.1 / datum.area.abs().max(1e-12),
            n if n.starts_with("centroid") => (allow.2 + allow.0 / vol * diag) / diag,
            _ => allow.2 / diag,
        };
        if rel > 1e-6 + allowance * (1.0 + 1e-6) {
            out.push(format!(
                "{name}: datum {d} vs model {r} (relative {rel:.3e}, allowed {allowance:.3e})"
            ));
        }
    }
    out
}

/// The one construct the circle allowance cannot bound: a LOFT with an exact circle
/// section blends other surfaces than datum's loft of the 64-gon (the kernel matches the
/// sections' vertices: 64 of them, or the circle's one seam) — not a polygon defect, a
/// different surface, with no analytic bound. Measured: `examples/loft_transition.datum`
/// (square → round) volume +0.72 %, `crates/datum-param/tests/acceptance/loft.datum` (rect
/// → circle) volume +1.93 % — the same difference Fusion's own loft shows (MODEL.md §6).
/// Listed in docs/targets/MODEL.md §7; each case is REPORTED (printed), and this cap only
/// catches a gross error.
const LOFT_CIRCLE_BOUND: f64 = 5e-2;

/// The first loft of the model with an exact-circle section, if any.
fn loft_with_circle(model: &ParamModel) -> Option<String> {
    for c in &model.components {
        for f in &c.features {
            let FeatureKind::Loft { sections, .. } = &f.kind else {
                continue;
            };
            let circle = sections.iter().any(|s| {
                matches!(c.features.get(s.0).map(|f| &f.kind),
                    Some(FeatureKind::Sketch(sk)) if sk.curves.iter().any(|c| matches!(c, Curve::Circle { .. })))
            });
            if circle {
                return Some(f.name.clone());
            }
        }
    }
    None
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

#[test]
fn every_example_part_lowers_to_a_model_that_reproduces_datum() {
    let mut problems: Vec<String> = Vec::new();
    let (mut parts, mut features, mut frozen, mut fixed, mut numbers, mut geometry) =
        (0, 0, 0, 0, 0, 0);
    let mut parametric_parts = 0;
    let mut loft_deviations = 0;
    let only = std::env::var("DATUM_LOWER_ONLY").ok();
    let mut kinds: BTreeMap<&'static str, usize> = BTreeMap::new();
    // Every example, every accepted golden fixture, every Fusion acceptance source.
    let mut corpus = inputs_under(&workspace().join("examples"));
    corpus.extend(inputs_under(
        &workspace().join("crates/datum-cli/tests/golden/positive"),
    ));
    corpus.extend(inputs_under(
        &workspace().join("crates/datum-param/tests/acceptance"),
    ));
    for path in corpus {
        let rel = path
            .strip_prefix(workspace())
            .unwrap_or(&path)
            .display()
            .to_string();
        if only.as_deref().is_some_and(|o| !rel.contains(o)) {
            continue;
        }
        for f in configurable_fns(&path) {
            let input = CompileInput::Path(&path);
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
            for f in &low.model.components[0].features {
                *kinds.entry(f.kind.construct().name()).or_default() += 1;
            }
            features += nf;
            frozen += nz;
            fixed += nx;
            if nz == 0 {
                parametric_parts += 1;
            }
            // The Fusion writer builds every lowered model.
            {
                use datum_param::target::{EmitOptions, ParamTarget, Scope};
                let options = EmitOptions {
                    scope: Scope::Component(ComponentId(0)),
                    ..EmitOptions::default()
                };
                if let Err(e) =
                    datum_param::targets::fusion::FusionTarget.emit(&low.model, &options)
                {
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
            let default = c.record().map(|r| r.point()).unwrap_or_default();
            match check_numbers(input, &f, &low, &default, true) {
                Ok(n) => numbers += n,
                Err(e) => problems.push(format!("{case}: at the default point: {e}")),
            }
            for (p, pt) in moved_points(&c, &r) {
                if let Err(e) = check_numbers(input, &f, &low, &pt, false) {
                    problems.push(format!("{case}: `{p}` moved: {e}"));
                }
            }
            // Geometry: the default point, and every followed parameter moved at once (by
            // its checked step, else against it — a point datum itself must build).
            let follow = followed(&low.model);
            let mut points = vec![default.clone()];
            let moved: Vec<(String, BTreeMap<String, Quantity>)> = moved_points(&c, &r)
                .into_iter()
                .filter(|(p, _)| follow.contains(p))
                .collect();
            // Candidates: all at once (with, then against the steps), then one at a time —
            // the first inside the model's region (its guards hold) that datum builds.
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
                .find(|pt| low.model.evaluate(pt).is_valid() && datum_builds(input, &f, pt))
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
                function: Some(&f),
            };
            let comparisons = check_against_datum(&low.model, source, &mapping, &points, &mut b);
            for cmp in comparisons {
                let point = &points[cmp.point.min(points.len() - 1)];
                match &cmp.outcome {
                    Ok((d, m)) => {
                        geometry += 1;
                        let allow = circle_allowance(&low.model, point);
                        let diffs = differences(d, m, allow);
                        let loft_circle = loft_with_circle(&low.model);
                        let worst = d.max_difference(m);
                        if loft_circle.is_some() && !diffs.is_empty() && worst < LOFT_CIRCLE_BOUND {
                            println!(
                                "{case}: point {}: the loft `{}` has an exact circle section \
                                 (datum lofts its 64-gon): deviation {worst:.3e}",
                                cmp.point,
                                loft_circle.unwrap_or_default()
                            );
                            loft_deviations += 1;
                        } else if !diffs.is_empty() {
                            problems.push(format!(
                                "{case}: point {} {}: {}",
                                cmp.point,
                                cmp.site,
                                diffs.join("; ")
                            ));
                        }
                    }
                    Err(e) if cmp.point > 0 && e.contains("structural") => {}
                    // A design whose own shape datum cannot measure (an empty compound
                    // of a rejected assembly) is no part to compare.
                    Err(e) if e.starts_with("measuring datum's shape") => {
                        println!("{case}: skipped: {e}");
                    }
                    Err(e) => {
                        problems.push(format!("{case}: point {} {}: {e}", cmp.point, cmp.site))
                    }
                }
            }
            let why: Vec<&str> = low
                .diagnostics
                .iter()
                .filter(|d| d.code.as_deref() == Some("W0910"))
                .map(|d| d.message.as_str())
                .collect();
            println!(
                "{case}: {nf} features, {nz} frozen, {nx} fixed, follows [{}]{}",
                follow.join(", "),
                if why.is_empty() {
                    String::new()
                } else {
                    format!("\n    {}", why.join("\n    "))
                }
            );
        }
    }
    println!(
        "TOTAL: {parts} parts ({parametric_parts} fully parametric), {features} features, \
         {frozen} frozen bodies, {fixed} fixed numbers, {numbers} numbers checked, \
         {geometry} geometry comparisons ({loft_deviations} of a loft with a circle section)"
    );
    println!("FEATURES: {kinds:?}");
    assert!(problems.is_empty(), "{}", problems.join("\n"));
    if only.is_none() {
        assert!(parts > 30, "only {parts} parts lowered");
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
        let set = datum_param::targets::fusion::set_parameters_script(&low.model, &values, &scope)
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
