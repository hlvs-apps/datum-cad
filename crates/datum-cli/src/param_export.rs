//! PARAMETRIC EXPORT — `datum export <PATH> --target fusion -o <DIR>`: the design as a
//! script for another CAD program that rebuilds it with the design's parameters as that
//! program's own (the `datum-param` pipeline, `datum_param::export`).
//!
//! The part function (`--fn <part>`, else the first `emit` of `fn main`) is compiled
//! PARAMETRICALLY as the build runs it: `fn main`'s emitted deliverable with `main` itself
//! (its `process` settings block, the emitted call's arguments — computed ones by their
//! value — as the parameters' values; with several emits of the function, the first), a
//! function `main` does not emit directly, pinned as `datum configure` pins it (every free
//! parameter's constant default) with the build's process; `--set name=value` (configure's
//! value syntax) overrides either. It is then held against datum's own build at the same
//! values (`E0924`, nothing written on a difference) and checked (every number's binding
//! against re-runs with each parameter moved). Its returned solid / part is the deliverable:
//! a single part is one component; an
//! assembly becomes its component tree by datum's own rules (one component per distinct
//! part — `datum export`'s distinct-print rule —, identical copies occurrences of it at the
//! SOLVED poses `datum assembly -o` writes, nested `br/a` sub-assemblies, fasteners and
//! panel nuts as purchased components, environment geometry as reference components,
//! connectors as data).
//!
//! **The pre-write gate is `datum export`'s, on the EXPORTED design** (the parametric
//! compile at the pinned values, every deliverable `main` emits): the retained-joint proofs
//! ([`crate::pre_write_gate`]) and, unless `--no-check-obligations`, the obligations — both
//! BEFORE anything is lowered or written; a design that fails writes nothing (exit `1`
//! FAIL, `3` INDETERMINATE). Also datum's OWN geometry build of every deliverable (with
//! `--part`, of the parts it covers) at the exported values (the lowering `datum build`
//! runs): a value the kernel refuses (a zero box side, `E0422`) is that build's error, exit
//! `1`, nothing written.
//!
//! **Files** (deterministic names, in `-o`, a DIRECTORY): `<design>.fusion.ts` (the build
//! script for `MCP.ExecuteTypeScript`), `<design>.fusion.params.ts` (sets the free
//! parameters of the OPEN document — written with their export values, edit and run it)
//! when the model has a free parameter a target can follow (it checks that the open design
//! is this export and that datum's conditions on the parameters hold at the new values
//! before it assigns any), and, when a frozen body is too large for one call (~30 KB), the
//! data scripts `<design>.fusion.data-NN.ts` to run FIRST, in the order the main script's
//! header lists. `--part <name>` emits one component alone (`<design>.<part>.fusion.ts`); it
//! is resolved on the deliverable's plan BEFORE the geometry build (a bogus name is `E0923`,
//! exit 2), which then builds only the parts it covers. Every file starts with its MARK line
//! (`// datum export <stem> <hash of the rest>`, [`marked`]). Files are staged and moved into
//! place at once ([`crate::part_export::write_files`]); an earlier export's files of the same
//! stem this one does not write are removed in the same transaction — only those whose mark
//! is intact ([`written_unchanged`]); a file merely named like one is kept and reported.
//!
//! Warnings (`W0901`, `W0910`–`W0913`, `W0920`–`W0923`, `W0940`, `W0941`) go to stderr.
//! `--strict` refuses (`E0920`, exit 1, nothing written) an export with any FALLBACK: a frozen
//! number or body, a feature held in its export form, a pose its joint does not follow, a
//! loop the joints cannot keep closed, a freedom exported rigid, a structural parameter, a
//! derived parameter or a decision no expression records, a component the target could not
//! build, a condition Fusion cannot check, a file over the size of one call.

#[cfg(feature = "occt")]
use std::collections::BTreeMap;
use std::path::Path;
use std::process::ExitCode;

#[cfg(feature = "occt")]
use datum_core::diag::{render_all_mapped, SourceMap};
#[cfg(feature = "occt")]
use datum_core::units::Quantity;

/// A parametric export target (`--target`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum)]
pub enum ExportTarget {
    /// Autodesk Fusion: a TypeScript script for the Fusion MCP's `MCP.ExecuteTypeScript`.
    Fusion,
}

impl ExportTarget {
    /// The file-name tag (`<design>.<tag>.ts`).
    fn tag(self) -> &'static str {
        match self {
            ExportTarget::Fusion => "fusion",
        }
    }
}

/// `datum export --target …`'s arguments.
pub struct TargetArgs<'a> {
    pub target: ExportTarget,
    pub file: &'a Path,
    pub output: &'a Path,
    pub fn_name: Option<&'a str>,
    pub sets: &'a [String],
    pub part: Option<&'a str>,
    pub strict: bool,
    pub check_obligations: bool,
    pub fem: bool,
    /// `--no-references`: leave the environment out (`LowerOptions::drop_references`).
    pub no_references: bool,
    /// `--documents`: one Fusion document per distinct part plus an assembly document
    /// (`datum_param::targets::fusion::documents`).
    pub documents: bool,
    /// `--explain-frozen`: a `note:` per frozen body — why, and what it costs.
    pub explain_frozen: bool,
    /// `--readable`: write the scripts as generated (comments, layout), not minified.
    pub readable: bool,
    /// `--motion name=value`: the motion check points (`--set`'s syntax).
    pub motions: &'a [String],
    /// `--param name`: export only these parameters (empty: every one).
    pub params: &'a [String],
    /// `--param-check name=value`: the parameter checks of a documents export.
    pub param_checks: &'a [String],
}

/// The warning codes of a FALLBACK — what `--strict` refuses (see the module docs).
pub const FALLBACK_CODES: [&str; 11] = [
    "W0901", "W0910", "W0911", "W0912", "W0913", "W0920", "W0921", "W0922", "W0923", "W0940",
    "W0941",
];

/// The diagnostic codes that are USAGE errors of the invocation (exit 2).
const USAGE_CODES: [&str; 8] = [
    "E0473", "E0474", "E0475", "E0477", "E0478", "E0491", "E0509", "E0923",
];

/// The exit code of a refusal carrying `diags`: 2 for a usage error, else 1.
fn exit_of(diags: &[datum_core::Diagnostic]) -> ExitCode {
    let usage = diags.iter().any(|d| {
        d.severity == datum_core::Severity::Error
            && d.code.as_deref().is_some_and(|c| USAGE_CODES.contains(&c))
    });
    if usage {
        ExitCode::from(2)
    } else {
        ExitCode::FAILURE
    }
}

/// `--explain-frozen`: one `note:` per frozen body of the model — the component, the
/// feature, what it froze, why, its faces and the bytes of script data it costs.
fn explain_frozen(model: &datum_param::model::ParamModel) {
    use datum_param::model::FeatureKind;
    let mut n = 0;
    for c in &model.components {
        for f in &c.features {
            let FeatureKind::Frozen(fz) = &f.kind else {
                continue;
            };
            n += 1;
            let why = if fz.reason.is_empty() {
                "no parametric form recorded".to_string()
            } else {
                fz.reason.clone()
            };
            let cost = match fz.geometry.brep.as_deref() {
                Some(d) => {
                    let faces = d.faces.len();
                    let tol = d
                        .edges
                        .iter()
                        .map(|e| e.tolerance)
                        .chain(d.faces.iter().map(|f| f.tolerance))
                        .fold(0.0_f64, f64::max);
                    let bytes = datum_param::targets::fusion::brep::frozen_body_ts(d, "x")
                        .map(|t| format!("{} bytes of script data", t.len()))
                        .unwrap_or_else(|e| format!("not writable: {e}"));
                    format!("{faces} faces (tolerance up to {tol:.1e} mm), {bytes}")
                }
                None => "no B-rep".to_string(),
            };
            eprintln!(
                "note: frozen in `{}`: {} ({}): {why} — {cost}",
                c.name, f.name, fz.geometry.id
            );
        }
    }
    if n == 0 {
        eprintln!("note: nothing is frozen");
    }
}

#[cfg(feature = "occt")]
#[derive(Default)]
struct Pins {
    pinned: BTreeMap<String, Quantity>,
    motions: Vec<(String, Quantity)>,
    checks: Vec<(String, Quantity)>,
}

/// Parse every supplied value against one configure model. A motion or parameter check
/// is a separate sample, so keep its order and repeated parameter names.
#[cfg(feature = "occt")]
fn pins(args: &TargetArgs<'_>) -> Result<Pins, ExitCode> {
    if args.sets.is_empty() && args.motions.is_empty() && args.param_checks.is_empty() {
        return Ok(Pins::default());
    }
    let loaded = datum_core::module::load(args.file);
    if loaded.has_errors() {
        // The compile reports the load errors with their carets.
        return Ok(Pins::default());
    }
    let target = match datum_core::configure::resolve_target(
        &loaded.program,
        &loaded.entry_imports,
        args.fn_name,
    ) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("error: [{}] {}", e.code(), e.message());
            return Err(ExitCode::from(2));
        }
    };
    let model = match datum_core::configure::discover_args(&loaded.program, &target.symbol) {
        Ok(m) => m.for_target(&target),
        Err(e) => {
            eprintln!("error: [{}] {}", e.code(), e.message());
            return Err(ExitCode::from(2));
        }
    };
    let parse = |spec: &String| {
        crate::parse_set(spec, &model).map_err(|msg| {
            eprintln!("error: [E0477] {msg}");
            ExitCode::from(2)
        })
    };
    Ok(Pins {
        pinned: args.sets.iter().map(parse).collect::<Result<_, _>>()?,
        motions: args.motions.iter().map(parse).collect::<Result<_, _>>()?,
        checks: args
            .param_checks
            .iter()
            .map(parse)
            .collect::<Result<_, _>>()?,
    })
}

/// `datum export <PATH> --target <t> -o <DIR>` (see the module docs). Exits `0` written,
/// `1` rejected / a gate or obligation FAIL / a lowering or write failure / `--strict`
/// refused, `2` a usage error, `3` INDETERMINATE (nothing written).
pub fn run(args: &TargetArgs<'_>) -> ExitCode {
    // The pipeline recurses over the program like the compile: run it on the compile's
    // big stack.
    let spawned = std::thread::scope(|scope| {
        std::thread::Builder::new()
            .name("datum-param-export".into())
            .stack_size(crate::COMPILE_STACK_BYTES)
            .spawn_scoped(scope, || run_inner(args))
            .map(|h| h.join())
    });
    match spawned {
        Ok(Ok(code)) => code,
        Ok(Err(panic)) => std::panic::resume_unwind(panic),
        Err(_) => run_inner(args),
    }
}

#[cfg(not(feature = "occt"))]
fn run_inner(_args: &TargetArgs<'_>) -> ExitCode {
    eprintln!(
        "error: this `datum` was built without a geometry kernel (--no-default-features); the parametric \
         export needs the `occt` feature (its frozen bodies are the kernel's exact B-rep) — \
         nothing was written"
    );
    ExitCode::FAILURE
}

#[cfg(feature = "occt")]
fn run_inner(args: &TargetArgs<'_>) -> ExitCode {
    use crate::part_export::export_profile;
    use datum_param::export::{prepare_calibrated, ExportRun, LowerOptions};
    use datum_param::target::{EmitOptions, Scope};
    use std::time::Instant;

    let (file, output) = (args.file, args.output);
    let filename = file.display().to_string();
    // The ordinary compile: the design must be accepted as `datum export` accepts it (and
    // its `fn main` names the build's default process).
    let t0 = Instant::now();
    let result = crate::compile_input(file);
    export_profile("compile (check)", t0);
    let source: SourceMap = result.source_map(&filename);
    if !result.accepted() {
        eprint!("{}", render_all_mapped(&result.diagnostics, &source));
        let errors = result
            .diagnostics
            .iter()
            .filter(|d| d.severity == datum_core::Severity::Error)
            .count();
        eprintln!(
            "error: `{filename}` rejected with {errors} error{}",
            if errors == 1 { "" } else { "s" }
        );
        return ExitCode::FAILURE;
    }
    if let Err(code) = crate::names_gate(&result, &source) {
        return code;
    }
    let t0 = Instant::now();
    let Pins {
        pinned,
        motions,
        checks,
    } = match pins(args) {
        Ok(p) => p,
        Err(code) => return code,
    };
    let input = datum_core::pipeline::CompileInput::Path(file);
    let only: Option<std::collections::BTreeSet<String>> =
        (!args.params.is_empty()).then(|| args.params.iter().cloned().collect());
    let prepared = match prepare_calibrated(
        input,
        args.fn_name,
        &pinned,
        only.as_ref(),
        &result.calibration,
    ) {
        // `--printed-threads`: the printed helix solids instead of Fusion's ISO threads.
        Ok(p) => datum_param::export::Prepared {
            printed_threads: crate::printed_threads(),
            ..p
        },
        Err(diags) => {
            eprint!("{}", render_all_mapped(&diags, &source));
            eprintln!("error: the parametric compile of `{filename}` failed — nothing was written");
            return exit_of(&diags);
        }
    };
    export_profile("prepare parametric export", t0);
    let compile_warnings: Vec<datum_core::Diagnostic> = prepared
        .compile
        .diagnostics
        .iter()
        .filter(|d| d.severity != datum_core::Severity::Error)
        .cloned()
        .collect();
    if !compile_warnings.is_empty() {
        eprint!("{}", render_all_mapped(&compile_warnings, &source));
    }
    let name = prepared.model_name();
    let pinned_list: Vec<String> = prepared
        .compile
        .pinned
        .iter()
        .map(|(n, q)| format!("{n} = {}", datum_core::ir::format_quantity(q)))
        .collect();
    println!(
        "export: `{name}` to {} ({})",
        args.target.tag(),
        if pinned_list.is_empty() {
            "no parameters".to_string()
        } else {
            pinned_list.join(", ")
        }
    );
    // Several `emit`s of the function: the first is the exported deliverable.
    if let Some(entry) = prepared
        .compile
        .entry
        .as_ref()
        .filter(|e| !e.others.is_empty())
    {
        let line = |s: datum_core::span::Span| {
            let (path, text, local) = source.locate(s);
            let n = text
                .get(..local.start)
                .map_or(0, |t| t.matches('\n').count())
                + 1;
            format!("{path}:{n}")
        };
        let others: Vec<String> = entry.others.iter().map(|s| line(*s)).collect();
        let texts: Vec<String> = prepared
            .compile
            .other_texts()
            .iter()
            .map(|(at, names)| format!("{} passes another `{}`", line(*at), names.join("`, `")))
            .collect();
        let how = if texts.is_empty() {
            "`--set` moves the export to their values".to_string()
        } else {
            format!(
                "`--set` moves the export to their numbers, but it sets no text: {} — for that, \
                 write a function of its own that calls this one with the text and export it with \
                 `--fn`",
                texts.join(", ")
            )
        };
        println!(
            "note: `fn main` emits `{name}` {} times; exported: the first ({}) — the others ({}) \
             are other deliverables of the build ({how})",
            entry.others.len() + 1,
            line(entry.span),
            others.join(", ")
        );
    }

    // The pre-write gate, on the EXPORTED design (every deliverable of it the ordinary
    // compile judges — `main`'s emits when `main` ran), before anything is lowered or
    // written.
    let roots = prepared.compile.deliverables.clone();
    let design = prepared.design();
    let mut backend = datum_occt::OcctBackend::new();
    // `--part` FIRST (a bogus name is the usage error E0923, before any geometry is built),
    // resolved on the deliverable's plan — the names the lowered model carries; then only
    // the parts it covers are built below.
    let t0 = Instant::now();
    let built: Vec<datum_core::ir::ShapeId> = match args.part {
        None => roots.clone(),
        Some(want) => {
            use datum_param::lower::assembly::{plan_deliverable, Source};
            let plan = match plan_deliverable(
                design,
                Some(&prepared.report),
                prepared.root(),
                &name,
                &mut backend,
            ) {
                Ok(p) => p,
                Err(diags) => {
                    eprint!("{}", render_all_mapped(&diags, &source));
                    eprintln!(
                        "error: the parametric export of `{name}` failed — nothing was written"
                    );
                    return exit_of(&diags);
                }
            };
            let Some(components) = plan.part_scope(want) else {
                let names: Vec<String> = plan
                    .component_names()
                    .iter()
                    .map(|c| format!("`{c}`"))
                    .collect();
                let d = unknown_part(want, &name, &names);
                eprint!("{}", render_all_mapped(&d, &source));
                return exit_of(&d);
            };
            components
                .iter()
                .filter_map(|&c| match plan.components[c].source {
                    Source::Made(s) | Source::Reference(s) | Source::LeafHost(s) => Some(s),
                    Source::Purchased(_) | Source::DeformedElement(_) => None,
                })
                .collect()
        }
    };
    // datum's OWN geometry build of the exported design (the lowering `datum build` /
    // `datum export` run) — of the deliverables in scope: values the compile accepts but
    // the kernel cannot build (a zero box side, E0422) are refused here, never written as a
    // script.
    if let Err(code) = crate::laser::verify(design, &built, &source) {
        return code;
    }
    for &root in &built {
        match datum_core::geom::lower_shape_to_memoized(design, &mut backend, root) {
            Ok(built) => {
                if !built.warnings.is_empty() {
                    eprint!("{}", render_all_mapped(&built.warnings, &source));
                }
            }
            Err(diags) => {
                eprint!("{}", render_all_mapped(&diags, &source));
                eprintln!(
                    "error: datum's geometry build of the exported design failed (as `datum \
                     build` fails at these values) — nothing was written"
                );
                return ExitCode::FAILURE;
            }
        }
    }
    export_profile("build export geometry", t0);
    let t0 = Instant::now();
    if let Err(code) = crate::pre_write_gate(
        design,
        &roots,
        &source,
        args.check_obligations,
        args.fem,
        None,
    ) {
        eprintln!("error: the design was refused before writing — nothing was written");
        return code;
    }
    export_profile("pre-write gate (joint proofs + insertion)", t0);
    let t0 = Instant::now();
    if args.check_obligations {
        let code = crate::discharge_after_spring_gate(design, |design| {
            crate::discharge_obligations_with_backend(
                design,
                &source,
                true,
                args.fem,
                &roots,
                Some(&mut backend),
            )
        });
        if code != ExitCode::SUCCESS {
            eprintln!(
                "error: the design's obligations did not all pass (see above) — nothing was \
                 written"
            );
            return code;
        }
    } else {
        let n = design.obligations.len();
        println!(
            "note: {n} obligation{} not discharged (--no-check-obligations)",
            if n == 1 { "" } else { "s" }
        );
    }

    export_profile("discharge obligations", t0);
    let stem = datum_core::part_plan::sanitize(&name);
    let part = args.part;
    let scope_of =
        |model: &datum_param::model::ParamModel| -> Result<Scope, Vec<datum_core::Diagnostic>> {
            let Some(want) = part else {
                return Ok(Scope::Assembly);
            };
            if let Some(i) = model.components.iter().position(|c| c.name == want) {
                return Ok(Scope::Component(datum_param::model::ComponentId(i)));
            }
            // A member name (`br/a`) names its component.
            let walked =
                datum_param::model::walk_occurrences(model, datum_param::model::MAX_OCCURRENCES);
            if let Some((_, _, occ)) = walked.iter().find(|(_, n, _)| n == want) {
                return Ok(Scope::Component(occ.component));
            }
            let names: Vec<String> = model
                .components
                .iter()
                .map(|c| format!("`{}`", c.name))
                .collect();
            Err(unknown_part(want, &model.name, &names))
        };
    let tag = args.target.tag();
    let file_stem = match part {
        None => format!("{stem}.{tag}"),
        Some(p) => format!("{stem}.{}.{tag}", datum_core::part_plan::sanitize(p)),
    };
    let options = EmitOptions {
        stem: file_stem.clone(),
        scope: Scope::Assembly,
        report: true,
        parameters: None,
    };
    let target = datum_param::targets::fusion::FusionCallsTarget {
        max_call_bytes: call_bytes(),
        minify: !args.readable,
    };
    let preflight = datum_param::targets::fusion::FusionDocumentsPreflight;
    let writer: &dyn datum_param::target::ParamTarget =
        if args.documents { &preflight } else { &target };
    let t0 = Instant::now();
    let mut export = ExportRun::new(&prepared, &mut backend, !checks.is_empty());
    let (lowered, files) = match export.emit(
        writer,
        &options,
        &scope_of,
        &LowerOptions {
            drop_references: args.no_references,
            motions,
            ..LowerOptions::default()
        },
    ) {
        Ok(x) => x,
        Err(diags) => {
            eprint!("{}", render_all_mapped(&diags, &source));
            eprintln!("error: the parametric export of `{name}` failed — nothing was written");
            return exit_of(&diags);
        }
    };
    export_profile("lower and validate Fusion export", t0);
    if !lowered.diagnostics.is_empty() {
        eprint!("{}", render_all_mapped(&lowered.diagnostics, &source));
    }
    let model = &lowered.model;
    if args.explain_frozen {
        explain_frozen(model);
    }

    // The files: the build script, the parameters script, the frozen-data scripts.
    let scope = match scope_of(model) {
        Ok(s) => s,
        Err(diags) => {
            eprint!("{}", render_all_mapped(&diags, &source));
            return exit_of(&diags);
        }
    };
    // The parameter checks: the design lowered again at each value (datum's own build and
    // solve there), compared part by part and occurrence by occurrence in Fusion.
    let mut moved: Vec<(String, Quantity, datum_param::model::ParamModel)> = Vec::new();
    for (p, v) in &checks {
        let t0 = Instant::now();
        let mut pins2 = pinned.clone();
        pins2.insert(p.clone(), *v);
        let lowered2 = export.parameter_check(&pins2, args.no_references);
        export_profile(&format!("lower parameter check `{p}`"), t0);
        match lowered2 {
            Ok(model) => {
                eprintln!(
                    "note: parameter check {p} = {}: datum's build and solve there recorded",
                    datum_core::ir::format_quantity(v)
                );
                moved.push((p.clone(), *v, model));
            }
            Err(diags) => {
                eprint!("{}", render_all_mapped(&diags, &source));
                eprintln!(
                    "error: the design does not build at {p} = {} — nothing was written",
                    datum_core::ir::format_quantity(v)
                );
                return exit_of(&diags);
            }
        }
    }
    let t0 = Instant::now();
    let mut out: Vec<(String, String)> = if args.documents {
        // Each named part's identity: its naming site (LANGUAGE.md §7.5) — what a rename
        // keeps, so `fusion-push` renames its document instead of making another.
        let sites: BTreeMap<String, String> = result
            .design
            .as_ref()
            .map(|d| {
                datum_core::naming::named_parts(d, &result.program, result.project.as_ref())
                    .into_iter()
                    .map(|n| (n.name, n.site))
                    .collect()
            })
            .unwrap_or_default();
        // The folder TREE (`[tree]` of datum.toml, FUSION.md §15): each document's folder.
        let tree = tree_placement(model, &name, result.project.as_ref(), &sites);
        if let Some(t) = &tree {
            if !t.warnings.is_empty() {
                eprint!("{}", render_all_mapped(&t.warnings, &source));
            }
        }
        match documents_files(model, &stem, tag, &target, &moved, &sites, tree.as_ref()) {
            Ok(v) => v,
            Err(e) => {
                eprintln!("[E0922] Error: the documents export could not be written: {e} — nothing was written");
                return ExitCode::FAILURE;
            }
        }
    } else {
        files.into_iter().map(|f| (f.path, f.contents)).collect()
    };
    let defaults: BTreeMap<String, Quantity> = model
        .params
        .iter()
        .filter(|p| !p.structural && matches!(p.role, datum_param::model::ParamRole::Free { .. }))
        .map(|p| (p.name.clone(), p.default))
        .collect();
    if !defaults.is_empty() && !args.documents {
        match datum_param::targets::fusion::set_parameters_script(
            model, &defaults, &scope, &file_stem,
        ) {
            Ok(s) => out.push((format!("{file_stem}.params.ts"), s)),
            Err(e) => {
                eprintln!(
                    "[E0922] Error: the parameters script could not be written: {e} — nothing \
                     was written"
                );
                return ExitCode::FAILURE;
            }
        }
    }

    export_profile("generate Fusion scripts", t0);

    // Every file's first line marks it as this export's, unchanged (see `marked`).
    for (_, contents) in &mut out {
        *contents = marked(&file_stem, contents);
    }

    // What the target's files cannot carry: a condition Fusion cannot check (W0922), a
    // script over the size of one call (W0923).
    let mut target_warnings: Vec<datum_core::Diagnostic> = Vec::new();
    for (g, span) in datum_param::targets::fusion::unchecked_guards(model) {
        target_warnings.push(
            datum_core::Diagnostic::warning(
                format!(
                    "the design's condition {g} is not checked in Fusion: a parameter change \
                     there that decides it otherwise builds geometry datum would not build \
                     (check such values in datum and re-export)"
                ),
                // The `require` / `if` that decided it (a file-level 0-span only for a
                // condition no source expression carries).
                span.unwrap_or(datum_core::span::Span::new(0, 0)),
            )
            .with_code("W0922"),
        );
    }
    // Every exported parameter should say what it changes (LANGUAGE.md §1.1): the comment
    // someone with only the Fusion document reads (FUSION.md §3.4).
    for p in datum_param::targets::fusion::describe::undescribed(model) {
        target_warnings.push(
            datum_core::Diagnostic::warning(
                format!(
                    "exported parameter `{}` has no description: its Fusion comment shows only \
                     its name and the parts it changes — write a `///` doc comment on its \
                     declaration saying what it changes (a plain `//` comment is never exported)",
                    p.name
                ),
                p.declared_at.unwrap_or(datum_core::span::Span::new(0, 0)),
            )
            .with_code("W0960"),
        );
    }
    for p in datum_param::targets::fusion::describe::inert(model) {
        target_warnings.push(
            datum_core::Diagnostic::warning(
                format!(
                    "exported parameter `{}` changes no Fusion document: everything it drives is \
                     held at its value at export (a pose its joint does not follow, W0920; a \
                     frozen number, W0901; the letters of a text, W0910) — set in Fusion it \
                     moves nothing (its comment says `→ –`); re-export at another value, or leave it out (`--param`)",
                    p.name
                ),
                p.declared_at.unwrap_or(datum_core::span::Span::new(0, 0)),
            )
            .with_code("W0962"),
        );
    }
    for p in datum_param::targets::fusion::describe::long_descriptions(model) {
        target_warnings.push(
            datum_core::Diagnostic::warning(
                format!(
                    "the description of `{}` is {} characters: Fusion's parameter dialog shows \
                     the comment on one line — keep it under {} (it is exported whole)",
                    p.name,
                    p.description.as_deref().map_or(0, |d| d.chars().count()),
                    datum_param::targets::fusion::describe::DESCRIPTION_MAX
                ),
                p.declared_at.unwrap_or(datum_core::span::Span::new(0, 0)),
            )
            .with_code("W0961"),
        );
    }
    let limit = call_bytes();
    for (n, c) in &out {
        // (a RESUME script is no call: `fusion-push` cuts it into calls within the limit)
        if c.len() > limit && !n.ends_with(".resume.ts") {
            target_warnings.push(
                datum_core::Diagnostic::warning(
                    format!(
                        "`{n}` is {} bytes, more than one Fusion MCP call carries ({limit} \
                         bytes; `DATUM_FUSION_CALL_BYTES`): it may not run as one \
                         `MCP.ExecuteTypeScript` call",
                        c.len()
                    ),
                    datum_core::span::Span::new(0, 0),
                )
                .with_code("W0923"),
            );
        }
    }
    if !target_warnings.is_empty() {
        eprint!("{}", render_all_mapped(&target_warnings, &source));
    }

    // --strict: any fallback refuses the export.
    if args.strict {
        let mut fallbacks: Vec<String> = Vec::new();
        for d in compile_warnings
            .iter()
            .chain(&lowered.diagnostics)
            .chain(&target_warnings)
        {
            if let Some(c) = d.code.as_deref().filter(|c| FALLBACK_CODES.contains(c)) {
                fallbacks.push(format!("[{c}] {}", d.message));
            }
        }
        for p in model.params.iter().filter(|p| p.structural) {
            fallbacks.push(format!(
                "structural parameter `{}` (it fixes how much geometry there is: built in at \
                 export)",
                p.name
            ));
        }
        if !fallbacks.is_empty() {
            let d = datum_core::Diagnostic::error(
                format!(
                    "`--strict`: the export of `{name}` is not fully parametric — {} \
                     fallback{}: {}",
                    fallbacks.len(),
                    if fallbacks.len() == 1 { "" } else { "s" },
                    fallbacks.join("; ")
                ),
                datum_core::span::Span::new(0, 0),
            )
            .with_code("E0920");
            eprint!("{}", render_all_mapped(&[d], &source));
            eprintln!("error: refused by --strict — nothing was written");
            return ExitCode::FAILURE;
        }
    }

    // An earlier export's files of the same stem this one does not write (a data script of
    // a bigger split, a parameters script) are removed in the same transaction — only a file
    // that carries its export's own first line, unchanged since (`marked`): a file merely
    // NAMED like one (the user's, a hand-edited parameters script) is kept and reported.
    let bytes: Vec<(String, &[u8])> = out.iter().map(|(n, c)| (n.clone(), c.as_bytes())).collect();
    let kept: std::cell::RefCell<Vec<std::path::PathBuf>> = std::cell::RefCell::new(Vec::new());
    let ours = |n: &str| {
        if !is_export_file(n, &file_stem) {
            return false;
        }
        let path = output.join(n);
        let mine = written_unchanged(&path, &file_stem);
        if !mine {
            kept.borrow_mut().push(path);
        }
        mine
    };
    let (written, removed) = match crate::part_export::write_files(output, &bytes, &ours) {
        Ok(w) => w,
        Err(err) => {
            if !err.diags.is_empty() {
                eprint!("{}", render_all_mapped(&err.diags, &source));
            }
            eprintln!("{}", err.message);
            return err.code;
        }
    };
    summary(model, &lowered, &scope);
    for (p, (_, contents)) in written.iter().zip(&out) {
        println!("wrote {} ({} bytes)", p.display(), contents.len());
    }
    for p in &removed {
        println!(
            "removed {} (an earlier export's, not written now)",
            p.display()
        );
    }
    for p in kept.borrow().iter() {
        println!(
            "note: kept {}: named like this export's files, but not one an export wrote or \
             it was edited since (its first line is no unchanged `// datum export` mark) — \
             remove it yourself if it is stale",
            p.display()
        );
    }
    println!(
        "OK: wrote {} file{} to {}",
        written.len(),
        if written.len() == 1 { "" } else { "s" },
        output.display()
    );
    crate::gated_exit(ExitCode::SUCCESS)
}

/// The files of a `--documents` export: every part's own scripts (`<stem>.<part>.<tag>*`, built
/// alone like `--part`, each split for one call) and the assembly scripts — the last is
/// `<stem>.<tag>.ts`, the earlier `<stem>.<tag>.stage-NN.ts`. The last one's header lists the
/// parts (`//   PART <name>: <file>`) and the assembly scripts (`//   ASSEMBLY <k>: <file>`) in
/// run order for `datum fusion-push`.
#[cfg(feature = "occt")]
fn documents_files(
    model: &datum_param::model::ParamModel,
    stem: &str,
    tag: &str,
    target: &datum_param::targets::fusion::FusionCallsTarget,
    checks: &[(String, Quantity, datum_param::model::ParamModel)],
    sites: &BTreeMap<String, String>,
    tree: Option<&TreePlacement>,
) -> Result<Vec<(String, String)>, String> {
    use datum_param::target::{EmitOptions, Scope};
    use datum_param::targets::fusion::documents::{assembly_scripts, part_documents};
    use datum_param::targets::fusion::sync::{self, DocManifest};
    let parts = part_documents(model);
    let keys = part_keys(model, &parts, sites);
    let mut out: Vec<(String, String)> = Vec::new();
    let mut index = String::from(
        "// DOCUMENTS: run the LIBRARY scripts first (they open the frozen-data library document, \
         kept open while the parts build), then every part's scripts in a NEW document and save \
         it under its name into the target folder, then the assembly scripts in order (the \
         runner puts the folder in):\n",
    );
    let file_stem = format!("{stem}.{tag}");
    let writer = datum_param::targets::fusion::writer::DocumentWriter::new(model);
    let identity = writer.identity(&file_stem, &Scope::Assembly);
    // The frozen data every part shares, stored ONCE per session in the library document.
    let budget = target.max_call_bytes.saturating_sub(1024).max(1024);
    let lib = datum_param::targets::fusion::documents::library_data(model, &parts);
    let library = !lib.is_empty();
    if library {
        let scripts = datum_param::targets::fusion::brep::library_scripts(&lib, budget, &identity);
        for (k, mut contents) in scripts.into_iter().enumerate() {
            if target.minify {
                contents = datum_param::targets::fusion::minify::minify(&contents);
            }
            let name = format!("{file_stem}.lib-{:02}.ts", k + 1);
            index.push_str(&format!("//   LIBRARY {}: {name}\n", k + 1));
            out.push((name, contents));
        }
    }
    // The PARAMETERS document every part derives its free parameters from (FUSION.md §13.6).
    let parameters = datum_param::targets::fusion::documents::parameters_script(model, &identity);
    if let Some(mut sc) = parameters.clone() {
        if target.minify {
            sc = datum_param::targets::fusion::minify::minify(&sc);
        }
        let name = format!("{file_stem}.parameters.ts");
        index.push_str(&format!("//   PARAMETERS: {name}\n"));
        out.push((name, sc));
    }
    let params_at = out.len().checked_sub(1).filter(|_| parameters.is_some());
    // The update of the PARAMETERS document in an existing folder (`fusion-push`, FUSION.md §14).
    if let Some(mut sc) = sync::parameters_update_script(model, &identity) {
        if target.minify {
            sc = datum_param::targets::fusion::minify::minify(&sc);
        }
        let name = format!("{file_stem}.parameters-update.ts");
        index.push_str(&format!("//   PARAMETERS-UPDATE: {name}\n"));
        out.push((name, sc));
    }
    for (k, (id, name)) in parts.iter().enumerate() {
        let part_stem = format!("{stem}.{}.{tag}", datum_core::part_plan::sanitize(name));
        let datum_param::targets::fusion::writer::DocumentCalls {
            files,
            resume,
            identity: part_identity,
            stamps,
        } = writer
            .part_calls(
                &EmitOptions {
                    stem: part_stem.clone(),
                    scope: Scope::Component(*id),
                    report: true,
                    parameters: parameters.as_ref().map(|_| identity.clone()),
                },
                target.max_call_bytes,
                library.then_some(identity.as_str()),
                target.minify,
            )
            .map_err(|e| format!("part `{name}`: {e:?}"))?;
        index.push_str(&format!("//   PART {name}: {part_stem}.ts\n"));
        // Its identity and fingerprints, in its main script's header (FUSION.md §14).
        let volatile = [part_identity.as_str(), identity.as_str()];
        let texts: Vec<&str> = files.iter().map(|f| f.contents.as_str()).collect();
        let reads: Vec<String> = sync::part_reads(model, *id)
            .iter()
            .map(|(d, _, v)| format!("{d}={v}"))
            .collect();
        let (key, legacy) = keys[k].clone();
        let manifest = sync::manifest_line(&DocManifest {
            kind: "part".into(),
            key,
            name: name.clone(),
            legacy: Some(legacy),
            identity: part_identity.clone(),
            fp: sync::fingerprint(&texts, &volatile, &reads),
            // its own name (a string literal) out of the structure: a rename alone is an
            // update (checked, stamped, renamed), never a rebuild
            structure: {
                let quoted = [
                    format!("`{name}`"),
                    format!("'{name}'"),
                    format!("\"{name}\""),
                ];
                let mut v: Vec<&str> = volatile.to_vec();
                v.extend(quoted.iter().map(String::as_str));
                sync::structure_masking(&texts, &v, &sync::site_strings(model, Some(*id)))
            },
            counts: None,
            folder: tree.and_then(|t| t.parts[k].clone().ok()),
            folder_error: tree.and_then(|t| t.parts[k].clone().err()),
        });
        let main = format!("{part_stem}.ts");
        let has_data = files.iter().any(|f| f.path.contains(".data-"));
        for f in files {
            let contents = if f.path == main {
                format!("{manifest}{}", f.contents)
            } else {
                f.contents
            };
            out.push((f.path, contents));
        }
        // The readable build with its group marks: what a rebuild in place resumes from
        // (FUSION.md §14.3). Only with a library or without frozen data: a part whose frozen
        // bodies need data scripts is rebuilt whole.
        let marks = datum_param::targets::fusion::stages::mark_hashes(&resume);
        if !has_data && !marks.is_empty() {
            let rs_name = format!("{part_stem}.resume.ts");
            index.push_str(&format!("//   RESUME {name}: {rs_name}\n"));
            out.push((rs_name, resume));
        }
        // Its UPDATE script (only its parameters moved): refresh, check, stamp.
        let mut up = sync::part_update_script(model, *id, name, &part_identity, &marks, &stamps);
        if target.minify {
            up = datum_param::targets::fusion::minify::minify(&up);
        }
        let up_name = format!("{part_stem}.update.ts");
        index.push_str(&format!("//   UPDATE {name}: {up_name}\n"));
        out.push((up_name, up));
        // Its EDIT script (the same structure, other values: set in place, FUSION.md §14.3).
        if let Some(mut ed) = sync::part_edit_script(model, *id, name, &part_identity) {
            if target.minify {
                ed = datum_param::targets::fusion::minify::minify(&ed);
            }
            let ed_name = format!("{part_stem}.edit.ts");
            index.push_str(&format!("//   EDIT {name}: {ed_name}\n"));
            out.push((ed_name, ed));
        }
    }
    let mut scripts = assembly_scripts(
        model,
        &identity,
        &parts,
        target.max_call_bytes.saturating_sub(4096),
    )
    .map_err(|e| format!("{e:?}"))?;
    let n = scripts.len();
    let names: Vec<String> = (1..=n)
        .map(|k| {
            if k == n {
                format!("{file_stem}.ts")
            } else {
                datum_param::targets::fusion::stage_script_name(&file_stem, k)
            }
        })
        .collect();
    for (k, name) in names.iter().enumerate() {
        index.push_str(&format!("//   ASSEMBLY {}: {name}\n", k + 1));
    }
    // The motion checks, run on the finished assembly (before it is saved).
    let motion = datum_param::targets::fusion::documents::motion_scripts(
        model,
        &identity,
        &parts,
        target.max_call_bytes.saturating_sub(4096),
    );
    for k in 0..motion.len() {
        index.push_str(&format!(
            "//   MOTION {}: {file_stem}.motion-{:02}.ts\n",
            k + 1,
            k + 1
        ));
    }
    // The parameter checks, run on the saved documents (after the assembly is saved).
    let mut check_files: Vec<(String, String)> = Vec::new();
    // The check steps are listed in the PARAMETERS script's header (the main script's call
    // has no room for them), else in the main index.
    let mut check_index = String::new();
    for (k, (p, v, moved)) in checks.iter().enumerate() {
        let steps = datum_param::targets::fusion::documents::parameter_check_scripts(
            model, moved, &parts, p, *v,
        )?;
        for (j, (label, mut sc)) in steps.into_iter().enumerate() {
            if target.minify {
                sc = datum_param::targets::fusion::minify::minify(&sc);
            }
            let name = format!("{file_stem}.pcheck-{:02}-{:02}.ts", k + 1, j + 1);
            check_index.push_str(&format!(
                "//   PCHECK {} {p}={} {label}: {name}\n",
                k + 1,
                datum_core::ir::format_quantity(v).replace(' ', "")
            ));
            check_files.push((name, sc));
        }
    }
    if target.minify {
        for sc in &mut scripts {
            *sc = datum_param::targets::fusion::minify::minify(sc);
        }
    }
    // The assembly's identity and fingerprint (its scripts and motion checks).
    let counts = {
        let kind = |sc: &str| {
            if sc.contains("addByInsert") {
                0
            } else if sc.contains("joints.createInput") {
                1
            } else {
                2
            }
        };
        let mut c = [0usize; 3];
        for sc in &scripts {
            c[kind(sc)] += 1;
        }
        c
    };
    let assembly_manifest = {
        let mut texts: Vec<&str> = scripts.iter().map(String::as_str).collect();
        texts.extend(motion.iter().map(String::as_str));
        sync::manifest_line(&DocManifest {
            kind: "assembly".into(),
            key: "assembly".into(),
            name: String::new(),
            legacy: None,
            identity: identity.clone(),
            fp: sync::fingerprint(&texts, &[identity.as_str()], &[]),
            structure: sync::structure_masking(
                &texts,
                &[identity.as_str()],
                &sync::site_strings(model, None),
            ),
            counts: Some(counts),
            folder: tree.and_then(|t| t.assembly.clone().ok()),
            folder_error: tree.and_then(|t| t.assembly.clone().err()),
        })
    };
    if let Some(last) = scripts.last_mut() {
        let tree_line = tree.map_or("", |t| t.line.as_str());
        *last = assembly_manifest + tree_line + &index + last;
    }
    out.extend(names.into_iter().zip(scripts));
    for (k, mut sc) in motion.into_iter().enumerate() {
        if target.minify {
            sc = datum_param::targets::fusion::minify::minify(&sc);
        }
        out.push((format!("{file_stem}.motion-{:02}.ts", k + 1), sc));
    }
    match params_at {
        Some(i) => {
            let sc = &mut out[i].1;
            let manifest = sync::manifest_line(&DocManifest {
                kind: "parameters".into(),
                key: "parameters".into(),
                name: String::new(),
                legacy: None,
                identity: identity.clone(),
                fp: sync::fingerprint(&[sc.as_str()], &[identity.as_str()], &[]),
                structure: sync::structure(&[sc.as_str()], &[identity.as_str()]),
                counts: None,
                folder: tree.and_then(|t| t.parameters.clone().ok()),
                folder_error: tree.and_then(|t| t.parameters.clone().err()),
            });
            *sc = format!("{manifest}{check_index}{sc}");
        }
        None => {
            if let Some((_, last)) = out
                .iter_mut()
                .rev()
                .find(|(n, _)| n == &format!("{file_stem}.ts"))
            {
                *last = format!("{check_index}{last}");
            }
        }
    }
    out.extend(check_files);
    Ok(out)
}

/// Where each document of a documents export goes in a folder TREE (`[tree]` of the project
/// file, docs/targets/FUSION.md §15): the folder path its rule gives (or why none), and the
/// export-wide `// DATUM-TREE` header line `fusion-push --tree` reads.
#[cfg(feature = "occt")]
struct TreePlacement {
    /// Per part document (`part_documents` order): its folder, or why it has none.
    parts: Vec<Result<String, String>>,
    parameters: Result<String, String>,
    assembly: Result<String, String>,
    /// The `// DATUM-TREE {json}` line (with its newline).
    line: String,
    /// `W0950`: a document the rules place nowhere (at the `[tree]` key of datum.toml).
    warnings: Vec<datum_core::Diagnostic>,
}

/// The tree placement of `model`'s documents (`name`: the design's name — a named root's part
/// name), `None` without a `[tree]` in the project file. `sites`: every named part's naming
/// site.
#[cfg(feature = "occt")]
fn tree_placement(
    model: &datum_param::model::ParamModel,
    name: &str,
    project: Option<&datum_core::naming::LoadedProject>,
    sites: &BTreeMap<String, String>,
) -> Option<TreePlacement> {
    use datum_core::naming::{Kind, TreeDoc};
    use datum_param::targets::fusion::sync::{json, TREE_MARK};
    let project = project?;
    let tree = project.spec.as_ref()?.tree.as_ref()?;
    let conv = project.convention();
    let root_named = sites.contains_key(name);
    let subsystem = tree.subsystem_of(conv, root_named.then_some(name), name);
    let parts: Vec<Result<String, String>> =
        datum_param::targets::fusion::documents::part_documents(model)
            .iter()
            .map(|(c, n)| {
                let named = sites.contains_key(n).then_some(n.as_str());
                let doc = match (&model.components[c.0].role, named) {
                    (datum_param::model::ComponentRole::Reference, name) => {
                        TreeDoc::Reference { name }
                    }
                    (_, Some(name)) => TreeDoc::Named {
                        name,
                        kind: Kind::Part,
                    },
                    (_, None) => TreeDoc::Unnamed,
                };
                tree.place(conv, doc, &subsystem)
                    .map_err(|e| format!("`{n}`: {e}"))
            })
            .collect();
    let assembly = if root_named {
        tree.place(
            conv,
            TreeDoc::Named {
                name,
                kind: Kind::Assembly,
            },
            &subsystem,
        )
    } else {
        tree.place(conv, TreeDoc::Unnamed, &subsystem)
    }
    .map_err(|e| format!("the assembly `{name}`: {e}"));
    // The helpers beside the assembly unless `helpers` says otherwise.
    let parameters = match tree.place(conv, TreeDoc::Helper, &subsystem) {
        Err(e) if e.is_empty() => assembly.clone(),
        r => r.map_err(|e| format!("the parameters document: {e}")),
    };
    let mut warnings = Vec::new();
    for e in parts
        .iter()
        .chain([&parameters, &assembly])
        .filter_map(|r| r.as_ref().err())
    {
        warnings.push(
            datum_core::Diagnostic::warning(
                format!(
                    "the folder rules place no document for {e} — `datum fusion-push --tree` \
                     refuses this export (E0951)"
                ),
                tree.span,
            )
            .with_code("W0950"),
        );
    }
    // The names the registry RETIRED for good (no active name of the same part): a datum
    // document of the tree that carries one goes to the retired folder.
    let entries = project.registry.as_deref().unwrap_or(&[]);
    let discarded: Vec<String> = entries
        .iter()
        .filter(|e| !e.active && !entries.iter().any(|a| a.active && a.part == e.part))
        .map(|e| format!("[{},{}]", json(&e.name), json(&format!("name:{}", e.part))))
        .collect();
    // The export's SCOPE in the tree: its root's identity — what tells its assembly,
    // parameters and unnamed documents from those of another export in the same tree.
    let scope = match sites.get(name) {
        Some(site) => format!("name:{site}"),
        None => format!("design:{name}"),
    };
    let retired = tree
        .retired_path(conv, &subsystem)
        .map_or("null".to_string(), |p| json(&p));
    let line = format!(
        "{TREE_MARK}{{\"scope\":{},\"subsystem\":{},\"retired\":{retired},\"collapse\":{},\
         \"discarded\":[{}]}}\n",
        json(&scope),
        json(&subsystem),
        tree.collapse,
        discarded.join(",")
    );
    Some(TreePlacement {
        parts,
        parameters,
        assembly,
        line,
        warnings,
    })
}

/// Each part document's datum IDENTITY and its LEGACY name (`parts` order): a named part's
/// naming site `name:<file>:<fn>:<binding>` (`sites`: name → site; LANGUAGE.md §7.5 — a rename
/// keeps it), else its first occurrence's member path `member:<path>`; the legacy name is the
/// component name an export before part names gave it (the member's base name, made unique in
/// component order) — how `fusion-push` recognises the documents of such an export.
#[cfg(feature = "occt")]
fn part_keys(
    model: &datum_param::model::ParamModel,
    parts: &[(datum_param::model::ComponentId, String)],
    sites: &BTreeMap<String, String>,
) -> Vec<(String, String)> {
    let walked = datum_param::model::walk_occurrences(model, datum_param::model::MAX_OCCURRENCES);
    let mut taken: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    let mut out = Vec::new();
    for (c, name) in parts {
        let member = walked
            .iter()
            .find(|(_, _, o)| o.component == *c)
            .map(|(_, n, _)| n.clone())
            .unwrap_or_else(|| name.clone());
        let key = match sites.get(name) {
            Some(site) => format!("name:{site}"),
            None => format!("member:{member}"),
        };
        let base = datum_core::part_plan::base_name(&member);
        let base = if base.is_empty() {
            "part".to_string()
        } else {
            base
        };
        let mut legacy = base.clone();
        let mut k = 2;
        while taken.contains(&legacy) {
            legacy = format!("{base}_{k}");
            k += 1;
        }
        taken.insert(legacy.clone());
        out.push((key, legacy));
    }
    out
}

/// The `E0923` refusal of a `--part` name that names nothing (`names`: the components).
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn unknown_part(want: &str, model: &str, names: &[String]) -> Vec<datum_core::Diagnostic> {
    vec![datum_core::Diagnostic::error(
        format!(
            "`--part {want}` names no component or member of `{model}` (components: {})",
            names.join(", ")
        ),
        datum_core::span::Span::new(0, 0),
    )
    .with_code("E0923")]
}

/// FNV-1a 64 of `s` (a content hash without a dependency).
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn fnv(s: &str) -> u64 {
    s.bytes().fold(0xcbf2_9ce4_8422_2325u64, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

/// The MARK line of a file of the export with file stem `stem` whose content after that
/// line is `body`: `// datum export <stem> <hash of body>`.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn mark_line(stem: &str, body: &str) -> String {
    format!("// datum export {stem} {:016x}\n", fnv(body))
}

/// `body` as the export writes it: its [`mark_line`] first. A later export of the same stem
/// removes a stale file only when it still starts with its unchanged mark
/// ([`written_unchanged`]).
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn marked(stem: &str, body: &str) -> String {
    let mut s = mark_line(stem, body);
    s.push_str(body);
    s
}

/// Whether `path` is a plain file an export with file stem `stem` wrote and nobody changed
/// since: its first line is the [`mark_line`] of the rest. Anything else (another stem's,
/// a user's file, an edited script, a symlink, an unreadable or huge file) is not.
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn written_unchanged(path: &Path, stem: &str) -> bool {
    match std::fs::symlink_metadata(path) {
        Ok(m) if m.is_file() && m.len() <= 64 << 20 => {}
        _ => return false,
    }
    let Ok(text) = std::fs::read_to_string(path) else {
        return false;
    };
    let Some((first, body)) = text.split_once('\n') else {
        return false;
    };
    mark_line(stem, body).strip_suffix('\n') == Some(first)
}

/// Whether `name` is a file an export with file stem `stem` writes: `<stem>.ts`,
/// `<stem>.params.ts`, a data script `<stem>.data-<digits>.ts` or a stage script
/// `<stem>.stage-<digits>.ts` (exactly these — never
/// another stem's, nor a `--part` export's `<design>.<part>.fusion.*`).
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn is_export_file(name: &str, stem: &str) -> bool {
    let Some(rest) = name.strip_prefix(stem).and_then(|r| r.strip_prefix('.')) else {
        return false;
    };
    let numbered = |prefix: &str| {
        rest.strip_prefix(prefix)
            .and_then(|r| r.strip_suffix(".ts"))
            .is_some_and(|d| !d.is_empty() && d.bytes().all(|b| b.is_ascii_digit()))
    };
    let pcheck = rest
        .strip_prefix("pcheck-")
        .and_then(|r| r.strip_suffix(".ts"))
        .and_then(|r| r.split_once('-'))
        .is_some_and(|(a, b)| {
            [a, b]
                .iter()
                .all(|d| !d.is_empty() && d.bytes().all(|b| b.is_ascii_digit()))
        });
    rest == "ts"
        || rest == "params.ts"
        || rest == "parameters.ts"
        || pcheck
        || numbered("data-")
        || numbered("stage-")
        || numbered("lib-")
        || numbered("motion-")
}

/// The most bytes one script call carries: `DATUM_FUSION_CALL_BYTES` (a positive number;
/// read by the CLI only), else the Fusion MCP's ~30 KB
/// ([`datum_param::targets::fusion::MAX_CALL_BYTES`]).
fn call_bytes() -> usize {
    std::env::var("DATUM_FUSION_CALL_BYTES")
        .ok()
        .and_then(|v| v.trim().parse::<usize>().ok())
        .filter(|n| *n > 0)
        .unwrap_or(datum_param::targets::fusion::MAX_CALL_BYTES)
}

/// What was exported: every component with its role and its occurrences, the connectors.
#[cfg(feature = "occt")]
fn summary(
    model: &datum_param::model::ParamModel,
    lowered: &datum_param::export::Lowered,
    scope: &datum_param::target::Scope,
) {
    use datum_param::model::{ComponentRole, FeatureKind};
    let walked = datum_param::model::walk_occurrences(model, datum_param::model::MAX_OCCURRENCES);
    for (ci, c) in model.components.iter().enumerate() {
        if let datum_param::target::Scope::Component(id) = scope {
            if id.0 != ci {
                continue;
            }
        }
        let role = match &c.role {
            ComponentRole::Made if !c.occurrences.is_empty() && c.features.is_empty() => {
                "sub-assembly".to_string()
            }
            ComponentRole::LaserCut { kerf_mm, .. } => format!("laser_cut (kerf {kerf_mm} mm)"),
            ComponentRole::Made => "made".to_string(),
            ComponentRole::Purchased { designation } => format!("purchased {designation}"),
            ComponentRole::DeformedElement { .. } => "spring at its operating pose".to_string(),
            ComponentRole::Reference => "reference".to_string(),
        };
        let frozen = c
            .features
            .iter()
            .filter(|f| matches!(f.kind, FeatureKind::Frozen(_)))
            .count();
        let occ: Vec<String> = walked
            .iter()
            .filter(|(_, _, o)| o.component.0 == ci)
            .map(|(_, n, _)| format!("`{n}`"))
            .collect();
        println!(
            "component `{}` ({role}): {} occurrence{}{}; {} feature{}{}",
            c.name,
            occ.len(),
            if occ.len() == 1 { "" } else { "s" },
            if occ.is_empty() {
                String::new()
            } else {
                format!(" {}", occ.join(", "))
            },
            c.features.len(),
            if c.features.len() == 1 { "" } else { "s" },
            if frozen > 0 {
                format!(" ({frozen} frozen)")
            } else {
                String::new()
            }
        );
    }
    if matches!(scope, datum_param::target::Scope::Assembly) {
        let n = model.connectors.len();
        let j = model.joints.len();
        println!(
            "{} component{}, {} occurrence{}, {} connector{}, {} joint{}, {} fixed number{}",
            model.components.len(),
            if model.components.len() == 1 { "" } else { "s" },
            walked.len(),
            if walked.len() == 1 { "" } else { "s" },
            n,
            if n == 1 { "" } else { "s" },
            j,
            if j == 1 { "" } else { "s" },
            model.fixed.len(),
            if model.fixed.len() == 1 { "" } else { "s" }
        );
        for jt in &model.joints {
            let limits = jt
                .limits
                .map(|l| {
                    let v = |id| model.default_value(id).map(|q| q.value).unwrap_or(f64::NAN);
                    match jt.kind.limited() {
                        Some(datum_param::model::ValueKind::Angle) => format!(
                            ", {}° … {}°",
                            datum_core::ir::format_value(
                                (v(l.lo).to_degrees() * 1e9).round() / 1e9
                            ),
                            datum_core::ir::format_value(
                                (v(l.hi).to_degrees() * 1e9).round() / 1e9
                            )
                        ),
                        _ => format!(
                            ", {} mm … {} mm",
                            datum_core::ir::format_value(v(l.lo)),
                            datum_core::ir::format_value(v(l.hi))
                        ),
                    }
                })
                .unwrap_or_default();
            println!(
                "joint `{}` ({}{limits}): {}",
                jt.name,
                jt.kind.name(),
                jt.note
            );
        }
    }
    let _ = lowered;
}
