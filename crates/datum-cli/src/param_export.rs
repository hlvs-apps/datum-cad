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
//! FAIL, `3` INDETERMINATE). Then datum's OWN geometry build of every deliverable at the
//! exported values (the lowering `datum build` runs): a value the kernel refuses (a zero box
//! side, `E0422`) is that build's error, exit `1`, nothing written.
//!
//! **Files** (deterministic names, in `-o`, a DIRECTORY): `<design>.fusion.ts` (the build
//! script for `MCP.ExecuteTypeScript`), `<design>.fusion.params.ts` (sets the free
//! parameters of the OPEN document — written with their export values, edit and run it)
//! when the model has a free parameter a target can follow (it checks that the open design
//! is this export and that datum's conditions on the parameters hold at the new values
//! before it assigns any), and, when a frozen body is too large for one call (~30 KB), the
//! data scripts `<design>.fusion.data-NN.ts` to run FIRST, in the order the main script's
//! header lists. `--part <name>` emits one component alone (`<design>.<part>.fusion.ts`).
//! Files are staged and moved into place at once ([`crate::part_export::write_files`]); an
//! earlier export's files of the same stem this one does not write are removed in the same
//! transaction.
//!
//! Warnings (`W0901`, `W0910`–`W0913`, `W0920`–`W0923`, `W0940`, `W0941`) go to stderr.
//! `--strict` refuses (`E0920`, exit 1, nothing written) an export with any FALLBACK: a frozen
//! number or body, a feature held in its export form, a pose its joint does not follow, a
//! loop the joints cannot keep closed, a freedom exported rigid, a structural parameter, a
//! derived parameter or a decision no expression records, a component the target could not
//! build, a condition Fusion cannot check, a file over the size of one call.

use std::collections::BTreeMap;
use std::path::Path;
use std::process::ExitCode;

use datum_core::diag::{render_all_mapped, SourceMap};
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
}

/// The warning codes of a FALLBACK — what `--strict` refuses (see the module docs).
pub const FALLBACK_CODES: [&str; 11] = [
    "W0901", "W0910", "W0911", "W0912", "W0913", "W0920", "W0921", "W0922", "W0923", "W0940",
    "W0941",
];

/// The diagnostic codes that are USAGE errors of the invocation (exit 2).
const USAGE_CODES: [&str; 6] = ["E0473", "E0475", "E0477", "E0478", "E0509", "E0923"];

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

/// The `--set` pins, parsed against the part function's tunable arguments (configure's
/// syntax and codes: `E0473` / `E0475` / `E0477`, exit 2).
fn pins(
    file: &Path,
    fn_name: Option<&str>,
    sets: &[String],
) -> Result<BTreeMap<String, Quantity>, ExitCode> {
    let mut out = BTreeMap::new();
    if sets.is_empty() {
        return Ok(out);
    }
    let loaded = datum_core::module::load(file);
    if loaded.has_errors() {
        // The compile reports the load errors with their carets.
        return Ok(out);
    }
    let target = match datum_core::configure::resolve_target(
        &loaded.program,
        &loaded.entry_imports,
        fn_name,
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
    for spec in sets {
        match crate::parse_set(spec, &model) {
            Ok((name, q)) => {
                out.insert(name, q);
            }
            Err(msg) => {
                eprintln!("error: [E0477] {msg}");
                return Err(ExitCode::from(2));
            }
        }
    }
    Ok(out)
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
        "error: this `datum` was built without OCCT (--no-default-features); the parametric \
         export needs the `occt` feature (its frozen bodies are the kernel's exact B-rep) — \
         nothing was written"
    );
    ExitCode::FAILURE
}

#[cfg(feature = "occt")]
fn run_inner(args: &TargetArgs<'_>) -> ExitCode {
    use datum_param::export::{emit, prepare, LowerOptions};
    use datum_param::target::{EmitOptions, Scope};

    let (file, output) = (args.file, args.output);
    let filename = file.display().to_string();
    // The ordinary compile: the design must be accepted as `datum export` accepts it (and
    // its `fn main` names the build's default process).
    let result = crate::compile_input(file);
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
    let pinned = match pins(file, args.fn_name, args.sets) {
        Ok(p) => p,
        Err(code) => return code,
    };
    let input = datum_core::pipeline::CompileInput::Path(file);
    let prepared = match prepare(input, args.fn_name, &pinned) {
        Ok(p) => p,
        Err(diags) => {
            eprint!("{}", render_all_mapped(&diags, &source));
            eprintln!("error: the parametric compile of `{filename}` failed — nothing was written");
            return exit_of(&diags);
        }
    };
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
        println!(
            "note: `fn main` emits `{name}` {} times; exported: the first ({}) — the others ({}) \
             are other deliverables of the build (`--set` moves the export to their values)",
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
    // datum's OWN geometry build of the exported design (the lowering `datum build` /
    // `datum export` run): values the compile accepts but the kernel cannot build (a zero
    // box side, E0422) are refused here, never written as a script.
    for &root in &roots {
        match datum_core::geom::lower_shape_to_with_warnings(design, &mut backend, root) {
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
    if let Err(code) = crate::pre_write_gate(design, &roots, &source) {
        eprintln!("error: the design was refused before writing — nothing was written");
        return code;
    }
    if args.check_obligations {
        let code = crate::discharge_obligations(design, &source, true, args.fem, &roots);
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
            Err(vec![datum_core::Diagnostic::error(
                format!(
                    "`--part {want}` names no component or member of `{}` (components: {})",
                    model.name,
                    names.join(", ")
                ),
                datum_core::span::Span::new(0, 0),
            )
            .with_code("E0923")])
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
    };
    let target = datum_param::targets::fusion::FusionCallsTarget {
        max_call_bytes: call_bytes(),
    };
    let (lowered, files) = match emit(
        &prepared,
        &mut backend,
        &target,
        &options,
        &scope_of,
        &LowerOptions::default(),
    ) {
        Ok(x) => x,
        Err(diags) => {
            eprint!("{}", render_all_mapped(&diags, &source));
            eprintln!("error: the parametric export of `{name}` failed — nothing was written");
            return exit_of(&diags);
        }
    };
    if !lowered.diagnostics.is_empty() {
        eprint!("{}", render_all_mapped(&lowered.diagnostics, &source));
    }
    let model = &lowered.model;

    // The files: the build script, the parameters script, the frozen-data scripts.
    let scope = match scope_of(model) {
        Ok(s) => s,
        Err(diags) => {
            eprint!("{}", render_all_mapped(&diags, &source));
            return exit_of(&diags);
        }
    };
    let mut out: Vec<(String, String)> = files.into_iter().map(|f| (f.path, f.contents)).collect();
    let defaults: BTreeMap<String, Quantity> = model
        .params
        .iter()
        .filter(|p| !p.structural && matches!(p.role, datum_param::model::ParamRole::Free { .. }))
        .map(|p| (p.name.clone(), p.default))
        .collect();
    if !defaults.is_empty() {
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

    // What the target's files cannot carry: a condition Fusion cannot check (W0922), a
    // script over the size of one call (W0923).
    let mut target_warnings: Vec<datum_core::Diagnostic> = Vec::new();
    for g in datum_param::targets::fusion::unchecked_guards(model) {
        target_warnings.push(
            datum_core::Diagnostic::warning(
                format!(
                    "the design's condition {g} is not checked in Fusion: a parameter change \
                     there that decides it otherwise builds geometry datum would not build \
                     (check such values in datum and re-export)"
                ),
                datum_core::span::Span::new(0, 0),
            )
            .with_code("W0922"),
        );
    }
    let limit = call_bytes();
    for (n, c) in &out {
        if c.len() > limit {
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
    // a bigger split, a parameters script) are removed in the same transaction.
    let bytes: Vec<(String, &[u8])> = out.iter().map(|(n, c)| (n.clone(), c.as_bytes())).collect();
    let ours = |n: &str| is_export_file(n, &file_stem);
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
    println!(
        "OK: wrote {} file{} to {}",
        written.len(),
        if written.len() == 1 { "" } else { "s" },
        output.display()
    );
    crate::joint_exit(ExitCode::SUCCESS)
}

/// Whether `name` is a file an export with file stem `stem` writes: `<stem>.ts`,
/// `<stem>.params.ts` or a data script `<stem>.data-<digits>.ts` (exactly these — never
/// another stem's, nor a `--part` export's `<design>.<part>.fusion.*`).
#[cfg_attr(not(feature = "occt"), allow(dead_code))]
fn is_export_file(name: &str, stem: &str) -> bool {
    let Some(rest) = name.strip_prefix(stem).and_then(|r| r.strip_prefix('.')) else {
        return false;
    };
    rest == "ts"
        || rest == "params.ts"
        || rest
            .strip_prefix("data-")
            .and_then(|r| r.strip_suffix(".ts"))
            .is_some_and(|d| !d.is_empty() && d.bytes().all(|b| b.is_ascii_digit()))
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
            ComponentRole::Made => "made".to_string(),
            ComponentRole::Purchased { designation } => format!("purchased {designation}"),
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
