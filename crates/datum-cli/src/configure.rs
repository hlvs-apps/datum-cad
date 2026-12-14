//! What `datum configure` knows about a part function, and the ONE way its wrapper is
//! written. `--headless` and the viewer's parameter panel (`src/serve/`) both go through
//! here, so a wrapper saved from the panel is the one the command line writes.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use datum_core::ast::{Expr, Item, Program, Stmt};
use datum_core::configure::{
    discover_args, parse_generated_wrapper, parse_value, render_wrapper, resolve_target, ArgModel,
    GENERATED_HEADER,
};
use datum_core::diag::{render_all_mapped, SourceMap};
use datum_core::module::{EntryImport, LoadedModule};
use datum_core::units::Quantity;
use datum_core::Diagnostic;

use crate::serve::sources::datum_files;

/// Why nothing was written.
#[derive(Debug)]
pub(crate) struct Fail {
    /// What the command prints on stderr: diagnostics with their carets, then one `error:`
    /// line. Ends with a newline.
    pub report: String,
    /// 1: the source is wrong; 2: the invocation is.
    pub exit: u8,
}

impl Fail {
    fn usage(line: String) -> Self {
        Fail {
            report: format!("error: {line}\n"),
            exit: 2,
        }
    }

    pub(crate) fn print(&self) -> ExitCode {
        eprint!("{}", self.report);
        ExitCode::from(self.exit)
    }
}

/// A part function ready to be tuned.
pub(crate) struct Target {
    pub program: Program,
    sources: SourceMap,
    filename: String,
    /// The function's name in `program` (mangled for an imported module).
    pub symbol: String,
    pub model: ArgModel,
    /// How the design spells the functions of other modules.
    imports: Vec<EntryImport>,
}

/// The module loader: every `import` resolved, imported names mangled, cross-module paths
/// rewritten, so the flat program `build` would evaluate. A PREVIOUS generated `wrapper` (a
/// sibling inside the entry module) is left out, so a stale one (its `import` no longer
/// resolves, say) can always be regenerated and never stops a build of the part itself.
pub(crate) fn load_without(file: &Path, wrapper: &Path) -> LoadedModule {
    let generated = std::fs::read_to_string(wrapper).is_ok_and(|t| t.contains(GENERATED_HEADER));
    if generated && !same_file(wrapper, file) {
        datum_core::module::load_with_sibling(file, wrapper, "")
    } else {
        datum_core::module::load(file)
    }
}

/// Load `file` the way `build` does and find the part function: `fn_name` (`part` or
/// `alias::part`), else what `fn main` emits first.
pub(crate) fn load(file: &Path, fn_name: Option<&str>, output: &Path) -> Result<Target, Fail> {
    let filename = file.display().to_string();

    let loaded = load_without(file, output);
    let sources = SourceMap::new(
        filename.clone(),
        loaded.source.clone(),
        loaded.files.clone(),
    );
    if loaded.has_errors() {
        return Err(Fail {
            report: format!(
                "{}error: `{filename}` rejected at load/parse time\n",
                render_all_mapped(&loaded.diagnostics, &sources)
            ),
            exit: 1,
        });
    }
    let program = loaded.program;

    // Resolve the part function: `--fn` (local or `alias::name`), else the FIRST
    // `emit` in `fn main` (local or `alias::name`).
    let target = resolve_target(&program, &loaded.entry_imports, fn_name).map_err(|e| {
        Fail::usage(match fn_name {
            Some(_) => format!("[{}] {}", e.code(), e.message()),
            None => "[E0473] no `--fn <name>` given and the first `emit` in \
                     `fn main` does not name a user function to configure"
                .to_string(),
        })
    })?;
    let model = discover_args(&program, &target.symbol)
        .map_err(|e| Fail::usage(format!("[{}] {}", e.code(), e.message())))?
        .for_target(&target);
    Ok(Target {
        program,
        sources,
        filename,
        symbol: target.symbol,
        model,
        imports: loaded.entry_imports,
    })
}

/// Whether a design has the function `callee`: `part`, or `alias::part` of an imported module.
fn has_function(program: &Program, imports: &[EntryImport], callee: &str) -> bool {
    let symbol = match callee.split_once("::") {
        Some((alias, name)) => {
            let import = imports.iter().find(|i| i.alias == alias);
            import.map(|i| i.symbol(name))
        }
        None => Some(callee.to_string()),
    };
    let named = |item: &Item| matches!(item, Item::Fn(f) if Some(&f.name.node) == symbol.as_ref());
    program.iter().any(named)
}

/// The sources beside `file` that are designs of their own: a folder can hold many files with a
/// `fn main` each, and then every one is loaded alone. `loaded`: what `file` is made of.
fn other_designs(file: &Path, loaded: &SourceMap) -> Vec<PathBuf> {
    let Some(folder) = folder_of(file).filter(|_| !file.is_dir()) else {
        return Vec::new();
    };
    let ours: BTreeSet<PathBuf> = (loaded.files.iter())
        .filter_map(|f| std::fs::canonicalize(&f.path).ok())
        .collect();
    let mut others = datum_files(&folder);
    others.retain(|path| {
        let ours = std::fs::canonicalize(path).is_ok_and(|path| ours.contains(&path));
        !ours && wrapped(path).is_none()
    });
    others
}

/// Whether one of these designs has the function `callee`.
fn any_has(designs: &[PathBuf], callee: &str) -> bool {
    designs.iter().any(|design| {
        let loaded = datum_core::module::load(design);
        has_function(&loaded.program, &loaded.entry_imports, callee)
    })
}

/// The function a generated wrapper calls; `None` for any other file.
fn wrapped(file: &Path) -> Option<String> {
    let text = std::fs::read_to_string(file).ok()?;
    generated_call(&text).map(|(callee, _)| callee)
}

/// Where the viewer saves the values of `function` when nobody names a file: next to the design,
/// named after the part. `a::bracket` and `b::bracket` are two parts, so the alias is in the
/// name, joined by a sign that no function name has. So is the design's own name in a folder
/// where another design can have a `bracket` too.
pub(crate) fn default_output(design: &Path, function: &str) -> PathBuf {
    let folder = match design.is_dir() {
        true => design.to_path_buf(),
        false => folder_of(design).unwrap_or_default(),
    };
    let part = function.replace("::", "-");
    let plain = folder.join(format!("{part}.gen.datum"));
    let holds_it = |file: &PathBuf| wrapped(file).as_deref() == Some(function);

    let loaded = datum_core::module::load(design);
    let loaded = SourceMap::new(String::new(), loaded.source, loaded.files);
    let others = other_designs(design, &loaded);
    if others.is_empty() {
        // One module: a second wrapper would declare the same function again (E0383), so the one
        // that is there stays the one, whatever its name.
        let found = datum_files(&folder).into_iter().find(holds_it);
        return found.unwrap_or(plain);
    }
    let stem = design.file_stem().unwrap_or_default().to_string_lossy();
    let own = folder.join(format!("{stem}.{part}.gen.datum"));
    // From before the design was in the name, or before there was a second one: it is of this
    // design when no other one has the function.
    if !own.exists() && holds_it(&plain) && !any_has(&others, function) {
        return plain;
    }
    own
}

impl Target {
    /// Whether `callee` is still a part that somebody can tune: in this design, or in another one
    /// of the same folder.
    fn still_there(&self, callee: &str) -> bool {
        has_function(&self.program, &self.imports, callee)
            || any_has(
                &other_designs(Path::new(&self.filename), &self.sources),
                callee,
            )
    }

    /// The part's source does not evaluate with these pins.
    fn rejected(&self, errors: &[Diagnostic], what: &str) -> Fail {
        Fail {
            report: format!(
                "{}error: `{}` rejected — {what}\n",
                render_all_mapped(errors, &self.sources),
                self.filename
            ),
            exit: 1,
        }
    }
}

/// What the wrapper pins before the user says anything: the FREE rows at their defaults. A
/// DERIVED row stays out, so it follows its formula.
pub(crate) fn default_pins(model: &ArgModel) -> BTreeMap<String, Quantity> {
    model
        .rows
        .iter()
        .filter(|row| !row.derived)
        .filter_map(|row| Some((row.name.clone(), row.default?)))
        .collect()
}

/// One pin, `value` as typed (`62.5mm`, `90deg`, `4`, `20N`, `12mm²`): its unit must be one
/// of the argument's dimension. `Err`: the `E0477` message.
pub(crate) fn parse_pin(model: &ArgModel, name: &str, value: &str) -> Result<Quantity, String> {
    let row = model
        .rows
        .iter()
        .find(|r| r.name == name)
        .ok_or_else(|| format!("`{name}` is not a tunable argument of `{}`", model.fn_name))?;
    parse_value(name, value, row.dim)
}

/// What an earlier wrapper holds for the part function as it is now.
#[derive(Debug, Default)]
pub(crate) struct Earlier {
    pub pins: BTreeMap<String, Quantity>,
    /// Values the function has no parameter for any more, `w = 50mm`.
    dropped: Vec<String>,
    /// It is the wrapper of this function instead, so none of its values count.
    other: Option<String>,
}

impl Earlier {
    /// What was not taken over, for whoever opens the panel.
    pub(crate) fn lost(&self, output: &Path, target: &Target) -> Option<String> {
        let file = output.file_name().unwrap_or_default().to_string_lossy();
        if let Some(other) = &self.other {
            let save = match target.still_there(other) {
                true => {
                    "which is still there, so Save is refused until you rename or move the file"
                }
                false => "which is gone; Save replaces them",
            };
            return Some(format!(
                "`{file}` holds the values of another function, `{other}`, {save}"
            ));
        }
        (!self.dropped.is_empty()).then(|| {
            format!(
                "`{file}` holds values the part has no parameter for any more; they were \
                 dropped: {}",
                self.dropped.join(", ")
            )
        })
    }
}

/// What is in the file a wrapper would go to must stay: saving would destroy somebody's work.
#[derive(Debug)]
pub(crate) enum NotOurs<'a> {
    HandWritten(&'a Path),
    /// The wrapper of this function, which is still there: the only record of its values.
    OtherPart(&'a Path, String),
}

impl NotOurs<'_> {
    /// For the command line.
    pub(crate) fn fail(&self) -> Fail {
        Fail::usage(match self {
            NotOurs::HandWritten(file) => format!(
                "[E0479] `{}` already exists and is not a `datum configure` \
                 generated wrapper — refusing to overwrite a hand-written file; \
                 choose a different `-o`",
                file.display()
            ),
            NotOurs::OtherPart(file, part) => format!(
                "[E0479] `{}` holds the values of another function, `{part}`, which is still \
                 there — refusing to overwrite them; choose a different `-o`",
                file.display()
            ),
        })
    }
}

/// For the panel, where nobody typed a `-o`.
impl std::fmt::Display for NotOurs<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let (file, why) = match self {
            NotOurs::HandWritten(file) => (
                file,
                "that file exists and was not made by datum, or was changed by hand".to_string(),
            ),
            NotOurs::OtherPart(file, part) => (
                file,
                format!("that file holds the values of another function, `{part}`, which is still there"),
            ),
        };
        let file = file.display();
        write!(
            f,
            "[E0479] Save would write `{file}`, but {why}. Rename or move it first"
        )
    }
}

/// Whether a new wrapper may take the place of what is at `output`. `Some`: that is the wrapper
/// of this other function, which is gone (it was renamed, say).
pub(crate) fn replaceable<'a>(
    output: &'a Path,
    target: &Target,
) -> Result<Option<String>, NotOurs<'a>> {
    match earlier(output, &target.model)?.other {
        Some(other) if target.still_there(&other) => Err(NotOurs::OtherPart(output, other)),
        other => Ok(other),
    }
}

/// Read the wrapper at `output`, the only record of an earlier session. The source may have
/// moved on since: what still fits is taken over and the rest is reported. Whether the file may
/// be written again says [`replaceable`].
pub(crate) fn earlier<'a>(output: &'a Path, model: &ArgModel) -> Result<Earlier, NotOurs<'a>> {
    let text = match std::fs::read_to_string(output) {
        Ok(text) => text,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Earlier::default()),
        // Whatever is there, it is not text of ours.
        Err(_) => return Err(NotOurs::HandWritten(output)),
    };
    // First, because the strict reading below overlooks what somebody has added to the file.
    let (callee, values) = generated_call(&text).ok_or(NotOurs::HandWritten(output))?;
    let mut earlier = Earlier::default();
    if let Some(pins) = parse_generated_wrapper(&text, model) {
        earlier.pins = pins;
        return Ok(earlier);
    }
    if callee != model.callee {
        earlier.other = Some(callee);
        return Ok(earlier);
    }
    for given in values {
        // Each value on its own, by the same rules as a whole wrapper.
        let alone = format!(
            "{GENERATED_HEADER}\nfn {}_configured() {{ return {callee}({}); }}",
            model.fn_name, given.source
        );
        match parse_generated_wrapper(&alone, model) {
            Some(fits) => earlier.pins.extend(fits),
            None => earlier
                .dropped
                .push(format!("{} = {}", given.name, given.value)),
        }
    }
    Ok(earlier)
}

/// One value of a generated wrapper: `c.tb`, `4mm`, and the argument that says only this,
/// `c: cfg(tb: 4mm)`.
struct Given {
    name: String,
    value: String,
    source: String,
}

/// The first line of every wrapper.
const FIRST_LINE: &str = "// GENERATED by `datum configure` — do not edit by hand.";

/// The call in a file that [`render_wrapper`] wrote, whatever the function: what it calls, and
/// every value. `None` for any other file, also for a wrapper somebody has added something to: a
/// parameter, a comment, a formula. Only another number is as good as ours, since it is taken
/// over; and how the lines are broken does not matter.
fn generated_call(text: &str) -> Option<(String, Vec<Given>)> {
    let parsed = datum_core::parser::parse_source(text);
    if !parsed.errors.is_empty() {
        return None;
    }
    let (import, wrapper) = match &parsed.program[..] {
        [Item::Fn(wrapper)] => (None, wrapper),
        [Item::Import(import), Item::Fn(wrapper)] => (Some(import), wrapper),
        _ => return None,
    };
    if !wrapper.params.is_empty() || wrapper.vis.is_public() {
        return None;
    }
    let call = match &wrapper.body.stmts[..] {
        [Stmt::Return { value, .. }] => value,
        [Stmt::Expr { expr, .. }] => expr,
        _ => return None,
    };
    let Expr::Call { callee, args, .. } = call else {
        return None;
    };
    let (alias, part) = match callee.as_ref() {
        Expr::Ident { name, .. } => (None, name),
        Expr::Path { module, name, .. } => (Some(&module.node), &name.node),
        _ => return None,
    };
    // It is named after the part, and imports exactly the module the part is in.
    if wrapper.name.node != format!("{part}_configured") || alias != import.map(|i| &i.module) {
        return None;
    }
    let written = |e: &Expr| text.get(e.span().start..e.span().end).map(str::to_string);
    // The two lines at its top are the only comments.
    let mut code = text.to_string();
    if let Some(import) = import {
        // A path may have `//` in it.
        let path = import.path.span;
        code.replace_range(path.start..path.end, "");
    }
    let comments = code
        .lines()
        .filter_map(|l| Some(l[l.find("//")?..].trim_end()));
    if !comments.eq([FIRST_LINE, &format!("// Source fn: {}", written(callee)?)]) {
        return None;
    }
    let mut values = Vec::new();
    for arg in args {
        let name = &arg.name.as_ref()?.node;
        match &arg.value {
            // A struct parameter: its constructor's arguments are the values.
            Expr::Call {
                callee,
                args: fields,
                ..
            } if fields.iter().any(|f| f.name.is_some()) => {
                let constructor = written(callee)?;
                for field in fields {
                    if !constant(&field.value) {
                        return None;
                    }
                    let (of, value) = (&field.name.as_ref()?.node, written(&field.value)?);
                    values.push(Given {
                        name: format!("{name}.{of}"),
                        source: format!("{name}: {constructor}({of}: {value})"),
                        value,
                    });
                }
            }
            value => {
                if !constant(value) {
                    return None;
                }
                let value = written(value)?;
                values.push(Given {
                    name: name.clone(),
                    source: format!("{name}: {value}"),
                    value,
                });
            }
        }
    }
    Some((written(callee)?, values))
}

/// Whether a value is a number, however it is spelled (`0.002 * (9806.65N / standard_gravity())`)
/// and not something of the user's: a name, or a call of their function.
fn constant(value: &Expr) -> bool {
    match value {
        Expr::Number { .. } | Expr::Int { .. } => true,
        Expr::Unary { operand, .. } => constant(operand),
        Expr::Binary { lhs, rhs, .. } => constant(lhs) && constant(rhs),
        Expr::Call { callee, args, .. } => {
            let builtin =
                |name: &str| name == "standard_gravity" || datum_core::units::is_math_builtin(name);
            matches!(callee.as_ref(), Expr::Ident { name, .. } if builtin(name))
                && args.iter().all(|a| a.name.is_none() && constant(&a.value))
        }
        _ => false,
    }
}

/// A wrapper that was written.
#[derive(Debug)]
pub(crate) struct Written {
    /// `OK: wrote …`
    pub line: String,
    /// The file lies where its own call cannot resolve; it replaced another one.
    pub notes: Vec<String>,
}

/// Check and write the wrapper: the free rows at their defaults, overridden by `sets`.
/// Nothing is written unless it compiles next to `file`.
pub(crate) fn write_wrapper(
    file: &Path,
    output: &Path,
    target: &Target,
    sets: &BTreeMap<String, Quantity>,
) -> Result<Written, Fail> {
    let Target {
        program,
        filename,
        symbol,
        model,
        ..
    } = target;
    let mut pinned = default_pins(model);
    pinned.extend(sets.iter().map(|(name, q)| (name.clone(), *q)));

    // E0478: a REQUIRED parameter (no default at all, not derived) with no pinned
    // value has nothing to write — the old silent-0mm hole.
    if let Some(row) = model
        .rows
        .iter()
        .find(|row| row.is_required() && !pinned.contains_key(&row.name))
    {
        return Err(Fail::usage(format!(
            "[E0478] required parameter `{}` of `{}` has no value — pass \
             `--set {}=<value>` or set it in the parameter panel",
            row.name, model.fn_name, row.name
        )));
    }

    // V5: a default that FAILS to evaluate (divide-by-zero, unit mismatch, …) is a
    // SOURCE error (exit 1) with its real span — what `datum build` would say — not
    // a usage code. Validate the pinned + derived resolution BEFORE the E0476
    // wrapper compile-check. `evaluate_for_configure` is pure datum-core (no OCCT).
    let errors: Vec<Diagnostic> =
        datum_core::eval::evaluate_for_configure(program, symbol, &pinned)
            .diagnostics
            .into_iter()
            .filter(|d| d.severity == datum_core::Severity::Error)
            .collect();
    if !errors.is_empty() {
        return Err(target.rejected(&errors, "a parameter default failed to evaluate"));
    }

    let text = render_wrapper(model, &pinned);

    // Never destroy a hand-written file (or the input source itself — `configure
    // part.datum -o part.datum`). Checked BEFORE the compile-check, which would
    // otherwise judge the wrapper standing in for that very file.
    let replaced = replaceable(output, target).map_err(|e| e.fail())?;

    // Compile-check the wrapper as a SIBLING file of the entry module (the Go-style
    // folder, through the same module loader): its call resolves the part and its
    // `import` (an imported part) resolves against the entry's directory. A wrapper
    // that cannot resolve the part is E0476.
    let check = datum_core::pipeline::compile_path_with_sibling(file, output, &text);
    if !check.accepted() {
        return Err(Fail {
            report: format!(
                "{}error: [E0476] the generated wrapper does not compile against `{filename}` — \
                 put the part in its own single-module directory so the Go-style sibling \
                 resolves it\n",
                render_all_mapped(&check.diagnostics, &check.source_map(filename))
            ),
            exit: 1,
        });
    }

    std::fs::write(output, &text)
        .map_err(|e| Fail::usage(format!("cannot write `{}`: {e}", output.display())))?;

    // The wrapper is a Go-style SIBLING: its call (and its `import`, written relative
    // to the entry module's directory) resolve only when it is saved in that folder.
    let module_dir = if file.is_dir() {
        Some(file.to_path_buf())
    } else {
        folder_of(file)
    };
    let mut notes = Vec::new();
    if let Some(other) = replaced {
        notes.push(format!(
            "note: `{}` held the wrapper of another function, `{other}`, which is gone; it is replaced",
            output.display()
        ));
    }
    match (module_dir, folder_of(output)) {
        (Some(module), Some(out)) if !same_file(&module, &out) => notes.push(format!(
            "note: `{}` is not in the entry module's folder `{}`: the wrapper is a Go-style \
             sibling — move it there for `{}_configured()` (and its import) to resolve",
            output.display(),
            module.display(),
            model.fn_name
        )),
        _ => {}
    }
    Ok(Written {
        line: format!(
            "OK: wrote {} — fn {}_configured() pins {} argument(s)",
            output.display(),
            model.fn_name,
            pinned.len()
        ),
        notes,
    })
}

/// `--render`: the part with these pins as PNGs in `dir`, a shaded picture and the three
/// plans with the tunable arguments on them. The files written.
#[cfg(feature = "occt")]
pub(crate) fn render(
    target: &Target,
    sets: &BTreeMap<String, Quantity>,
    dir: &Path,
) -> Result<Vec<PathBuf>, Fail> {
    use datum_core::dimension::{driven_dimensions, project_dims};
    use datum_core::draw::ViewDir;
    use datum_core::geom::{lower_shape_to, GeometryBackend, GeometryError};
    use datum_core::Severity;

    let mut pinned = default_pins(&target.model);
    pinned.extend(sets.iter().map(|(name, q)| (name.clone(), *q)));
    let eval = datum_core::eval::evaluate_for_configure(&target.program, &target.symbol, &pinned);
    let mut errors: Vec<Diagnostic> = eval.diagnostics;
    errors.retain(|d| d.severity == Severity::Error);
    // Values the part itself forbids would only draw a broken part.
    errors.extend(
        (eval.design.requirements.iter())
            .filter(|r| !r.holds)
            .map(|r| {
                Diagnostic::error(
                    format!("requirement does not hold: {}", r.description),
                    r.span,
                )
                .with_code("E0402")
            }),
    );
    if !errors.is_empty() {
        return Err(target.rejected(&errors, "the part does not build with these values"));
    }
    let failed = |what: &str, e: &dyn std::fmt::Display| Fail {
        report: format!("error: {what}: {e}\n"),
        exit: 1,
    };
    let root = (eval.root).ok_or_else(|| failed("nothing to draw", &"the part is empty"))?;

    let mut backend = datum_occt::OcctBackend::new();
    let (part, _) = lower_shape_to(&eval.design, &mut backend, root)
        .map_err(|e| target.rejected(&e, "the part does not build with these values"))?;
    let no_picture = |e: GeometryError| match e.code {
        Some(code) => failed(&format!("[{code}] no picture"), &e.message),
        None => failed("no picture", &e.message),
    };

    let (w, h) = (1000, 760);
    let ((dx, dy, dz), (ux, uy, uz)) = (ViewDir::Iso.dir(), ViewDir::Iso.up());
    let rgb = (backend.render_shaded(part, dx, dy, dz, ux, uy, uz, w, h)).map_err(no_picture)?;
    let mut pictures = vec![(
        "view3d.png",
        datum_core::draw_png::encode_rgb_png(w, h, &rgb),
    )];
    let dims = driven_dimensions(&eval.design, root);
    for (name, view) in [
        ("front.png", ViewDir::Front),
        ("top.png", ViewDir::Top),
        ("right.png", ViewDir::Right),
    ] {
        let ((dx, dy, dz), (ux, uy, uz)) = (view.dir(), view.up());
        let edges = (backend.project_hlr(part, dx, dy, dz, ux, uy, uz)).map_err(no_picture)?;
        let png = crate::plan_view::plan_png(view.label(), &edges, &project_dims(&dims, view));
        pictures.push((name, png));
    }

    let io = |path: &Path, e: std::io::Error| Fail {
        report: format!("error: cannot write `{}`: {e}\n", path.display()),
        exit: 2,
    };
    std::fs::create_dir_all(dir).map_err(|e| io(dir, e))?;
    (pictures.into_iter())
        .map(|(name, png)| {
            let path = dir.join(name);
            std::fs::write(&path, png).map_err(|e| io(&path, e))?;
            Ok(path)
        })
        .collect()
}

/// The folder a file lies in, `.` for a bare name.
fn folder_of(file: &Path) -> Option<PathBuf> {
    file.parent().map(|p| {
        if p.as_os_str().is_empty() {
            PathBuf::from(".")
        } else {
            p.to_path_buf()
        }
    })
}

/// Whether two paths name the same file / directory on disk (canonicalized; a path
/// that cannot be resolved is never "the same").
fn same_file(a: &Path, b: &Path) -> bool {
    match (std::fs::canonicalize(a), std::fs::canonicalize(b)) {
        (Ok(x), Ok(y)) => x == y,
        _ => false,
    }
}
