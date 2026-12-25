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
use datum_core::module::{resolve_entry, EntryImport, LoadedModule};
use datum_core::units::Quantity;
use datum_core::Diagnostic;

use crate::serve::sources::{datum_files, name};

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
    pub sources: SourceMap,
    filename: String,
    /// The function's name in `program` (mangled for an imported module).
    pub symbol: String,
    pub model: ArgModel,
    /// How the design spells the functions of other modules.
    imports: Vec<EntryImport>,
    /// The printer calibration its printed threads are built with (LANGUAGE.md §11.4).
    pub calibration: datum_core::calibration::Calibration,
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

    // The printer calibration its printed threads are built with (LANGUAGE.md §11.4).
    // (The viewer calls this again and again: a printer that is gone must not end it.)
    let printers = crate::read_calibration(file);
    if let Some(why) = &printers.flag_error {
        return Err(Fail::usage(why.clone()));
    }
    if printers.has_errors() {
        return Err(Fail {
            report: format!(
                "{}error: `{filename}` rejected: its printer calibration is broken\n",
                render_all_mapped(&printers.diagnostics, &printers.source_map())
            ),
            exit: 1,
        });
    }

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
    if let Some(message) = model.missing_text() {
        return Err(Fail::usage(format!("[E0478] {message}")));
    }
    Ok(Target {
        program,
        sources,
        filename,
        symbol: target.symbol,
        model,
        imports: loaded.entry_imports,
        calibration: printers.calibration,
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

/// What a search for a function in some designs came to.
enum Found {
    Here,
    /// It is in none that could be read, but this file has errors.
    Unread(String),
    Nowhere,
}

/// Look for the function `callee` in these designs, without the wrapper at `wrapper`.
fn look_for(callee: &str, designs: &BTreeSet<PathBuf>, wrapper: &Path) -> Found {
    let mut found = Found::Nowhere;
    for design in designs {
        let loaded = load_without(design, wrapper);
        if has_function(&loaded.program, &loaded.entry_imports, callee) {
            return Found::Here;
        }
        let is_error = |d: &&Diagnostic| d.severity == datum_core::Severity::Error;
        let error = loaded.diagnostics.iter().find(is_error);
        if let (Some(error), Found::Nowhere) = (error, &found) {
            let name = design.display().to_string();
            let sources = SourceMap::new(name, loaded.source.clone(), loaded.files.clone());
            let file = Path::new(sources.locate(error.span).0);
            let file = file.file_name().unwrap_or(file.as_os_str());
            found = Found::Unread(file.to_string_lossy().into_owned());
        }
    }
    found
}

/// The designs of a folder, each as the loader takes it: one for a folder that is a module, else
/// one for every file.
fn designs_in(folder: &Path) -> BTreeSet<PathBuf> {
    let files = datum_files(folder).into_iter();
    files
        .filter(|file| wrapped(file).is_none())
        .map(|file| resolve_entry(&file))
        .collect()
}

/// The function a generated wrapper calls; `None` for any other file.
fn wrapped(file: &Path) -> Option<String> {
    let text = std::fs::read_to_string(file).ok()?;
    generated_call(&text).map(|(called, _)| called.callee)
}

/// The two names [`default_output`] chooses from: after the part alone, and after the design too.
fn default_names(design: &Path, function: &str) -> (PathBuf, PathBuf) {
    let folder = module_folder(design).unwrap_or_default();
    let part = function.replace("::", "-");
    let stem = design.file_stem().unwrap_or_default().to_string_lossy();
    (
        folder.join(format!("{part}.gen.datum")),
        folder.join(format!("{stem}.{part}.gen.datum")),
    )
}

/// Where the viewer saves the values of `function` when nobody names a file: next to the design,
/// named after the part. `a::bracket` and `b::bracket` are two parts, so the alias is in the
/// name, joined by a sign that no function name has. So is the design's own name in a folder
/// where another design can have a `bracket` too.
pub(crate) fn default_output(design: &Path, function: &str) -> PathBuf {
    let (plain, own) = default_names(design, function);
    let holds_it = |file: &PathBuf| wrapped(file).as_deref() == Some(function);

    let loaded = datum_core::module::load(design);
    let loaded = SourceMap::new(String::new(), loaded.source, loaded.files);
    let others = other_designs(design, &loaded);
    if others.is_empty() {
        // One module: a second wrapper would declare the same function again (E0383), so the one
        // that is there stays the one, whatever its name.
        let folder = module_folder(design).unwrap_or_default();
        let found = datum_files(&folder).into_iter().find(holds_it);
        return found.unwrap_or(plain);
    }
    // From before the design was in the name, or before there was a second one: it is of this
    // design when no other one has the function. [`passed_over`] says so when it is not.
    let others = others.into_iter().collect();
    let only_ours = || matches!(look_for(function, &others, &plain), Found::Nowhere);
    if !own.exists() && holds_it(&plain) && only_ours() {
        return plain;
    }
    own
}

/// The wrapper of `function` that [`default_output`] did not take, because another design of the
/// folder can have made it. Nothing once `output` is there: then it has this design's values.
fn passed_over(design: &Path, function: &str, output: &Path) -> Option<PathBuf> {
    let (plain, own) = default_names(design, function);
    let chosen = output.file_name() == own.file_name()
        && same_file(&folder_of(output)?, &folder_of(&own)?)
        && !output.exists();
    (chosen && wrapped(&plain).as_deref() == Some(function)).then_some(plain)
}

impl Target {
    /// Why the wrapper of `other` at `output` must stay: its function is still a part that somebody
    /// can tune, in this design, in one beside it or in one beside the wrapper, or it may be.
    /// `None`: it is gone.
    fn still_there(&self, other: &Called, output: &Path) -> Option<String> {
        let there = || Some("which is still there".to_string());
        if has_function(&self.program, &self.imports, &other.callee) {
            return there();
        }
        let here = module_folder(Path::new(&self.filename)).unwrap_or_default();
        let beside = folder_of(output).unwrap_or_default();
        let mut designs = designs_in(&here);
        let mut unknown = None;
        if !same_file(&here, &beside) {
            let there = designs_in(&beside);
            if there.is_empty() {
                // Made from a design somewhere else, and the file does not say which.
                unknown = Some("no design lies beside the file".to_string());
            }
            designs.extend(there);
        }
        let mut searches = vec![(other.callee.as_str(), designs)];
        // The wrapper has its own `import`, so it works without a design that has one.
        if let (Some((_, part)), Some(import)) = (other.callee.split_once("::"), &other.import) {
            let modules = [here, beside].map(|folder| folder.join(import));
            let modules = modules.into_iter().filter(|module| module.exists());
            searches.push((part, modules.collect()));
        }
        for (callee, designs) in searches {
            match look_for(callee, &designs, output) {
                Found::Here => return there(),
                Found::Unread(file) => unknown = Some(format!("`{file}` has errors")),
                Found::Nowhere => {}
            }
        }
        unknown.map(|why| format!("which may still be there ({why})"))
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
        .ok_or_else(|| model.not_settable(name))?;
    parse_value(name, value, row.dim)
}

/// What an earlier wrapper holds for the part function as it is now.
#[derive(Debug, Default)]
pub(crate) struct Earlier {
    pub pins: BTreeMap<String, Quantity>,
    /// Values the function has no parameter for any more, `w = 50mm`; of the wrapper of another
    /// function the texts.
    dropped: Vec<String>,
    /// It is the wrapper of this function instead, so none of its values count.
    other: Option<Called>,
}

impl Earlier {
    /// What was not taken over, for whoever opens the panel.
    pub(crate) fn lost(&self, output: &Path, target: &Target) -> Option<String> {
        if let Some(other) = &self.other {
            let save = match target.still_there(other, output) {
                Some(why) => {
                    format!("{why}, so Save is refused until you rename or move the file")
                }
                None => "which is gone; Save replaces them".to_string(),
            };
            return Some(format!(
                "`{}` holds the values of another function, `{}`, {save}",
                name(output),
                other.callee
            ));
        }
        let function = &target.model.callee;
        if let Some(plain) = passed_over(Path::new(&target.filename), function, output) {
            return Some(format!(
                "`{}` holds values for `{function}` that were not taken over, because another \
                 design in this folder has a part of that name too, or may have one; Save writes \
                 `{}` and leaves them where they are",
                name(&plain),
                name(output)
            ));
        }
        self.gone(output)
    }

    /// The values that the part has no parameter for.
    fn gone(&self, output: &Path) -> Option<String> {
        (!self.dropped.is_empty()).then(|| {
            format!(
                "`{}` holds values the part has no parameter for any more; they were dropped: {}",
                name(output),
                self.dropped.join(", ")
            )
        })
    }
}

/// What is in the file a wrapper would go to must stay: saving would destroy somebody's work.
#[derive(Debug)]
pub(crate) enum NotOurs<'a> {
    HandWritten(&'a Path),
    /// The wrapper of this function, the only record of its values, and why it must stay.
    OtherPart(&'a Path, String, String),
    /// A wrapper with this text, `name = "B"`, for an argument that has another one in the source.
    /// Nobody can set a text from outside, so it was written into the file, or the source has
    /// another one since.
    OtherText(&'a Path, String),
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
            NotOurs::OtherPart(file, part, why) => format!(
                "[E0479] `{}` holds the values of another function, `{part}`, {why} — refusing \
                 to overwrite them; choose a different `-o`",
                file.display()
            ),
            NotOurs::OtherText(file, text) => format!(
                "[E0479] `{}` holds a text that `datum configure` would not write there, `{text}` — refusing \
                 to overwrite it; write the text in the source and take it out of this file, or \
                 choose a different `-o`",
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
            NotOurs::OtherPart(file, part, why) => (
                file,
                format!("that file holds the values of another function, `{part}`, {why}"),
            ),
            NotOurs::OtherText(file, text) => (
                file,
                format!(
                    "that file holds a text that `datum configure` would not write there, `{text}`"
                ),
            ),
        };
        let file = file.display();
        write!(
            f,
            "[E0479] Save would write `{file}`, but {why}. Rename or move it first"
        )
    }
}

/// Whether a new wrapper may take the place of what is at `output`. `Some`: what is lost with it,
/// the wrapper of a function that is gone (it was renamed, say) or the values of parameters that
/// are.
pub(crate) fn replaceable<'a>(
    output: &'a Path,
    target: &Target,
) -> Result<Option<String>, NotOurs<'a>> {
    let earlier = earlier(output, &target.model)?;
    let Some(other) = earlier.other else {
        return Ok(earlier.gone(output));
    };
    match target.still_there(&other, output) {
        Some(why) => Err(NotOurs::OtherPart(output, other.callee, why)),
        None => {
            let texts = match &earlier.dropped[..] {
                [] => String::new(),
                texts => format!(", and with it {}", texts.join(", ")),
            };
            Ok(Some(format!(
                "`{}` held the wrapper of another function, `{}`, which is gone; it is replaced{texts}",
                output.display(),
                other.callee
            )))
        }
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
    let (called, values) = generated_call(&text).ok_or(NotOurs::HandWritten(output))?;
    let mut earlier = Earlier::default();
    if let Some(pins) = parse_generated_wrapper(&text, model) {
        earlier.pins = pins;
        return Ok(earlier);
    }
    let shown = |given: &Given| format!("{} = {}", given.name, given.value);
    if called.callee != model.callee {
        earlier.other = Some(called);
        let texts = values.iter().filter(|given| given.text.is_some());
        earlier.dropped = texts.map(shown).collect();
        return Ok(earlier);
    }
    let callee = called.callee;
    for given in values {
        // Each value on its own, by the same rules as a whole wrapper.
        let alone = format!(
            "{GENERATED_HEADER}\nfn {}_configured() {{ return {callee}({}); }}",
            model.fn_name, given.source
        );
        match parse_generated_wrapper(&alone, model) {
            Some(fits) => earlier.pins.extend(fits),
            None => {
                let now = model.texts.iter().find(|t| t.name == given.name);
                match now.filter(|_| given.text.is_some()) {
                    // The source says the same, only in another place.
                    Some(now) if now.written == given.text => {}
                    Some(_) => return Err(NotOurs::OtherText(output, shown(&given))),
                    None => earlier.dropped.push(shown(&given)),
                }
            }
        }
    }
    Ok(earlier)
}

/// One value of a generated wrapper: `c.tb`, `4mm`, and the argument that says only this,
/// `c: cfg(tb: 4mm)`.
struct Given {
    name: String,
    value: String,
    /// What it says, if it is a text.
    text: Option<String>,
    source: String,
}

/// What a generated wrapper calls: `part`, or `alias::part` of the module at `import`.
#[derive(Debug)]
struct Called {
    callee: String,
    import: Option<String>,
}

/// The first line of every wrapper.
const FIRST_LINE: &str = "// GENERATED by `datum configure` — do not edit by hand.";

/// The call in a file that [`render_wrapper`] wrote, whatever the function: what it calls, and
/// every value. `None` for any other file, also for a wrapper somebody has added something to: a
/// parameter, a comment, a formula. Only another number is as good as ours, since it is taken
/// over; and how the lines are broken does not matter.
fn generated_call(text: &str) -> Option<(Called, Vec<Given>)> {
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
    let comments = datum_core::lexer::lex(text).comments;
    let comments = comments
        .iter()
        .filter_map(|c| Some(text.get(c.span.start..c.span.end)?.trim_end()));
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
                    let text = datum_core::configure::text_of(&field.value);
                    if text.is_none() && !constant(&field.value) {
                        return None;
                    }
                    let (of, value) = (&field.name.as_ref()?.node, written(&field.value)?);
                    values.push(Given {
                        name: format!("{name}.{of}"),
                        text,
                        source: format!("{name}: {constructor}({of}: {value})"),
                        value,
                    });
                }
            }
            value => {
                let text = datum_core::configure::text_of(value);
                if text.is_none() && !constant(value) {
                    return None;
                }
                let value = written(value)?;
                values.push(Given {
                    name: name.clone(),
                    source: format!("{name}: {value}"),
                    text,
                    value,
                });
            }
        }
    }
    let called = Called {
        callee: written(callee)?,
        import: import.map(|i| i.path.node.clone()),
    };
    Some((called, values))
}

/// Whether a value is a number, however it is spelled (`0.002 * (9806.65N / standard_gravity())`),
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
        calibration,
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
    let evaluated = datum_core::eval::evaluate_for_configure_in_build_calibrated(
        program,
        symbol,
        &pinned,
        calibration,
    );
    let errors: Vec<Diagnostic> = evaluated
        .diagnostics
        .into_iter()
        .filter(|d| d.severity == datum_core::Severity::Error)
        .collect();
    if !errors.is_empty() {
        return Err(target.rejected(&errors, "a parameter default failed to evaluate"));
    }

    // The values have to satisfy the part as `datum check` would judge it: its `require` and
    // `ensure` statements, its primitives' dimensions and its connections. Nothing calls the
    // wrapper yet, so the compile-check below never evaluates the part at these values. Only
    // the values are judged here, not what the caller builds from the result: whether one
    // emitted deliverable holds both seats of a spring (E0831) is the caller's, so it is left
    // out.
    let broken: Vec<Diagnostic> =
        datum_core::check::check_design_for_roots(&evaluated.design, evaluated.root)
            .diagnostics
            .into_iter()
            .filter(|d| d.severity == datum_core::Severity::Error)
            .filter(|d| d.code.as_deref() != Some("E0831"))
            .collect();
    if !broken.is_empty() {
        return Err(target.rejected(
            &broken,
            &format!(
                "`{}` fails its own checks at these values; no wrapper was written",
                model.fn_name
            ),
        ));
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
    let check = datum_core::pipeline::compile_path_with_sibling_calibrated(
        file,
        output,
        &text,
        calibration,
    );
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
    let module_dir = module_folder(file);
    let mut notes: Vec<String> = (replaced.iter())
        .map(|lost| format!("note: {lost}"))
        .collect();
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
    use datum_render::pictures::{Painter, RenderView};

    let mut pinned = default_pins(&target.model);
    pinned.extend(sets.iter().map(|(name, q)| (name.clone(), *q)));
    let eval = datum_core::eval::evaluate_for_configure_calibrated(
        &target.program,
        &target.symbol,
        &pinned,
        &target.calibration,
    );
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
    let view = RenderView {
        // A drawing says where the eye is.
        direction: [-dx, -dy, -dz],
        up: [ux, uy, uz],
        frame: None,
        clip: None,
        flat: false,
    };
    let rgb = Painter::new()
        .and_then(|mut painter| painter.render_shaded(&mut backend, part, &view, w, h))
        .map_err(no_picture)?;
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

/// The folder of a design: itself, or the one its file lies in.
fn module_folder(design: &Path) -> Option<PathBuf> {
    match design.is_dir() {
        true => Some(design.to_path_buf()),
        false => folder_of(design),
    }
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
