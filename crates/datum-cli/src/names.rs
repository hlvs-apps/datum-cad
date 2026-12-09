//! `datum names` — the part names of a design and the project's name REGISTRY
//! (LANGUAGE.md §7.5, `datum_core::naming`).
//!
//! - `list <PATH>`: every distinct named part of the design: its name, kind, copies, the
//!   identity of its part (the naming site `<file>:<fn>:<binding>`) and its registry status.
//! - `register <PATH>`: record every name of the design the registry does not hold yet
//!   (the design must be accepted; a conflict is the design's `E0208`).
//! - `rename <PATH> <OLD> <NEW>`: the registered `OLD` becomes `NEW` for the same part; `OLD`
//!   stays in the registry, retired with `renamed_to = NEW` (its number is never given to
//!   another part).
//! - `retire <PATH> <NAME> [--note <text>]`: the name (and its number) is never given again.
//! - `rebind <PATH> <NAME>`: the registered name's part is now named at another site (its
//!   `.name` assignment moved to another function / file / binding) — recorded explicitly.
//! - `csv <PATH> [--include-retired] [-o FILE]`: the project's PART LIST from the registry
//!   (`datum_core::partlist`; columns from `[partlist]` of `datum.toml`).
//! - `backfill <PATH> [--registered D] [--retired D] [NAME…]`: a known date for entries that
//!   have none (never overwrites one).
//!
//! `register` / `rename` / `retire` stamp the day of the action (`registered_on` /
//! `retired_on`, UTC; `SOURCE_DATE_EPOCH` when set).
//!
//! `<PATH>` is the design (or any `.datum` file / directory under the project): the project
//! file is found walking up from it. Every registry write is one atomic replace of the
//! whole file (written to a temporary file next to it, then renamed), byte-deterministic.
//! Exit `0` done, `1` a rejected design, `2` a refused command (`E0210`: no project, an
//! unknown or invalid name, a write that failed).

use std::path::Path;
use std::process::ExitCode;

use datum_core::diag::render_all_mapped;
use datum_core::naming::{self, Entry, LoadedProject, Registered};

/// The `datum names` actions.
#[derive(clap::Subcommand, Debug)]
pub enum NamesAction {
    /// List every named part of the design with the identity of its part and its registry
    /// status.
    List {
        /// The .datum file or module directory.
        file: std::path::PathBuf,
    },
    /// Record every name of the design that the project's registry does not hold yet.
    Register {
        /// The .datum file or module directory.
        file: std::path::PathBuf,
    },
    /// Rename a registered name: NEW names the same part, OLD stays retired.
    Rename {
        /// Any .datum file or directory under the project.
        file: std::path::PathBuf,
        /// The registered name.
        old: String,
        /// Its new name.
        new: String,
    },
    /// Retire a registered name: it (and its number) is never given again.
    Retire {
        /// Any .datum file or directory under the project.
        file: std::path::PathBuf,
        /// The registered name.
        name: String,
        /// Why (kept in the registry).
        #[arg(long)]
        note: Option<String>,
    },
    /// Write the project's PART LIST as CSV (`;`, UTF-8 with BOM, CRLF): one row per active
    /// registered name, the columns from `[partlist]` of `datum.toml`.
    Csv {
        /// Any .datum file or directory under the project.
        file: std::path::PathBuf,
        /// Also list retired names (their status: `[partlist] status.retired`).
        #[arg(long)]
        include_retired: bool,
        /// Write the CSV to this file (default: standard output).
        #[arg(short = 'o', long)]
        output: Option<std::path::PathBuf>,
    },
    /// Record a KNOWN date for registry entries that have none (never overwrites one).
    Backfill {
        /// Any .datum file or directory under the project.
        file: std::path::PathBuf,
        /// The day the names were registered (`YYYY-MM-DD`): sets a missing `registered_on`.
        #[arg(long)]
        registered: Option<String>,
        /// The day they were retired / renamed (`YYYY-MM-DD`): sets a missing `retired_on`
        /// of a retired name.
        #[arg(long)]
        retired: Option<String>,
        /// Only these names (default: every entry).
        names: Vec<String>,
    },
    /// Record that a registered name's part is now named at another site.
    Rebind {
        /// The .datum file or module directory that names it.
        file: std::path::PathBuf,
        /// The registered name.
        name: String,
    },
}

fn refuse(msg: impl std::fmt::Display) -> ExitCode {
    eprintln!("[E0210] Error: datum names: {msg}");
    ExitCode::from(2)
}

/// Run one `datum names` action.
pub fn run(action: &NamesAction) -> ExitCode {
    match action {
        NamesAction::List { file } => list(file),
        NamesAction::Register { file } => register(file),
        NamesAction::Rename { file, old, new } => rename(file, old, new),
        NamesAction::Retire { file, name, note } => retire(file, name, note.as_deref()),
        NamesAction::Rebind { file, name } => rebind(file, name),
        NamesAction::Csv {
            file,
            include_retired,
            output,
        } => csv(file, *include_retired, output.as_deref()),
        NamesAction::Backfill {
            file,
            registered,
            retired,
            names,
        } => backfill(file, registered.as_deref(), retired.as_deref(), names),
    }
}

/// Today (UTC) as `YYYY-MM-DD`: `SOURCE_DATE_EPOCH` when set (reproducible runs), else
/// the system clock.
pub(crate) fn today() -> String {
    let secs = std::env::var("SOURCE_DATE_EPOCH")
        .ok()
        .and_then(|s| s.trim().parse::<i64>().ok())
        .unwrap_or_else(|| {
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| i64::try_from(d.as_secs()).unwrap_or(0))
                .unwrap_or(0)
        });
    datum_core::partlist::iso_from_days(secs.div_euclid(86_400))
}

/// Compile `file`; `Err` with the exit code when it is missing or (with `need_accepted`)
/// rejected — the diagnostics printed.
fn compile(
    file: &Path,
    need_accepted: bool,
) -> Result<datum_core::pipeline::CompileResult, ExitCode> {
    if let Some(code) = crate::missing_file_guard(file) {
        return Err(code);
    }
    let filename = file.display().to_string();
    let result = crate::compile_input(file);
    let source = result.source_map(&filename);
    if !result.diagnostics.is_empty() {
        eprint!("{}", render_all_mapped(&result.diagnostics, &source));
    }
    if (need_accepted && !result.accepted()) || result.design.is_none() {
        eprintln!("error: `{filename}` rejected");
        return Err(ExitCode::FAILURE);
    }
    Ok(result)
}

/// The project of a compile, refused when there is none / it is broken.
fn project_of(
    result: &datum_core::pipeline::CompileResult,
    file: &Path,
) -> Result<LoadedProject, ExitCode> {
    match &result.project {
        None => Err(refuse(format!(
            "no project file (`{}`) governs `{}` — create one in the project's root directory \
             (LANGUAGE.md §7.5)",
            naming::PROJECT_FILE,
            file.display()
        ))),
        Some(p) if !p.ok || p.registry.is_none() => Err(refuse(format!(
            "the project file `{}` or its registry has errors (see above)",
            p.path.display()
        ))),
        Some(p) => Ok(p.clone()),
    }
}

/// The project alone (no design compile): for the registry-only actions.
fn project_only(file: &Path) -> Result<LoadedProject, ExitCode> {
    project_with_source(file).map(|(p, _)| p)
}

/// [`project_only`] with the source map of the project file and registry (to render
/// diagnostics that point into them).
fn project_with_source(
    file: &Path,
) -> Result<(LoadedProject, datum_core::diag::SourceMap), ExitCode> {
    if let Some(code) = crate::missing_file_guard(file) {
        return Err(code);
    }
    let mut source = String::new();
    let mut files = Vec::new();
    let Some((project, diags)) = naming::load_project(file, &mut source, &mut files) else {
        return Err(refuse(format!(
            "no project file (`{}`) governs `{}`",
            naming::PROJECT_FILE,
            file.display()
        )));
    };
    if !diags.is_empty() {
        let map = datum_core::diag::SourceMap::new(file.display().to_string(), source, files);
        eprint!("{}", render_all_mapped(&diags, &map));
        return Err(refuse(format!(
            "the project file `{}` or its registry has errors",
            project.path.display()
        )));
    }
    let map = datum_core::diag::SourceMap::new(file.display().to_string(), source, files);
    Ok((project, map))
}

/// Replace the registry with `entries` (atomic: a temporary file next to it, renamed).
fn save(project: &LoadedProject, entries: &[Entry]) -> Result<(), ExitCode> {
    let text = naming::write_registry(entries);
    let path = &project.registry_path;
    let dir = path
        .parent()
        .filter(|d| !d.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let write = || -> std::io::Result<()> {
        let mut tmp = tempfile::NamedTempFile::new_in(dir)?;
        std::io::Write::write_all(&mut tmp, text.as_bytes())?;
        tmp.persist(path).map_err(|e| e.error)?;
        Ok(())
    };
    write().map_err(|e| {
        refuse(format!(
            "cannot write the registry `{}`: {e}",
            path.display()
        ))
    })
}

fn list(file: &Path) -> ExitCode {
    let result = match compile(file, false) {
        Ok(r) => r,
        Err(code) => return code,
    };
    let Some(design) = result.design.as_ref() else {
        return ExitCode::FAILURE;
    };
    let project = result.project.as_ref();
    let names = naming::named_parts(design, &result.program, project);
    match project {
        Some(p) => println!(
            "project `{}`, registry `{}`",
            p.path.display(),
            p.registry_path.display()
        ),
        None => println!("no project file — names are not registered"),
    }
    if names.is_empty() {
        println!("no named part");
    }
    let conv = project.and_then(LoadedProject::convention);
    for n in &names {
        let status = match project.and_then(|p| p.registry.as_deref()) {
            None => "-".to_string(),
            Some(entries) => match naming::judge(entries, conv, &n.name, &n.site, "rebind") {
                Registered::Yes => "registered".to_string(),
                Registered::New => "NOT REGISTERED".to_string(),
                Registered::Conflict(..) => "CONFLICT (E0208)".to_string(),
            },
        };
        let members = n.shape.map_or_else(
            || format!("`{}`", n.binding),
            |shape| member_names(design, shape),
        );
        println!(
            "{}  {} ×{}  {}  [{}]{}",
            n.name,
            if n.assembly { "assembly" } else { "part" },
            n.copies,
            n.site,
            status,
            if members.is_empty() {
                String::new()
            } else {
                format!("  member {members}")
            }
        );
    }
    if result.accepted() {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

/// The member name(s) a design records for a named shape (`member_names`, then the
/// spread names), for orientation.
fn member_names(design: &datum_core::ir::Design, shape: datum_core::ir::ShapeId) -> String {
    design
        .member_names
        .iter()
        .chain(&design.spread_names)
        .rev()
        .find(|(s, _)| *s == shape)
        .map(|(_, n)| format!("`{}`", datum_core::part_plan::base_name(n)))
        .unwrap_or_default()
}

fn register(file: &Path) -> ExitCode {
    let result = match compile(file, true) {
        Ok(r) => r,
        Err(code) => return code,
    };
    let project = match project_of(&result, file) {
        Ok(p) => p,
        Err(code) => return code,
    };
    let Some(design) = result.design.as_ref() else {
        return ExitCode::FAILURE;
    };
    let names = naming::named_parts(design, &result.program, Some(&project));
    let entries = project.registry.clone().unwrap_or_default();
    let new = match naming::entries_to_register(&entries, project.convention(), &names) {
        Ok(n) => n,
        Err(msg) => return refuse(msg),
    };
    if new.is_empty() {
        println!(
            "nothing to register: every name is in `{}`",
            project.registry_path.display()
        );
        return ExitCode::SUCCESS;
    }
    let date = today();
    let new: Vec<Entry> = new
        .into_iter()
        .map(|mut e| {
            e.registered_on = Some(date.clone());
            e
        })
        .collect();
    let mut all = entries;
    all.extend(new.iter().cloned());
    if let Err(code) = save(&project, &all) {
        return code;
    }
    for e in &new {
        println!("registered `{}` ({})", e.name, e.part);
    }
    println!(
        "{} name(s) recorded in `{}`",
        new.len(),
        project.registry_path.display()
    );
    ExitCode::SUCCESS
}

fn rename(file: &Path, old: &str, new: &str) -> ExitCode {
    let project = match project_only(file) {
        Ok(p) => p,
        Err(code) => return code,
    };
    let mut entries = project.registry.clone().unwrap_or_default();
    let Some(k) = entries.iter().position(|e| e.name == old) else {
        return refuse(format!(
            "`{old}` is not in the registry `{}`",
            project.registry_path.display()
        ));
    };
    if !entries[k].active {
        return refuse(format!(
            "`{old}` is retired — only an active name can be renamed"
        ));
    }
    if let Err(why) = naming::check_plain(new) {
        return refuse(format!("`{new}`: {why}"));
    }
    if let Some(conv) = project.convention() {
        if let Err(m) = conv.matches(new) {
            return refuse(format!(
                "`{new}` does not follow the convention `{}`: {}",
                conv.pattern, m.message
            ));
        }
    }
    let part = entries[k].part.clone();
    // NEW must be free — or its number the one OLD holds (a description / field change).
    // (Every entry of OLD's number is that part's own history — a rename chain.)
    let key = |n: &str| match project.convention() {
        Some(c) => c.key_of(n),
        None => n.to_string(),
    };
    let others: Vec<Entry> = entries
        .iter()
        .filter(|e| e.name != old && key(&e.name) != key(old))
        .cloned()
        .collect();
    if let Registered::Conflict(msg, _) =
        naming::judge(&others, project.convention(), new, &part, "rebind")
    {
        return refuse(msg);
    }
    if entries.iter().any(|e| e.name == new) {
        return refuse(format!("`{new}` is in the registry already"));
    }
    let date = today();
    entries[k].active = false;
    entries[k].renamed_to = Some(new.to_string());
    entries[k].retired_on = Some(date.clone());
    entries.push(Entry {
        name: new.to_string(),
        part: part.clone(),
        active: true,
        renamed_to: None,
        note: None,
        registered_on: Some(date),
        retired_on: None,
        span: datum_core::span::Span::new(0, 0),
    });
    if let Err(code) = save(&project, &entries) {
        return code;
    }
    println!(
        "renamed `{old}` → `{new}` ({part}); `{old}` stays retired in `{}`",
        project.registry_path.display()
    );
    println!("now change the name in the source: `{part}`");
    ExitCode::SUCCESS
}

fn retire(file: &Path, name: &str, note: Option<&str>) -> ExitCode {
    let project = match project_only(file) {
        Ok(p) => p,
        Err(code) => return code,
    };
    let mut entries = project.registry.clone().unwrap_or_default();
    let Some(e) = entries.iter_mut().find(|e| e.name == name) else {
        return refuse(format!(
            "`{name}` is not in the registry `{}`",
            project.registry_path.display()
        ));
    };
    if !e.active {
        return refuse(format!("`{name}` is retired already"));
    }
    e.active = false;
    e.retired_on = Some(today());
    if let Some(n) = note {
        e.note = Some(n.to_string());
    }
    if let Err(code) = save(&project, &entries) {
        return code;
    }
    println!(
        "retired `{name}` — it is never given again (`{}`)",
        project.registry_path.display()
    );
    ExitCode::SUCCESS
}

fn rebind(file: &Path, name: &str) -> ExitCode {
    // The design may be rejected for exactly this name (`E0208`, another site).
    let result = match compile(file, false) {
        Ok(r) => r,
        Err(code) => return code,
    };
    let project = match project_of(&result, file) {
        Ok(p) => p,
        Err(code) => return code,
    };
    let Some(design) = result.design.as_ref() else {
        return ExitCode::FAILURE;
    };
    let names = naming::named_parts(design, &result.program, Some(&project));
    let Some(site) = names
        .iter()
        .find(|n| n.name == name)
        .map(|n| n.site.clone())
    else {
        return refuse(format!("`{}` names no part `{name}`", file.display()));
    };
    let mut entries = project.registry.clone().unwrap_or_default();
    let Some(e) = entries.iter_mut().find(|e| e.name == name) else {
        return refuse(format!(
            "`{name}` is not in the registry — record a new name with `datum names register`"
        ));
    };
    if !e.active {
        return refuse(format!("`{name}` is retired — it is never given again"));
    }
    if e.part == site {
        println!("`{name}` is registered for `{site}` already");
        return ExitCode::SUCCESS;
    }
    let was = std::mem::replace(&mut e.part, site.clone());
    if let Err(code) = save(&project, &entries) {
        return code;
    }
    println!("rebound `{name}`: `{was}` → `{site}`");
    ExitCode::SUCCESS
}

fn csv(file: &Path, include_retired: bool, output: Option<&Path>) -> ExitCode {
    let (project, map) = match project_with_source(file) {
        Ok(p) => p,
        Err(code) => return code,
    };
    let conv = project.convention();
    let default;
    let pl = match project.spec.as_ref().and_then(|s| s.partlist.as_ref()) {
        Some(pl) => pl,
        None => {
            default = datum_core::partlist::PartList::default_for(conv);
            &default
        }
    };
    let entries = project.registry.clone().unwrap_or_default();
    let (sheet, diags) = datum_core::partlist::sheet(pl, conv, &entries, include_retired);
    if !diags.is_empty() {
        eprint!("{}", render_all_mapped(&diags, &map));
    }
    let text = datum_core::partlist::to_csv(&sheet, pl.separator);
    match output {
        None => {
            use std::io::Write;
            if let Err(e) = std::io::stdout().write_all(text.as_bytes()) {
                return refuse(format!("cannot write the part list: {e}"));
            }
        }
        Some(out) => {
            // Never over the files the part list is made from (a typo, a symlink, `..`).
            let protected = [
                (project.registry_path.as_path(), "the name registry"),
                (project.path.as_path(), "the project file"),
                (file, "the design"),
            ];
            if let Some(target) = resolved(out) {
                if let Some((p, what)) = protected
                    .iter()
                    .find(|(p, _)| resolved(p).is_some_and(|r| r == target))
                {
                    return refuse(format!(
                        "`{}` is {what} (`{}`) — the part list is never written over it: pass \
                         another file to -o",
                        out.display(),
                        p.display()
                    ));
                }
            }
            let dir = out
                .parent()
                .filter(|d| !d.as_os_str().is_empty())
                .unwrap_or(Path::new("."));
            let write = || -> std::io::Result<()> {
                let mut tmp = tempfile::NamedTempFile::new_in(dir)?;
                std::io::Write::write_all(&mut tmp, text.as_bytes())?;
                tmp.persist(out).map_err(|e| e.error)?;
                Ok(())
            };
            if let Err(e) = write() {
                return refuse(format!(
                    "cannot write the part list `{}`: {e}",
                    out.display()
                ));
            }
            eprintln!(
                "part list: {} row(s) written to `{}`",
                sheet.rows.len(),
                out.display()
            );
        }
    }
    ExitCode::SUCCESS
}

/// The file `path` names, resolved: canonical when it exists, else its canonical directory
/// joined with its file name (`None` when neither resolves — then it names no existing file).
fn resolved(path: &Path) -> Option<std::path::PathBuf> {
    if let Ok(p) = path.canonicalize() {
        return Some(p);
    }
    let name = path.file_name()?;
    let dir = path
        .parent()
        .filter(|d| !d.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    Some(dir.canonicalize().ok()?.join(name))
}

fn backfill(
    file: &Path,
    registered: Option<&str>,
    retired: Option<&str>,
    names: &[String],
) -> ExitCode {
    if registered.is_none() && retired.is_none() {
        return refuse(
            "backfill needs `--registered <YYYY-MM-DD>` and/or `--retired <YYYY-MM-DD>`",
        );
    }
    for d in [registered, retired].into_iter().flatten() {
        if datum_core::partlist::parse_iso_date(d).is_none() {
            return refuse(format!("`{d}` is no date `YYYY-MM-DD`"));
        }
    }
    let project = match project_only(file) {
        Ok(p) => p,
        Err(code) => return code,
    };
    let mut entries = project.registry.clone().unwrap_or_default();
    for n in names {
        if !entries.iter().any(|e| &e.name == n) {
            return refuse(format!(
                "`{n}` is not in the registry `{}`",
                project.registry_path.display()
            ));
        }
    }
    let mut changed = 0usize;
    for e in entries
        .iter_mut()
        .filter(|e| names.is_empty() || names.contains(&e.name))
    {
        if let (Some(d), None) = (registered, &e.registered_on) {
            e.registered_on = Some(d.to_string());
            println!("`{}`: registered_on = {d}", e.name);
            changed += 1;
        }
        if let (Some(d), false, None) = (retired, e.active, &e.retired_on) {
            e.retired_on = Some(d.to_string());
            println!("`{}`: retired_on = {d}", e.name);
            changed += 1;
        }
    }
    if changed == 0 {
        println!("nothing to backfill: every selected entry has its dates");
        return ExitCode::SUCCESS;
    }
    if let Err(code) = save(&project, &entries) {
        return code;
    }
    println!(
        "{changed} date(s) recorded in `{}`",
        project.registry_path.display()
    );
    ExitCode::SUCCESS
}
