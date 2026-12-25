//! The command lines of the display module.

use std::fs::File;
use std::io::{BufRead, Write};
use std::path::Path;
use std::process::ExitCode;

use datum_core::draw::SheetFormat;
use datum_core::geom::GeometryError;
use datum_view_proto::{Answer, ColorBy, Diagnostic, Query, QueryError, SectionPlane, Units};

use super::build::{build, compile, compile_for_viewer, construct, BuildArgs, Built, Outcome};
use super::mounting::{self, Made, Members};
use super::packing::Packing;
use super::protocol::{
    Ask, Legend, Missing, RenderSpec, Reply, SavedBody, BODIES_FILE, DESIGN_FILE, DIAGNOSTICS_FILE,
    MEMBERS_FILE, MISSING_FILE, SCENE_FILE, SOURCES_FILE, SUMMARY_FILE,
};
use super::query::Exact;
use super::sheet::{self, Subject};
use super::{
    lookup, picture, ColorDrawArgs, DisplayBuildArgs, DisplayCommand, DisplayRenderArgs,
    LookupArgs, SheetArgs,
};
use crate::EXIT_INDETERMINATE;

/// The size of a picture `datum draw --color-by` writes: four views of 800 x 600, large
/// enough for a small part and small enough for a vision model to take whole.
const PICTURE: (u32, u32) = (1600, 1200);

/// How many colours are explained on the terminal when no legend file is asked for.
const LISTED: usize = 40;

pub(crate) fn run(command: DisplayCommand) -> ExitCode {
    let done = match command {
        DisplayCommand::Build(a) => display_build(&a),
        DisplayCommand::Query { dir } => display_query(&dir),
        DisplayCommand::Mounting { dir } => display_mounting(&dir),
        DisplayCommand::Render(a) => display_render(&a),
        DisplayCommand::Lookup(a) => run_lookup(&a),
        DisplayCommand::Draw(a) => run_draw(&a),
        DisplayCommand::Sheet(a) => run_sheet(&a),
    };
    match done {
        Ok(code) => code,
        Err(Failed { code, why }) => {
            if !why.is_empty() {
                eprintln!("error: {why}");
            }
            ExitCode::from(code)
        }
    }
}

struct Failed {
    code: u8,
    why: String,
}

fn usage(why: impl Into<String>) -> Failed {
    Failed {
        code: 2,
        why: why.into(),
    }
}

fn unmeasured(why: &str) -> Failed {
    Failed {
        code: EXIT_INDETERMINATE,
        why: format!("[E0792] {why}"),
    }
}

/// The real stdout, with everything else this process prints to stdout sent to stderr: the
/// kernel's STEP reader writes there, and the parent reads every line as an answer.
fn own_stdout() -> Result<File, Failed> {
    let fail = |e: std::io::Error| usage(format!("cannot set up stdout: {e}"));
    #[cfg(unix)]
    {
        use std::os::fd::{AsFd, AsRawFd};
        let ours = std::io::stdout()
            .as_fd()
            .try_clone_to_owned()
            .map_err(fail)?;
        // SAFETY: a plain system call on two descriptors this process owns.
        let moved =
            unsafe { libc::dup2(std::io::stderr().as_raw_fd(), std::io::stdout().as_raw_fd()) };
        if moved == -1 {
            return Err(fail(std::io::Error::last_os_error()));
        }
        Ok(File::from(ours))
    }
    #[cfg(not(unix))]
    {
        Err(fail(std::io::ErrorKind::Unsupported.into()))
    }
}

fn write(path: &Path, bytes: &[u8]) -> Result<(), Failed> {
    std::fs::write(path, bytes)
        .map_err(|e| usage(format!("cannot write `{}`: {e}", path.display())))
}

fn json<T: serde::Serialize>(value: &T) -> Result<Vec<u8>, Failed> {
    serde_json::to_vec(value).map_err(|e| usage(format!("internal: {e}")))
}

fn display_build(a: &DisplayBuildArgs) -> Result<ExitCode, Failed> {
    let out = own_stdout()?;
    exists(&a.design)?;
    std::fs::create_dir_all(&a.out)
        .map_err(|e| usage(format!("cannot create `{}`: {e}", a.out.display())))?;
    let args = BuildArgs {
        deflection: a.deflection,
        function: a.function.clone(),
        sets: a.set.clone(),
        wrapper: a.wrapper.clone(),
    };
    let compiled = compile_for_viewer(&a.design, &args);
    // Before the kernel runs: it may crash, and the viewer still has to know what was read.
    let mut sources = compiled.sources(&a.design, a.wrapper.as_deref());
    let list = a.out.join(SOURCES_FILE);
    write(&list, &json(&sources)?)?;
    let packing = Packing::new(a.early.then(|| (a.out.clone(), out)));
    let outcome = construct(&a.design, &args, &compiled, Some(&packing));
    if sources.written_meanwhile() {
        write(&list, &json(&sources)?)?;
    }
    match outcome {
        Outcome::Rejected(diagnostics) => {
            write(&a.out.join(DIAGNOSTICS_FILE), &json(&diagnostics)?)?;
            Ok(ExitCode::FAILURE)
        }
        Outcome::Built(built) => {
            let made = Made {
                design: a.design.clone(),
                args,
            };
            save(*built, packing, &made, &a.out).map(|()| ExitCode::SUCCESS)
        }
    }
}

fn save(mut built: Built, packing: Packing, made: &Made, dir: &Path) -> Result<(), Failed> {
    use datum_core::geom::GeometryBackend;
    let started = datum_core::profile::Stamp::now();
    let file = |i: usize| format!("body-{i}.shape");
    let to = (built.bodies.iter().enumerate())
        .map(|(i, b)| (b.handle, dir.join(file(i))))
        .collect::<Vec<_>>();
    let written = built.backend.save_shapes(&to);
    let mut saved = Vec::with_capacity(built.bodies.len());
    for ((i, b), written) in built.bodies.iter().enumerate().zip(written) {
        let file = file(i);
        written.map_err(|e| usage(format!("cannot write `{file}`: {}", e.message)))?;
        saved.push(SavedBody {
            file,
            node: b.node,
            piece_of: b.piece_of,
            faces: [b.faces.start, b.faces.end],
            edges: [b.edges.start, b.edges.end],
        });
    }
    let scene = datum_view_proto::scene_file(&built.scene, &packing.into_chunks())
        .map_err(|e| usage(format!("internal: {e}")))?;
    write(&dir.join(BODIES_FILE), &json(&saved)?)?;
    write(&dir.join(MISSING_FILE), &json(&built.missing)?)?;
    let members = Members::of(&built.scene, built.assembled);
    write(&dir.join(DESIGN_FILE), &json(made)?)?;
    write(&dir.join(MEMBERS_FILE), &json(&members)?)?;
    write(&dir.join(SCENE_FILE), &scene)?;
    write(&dir.join(SUMMARY_FILE), &json(&built.summary)?)?;
    datum_core::ride_assembly::note("display: write the shapes and the scene", started);
    Ok(())
}

fn display_query(dir: &Path) -> Result<ExitCode, Failed> {
    let out = own_stdout()?;
    let mut exact = Exact::load(dir).map_err(usage)?;
    let missing = exact.missing.clone();
    answer_all(out, &missing, |query| exact.answer(query))
}

fn display_mounting(dir: &Path) -> Result<ExitCode, Failed> {
    let out = own_stdout()?;
    answer_all(out, &[], |query| match query {
        Query::Mounting => mounting::answer(dir).map(Answer::Mounting),
        _ => Err(QueryError::Kernel {
            why: "this process knows only how things are mounted".to_string(),
        }),
    })
}

/// Answer the questions on stdin until it ends. `missing`: what no answer knows of.
fn answer_all(
    mut out: File,
    missing: &[Missing],
    mut answer: impl FnMut(&Query) -> Result<Answer, QueryError>,
) -> Result<ExitCode, Failed> {
    for line in std::io::stdin().lock().lines() {
        let line = line.map_err(|e| usage(format!("cannot read stdin: {e}")))?;
        let reply = match serde_json::from_str::<Ask>(&line) {
            Ok(ask) => Reply {
                request: ask.request,
                result: answer(&ask.query),
                missing: missing.to_vec(),
            },
            // Answered too: the parent counts on one line for each of its own.
            Err(e) => Reply {
                request: 0,
                result: Err(QueryError::Kernel {
                    why: format!("not a question: {e}"),
                }),
                missing: Vec::new(),
            },
        };
        let mut bytes = json(&reply)?;
        bytes.push(b'\n');
        if out.write_all(&bytes).is_err() {
            // The parent is gone; so is the reason to run.
            break;
        }
    }
    Ok(ExitCode::SUCCESS)
}

fn display_render(a: &DisplayRenderArgs) -> Result<ExitCode, Failed> {
    own_stdout()?;
    let spec: RenderSpec = serde_json::from_reader(std::io::stdin().lock())
        .map_err(|e| usage(format!("stdin is not a picture spec: {e}")))?;
    let mut exact = Exact::load(&a.dir).map_err(usage)?;
    let (png, legend) = draw(&mut exact, &spec)?;
    write(&a.out, &png)?;
    write(&a.legend, &json(&legend)?)?;
    Ok(ExitCode::SUCCESS)
}

fn draw(exact: &mut Exact, spec: &RenderSpec) -> Result<(Vec<u8>, Legend), Failed> {
    let picture = picture::render(exact, spec).map_err(|e| Failed {
        code: EXIT_INDETERMINATE,
        why: match e.code {
            Some(code) => format!("[{code}] the picture could not be drawn: {}", e.message),
            None => format!("the picture could not be drawn: {}", e.message),
        },
    })?;
    let png = picture
        .canvas
        .png()
        .map_err(|e| usage(format!("cannot encode the picture: {e}")))?;
    Ok((png, picture.legend))
}

fn exists(design: &Path) -> Result<(), Failed> {
    if design.exists() {
        return Ok(());
    }
    Err(usage(format!(
        "cannot read `{}`: no such file or directory",
        design.display()
    )))
}

/// Build a design for a question on the command line.
fn build_here(design: &Path) -> Result<Exact, Failed> {
    exists(design)?;
    good(design, build(design, &BuildArgs::default())).map(Exact::from)
}

fn print(all: &[Diagnostic]) {
    all.iter().for_each(|d| eprint!("{}", d.rendered));
}

/// The diagnostics of a build go to stderr, and one that is rejected or emits nothing ends the
/// command with exit 1.
fn good(design: &Path, outcome: Outcome) -> Result<Built, Failed> {
    let rejected = |why: &str| Failed {
        code: 1,
        why: format!("`{}` {why}", design.display()),
    };
    match outcome {
        Outcome::Rejected(all) => {
            print(&all);
            Err(rejected("rejected"))
        }
        Outcome::Built(built) => {
            print(&built.summary.warnings);
            if built.summary.empty {
                return Err(rejected("emits nothing to look at"));
            }
            Ok(*built)
        }
    }
}

/// Why a sheet has no order that is known to be that of its parts.
fn no_order(why: QueryError) -> Failed {
    match why {
        QueryError::SourceChanged => unmeasured(
            "the design or a file it imports changed while the sheet was drawn: the order may be \
             that of other parts. Nothing was written, draw it again",
        ),
        why => unmeasured(&why.to_string()),
    }
}

fn run_sheet(a: &SheetArgs) -> Result<ExitCode, Failed> {
    let format = SheetFormat::of(&a.output).map_err(usage)?;
    let mut out = own_stdout()?;
    exists(&a.file)?;
    let args = BuildArgs::default();
    let compiled = compile(&a.file, &args);
    // One file is one deliverable, as for every other drawing. A design with errors has fewer.
    let emit = compiled.emitted().map(|(design, _)| {
        let emit = compiled.only_emit(&a.output).map_err(usage)?;
        Ok((design, emit))
    });
    let emit = emit.transpose()?;
    // The kernel reads the imported files for the drawing, and once more for the order.
    let mut sources = compiled.sources(&a.file, None);
    let mut built = good(&a.file, construct(&a.file, &args, &compiled, None))?;
    let Some((design, emit)) = emit else {
        return Err(usage("internal: a design with errors was built"));
    };
    let rejected = |why: GeometryError| {
        print(&compiled.placed(&a.file, &[why.into_diagnostic(emit.span)]));
        Failed {
            code: 1,
            why: "drawing export failed".to_string(),
        }
    };
    let members = Members::of(&built.scene, std::mem::take(&mut built.assembled));
    let assembly = built.scene.assemblies.first().cloned();
    let Some((assembly, assembled)) = assembly.zip(members.assemblies.first()) else {
        let why = format!(
            "there is nothing to pull apart: `{}` is one part. `datum draw` without \
             `--exploded` draws it",
            emit.name
        );
        return Err(rejected(GeometryError::new(why).with_code("E0785")));
    };
    let by = Units::from(a.by);
    if by == Units::Groups && assembly.groups.is_empty() {
        return Err(usage(format!(
            "`--exploded=groups`: `{}` has no groups to move apart. A group is an assembly (or \
             a `union`) of its own inside the emitted one; `--exploded` moves all parts apart",
            emit.name
        )));
    }
    mounting::followed(&sources).map_err(no_order)?;
    let mountings =
        mounting::settle(&compiled, &members, &|orders, i| orders.settled(i)).map_err(no_order)?;
    mounting::unchanged_since(&mut sources).map_err(no_order)?;
    if !mountings.fits(&built.scene) {
        return Err(unmeasured("internal: the mounting does not fit the design"));
    }
    let unproven = mountings.assemblies.iter();
    for none in unproven.filter_map(|m| m.no_order.as_ref()) {
        eprintln!("note: the ways out are not proven: {}", none.why);
    }
    let subject = Subject {
        title: &emit.name,
        design,
        assembly: &assembly,
        assembled,
        mountings: &mountings,
        by,
    };
    let sheet = sheet::draw(&mut built, &subject).map_err(rejected)?;
    for part in &sheet.hidden {
        eprintln!("warning: part {part} is hidden on the sheet, the list says so");
    }
    write(&a.output, &format.render(&sheet.layout))?;
    let done = format!(
        "OK: wrote {} ({}, {}, exploded: {} bodies, {} different parts)\n",
        a.output.display(),
        format.label(),
        crate::file_size(&a.output),
        sheet.bodies,
        sheet.rows
    );
    out.write_all(done.as_bytes())
        .map_err(|e| usage(format!("cannot write to stdout: {e}")))?;
    Ok(ExitCode::SUCCESS)
}

fn run_lookup(a: &LookupArgs) -> Result<ExitCode, Failed> {
    let mut out = own_stdout()?;
    let mut exact = build_here(&a.file)?;
    let report = lookup::report(&mut exact, a.at).map_err(|e| unmeasured(&e.message))?;
    let text = if a.json {
        let mut text =
            serde_json::to_string_pretty(&report).map_err(|e| usage(format!("internal: {e}")))?;
        text.push('\n');
        text
    } else {
        lookup::text(&report)
    };
    out.write_all(text.as_bytes())
        .map_err(|e| usage(format!("cannot write to stdout: {e}")))?;
    Ok(ExitCode::SUCCESS)
}

fn run_draw(a: &ColorDrawArgs) -> Result<ExitCode, Failed> {
    let png = a.output.extension().and_then(|e| e.to_str());
    if !png.is_some_and(|e| e.eq_ignore_ascii_case("png")) {
        return Err(usage("a picture with `--color-by` is a .png"));
    }
    let section = match a.sections.as_slice() {
        [] => None,
        [one] => {
            let spec = datum_core::draw::parse_section_spec(one).map_err(usage)?;
            let mut normal = [0.0; 3];
            // `datum draw` looks at a section from +X, -Y or +Z and shows what is behind it.
            let sign = if spec.axis.index() == 1 { -1.0 } else { 1.0 };
            normal[spec.axis.index()] = sign;
            Some(SectionPlane {
                normal,
                offset: sign * spec.offset,
            })
        }
        _ => return Err(usage("`--color-by` takes one `--section` at most")),
    };
    let mut out = own_stdout()?;
    let mut exact = build_here(&a.file)?;
    if section.is_some_and(|s| !exact.is_cut_by(s)) {
        return Err(Failed {
            code: 1,
            why: format!("[E0484] `--section {}` misses the design", a.sections[0]),
        });
    }
    let spec = RenderSpec {
        width: PICTURE.0,
        height: PICTURE.1,
        cameras: Vec::new(),
        color_by: ColorBy::from(a.by),
        section,
        hidden: Vec::new(),
    };
    let (png, legend) = draw(&mut exact, &spec)?;
    write(&a.output, &png)?;
    let mut text = format!(
        "OK: wrote {} (PNG, {}x{}, {} colours{})\n",
        a.output.display(),
        spec.width,
        spec.height,
        legend.entries.len().min(picture::colors()),
        if legend.ambiguous {
            ", some used more than once"
        } else {
            ""
        }
    );
    match &a.legend {
        Some(path) => {
            let bytes =
                serde_json::to_vec_pretty(&legend).map_err(|e| usage(format!("internal: {e}")))?;
            write(path, &bytes)?;
            text.push_str(&format!("OK: wrote {} (legend)\n", path.display()));
        }
        // Without its legend the picture says nothing.
        None => {
            for e in legend.entries.iter().take(LISTED) {
                text.push_str(&format!("  {:<8} {}\n", e.color, e.path.join(" > ")));
            }
            let more = legend.entries.len().saturating_sub(LISTED);
            if more > 0 {
                text.push_str(&format!(
                    "  and {more} smaller ones; `--legend` lists all\n"
                ));
            }
            if !legend.not_visible.is_empty() {
                let hidden = legend.not_visible.len();
                text.push_str(&format!(
                    "  not visible: {hidden} parts; `--legend` lists them\n"
                ));
            }
        }
    }
    out.write_all(text.as_bytes())
        .map_err(|e| usage(format!("cannot write to stdout: {e}")))?;
    Ok(ExitCode::SUCCESS)
}
