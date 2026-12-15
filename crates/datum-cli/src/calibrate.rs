//! `datum calibrate` — PRINTER CALIBRATION (LANGUAGE.md §11.4, `datum_core::calibration`).
//!
//! - `coupon -o <coupon.datum> --size M8 [--size M12 …] [--center <mm>] [--step <mm>]
//!   [--steps <n>] [--basis iso|pretuned]`: write the marked THREAD COUPON of those sizes
//!   on that BASIS (default: the basis of the default printer of the calibration that governs
//!   the coupon's directory, else `pretuned`)
//!   (`datum_core::calibration::coupon`) as datum source, print its legend. Build it like any
//!   design (`datum build coupon.datum -o coupon.stl`). It only ever overwrites a coupon datum
//!   wrote (first line `// datum calibrate coupon`); the write is atomic.
//!
//! - `record --coupon <coupon.datum> --size M6 [--screw <grooves>] [--nut-standing <grooves>]
//!   [--nut-lying <grooves>] [--printer <id>] [--name <text>] [--file <path>] [--date
//!   YYYY-MM-DD] [--note <text>]`: read the best pair's marks off the printed coupon
//!   (`coupon::fit_from_marks`, through the coupon's own ladder lines) and record them into a
//!   printer of the project's `datum-printer.toml` (`ThreadCalibration::record`): only the
//!   measured values change. The file is `--file`, else the nearest `datum-printer.toml`
//!   walking up from the working directory (to the repository root), else a new one next to
//!   the project's `datum.toml` (else in the working directory). The printer is `--printer`,
//!   else datum.toml's `[printer] default`, else the file's only printer — the same default
//!   the compiles use. A coupon is recorded only into a printer of its own basis (a printer
//!   new or without measured sizes takes the coupon's). The write is atomic and re-read
//!   before it lands.
//!
//! Exit `0` written, `2` refused (a bad size or ladder, a file that is no coupon, marks the
//! coupon does not have, a broken calibration file, no printer named, a failed write).

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use datum_core::calibration::{self, coupon};

/// The `datum calibrate` actions.
#[derive(clap::Subcommand, Debug)]
pub enum CalibrateAction {
    /// Write the marked THREAD COUPON of the given sizes (screws standing, nuts standing and
    /// lying, one per clearance step) as a .datum design; build it to print it.
    Coupon {
        /// The coupon to write (a `.datum` file; only a coupon datum wrote is overwritten).
        #[arg(short = 'o', long)]
        output: PathBuf,
        /// A thread size: `M8` (ISO coarse pitch) or `M8x1` (repeatable, at least one).
        #[arg(long = "size", required = true)]
        sizes: Vec<String>,
        /// The clearance of the middle step (default `0mm`, datum's tested thread; a negative
        /// one is tighter: `--center -0.1mm`).
        #[arg(long, allow_hyphen_values = true)]
        center: Option<String>,
        /// The clearance step between neighbouring pieces (default `0.05mm`).
        #[arg(long)]
        step: Option<String>,
        /// Pieces per row: 1, 3, 5 or 7 (default 5); 1 = only the center, one fit tried at a time.
        #[arg(long)]
        steps: Option<usize>,
        /// What the clearances change: `pretuned` (datum's tested thread, `printed_thread(…,
        /// c)`) or `iso` (the ISO 68-1 basic thread, `printed_thread_iso(…, c)`; default center
        /// `0.05mm`). Default: the basis of the default printer of the `datum-printer.toml`
        /// governing the coupon's directory, else `pretuned`.
        #[arg(long, value_name = "iso|pretuned")]
        basis: Option<String>,
    },
    /// Record a printed coupon's BEST PAIR of one size — the grooves on the best screw and on
    /// the best nut printed standing and lying — into a printer of the project's
    /// `datum-printer.toml` (the printer: `--printer`, else datum.toml's `[printer] default`,
    /// else the file's only printer).
    Record {
        /// The coupon the pieces were printed from (the `.datum` file `calibrate coupon`
        /// wrote: its ladder says which clearance each number of grooves is).
        #[arg(long)]
        coupon: PathBuf,
        /// The thread size: `M6` (ISO coarse pitch) or `M8x1`.
        #[arg(long)]
        size: String,
        /// The grooves on the best screw (printed standing).
        #[arg(long, value_name = "GROOVES")]
        screw: Option<usize>,
        /// The grooves on the best nut printed standing (1 dot).
        #[arg(long, value_name = "GROOVES")]
        nut_standing: Option<usize>,
        /// The grooves on the best nut printed lying (2 dots).
        #[arg(long, value_name = "GROOVES")]
        nut_lying: Option<usize>,
        /// The printer's name shown in messages (`"Neuer Drucker"`); kept when not given.
        #[arg(long)]
        name: Option<String>,
        /// The calibration file (default: the nearest `datum-printer.toml` walking up from
        /// the working directory, else a new one beside the project's datum.toml).
        #[arg(long)]
        file: Option<PathBuf>,
        /// The day it was measured, `YYYY-MM-DD` (default: today).
        #[arg(long)]
        date: Option<String>,
        /// A note on the measurement (default: the marks of the best pair).
        #[arg(long)]
        note: Option<String>,
    },
}

/// Run a `datum calibrate` action.
pub fn run(action: &CalibrateAction) -> ExitCode {
    match action {
        CalibrateAction::Coupon {
            output,
            sizes,
            center,
            step,
            steps,
            basis,
        } => write_coupon(
            output,
            sizes,
            center.as_deref(),
            step.as_deref(),
            *steps,
            basis.as_deref(),
        ),
        CalibrateAction::Record {
            coupon,
            size,
            screw,
            nut_standing,
            nut_lying,
            name,
            file,
            date,
            note,
        } => record(&Record {
            coupon,
            size,
            best: coupon::BestPair {
                screw: *screw,
                hole_standing: *nut_standing,
                hole_lying: *nut_lying,
            },
            name: name.as_deref(),
            file: file.as_deref(),
            date: date.as_deref(),
            note: note.as_deref(),
        }),
    }
}

/// What `datum calibrate record` was asked.
struct Record<'a> {
    coupon: &'a Path,
    size: &'a str,
    best: coupon::BestPair,
    name: Option<&'a str>,
    file: Option<&'a Path>,
    date: Option<&'a str>,
    note: Option<&'a str>,
}

/// `datum calibrate record`: the coupon's best pair into a printer of the calibration file.
fn record(req: &Record<'_>) -> ExitCode {
    use calibration::discover::FILE;
    let (d, pitch) = match calibration::parse_size(req.size) {
        Ok(x) => x,
        Err(e) => return refuse(format!("--size: {e}")),
    };
    let coupon_text = match std::fs::read_to_string(req.coupon) {
        Ok(t) => t,
        Err(e) => return refuse(format!("cannot read `{}`: {e}", req.coupon.display())),
    };
    let ladders = match coupon::read_ladders(&coupon_text) {
        Ok(l) => l,
        Err(e) => return refuse(format!("`{}`: {e}", req.coupon.display())),
    };
    let basis = match coupon::coupon_basis(&ladders) {
        Ok(b) => b,
        Err(e) => return refuse(format!("`{}`: {e}", req.coupon.display())),
    };
    let (mut fit, notes) = match coupon::fit_from_marks(&ladders, d, pitch, &req.best) {
        Ok(x) => x,
        Err(e) => return refuse(format!("`{}`: {e}", req.coupon.display())),
    };
    let date = match req.date {
        Some(day) if datum_core::partlist::parse_iso_date(day).is_none() => {
            return refuse(format!("--date: `{day}` is not a date `YYYY-MM-DD`"));
        }
        Some(day) => day.to_string(),
        None => crate::names::today(),
    };
    fit.measured_on = Some(date);
    fit.note = Some(match req.note {
        Some(n) => n.to_string(),
        None => {
            let mut marks = Vec::new();
            let grooves = |k: usize| format!("{k} groove{}", if k == 1 { "" } else { "s" });
            if let Some(k) = req.best.screw {
                marks.push(format!("screw {}", grooves(k)));
            }
            if let Some(k) = req.best.hole_standing {
                marks.push(format!("nut standing {}", grooves(k)));
            }
            if let Some(k) = req.best.hole_lying {
                marks.push(format!("nut lying {}", grooves(k)));
            }
            format!("best pair on the coupon: {}", marks.join(", "))
        }
    });
    // The file: `--file`, else the nearest one walking up from the working directory, else a
    // new one beside the project file (else here).
    let cwd = Path::new(".");
    let path = match req.file {
        Some(f) => f.to_path_buf(),
        None => calibration::discover::find_file(cwd).unwrap_or_else(|| {
            datum_core::naming::find_project(cwd)
                .and_then(|p| p.parent().map(|d| d.join(FILE)))
                .unwrap_or_else(|| PathBuf::from(FILE))
        }),
    };
    let shown = datum_core::naming::display_path(&path);
    let label = shown.display().to_string();
    let mut printers = if path.exists() {
        let text = match std::fs::read_to_string(&path) {
            Ok(t) => t,
            Err(e) => return refuse(format!("cannot read `{label}`: {e}")),
        };
        let (printers, diags) = calibration::parse(&text, 0, &label);
        match printers {
            Some(p) if diags.is_empty() => p,
            _ => {
                let map = datum_core::diag::SourceMap::single(label.clone(), text);
                eprint!("{}", datum_core::diag::render_all_mapped(&diags, &map));
                return refuse(format!(
                    "`{label}` is broken (above): fix it before recording into it"
                ));
            }
        }
    } else {
        calibration::Printers {
            source: label.clone(),
            ..calibration::Printers::default()
        }
    };
    // The printer: `--printer`, else the project's default, else the file's only one.
    let project_default = datum_core::naming::find_project(cwd)
        .and_then(|p| std::fs::read_to_string(p).ok())
        .and_then(|t| datum_core::naming::parse_project(&t, 0).0)
        .and_then(|s| s.printer_default)
        .map(|(id, _)| id);
    let id = match (
        crate::printer_flag(),
        project_default,
        printers.profiles.as_slice(),
    ) {
        (Some(id), ..) => id.to_string(),
        (None, Some(id), _) => id,
        (None, None, [only]) => only.id.clone(),
        (None, None, profiles) => {
            return refuse(format!(
                "which printer measured this coupon? Name it with `--printer <id>` (`{label}` \
                 has {})",
                if profiles.is_empty() {
                    "no printer yet".to_string()
                } else {
                    printers.ids()
                }
            ));
        }
    };
    if let Err(e) = calibration::check_id(&id) {
        return refuse(format!("--printer: {e}"));
    }
    let new_printer = printers.index(&id).is_none();
    let profile = printers.profile_mut(&id);
    // One printer, one basis: its clearances all change the same thread. A printer without a
    // measured size yet takes the coupon's.
    if profile.fits.is_empty() {
        profile.basis = basis;
    } else if profile.basis != basis {
        return refuse(format!(
            "the coupon `{}` measures against {} (`basis={}`), but printer `{id}` of `{label}` \
             holds clearances against {} (basis `{}`): a value is only meaningful against its \
             own basis — record it into another printer (`--printer <id>`), or print a coupon \
             of basis `{}` (`datum calibrate coupon --basis {} …`); `{label}` unchanged",
            req.coupon.display(),
            basis.reference(),
            basis.word(),
            profile.basis.reference(),
            profile.basis.word(),
            profile.basis.word(),
            profile.basis.word()
        ));
    }
    if let Some(n) = req.name {
        profile.name = Some(n.to_string());
    }
    let changes = profile.record(&fit);
    let text = calibration::write(&printers);
    // Never write what would not read back (a value the builders refuse is E0711).
    let (_, diags) = calibration::parse(&text, 0, &label);
    if !diags.is_empty() {
        let map = datum_core::diag::SourceMap::single(label.clone(), text);
        eprint!("{}", datum_core::diag::render_all_mapped(&diags, &map));
        return refuse(format!(
            "the recorded calibration would be broken: `{label}` unchanged"
        ));
    }
    if let Err(e) = write_atomic(&path, &text) {
        return refuse(format!("cannot write `{label}`: {e}"));
    }
    for n in &notes {
        eprintln!("note: {n}");
    }
    let size = calibration::format_size(d, pitch);
    println!(
        "recorded {size} into printer `{id}`{} of `{label}` (basis {}):",
        if new_printer { " (new)" } else { "" },
        basis.word()
    );
    if changes.is_empty() {
        println!("  nothing changed (the same values were recorded before)");
    }
    for c in &changes {
        println!(
            "  {} {}: {}{}",
            calibration::piece_word(c.kind),
            c.orientation.word(),
            calibration::format_clearance(c.new),
            c.old
                .map(|o| format!(" (was {})", calibration::format_clearance(o)))
                .unwrap_or_else(|| " (new)".to_string())
        );
    }
    ExitCode::SUCCESS
}

/// Write `text` to `path` atomically: beside it, then renamed over it.
fn write_atomic(path: &Path, text: &str) -> std::io::Result<()> {
    let dir = path
        .parent()
        .filter(|d| !d.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    std::fs::create_dir_all(dir)?;
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    let tmp = dir.join(format!(".{name}.{}.tmp", std::process::id()));
    std::fs::write(&tmp, text.as_bytes())?;
    std::fs::rename(&tmp, path).inspect_err(|_| {
        let _ = std::fs::remove_file(&tmp);
    })
}

/// A refusal: the message on stderr, exit 2.
fn refuse(msg: impl std::fmt::Display) -> ExitCode {
    eprintln!("error: {msg}");
    ExitCode::from(2)
}

fn write_coupon(
    output: &Path,
    sizes: &[String],
    center: Option<&str>,
    step: Option<&str>,
    steps: Option<usize>,
    basis: Option<&str>,
) -> ExitCode {
    use datum_core::printed_thread::Basis;
    let basis = match basis {
        Some(word) => match Basis::parse(word) {
            Some(b) => b,
            None => {
                return refuse(format!(
                    "--basis: `{word}` is no basis: `pretuned` (datum's tested thread) or `iso` \
                     (the ISO 68-1 basic thread)"
                ))
            }
        },
        None => match default_basis(output) {
            Ok(b) => b,
            Err(code) => return code,
        },
    };
    let mut ladder = coupon::Ladder {
        center: coupon::default_center(basis),
        ..coupon::DEFAULT_LADDER
    };
    let length = |what: &str, text: &str| -> Result<f64, ExitCode> {
        calibration::parse_clearance(text).map_err(|e| refuse(format!("--{what}: {e}")))
    };
    if let Some(c) = center {
        match length("center", c) {
            Ok(v) => ladder.center = v,
            Err(code) => return code,
        }
    }
    if let Some(s) = step {
        match length("step", s) {
            Ok(v) => ladder.step = v,
            Err(code) => return code,
        }
    }
    if let Some(n) = steps {
        ladder.steps = n;
    }
    let mut parsed = Vec::new();
    for s in sizes {
        match calibration::parse_size(s) {
            Ok(x) => parsed.push(x),
            Err(e) => return refuse(format!("--size: {e}")),
        }
    }
    if output.extension().and_then(|e| e.to_str()) != Some("datum") {
        return refuse(format!(
            "the coupon is datum source: give a `.datum` file to `-o`, not `{}`",
            output.display()
        ));
    }
    if output.exists() {
        let ours = std::fs::read_to_string(output)
            .map(|t| t.starts_with(coupon::MARK))
            .unwrap_or(false);
        if !ours {
            return refuse(format!(
                "`{}` exists and is not a coupon datum wrote (its first line is not `{} …`): \
                 nothing written — choose another file",
                output.display(),
                coupon::MARK
            ));
        }
    }
    let c = match coupon::generate_of(&parsed, &ladder, basis) {
        Ok(c) => c,
        Err(e) => return refuse(e),
    };
    let dir = output
        .parent()
        .filter(|d| !d.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    // Atomic: written next to it, then renamed over it (an ordinary file: the umask's mode).
    let write = || -> std::io::Result<()> {
        std::fs::create_dir_all(dir)?;
        let name = output.file_name().unwrap_or_default().to_string_lossy();
        let tmp = dir.join(format!(".{name}.{}.tmp", std::process::id()));
        std::fs::write(&tmp, c.source.as_bytes())?;
        std::fs::rename(&tmp, output).inspect_err(|_| {
            let _ = std::fs::remove_file(&tmp);
        })
    };
    if let Err(e) = write() {
        return refuse(format!("cannot write `{}`: {e}", output.display()));
    }
    for s in &c.skipped {
        eprintln!("note: left out {s}");
    }
    println!(
        "wrote `{}`: {} pieces of {} (basis {})",
        output.display(),
        c.pieces.len(),
        parsed
            .iter()
            .map(|&(d, p)| calibration::format_size(d, p))
            .collect::<Vec<_>>()
            .join(", "),
        basis.word()
    );
    println!();
    print!("{}", c.legend);
    let stl = output.with_extension("stl");
    println!();
    println!(
        "Print the plate (every piece in its print orientation, no supports):\n  datum build {} -o {}",
        output.display(),
        stl.display()
    );
    ExitCode::SUCCESS
}

/// The basis a coupon is generated on without `--basis`: that of the DEFAULT printer
/// (`--printer`, else datum.toml's `[printer] default`, else the only one) of the calibration
/// governing the coupon's directory, else `pretuned`. A `--printer` the file does not hold is
/// refused (exit 2); a broken file says so and keeps `pretuned`.
fn default_basis(output: &Path) -> Result<datum_core::printed_thread::Basis, ExitCode> {
    let dir = output
        .parent()
        .filter(|d| !d.as_os_str().is_empty() && d.is_dir())
        .unwrap_or(Path::new("."));
    let loaded = calibration::discover::load(dir, crate::printer_flag());
    if let Some(msg) = &loaded.flag_error {
        return Err(refuse(msg));
    }
    if loaded.has_errors() {
        eprintln!(
            "note: the printer calibration above the coupon could not be read: the coupon is \
             on basis `pretuned` (choose with `--basis`)"
        );
    }
    Ok(loaded
        .calibration
        .as_ref()
        .and_then(|c| c.default_index().and_then(|i| c.get(i)))
        .map_or(datum_core::printed_thread::Basis::Pretuned, |p| p.basis))
}
