//! `datum calibrate` — PRINTER CALIBRATION (LANGUAGE.md §11.4, `datum_core::calibration`).
//!
//! - `coupon -o <coupon.datum> --size M8 [--size M12 …] [--center <mm>] [--step <mm>]
//!   [--steps <n>]`: write the marked THREAD COUPON of those sizes
//!   (`datum_core::calibration::coupon`) as datum source, print its legend. Build it like any
//!   design (`datum build coupon.datum -o coupon.stl`). It only ever overwrites a coupon datum
//!   wrote (first line `// datum calibrate coupon`); the write is atomic.
//!
//! Exit `0` written, `2` refused (a bad size or ladder, a file that is no coupon, a failed
//! write).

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
        /// Pieces per row: 3, 5 or 7 (default 5).
        #[arg(long)]
        steps: Option<usize>,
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
        } => write_coupon(output, sizes, center.as_deref(), step.as_deref(), *steps),
    }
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
) -> ExitCode {
    let mut ladder = coupon::DEFAULT_LADDER;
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
    let c = match coupon::generate(&parsed, &ladder) {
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
        "wrote `{}`: {} pieces of {}",
        output.display(),
        c.pieces.len(),
        parsed
            .iter()
            .map(|&(d, p)| calibration::format_size(d, p))
            .collect::<Vec<_>>()
            .join(", ")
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
