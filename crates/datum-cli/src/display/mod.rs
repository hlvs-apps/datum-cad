//! The DISPLAY BUILD of the viewer: a hidden child process builds the design and writes one
//! generation's files, others answer exact queries about them and draw them. The kernel runs
//! only in these children, so a crash or a hang in it never takes the viewer server down.
//! What the user saw at a click (`user_view.rs`) needs no kernel: it is drawn from the scene's
//! own triangles (`raster.rs`), in the server itself.
//!
//! `datum lookup`, `datum draw --color-by` and `datum draw --exploded` are the same code for one
//! question on the command line.

// Without the kernel the commands still parse, and then only say what is missing.
#![cfg_attr(not(feature = "occt"), allow(dead_code))]

#[cfg(feature = "occt")]
mod build;
#[cfg(feature = "occt")]
mod commands;
#[cfg(feature = "occt")]
mod lookup;
mod math;
#[cfg(feature = "occt")]
mod mounting;
#[cfg(feature = "occt")]
mod packing;
mod paint;
#[cfg(feature = "occt")]
mod picture;
pub mod protocol;
#[cfg(feature = "occt")]
mod query;
mod raster;
mod same;
#[cfg(feature = "occt")]
mod sheet;
#[cfg(feature = "occt")]
pub(crate) mod source;
#[cfg(test)]
mod tests;
#[cfg(feature = "occt")]
mod tree;
pub(crate) mod user_view;
#[cfg(feature = "occt")]
mod ways;

#[cfg(feature = "occt")]
pub(crate) use commands::run;

use std::path::PathBuf;

use clap::{Args, ValueEnum};

/// What colours a picture separates.
#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
pub(crate) enum ColorByArg {
    /// Every part in its own colour.
    Part,
    /// Every construction step (a bore, a fillet) in its own colour.
    Feature,
}

impl From<ColorByArg> for datum_view_proto::ColorBy {
    fn from(c: ColorByArg) -> Self {
        match c {
            ColorByArg::Part => datum_view_proto::ColorBy::Part,
            ColorByArg::Feature => datum_view_proto::ColorBy::Feature,
        }
    }
}

/// What an exploded sheet pulls apart.
#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
pub(crate) enum ExplodedArg {
    /// Every part and bolt on its own.
    Parts,
    /// The groups of the source, the parts in each together.
    Groups,
}

impl From<ExplodedArg> for datum_view_proto::Units {
    fn from(by: ExplodedArg) -> Self {
        match by {
            ExplodedArg::Parts => datum_view_proto::Units::Parts,
            ExplodedArg::Groups => datum_view_proto::Units::Groups,
        }
    }
}

#[derive(Args, Debug)]
pub(crate) struct DisplayBuildArgs {
    design: PathBuf,
    /// The folder to write into (created if missing).
    #[arg(long)]
    out: PathBuf,
    /// Write each body as soon as it is finished too, and say so on stdout.
    #[arg(long)]
    early: bool,
    /// One chord tolerance (mm) for every part, instead of one by the size of each.
    #[arg(long, value_parser = crate::parse_deflection)]
    deflection: Option<f64>,
    /// The wrapper the panel saves to: an earlier one is no part of the design.
    #[arg(long, requires = "function")]
    wrapper: Option<PathBuf>,
    /// Build this part function alone, as the parameter panel does.
    #[arg(long = "fn")]
    function: Option<String>,
    /// Build with another value, `name=value`: of one of its arguments, or without `--fn` of
    /// a parameter of the design (`c.tb=4mm`). Repeatable.
    #[arg(long = "set")]
    set: Vec<String>,
}

#[derive(Args, Debug)]
pub(crate) struct DisplayRenderArgs {
    /// What `datum __display-build` wrote.
    dir: PathBuf,
    #[arg(long)]
    out: PathBuf,
    #[arg(long)]
    legend: PathBuf,
}

#[derive(Args, Debug)]
pub(crate) struct LookupArgs {
    /// The .datum source file or module directory.
    file: PathBuf,

    /// The point, `x,y,z` in mm, in the coordinates `datum inspect` and the exported STEP
    /// use (an assembly: as assembled).
    #[arg(long, value_name = "X,Y,Z", allow_hyphen_values = true, value_parser = parse_point)]
    at: [f64; 3],

    /// Print the same as JSON.
    #[arg(long)]
    json: bool,
}

/// `datum draw --color-by`.
#[derive(Debug)]
pub(crate) struct ColorDrawArgs {
    pub file: PathBuf,
    pub output: PathBuf,
    pub by: ColorByArg,
    pub legend: Option<PathBuf>,
    pub sections: Vec<String>,
}

/// `datum draw --exploded`.
#[derive(Debug)]
pub(crate) struct SheetArgs {
    pub file: PathBuf,
    pub output: PathBuf,
    pub by: ExplodedArg,
}

#[derive(Debug)]
pub(crate) enum DisplayCommand {
    Build(DisplayBuildArgs),
    Query { dir: PathBuf },
    Mounting { dir: PathBuf },
    Render(DisplayRenderArgs),
    Lookup(LookupArgs),
    Draw(ColorDrawArgs),
    Sheet(SheetArgs),
}

fn parse_point(s: &str) -> Result<[f64; 3], String> {
    let numbers: Option<Vec<f64>> = s
        .split(',')
        .map(|t| {
            let t = t.trim();
            let t = t.strip_suffix("mm").unwrap_or(t).trim_end();
            t.parse::<f64>().ok().filter(|v| v.is_finite())
        })
        .collect();
    numbers
        .and_then(|v| <[f64; 3]>::try_from(v).ok())
        .ok_or_else(|| "expected x,y,z in mm, for example 12.5,0,-3".to_string())
}

/// Without the kernel nothing can be built or measured.
#[cfg(not(feature = "occt"))]
pub(crate) fn run(_command: DisplayCommand) -> std::process::ExitCode {
    eprintln!(
        "error: this `datum` was built without a geometry kernel (--no-default-features); the viewer, \
         `lookup` and `draw` need the `occt` feature"
    );
    std::process::ExitCode::from(crate::EXIT_INDETERMINATE)
}
