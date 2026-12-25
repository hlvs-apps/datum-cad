// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Runs one small case through the kernel and says what came out, a line for each value: `<name> <value>`.
//!
//! ```text
//! whole <shape> <deflection> [points]
//! body <shape> [box]       step <shape> <file>      mesh <shape> <deflection>    pair common|fuse|cut <shape> <shape> [points]
//! gap <shape> <shape>      section <shape> <x>      ray <shape> <point> <dir>    classify <shape> <point> ...
//! read <step file>         readmesh <file> <defl>   stl <shape> <file>           breptext <shape> <file>
//! hlr <shape> <dir>        tightbox <shape>         strip
//! dump <shape | step file> <prefix>      BREP text, STEP text and triangles, to compare between runs
//! ds <operation> <a.brep> <b.brep> [steps|last] [fuzzy value]      what the pave filler knows, see `ds.rs`
//! truth <shape> [lines]    truth <shape> <shape>    points <shape>    pieces <shape>      the right answers, without the kernel
//! ```
//!
//! `refused <why>` stands for an error of the kernel, exit code 101 for a panic. `bench/run.py` runs many cases.

mod agree;
mod apart;
mod commands;
mod drawing;
mod ds;
mod measure;
mod shape_text;
mod shapes;
mod truth;
mod whole;

/// The kernel's errors, and texts of our own.
type Outcome<T> = Result<T, Box<dyn std::error::Error>>;

/// Prints a line at once, so that it is seen even when the next step crashes or hangs.
macro_rules! say {
    ($($a:tt)*) => {{
        use std::io::Write;
        println!($($a)*);
        let _ = std::io::stdout().flush();
    }};
}
use say;

fn main() {
    // One thread, unless the variable asks for more (`bench/determinism.py`; 0: the default, every core).
    if std::env::var_os(occt_parallel::THREADS_VAR).is_none() {
        occt_parallel::set_threads(1);
    }
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let run = move || commands::run(&arguments).map_err(|e| e.to_string());
    // A deep recursion is not what a case asks about.
    let done = std::thread::Builder::new().stack_size(256 << 20).spawn(run).map(|t| t.join());
    match done {
        Ok(Ok(Ok(()))) => say!("end ok"),
        Ok(Ok(Err(why))) => say!("refused {}", why.replace('\n', " ")),
        Ok(Err(_)) | Err(_) => std::process::exit(101),
    }
}
