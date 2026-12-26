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
//! `OCCT_LIMIT=<n>` stops a case after so many steps of work (`occt_parallel::work`); with `OCCT_WORK` in the environment
//! the last line on stderr is `work <steps> <seconds on processors>`.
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
    let limit = std::env::var("OCCT_LIMIT").ok().and_then(|n| n.parse().ok()).unwrap_or(u64::MAX);
    let run = move || {
        let mut work = 0;
        let done = occt_parallel::work::limited(limit, || {
            let done = commands::run(&arguments).map_err(|e| e.to_string());
            work = occt_parallel::work::used();
            done
        });
        if std::env::var_os("OCCT_WORK").is_some() {
            eprintln!("work {} {:.3}", if done.is_err() { limit } else { work }, processor_seconds());
        }
        done.unwrap_or_else(|e| Err(e.to_string()))
    };
    // A deep recursion is not what a case asks about.
    let done = std::thread::Builder::new().stack_size(256 << 20).spawn(run).map(|t| t.join());
    match done {
        Ok(Ok(Ok(()))) => say!("end ok"),
        Ok(Ok(Err(why))) => say!("refused {}", why.replace('\n', " ")),
        Ok(Err(_)) | Err(_) => std::process::exit(101),
    }
}

/// The time of all threads on processors, as Linux tells it (elsewhere 0).
fn processor_seconds() -> f64 {
    let stat = std::fs::read_to_string("/proc/self/stat").unwrap_or_default();
    // The name of the program, in brackets, may hold spaces. The 14th and the 15th word are hundredths of a second.
    let words: Vec<&str> = stat.rsplit(')').next().unwrap_or_default().split_whitespace().collect();
    words.iter().skip(11).take(2).filter_map(|w| w.parse::<f64>().ok()).sum::<f64>() / 100.0
}
