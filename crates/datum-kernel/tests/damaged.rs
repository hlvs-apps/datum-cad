//! Whatever a file or a call holds, an operation ends: with a result or with an error. It does not take all memory, does
//! not end the process by a stack overflow and does not run for ever.
//!
//! Damaged STEP files and calls with extreme sizes, each in a process of its own with 2 GB of memory and 120 s of
//! computing time. The seed is fixed, so every run makes the same cases. A few always run; all of them with
//! `cargo test --release -p datum-kernel --features kernel --test damaged -- --ignored --nocapture all_of_them`.
//! `DAMAGED_CASE="step 17"` (or `"call 17"`) runs one of them here, `DAMAGED_KEEP=<dir>` keeps its file,
//! `DAMAGED_JOBS` sets how many run at once.
//!
//! The whole run of 2026-12-26, 3 at once. Three cases did not end (`step 74`, `step 266`: time; `call 322`:
//! memory); since the pairs of crossing triangles count, each of the three ends with E0519 (92, 18 and 11 s of
//! computing). The whole run was not repeated after that.
//!
//! | cases | result | error | E0519 | time | memory |
//! |---|---|---|---|---|---|
//! | 500 STEP files | 143 | 346 | 9 | 2 | 0 |
//! | 500 calls | 132 | 359 | 8 | 0 | 1 |
#![cfg(all(feature = "kernel", target_os = "linux"))]
// The sizes are on purpose near a full and a quarter turn, not the constants.
#![allow(clippy::approx_constant)]

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::os::unix::process::ExitStatusExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

use datum_kernel::{measure_bbox, new_ctx, Digests, OcctCtx, Result, UniquePtr};

const SEED: u64 = 33;
const STEP_CASES: usize = 500;
const CALL_CASES: usize = 500;
/// The limits of one case: kB of address space and seconds of computing time.
const MEMORY_KB: u64 = 2 * 1024 * 1024;
const CPU_SECONDS: u64 = 120;
/// The stack of the threads in which datum runs the kernel.
const STACK: usize = 256 << 20;

// ---- numbers that look random

struct Random(u64);

impl Random {
    fn new(kind: u64, case: usize) -> Self {
        let mut r = Random(SEED ^ (kind << 56) ^ (case as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
        r.next();
        r
    }
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }
    fn one<T: Copy>(&mut self, of: &[T]) -> T {
        of[self.below(of.len())]
    }
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// A size: mostly one that a part has, sometimes one that none has.
    fn size(&mut self) -> f64 {
        match self.below(10) {
            0 => self.one(&[1e-9, 1e-7, 1e-5, 1e-3, 1e3, 1e5, 1e7, 1e9, 1e13]),
            1 => self.one(&[1e-30, 1e30, 1e308, 0.0, -1.0, f64::INFINITY, f64::NAN]),
            2 => self.one(&[0.01, 0.1, 100.0, 1000.0]),
            _ => 1.0 + 19.0 * self.unit(),
        }
    }
}

// ---- damaged STEP files

/// The files that get damaged: those of the fixtures, and one of each sort of shape that the kernel writes.
fn whole_files(made: &Path) -> Vec<(String, String)> {
    let here = Path::new(env!("CARGO_MANIFEST_DIR"));
    let mut files: Vec<PathBuf> = [
        "../kernel/bench/fixtures",
        "../datum-occt/tests/fixtures",
        "../datum-cli/tests/fixtures",
        "../../examples/vendor",
    ]
    .iter()
    .filter_map(|dir| std::fs::read_dir(here.join(dir)).ok())
    .flatten()
    .filter_map(|entry| Some(entry.ok()?.path()))
    .filter(|path| path.extension().is_some_and(|e| e == "step"))
    .collect();
    files.extend(written(made));
    files.sort_by_key(|path| path.file_name().map(|n| n.to_owned()));
    let mut out: Vec<(String, String)> = Vec::new();
    for path in files {
        let Ok(text) = std::fs::read_to_string(&path) else {
            continue;
        };
        if !out.iter().any(|(_, t)| *t == text) {
            let name = path.file_name().unwrap_or_default().to_string_lossy();
            out.push((name.into_owned(), text));
        }
    }
    out
}

fn written(dir: &Path) -> Vec<PathBuf> {
    let mut c = ctx();
    let mut out = Vec::new();
    let mut write = |c: &mut UniquePtr<OcctCtx>, name: &str, shape: Result<usize>| {
        let path = dir.join(format!("{name}.step"));
        if let (Ok(h), Some(to)) = (shape, path.to_str()) {
            if c.write_step(h, to).is_ok() {
                out.push(path);
            }
        }
    };
    let b = c.pin_mut().box3(10.0, 12.0, 8.0);
    write(&mut c, "made_box", b);
    let b = (c.pin_mut().box3(10.0, 12.0, 8.0)).and_then(|h| c.pin_mut().fillet(h, 2.0));
    write(&mut c, "made_rounded", b);
    let s = c.pin_mut().sphere(9.0);
    write(&mut c, "made_sphere", s);
    let s = c.pin_mut().cone(6.0, 2.0, 9.0);
    write(&mut c, "made_cone", s);
    let ring =
        (c.pin_mut().revolve(3.0, 4.0, 4.0)).and_then(|h| c.pin_mut().translate(h, 1.0, 0.0, 0.0));
    write(&mut c, "made_ring", ring);
    let pts = [0.0, 0.0, 8.0, 1.0, 9.0, 7.0, 4.0, 5.0, -1.0, 8.0];
    let spline = (c.pin_mut().profile_spline(&pts)).and_then(|h| c.pin_mut().extrude(h, 5.0));
    write(&mut c, "made_spline", spline);
    let oval = (c.pin_mut().profile_ellipse(7.0, 3.0)).and_then(|h| c.pin_mut().extrude(h, 4.0));
    write(&mut c, "made_ellipse", oval);
    let holed = (c.pin_mut().box3(20.0, 20.0, 6.0)).and_then(|a| {
        let hole = c.pin_mut().cylinder(8.0, 20.0)?;
        c.pin_mut().cut(a, hole)
    });
    write(&mut c, "made_holed", holed);
    out
}

/// The statements of the DATA section, and what stands before and after it.
fn parts(text: &str) -> (&str, Vec<String>, &str) {
    let start = text.find("DATA;").map_or(0, |i| i + 5);
    let end = text[start..]
        .find("ENDSEC;")
        .map_or(text.len(), |i| start + i);
    let statements = text[start..end]
        .split_terminator(';')
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .collect();
    (&text[..start], statements, &text[end..])
}

/// Where the numbers of a statement are (`#12` is a reference, not a number).
fn numbers(statement: &str, references: bool) -> Vec<(usize, usize)> {
    let b = statement.as_bytes();
    let mut out = Vec::new();
    let mut i = statement.find('=').map_or(0, |i| i + 1);
    let mut quoted = false;
    while i < b.len() {
        if b[i] == b'\'' {
            quoted = !quoted;
        } else if !quoted && b[i].is_ascii_digit() {
            let mut from = i;
            let mut to = i + 1;
            while to < b.len() && (b[to].is_ascii_digit() || b".E".contains(&b[to]))
                || (to < b.len() && b"+-".contains(&b[to]) && b[to - 1] == b'E')
            {
                to += 1;
            }
            let before = if from > 0 { b[from - 1] } else { b' ' };
            if before == b'-' {
                from -= 1;
            }
            if (before == b'#') == references && !before.is_ascii_alphabetic() && before != b'_' {
                out.push((from, to));
            }
            i = to;
            continue;
        }
        i += 1;
    }
    out
}

const NUMBERS: [&str; 16] = [
    "0.",
    "0",
    "-1.",
    "-1",
    "1.E30",
    "1.E-30",
    "1.E308",
    "1.E400",
    "NaN",
    "1.E13",
    "1.E-7",
    "1000000",
    "2147483647",
    "4294967296",
    "2",
    "1000000000000.",
];

fn damage(statements: &mut Vec<String>, r: &mut Random) -> String {
    let mut said = String::new();
    let kind = r.below(10);
    let most = if r.below(4) == 0 { 30 } else { 3 };
    let times = 1 + r.below(most);
    for _ in 0..times {
        if statements.is_empty() {
            break;
        }
        let at = r.below(statements.len());
        match kind {
            // A number.
            0..=3 => {
                let places = numbers(&statements[at], false);
                if places.is_empty() {
                    continue;
                }
                let (from, to) = r.one(&places);
                let old = statements[at][from..to].to_string();
                let new = match r.below(5) {
                    0 => format!("-{old}").replace("--", ""),
                    1 => format!("{:?}", old.parse::<f64>().unwrap_or(1.0) * 1000.0),
                    _ => r.one(&NUMBERS).to_string(),
                };
                let _ = write!(said, "number {old}->{new}; ");
                statements[at].replace_range(from..to, &new);
            }
            // A reference: another one, one to nothing, one to itself.
            4..=6 => {
                let places = numbers(&statements[at], true);
                if places.is_empty() {
                    continue;
                }
                let (from, to) = r.one(&places);
                let new = match r.below(6) {
                    0 => "999999999".to_string(),
                    1 => statements[at]
                        .split('=')
                        .next()
                        .unwrap_or("#1")
                        .trim_start_matches('#')
                        .trim()
                        .to_string(),
                    _ => {
                        let other = r.below(statements.len());
                        let other = statements[other].split('=').next().unwrap_or("#1");
                        other.trim_start_matches('#').trim().to_string()
                    }
                };
                let _ = write!(said, "ref #{}->#{new}; ", &statements[at][from..to]);
                statements[at].replace_range(from..to, &new);
            }
            // A statement is lost.
            7 => {
                let lost = statements.remove(at);
                let _ = write!(said, "lost {}; ", lost.chars().take(40).collect::<String>());
            }
            // The end of the file is lost.
            8 => {
                let keep = statements.len() / 2 + r.below(statements.len() / 2);
                statements.truncate(keep);
                let _ = write!(said, "cut after {keep}; ");
                break;
            }
            // A list: emptied, doubled, or with one of its elements many times.
            _ => {
                let s = &statements[at];
                let inner: Vec<(usize, usize)> = s
                    .match_indices(')')
                    .filter_map(|(end, _)| {
                        let from = s[..end].rfind('(')?;
                        (!s[from + 1..end].contains(')')).then_some((from + 1, end))
                    })
                    .collect();
                if inner.is_empty() {
                    continue;
                }
                let (from, to) = r.one(&inner);
                let list = s[from..to].to_string();
                let first = list.split(',').next().unwrap_or("0").to_string();
                let new = match r.below(3) {
                    0 => String::new(),
                    1 => format!("{list},{list}"),
                    _ => vec![first; r.one(&[10, 1000, 100_000])].join(","),
                };
                let _ = write!(said, "list in {}; ", s.chars().take(40).collect::<String>());
                statements[at].replace_range(from..to, &new);
            }
        }
    }
    said
}

// ---- what is done with the shapes

fn ctx() -> UniquePtr<OcctCtx> {
    new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    })
}

/// What the operations of one case said.
#[derive(Default)]
struct Said {
    errors: Vec<String>,
    last: &'static str,
}

impl Said {
    /// Notes the error of an operation.
    fn see<T>(&mut self, done: Result<T>) -> Option<T> {
        match done {
            Ok(done) => Some(done),
            Err(e) => {
                self.errors.push(e.what().to_string());
                None
            }
        }
    }
    fn at(&mut self, op: &'static str) {
        self.last = op;
        eprintln!("AT {op}");
    }
}

/// What datum does with a shape it has read or made.
fn look_at(c: &mut UniquePtr<OcctCtx>, h: usize, said: &mut Said) {
    said.at("check");
    said.see(c.pin_mut().brep_check_valid(h));
    said.at("volume");
    said.see(c.volume(h));
    said.at("survey");
    said.see(c.pin_mut().survey(h));
    said.at("bbox");
    said.see(measure_bbox(c.pin_mut(), h));
    said.at("triangulate");
    let (mut at, mut of) = (Vec::new(), Vec::new());
    said.see(c.pin_mut().triangulate(h, 0.1, &mut at, &mut of));
}

fn step_case(case: usize, dir: &Path, said: &mut Said) -> String {
    let files = whole_files(dir);
    let mut r = Random::new(1, case);
    let (name, text) = &files[case % files.len()];
    let (head, mut statements, tail) = parts(text);
    let what = damage(&mut statements, &mut r);
    let damaged = format!("{head}\n{};\n{tail}", statements.join(";\n"));
    if let Some(keep) = std::env::var_os("DAMAGED_KEEP") {
        let _ = std::fs::write(Path::new(&keep).join(format!("step-{case}.step")), &damaged);
    }
    let what = format!("{name}: {what}");
    eprintln!("CASE {what}");
    let mut c = ctx();
    said.at("import");
    let done = c.pin_mut().import_step("damaged.step", damaged.as_bytes());
    if let Some(h) = said.see(done) {
        look_at(&mut c, h, said);
        said.at("cut");
        let cut = c
            .pin_mut()
            .box3(5.0, 5.0, 5.0)
            .and_then(|b| c.pin_mut().cut(h, b));
        if let Some(cut) = said.see(cut) {
            look_at(&mut c, cut, said);
        }
        said.at("fillet");
        said.see(c.pin_mut().fillet(h, 0.5));
    }
    what
}

/// A shape of sizes that may be any.
fn some_shape(
    c: &mut UniquePtr<OcctCtx>,
    r: &mut Random,
    said: &mut Said,
    what: &mut String,
) -> Option<usize> {
    let (a, b, h) = (r.size(), r.size(), r.size());
    said.at("primitive");
    let sort = r.below(9);
    let names = [
        "box",
        "cylinder",
        "cone",
        "sphere",
        "revolve",
        "ellipse",
        "profile",
        "thickened",
        "swept",
    ];
    let _ = write!(what, "{}({a:e},{b:e},{h:e}) ", names[sort]);
    eprintln!("CASE {what}");
    let made = match sort {
        0 => c.pin_mut().box3(a, b, h),
        1 => c.pin_mut().cylinder(a, h),
        2 => c.pin_mut().cone(a, b, h),
        3 => c.pin_mut().sphere(a),
        4 => c
            .pin_mut()
            .revolve(a, b, r.one(&[6.283, 1.0, 1e-9, 1e-4, 100.0])),
        5 => {
            let p = c.pin_mut().profile_ellipse(a, b);
            p.and_then(|p| c.pin_mut().extrude(p, h))
        }
        6 => {
            let n = r.one(&[3, 4, 5, 8, 60, 1024]);
            let round = |i: usize, r: &mut Random| {
                let t = i as f64 / n as f64 * std::f64::consts::TAU;
                let far = a * (0.3 + r.unit());
                [far * t.cos(), far * t.sin()]
            };
            let pts: Vec<f64> = (0..n).flat_map(|i| round(i, r)).collect();
            let spline = r.below(2) == 0;
            let p = if spline {
                c.pin_mut().profile_spline(&pts)
            } else {
                c.pin_mut().profile(&pts)
            };
            p.and_then(|p| c.pin_mut().extrude(p, h))
        }
        7 => {
            let cols = r.one(&[2, 3, 4, 7]);
            let rows = r.one(&[2, 3, 5]);
            let mut poles = Vec::new();
            for i in 0..rows {
                for j in 0..cols {
                    let bump = if r.below(5) == 0 { r.size() } else { r.unit() };
                    poles.extend([a * j as f64, b * i as f64, bump * h]);
                }
            }
            let p = c.pin_mut().surface_patch(cols, &poles);
            let thickness = r.size();
            p.and_then(|p| c.pin_mut().thicken(p, thickness))
        }
        _ => {
            let p = c.pin_mut().profile_ellipse(a, b);
            let (radius, angle) = (r.size(), r.one(&[1.0, 6.283, 1e-6, 100.0]));
            let (pitch, turns) = (r.size(), r.one(&[0.5, 3.0, 100.0, 1e6]));
            let kind = r.below(2);
            let _ = write!(
                what,
                "sweep {kind} r {radius:e} angle {angle} pitch {pitch:e} turns {turns} "
            );
            eprintln!("CASE {what}");
            p.and_then(|p| c.pin_mut().sweep(p, kind, radius, angle, pitch, turns, &[]))
        }
    };
    said.see(made)
}

/// Where another shape is put: onto the first one, or far from it.
fn moved(c: &mut UniquePtr<OcctCtx>, r: &mut Random, h: usize, what: &mut String) -> Result<usize> {
    let far = |r: &mut Random| match r.below(6) {
        0 => r.one(&[1e-9, 1e-7, 1e-4, 1e6, 1e12]),
        1 | 2 => 0.0,
        _ => 10.0 * r.unit(),
    };
    let (x, y, z) = (far(r), far(r), far(r));
    let angle = r.one(&[0.0, 0.0, 1e-9, 1e-6, 0.5, 1.5707963267948966]);
    let _ = write!(what, "at ({x:e},{y:e},{z:e}) turned {angle:e} ");
    let turned = c.pin_mut().rotate(h, 1.0, 1.0, 0.0, angle)?;
    c.pin_mut().translate(turned, x, y, z)
}

fn call_case(case: usize, said: &mut Said) -> String {
    let mut r = Random::new(2, case);
    let mut c = ctx();
    let mut what = String::new();
    let Some(a) = some_shape(&mut c, &mut r, said, &mut what) else {
        return what;
    };
    let op = r.below(10);
    let size = r.size();
    let small = match r.below(3) {
        0 => size,
        1 => r.one(&[1e-7, 1e-4, 0.999999, 1.0, 1.000001]),
        _ => r.unit(),
    };
    let done = match op {
        0..=2 => {
            let Some(b) = some_shape(&mut c, &mut r, said, &mut what) else {
                return what;
            };
            let b = moved(&mut c, &mut r, b, &mut what);
            let Some(b) = said.see(b) else {
                return what;
            };
            let name = ["cut", "fuse", "intersect"][op];
            what.push_str(name);
            eprintln!("CASE {what}");
            said.at(name);
            let done = match op {
                0 => c.pin_mut().cut(a, b),
                1 => c.pin_mut().fuse(a, b),
                _ => c.pin_mut().intersect(a, b),
            };
            said.see(done)
        }
        3 | 4 => {
            let name = ["fillet", "chamfer"][op - 3];
            let _ = write!(what, "{name} {small:e}");
            eprintln!("CASE {what}");
            said.at(name);
            let done = if op == 3 {
                c.pin_mut().fillet(a, small)
            } else {
                c.pin_mut().chamfer(a, small)
            };
            said.see(done)
        }
        5 => {
            said.at("bbox");
            let bbox = measure_bbox(c.pin_mut(), a);
            let Some(b) = said.see(bbox) else {
                return what;
            };
            let top = [
                (b.min_x + b.max_x) / 2.0,
                (b.min_y + b.max_y) / 2.0,
                b.max_z,
                0.0,
                0.0,
                1.0,
            ];
            let _ = write!(what, "shell {small:e}");
            eprintln!("CASE {what}");
            said.at("shell");
            said.see(c.pin_mut().shell(a, &top, small))
        }
        6 => {
            let _ = write!(what, "offset {small:e}");
            eprintln!("CASE {what}");
            said.at("offset");
            said.see(c.pin_mut().offset_shape(a, small))
        }
        7 => {
            let deflection = r.one(&[1e-12, 1e-9, 1e-6, 1e-3, 0.1, 1e9, 1e-300, 0.0, -1.0]);
            let _ = write!(what, "mesh {deflection:e}");
            eprintln!("CASE {what}");
            said.at("mesh");
            let (mut at, mut of) = (Vec::new(), Vec::new());
            let done = c.pin_mut().triangulate(a, deflection, &mut at, &mut of);
            said.see(done);
            None
        }
        8 => {
            let _ = write!(what, "loft to one {size:e} above");
            eprintln!("CASE {what}");
            said.at("loft");
            let ends = (c.pin_mut().profile_ellipse(size, 2.0)).and_then(|p| {
                let q = c.pin_mut().profile(&[0.0, 0.0, 5.0, 0.0, 2.0, small])?;
                let q = c.pin_mut().translate(q, 0.0, 0.0, size)?;
                c.pin_mut().loft(&[p, q], r.below(2) == 0)
            });
            said.see(ends)
        }
        _ => {
            let _ = write!(what, "round a profile {small:e}");
            eprintln!("CASE {what}");
            said.at("profile offset");
            let p = c
                .pin_mut()
                .profile(&[0.0, 0.0, size, 0.0, size, 3.0, 0.0, 3.0]);
            let p = p.and_then(|p| c.pin_mut().fillet_profile(p, small, &[]));
            let p = p.and_then(|p| c.pin_mut().offset_profile(p, -small));
            said.see(p)
        }
    };
    if let Some(h) = done {
        look_at(&mut c, h, said);
    }
    what
}

// ---- one case, in this process

fn computing_seconds() -> f64 {
    let stat = std::fs::read_to_string("/proc/self/stat").unwrap_or_default();
    let after = stat.rsplit(')').next().unwrap_or_default();
    let ticks: u64 = after
        .split_whitespace()
        .skip(11)
        .take(2)
        .filter_map(|t| t.parse::<u64>().ok())
        .sum();
    ticks as f64 / 100.0
}

fn run_here(case: &str, dir: &Path) {
    let (kind, number) = case.split_once(' ').expect("`step 17` or `call 17`");
    let number: usize = number.parse().expect("the number of the case");
    let kind = kind.to_string();
    let dir = dir.to_path_buf();
    let worker = std::thread::Builder::new().stack_size(STACK);
    let done = worker
        .spawn(move || {
            let mut said = Said::default();
            let what = if kind == "step" {
                step_case(number, &dir, &mut said)
            } else {
                call_case(number, &mut said)
            };
            (what, said)
        })
        .expect("a thread")
        .join();
    let (_, said) = done.unwrap_or_else(|_| std::process::exit(98));
    let of = |part: &str| said.errors.iter().find(|e| e.contains(part));
    let (class, message) = if let Some(e) = of("a panic") {
        ("panic", e.as_str())
    } else if let Some(e) = of("E0519") {
        ("E0519", e.as_str())
    } else if let Some(e) = said.errors.first() {
        ("error", e.as_str())
    } else {
        ("result", "")
    };
    let message = message.replace('\n', " ");
    println!("\nOUTCOME\t{class}\t{:.2}\t{message}", computing_seconds());
}

// ---- the cases, each in a process of its own

struct Outcome {
    class: String,
    seconds: f64,
    what: String,
    message: String,
}

fn run_there(case: &str, dir: &Path) -> Outcome {
    let test = std::env::current_exe().expect("this test");
    let limits =
        format!("ulimit -v {MEMORY_KB}; ulimit -t {CPU_SECONDS}; ulimit -c 0; exec \"$0\" \"$@\"");
    let child = Command::new("sh")
        .arg("-c")
        .arg(limits)
        .arg(test)
        .args(["--ignored", "--exact", "one_case", "--nocapture"])
        .env("DAMAGED_CASE", case)
        .env("DAMAGED_DIR", dir)
        // glibc reserves 64 MB of address space for each arena.
        .env("MALLOC_ARENA_MAX", "2")
        .stdin(Stdio::null())
        .output()
        .expect("another process");
    let out = String::from_utf8_lossy(&child.stdout);
    let err = String::from_utf8_lossy(&child.stderr);
    let last = |start: &str| {
        let line = err.lines().rev().find_map(|l| l.strip_prefix(start));
        line.unwrap_or_default().to_string()
    };
    let mut what = last("CASE ");
    what = what.chars().take(300).collect();
    if let Some(line) = out.lines().find_map(|l| l.strip_prefix("OUTCOME\t")) {
        let mut fields = line.splitn(3, '\t');
        return Outcome {
            class: fields.next().unwrap_or_default().to_string(),
            seconds: fields.next().and_then(|s| s.parse().ok()).unwrap_or(0.0),
            what,
            message: fields
                .next()
                .unwrap_or_default()
                .chars()
                .take(200)
                .collect(),
        };
    }
    let class = if err.contains("memory allocation of") || err.contains("Cannot allocate memory") {
        "died: memory"
    } else if err.contains("overflowed its stack") {
        "died: stack"
    } else if matches!(child.status.signal(), Some(9 | 24)) {
        "died: time"
    } else {
        "died: other"
    };
    let ending = err
        .lines()
        .rev()
        .find(|l| !l.is_empty())
        .unwrap_or_default();
    Outcome {
        class: class.to_string(),
        seconds: 0.0,
        what,
        message: format!("in {}, {}, {ending}", last("AT "), child.status),
    }
}

/// Runs the cases, `jobs` at once, and returns what became of them, in their order.
fn run_all(cases: &[String], jobs: usize) -> Vec<Outcome> {
    let dir = std::env::temp_dir().join(format!("datum-damaged-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a folder");
    let next = AtomicUsize::new(0);
    let done: Mutex<BTreeMap<usize, Outcome>> = Mutex::default();
    std::thread::scope(|scope| {
        for job in 0..jobs {
            let (next, done, dir) = (&next, &done, dir.join(format!("{job}")));
            std::fs::create_dir_all(&dir).expect("a folder");
            scope.spawn(move || loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(case) = cases.get(i) else { break };
                let outcome = run_there(case, &dir);
                if std::env::var_os("DAMAGED_PROGRESS").is_some() {
                    eprintln!("{case}\t{}\t{:.1}", outcome.class, outcome.seconds);
                }
                done.lock().expect("the list").insert(i, outcome);
            });
        }
    });
    let _ = std::fs::remove_dir_all(&dir);
    done.into_inner().expect("the list").into_values().collect()
}

/// Prints the table. Returns the cases that did not end as they should.
fn table(cases: &[String], outcomes: &[Outcome]) -> Vec<String> {
    let mut counts: BTreeMap<(&str, &str), usize> = BTreeMap::new();
    let mut bad = Vec::new();
    for (case, o) in cases.iter().zip(outcomes) {
        let kind = case.split(' ').next().unwrap_or_default();
        *counts.entry((kind, &o.class)).or_default() += 1;
        if o.class == "panic" || o.class.starts_with("died") {
            bad.push(format!(
                "{case}: {}\n    {}\n    {}",
                o.class, o.what, o.message
            ));
        }
    }
    for ((kind, class), n) in &counts {
        println!("{kind:6}{class:16}{n}");
    }
    for line in &bad {
        println!("{line}");
    }
    let mut slow: Vec<(&String, &Outcome)> = cases.iter().zip(outcomes).collect();
    slow.sort_by(|a, b| b.1.seconds.total_cmp(&a.1.seconds));
    println!("most computing time:");
    for (case, o) in slow.iter().take(8) {
        println!("  {:7.1} s  {case}  {}  {}", o.seconds, o.class, o.what);
    }
    bad
}

#[test]
#[ignore = "one case in a process of its own, started by the other tests"]
fn one_case() {
    let Ok(case) = std::env::var("DAMAGED_CASE") else {
        return;
    };
    // A wait that takes no computing time would never end.
    std::thread::spawn(|| {
        std::thread::sleep(std::time::Duration::from_secs(1800));
        std::process::exit(97);
    });
    let dir = std::env::var_os("DAMAGED_DIR").map_or_else(std::env::temp_dir, PathBuf::from);
    run_here(&case, &dir);
}

#[test]
#[ignore = "several hundred processes, tens of minutes of computing time"]
fn all_of_them() {
    let jobs = std::env::var("DAMAGED_JOBS")
        .ok()
        .and_then(|j| j.parse().ok());
    let cases: Vec<String> = (0..STEP_CASES)
        .map(|i| format!("step {i}"))
        .chain((0..CALL_CASES).map(|i| format!("call {i}")))
        .collect();
    let outcomes = run_all(&cases, jobs.map_or(3, |j: usize| j.min(3)));
    let bad = table(&cases, &outcomes);
    assert!(
        bad.is_empty(),
        "{} cases did not end as they should",
        bad.len()
    );
}

/// The quick part: cases that take little time.
#[test]
fn a_few_damaged_inputs_end() {
    let cases: Vec<String> = (0..16)
        .map(|i| format!("step {i}"))
        .chain((0..16).map(|i| format!("call {i}")))
        .collect();
    let outcomes = run_all(&cases, 3);
    let bad = table(&cases, &outcomes);
    assert!(bad.is_empty(), "{bad:#?}");
}
