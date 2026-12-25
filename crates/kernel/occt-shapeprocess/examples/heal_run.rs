// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! heal_run <operation> <folder of the answers> <in.brep> ...: runs an operation of `tests/ops` on each body and
//! says where it differs from what `oracle/bin/heal_ops` wrote into the folder. With SAVE=<folder> it writes what it got.

#[path = "../tests/ops/mod.rs"]
mod ops;

use occt_shapediff::{compare, read_text, Options, Verdict};
use std::sync::mpsc::channel;
use std::time::Duration;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (op, dir) = (args[0].clone(), args[1].clone());
    let files = std::sync::Arc::new(std::sync::Mutex::new(args[2..].to_vec()));
    if std::env::var("LOUD").is_err() {
        std::panic::set_hook(Box::new(|_| {}));
    }
    let threads: usize = std::env::var("THREADS").ok().and_then(|x| x.parse().ok()).unwrap_or(8);
    let workers: Vec<_> = (0..threads)
        .map(|_| {
            let (files, op, dir) = (files.clone(), op.clone(), dir.clone());
            std::thread::spawn(move || {
                while let Some(file) = { let f = files.lock().unwrap().pop(); f } {
                    let name = std::path::Path::new(&file).file_stem().unwrap().to_string_lossy().to_string();
                    println!("{name}\t{}", one(&op, &dir, &file, &name));
                }
            })
        })
        .collect();
    workers.into_iter().for_each(|w| w.join().unwrap());
}

fn one(op: &str, dir: &str, file: &str, name: &str) -> String {
    let read = |p: String| std::fs::read_to_string(p).unwrap_or_default();
    let (want, says) = (read(format!("{dir}/{name}.brep")), read(format!("{dir}/{name}.txt")).trim().to_string());
    let (tx, rx) = channel();
    let (text, op) = (read(file.to_string()), op.to_string());
    std::thread::Builder::new()
        .stack_size(64 << 20)
        .spawn(move || {
            let r = std::panic::catch_unwind(|| {
                let mut said = String::new();
                let s = read_text(&text).map_err(|e| format!("input: {e}"))?;
                let r = ops::run(&op, &s, &mut said).map_err(|e| format!("threw {e}"));
                Ok::<_, String>((said, r))
            });
            let _ = tx.send(r);
        })
        .unwrap();
    match rx.recv_timeout(Duration::from_secs(std::env::var("SECS").ok().and_then(|x| x.parse().ok()).unwrap_or(20))) {
        Err(_) => "HANGS".into(),
        Ok(Err(p)) => format!("PANIC {}", p.downcast_ref::<String>().cloned().or(p.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default()),
        Ok(Ok(Err(e))) => format!("INPUT {e}"),
        Ok(Ok(Ok((said, r)))) => {
            if let (Ok(to), Ok(s)) = (std::env::var("SAVE"), &r) {
                let _ = std::fs::write(format!("{to}/{name}.brep"), occt_shapediff::brep_write::write(s));
            }
            verdict(&want, &says, said.trim(), r)
        }
    }
}

fn verdict(want: &str, says: &str, said: &str, got: Result<occt_topo::Shape, String>) -> String {
    let says_differ = if says == said { String::new() } else { format!(" SAYS {}", first_difference(says, said)) };
    match (got, want.is_empty()) {
        (Err(_), true) => "same: both fail".into(),
        (Ok(s), true) if s.is_null() => format!("same: null{says_differ}"),
        (Err(e), false) => format!("ERR {e}"),
        (Ok(_), true) => format!("OCCT fails, port does not{says_differ}"),
        (Ok(s), false) if without_checked(&occt_shapediff::brep_write::write(&s)) == without_checked(want) => format!("same{says_differ}"),
        (Ok(s), false) => match read_text(want) {
            Err(e) => format!("INPUT {e}"),
            Ok(w) => {
                let r = compare(&w, &s, &Options::default());
                let word = match r.verdict {
                    Verdict::Identical => "same",
                    Verdict::Equivalent => "close",
                    Verdict::Different => "DIFF",
                };
                let first = r.first(1).first().map(|d| d.line()).unwrap_or_default();
                if r.verdict == Verdict::Identical { format!("{word}{says_differ}") } else { format!("{word} {first}{says_differ}") }
            }
        },
    }
}

/// A B-rep text without the flag Checked, which stands third in the seven flags of a shape.
fn without_checked(t: &str) -> Vec<String> {
    let is_flags = |l: &str| l.len() == 7 && l.bytes().all(|c| c == b'0' || c == b'1');
    t.lines().map(|l| if is_flags(l.trim()) { format!("{}{}", &l.trim()[..2], &l.trim()[3..]) } else { l.trim_end().to_string() }).collect()
}

/// The first words that differ, with what stands before them.
fn first_difference(want: &str, got: &str) -> String {
    let split = |s: &str| s.replace('\n', " / ").split([' ', ',']).map(String::from).collect::<Vec<_>>();
    let (a, b) = (split(want), split(got));
    let i = a.iter().zip(&b).position(|(x, y)| x != y).unwrap_or(a.len().min(b.len()));
    let from = i.saturating_sub(12);
    let show = |v: &[String]| v[i.min(v.len())..(i + 6).min(v.len())].join(" ");
    let n = a.iter().zip(&b).filter(|(x, y)| x != y).count();
    format!("({n} words) after [{}] occt[{}] port[{}]", a[from..i].join(" "), show(&a), show(&b))
}
