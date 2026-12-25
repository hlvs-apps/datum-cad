// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! heal_run <operation> <folder of the answers> <in.brep> ...: runs an operation of `tests/ops` on each body and
//! says where it differs from what `oracle/bin/heal_ops` wrote into the folder. With SAVE=<folder> it writes what it got.

#[allow(dead_code, reason = "the tests take more of it")]
#[path = "../tests/ops/mod.rs"]
mod ops;

use occt_shapediff::read_text;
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
                let _ = std::fs::write(format!("{to}/{name}.brep"), occt_topo::brep_tools::write(s));
            }
            ops::judge(&want, &says, said.trim(), &r)
        }
    }
}
