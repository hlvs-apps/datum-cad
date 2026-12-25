// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `gchk_many <answers of oracle gchk_bool> ...`: runs every boolean in a thread of its own and prints a line for each
//! that differs from OCCT, with the kind of the difference, and a summary. A panic or a boolean that does not end does
//! not stop the others.
#[path = "../tests/boolean_answers/mod.rs"]
mod boolean_answers;
use boolean_answers::{occt, port, same_body};
use occt_gp::Pnt;
use occt_topo::Shape;
use std::sync::mpsc::{channel, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

fn main() {
    occt_parallel::set_threads(1);
    let limit = std::env::var("LIMIT").ok().and_then(|x| x.parse().ok()).unwrap_or(120.0);
    let said: Arc<Mutex<String>> = Arc::default();
    let s = said.clone();
    std::panic::set_hook(Box::new(move |i| *s.lock().unwrap() = i.to_string().replace('\n', " ")));
    let mut n = std::collections::BTreeMap::<String, usize>::new();
    let (mut all, mut all_occt) = (0.0, 0.0);
    for file in std::env::args().skip(1) {
        let v: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&file).unwrap()).unwrap();
        for c in v["cases"].as_array().unwrap() {
            let breps: Vec<String> = c["brep"].as_array().unwrap().iter().map(|x| x.as_str().unwrap().into()).collect();
            let points: Vec<(Pnt, bool, bool)> = c["pts"].as_str().unwrap().lines().map(|l| {
                let x: Vec<f64> = l.split_whitespace().map(|x| x.parse().unwrap()).collect();
                (Pnt::new(x[0], x[1], x[2]), x[3] != 0.0, x[4] != 0.0)
            }).collect();
            let text = c["occt"].as_str().unwrap().to_string();
            let mut lines = text.lines();
            let head: Vec<String> = lines.next().unwrap().split(' ').map(Into::into).collect();
            for l in lines {
                let op = l.split(' ').next().unwrap().to_string();
                let at = format!("{} {} {op}", c["name"].as_str().unwrap(), head[1]);
                let theirs = occt(l);
                let (tx, rx) = channel();
                let (b, p, h, o) = (breps.clone(), points.clone(), head.clone(), op.clone());
                let start = Instant::now();
                std::thread::Builder::new().stack_size(256 << 20).spawn(move || {
                    let all: Vec<Shape> = b.iter().map(|t| occt_topo::brep_tools::read(t).unwrap().shape).collect();
                    let r = port(&o, &all, h[5].parse().unwrap(), &h[7], &p);
                    let _ = tx.send(r);
                }).unwrap();
                let ours = rx.recv_timeout(Duration::from_secs_f64(limit));
                let seconds = start.elapsed().as_secs_f64();
                let of = |s: &Option<boolean_answers::Said>| s.as_ref().map_or(0.0, |s| s.seconds);
                let (cpu, occt_cpu) = (ours.as_ref().map_or(0.0, of), of(&theirs));
                let (kind, more) = match (&ours, &theirs) {
                    (Err(RecvTimeoutError::Timeout), _) => ("HANG", l.chars().take(200).collect()),
                    (Err(_), _) => ("PANIC", format!("{} | {}", said.lock().unwrap(), l.chars().take(120).collect::<String>())),
                    (Ok(None), None) => ("both-refuse", String::new()),
                    (Ok(None), Some(t)) => ("REFUSED", format!("occt wrong {} valid {:?}", t.wrong, t.valid)),
                    (Ok(Some(o)), None) => ("only-port", format!("wrong {} valid {:?} {} | {l}", o.wrong, o.valid, o.counts.join(" "))),
                    (Ok(Some(o)), Some(t)) => {
                        let text = same_body(o, t).unwrap_or_default().replace('\n', " |");
                        if o.wrong > t.wrong { ("WRONG", text) }
                        else if o.wrong < t.wrong { ("better", text) }
                        else if o.valid != Some(true) && t.valid == Some(true) { ("INVALID", text) }
                        else if o.valid == Some(true) && t.valid != Some(true) { ("validnow", text) }
                        else if !text.is_empty() { ("DIFF", text) }
                        else if o.history != t.history { ("HISTORY", format!("{} | {}", o.history, t.history)) }
                        else if o.wrong > 0 { ("both-wrong", format!("{} points", o.wrong)) }
                        else { ("same", String::new()) }
                    }
                };
                *n.entry(kind.into()).or_default() += 1;
                all += cpu;
                all_occt += occt_cpu;
                let slow = cpu > 1.0 && cpu > 5.0 * occt_cpu;
                if kind != "same" || slow {
                    println!("{kind}{}\t{at}\t{seconds:.1}s, cpu {cpu:.2} s, occt {occt_cpu:.2} s\t{}", if slow { " SLOW" } else { "" }, more.chars().take(900).collect::<String>());
                }
            }
        }
    }
    println!("SUM {n:?} processor time {all:.1} s, OCCT {all_occt:.1} s");
    std::process::exit(0);
}
