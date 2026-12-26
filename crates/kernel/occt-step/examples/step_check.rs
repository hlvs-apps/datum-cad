// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The same as `oracle/step_check.cpp back`, for files that it has worked on:
//! `step_check back FILE.brep ...`: FILE.rust.stp is what the writer makes of the shape, FILE.rust.brep what the reader makes
//! of FILE.occt.stp, and FILE.own.brep what it makes of FILE.rust.stp if that is another file.
//! `step_check read FILE.stp ...`: FILE.rust.brep.
//! `step_check named X.all.brep ...`: whether datum's functions write X.plain.stp and X.named.stp, which its shim has written
//! of this assembly of three members, the third with three of its own.
//! `step_check storm SEED N FILE.stp ...`: reads N damaged copies of each file and tells of panics and of those that take long.

use std::panic::{catch_unwind, AssertUnwindSafe};
use std::time::Instant;

use occt_step::destep::{Parameters, StepModelType};
use occt_step::for_datum;
use occt_step::step_control::{Reader, ReturnStatus, Writer};
use occt_topo::brep_tools::{read as read_brep, write_with};

type Outcome<T> = Result<T, Box<dyn std::error::Error>>;

fn write(file: &str) -> Outcome<Vec<u8>> {
    let shape = read_brep(&std::fs::read_to_string(file)?).map_err(|e| format!("{e:?}"))?.shape;
    let mut writer = Writer { time_stamp: "1970-01-01T00:00:00".into(), ..Writer::default() };
    let status = writer.transfer(&shape, StepModelType::AsIs, &Parameters::from_static())?;
    if status != ReturnStatus::Done {
        return Err(format!("not-written {status:?}").into());
    }
    Ok(writer.write_text()?.0)
}

fn read(text: Vec<u8>, name: &str) -> Outcome<(usize, Option<String>)> {
    let mut reader = Reader::default();
    reader.read(name, text, Parameters::from_static())?;
    let nb = reader.transfer_roots()?;
    let shape = reader.one_shape()?;
    Ok((nb, (!shape.is_null()).then(|| write_with(&shape, false, false))))
}

/// Says what became of a step, and gives what came of it.
fn step<T>(what: &str, work: impl FnOnce() -> Outcome<T>) -> Option<T> {
    let start = Instant::now();
    let done = catch_unwind(AssertUnwindSafe(work));
    let seconds = start.elapsed().as_secs_f64();
    match done {
        Ok(Ok(t)) => {
            print!(" | {what} ok {seconds:.2}");
            Some(t)
        }
        Ok(Err(e)) => {
            print!(" | {what} error {seconds:.2} {}", e.to_string().replace('\n', " "));
            None
        }
        Err(_) => {
            print!(" | {what} PANIC {seconds:.2}");
            None
        }
    }
}

fn read_into(text: Vec<u8>, name: &str, out: &str, what: &str) -> Outcome<()> {
    if let Some((nb, brep)) = step(what, || read(text, name)) {
        print!(" roots {nb}{}", if brep.is_none() { " null" } else { "" });
        if let Some(brep) = brep {
            std::fs::write(out, brep)?;
        }
    }
    Ok(())
}

/// Says how the text differs from that of the shim.
fn compare(what: &str, file: &str, ours: Outcome<Vec<u8>>) {
    let theirs = std::fs::read(file).ok();
    let done = match (&ours, &theirs) {
        (Ok(a), Some(b)) if a == b => "same".into(),
        (Ok(_), Some(_)) => "DIFFERS".into(),
        (Ok(_), None) => "ONLY-OURS".into(),
        (Err(e), Some(_)) => format!("ONLY-THEIRS {e}"),
        (Err(e), None) => format!("none {e}"),
    };
    if let (Ok(a), false) = (ours, done == "same") {
        let _ = std::fs::write(format!("{file}.rust"), a);
    }
    print!(" | {what} {done}");
}

fn named(file: &str) -> Outcome<()> {
    let shape = read_brep(&std::fs::read_to_string(file)?).map_err(|e| format!("{e:?}"))?.shape;
    let stem = file.trim_end_matches(".all.brep");
    let base = |f: &str| f.rsplit('/').next().unwrap_or(f).to_owned();
    let (plain, tree) = (format!("{stem}.plain.stp"), format!("{stem}.named.stp"));
    let start = Instant::now();
    compare("plain", &plain, for_datum::write_step(&shape, &base(&plain)).map_err(Into::into));
    let names: Vec<String> = "machine\nbolt 1\nbolt 2\ngroup\nM6\tplate 1\nKopf \u{e4} 3\nM6\tplate 2".lines().map(Into::into).collect();
    compare("named", &tree, for_datum::write_step_named(&shape, &[3, 0, 0, 3, 0, 0, 0], &names, &base(&tree)).map_err(Into::into));
    print!(" {:.2}", start.elapsed().as_secs_f64());
    Ok(())
}

/// Bytes changed, taken out or put in, and parts of the text that change places.
fn damaged(text: &[u8], next: &mut impl FnMut(usize) -> usize) -> Vec<u8> {
    let mut t = text.to_vec();
    for _ in 0..1 + next(4) {
        let at = next(t.len());
        let end = (at + 1 + next(40)).min(t.len());
        match next(8) {
            0 => {
                let some = b"(),;#$*'.-+E0123456789=!&@ \\\"\n\0\xff";
                t[at] = some[next(some.len())];
            }
            1 => drop(t.drain(at..end)),
            2 => {
                let part = t[at..end].to_vec();
                let to = next(t.len());
                t.splice(to..to, part);
            }
            3 => t.truncate(at.max(200)),
            4 => {
                let part = b"0123456789"[next(10)];
                if let Some(d) = t[at..].iter().position(u8::is_ascii_digit) {
                    t[at + d] = part;
                }
            }
            5 | 6 => {
                // A reference to something else.
                let hash = |t: &[u8], from: usize| t[from..].iter().position(|&b| b == b'#').map(|p| p + from);
                let to = next(t.len());
                if let (Some(a), Some(b)) = (hash(&t, at), hash(&t, to)) {
                    let len = |t: &[u8], p: usize| 1 + t[p + 1..].iter().take_while(|b| b.is_ascii_digit()).count();
                    let part = t[b..b + len(&t, b)].to_vec();
                    let old = len(&t, a);
                    t.splice(a..a + old, part);
                }
            }
            _ => {
                let word: &[u8] = [&b"1.E400"[..], b"0.", b"-1.", b"1.E-300", b"1.E300", b"$", b"*", b"()", b"2147483648", b"-1", b"''"][next(11)];
                if let Some(d) = t[at..].iter().position(|&b| b == b',' || b == b'(') {
                    let from = at + d + 1;
                    let to = t[from..].iter().position(|&b| b == b',' || b == b')').map_or(from, |p| from + p);
                    t.splice(from..to, word.iter().copied());
                }
            }
        }
    }
    t
}

fn storm(seed: u64, nb: usize, files: &[String]) -> Outcome<()> {
    std::panic::set_hook(Box::new(|_| ()));
    for file in files {
        let text = std::fs::read(file)?;
        for i in 0..nb {
            let mut state = (seed << 32 | i as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
            let mut next = |n: usize| {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                (state >> 11) as usize % n
            };
            let t = damaged(&text, &mut next);
            let (done, wait) = std::sync::mpsc::channel();
            let copy = t.clone();
            let start = Instant::now();
            std::thread::Builder::new().stack_size(8 << 20).spawn(move || {
                let _ = done.send(catch_unwind(|| drop(read(copy, "storm"))).is_err());
            })?;
            let is_bad = match wait.recv_timeout(std::time::Duration::from_secs(60)) {
                Ok(false) if start.elapsed().as_secs() < 10 => continue,
                Ok(false) => "slow",
                Ok(true) => "PANIC",
                Err(_) => "HANG",
            };
            let out = format!("{}/storm_{seed}_{i}_{}", std::env::temp_dir().display(), file.rsplit('/').next().unwrap_or(file));
            std::fs::write(&out, t)?;
            println!("{is_bad} {out}");
        }
    }
    Ok(())
}

fn main() -> Outcome<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args[0] == "storm" {
        return storm(args[1].parse()?, args[2].parse()?, &args[3..]);
    }
    for file in &args[1..] {
        print!("{file}");
        let stem = file.rsplit_once('.').map_or(&**file, |s| s.0);
        if args[0] == "named" {
            if catch_unwind(AssertUnwindSafe(|| named(file))).is_err() {
                print!(" | PANIC");
            }
        } else if args[0] == "read" {
            read_into(std::fs::read(file)?, file, &format!("{stem}.rust.brep"), "read")?;
        } else {
            let (theirs, ours) = (format!("{stem}.occt.stp"), format!("{stem}.rust.stp"));
            let there = std::fs::read(&theirs).ok();
            let own = step("write", || write(file));
            if let Some(own) = &own {
                std::fs::write(&ours, own)?;
            }
            if let Some(there) = &there {
                read_into(there.clone(), &theirs, &format!("{stem}.rust.brep"), "read")?;
            }
            if let Some(own) = own.filter(|own| Some(own) != there.as_ref()) {
                read_into(own, &theirs, &format!("{stem}.own.brep"), "own")?;
            }
        }
        println!();
    }
    Ok(())
}
