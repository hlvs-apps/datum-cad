// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the pave filler knows at its end, and what the boolean makes of it, against OCCT, number by number:
//! goldens/bop_pairs.json (oracle/bop_pairs.cpp). `occt-probe ds` says it for the port.
//!
//! Three things are not compared to the last bit, because the kernel departs from OCCT there on purpose
//! (DEPARTURES.md) or cannot answer yet: the boxes of faces, area and volume (to one part in a hundred), and whether the
//! result is valid where `occt-check` says that it does not know.

use occt_testkit::golden;
use std::path::Path;
use std::process::Command;

/// The line without what is not compared, cut into words; brackets stand alone.
fn words(line: &str) -> Vec<String> {
    let mut line = line.to_string();
    let is_face = line.starts_with("shape ") && line.split(' ').nth(2) == Some("4");
    if let (true, Some(from), Some(to)) = (is_face, line.find(" box "), line.find(" of[")) {
        line.replace_range(from..to, "");
    }
    for bracket in ["(", ")", "[", "]", "{", "}"] {
        line = line.replace(bracket, &format!(" {bracket} "));
    }
    line.split_whitespace().map(str::to_string).collect()
}

/// Whether two lines say the same: the same words, and the same numbers however they are written.
fn is_same(port: &str, occt: &str) -> bool {
    let (a, b) = (words(port), words(occt));
    let roughly = matches!(b.first().map(String::as_str), Some("area" | "volume"));
    if b.first().is_some_and(|w| w == "valid") {
        return a == b || a.get(1).is_some_and(|w| w == "unknown");
    }
    a.len() == b.len()
        && a.iter().zip(&b).all(|(x, y)| match (x.parse::<f64>(), y.parse::<f64>()) {
            (Ok(u), Ok(v)) => u == v || (roughly && (u - v).abs() <= 1e-2 * v.abs().max(1.)),
            _ => x == y,
        })
}

/// The first line that differs, if there is one.
fn first_difference(port: &str, occt: &str) -> Option<String> {
    let mut mine = port.lines().filter(|l| !l.starts_with("version") && !l.starts_with("seconds") && !l.starts_with("end ") && !l.starts_with("exact "));
    let mut theirs = occt.lines();
    for n in 1.. {
        match (mine.next(), theirs.next()) {
            (None, None) => return None,
            (Some(a), Some(b)) if is_same(a, b) => {}
            (a, b) => return Some(format!("line {n}\n  port {}\n  occt {}", a.unwrap_or("ends"), b.unwrap_or("ends"))),
        }
    }
    None
}

fn compare(name: &str) {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::create_dir_all(&folder).unwrap();
    let (mut runs, mut bad) = (0, Vec::new());
    for case in golden(name) {
        let files = ["a", "b"].map(|k| {
            let file = folder.join(format!("{}-{k}.brep", case["name"].as_str().unwrap()));
            std::fs::write(&file, case[k].as_str().unwrap()).unwrap();
            file
        });
        for (operation, occt) in case["runs"].as_object().unwrap() {
            let out = Command::new(env!("CARGO_BIN_EXE_occt-probe"))
                .args(["ds", operation.as_str()])
                .args(&files)
                .arg("last")
                .output()
                .unwrap();
            runs += 1;
            if let Some(d) = first_difference(&String::from_utf8_lossy(&out.stdout), occt.as_str().unwrap()) {
                bad.push(format!("{} {operation}: {d}", case["name"]));
            }
        }
    }
    eprintln!("{name}: {runs} booleans, {} differ", bad.len());
    assert!(runs > 0 && bad.is_empty(), "{} of {runs} differ:\n{}", bad.len(), bad.join("\n"));
}

#[test]
fn bop_pairs() {
    compare("bop_pairs");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn bop_pairs_many() {
    compare("bop_pairs_many");
}
