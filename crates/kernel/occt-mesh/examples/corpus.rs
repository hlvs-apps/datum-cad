// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What oracle/mesh_corpus.cpp does, by the port:
//!
//!   corpus dump <preset> <file.brep>          the mesh of the shape as text
//!   corpus time <preset> <file.brep> ...      seconds for each, best of 3
//!   corpus check <answers.json> <folder>      compares the files in the folder with the output of `mesh_corpus list`

#[path = "../tests/common/mod.rs"]
mod common;

use occt_topo::Shape;

fn read(file: &str) -> Shape {
    let text = std::fs::read_to_string(file).unwrap_or_else(|e| panic!("{file}: {e}"));
    occt_topo::brep_tools::read(&text).unwrap_or_else(|e| panic!("{file}: {e}")).shape
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    occt_mesh::range_splitter::TORUS_GRID_OF_OCCT.store(true, std::sync::atomic::Ordering::Relaxed);
    let preset = |s: &str| s.chars().next().expect("a preset");
    match a[0].as_str() {
        "dump" => {
            let s = read(&a[2]);
            println!("status {}", common::mesh(&s, preset(&a[1])));
            for (i, f) in common::faces(&s).enumerate() {
                print!("face {i}\n{}", common::face(&f).0);
            }
            for e in common::free_edges(&s) {
                print!("free\n{}", common::free_edge(&e));
            }
        }
        "time" => {
            for file in &a[2..] {
                let best = (0..3)
                    .map(|_| {
                        let s = read(file);
                        let t = std::time::Instant::now();
                        common::mesh(&s, preset(&a[1]));
                        t.elapsed().as_secs_f64()
                    })
                    .fold(f64::MAX, f64::min);
                let stem = std::path::Path::new(file).file_stem().unwrap().to_string_lossy();
                println!("{stem} {best:.6}");
            }
        }
        "check" => {
            let answers: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
            let cases = answers["cases"].as_array().unwrap();
            let (mut good, mut all, mut good_cases) = (0, 0, 0);
            for c in cases {
                let s = read(&format!("{}/{}.brep", a[2], c["file"].as_str().unwrap()));
                let (bad, n) = common::compare(c, &s);
                all += c["parts"].as_array().unwrap().len();
                good += n;
                good_cases += bad.is_empty() as usize;
                bad.iter().for_each(|b| println!("{b}"));
            }
            println!("{good} of {all} parts, {good_cases} of {} cases", cases.len());
        }
        other => panic!("no such command: {other}"),
    }
}
