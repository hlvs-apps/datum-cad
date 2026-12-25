// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Calls of single functions of the 3D offset against OCCT (`oracle/offset3d_calls.hxx`): each function with the same
//! arguments. The arguments as they are afterwards and the results have to be the same text.

use std::collections::BTreeMap;

use occt_offset::Result;
use occt_testkit::{fs, golden};
use occt_topo::topods::Iterator as TIterator;
use occt_topo::Shape;
use serde_json::Value;

use crate::offset3d::{compound, dump, read, text};

pub fn ints(v: &Value) -> Vec<i64> {
    fs(v).iter().map(|x| *x as i64).collect()
}

pub fn flag(b: bool) -> f64 {
    b as i32 as f64
}

/// Calls a function of the port by its name: the shapes to compare, and numbers.
pub type Call = fn(&str, &[Shape], &[f64], &[i64]) -> Result<(Vec<Shape>, Vec<f64>)>;

/// `OCCT_CASE` picks one case by its number, or all of one function.
pub fn run(name: &str, call: Call) {
    run_but(name, call, &[]);
}

/// As `run`. The cases of the names `known` may differ, and are only counted.
pub fn run_but(name: &str, call: Call, known: &[&str]) {
    let only = std::env::var("OCCT_CASE").ok();
    let mut count: BTreeMap<String, [usize; 2]> = BTreeMap::new();
    let mut fails = Vec::new();
    for (k, c) in golden(name).iter().enumerate() {
        let q = c["q"].as_str().unwrap();
        if only.as_ref().is_some_and(|o| o.parse() != Ok(k) && o != q) {
            continue;
        }
        let args: Vec<Shape> = TIterator::of(&read(&c["in"])).collect();
        let r = std::panic::catch_unwind(|| call(q, &args, &fs(&c["a"]), &ints(&c["i"])))
            .unwrap_or(Err(occt_offset::Error::NotDone("panic")));
        let (port, v) = match &r {
            Ok((s, v)) => (text(&compound(s)), v.clone()),
            Err(_) => ("x".to_string(), vec![]),
        };
        let occt = c["out"].as_str().unwrap();
        let n = count.entry(q.to_string()).or_default();
        n[1] += 1;
        // Where OCCT throws, the port has an error too, but not one that says that something is missing.
        let missing = r.as_ref().is_err_and(|e| ["NotImplemented", "panic"].iter().any(|x| format!("{e:?}").contains(x)));
        if port == occt && v == fs(&c["v"]) && !missing {
            n[0] += 1;
            continue;
        }
        let why = match r {
            Err(e) if occt == "x" => format!("{e} where OCCT throws"),
            Err(e) => format!("{e}"),
            Ok(_) if occt == "x" => "OCCT throws".to_string(),
            Ok(_) if port == occt => format!("{v:?} instead of {}", c["v"]),
            Ok(_) => {
                let r = occt_shapediff::compare_texts(occt, &port, &occt_shapediff::Options::default()).unwrap();
                let d: Vec<String> = r.first(2).iter().chain(r.largest(1).iter()).map(|d| d.line()).collect();
                format!("{:?} {d:?}", r.verdict)
            }
        };
        dump(&format!("{name}_{k}"), &port, occt);
        if known.contains(&c["name"].as_str().unwrap()) && only.is_none() {
            continue;
        }
        fails.push(format!("case {k} {q} {} {}: {why}", c["name"], c["i"]));
    }
    for (q, [same, all]) in &count {
        println!("{q}: {same} of {all} agree");
    }
    for f in fails.iter().take(600) {
        println!("  {}", f.chars().take(900).collect::<String>());
    }
    assert!(fails.is_empty(), "{} differ", fails.len());
}
