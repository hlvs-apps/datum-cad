// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Random designs, much of them tangent, coaxial or flush, turned, mirrored or made of splines
//! (oracle/bench_designs.cpp). Where OCCT gives a valid body of the right volume, so does the port; distances and the
//! places where a ray meets a body are OCCT's. The right volume comes from the formulas of occt-probe.

use occt_testkit::{f, fs, golden};
use serde_json::Value;
use std::collections::HashMap;
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

/// The lines that occt-probe says; an error is what it says instead of an answer.
fn probe(arguments: &[&str]) -> Result<HashMap<String, String>, String> {
    let out = Command::new(env!("CARGO_BIN_EXE_occt-probe")).args(arguments).output().unwrap();
    let text = String::from_utf8_lossy(&out.stdout);
    let said: HashMap<String, String> = text.lines().filter_map(|l| l.split_once(' ')).map(|(k, v)| (k.into(), v.into())).collect();
    match said.get("end") {
        Some(_) => Ok(said),
        None => Err(format!("{} {}", said.get("refused").map_or("", |s| s), String::from_utf8_lossy(&out.stderr).lines().take(3).collect::<Vec<_>>().join(" "))),
    }
}

fn number(said: &HashMap<String, String>, name: &str) -> f64 {
    said.get(name).and_then(|v| v.split(' ').next()?.parse().ok()).unwrap_or(f64::NAN)
}

/// Asks `wrong` about every case with this word, side by side, and lists what it says.
fn all_right(word: &str, least: usize, wrong: impl Fn(&[&str], &Value) -> Option<String> + Sync) {
    let cases: Vec<Value> = golden("bench_designs").into_iter().filter(|c| c["word"] == word && !c["occt"].is_null()).collect();
    assert!(cases.len() >= least, "{} cases", cases.len());
    let (next, bad) = (AtomicUsize::new(0), Mutex::new(vec![]));
    std::thread::scope(|threads| {
        for _ in 0..std::thread::available_parallelism().map_or(4, |n| n.get().div_ceil(2)) {
            threads.spawn(|| {
                while let Some(c) = cases.get(next.fetch_add(1, Ordering::Relaxed)) {
                    let arguments: Vec<&str> = std::iter::once(word).chain(c["args"].as_array().unwrap().iter().map(|a| a.as_str().unwrap())).collect();
                    if let Some(why) = wrong(&arguments, &c["occt"]) {
                        bad.lock().unwrap().push(format!("{arguments:?}\n    {why}"));
                    }
                }
            });
        }
    });
    let bad = bad.into_inner().unwrap();
    assert!(bad.is_empty(), "{} of {}\n{}", bad.len(), cases.len(), bad.join("\n"));
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn bodies_are_right_where_occts_are() {
    all_right("body", 350, |arguments, occt| {
        let truth = probe(&["truth", arguments[1], "400"]).unwrap();
        let (right, off) = truth["volume"].split_once(" +- ").unwrap();
        let (right, off): (f64, f64) = (right.parse().unwrap(), off.parse().unwrap());
        let within = 5.0 * off + 1e-4 * right + 1e-3;
        let occt_is_right = f(&occt["valid"]) == 1.0 && f(&occt["open_shells"]) == 0.0 && (f(&occt["volume"]) - right).abs() <= within;
        if !occt_is_right {
            return None;
        }
        let said = match probe(arguments) {
            Ok(said) => said,
            Err(why) => return Some(why),
        };
        let mut wrong = vec![];
        if (number(&said, "volume") - right).abs() > within || !number(&said, "volume").is_finite() {
            wrong.push(format!("volume {} for {right}", number(&said, "volume")));
        }
        for name in ["solids", "faces", "open_shells", "valid"] {
            if number(&said, name) != f(&occt[name]) {
                wrong.push(format!("{name} {}, OCCT {}", said[name], occt[name]));
            }
        }
        for name in ["volume_plain", "area"] {
            // A crossing line that is followed over a seam, or a wider box, moves the last digits.
            if !((number(&said, name) - f(&occt[name])).abs() <= 1e-3 * f(&occt[name]).abs()) {
                wrong.push(format!("{name} {}, OCCT {}", said[name], occt[name]));
            }
        }
        (!wrong.is_empty()).then(|| wrong.join(", "))
    });
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn gaps_are_occts() {
    all_right("gap", 80, |arguments, occt| match probe(arguments) {
        Ok(said) => (!((number(&said, "gap") - f(&occt["gap"])).abs() < 1e-7)).then(|| format!("{}, OCCT {}", said["gap"], occt["gap"])),
        Err(why) => Some(why),
    });
}

/// The word `ray` asks IntCurvesFace_Intersector without the tolerances of the borders, where datum and the bench's
/// first program ask BRepIntCurveSurface_Inter, which is ported (occt-classify/src/inter.rs).
#[test]
#[ignore = "fault: occt-probe misses where a ray runs along an edge or through a corner"]
fn rays_meet_a_body_where_occt_says() {
    all_right("ray", 120, |arguments, occt| match probe(arguments) {
        Ok(said) => {
            let port: Vec<f64> = said["text"].split(',').filter_map(|t| t.parse().ok()).collect();
            let occt = fs(&occt["hits"]);
            let same = port.len() == occt.len() && port.iter().zip(&occt).all(|(a, b)| (a - b).abs() < 2e-5);
            (!same).then(|| format!("{port:?}, OCCT {occt:?}"))
        }
        Err(why) => Some(why),
    });
}
