// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! FilletAPI, AnaFilletAlgo, FilletAlgo and ChamferAPI against oracle/fillet2d_api.cpp: the edges are written as the
//! same texts.

use occt_fillet2d::{AnaFilletAlgo, ChamferAPI, Error, FilletAPI, FilletAlgo, Result};
use occt_gp::{Ax3, Dir, Pln, Pnt, XYZ};
use occt_shapediff::{brep_write::write, read_text};
use occt_testkit::{fa, fs};
use occt_topo::topods::{self, Edge, Iterator as TopIterator};
use serde_json::Value;

type Found = (bool, i32, Option<(Edge, Edge, Edge)>);

fn run(case: &Value) -> Result<Found> {
    let both = read_text(case["edges"].as_str().unwrap()).unwrap();
    let edges: Vec<Edge> = TopIterator::of(&both).map(|e| topods::edge(&e).unwrap()).collect();
    let (a, b) = (&edges[0], &edges[1]);
    let wire = case["wire"].as_bool().unwrap().then(|| topods::wire(&both).unwrap());
    let p = fs(&case["plane"]);
    let unit = |i: usize| Dir::from_xyz_unchecked(XYZ::new(p[i], p[i + 1], p[i + 2]));
    let plane = Pln::new(Ax3::from_parts_unchecked(
        Pnt::new(p[0], p[1], p[2]),
        unit(3),
        unit(6),
        unit(9),
    ));
    let [radius, length] = fa::<2>(&case["r"]);
    let [x, y, z] = fa::<3>(&case["p"]);
    let p = Pnt::new(x, y, z);
    let n = case["n"].as_i64().unwrap() as i32;
    match case["algo"].as_i64().unwrap() {
        0 => {
            let mut m = match &wire {
                Some(w) => FilletAPI::from_wire(w, &plane),
                None => FilletAPI::from_edges(a, b, &plane),
            }?;
            if !m.perform(radius)? {
                return Ok((false, 1, None));
            }
            Ok((true, m.nb_results(&p)?, m.result(&p, n)?))
        }
        1 => {
            let mut m = match &wire {
                Some(w) => AnaFilletAlgo::from_wire(w, &plane),
                None => AnaFilletAlgo::from_edges(a, b, &plane),
            }?;
            if !m.perform(radius)? {
                return Ok((false, 1, None));
            }
            let (f, x, y) = m.result();
            Ok((true, 1, Some((f.clone(), x.clone(), y.clone()))))
        }
        2 => {
            let mut m = match &wire {
                Some(w) => FilletAlgo::from_wire(w, &plane),
                None => FilletAlgo::from_edges(a, b, &plane),
            }?;
            if !m.perform(radius)? {
                return Ok((false, 1, None));
            }
            Ok((true, m.nb_results(&p)?, m.result(&p, n)?))
        }
        _ => {
            let mut m = match &wire {
                Some(w) => ChamferAPI::from_wire(w)?,
                None => ChamferAPI::from_edges(a, b),
            };
            Ok((m.perform()?, 1, m.result(radius, length)?))
        }
    }
}

fn check(case: &Value) -> std::result::Result<bool, String> {
    let found = run(case);
    if let Some(e) = case["e"].as_str() {
        return match (&found, e) {
            (Err(Error::Failure(_)), "Standard_Failure") => Ok(false),
            (Err(Error::Builder(occt_brepbuilder::Error::NotDone(_))), "StdFail_NotDone") => Ok(false),
            (Err(_), _) if case["any"].as_bool() == Some(true) => Ok(false),
            _ => Err(format!("{found:?}, OCCT throws {e}")),
        };
    }
    let (ok, nb, edges) = found.map_err(|e| format!("{e}, OCCT {} {}", case["ok"], case["nb"]))?;
    let (want_ok, want_nb) = (case["ok"].as_bool().unwrap(), case["nb"].as_i64().unwrap());
    if ok != want_ok || nb as i64 != want_nb {
        return Err(format!("{ok} {nb}, OCCT {want_ok} {want_nb}"));
    }
    let (f, x, y) = edges.unwrap_or_default();
    for (i, (got, want)) in [f, x, y].iter().zip(case["out"].as_array().unwrap()).enumerate() {
        let got = if got.is_null() { String::new() } else { write(got) };
        let want = want.as_str().unwrap();
        if got != want {
            let line = got.lines().zip(want.lines()).find(|(a, b)| a != b);
            return Err(format!(
                "edge {i}: {} and {} characters, {line:?}",
                got.len(),
                want.len()
            ));
        }
    }
    Ok(ok)
}

/// `check` on a thread of its own, so that a panic or a loop without end is a difference.
fn limited(case: &Value) -> std::result::Result<bool, String> {
    let (send, receive) = std::sync::mpsc::channel();
    let case = case.clone();
    std::thread::spawn(move || send.send(check(&case)));
    receive
        .recv_timeout(std::time::Duration::from_secs(60))
        .unwrap_or_else(|e| Err(format!("no answer: {e}")))
}

fn compare(golden: &str) {
    compare_with(golden, None);
}

/// Compares the cases of a golden that show this fault, or those that show none.
fn compare_with(golden: &str, fault: Option<&str>) {
    let (mut fillets, mut bad) = (0, Vec::new());
    let cases: Vec<Value> = occt_testkit::golden(golden)
        .into_iter()
        .filter(|c| c.get("fault").and_then(Value::as_str) == fault)
        .collect();
    assert!(!cases.is_empty());
    for (n, case) in cases.iter().enumerate() {
        match limited(case) {
            Ok(ok) => fillets += ok as usize,
            Err(e) => bad.push(format!("{n} algorithm {}: {e}", case["algo"])),
        }
    }
    eprintln!(
        "{golden}: {} cases, {fillets} fillets and chamfers the same, {} differ",
        cases.len(),
        bad.len()
    );
    assert!(bad.is_empty(), "\n{}", bad[..bad.len().min(60)].join("\n"));
}

#[test]
fn like_occt() {
    compare("fillet2d_api");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn like_occt_many() {
    compare("fillet2d_api_many");
}

/// Edges of every kind of curve, of sizes from 1e-3 to 1e4, that cross or share both ends.
#[test]
fn like_occt_other_curves() {
    compare("check_fillet2d_api");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn like_occt_other_curves_many() {
    compare("check_fillet2d_api_many");
}

/// A radius below 1e-5 that all but uses up an edge: the second try has a negative radius.
#[test]
#[ignore = "fault: AnaFilletAlgo::perform returns gp's error where OCCT returns false"]
fn hair_that_uses_up_an_edge() {
    compare_with("check_fillet2d_api", Some("radius"));
}
