// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_MakeOffset` against OCCT (`oracle/offset3d_make.cpp`). `OFFSET_ONLY` names a part of the body's name, `^name$` one
//! body; `OFFSET_RUN` the place of one run in its list; `OFFSET_GOLDEN` other answers for `bodies_as_occt`.

mod offset3d;

use occt_brepadaptor::BRepAdaptorSurface;
use occt_offset::{JoinType, MakeOffset, OffsetMode, Result};
use occt_testkit::golden;
use occt_topo::{topods, Explorer, Shape, ShapeEnum};
use offset3d::{dump, map, read, text, Index, Tally};
use serde_json::{json, Value};

fn measure(s: &Shape) -> Vec<f64> {
    use ShapeEnum::{Edge, Face, Shell, Solid, Vertex};
    let mut o: Vec<f64> = [Solid, Shell, Face, Edge, Vertex].iter().map(|&t| map(s, t).extent() as f64).collect();
    o.push(Explorer::find(s, Shell).filter(|x| x.closed()).count() as f64);
    let valid = occt_check::Analyzer::new(s, true).and_then(|a| a.is_valid_shape()).unwrap();
    o.push(f64::from(u8::from(valid)));
    o.push(occt_gprop::volume_properties(s, false, false).map_or(f64::NAN, |p| p.mass()));
    o.push(occt_gprop::surface_properties(s, false).map_or(f64::NAN, |p| p.mass()));
    let mut fs: Vec<[f64; 5]> = Explorer::find(s, Face)
        .map(|f| {
            let ty = BRepAdaptorSurface::new(&topods::face(&f).unwrap(), false).unwrap().get_type();
            occt_gprop::surface_properties(&f, false).map_or([f64::NAN; 5], |p| {
                let c = p.centre_of_mass();
                [f64::from(ty as i32), p.mass(), c.x(), c.y(), c.z()]
            })
        })
        .collect();
    fs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    o.extend(fs.concat());
    o
}

fn near(x: f64, y: f64) -> bool {
    (x - y).abs() <= 1e-7 * (1.0 + x.abs().max(y.abs()))
}

/// Equal up to the last digits, faces in any order where sorting by the last digits differs. `any_volume`: the volume of
/// a shape that is not closed depends on the order.
fn close(a: &[f64], b: &[f64], any_volume: bool) -> bool {
    let is = |(i, (x, y)): (usize, (&f64, &f64))| near(*x, *y) || i == 7 && any_volume;
    if a.len() != b.len() || !a[..9].iter().zip(&b[..9]).enumerate().all(is) {
        return false;
    }
    let mut rest: Vec<&[f64]> = b[9..].chunks(5).collect();
    a[9..].chunks(5).all(|f| {
        let i = rest.iter().position(|g| f.iter().zip(*g).all(|(x, y)| near(*x, *y)));
        i.map(|i| rest.remove(i)).is_some()
    })
}

fn run(s: &Shape, r: &Value) -> Result<MakeOffset> {
    let fs = map(s, ShapeEnum::Face);
    let face = |v: &Value| topods::face(&fs[v.as_u64().unwrap() as usize]).unwrap();
    let join = [JoinType::Arc, JoinType::Tangent, JoinType::Intersection][r["j"].as_u64().unwrap() as usize];
    let off = r["o"].as_f64().unwrap();
    let mut m = MakeOffset::new();
    m.initialize(s, off, 1e-3, OffsetMode::Skin, r["i"] == 1, false, join, r["t"] == 1, r["r"] == 1);
    if r["k"] == 1 {
        m.allow_linearization(false);
    }
    let closing = r["c"].as_array().unwrap();
    for c in closing {
        m.add_face(&face(c));
    }
    for f in r["f"].as_array().unwrap() {
        m.set_offset_on_face(&face(&f[0]), f[1].as_f64().unwrap());
    }
    if closing.is_empty() {
        m.make_offset_shape()?;
    } else {
        m.make_thick_solid()?;
    }
    Ok(m)
}

fn history(from: &Index, to: &Index, mut f: impl FnMut(&Shape) -> Vec<Shape>) -> Value {
    let lists = from.0.iter().map(|x| {
        let mut v: Vec<i64> = f(x).iter().map(|y| to.of(y)).collect();
        v.sort_unstable();
        v
    });
    json!(lists.collect::<Vec<_>>())
}

/// Runs that end well in OCCT or not by what is in memory that it does not write (`put_in_bounds` in DEPARTURES.md).
const SHIFTED_AT_RANDOM: &[(&str, usize)] = &[("y_plates_step", 25)];

/// `one_order`: OCCT was built with maps in the order of the port, so the text has to be the same.
fn compare(golden_name: &str, one_order: bool) {
    let only = std::env::var("OFFSET_ONLY").unwrap_or_default();
    let one: Option<usize> = std::env::var("OFFSET_RUN").ok().and_then(|x| x.parse().ok());
    let mut t = Tally::default();
    let mut kinds = std::collections::BTreeMap::<&str, usize>::new();
    let (mut done, mut crashes, mut no_direction) = (0, [0; 2], Vec::new());
    let mut errors = std::collections::BTreeMap::<String, usize>::new();
    for c in golden(golden_name) {
        let name = c["name"].as_str().unwrap();
        if !format!("^{name}$").contains(&only) {
            continue;
        }
        for (k, r) in c["runs"].as_array().unwrap().iter().enumerate() {
            if one.is_some_and(|o| o != k) {
                continue;
            }
            let what = format!("{name} #{k} o{} j{} i{} t{} r{} c{} f{}", r["o"], r["j"], r["i"], r["t"], r["r"], r["c"], r["f"]);
            let s = read(&c["in"]);
            let start = std::time::Instant::now();
            let port = run(&s, r);
            if start.elapsed().as_secs() > 2 {
                println!("{what}: {:.1} s", start.elapsed().as_secs_f64());
            }
            // OCCT walks some maps in the order of addresses: what it gives with other addresses is right too.
            let all: Vec<&Value> = std::iter::once(r).chain(r["other"].as_array().unwrap()).collect();
            if r["e"] == "crash" {
                crashes[usize::from(port.is_ok())] += 1;
                continue;
            }
            let outcome = |r: &Value| if r["e"] == "x" { json!("x") } else { json!([r["e"], r["n"]]) };
            let (mine, why) = match &port {
                Ok(m) => (json!([m.error() as i32, i32::from(m.is_done())]), "error".to_string()),
                Err(e) => (json!("x"), e.to_string()),
            };
            let theirs = all.iter().map(|r| outcome(r)).find(|o| *o == mine).unwrap_or_else(|| outcome(r));
            // A face without an offset beside others: OCCT makes its pipes with directions that are not numbers.
            if mine != theirs && why.contains("gp_Dir() - input vector has zero norm") {
                no_direction.push(what);
                continue;
            }
            if SHIFTED_AT_RANDOM.contains(&(name, k)) {
                println!("{what}: OCCT has {theirs}, the port {mine}");
                continue;
            }
            t.check(format!("{what}: {why}"), &mine, &theirs);
            if mine != theirs && mine == "x" {
                *errors.entry(why).or_default() += 1;
            }
            let Ok(mut m) = port else { continue };
            if !m.is_done() || all.iter().all(|r| r["n"] != 1) {
                continue;
            }
            done += 1;
            let shape = m.shape().clone();
            let port = text(&shape);
            let Some(r) = all.iter().find(|r| r["s"] == port) else {
                let me = measure(&shape);
                // OCCT's results measured here: it measures some faces with fewer points (DEPARTURES.md, `occt-gprop`).
                let theirs: Vec<_> = all.iter().filter(|r| r["s"].is_string()).map(|r| measure(&read(&r["s"]))).collect();
                for (r, m) in all.iter().filter(|r| r["s"].is_string()).zip(&theirs) {
                    t.check(format!("{what} OCCT's result is valid"), &json!(m[6]), &r["m"][6]);
                }
                let any_volume = theirs.iter().any(|m| !near(m[7], theirs[0][7]));
                let same = theirs.iter().any(|m| close(&me, m, any_volume));
                if one_order {
                    t.check(format!("{what}: the text is the same"), &json!(false), &json!(true));
                }
                let kind = match (same, all.len()) {
                    (true, 1) => "digits",
                    (true, _) => "order",
                    _ => "wrong",
                };
                *kinds.entry(kind).or_insert(0) += 1;
                let r = all.iter().find(|r| r["n"] == 1).unwrap();
                dump(&format!("{name}_{k}_{kind}"), &port, r["s"].as_str().unwrap());
                let theirs = theirs.first().map_or(json!("x"), |m| json!(m));
                t.check(format!("{what} shape"), &if same { theirs.clone() } else { json!(me) }, &theirs);
                continue;
            };
            *kinds.entry("equal to the last byte").or_insert(0) += 1;
            let (from, to) = (Index::new(&s), Index::new(&shape));
            let mut failed = false;
            let mut g = history(&from, &to, |x| {
                m.generated(x).map(<[Shape]>::to_vec).unwrap_or_else(|_| {
                    failed = true;
                    Vec::new()
                })
            });
            // The list that OCCT gives for shapes without an image can name a face as made from itself (DEPARTURES.md).
            for ((p, q), x) in g.as_array_mut().unwrap().iter_mut().zip(r["g"].as_array().unwrap()).zip(from.0.iter()) {
                let own = |v: &Value| v.as_i64().unwrap() / 4 == to.of(x) / 4;
                if *p == json!([]) && q.as_array().unwrap().iter().all(own) {
                    *p = q.clone();
                }
            }
            t.check(format!("{what} generated"), &if failed { json!("x") } else { g }, &r["g"]);
            t.check(format!("{what} modified"), &history(&from, &to, |x| m.modified(x).to_vec()), &r["h"]);
            let d: Result<Vec<_>> = from.0.iter().map(|x| m.is_deleted(x).map(i32::from)).collect();
            t.check(format!("{what} deleted"), &d.map_or(json!("x"), |d| json!(d)), &r["d"]);
        }
    }
    println!("{done} results: {kinds:?}");
    println!("where OCCT crashes the port has {} errors and {} results", crashes[0], crashes[1]);
    println!("{} errors for directions that are not numbers in OCCT: {no_direction:?}", no_direction.len());
    for (e, n) in errors {
        println!("  {n} x {e}");
    }
    t.finish(golden_name);
}

#[test]
fn some_offsets() {
    compare("offset3d_make_small", false);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn offsets_as_occt() {
    compare("offset3d_make", false);
}

/// Bodies of plane faces with the join by intersection: the pieces of enlarged faces, and rebuilding the invalid ones.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn splits_as_occt() {
    compare("offset3d_splits", false);
}

/// Random bodies of the kinds that a design has (`oracle/offset3d_bodies.cpp`).
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn bodies_as_occt() {
    compare(&std::env::var("OFFSET_GOLDEN").unwrap_or_else(|_| "offset3d_bodies".to_string()), true);
}

/// The parts of real designs.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn parts_as_occt() {
    compare("offset3d_parts", true);
}
