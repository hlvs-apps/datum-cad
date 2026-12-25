// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepFill_OffsetWire against goldens/offset2d_wire.json (oracle/offset2d_wire.cpp): the text of BRepTools::Write of
//! the result, and which edge or vertex of the spine gave which edge.

use occt_brepfill::offset_wire::OffsetWire;
use occt_brepfill::Result;
use occt_mat2d::JoinType;
use occt_shapediff::{brep_write, compare_texts, Options, Verdict};
use occt_testkit::{fs, golden};
use occt_topo::top_exp::map_shapes_all;
use occt_topo::top_tools::IndexedMapOfShape;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{brep_tools, topods, Orientation};
use serde_json::Value;

type Gen = Vec<Vec<f64>>;

/// The text of the result and the numbers of the generated shapes; None when it is not done or empty.
fn perform(w: &mut OffsetWire, d: f64, alt: f64) -> Result<(bool, Option<(String, Gen)>)> {
    w.perform(d, alt)?;
    if !w.is_done() || w.shape().is_null() {
        return Ok((w.is_done(), None));
    }
    let (mut spine, mut result) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    map_shapes_all(w.spine(), &mut spine, true, true);
    map_shapes_all(w.shape(), &mut result, true, true);
    let text = brep_write::write(w.shape());
    let mut gen = Vec::new();
    for s in spine.iter() {
        let mut l = Vec::new();
        for o in [Orientation::Forward, Orientation::Reversed] {
            l.extend(w.generated_shapes(&s.oriented(o)).iter().map(|x| result.find_index(x) as f64));
        }
        l.sort_by(f64::total_cmp);
        gen.push(l);
    }
    Ok((true, Some((text, gen))))
}

#[derive(Default)]
struct Count {
    n: usize,
    equal: usize,
    close: Vec<String>,
    bad: Vec<String>,
}

fn check(c: &mut Count, label: &str, want: &Value, got: Result<(bool, Option<(String, Gen)>)>, error: Option<String>) {
    c.n += 1;
    let bad = |c: &mut Count, m: String| c.bad.push(format!("{label}: {m}"));
    match (want, got) {
        // OCCT crashes or runs for ever: any answer will do.
        (Value::String(s), _) if s == "crash" || s == "hang" => c.equal += 1,
        (Value::String(_), Err(_)) => c.equal += 1,
        (Value::String(s), Ok(_)) => bad(c, format!("OCCT {s}, the port does not")),
        (_, Err(e)) => bad(c, format!("{e}")),
        (w, Ok((done, r))) => match (w.get("brep"), r) {
            (None, None) if (w["done"] == 1) == done => c.equal += 1,
            (None, r) => bad(c, format!("done {} in OCCT, here {done}, shape {}", w["done"], r.is_some())),
            (Some(_), None) => bad(c, format!("no result, done {done}, {error:?}")),
            (Some(t), Some((text, gen))) => {
                let t = t.as_str().unwrap();
                let want_gen: Gen = w["gen"].as_array().unwrap().iter().map(fs).collect();
                // In OCCT a whole circle tells the edge of the first of several parallels only.
                if t == text && (want_gen == gen || label.starts_with("circle") && !label.contains("(1 of")) {
                    c.equal += 1;
                    return;
                }
                if std::env::var_os("SAVE").is_some() {
                    let dir = std::env::temp_dir();
                    std::fs::write(dir.join("occt.brep"), t).unwrap();
                    std::fs::write(dir.join("port.brep"), &text).unwrap();
                }
                let r = compare_texts(t, &text, &Options::default()).unwrap();
                if want_gen != gen {
                    bad(c, format!("generated {gen:?}, OCCT {want_gen:?}"));
                } else if r.verdict == Verdict::Different {
                    bad(c, r.text());
                } else {
                    c.close.push(format!("{label}: {}", r.text().lines().take(4).collect::<Vec<_>>().join(" | ")));
                }
            }
        },
    }
}

/// Whether the port may differ from OCCT (DEPARTURES.md): curves that bend more than the offset allows, which are
/// segments in OCCT; faces with holes, with sharp corners or on their outside,
/// which falls apart into several regions, and those that OCCT has wrong. Their parallels are checked by the definition
/// in occt-offset/tests/offset2d_true.rs.
fn may_differ(name: &str, holes: bool, join: JoinType) -> bool {
    let curved = ["ellipse", "ell", "spline", "open-spline"].iter().any(|n| name.starts_with(n));
    curved
        || holes && (join == JoinType::Intersection || name.ends_with("-turned"))
        || ["ring-off", "hole0", "circle-in-square"].contains(&name)
}

fn run(name: &str) {
    let only = std::env::var("CASE").ok();
    let mut count = Count::default();
    let mut other = 0;
    for c in golden(name) {
        let name = c["name"].as_str().unwrap();
        // The wires of hole15 cross.
        if only.as_ref().is_some_and(|o| o != name) || name == "hole15" {
            continue;
        }
        let shape = brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape;
        let f = topods::face(&shape).unwrap();
        let holes = TIterator::of(&f).count() > 1;
        let (d, alt) = (fs(&c["d"]), c["alt"].as_f64().unwrap());
        let mut answers = c["r"].as_array().unwrap().iter();
        for open in [false, true] {
            for join in [JoinType::Arc, JoinType::Intersection] {
                for i in 0..=d.len() {
                    let Some(want) = answers.next() else { break };
                    if want.is_null() {
                        continue;
                    }
                    let each: Vec<f64> = if i < d.len() { vec![d[i]] } else { d.clone() };
                    let mut w = OffsetWire::new(&f, join, open);
                    for (k, &x) in each.iter().enumerate() {
                        let label = format!("{name} open={open} {join:?} {x} ({} of {})", k + 1, each.len());
                        let want = if want.is_string() { want } else { &want[k] };
                        let before = (count.bad.len(), count.close.len());
                        match &mut w {
                            Ok(w) => {
                                let r = perform(w, x, alt);
                                check(&mut count, &label, want, r, w.error().map(|e| e.to_string()));
                            }
                            Err(e) => check(&mut count, &label, want, Err(e.clone()), None),
                        }
                        if (count.bad.len(), count.close.len()) != before && may_differ(name, holes, join) {
                            count.bad.truncate(before.0);
                            count.close.truncate(before.1);
                            other += 1;
                        }
                    }
                }
            }
        }
    }
    let Count { n, equal, close, bad } = count;
    println!(
        "{n} offsets, {equal} equal to the last bit, {} equivalent, {} different, {other} that may differ",
        close.len(),
        bad.len()
    );
    for e in close.iter().take(20) {
        println!("{}", e.chars().take(400).collect::<String>());
    }
    for (i, e) in bad.iter().enumerate() {
        println!("{}", e.lines().take(if i < 5 { 12 } else { 1 }).collect::<Vec<_>>().join("\n").chars().take(700).collect::<String>());
    }
    assert!(n > 0 && bad.is_empty() && close.is_empty());
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn parallels_of_contours() {
    run("offset2d_wire");
}
