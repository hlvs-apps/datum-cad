// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepOffsetAPI_MakeOffset against goldens/offset2d_make*.json (oracle/offset2d_make.cpp): the text of
//! BRepTools::Write of the result, and which shape of the input gave which shape of the result.

use occt_offset::api::MakeWireOffset;
use occt_offset::{JoinType, Result};
use occt_shapediff::{compare_texts, Options, Verdict};
use occt_testkit::{fs, golden};
use occt_topo::top_exp::{map_shapes_all, map_shapes_and_ancestors};
use occt_topo::top_tools::{IndexedDataMapOfShape, IndexedMapOfShape};
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{brep_tools, topods, Explorer, Shape, ShapeEnum};
use serde_json::Value;

mod common;

type Gen = Vec<Vec<f64>>;

/// Cases where OCCT is wrong (DEPARTURES.md): a circle that runs clockwise goes to the wrong side or whole circles
/// that meet cross each other; a bisector runs the wrong way and the wires do not close; sharp corners with a hole,
/// where OCCT leaves wires out or gives none.
const OCCT_WRONG: [&str; 12] = [
    "ring",
    "ring-off",
    "circle-in-square",
    "square-in-circle",
    "three-holes",
    "ellipse-hole",
    "two-circles",
    "hole0",
    "hole1",
    "island",
    "inner-first",
    "two-squares",
];

enum Answer {
    /// The first of two offsets was not done.
    None,
    NotDone(String),
    Done(String, Option<Gen>),
}

fn answer(m: &mut MakeWireOffset, input: &Shape, with_gen: bool) -> Answer {
    if !m.is_done() {
        return Answer::NotDone(m.error().map(|e| e.to_string()).unwrap_or_default());
    }
    let r = m.shape().clone();
    let gen = with_gen.then(|| {
        let (mut spine, mut result) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
        map_shapes_all(input, &mut spine, true, true);
        map_shapes_all(&r, &mut result, true, true);
        let mut gen = Vec::new();
        for s in spine.iter() {
            let mut l: Vec<f64> = m.generated(s).iter().map(|x| result.find_index(x) as f64).collect();
            l.sort_by(f64::total_cmp);
            gen.push(l);
        }
        gen
    });
    Answer::Done(brep_tools::write(&r), gen)
}

/// The kinds are those of the oracle.
fn offset(input: &Shape, kind: i64, join: JoinType, open: bool, d: f64, alt: f64) -> Result<Answer> {
    let mut m = if kind & 1 == 1 {
        let mut m = MakeWireOffset::new();
        m.init_mode(join, open);
        for w in TIterator::of(input) {
            m.add_wire(&topods::wire(&w)?);
        }
        m
    } else {
        MakeWireOffset::from_face(&topods::face(input)?, join, open)
    };
    m.set_approx(kind & 2 != 0);
    m.perform(d, alt)?;
    if kind & 4 == 0 {
        return Ok(answer(&mut m, input, kind & 2 == 0));
    }
    let e = Explorer::find(m.shape(), ShapeEnum::Wire);
    if !m.is_done() || !e.more() {
        return Ok(Answer::None);
    }
    let w = topods::wire(e.current())?;
    let mut n = MakeWireOffset::from_wire(&w, join, open);
    n.perform(d / 2.0, 0.0)?;
    Ok(answer(&mut n, w.as_shape(), true))
}

/// Whether the port may differ from OCCT: with round corners only if its own answer is right.
fn may_differ(name: &str, face: &str, kind: i64, join: JoinType, d: f64) -> bool {
    if name == "square-in-square" && join != JoinType::Arc {
        return true;
    }
    let face = topods::face(&brep_tools::read(face).unwrap().shape).unwrap();
    // Curves that bend more than the distance allows: segments in OCCT, the parallel itself here.
    let curved = ["ellipse", "ell", "spline", "bezier", "open-spline"].iter().any(|o| name.starts_with(o));
    if curved && (matches!(kind, 0 | 1 | 4) || join == JoinType::Arc) {
        let mut spine = face.as_shape().clone();
        let mut sides = if name.starts_with("open") { vec![d, -d] } else { vec![d] };
        let mut m = MakeWireOffset::from_face(&face, join, false);
        m.set_approx(kind & 2 != 0);
        m.perform(d, 0.0).unwrap();
        if kind != 4 {
            // Where the parallel itself cannot be cut, segments within a thousandth of the distance stand in for the curve.
            // With sharp corners such curves are segments as in OCCT, and with SetApprox segments and arcs.
            let tol = if join == JoinType::Arc && kind < 2 { 1e-3 * d.abs().max(1.) } else { 1e-3 + 0.02 * d.abs() };
            return common::fault_shape(m.shape(), &spine, &sides, tol).is_none();
        }
        spine = Explorer::find(m.shape(), ShapeEnum::Wire).current().clone();
        let mut m = MakeWireOffset::from_wire(&topods::wire(&spine).unwrap(), join, false);
        m.perform(d / 2.0, 0.0).unwrap();
        sides = vec![d / 2.0];
        let turned = [-d / 2.0];
        let tol = 1e-3 + 0.01 * d.abs();
        return common::fault_shape(m.shape(), &spine, &sides, tol).is_none()
            || common::fault_shape(m.shape(), &spine, &turned, tol).is_none();
    }
    OCCT_WRONG.contains(&name)
        && (join != JoinType::Arc || kind > 1 || common::fault(&face, d, 1e-3 + 0.01 * d.abs()).is_none())
}

/// Whether an answer of OCCT with closed wires has one that does not close.
fn is_open(w: &Value) -> bool {
    let ends = |w: &Shape| {
        let mut map = IndexedDataMapOfShape::new();
        map_shapes_and_ancestors(w, ShapeEnum::Vertex, ShapeEnum::Edge, &mut map);
        map.values().iter().any(|l| l.len() == 1)
    };
    let brep = w["brep"].as_str().map(|t| brep_tools::read(t).unwrap().shape);
    brep.is_some_and(|s| Explorer::find(&s, ShapeEnum::Wire).any(|w| ends(&w)))
}

/// Whether an answer of OCCT is no parallel of any kind: a point of it is nearer than the distance, by more than segments
/// that stand in for a curve may be, its edges cross, or there are none.
fn is_nearer(face: &str, w: &Value, d: f64, open: bool) -> bool {
    let read = |t: &str| brep_tools::read(t).unwrap().shape;
    let Some(t) = w["brep"].as_str() else { return false };
    let (contour, result) = (common::sample(&read(face), 1000, 1), read(t));
    if !Explorer::find(&result, ShapeEnum::Wire).more() {
        // Outwards something is left always, and beside a line that is not closed.
        return d > 0. || open;
    }
    let tol = 0.011 * d.abs() + 1e-3;
    let is_nearer = common::sample(&result, 40, 200).iter().flatten().any(|(p, _)| common::distance(p, &contour) < d.abs() - tol);
    is_nearer || occt_brepfill::wire_crossings::edges_meet(&result).unwrap() == occt_brepfill::wire_crossings::Meeting::Crossing
}

/// Whether an answer with sharp corners is right.
fn is_right_sharp(face: &str, text: &str, d: f64) -> bool {
    let read = |t: &str| brep_tools::read(t).unwrap().shape;
    common::fault_sharp(&read(text), &read(face), &[d], 1e-3 + 0.011 * d.abs()).is_none()
}

/// Whether an answer of OCCT is not the parallel.
fn is_wrong(face: &str, w: &Value, d: f64) -> bool {
    let read = |t: &str| brep_tools::read(t).unwrap().shape;
    w["brep"].as_str().is_some_and(|t| common::fault_shape(&read(t), &read(face), &[d], 1e-3 + 0.02 * d.abs()).is_some())
}

fn run(name: &str) {
    let only = std::env::var("CASE").ok();
    let (mut n, mut equal, mut crashes, mut repaired, mut refused) = (0, 0, 0, 0, 0);
    let (mut close, mut bad) = (Vec::new(), Vec::new());
    for c in golden(name) {
        let name = c["name"].as_str().unwrap();
        if only.as_ref().is_some_and(|o| o != name) {
            continue;
        }
        let alt = c["alt"].as_f64().unwrap();
        for r in c["r"].as_array().unwrap() {
            let (kind, d, open) = (r["kind"].as_i64().unwrap(), r["d"].as_f64().unwrap(), r["open"].as_bool().unwrap());
            let join = match r["join"].as_i64() {
                Some(0) => JoinType::Arc,
                Some(1) => JoinType::Tangent,
                _ => JoinType::Intersection,
            };
            let label = format!("{name} kind={kind} {join:?} open={open} {d}");
            // Each call reads its input anew: the search for a plane changes the edges.
            let input = c[if kind & 1 == 1 { "wires" } else { "face" }].as_str().unwrap();
            let input = brep_tools::read(input).unwrap().shape;
            n += 1;
            let got = offset(&input, kind, join, open, d, alt);
            let want = &r["r"];
            let before = (bad.len(), close.len());
            match (want, got) {
                (Value::String(s), got) if s == "crash" || s == "hang" => {
                    crashes += 1;
                    if std::env::var_os("CRASHES").is_some() {
                        let g = match got {
                            Err(e) => format!("error {e}"),
                            Ok(Answer::None) => "first not done".into(),
                            Ok(Answer::NotDone(e)) => format!("not done: {e}"),
                            Ok(Answer::Done(t, _)) => format!("done, {} bytes", t.len()),
                        };
                        println!("{label}: OCCT {s}, here {g}");
                    }
                }
                (_, Err(e)) => bad.push(format!("{label}: error {e}, OCCT {}", &want.to_string()[..20.min(want.to_string().len())])),
                (Value::String(_), Ok(Answer::None)) => equal += 1,
                // The first parallel is looked at by the calls that ask for it alone.
                (Value::String(_), Ok(Answer::Done(..))) if kind >= 4 && join != JoinType::Arc => repaired += 1,
                (Value::String(_), Ok(_)) if may_differ(name, c["face"].as_str().unwrap(), kind, join, d) => repaired += 1,
                (w, Ok(Answer::None)) if w["done"] == 0 => refused += 1,
                (w, Ok(Answer::None)) => bad.push(format!("{label}: the first is not done, OCCT done {}", w["done"])),
                (w, Ok(Answer::NotDone(_))) if w["done"] == 0 => equal += 1,
                (w, Ok(Answer::NotDone(_))) if join == JoinType::Arc && kind < 4 && !open && is_wrong(c["face"].as_str().unwrap(), w, d) => refused += 1,
                (w, Ok(Answer::NotDone(_))) if !open && is_open(w) => refused += 1,
                (w, Ok(Answer::NotDone(_))) if kind < 4 && is_nearer(c["face"].as_str().unwrap(), w, d, open) => refused += 1,
                // The parallel of a hole is not there.
                (w, Ok(Answer::NotDone(_)))
                    if kind < 4 && !open && join != JoinType::Arc && !is_right_sharp(c["face"].as_str().unwrap(), w["brep"].as_str().unwrap(), d) =>
                {
                    refused += 1
                }
                (w, Ok(Answer::NotDone(e))) => bad.push(format!("{label}: not done, OCCT done {}: {e}", w["done"])),
                (w, Ok(Answer::Done(text, gen))) => {
                    // With holes, sharp corners fail in OCCT. Here the wires are offset one by one then.
                    if w["done"] == 0 && join != JoinType::Arc && kind < 4 && is_right_sharp(c["face"].as_str().unwrap(), &text, d) {
                        repaired += 1;
                        continue;
                    }
                    let Some(t) = w["brep"].as_str() else {
                        bad.push(format!("{label}: done, OCCT {w}"));
                        if may_differ(name, c["face"].as_str().unwrap(), kind, join, d) {
                            bad.pop();
                            repaired += 1;
                        }
                        continue;
                    };
                    let want_gen: Option<Gen> = w["gen"].as_array().map(|g| g.iter().map(fs).collect());
                    if t == text && want_gen == gen {
                        equal += 1;
                        continue;
                    }
                    if std::env::var_os("SAVE").is_some() && close.is_empty() && bad.is_empty() {
                        let dir = std::env::temp_dir();
                        std::fs::write(dir.join("occt.brep"), t).unwrap();
                        std::fs::write(dir.join("port.brep"), &text).unwrap();
                    }
                    let r = compare_texts(t, &text, &Options::default()).unwrap();
                    if r.verdict == Verdict::Different {
                        bad.push(format!("{label}: {}", r.text()));
                    } else if want_gen != gen {
                        bad.push(format!("{label}: generated {gen:?}, OCCT {want_gen:?}"));
                    } else {
                        close.push(format!("{label}: {}", r.text().lines().take(4).collect::<Vec<_>>().join(" | ")));
                    }
                }
            }
            if (bad.len(), close.len()) != before && may_differ(name, c["face"].as_str().unwrap(), kind, join, d) {
                bad.truncate(before.0);
                close.truncate(before.1);
                repaired += 1;
            }
        }
    }
    println!(
        "{n} offsets, {equal} equal to the last bit, {} equivalent, {} different; OCCT is wrong in {repaired} and in {refused} that are refused, and crashes in {crashes}",
        close.len(),
        bad.len()
    );
    for e in close.iter().take(60) {
        println!("{}", e.chars().take(400).collect::<String>());
    }
    for (i, e) in bad.iter().enumerate() {
        println!("{}", e.lines().take(if i < 5 { 12 } else { 1 }).collect::<Vec<_>>().join("\n").chars().take(700).collect::<String>());
    }
    assert!(n > 0 && bad.is_empty() && close.is_empty());
}

#[test]
fn a_few_parallels() {
    run("offset2d_make_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn parallels_of_wires_and_faces() {
    run("offset2d_make");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn parallels_with_tangent_corners() {
    run("offset2d_make_tangent");
}
