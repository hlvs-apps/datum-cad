// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Random and awkward drawings (oracle/hlr_check.cpp), equal to OCCT's to the last bit. A golden has a case on every
//! line; one without lines, where OCCT itself crashes or does not end, only has to end here. `HLR_CHECK=<file>` takes
//! the cases from another file, `HLR_CHECK_ONE=<id>` one of them, and `HLR_CHECK_LIMIT=<seconds>` is the time for one.

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_gp::{Ax2, Ax3, Dir, Pnt, Trsf, Vec3, XYZ};
use occt_hlr::hlralgo::Projector;
use occt_hlr::hlrappli::ReflectLines;
use occt_hlr::hlrbrep::{compound_of_edges, Algo, TypeOfResultingEdge as Kind};
use occt_hlr::hlrbrep::{PolyAlgo, PolyHlrToShape};
use occt_testkit::{f, fa};
use occt_topo::{Edge, Explorer, Face, Shape, ShapeEnum};
use serde_json::Value;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{mpsc, Mutex};
use std::time::Duration;

const KINDS: [Kind; 5] = [Kind::IsoLine, Kind::OutLine, Kind::Rg1Line, Kind::RgNLine, Kind::Sharp];

/// A compound as the golden has it: the number of its edges and a sum over its text.
fn line_of(s: Option<&Shape>) -> (String, String) {
    let Some(s) = s else { return ("0".into(), String::new()) };
    let text = occt_topo::brep_tools::write(s);
    let sum = text.bytes().fold(0xcbf29ce484222325u64, |h, c| (h ^ c as u64).wrapping_mul(0x100000001b3));
    (format!("{} {sum:016x}", Explorer::find(s, ShapeEnum::Edge).count()), text)
}

/// What was drawn: its name, and its text as `line_of` gives it. The text is made at once, for ReflectLines raises
/// tolerances on the shape.
type Named = (String, (String, String));

fn draw(c: &Value) -> Result<(Vec<Named>, Vec<String>), String> {
    let e = |e: occt_hlr::Error| e.to_string();
    let bodies: Vec<Shape> = c["bodies"].as_array().unwrap().iter().map(|t| occt_shapediff::read_text(t.as_str().unwrap()).expect("a shape")).collect();
    let dir = |k: &str| {
        let [x, y, z] = fa(&c[k]);
        Dir::from_xyz_unchecked(XYZ::new(x, y, z))
    };
    let [x, y, z] = fa(&c["at"]);
    let ax = Ax2::new(Pnt::new(x, y, z), dir("n"), dir("x")).unwrap();
    let (persp, focus) = (c["persp"].as_bool().unwrap(), f(&c["focus"]));
    let proj = match f(&c["scale"]) {
        1.0 if persp => Projector::from_ax2_perspective(&ax, focus),
        1.0 => Projector::from_ax2(&ax),
        scale => {
            let (mut t, mut k) = (Trsf::new(), Trsf::new());
            t.set_transformation_to(&Ax3::from_ax2(&ax));
            k.set_scale(&Pnt::new(0.0, 0.0, 0.0), scale).unwrap();
            k.multiply(&t);
            Projector::from_trsf(k, persp, focus)
        }
    };
    let mut out = Vec::new();
    if c["id"].as_str().unwrap().starts_with("mesh") {
        let mut a = PolyAlgo::new();
        bodies.iter().for_each(|b| a.load(b));
        a.set_projector(proj);
        a.update().map_err(e)?;
        let t = PolyHlrToShape::new(&a);
        for visible in [true, false] {
            for k in [Kind::Sharp, Kind::Rg1Line, Kind::RgNLine, Kind::OutLine] {
                out.push((format!("{k:?} visible {visible}"), line_of(t.compound(None, k, visible).map_err(e)?.as_ref())));
            }
        }
        return Ok((out, Vec::new()));
    }
    let mut a = Algo::new();
    for b in &bodies {
        a.add(b, f(&c["iso"]) as i32);
    }
    a.set_projector(proj);
    a.update().map_err(e)?;
    a.hide().map_err(e)?;
    let of: Vec<Option<&Shape>> = if bodies.len() == 1 { vec![None] } else { vec![None, bodies.first(), bodies.last()] };
    for (i, of) in of.into_iter().enumerate() {
        for k in KINDS {
            for (visible, in_3d) in [(true, false), (true, true), (false, false), (false, true)] {
                let at = format!("{k:?} visible {visible} 3d {in_3d} of {i}");
                out.push((at, line_of(compound_of_edges(&mut a, of, k, visible, in_3d).map_err(e)?.as_ref())));
            }
        }
    }
    if c.get("reflect").is_some() {
        let mut r = ReflectLines::new(&bodies[0]);
        // OCCT makes its directions of the three numbers again.
        let again = |k: &str| {
            let [x, y, z] = fa(&c[k]);
            Dir::new(x, y, z).unwrap()
        };
        r.set_axes(&again("n"), &Pnt::new(0.0, 0.0, 0.0), &again("x")).map_err(e)?;
        r.perform().map_err(e)?;
        out.push(("reflect lines".into(), line_of(r.result().map_err(e)?.as_ref())));
    }
    Ok((out, a.failures().iter().map(|e| e.to_string()).collect()))
}

/// What is different from OCCT in one case, and what the port passed over.
fn compare(c: &Value) -> (Option<String>, Vec<String>) {
    let drawn = draw(c);
    if let Some(t) = c.get("throws") {
        return match drawn {
            Err(_) => (None, Vec::new()),
            Ok(_) => (Some(format!("OCCT throws {t}, here a drawing")), Vec::new()),
        };
    }
    let (drawn, failures) = match drawn {
        _ if c.get("lines").is_none() => return (None, Vec::new()),
        Ok(d) => d,
        Err(e) => return (Some(format!("error: {e}")), Vec::new()),
    };
    let want = c["lines"].as_array().unwrap().iter().chain(c.get("reflect"));
    let mut wrong = Vec::new();
    for ((at, (short, text)), want) in drawn.iter().zip(want) {
        let want = want.as_str().unwrap();
        if want.starts_with("0 ") || want.len() < 40 {
            if short != want && !(want == "0" && short.starts_with("0 ")) {
                wrong.push(format!("{at}: OCCT {want}, here {short}"));
            }
        } else if text != want {
            let i = want.lines().zip(text.lines()).position(|(a, b)| a != b).unwrap_or(0);
            wrong.push(format!("{at}: line {i}: OCCT {:?}, here {:?}", want.lines().nth(i), text.lines().nth(i)));
        }
    }
    ((!wrong.is_empty()).then(|| format!("{} of {} compounds: {}", wrong.len(), drawn.len(), wrong.join("; "))), failures)
}

/// Runs the cases side by side, all or those with the given names, each with a limit of time.
fn run(text: &str, ids: &[&str]) {
    let one = std::env::var("HLR_CHECK_ONE").ok();
    let lines = text.lines().map(|l| l.trim_end_matches(',')).filter(|l| l.starts_with("{\"id\""));
    let cases: Vec<Value> = lines.map(|l| serde_json::from_str(l).expect("a case")).collect();
    let cases: Vec<Value> = cases.into_iter().filter(|c| one.as_ref().is_none_or(|o| c["id"] == o.as_str()) && (ids.is_empty() || ids.iter().any(|i| c["id"] == *i))).collect();
    assert!(!cases.is_empty());
    let number = |k: &str, or: u64| std::env::var(k).ok().and_then(|n| n.parse().ok()).unwrap_or(or);
    let limit = number("HLR_CHECK_LIMIT", 300);
    let next = AtomicUsize::new(0);
    let wrong = Mutex::new(Vec::new());
    let passed_over = Mutex::new(Vec::new());
    std::thread::scope(|s| {
        for _ in 0..number("HLR_CHECK_THREADS", 6) {
            s.spawn(|| loop {
                let Some(c) = cases.get(next.fetch_add(1, Ordering::Relaxed)) else { break };
                let id = c["id"].as_str().unwrap().to_string();
                let (tx, rx) = mpsc::channel();
                let own = c.clone();
                std::thread::Builder::new()
                    .stack_size(64 << 20)
                    .spawn(move || {
                        let r = catch_unwind(AssertUnwindSafe(|| compare(&own)));
                        let r = r.unwrap_or_else(|p| {
                            let m = p.downcast_ref::<String>().cloned().or(p.downcast_ref::<&str>().map(|s| s.to_string()));
                            (Some(format!("PANIC: {}", m.unwrap_or_default())), Vec::new())
                        });
                        let _ = tx.send(r);
                    })
                    .unwrap();
                let (bad, failures) = rx.recv_timeout(Duration::from_secs(limit)).unwrap_or((Some(format!("no answer in {limit} s")), Vec::new()));
                if let Some(b) = bad {
                    wrong.lock().unwrap().push(format!("{id}: {b}"));
                }
                if !failures.is_empty() {
                    passed_over.lock().unwrap().push(format!("{id}: {}", failures.join(", ")));
                }
            });
        }
    });
    let mut wrong = wrong.into_inner().unwrap();
    wrong.sort();
    let mut over = passed_over.into_inner().unwrap();
    over.sort();
    println!("{} drawings, {} different, {} with something passed over", cases.len(), wrong.len(), over.len());
    for o in &over {
        println!("passed over {}", o.chars().take(400).collect::<String>());
    }
    for w in &wrong {
        println!("WRONG {}", w.chars().take(if one.is_some() { 4000 } else { 500 }).collect::<String>());
    }
    assert!(wrong.is_empty(), "{} of {} different", wrong.len(), cases.len());
}

fn golden(name: &str) {
    golden_without(name, &[]);
}

fn golden_without(name: &str, left_out: &[&str]) {
    let p = std::env::var("HLR_CHECK").map(Into::into).unwrap_or_else(|_| occt_testkit::golden_path(name));
    let text = std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{}: {e}", p.display()));
    let left_out: Vec<String> = left_out.iter().map(|id| format!("{{\"id\":\"{id}\"")).collect();
    let cases: Vec<&str> = text.lines().filter(|l| !left_out.iter().any(|id| l.starts_with(id))).collect();
    run(&cases.join("\n"), &[]);
}

/// Some of the cases of goldens/hlr_check_faults.json, each of which shows one fault.
fn faults(ids: &[&str]) {
    run(&std::fs::read_to_string(occt_testkit::golden_path("hlr_check_faults")).unwrap(), ids);
}

#[test]
fn a_few_random_drawings() {
    golden("hlr_check_few");
}

/// Drawings that OCCT gets wrong: outlines end on a border of a face that is an outline itself, which stays in one piece
/// (solids; DEPARTURES.md, `vertex_along`), or a closed curve behind a face is drawn as seen (the others;
/// `intersect_edges`).
const WRONG_IN_OCCT: [&str; 5] = ["solids-40", "solids-49", "sheets-29", "offsets-34", "offsets-89"];

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn random_drawings() {
    golden_without("hlr_check", &WRONG_IN_OCCT);
}

/// Drawings with iso lines, or with a line exactly behind another one, in which a flat face has a parallel for a border.
/// OCCT takes a spline beside it there (DEPARTURES.md, `trimmed_on_plane`), and so other bounds of the face, on which the
/// places of the iso lines depend. With the parallel stored in the body both draw the same, see
/// `flat_faces_with_parallels_for_borders`.
const OTHER_BOUNDS: [&str; 5] = ["offsets-4", "offsets-112", "offsets-114", "offsets-181", "offsets-188"];

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn random_drawings_that_went_wrong() {
    golden_without("hlr_check_faulty", &[&OTHER_BOUNDS[..], &WRONG_IN_OCCT[..]].concat());
}

#[test]
fn flat_faces_with_parallels_for_borders() {
    golden("hlr_check_parallels_few");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_flat_faces_with_parallels_for_borders() {
    golden("hlr_check_parallels");
}

/// Bolts with threads, brackets, text, gears, springs, steps along a helix; bodies that touch each other; loose lines
/// beside bodies.
#[test]
fn designs_bodies_that_touch_and_loose_lines() {
    golden("hlr_check_designs_few");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_designs_bodies_that_touch_and_loose_lines() {
    golden("hlr_check_designs");
}

/// Here OCCT leaves out a piece of an outline, because it reads past the end of its list of lines (DEPARTURES.md,
/// `fill_pnts_in_holes`). An outline runs where the normal of the face turns away from the view, and there it does so
/// between the parameters 0.0905 and 0.0925. (Of this wild face OCCT and the port both miss other, small outlines.)
#[test]
fn an_outline_that_occt_leaves_out() {
    let text = std::fs::read_to_string(occt_testkit::golden_path("hlr_check_lost_outline")).unwrap();
    let c: Value = serde_json::from_str(text.lines().find(|l| l.starts_with("{\"id\"")).unwrap().trim_end_matches(',')).unwrap();
    let body = occt_topo::brep_tools::read(c["bodies"][0].as_str().unwrap()).unwrap().shape;
    let [x, y, z] = fa(&c["n"]);
    let view = Vec3::new(x, y, z);
    let mut a = Algo::new();
    a.add(&body, 0);
    let [x, y, z] = fa(&c["x"]);
    a.set_projector(Projector::from_ax2(&Ax2::new(Pnt::new(0.0, 0.0, 0.0), Dir::from_vec(view).unwrap(), Dir::new(x, y, z).unwrap()).unwrap()));
    a.update().unwrap();
    a.hide().unwrap();
    let mut lines: Vec<Pnt> = Vec::new();
    for visible in [true, false] {
        let s = compound_of_edges(&mut a, None, Kind::OutLine, visible, true).unwrap().unwrap();
        for c in Explorer::find(&s, ShapeEnum::Edge).map(|e| BRepAdaptorCurve::new(&Edge::from_shape_unchecked(e)).unwrap()) {
            let (f, l) = (c.first_parameter(), c.last_parameter());
            lines.extend((0..=2000).map(|i| c.d0(f + (l - f) * i as f64 / 2000.0).unwrap()));
        }
    }
    let face = Face::from_shape_unchecked(Explorer::find(&body, ShapeEnum::Face).collect::<Vec<_>>().remove(0));
    let s = BRepAdaptorSurface::new(&face, true).unwrap();
    let turned = |u: f64, v: f64| {
        let d = s.d1(u, v).unwrap();
        d.d1u.crossed(&d.d1v).dot(&view) > 0.0
    };
    for i in 0..10 {
        let v = 0.553 + 0.004 * i as f64;
        let (mut lo, mut hi) = (0.0905, 0.0925);
        let before = turned(lo, v);
        assert_ne!(before, turned(hi, v), "no outline between {lo} and {hi} at {v}");
        for _ in 0..50 {
            let m = 0.5 * (lo + hi);
            if turned(m, v) == before { lo = m } else { hi = m }
        }
        let p = s.d0(lo, v).unwrap();
        let far = lines.iter().map(|q| p.distance(q)).fold(f64::INFINITY, f64::min);
        assert!(far < 1e-3, "the outline at ({lo} {v}) is {far} from the next line drawn");
    }
}

#[test]
fn a_body_wholly_before_another() {
    faults(&["groups-40", "groups-47", "groups-39"]);
}

#[test]
fn an_edge_that_points_at_the_eye() {
    faults(&["prims-6", "groups-9"]);
}

#[test]
fn faces_swept_from_an_offset_curve() {
    faults(&["offsets-28", "offsets-12", "offsets-33", "offsets-162", "offsets-133"]);
}

#[test]
fn flat_faces_bordered_by_an_offset_curve() {
    faults(&["offsets-27", "offsets-122"]);
}

#[test]
fn an_offset_of_a_turned_face_seen_along_its_axis() {
    faults(&["offsets-150"]);
}

#[test]
fn iso_lines_up_to_an_edge_without_vertices() {
    faults(&["odd-776"]);
}

#[test]
fn iso_lines_after_one_that_fails() {
    faults(&["solids-157"]);
}

#[test]
fn iso_lines_that_run_round_many_times() {
    faults(&["file:real3/fillet_box.brep-1"]);
}
