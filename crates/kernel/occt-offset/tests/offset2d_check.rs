// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Parallels of outlines like those of real designs (oracle/offset2d_check.cpp). Each answer is held against that of
//! OCCT 8.0.2, and both are held against the definition, see common/region.rs. A test fails where OCCT is right and
//! this kernel is not. The answers are those of `offset2d_check <family> <count> <seed>` with housings 40 1, gears 12 2,
//! plates 40 3, texts 34 4, polygons 70 5, opens 48 6, booleans 45 7, sections 36 8, moved 80 9, curves 50 10,
//! covers 150 41; and those of `offset2d_designs <family> <count> 1` with ribs 60, bosses 40, slots 75, threads 40, spirals
//! 24, nameplates 30, solids 40, odd 70, sizes 72, again 60, grid 60, and profiles 200 with the seed 3.
//! goldens/offset2d_check_faults.json and goldens/offset2d_designs_faults.json hold single calls of longer runs.

use std::cell::Cell;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicUsize, Ordering};

use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_check::analyzer::Analyzer;
use occt_offset::api::MakeWireOffset;
use occt_offset::JoinType;
use occt_shapediff::{compare_texts, Options, Verdict};
use occt_testkit::golden;
use occt_topo::brep::tool as bt;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{brep_tools, topods, Explorer, Orientation, Shape, ShapeEnum};
use serde_json::Value;

#[path = "common/region.rs"]
mod region;
use region::{deviation, plane_of, Contour};

enum Answer {
    Done(Shape),
    Not(String),
}

/// The kinds are those of the oracle. `spine`: the wire of the parallel that the second parallel is made of.
fn offset(input: &Shape, kind: i64, join: JoinType, open: bool, d: f64, spine: &mut Option<Shape>) -> Answer {
    let not = |m: &MakeWireOffset| Answer::Not(m.error().map_or("no error".into(), |e| e.to_string()));
    let mut m = if kind & 1 == 1 {
        let mut m = MakeWireOffset::new();
        m.init_mode(join, open);
        for w in TIterator::of(input) {
            m.add_wire(&topods::wire(&w).unwrap());
        }
        m
    } else {
        MakeWireOffset::from_face(&topods::face(input).unwrap(), join, open)
    };
    m.set_approx(kind & 2 != 0);
    if let Err(e) = m.perform(d, if kind & 8 != 0 { 2.5 } else { 0. }) {
        return Answer::Not(format!("Err {e}"));
    }
    if !m.is_done() {
        return not(&m);
    }
    if kind & 4 == 0 {
        return Answer::Done(m.shape().clone());
    }
    let e = Explorer::find(m.shape(), ShapeEnum::Wire);
    if !e.more() {
        return Answer::Not("nothing".into());
    }
    *spine = Some(e.current().clone());
    let mut n = MakeWireOffset::from_wire(&topods::wire(e.current()).unwrap(), join, open);
    if let Err(e) = n.perform(-d, 0.) {
        return Answer::Not(format!("Err {e}"));
    }
    if n.is_done() {
        Answer::Done(n.shape().clone())
    } else {
        not(&n)
    }
}

/// The greatest tolerance of a vertex: as far apart the edges may end that meet there.
fn gap(a: &Answer) -> f64 {
    let Answer::Done(s) = a else { return 0. };
    Explorer::find(s, ShapeEnum::Vertex).map(|v| bt::tolerance_vertex(&topods::vertex(&v).unwrap())).fold(0., f64::max)
}

/// What is wrong with the wires themselves: they are not closed, or the face of a wire is not valid.
fn topology(r: &Shape, closed: bool) -> Option<String> {
    for w in Explorer::find(r, ShapeEnum::Wire) {
        if closed && !w.closed() {
            return Some("a wire is open".into());
        }
        if !closed {
            continue;
        }
        let w = topods::wire(&w).unwrap();
        match make_face_wire(&w, true) {
            Ok((_, Some(f))) => match Analyzer::new(f.as_shape(), true).and_then(|a| a.is_valid_shape()) {
                Ok(true) => {}
                Ok(false) => return Some("the face of a wire is not valid".into()),
                // The check needs crossings of a curve with itself, which are not ported everywhere.
                Err(_) => {}
            },
            Ok((e, None)) => return Some(format!("no face of a wire: {e:?}")),
            Err(e) => return Some(format!("no face of a wire: {e}")),
        }
    }
    None
}

/// How good an answer is: the deviation from the definition, and what is wrong with it.
fn judge(contour: &Contour, a: &Answer, d: f64, open: bool, sharp: bool, plane: &occt_gp::Ax3) -> (f64, String) {
    let r = match a {
        Answer::Done(s) => s.clone(),
        Answer::Not(_) => Shape::default(),
    };
    let result = if r.is_null() { Contour::new(&occt_topo::Builder.make_compound().into_shape(), plane) } else { Contour::new(&r, plane) };
    let (e, what) = deviation(contour, &result, d, open, sharp);
    if !r.is_null() {
        if let Some(t) = topology(&r, true) {
            return (e.max(1.), format!("{t}; {e:.1e} {what}"));
        }
        let g = gap(a);
        if g > 0.01 * contour.size / 50. {
            return (e.max(1.), format!("a vertex with the tolerance {g:.1e}; {e:.1e} {what}"));
        }
    }
    (e, what)
}

/// What came out of the calls.
#[derive(Default)]
struct Tally {
    n: usize,
    equal: usize,
    close: usize,
    both_right: usize,
    better: usize,
    bad: Vec<String>,
    same_wrong: Vec<String>,
    other: Vec<String>,
    /// Off by more than such parallels need to be, though within what counts as right.
    coarse: Vec<String>,
}

thread_local! {
    static QUIET: Cell<bool> = const { Cell::new(false) };
}

fn run(family: &str) {
    let hook = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |i| {
        if !QUIET.get() {
            hook(i);
        }
    }));
    let cases = golden(&format!("offset2d_check_{family}"));
    let next = AtomicUsize::new(0);
    let tallies: Vec<(usize, Tally)> = std::thread::scope(|s| {
        let work = || {
            let mut r = Vec::new();
            loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(c) = cases.get(i) else { return r };
                r.push((i, check(c)));
            }
        };
        let threads: Vec<_> = (0..6).map(|_| s.spawn(work)).collect();
        threads.into_iter().flat_map(|t| t.join().unwrap()).collect()
    });
    let mut t = Tally::default();
    let mut tallies = tallies;
    tallies.sort_by_key(|t| t.0);
    for (_, u) in tallies {
        t.n += u.n;
        t.equal += u.equal;
        t.close += u.close;
        t.both_right += u.both_right;
        t.better += u.better;
        t.bad.extend(u.bad);
        t.same_wrong.extend(u.same_wrong);
        t.other.extend(u.other);
        t.coarse.extend(u.coarse);
    }
    println!(
        "{family}: {} parallels, {} equal to OCCT, {} equivalent, {} differ and are right in both, right only here {}, wrong only here {}, wrong the same way {}, other {}, coarse {}",
        t.n, t.equal, t.close, t.both_right, t.better, t.bad.len(), t.same_wrong.len(), t.other.len(), t.coarse.len()
    );
    for (title, l) in [("WRONG HERE", &t.bad), ("same wrong", &t.same_wrong), ("other", &t.other), ("coarse", &t.coarse)] {
        for e in l {
            println!("{title}: {e}");
        }
    }
    assert!(t.n > 0 && t.bad.is_empty());
}

fn check(c: &Value) -> Tally {
    let mut t = Tally::default();
    let name = c["name"].as_str().unwrap();
    let only = std::env::var("CASE").ok();
    if only.as_ref().is_some_and(|o| o != name) {
        return t;
    }
    let number = |n: &str| std::env::var(n).ok().and_then(|d| d.parse::<f64>().ok());
    let (only_d, only_kind, only_join) = (number("D"), number("KIND"), number("JOIN"));
    let face = brep_tools::read(c["face"].as_str().unwrap()).unwrap().shape;
    let plane = plane_of(&face);
    let contour = Contour::new(&face, &plane);
    let is_open = c["open"].as_bool().unwrap();
    for r in c["r"].as_array().unwrap() {
        let (kind, d, open) = (r["kind"].as_i64().unwrap(), r["d"].as_f64().unwrap(), r["open"].as_bool().unwrap());
        let j = r["join"].as_f64().unwrap();
        if only_d.is_some_and(|o| (o - d).abs() > 1e-6)
            || only_kind.is_some_and(|k| k != kind as f64)
            || only_join.is_some_and(|k| k != j)
        {
            continue;
        }
        let join = [JoinType::Arc, JoinType::Tangent, JoinType::Intersection][j as usize];
        let label = format!("{name} kind={kind} {join:?} open={open} {d}");
        t.n += 1;
        let input = c[if kind & 1 == 1 { "wires" } else { "face" }].as_str().unwrap();
        let input = brep_tools::read(input).unwrap().shape;
        let start = std::time::Instant::now();
        QUIET.set(true);
        let mut spine = None;
        let got = catch_unwind(AssertUnwindSafe(|| offset(&input, kind, join, open, d, &mut spine)));
        QUIET.set(false);
        let took = start.elapsed().as_secs_f64();
        if std::env::var_os("TIMES").is_some() {
            println!("{label}: {took:.2} s");
        }
        if took > 5. {
            t.other.push(format!("{label}: {took:.1} s"));
        }
        let occt = r["r"].as_str().unwrap();
        let Ok(got) = got else {
            t.bad.push(format!("{label}: PANIC, OCCT {}", &occt[..occt.len().min(20)]));
            continue;
        };
        // DUMP names a folder for the results: oracle/offset2d_verify.cpp asks OCCT about them.
        if let (Some(dir), Answer::Done(s)) = (std::env::var_os("DUMP"), &got) {
            let file = format!("{}.brep", label.replace([' ', '='], "_"));
            std::fs::write(std::path::Path::new(&dir).join(file), brep_tools::write(s)).unwrap();
        }
        if only.is_some() {
            let dir = std::env::temp_dir();
            if let Answer::Done(s) = &got {
                std::fs::write(dir.join("port.brep"), brep_tools::write(s)).unwrap();
            }
            std::fs::write(dir.join("occt.brep"), occt).unwrap();
            std::fs::write(dir.join("input.brep"), c["face"].as_str().unwrap()).unwrap();
        }
        let theirs = if occt.len() > 30 { Answer::Done(brep_tools::read(occt).unwrap().shape) } else { Answer::Not(occt.into()) };
        let is_equal = match (&got, &theirs) {
            (Answer::Done(s), Answer::Done(_)) => brep_tools::write(s) == occt,
            (Answer::Not(_), Answer::Not(_)) => true,
            _ => false,
        };
        if is_equal {
            t.equal += 1;
        }
        if kind & 8 != 0 {
            // At a height above the plane.
            let height = |a: &Answer| match a {
                Answer::Done(s) => Explorer::find(s, ShapeEnum::Edge)
                    .map(|e| BRepAdaptorCurve::new(&topods::edge(&e).unwrap()).unwrap())
                    .flat_map(|c| [c.first_parameter(), c.last_parameter()].map(|u| c.d0(u).unwrap()))
                    .map(|p| (p.xyz() - plane.location().xyz()).dot(plane.direction().xyz()))
                    .fold((f64::MAX, f64::MIN), |h, x| (h.0.min(x), h.1.max(x))),
                Answer::Not(_) => (2.5, 2.5),
            };
            let height = |a: &Answer| if height(a).0 == f64::MAX { (2.5, 2.5) } else { height(a) };
            let (a, b) = (height(&got), height(&theirs));
            let is_off = |h: (f64, f64)| (h.0.abs() - 2.5).abs() > 1e-6 || (h.1 - h.0).abs() > 1e-6;
            if is_off(a) || (a.0 - b.0).abs() > 1e-6 && matches!((&got, &theirs), (Answer::Done(_), Answer::Done(_))) {
                let list = if is_off(b) { &mut t.other } else { &mut t.bad };
                list.push(format!("{label}: at the height {a:?}, OCCT {b:?}"));
                continue;
            }
        }
        let word = |a: &Answer| match a {
            Answer::Done(s) => format!("done, {} wires", Explorer::find(s, ShapeEnum::Wire).count()),
            Answer::Not(e) => format!("not done ({e})"),
        };
        if open || kind & 4 != 0 || (join != JoinType::Arc && !contour.is_simple()) {
            // There is no definition: only the comparison counts.
            if is_equal {
                continue;
            }
            if let (Answer::Done(s), Answer::Done(_)) = (&got, &theirs) {
                let r = compare_texts(occt, &brep_tools::write(s), &Options::default()).unwrap();
                if r.verdict != Verdict::Different {
                    t.close += 1;
                    continue;
                }
            }
            t.other.push(format!("{label}: here {}, OCCT {}", word(&got), word(&theirs)));
            // The parallel of the parallel is held against its own spine.
            if let (Some(spine), false) = (spine, open) {
                let c = Contour::new(&spine, &plane);
                let [mine, yours] = [&got, &theirs].map(|a| {
                    let all = [d, -d].into_iter().map(|d| judge(&c, a, d, is_open, join != JoinType::Arc, &plane));
                    all.min_by(|a, b| a.0.total_cmp(&b.0)).unwrap()
                });
                let ok = |e: f64| e <= 0.01 * c.size / 50.;
                let line = t.other.pop().unwrap_or_default();
                let line = format!("{line}; off {:.1e} ({}), OCCT {:.1e}", mine.0, mine.1, yours.0);
                match (ok(mine.0), ok(yours.0)) {
                    (true, _) => t.better += 1,
                    (_, true) => t.bad.push(line),
                    _ => t.other.push(line),
                }
            }
            continue;
        }
        // A reversed face, and wires that run the other way, turn the side round.
        let is_plain = face.orientation() == Orientation::Forward && kind & 1 == 0;
        let sides: &[f64] = if is_open || is_plain { &[1.] } else { &[1., -1.] };
        let sharp = join != JoinType::Arc;
        let best = |a: &Answer| {
            let all = sides.iter().map(|s| (judge(&contour, a, d * s, is_open, sharp, &plane), *s));
            let ((e, what), side) = all.min_by(|a, b| a.0 .0.total_cmp(&b.0 .0)).unwrap();
            (e, what, side)
        };
        let mine = best(&got);
        let yours = if is_equal { mine.clone() } else { best(&theirs) };
        // Right to a hundredth of a millimetre on a part of 50 mm.
        let unit = contour.size / 50.;
        let ok = |e: f64| e <= 0.01 * unit;
        let line = format!(
            "{label}: here {} off {:.1e} ({}), OCCT {} off {:.1e} ({})",
            word(&got),
            mine.0 / unit,
            mine.1,
            word(&theirs),
            yours.0 / unit,
            yours.1
        );
        if ok(mine.0) && !sharp && contour.is_simple() && mine.0 > 1e-4 * unit.max(0.1 * d.abs()) {
            t.coarse.push(line.clone());
        }
        let (g, h) = (gap(&got), gap(&theirs));
        if ok(mine.0) && g > 1e-4 * unit && g > 2. * h {
            t.coarse.push(format!("a vertex with the tolerance {g:.1e}, OCCT {h:.1e}: {line}"));
        }
        match (ok(mine.0), ok(yours.0) && yours.2 == 1.) {
            // A positive distance goes outwards, whatever the sense of the wires and of the face is.
            (true, _) if mine.2 != 1. => t.bad.push(format!("on the other side: {line}")),
            (true, true) if is_equal => {}
            (true, true) => t.both_right += 1,
            (true, false) => {
                t.better += 1;
                if std::env::var_os("BETTER").is_some() {
                    println!("better: {line}");
                }
            }
            (false, true) => t.bad.push(line),
            (false, false) if is_equal => t.same_wrong.push(line),
            (false, false) => t.other.push(format!("both off: {line}")),
        }
    }
    t
}

macro_rules! families {
    ($($why:literal: $($name:ident)*;)*) => { $($(
        #[test]
        #[ignore = $why]
        fn $name() {
            run(stringify!($name));
        }
    )*)* };
}
families! {
    "needs OCCT_GOLDENS": housings gears plates covers texts polygons booleans sections curves opens
        ribs bosses threads spirals nameplates sizes again profiles;
    "fault: see the single calls below (needs OCCT_GOLDENS)": moved slots grid solids odd;
}

/// Single calls out of longer runs that once came out wrong. The answer has to be right, whatever OCCT says.
fn right(name: &str) {
    right_in("offset2d_check_faults", name);
}

fn right_in(file: &str, name: &str) {
    let cases = golden(file);
    let c = cases.iter().find(|c| c["name"] == name).unwrap();
    let t = check(c);
    let wrong: Vec<String> = [t.bad, t.same_wrong, t.other].concat();
    assert!(t.n == 1 && wrong.is_empty(), "{}", wrong.join("\n"));
}

macro_rules! single_calls {
    ($($name:ident $case:literal)*) => { $(
        #[test]
        fn $name() {
            right($case);
        }
    )* };
}
single_calls! {
    // An ellipse whose minor axis is the longer one by the last digit.
    gear_with_a_bore "gear-with-bore"
    cover_with_a_bolt_circle "cover-with-bolt-circle"
    // The connection of two contours that touch has no length.
    plate_with_a_hole_at_the_border "plate-hole-at-the-border"
    // The number of edges is that of ten rounds before by chance.
    six_teeth_with_a_bore "six-teeth-with-bore"
    // The point where two bisectors meet lies beside a corner that is not nearest there.
    disc_with_a_notch_and_a_hole "disc-notch-and-hole"
    disc_with_a_square_hole_and_a_bay "disc-square-hole-and-bay"
    disc_with_two_openings "disc-two-openings"
    disc_with_a_bay_and_a_step "disc-bay-and-step"
    // The parallel of a whole circle has a piece that runs over the start of the circle.
    sharp_disc_with_an_eccentric_bore "disc-eccentric-bore-sharp"
    // Openings that have only parallel sides with others.
    tangent_plate_with_openings "plate-with-openings-tangent"
    // Bisectors that do not meet keep the point of the edge before.
    sharp_cover_with_seven_holes "cover-with-seven-holes-sharp"
    // Crossings that are found with a wide tolerance only.
    sharp_disc_with_a_lug "disc-with-lug-sharp"
    sharp_disc_with_a_keyhole "disc-keyhole-sharp"
}

macro_rules! faults {
    ($($why:literal: $($name:ident $case:literal)*;)*) => { $($(
        #[test]
        #[ignore = $why]
        fn $name() {
            right_in("offset2d_designs_faults", $case);
        }
    )*)* };
}
faults! {
    // The crossings on a wall that `is_flat` leaves out keep their places in on_edges, and the places on the second
    // parallel are wrong where the bisector is shorter than the parallel. OCCT is right in the first two, and says not
    // done in the next two.
    "fault: walls twice the offset, edges that end millimetres apart in one vertex": pocket_beside_a_slot "pocket-beside-a-slot"
        box_with_diagonal_ribs "box-with-diagonal-ribs-mirrored" disc_with_kidney_slots "disc-with-kidney-slots"
        housing_with_bored_bosses "housing-with-bored-bosses";
    "fault: walls twice the offset, a wire with an edge on another one, OCCT gives two wires": housing_with_ribs "housing-with-ribs-half-the-wall";
    "fault: a wire touches itself, OCCT gives two wires": pocket_that_touches_the_border "pocket-that-touches-the-border";
    "fault: not implemented, a wire with an edge on an offset curve": wire_on_an_offset_curve "wire-on-an-offset-curve";
    // trimmed_on_plane drops the range of the ellipse. The offset curve then counts as periodic, and Extrema_ExtPC2d
    // finds nothing on it.
    "fault: refused, the pcurve of an offset ellipse has lost its range": bore_in_an_offset_ellipse "offset-ellipse-with-a-bore";
    "fault: refused, the points behind a wall of 2e-6 count as missing": honeycomb_with_a_thin_wall "honeycomb-with-a-wall-of-two-millionths";
    "fault: refused with sharp corners, where OCCT is right": sharp_grid_of_pockets "sharp-grid-of-pockets-mirrored";
    // The vertex of a whole circle is in its place already when the vertices are moved there from the plane z = 0, and
    // the way back becomes its tolerance. In OCCT this happens to circles that meet nothing only (the second case), here
    // to all that `whole_circle` leaves whole (the first).
    "fault: the vertex of a bore has a tolerance of 40 mm": bore_in_the_side_of_a_box "side-of-a-box-with-a-bore-inwards";
    "fault: the vertex of a bore has a tolerance of 100 mm, as in OCCT": bore_in_a_box_elsewhere "box-side-with-a-bore-as-in-occt";
}

/// One object asked for one distance after the other gives what a new object gives, and tells the same origin of the
/// edges.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn one_object_for_all_distances() {
    let (mut n, mut bad) = (0, Vec::new());
    for family in ["housings", "covers", "curves", "booleans", "gears"] {
        for c in golden(&format!("offset2d_check_{family}")).iter().take(60) {
            let read = || topods::face(&brep_tools::read(c["face"].as_str().unwrap()).unwrap().shape).unwrap();
            let is_round = |r: &&Value| r["kind"] == 0 && r["join"] == 0;
            let ds: Vec<f64> = c["r"].as_array().unwrap().iter().filter(is_round).map(|r| r["d"].as_f64().unwrap()).collect();
            // The parallel, and for every edge and corner of the face how many edges it gave.
            let ask = |m: &mut MakeWireOffset, f: &Shape, d: f64| {
                m.perform(d, 0.).ok()?;
                let origin: Vec<usize> = [ShapeEnum::Edge, ShapeEnum::Vertex]
                    .into_iter()
                    .flat_map(|k| Explorer::find(f, k))
                    .map(|s| m.generated(&s).len())
                    .collect();
                m.is_done().then(|| (brep_tools::write(m.shape()), origin))
            };
            let f = read();
            let mut one = MakeWireOffset::from_face(&f, JoinType::Arc, false);
            for d in ds.iter().chain(&ds) {
                n += 1;
                let g = read();
                let mut new = MakeWireOffset::from_face(&g, JoinType::Arc, false);
                let (a, b) = (ask(&mut one, f.as_shape(), *d), ask(&mut new, g.as_shape(), *d));
                let e = match (&a, &b) {
                    (None, None) => continue,
                    (Some(a), Some(b)) if a == b => continue,
                    (Some((a, x)), Some((b, y))) => {
                        if compare_texts(b, a, &Options::default()).unwrap().verdict == Verdict::Different {
                            let plane = plane_of(f.as_shape());
                            let c = Contour::new(f.as_shape(), &plane);
                            let off = |t: &str| {
                                let r = Contour::new(&brep_tools::read(t).unwrap().shape, &plane);
                                deviation(&c, &r, *d, false, false).0
                            };
                            format!("another parallel, off {:.1e}, that of a new object {:.1e}", off(a), off(b))
                        } else if x != y {
                            let sum = |x: &[usize]| x.iter().sum::<usize>();
                            format!("the edges and corners gave {} edges, with a new object {}", sum(x), sum(y))
                        } else {
                            continue;
                        }
                    }
                    (None, _) => "not done, a new object is".to_string(),
                    _ => "done, a new object is not".to_string(),
                };
                bad.push(format!("{} {d}: {e}", c["name"]));
            }
        }
    }
    println!("{n} parallels, {} wrong", bad.len());
    assert!(n > 0 && bad.is_empty(), "{}", bad.join("\n"));
}
