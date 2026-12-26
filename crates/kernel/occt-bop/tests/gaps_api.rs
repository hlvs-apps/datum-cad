// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The tools around the booleans against OCCT, each with its result, its warnings and its history:
//! BRepAlgoAPI_Defeaturing (`oracle/gaps_defeature.cpp`), BOPAlgo_CellsBuilder (`oracle/gaps_cells.cpp`),
//! BRepAlgoAPI_BuilderAlgo::SimplifyResult (`oracle/gaps_simplify.cpp`), BRepAlgoAPI_Section with whole planes, cylinders
//! and spheres (`oracle/gaps_section.cpp`), BOPAlgo_MakePeriodic and BOPAlgo_MakeConnected (`oracle/gaps_periodic.cpp`).
mod same_body;

use occt_bop::{
    BooleanOperation, BopReport, CellsBuilder, Defeaturing, MakeConnected, MakePeriodic, Operation, PeriodicityParams, SectionApi,
};
use occt_bopds::GlueEnum;
use occt_brepbuilder::MakeVertex;
use occt_brepextrema::DistShapeShape;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::{CylindricalSurface, GeomCurve, HSurface, SphericalSurface, Surface};
use occt_gp::{Ax3, Dir, Lin, Pln, Pnt};
use occt_shapediff::{compare, read_text, Options, Verdict};
use occt_testkit::golden;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{top_exp, Edge, Explorer, IndexedMapOfShape, Shape, ShapeEnum, Vertex};
use serde_json::Value;

/// What a tool says of one shape: its modified and its generated shapes, and whether it is deleted.
type Said<'a> = (&'a [Shape], &'a [Shape], bool);

/// The history of the shapes of `inputs`, as the oracles write it.
fn history<'a>(result: &Shape, inputs: &[Shape], of: impl Fn(&Shape) -> Said<'a>) -> String {
    let mut r = IndexedMapOfShape::new();
    top_exp::map_shapes_all(result, &mut r, true, true);
    let mut o = String::new();
    for input in inputs {
        let mut all = IndexedMapOfShape::new();
        top_exp::map_shapes_all(input, &mut all, true, true);
        for s in all.iter() {
            o.push(';');
            let (modified, generated, deleted) = of(s);
            for (k, l) in [('m', modified), ('g', generated)] {
                if !l.is_empty() {
                    o.push(k);
                    l.iter().for_each(|x| o += &format!("{},", r.find_index(x)));
                }
            }
            if deleted {
                o.push('d');
            }
        }
    }
    o
}

/// The numbers in each list sorted: OCCT merges histories in the order of addresses in memory.
fn sorted(history: &str) -> Vec<Vec<(char, Vec<usize>)>> {
    let lists = |shape: &str| {
        let starts: Vec<usize> = shape.match_indices(['m', 'g', 'd']).map(|(i, _)| i).chain([shape.len()]).collect();
        starts.windows(2).map(|w| {
            let mut n: Vec<usize> = shape[w[0] + 1..w[1]].split_terminator(',').map(|x| x.parse().unwrap()).collect();
            n.sort();
            (shape[w[0]..].chars().next().unwrap(), n)
        }).collect()
    };
    history.split(';').map(lists).collect()
}

/// Do two histories name the same shapes: by their numbers, or, where the results `theirs` and `here` number them in another
/// order, by their places?
fn same_history(history: &str, of_occt: &str, theirs: &Shape, here: &Shape) -> bool {
    let (ours, mut occt) = (sorted(history), sorted(of_occt));
    if ours == occt {
        return true;
    }
    let Some(to) = same_body::places(theirs, here) else { return false };
    for n in occt.iter_mut().flatten().map(|(_, n)| n) {
        n.iter_mut().for_each(|x| *x = to[*x]);
        n.sort();
    }
    ours == occt
}

/// Where a ball touches a wall but for rounding, OCCT's result has a hole of 1e-6 mm (DEPARTURES.md, `rounding`). Is that
/// all that sets the two apart?
fn has_a_tiny_hole(theirs: &Shape, ours: &Shape) -> bool {
    let tiny = |s: &Shape| {
        let mut m = IndexedMapOfShape::new();
        top_exp::map_shapes(s, ShapeEnum::Edge, &mut m);
        m.iter().filter(|e| occt_gprop::brep_gprop::linear_properties(e, false).is_ok_and(|l| l.mass() > 0.0 && l.mass() < 1e-4)).count()
    };
    let near = |of: &dyn Fn(&Shape) -> f64| (of(theirs) / of(ours) - 1.0).abs() < 1e-9;
    tiny(theirs) > tiny(ours)
        && near(&|s| occt_gprop::volume_properties(s, false, false).unwrap().mass())
        && near(&|s| occt_gprop::surface_properties(s, false).unwrap().mass())
}

/// How the shape, the warnings or the history differ from those of the case.
fn difference(c: &Value, result: &Shape, report: &BopReport, history: &str) -> Option<String> {
    let theirs = c["result"].as_str().map(|t| read_text(t).unwrap());
    if theirs.as_ref().is_some_and(|t| !report.has_errors() && has_a_tiny_hole(t, result)) {
        return None;
    }
    if let Some(d) = other_shape(c, result, report) {
        let other = theirs.as_ref().filter(|_| !report.has_errors()).map(|t| same_body::other_body(t, result));
        if other != Some(None) {
            return Some(format!("{d}\n    {}", other.flatten().unwrap_or_default()));
        }
    }
    other_report(c, result, report, history)
}

/// (OCCT warns of a pair of shapes whose crossing it did not find; where the body is right all the same, less to warn of is
/// no fault.)
fn other_report(c: &Value, result: &Shape, report: &BopReport, history: &str) -> Option<String> {
    if report.warnings().len() as u64 > c["warnings"].as_u64().unwrap() {
        return Some(format!("{} warnings of OCCT, here {}", c["warnings"], kinds(report.warnings())));
    }
    if report.has_errors() {
        return None;
    }
    let of_occt = c["history"].as_str().unwrap();
    let is_same = same_history(history, of_occt, &read_text(c["result"].as_str().unwrap()).unwrap(), result);
    (!is_same).then(|| format!("history\n    {history}\n    {of_occt}"))
}

fn kinds(l: &[occt_bop::BopAlert]) -> String {
    l.iter().map(|e| [e.kind.as_str(), e.why.as_deref().unwrap_or_default()].join(" ")).collect::<Vec<_>>().join(" ")
}

fn other_shape(c: &Value, result: &Shape, report: &BopReport) -> Option<String> {
    let Some(theirs) = c["result"].as_str() else {
        return (!report.has_errors()).then(|| "OCCT refused".into());
    };
    if report.has_errors() {
        return Some(format!("refused, {}", kinds(report.errors())));
    }
    let ours = occt_topo::brep_tools::write(result);
    let r = compare(&read_text(theirs).unwrap(), &read_text(&ours).unwrap(), &Options::default());
    (r.verdict == Verdict::Different).then(|| r.text().lines().take(12).collect::<Vec<_>>().join("\n    "))
}

fn check(name: &str, run: impl Fn(&Value) -> Option<String>) {
    let cases = golden(name);
    let bad: Vec<String> = cases.iter().filter_map(|c| run(c).map(|d| format!("{}: {d}", c["name"].as_str().unwrap()))).collect();
    assert!(!cases.is_empty() && bad.is_empty(), "{} of {} differ:\n{}", bad.len(), cases.len(), bad.join("\n"));
}

fn defeaturing(c: &Value) -> Option<String> {
    let s = read_text(c["brep"].as_str().unwrap()).unwrap();
    let mut faces = IndexedMapOfShape::new();
    top_exp::map_shapes(&s, ShapeEnum::Face, &mut faces);
    let mut d = Defeaturing::new();
    d.set_shape(s.clone());
    d.add_faces_to_remove(c["remove"].as_array().unwrap().iter().map(|i| faces.find_key(i.as_u64().unwrap() as usize).clone()));
    d.build();
    if c["name"] == "115+ball-round" && !d.report().has_errors() && !d.report().has_warnings() {
        // A round corner is taken away, and two rounded edges end 0.004 mm above the plane that they touch. The circle in
        // which the corner's wall meets the plane stays in ours: the plane has two faces that belong together, a triangle
        // of 0.16 mm and the rest. The body is the same.
        let theirs = read_text(c["result"].as_str().unwrap()).unwrap();
        let same_area = (same_body::area(&theirs) / same_body::area(d.shape()) - 1.0).abs() < 1e-8;
        assert_eq!((same_body::counts(&theirs)[1], same_body::counts(d.shape())[1], same_area), (19, 20, true));
        return same_body::other_volume(same_body::volume(&theirs), d.shape());
    }
    difference(c, d.shape(), d.report(), &history(d.shape(), &[s], |s| (d.modified(s), d.generated(s), d.is_deleted(s))))
}

fn arguments(c: &Value) -> Vec<Shape> {
    c["args"].as_array().unwrap().iter().map(|t| read_text(t.as_str().unwrap()).unwrap()).collect()
}

fn simplified(c: &Value) -> Option<String> {
    let args = arguments(c);
    let mut b = BooleanOperation::new();
    b.set_arguments(args[..1].to_vec());
    b.set_tools(args[1..].to_vec());
    b.set_non_destructive(true);
    b.set_fuzzy_value(c["fuzzy"].as_f64().unwrap());
    b.set_glue([GlueEnum::Off, GlueEnum::Shift, GlueEnum::Full][c["glue"].as_u64().unwrap() as usize]);
    b.set_operation([Operation::Common, Operation::Fuse, Operation::Cut][c["op"].as_u64().unwrap() as usize]);
    b.build();
    if let Err(e) = b.simplify_result(c["edges"].as_bool().unwrap(), c["faces"].as_bool().unwrap(), 1e-12) {
        return Some(format!("{e}"));
    }
    let differs = difference(c, b.shape(), b.report(), &history(b.shape(), &args, |s| (b.modified(s), b.generated(s), b.is_deleted(s))));
    let Some(theirs) = c["result"].as_str().map(|t| read_text(t).unwrap()) else { return differs };
    if b.report().has_errors() {
        return if is_right_apart(c, &args) { None } else { differs };
    }
    if has_a_tiny_hole(&theirs, b.shape()) {
        return differs;
    }
    if differs.is_some() && (is_simpler(&theirs, b.shape()) || is_thinner_than_can_be_told(&theirs, b.shape())) {
        return None;
    }
    differs.or_else(|| {
        let mut r = IndexedMapOfShape::new();
        top_exp::map_shapes_all(b.shape(), &mut r, true, true);
        let ours: String = b.section_edges().iter().map(|e| format!("{},", r.find_index(e))).collect();
        let of_occt = c["section"].as_str().unwrap();
        let is_same = ours == of_occt || same_history(&format!("m{ours}"), &format!("m{of_occt}"), &theirs, b.shape());
        (!is_same).then(|| format!("section edges {ours} for {of_occt}"))
    })
}

/// One argument holds two solids that run through each other, which is no argument for OCCT nor for us (it gives nothing, we
/// refuse). With each solid as an argument of its own, as datum gives them, the result is a body with the volume that the
/// solids and what they share add up to.
fn is_right_apart(c: &Value, args: &[Shape]) -> bool {
    let solids = |s: &Shape| {
        let mut all = IndexedMapOfShape::new();
        top_exp::map_shapes(s, ShapeEnum::Solid, &mut all);
        (1..=all.extent()).map(|i| all.find_key(i).clone()).collect::<Vec<Shape>>()
    };
    let run = |operation: Operation, a: &[Shape], b: &[Shape]| {
        let mut x = BooleanOperation::new();
        x.set_arguments(a.to_vec());
        x.set_tools(b.to_vec());
        x.set_non_destructive(true);
        x.set_operation(operation);
        x.build();
        x.shape().clone()
    };
    let (two, tool) = (solids(&args[0]), solids(&args[1]));
    let ([a, b], [_]) = (&two[..], &tool[..]) else { return false };
    let volume = same_body::volume;
    let both = run(Operation::Common, std::slice::from_ref(a), std::slice::from_ref(b));
    let shared = |s: &Shape| volume(&run(Operation::Common, std::slice::from_ref(s), &tool));
    let (all, common) = (volume(a) + volume(b) - volume(&both), shared(a) + shared(b) - shared(&both));
    let (operation, right) = match c["op"].as_u64().unwrap() {
        0 => (Operation::Common, common),
        1 => (Operation::Fuse, all + volume(&tool[0]) - common),
        _ => (Operation::Cut, all - common),
    };
    let ours = run(operation, &two, &tool);
    volume(&both) > same_body::VOLUME && same_body::is_valid(&ours) && same_body::other_volume(right, &ours).is_none()
}

/// The same body in fewer faces and edges: more of the pieces of one surface were joined than OCCT joins.
fn is_simpler(theirs: &Shape, ours: &Shape) -> bool {
    let (a, b) = (same_body::counts(theirs), same_body::counts(ours));
    let same = same_body::other_volume(same_body::volume(theirs), ours).is_none();
    same && (same_body::area(theirs) / same_body::area(ours) - 1.0).abs() < 1e-8 && a[0] == b[0] && (1..4).all(|k| b[k] < a[k])
}

/// A body cut by its own copy a hair beside it: what is left is thinner than any volume that is asked for here. OCCT takes
/// it for nothing, or for pieces of it.
fn is_thinner_than_can_be_told(theirs: &Shape, ours: &Shape) -> bool {
    [theirs, ours].iter().all(|s| (0.0..same_body::VOLUME).contains(&same_body::volume(s))) && same_body::is_valid(ours)
}

fn section(c: &Value) -> Option<String> {
    let s = read_text(c["brep"].as_str().unwrap()).unwrap();
    let body = s.clone();
    let x: Vec<f64> = c["at"].as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
    let (o, d) = (Pnt::new(x[0], x[1], x[2]), Dir::new(x[3], x[4], x[5]).unwrap());
    let frame = Ax3::from_pnt_dir(o, d);
    let made = match c["kind"].as_u64().unwrap() {
        0 => SectionApi::with_plane(s, &Pln::from_pnt_dir(o, d), false),
        1 => SectionApi::with_surface(s, &HSurface::new(Surface::Cylinder(CylindricalSurface::new(frame, x[6]).unwrap())), false),
        _ => SectionApi::with_surface(s, &HSurface::new(Surface::Sphere(SphericalSurface::new(frame, x[6]).unwrap())), false),
    };
    let mut b = match made {
        Ok(b) => b,
        Err(e) => return Some(format!("{e}")),
    };
    b.set_approximation(true);
    b.set_non_destructive(true);
    b.build();
    let tool = |p: &Pnt| match c["kind"].as_u64().unwrap() {
        0 => Pln::from_pnt_dir(o, d).distance(p),
        1 => (Lin::from_pnt_dir(o, d).distance(p) - x[6]).abs(),
        _ => (p.distance(&o) - x[6]).abs(),
    };
    other_shape(c, b.shape(), b.report()).and_then(|why| {
        let Some(theirs) = c["result"].as_str().map(|t| read_text(t).unwrap()) else { return Some(why) };
        other_lines(&theirs, b.shape(), |p| tool(p).max(distance(p, &body))).map(|w| format!("{w}\n    {why}"))
    })
}

fn distance(p: &Pnt, s: &Shape) -> f64 {
    let v = MakeVertex::new(p).into_shape();
    DistShapeShape::new(&v, s, ExtFlag::MinMax, ExtAlgo::Grad, 1).unwrap().value().unwrap()
}

/// Another curve of the same line is right too, where every place of it is as near to both shapes (`off`) as OCCT's line is,
/// or within 1e-7. Each edge and vertex of OCCT has to be there, at its place within the tolerances.
fn other_lines(theirs: &Shape, ours: &Shape, off: impl Fn(&Pnt) -> f64) -> Option<String> {
    let parts = |s: &Shape, kind: ShapeEnum| {
        let mut m = IndexedMapOfShape::new();
        top_exp::map_shapes(s, kind, &mut m);
        m
    };
    for kind in [ShapeEnum::Vertex, ShapeEnum::Edge] {
        let (a, b) = (parts(theirs, kind), parts(ours, kind));
        if a.extent() > b.extent() {
            return Some(format!("{} of {kind:?} for {}", b.extent(), a.extent()));
        }
        let is_pole = |s: &Shape| kind == ShapeEnum::Edge && brep_tool::degenerated(&Edge::from_shape_unchecked(s.clone()));
        let places = |s: &Shape| -> (Vec<Pnt>, f64) {
            if kind == ShapeEnum::Vertex {
                let v = Vertex::from_shape_unchecked(s.clone());
                return (vec![brep_tool::pnt(&v)], brep_tool::tolerance_vertex(&v));
            }
            let e = Edge::from_shape_unchecked(s.clone());
            let (curve, from, to) = brep_tool::curve_transformed(&e).unwrap();
            // (Beside an end only the tolerance of its vertex holds.)
            let ends: Vec<Vertex> = parts(s, ShapeEnum::Vertex).iter().map(|v| Vertex::from_shape_unchecked(v.clone())).collect();
            let tolerance = ends.iter().map(brep_tool::tolerance_vertex).fold(brep_tool::tolerance_edge(&e), f64::max);
            // (The pole of a ball is an edge without a curve.)
            let Some(curve) = curve else { return (vec![brep_tool::pnt(&ends[0])], tolerance) };
            ((0..=16).map(|i| curve.d0(from + (to - from) * i as f64 / 16.0).unwrap()).collect(), tolerance)
        };
        let all = |m: &IndexedMapOfShape| -> Vec<(Shape, Vec<Pnt>, f64)> {
            m.iter().map(|s| (s.clone(), places(s))).map(|(s, (at, t))| (s, at, t)).collect()
        };
        let (theirs, mut left) = (all(&a), all(&b));
        let most = |l: &[Pnt]| l.iter().map(&off).fold(0.0, f64::max);
        let distance = |p: &Pnt, s: &Shape| if is_pole(s) { p.distance(&places(s).0[0]) } else { distance(p, s) };
        let near = |(s, at, t): &(Shape, Vec<Pnt>, f64), (q, points, u): &(Shape, Vec<Pnt>, f64), more: f64| {
            let room = t + u + more + 1e-7;
            points.iter().all(|p| distance(p, s) < room) && at.iter().all(|p| distance(p, q) < room)
        };
        let mut found: Vec<(Shape, Vec<Pnt>, f64)> = Vec::new();
        for x in &theirs {
            let occt = most(&x.1);
            // (Where OCCT's own line is off, the right one lies beside it, by more the less the shapes lean there.)
            let more = if occt > 1e-7 { 20.0 * occt } else { 0.0 };
            let Some(n) = left.iter().position(|y| near(x, y, more)) else {
                return Some(format!("nothing at the place of {kind:?} {:?} to {:?} of OCCT, {occt:e} off", x.1[0], x.1[x.1.len() - 1]));
            };
            found.push(left.swap_remove(n));
            let mine = most(&found[found.len() - 1].1);
            if mine > 1.001 * occt.max(1e-7) {
                return Some(format!("a line is {mine:e} off both shapes, that of OCCT {occt:e}"));
            }
        }
        // OCCT loses lines. One more is right if it lies on both shapes and is not there twice.
        for x in &left {
            if most(&x.1) > 1e-7 || found.iter().any(|y| near(x, y, 0.0)) {
                return Some(format!("a line that OCCT has not, {:?} to {:?}, {:e} off", x.1[0], x.1[x.1.len() - 1], most(&x.1)));
            }
        }
    }
    None
}

fn numbers(m: &IndexedMapOfShape, l: &[Shape]) -> String {
    l.iter().map(|s| format!("{},", m.find_index(s))).collect()
}

fn periodic(c: &Value) -> Option<String> {
    let args = arguments(c);
    let mut params = PeriodicityParams::default();
    let of = |k: &str, d: usize| c[k][d].as_f64().unwrap();
    let is_periodic = !c["periodic"].as_array().unwrap().is_empty();
    for d in (0..3).filter(|_| is_periodic) {
        params.make_periodic(d as i32, c["periodic"][d].as_bool().unwrap(), of("period", d));
        params.set_trimmed(d as i32, c["trimmed"][d].as_bool().unwrap(), of("first", d));
    }
    let times: Vec<(i32, i32)> =
        c["repeat"].as_array().unwrap().iter().map(|t| (t[0].as_i64().unwrap() as i32, t[1].as_i64().unwrap() as i32)).collect();
    let (mut inputs, mut r) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    args.iter().for_each(|s| top_exp::map_shapes_all(s, &mut inputs, true, true));
    // The shapes of the arguments once each, as the oracle has them.
    let once: Vec<Shape> = inputs.iter().cloned().collect();
    let said = |h: &occt_bop::History, result: &Shape| -> String {
        let mut r = IndexedMapOfShape::new();
        top_exp::map_shapes_all(result, &mut r, true, true);
        let one = |s: &Shape| {
            let part = |k: &str, l: &[Shape]| if l.is_empty() { String::new() } else { format!("{k}{}", numbers(&r, l)) };
            format!(";{}{}{}", part("m", h.modified(s)), part("g", h.generated(s)), if h.is_removed(s) { "d" } else { "" })
        };
        once.iter().map(one).collect()
    };
    let (shape, report, history, twins);
    if c["connected"].as_bool().unwrap() {
        let mut b = MakeConnected::new();
        b.set_arguments(args);
        b.perform();
        if is_periodic {
            b.make_periodic(params);
            times.iter().for_each(|t| b.repeat_shape(t.0, t.1));
        }
        shape = b.periodic_shape().clone();
        top_exp::map_shapes_all(&shape, &mut r, true, true);
        let sides = |s: &Shape| [b.origins(s), b.materials_on_positive_side(s), b.materials_on_negative_side(s)].map(|l| numbers(&inputs, l));
        twins = r.iter().map(|s| { let [o, p, n] = sides(s); format!(";m{o}g{p}d{n}") }).collect::<String>();
        (report, history) = (b.report().clone(), said(b.history(), &shape));
    } else {
        let mut b = MakePeriodic::new();
        b.set_shape(args[0].clone());
        b.params = params;
        b.perform();
        let mut result = b.shape().clone();
        if !b.has_errors() {
            times.iter().for_each(|t| result = b.repeat_shape(t.0, t.1).clone());
        }
        shape = result;
        top_exp::map_shapes_all(&shape, &mut r, true, true);
        twins = r.iter().map(|s| format!(";m{}", numbers(&r, b.twins(s)))).collect::<String>();
        (report, history) = (b.report().clone(), said(b.history(), &shape));
    }
    // After a repetition of a shape that is periodic in two directions, OCCT's twins change from run to run.
    let is = |d: usize| is_periodic && c["periodic"][d].as_bool().unwrap();
    let by_chance = (0..3).filter(|&d| is(d)).count() > 1 && times.iter().any(|&(d, n)| n != 0 && is(d as usize));
    if let Some(answer) = where_occt_is_wrong(c, &shape, &report) {
        return answer;
    }
    difference(c, &shape, &report, &history).or_else(|| {
        let theirs = c["twins"].as_str().unwrap();
        let by_chance = by_chance && !c["connected"].as_bool().unwrap();
        (!report.has_errors() && !by_chance && sorted(&twins) != sorted(theirs)).then(|| format!("twins or sides\n    {twins}\n    {theirs}"))
    })
}

/// OCCT's result is no body although each argument is one: then ours has to be a valid body with the volume that it has by
/// formula. (A blind bore that touches a wall of its block from within: OCCT loses the circle at its end.) With
/// an argument that is no body it is right to refuse. None where OCCT's result has to be ours.
fn where_occt_is_wrong(c: &Value, shape: &Shape, report: &BopReport) -> Option<Option<String>> {
    let args = arguments(c);
    if !args.iter().all(same_body::is_valid) {
        return report.has_errors().then_some(None);
    }
    let theirs = read_text(c["result"].as_str()?).unwrap();
    if same_body::is_valid(&theirs) && same_body::counts(&theirs)[0] > 0 {
        return None;
    }
    if report.has_errors() {
        return Some(Some(format!("refused, {}", kinds(report.errors()))));
    }
    let is_periodic = |d: usize| c["periodic"][d].as_bool() == Some(true);
    let turns = std::f64::consts::PI;
    let right = if (0..3).any(|d| is_periodic(d) && c["trimmed"][d] == false) {
        // The part of the block of 10 x 8 x 6 within one period, less its bores of radius 1.
        match c["name"].as_str().unwrap() {
            "62" | "64" => 10.0 * 8.0 * 4.0 - 2.0 * turns,
            "190" => 10.0 * 8.0 * 4.0 - 4.0 * turns + (192.0 + 120.0) * 4.0 / 6.0,
            "195" => 8.0 * 8.0 * 6.0 - 3.0 * turns,
            _ => return Some(Some("OCCT's result is no body, and the right volume is not known".into())),
        }
    } else {
        // All arguments, as often as they are repeated.
        let times = c["repeat"].as_array().unwrap().iter().filter(|t| is_periodic(t[0].as_u64().unwrap() as usize));
        let copies: f64 = times.map(|t| t[1].as_f64().unwrap().abs() + 1.0).product();
        copies * args.iter().map(same_body::volume).sum::<f64>()
    };
    Some(same_body::other_volume(right, shape))
}

fn cells(c: &Value) -> Option<String> {
    let args = arguments(c);
    let mut b = CellsBuilder::new();
    b.set_arguments(args.clone());
    b.perform();
    let of = |digits: &str| -> Vec<Shape> { digits.chars().filter_map(|d| d.to_digit(10)).map(|i| args[i as usize].clone()).collect() };
    for step in c["steps"].as_array().unwrap() {
        match step.as_str().unwrap().split(' ').collect::<Vec<_>>()[..] {
            ["add", take, avoid, material, update] => b.add_to_result(&of(take), &of(avoid), material.parse().unwrap(), update == "1"),
            ["all", material, update] => b.add_all_to_result(material.parse().unwrap(), update == "1"),
            ["remove", take, avoid] => b.remove_from_result(&of(take), &of(avoid)),
            ["bounds"] => b.remove_internal_boundaries(),
            _ => b.make_containers(),
        }
    }
    let said = history(b.shape(), &args, |s| (b.modified(s), b.generated(s), b.is_deleted(s)));
    let mut has_lost = false;
    let other = other_shape(c, b.shape(), b.report()).and_then(|why| {
        // The same cells with other curves: each line lies on two faces of the arguments, a seam and a pole on one.
        let Some(theirs) = c["result"].as_str().map(|t| read_text(t).unwrap()) else { return Some(why) };
        let faces: Vec<Shape> = args.iter().flat_map(|s| Explorer::find(s, ShapeEnum::Face)).collect();
        let second = |p: &Pnt| {
            let mut far: Vec<f64> = faces.iter().map(|f| distance(p, f)).collect();
            far.sort_by(f64::total_cmp);
            if far[1] < 1e-4 { far[1] } else { far[0] }
        };
        let all = |s: &Shape, kind: ShapeEnum| Explorer::find(s, kind).count();
        let volume = |s: &Shape| occt_gprop::volume_properties(s, true, false).unwrap().mass();
        let (a, b) = (&theirs, b.shape());
        let is_same = [ShapeEnum::Solid, ShapeEnum::Face, ShapeEnum::Edge].iter().all(|k| all(a, *k) == all(b, *k));
        if is_same && (volume(a) - volume(b)).abs() < 1e-3 {
            return other_lines(a, b, second).map(|w| format!("{w}\n    {why}"));
        }
        // OCCT loses cells: then the points that are counted say who is right. (They are true to less than 1 in 100.)
        let (ours, occt, right) = (volume(b), volume(a), counted(c));
        let w = format!("other cells: {ours} mm3, OCCT {occt}, counted {right}");
        if (ours - right).abs() < 0.01 * right && (ours - right).abs() < 0.5 * (occt - right).abs() {
            has_lost = true;
            return None;
        }
        Some(format!("{w}\n    {why}"))
    });
    // (Its report on a wrong result says nothing.)
    other.or_else(|| if has_lost { None } else { other_report(c, b.shape(), b.report(), &said) })
}

/// The volume of what the steps of a case take, counted at points in even steps: no line is needed.
fn counted(c: &Value) -> f64 {
    let args = arguments(c);
    let mut b = occt_bnd::BndBox::default();
    args.iter().for_each(|s| occt_brepbnd::add_snug(s, &mut b).unwrap());
    let (x0, y0, z0, x1, y1, z1) = b.get().unwrap();
    let mut tools: Vec<_> = args.iter().map(|s| occt_classify::brep_class3d::SolidClassifier::new(s).unwrap()).collect();
    let bits = |digits: &str| digits.chars().filter_map(|d| d.to_digit(10)).fold(0u32, |m, d| m | 1 << d);
    // How often a cell is in the result as a solid of its own and inside a merged one, and whether it has a material.
    // Merged cells cannot be taken away any more, and a cell that has a material is not added again.
    let mut cells = vec![(0u32, 0u32, false); 1 << args.len()];
    for step in c["steps"].as_array().unwrap() {
        let words: Vec<_> = step.as_str().unwrap().split(' ').collect();
        let (take, avoid) = if let "add" | "remove" = words[0] { (bits(words[1]), bits(words[2])) } else { (0, 0) };
        let (material, merges) = match words[..] {
            ["add", _, _, material, update] | ["all", material, update] => (material != "0", update == "1"),
            _ => (false, words[0] == "bounds"),
        };
        for (_, cell) in cells.iter_mut().enumerate().skip(1).filter(|(i, _)| *i as u32 & take == take && *i as u32 & avoid == 0) {
            match words[0] {
                "all" => *cell = (1, 0, material),
                "add" if !cell.2 => *cell = (1, cell.1, material),
                "remove" => *cell = (0, cell.1, false),
                _ => {}
            }
        }
        if merges {
            cells.iter_mut().filter(|cell| cell.2).for_each(|cell| *cell = (0, cell.0 + cell.1, true));
        }
    }
    const N: usize = 60;
    let at = |a: f64, b: f64, i: usize| a + (b - a) * (i as f64 + 0.5) / N as f64;
    let mut count = 0;
    for i in 0..N * N * N {
        let p = Pnt::new(at(x0, x1, i % N), at(y0, y1, i / N % N), at(z0, z1, i / N / N));
        let mut cell = 0;
        for (k, s) in tools.iter_mut().enumerate() {
            s.perform(&p, 1e-7).unwrap();
            cell |= usize::from(s.state() == occt_topo::State::In) << k;
        }
        count += cells[cell].0 + cells[cell].1;
    }
    f64::from(count) / (N * N * N) as f64 * (x1 - x0) * (y1 - y0) * (z1 - z0)
}

#[test]
fn features_are_taken_away_as_in_occt() {
    check("gaps_defeature", defeaturing);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_features_are_taken_away_as_in_occt() {
    check("gaps_defeature_many", defeaturing);
}

#[test]
fn cells_are_joined_as_in_occt() {
    check("gaps_cells", cells);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_cells_are_joined_as_in_occt() {
    check("gaps_cells_many", cells);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn results_are_simplified_as_in_occt() {
    check("gaps_simplify", simplified);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_results_are_simplified_as_in_occt() {
    check("gaps_simplify_many", simplified);
}

#[test]
fn whole_planes_and_surfaces_cut_as_in_occt() {
    check("gaps_section", section);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_whole_planes_and_surfaces_cut_as_in_occt() {
    check("gaps_section_many", section);
}

#[test]
fn shapes_are_connected_and_periodic_as_in_occt() {
    check("gaps_periodic", periodic);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_shapes_are_connected_and_periodic_as_in_occt() {
    check("gaps_periodic_many", periodic);
}

/// BRepLib_MakeSolid(CompSolid): two boxes that share a face become one body without it.
#[test]
fn a_compsolid_becomes_one_solid() {
    use occt_brepbuilder::MakeSolid;
    use occt_prim::api::MakeBox;
    use occt_topo::{Builder, CompSolid};
    let of = |a: [f64; 3], b: [f64; 3]| {
        MakeBox::from_corners(&Pnt::new(a[0], a[1], a[2]), &Pnt::new(b[0], b[1], b[2])).solid().unwrap().into_shape()
    };
    let mut glued = occt_bop::BuilderAlgo::new();
    glued.set_arguments(vec![of([0., 0., 0.], [2., 3., 4.]), of([2., 0., 0.], [7., 3., 4.])]);
    glued.build();
    let c = Builder.make_compsolid().into_shape();
    Explorer::find(glued.shape(), ShapeEnum::Solid).for_each(|s| Builder.add(&c, &s).unwrap());
    let m = MakeSolid::from_compsolid(&CompSolid::try_from(c).unwrap()).unwrap();
    let mut faces = IndexedMapOfShape::new();
    top_exp::map_shapes(m.shape(), ShapeEnum::Face, &mut faces);
    let volume = occt_gprop::volume_properties(m.shape(), true, false).unwrap().mass();
    assert_eq!((faces.extent(), m.deleted_faces().len(), (volume - 84.0).abs() < 1e-9), (10, 1, true), "{volume}");
}
