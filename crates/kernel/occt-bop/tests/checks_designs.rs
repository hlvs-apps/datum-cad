// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepCheck_Analyzer, the boxes of BRepBndLib and the self check of BOPAlgo_ArgumentAnalyzer on bodies like those
//! datum makes, whole and broken, in many places and sizes (oracle/checks_designs.cpp, oracle/checks_again.cpp).
#[path = "../../occt-check/tests/common/mod.rs"]
mod common;
use occt_bnd::{BndBox, BndObb};
use occt_bop::{ArgumentAnalyzer, Operation};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbnd::{add, add_obb, add_optimal, Result};
use occt_check::Analyzer;
use occt_classify::fclass2d::FClass2d;
use occt_geom::{CurveType, GeomSurface, SurfaceType};
use occt_gp::{Ax1, Dir, Pnt, Pnt2d, Trsf};
use occt_testkit::{fs, golden};
use occt_topo::brep::tool as bt;
use occt_topo::{top_exp, Edge, Explorer, Face, IndexedMapOfShape, Location, Shape, ShapeEnum, State, Vertex};
use serde_json::Value;

/// The .brep text of a variant: some lines of its body's text replaced.
fn variant(base: &[&str], c: &Value) -> String {
    let (from, to) = (c["from"].as_u64().unwrap() as usize, c["to"].as_u64().unwrap() as usize);
    let mut t: String = base[..from].iter().flat_map(|l| [*l, "\n"]).collect();
    t += c["text"].as_str().unwrap();
    t.extend(base[to..].iter().flat_map(|l| [*l, "\n"]));
    t
}

fn map_of(s: &Shape) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(s, &mut m, true, true);
    m
}

/// Whether each edge of every shell is used by two faces, or twice by one, but for those without length.
fn shells_are_closed(s: &Shape) -> bool {
    let each = |s: &Shape, kind: ShapeEnum| {
        let mut all = Vec::new();
        let mut e = Explorer::find(s, kind);
        while e.more() {
            all.push(e.current().clone());
            e.next();
        }
        all
    };
    each(s, ShapeEnum::Shell).iter().all(|shell| {
        let mut edges = IndexedMapOfShape::new();
        let mut uses = Vec::new();
        for edge in each(shell, ShapeEnum::Face).iter().flat_map(|f| each(f, ShapeEnum::Edge)) {
            let i = edges.add(&edge);
            uses.resize(uses.len().max(i), 0);
            uses[i - 1] += 1;
        }
        let without_length = |i: usize| bt::degenerated(&Edge::try_from(edges.find_key(i + 1).clone()).unwrap());
        uses.iter().enumerate().all(|(i, n)| *n == 2 || without_length(i))
    })
}

fn measure(s: &Shape, what: &str) -> Result<Vec<f64>> {
    let flag = |i: usize| what.as_bytes()[i] == b'1';
    let mut b = BndBox::new();
    match what {
        "add0" | "add1" => add(s, &mut b, flag(3))?,
        _ if what.starts_with("opt") => add_optimal(s, &mut b, flag(3), flag(4))?,
        _ => {
            let mut o = BndObb::new();
            add_obb(s, &mut o, flag(3), flag(4), flag(5))?;
            let axes = o.directions().iter().flat_map(|d| [d.x, d.y, d.z]);
            let c = o.center();
            return Ok([c.x, c.y, c.z].into_iter().chain(axes).chain(o.half_sizes()).chain([f64::from(u8::from(o.is_aa_box()))]).collect());
        }
    }
    let (v, flags) = b.raw();
    Ok(v.iter().copied().chain([flags as f64]).collect())
}

/// Points along the edges and on the faces inside their outlines.
fn points_of(s: &Shape) -> Vec<Pnt> {
    const N: i32 = 60;
    let steps = |a: f64, b: f64| (0..=N).map(move |i| a + (b - a) * f64::from(i) / f64::from(N));
    let mut all = Vec::new();
    let m = map_of(s);
    for i in 1..=m.extent() {
        let x = m.find_key(i).clone();
        match x.shape_type() {
            ShapeEnum::Vertex => all.push(bt::pnt(&Vertex::from_shape_unchecked(x))),
            // A degenerated edge has no points but its vertex.
            ShapeEnum::Edge if !bt::degenerated(&Edge::from_shape_unchecked(x.clone())) => {
                if let Ok(c) = BRepAdaptorCurve::new(&Edge::from_shape_unchecked(x)) {
                    all.extend(steps(c.first_parameter(), c.last_parameter()).filter_map(|u| c.d0(u).ok()));
                }
            }
            ShapeEnum::Face => {
                let f = Face::from_shape_unchecked(x);
                let Ok(surface) = BRepAdaptorSurface::new(&f, true).map(|a| a.to_surface()) else { continue };
                let Ok(outline) = FClass2d::new(&f, 1e-9) else { continue };
                let Ok((u1, u2, v1, v2)) = occt_bnd::brep_bnd_lib::uv_bounds(&f) else { continue };
                for u in steps(u1, u2) {
                    let inside = steps(v1, v2).filter(|v| outline.perform(&Pnt2d::new(u, *v), true) == Ok(State::In));
                    all.extend(inside.filter_map(|v| surface.value(u, v).ok()));
                }
            }
            _ => {}
        }
    }
    all
}

/// The place that `value` puts farthest out, near the best one of a grid. `None` stands for a place that does not count.
fn farthest([us, vs]: [[f64; 2]; 2], value: impl Fn(f64, f64) -> Option<f64>) -> Option<(f64, f64)> {
    const N: i32 = 60;
    let step = |[a, b]: [f64; 2]| (b - a) / f64::from(N);
    let (mut du, mut dv) = (step(us), step(vs));
    let best: std::cell::Cell<Option<(f64, f64, f64)>> = std::cell::Cell::new(None);
    let look = |u: f64, v: f64| {
        let is_in = us[0] <= u && u <= us[1] && vs[0] <= v && v <= vs[1];
        let Some(x) = is_in.then(|| value(u, v)).flatten() else { return false };
        let is_better = best.get().is_none_or(|b| x > b.0);
        if is_better {
            best.set(Some((x, u, v)));
        }
        is_better
    };
    for i in 0..=N {
        for k in 0..=(if dv == 0. { 0 } else { N }) {
            look(us[0] + du * f64::from(i), vs[0] + dv * f64::from(k));
        }
    }
    for _ in 0..40 {
        loop {
            let (_, u, v) = best.get()?;
            let around = [(du, 0.), (-du, 0.), (0., dv), (0., -dv), (du, dv), (du, -dv), (-du, dv), (-du, -dv)];
            if !around.iter().any(|(a, b)| look(u + a, v + b)) {
                break;
            }
        }
        (du, dv) = (du / 2., dv / 2.);
    }
    best.get().map(|(_, u, v)| (u, v))
}

/// The places of the shape farthest out along the sides of a box. For a plain box (`is_plain`) those that the rule of
/// BndLib may reach: a surface over the whole rectangle of parameters round the outline, and the poles of a closed spline
/// surface where the face goes over the end of the period (`bspline_box` in DEPARTURES.md).
fn reach(s: &Shape, b: &[f64], is_plain: bool) -> Vec<Pnt> {
    let sides: Vec<[f64; 3]> = (0..3).map(|k| std::array::from_fn(|c| if b.len() == 8 { f64::from(u8::from(c == k)) } else { b[3 + 3 * k + c] })).collect();
    let mut all = Vec::new();
    let m = map_of(s);
    for x in (1..=m.extent()).map(|i| m.find_key(i).clone()) {
        let ways = sides.iter().flat_map(|d| [*d, d.map(|c| -c)]);
        let along = |d: [f64; 3], p: Pnt| d[0] * p.x() + d[1] * p.y() + d[2] * p.z();
        match x.shape_type() {
            ShapeEnum::Vertex => all.push(bt::pnt(&Vertex::from_shape_unchecked(x))),
            ShapeEnum::Edge if !bt::degenerated(&Edge::from_shape_unchecked(x.clone())) => {
                let Ok(c) = BRepAdaptorCurve::new(&Edge::from_shape_unchecked(x)) else { continue };
                let range = [[c.first_parameter(), c.last_parameter()], [0., 0.]];
                all.extend(ways.filter_map(|d| farthest(range, |u, _| c.d0(u).ok().map(|p| along(d, p)))).filter_map(|(u, _)| c.d0(u).ok()));
            }
            ShapeEnum::Face => {
                let f = Face::from_shape_unchecked(x);
                let Ok(surface) = BRepAdaptorSurface::new(&f, true).map(|a| a.to_surface()) else { continue };
                let Ok(outline) = FClass2d::new(&f, 1e-9) else { continue };
                let Ok((u1, u2, v1, v2)) = occt_bnd::brep_bnd_lib::uv_bounds(&f) else { continue };
                let counts = |u: f64, v: f64| is_plain || outline.perform(&Pnt2d::new(u, v), true) == Ok(State::In);
                let value = |d: [f64; 3]| {
                    let surface = &surface;
                    move |u: f64, v: f64| counts(u, v).then(|| surface.value(u, v).ok()).flatten().map(|p| along(d, p))
                };
                all.extend(ways.filter_map(|d| farthest([[u1, u2], [v1, v2]], value(d))).filter_map(|(u, v)| surface.value(u, v).ok()));
                if let (true, Ok(SurfaceType::BSplineSurface)) = (is_plain, surface.get_type()) {
                    let poles = surface.bspline().unwrap();
                    let (from_u, to_u, from_v, to_v) = poles.bounds();
                    if from_u <= u1 && u2 <= to_u && from_v <= v1 && v2 <= to_v {
                        continue;
                    }
                    all.extend((1..=poles.nb_u_poles()).flat_map(|i| (1..=poles.nb_v_poles()).map(move |k| (i, k))).map(|(i, k)| poles.pole(i, k).unwrap()));
                }
            }
            _ => {}
        }
    }
    all
}

/// Whether a box goes farther beyond the body than OCCT's by a fault, and not because it holds what OCCT's leaves out.
fn is_too_large(s: &Shape, what: &str, mine: &[f64], theirs: &[f64], tolerance: f64) -> bool {
    let is_plain = what.starts_with("add") || what.starts_with("obb00");
    let beyond = |b: &[f64]| fit(&reach(s, b, is_plain), b).1;
    let (mine, theirs) = (beyond(mine), beyond(theirs));
    if std::env::var_os("OCCT_PROGRESS").is_some() {
        eprintln!("{what}: beyond what it has to hold {mine:.3e}, OCCT's {theirs:.3e}");
    }
    mine > 1e-5 + 1.001 * theirs.max(tolerance)
}

/// By how much points on the shape lie outside a box (upright or turned) at most, and how far the box goes beyond them.
fn fit(points: &[Pnt], b: &[f64]) -> (f64, f64) {
    let (mut out, mut lo, mut hi) = (0f64, [f64::MAX; 3], [f64::MIN; 3]);
    let sides: [(f64, f64); 3] = std::array::from_fn(|k| if b.len() == 8 { (b[2 * k] - b[6], b[2 * k + 1] + b[6]) } else { (-b[12 + k], b[12 + k]) });
    for p in points {
        for k in 0..3 {
            let x = if b.len() == 8 { [p.x(), p.y(), p.z()][k] } else { (0..3).map(|c| ([p.x(), p.y(), p.z()][c] - b[c]) * b[3 + 3 * k + c]).sum() };
            out = out.max(sides[k].0 - x).max(x - sides[k].1);
            lo[k] = lo[k].min(x);
            hi[k] = hi[k].max(x);
        }
    }
    (out, (0..3).map(|k| (lo[k] - sides[k].0).max(sides[k].1 - hi[k])).fold(f64::MIN, f64::max))
}

/// The greatest tolerance in a body: by that much a box may stand off.
fn greatest_tolerance(s: &Shape) -> f64 {
    let m = map_of(s);
    let of = |x: Shape| match x.shape_type() {
        ShapeEnum::Vertex => bt::tolerance_vertex(&Vertex::from_shape_unchecked(x)),
        ShapeEnum::Edge => bt::tolerance_edge(&Edge::from_shape_unchecked(x)),
        ShapeEnum::Face => bt::tolerance_face(&Face::from_shape_unchecked(x)),
        _ => 0.,
    };
    (1..=m.extent()).map(|i| of(m.find_key(i).clone())).fold(0., f64::max)
}

/// What `run` found.
#[derive(Default)]
struct Found {
    checks: common::Stats,
    /// Texts that the reader refuses.
    unread: Vec<String>,
    /// Cases on which the port panics.
    panicked: Vec<String>,
    /// The port does not call a body invalid on which OCCT crashes or answers by the addresses of its shapes.
    not_invalid: Vec<String>,
    /// Boxes of whole bodies that leave out more of the body than OCCT's.
    too_small: Vec<String>,
    boxes_wrong: Vec<String>,
    /// Boxes of whole bodies that hold more beside the body than OCCT's.
    too_large: Vec<String>,
    /// Another answer of the analyzer of arguments.
    arguments: Vec<String>,
    /// Self checks that OCCT gives up on a drawn up Bezier curve, and the port does not (DEPARTURES.md).
    bezier: usize,
}

type Pairs = Vec<Vec<i64>>;
fn pairs(v: &Value) -> Pairs {
    v.as_array().unwrap().iter().map(|r| r.as_array().unwrap().iter().map(|x| x.as_i64().unwrap()).collect()).collect()
}

fn has_drawn_up_bezier(s: &Shape) -> bool {
    let m = map_of(s);
    (1..=m.extent()).map(|i| m.find_key(i).clone()).filter(|x| x.shape_type() == ShapeEnum::Face).any(|x| {
        let surface = BRepAdaptorSurface::new(&Face::from_shape_unchecked(x), false).map(|a| a.to_surface());
        surface.is_ok_and(|s| {
            s.get_type() == Ok(SurfaceType::SurfaceOfExtrusion) && s.basis_curve().is_ok_and(|c| c.get_type() == CurveType::BezierCurve)
        })
    })
}

/// The faults that one mode of BOPAlgo_ArgumentAnalyzer finds: [status, numbers of the sub-shapes...].
fn analyze(s: &Shape, set: impl Fn(&mut ArgumentAnalyzer)) -> Pairs {
    let m = map_of(s);
    let mut a = ArgumentAnalyzer::as_occt();
    a.set_shape1(s.clone());
    a.operation = Operation::Fuse;
    set(&mut a);
    a.perform();
    a.check_result().iter().map(|r| [vec![r.status as i64], r.faulty[0].iter().map(|s| m.find_index(s) as i64).collect()].concat()).collect()
}

/// The range of a closed edge is longer than one round here. OCCT boxes what is over (`bspline_box` in DEPARTURES.md) and
/// then takes the edge for one that crosses its own face.
const LONGER_THAN_A_ROUND: &str = "swept 24, as it is: range 3 by 1.0000000000000001e-05";

/// `an_outline_far_beyond_its_surface_is_boxed_in_time` is about this one.
const SLOW: &str = "pair 21, squeezed: the pcurves of two edges exchanged";

/// CHECKS_CASE: only the cases whose name has this in it. CHECKS_SKIP: not those. OCCT_PROGRESS: prints each name.
fn is_wanted(id: &str) -> bool {
    let has = |what: &str| std::env::var(what).ok().map(|w| id.contains(&w));
    has("CHECKS_CASE") != Some(false) && has("CHECKS_SKIP") != Some(true)
}

fn run(name: &str) -> Found {
    let mut found = Found::default();
    let mut guessed = 0;
    let (mut crashes, mut boxes, mut same, mut answers, mut faults) = (0, 0, 0, 0, 0);
    let mut base = String::new();
    for mut c in golden(name) {
        if let Some(b) = c.get("base") {
            base = b.as_str().unwrap().to_string();
            continue;
        }
        let id = c["name"].as_str().unwrap().to_string();
        if !is_wanted(&id) {
            continue;
        }
        if std::env::var_os("OCCT_PROGRESS").is_some() {
            eprintln!("{id}");
        }
        let lines: Vec<&str> = base.lines().collect();
        let text = variant(&lines, &c);
        let shape = match occt_topo::brep_tools::read(&text) {
            Ok(r) => r.shape,
            Err(e) => {
                found.unread.push(format!("{id}: {e}"));
                continue;
            }
        };
        // What a face with a broken outline reaches, no points can tell.
        let is_whole = id.ends_with(": whole");
        for row in c.get("boxes").filter(|_| is_whole).map_or(&[][..], |v| v.as_array().unwrap()) {
            let what = row[0].as_str().unwrap();
            boxes += 1;
            match (measure(&shape, what), row[1].is_string()) {
                (Ok(mine), false) if mine == fs(&row[1]) => same += 1,
                (Ok(mine), false) => {
                    // Named in DEPARTURES.md: then points on the body decide.
                    let points = points_of(&shape);
                    let ((lack, beyond), (their_lack, their_beyond)) = (fit(&points, &mine), fit(&points, &fs(&row[1])));
                    if lack > 1e-6 && lack > 1.001 * their_lack {
                        found.too_small.push(format!("{id}, {what}: lacks {lack:.3e} (beyond {beyond:.3e}), OCCT {their_lack:.3e} ({their_beyond:.3e})"));
                    } else if lack.max(their_lack) < 1e-6
                        && beyond > 1e-5 + 1.001 * their_beyond
                        && is_too_large(&shape, what, &mine, &fs(&row[1]), greatest_tolerance(&shape))
                    {
                        found.too_large.push(format!("{id}, {what}: beyond {beyond:.3e}, OCCT {their_beyond:.3e}"));
                    }
                }
                (Err(_), true) => same += 1,
                (mine, _) => found.boxes_wrong.push(format!("{id}, {what}: {mine:?}, OCCT {}", row[1])),
            }
        }
        let mut compare = |what: &str, mine: Pairs, occt: Pairs| {
            answers += 1;
            faults += occt.len();
            if mine != occt {
                let only = |a: &Pairs, b: &Pairs| -> Pairs { a.iter().filter(|x| !b.contains(x)).cloned().collect() };
                found.arguments.push(format!("{id}, {what}: only the port {:?}, only OCCT {:?}", only(&mine, &occt), only(&occt, &mine)));
            }
        };
        if let Some(occt) = c.get("self") {
            // Once: the check can raise tolerances of the body, and then a second one finds more, in OCCT too.
            let check = || analyze(&shape, |a| a.self_inter_mode = true);
            let Ok(mut mine) = std::panic::catch_unwind(std::panic::AssertUnwindSafe(check)) else {
                found.panicked.push(id);
                continue;
            };
            mine.iter_mut().for_each(|x| x[1..].sort());
            mine.sort();
            let occt = pairs(occt);
            // Two failures in one check cancel each other in OCCT (Message_Report::AddAlert): it says that all is well.
            let gives_up = occt == [[8, 1]] || (occt.is_empty() && mine == [[8, 1]]);
            if gives_up && mine != occt && has_drawn_up_bezier(&shape) {
                found.bezier += 1;
            } else if id == LONGER_THAN_A_ROUND {
                assert!(mine.is_empty());
            } else {
                compare("self", mine, occt);
            }
        }
        for (k, occt) in c.get("modes").map_or(&[][..], |v| v.as_array().unwrap()).iter().enumerate() {
            let mine = analyze(&shape, |a| {
                a.small_edge_mode = k == 0;
                a.rebuild_face_mode = k == 1;
                a.continuity_mode = k == 2;
                a.curve_on_surface_mode = k == 3;
            });
            compare(["small", "rebuild", "c0", "curve on surface"][k], mine, pairs(occt));
        }
        if c.get("crash").is_some() || c.get("random").is_some() {
            crashes += 1;
            let v = Analyzer::with_options(&shape, true, c.get("exact").is_some()).and_then(|a| a.is_valid_shape());
            if v != Ok(false) {
                found.not_invalid.push(format!("{id}: {v:?}"));
            }
            continue;
        }
        c["brep"] = Value::String(text);
        let known = found.checks.mismatches.len();
        common::compare_case(&c, &mut found.checks);
        // The golden says once that a shell is not closed in which each edge has its two faces; OCCT asked again says it is.
        let mut n = 0;
        found.checks.mismatches.retain(|m| {
            n += 1;
            n <= known || !(m.contains("[0])], OCCT [") && m.contains(", [28])]") && shells_are_closed(&shape))
        });
        guessed += known + n.saturating_sub(known) - found.checks.mismatches.len().max(known);
    }
    // Which of two faults a shell with an edge of three faces has depends on addresses in OCCT (DEPARTURES.md,
    // has_more_sets_than_one); the oracle does not always see it.
    let by_address = |m: &String| m.contains("[14])], OCCT [") && m.contains(", [32])]");
    let all = found.checks.mismatches.len();
    found.checks.mismatches.retain(|m| !by_address(m));
    common::report(name, &found.checks);
    eprintln!("{name}: {crashes} cases crash OCCT or make it guess, {} faults of shells by address", all - found.checks.mismatches.len() + guessed);
    eprintln!("{name}: {boxes} boxes, {same} as OCCT's; {answers} answers of the analyzer of arguments, {faults} faults");
    eprintln!("{name}: {} self checks that only OCCT gives up", found.bezier);
    let lists = [
        ("not read", &found.unread),
        ("panicked", &found.panicked),
        ("not called invalid", &found.not_invalid),
        ("box too small", &found.too_small),
        ("box too large", &found.too_large),
        ("box", &found.boxes_wrong),
        ("arguments", &found.arguments),
    ];
    for (what, list) in lists {
        eprintln!("{name}: {} times {what}", list.len());
        list.iter().take(60).for_each(|w| eprintln!("  {}", &w[..w.len().min(400)]));
    }
    found
}

impl Found {
    /// Statuses, validity, tolerances and deviations.
    fn assert_checks(&self) {
        assert!(self.unread.is_empty() && self.panicked.is_empty() && self.checks.cases > 0 && self.checks.mismatches.is_empty() && self.checks.skipped.is_empty() && self.not_invalid.is_empty());
        assert!(self.checks.agree.max_ulps == 0, "{:?}", self.checks.agree);
    }
    fn assert_boxes(&self) {
        assert!(self.too_small.is_empty() && self.boxes_wrong.is_empty());
    }
    fn assert_arguments(&self) {
        assert!(self.arguments.is_empty());
    }
    fn assert_all(&self) {
        self.assert_checks();
        self.assert_boxes();
        self.assert_arguments();
    }
}

/// The answers in the files that CHECKS_FILES names, for a search by hand.
#[test]
#[ignore = "needs CHECKS_FILES"]
fn given_files() {
    let mut wrong = 0;
    let files = std::env::var("CHECKS_FILES").unwrap_or_default();
    for f in files.split(',').filter(|f| !f.is_empty()) {
        let found = run(f);
        wrong += found.panicked.len() + found.checks.mismatches.len() + found.checks.skipped.len() + found.not_invalid.len() + found.too_small.len();
        wrong += found.boxes_wrong.len() + found.arguments.len() + usize::from(found.checks.agree.max_ulps > 0);
    }
    assert_eq!(wrong, 0);
}

#[test]
fn few() {
    run("checks_designs_few").assert_all();
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn whole_bodies() {
    run("checks_designs_whole").assert_all();
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn broken_bodies() {
    run("checks_designs_broken").assert_checks();
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn broken_bodies_by_the_exact_method() {
    run("checks_designs_exact").assert_checks();
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn faces_that_go_beyond_their_surfaces() {
    run("checks_designs_beyond").assert_checks();
}

/// Broken bodies on which the pave filler of OCCT ends with an exception: BOPAlgo_OperationAborted or CheckUnknown.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn arguments_that_are_broken() {
    run("checks_designs_aborted").assert_arguments();
}

/// Cones cut into hyperbolas and parabolas, with a plane a millionth off, as files have them.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn conics_on_planes_without_pcurves() {
    run("checks_designs_conics").assert_all();
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn odd_things() {
    run("checks_designs_odd").assert_all();
}

/// Other bodies and other faults (oracle/checks_again.cpp): offsets, drafts, chamfers, bodies of splines only, sewn
/// sheets, tangent and coaxial booleans, cells, sections, outlines across seams, narrow bands, sheets with many hills.
#[test]
fn again_few() {
    run("checks_again_few").assert_all();
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn again_whole() {
    run("checks_again_whole").assert_all();
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn again_broken() {
    run("checks_again_broken").assert_all();
}

/// The self check leaves a body as it was: here a vertex of 0.00002 gets a tolerance of 0.89.
#[test]
#[ignore = "fault: BOPAlgo_CheckerSI raises tolerances of its argument though it is told not to, as OCCT does"]
fn the_self_check_leaves_the_body_as_it_was() {
    let cases = golden("checks_again_broken");
    let at = cases.iter().position(|c| c["name"] == "cells 113, as it is: whole").expect("cells 113");
    let base = cases[at - 1]["base"].as_str().unwrap();
    let shape = occt_topo::brep_tools::read(&variant(&base.lines().collect::<Vec<_>>(), &cases[at])).unwrap().shape;
    let largest = || {
        let m = map_of(&shape);
        let vertices = (1..=m.extent()).map(|i| m.find_key(i).clone()).filter(|x| x.shape_type() == ShapeEnum::Vertex);
        vertices.map(|v| bt::tolerance_vertex(&Vertex::from_shape_unchecked(v))).fold(0., f64::max)
    };
    let before = largest();
    analyze(&shape, |a| a.self_inter_mode = true);
    assert_eq!(largest(), before);
}

/// Bodies with one wrong number in their text.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn wrong_numbers() {
    run("checks_again_numbers").assert_all();
}

/// Letters of Bezier curves, some across each other. OCCT gives up on them; its answers are those for the same letters
/// of B-splines.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn letters_of_bezier_curves() {
    run("checks_again_letters").assert_all();
}

/// Bodies with triangles, some with faces that have nothing else.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn faces_of_triangles() {
    run("checks_again_facets").assert_all();
}

/// A face that got the curves of another one: its outline goes twice as far as its surface. OCCT boxes it in 0.05 s.
#[test]
fn an_outline_far_beyond_its_surface_is_boxed_in_time() {
    let cases = golden("checks_designs_slow");
    let base = cases[0]["base"].as_str().unwrap();
    let c = cases.iter().find(|c| c["name"] == SLOW).unwrap();
    let text = variant(&base.lines().collect::<Vec<_>>(), c);
    let (done, wait) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let shape = occt_topo::brep_tools::read(&text).unwrap().shape;
        done.send(measure(&shape, "opt00").is_ok()).ok();
    });
    assert_eq!(wait.recv_timeout(std::time::Duration::from_secs(120)), Ok(true));
}

/// How many of `turns` tight boxes of a body, turned about the origin by up to `angle`, leave out points on it, and by
/// how much of its size at most; and how much of its size a box goes beyond the points at most.
fn turned_boxes(s: &Shape, turns: u64, angle: f64) -> (usize, f64, f64) {
    let points = points_of(s);
    let size = points.iter().map(|p| p.distance(&points[0])).fold(0., f64::max);
    let (mut small, mut lacks, mut beyond) = (0, 0f64, 0f64);
    for k in 0..turns {
        let some = |i: u64| ((k * 7919 + i * 104729 + 13) % 10007) as f64 / 10007.;
        let axis = Dir::new(2. * some(1) - 1., 2. * some(2) - 1., 2. * some(3) - 1.).unwrap();
        let mut t = Trsf::default();
        t.set_rotation(&Ax1::new(Pnt::default(), axis), angle * some(4));
        let turned: Vec<Pnt> = points.iter().map(|p| p.transformed(&t)).collect();
        let (lack, more) = fit(&turned, &measure(&s.moved(&Location::new(&t)), "opt00").unwrap());
        // The last digits of the numbers, far away from the origin.
        let far = turned.iter().map(|p| p.x().abs().max(p.y().abs()).max(p.z().abs())).fold(0., f64::max);
        if lack > 1e-13 * far {
            small += 1;
            lacks = lacks.max(lack / size);
        }
        beyond = beyond.max((more - 2e-7 - 1e-13 * far) / size);
    }
    (small, lacks, beyond)
}

/// Bodies turned by up to 0.1: their tight boxes hold the points on them.
#[test]
fn tight_boxes_hold_bodies_that_lean() {
    for pair in golden("checks_designs_turned").chunks(2) {
        let s = occt_topo::brep_tools::read(pair[0]["base"].as_str().unwrap()).unwrap().shape;
        assert_eq!(pair[1]["valid"][0], true);
        assert_eq!(turned_boxes(&s, 60, 0.1).0, 0, "{}", pair[1]["name"]);
    }
}

/// The same for all whole bodies that are valid, turned by a little and by a lot. Points on a grid of 60 by 60 may miss
/// a crease of a spline surface by a hundredth of the size.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn tight_boxes_hold_all_whole_bodies() {
    let (mut base, mut bodies, mut wrong) = (String::new(), 0, Vec::new());
    for c in golden("checks_designs_whole") {
        if let Some(b) = c.get("base") {
            base = b.as_str().unwrap().to_string();
            continue;
        }
        let id = c["name"].as_str().unwrap();
        if c["valid"][0] != true || !is_wanted(id) {
            continue;
        }
        bodies += 1;
        let s = occt_topo::brep_tools::read(&variant(&base.lines().collect::<Vec<_>>(), &c)).unwrap().shape;
        for angle in [0.02, 3.] {
            let (small, lacks, beyond) = turned_boxes(&s, 5, angle);
            if small > 0 || beyond > 0.02 {
                wrong.push(format!("{id}, turned by up to {angle}: {small} of 5 boxes lack up to {lacks:.2e} of the size, beyond {beyond:.2e}"));
            }
        }
    }
    eprintln!("{bodies} bodies");
    assert!(bodies > 0 && wrong.is_empty(), "{wrong:#?}");
}
