// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The tools around the booleans against OCCT, each with its result, its warnings and its history:
//! BRepAlgoAPI_Defeaturing (`oracle/gaps_defeature.cpp`), BOPAlgo_CellsBuilder (`oracle/gaps_cells.cpp`),
//! BRepAlgoAPI_BuilderAlgo::SimplifyResult (`oracle/gaps_simplify.cpp`), BRepAlgoAPI_Section with whole planes, cylinders
//! and spheres (`oracle/gaps_section.cpp`), BOPAlgo_MakePeriodic and BOPAlgo_MakeConnected (`oracle/gaps_periodic.cpp`).
use occt_bop::{
    BooleanOperation, BopReport, CellsBuilder, Defeaturing, MakeConnected, MakePeriodic, Operation, PeriodicityParams, SectionApi,
};
use occt_bopds::GlueEnum;
use occt_geom::{CylindricalSurface, HSurface, SphericalSurface, Surface};
use occt_gp::{Ax3, Dir, Pln, Pnt};
use occt_shapediff::{compare, read_text, Options, Verdict};
use occt_testkit::golden;
use occt_topo::{top_exp, IndexedMapOfShape, Shape, ShapeEnum};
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
fn sorted(history: &str) -> Vec<Vec<(char, Vec<u32>)>> {
    let lists = |shape: &str| {
        let starts: Vec<usize> = shape.match_indices(['m', 'g', 'd']).map(|(i, _)| i).chain([shape.len()]).collect();
        starts.windows(2).map(|w| {
            let mut n: Vec<u32> = shape[w[0] + 1..w[1]].split_terminator(',').map(|x| x.parse().unwrap()).collect();
            n.sort();
            (shape[w[0]..].chars().next().unwrap(), n)
        }).collect()
    };
    history.split(';').map(lists).collect()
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

/// How the shape, the number of warnings or the history differ from those of the case.
fn difference(c: &Value, result: &Shape, report: &BopReport, history: &str) -> Option<String> {
    if c["result"].as_str().is_some_and(|t| has_a_tiny_hole(&read_text(t).unwrap(), result)) {
        return None;
    }
    if let d @ Some(_) = other_shape(c, result, report) {
        return d;
    }
    if report.warnings().len() as u64 != c["warnings"].as_u64().unwrap() {
        return Some(format!("{} warnings of OCCT, here {}", c["warnings"], kinds(report.warnings())));
    }
    let theirs = c["history"].as_str().unwrap();
    (!report.has_errors() && sorted(history) != sorted(theirs)).then(|| format!("history\n    {history}\n    {theirs}"))
}

fn kinds(l: &[occt_bop::BopAlert]) -> String {
    l.iter().map(|e| e.kind.as_str()).collect::<Vec<_>>().join(" ")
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
    if c["result"].as_str().is_some_and(|t| has_a_tiny_hole(&read_text(t).unwrap(), b.shape())) {
        return differs;
    }
    differs.or_else(|| {
        let mut r = IndexedMapOfShape::new();
        top_exp::map_shapes_all(b.shape(), &mut r, true, true);
        let ours: String = b.section_edges().iter().map(|e| format!("{},", r.find_index(e))).collect();
        (ours != c["section"].as_str().unwrap()).then(|| format!("section edges {ours} for {}", c["section"]))
    })
}

fn section(c: &Value) -> Option<String> {
    let s = read_text(c["brep"].as_str().unwrap()).unwrap();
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
    other_shape(c, b.shape(), b.report())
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
    difference(c, &shape, &report, &history).or_else(|| {
        let theirs = c["twins"].as_str().unwrap();
        let by_chance = by_chance && !c["connected"].as_bool().unwrap();
        (!report.has_errors() && !by_chance && sorted(&twins) != sorted(theirs)).then(|| format!("twins or sides\n    {twins}\n    {theirs}"))
    })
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
    difference(c, b.shape(), b.report(), &history(b.shape(), &args, |s| (b.modified(s), b.generated(s), b.is_deleted(s))))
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
    use occt_topo::{Builder, CompSolid, Explorer};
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
