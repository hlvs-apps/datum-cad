// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The tools around the booleans against OCCT, each with its result, its warnings and its history:
//! BRepAlgoAPI_Defeaturing (`oracle/gaps_defeature.cpp`), BOPAlgo_CellsBuilder (`oracle/gaps_cells.cpp`),
//! BRepAlgoAPI_BuilderAlgo::SimplifyResult (`oracle/gaps_simplify.cpp`).
use occt_bop::{BooleanOperation, BopReport, CellsBuilder, Defeaturing, Operation};
use occt_bopds::GlueEnum;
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

/// How the shape, the number of warnings or the history differ from those of the case.
fn difference(c: &Value, result: &Shape, report: &BopReport, history: &str) -> Option<String> {
    let Some(theirs) = c["result"].as_str() else {
        return (!report.has_errors()).then(|| "OCCT refused".into());
    };
    let kinds = |l: &[occt_bop::BopAlert]| l.iter().map(|e| e.kind.as_str()).collect::<Vec<_>>().join(" ");
    if report.has_errors() {
        return Some(format!("refused, {}", kinds(report.errors())));
    }
    if report.warnings().len() as u64 != c["warnings"].as_u64().unwrap() {
        return Some(format!("{} warnings of OCCT, here {}", c["warnings"], kinds(report.warnings())));
    }
    let ours = occt_topo::brep_tools::write(result);
    let r = compare(&read_text(theirs).unwrap(), &read_text(&ours).unwrap(), &Options::default());
    if r.verdict == Verdict::Different {
        return Some(r.text().lines().take(12).collect::<Vec<_>>().join("\n    "));
    }
    let theirs = c["history"].as_str().unwrap();
    (sorted(history) != sorted(theirs)).then(|| format!("history\n    {history}\n    {theirs}"))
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
    differs.or_else(|| {
        let mut r = IndexedMapOfShape::new();
        top_exp::map_shapes_all(b.shape(), &mut r, true, true);
        let ours: String = b.section_edges().iter().map(|e| format!("{},", r.find_index(e))).collect();
        (ours != c["section"].as_str().unwrap()).then(|| format!("section edges {ours} for {}", c["section"]))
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
fn results_are_simplified_as_in_occt() {
    check("gaps_simplify", simplified);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_results_are_simplified_as_in_occt() {
    check("gaps_simplify_many", simplified);
}
