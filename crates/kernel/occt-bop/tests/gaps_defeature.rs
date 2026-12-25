// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepAlgoAPI_Defeaturing against OCCT (`oracle/gaps_defeature.cpp`): the result, the warnings and the history.
use occt_bop::Defeaturing;
use occt_shapediff::{compare, read_text, Options, Verdict};
use occt_testkit::golden;
use occt_topo::{top_exp, IndexedMapOfShape, Shape, ShapeEnum};

fn history(d: &Defeaturing, input: &Shape) -> String {
    let (mut r, mut all) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    top_exp::map_shapes_all(d.shape(), &mut r, true, true);
    top_exp::map_shapes_all(input, &mut all, true, true);
    let mut o = String::new();
    for s in all.iter() {
        o.push(';');
        for (k, l) in [('m', d.modified(s)), ('g', d.generated(s))] {
            if !l.is_empty() {
                o.push(k);
                l.iter().for_each(|x| o += &format!("{},", r.find_index(x)));
            }
        }
        if d.is_deleted(s) {
            o.push('d');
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

fn check(name: &str) {
    let (mut bad, mut n, mut same) = (vec![], 0, 0);
    for c in &golden(name) {
        n += 1;
        let at = c["name"].as_str().unwrap();
        let s = read_text(c["brep"].as_str().unwrap()).unwrap();
        let mut faces = IndexedMapOfShape::new();
        top_exp::map_shapes(&s, ShapeEnum::Face, &mut faces);
        let mut d = Defeaturing::new();
        d.set_shape(s.clone());
        d.set_run_parallel(false);
        d.add_faces_to_remove(c["remove"].as_array().unwrap().iter().map(|i| faces.find_key(i.as_u64().unwrap() as usize).clone()));
        d.build();
        let Some(theirs) = c["result"].as_str() else {
            if !d.has_errors() {
                bad.push(format!("{at}: OCCT refused"));
            }
            continue;
        };
        if d.has_errors() {
            bad.push(format!("{at}: refused, {:?}", d.report().errors().iter().map(|e| e.kind.as_str()).collect::<Vec<_>>()));
            continue;
        }
        let warnings = d.report().warnings().len();
        if warnings as u64 != c["warnings"].as_u64().unwrap() {
            bad.push(format!("{at}: {warnings} warnings, OCCT {}: {:?}", c["warnings"], d.report().warnings().iter().map(|e| e.kind.as_str()).collect::<Vec<_>>()));
        }
        let ours = occt_topo::brep_tools::write(d.shape());
        same += (ours == theirs) as usize;
        let r = compare(&read_text(theirs).unwrap(), &read_text(&ours).unwrap(), &Options::default());
        if r.verdict == Verdict::Different {
            bad.push(format!("{at}: {}", r.text().lines().take(12).collect::<Vec<_>>().join("\n    ")));
        } else if sorted(&history(&d, &s)) != sorted(c["history"].as_str().unwrap()) {
            bad.push(format!("{at}: history\n    {}\n    {}", history(&d, &s), c["history"].as_str().unwrap()));
        }
    }
    eprintln!("{n} cases, {same} with the text of OCCT, {} differ", bad.len());
    assert!(n > 0 && bad.is_empty(), "{} of {n} differ:\n{}", bad.len(), bad.join("\n"));
}

#[test]
fn features_are_taken_away_as_in_occt() {
    check("gaps_defeature");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_features_are_taken_away_as_in_occt() {
    check("gaps_defeature_many");
}
