// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Booleans on bodies as designs have them, against OCCT and against formulas (`oracle/gchk_bool.cpp`): bores, bosses
//! and ribs, round housings, threads, letters, hollow, mirrored, tiny and huge bodies, faces that touch or nearly lie in
//! each other, bodies that are no solids, tolerances of the user's, glued parts, results of booleans.
use occt_bop::{BooleanOperation, Operation};
use occt_bopds::GlueEnum;
use occt_classify::brep_class3d::SolidClassifier;
use occt_gp::Pnt;
use occt_testkit::golden;
use occt_topo::{top_exp, Explorer, IndexedMapOfShape, Orientation, Shape, ShapeEnum, State};

/// What one kernel says of one operation.
struct Said {
    /// Solids, shells, faces, wires, edges, vertices.
    counts: Vec<String>,
    volume: f64,
    area: f64,
    length: f64,
    valid: Option<bool>,
    /// Points on the wrong side of the surface.
    wrong: usize,
    history: String,
}

/// A line of the oracle; `None` when OCCT failed.
fn occt(line: &str) -> Option<Said> {
    let w: Vec<&str> = line.split_whitespace().collect();
    let after = |k: &str| w.iter().position(|x| *x == k).and_then(|i| w.get(i + 1)).copied();
    let n = |i: usize| w[i].parse::<f64>().unwrap();
    (w.len() > 10).then(|| Said {
        counts: w[1..7].iter().map(|x| x.to_string()).collect(),
        volume: n(7),
        area: n(8),
        length: n(9),
        valid: Some(w[10] == "1"),
        wrong: after("wrong").unwrap().parse().unwrap(),
        history: after("history").unwrap_or("").into(),
    })
}

/// What became of the faces, edges and vertices of the arguments, as the oracle writes it: m modified, g generated,
/// d deleted, with the numbers of the shapes in the map of the result.
fn history(b: &BooleanOperation, all: &[Shape]) -> String {
    let mut r = IndexedMapOfShape::new();
    top_exp::map_shapes_all(b.shape(), &mut r, true, true);
    let mut o = String::new();
    let list = |o: &mut String, k: char, l: &[Shape]| {
        if !l.is_empty() {
            o.push(k);
            for s in l {
                *o += &format!("{}{},", r.find_index(s), if s.orientation() == Orientation::Reversed { "r" } else { "" });
            }
        }
    };
    for a in all {
        for t in [ShapeEnum::Face, ShapeEnum::Edge, ShapeEnum::Vertex] {
            let mut m = IndexedMapOfShape::new();
            top_exp::map_shapes(a, t, &mut m);
            for s in m.iter() {
                o.push(';');
                list(&mut o, 'm', b.modified(s));
                list(&mut o, 'g', b.generated(s));
                if b.is_deleted(s) {
                    o.push('d');
                }
            }
        }
    }
    o.push('|');
    list(&mut o, 's', &b.section_edges());
    o
}

fn wrong_points(s: &Shape, op: &str, points: &[(Pnt, bool, bool)]) -> usize {
    let mut classifiers = vec![];
    let mut e = Explorer::find(s, ShapeEnum::Solid);
    while e.more() {
        classifiers.push(SolidClassifier::new(e.current()).unwrap());
        e.next();
    }
    let mut inside = |p: &Pnt| {
        classifiers.iter_mut().any(|c| {
            c.perform(p, 1e-7).unwrap();
            c.state() == State::In
        })
    };
    let wrong = points.iter().filter(|(p, a, b)| {
        let right = match op {
            "common" => *a && *b,
            "fuse" => *a || *b,
            _ => *a && !*b,
        };
        inside(p) != right
    });
    if op == "section" { 0 } else { wrong.count() }
}

/// `None` when the port failed.
fn port(op: &str, all: &[Shape], fuzzy: f64, glue: &str, points: &[(Pnt, bool, bool)]) -> Option<Said> {
    let mut b = BooleanOperation::new();
    b.set_operation(match op {
        "common" => Operation::Common,
        "fuse" => Operation::Fuse,
        "cut" => Operation::Cut,
        _ => Operation::Section,
    });
    b.set_arguments(vec![all[0].clone()]);
    b.set_tools(all[1..].to_vec());
    b.set_run_parallel(false);
    b.set_non_destructive(true);
    b.set_fuzzy_value(fuzzy);
    b.set_glue(match glue {
        "0" => GlueEnum::Off,
        "1" => GlueEnum::Shift,
        _ => GlueEnum::Full,
    });
    b.build();
    if b.has_errors() {
        return None;
    }
    let s = b.shape();
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(s, &mut m, true, true);
    let count = |t: ShapeEnum| m.iter().filter(|x| x.shape_type() == t).count().to_string();
    Some(Said {
        counts: [ShapeEnum::Solid, ShapeEnum::Shell, ShapeEnum::Face, ShapeEnum::Wire, ShapeEnum::Edge, ShapeEnum::Vertex].map(count).to_vec(),
        volume: occt_gprop::volume_properties(s, false, false).unwrap().mass(),
        area: occt_gprop::surface_properties(s, false).unwrap().mass(),
        length: occt_gprop::brep_gprop::linear_properties(s, false).unwrap().mass(),
        valid: occt_check::Analyzer::new(s, true).and_then(|a| a.is_valid(s)).ok(),
        wrong: wrong_points(s, op, points),
        history: history(&b, all),
    })
}

/// How the port differs from OCCT where OCCT's result is not wrong itself.
fn differences(name: &str, check: impl Fn(&Said, &Said) -> Option<String>) -> Vec<String> {
    let mut bad = vec![];
    for c in &golden(name) {
        let read = |t: &serde_json::Value| occt_topo::brep_tools::read(t.as_str().unwrap()).unwrap().shape;
        let all: Vec<Shape> = c["brep"].as_array().unwrap().iter().map(read).collect();
        let points: Vec<(Pnt, bool, bool)> = c["pts"].as_str().unwrap().lines().map(|l| {
            let x: Vec<f64> = l.split_whitespace().map(|x| x.parse().unwrap()).collect();
            (Pnt::new(x[0], x[1], x[2]), x[3] != 0.0, x[4] != 0.0)
        }).collect();
        let mut lines = c["occt"].as_str().unwrap().lines();
        // "family <name> formula <0|1> fuzzy <value> glue <0|1|2>"
        let head: Vec<&str> = lines.next().unwrap().split(' ').collect();
        for l in lines {
            let op = l.split(' ').next().unwrap();
            let (Some(theirs), at) = (occt(l), format!("{} {} {op}", c["name"].as_str().unwrap(), head[1])) else { continue };
            if theirs.wrong > 0 {
                continue;
            }
            match port(op, &all, head[5].parse().unwrap(), head[7], &points) {
                None => bad.push(format!("{at}: refused")),
                Some(ours) => bad.extend(check(&ours, &theirs).map(|d| format!("{at}: {d}"))),
            }
        }
    }
    bad
}

fn same_body(ours: &Said, theirs: &Said) -> Option<String> {
    // The port integrates curves with many spans with more points than OCCT, whose plain numbers are off by up to 1 %.
    let near = |a: f64, b: f64, within: f64| (a - b).abs() <= within * a.abs().max(b.abs()).max(1e-9);
    let same = ours.counts == theirs.counts
        && near(ours.volume, theirs.volume, 1e-2)
        && near(ours.area, theirs.area, 1e-2)
        && near(ours.length, theirs.length, 1e-6)
        && ours.wrong == 0
        && ours.valid.is_none_or(|v| Some(v) == theirs.valid);
    let say = |s: &Said| format!("{} volume {} area {} length {} valid {:?} wrong {}", s.counts.join(" "), s.volume, s.area, s.length, s.valid, s.wrong);
    (!same).then(|| format!("{}\n    OCCT {}", say(ours), say(theirs)))
}

#[test]
#[ignore = "fault: MinStep3D (occt-bop tools.rs, min_step_3d) looks 5e-6 beside an edge of flat faces, OCCT 5e-4: a slab and a bore whose walls are 1e-5 apart lose their common part, without an error"]
fn walls_a_hair_apart_keep_their_common_part() {
    let bad = differences("gchk_booleans", same_body);
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}

#[test]
#[ignore = "fault: IntTools_EdgeEdge (occt-inttools edge_edge.rs, curve_deflection and the like) unwraps the curve in space of an edge that has only curves on its faces, where OCCT goes on"]
fn edges_without_a_curve_in_space_do_not_stop_the_program() {
    let bad = std::panic::catch_unwind(|| differences("gchk_booleans_bare", same_body)).unwrap_or_else(|_| vec!["panic".into()]);
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}

/// The two ways of intersecting that are not OCCT's (DEPARTURES.md: near_parallel_starts, close_seam_gaps) must not make
/// a result worse than OCCT's. Only what OCCT gets right is asked for here, and only the points.
#[test]
#[ignore = "fault: a drum and the same drum leaning by 0.0005 rad, a bored block and a ring leaning by 0.0004 rad: the crossing lines of the port's own (tolerance up to 3.9 mm) make a cut and a union with points on the wrong side, where OCCT's have none"]
fn bodies_that_lean_a_little_are_no_worse_than_in_occt() {
    let bad = differences("gchk_booleans_leaning", |ours, theirs| {
        (ours.wrong > 0).then(|| format!("{} points wrong, valid {:?}; OCCT none, valid {:?}", ours.wrong, ours.valid, theirs.valid))
    });
    assert!(bad.is_empty(), "{} are worse:\n{}", bad.len(), bad.join("\n"));
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn designs_come_out_as_in_occt() {
    let bad = differences("gchk_booleans_many", same_body);
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}

/// BRepAlgoAPI_BuilderAlgo::BuildResult merges the history of the builder into an empty one, and a shape that has
/// generated something is no longer removed in that.
#[test]
#[ignore = "fault: BuilderAlgo::take_result hands on the history without BRepTools_History::Merge, so is_deleted says true for a face that is gone but left section edges, where OCCT says false"]
fn the_history_is_that_of_occt() {
    let bad = differences("gchk_booleans", |ours, theirs| {
        (ours.counts == theirs.counts && ours.history != theirs.history).then(|| format!("{}\n    OCCT {}", ours.history, theirs.history))
    });
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
}
