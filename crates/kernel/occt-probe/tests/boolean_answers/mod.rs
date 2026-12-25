// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
#![allow(dead_code)]
//! One boolean of the port and one line of the oracle `gchk_bool`, in the same words.
use occt_bop::{BooleanOperation, Operation};
use occt_bopds::GlueEnum;
use occt_classify::brep_class3d::SolidClassifier;
use occt_gp::Pnt;
use occt_topo::{top_exp, Explorer, IndexedMapOfShape, Orientation, Shape, ShapeEnum, State};

/// What one kernel says of one operation.
pub struct Said {
    /// Solids, shells, faces, wires, edges, vertices.
    pub counts: Vec<String>,
    pub volume: f64,
    pub area: f64,
    pub length: f64,
    pub valid: Option<bool>,
    /// Points on the wrong side of the surface.
    pub wrong: usize,
    pub history: String,
    /// Processor time of the boolean alone.
    pub seconds: f64,
}

/// A line of the oracle; `None` when OCCT failed.
pub fn occt(line: &str) -> Option<Said> {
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
        seconds: after("seconds").and_then(|x| x.parse().ok()).unwrap_or(0.0),
    })
}

/// What became of the faces, edges and vertices of the arguments, as the oracle writes it: m modified, g generated,
/// d deleted, with the numbers of the shapes in the map of the result.
pub fn history(b: &BooleanOperation, all: &[Shape]) -> String {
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

pub fn wrong_points(s: &Shape, op: &str, points: &[(Pnt, bool, bool)]) -> usize {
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

/// Of this thread; 0 where the system does not say.
fn processor_seconds() -> f64 {
    let text = std::fs::read_to_string("/proc/thread-self/schedstat").unwrap_or_default();
    text.split(' ').next().and_then(|x| x.parse::<f64>().ok()).unwrap_or(0.0) * 1e-9
}

/// `None` when the port failed.
pub fn port(op: &str, all: &[Shape], fuzzy: f64, glue: &str, points: &[(Pnt, bool, bool)]) -> Option<Said> {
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
    let start = processor_seconds();
    b.build();
    let seconds = processor_seconds() - start;
    if b.has_errors() {
        return None;
    }
    Some(Said { history: history(&b, all), seconds, ..measured(b.shape(), op, points) })
}

/// The numbers of a shape, and which points it has on the wrong side.
pub fn measured(s: &Shape, op: &str, points: &[(Pnt, bool, bool)]) -> Said {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(s, &mut m, true, true);
    let count = |t: ShapeEnum| m.iter().filter(|x| x.shape_type() == t).count().to_string();
    Said {
        counts: [ShapeEnum::Solid, ShapeEnum::Shell, ShapeEnum::Face, ShapeEnum::Wire, ShapeEnum::Edge, ShapeEnum::Vertex].map(count).to_vec(),
        volume: occt_gprop::volume_properties(s, false, false).unwrap().mass(),
        area: occt_gprop::surface_properties(s, false).unwrap().mass(),
        length: occt_gprop::brep_gprop::linear_properties(s, false).unwrap().mass(),
        valid: occt_check::Analyzer::new(s, true).and_then(|a| a.is_valid(s)).ok(),
        wrong: wrong_points(s, op, points),
        history: String::new(),
        seconds: 0.0,
    }
}

pub fn same_body(ours: &Said, theirs: &Said) -> Option<String> {
    // The port integrates curves with many spans with more points than OCCT, whose plain numbers are off by up to 2 %.
    let near = |a: f64, b: f64, within: f64| (a - b).abs() <= within * a.abs().max(b.abs()).max(1e-9);
    // Where a ball touches a wall but for rounding, OCCT's has a hole of 1e-6 mm (DEPARTURES.md, `rounding`).
    let has_a_tiny_hole = theirs.length > ours.length
        && theirs.length - ours.length < 1e-4
        && near(ours.volume, theirs.volume, 1e-9)
        && near(ours.area, theirs.area, 1e-9);
    let same = (ours.counts == theirs.counts || has_a_tiny_hole)
        && near(ours.volume, theirs.volume, 2e-2)
        && near(ours.area, theirs.area, 2e-2)
        && near(ours.length, theirs.length, 1e-6)
        && ours.wrong == theirs.wrong
        && ours.valid.is_none_or(|v| Some(v) == theirs.valid);
    let say = |s: &Said| format!("{} volume {} area {} length {} valid {:?} wrong {}", s.counts.join(" "), s.volume, s.area, s.length, s.valid, s.wrong);
    (!same).then(|| format!("{}\n    OCCT {}", say(ours), say(theirs)))
}
