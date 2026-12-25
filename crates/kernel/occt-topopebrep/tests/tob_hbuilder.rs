// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopOpeBRepBuild_HBuilder::Perform(HDS)` and `MergeSolid` on the data structures that OCCT's fillets and chamfers
//! give them (`oracle/tob_hbuilder.cpp`).

use std::rc::Rc;

use occt_shapediff::brep_write::write;
use occt_shapediff::{compare_texts, read_text, Options};
use occt_testkit::{f, golden};
use occt_topo::brep::tool as bt;
use occt_topo::topods::Iterator;
use occt_topo::{topods, Builder, Orientation, Shape, ShapeEnum, State};
use occt_topopebrep::build::{g_com_unsh, g_cut_unsh, Builder1, GTopo, Loops, PaveSet};
use occt_topopebrep::ds::*;
use occt_topopebrep::tool::{fc2d_prepare, GeomTool, OutCurveType};
use occt_topopebrep::HBuilder;
use serde_json::{json, Value};

fn int(v: &Value) -> i32 {
    v.as_i64().unwrap() as i32
}

fn kind(v: &Value) -> Kind {
    use Kind::*;
    let kinds =
        [Point, Curve, Surface, Vertex, Edge, Wire, Face, Shell, Solid, CompSolid, Compound, Unknown];
    kinds[int(v) as usize]
}

fn config(v: &Value) -> Config {
    [Config::UnshGeometry, Config::SameOriented, Config::DiffOriented][int(v) as usize]
}

fn state(v: &Value) -> State {
    [State::In, State::Out, State::On, State::Unknown][int(v) as usize]
}

fn children(s: &Shape) -> Vec<Shape> {
    let mut l = Vec::new();
    let mut it = Iterator::of(s);
    while it.more() {
        l.push(it.value().clone());
        it.next();
    }
    l
}

/// The data structure of a case.
fn data_structure(case: &Value) -> Rc<HDataStructure> {
    let pack = children(&read_text(case["text"].as_str().unwrap()).unwrap());
    let at = |v: &Value| usize::try_from(int(v)).unwrap().checked_sub(1).map(|i| pack[i].clone());
    let rows = |name: &str| case[name].as_array().unwrap().clone();

    let interferences: Vec<HInterference> = rows("interferences")
        .iter()
        .map(|r| {
            let shape = |i: usize| ShapeEnum::from_i32(int(&r[i])).unwrap();
            let mut t = Transition::from_states(state(&r[1]), state(&r[2]), shape(3), shape(4));
            t.set_index_before(int(&r[5]));
            t.set_index_after(int(&r[6]));
            let (st, s, gt, g) = (kind(&r[7]), int(&r[8]), kind(&r[9]), int(&r[10]));
            match r[0].as_str().unwrap() {
                "CPI" => CurvePointInterference::new(t, st, s, gt, g, f(&r[11])),
                "EVI" => EdgeVertexInterference::with_support_type(
                    t,
                    st,
                    s,
                    g,
                    r[12].as_bool().unwrap(),
                    config(&r[13]),
                    f(&r[11]),
                ),
                "SCI" => {
                    let pc = at(&r[11]).and_then(|e| bt::curve_on_surface_first(&topods::edge(&e).unwrap()).0);
                    SurfaceCurveInterference::new(t, st, s, gt, g, pc)
                }
                "SSI" => SolidSurfaceInterference::new(t, st, s, gt, g),
                "SHI" => {
                    ShapeShapeInterference::new(t, st, s, gt, g, r[11].as_bool().unwrap(), config(&r[12]))
                }
                other => panic!("interference {other}"),
            }
        })
        .collect();
    let list = |v: &Value| -> ListOfInterference {
        v.as_array().unwrap().iter().map(|i| interferences[int(i) as usize - 1].clone()).collect()
    };
    let one = |v: &Value| (int(v) > 0).then(|| interferences[int(v) as usize - 1].clone());

    let hds = HDataStructure::new();
    let ds = hds.ds();
    let shapes = rows("shapes");
    for (i, _) in shapes.iter().enumerate() {
        assert_eq!(ds.add_shape(&pack[i]), i as i32 + 1);
    }
    for (i, r) in shapes.iter().enumerate() {
        let i = i as i32 + 1;
        ds.change_shape_interferences(i, |l| *l = list(&r[1])).unwrap();
        let same = r[2].as_array().unwrap().iter().map(|k| pack[int(k) as usize - 1].clone()).collect();
        ds.change_shape_same_domain(i, |l| *l = same).unwrap();
        ds.set_same_domain_ref(i, int(&r[3]));
        ds.set_same_domain_ind(i, int(&r[4]));
        ds.set_same_domain_ori(i, config(&r[5]));
        ds.set_ancestor_rank(i, int(&r[6]));
        ds.change_keep_shape(i, r[0].as_bool().unwrap());
    }
    for r in case.get("new_surfaces").and_then(|v| v.as_array()).into_iter().flatten() {
        let s = at(&r[1]).and_then(|x| bt::surface(&topods::face(&x).unwrap()).0).unwrap();
        ds.set_new_surface(&ds.shape(int(&r[0]), false), s);
    }
    for r in rows("surfaces") {
        assert!(!r.is_null(), "a surface that was removed");
        let s = at(&r[0]).and_then(|x| bt::surface(&topods::face(&x).unwrap()).0);
        let i = ds.add_surface(&Surface::new(s, f(&r[1])));
        ds.change_keep_surface(i, r[2].as_bool().unwrap());
        ds.change_surface_interferences(i, |l| *l = list(&r[3]));
    }
    for r in rows("curves") {
        assert!(!r.is_null(), "a curve that was removed");
        let c = at(&r[0]).and_then(|x| bt::curve(&topods::edge(&x).unwrap()).0);
        let mut c = Curve::new(c, f(&r[1]), r[2].as_bool().unwrap());
        if !r[3].is_null() {
            c.set_range(f(&r[3]), f(&r[4]));
        }
        c.set_shapes(&at(&r[5]).unwrap_or_default(), &at(&r[6]).unwrap_or_default());
        c.set_sci(one(&r[7]), one(&r[8]));
        let i = ds.add_curve(&mut c);
        ds.change_curve(i, |c| {
            c.change_keep(r[9].as_bool().unwrap());
            c.change_mother(int(&r[10]));
            c.change_ds_index(int(&r[11]));
        });
        ds.change_curve_interferences(i, |l| *l = list(&r[12]));
    }
    for r in rows("points") {
        assert!(!r.is_null(), "a point that was removed");
        let i = ds.add_point(&Point::new(occt_gp::Pnt::new(f(&r[0]), f(&r[1]), f(&r[2])), f(&r[3])));
        ds.change_keep_point(i, r[4].as_bool().unwrap()).unwrap();
        ds.change_point_interferences(i, |l| *l = list(&r[5]));
    }
    for i in rows("sections") {
        ds.add_section_edge(&topods::edge(&pack[int(&i) as usize - 1]).unwrap());
    }
    ds.set_isfafa(case["isfafa"].as_bool().unwrap());
    hds
}

/// Lists of shapes as the oracle prints them: how many each has, and all in one compound.
#[derive(Default)]
struct Lists {
    counts: Vec<i32>,
    shapes: Vec<Shape>,
}

impl Lists {
    fn add(&mut self, l: &[Shape]) {
        self.counts.push(l.len() as i32);
        self.shapes.extend_from_slice(l);
    }

    /// What differs from OCCT's lists; `None` when nothing does.
    fn differs(&self, occt: &Value) -> Option<String> {
        let counts: Vec<i32> = occt[0].as_array().unwrap().iter().map(int).collect();
        if counts != self.counts {
            return Some(format!("counts {:?} and {counts:?}", self.counts));
        }
        let all = Builder.make_compound();
        for s in &self.shapes {
            Builder.add(&all, s).unwrap();
        }
        // Reading normalises directions, which can change their last bit: both shapes are read once.
        let theirs = write(&read_text(occt[1].as_str().unwrap()).unwrap());
        let ours = write(&read_text(&write(&all)).unwrap());
        if theirs == ours {
            return None;
        }
        if let Ok(dir) = std::env::var("DUMP") {
            std::fs::write(format!("{dir}/occt.brep"), &theirs).unwrap();
            std::fs::write(format!("{dir}/rust.brep"), &ours).unwrap();
        }
        Some(compare_texts(&theirs, &ours, &Options::default()).unwrap().text())
    }
}

/// What differs in the paves on edges that are not of the section.
fn paves(bt: &BuildTool, hds: &Rc<HDataStructure>, occt: &Value) -> Option<String> {
    let ds = hds.ds();
    let mut b = Builder1::new(bt);
    if let Err(e) = b.perform(hds) {
        return Some(format!("the second Perform: {e}"));
    }
    let edge = |v: &Value| topods::edge(&ds.shape(int(v), false)).unwrap().oriented(Orientation::Forward);
    for r in occt.as_array().unwrap() {
        let t = ShapeEnum::from_i32(int(&r[5])).unwrap();
        let mut g = match int(&r[3]) {
            0 => g_cut_unsh(t, t),
            1 => g_com_unsh(t, t),
            _ => GTopo::new(
                [[false; 3], [false, false, true], [false, true, false]],
                t,
                t,
                Config::UnshGeometry,
                Config::UnshGeometry,
            ),
        };
        if int(&r[3]) == 2 {
            g.change_config(Config::DiffOriented, Config::SameOriented);
        }
        b.edge_reference = edge(&r[1]);
        b.face_reference = topods::face(&ds.shape(int(&r[2]), false)).unwrap();
        b.faces2d = int(&r[4]) == 1;
        let mut filled = || -> occt_topopebrep::Result<Vec<Value>> {
            let mut pvs = PaveSet::new(&b.edge_reference)?;
            b.g_fill_point_topology_pvs(&edge(&r[0]), &g, &mut pvs)?;
            let mut l = Vec::new();
            pvs.init_loop()?;
            while pvs.more_loop() {
                let of = pvs.current_loop()?.get();
                let p = of.as_pave().unwrap();
                l.extend([json!(p.parameter()), json!(p.vertex().orientation() as i32), json!(p.has_same_domain())]);
                l.extend([json!(of.is_shape()), json!(p.interference_type() as i32)]);
                pvs.next_loop()?;
            }
            Ok(l)
        };
        let same = match (filled(), &r[6]) {
            (Err(_), Value::String(_)) => true,
            (Ok(l), Value::Array(o)) => {
                l.len() == o.len() && l.iter().zip(o).all(|(a, b)| if a.is_f64() { f(a) == f(b) } else { a == b })
            }
            _ => false,
        };
        if !same {
            return Some(format!("paves {:?}, OCCT {r}", filled()));
        }
    }
    None
}

fn run(case: &Value) -> Option<String> {
    let hds = data_structure(case);
    let ds = hds.ds();
    // Two bodies: with their pcurves remembered, and all three made.
    let bodies = case.get("s1").map(|s1| (ds.shape(int(s1), false), ds.shape(int(&case["s2"]), false)));
    let pcurves = bodies.is_some();
    let approx = case.get("approx").is_some_and(|a| a.as_bool().unwrap());
    let curves = if approx { OutCurveType::Approx } else { OutCurveType::BSpline1 };
    let mut bt = BuildTool::new(&GeomTool::new(curves, true, pcurves, pcurves));
    if let Some((s1, s2)) = &bodies {
        fc2d_prepare(s1, s2);
        if case.get("paves").is_some() {
            fdscnx_prepare(&hds);
        }
    } else {
        bt.set_over_write(false);
        bt.set_translate(false);
    }
    let mut coup = HBuilder::new(&bt);
    match (coup.perform(&hds), &case["perform"]) {
        (Err(_), Value::String(_)) => return None,
        (Err(e), _) => return Some(format!("Perform: {e}")),
        (Ok(()), Value::String(s)) => return Some(format!("Perform: OCCT {s}")),
        _ => {}
    }
    let mut l = Lists::default();
    for i in 1..=ds.nb_curves() {
        l.add(coup.new_edges(i));
    }
    for i in 1..=ds.nb_surfaces() {
        l.add(coup.new_faces(i).unwrap());
    }
    for i in 1..=ds.nb_shapes() {
        let s = ds.shape(i, false);
        if s.shape_type() == ShapeEnum::Edge {
            for st in [State::On, State::In, State::Out] {
                l.add(coup.splits(&s, st));
            }
        }
    }
    if let Some(d) = l.differs(&case["perform"]) {
        return Some(format!("Perform: {d}"));
    }
    for m in case["merged"].as_array().unwrap() {
        if let Some((s1, s2)) = &bodies {
            let (t1, t2) = (state(&m[0]), state(&m[1]));
            match (coup.merge_shapes(s1, t1, s2, t2), &m[2]) {
                (Err(_), Value::String(_)) => return None,
                (Err(e), _) => return Some(format!("MergeShapes: {e}")),
                (Ok(()), Value::String(s)) => return Some(format!("MergeShapes: OCCT {s}")),
                _ => {}
            }
            let mut l = Lists::default();
            l.add(coup.merged(s1, t1));
            l.add(coup.merged(s2, t2));
            for i in 1..=ds.nb_shapes() {
                for st in [State::On, State::In, State::Out] {
                    l.add(coup.splits(&ds.shape(i, false), st));
                }
            }
            let d = l.differs(&m[2]).map(|d| format!("MergeShapes: {d}"));
            return d.or_else(|| paves(&bt, &hds, case.get("paves")?));
        }
        let s = ds.shape(int(&m[0]), false);
        match (coup.merge_solid(&s, State::In), &m[1]) {
            (Err(_), Value::String(_)) => return None,
            (Err(e), _) => return Some(format!("MergeSolid: {e}")),
            (Ok(()), Value::String(s)) => return Some(format!("MergeSolid: OCCT {s}")),
            _ => {}
        }
        let mut l = Lists::default();
        l.add(coup.merged(&s, State::In));
        for i in 1..=ds.nb_shapes() {
            l.add(coup.splits(&ds.shape(i, false), State::In));
        }
        if let Some(d) = l.differs(&m[1]) {
            return Some(format!("MergeSolid: {d}"));
        }
    }
    None
}

fn run_all(name: &str) {
    let only = std::env::var("ONLY").unwrap_or_default();
    let (mut n, mut bad) = (0, 0);
    for case in golden(name) {
        let what = case["name"].as_str().unwrap();
        if !only.is_empty() && !what.starts_with(&format!("{only} ")) {
            continue;
        }
        n += 1;
        if let Some(d) = run(&case) {
            bad += 1;
            println!("{what}\n    {}", d.chars().take(1500).collect::<String>());
        }
    }
    println!("{} of {n} are OCCT's", n - bad);
    assert_eq!(bad, 0);
}

#[test]
fn builds_what_occt_builds() {
    run_all("tob_hbuilder");
}

#[test]
fn builds_what_occt_builds_of_two_bodies() {
    run_all("tob_hbuilder_pairs");
}

#[test]
fn builds_what_occt_builds_of_some_shells_faces_and_compounds() {
    run_all("tob_hbuilder_parts_small");
}

#[test]
fn builds_what_occt_builds_on_an_extended_surface() {
    run_all("tob_hbuilder_bounded_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn builds_what_occt_builds_of_many_two_bodies() {
    run_all("tob_hbuilder_pairs_many");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn builds_what_occt_builds_with_approximated_curves() {
    run_all("tob_hbuilder_approx");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn builds_what_occt_builds_on_extended_surfaces() {
    run_all("tob_hbuilder_bounded");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn builds_what_occt_builds_of_shells_faces_and_compounds() {
    run_all("tob_hbuilder_parts");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn builds_what_occt_builds_many_times() {
    run_all("tob_hbuilder_many");
}
