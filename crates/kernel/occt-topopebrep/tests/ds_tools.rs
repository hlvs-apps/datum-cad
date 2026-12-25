// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The tools of `TopOpeBRepDS` on data structures that `TopOpeBRep_DSFiller` of OCCT 8.0.2 filled from two solids
//! (`oracle/topopebrepds_tools.cpp`): each tool gets the data structure that OCCT had before it, and has to make the one
//! that OCCT had after it.

use std::rc::Rc;

use occt_gp::Pnt;
use occt_testkit::{f, golden};
use occt_topo::{top_exp, topods, IndexedMapOfShape, Orientation, Shape, ShapeEnum, State};
use occt_topopebrep::ds::{
    self, Check, Config, Curve, CurvePointInterference, DataMapOfShapeListOfShapeOn1State, EdgeVertexInterference,
    FaceEdgeInterference, Filter, GapFiller, HDataStructure, HInterference, Interference, InterferenceClass, Kind,
    ListOfShapeOn1State, Point, Reducer, SameDomains, ShapeShapeInterference, SolidSurfaceInterference,
    SurfaceCurveInterference, Tki, Transition,
};
use occt_topopebrep::tool::ShapeClassifier;
use occt_topopebrep::Handle;
use serde_json::{json, Value};

fn int(v: &Value) -> i32 {
    v.as_i64().expect("a whole number") as i32
}

fn list(v: &Value) -> &Vec<Value> {
    v.as_array().expect("a list")
}

fn orientation(i: i32) -> Orientation {
    Orientation::from_i32(i).expect("an orientation")
}

fn state(i: i32) -> State {
    [State::In, State::Out, State::On, State::Unknown][i as usize]
}

fn config(i: i32) -> Config {
    [Config::UnshGeometry, Config::SameOriented, Config::DiffOriented][i as usize]
}

fn kind(i: i32) -> Kind {
    use Kind::*;
    [Point, Curve, Surface, Vertex, Edge, Wire, Face, Shell, Solid, CompSolid, Compound, Unknown][i as usize]
}

/// The shapes of a case, by their index in the compound.
struct Shapes(IndexedMapOfShape);

impl Shapes {
    fn read(text: &Value) -> Self {
        let c = occt_topo::brep_tools::read(text.as_str().expect("text")).expect("BREP text").shape;
        let mut m = IndexedMapOfShape::new();
        top_exp::map_shapes_all(&c, &mut m, true, true);
        Self(m)
    }

    fn get(&self, v: &Value) -> Shape {
        if v.is_null() {
            return Shape::default();
        }
        self.0.find_key(int(&v[0]) as usize).oriented(orientation(int(&v[1])))
    }

    fn all(&self, v: &Value) -> Vec<Shape> {
        list(v).iter().map(|s| self.get(s)).collect()
    }

    fn name(&self, s: &Shape) -> Value {
        if s.is_null() {
            return Value::Null;
        }
        json!([self.0.find_index(s), s.orientation() as i32])
    }

    fn names(&self, l: &[Shape]) -> Value {
        Value::Array(l.iter().map(|s| self.name(s)).collect())
    }
}

fn interference(v: &Value) -> HInterference {
    let i = |k: usize| int(&v[k]);
    let mut t = Transition::from_states(
        state(i(2)),
        state(i(3)),
        ShapeEnum::from_i32(i(4)).expect("a shape type"),
        ShapeEnum::from_i32(i(5)).expect("a shape type"),
    );
    t.set_index_before(i(6));
    t.set_index_after(i(7));
    let (sk, s, gk, g) = (kind(i(8)), i(9), kind(i(10)), i(11));
    let (gb, c, p) = (i(12) != 0, config(i(13)), f(&v[14]));
    match i(1) {
        0 => Handle::new(Interference::new(t, sk, s, gk, g)),
        1 => CurvePointInterference::new(t, sk, s, gk, g, p),
        2 => SurfaceCurveInterference::new(t, sk, s, gk, g, None),
        3 => SolidSurfaceInterference::new(t, sk, s, gk, g),
        4 => ShapeShapeInterference::new(t, sk, s, gk, g, gb, c),
        5 => {
            let h = EdgeVertexInterference::with_support_type(t, sk, s, g, gb, c, p);
            h.change(|x| x.set_geometry_type(gk));
            h
        }
        _ => {
            let h = FaceEdgeInterference::new(t, s, g, gb, c);
            h.change(|x| {
                x.set_support_type(sk);
                x.set_geometry_type(gk);
            });
            h
        }
    }
}

/// A data structure of the oracle, and its interferences by their number.
fn load(v: &Value, shapes: &Shapes) -> (Rc<HDataStructure>, Vec<HInterference>) {
    let hds = HDataStructure::new();
    let d = hds.ds();
    let table: Vec<HInterference> = list(&v["interferences"]).iter().map(interference).collect();
    let of = |l: &Value| -> Vec<HInterference> { list(l).iter().map(|i| table[int(i) as usize].clone()).collect() };
    for s in list(&v["shapes"]) {
        let i = d.add_shape_with_rank(&shapes.get(&s[0]), int(&s[2]));
        d.set_same_domain_ref(i, int(&s[3]));
        d.set_same_domain_ori(i, config(int(&s[4])));
        d.set_same_domain_ind(i, int(&s[5]));
        d.change_shape_same_domain(i, |l| *l = shapes.all(&s[6])).expect("the shape");
        d.change_shape_interferences(i, |l| *l = of(&s[7])).expect("the shape");
        d.change_keep_shape(i, int(&s[1]) != 0);
    }
    for s in list(&v["surfaces"]) {
        let i = d.add_surface(&Default::default());
        d.change_surface_interferences(i, |l| *l = of(s));
    }
    for c in list(&v["curves"]) {
        let mut curve = Curve::default();
        curve.set_shapes(&shapes.get(&c[0]), &shapes.get(&c[1]));
        curve.change_keep(int(&c[2]) != 0);
        let i = d.add_curve(&mut curve);
        d.change_curve_interferences(i, |l| *l = of(&c[3]));
    }
    for p in list(&v["points"]) {
        let mut point = Point::new(Pnt::new(f(&p[0]), f(&p[1]), f(&p[2])), f(&p[3]));
        point.change_keep(int(&p[4]) != 0);
        let i = d.add_point(&point);
        d.change_point_interferences(i, |l| *l = of(&p[5]));
    }
    for e in list(&v["section"]) {
        d.add_section_edge(&topods::edge(&shapes.get(e)).expect("an edge"));
    }
    (hds, table)
}

/// The data structure as the oracle prints it.
fn dump(hds: &HDataStructure, shapes: &Shapes, old: &[HInterference]) -> Value {
    let d = hds.ds();
    let mut seen: Vec<HInterference> = Vec::new();
    let mut of = |l: Vec<HInterference>| -> Value {
        let id = |i: HInterference| match seen.iter().position(|x| Handle::is_same(x, &i)) {
            Some(n) => n,
            None => {
                seen.push(i);
                seen.len() - 1
            }
        };
        json!(l.into_iter().map(id).collect::<Vec<_>>())
    };
    let shape = |i: i32, of: &mut dyn FnMut(Vec<HInterference>) -> Value| {
        json!([
            shapes.name(&d.shape(i, false)),
            i32::from(d.keep_shape(i, true)),
            d.ancestor_rank(i),
            d.same_domain_ref(i),
            d.same_domain_ori(i) as i32,
            d.same_domain_ind(i),
            shapes.names(&d.shape_same_domain(i)),
            of(d.shape_interferences(i, false).expect("the shape"))
        ])
    };
    let s: Vec<Value> = (1..=d.nb_shapes()).map(|i| shape(i, &mut of)).collect();
    let surfaces: Vec<Value> = (1..=d.nb_surfaces()).map(|i| of(d.surface_interferences(i))).collect();
    let curves: Vec<Value> = (1..=d.nb_curves())
        .map(|i| {
            let c = d.curve(i);
            let l = of(d.curve_interferences(i));
            json!([shapes.name(c.shape1()), shapes.name(c.shape2()), i32::from(c.keep()), l])
        })
        .collect();
    let points: Vec<Value> = (1..=d.nb_points())
        .map(|i| {
            let p = d.point(i).expect("the point");
            let (x, y, z) = p.point().coord();
            json!([x, y, z, p.tolerance(), i32::from(p.keep()), of(d.point_interferences(i))])
        })
        .collect();
    let section: Vec<Value> =
        (1..=d.nb_section_edges()).map(|i| shapes.name(&d.section_edge(i, false).expect("the edge"))).collect();
    let table: Vec<Value> = seen
        .iter()
        .map(|h| {
            let i = h.get();
            let n = old.iter().position(|x| Handle::is_same(x, h)).map_or(-1, |n| n as i32);
            let class = match i.class() {
                InterferenceClass::Interference => 0,
                InterferenceClass::CurvePoint(_) => 1,
                InterferenceClass::SurfaceCurve(_) => 2,
                InterferenceClass::SolidSurface => 3,
                InterferenceClass::ShapeShape(_) => 4,
                InterferenceClass::EdgeVertex(_) => 5,
                InterferenceClass::FaceEdge(_) => 6,
            };
            let (gb, c) = i.as_shape_shape().map_or((0, 0), |s| (i32::from(s.g_bound()), s.config() as i32));
            let par = i.as_edge_vertex().map(|x| x.parameter()).or(i.as_curve_point().map(|x| x.parameter()));
            let t = i.transition();
            json!([
                n,
                class,
                t.before() as i32,
                t.after() as i32,
                t.shape_before() as i32,
                t.shape_after() as i32,
                t.index_before(),
                t.index_after(),
                i.support_type() as i32,
                i.support(),
                i.geometry_type() as i32,
                i.geometry(),
                gb,
                c,
                par.unwrap_or(0.0)
            ])
        })
        .collect();
    json!({"shapes": s, "surfaces": surfaces, "curves": curves, "points": points, "section": section,
           "interferences": table})
}

/// Where two values differ first; numbers have to be the same to the last bit.
fn difference(path: &str, rust: &Value, occt: &Value) -> Option<String> {
    match (rust, occt) {
        (Value::Array(a), Value::Array(b)) => {
            if let Some(d) =
                a.iter().zip(b).enumerate().find_map(|(i, (x, y))| difference(&format!("{path}[{i}]"), x, y))
            {
                return Some(d);
            }
            (a.len() != b.len()).then(|| format!("{path}: {} entries, OCCT {}", a.len(), b.len()))
        }
        (Value::Object(a), Value::Object(b)) => {
            a.iter().find_map(|(k, x)| difference(&format!("{path}.{k}"), x, &b[k.as_str()]))
        }
        (Value::Number(a), Value::Number(b)) => {
            let (x, y) = (a.as_f64(), b.as_f64());
            (x != y).then(|| format!("{path}: {a}, OCCT {b}"))
        }
        _ => (rust != occt).then(|| format!("{path}: {rust}, OCCT {occt}")),
    }
}

fn splits(v: &Value, shapes: &Shapes) -> DataMapOfShapeListOfShapeOn1State {
    let mut m = DataMapOfShapeListOfShapeOn1State::new();
    for e in list(v) {
        let mut l = ListOfShapeOn1State::new();
        l.split(int(&e[1]) != 0);
        *l.change_list_on_state() = shapes.all(&e[2]);
        m.add(&shapes.get(&e[0]), l);
    }
    m
}

/// What the tools that only answer say, in the form of the oracle.
fn answers(hds: &Rc<HDataStructure>, shapes: &Shapes, esp: &DataMapOfShapeListOfShapeOn1State) -> Value {
    let d = hds.ds();
    let all: Vec<(i32, Shape)> =
        (1..=d.nb_shapes()).map(|i| (i, d.shape(i, true))).filter(|(_, s)| !s.is_null()).collect();
    let of_type = |t: ShapeEnum| all.iter().filter(move |(_, s)| s.shape_type() == t);

    let mut connex = Vec::new();
    for (i, s) in all.iter().filter(|(_, s)| matches!(s.shape_type(), ShapeEnum::Edge | ShapeEnum::Face)) {
        if !ds::fdscnx_has_connex_face(s, hds).unwrap() {
            continue;
        }
        let l = ds::fdscnx_edge_connexity_same_shape(s, hds).unwrap();
        let mut others = Vec::new();
        if s.shape_type() == ShapeEnum::Face {
            for e in &l {
                let mut lf = Vec::new();
                ds::fdscnx_face_edge_connex_faces(s, e, hds, &mut lf).unwrap();
                others.push(shapes.names(&lf));
            }
        }
        connex.push(json!([i, shapes.names(&l), others]));
    }

    let sam = SameDomains::prepare(hds);
    let mut samdom = Vec::new();
    for (i, s) in all.iter().filter(|(_, s)| hds.has_same_domain(s, true)) {
        let (mut l1, mut l2, mut so, mut dor) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        sam.s1s2(s, &mut l1, &mut l2);
        sam.sordor(s, &mut so, &mut dor);
        samdom.push(json!([i, shapes.names(&l1), shapes.names(&l2), shapes.names(&so), shapes.names(&dor)]));
    }

    let mut shareg = Vec::new();
    for (i, s) in of_type(ShapeEnum::Edge) {
        let mut le = Vec::new();
        let n = ds::tool::e_share_g(hds, &topods::edge(s).unwrap(), &mut le).unwrap_or(-1);
        if n == 0 {
            continue;
        }
        let mut v: Vec<i32> = le.iter().map(|e| d.shape_index(e, true)).collect();
        v.sort();
        let mut cs = Vec::new();
        for j in v {
            let mut c = 0;
            let bound = esp.contains(s) && esp.contains(&d.shape(j, true));
            let ok = bound && ds::tool::get_config(hds, esp, *i, j, &mut c).unwrap();
            cs.push(json!([j, i32::from(ds::tool::share_g(hds, *i, j)), i32::from(ok), c]));
        }
        shareg.push(json!([i, n, cs]));
    }

    let mut esd = Vec::new();
    for (i, _) in of_type(ShapeEnum::Edge).filter(|(_, s)| hds.has_same_domain(s, true)) {
        for (j, face) in of_type(ShapeEnum::Face) {
            let mut k = 0;
            if ds::tool::get_esd(hds, face, *i, &mut k) {
                esd.push(json!([i, j, k]));
            }
        }
    }

    let mut tr = Vec::new();
    for (i, _) in of_type(ShapeEnum::Edge) {
        let mut tki = Tki::new();
        tki.fill_on_geometry(&d.shape_interferences(*i, true).unwrap()).unwrap();
        tki.init();
        while let Some((k, g, l)) = tki.value() {
            let (mut b, mut a) = (State::Unknown, State::Unknown);
            let (mut ib, mut bd, mut ia, mut ad) = (0, 0, 0, 0);
            ds::fun_ds_get_tr(d, *i, g, l, &mut b, &mut ib, &mut bd, &mut a, &mut ia, &mut ad).unwrap();
            tr.push(json!([i, k as i32, g, b as i32, ib, bd, a as i32, ia, ad]));
            tki.next();
        }
    }

    let mut chk = Check::new(hds);
    let (intg, sam, one) = (chk.chk_intg().unwrap(), chk.chk_intg_sam_dom(), chk.one_vertex_on_pnt().unwrap());
    let check = json!([i32::from(intg), i32::from(sam), i32::from(one), chk.print_intg()]);
    json!({"connex": connex, "samdom": samdom, "shareg": shareg, "esd": esd, "tr": tr, "check": check})
}

/// Changes the interferences of each shape of one type.
fn each(
    hds: &HDataStructure,
    t: ShapeEnum,
    f: impl Fn(&mut Vec<HInterference>, i32),
) -> occt_topopebrep::Result<()> {
    let d = hds.ds();
    for i in 1..=d.nb_shapes() {
        if d.keep_shape(i, true) && d.shape(i, true).shape_type() == t {
            d.change_shape_interferences(i, |l| f(l, i))?;
        }
    }
    Ok(())
}

/// The selections that none of the tools uses, one after the other on the interferences of each shape.
fn select(hds: &HDataStructure) -> occt_topopebrep::Result<()> {
    let d = hds.ds();
    for i in 1..=d.nb_shapes() {
        d.change_shape_interferences(i, |l| {
            let (Some(first), Some(last)) = (l.first().cloned(), l.last().cloned()) else {
                return;
            };
            let (mut a, mut b, mut c) = (Vec::new(), Vec::new(), Vec::new());
            ds::fun_select_g_iinterference(l, last.get().geometry(), &mut a);
            ds::fun_select_s_iinterference(l, first.get().support(), &mut b);
            ds::fun_select_traor_iinterference(l, Orientation::Reversed, &mut c).unwrap();
            c.append(l);
            l.append(&mut b);
            l.append(&mut c);
            l.append(&mut a);
        })?;
    }
    Ok(())
}

/// The lists of interferences of a data structure: a tool that does something changes them.
fn lists(v: &Value) -> [&Value; 3] {
    [&v["shapes"], &v["curves"], &v["interferences"]]
}

/// `skip`: the numbers of the cases that are not compared.
fn compare(name: &str, skip: &[usize]) {
    let mut wrong = Vec::new();
    let mut changed = std::collections::BTreeMap::new();
    for (n, c) in golden(name).iter().enumerate().filter(|(n, _)| !skip.contains(n)) {
        let shapes = Shapes::read(&c["text"]);
        let esp = splits(&c["esp"], &shapes);
        let stages = list(&c["stages"]);
        ds::fdscnx_prepare(&load(&stages[0]["in"], &shapes).0);
        let mut classifier = ShapeClassifier::new();
        for s in stages {
            let (hds, old) = load(&s["in"], &shapes);
            let stage = s["name"].as_str().unwrap();
            let mut filter = Filter::new(&hds, Some(&mut classifier));
            let mut reducer = Reducer::new(&hds);
            let r = match stage {
                "gap_filler" => GapFiller::new(&hds).perform(),
                "filter_edge" => filter.process_edge_interferences(),
                "filter_curve" => {
                    filter.process_curve_interferences();
                    Ok(())
                }
                "reducer_edge" => reducer.process_edge_interferences(),
                "filter_face" => filter.process_face_interferences(&esp),
                "reducer_face" => reducer.process_face_interferences(&esp),
                "symmetric" => each(&hds, ShapeEnum::Edge, |l, i| {
                    ds::fun_unkeep_e_symetrictransitions(l, hds.ds(), i).unwrap();
                }),
                "double_bound" => each(&hds, ShapeEnum::Face, |l, i| {
                    ds::fun_unkeep_f_double_g_bound_interferences(l, hds.ds(), i);
                }),
                "select" => select(&hds),
                _ => panic!("the stage {stage}"),
            };
            let what = format!("case {n} ({}) {stage}", c["name"].as_str().unwrap());
            if s["out"] == "error" {
                *changed.entry("error".to_string()).or_insert(0) += 1;
                if r.is_ok() {
                    wrong.push(format!("{what}: no error, but OCCT throws"));
                }
                continue;
            }
            if let Err(e) = r {
                wrong.push(format!("{what}: {e}"));
                continue;
            }
            // Does the tool do anything here? The first column of an interference is its number before.
            *changed.entry(stage.to_string()).or_insert(0) += i32::from(lists(&s["in"]) != lists(&s["out"]));
            if let Some(d) = difference("", &dump(&hds, &shapes, &old), &s["out"]) {
                wrong.push(format!("{what}: {d}"));
            }
        }
        if c["ask"].is_null() {
            continue;
        }
        let last = &stages.last().expect("a stage")["out"];
        if let Some(d) = difference("", &answers(&load(last, &shapes).0, &shapes, &esp), &c["ask"]) {
            wrong.push(format!("case {n} ({}) ask: {d}", c["name"].as_str().unwrap()));
        }
    }
    println!("data structures that a tool changed: {changed:?}");
    ds::fdscnx_close();
    assert!(wrong.is_empty(), "{} differ:\n{}", wrong.len(), wrong.join("\n"));
}

#[test]
fn tools_make_what_occt_makes() {
    compare("topopebrepds_tools_small", &[]);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn tools_make_what_occt_makes_on_all_pairs() {
    compare("topopebrepds_tools", &LISTS_BROKEN_OF_PAIRS);
}

/// Where `FUN_select3dI` of OCCT removes from a list with an iterator of another one: what is left of the interferences
/// of an edge then is chance. Here in the data structures changed at random, below in those of the pairs.
const LISTS_BROKEN: [usize; 65] = [
    13, 29, 30, 46, 163, 165, 169, 175, 185, 259, 281, 378, 380, 390, 392, 393, 476, 607, 618, 621, 641, 706, 738,
    837, 842, 865, 969, 974, 1067, 1072, 1075, 1079, 1086, 1088, 1104, 1153, 1155, 1191, 1301, 1309, 1311, 1315,
    1316, 1322, 1331, 1399, 1525, 1538, 1632, 1653, 1662, 1752, 1761, 1764, 1783, 1984, 1989, 1992, 1996, 2072, 2095,
    2110, 2173, 2221, 2232,
];
const LISTS_BROKEN_OF_PAIRS: [usize; 4] = [158, 159, 164, 165];

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn tools_make_what_occt_makes_of_changed_data_structures() {
    compare("topopebrepds_fuzz", &LISTS_BROKEN);
}
