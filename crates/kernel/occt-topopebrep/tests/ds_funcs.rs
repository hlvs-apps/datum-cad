// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopTrans_SurfaceTransition`, the functions of `TopOpeBRepDS` that look at the geometry of an edge and its faces, and
//! `TopOpeBRepDS_BuildTool`, against OCCT 8.0.2 (`oracle/topopebrepds_funcs.cpp`).

use std::sync::Arc;

use occt_geom::bspline_curve::BSplineCurve;
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d, Line2d};
use occt_geom::{GeomCurve, HCurve};
use occt_gp::{Dir, Dir2d, Pnt, Pnt2d, Vec2d, Vec3};
use occt_testkit::{f, fa, golden};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{
    top_exp, topods, Builder, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, State,
};
use occt_topopebrep::ds::{
    self, BuildTool, Config, Curve, CurvePointInterference, DataStructure, HDataStructure, Kind, Point, Surface,
    SurfaceCurveInterference, Transition,
};
use occt_topopebrep::tool::{self, GeomTool, OutCurveType};
use occt_topopebrep::top_trans::SurfaceTransition;
use occt_topopebrep::Result;
use serde_json::{json, Value};

fn int(v: &Value) -> i32 {
    v.as_i64().expect("a whole number") as i32
}

fn flag(v: &Value) -> bool {
    int(v) != 0
}

fn list(v: &Value) -> &Vec<Value> {
    v.as_array().expect("a list")
}

fn dir(v: &Value) -> Dir {
    // What a gp_Dir holds: to make a direction of it once more could change its last bits.
    let a: [f64; 3] = fa(v);
    Dir::from_xyz_unchecked(occt_gp::XYZ::new(a[0], a[1], a[2]))
}

fn pnt(v: &Value) -> Pnt {
    let a: [f64; 3] = fa(v);
    Pnt::new(a[0], a[1], a[2])
}

fn of_dir(d: &Dir) -> Value {
    json!([d.x(), d.y(), d.z()])
}

/// Where two values differ first; numbers have to be the same to the last bit.
fn difference(path: &str, rust: &Value, occt: &Value) -> Option<String> {
    match (rust, occt) {
        (Value::Array(a), Value::Array(b)) => {
            let d = a.iter().zip(b).enumerate().find_map(|(i, (x, y))| difference(&format!("{path}[{i}]"), x, y));
            d.or_else(|| (a.len() != b.len()).then(|| format!("{path}: {} entries, OCCT {}", a.len(), b.len())))
        }
        (Value::Number(a), Value::Number(b)) => {
            (a.as_f64() != b.as_f64()).then(|| format!("{path}: {a}, OCCT {b}"))
        }
        _ => (rust != occt).then(|| format!("{path}: {rust}, OCCT {occt}")),
    }
}

/// The shapes of a solid by their index.
struct Shapes(IndexedMapOfShape);

impl Shapes {
    fn read(text: &Value) -> Self {
        let c = occt_topo::brep_tools::read(text.as_str().expect("text")).expect("BREP text").shape;
        let mut m = IndexedMapOfShape::new();
        top_exp::map_shapes_all(&c, &mut m, true, true);
        Self(m)
    }

    fn shape(&self, v: &Value) -> Shape {
        self.0.find_key(int(v) as usize).clone()
    }

    fn edge(&self, v: &Value) -> Edge {
        topods::edge(&self.shape(v)).expect("an edge")
    }

    fn face(&self, v: &Value) -> Face {
        topods::face(&self.shape(v)).expect("a face")
    }

    fn of_type(&self, t: ShapeEnum) -> Vec<(i32, Shape)> {
        self.0.iter().enumerate().filter(|(_, s)| s.shape_type() == t).map(|(i, s)| (i as i32 + 1, s.clone())).collect()
    }
}

fn transition(c: &Value) -> Option<String> {
    let mut t = SurfaceTransition::new();
    let o = |v: &Value| Orientation::from_i32(int(v)).expect("an orientation");
    for (i, s) in list(&c["steps"]).iter().enumerate() {
        let r = match int(&s[0]) {
            0 => t.reset_flat(&dir(&s[1]), &dir(&s[2])),
            1 => t.reset(&dir(&s[1]), &dir(&s[2]), &dir(&s[3]), &dir(&s[4]), f(&s[5]), f(&s[6])),
            2 => t.compare_flat(f(&s[1]), &dir(&s[2]), o(&s[3]), o(&s[4])),
            _ => t.compare(f(&s[1]), &dir(&s[2]), &dir(&s[3]), &dir(&s[4]), f(&s[5]), f(&s[6]), o(&s[7]), o(&s[8])),
        };
        r.expect("a step");
        let now = json!([t.state_before().unwrap() as i32, t.state_after().unwrap() as i32]);
        if let Some(d) = difference(&format!("step {i}"), &now, list(s).last().unwrap()) {
            return Some(d);
        }
    }
    None
}

/// The answer of a function, `"error"` where it throws.
fn or_error(r: Result<Value>) -> Value {
    r.unwrap_or(json!("error"))
}

fn geometry(c: &Value, wrong: &mut Vec<String>, name: &str) -> usize {
    let sh = Shapes::read(&c["text"]);
    let mut n = 0;
    let mut check = |what: String, rust: Value, occt: &Value| {
        n += 1;
        if let Some(d) = difference("", &rust, occt) {
            wrong.push(format!("{name} {what}: {d}"));
        }
    };
    for p in list(&c["parameters"]) {
        let (mut u, mut v) = (0.0, 0.0);
        let ok = ds::fun_parameters(&pnt(&p[1]), &sh.shape(&p[0]), &mut u, &mut v).unwrap();
        check(format!("FUN_Parameters {p}"), json!([p[0], p[1], i32::from(ok), u, v]), p);
    }
    for d in list(&c["data"]) {
        let uv: [f64; 2] = fa(&d[1]);
        let (mut a, mut b, mut e) = (Dir::default(), Dir::default(), Dir::default());
        let (mut x, mut y) = (0.0, 0.0);
        let uv = Pnt2d::new(uv[0], uv[1]);
        let r = ds::fun_compute_geom_data(&sh.shape(&d[0]), &uv, &mut a, &mut b, &mut e, &mut x, &mut y)
            .map(|_| json!([of_dir(&a), of_dir(&b), of_dir(&e), x, y]));
        check(format!("FUN_ComputeGeomData {} {}", d[0], d[1]), or_error(r), &d[2]);
    }
    let vertices = sh.of_type(ShapeEnum::Vertex);
    for l in list(&c["edges"]) {
        let (e, f1, f2) = (sh.edge(&l[0]), sh.face(&l[1]), sh.face(&l[2]));
        let dg = brep_tool::degenerated(&e);
        let at = format!("edge {} faces {} {}", l[0], l[1], l[2]);
        let (first, last) = brep_tool::range(&e);

        let mut t = Transition::new();
        let r = ds::fun_mk_ton_f(&f1, &f2, &e, &mut t).map(|ok| json!([i32::from(ok), t.before() as i32, t.after() as i32]));
        check(format!("FUN_mkTonF {at}"), or_error(r), &l[3]);

        for of in 0..2 {
            let (mut b, mut a) = (State::Unknown, State::Unknown);
            let r = if dg || (of == 1 && !ds::fun_edgeofface(&e, &f1)) {
                Ok(())
            } else {
                ds::fun_unk_fstasta(&f1, &f2, &e, of == 1, &mut b, &mut a, None)
            };
            let r = r.map(|_| json!([b as i32, a as i32]));
            check(format!("FUN_UNKFstasta {of} {at}"), or_error(r), &l[4 + of]);
        }

        let mut p = Pnt::default();
        let r = if dg { Ok(State::Unknown) } else { ds::fun_stateedgeface(&e, &f1, &mut p) };
        check(format!("FUN_stateedgeface {at}"), or_error(r.map(|s| json!([s as i32, [p.x(), p.y(), p.z()]]))), &l[6]);

        let mut conf = Config::UnshGeometry;
        let e2 = sh.edge(&l[7][0]);
        let r = if dg || brep_tool::degenerated(&e2) { Ok(false) } else { ds::fds_config3d(&e, &e2, &mut conf) };
        check(format!("FDS_Config3d {at}"), or_error(r.map(|ok| json!([l[7][0], i32::from(ok), conf as i32]))), &l[7]);

        let v = &vertices[int(&l[1]) as usize % vertices.len()].1;
        let r = json!([i32::from(ds::fun_edgeofface(&e, &f1)), i32::from(ds::fun_vertexofedge(v, &e))]);
        check(format!("FUN_edgeofface {at}"), r, &l[8]);

        let of_vertex = |v: &Shape| -> Result<Value> {
            let v = topods::vertex(v)?;
            let (mut p, mut o, mut t) = (0.0, 0, Vec3::default());
            let ok = !dg && tool::fun_tool_par_von_e(&v, &e, &mut p)?;
            let inside = !dg && tool::tg_inside(&v, &e, &mut t, &mut o)?;
            let end = tool::fun_tool_orient_vin_e(&v, &e);
            Ok(json!([i32::from(ok), p, end, i32::from(inside), o, [t.x(), t.y(), t.z()]]))
        };
        let r: Result<Vec<Value>> = vertices.iter().map(|(_, v)| of_vertex(v)).collect();
        check(format!("vertices {at}"), or_error(r.map(Value::Array)), &l[9]);

        let mut ng = Vec3::default();
        let par = 0.3 * first + 0.7 * last;
        let r = if dg { Ok(false) } else { tool::fun_tool_nggeom_f_at_edge(par, &e, &f1, &mut ng) };
        check(format!("FUN_tool_nggeomF {at}"), or_error(r.map(|ok| json!([i32::from(ok), [ng.x(), ng.y(), ng.z()]]))), &l[10]);

        let mut x = Shape::default();
        let v = &vertices[(int(&l[0]) + int(&l[2])) as usize % vertices.len()].1;
        let ok = tool::fun_tool_e_shared(v, &f1, &f2, &mut x);
        let index = if ok { sh.0.find_index(&x) } else { 0 };
        check(format!("FUN_tool_Eshared {at}"), json!([i32::from(ok), index]), &l[11]);

        if dg {
            continue;
        }
        let states = || -> Result<Value> {
            let d = DataStructure::new();
            d.add_shape_with_rank(&e, 1);
            d.add_shape_with_rank(&f1, 1);
            let mut t = Transition::from_states(State::In, State::Out, ShapeEnum::Face, ShapeEnum::Face);
            t.set_index(2);
            for (g, p) in list(&l[12][0]).iter().enumerate() {
                d.add_point(&Point::new(Pnt::default(), 1e-7));
                let i = CurvePointInterference::new(t, Kind::Face, 2, Kind::Point, g as i32 + 1, f(p));
                d.add_shape_interference(&e, i);
            }
            let mut r = Vec::new();
            for x in list(&l[12][1]) {
                let p = f(&x[0]);
                let mut t = Transition::new();
                let ok = ds::fds_state_e_with_f2d(&d, &e, p, Kind::Point, 1, &f1, &mut t)?;
                let (mut pb, mut pa, mut p1, mut p2, mut per) = (0.0, 0.0, 0.0, 0.0, false);
                let loi = d.shape_interferences_of(&e, true);
                ds::fds_loi_inf_sup(&d, &e, p, Kind::Point, 1, &loi, &mut pb, &mut pa, &mut per)?;
                ds::fds_parbefaft(&d, &e, p, pb, pa, per, &mut p1, &mut p2)?;
                r.push(json!([p, i32::from(ok), t.before() as i32, t.after() as i32, [pb, pa, p1, p2], i32::from(per)]));
            }
            Ok(json!([l[12][0], r]))
        };
        check(format!("FDS_stateEwithF2d {at}"), or_error(states()), &l[12]);
    }
    n
}

/// The shapes that a step of the oracle makes, in a compound, and what else it prints.
fn step(s: &Value, sh: &Shapes) -> Result<(Shape, Value)> {
    let bb = Builder;
    let c = bb.make_compound();
    let args = &s["args"];
    let t = BuildTool::new(&GeomTool::new(OutCurveType::BSpline1, true, true, true));
    let vertices = |s: &Shape| -> Vec<Shape> { Explorer::find(s, ShapeEnum::Vertex).collect() };
    let mut n = Shape::default();
    let inner = |n: &Shape, e: &Edge| -> Result<()> {
        let (c3d, p, q) = brep_tool::curve_transformed(e)?;
        let par = 0.4 * p + 0.6 * q;
        let v = bb.make_vertex(&c3d.expect("a curve").d0(par)?, 1e-7).oriented(Orientation::Internal);
        bb.add(n, &v)?;
        Ok(bb.update_vertex_on_edge(&v, par, &topods::edge(n)?, 1e-7)?)
    };
    let mut more = Value::Null;
    match s["what"].as_str().unwrap() {
        "copy" => {
            let e = sh.edge(&args[0]);
            t.copy_edge(&e, &mut n)?;
            for v in vertices(&e) {
                if int(&args[0]) % 2 != 0 {
                    t.add_edge_vertex_from(&e, &mut n, &v)?;
                } else {
                    t.add_edge_vertex(&mut n, &v)?;
                    t.parameter(&n, &v, brep_tool::parameter(&topods::vertex(&v)?, &e)?)?;
                }
            }
            bb.add(&c, &n)?;
        }
        "parameter" => {
            let e = sh.edge(&args[0]);
            t.copy_edge(&e, &mut n)?;
            for v in vertices(&e) {
                t.add_edge_vertex(&mut n, &v)?;
                t.parameter(&n, &v, brep_tool::parameter(&topods::vertex(&v)?, &e)? + f(&args[1]))?;
            }
            t.update_edge(&e, &mut n)?;
            bb.add(&c, &n)?;
        }
        "parameter_on_curve" => {
            let e = sh.edge(&args[0]);
            let (c3d, p, q) = brep_tool::curve_transformed(&e)?;
            let curve = Curve::new(c3d, 1e-7, false);
            t.make_edge_of_curve(&mut n, &curve)?;
            t.range(&n, p, q)?;
            for mut v in vertices(&e) {
                t.add_edge_vertex(&mut n, &v)?;
                t.parameter_on_curve(&curve, &mut n, &mut v)?;
            }
            bb.add(&c, &n)?;
        }
        "pcurve" => {
            let (e, face) = (sh.edge(&args[0]), sh.face(&args[1]));
            let mut pc: HCurve2d = brep_tool::curve_on_surface(&e, &face).0.expect("a curve");
            Arc::make_mut(&mut pc).translate(&Vec2d::new(f(&args[2]), f(&args[3])))?;
            t.copy_edge(&e, &mut n)?;
            for v in vertices(&e) {
                t.add_edge_vertex_from(&e, &mut n, &v)?;
            }
            if flag(&args[6]) {
                inner(&n, &e)?;
            }
            let mut x = t.clone();
            x.set_over_write(flag(&args[4]));
            x.set_translate(flag(&args[5]));
            x.pcurve(&mut face.as_shape().clone(), &mut n, &pc)?;
            bb.add(&c, &n)?;
            bb.add(&c, &face)?;
        }
        "pcurve_of_curve" => {
            let (e, face) = (sh.edge(&args[0]), sh.face(&args[1]));
            let mut pc: HCurve2d = brep_tool::curve_on_surface(&e, &face).0.expect("a curve");
            let (c3d, p, q) = brep_tool::curve_transformed(&e)?;
            let mut curve = Curve::new(c3d.clone(), 1e-7, false);
            curve.set_range(f(&args[2]), f(&args[2]) + (q - p));
            t.make_edge_from_curve(&mut n, &c3d.expect("a curve"), 1e-7)?;
            t.range(&n, p, q)?;
            t.pcurve_of_curve(&mut face.as_shape().clone(), &mut n, &curve, &mut pc)?;
            let m = pc.d0(p)?;
            more = json!({"at": [m.x(), m.y()]});
            bb.add(&c, &n)?;
            bb.add(&c, &face)?;
        }
        "recompute" => {
            let (e, f1, f2) = (sh.edge(&args[0]), sh.shape(&args[1]), sh.shape(&args[2]));
            let hds = HDataStructure::new();
            let d = hds.ds();
            d.add_shape_with_rank(&f1, 1);
            d.add_shape_with_rank(&f2, 2);
            let mut curve = Curve::new(brep_tool::curve_transformed(&e)?.0, 1e-6, false);
            curve.set_shapes(&f1, &f2);
            let tr = Transition::from_orientation(Orientation::Forward);
            let sci = |i: i32| Some(SurfaceCurveInterference::new(tr, Kind::Face, i, Kind::Curve, 1, None));
            curve.set_sci(sci(1), sci(2));
            curve.change_is_walk(flag(&args[6]));
            if curve.is_walk() {
                curve.set_curve1(brep_tool::curve_on_surface(&e, &topods::face(&f1)?).0);
                curve.set_curve2(brep_tool::curve_on_surface(&e, &topods::face(&f2)?).0);
            }
            d.add_curve(&mut curve);
            t.copy_edge(&e, &mut n)?;
            for v in vertices(&e) {
                t.add_edge_vertex_from(&e, &mut n, &v)?;
            }
            inner(&n, &e)?;
            let x = BuildTool::new(&GeomTool::new(OutCurveType::BSpline1, flag(&args[3]), flag(&args[4]), flag(&args[5])));
            let mut inew = 0;
            x.recompute_curves(&mut hds.curve(1), &e, &mut topods::edge(&n)?, &mut inew, &hds)?;
            let new = hds.curve(inew);
            let range = new.range().filter(|_| inew != 0);
            let (r0, r1) = range.unwrap_or((0.0, 0.0));
            let tol = if inew != 0 { new.tolerance() } else { 0.0 };
            more = json!({"new": [inew, i32::from(range.is_some()), r0, r1, tol],
                "interferences": [d.shape_interferences(1, true)?.len(), d.shape_interferences(2, true)?.len()]});
            bb.add(&c, &n)?;
            bb.add(&c, &f1)?;
            if !f1.is_same(&f2) {
                bb.add(&c, &f2)?;
            }
        }
        "approx" => {
            let (e, f1, f2, np) = (sh.edge(&args[0]), sh.face(&args[1]), sh.face(&args[2]), int(&args[3]));
            let tool = GeomTool::new(OutCurveType::Approx, true, flag(&args[4]), flag(&args[5]));
            let (c3d, p, q) = brep_tool::curve_transformed(&e)?;
            // The points of the curves joined by lines: B-splines of degree 1
            let at = |i: i32| {
                let t = f64::from(i - 1) / f64::from(np - 1);
                (1.0 - t) * p + t * q
            };
            let knots: Vec<f64> = (1..=np).map(f64::from).collect();
            let mults: Vec<i32> = (1..=np).map(|i| if i == 1 || i == np { 2 } else { 1 }).collect();
            let c3d = c3d.expect("a curve");
            let poles: Vec<Pnt> = (1..=np).map(|i| c3d.d0(at(i)).unwrap()).collect();
            let c3d: HCurve = Arc::new(BSplineCurve::new(poles, knots.clone(), mults.clone(), 1, false)?.into());
            let joined = |face: &Face| -> Result<Option<HCurve2d>> {
                let pc = brep_tool::curve_on_surface(&e, face).0.expect("a curve");
                let poles: Vec<Pnt2d> = (1..=np).map(|i| pc.d0(at(i)).unwrap()).collect();
                let c: Curve2d = BSplineCurve2d::new(poles, knots.clone(), mults.clone(), 1, false)?.into();
                Ok(Some(Arc::new(c)))
            };
            let hds = HDataStructure::new();
            hds.ds().add_shape_with_rank(&f1, 1);
            hds.ds().add_shape_with_rank(&f2, 2);
            let mut curve = Curve::new(Some(c3d.clone()), 1e-6, true);
            curve.set_shapes(&f1, &f2);
            let tr = Transition::from_orientation(Orientation::Forward);
            let sci = |i: i32, pc| Some(SurfaceCurveInterference::new(tr, Kind::Face, i, Kind::Curve, 1, pc));
            curve.set_sci(sci(1, joined(&f1)?), sci(2, joined(&f2)?));
            hds.ds().add_curve(&mut curve);
            t.make_edge_from_curve(&mut n, &c3d, 1e-6)?;
            let ends = [
                (top_exp::first_vertex(&e, false).oriented(Orientation::Forward), 1.0),
                (top_exp::last_vertex(&e, false).oriented(Orientation::Reversed), f64::from(np)),
            ];
            for (v, par) in ends {
                t.add_edge_vertex(&mut n, &v)?;
                t.parameter(&n, &v, par)?;
            }
            let mut inew = 0;
            BuildTool::new(&tool).recompute_curves(&mut hds.curve(1), &e, &mut topods::edge(&n)?, &mut inew, &hds)?;
            let new = hds.curve(inew);
            let range = new.range().filter(|_| inew != 0);
            let (r0, r1) = range.unwrap_or((0.0, 0.0));
            let tol = if inew != 0 { new.tolerance() } else { 0.0 };
            more = json!({"new": [inew, i32::from(range.is_some()), r0, r1, tol]});
            bb.add(&c, &n)?;
            bb.add(&c, &f1)?;
            bb.add(&c, &f2)?;
        }
        "make" => {
            let face = sh.face(&args[0]);
            let (mut v, mut w, mut she, mut so) = (n.clone(), n.clone(), n.clone(), n.clone());
            let (mut fa, mut co, mut dg) = (n.clone(), n.clone(), n);
            t.make_vertex(&mut v, &Point::new(Pnt::new(1.0, 2.0, 3.0), 1e-3))?;
            let su = brep_tool::surface_transformed(&face)?.expect("a surface");
            t.make_face(&mut fa, &Surface::new(Some(su.clone()), 1e-5))?;
            t.copy_face(&face, &mut co)?;
            t.update_surface(&co, &su)?;
            t.make_wire(&mut w)?;
            for e in Explorer::find(&face, ShapeEnum::Edge) {
                t.update_surface_of_edge(&e, &face, &co)?;
                t.add_wire_edge(&mut w, &e)?;
            }
            t.closed(&mut w, true)?;
            t.add_face_wire(&mut co, &w)?;
            t.make_shell(&mut she)?;
            t.add_shell_face(&mut she, &co)?;
            t.make_solid(&mut so)?;
            t.add_solid_shell(&mut so, &she)?;
            t.set_orientation(&mut so, Orientation::Reversed)?;
            let d = DataStructure::new();
            let is = d.add_surface(&Surface::new(Some(su), 1e-4));
            let line = Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(0.0, 1.0), Dir2d::DX));
            let tr = Transition::from_orientation(Orientation::Forward);
            let mut cu = Curve::default();
            let sci = SurfaceCurveInterference::new(tr, Kind::Surface, is, Kind::Curve, 1, Some(Arc::new(line)));
            cu.set_sci(Some(sci), None);
            t.make_edge_in_ds(&mut dg, &cu, &d)?;
            t.range(&dg, 0.0, 1.0)?;
            for x in [v, fa, so, dg] {
                bb.add(&c, &x)?;
            }
        }
        what => panic!("the step {what}"),
    }
    Ok((c.into_shape(), more))
}

fn build(c: &Value, wrong: &mut Vec<String>, name: &str) -> usize {
    let steps = list(&c["steps"]);
    for s in steps {
        let what = format!("{name} {} {}", s["what"].as_str().unwrap(), s["args"]);
        match step(s, &Shapes::read(&c["text"])) {
            Err(e) if s["error"].is_null() => wrong.push(format!("{what}: {e}")),
            Err(_) => {}
            Ok(_) if !s["error"].is_null() => wrong.push(format!("{what}: no error, OCCT {}", s["error"])),
            Ok((made, more)) => {
                for k in ["at", "new", "interferences"] {
                    if let Some(d) = difference(k, &more[k], &s[k]) {
                        wrong.push(format!("{what}: {d}"));
                    }
                }
                let text = occt_shapediff::brep_write::write(&made);
                let occt = s["out"].as_str().unwrap();
                if text != occt {
                    let r = occt_shapediff::compare_texts(&text, occt, &occt_shapediff::Options::default()).unwrap();
                    if r.verdict != occt_shapediff::Verdict::Identical {
                        let l = text.lines().zip(occt.lines()).find(|(a, b)| a != b);
                        wrong.push(format!("{what}: {:?}, first line {l:?}", r.verdict));
                    }
                }
            }
        }
    }
    steps.len()
}

fn compare(name: &str) {
    let mut wrong = Vec::new();
    let (mut transitions, mut answers, mut steps) = (0, 0, 0);
    for (n, c) in golden(name).iter().enumerate() {
        let of = c["name"].as_str().unwrap_or_default();
        match c["kind"].as_str().unwrap() {
            "transition" => {
                transitions += 1;
                wrong.extend(transition(c).map(|d| format!("transition {n}: {d}")));
            }
            "geometry" => answers += geometry(c, &mut wrong, of),
            _ => steps += build(c, &mut wrong, of),
        }
    }
    println!("{transitions} transitions, {answers} answers, {steps} steps of the build tool");
    let shown: Vec<&str> = wrong.iter().take(60).map(String::as_str).collect();
    assert!(wrong.is_empty(), "{} differ:\n{}", wrong.len(), shown.join("\n"));
}

#[test]
fn functions_answer_what_occt_answers() {
    compare("topopebrepds_funcs_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn functions_answer_what_occt_answers_on_all_solids() {
    compare("topopebrepds_funcs");
}

#[test]
fn approximated_curves_are_those_of_occt() {
    compare("topopebrepds_approx_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn approximated_curves_are_those_of_occt_on_all_solids() {
    compare("topopebrepds_approx");
}
