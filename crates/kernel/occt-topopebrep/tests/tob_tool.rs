// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopOpeBRepTool`, and the classes of `TopOpeBRepBuild` that can be called alone, against OCCT
//! (`oracle/tob_tool.cpp`).

use std::collections::BTreeMap;

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder2::modifier::Transform;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{CurveType, SurfaceType};
use occt_gp::{Dir, Dir2d, Pnt, Pnt2d, Trsf, Vec3};
use occt_shapediff::brep_write::write;
use occt_shapediff::read_text;
use occt_testkit::{f, golden, golden_path, ulps};
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Builder, Edge, Explorer, IndexedMapOfShape, Orientation, Shape, ShapeEnum,
};
use occt_topopebrep::build::*;
use occt_topopebrep::tool::corriso::{Corriso, Recadre};
use occt_topopebrep::tool::*;
use occt_topopebrep::Result;
use serde_json::{json, Value};

/// The numbers and words a call gave, in the order of the oracle.
type Row = Vec<Value>;

fn pt(p: &Pnt) -> Row {
    vec![json!(p.x()), json!(p.y()), json!(p.z())]
}

fn vc(p: &Vec3) -> Row {
    vec![json!(p.x()), json!(p.y()), json!(p.z())]
}

fn p2(p: &Pnt2d) -> Row {
    vec![json!(p.x()), json!(p.y())]
}

fn or_false(ok: bool, r: Row) -> Row {
    if ok {
        r
    } else {
        vec![json!(false)]
    }
}

fn curve(c: Option<&HCurve2d>, first: f64, last: f64) -> Result<Value> {
    let Some(c) = c else {
        return Ok(Value::Null);
    };
    let name = match &**c {
        Curve2d::Line(_) => "Geom2d_Line",
        Curve2d::Circle(_) => "Geom2d_Circle",
        Curve2d::Ellipse(_) => "Geom2d_Ellipse",
        Curve2d::Hyperbola(_) => "Geom2d_Hyperbola",
        Curve2d::Parabola(_) => "Geom2d_Parabola",
        Curve2d::Bezier(_) => "Geom2d_BezierCurve",
        Curve2d::BSpline(_) => "Geom2d_BSplineCurve",
        Curve2d::Trimmed(_) => "Geom2d_TrimmedCurve",
        Curve2d::Offset(_) => "Geom2d_OffsetCurve",
    };
    let mut r = vec![json!(name)];
    for t in [0.0, 0.3, 0.7, 1.0] {
        let d = c.d1((1.0 - t) * first + t * last)?;
        r.extend([d.p.x(), d.p.y(), d.d1.x(), d.d1.y()].map(|x| json!(x)));
    }
    Ok(Value::Array(r))
}

struct Body {
    s: Shape,
    faces: IndexedMapOfShape,
    edges: IndexedMapOfShape,
}

fn bare(e: &Edge) -> Edge {
    let (c, a, z) = bt::curve_transformed(e).unwrap();
    let x = Builder.make_edge(c, 1.0e-7);
    Builder.range(&x, a, z, false).unwrap();
    x
}

fn x_is_line(e: &Edge) -> bool {
    BRepAdaptorCurve::new(e).unwrap().get_type() == CurveType::Line
}

fn on_edge(e: &Edge, t: f64) -> f64 {
    let (mut a, mut z) = (0.0, 0.0);
    fun_tool_bounds(e, &mut a, &mut z).unwrap();
    (1.0 - t) * a + t * z
}

fn blocks(ss: &mut dyn ShapeSetClass) -> Result<Value> {
    let mut bb = BlockBuilder::from_shape_set(ss)?;
    let mut l = Vec::new();
    bb.init_block();
    while bb.more_block() {
        let mut it = bb.block_iterator()?;
        let mut r = vec![json!(bb.current_block_is_regular()?)];
        it.initialize();
        while it.more() {
            r.push(json!(bb.element_at(&it)?.orientation() as i32));
            it.next();
        }
        l.push(Value::Array(r));
        bb.next_block();
    }
    Ok(Value::Array(l))
}

fn call(b: &Body, name: &str, a: &[Value]) -> Result<Row> {
    let n = |i: usize| f(&a[i]);
    let int = |i: usize| a[i].as_i64().unwrap() as i32;
    let face = |i: usize| topods::face(b.faces.find_key(int(i) as usize)).unwrap();
    let edge = |i: usize| {
        topods::edge(b.edges.find_key(int(i) as usize)).unwrap().oriented(Orientation::from_i32(int(i + 1)).unwrap())
    };
    let pnt = |i: usize| Pnt::new(n(i), n(i + 1), n(i + 2));
    let (mut q, mut d, mut p) = (Pnt2d::default(), 0.0, Pnt::default());
    Ok(match name {
        "ng_s" => {
            let s = bt::surface_transformed(&face(0))?.unwrap();
            vc(&Vec3::from_dir(&fun_tool_ng_s(&Pnt2d::new(n(1), n(2)), &s)?))
        }
        "nggeom_f" => vc(&fun_tool_nggeom_f(&Pnt2d::new(n(1), n(2)), &face(0))?),
        "nt" => {
            let mut dir = Dir::DZ;
            let ok = nt(&Pnt2d::new(n(1), n(2)), &face(0), &mut dir)?;
            or_false(ok, vc(&Vec3::from_dir(&dir)))
        }
        "proj_f" => {
            let ok = fun_tool_proj_pon_f(&pnt(1), &face(0), &mut q, &mut d, ExtFlag::MinMax, ExtAlgo::Grad)?;
            or_false(ok, vec![json!(q.x()), json!(q.y()), json!(d)])
        }
        "proj_bounded_f" => {
            let ok = fun_tool_proj_pon_bounded_f(&pnt(1), &face(0), &mut q, &mut d)?;
            or_false(ok, vec![json!(q.x()), json!(q.y()), json!(d)])
        }
        "adjust" => {
            let (mut u, mut v) = (n(1), n(2));
            adjust_on_periodic(&face(0), &mut u, &mut v)?;
            vec![json!(u), json!(v)]
        }
        "faces_so" => vec![json!(shapes_same_oriented(&face(0), &face(1))?)],
        "orient" => {
            let (mut o1, mut o2) = (Orientation::Forward, Orientation::Forward);
            let k1 = fun_tool_orient_e_in_f(&edge(0), &face(2), &mut o1)?;
            let k2 = fun_tool_orient_e_in_f_forward(&edge(0), &face(2), &mut o2)?;
            vec![json!(k1), json!(o1 as i32), json!(k2), json!(o2 as i32)]
        }
        "has_curve" => {
            vec![json!(fc2d_has_c3d(&edge(0))), json!(fc2d_has_curve_on_surface(&edge(0), &face(2))?)]
        }
        "value_e" => {
            let ok = fun_tool_value_on_edge(n(2), &edge(0), &mut p)?;
            or_false(ok, pt(&p))
        }
        "tangent" => {
            let mut v = Vec3::default();
            let ok = tggeom_e(n(2), &edge(0), &mut v)?;
            or_false(ok, vc(&v))
        }
        "edge_data" => {
            let (mut t, mut nn, mut c) = (Dir::DZ, Dir::DZ, 0.0);
            let tol = edge_data_of_edge(&edge(0), n(2), &mut t, &mut nn, &mut c)?;
            [tol, t.x(), t.y(), t.z(), c].map(|x| json!(x)).to_vec()
        }
        "proj_e" => {
            let mut par = 0.0;
            let ok = fun_tool_proj_pon_e(&pnt(2), &edge(0), &mut par, &mut d)?;
            or_false(ok, vec![json!(par), json!(d)])
        }
        "edges_so" => vec![json!(shapes_same_oriented(&edge(0), &edge(2))?)],
        "curves_so" => {
            let mut so = false;
            let ok = fun_tool_curves_so(&edge(0), &edge(2), &mut so)?;
            vec![if ok { json!(so) } else { Value::Null }]
        }
        "par_e" => {
            let mut par = 0.0;
            let ok = fun_tool_par_e_with_tol(&edge(0), n(2), &edge(3), &mut par, 1.5)?;
            or_false(ok, vec![json!(par)])
        }
        "par_f" => {
            let ok = fun_tool_par_f_with_tol(&edge(0), n(2), &face(3), &mut q, 1.5)?;
            or_false(ok, p2(&q))
        }
        "paron_ef" => {
            let ok = fun_tool_paron_ef(&edge(0), n(2), &face(3), &mut q)?;
            or_false(ok, p2(&q))
        }
        "curve_on_f" => {
            let (mut a1, mut z, mut tol) = (0.0, 0.0, 0.0);
            let trim = a[3].as_bool().unwrap();
            let pc = fc2d_curve_on_surface(&edge(0), &face(2), &mut a1, &mut z, &mut tol, trim)?;
            let (mut iu, mut iv, mut d2, mut o) = (false, false, Dir2d::DX, Pnt2d::default());
            let iso = uviso(pc.as_ref(), &mut iu, &mut iv, &mut d2, &mut o);
            vec![json!(a1), json!(z), json!(tol), curve(pc.as_ref(), a1, z)?, json!(iso), json!(iu), json!(iv)]
        }
        "curve_beside" => {
            let (mut a1, mut z, mut tol) = (0.0, 0.0, 0.0);
            let pc = fc2d_curve_on_surface_beside(&edge(0), &face(2), &edge(3), &mut a1, &mut z, &mut tol, true)?;
            vec![json!(a1), json!(z), json!(tol), curve(pc.as_ref(), a1, z)?]
        }
        "classify_e" => {
            let mut k = ShapeClassifier::new();
            let (e, fa) = (edge(0), face(2));
            let s1 = k.state_shape_shape(&e, &b.s, 0)?;
            let s2 = k.state_shape_shape(&e, &fa, 1)?;
            let s3 = k.state_shape_shape_avoiding_list(&fa, &[edge(3).into_shape()], &b.s)?;
            [s1, s2, s3].map(|s| json!(f64::from(s as i32))).to_vec()
        }
        "classify_p" => {
            let mut k = SolidClassifier::new();
            let first = |t| Explorer::find(&b.s, t).current().clone();
            let s1 = k.classify_in_solid(&topods::solid(&first(ShapeEnum::Solid))?, &pnt(0), 1.0e-7)?;
            let s2 = k.classify_in_shell(&topods::shell(&first(ShapeEnum::Shell))?, &pnt(0), 1.0e-7)?;
            [s1, s2].map(|s| json!(f64::from(s as i32))).to_vec()
        }
        "split_e" => {
            let e = edge(0);
            let mut x = Shape::default();
            fun_ds_copy_edge(&e, &mut x)?;
            for v in Explorer::find(&e, ShapeEnum::Vertex) {
                Builder.add(&x, &v)?;
                fun_ds_parameter(&x, &v, bt::parameter(&topods::vertex(&v)?, &e)?)?;
            }
            let w = on_edge(&e, 0.25 + 0.5 * n(2).abs());
            let m = Builder.make_vertex(&BRepAdaptorCurve::new(&e)?.d0(w)?, 1.0e-7).oriented(Orientation::Internal);
            Builder.add(&x, &m)?;
            fun_ds_parameter(&x, &m, w)?;
            let mut l = Vec::new();
            let ok = split_e(&topods::edge(&x)?, &mut l)?;
            let all = Builder.make_compound();
            Builder.add(&all, &x)?;
            for s in &l {
                Builder.add(&all, s)?;
            }
            vec![json!(ok), json!(write(&all))]
        }
        "face" => {
            let fa = face(0);
            let (mut uc, mut vcl, mut up, mut vp) = (false, false, 0.0, 0.0);
            let cl = fun_tool_closed_s_periods(&fa, &mut uc, &mut up, &mut vcl, &mut vp)?;
            let mut tol = 0.0;
            ftol_face_tolerances3d(&fa, &topods::face(b.faces.find_key(1))?, &mut tol)?;
            let (x0, y0, z0, x1, y1, z1) = HBoxTool::compute_box(&fa)?.get().unwrap();
            let mut r = vec![json!(cl), json!(uc), json!(up), json!(vcl), json!(vp), json!(fun_tool_plane(&fa)?)];
            let res = resolution3d_of_face(&fa, 1.0e-5)?;
            r.extend([min_duv(&fa)?, res, fun_tool_maxtol(&fa)?, tol, x0, y0, z0, x1, y1, z1].map(|x| json!(x)));
            r
        }
        "bare_curve" => {
            let fa = face(0);
            let ej = topods::edge(b.edges.find_key(int(1) as usize))?;
            let x = bare(&ej);
            let mut r = Vec::new();
            let (mut a1, mut z, mut tol) = (0.0, 0.0, 0.0);
            let whole_line = x_is_line(&x) && BRepAdaptorSurface::new(&fa, true)?.get_type() as i32 > SurfaceType::Torus as i32;
            for trim in [true, false] {
                if !trim && whole_line {
                    continue;
                }
                let pc = fc2d_curve_on_surface(&x, &fa, &mut a1, &mut z, &mut tol, trim)?;
                r.extend([json!(a1), json!(z), json!(tol), curve(pc.as_ref(), a1, z)?]);
            }
            let pc = fc2d_curve_on_surface_beside(&x, &fa, &ej, &mut a1, &mut z, &mut tol, true)?;
            r.push(curve(pc.as_ref(), a1, z)?);
            if !whole_line {
                let ok = fun_tool_paron_ef(&x, 0.4 * a1 + 0.6 * z, &fa, &mut q)?;
                r.extend(or_false(ok, p2(&q)));
            }
            r.push(json!(fun_tool_pcurveon_f(&fa, &x)?));
            r.push(json!(write(&x)));
            r
        }
        "recadre" => {
            let ej = topods::edge(b.edges.find_key(int(1) as usize))?;
            let mut k = Corriso::new(&face(0))?;
            let two = Builder.make_compound();
            Builder.add(&two, &ej)?;
            let ok = k.init(&two)?;
            let (on_u, _) = k.refclosed(1);
            let (what, par) = k.edge_out_of_bounds_uv(&ej, on_u, k.tol(1, 1.0e-7))?;
            let what = match what {
                Recadre::SplitEdge => 0,
                Recadre::Increase => 1,
                Recadre::Decrease => -1,
                Recadre::Nothing => 10,
            };
            vec![json!(ok), json!(on_u), json!(what), json!(par)]
        }
        "wire_edge_set" => {
            let fa = face(0);
            let mut wes = WireEdgeSet::new(&fa)?;
            for e in Explorer::find(&fa.oriented(Orientation::Forward), ShapeEnum::Edge) {
                wes.add_start_element(&e)?;
            }
            let r = blocks(&mut wes)?;
            let mut fb = FaceBuilder::from_wire_edge_set(&mut wes, &fa, false)?;
            let mut l = Vec::new();
            fb.init_face();
            while fb.more_face() {
                l.push(json!(fb.init_wire()));
                fb.next_face();
            }
            vec![r, Value::Array(l)]
        }
        "shell_face_set" => {
            let mut sfs = ShellFaceSet::new()?;
            let mode = int(0);
            let (as_faces, as_shells) = (if mode % 3 == 1 { 1 } else { 2 }, mode % 3);
            for k in 0..as_faces + as_shells {
                let mut t = Trsf::default();
                if mode < 3 {
                    t.set_translation(&Vec3::new(f64::from(100 * k), 0.0, 0.0));
                } else {
                    t.set_scale(&Pnt::new(1.0, 1.0, 1.5), if k == 0 { 1.0 } else { 0.01 * f64::from(k) })?;
                }
                let other = Transform::new(&b.s, &t, true)?.shape()?.clone();
                for x in Explorer::find(&other, if k < as_faces { ShapeEnum::Face } else { ShapeEnum::Shell }) {
                    if k < as_faces {
                        sfs.add_start_element(&x)?;
                    } else {
                        sfs.add_shape(&x)?;
                    }
                }
            }
            let r = blocks(&mut sfs)?;
            let mut sb = SolidBuilder::from_shell_face_set(&mut sfs, false)?;
            let mut l = Vec::new();
            sb.init_solid();
            while sb.more_solid() {
                let mut one = vec![json!(sb.init_shell())];
                while sb.more_shell() {
                    one.push(json!(if sb.is_old_shell()? { 0 } else { sb.init_face()? }));
                    sb.next_shell();
                }
                l.push(Value::Array(one));
                sb.next_solid();
            }
            vec![r, Value::Array(l)]
        }
        "paves" => {
            let e = topods::edge(b.edges.find_key(int(0) as usize))?.oriented(Orientation::Forward);
            let (first, last) = (on_edge(&e, 0.0), on_edge(&e, 1.0));
            let mut pvs = PaveSet::new(&e)?;
            for j in 0..(a.len() - 1) / 2 {
                let par = n(1 + 2 * j);
                let mut v = Builder.make_vertex(&BRepAdaptorCurve::new(&e)?.d0(par)?, 1.0e-7);
                let (vf, vl) = top_exp::vertices(&e, false);
                if j % 2 == 0 && par == first {
                    v = vf;
                }
                if j % 2 == 0 && par == last {
                    v = vl;
                }
                let v = v.oriented(Orientation::from_i32(int(2 + 2 * j)).unwrap());
                pvs.append(Pave::new(&v, par, false));
            }
            let mut vcl = PaveClassifier::new(&e)?;
            let eq = pvs.has_equal_parameters()?;
            if eq {
                vcl.set_first_parameter(pvs.equal_parameters());
            }
            let closed = pvs.closed_vertices()?;
            vcl.closed_vertices(closed);
            let mut l = Vec::new();
            pvs.init_loop()?;
            while pvs.more_loop() {
                let pv = pvs.current_loop()?.get();
                let is_shape = pv.is_shape();
                let pv = pv.as_pave().unwrap();
                l.extend([json!(pv.parameter()), json!(pv.vertex().orientation() as i32), json!(is_shape)]);
                pvs.next_loop()?;
            }
            let mut edges = Vec::new();
            let mut ebu = EdgeBuilder::from_pave_set(&mut pvs, &mut vcl, false)?;
            ebu.init_edge();
            while ebu.more_edge() {
                let mut one = Vec::new();
                ebu.init_vertex();
                while ebu.more_vertex() {
                    one.extend([json!(ebu.parameter()?), json!(ebu.vertex()?.orientation() as i32)]);
                    ebu.next_vertex();
                }
                edges.push(Value::Array(one));
                ebu.next_edge();
            }
            vec![json!(eq), json!(pvs.equal_parameters()), json!(closed), Value::Array(l), Value::Array(edges)]
        }
        _ => panic!("unknown call {name}"),
    })
}

/// The largest difference of the numbers in units in the last place; `u64::MAX` for a different word or structure.
fn difference(a: &Value, b: &Value) -> u64 {
    match (a, b) {
        (Value::Array(x), Value::Array(y)) if x.len() == y.len() => {
            x.iter().zip(y).map(|(x, y)| difference(x, y)).max().unwrap_or(0)
        }
        (Value::Number(_), Value::Number(_)) => ulps(f(a), f(b)),
        // `json!` makes null of infinite numbers.
        (Value::Null, Value::String(s)) if s.ends_with("inf") => 0,
        _ if a == b => 0,
        _ => u64::MAX,
    }
}

fn run(golden_name: &str) {
    let mut worst: BTreeMap<String, (u64, usize, usize)> = BTreeMap::new();
    let show = std::env::var("SHOW").unwrap_or_default();
    for case in golden(golden_name) {
        let body = case["name"].as_str().unwrap();
        let s = read_text(case["shape"].as_str().unwrap()).unwrap();
        let (mut faces, mut edges) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
        top_exp::map_shapes(&s, ShapeEnum::Face, &mut faces);
        top_exp::map_shapes(&s, ShapeEnum::Edge, &mut edges);
        let b = Body { s, faces, edges };
        for c in case["calls"].as_array().unwrap() {
            let name = c[0].as_str().unwrap();
            let r = call(&b, name, c[1].as_array().unwrap());
            let d = match (&r, &c[2]) {
                (Err(_), Value::String(_)) => 0,
                (Ok(r), Value::Array(_)) => difference(&Value::Array(r.clone()), &c[2]),
                _ => u64::MAX,
            };
            let w = worst.entry(name.to_string()).or_default();
            w.0 = w.0.max(d);
            w.1 += 1;
            w.2 += usize::from(d == 0);
            if d > 0 && show == name {
                let r = r.map(|r| Value::Array(r).to_string());
                println!("{body} {} d={d}\n  rust {r:.1500?}\n  occt {:.1500}", c[1], c[2].to_string());
            }
        }
    }
    for (name, (d, n, same)) in &worst {
        println!("{name}: {same} of {n} the same, at most {d} ulps apart");
    }
    let bad: Vec<_> = worst.iter().filter(|(_, w)| w.0 > 0).map(|(n, _)| n).collect();
    assert!(bad.is_empty(), "{bad:?}");
}

#[test]
fn calls_give_what_occt_gives() {
    run("tob_tool");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_calls_give_what_occt_gives() {
    assert!(golden_path("tob_tool_many").exists());
    run("tob_tool_many");
}
