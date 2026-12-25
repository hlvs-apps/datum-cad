// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopOpeBRepTool`, and the classes of `TopOpeBRepBuild` that can be called alone, against OCCT
//! (`oracle/tob_tool.cpp`).

use std::collections::BTreeMap;

use occt_bnd::BndBox;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder2::modifier::Transform;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{BezierCurve, Curve, CurveType, GeomCurve, HCurve, SurfaceType};
use occt_gp::{Dir, Dir2d, Pnt, Pnt2d, Trsf, Vec2d, Vec3};
use occt_topo::brep_tools::write;
use occt_shapediff::read_text;
use occt_testkit::{f, golden, golden_path, ulps};
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Builder, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, State,
};
use occt_topopebrep::build::*;
use occt_topopebrep::ds::{BuildTool, Config};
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
        Curve2d::Other(_) => "Geom2d_Curve",
    };
    let mut r = vec![json!(name)];
    for t in [0.0, 0.3, 0.7, 1.0] {
        let d = c.d1((1.0 - t) * first + t * last)?;
        r.extend([d.p.x(), d.p.y(), d.d1.x(), d.d1.y()].map(|x| json!(x)));
    }
    Ok(Value::Array(r))
}

fn recadre(what: Recadre) -> i32 {
    match what {
        Recadre::SplitEdge => 0,
        Recadre::Increase => 1,
        Recadre::Decrease => -1,
        Recadre::Nothing => 10,
    }
}

/// Poles and knots.
fn bspline(c: Option<&HCurve>) -> Value {
    match c.map(|c| &**c) {
        Some(Curve::BSpline(c)) => {
            let poles = c.poles().iter().flat_map(|p| [p.x(), p.y(), p.z()]);
            json!(poles.chain(c.knots().iter().copied()).collect::<Vec<f64>>())
        }
        _ => Value::Null,
    }
}

fn bspline2d(c: Option<&HCurve2d>) -> Value {
    match c.map(|c| &**c) {
        Some(Curve2d::BSpline(c)) => {
            let mut l: Vec<f64> = c.poles().iter().flat_map(|p| [p.x(), p.y()]).collect();
            l.extend_from_slice(c.knots());
            json!(l)
        }
        _ => Value::Null,
    }
}

struct Body {
    s: Shape,
    text: String,
    faces: IndexedMapOfShape,
    edges: IndexedMapOfShape,
    vertices: IndexedMapOfShape,
}

impl Body {
    fn new(text: &str) -> Self {
        let s = read_text(text).unwrap();
        let of = |t| {
            let mut m = IndexedMapOfShape::new();
            top_exp::map_shapes(&s, t, &mut m);
            m
        };
        let (faces, edges, vertices) = (of(ShapeEnum::Face), of(ShapeEnum::Edge), of(ShapeEnum::Vertex));
        Self { s, text: text.to_string(), faces, edges, vertices }
    }

    /// The number and the orientation of a vertex or an edge.
    fn number(&self, m: &IndexedMapOfShape, x: &Shape) -> Row {
        vec![json!(m.find_index(x)), json!(x.orientation() as i32)]
    }
}

fn unique(s: &Shape, t: ShapeEnum) -> Vec<Shape> {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, t, &mut m);
    (1..=m.extent()).map(|i| m.find_key(i).clone()).collect()
}

/// Does the edge lie on the surface of the face?
fn lies_on(e: &Edge, fa: &Face) -> Result<bool> {
    let bc = BRepAdaptorCurve::new(e)?;
    for t in [0.0, 0.21, 0.5, 0.83, 1.0] {
        let (mut q, mut d) = (Pnt2d::default(), 0.0);
        let p = bc.d0(on_edge(e, t))?;
        if !fun_tool_proj_pon_f(&p, fa, &mut q, &mut d, ExtFlag::MinMax, ExtAlgo::Grad)? || d > 1.0e-5 {
            return Ok(false);
        }
    }
    Ok(true)
}

const STATES: [State; 4] = [State::In, State::Out, State::On, State::Unknown];

/// `TopOpeBRepBuild_GTopo` with all its functions.
fn table(a: &[i64]) -> Result<Row> {
    let cases = |q: &[i64]| -> [[bool; 3]; 3] { std::array::from_fn(|i| std::array::from_fn(|j| q[3 * i + j] != 0)) };
    let shape = |i: i64| ShapeEnum::from_i32(i as i32).unwrap();
    let config = |i: i64| [Config::UnshGeometry, Config::SameOriented, Config::DiffOriented][i as usize];
    let mut g = GTopo::new(cases(&a[..9]), shape(a[9]), shape(a[10]), config(a[11]), config(a[12]));
    let at = a[13] as usize;
    let mut r = Vec::new();
    let told = |r: &mut Row, g: &GTopo| {
        let (t1, t2) = g.types();
        r.extend([t1 as i32, t2 as i32, g.config1() as i32, g.config2() as i32].map(|x| json!(x)));
        r.extend((0..=9).map(|k| json!(g.value_of_index(k).ok())));
        for x in STATES {
            r.extend(STATES[..3].iter().map(|&y| json!(g.value_of_states(x, y).ok())));
        }
        r.extend([g.is_to_reverse1(), g.is_to_reverse2(), g.reverse()].map(|x| json!(x.ok())));
    };
    told(&mut r, &g);
    let (i1, i2) = g.index(at);
    r.extend([json!(i1), json!(i2), json!(g.g_state(i1)? as i32)]);
    g.change_value(i1, i2, !g.value(i1, i2)?)?;
    g.change_value_of_states(g.g_state(i2)?, g.g_state(i1)?, true)?;
    told(&mut r, &g);
    g.set_reverse(at % 2 == 1);
    g.change_type(shape(a[10]), ShapeEnum::Edge);
    g.change_config(config(a[12]), Config::SameOriented);
    g = g.copy_permuted();
    told(&mut r, &g);
    g.reset();
    let mut back = a[..9].to_vec();
    back.reverse();
    g.set(cases(&back));
    told(&mut r, &g);
    Ok(r)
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
    let vertex = |i: usize| topods::vertex(b.vertices.find_key(int(i) as usize)).unwrap();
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
            vec![json!(ok), json!(on_u), json!(recadre(what)), json!(par)]
        }
        "turned" => {
            let e = topods::edge(b.edges.find_key(int(0) as usize))?;
            let (x, fa) = (bare(&e), face(1));
            let (a1, z) = bt::range(&x);
            let at = |t: f64| n(2) + (1.0 - t) * a1 + t * z;
            Builder.range(&x, at(n(3)), at(n(4)), false)?;
            let mut k = Corriso::new(&fa)?;
            let mut r = vec![json!(k.init(&x)?)];
            for (i, on_u) in [(1, true), (2, false)] {
                let (closed, per) = k.refclosed(i);
                let tol = k.tol(i, 1.0e-7);
                let (what, par) = k.edge_out_of_bounds_uv(&x, on_u, tol)?;
                r.extend([json!(closed), json!(per), json!(tol), json!(recadre(what)), json!(par)]);
            }
            r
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
        "value_f" => {
            let ok = fun_tool_value_on_face(&Pnt2d::new(n(1), n(2)), &face(0), &mut p)?;
            [vec![json!(ok)], pt(&p)].concat()
        }
        "orient_v" => vec![json!(fun_tool_orient_vin_e(&vertex(0), &edge(1)))],
        "orient_in" => {
            let (v, e, fa, chk) = (vertex(0), edge(1), face(3), a[4].as_bool().unwrap());
            let mut r = Vec::new();
            for (x, y) in [(v.as_shape(), e.as_shape()), (&e, &fa), (&v, &fa), (&fa, &b.s), (&e, &b.s)] {
                r.push(json!(oriin_sor(x, y, chk)?));
            }
            r
        }
        "closes" => vec![json!(closed_s(&face(2))), json!(is_closing_e(&edge(0), &face(2)))],
        "e_shared" => {
            let mut x = Shape::default();
            let ok = fun_tool_e_shared(&vertex(0), &face(1), &face(2), &mut x);
            or_false(ok, b.number(&b.edges, &x))
        }
        "p_on_f" => {
            let mut k = ShapeClassifier::new();
            k.set_same_domain(i32::from(a[4].as_bool().unwrap()));
            vec![json!(fsc_state_pon_face(&pnt(1), &face(0), &mut k)? as i32)]
        }
        "set" => {
            let (w, e) = (WireEdgeSet::new(&face(2))?, edge(0));
            vec![json!(w.is_closed(&e)?), json!(w.is_u_closed(&e)?), json!(w.is_v_closed(&e)?)]
        }
        "local_d1" => {
            let v = WireEdgeSet::new(&face(2))?.local_d1(&edge(0), &vertex(3))?;
            vec![json!(v.x()), json!(v.y())]
        }
        "classify" => {
            let (e, fa, f2, v, kind) = (edge(0), face(2), face(3), vertex(4), int(5));
            let chk = a[9].as_bool().unwrap();
            let mut m = Trsf::default();
            m.set_translation(&(Vec3::new(n(6), n(7), n(8)) * 2.0));
            let moved = Transform::new(&b.s, &m, true)?.shape()?.clone();
            let first = |s: &Shape, t| Explorer::find(s, t).current().clone();
            let of = match kind {
                0 => v.into_shape(),
                1 => e.clone().into_shape(),
                2 => first(&fa, ShapeEnum::Wire),
                3 => fa.clone().into_shape(),
                4 => first(&b.s, ShapeEnum::Shell),
                _ => b.s.clone(),
            };
            let mut k = ShapeClassifier::new();
            let mut r = Vec::new();
            let mut told = |k: &ShapeClassifier, s: State| {
                r.push(json!(s as i32));
                r.extend(k.p3d().map_or(vec![Value::Null], pt));
                r.extend(k.p2d().map_or(vec![Value::Null], p2));
            };
            let one = if chk { e.clone().into_shape() } else { f2.into_shape() };
            let s = k.state_shape_shape(&of, &moved, 0)?;
            told(&k, s);
            let s = k.state_shape_shape_avoiding(&of, &one, &moved)?;
            told(&k, s);
            let other = if chk { first(&fa, ShapeEnum::Edge) } else { fa.clone().into_shape() };
            let s = k.state_shape_shape_avoiding_list(&of, &[one, other], &moved)?;
            told(&k, s);
            let s = k.state_shape_shape(&of, &moved.oriented(Orientation::Internal), 0)?;
            told(&k, s);
            if kind == 1 || kind == 3 {
                let on = if kind == 3 { topods::edge(&first(&fa, ShapeEnum::Edge))? } else { e };
                if !bt::degenerated(&on) && lies_on(&on, &fa)? {
                    let s = k.state_shape_shape(&of, &fa, 1)?;
                    told(&k, s);
                }
            }
            r
        }
        "ends" => {
            let e = edge(0);
            let [v1, v2] = vertices(&e)?;
            let mut r = [b.number(&b.vertices, &v1), b.number(&b.vertices, &v2)].concat();
            r.extend([json!(par_e(1, &e)?), json!(par_e(2, &e)?)]);
            r
        }
        "tg_inside" => {
            let (mut tg, mut ov) = (Vec3::default(), 0);
            let ok = tg_inside(&vertex(0), &edge(1), &mut tg, &mut ov)?;
            [vec![json!(ok), json!(ov)], vc(&tg)].concat()
        }
        "par_v" => {
            let (mut v, mut par, off) = (vertex(0), 0.0, Vec3::new(n(3), n(4), n(5)));
            if off.magnitude() > 0.0 {
                v = Builder.make_vertex(&bt::pnt(&v).translated(&off), 1.0e-7);
            }
            let ok = fun_tool_par_von_e(&v, &edge(1), &mut par)?;
            or_false(ok, vec![json!(par)])
        }
        "proj_c" => {
            let mut par = 0.0;
            let ok = fun_tool_proj_pon_c(&pnt(2), &BRepAdaptorCurve::new(&edge(0))?, &mut par, &mut d)?;
            or_false(ok, vec![json!(par), json!(d)])
        }
        "ng_at" | "ng_beside" => {
            let mut ng = Vec3::default();
            let e = if name == "ng_at" { edge(0) } else { bare(&edge(0)) };
            let ok = fun_tool_nggeom_f_at_edge(n(2), &e, &face(3), &mut ng)?;
            or_false(ok, vc(&ng))
        }
        "par_f_near" => {
            let ok = fun_tool_par_f(&edge(0), n(2), &face(3), &mut q)?;
            or_false(ok, p2(&q))
        }
        "move_uv" => {
            let b = Body::new(&b.text);
            let e = topods::edge(b.edges.find_key(int(0) as usize))?;
            let e = e.oriented(Orientation::from_i32(int(1)).unwrap());
            let fa = topods::face(b.faces.find_key(int(2) as usize))?;
            let ok = trsl_uv_modif_e(&Vec2d::new(n(3), n(4)), &fa, &e)?;
            let (pc, a1, z, _) = bt::curve_on_surface(&e, &fa);
            vec![json!(ok), json!(a1), json!(z), curve(pc.as_ref(), a1, z)?]
        }
        "wires" => {
            let fa = face(0);
            let wires: Vec<Shape> = unique(&fa, ShapeEnum::Wire);
            let bb = BlockBuilder::new();
            let mut k = WireEdgeClassifier::new(&fa, &bb)?;
            let mut r = Vec::new();
            for w1 in &wires {
                for w2 in &wires {
                    r.push(json!(k.compare_shapes(w1, w2)? as i32));
                    let e = Explorer::find(w1, ShapeEnum::Edge).current().clone();
                    r.push(json!(k.compare_shapes(&e, w2)? as i32));
                    r.push(json!(k.compare_element_to_shape(&e, w2)? as i32));
                    if w1.is_same(w2) {
                        continue;
                    }
                    let both = Builder.make_wire();
                    for w in [w1, w2] {
                        for e in Explorer::find(w, ShapeEnum::Edge) {
                            Builder.add(&both, &e)?;
                        }
                    }
                    r.push(json!(k.compare_shapes(w1, &both)? as i32));
                    r.push(json!(k.compare_shapes(&both, w1)? as i32));
                }
            }
            r
        }
        "wire_to_face" => {
            let fa = face(0);
            let mut w = WireToFace::new();
            for x in unique(&fa, ShapeEnum::Wire) {
                w.add_wire(&topods::wire(&x)?);
            }
            let mut l = Vec::new();
            w.make_faces(&fa, &mut l)?;
            let all = Builder.make_compound();
            for x in &l {
                Builder.add(&all, x)?;
            }
            vec![json!(write(&all))]
        }
        "boxes" => {
            let mut h = HBoxTool::new();
            h.add_boxes(&b.s, ShapeEnum::Face, ShapeEnum::Shape)?;
            let mut r = vec![json!(h.extent())];
            h.add_boxes(&b.s, ShapeEnum::Vertex, ShapeEnum::Edge)?;
            r.push(json!(h.extent()));
            let told = |r: &mut Row, h: &HBoxTool, x: &Shape| {
                r.push(json!(h.has_box(x)));
                match h.box_of(x) {
                    Ok(bx) => {
                        let (x0, y0, z0, x1, y1, z1) = bx.get().unwrap();
                        r.extend([x0, y0, z0, x1, y1, z1].map(|x| json!(x)));
                    }
                    Err(_) => r.push(Value::Null),
                }
            };
            for i in 1..=b.faces.extent() {
                told(&mut r, &h, b.faces.find_key(i));
            }
            for i in 1..=b.faces.extent() {
                told(&mut r, &h, &b.faces.find_key(i).reversed());
            }
            for i in 1..=b.edges.extent() {
                let e = b.edges.find_key(i);
                if i % 2 == 1 && !bt::degenerated(&topods::edge(e)?) {
                    h.add_box(e)?;
                }
                told(&mut r, &h, e);
            }
            h.add_box(b.faces.find_key(1))?;
            h.clear();
            r.push(json!(h.has_box(b.faces.find_key(1))));
            r
        }
        "shells" => {
            let mut shells = Vec::new();
            for k in [1.0, 0.25, 3.0] {
                for x in [0.0, 1.5, 60.0] {
                    let (mut m, mut q) = (Trsf::default(), Trsf::default());
                    m.set_scale(&Pnt::new(1.0, 1.0, 1.5), k)?;
                    q.set_translation(&Vec3::new(x, 0.3 * x, 0.0));
                    let s = Transform::new(&b.s, &q.multiplied(&m), true)?.shape()?.clone();
                    shells.push(Explorer::find(&s, ShapeEnum::Shell).current().clone());
                }
            }
            let bb = BlockBuilder::new();
            let mut r = Vec::new();
            for x in &shells {
                for y in &shells {
                    if x.is_same(y) {
                        continue;
                    }
                    let mut k = ShellFaceClassifier::new(&bb);
                    r.push(json!(k.compare_shapes(x, y)? as i32));
                    let fa = Explorer::find(x, ShapeEnum::Face).current().clone();
                    r.push(json!(k.compare_element_to_shape(&fa, y)? as i32));
                    k.clear();
                    r.push(json!(k.compare_shapes(y, x)? as i32));
                }
            }
            r
        }
        "remembered" => {
            fc2d_prepare(&b.s, &b.s);
            let at = |i: usize| topods::edge(b.edges.find_key(int(i) as usize)).unwrap();
            let (x, fa, beside) = (bare(&at(0)), face(1), at(2));
            let (mut a1, mut z, mut tol) = (0.0, 0.0, 0.0);
            let mut r = Vec::new();
            let pc = fc2d_curve_on_surface(&x, &fa, &mut a1, &mut z, &mut tol, true)?;
            r.extend([json!(a1), json!(z), json!(tol), curve(pc.as_ref(), a1, z)?]);
            let pc = fc2d_curve_on_surface_beside(&x, &fa, &beside, &mut a1, &mut z, &mut tol, true)?;
            r.extend([json!(a1), json!(z), json!(tol), curve(pc.as_ref(), a1, z)?]);
            r.push(json!(fc2d_has_new_curve_on_surface_of(&x, &fa, &mut None)?));
            r.push(json!(fc2d_has_old_curve_on_surface_of(&x, &fa, &mut None)?));
            r.push(json!(fc2d_has_curve_on_surface(&x, &fa)?));
            let pc = fc2d_editable_curve_on_surface(&x, &fa, &mut a1, &mut z, &mut tol, false)?;
            r.extend([json!(a1), json!(z), json!(tol), curve(pc.as_ref(), a1, z)?]);
            r.push(json!(trsl_uv_modif_e(&Vec2d::new(n(4), n(5)), &fa, &x)?));
            let pc = fc2d_curve_on_surface(&x, &fa, &mut a1, &mut z, &mut tol, false)?;
            r.extend([json!(a1), json!(z), json!(tol), curve(pc.as_ref(), a1, z)?]);
            r
        }
        "without_c3d" => {
            let (e, fa, f2) = (topods::edge(b.edges.find_key(int(0) as usize))?, face(1), face(3));
            let (Some(pc), mut a1, mut z, _) = bt::curve_on_surface(&e, &fa) else {
                return Ok(vec![Value::Null]);
            };
            let x = Builder.make_edge(None, 1.0e-7);
            Builder.update_edge_pcurve_face(&x, Some(pc), &fa, 1.0e-7)?;
            Builder.range(&x, a1, z, false)?;
            let w = Builder.make_wire();
            Builder.add(&w, &x)?;
            let with = fa.empty_copied();
            Builder.add(&with, &w)?;
            fc2d_prepare(&with, &b.s);
            let mut r = vec![json!(fc2d_has_c3d(&x))];
            if !f2.is_same(&fa) {
                let mut tol = 0.0;
                let pc = fc2d_curve_on_surface(&x, &f2, &mut a1, &mut z, &mut tol, true)?;
                r.extend([curve(pc.as_ref(), a1, z)?, json!(a1), json!(z), json!(tol)]);
                let y = topods::edge(&x.empty_copied())?;
                r.push(json!(fc2d_curve_on_surface(&y, &f2, &mut a1, &mut z, &mut tol, true)?.is_none()));
            }
            r
        }
        "flat_end" => {
            let poles = (0..(a.len() - 1) / 3).map(|k| pnt(1 + 3 * k)).collect();
            let c = Curve::Bezier(BezierCurve::new(poles)?);
            let e = Builder.make_edge(Some(std::sync::Arc::new(c)), 1.0e-7);
            Builder.range(&e, 0.0, 1.0, false)?;
            let (mut t, mut nn, mut c) = (Dir::DZ, Dir::DZ, 0.0);
            let tol = edge_data_of_edge(&e, n(0), &mut t, &mut nn, &mut c)?;
            [tol, t.x(), t.y(), t.z(), c].map(|x| json!(x)).to_vec()
        }
        "tolerances" => {
            let boxes = [2, 9].map(|i| {
                let mut x = BndBox::default();
                if int(i) != 1 {
                    x.update(n(i + 1), n(i + 2), n(i + 3), n(i + 4), n(i + 5), n(i + 6));
                }
                if int(i) == 2 {
                    x.open_z_max();
                }
                x
            });
            let (f1, f2) = (face(0), face(1));
            let (s1, s2) = (BRepAdaptorSurface::new(&f1, true)?, BRepAdaptorSurface::new(&f2, true)?);
            let (mut t1, mut t2, mut d, mut uv) = (0.0, 0.0, 0.0, 0.0);
            ftol_face_tolerances(&boxes[0], &boxes[1], &f1, &f2, &s1, &s2, &mut t1, &mut t2, &mut d, &mut uv)?;
            [t1, t2, d, uv].map(|x| json!(x)).to_vec()
        }
        "make_curves" => {
            let flags = int(2);
            let gt = GeomTool::new(OutCurveType::Approx, true, flags & 1 != 0, flags & 2 != 0);
            let ct = CurveTool::new(&gt);
            let np = (a.len() - 3) / 7;
            let at = |k: usize, i: usize| n(3 + 7 * k + i);
            let points: Vec<Pnt> = (0..np).map(|k| Pnt::new(at(k, 0), at(k, 1), at(k, 2))).collect();
            let on = |i: usize| -> Vec<Pnt2d> { (0..np).map(|k| Pnt2d::new(at(k, i), at(k, i + 1))).collect() };
            let mut c = make_bspline1_from_pnt(points)?;
            let mut c1 = Some(make_bspline1_from_pnt2d(on(3))?);
            let mut c2 = Some(make_bspline1_from_pnt2d(on(5))?);
            let (mut new, mut new1, mut new2) = (None, None, None);
            let (mut from, mut to) = (1.0, if np > 5 { (np / 2) as f64 } else { np as f64 });
            let mut r = Vec::new();
            for _ in 0..if np > 5 { 2 } else { 1 } {
                let (mut t3, mut t2) = (0.0, 0.0);
                let ok = ct.make_curves(
                    from, to, &mut c, &mut c1, &mut c2, &face(0), &face(1), &mut new, &mut new1, &mut new2, &mut t3,
                    &mut t2,
                )?;
                r.extend([json!(ok), json!(t3), json!(t2), bspline(new.as_ref())]);
                r.extend([bspline2d(new1.as_ref()), bspline2d(new2.as_ref())]);
                let Curve::BSpline(line) = &*c else { panic!("no B-spline") };
                r.extend([json!(line.poles().len()), bspline2d(c1.as_ref())]);
                to = line.last_parameter();
                from = f64::from(to as i32 / 2);
            }
            r
        }
        "make_faces" => {
            let fa = face(0);
            let mut w = WireEdgeSet::new(&fa)?;
            for i in 0..(a.len() - 1) / 2 {
                w.add_start_element(&edge(1 + 2 * i))?;
            }
            let mut fb = FaceBuilder::from_wire_edge_set(&mut w, &fa, false)?;
            let mut l = Vec::new();
            let bt = BuildTool::new(&GeomTool::new(OutCurveType::BSpline1, true, true, true));
            occt_topopebrep::build::Builder::new(&bt).make_faces(&fa, &mut fb, &mut l)?;
            let all = Builder.make_compound();
            for x in &l {
                Builder.add(&all, x)?;
            }
            vec![json!(write(&all))]
        }
        "table" => table(&a.iter().map(|x| x.as_i64().unwrap()).collect::<Vec<_>>())?,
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
        let b = Body::new(case["shape"].as_str().unwrap());
        if golden_name.contains("rest") {
            // From here on curves are remembered, but not those of the shape before.
            fc2d_prepare(&Shape::default(), &Shape::default());
        }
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
fn the_other_calls_give_what_occt_gives() {
    run("tob_tool_rest");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_of_the_other_calls_give_what_occt_gives() {
    run("tob_tool_rest_many");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_calls_give_what_occt_gives() {
    assert!(golden_path("tob_tool_many").exists());
    run("tob_tool_many");
}
