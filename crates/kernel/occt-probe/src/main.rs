// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// The same cases as probe.cpp, for the Rust port of OCCT 8.0.2. Same shape language, same output lines.
use occt_approx::interpolate::GeomApiInterpolate;
use occt_bop::{BooleanOperation, Operation};
use occt_brepbuilder::{MakeEdge, MakeFace, MakePolygon, MakeWire};
use occt_gp::{Ax1, Ax2, Ax3, Circ, Dir, Elips, Pnt, Trsf, Vec3};
use occt_prim::{
    api::{MakeBox, MakeOneAxis},
    prism::MakePrism,
    MakeRevol,
};
use occt_topo::{
    brep::tool as bt,
    top_exp::{self, Explorer},
    Builder, Edge, Face, IndexedMapOfShape, Location, Orientation, Shape, ShapeEnum, Wire,
};
use std::{f64::consts::PI, io::Write, sync::Arc};
type R<T> = Result<T, String>;
fn t<T, E: std::fmt::Display>(r: Result<T, E>) -> R<T> {
    r.map_err(|e| e.to_string())
}
fn d<T, E: std::fmt::Debug>(r: Result<T, E>) -> R<T> {
    r.map_err(|e| format!("{e:?}"))
}
macro_rules! say { ($($a:tt)*) => {{ println!($($a)*); let _ = std::io::stdout().flush(); }} }
#[derive(Debug, Default)]
struct Node {
    op: String,
    num: Vec<f64>,
    kid: Vec<Node>,
}
fn parse(s: &[u8], i: &mut usize) -> Node {
    let skip = |i: &mut usize| {
        while *i < s.len() && s[*i] == b' ' {
            *i += 1
        }
    };
    skip(i);
    assert_eq!(s[*i], b'(', "expected (");
    *i += 1;
    skip(i);
    let mut n = Node::default();
    while !b" ()".contains(&s[*i]) {
        n.op.push(s[*i] as char);
        *i += 1;
    }
    loop {
        skip(i);
        match s[*i] {
            b')' => {
                *i += 1;
                return n;
            }
            b'(' => n.kid.push(parse(s, i)),
            _ => {
                let a = *i;
                while !b" ()".contains(&s[*i]) {
                    *i += 1;
                }
                n.num
                    .push(std::str::from_utf8(&s[a..*i]).unwrap().parse().unwrap());
            }
        }
    }
}
fn node(s: &str) -> Node {
    parse(s.as_bytes(), &mut 0)
}
fn dir(x: f64, y: f64, z: f64) -> Dir {
    Dir::new(x, y, z).expect("direction")
}
fn origin() -> Pnt {
    Pnt::new(0.0, 0.0, 0.0)
}
fn flat(p: Pnt) -> Ax2 {
    Ax2::new(p, dir(0.0, 0.0, 1.0), dir(1.0, 0.0, 0.0)).expect("axes")
}
fn each(s: &Shape, k: ShapeEnum) -> Vec<Shape> {
    let mut e = Explorer::find(s, k);
    let mut v = vec![];
    while e.more() {
        v.push(e.current().clone());
        e.next();
    }
    v
}
fn count(s: &Shape, k: ShapeEnum) -> usize {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, k, &mut m);
    m.extent() as usize
}
fn boolean(op: Operation, s: Vec<Shape>) -> R<Shape> {
    let mut b = BooleanOperation::new();
    b.set_operation(op);
    b.set_arguments(vec![s[0].clone()]);
    b.set_tools(s[1..].to_vec());
    b.set_non_destructive(true);
    b.set_run_parallel(false);
    b.build();
    if b.has_errors() {
        return Err(format!(
            "boolean: {:?}",
            b.report()
                .errors()
                .iter()
                .map(|a| a.kind)
                .collect::<Vec<_>>()
        ));
    }
    if !b.is_done() {
        return Err("boolean: not done".into());
    }
    if b.has_warnings() {
        say!(
            "warning {}",
            b.report()
                .warnings()
                .iter()
                .map(|a| format!("{:?}", a.kind))
                .collect::<Vec<_>>()
                .join(" ")
        );
    }
    Ok(b.shape().clone())
}
fn face_of(w: &Wire) -> R<Shape> {
    let s: occt_geom::HSurface = Arc::new(occt_geom::Surface::Plane(occt_geom::Plane::new(
        Ax3::from_ax2(&flat(origin())),
    )));
    let f = t(MakeFace::surface_wire(&s, w, true))?;
    Ok(t(f.face_result())?.clone().into_shape())
}
fn wire(e: Vec<Edge>) -> R<Wire> {
    Ok(t(t(MakeWire::from_edges(&e))?.wire())?.clone())
}
fn edge(m: Result<MakeEdge, occt_brepbuilder::Error>) -> R<Edge> {
    Ok(t(t(m)?.edge())?.clone())
}
fn ellipse(rx: f64, ry: f64) -> R<Shape> {
    let ax = Ax2::new(
        origin(),
        dir(0.0, 0.0, 1.0),
        if rx >= ry {
            dir(1.0, 0.0, 0.0)
        } else {
            dir(0.0, 1.0, 0.0)
        },
    )
    .unwrap();
    let c = MakeEdge::ellipse(&d(Elips::new(ax, rx.max(ry), rx.min(ry)))?);
    let f = if rx >= ry { 0.0 } else { -PI / 2.0 };
    face_of(&wire(vec![edge(MakeEdge::curve_params(
        &c,
        f,
        f + 2.0 * PI,
    ))?])?)
}
fn ngon(n: usize, inner: f64) -> R<Shape> {
    let r = inner / (PI / n as f64).cos();
    let p: Vec<Pnt> = (0..n)
        .map(|i| {
            let w = PI / 2.0 + 2.0 * PI * i as f64 / n as f64;
            Pnt::new(r * w.cos(), r * w.sin(), 0.0)
        })
        .collect();
    let m = t(MakePolygon::from_points(&p, true))?;
    let w = t(m.wire())?.clone();
    face_of(&w)
}
fn spline(v: &[f64]) -> R<Shape> {
    let p: Vec<Pnt> = v.chunks(2).map(|c| Pnt::new(c[0], c[1], 0.0)).collect();
    let mut i = t(GeomApiInterpolate::new(&p, true, 1e-7))?;
    t(i.perform())?;
    let c = t(i.curve())?;
    let k: Vec<f64> = c.knots().to_vec();
    let (a, b) = (
        c.first_u_knot_index() as usize,
        c.last_u_knot_index() as usize,
    );
    let h: occt_geom::HCurve = Arc::new(occt_geom::Curve::BSpline(c));
    let mut e = vec![];
    for i in a..b {
        e.push(edge(MakeEdge::curve_params(&h, k[i - 1], k[i]))?);
    }
    face_of(&wire(e)?)
}
fn placed(s: &Shape, m: &Trsf) -> R<Shape> {
    let c = t(occt_brepbuilder2::modifier::api::Transform::new(s, m, true))?;
    Ok(t(c.shape())?.clone())
}
fn stand(s: &Shape) -> R<Shape> {
    let mut m = Trsf::translation(&Vec3::new(0.0, 0.0, 0.0));
    m.set_displacement(
        &Ax3::from_ax2(&flat(origin())),
        &Ax3::from_ax2(&Ax2::new(origin(), dir(0.0, -1.0, 0.0), dir(1.0, 0.0, 0.0)).unwrap()),
    );
    placed(s, &m)
}
fn turned(s: &Shape, deg: f64) -> R<Shape> {
    let m = t(MakeRevol::new(
        s,
        &Ax1::new(origin(), dir(0.0, 0.0, 1.0)),
        deg * PI / 180.0,
        false,
    ))?;
    let s = m.shape().clone();
    if let Ok(g) = occt_gprop::volume_properties(&s, false, false) {
        if g.mass() < 0.0 {
            return Ok(s.reversed());
        }
    }
    Ok(s)
}
fn prism(s: &Shape, v: Vec3) -> R<Shape> {
    Ok(t(MakePrism::new(s, &v, false, true))?.shape)
}
fn solid(mut m: MakeOneAxis) -> R<Shape> {
    Ok(t(m.solid())?.into_shape())
}
fn build(n: &Node) -> R<Shape> {
    let x = |i: usize| n.num[i];
    let kid = |i: usize| build(&n.kid[i]);
    Ok(match n.op.as_str() {
        "sphere" => solid(MakeOneAxis::sphere(x(0)))?,
        "cyl" => solid(MakeOneAxis::cylinder(x(0), x(1)))?,
        "cone" => solid(t(MakeOneAxis::cone(x(0), x(1), x(2)))?)?,
        "torus" => solid(MakeOneAxis::torus(x(0), x(1)))?,
        "box" => t(MakeBox::new(x(0), x(1), x(2)).solid())?.into_shape(),
        "ring" => {
            let c = MakeEdge::circle(&d(Circ::new(flat(Pnt::new(x(0), 0.0, 0.0)), x(1)))?);
            let (p, q) = (
                Pnt::new(x(0) + x(1), 0.0, 0.0),
                Pnt::new(x(0) - x(1), 0.0, 0.0),
            );
            turned(
                &stand(&face_of(&wire(vec![
                    edge(MakeEdge::curve_points(&c, &p, &q))?,
                    edge(MakeEdge::curve_points(&c, &q, &p))?,
                ])?)?)?,
                360.0,
            )?
        }
        "ering" => turned(
            &stand(&placed(
                &ellipse(x(1), x(2))?,
                &Trsf::translation(&Vec3::new(x(0), 0.0, 0.0)),
            )?)?,
            if n.num.len() > 3 { x(3) } else { 360.0 },
        )?,
        "ellext" => prism(&ellipse(x(0), x(1))?, Vec3::new(0.0, 0.0, x(2)))?,
        "ngon" => prism(&ngon(x(0) as usize, x(1))?, Vec3::new(0.0, 0.0, x(2)))?,
        "ellface" => ellipse(x(0), x(1))?,
        "ngonface" => ngon(x(0) as usize, x(1))?,
        "splineface" => spline(&n.num)?,
        "extrude" => prism(&kid(0)?, Vec3::new(0.0, 0.0, x(0)))?,
        "revolve" => turned(&stand(&kid(0)?)?, x(0))?,
        "rcyl" | "fillet" => {
            let (s, r) = if n.op == "rcyl" {
                (solid(MakeOneAxis::cylinder(x(0), x(1)))?, x(2))
            } else {
                (kid(0)?, x(0))
            };
            let mut m = occt_fillet::MakeFillet::new(s.clone());
            for e in each(&s, ShapeEnum::Edge) {
                m.add_radius(r, &d(Edge::try_from(e))?);
            }
            m.build();
            if !m.is_done() {
                return Err("fillet: not done".into());
            }
            t(m.shape())?.clone()
        }
        "chamfer" => {
            let s = kid(0)?;
            let mut m = occt_fillet::MakeChamfer::new(s.clone());
            for e in each(&s, ShapeEnum::Edge) {
                m.add_sym(x(0), &d(Edge::try_from(e))?);
            }
            m.build();
            if !m.is_done() {
                return Err("chamfer: not done".into());
            }
            t(m.shape())?.clone()
        }
        "offset" => {
            let f = d(Face::try_from(kid(0)?))?;
            let mut m = occt_offset::api::make_offset::MakeWireOffset::from_face(
                &f,
                occt_offset::JoinType::Arc,
                false,
            );
            t(m.perform(x(0), 0.0))?;
            if !m.is_done() {
                return Err("offset: not done".into());
            }
            let w = each(m.shape(), ShapeEnum::Wire);
            if w.len() != 1 {
                return Err(format!("offset: {} wires", w.len()));
            }
            face_of(&d(Wire::try_from(w[0].clone()))?)?
        }
        "arcsweep" => {
            let (r, a) = (x(0), x(1) * PI / 180.0);
            let c = MakeEdge::circle(&d(Circ::new(
                d(Ax2::new(
                    Pnt::new(r, 0.0, 0.0),
                    dir(0.0, 1.0, 0.0),
                    dir(-1.0, 0.0, 0.0),
                ))?,
                r,
            ))?);
            let w = wire(vec![edge(MakeEdge::curve_params(&c, 0.0, a))?])?;
            let f = kid(0)?;
            let mut m = occt_brepfill::api::MakePipeShell::new(&w);
            t(m.set_mode_frenet(true))?;
            t(m.add(&each(&f, ShapeEnum::Wire)[0], false, false))?;
            t(m.build())?;
            if !m.is_done() {
                return Err("pipe: not done".into());
            }
            if !t(m.make_solid())? {
                return Err("pipe: no solid".into());
            }
            m.shape().clone()
        }
        "move" => kid(0)?.moved(&Location::new(&Trsf::translation(&Vec3::new(
            x(0),
            x(1),
            x(2),
        )))),
        "rot" => kid(0)?.moved(&Location::new(&Trsf::rotation(
            &Ax1::new(origin(), dir(x(0), x(1), x(2))),
            x(3) * PI / 180.0,
        ))),
        "mirrorx" => placed(
            &kid(0)?,
            &Trsf::mirror_ax2(&Ax2::new(origin(), dir(1.0, 0.0, 0.0), dir(0.0, 1.0, 0.0)).unwrap()),
        )?,
        "nurbs" => {
            t(occt_brepbuilder2::modifier::nurbs_convert::nurbs_convert(
                &kid(0)?,
            ))?
            .1
        }
        "union" => {
            let b = Builder;
            let c = b.make_compound();
            for k in &n.kid {
                d(b.add(c.as_shape(), &build(k)?))?;
            }
            c.as_shape().clone()
        }
        "sweptalong" => {
            let s = kid(0)?;
            let v = Vec3::new(x(0), x(1), x(2));
            let mut r = boolean(
                Operation::Fuse,
                vec![s.clone(), placed(&s, &Trsf::translation(&v))?],
            )?;
            for f in each(&s, ShapeEnum::Face) {
                r = boolean(Operation::Fuse, vec![r, prism(&f, v)?])?;
            }
            r
        }
        // ---- what datum needs besides (the gap list)
        "vertex" => occt_brepbuilder::MakeVertex::new(&Pnt::new(x(0), x(1), x(2))).into_shape(),
        "copymove" => placed(&kid(0)?, &Trsf::translation(&Vec3::new(x(0), x(1), x(2))))?,
        "half" => t(MakeBox::from_corners(
            &Pnt::new(0.0, -500.0, -500.0),
            &Pnt::new(500.0, 500.0, 500.0),
        )
        .solid())?
        .into_shape(),
        "unify" => {
            let mut u = occt_shapeupgrade::UnifySameDomain::from_shape(kid(0)?, true, true, false);
            u.build();
            u.shape().clone()
        }
        "vfillet" | "vchamfer" => {
            let s = kid(0)?;
            let mut a = occt_fillet::MakeFillet::new(s.clone());
            let mut b = occt_fillet::MakeChamfer::new(s.clone());
            let mut m = IndexedMapOfShape::new();
            top_exp::map_shapes(&s, ShapeEnum::Edge, &mut m);
            for i in 1..=m.extent() {
                let e = d(Edge::try_from(m.find_key(i).clone()))?;
                let (p, q) = (
                    bt::pnt(&top_exp::first_vertex(&e, false)),
                    bt::pnt(&top_exp::last_vertex(&e, false)),
                );
                if (p.x() - q.x()).hypot(p.y() - q.y()) > 1e-6 || (p.z() - q.z()).abs() < 1e-6 {
                    continue;
                }
                a.add_radius(x(0), &e);
                b.add_sym(x(0), &e);
            }
            if n.op == "vfillet" {
                a.build();
                if !a.is_done() {
                    return Err("fillet: not done".into());
                }
                t(a.shape())?.clone()
            } else {
                b.build();
                if !b.is_done() {
                    return Err("chamfer: not done".into());
                }
                t(b.shape())?.clone()
            }
        }
        "fillet2d" => {
            let f = t(Face::try_from(kid(0)?))?;
            let mut m = t(occt_fillet2d::MakeFillet2d::new(&f))?;
            let mut corners = IndexedMapOfShape::new();
            top_exp::map_shapes(&f, ShapeEnum::Vertex, &mut corners);
            for v in corners.iter() {
                t(m.add_fillet(&t(occt_topo::topods::vertex(v))?, x(0)))?;
            }
            t(m.shape())?.as_shape().clone()
        }
        "shell" => {
            let s = kid(0)?;
            let mut top = (f64::MIN, None);
            for f in each(&s, ShapeEnum::Face) {
                let z = t(occt_gprop::surface_properties(&f, false))?
                    .centre_of_mass()
                    .z();
                if z > top.0 {
                    top = (z, Some(f));
                }
            }
            let mut m = occt_offset::MakeThickSolid::new();
            m.make_thick_solid_by_join(
                &s,
                &[d(Face::try_from(top.1.unwrap()))?],
                -x(0),
                1e-3,
                occt_offset::OffsetMode::Skin,
                false,
                false,
                occt_offset::JoinType::Arc,
                false,
            );
            if !m.is_done() {
                return Err("shell: not done".into());
            }
            m.shape().clone()
        }
        "skin" => {
            let mut m = occt_offset::MakeOffsetShape::new();
            m.perform_by_join(
                &kid(0)?,
                x(0),
                1e-3,
                occt_offset::OffsetMode::Skin,
                false,
                false,
                occt_offset::JoinType::Arc,
                false,
            );
            if !m.is_done() {
                return Err("offset shape: not done".into());
            }
            m.shape().clone()
        }
        "thicken" => {
            let mut m = occt_offset::MakeThickSolid::new();
            m.make_thick_solid_by_simple(&kid(0)?, x(0));
            if !m.is_done() {
                return Err("thicken: not done".into());
            }
            let s = m.shape().clone();
            if t(occt_gprop::volume_properties(&s, false, false))?.mass() < 0.0 {
                s.reversed()
            } else {
                s
            }
        }
        "loft" => {
            let mut m = occt_brepfill::api::ThruSections::new(true, x(0) != 0.0, 1e-6);
            for i in 0..n.kid.len() {
                let f = placed(&kid(i)?, &Trsf::translation(&Vec3::new(0.0, 0.0, x(i + 1))))?;
                m.add_wire(&d(Wire::try_from(each(&f, ShapeEnum::Wire)[0].clone()))?);
            }
            t(m.build())?;
            if !m.is_done() {
                return Err("loft: not done".into());
            }
            m.shape().clone()
        }
        "helix" => {
            let (r, pitch, turns, tau) = (x(0), x(1), x(2), 2.0 * PI);
            let ax = Ax3::from_ax2(&flat(Pnt::new(-r, 0.0, 0.0)));
            let cyl: occt_geom::HSurface = Arc::new(occt_geom::Surface::Cylinder(d(
                occt_geom::CylindricalSurface::new(ax, r),
            )?));
            let line: occt_geom::geom2d::HCurve2d = Arc::new(occt_geom::geom2d::Curve2d::Line(
                occt_geom::geom2d::Line2d::from_pnt_dir(
                    occt_gp::Pnt2d::new(0.0, 0.0),
                    d(occt_gp::Dir2d::new(tau, pitch))?,
                ),
            ));
            let e = edge(MakeEdge::pcurve_params(
                &line,
                &cyl,
                0.0,
                turns * tau.hypot(pitch),
            ))?;
            if !t(occt_brepbuilder2::brep_lib::build_curve3d(
                &e,
                1e-6,
                occt_geom::Shape::C1,
                14,
                30,
            ))? {
                return Err("helix: no curve".into());
            }
            say!("helix_curve 1");
            let base = placed(
                &each(&kid(0)?, ShapeEnum::Wire)[0],
                &Trsf::rotation(&Ax1::new(origin(), dir(1.0, 0.0, 0.0)), PI / 2.0),
            )?;
            let end = placed(
                &placed(
                    &base,
                    &Trsf::rotation(
                        &Ax1::new(Pnt::new(-r, 0.0, 0.0), dir(0.0, 0.0, 1.0)),
                        turns * tau,
                    ),
                )?,
                &Trsf::translation(&Vec3::new(0.0, 0.0, pitch * turns)),
            )?;
            let mut m = occt_brepfill::api::MakePipeShell::new(&wire(vec![e.clone()])?);
            t(m.set_mode_binormal(&dir(0.0, 0.0, 1.0)))?;
            t(m.add_at(&base, &top_exp::first_vertex(&e, true), false, false))?;
            t(m.add_at(&end, &top_exp::last_vertex(&e, true), false, false))?;
            t(m.build())?;
            if !m.is_done() {
                return Err("helix: pipe not done".into());
            }
            if !t(m.make_solid())? {
                return Err("helix: no solid".into());
            }
            m.shape().clone()
        }
        "pathsweep" => {
            let p: Vec<Pnt> = n.num[1..]
                .chunks(3)
                .map(|c| Pnt::new(c[0], c[1], c[2]))
                .collect();
            let q: Vec<Pnt> = p
                .iter()
                .map(|p| Pnt::new(p.x(), p.y() + 5.0, p.z()))
                .collect();
            let through = |p: &[Pnt]| -> R<Wire> {
                let mut i = t(GeomApiInterpolate::new(p, false, 1e-7))?;
                t(i.perform())?;
                wire(vec![edge(MakeEdge::curve(&Arc::new(
                    occt_geom::Curve::BSpline(t(i.curve())?),
                )))?])
            };
            let mut m = occt_brepfill::api::MakePipeShell::new(&through(&p)?);
            if x(0) == 0.0 {
                t(m.set_mode_frenet(true))?;
            } else {
                t(m.set_mode_auxiliary_spine(
                    &through(&q)?,
                    false,
                    occt_brepfill::TypeOfContact::NoContact,
                ))?;
            }
            t(m.add(&each(&kid(0)?, ShapeEnum::Wire)[0], false, false))?;
            t(m.build())?;
            if !m.is_done() {
                return Err("path: not done".into());
            }
            if !t(m.make_solid())? {
                return Err("path: no solid".into());
            }
            m.shape().clone()
        }
        "sewn" => {
            let mut w = occt_sewing::Sewing::new(1e-6, true, true, true, false);
            for f in each(&kid(0)?, ShapeEnum::Face) {
                t(w.add(&placed(&f, &Trsf::translation(&Vec3::new(0.0, 0.0, 0.0)))?))?;
            }
            t(w.perform())?;
            let r = w.sewed_shape().clone();
            if r.is_null() || r.shape_type() != ShapeEnum::Shell {
                return Err("sewing: no shell".into());
            }
            let mut o = t(occt_brepbuilder::MakeSolid::from_shells(&[d(
                occt_topo::Shell::try_from(r),
            )?]))?
            .solid()
            .clone();
            t(occt_brepbuilder2::brep_lib::orient_closed_solid(&mut o))?;
            o.into_shape()
        }
        "fuse" | "common" | "cut" => boolean(
            match n.op.as_str() {
                "fuse" => Operation::Fuse,
                "common" => Operation::Common,
                _ => Operation::Cut,
            },
            n.kid.iter().map(build).collect::<R<Vec<_>>>()?,
        )?,
        o => return Err(format!("no such shape: {o}")),
    })
}
fn measure(s: &Shape, pre: &str) {
    if s.is_null() {
        say!("{pre}null 1");
        return;
    }
    if let (Ok(d), Ok(n)) = (std::env::var("BREPS"), std::env::var("CASE")) {
        let _ = std::fs::write(
            format!("{d}/{n}.{}brep", if pre.is_empty() { "" } else { "back." }),
            occt_brepbuilder::brep_write::write(s),
        );
    }
    say!("{pre}solids {}", count(s, ShapeEnum::Solid));
    say!("{pre}faces {}", count(s, ShapeEnum::Face));
    say!(
        "{pre}open_shells {}",
        each(s, ShapeEnum::Shell)
            .iter()
            .filter(|q| !bt::is_closed(q))
            .count()
    );
    let loose = |a: ShapeEnum, b: ShapeEnum| {
        let mut e = Explorer::new(s, a, b);
        let mut n = 0;
        while e.more() {
            n += 1;
            e.next();
        }
        n
    };
    say!(
        "{pre}loose {}",
        loose(ShapeEnum::Shell, ShapeEnum::Solid) + loose(ShapeEnum::Face, ShapeEnum::Shell)
    );
    match occt_check::Analyzer::new(s, true).and_then(|a| a.is_valid_shape()) {
        Ok(v) => say!("{pre}valid {}", v as i32),
        Err(e) => say!("{pre}valid unknown: {e}"),
    }
    match occt_gprop::volume_properties(s, false, false) {
        Ok(g) => say!("{pre}volume_plain {:.9}", g.mass()),
        Err(e) => say!("{pre}volume_plain unknown: {e}"),
    }
    match occt_gprop::brep_gprop::volume_properties_eps(s, 1e-6, false, false) {
        Ok((g, e)) => {
            say!("{pre}volume {:.9}", g.mass());
            say!("{pre}volume_error {e:.3e}")
        }
        Err(e) => say!("{pre}volume unknown: {e}"),
    }
    match occt_gprop::surface_properties(s, false) {
        Ok(g) => say!("{pre}area {:.9}", g.mass()),
        Err(e) => say!("{pre}area unknown: {e}"),
    }
    let mut m = std::collections::BTreeMap::new();
    for f in each(s, ShapeEnum::Face) {
        if let Some(k) = Face::try_from(f).ok().and_then(|f| kind(&f)) {
            *m.entry(k).or_insert(0) += 1;
        }
    }
    say!(
        "{pre}face_types {}",
        m.iter()
            .map(|(a, b)| format!("{a}x{b}"))
            .collect::<Vec<_>>()
            .join(" ")
    );
}
fn adaptor(f: &Face) -> Option<occt_geom::adaptor_surface::GeomAdaptorSurface> {
    occt_geom::adaptor_surface::GeomAdaptorSurface::new(&bt::surface_transformed(f).ok()??).ok()
}
fn kind(f: &Face) -> Option<i32> {
    adaptor(f).map(|a| a.get_type().as_i32())
}
fn boxes(s: &Shape) {
    let mut b = occt_bnd::BndBox::new();
    match occt_bnd::brep_bnd_lib::add(s, &mut b, false) {
        Ok(()) => match b.get() {
            Ok(v) => say!(
                "box_plain {:.6} {:.6} {:.6} {:.6} {:.6} {:.6}",
                v.0,
                v.1,
                v.2,
                v.3,
                v.4,
                v.5
            ),
            Err(_) => say!("box_plain void"),
        },
        Err(e) => say!("box_plain unknown: {e}"),
    }
}
fn read(f: &str) -> R<Shape> {
    let r = t(occt_io::read_step(&t(std::fs::read(f))?))?;
    for w in &r.warnings {
        say!("read_warning {w}");
    }
    Ok(r.shape)
}
fn mesh(s: &Shape, defl: f64) {
    let c = std::time::Instant::now();
    let p = occt_mesh::data::Parameters {
        deflection: defl,
        deflection_interior: defl,
        angle: 0.5,
        angle_interior: 0.5,
        relative: false,
        in_parallel: false,
        control_surface_deflection: true,
        enable_control_surface_deflection_all_surfaces: true,
        ..Default::default()
    };
    let m = occt_mesh::IncrementalMesh::with_parameters(s, p);
    say!("mesh_seconds {:.2}", c.elapsed().as_secs_f64());
    say!("mesh_status {}", m.status_flags());
    let r = m.into_result();
    let (mut vol, mut own, mut tri, mut bare) = (0.0f64, 0.0f64, 0usize, 0);
    for f in each(s, ShapeEnum::Face) {
        let f = Face::try_from(f).unwrap();
        let Some(q) = r.triangulation_for_face(&f) else {
            bare += 1;
            continue;
        };
        let ad = adaptor(&f);
        let rev = f.as_shape().orientation() == Orientation::Reversed;
        {
            let a: f64 = q
                .triangles
                .iter()
                .map(|k| {
                    let (p, u, v) = (&q.nodes[k[0] - 1], &q.nodes[k[1] - 1], &q.nodes[k[2] - 1]);
                    let (a, b) = (
                        [u.x() - p.x(), u.y() - p.y(), u.z() - p.z()],
                        [v.x() - p.x(), v.y() - p.y(), v.z() - p.z()],
                    );
                    ((a[1] * b[2] - a[2] * b[1]).powi(2)
                        + (a[2] * b[0] - a[0] * b[2]).powi(2)
                        + (a[0] * b[1] - a[1] * b[0]).powi(2))
                    .sqrt()
                        / 2.0
                })
                .sum();
            let real = occt_gprop::surface_properties(f.as_shape(), false)
                .map(|g| g.mass())
                .unwrap_or(f64::NAN);
            if !((a - real).abs() < 0.02 * real) {
                say!(
                    "mesh_bad_face kind {} area {a:.4} for {real:.4}, {} triangles",
                    kind(&f).unwrap_or(-1),
                    q.triangles.len()
                );
            }
        }
        for k in &q.triangles {
            let (a, mut b, mut c) = (k[0] - 1, k[1] - 1, k[2] - 1);
            if rev {
                std::mem::swap(&mut b, &mut c);
            }
            let (p, u, v) = (&q.nodes[a], &q.nodes[b], &q.nodes[c]);
            let cr = [
                u.y() * v.z() - u.z() * v.y(),
                u.z() * v.x() - u.x() * v.z(),
                u.x() * v.y() - u.y() * v.x(),
            ];
            vol += (p.x() * cr[0] + p.y() * cr[1] + p.z() * cr[2]) / 6.0;
            tri += 1;
            if let (Some(ad), true) = (&ad, q.has_uv_nodes()) {
                let (e, g, h) = (&q.uv_nodes[a], &q.uv_nodes[b], &q.uv_nodes[c]);
                if let Ok(w) =
                    ad.value((e.x() + g.x() + h.x()) / 3.0, (e.y() + g.y() + h.y()) / 3.0)
                {
                    own = own.max(
                        ((w.x() - (p.x() + u.x() + v.x()) / 3.0).powi(2)
                            + (w.y() - (p.y() + u.y() + v.y()) / 3.0).powi(2)
                            + (w.z() - (p.z() + u.z() + v.z()) / 3.0).powi(2))
                        .sqrt(),
                    );
                }
            }
        }
    }
    say!("triangles {tri}");
    say!("faces_without_mesh {bare}");
    say!("mesh_volume {vol:.9}");
    say!("mesh_off_surface {own:.6}");
}
fn run(a: &[String]) -> R<()> {
    let go = std::time::Instant::now();
    match a[1].as_str() {
        "body" | "step" | "mesh" => {
            let s = build(&node(&a[2]))?;
            say!("built {:.2}", go.elapsed().as_secs_f64());
            measure(&s, "");
            if a[1] == "body" && a.len() > 3 {
                boxes(&s);
            }
            if a[1] == "step" {
                t(std::fs::write(&a[3], t(occt_io::write_step(&s, "part"))?))?;
                say!("written 1");
                measure(&read(&a[3])?, "back_");
            }
            if a[1] == "mesh" {
                mesh(&s, a[3].parse().unwrap());
            }
        }
        "gap" => {
            let (p, q) = (build(&node(&a[2]))?, build(&node(&a[3]))?);
            let v = t(occt_extrema2::brep_extrema::DistShapeShape::new(
                &p,
                &q,
                occt_extrema2::gen_ext_ps::ExtFlag::MinMax,
                occt_extrema2::gen_ext_ps::ExtAlgo::Grad,
                1,
            )
            .and_then(|m| m.value()))?;
            say!("gap {v:.9}");
        }
        "read" => {
            let s = read(&a[2])?;
            measure(&s, "");
            boxes(&s);
        }
        "readmesh" => {
            let s = read(&a[2])?;
            measure(&s, "");
            mesh(&s, a[3].parse().unwrap());
        }
        "section" => {
            let s = build(&node(&a[2]))?;
            let at: f64 = a[3].parse().unwrap();
            let pl: occt_geom::HSurface = Arc::new(occt_geom::Surface::Plane(
                occt_geom::Plane::new(Ax3::from_ax2(
                    &Ax2::new(
                        Pnt::new(at, 0.0, 0.0),
                        dir(1.0, 0.0, 0.0),
                        dir(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                )),
            ));
            let f = t(t(MakeFace::surface_bounds(
                &pl, -500.0, 500.0, -500.0, 500.0, 1e-7,
            ))?
            .face_result())?
            .clone()
            .into_shape();
            let mut c = occt_bop::SectionApi::new(s, f, false);
            c.set_approximation(true);
            c.build();
            if !c.is_done() || c.has_errors() {
                return Err("section: not done".into());
            }
            say!("edges {}", count(c.shape(), ShapeEnum::Edge));
            say!(
                "value {:.9}",
                t(occt_gprop::brep_gprop::linear_properties(c.shape(), false))?.mass()
            );
        }
        "classify" => {
            let s = build(&node(&a[2]))?;
            let mut o = String::new();
            let mut k = t(occt_classify::brep_class3d::SolidClassifier::new(&s))?;
            for c in a[3..].chunks(3) {
                let v: Vec<f64> = c.iter().map(|q| q.parse().unwrap()).collect();
                t(k.perform(&Pnt::new(v[0], v[1], v[2]), 1e-7))?;
                o.push(match k.state() {
                    occt_topo::State::In => 'i',
                    occt_topo::State::Out => 'o',
                    occt_topo::State::On => 'n',
                    _ => '?',
                });
            }
            say!("text {o}");
        }
        "ray" => {
            let s = build(&node(&a[2]))?;
            let v: Vec<f64> = a[3..9].iter().map(|q| q.parse().unwrap()).collect();
            let l = occt_gp::Lin::from_pnt_dir(Pnt::new(v[0], v[1], v[2]), dir(v[3], v[4], v[5]));
            let mut w = vec![];
            for f in each(&s, ShapeEnum::Face) {
                let mut i = t(
                    occt_extrema2::int_cs::curves_face::CurvesFaceIntersector::new(
                        &d(Face::try_from(f))?,
                        true,
                    ),
                )?;
                t(i.perform(&l, -1e6, 1e6))?;
                for k in 1..=i.nb_pnt() {
                    w.push(i.w_parameter(k));
                }
            }
            w.sort_by(f64::total_cmp);
            w.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
            say!(
                "text {}",
                if w.is_empty() {
                    "none".into()
                } else {
                    w.iter()
                        .map(|t| format!("{t:.5}"))
                        .collect::<Vec<_>>()
                        .join(",")
                }
            );
        }
        "stl" => {
            let s = build(&node(&a[2]))?;
            t(std::fs::write(
                &a[3],
                t(occt_io::write_stl_binary(&s, 0.01, 0.5))?,
            ))?;
            say!("written 1");
            let m = t(occt_io::read_stl(&t(std::fs::read(&a[3]))?))?;
            say!("value {:.9}", m.signed_volume().abs());
        }
        "breptext" => {
            let s = build(&node(&a[2]))?;
            t(std::fs::write(
                &a[3],
                occt_brepbuilder::brep_write::write(&s),
            ))?;
            measure(&occt_shapediff::read_file(std::path::Path::new(&a[3]))?, "");
        }
        "tightbox" => {
            boxes(&build(&node(&a[2]))?);
            return Err("not ported: BRepBndLib::AddOptimal".into());
        }
        "hlr" => {
            let s = build(&node(&a[2]))?;
            let v: Vec<f64> = a[3..6].iter().map(|q| q.parse().unwrap()).collect();
            let mut h = occt_hlr::hlrbrep::HlrAlgo::new();
            h.add(s, 0);
            h.set_projector(occt_hlr::hlralgo::Projector::from_ax2(&Ax2::from_pnt_dir(
                origin(),
                dir(v[0], v[1], v[2]),
            )));
            t(h.update())?;
            h.hide();
            let to = occt_hlr::hlrbrep::HlrToShape::new(&h);
            let len = |e: &[occt_hlr::hlrbrep::HlrEdge2d]| {
                e.iter()
                    .map(|e| match &e.kind {
                        occt_hlr::hlrbrep::HlrEdge2dKind::Line(_) => e.p_start.distance(&e.p_end),
                        occt_hlr::hlrbrep::HlrEdge2dKind::Circle(c) => {
                            c.radius() * (e.u2 - e.u1).abs()
                        }
                        occt_hlr::hlrbrep::HlrEdge2dKind::Ellipse(c) => {
                            let (p, q) = (c.major_radius(), c.minor_radius());
                            (0..2000)
                                .map(|i| {
                                    let u = e.u1 + (e.u2 - e.u1) * (i as f64 + 0.5) / 2000.0;
                                    (p * u.sin()).hypot(q * u.cos()) * (e.u2 - e.u1).abs() / 2000.0
                                })
                                .sum()
                        }
                        occt_hlr::hlrbrep::HlrEdge2dKind::Polyline(p) => {
                            p.windows(2).map(|w| w[0].distance(&w[1])).sum()
                        }
                    })
                    .sum::<f64>()
            };
            say!(
                "text {:.4}/{:.4}",
                len(&to.v_compound()) + len(&to.out_line_v_compound()),
                len(&to.h_compound()) + len(&to.out_line_h_compound())
            );
        }
        "strip" => {
            // the sheet of issue 162: degree 5, 300 poles, pole 80 raised by 2 mm; its area added up from chords by cpp/probe.cpp
            let (p, n) = (5usize, 300usize);
            let spans = n - p;
            let poles: Vec<Pnt> = (0..n)
                .flat_map(|i| {
                    [0.0, 10.0].map(|z| {
                        Pnt::new(
                            60.0 * i as f64 / (n - 1) as f64,
                            if i == 79 { 2.0 } else { 0.0 },
                            z,
                        )
                    })
                })
                .collect();
            let u: Vec<f64> = (0..=spans).map(|i| i as f64 / spans as f64).collect();
            let mu: Vec<i32> = (0..=spans)
                .map(|i| {
                    if i == 0 || i == spans {
                        p as i32 + 1
                    } else {
                        1
                    }
                })
                .collect();
            let b = t(occt_geom::BSplineSurface::new(
                &poles,
                2,
                &u,
                &[0.0, 1.0],
                &mu,
                &[2, 2],
                p as i32,
                1,
                false,
                false,
            ))?;
            let h: occt_geom::HSurface = Arc::new(occt_geom::Surface::BSpline(b));
            let f = t(t(MakeFace::surface(&h, 1e-7))?.face_result())?
                .clone()
                .into_shape();
            say!("truth_area 615.677730");
            say!(
                "area_plain {:.6}",
                t(occt_gprop::surface_properties(&f, false))?.mass()
            );
            say!(
                "area_eps {:.6}",
                t(occt_gprop::brep_gprop::surface_properties_eps(
                    &f, 1e-6, false
                ))?
                .0
                .mass()
            );
        }
        "pair" => {
            let (p, q) = (build(&node(&a[3]))?, build(&node(&a[4]))?);
            say!("built {:.2}", go.elapsed().as_secs_f64());
            say!("faces_a {}", count(&p, ShapeEnum::Face));
            let r = match a[2].as_str() {
                "common" => boolean(Operation::Common, vec![p, q])?,
                "fuse" => boolean(Operation::Fuse, vec![p, q])?,
                _ => boolean(Operation::Cut, vec![p, q])?,
            };
            measure(&r, "");
        }
        w => return Err(format!("what is {w}?")),
    }
    say!("seconds {:.2}", go.elapsed().as_secs_f64());
    say!("end ok");
    Ok(())
}
fn main() {
    occt_parallel::set_threads(1);
    say!("version rust-port-a800f27");
    let a: Vec<String> = std::env::args().collect();
    // deep recursion is not the question here
    let r = std::thread::Builder::new()
        .stack_size(256 << 20)
        .spawn(move || run(&a))
        .unwrap()
        .join();
    match r {
        Ok(Ok(())) => {}
        Ok(Err(e)) => say!("refused {}", e.replace('\n', " ")),
        Err(_) => std::process::exit(101),
    }
}
