//! A shape as numbers, and back: every face, edge and curve, exactly, in no kernel's own form. `datum-param` makes
//! bodies of other programs out of it.
//!
//! The record is a flat list (counts and places are whole numbers), which `brep.rs` of `datum-occt` reads:
//!
//! ```text
//! [version = 1]
//! [nv]     nv x [x, y, z, tol]
//! [ne]     ne x [start, end, tol, t0, t1, curve]
//! [nf]     nf x [reversed, tol, surface, nloops, nloops x [nco, nco x coedge]]
//! [nshell] nshell x [closed, nfaces, faces...]
//! [nsolid] nsolid x [nshells, shells...]            (the outer shell first)
//! [nloose] loose faces...
//! coedge:  [edge, reversed, has_pcurve, (p0, p1, curve2d) if has_pcurve]
//! frame:   [origin(3), x(3), y(3), z(3)]
//! curve:   0 degenerate | 1 line [o(3), d(3)] | 2 circle [frame, r] | 3 ellipse [frame, a, b]
//!          | 4 bspline [degree, periodic, rational, npoles, nknots, poles(3n), weights(n if rational),
//!          knots(k), mults(k)] | 5 hyperbola [frame, a, b] | 6 parabola [frame, f]
//! surface: 1 plane [frame] | 2 cylinder [frame, r] | 3 cone [frame, r, semi-angle] | 4 sphere [frame, r]
//!          | 5 torus [frame, R, r] | 6 bspline [udeg, vdeg, uper, vper, rational, nu, nv, nuk, nvk,
//!          poles(3 nu nv, u-major), weights(nu nv if rational), uknots, umults, vknots, vmults]
//! curve2d: 1 line [o(2), d(2)] | 2 circle [c(2), x(2), y(2), r] | 3 ellipse [c(2), x(2), y(2), a, b]
//!          | 4 bspline [as curve, poles 2D] | 5 hyperbola [c(2), x(2), y(2), a, b] | 6 parabola [c(2), x(2), y(2), f]
//! ```
//!
//! A face is there once for each side from which it is used. A coedge has its face on the left, seen from outside,
//! and the curve on the surface of that very use: a seam has two.
//!
//! What has no form here is made into one exactly, or refused (`E0511`): a trimmed curve or surface becomes its basis,
//! a Bezier a B-spline, an offset surface the elementary one it is, an extruded or turned surface its rational
//! B-spline. Where that changes the parameters the curves on the surface are left out. The spline of an edge is cut to
//! the range of the edge, which changes no parameter.

use std::collections::BTreeMap;
use std::sync::Arc;

use occt_bndbase::uv_bounds::uv_bounds;
use occt_brepadaptor::WireExplorer;
use occt_brepbuilder::tools::outer_wire;
use occt_brepbuilder2::brep_lib::same_parameter::same_parameter_edge;
use occt_classify::brep_class3d::outer_shell;
use occt_convert::geom2d_convert::curve_to_bspline_curve as curve2d_to_bspline;
use occt_convert::geom_convert::{curve_to_bspline_curve, surface_to_bspline_surface};
use occt_convert::ParameterisationType;
use occt_geom::geom2d::{self, Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{Curve, GeomCurve, GeomSurface, HCurve, HSurface, Surface};
use occt_gp::{precision, Ax2, Ax22d, Ax3, Dir, Dir2d, Pnt, Pnt2d, XY, XYZ};
use occt_parallel::work;
use occt_shapefix::ShapeFixEdge;
use occt_topo::brep::tool;
use occt_topo::topods::Iterator as Children;
use occt_topo::{
    top_exp, Builder, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum,
    Shell, Solid, Vertex, Wire,
};

use crate::context::OcctCtx;
use crate::error::{called, fail, Answer, Result};
use crate::history::FaceHist;

const VERSION: f64 = 1.0;

/// The record that is being written.
#[derive(Default)]
struct Record(Vec<f64>);

impl Record {
    fn put(&mut self, numbers: impl IntoIterator<Item = f64>) {
        self.0.extend(numbers);
    }
    fn number(&mut self, x: f64) {
        self.0.push(x);
    }
    fn count(&mut self, n: usize) {
        self.0.push(n as f64);
    }
    fn whole(&mut self, n: i32) {
        self.0.push(n.into());
    }
    fn flag(&mut self, f: bool) {
        self.0.push(if f { 1.0 } else { 0.0 });
    }
    fn point(&mut self, p: &Pnt) {
        self.put([p.x(), p.y(), p.z()]);
    }
    fn dir(&mut self, d: &Dir) {
        self.put([d.x(), d.y(), d.z()]);
    }
    fn frame(&mut self, a: &Ax3) {
        self.point(a.location());
        self.dir(a.x_direction());
        self.dir(a.y_direction());
        self.dir(a.direction());
    }
    fn frame2d(&mut self, a: &Ax22d) {
        let (o, x, y) = (a.location(), a.x_direction(), a.y_direction());
        self.put([o.x(), o.y(), x.x(), x.y(), y.x(), y.y()]);
    }
    fn knots(&mut self, knots: &[f64], mults: &[i32]) {
        self.put(knots.iter().copied());
        self.put(mults.iter().map(|&m| f64::from(m)));
    }

    /// The curve of an edge between two parameters.
    fn curve(&mut self, curve: &Curve, first: f64, last: f64) -> Answer<()> {
        let conic = |record: &mut Self, kind: f64, a: &Ax2, sizes: &[f64]| {
            record.number(kind);
            record.frame(&Ax3::from_ax2(a));
            record.put(sizes.iter().copied());
        };
        let mut spline = match curve {
            Curve::Trimmed(t) => return self.curve(t.basis_curve(), first, last),
            Curve::Line(l) => {
                self.number(1.0);
                self.point(l.position().location());
                self.dir(l.position().direction());
                return Ok(());
            }
            Curve::Circle(c) => {
                conic(self, 2.0, c.position(), &[c.radius()]);
                return Ok(());
            }
            Curve::Ellipse(c) => {
                conic(
                    self,
                    3.0,
                    c.position(),
                    &[c.major_radius(), c.minor_radius()],
                );
                return Ok(());
            }
            Curve::Hyperbola(c) => {
                conic(
                    self,
                    5.0,
                    c.position(),
                    &[c.major_radius(), c.minor_radius()],
                );
                return Ok(());
            }
            Curve::Parabola(c) => {
                conic(self, 6.0, c.position(), &[c.focal()]);
                return Ok(());
            }
            Curve::BSpline(s) => s.clone(),
            Curve::Bezier(_) => curve_to_bspline_curve(curve, ParameterisationType::TgtThetaOver2)?,
            Curve::Offset(_) => fail!(
                whole "E0511: an edge lies on a offset curve, which has no exact line / conic / B-spline description"
            ),
        };
        let eps = precision::p_confusion();
        let knots = spline.knots();
        let within = |k: Option<&f64>, l: Option<&f64>| match (k, l) {
            (Some(k), Some(l)) => first <= k + eps && last >= l - eps,
            _ => false,
        };
        if spline.is_periodic() || !within(knots.first(), knots.last()) {
            spline.segment(first, last, eps)?;
        }
        self.number(4.0);
        self.whole(spline.degree());
        self.flag(spline.is_periodic());
        self.flag(spline.is_rational());
        self.whole(spline.nb_poles());
        self.whole(spline.nb_knots());
        spline.poles().iter().for_each(|p| self.point(p));
        if spline.is_rational() {
            self.put(spline.weights());
        }
        self.knots(spline.knots(), spline.multiplicities());
        Ok(())
    }

    /// The curve of an edge on a surface.
    fn curve2d(&mut self, curve: &Curve2d) -> Answer<()> {
        let conic = |record: &mut Self, kind: f64, a: &Ax22d, sizes: &[f64]| {
            record.number(kind);
            record.frame2d(a);
            record.put(sizes.iter().copied());
            Ok(())
        };
        let spline = match curve {
            Curve2d::Trimmed(t) => return self.curve2d(t.basis_curve()),
            Curve2d::Line(l) => {
                let (o, d) = (l.location(), l.direction());
                self.put([1.0, o.x(), o.y(), d.x(), d.y()]);
                return Ok(());
            }
            Curve2d::Circle(c) => return conic(self, 2.0, c.position(), &[c.radius()]),
            Curve2d::Ellipse(c) => {
                return conic(
                    self,
                    3.0,
                    c.position(),
                    &[c.major_radius(), c.minor_radius()],
                )
            }
            Curve2d::Hyperbola(c) => {
                return conic(
                    self,
                    5.0,
                    c.position(),
                    &[c.major_radius(), c.minor_radius()],
                )
            }
            Curve2d::Parabola(c) => return conic(self, 6.0, c.position(), &[c.focal()]),
            Curve2d::BSpline(s) => s.clone(),
            Curve2d::Bezier(_) => curve2d_to_bspline(curve, ParameterisationType::TgtThetaOver2)?,
            Curve2d::Offset(_) | Curve2d::Other(_) => fail!(
                whole "E0511: a pcurve is a offset curve, which has no exact line / conic / B-spline description"
            ),
        };
        self.number(4.0);
        self.whole(spline.degree());
        self.flag(spline.is_periodic());
        self.flag(spline.is_rational());
        self.whole(spline.nb_poles());
        self.whole(spline.nb_knots());
        self.put(spline.poles().iter().flat_map(|p| [p.x(), p.y()]));
        if spline.is_rational() {
            self.put(spline.weights());
        }
        self.knots(spline.knots(), spline.multiplicities());
        Ok(())
    }

    /// The surface of a face. False: it has other parameters now, and the curves on it do not hold any more.
    fn surface(&mut self, surface: &Surface, face: &Face) -> Answer<bool> {
        let mut keeps = true;
        let mut spline = match surface {
            Surface::RectangularTrimmed(t) => return self.surface(t.basis_surface(), face),
            Surface::Offset(o) => {
                let Some(same) = o.surface()? else {
                    fail!(
                        whole "E0511: a face lies on an offset surface of a {}, which has no exact description",
                        name_of(o.basis_surface())
                    )
                };
                return self.surface(&same, face);
            }
            Surface::Plane(p) => {
                self.number(1.0);
                self.frame(p.position());
                return Ok(true);
            }
            Surface::Cylinder(c) => {
                self.number(2.0);
                self.frame(c.position());
                self.number(c.radius());
                return Ok(true);
            }
            Surface::Cone(c) => {
                self.number(3.0);
                self.frame(c.position());
                self.put([c.ref_radius(), c.semi_angle()]);
                return Ok(true);
            }
            Surface::Sphere(c) => {
                self.number(4.0);
                self.frame(c.position());
                self.number(c.radius());
                return Ok(true);
            }
            Surface::Torus(c) => {
                self.number(5.0);
                self.frame(c.position());
                self.put([c.major_radius(), c.minor_radius()]);
                return Ok(true);
            }
            Surface::BSpline(s) => s.clone(),
            Surface::Bezier(_) => surface_to_bspline_surface(surface)?,
            Surface::LinearExtrusion(_) | Surface::Revolution(_) => {
                // Over the parameters of the face. Only what is extruded from a spline or a line keeps its
                // parameters: an angle becomes one of a rational spline.
                keeps = matches!(surface, Surface::LinearExtrusion(e) if is_free(e.basis_curve()));
                let ([u0, u1, v0, v1], (su0, su1, sv0, sv1)) = (box_of(face)?, surface.bounds());
                let cut = |from: f64, to: f64, least: f64, most: f64, periodic: bool| {
                    if periodic {
                        (from, to)
                    } else {
                        (from.max(least), to.min(most))
                    }
                };
                let (u0, u1) = cut(u0, u1, su0, su1, surface.is_u_periodic());
                let (v0, v1) = cut(v0, v1, sv0, sv1, surface.is_v_periodic());
                let part = occt_geom::RectangularTrimmedSurface::with_bounds(
                    surface.clone(),
                    u0,
                    u1,
                    v0,
                    v1,
                )?;
                surface_to_bspline_surface(&part.into())?
            }
        };
        // A closed spline, as files of other programs have it, becomes one with ends, over the range of the face.
        // The parameters stay, and so do the curves on it.
        let (periodic_u, periodic_v) = (spline.is_u_periodic(), spline.is_v_periodic());
        if periodic_u || periodic_v {
            let [mut u0, mut u1, mut v0, mut v1] = box_of(face)?;
            let (su0, su1, sv0, sv1) = spline.bounds();
            if periodic_u {
                u1 = u1.min(u0 + spline.u_period()?);
            } else {
                (u0, u1) = (su0, su1);
            }
            if periodic_v {
                v1 = v1.min(v0 + spline.v_period()?);
            } else {
                (v0, v1) = (sv0, sv1);
            }
            let eps = precision::p_confusion();
            spline.segment(u0, u1, v0, v1, eps, eps)?;
            spline.set_u_not_periodic();
            spline.set_v_not_periodic();
            // The cut may land a whole period away.
            if let Some(knots) = moved_to(spline.u_knots(), u0) {
                spline.set_u_knots(1, &knots)?;
            }
            if let Some(knots) = moved_to(spline.v_knots(), v0) {
                spline.set_v_knots(1, &knots)?;
            }
        }
        let rational = spline.is_u_rational() || spline.is_v_rational();
        self.number(6.0);
        self.whole(spline.u_degree());
        self.whole(spline.v_degree());
        self.flag(spline.is_u_periodic());
        self.flag(spline.is_v_periodic());
        self.flag(rational);
        for n in [
            spline.nb_u_poles(),
            spline.nb_v_poles(),
            spline.nb_u_knots(),
            spline.nb_v_knots(),
        ] {
            self.whole(n);
        }
        // (Row by row: those of the first place in u come first.)
        spline.poles().iter().for_each(|p| self.point(p));
        if rational {
            self.put(spline.weights().iter().copied());
        }
        self.knots(spline.u_knots(), spline.u_multiplicities());
        self.knots(spline.v_knots(), spline.v_multiplicities());
        Ok(keeps)
    }
}

/// Knots that begin at `at`, if these do not.
fn moved_to(knots: &[f64], at: f64) -> Option<Vec<f64>> {
    let first = *knots.first()?;
    ((first - at).abs() > precision::p_confusion())
        .then(|| knots.iter().map(|k| k - first + at).collect())
}

fn box_of(face: &Face) -> Answer<[f64; 4]> {
    let (u0, u1, v0, v1) = uv_bounds(face)?;
    Ok([u0, u1, v0, v1])
}

/// Whether a curve keeps its parameter as a spline.
fn is_free(curve: &Curve) -> bool {
    match curve {
        Curve::Trimmed(t) => is_free(t.basis_curve()),
        Curve::BSpline(_) | Curve::Bezier(_) | Curve::Line(_) => true,
        _ => false,
    }
}

fn name_of(surface: &Surface) -> &'static str {
    match surface {
        Surface::Offset(_) => "offset surface",
        Surface::BSpline(_) => "B-spline surface",
        Surface::Bezier(_) => "Bezier surface",
        Surface::Revolution(_) => "surface of revolution",
        Surface::LinearExtrusion(_) => "surface of extrusion",
        Surface::RectangularTrimmed(t) => name_of(t.basis_surface()),
        Surface::Plane(_) => "plane",
        Surface::Cylinder(_) => "cylinder",
        Surface::Cone(_) => "cone",
        Surface::Sphere(_) => "sphere",
        Surface::Torus(_) => "torus",
    }
}

fn is_reversed(s: &Shape) -> bool {
    s.orientation() == Orientation::Reversed
}

/// Whether a face or an edge has material on one side only.
fn bounds(s: &Shape) -> bool {
    matches!(
        s.orientation(),
        Orientation::Forward | Orientation::Reversed
    )
}

/// The parts in order, the one that is `first` before the others.
fn with_first<T: Into<Shape> + Clone>(mut parts: Vec<T>, first: &Shape) -> Vec<T> {
    // (Sorting keeps the order of equal ones.)
    parts.sort_by_key(|p| first.is_null() || !p.clone().into().is_same(first));
    parts
}

/// The edges of an outline of a face as it runs through them. Where the walk does not reach every one, they come in
/// the order in which they are kept.
fn edges_along(wire: &Wire, face: &Face) -> Answer<Vec<Edge>> {
    let mut stored: Vec<Edge> = (Children::of(wire))
        .filter_map(|e| Edge::try_from(e).ok())
        .collect();
    let mut walked = Vec::new();
    let mut walk = WireExplorer::with_face(wire, face)?;
    while walk.more() {
        work::tick();
        walked.push(walk.current().clone());
        walk.next()?;
    }
    if walked.len() == stored.len() {
        return Ok(walked);
    }
    if is_reversed(wire) {
        stored.reverse();
    }
    Ok(stored)
}

/// The faces of a shape, once for each side from which they are used, and what they make up.
#[derive(Default)]
struct Uses {
    faces: Vec<Face>,
    known: IndexedMapOfShape,
    /// By the place of a face in `known`: its sides and their places in `faces`.
    sides: Vec<Vec<(Orientation, usize)>>,
    shells: Vec<(bool, Vec<usize>)>,
}

impl Uses {
    fn face(&mut self, f: Shape) -> Answer<usize> {
        let k = self.known.add(&f) - 1;
        self.sides
            .resize_with(self.sides.len().max(k + 1), Vec::new);
        if let Some((_, at)) = self.sides[k]
            .iter()
            .find(|(side, _)| *side == f.orientation())
        {
            return Ok(*at);
        }
        let at = self.faces.len();
        self.sides[k].push((f.orientation(), at));
        self.faces.push(Face::try_from(f)?);
        Ok(at)
    }

    fn shell(&mut self, shell: &Shape) -> Answer<usize> {
        let faces = Explorer::find(shell, ShapeEnum::Face).map(|f| self.face(f));
        let faces = faces.collect::<Answer<Vec<_>>>()?;
        self.shells.push((tool::is_closed(shell), faces));
        Ok(self.shells.len() - 1)
    }
}

/// The record of a shape.
pub(crate) fn describe(s: &Shape) -> Answer<Vec<f64>> {
    let parts = |of| {
        let mut map = IndexedMapOfShape::new();
        top_exp::map_shapes(s, of, &mut map);
        map
    };
    let (vertices, edges) = (parts(ShapeEnum::Vertex), parts(ShapeEnum::Edge));

    let mut uses = Uses::default();
    let mut solids: Vec<Vec<usize>> = Vec::new();
    for solid in Explorer::find(s, ShapeEnum::Solid) {
        work::tick();
        let shells: Vec<Shape> = (Children::of(&solid))
            .filter(|p| p.shape_type() == ShapeEnum::Shell)
            .collect();
        let outer = outer_shell(&Solid::try_from(solid)?)?.map(Shell::into_shape);
        let shells = with_first(shells, &outer.unwrap_or_default());
        let shells = shells.iter().map(|shell| uses.shell(shell));
        solids.push(shells.collect::<Answer<_>>()?);
    }
    for shell in Explorer::new(s, ShapeEnum::Shell, ShapeEnum::Solid) {
        work::tick();
        uses.shell(&shell)?;
    }
    let loose = Explorer::new(s, ShapeEnum::Face, ShapeEnum::Shell).map(|f| uses.face(f));
    let loose = loose.collect::<Answer<Vec<_>>>()?;

    let mut out = Record::default();
    out.number(VERSION);
    out.count(vertices.extent());
    for v in vertices.iter() {
        work::tick();
        let v = Vertex::try_from(v.clone())?;
        out.point(&tool::pnt(&v));
        out.number(tool::tolerance_vertex(&v));
    }
    out.count(edges.extent());
    for e in edges.iter() {
        work::tick();
        let e = Edge::try_from(e.oriented(Orientation::Forward))?;
        let (first, last) = top_exp::vertices(&e, false);
        if first.is_null() || last.is_null() {
            fail!(whole "E0511: an edge has no end vertices (an infinite edge)");
        }
        for v in [first, last] {
            out.count(vertices.find_index(&v) - 1);
        }
        out.number(tool::tolerance_edge(&e));
        if tool::degenerated(&e) {
            let (t0, t1) = tool::range(&e);
            out.put([t0, t1, 0.0]);
            continue;
        }
        let (Some(curve), t0, t1) = tool::curve_transformed(&e)? else {
            fail!(whole "E0511: an edge has no 3D curve");
        };
        out.put([t0, t1]);
        out.curve(&curve, t0, t1)?;
    }
    out.count(uses.faces.len());
    for f in &uses.faces {
        work::tick();
        if !bounds(f) {
            fail!(whole "E0511: an internal / external face (it bounds no material)");
        }
        let Some(surface) = tool::surface_transformed(f)? else {
            fail!(whole "E0511: a face has no surface (a mesh-only face)");
        };
        out.flag(is_reversed(f));
        out.number(tool::tolerance_face(f));
        let keeps = out.surface(&surface, f)?;
        let wires = Explorer::find(f, ShapeEnum::Wire).map(Wire::try_from);
        let wires = with_first(
            wires.collect::<std::result::Result<_, _>>()?,
            outer_wire(f)?.as_shape(),
        );
        out.count(wires.len());
        for wire in &wires {
            work::tick();
            let along = edges_along(wire, f)?;
            out.count(along.len());
            for e in &along {
                work::tick();
                if !bounds(e) {
                    fail!(whole "E0511: a face has an internal / external edge");
                }
                out.count(edges.find_index(e) - 1);
                out.flag(is_reversed(e));
                let on_surface = keeps.then(|| tool::curve_on_surface(e, f));
                match on_surface {
                    Some((Some(curve), first, last, _)) => {
                        out.put([1.0, first, last]);
                        out.curve2d(&curve)?;
                    }
                    _ => out.flag(false),
                }
            }
        }
    }
    out.count(uses.shells.len());
    for (closed, faces) in &uses.shells {
        work::tick();
        out.flag(*closed);
        out.count(faces.len());
        faces.iter().for_each(|&f| out.count(f));
    }
    out.count(solids.len());
    for shells in &solids {
        work::tick();
        out.count(shells.len());
        shells.iter().for_each(|&s| out.count(s));
    }
    out.count(loose.len());
    loose.iter().for_each(|&f| out.count(f));
    Ok(out.0)
}

/// A record that is being read.
struct Reader<'a> {
    data: &'a [f64],
    at: usize,
}

impl Reader<'_> {
    fn next(&mut self) -> Answer<f64> {
        let Some(&x) = self.data.get(self.at) else {
            fail!("the record ends early");
        };
        if !x.is_finite() {
            fail!("a non-finite number");
        }
        self.at += 1;
        Ok(x)
    }
    /// A place or a count below `bound`.
    fn index(&mut self, bound: usize) -> Answer<usize> {
        let x = self.next()?;
        if x < 0.0 || x.fract() != 0.0 || x >= bound as f64 {
            fail!("an index or count out of range");
        }
        Ok(x as usize)
    }
    /// A count that is not larger than what the rest of the record can hold.
    fn count(&mut self) -> Answer<usize> {
        self.index(self.data.len() - self.at + 1)
    }
    fn flag(&mut self) -> Answer<bool> {
        Ok(self.next()? != 0.0)
    }
    fn many<T>(&mut self, n: usize, mut one: impl FnMut(&mut Self) -> Answer<T>) -> Answer<Vec<T>> {
        (0..n).map(|_| one(self)).collect()
    }
    fn xyz(&mut self) -> Answer<XYZ> {
        Ok(XYZ::new(self.next()?, self.next()?, self.next()?))
    }
    fn xy(&mut self) -> Answer<XY> {
        Ok(XY::new(self.next()?, self.next()?))
    }
    fn point(&mut self) -> Answer<Pnt> {
        self.xyz().map(Pnt::from_xyz)
    }
    fn point2d(&mut self) -> Answer<Pnt2d> {
        let p = self.xy()?;
        Ok(Pnt2d::new(p.x(), p.y()))
    }
    fn dir(&mut self) -> Answer<Dir> {
        Ok(Dir::from_xyz(self.xyz()?)?)
    }
    fn dir2d(&mut self) -> Answer<Dir2d> {
        let d = self.xy()?;
        Ok(Dir2d::new(d.x(), d.y())?)
    }
    fn frame(&mut self) -> Answer<Ax3> {
        let (o, x, y, z) = (self.point()?, self.dir()?, self.dir()?, self.dir()?);
        let mut a = Ax3::new(o, z, x)?;
        if x.crossed(&y)?.dot(&z) < 0.0 {
            a.y_reverse();
        }
        Ok(a)
    }
    fn frame2(&mut self) -> Answer<Ax2> {
        Ok(self.frame()?.ax2()?)
    }
    fn knots(&mut self, n: usize) -> Answer<(Vec<f64>, Vec<i32>)> {
        let knots = self.many(n, Self::next)?;
        let mults = self.many(n, |r| Ok(r.index(1 << 20)? as i32))?;
        Ok((knots, mults))
    }

    fn curve(&mut self) -> Answer<Option<HCurve>> {
        let curve: Curve = match self.index(7)? {
            0 => return Ok(None),
            1 => occt_geom::Line::from_pnt_dir(self.point()?, self.dir()?).into(),
            2 => occt_geom::Circle::new(self.frame2()?, self.next()?)?.into(),
            3 => occt_geom::Ellipse::new(self.frame2()?, self.next()?, self.next()?)?.into(),
            5 => occt_geom::Hyperbola::new(self.frame2()?, self.next()?, self.next()?)?.into(),
            6 => occt_geom::Parabola::new(self.frame2()?, self.next()?)?.into(),
            _ => {
                let degree = self.index(64)? as i32;
                let (periodic, rational) = (self.flag()?, self.flag()?);
                let (n, k) = (self.count()?, self.count()?);
                if n < 2 || k < 2 {
                    fail!("a B-spline curve too small");
                }
                let poles = self.many(n, Self::point)?;
                let weights = self.many(if rational { n } else { 0 }, Self::next)?;
                let (knots, mults) = self.knots(k)?;
                use occt_geom::BSplineCurve as Spline;
                if rational {
                    Spline::new_rational(poles, weights, knots, mults, degree, periodic, true)?
                        .into()
                } else {
                    Spline::new(poles, knots, mults, degree, periodic)?.into()
                }
            }
        };
        Ok(Some(Arc::new(curve)))
    }

    fn curve2d(&mut self) -> Answer<HCurve2d> {
        let kind = self.index(7)?;
        let curve: Curve2d = match kind {
            1 => geom2d::Line2d::from_pnt_dir(self.point2d()?, self.dir2d()?).into(),
            2 | 3 | 5 | 6 => {
                let a = Ax22d::new(self.point2d()?, self.dir2d()?, self.dir2d()?);
                let size = self.next()?;
                match kind {
                    2 => geom2d::Circle2d::from_ax22d(a, size)?.into(),
                    6 => geom2d::Parabola2d::from_ax22d(a, size)?.into(),
                    3 => geom2d::Ellipse2d::from_ax22d(a, size, self.next()?)?.into(),
                    _ => geom2d::Hyperbola2d::from_ax22d(a, size, self.next()?)?.into(),
                }
            }
            4 => {
                let degree = self.index(64)? as i32;
                let (periodic, rational) = (self.flag()?, self.flag()?);
                let (n, k) = (self.count()?, self.count()?);
                if n < 2 || k < 2 {
                    fail!("a B-spline pcurve too small");
                }
                let poles = self.many(n, Self::point2d)?;
                let weights = self.many(if rational { n } else { 0 }, Self::next)?;
                let (knots, mults) = self.knots(k)?;
                use geom2d::BSplineCurve2d as Spline;
                if rational {
                    Spline::new_rational(poles, weights, knots, mults, degree, periodic)?.into()
                } else {
                    Spline::new(poles, knots, mults, degree, periodic)?.into()
                }
            }
            _ => fail!("unknown pcurve kind"),
        };
        Ok(Arc::new(curve))
    }

    fn surface(&mut self) -> Answer<HSurface> {
        let surface: Surface = match self.index(7)? {
            1 => occt_geom::Plane::new(self.frame()?).into(),
            2 => occt_geom::CylindricalSurface::new(self.frame()?, self.next()?)?.into(),
            3 => {
                let (a, radius, angle) = (self.frame()?, self.next()?, self.next()?);
                occt_geom::ConicalSurface::new(a, angle, radius)?.into()
            }
            4 => occt_geom::SphericalSurface::new(self.frame()?, self.next()?)?.into(),
            5 => occt_geom::ToroidalSurface::new(self.frame()?, self.next()?, self.next()?)?.into(),
            6 => {
                let (ud, vd) = (self.index(64)? as i32, self.index(64)? as i32);
                let (up, vp, rational) = (self.flag()?, self.flag()?, self.flag()?);
                let (nu, nv) = (self.count()?, self.count()?);
                let (nuk, nvk) = (self.count()?, self.count()?);
                let n = nu.saturating_mul(nv);
                if nu < 2 || nv < 2 || nuk < 2 || nvk < 2 || n > self.data.len() {
                    fail!("a B-spline surface of the wrong size");
                }
                let poles = self.many(n, Self::point)?;
                let weights = self.many(if rational { n } else { 0 }, Self::next)?;
                let ((uk, um), (vk, vm)) = (self.knots(nuk)?, self.knots(nvk)?);
                use occt_geom::BSplineSurface as Spline;
                if rational {
                    Spline::new_rational(&poles, &weights, nv, &uk, &vk, &um, &vm, ud, vd, up, vp)?
                        .into()
                } else {
                    Spline::new(&poles, nv, &uk, &vk, &um, &vm, ud, vd, up, vp)?.into()
                }
            }
            _ => fail!("unknown surface kind"),
        };
        Ok(Arc::new(surface))
    }

    /// An edge between two of `vertices`, and its tolerance.
    fn edge(&mut self, vertices: &[Vertex]) -> Answer<(Edge, f64)> {
        let ends = [self.index(vertices.len())?, self.index(vertices.len())?];
        let (tol, t0, t1) = (self.next()?, self.next()?, self.next()?);
        let curve = self.curve()?;
        let degenerated = curve.is_none();
        let edge = match curve {
            Some(curve) => Builder.make_edge(Some(curve), tol),
            None => {
                let edge = Builder.make_edge_empty();
                Builder.degenerated(&edge, true)?;
                edge
            }
        };
        for (end, side) in ends
            .iter()
            .zip([Orientation::Forward, Orientation::Reversed])
        {
            Builder.add(&edge, &vertices[*end].oriented(side))?;
        }
        if !degenerated {
            Builder.range(&edge, t0, t1, false)?;
        }
        Ok((edge, tol))
    }

    fn face(&mut self, edges: &[(Edge, f64)]) -> Answer<Shape> {
        let (reversed, tol) = (self.flag()?, self.next()?);
        let face = Builder.make_face(Some(self.surface()?), tol);
        /// The uses of one edge by the face: how many, and by the way in which it runs, its curve and range.
        #[derive(Default)]
        struct Use {
            times: usize,
            curves: [Option<(HCurve2d, f64, f64)>; 2],
        }
        let mut uses: BTreeMap<usize, Use> = BTreeMap::new();
        for _ in 0..self.count()? {
            work::tick();
            let wire: Shape = Builder.make_wire().into();
            for _ in 0..self.count()? {
                work::tick();
                let e = self.index(edges.len())?;
                let turned = self.flag()? != reversed;
                let side = if turned {
                    Orientation::Reversed
                } else {
                    Orientation::Forward
                };
                Builder.add(&wire, &edges[e].0.oriented(side))?;
                let used = uses.entry(e).or_default();
                used.times += 1;
                if self.flag()? {
                    let (first, last) = (self.next()?, self.next()?);
                    used.curves[usize::from(turned)] = Some((self.curve2d()?, first, last));
                }
            }
            wire.set_closed(tool::is_closed(&wire));
            Builder.add(&face, &wire)?;
        }
        for (&e, used) in &uses {
            work::tick();
            let (edge, tol) = &edges[e];
            let [forward, back] = &used.curves;
            let Some((_, first, last)) = forward.as_ref().or(back.as_ref()) else {
                // The surface has other parameters than the one it was: the edge is projected onto it.
                let seam = used.times >= 2;
                ShapeFixEdge::new().fix_add_pcurve_face(
                    edge,
                    &face,
                    seam,
                    precision::confusion(),
                )?;
                same_parameter_edge(edge, precision::confusion())?;
                continue;
            };
            let curve = |c: &Option<(HCurve2d, f64, f64)>| c.as_ref().map(|c| Arc::clone(&c.0));
            match (curve(forward), curve(back)) {
                (Some(one), Some(other)) => {
                    Builder.update_edge_pcurves_face(edge, Some(one), Some(other), &face, *tol)?
                }
                (one, other) => {
                    Builder.update_edge_pcurve_face(edge, one.or(other), &face, *tol)?
                }
            }
            Builder.range_face(edge, &face, *first, *last)?;
        }
        let side = if reversed {
            Orientation::Reversed
        } else {
            Orientation::Forward
        };
        Ok(face.oriented(side).into())
    }

    /// As many of `parts` as the record says.
    fn some_of(&mut self, parts: &[Shape]) -> Answer<Vec<Shape>> {
        let n = self.count()?;
        self.many(n, |r| Ok(parts[r.index(parts.len())?].clone()))
    }
}

/// The shape of a record.
pub(crate) fn rebuild(data: &[f64]) -> Answer<Shape> {
    let mut r = Reader { data, at: 0 };
    if r.next()? != VERSION {
        fail!("unknown record version");
    }
    let n = r.count()?;
    let vertices = r.many(n, |r| Ok(Builder.make_vertex(&r.point()?, r.next()?)))?;
    let n = r.count()?;
    let edges = r.many(n, |r| r.edge(&vertices))?;
    let n = r.count()?;
    let faces = r.many(n, |r| r.face(&edges))?;
    let n = r.count()?;
    let shells = r.many(n, |r| {
        let closed = r.flag()?;
        let shell: Shape = Builder.make_shell().into();
        for face in r.some_of(&faces)? {
            work::tick();
            Builder.add(&shell, &face)?;
        }
        shell.set_closed(closed);
        Ok(shell)
    })?;
    let mut free = vec![true; shells.len()];
    let n = r.count()?;
    let solids = r.many(n, |r| {
        let solid: Shape = Builder.make_solid().into();
        for _ in 0..r.count()? {
            work::tick();
            let k = r.index(shells.len())?;
            free[k] = false;
            Builder.add(&solid, &shells[k])?;
        }
        Ok(solid)
    })?;
    let loose = r.some_of(&faces)?;
    if r.at != data.len() {
        fail!("trailing data after the record");
    }
    let shells = shells.into_iter().zip(free).filter(|(_, free)| *free);
    let mut parts: Vec<Shape> = solids
        .into_iter()
        .chain(shells.map(|s| s.0))
        .chain(loose)
        .collect();
    if parts.len() == 1 && parts[0].shape_type() == ShapeEnum::Solid {
        return Ok(parts.remove(0));
    }
    let all: Shape = Builder.make_compound().into();
    for part in &parts {
        work::tick();
        Builder.add(&all, part)?;
    }
    Ok(all)
}

impl OcctCtx {
    /// The faces, edges and curves of `h` as numbers. (`brep.rs` of `datum-occt` reads them.)
    /// `E0511` for a kind of surface or curve that has no description.
    pub fn describe_brep(&mut self, h: usize) -> Result<Vec<f64>> {
        called("describe_brep", || describe(self.shape(h)?))
    }

    /// Pushes the shape of such a description.
    pub fn brep_rebuild(&mut self, data: &[f64]) -> Result<usize> {
        called("brep_rebuild", || {
            let shape = rebuild(data)?;
            self.push(shape, FaceHist::Unknown)
        })
    }
}
