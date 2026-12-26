// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepSweep_Rotation, BRepSweep_Revol and BRepPrimAPI_MakeRevol: a shape turned about an axis, all the way round or
//! by an angle.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, CurveAdaptor, SurfaceOfRevolutionAdaptor};
use occt_brepbuilder::brep_lib::update_inner_tolerances;
use occt_brepbuilder2::reshape::ReShape;
use occt_extrema2::ext_cc::ExtCC;
use occt_geom::geom2d::{Circle2d, Curve2d, GeomCurve2d, HCurve2d, Line2d};
use occt_geom::{
    Circle, ConicalSurface, Curve, CurveType, CylindricalSurface, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, Line, Plane,
    SphericalSurface, Surface, SurfaceOfRevolution, SurfaceType, ToroidalSurface, TrimmedCurve,
};
use occt_gp::{elclib, elslib, precision, Ax1, Ax2, Ax22d, Circ2d, Dir, Dir2d, Lin, Pnt, Pnt2d, Trsf, Vec3};
use occt_sewing::Quilt;
use occt_topo::brep::tool;
use occt_topo::top_exp::vertices;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{Builder, Edge, Explorer, Face, IndexedDataMapOfShape, Location, Orientation, Shape, ShapeEnum};

use crate::error::{Error, Result};
use crate::sweep::{as_edge, as_face, as_vertex, build_curves_3d, curve_on_face, is_really_closed, NumShape, Sweep, SweepCore, SweepKind};

const P_CONFUSION: f64 = precision::p_confusion();

/// BRepSweep_Rotation's own data.
#[derive(Clone, Copy, Debug)]
pub struct Rotation {
    pub axis: Ax1,
    pub angle: f64,
}

/// ComputeTolerance: how far the edge lies from its curve on the face, with some room.
fn compute_tolerance(e: &Edge, f: &Face, c: &HCurve2d) -> Result<f64> {
    if tool::degenerated(e) {
        return Ok(tool::tolerance_edge(e));
    }
    let s = tool::surface_transformed(f)?.ok_or(Error::Construction("BRepSweep_Rotation: face without a surface"))?;
    let (c3d, first, last) = tool::curve_transformed(e)?;
    let c3d = c3d.ok_or(Error::Construction("BRepSweep_Rotation: edge without a 3D curve"))?;
    const NN: i32 = 23;
    let step = 1. / f64::from(NN);
    let mut d2: f64 = 0.;
    for i in 0..=NN {
        let t = step * f64::from(i);
        let u = first * (1. - t) + last * t;
        let uv = c.d0(u)?;
        let p = s.d0(uv.x(), uv.y())?;
        if [p.x(), p.y(), p.z()].into_iter().any(precision::is_infinite) {
            d2 = precision::infinite();
            break;
        }
        d2 = d2.max(c3d.d0(u)?.square_distance(&p));
    }
    Ok((1.5 * d2.sqrt()).max(1.0e-7))
}

fn is_plane(f: &Face) -> bool {
    matches!(tool::surface(f).0.as_deref(), Some(Surface::Plane(_)))
}

/// SetThePCurve: on a face that is no plane an edge that has a curve already lies on the seam.
fn set_the_pcurve(e: &Edge, f: &Face, o: Orientation, c: HCurve2d) -> Result<()> {
    let old = if is_plane(f) { None } else { tool::curve_on_surface(e, f).0 };
    let tol = compute_tolerance(e, f, &c)?;
    match old {
        None => Builder.update_edge_pcurve_face(e, Some(c), f, tol)?,
        Some(old) if o == Orientation::Reversed => Builder.update_edge_pcurves_face(e, Some(old), Some(c), f, tol)?,
        Some(old) => Builder.update_edge_pcurves_face(e, Some(c), Some(old), f, tol)?,
    }
    Ok(())
}

fn line_2d(p: Pnt2d, d: Dir2d) -> HCurve2d {
    Arc::new(Curve2d::Line(Line2d::from_pnt_dir(p, d)))
}

fn adaptor_of(f: &Shape) -> Result<GeomAdaptorSurface> {
    let s = tool::surface(&as_face(f)).0.ok_or(Error::Construction("BRepSweep_Rotation: face without a surface"))?;
    Ok(GeomAdaptorSurface::new(&s)?)
}

impl Rotation {
    fn is_full_turn(&self) -> bool {
        (self.angle - 2. * PI).abs() <= precision::angular()
    }

    /// The new shape is also the one at the end of the turn when it lies on the axis.
    fn share_invariant(&self, c: &mut SweepCore, gen: &Shape, dir_v: &NumShape, new: &Shape) -> Result<()> {
        if dir_v.index == 1 && c.dir_tool.nb_shapes() == 3 && self.is_invariant(c, gen) {
            let i = c.gen_index(gen)?;
            c.set_built(i, 3);
            c.set_shape(i, 3, new.clone());
        }
        Ok(())
    }

    fn check_edge_is_invariant(&self, c: &SweepCore, e: &Edge) -> Result<bool> {
        let bc = BRepAdaptorCurve::new(e)?;
        let kind = bc.get_type();
        if !matches!(kind, CurveType::Line | CurveType::BSplineCurve | CurveType::BezierCurve) {
            return Ok(false);
        }
        let (v1, v2) = vertices(e, false);
        if !(self.is_invariant(c, &v1) && self.is_invariant(c, &v2)) {
            return Ok(false);
        }
        let tol = tool::tolerance_vertex(&v1).max(tool::tolerance_vertex(&v2));
        let axis = Lin::new(self.axis);
        let on_axis = |poles: &[Pnt]| poles.iter().all(|p| axis.distance(p) <= tol);
        Ok(match kind {
            CurveType::Line => true,
            CurveType::BSplineCurve => on_axis(bc.bspline()?.poles()),
            _ => on_axis(bc.bezier()?.poles()),
        })
    }
}

impl SweepKind for Rotation {
    fn make_empty_vertex(&self, c: &mut SweepCore, gen_v: &Shape, dir_v: &NumShape) -> Result<Shape> {
        let v = as_vertex(gen_v);
        let mut p = tool::pnt(&v);
        if dir_v.index == 2 {
            p.transform(c.location.transformation());
        }
        let new = Builder.make_vertex(&p, tool::tolerance_vertex(&v)).into_shape();
        self.share_invariant(c, gen_v, dir_v, &new)?;
        Ok(new)
    }

    fn make_empty_directing_edge(&self, _c: &mut SweepCore, gen_v: &Shape, _dir_e: &NumShape) -> Result<Shape> {
        let v = as_vertex(gen_v);
        let (p, tol) = (tool::pnt(&v), tool::tolerance_vertex(&v));
        let z = *self.axis.direction();
        let along = Vec3::from_dir(&z);
        let mut o = *self.axis.location();
        o.translate(&(along.dot(&Vec3::from_points(&o, &p)) * along));
        if o.is_equal(&p, precision::confusion()) {
            let c = Circle::new(Ax2::from_pnt_dir(o, z), 0.)?;
            let e = Builder.make_edge(Some(Arc::new(Curve::Circle(c))), tol);
            Builder.degenerated(&e, true)?;
            return Ok(e.into_shape());
        }
        let c = Circle::new(Ax2::new(o, z, Dir::from_vec(Vec3::from_points(&o, &p))?)?, o.distance(&p))?;
        Ok(Builder.make_edge(Some(Arc::new(Curve::Circle(c))), tol).into_shape())
    }

    fn make_empty_generating_edge(&self, c: &mut SweepCore, gen_e: &Shape, dir_v: &NumShape) -> Result<Shape> {
        let e = as_edge(gen_e);
        let tol = tool::tolerance_edge(&e);
        let new = if tool::degenerated(&e) {
            let new = Builder.make_edge_empty();
            Builder.update_edge_tol(&new, tol)?;
            Builder.degenerated(&new, true)?;
            new
        } else {
            let (curve, l, _, _) = tool::curve(&e);
            let mut curve = curve.ok_or(Error::Construction("BRepSweep_Rotation: edge without a 3D curve"))?.transformed(l.transformation())?;
            if dir_v.index == 2 {
                curve = curve.transformed(c.location.transformation())?;
            }
            Builder.make_edge(Some(Arc::new(curve)), tol)
        }
        .into_shape();
        self.share_invariant(c, gen_e, dir_v, &new)?;
        Ok(new)
    }

    fn set_parameters(&self, _c: &SweepCore, new_f: &Shape, new_v: &Shape, gen_f: &Shape, gen_v: &Shape, _dir_v: &NumShape) -> Result<()> {
        let p = tool::parameters(&as_vertex(gen_v), &as_face(gen_f))?;
        Ok(Builder.update_vertex_on_face(&as_vertex(new_v), p.x(), p.y(), &as_face(new_f), P_CONFUSION)?)
    }

    fn set_directing_parameter(&self, _c: &SweepCore, new_e: &Shape, new_v: &Shape, _gen_v: &Shape, _dir_e: &NumShape, dir_v: &NumShape) -> Result<()> {
        let (param, o) = if dir_v.index == 2 { (self.angle, Orientation::Reversed) } else { (0., Orientation::Forward) };
        Ok(Builder.update_vertex_on_edge(&as_vertex(new_v).oriented(o), param, &as_edge(new_e), P_CONFUSION)?)
    }

    fn set_generating_parameter(&self, _c: &SweepCore, new_e: &Shape, new_v: &Shape, gen_e: &Shape, gen_v: &Shape, _dir_v: &NumShape) -> Result<()> {
        let param = tool::parameter(&as_vertex(gen_v), &as_edge(gen_e))?;
        Ok(Builder.update_vertex_on_edge(&as_vertex(new_v).oriented(gen_v.orientation()), param, &as_edge(new_e), P_CONFUSION)?)
    }

    fn make_empty_face(&self, c: &mut SweepCore, gen_s: &Shape, dir_s: &NumShape) -> Result<Shape> {
        if gen_s.shape_type() != ShapeEnum::Edge {
            let f = as_face(gen_s);
            let (s, l) = tool::surface(&f);
            let mut s = s.ok_or(Error::Construction("BRepSweep_Rotation: face without a surface"))?.transformed(l.transformation())?;
            if dir_s.index == 2 {
                s = s.transformed(c.location.transformation())?;
            }
            return Ok(Builder.make_face(Some(Arc::new(s)), tool::tolerance_face(&f)).into_shape());
        }
        let e = as_edge(gen_s);
        let (curve, l, first, last) = tool::curve(&e);
        let curve = trimmed(curve.ok_or(Error::Construction("BRepSweep_Rotation: edge without a 3D curve"))?, first, last, &l)?;
        let meridian = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(&curve, first, last)?);
        let on = SurfaceOfRevolutionAdaptor::new(meridian, &self.axis)?;
        let s = match on.get_type()? {
            SurfaceType::Plane => Surface::Plane(Plane::from_pln(&on.plane()?)),
            SurfaceType::Cylinder => Surface::Cylinder(CylindricalSurface::from_cylinder(&on.cylinder()?)),
            SurfaceType::Sphere => Surface::Sphere(SphericalSurface::from_sphere(&on.sphere()?)),
            SurfaceType::Cone => Surface::Cone(ConicalSurface::from_cone(&on.cone()?)),
            SurfaceType::Torus => Surface::Torus(ToroidalSurface::from_torus(&on.torus()?)),
            _ => Surface::Revolution(SurfaceOfRevolution::new(curve, &self.axis)),
        };
        Ok(Builder.make_face(Some(Arc::new(s)), tool::tolerance_edge(&e)).into_shape())
    }

    fn set_pcurve(&self, _c: &SweepCore, new_f: &Shape, new_e: &Shape, gen_f: &Shape, gen_e: &Shape, _dir_v: &NumShape, o: Orientation) -> Result<()> {
        let c = curve_on_face(&as_edge(gen_e), &as_face(gen_f));
        set_the_pcurve(&as_edge(new_e), &as_face(new_f), o, c.ok_or(Error::Construction("BRepSweep_Rotation: edge without a curve on the face"))?)
    }

    fn set_generating_pcurve(
        &self,
        _c: &SweepCore,
        new_f: &Shape,
        new_e: &Shape,
        _gen_e: &Shape,
        _dir_e: &NumShape,
        dir_v: &NumShape,
        o: Orientation,
    ) -> Result<()> {
        let s = adaptor_of(new_f)?;
        let e = as_edge(new_e);
        let line = match s.get_type() {
            SurfaceType::Plane => {
                let pos = *s.plane()?.position();
                let (c, l, _, _) = tool::curve(&e);
                let line = match c.as_deref() {
                    Some(Curve::Line(line)) => line.lin(),
                    Some(Curve::Trimmed(t)) => match &**t.basis_curve() {
                        Curve::Line(line) => line.lin(),
                        _ => return Err(Error::Construction("BRepSweep_Rotation::SetGeneratingPCurve")),
                    },
                    _ => return Err(Error::Construction("BRepSweep_Rotation::SetGeneratingPCurve: not a line")),
                };
                let line = line.transformed(l.transformation());
                let (u, v) = elslib::plane_parameters(&pos, line.location());
                let d = line.direction();
                line_2d(Pnt2d::new(u, v), Dir2d::new(d.dot(pos.x_direction()), d.dot(pos.y_direction()))?)
            }
            SurfaceType::Torus => {
                let t = s.torus()?;
                let c = BRepAdaptorCurve::new(&e)?;
                let first = c.first_parameter();
                let p = c.d0(first)?;
                let (mut u, mut v) = if p.distance(t.location()) < precision::confusion() {
                    (0., PI)
                } else {
                    elslib::torus_parameters(t.position(), t.major_radius(), t.minor_radius(), &p)
                };
                v = elclib::in_period(v, 0., 2. * PI);
                if 2. * PI - v <= P_CONFUSION {
                    v -= 2. * PI;
                }
                if dir_v.index == 2 {
                    u = elclib::adjust_periodic(-PI, PI, P_CONFUSION, u - self.angle, u).1;
                } else {
                    u = elclib::adjust_periodic(-PI, PI, P_CONFUSION, u, u + self.angle).0;
                }
                line_2d(Pnt2d::new(u, v - first), Dir2d::DY)
            }
            SurfaceType::Sphere => {
                let sphere = s.sphere()?;
                let c = BRepAdaptorCurve::new(&e)?;
                let first = c.first_parameter();
                let (_, v) = elslib::sphere_parameters(sphere.position(), sphere.radius(), &c.d0(first)?);
                line_2d(Pnt2d::new(if dir_v.index == 2 { self.angle } else { 0. }, v - first), Dir2d::DY)
            }
            _ => line_2d(Pnt2d::new(if dir_v.index == 2 { self.angle } else { 0. }, 0.), Dir2d::DY),
        };
        set_the_pcurve(&e, &as_face(new_f), o, line)
    }

    fn set_directing_pcurve(
        &self,
        _c: &SweepCore,
        new_f: &Shape,
        new_e: &Shape,
        gen_e: &Shape,
        gen_v: &Shape,
        _dir_e: &NumShape,
        o: Orientation,
    ) -> Result<()> {
        let s = adaptor_of(new_f)?;
        let v = as_vertex(gen_v);
        let par = tool::parameter(&v, &as_edge(gen_e))?;
        let p = tool::pnt(&v);
        let iso = |v: f64| line_2d(Pnt2d::new(0., v), Dir2d::DX);
        let c = match s.get_type() {
            SurfaceType::Plane => {
                let pos = *s.plane()?.position();
                let r = pos.location().distance(&p);
                let (u, v) = elslib::plane_parameters(&pos, &p);
                let axes = Ax22d::new(Pnt2d::new(0., 0.), Dir2d::new(u, v)?, Dir2d::DY);
                Arc::new(Curve2d::Circle(Circle2d::from_circ2d(&Circ2d::from_ax22d(&axes, r)?)))
            }
            SurfaceType::Cone => {
                let cone = s.cone()?;
                iso(elslib::cone_parameters(cone.position(), cone.ref_radius(), cone.semi_angle(), &p).1)
            }
            SurfaceType::Sphere => {
                let sphere = s.sphere()?;
                iso(elslib::sphere_parameters(sphere.position(), sphere.radius(), &p).1)
            }
            SurfaceType::Torus => {
                let t = s.torus()?;
                let c = BRepAdaptorCurve::new(&as_edge(gen_e))?;
                // The centre of the torus lies on it when the meridian passes through the axis there.
                let at = |p: Pnt| {
                    if p.distance(t.location()) < precision::confusion() {
                        (0., PI)
                    } else {
                        elslib::torus_parameters(t.position(), t.major_radius(), t.minor_radius(), &p)
                    }
                };
                let (u1, v1) = at(c.d0(c.first_parameter())?);
                let (_, v2) = at(c.d0(c.last_parameter())?);
                let (v1, v2) = elclib::adjust_periodic(0., 2. * PI, P_CONFUSION, v1, v2);
                let (u1, _) = elclib::adjust_periodic(-PI, PI, P_CONFUSION, u1, u1 + self.angle);
                line_2d(Pnt2d::new(u1, if gen_v.orientation() == Orientation::Forward { v1 } else { v2 }), Dir2d::DX)
            }
            _ => iso(par),
        };
        set_the_pcurve(&as_edge(new_e), &as_face(new_f), o, c)
    }

    /// DirectSolid: compares the normal of the face with the way it turns.
    fn direct_solid(&self, _c: &SweepCore, gen_s: &Shape, _dir_s: &NumShape) -> Result<Orientation> {
        let s = BRepAdaptorSurface::new(&as_face(gen_s), true)?;
        let ([u1, u2], [v1, v2]) = ([s.first_u_parameter(), s.last_u_parameter()], [s.first_v_parameter(), s.last_v_parameter()]);
        let axis = Vec3::from_dir(self.axis.direction());
        let mut d = s.d1(0.5 * (u1 + u2), 0.5 * (v1 + v2))?;
        let mut v = Vec3::from_points(self.axis.location(), &d.p).crossed(&axis);
        if v.square_magnitude() < precision::square_confusion() {
            // The middle of the face lies on the axis: another point is taken.
            const T: f64 = 0.43213918;
            d = s.d1(u1 * (1. - T) + u2 * T, v1 * (1. - T) + v2 * T)?;
            v = Vec3::from_points(self.axis.location(), &d.p).crossed(&axis);
        }
        Ok(if v.dot_cross(&d.d1u, &d.d1v) > 0. { Orientation::Forward } else { Orientation::Reversed })
    }

    fn ggd_shape_is_to_add(&self, c: &SweepCore, new_s: &Shape, new_sub: &Shape, gen_s: &Shape, sub_gen_s: &Shape, dir_s: &NumShape) -> Result<bool> {
        // The point where a disk touches the axis is no edge of it.
        if is_directed_edge(new_s, new_sub, gen_s, sub_gen_s, dir_s) && is_plane_like(new_s)? {
            return Ok(!self.is_invariant(c, sub_gen_s));
        }
        Ok(true)
    }

    fn gdd_shape_is_to_add(&self, _c: &SweepCore, new_s: &Shape, new_sub: &Shape, gen_s: &Shape, dir_s: &NumShape, sub_dir_s: &NumShape) -> Result<bool> {
        if dir_s.typ != ShapeEnum::Edge || sub_dir_s.typ != ShapeEnum::Vertex {
            return Ok(true);
        }
        let of = [new_s.shape_type(), new_sub.shape_type(), gen_s.shape_type()];
        let ends =
            of == [ShapeEnum::Solid, ShapeEnum::Face, ShapeEnum::Face] || (of == [ShapeEnum::Face, ShapeEnum::Edge, ShapeEnum::Edge] && is_plane_like(new_s)?);
        Ok(!ends || !self.is_full_turn())
    }

    fn separated_wires(&self, _c: &SweepCore, new_s: &Shape, new_sub: &Shape, gen_s: &Shape, sub_gen_s: &Shape, dir_s: &NumShape) -> Result<bool> {
        Ok(is_directed_edge(new_s, new_sub, gen_s, sub_gen_s, dir_s) && is_plane_like(new_s)? && self.is_full_turn())
    }

    fn split_shell(&self, new_shell: &Shape) -> Result<Shape> {
        let mut quilt = Quilt::new();
        quilt.add(new_shell)?;
        Ok(quilt.shells()?)
    }

    fn has_shape(&self, c: &SweepCore, gen_s: &Shape, dir_s: &NumShape) -> bool {
        if dir_s.typ != ShapeEnum::Edge || gen_s.shape_type() != ShapeEnum::Edge {
            return true;
        }
        let e = as_edge(gen_s);
        !tool::degenerated(&e)
            && tool::curve(&e).0.is_some()
            && !self.is_invariant(c, gen_s)
            && !Explorer::find(&c.gen_shape, ShapeEnum::Face).any(|f| is_really_closed(&e, &as_face(&f)))
    }

    fn is_invariant(&self, c: &SweepCore, gen_s: &Shape) -> bool {
        match gen_s.shape_type() {
            ShapeEnum::Edge => self.check_edge_is_invariant(c, &as_edge(gen_s)).unwrap_or(false),
            ShapeEnum::Vertex => {
                let v = as_vertex(gen_s);
                Lin::new(self.axis).distance(&tool::pnt(&v)) <= tool::tolerance_vertex(&v)
            }
            _ => false,
        }
    }
}

/// The edge that a vertex of the meridian makes on the face of an edge.
fn is_directed_edge(new_s: &Shape, new_sub: &Shape, gen_s: &Shape, sub_gen_s: &Shape, dir_s: &NumShape) -> bool {
    new_s.shape_type() == ShapeEnum::Face
        && new_sub.shape_type() == ShapeEnum::Edge
        && gen_s.shape_type() == ShapeEnum::Edge
        && sub_gen_s.shape_type() == ShapeEnum::Vertex
        && dir_s.typ == ShapeEnum::Edge
}

fn is_plane_like(f: &Shape) -> Result<bool> {
    Ok(adaptor_of(f)?.get_type() == SurfaceType::Plane)
}

/// The part of a curve between two parameters, where the edge lies.
fn trimmed(c: HCurve, first: f64, last: f64, l: &Location) -> Result<HCurve> {
    Ok(Arc::new(Curve::Trimmed(TrimmedCurve::with_defaults(c, first, last)?).transformed(l.transformation())?))
}

/// BRepSweep_Revol
pub struct Revol {
    pub sweep: Sweep<Rotation>,
}

impl Revol {
    /// BRepSweep_Revol(S, A, D, C): a negative angle turns the other way.
    pub fn new(s: &Shape, axis: &Ax1, angle: f64, copy: bool) -> Result<Revol> {
        if !angle.is_finite() {
            return Err(Error::Construction("BRepSweep_Revol::Constructor"));
        }
        let axis = if angle < 0. { axis.reversed() } else { *axis };
        let mut d = angle.abs();
        // OCCT takes off one turn after the other.
        if d > 1.0e6 {
            return Err(Error::Construction("BRepSweep_Revol::Constructor: too many turns"));
        }
        while d > 2. * PI + precision::angular() {
            occt_parallel::tick();
            d -= 2. * PI;
        }
        if d <= precision::angular() {
            return Err(Error::Construction("BRepSweep_Revol::Constructor"));
        }
        let closed = (d - 2. * PI).abs() <= precision::angular();
        let mut t = Trsf::new();
        t.set_rotation(&axis, d);
        let n = NumShape::new(2, ShapeEnum::Edge, closed, false, false);
        Ok(Revol { sweep: Sweep::new(&s.oriented(Orientation::Forward), n, Location::new(&t), copy, Rotation { axis, angle: d })? })
    }

    pub fn shape(&mut self) -> Result<Shape> {
        self.sweep.shape()
    }
}

/// IsIntersect: whether the axis cuts the curve between its ends.
fn is_intersect(c: &GeomAdaptorCurve, axis: &Ax1) -> Result<bool> {
    let line = Lin::new(*axis);
    if c.get_type() == CurveType::Circle {
        let circle = c.circle()?;
        let r = circle.radius() - precision::confusion();
        if line.square_distance(circle.location()) > r * r {
            return Ok(false);
        }
    }
    let line = GeomAdaptorCurve::new(&(Arc::new(Curve::Line(Line::from_lin(&line))) as HCurve))?;
    let tol = c.resolution(precision::confusion());
    let (first, last) = (c.first_parameter() + tol, c.last_parameter() - tol);
    let ext = ExtCC::new(c, &line, 1.0e-10, 1.0e-10)?;
    if !ext.is_done() {
        return Ok(false);
    }
    for i in 1..=ext.nb_ext()? {
        if ext.square_distance(i)? > precision::square_confusion() {
            continue;
        }
        let u = ext.points(i)?.0.parameter();
        if first < u && u < last {
            return Ok(true);
        }
    }
    Ok(false)
}

/// BRepPrimAPI_MakeRevol::CheckValidity: no edge may cross the axis; one that lies on it may.
fn check_validity(s: &Shape, axis: &Ax1) -> Result<bool> {
    for e in Explorer::find(s, ShapeEnum::Edge) {
        let e = as_edge(&e);
        if tool::degenerated(&e) {
            continue;
        }
        let (c, l, first, last) = tool::curve(&e);
        let c = trimmed(c.ok_or(Error::Construction("BRepPrimAPI_MakeRevol: edge without a 3D curve"))?, first, last, &l)?;
        let c = GeomAdaptorCurve::with_bounds(&c, first, last)?;
        let line = Lin::new(*axis);
        let mut on_axis = true;
        // As in OCCT the points are tried with 1, 1/2, 1/3 and so on of the length.
        for ratio in 1..99 {
            if line.distance(&c.d0(first + (last - first) / f64::from(ratio))?) >= precision::confusion() {
                on_axis = false;
                break;
            }
        }
        if !on_axis && is_intersect(&c, axis)? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// BRepPrimAPI_MakeRevol
pub struct MakeRevol {
    pub revol: Revol,
    pub shape: Shape,
    degenerated: Vec<Shape>,
    /// BRepTools_History of the edges and faces that Build replaces.
    modified: IndexedDataMapOfShape<Vec<Shape>>,
}

impl MakeRevol {
    /// BRepPrimAPI_MakeRevol(S, A, D, Copy). An axis that cuts the shape is NotDone.
    pub fn new(base: &Shape, axis: &Ax1, angle: f64, copy: bool) -> Result<Self> {
        if base.is_null() {
            return Err(Error::NoSuchObject("BRepPrimAPI_MakeRevol: null base shape"));
        }
        build_curves_3d(base)?;
        let mut revol = Revol::new(base, axis, angle, copy)?;
        if !check_validity(base, axis)? {
            return Err(Error::NotDone("BRepPrimAPI_MakeRevol: the axis cuts the shape"));
        }
        let shape = revol.shape()?;
        update_inner_tolerances(&shape)?;
        let mut mk = MakeRevol { revol, shape, degenerated: Vec::new(), modified: IndexedDataMapOfShape::new() };
        mk.separate_degenerated()?;
        Ok(mk)
    }

    /// BRepPrimAPI_MakeRevol(S, A, Copy): all the way round.
    pub fn full(base: &Shape, axis: &Ax1, copy: bool) -> Result<Self> {
        Self::new(base, axis, 2. * PI, copy)
    }

    /// The second part of Build: a degenerated edge that several faces share gets a copy for each of them.
    fn separate_degenerated(&mut self) -> Result<()> {
        let is_degenerated = |e: &Shape| tool::degenerated(&as_edge(e));
        let mut copies: IndexedDataMapOfShape<Vec<Shape>> = IndexedDataMapOfShape::new();
        for e in Explorer::find(&self.shape, ShapeEnum::Edge).filter(is_degenerated) {
            match copies.change_seek(&e) {
                None => {
                    copies.add(&e, vec![e.clone()]);
                    self.degenerated.push(e);
                }
                Some(list) => {
                    let mut copy = e.empty_copied();
                    copy.set_orientation(Orientation::Forward);
                    let mut it = TIterator::new(&e.oriented(Orientation::Forward), false, true);
                    while it.more() {
                        occt_parallel::tick();
                        Builder.add(&copy, it.value())?;
                        it.next();
                    }
                    copy.set_orientation(e.orientation());
                    list.push(copy.clone());
                    self.degenerated.push(copy);
                }
            }
        }
        if self.degenerated.is_empty() {
            return Ok(());
        }
        let mut of_face: IndexedDataMapOfShape<Vec<Shape>> = IndexedDataMapOfShape::new();
        for f in Explorer::find(&self.shape, ShapeEnum::Face) {
            for e in Explorer::find(&f, ShapeEnum::Edge).filter(is_degenerated) {
                match of_face.change_seek(&f) {
                    Some(l) => l.push(e),
                    None => {
                        of_face.add(&f, vec![e]);
                    }
                }
            }
        }
        let before = self.shape.clone();
        for (f, edges) in of_face.iter() {
            let mut subs = ReShape::new();
            let mut replaced = Vec::new();
            for e in edges {
                let Some(list) = copies.change_seek(e) else { continue };
                // The first face keeps the edge; every other one takes a copy that runs the same way.
                let Some(i) = list.iter().position(|c| c.is_equal(e) || c.orientation() == e.orientation()) else { continue };
                let copy = list.remove(i);
                if !copy.is_equal(e) {
                    subs.replace(e, &copy);
                    // BRepTools_ReShape tells the replacement of the edge that runs forward.
                    replaced.push((e.clone(), copy.oriented(Orientation::Forward)));
                }
            }
            if replaced.is_empty() {
                continue;
            }
            let new = subs.apply(f, ShapeEnum::Shape)?;
            let mut shapes = ReShape::new();
            shapes.replace(f, &new);
            for (old, copy) in replaced {
                match self.modified.change_seek(&old) {
                    Some(l) => l.push(copy),
                    None => {
                        self.modified.add(&old, vec![copy]);
                    }
                }
            }
            self.modified.add(f, vec![new]);
            self.shape = shapes.apply(&self.shape, ShapeEnum::Shape)?;
        }
        // The solids are other ones now.
        for (old, new) in Explorer::find(&before, ShapeEnum::Solid).zip(Explorer::find(&self.shape, ShapeEnum::Solid)) {
            if !old.is_same(&new) {
                self.modified.add(&old, vec![new]);
            }
        }
        Ok(())
    }

    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    /// FirstShape(): the shape at the start of the turn.
    pub fn first_shape(&mut self) -> Result<Shape> {
        let gen = self.revol.sweep.core.gen_shape.clone();
        self.revol.sweep.first_shape(&gen)
    }

    /// LastShape(): the shape at the end of the turn.
    pub fn last_shape(&mut self) -> Result<Shape> {
        let gen = self.revol.sweep.core.gen_shape.clone();
        self.revol.sweep.last_shape(&gen)
    }

    /// Generated(S): what a part of the shape makes when it turns.
    pub fn generated(&mut self, sub: &Shape) -> Result<Vec<Shape>> {
        if !self.revol.sweep.is_used(sub) {
            return Ok(Vec::new());
        }
        let g = self.revol.sweep.shape_gen(sub)?;
        // BRepTools_History knows these kinds only.
        if g.is_null() || !matches!(g.shape_type(), ShapeEnum::Vertex | ShapeEnum::Edge | ShapeEnum::Face | ShapeEnum::Solid) {
            return Ok(Vec::new());
        }
        let modified = self.modified.seek(&g).cloned().unwrap_or_default();
        if g.shape_type() == ShapeEnum::Edge && tool::degenerated(&as_edge(&g)) {
            if !self.degenerated.iter().any(|d| d.is_same(&g)) {
                return Ok(Vec::new());
            }
            return Ok([vec![g], modified].concat());
        }
        Ok(if modified.is_empty() { vec![g] } else { modified })
    }

    /// IsDeleted(S)
    pub fn is_deleted(&self, sub: &Shape) -> bool {
        !self.revol.sweep.is_used(sub)
    }

    pub fn has_degenerated(&self) -> bool {
        !self.degenerated.is_empty()
    }

    pub fn degenerated(&self) -> &[Shape] {
        &self.degenerated
    }
}
