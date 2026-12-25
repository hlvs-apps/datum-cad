// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Draft_Modification_1.cxx`: the computation of `Draft_Modification`.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_approx2::approx_curve_on_surface::ApproxCurveOnSurface;
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor, SurfaceOfLinearExtrusionAdaptor};
use occt_brepbuilder2::modifier::Modification;
use occt_convert::geom2d_convert::{curve_to_bspline_curve, CompCurveToBSplineCurve2d};
use occt_convert::geom_convert::CompCurveToBSplineCurve;
use occt_convert::ParameterisationType;
use occt_extrema::ext_pc::ExtPC;
use occt_extrema::geom_api::ProjectPointOnCurve;
use occt_extrema2::ext_cs::ExtCS;
use occt_extrema2::ext_ps::ProjectPointOnSurf;
use occt_extrema2::extrema2d::ProjectPointOnCurve2d;
use occt_extrema2::gen_ext_ps::ExtAlgo;
use occt_extrema2::int_cs::HInter;
use occt_geom::geom2d::{BezierCurve2d, Curve2d, GeomCurve2d, HCurve2d, Line2d};
use occt_geom::{
    Circle, ConicalSurface, Curve, CylindricalSurface, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface,
    GeomCurve, GeomSurface, HCurve, HSurface, Line, Plane, RectangularTrimmedSurface, Shape as Cont, Surface,
    SurfaceOfLinearExtrusion, SurfaceType,
};
use occt_geomint::IntSS;
use occt_gp::{
    elclib, elslib, precision, Ax1, Ax2d, Ax3, Circ, Cone, Cylinder, Dir, Dir2d, Lin, Pln, Pnt, Pnt2d, Vec2d, Vec3,
};
use occt_intana::{IntConicQuad, QuadQuadGeo, ResultType};
use occt_projapprox::geom_proj_lib;
use occt_projapprox::hcomp::CompProjectedCurve;
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::{
    top_exp, topods, Builder, Edge, Explorer, Face, IndexedDataMapOfShape, MapOfShape, Orientation, Shape, ShapeEnum,
    Vertex,
};

use super::{DraftErrorStatus, DraftModification, EdgeInfo, FaceInfo, VertexInfo};
use crate::error::{Error, Result};

const NULL: Error = Error::NullObject("Draft_Modification");
const MISSING: Error = Error::NoSuchObject("Draft_Modification");

/// The surface without the bounds of a trimmed one.
fn untrimmed(s: &HSurface) -> HSurface {
    match s.as_ref() {
        Surface::RectangularTrimmed(t) => t.basis_surface().clone(),
        _ => s.clone(),
    }
}

/// The curve without the bounds of a trimmed one.
fn untrimmed_curve(c: &HCurve) -> HCurve {
    match c.as_ref() {
        Curve::Trimmed(t) => t.basis_curve().clone(),
        _ => c.clone(),
    }
}

/// The surface of the face as a new object: where C++ compares handles, it is not the one of the face.
fn surface_of(f: &Face) -> Result<HSurface> {
    let (s, lo) = bt::surface(f);
    Ok(Arc::new(s.ok_or(NULL)?.transformed(lo.transformation())?))
}

/// The 3D curve of the edge as a new object.
fn curve_of(e: &Edge) -> Result<HCurve> {
    let (c, l, _, _) = bt::curve(e);
    Ok(Arc::new(c.ok_or(NULL)?.transformed(l.transformation())?))
}

/// The curve run through backwards.
fn reversed(c: &HCurve) -> HCurve {
    let mut c = c.as_ref().clone();
    c.reverse();
    Arc::new(c)
}

fn reversed_2d(c: &HCurve2d) -> HCurve2d {
    let mut c = c.as_ref().clone();
    c.reverse();
    Arc::new(c)
}

fn trimmed(s: HSurface, u1: f64, u2: f64, v1: f64, v2: f64) -> Result<HSurface> {
    Ok(Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::new(s, u1, u2, v1, v2, true, true)?)))
}

fn plane(p: Pln) -> HSurface {
    Arc::new(Surface::Plane(Plane::from_pln(&p)))
}

fn line_2d(p: Pnt2d, d: Dir2d) -> HCurve2d {
    Arc::new(Curve2d::Line(Line2d::new(Ax2d::new(p, d))))
}

/// The circle moved along `dir` to where its centre lies on the plane, and how far that is.
fn circle_on_plane(mut cir: Circ, dir: &Dir, axis: &Ax3) -> (Circ, f64) {
    let l = Vec3::from_points(cir.location(), axis.location()).dot(&Vec3::from_dir(axis.direction()));
    let cos = dir.dot(axis.direction());
    cir.translate(&Vec3::from_dir(dir).multiplied(l / cos));
    (cir, l / cos)
}

/// The direction of a cylinder or an extrusion.
fn direction_of(s: &Surface) -> Option<Dir> {
    match s {
        Surface::Cylinder(cy) => Some(*cy.cylinder().axis().direction()),
        Surface::LinearExtrusion(e) => Some(*e.direction()),
        _ => None,
    }
}

fn is_cylinder_or_extrusion(s: &Surface) -> bool {
    matches!(s, Surface::Cylinder(_) | Surface::LinearExtrusion(_))
}

fn tolerance_of(f: &Face) -> Result<f64> {
    if f.is_null() {
        return Err(NULL);
    }
    Ok(bt::tolerance_face(f))
}

impl DraftModification {
    /// Notes the shape that cannot be computed.
    fn fail(&mut self, s: &Shape, e: DraftErrorStatus) {
        self.bad_shape = s.clone();
        self.err_stat = e;
    }

    /// `Draft_Modification::InternalAdd`: computes the surface of the face and the curves of its edges to tangent
    /// faces, and goes on with those faces. With `flag` = false a cylinder waits for the planes beside it.
    pub fn internal_add(
        &mut self,
        f: &Face,
        direction: &Dir,
        angle: f64,
        neutral_plane: &Pln,
        flag: bool,
    ) -> Result<bool> {
        if self.f_map.contains(f) {
            return Ok(self.bad_shape.is_null());
        }
        let oris = orientation(&self.shape, f);
        let s = untrimmed(&surface_of(f)?);

        let mut the_circle = None;
        let postponed = !flag && is_cylinder_or_extrusion(&s);
        if postponed {
            let cir = match s.as_ref() {
                Surface::Cylinder(cy) => {
                    let cyl = cy.cylinder();
                    let dir = *cyl.axis().direction();
                    let mut cir = elslib::cylinder_v_iso(cyl.position(), cyl.radius(), 0.0);
                    let vv = Vec3::from_points(cyl.location(), neutral_plane.location());
                    cir.translate(&Vec3::from_dir(&dir).multiplied(vv.dot(&Vec3::from_dir(&dir))));
                    cir
                }
                Surface::LinearExtrusion(e) => match untrimmed_curve(e.basis_curve()).as_ref() {
                    Curve::Circle(c)
                        if direction.is_parallel(c.circ().axis().direction(), precision::angular()) =>
                    {
                        circle_on_plane(c.circ(), e.direction(), neutral_plane.position()).0
                    }
                    _ => {
                        self.fail(f, DraftErrorStatus::FaceRecomputation);
                        return Ok(false);
                    }
                },
                _ => return Err(NULL),
            };
            the_circle = Some(Arc::new(Curve::Circle(Circle::from_circ(&cir))));
        }

        let mut new_s = None;
        if !postponed {
            let Some(n) = Self::compute_new_surface(&s, oris, direction, angle, neutral_plane)? else {
                self.fail(f, DraftErrorStatus::FaceRecomputation);
                return Ok(false);
            };
            new_s = Some(bounded_around(f, n)?);
        }
        if postponed || new_s.as_ref().is_none_or(|n| !Arc::ptr_eq(&s, n)) {
            let mut fi = FaceInfo::new(new_s.as_ref(), true);
            fi.set_root_face(&self.cur_face);
            fi.curve = the_circle;
            self.f_map.add(f, fi);
        }

        let mut map_of_e = MapOfShape::new();
        for x in Explorer::find(f, ShapeEnum::Edge) {
            if !self.bad_shape.is_null() {
                break;
            }
            let edg = topods::edge(&x)?;
            if self.e_map.contains(&edg) {
                continue;
            }
            let mut other_f = Face::default();
            let mut addface = false;
            let mut addedg = occt_brepbuilder::tools::is_really_closed(&edg, f);
            if !addedg {
                // The face on the other side.
                let mut nbother = 0;
                for x in self.ef_map.seek(&edg).ok_or(MISSING)? {
                    if !x.is_same(f) {
                        if other_f.is_null() {
                            other_f = topods::face(x)?;
                        }
                        nbother += 1;
                    }
                }
                if nbother >= 2 {
                    self.fail(&edg, DraftErrorStatus::EdgeRecomputation);
                } else if !other_f.is_null() && bt::continuity_faces(&edg, f, &other_f) >= Continuity::G1 {
                    addface = true;
                    addedg = true;
                }
            }
            if !addedg {
                continue;
            }
            if postponed {
                if let Some(i) = self.f_map.change_seek(f) {
                    i.add(&other_f);
                }
            }
            let c = untrimmed_curve(&curve_of(&edg)?);
            let mut e_inf = EdgeInfo::new(true);
            let mut new_c = None;
            if postponed {
                e_inf.add(f);
                tolerance_of(&other_f)?;
                e_inf.add(&other_f);
                // The point that stays.
                let mut fixed = None;
                if let Curve::Line(l) = c.as_ref() {
                    let ilipl = IntConicQuad::lin_pln(&l.lin(), neutral_plane, precision::angular(), 0.0, 0.0);
                    if ilipl.is_done() && ilipl.nb_points()? != 0 {
                        fixed = Some(*ilipl.point(1)?);
                    }
                }
                match fixed {
                    Some(p) => e_inf.set_tangent(&p),
                    None => self.fail(&edg, DraftErrorStatus::EdgeRecomputation),
                }
            } else {
                new_c = Self::compute_new_curve(&c, &s, oris, direction, angle, neutral_plane)?;
                if new_c.is_none() {
                    self.fail(&edg, DraftErrorStatus::EdgeRecomputation);
                }
            }
            e_inf.geometry = new_c.as_ref().map(untrimmed_curve);
            e_inf.set_root_face(&self.cur_face);
            self.e_map.add(&edg, e_inf);
            map_of_e.add(&edg);
            if addface {
                let other_s = untrimmed(&bt::surface(&other_f).0.ok_or(NULL)?);
                if is_cylinder_or_extrusion(&other_s) && self.f_map.contains(f) && !flag && !postponed {
                    // The plane is computed again from the cylinder.
                    self.f_map.remove_from_index(self.f_map.find_index(f));
                    for e in map_of_e.iter() {
                        let i = self.e_map.find_index(e);
                        if i != 0 {
                            self.e_map.remove_from_index(i);
                        }
                    }
                }
                self.internal_add(&other_f, direction, angle, neutral_plane, flag)?;
            }
        }
        Ok(self.bad_shape.is_null())
    }

    /// `Draft_Modification::Propagate`: adds the edges and vertices of the tilted faces, and the edges and faces that
    /// meet them.
    pub fn propagate(&mut self) -> Result<bool> {
        if !self.bad_shape.is_null() {
            return Ok(false);
        }
        for i in 1..=self.f_map.extent() {
            let fc = topods::face(self.f_map.find_key(i))?;
            for x in Explorer::find(&fc, ShapeEnum::Edge) {
                let e = topods::edge(&x)?;
                let i = self.e_map.add(&e, EdgeInfo::new(true));
                self.e_map.change_from_index(i).add(&fc);
                for v in Explorer::find(&e, ShapeEnum::Vertex) {
                    self.add_edge_of_vertex(&topods::vertex(&v)?, &e)?;
                }
            }
        }

        // The other edges at the vertices.
        let mut edges = Vec::new();
        for x in Explorer::find(&self.shape, ShapeEnum::Edge) {
            let vertices: Vec<Shape> = Explorer::find(&x, ShapeEnum::Vertex).collect();
            edges.push((topods::edge(&x)?, vertices));
        }
        for i in 1..=self.v_map.extent() {
            let vt = topods::vertex(self.v_map.find_key(i))?;
            for (e, vertices) in &edges {
                if vertices.iter().any(|v| vt.is_same(v)) {
                    self.e_map.add(e, EdgeInfo::new(false));
                    self.add_edge_of_vertex(&vt, e)?;
                }
            }
        }

        // The other faces at the edges.
        for i in 1..=self.e_map.extent() {
            let ed = self.e_map.find_key(i).clone();
            for x in self.ef_map.seek(&ed).ok_or(MISSING)? {
                let f = topods::face(x)?;
                if !self.f_map.contains(&f) {
                    let mut new_s = surface_of(&f)?;
                    if matches!(bt::surface(&f).0.as_deref(), Some(Surface::Cylinder(_) | Surface::Cone(_))) {
                        let (_, _, vmin, vmax) = occt_bnd::brep_bnd_lib::uv_bounds(&f)?;
                        if !precision::is_negative_infinite(vmin) && !precision::is_positive_infinite(vmax) {
                            let deltav = 10.0 * (vmax - vmin);
                            new_s = trimmed(new_s, 0.0, 2.0 * PI, vmin - deltav, vmax + deltav)?;
                        }
                    }
                    self.f_map.add(&f, FaceInfo::new(Some(&new_s), false));
                }
                self.e_map.change_from_index(i).add(&f);
            }
        }

        // A free border gets a face to be cut by.
        for i in 1..=self.e_map.extent() {
            let einf = self.e_map.find_from_index(i);
            if !(einf.new_geometry() && einf.geometry.is_none() && einf.second_face().is_null()) {
                continue;
            }
            let ek = topods::edge(self.e_map.find_key(i))?;
            let first_face = einf.first_face().clone();
            let Some(s2) = self.face_at_free_border(&ek, &first_face)? else {
                self.fail(&ek, DraftErrorStatus::EdgeRecomputation);
                break;
            };
            let the_new_face = Builder.make_face(Some(s2.clone()), precision::confusion());
            self.e_map.change_from_index(i).add(&the_new_face);
            self.f_map.add(&the_new_face, FaceInfo::new(Some(&s2), false));
        }
        Ok(self.bad_shape.is_null())
    }

    /// Notes that the vertex lies on the edge, and its parameter there.
    fn add_edge_of_vertex(&mut self, v: &Vertex, e: &Edge) -> Result<()> {
        let par = bt::parameter(v, e)?;
        let i = self.v_map.add(v, VertexInfo::default());
        let info = self.v_map.change_from_index(i);
        info.add(e);
        *info.change_parameter(e)? = par;
        Ok(())
    }

    /// The part of `propagate` for a free border `ek` of the face `first_face`: a surface through it that is not the
    /// one of the face. Nothing when it cannot be made.
    fn face_at_free_border(&self, ek: &Edge, first_face: &Face) -> Result<Option<HSurface>> {
        let s1 = surface_of(first_face)?;
        let c = untrimmed_curve(&curve_of(ek)?);
        if !matches!(s1.as_ref(), Surface::Plane(_)) {
            let position = match c.as_ref() {
                Curve::Circle(x) => Some(*x.position()),
                Curve::Ellipse(x) => Some(*x.position()),
                Curve::Hyperbola(x) => Some(*x.position()),
                Curve::Parabola(x) => Some(*x.position()),
                _ => None,
            };
            if let Some(p) = position {
                return Ok(Some(plane(Pln::new(Ax3::from_ax2(&p)))));
            }
            if !matches!(c.as_ref(), Curve::Line(_)) {
                return Ok(None);
            }
            // The plane through the axis and the line.
            let axis = match untrimmed(&s1).as_ref() {
                Surface::Cylinder(s) => *s.axis(),
                Surface::Cone(s) => *s.axis(),
                Surface::Sphere(s) => *s.axis(),
                Surface::Torus(s) => *s.axis(),
                Surface::Plane(s) => *s.axis(),
                _ => return Err(NULL),
            };
            let they = Vec3::from_points(axis.location(), &c.value(0.0)?);
            let axz = axis.direction().crossed(&Dir::from_vec(they)?)?;
            return Ok(Some(plane(Pln::new(Ax3::new(*axis.location(), axz, *axis.direction())?))));
        }

        // On a plane: the surface that an edge of another face at one of the ends draws along the border.
        for vinf in self.v_map.values() {
            if !vinf.edges().iter().any(|e| e.is_same(ek)) {
                continue;
            }
            let mut other = None;
            for edg in vinf.edges() {
                if edg.is_same(ek) {
                    continue;
                }
                let ei = self.e_map.seek(edg).ok_or(MISSING)?;
                if !ei.first_face().is_same(first_face)
                    && (ei.second_face().is_null() || !ei.second_face().is_same(first_face))
                {
                    other = Some(edg);
                    break;
                }
            }
            let Some(other) = other else {
                return Ok(None);
            };
            let c2 = untrimmed_curve(&curve_of(other)?);
            let (direc, basis) = match (c.as_ref(), c2.as_ref()) {
                (Curve::Line(l), _) => (*l.lin().direction(), &c2),
                (_, Curve::Line(l)) => (*l.lin().direction(), &c),
                _ => return Ok(None),
            };
            let hcur = CurveAdaptor::from(GeomAdaptorCurve::new(basis)?);
            let sle = SurfaceOfLinearExtrusionAdaptor::new(hcur, direc);
            return Ok(Some(match sle.get_type()? {
                SurfaceType::Plane => plane(sle.plane()?),
                SurfaceType::Cylinder => {
                    Arc::new(Surface::Cylinder(CylindricalSurface::from_cylinder(&sle.cylinder()?)))
                }
                _ => Arc::new(Surface::LinearExtrusion(SurfaceOfLinearExtrusion::new(basis.clone(), direc))),
            }));
        }
        // C++ goes on with a face without a surface and fails on it later.
        Err(NULL)
    }

    /// `Draft_Modification::Perform`: computes what `add` has not computed yet. Ask `is_done` afterwards.
    pub fn perform(&mut self) -> Result<()> {
        if !self.bad_shape.is_null() {
            return Err(Error::Construction("Draft_Modification::Perform"));
        }
        if !self.comp {
            self.comp = true;
            if !self.propagate()? {
                return Ok(());
            }
            for i in 1..=self.f_map.extent() {
                let finf = self.f_map.find_from_index(i);
                if finf.new_geometry() && finf.geometry.is_none() {
                    let fk = topods::face(self.f_map.find_key(i))?;
                    let Some(s) = self.surface_between_planes(&fk, finf)? else {
                        self.fail(&fk, DraftErrorStatus::FaceRecomputation);
                        return Ok(());
                    };
                    self.f_map.change_from_index(i).geometry = Some(s);
                }
            }
            for i in 1..=self.e_map.extent() {
                if !self.perform_edge(i)? {
                    let e = self.e_map.find_key(i).clone();
                    self.fail(&e, DraftErrorStatus::EdgeRecomputation);
                    return Ok(());
                }
            }
            for i in 1..=self.v_map.extent() {
                if !self.perform_vertex(i)? {
                    let v = self.v_map.find_key(i).clone();
                    self.fail(&v, DraftErrorStatus::VertexRecomputation);
                    return Ok(());
                }
            }
        }
        for i in 1..=self.e_map.extent() {
            let edg = topods::edge(self.e_map.find_key(i))?;
            if !self.check_edge(&edg)? {
                self.fail(&edg, DraftErrorStatus::EdgeRecomputation);
                return Ok(());
            }
        }
        Ok(())
    }

    /// The geometry of a face in the map.
    fn geometry_of(&self, f: &Face) -> Result<HSurface> {
        self.f_map.seek(f).ok_or(MISSING)?.geometry.clone().ok_or(NULL)
    }

    /// The new surface of the round face `fk` between two planes: its circle drawn along the line in which they meet.
    fn surface_between_planes(&self, fk: &Face, finf: &FaceInfo) -> Result<Option<HSurface>> {
        let (f1, f2) = (finf.first_face(), finf.second_face());
        if f1.is_null() || f2.is_null() {
            return Ok(None);
        }
        let s1 = &self.f_map.seek(f1).ok_or(MISSING)?.geometry;
        let s2 = &self.f_map.seek(f2).ok_or(MISSING)?.geometry;
        let (Some(s1), Some(s2)) = (s1, s2) else {
            return Ok(None);
        };
        let (s1, s2) = (untrimmed(s1), untrimmed(s2));
        let (Surface::Plane(p1), Surface::Plane(p2)) = (s1.as_ref(), s2.as_ref()) else {
            return Ok(None);
        };
        let i2p = QuadQuadGeo::pln_pln(&p1.pln(), &p2.pln(), precision::angular(), precision::confusion());
        if !i2p.is_done() || i2p.type_inter()? != ResultType::Line {
            return Ok(None);
        }
        let mut extrdir = *i2p.line(1)?.direction();
        // The same way round as the face now.
        let ref_surf = untrimmed(&bt::surface_transformed(fk)?.ok_or(NULL)?);
        if extrdir.dot(&direction_of(&ref_surf).unwrap_or_default()) < 0.0 {
            extrdir.reverse();
        }
        let c_cir = finf.curve.clone().filter(|c| matches!(c.as_ref(), Curve::Circle(_))).ok_or(NULL)?;
        let new_s = Arc::new(Surface::LinearExtrusion(SurfaceOfLinearExtrusion::new(c_cir, extrdir)));
        let (_, _, mut vmin, mut vmax) = occt_bnd::brep_bnd_lib::uv_bounds(fk)?;
        if !precision::is_negative_infinite(vmin) && !precision::is_positive_infinite(vmax) {
            let deltav = 2.0 * (vmax - vmin);
            vmin -= deltav;
            vmax += deltav;
        } else {
            vmax = 300.0;
            vmin = -300.0;
        }
        Ok(Some(trimmed(new_s, 0.0, 1.9 * PI, vmin, vmax)?))
    }

    /// The part of `perform` for the edge `i` of the map. False when its curve cannot be computed.
    fn perform_edge(&mut self, i: usize) -> Result<bool> {
        let the_edge = topods::edge(self.e_map.find_key(i))?;
        let einf = self.e_map.find_from_index(i);
        if einf.new_geometry() && einf.geometry.is_some() {
            return Ok(true);
        }
        let c = curve_of(&the_edge)?;
        let mut einf = einf.clone();
        let new_c = if !einf.new_geometry() {
            Some(c)
        } else {
            match einf.tangent() {
                Some(ptfixe) => self.curve_of_tangency(&mut einf, &c, &ptfixe)?,
                None => self.curve_of_intersection(&mut einf, &the_edge, &c)?,
            }
        };
        let Some(new_c) = new_c else {
            return Ok(false);
        };
        einf.geometry = Some(untrimmed_curve(&new_c));
        *self.e_map.change_from_index(i) = einf;
        Ok(true)
    }

    /// The curve in which the two faces of the edge meet now, the part and the direction as before. `c`: the curve of
    /// the edge now.
    fn curve_of_intersection(&self, einf: &mut EdgeInfo, the_edge: &Edge, c: &HCurve) -> Result<Option<HCurve>> {
        let (first_face, second_face) = (einf.first_face().clone(), einf.second_face().clone());
        let s1 = self.geometry_of(&first_face)?;
        let s2 = self.geometry_of(&second_face)?;
        let fv = top_exp::first_vertex(the_edge, false);
        let lv = top_exp::last_vertex(the_edge, false);
        if fv.is_null() || lv.is_null() {
            return Err(NULL);
        }
        let begin = c.d1(bt::parameter(&fv, the_edge)?)?;
        let plv = c.d1(bt::parameter(&lv, the_edge)?)?.p;
        let (pfv, d1fv) = (begin.p, begin.d1);

        // The surface that both ends lie on still. 0: none.
        let (tol_f1, tol_f2) = (bt::tolerance_face(&first_face), bt::tolerance_face(&second_face));
        let project = |p: &Pnt, s: &HSurface, tol: f64| ProjectPointOnSurf::with_tolerance(p, s, tol, ExtAlgo::Grad);
        let proj1 = project(&pfv, &s1, tol_f1)?;
        let proj2 = project(&plv, &s1, tol_f1)?;
        let proj3 = project(&pfv, &s2, tol_f2)?;
        let proj4 = project(&plv, &s2, tol_f2)?;
        let on = |a: &ProjectPointOnSurf, b: &ProjectPointOnSurf| -> Result<bool> {
            Ok(a.is_done()
                && b.is_done()
                && a.lower_distance()? <= precision::confusion()
                && b.lower_distance()? <= precision::confusion())
        };
        let mut detrompeur = 0;
        if on(&proj1, &proj2)? {
            detrompeur = 1;
        }
        if on(&proj3, &proj4)? {
            detrompeur = 2;
        }

        // A circle drawn along a line, cut by a plane parallel to it, is that circle.
        let (basis1, basis2) = (untrimmed(&s1), untrimmed(&s2));
        let k_part = match (basis1.as_ref(), basis2.as_ref()) {
            (Surface::LinearExtrusion(e), Surface::Plane(p)) => Some((e, p, true)),
            (Surface::Plane(p), Surface::LinearExtrusion(e)) => Some((e, p, false)),
            _ => None,
        };
        if let Some((e, p, pc1)) = k_part {
            if let Curve::Circle(a_circ) = e.basis_curve().as_ref() {
                let axis = p.position();
                if a_circ.position().direction().is_parallel(axis.direction(), precision::angular()) {
                    let a_local_real = Vec3::from_points(a_circ.circ().location(), axis.location())
                        .dot(&Vec3::from_dir(axis.direction()));
                    let cos = e.direction().dot(axis.direction());
                    let mut new_c = e.basis_curve().as_ref().clone();
                    new_c.translate(&Vec3::from_dir(e.direction()).multiplied(a_local_real / cos))?;
                    let l2d = line_2d(Pnt2d::new(0.0, a_local_real / cos), Dir2d::new(1.0, 0.0)?);
                    *(if pc1 { &mut einf.first_pc } else { &mut einf.second_pc }) = Some(l2d);
                    return Ok(Some(Arc::new(new_c)));
                }
            }
        }

        // The pcurves are not computed: that of the whole crossing is of no use for the edge.
        let mut i2s = IntSS::new();
        i2s.perform(&s1, &s2, precision::confusion(), true, false, false)?;
        if !i2s.is_done() || i2s.nb_lines() == 0 {
            return Ok(None);
        }
        let new_c = if matches!(i2s.line(1)?.as_ref(), Curve::BSpline(_)) {
            glued_line(&i2s, &s1, &pfv, &d1fv)?
        } else {
            nearest_line(&i2s, einf, &s1, &s2, &pfv, &plv, &d1fv, detrompeur)?
        };
        if new_c.is_some() {
            einf.set_tolerance(einf.tolerance().max(i2s.tol_reached_3d()));
        }
        Ok(new_c)
    }

    /// The line in which a plane and the round face beside it touch, through the fixed point.
    fn curve_of_tangency(&self, einf: &mut EdgeInfo, c: &HCurve, ptfixe: &Pnt) -> Result<Option<HCurve>> {
        let of = |f: &Face| -> Result<Option<HSurface>> {
            Ok(self.f_map.seek(f).ok_or(MISSING)?.geometry.as_ref().map(untrimmed))
        };
        let (Some(s1), Some(s2)) = (of(einf.first_face())?, of(einf.second_face())?) else {
            return Ok(None);
        };
        // The parameter of the point on the circle of an extrusion is the pcurve.
        let pcurve = |s: &Surface| -> Result<Option<HCurve2d>> {
            if let Surface::LinearExtrusion(e) = s {
                if let Curve::Circle(c) = e.basis_curve().as_ref() {
                    let u = elclib::parameter_circ(&c.circ(), ptfixe);
                    return Ok(Some(line_2d(Pnt2d::new(u, 0.0), Dir2d::new(0.0, 1.0)?)));
                }
            }
            Ok(None)
        };
        let mut dirextr = Dir::default();
        if let Some(d) = direction_of(&s1) {
            dirextr = d;
            if let Some(pc) = pcurve(&s1)? {
                einf.first_pc = Some(pc);
            }
        } else if let Some(d) = direction_of(&s2) {
            dirextr = d;
            if let Some(pc) = pcurve(&s2)? {
                einf.second_pc = Some(pc);
            }
        }
        let mut new_c: HCurve = Arc::new(Curve::Line(Line::new(Ax1::new(*ptfixe, dirextr))));
        if c.d1(0.0)?.d1.dot(&new_c.d1(0.0)?.d1) < 0.0 {
            new_c = reversed(&new_c);
            einf.first_pc = einf.first_pc.as_ref().map(reversed_2d);
            einf.second_pc = einf.second_pc.as_ref().map(reversed_2d);
        }
        Ok(Some(new_c))
    }

    /// The parameter of the point on the new curve of an edge. When the point lies beyond an end of it, the curve is
    /// made longer.
    fn parameter_on(&mut self, edg: &Edge, pvt: &Pnt) -> Result<f64> {
        let geometry = self.e_map.seek(edg).ok_or(MISSING)?.geometry.clone().ok_or(NULL)?;
        let (param, done) = parameter(&geometry, pvt)?;
        if done == 0 {
            return Ok(param);
        }
        smart_parameter_of(&self.f_map, &mut self.e_map, edg, pvt, done)
    }

    /// The part of `perform` for the vertex `i` of the map. False when its point cannot be computed.
    fn perform_vertex(&mut self, i: usize) -> Result<bool> {
        let tvv = topods::vertex(self.v_map.find_key(i))?;
        let vtori = bt::try_pnt(&tvv)?;
        let mut vinf = self.v_map.find_from_index(i).clone();
        let chosen = choose(&self.f_map, &mut self.e_map, &tvv, &mut vinf)?;
        let edges = vinf.edges().to_vec();
        let Some((ac, a_s)) = chosen else {
            // Two edges that go on tangentially.
            let Some(edg1) = edges.first() else {
                return Ok(false);
            };
            let geometry = |m: &Self, e: &Edge| m.e_map.seek(e).ok_or(MISSING)?.geometry.clone().ok_or(NULL);
            let mut pvt = ProjectPointOnCurve::new(&vtori, &geometry(self, edg1)?)?.nearest_point()?;
            let dion = pvt.square_distance(&vtori);
            if let Some(edg2) = edges.get(1) {
                let opvt = geometry(self, edg2)?.d0(vinf.parameter(edg2)?)?;
                if opvt.square_distance(&vtori) < dion {
                    pvt = opvt;
                }
                *vinf.change_parameter(edg2)? = self.parameter_on(edg2, &pvt)?;
            }
            vinf.geometry = pvt;
            *vinf.change_parameter(edg1)? = self.parameter_on(edg1, &pvt)?;
            *self.v_map.change_from_index(i) = vinf;
            return Ok(true);
        };

        let a_s = SurfaceAdaptor::from(a_s);
        let myintcs = HInter::perform(&ac, &a_s)?;
        if !myintcs.is_done() {
            return Ok(false);
        }
        let mut found: Vec<Pnt> = myintcs.points.iter().map(|p| p.p).collect();
        if found.is_empty() {
            let extr = ExtCS::new(&ac, &a_s, precision::p_confusion(), precision::p_confusion())?;
            if !extr.is_done() {
                return Ok(false);
            }
            for n in 1..=extr.nb_ext()? {
                found.push(extr.points(n)?.0.value());
            }
        }
        // The point nearest to the old one.
        let mut disref = f64::MAX;
        let mut pvt = None;
        for p in found {
            let distemp = p.square_distance(&vtori);
            if distemp < disref {
                disref = distemp;
                pvt = Some(p);
            }
        }
        let Some(pvt) = pvt else {
            return Ok(false);
        };
        vinf.geometry = pvt;
        for edg in &edges {
            let initpar = vinf.parameter(edg)?;
            let geometry = self.e_map.seek(edg).ok_or(MISSING)?.geometry.clone().ok_or(NULL)?;
            let (mut param, done) = parameter(&geometry, &pvt)?;
            if done != 0 {
                param = smart_parameter_of(&self.f_map, &mut self.e_map, edg, &pvt, done)?;
            } else if (initpar - param).abs() > precision::p_confusion()
                && matches!(bt::curve(edg).0.as_deref(), Some(Curve::Trimmed(_)))
            {
                self.e_map.change_seek(edg).ok_or(MISSING)?.set_new_geometry(true);
            }
            *vinf.change_parameter(edg)? = param;
        }
        *self.v_map.change_from_index(i) = vinf;
        Ok(true)
    }

    /// The end of `perform`: the new curve runs the way of the old one, and the first parameter is the smaller one.
    /// False when it cannot be made so.
    fn check_edge(&mut self, edg: &Edge) -> Result<bool> {
        let (mut vf, mut vl) = top_exp::vertices(edg, false);
        if vf.is_null() || vl.is_null() {
            return Err(NULL);
        }
        if edg.orientation() == Orientation::Reversed {
            vf = vf.reversed();
            vl = vl.reversed();
        }
        if let (Some(info_f), Some(info_l)) = (self.v_map.seek(&vf), self.v_map.seek(&vl)) {
            let (a_par_f, a_par_l) = (info_f.parameter(edg)?, info_l.parameter(edg)?);
            if a_par_l < a_par_f {
                let a_s_curve = bt::curve_transformed(edg)?.0.ok_or(NULL)?;
                let an_int_curv = self.e_map.seek(edg).ok_or(MISSING)?.geometry.clone().ok_or(NULL)?;
                let direction = |c: &HCurve, par: f64| -> Result<(Pnt, Vec3)> {
                    let mut d = c.d1(par)?;
                    let a_sq_magn = d.d1.square_magnitude();
                    if a_sq_magn > precision::square_confusion() {
                        d.d1.divide(a_sq_magn.sqrt());
                    }
                    Ok((d.p, d.d1))
                };
                let (_, a_dir_of) = direction(&a_s_curve, bt::parameter(&vf, edg)?)?;
                let (_, a_dir_ol) = direction(&a_s_curve, bt::parameter(&vl, edg)?)?;
                let (a_pf, a_dir_nf) = direction(&an_int_curv, a_par_f)?;
                let (a_pl, a_dir_nl) = direction(&an_int_curv, a_par_l)?;
                let a_cos_f = a_dir_nf.dot(&a_dir_of);
                let a_cos_l = a_dir_nl.dot(&a_dir_ol);
                let a_cos_max = if a_cos_f.abs() > a_cos_l.abs() { a_cos_f } else { a_cos_l };
                if a_cos_max < 0.0 {
                    let an_int_curv = reversed(&an_int_curv);
                    for (v, p) in [(&vf, &a_pf), (&vl, &a_pl)] {
                        let (a_par, an_err) = parameter(&an_int_curv, p)?;
                        if an_err == 0 {
                            *self.v_map.change_seek(v).ok_or(MISSING)?.change_parameter(edg)? = a_par;
                        }
                    }
                    self.e_map.change_seek(edg).ok_or(MISSING)?.geometry = Some(an_int_curv);
                }
            }
        }

        let new_parameter = |m: &Self, v: &Vertex| -> Result<f64> {
            match m.new_parameter(v, edg)? {
                Some((p, _)) => Ok(p),
                None => Ok(bt::parameter(v, edg)?),
            }
        };
        let mut pf = new_parameter(self, &vf)?;
        let mut pl = new_parameter(self, &vl)?;
        if pl <= pf {
            let the_curve = self.e_map.seek(edg).ok_or(MISSING)?.geometry.clone().ok_or(NULL)?;
            if the_curve.is_closed() {
                let (first_par, last_par) = (the_curve.first_parameter(), the_curve.last_parameter());
                if (pf - last_par).abs() <= precision::p_confusion() {
                    pf = first_par;
                } else if (pl - first_par).abs() <= precision::p_confusion() {
                    pl = last_par;
                }
                if pl <= pf {
                    pl += last_par - first_par;
                }
            }
            if pl <= pf {
                return Ok(false);
            }
        }
        for (v, p) in [(&vf, pf), (&vl, pl)] {
            if let Some(info) = self.v_map.change_seek(v) {
                *info.change_parameter(edg)? = p;
            }
        }
        Ok(true)
    }

    /// `Draft_Modification::NewSurface`: the tilted surface, or nothing when it cannot be computed. `new_surface` is
    /// the method of the base class.
    pub fn compute_new_surface(
        s: &HSurface,
        ori_s: Orientation,
        direction: &Dir,
        angle: f64,
        neutral_plane: &Pln,
    ) -> Result<Option<HSurface>> {
        // Where the material is decides about the sign.
        let turned = |a: &Ax3| {
            a.direct() && ori_s == Orientation::Reversed || !a.direct() && ori_s == Orientation::Forward
        };
        // Along the direction of pulling: +1 or -1.
        let along = |d: &Dir| {
            let testdir = direction.dot(d);
            (testdir.abs() > 1.0 - precision::angular()).then_some(testdir)
        };
        // The cone through the circle of radius `r` around `center`.
        let cone = |axis: &Ax1, center: &Pnt, r: f64, mut alpha: f64, testdir: f64| {
            if testdir < 0.0 {
                alpha = -alpha;
            }
            let z = elclib::line_parameter(axis, center);
            let mut rad = r + z * alpha.tan();
            if rad < 0.0 {
                rad = -rad;
            } else {
                alpha = -alpha;
            }
            (rad, alpha)
        };
        match s.as_ref() {
            Surface::Plane(p) => {
                let Some((axe, theta)) = find_rotation(&p.pln(), ori_s, direction, angle, neutral_plane)? else {
                    return Ok(None);
                };
                if theta.abs() <= precision::angular() {
                    return Ok(Some(s.clone()));
                }
                let mut new_s = s.as_ref().clone();
                new_s.rotate(&axe, theta)?;
                Ok(Some(Arc::new(new_s)))
            }
            Surface::Cylinder(cy) => {
                let cy = cy.cylinder();
                let (Some(_), Some(testdir)) = (along(neutral_plane.axis().direction()), along(cy.axis().direction()))
                else {
                    return Ok(None);
                };
                if angle.abs() <= precision::angular() {
                    return Ok(Some(s.clone()));
                }
                let i2s =
                    QuadQuadGeo::pln_cylinder(neutral_plane, &cy, precision::angular(), precision::confusion(), 0.0);
                if i2s.type_inter()? != ResultType::Circle || !i2s.is_done() {
                    return Ok(None);
                }
                let axcone = *cy.position();
                let alpha = if turned(&axcone) { -angle } else { angle };
                let center = *i2s.circle(1)?.location();
                let (rad, alpha) = cone(cy.axis(), &center, cy.radius(), alpha, testdir);
                Ok(Some(Arc::new(Surface::Cone(ConicalSurface::from_cone(&Cone::new(axcone, alpha, rad)?)))))
            }
            Surface::Cone(co) => {
                let co1 = co.cone()?;
                let (Some(_), Some(testdir)) = (along(neutral_plane.axis().direction()), along(co1.axis().direction()))
                else {
                    return Ok(None);
                };
                let i2s = QuadQuadGeo::pln_cone(neutral_plane, &co1, precision::angular(), precision::confusion());
                if !i2s.is_done() || i2s.type_inter()? != ResultType::Circle {
                    return Ok(None);
                }
                let axcone = *co1.position();
                let circle = i2s.circle(1)?;
                if angle.abs() <= precision::angular() {
                    let cyl = Cylinder::new(axcone, circle.radius())?;
                    return Ok(Some(Arc::new(Surface::Cylinder(CylindricalSurface::from_cylinder(&cyl)))));
                }
                let alpha = if turned(&axcone) { -angle } else { angle };
                let (rad, alpha) = cone(co1.axis(), circle.location(), circle.radius(), alpha, testdir);
                if (alpha - co1.semi_angle()).abs() < precision::angular() {
                    return Ok(Some(s.clone()));
                }
                Ok(Some(Arc::new(Surface::Cone(ConicalSurface::from_cone(&Cone::new(axcone, alpha, rad)?)))))
            }
            _ => Ok(None),
        }
    }

    /// `Draft_Modification::NewCurve`: the edge of a tilted face to a tangent one, tilted with it, or nothing.
    /// `new_curve` is the method of the base class; C++ does not read its argument `Flag`.
    pub fn compute_new_curve(
        c: &HCurve,
        s: &HSurface,
        ori_s: Orientation,
        direction: &Dir,
        angle: f64,
        neutral_plane: &Pln,
    ) -> Result<Option<HCurve>> {
        if let Surface::Plane(p) = s.as_ref() {
            let Some((axe, theta)) = find_rotation(&p.pln(), ori_s, direction, angle, neutral_plane)? else {
                return Ok(None);
            };
            if theta.abs() <= precision::angular() {
                return Ok(Some(c.clone()));
            }
            let mut new_c = c.as_ref().clone();
            new_c.rotate(&axe, theta)?;
            return Ok(Some(Arc::new(new_c)));
        }
        let Curve::Line(l) = c.as_ref() else {
            return Ok(None);
        };
        let lin = l.lin();
        let mut norm = match s.as_ref() {
            Surface::Cylinder(cy) => {
                let cy = cy.cylinder();
                let (u, v) = elslib::parameters_cylinder(&cy, lin.location());
                let (_, d1u, d1v) = elslib::d1_cylinder(u, v, &cy);
                Dir::from_vec(d1u.crossed(&d1v))?
            }
            Surface::Cone(co) => {
                let co = co.cone()?;
                let (u, v) = elslib::parameters_cone(&co, lin.location());
                let (_, d1u, d1v) = elslib::d1_cone(u, v, &co);
                Dir::from_vec(d1u.crossed(&d1v))?
            }
            _ => Dir::default(),
        };
        let ilipl = IntConicQuad::lin_pln(&lin, neutral_plane, precision::angular(), 0.0, 0.0);
        if !ilipl.is_done() || ilipl.nb_points()? == 0 {
            return Ok(None);
        }
        if ori_s == Orientation::Reversed {
            norm.reverse();
        }
        let p = *ilipl.point(1)?;
        let axrot = Ax1::new(p, norm.crossed(direction)?);
        let mut lires = Lin::new(Ax1::new(p, *direction)).rotated(&axrot, angle);
        if lires.direction().dot(lin.direction()) < 0.0 {
            lires.reverse();
        }
        Ok(Some(Arc::new(Curve::Line(Line::from_lin(&lires)))))
    }
}

/// A cylinder or cone with bounds far beyond the face `f`, and not beyond the apex; other surfaces as they are.
fn bounded_around(f: &Face, new_s: HSurface) -> Result<HSurface> {
    if !matches!(new_s.as_ref(), Surface::Cylinder(_) | Surface::Cone(_)) {
        return Ok(new_s);
    }
    let (_, _, mut vmin, mut vmax) = occt_bnd::brep_bnd_lib::uv_bounds(f)?;
    if precision::is_negative_infinite(vmin) || precision::is_positive_infinite(vmax) {
        return Ok(new_s);
    }
    let deltav = 10.0 * (vmax - vmin);
    let v_apex = match new_s.as_ref() {
        Surface::Cone(co) => {
            let co = co.cone()?;
            Some(-co.ref_radius() / co.semi_angle().sin())
        }
        _ => None,
    };
    match v_apex {
        Some(v_apex) if vmin < v_apex && vmax + deltav > v_apex => {
            vmax = v_apex;
            vmin -= 10.0 * (vmax - vmin);
            vmax -= precision::confusion();
        }
        Some(v_apex) if vmin >= v_apex && vmin - deltav < v_apex => {
            vmin = v_apex;
            vmax += 10.0 * (vmax - vmin);
            vmin += precision::confusion();
        }
        _ => {
            vmin -= deltav;
            vmax += deltav;
        }
    }
    trimmed(new_s, 0.0, 2.0 * PI, vmin, vmax)
}

/// The part of `perform` for a crossing of lines and conics: the one nearest to the first vertex `pfv` of the edge.
/// `d1fv`: the tangent of the edge there; `plv`: its last vertex; `detrompeur`: which surface both lie on.
fn nearest_line(
    i2s: &IntSS,
    einf: &mut EdgeInfo,
    s1: &HSurface,
    s2: &HSurface,
    pfv: &Pnt,
    plv: &Pnt,
    d1fv: &Vec3,
    mut detrompeur: i32,
) -> Result<Option<HCurve>> {
    let mut glob2_min = f64::MAX;
    let mut dist2_min = f64::MAX;
    let mut best = None;
    for i in 1..=i2s.nb_lines() {
        let the_curve = GeomAdaptorCurve::new(i2s.line(i)?)?;
        let ext = ExtPC::new(pfv, &the_curve, 1.0e-10)?;
        if !ext.is_done() {
            continue;
        }
        let nb_ext = ext.nb_ext()?;
        let at = |n: i32| -> Result<(f64, f64)> { Ok((ext.square_distance(n)?, ext.point(n)?.parameter())) };
        let mut locpmin = 0.0;
        if nb_ext >= 1 {
            (dist2_min, locpmin) = at(1)?;
        }
        if nb_ext == 2 && dist2_min > precision::square_confusion() {
            // Two points at about the same distance: the one on the side of the last vertex may be meant.
            let (d1_2, d2_2) = (at(1)?.0, at(2)?.0);
            if d1_2 > 1.21 * d2_2 {
                (dist2_min, locpmin) = at(2)?;
            } else if d2_2 > 1.21 * d1_2 {
                (dist2_min, locpmin) = at(1)?;
            } else {
                let new_c = i2s.line(i)?;
                let pfvprim = new_c.d0(at(1)?.1)?;
                let plvprim = new_c.d0(at(2)?.1)?;
                let the_surf = match detrompeur {
                    1 => Some(untrimmed(s1)),
                    2 => Some(untrimmed(s2)),
                    _ => None,
                };
                if let Some(the_surf) = the_surf {
                    // C++ asks for the kind of one surface and always takes the parameters of the second.
                    let on: Option<Box<dyn Fn(&Pnt) -> (f64, f64)>> = match (the_surf.as_ref(), untrimmed(s2).as_ref())
                    {
                        (Surface::Plane(_), Surface::Plane(p)) => {
                            let pl = p.pln();
                            Some(Box::new(move |p| elslib::parameters_pln(&pl, p)))
                        }
                        (Surface::Cylinder(_), Surface::Cylinder(c)) => {
                            let cy = c.cylinder();
                            Some(Box::new(move |p| elslib::parameters_cylinder(&cy, p)))
                        }
                        (Surface::Plane(_) | Surface::Cylinder(_), _) => return Err(NULL),
                        _ => None,
                    };
                    match on {
                        None => detrompeur = 4,
                        Some(on) => {
                            let ((ul, vl), (uf, vf)) = (on(plv), on(pfv));
                            let ((ulprim, vlprim), (ufprim, vfprim)) = (on(&plvprim), on(&pfvprim));
                            let v1 = Vec2d::new(ul - ufprim, vl - vfprim);
                            let norm = Vec2d::new(vf - vfprim, ufprim - uf);
                            let v2 = Vec2d::new(ulprim - ufprim, vlprim - vfprim);
                            if v1.dot(&norm) * v2.dot(&norm) < 0.0 {
                                (dist2_min, locpmin) = at(2)?;
                            }
                        }
                    }
                }
            }
        }
        if nb_ext == 1 || nb_ext > 2 || detrompeur == 4 {
            (dist2_min, locpmin) = at(1)?;
            for j in 2..=nb_ext {
                let (dist2, par) = at(j)?;
                if dist2 < dist2_min {
                    dist2_min = dist2;
                    locpmin = par;
                }
            }
        } else if nb_ext < 1 {
            let (dist1_2, dist2_2, _, _) = ext.trimmed_square_distances();
            if dist1_2 < dist2_2 {
                dist2_min = dist1_2;
                locpmin = the_curve.first_parameter();
            } else {
                dist2_min = dist2_2;
                locpmin = the_curve.last_parameter();
            }
        }
        if dist2_min < glob2_min {
            glob2_min = dist2_min;
            best = Some((i, locpmin));
        }
    }
    let Some((imin, pmin)) = best else {
        return Ok(None);
    };
    let new_c = i2s.line(imin)?.clone();
    let ya_rev = d1fv.dot(&new_c.d1(pmin)?.d1) < 0.0;
    let turn = |c: &HCurve2d| if ya_rev { reversed_2d(c) } else { c.clone() };
    if i2s.has_line_on_s1(imin)? {
        einf.first_pc = i2s.line_on_s1(imin)?.map(turn);
    }
    if i2s.has_line_on_s2(imin)? {
        einf.second_pc = i2s.line_on_s2(imin)?.map(turn);
    }
    Ok(Some(if ya_rev { reversed(&new_c) } else { new_c }))
}

/// The part of `perform` for a crossing of B-splines: the one that begins nearest to the first vertex `pfv` of the
/// edge, glued together with those that go on from it. `d1fv`: the tangent of the edge at `pfv`.
fn glued_line(i2s: &IntSS, s1: &HSurface, pfv: &Pnt, d1fv: &Vec3) -> Result<Option<HCurve>> {
    let begin = |c: &HCurve| c.value(c.first_parameter());
    let end = |c: &HCurve| c.value(c.last_parameter());
    let mut lines = (1..=i2s.nb_lines()).map(|i| Ok(i2s.line(i)?.clone())).collect::<Result<Vec<HCurve>>>()?;
    // On a cylinder or cone a line that begins at the seam goes first.
    let mut candidates = Vec::new();
    if matches!(s1.as_ref(), Surface::Cylinder(_) | Surface::Cone(_)) {
        let on_seam = |p: &Pnt| -> Result<bool> {
            let projector = ProjectPointOnSurf::with_tolerance(p, s1, precision::confusion(), ExtAlgo::Grad)?;
            let (u, _) = projector.lower_distance_parameters()?;
            Ok(u.abs() <= precision::confusion() || (u - 2.0 * PI).abs() <= precision::confusion())
        };
        for (i, c) in lines.iter_mut().enumerate() {
            if on_seam(&begin(c)?)? {
                candidates.push(i);
            } else if on_seam(&end(c)?)? {
                *c = reversed(c);
                candidates.push(i);
            }
        }
    }
    if candidates.is_empty() {
        candidates = (0..lines.len()).collect();
    }
    let mut first_curve = candidates.first().copied();
    if candidates.len() > 1 {
        first_curve = None;
        let mut dist_min = precision::infinite();
        for &i in &candidates {
            let dist = begin(&lines[i])?.distance(pfv);
            if dist - dist_min < -precision::confusion() {
                dist_min = dist;
                first_curve = Some(i);
            }
        }
    }
    // C++ reads a null handle here.
    let first_curve = first_curve.ok_or(NULL)?;

    let mut curves: Vec<usize> = (0..lines.len()).filter(|i| *i != first_curve).collect();
    let mut to_glue = Vec::new();
    let mut end_point = end(&lines[first_curve])?;
    loop {
        occt_parallel::tick();
        let mut added = false;
        for k in 0..curves.len() {
            let i = curves[k];
            let (pfirst, plast) = (begin(&lines[i])?, end(&lines[i])?);
            if pfirst.distance(&end_point) <= precision::confusion() {
                end_point = plast;
            } else if plast.distance(&end_point) <= precision::confusion() {
                lines[i] = reversed(&lines[i]);
                end_point = pfirst;
            } else {
                continue;
            }
            to_glue.push(i);
            curves.remove(k);
            added = true;
            break;
        }
        if !added {
            break;
        }
    }

    let spline = |i: usize| match lines[i].as_ref() {
        c @ Curve::BSpline(_) => Ok(c),
        _ => Err(NULL),
    };
    let mut concat = CompCurveToBSplineCurve::with_curve(spline(first_curve)?, ParameterisationType::TgtThetaOver2)?;
    for i in to_glue {
        concat.add(spline(i)?, precision::confusion(), true, true, 0)?;
    }
    let new_c: HCurve = Arc::new(Curve::BSpline(concat.bspline_curve().ok_or(NULL)?.clone()));

    let the_curve = GeomAdaptorCurve::new(&new_c)?;
    let ext = ExtPC::new(pfv, &the_curve, 1.0e-10)?;
    let mut pmin = 0.0;
    let mut dist2_min = f64::MAX;
    for i in 1..=ext.nb_ext()? {
        if ext.is_min(i)? {
            let dist2 = ext.square_distance(i)?;
            if dist2 < dist2_min {
                dist2_min = dist2;
                pmin = ext.point(i)?.parameter();
            }
        }
    }
    let ya_rev = d1fv.dot(&new_c.d1(pmin)?.d1) < 0.0;
    Ok(Some(if ya_rev { reversed(&new_c) } else { new_c }))
}

/// `Choose`: the curve and the surface whose crossing is the new point. Nothing when all edges at the vertex go on into
/// each other.
pub fn choose(
    the_f_map: &IndexedDataMapOfShape<FaceInfo>,
    the_e_map: &mut IndexedDataMapOfShape<EdgeInfo>,
    vtx: &Vertex,
    vinf: &mut VertexInfo,
) -> Result<Option<(GeomAdaptorCurve, GeomAdaptorSurface)>> {
    let edges = vinf.edges();
    // An edge between tangent faces or on a free border; else the first one.
    let mut eref = edges.first().ok_or(Error::Domain("Draft_VertexInfo::Edge"))?;
    for e1 in edges {
        let einf1 = the_e_map.seek(e1).ok_or(MISSING)?;
        if einf1.second_face().is_null()
            || bt::continuity_faces(e1, einf1.first_face(), einf1.second_face()) >= Continuity::G1
        {
            eref = e1;
            break;
        }
    }
    let ac = GeomAdaptorCurve::new(the_e_map.seek(eref).ok_or(MISSING)?.geometry.as_ref().ok_or(NULL)?)?;
    let p = bt::try_pnt(vtx)?;
    let tgref = tangent_at(the_f_map, the_e_map, eref, &p)?;

    // An edge between other faces that leads elsewhere.
    let mut found = None;
    for edg in edges {
        if edg.is_same(eref) {
            continue;
        }
        let einfo = the_e_map.seek(edg).ok_or(MISSING)?;
        if !einfo.second_face().is_null()
            && bt::continuity_faces(edg, einfo.first_face(), einfo.second_face()) <= Continuity::C0
        {
            let tg = tangent_at(the_f_map, the_e_map, edg, &p)?;
            if tg.cross_magnitude(&tgref) > precision::confusion() {
                found = Some(edg);
                break;
            }
        }
    }
    let Some(edg) = found else {
        return Ok(None);
    };
    let einf = the_e_map.seek(eref).ok_or(MISSING)?;
    let einf2 = the_e_map.seek(edg).ok_or(MISSING)?;
    let first = einf2.first_face();
    let shared =
        first.is_same(einf.first_face()) || !einf.second_face().is_null() && first.is_same(einf.second_face());
    let f = if shared { einf2.second_face() } else { first };
    let s = the_f_map.seek(f).ok_or(MISSING)?.geometry.as_ref().ok_or(NULL)?;
    Ok(Some((ac, GeomAdaptorSurface::new(s)?)))
}

/// The tangent of the old curve of the edge at the point.
fn tangent_at(
    the_f_map: &IndexedDataMapOfShape<FaceInfo>,
    the_e_map: &mut IndexedDataMapOfShape<EdgeInfo>,
    edg: &Edge,
    p: &Pnt,
) -> Result<Vec3> {
    let c = curve_of(edg)?;
    let (mut prm, done) = parameter(&c, p)?;
    if done != 0 {
        prm = smart_parameter_of(the_f_map, the_e_map, edg, p, done)?;
    }
    Ok(c.d1(prm)?.d1)
}

/// `Parameter`: the parameter of the point on the curve, and `done`: 0, or when no point of the curve is nearest, the
/// end that is: -1 the first, 1 the last.
pub fn parameter(c: &HCurve, p: &Pnt) -> Result<(f64, i32)> {
    // The end of a circle or ellipse is its beginning.
    let round = |param: f64| {
        if (2.0 * PI - param).abs() <= occt_math::poly::epsilon(2.0 * PI) {
            0.0
        } else {
            param
        }
    };
    let cbase = untrimmed_curve(c);
    Ok(match cbase.as_ref() {
        Curve::Line(l) => (elclib::parameter_lin(&l.lin(), p), 0),
        Curve::Circle(x) => (round(elclib::parameter_circ(&x.circ(), p)), 0),
        Curve::Ellipse(x) => (round(elclib::parameter_elips(&x.elips()?, p)), 0),
        Curve::Parabola(x) => (elclib::parameter_parab(&x.parab(), p), 0),
        Curve::Hyperbola(x) => (elclib::parameter_hypr(&x.hypr()?, p), 0),
        _ => {
            let the_curve = GeomAdaptorCurve::new(c)?;
            let ext = ExtPC::new(p, &the_curve, 1.0e-10)?;
            if !ext.is_done() {
                return Err(Error::NotDone("Draft_Modification_1::Parameter: ExtremaPC not done."));
            }
            let nb_ext = ext.nb_ext()?;
            let mut done = 0;
            let mut param;
            if nb_ext >= 1 {
                let mut dist2_min = ext.square_distance(1)?;
                let mut jmin = 1;
                for j in 2..=nb_ext {
                    let dist2 = ext.square_distance(j)?;
                    if dist2 < dist2_min {
                        dist2_min = dist2;
                        jmin = j;
                    }
                }
                param = ext.point(jmin)?.parameter();
            } else {
                let (dist1_2, dist2_2, _, _) = ext.trimmed_square_distances();
                if dist1_2 < dist2_2 {
                    done = -1;
                    param = the_curve.first_parameter();
                } else {
                    done = 1;
                    param = the_curve.last_parameter();
                }
            }
            if cbase.is_periodic() {
                let per = cbase.period()?;
                if (per - param).abs() <= precision::parametric(precision::confusion()) {
                    param = 0.0;
                }
            }
            (param, done)
        }
    })
}

/// `smart_parameter` for an edge of the map, with its two surfaces.
fn smart_parameter_of(
    the_f_map: &IndexedDataMapOfShape<FaceInfo>,
    the_e_map: &mut IndexedDataMapOfShape<EdgeInfo>,
    edg: &Edge,
    p: &Pnt,
    sign: i32,
) -> Result<f64> {
    let einf = the_e_map.change_seek(edg).ok_or(MISSING)?;
    let surface = |f: &Face| the_f_map.seek(f).ok_or(MISSING)?.geometry.clone().ok_or(NULL);
    let s1 = surface(einf.first_face())?;
    let s2 = surface(einf.second_face())?;
    smart_parameter(einf, bt::tolerance_edge(edg), p, sign, &s1, &s2)
}

/// `SmartParameter`: makes the curve of the edge longer at its first (`sign` = -1) or last end, so that it reaches the
/// point, and gives the parameter of that end.
pub fn smart_parameter(
    einf: &mut EdgeInfo,
    edge_tol: f64,
    pnt: &Pnt,
    sign: i32,
    s1: &HSurface,
    s2: &HSurface,
) -> Result<f64> {
    let tol = precision::confusion();
    let mut etol = edge_tol;
    let the_curve = einf.geometry.clone().ok_or(NULL)?;
    let mut project = |s: &HSurface| -> Result<Option<HCurve2d>> {
        let c;
        (c, etol) = geom_proj_lib::curve2d_range(
            &the_curve,
            the_curve.first_parameter(),
            the_curve.last_parameter(),
            s,
            etol,
        )?;
        Ok(c)
    };
    if einf.first_pc.is_none() {
        einf.first_pc = project(s1)?;
    }
    if einf.second_pc.is_none() {
        einf.second_pc = project(s2)?;
    }

    let (u, v) = ProjectPointOnSurf::new(pnt, s1, ExtAlgo::Grad)?.lower_distance_parameters()?;
    let p2d = Pnt2d::new(u, v);
    let mut new_c2d = einf.first_pc.clone().ok_or(NULL)?;
    if let Curve2d::Trimmed(t) = new_c2d.as_ref() {
        new_c2d = t.basis_curve().clone();
    }
    let projector2d =
        ProjectPointOnCurve2d::init(&p2d, &new_c2d, new_c2d.first_parameter(), new_c2d.last_parameter())?;
    if projector2d.nb_points() == 0 || projector2d.lower_distance()? > tol {
        // Add a straight piece up to the point.
        let b_curve = match new_c2d.as_ref() {
            Curve2d::BSpline(b) => b.clone(),
            c => curve_to_bspline_curve(c, ParameterisationType::TgtThetaOver2)?,
        };
        let at_first = sign == -1;
        let poles =
            if at_first { vec![p2d, b_curve.pole(1)?] } else { vec![b_curve.pole(b_curve.nb_poles())?, p2d] };
        let patch = Curve2d::Bezier(BezierCurve2d::new(poles)?);
        let mut concat =
            CompCurveToBSplineCurve2d::with_curve(&Curve2d::BSpline(b_curve), ParameterisationType::QuasiAngular)?;
        concat.add(&patch, tol, !at_first)?;
        new_c2d = Arc::new(Curve2d::BSpline(concat.bspline_curve().ok_or(NULL)?.clone()));
    }
    einf.first_pc = Some(new_c2d.clone());

    // Lift it to the first surface and project it onto the second.
    let hcur = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::new(&new_c2d)?);
    let cons = CurveAdaptor::from(CurveOnSurface::new(hcur, SurfaceAdaptor::Geom(GeomAdaptorSurface::new(s1)?))?);
    let hsur2 = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(s2)?);
    let projector = CompProjectedCurve::with_tols(&hsur2, &cons, tol, tol)?;
    let (udeb, ufin) = projector.bounds(1)?;
    let projector = Curve2dAdaptor::Other(Box::new(projector));
    let max_seg = 20 + projector.nb_intervals(Cont::C3)?;
    let mut appr = ApproxCurveOnSurface::init(projector, hsur2, udeb, ufin, tol);
    appr.perform(max_seg, 10, Cont::C1, false, false)?;
    einf.second_pc = appr.curve2d().map(|c| Arc::new(Curve2d::BSpline(c.clone())));
    let c3d: HCurve = Arc::new(Curve::BSpline(appr.curve3d().ok_or(NULL)?.clone()));
    let par = if sign == -1 { c3d.first_parameter() } else { c3d.last_parameter() };
    einf.geometry = Some(c3d);
    einf.set_new_geometry(true);
    Ok(par)
}

/// `Orientation`: the orientation the face has in the shape.
pub fn orientation(s: &Shape, f: &Face) -> Orientation {
    Explorer::find(s, ShapeEnum::Face).find(|x| x.is_same(f)).map_or(Orientation::Forward, |x| x.orientation())
}

/// `FindRotation`: the axis and the angle by which the plane `pl` turns to get the draft angle: the line in which it
/// meets the neutral plane. Nothing when there is none.
pub fn find_rotation(
    pl: &Pln,
    oris: Orientation,
    direction: &Dir,
    angle: f64,
    neutral_plane: &Pln,
) -> Result<Option<(Ax1, f64)>> {
    let i2pl = QuadQuadGeo::pln_pln(pl, neutral_plane, precision::angular(), precision::confusion());
    if !i2pl.is_done() || i2pl.type_inter()? != ResultType::Line {
        return Ok(None);
    }
    let li = i2pl.line(1)?;
    let nx = *li.direction();
    let ny = pl.axis().direction().crossed(&nx)?;
    let a = direction.dot(&nx);
    if a.abs() > 1.0 - precision::angular() {
        return Ok(None);
    }
    let mut b = direction.dot(&ny);
    let mut c = direction.dot(pl.axis().direction());
    let direct = pl.position().direct();
    if direct && oris == Orientation::Reversed || !direct && oris == Orientation::Forward {
        b = -b;
        c = -c;
    }
    let denom = (1.0 - a * a).sqrt();
    let sina = angle.sin();
    if denom <= sina.abs() {
        return Ok(None);
    }
    let phi = (b / denom).atan2(c / denom);
    let theta0 = (sina / denom).acos();
    let mut theta = theta0 - phi;
    if theta.cos() < 0.0 {
        theta = -theta0 - phi;
    }
    while theta.abs() > PI {
        occt_parallel::tick();
        theta += PI * if theta < 0.0 { 1.0 } else { -1.0 };
    }
    Ok(Some((*li.position(), theta)))
}
