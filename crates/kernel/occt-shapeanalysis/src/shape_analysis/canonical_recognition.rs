// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeAnalysis_CanonicalRecognition: is a face, a shell, an edge or a wire a plane, a cylinder, a cone, a sphere, a line, a
//! circle or an ellipse within a tolerance, or does an edge or a wire lie on one?

use std::f64::consts::{FRAC_PI_2, PI};

use occt_brepadaptor::{BRepAdaptorCurve, CurveAdaptor};
use occt_brepbuilder2::find_surface::FindSurface;
use occt_brepbuilder2::gcpnts::{AbscissaPoint, QuasiUniformAbscissa};
use occt_geom::{CurveType, GeomAdaptorSurface, SurfaceType};
use occt_gp::{Ax1, Ax2, Ax3, Circ, Cone, Cylinder, Elips, Lin, Pln, Sphere};

use super::curve_to_ana_curve::{curve_to_ana_curve, Goal};
use super::surf_to_ana_surf::{cone_distance2, search, surf_to_ana_surf, LsDist};
use crate::prelude::*;
use crate::Result;

/// The place of an elementary surface and its numbers: the radius, or the angle and the radius of a cone.
#[derive(Clone, Copy, Debug)]
struct Elementary {
    pos: Ax3,
    params: [f64; 2],
}

/// The same for a line, a circle or an ellipse. A line has only the axis.
#[derive(Clone, Copy, Debug)]
struct Conic {
    pos: Ax2,
    params: [f64; 2],
}

pub struct CanonicalRecognition {
    shape: Shape,
    /// GetGap: the largest distance found, -1 before.
    pub gap: f64,
    /// GetStatus: 0 when the last question had an answer, 1 when the shape does not suit it, -1 before.
    pub status: i32,
}

impl CanonicalRecognition {
    pub fn new(s: &Shape) -> Self {
        let mut r = CanonicalRecognition { shape: Shape::default(), gap: -1., status: -1 };
        r.set_shape(s);
        r
    }

    pub fn set_shape(&mut self, s: &Shape) {
        if !s.is_null() && matches!(s.shape_type(), ShapeEnum::Shell | ShapeEnum::Face | ShapeEnum::Wire | ShapeEnum::Edge) {
            self.shape = s.clone();
            self.status = 0;
        } else {
            self.status = 1;
        }
    }

    fn kind(&self) -> ShapeEnum {
        if self.shape.is_null() { ShapeEnum::Shape } else { self.shape.shape_type() }
    }

    /// IsElementarySurf. For an edge or a wire on several surfaces the one nearest to `e` counts.
    fn is_elementary(&mut self, target: SurfaceType, tol: f64, e: &mut Elementary) -> Result<bool> {
        if self.status != 0 {
            return Ok(false);
        }
        let found = match self.kind() {
            ShapeEnum::Face => self.surface_of_face(&as_f(&self.shape.clone()), tol, target)?,
            ShapeEnum::Shell => self.surface_of_shell(tol, target)?,
            ShapeEnum::Edge => {
                let r = self.surface_of_edge(&as_e(&self.shape.clone()), tol, target, e)?;
                self.gap = r.map_or(self.gap, |r| r.gap);
                r
            }
            ShapeEnum::Wire => self.surface_of_wire(tol, target, e)?,
            _ => return Ok(false),
        };
        match found {
            Some(Converted { of_kind: Some(f), .. }) => {
                *e = f;
                Ok(true)
            }
            _ => {
                if found.is_some() || matches!(self.kind(), ShapeEnum::Edge | ShapeEnum::Wire) {
                    self.status = 1;
                }
                Ok(false)
            }
        }
    }

    /// IsPlane. An edge or a wire that lies on no plane may still be flat.
    pub fn is_plane(&mut self, tol: f64, plane: &mut Pln) -> Result<bool> {
        let mut e = Elementary { pos: *plane.position(), params: [0.; 2] };
        if self.is_elementary(SurfaceType::Plane, tol, &mut e)? {
            plane.set_position(e.pos);
            return Ok(true);
        }
        if matches!(self.kind(), ShapeEnum::Edge | ShapeEnum::Wire) {
            let f = FindSurface::new(&self.shape, tol, true, false)?;
            if let Some(Surface::Plane(p)) = f.surface().map(|s| &**s) {
                *plane = p.pln();
                self.gap = f.tolerance_reached();
                self.status = 0;
                return Ok(true);
            }
            self.status = 1;
        }
        Ok(false)
    }

    /// What IsCylinder, IsCone and IsSphere have in common: `r` is the place of the radius among the numbers.
    fn is_round(&mut self, target: SurfaceType, tol: f64, e: &mut Elementary, r: usize) -> Result<bool> {
        if self.is_elementary(target, tol, e)? {
            return Ok(true);
        }
        if e.params[r] > INFINITE || !matches!(self.kind(), ShapeEnum::Edge | ShapeEnum::Wire) {
            return Ok(false);
        }
        let wire = if self.kind() == ShapeEnum::Edge {
            let w = Builder.make_wire();
            Builder.add(&w, &self.shape)?;
            w
        } else {
            as_w(&self.shape)
        };
        self.by_least_squares(&wire, tol, target, e)
    }

    /// IsCylinder. For an edge or a wire the given cylinder is where the search begins.
    pub fn is_cylinder(&mut self, tol: f64, c: &mut Cylinder) -> Result<bool> {
        let mut e = Elementary { pos: *c.position(), params: [c.radius(), 0.] };
        let ok = self.is_round(SurfaceType::Cylinder, tol, &mut e, 0)?;
        if ok {
            *c = Cylinder::new(e.pos, e.params[0])?;
        }
        Ok(ok)
    }

    /// IsCone.
    pub fn is_cone(&mut self, tol: f64, c: &mut Cone) -> Result<bool> {
        let mut e = Elementary { pos: *c.position(), params: [c.semi_angle(), c.ref_radius()] };
        let ok = self.is_round(SurfaceType::Cone, tol, &mut e, 1)?;
        if ok {
            *c = Cone::new_no_check(e.pos, e.params[0], e.params[1]);
        }
        Ok(ok)
    }

    /// IsSphere.
    pub fn is_sphere(&mut self, tol: f64, s: &mut Sphere) -> Result<bool> {
        let mut e = Elementary { pos: *s.position(), params: [s.radius(), 0.] };
        let ok = self.is_round(SurfaceType::Sphere, tol, &mut e, 0)?;
        if ok {
            *s = Sphere::new(e.pos, e.params[0])?;
        }
        Ok(ok)
    }

    /// IsConic: all edges of a wire have to be the same.
    fn is_conic(&mut self, target: CurveType, tol: f64) -> Result<Option<Conic>> {
        if self.status != 0 {
            return Ok(None);
        }
        match self.kind() {
            ShapeEnum::Edge => {
                let found = self.curve_of_edge(&as_e(&self.shape.clone()), tol, target)?;
                Ok(self.of_kind(found))
            }
            ShapeEnum::Wire => {
                let edges: Vec<Shape> = TIter::of(&self.shape).collect();
                let Some((first, others)) = edges.split_first() else {
                    self.status = 1;
                    return Ok(None);
                };
                let found = self.curve_of_edge(&as_e(first), tol, target)?;
                let Some(c) = self.of_kind(found) else { return Ok(None) };
                // A curve of another kind leaves the numbers of the curve before it.
                let mut d = Conic { pos: Ax2::default(), params: [0.; 2] };
                for e in others {
                    let Some(found) = self.curve_of_edge(&as_e(e), tol, target)? else { return Ok(None) };
                    d = found.unwrap_or(d);
                    let nb = if target == CurveType::Ellipse { 2 } else { usize::from(target == CurveType::Circle) };
                    let is_near = (0..nb).all(|i| (c.params[i] - d.params[i]).abs() <= tol);
                    let lin_tol = if target == CurveType::Line { INFINITE } else { tol };
                    if !is_near || !is_coaxial(c.pos.axis(), d.pos.axis(), tol, lin_tol) {
                        return Ok(None);
                    }
                }
                Ok(Some(c))
            }
            _ => {
                self.status = 1;
                Ok(None)
            }
        }
    }

    /// SetConicParameters: a curve of another kind is no answer.
    fn of_kind(&mut self, found: Option<Option<Conic>>) -> Option<Conic> {
        if matches!(found, Some(None)) {
            self.status = 1;
        }
        found.flatten()
    }

    pub fn is_line(&mut self, tol: f64) -> Result<Option<Lin>> {
        Ok(self.is_conic(CurveType::Line, tol)?.map(|c| Lin::new(*c.pos.axis())))
    }

    pub fn is_circle(&mut self, tol: f64) -> Result<Option<Circ>> {
        Ok(match self.is_conic(CurveType::Circle, tol)? {
            Some(c) => Some(Circ::new(c.pos, c.params[0])?),
            None => None,
        })
    }

    pub fn is_ellipse(&mut self, tol: f64) -> Result<Option<Elips>> {
        Ok(match self.is_conic(CurveType::Ellipse, tol)? {
            Some(c) => Some(Elips::new(c.pos, c.params[0], c.params[1])?),
            None => None,
        })
    }

    /// GetSurface for a face.
    fn surface_of_face(&mut self, f: &Face, tol: f64, target: SurfaceType) -> Result<Option<Converted>> {
        self.status = 0;
        let (Some(s), loc) = bt::surface(f) else {
            self.status = 1;
            return Ok(None);
        };
        let found = converted(&s, &loc, tol, target)?;
        self.gap = found.map_or(self.gap, |f| f.gap);
        Ok(found)
    }

    /// GetSurface for a shell. OCCT compares the surface of the first face with itself, so the other faces only have to
    /// have an elementary surface.
    fn surface_of_shell(&mut self, tol: f64, target: SurfaceType) -> Result<Option<Converted>> {
        let faces: Vec<Shape> = TIter::of(&self.shape).collect();
        let Some((first, others)) = faces.split_first() else {
            self.status = 1;
            return Ok(None);
        };
        let Some(c) = self.surface_of_face(&as_f(first), tol, target)? else { return Ok(None) };
        for f in others {
            if self.surface_of_face(&as_f(f), tol, target)?.is_none() {
                return Ok(None);
            }
            if let Some(e) = &c.of_kind {
                if !is_same_surface(target, tol, e, e) {
                    return Ok(None);
                }
            }
        }
        Ok(Some(c))
    }

    /// GetSurface for an edge: of the surfaces it has curves on, the one nearest to `near`.
    fn surface_of_edge(&mut self, e: &Edge, tol: f64, target: SurfaceType, near: &Elementary) -> Result<Option<Converted>> {
        let mut found = vec![];
        for j in 1.. {
            let Some((_, Some(s), loc, _, _)) = bt::curve_on_surface_index(e, j) else { break };
            found.extend(converted(&s, &loc, tol, target)?);
        }
        let mut best = None;
        if found.len() == 1 {
            best = found.pop();
        } else {
            let mut least = precision::REAL_LAST;
            // A surface of another kind leaves the numbers of the one before it.
            let mut last = Elementary { pos: Ax3::default(), params: [0.; 2] };
            for f in found {
                last = f.of_kind.unwrap_or(last);
                let d = deviation(target, near, &last);
                if d < least {
                    least = d;
                    best = Some(f);
                }
            }
        }
        if best.is_none() {
            self.status = 1;
        }
        Ok(best)
    }

    /// GetSurface for a wire.
    fn surface_of_wire(&mut self, tol: f64, target: SurfaceType, near: &Elementary) -> Result<Option<Converted>> {
        let edges: Vec<Shape> = TIter::of(&self.shape).collect();
        let Some((first, others)) = edges.split_first() else {
            self.status = 1;
            return Ok(None);
        };
        let Some(c) = self.surface_of_edge(&as_e(first), tol, target, near)?.filter(|_| self.status == 0) else { return Ok(None) };
        let e = c.of_kind.unwrap_or(*near);
        for x in others {
            let Some(f) = self.surface_of_edge(&as_e(x), tol, target, &e)?.filter(|_| self.status == 0) else { return Ok(None) };
            if !is_same_surface(target, tol, &e, &f.of_kind.unwrap_or(e)) {
                return Ok(None);
            }
        }
        self.gap = c.gap;
        Ok(Some(c))
    }

    /// GetCurve: the inner answer is None when the curve became one of another kind.
    fn curve_of_edge(&mut self, e: &Edge, tol: f64, target: CurveType) -> Result<Option<Option<Conic>>> {
        self.status = 0;
        let (Some(c), loc, f, l) = bt::curve(e) else {
            self.status = 1;
            return Ok(None);
        };
        let Some(found) = curve_to_ana_curve(&c, tol, f, l, Goal::Target(target))? else { return Ok(None) };
        let mut c = (*found.curve).clone();
        if !loc.is_identity() {
            c.transform(loc.transformation())?;
        }
        self.gap = found.gap;
        Ok(Some(match &c {
            Curve::Line(l) if target == CurveType::Line => {
                let mut pos = Ax2::default();
                pos.set_axis(l.position())?;
                Some(Conic { pos, params: [0.; 2] })
            }
            Curve::Circle(c) if target == CurveType::Circle => Some(Conic { pos: *c.position(), params: [c.radius(), 0.] }),
            Curve::Ellipse(c) if target == CurveType::Ellipse => Some(Conic { pos: *c.position(), params: [c.major_radius(), c.minor_radius()] }),
            _ => None,
        }))
    }

    /// GetSurfaceByLS: moves the surface so that points along the wire lie nearer.
    fn by_least_squares(&mut self, w: &Wire, tol: f64, target: SurfaceType, e: &mut Elementary) -> Result<bool> {
        let Some(points) = sample_points(w, tol)? else { return Ok(false) };
        self.gap = gap_of(&points, target, e);
        if self.gap <= tol {
            self.status = 0;
            return Ok(true);
        }
        const REL: f64 = 0.2;
        let l = *e.pos.location();
        let dir = *e.pos.direction();
        let (mut f, start, low, upp);
        match target {
            SurfaceType::Sphere | SurfaceType::Cylinder => {
                f = if target == SurfaceType::Sphere { LsDist::Sphere(&points) } else { LsDist::Cylinder(&points, dir) };
                let d = REL * e.params[0];
                start = vec![l.x(), l.y(), l.z(), e.params[0]];
                low = start.iter().map(|x| x - d).collect::<Vec<_>>();
                upp = start.iter().map(|x| x + d).collect::<Vec<_>>();
            }
            SurfaceType::Cone => {
                f = LsDist::Cone(&points, dir);
                let [angle, r] = e.params;
                let mut d = REL * r;
                if d < CONFUSION {
                    d = 0.1;
                }
                let da = REL * angle.abs();
                start = vec![l.x(), l.y(), l.z(), angle, r];
                let mut lo: Vec<f64> = start.iter().map(|x| x - d).collect();
                let mut up: Vec<f64> = start.iter().map(|x| x + d).collect();
                // OCCT widens a positive angle by the step of the radius.
                (lo[3], up[3]) = if angle >= 0. { (angle - da, FRAC_PI_2.min(angle + d)) } else { ((-FRAC_PI_2).max(angle - da), angle + da) };
                (low, upp) = (lo, up);
            }
            _ => return Ok(false),
        }
        let base = *e;
        let mut found = None;
        let place = |x: &[f64]| {
            let mut n = base;
            n.pos.set_location(Pnt::new(x[0], x[1], x[2]));
            n.params = [x[3], x.get(4).copied().unwrap_or(0.)];
            n
        };
        let accept = |x: &[f64], second: bool| {
            let n = place(x);
            let gap = gap_of(&points, target, &n);
            found = Some((n, gap, second));
            gap <= tol
        };
        let across = |x: &[f64]| (target != SurfaceType::Sphere).then(|| *Pln::from_pnt_dir(*place(x).pos.location(), dir).position());
        search(&mut f, &low, &upp, accept, across);
        let Some((n, gap, second)) = found else { return Ok(false) };
        *e = n;
        self.gap = gap;
        self.status = i32::from(gap > tol && !second);
        Ok(gap <= tol)
    }
}

/// The elementary surface that a surface is, moved to its place.
#[derive(Clone, Copy, Debug)]
struct Converted {
    /// None when it is of another kind than the wanted one.
    of_kind: Option<Elementary>,
    gap: f64,
}

fn converted(s: &HSurface, loc: &Location, tol: f64, target: SurfaceType) -> Result<Option<Converted>> {
    let found = surf_to_ana_surf(s, tol, Goal::Target(target))?;
    let Some(new) = found.surface else { return Ok(None) };
    let mut new = (*new).clone();
    if !loc.is_identity() {
        new.transform(loc.transformation())?;
    }
    let a = GeomAdaptorSurface::new(&std::sync::Arc::new(new))?;
    let of_kind = if a.get_type() != target {
        None
    } else {
        match target {
            SurfaceType::Plane => Some((*a.plane()?.position(), [0.; 2])),
            SurfaceType::Cylinder => {
                let c = a.cylinder()?;
                Some((*c.position(), [c.radius(), 0.]))
            }
            SurfaceType::Cone => {
                let c = a.cone()?;
                Some((*c.position(), [c.semi_angle(), c.ref_radius()]))
            }
            SurfaceType::Sphere => {
                let c = a.sphere()?;
                Some((*c.position(), [c.radius(), 0.]))
            }
            _ => None,
        }
    };
    Ok(Some(Converted { of_kind: of_kind.map(|(pos, params)| Elementary { pos, params }), gap: found.gap }))
}

fn is_coaxial(a: &Ax1, b: &Ax1, tol: f64, lin_tol: f64) -> bool {
    let ang_tol = tol / (2. * PI);
    a.is_coaxial(b, ang_tol, lin_tol) || a.is_coaxial(&b.reversed(), ang_tol, lin_tol)
}

/// CompareSurfParams.
fn is_same_surface(target: SurfaceType, tol: f64, a: &Elementary, b: &Elementary) -> bool {
    if target != SurfaceType::Plane && (a.params[0] - b.params[0]).abs() > tol {
        return false;
    }
    if target == SurfaceType::Sphere {
        return a.pos.location().square_distance(b.pos.location()) <= tol * tol;
    }
    let lin_tol = if matches!(target, SurfaceType::Cylinder | SurfaceType::Cone) { INFINITE } else { tol };
    if !is_coaxial(a.pos.axis(), b.pos.axis(), tol, lin_tol) {
        return false;
    }
    if target == SurfaceType::Cone {
        let apex = |e: &Elementary| Cone::new_no_check(e.pos, e.params[0], e.params[1]).apex();
        return apex(a).square_distance(&apex(b)) <= tol * tol;
    }
    true
}

/// DeviationSurfParams.
fn deviation(target: SurfaceType, a: &Elementary, b: &Elementary) -> f64 {
    let d = if target == SurfaceType::Plane { 0. } else { (a.params[0] - b.params[0]).abs() };
    d + if target == SurfaceType::Sphere {
        a.pos.location().distance(b.pos.location())
    } else {
        1. - a.pos.direction().dot(b.pos.direction()).abs()
    }
}

/// GetSamplePoints: about a hundred points along the edges.
fn sample_points(w: &Wire, tol: f64) -> Result<Option<Vec<XYZ>>> {
    let len_tol = 1e-3f64.max(tol / 10.);
    let mut curves = vec![];
    let mut total = 0.;
    for e in TIter::of(w) {
        let e = as_e(&e);
        if bt::degenerated(&e) {
            continue;
        }
        let c = CurveAdaptor::BRep(Box::new(BRepAdaptorCurve::new(&e)?));
        let length = AbscissaPoint::length_all(&c, Some(len_tol))?;
        total += length;
        curves.push((c, length));
    }
    if total < tol {
        return Ok(None);
    }
    let mut points = vec![];
    for (c, length) in &curves {
        let nb = ((length / total * 100. + 1.) as i32).max(2);
        let at = QuasiUniformAbscissa::new(c, nb, c.first_parameter(), c.last_parameter())?;
        if !at.is_done() {
            continue;
        }
        for j in 1..=at.nb_points()? {
            points.push(c.d0(at.parameter(j)?)?.xyz());
        }
    }
    Ok((!points.is_empty()).then_some(points))
}

/// GetLSGap.
fn gap_of(points: &[XYZ], target: SurfaceType, e: &Elementary) -> f64 {
    let loc = e.pos.location().xyz();
    let dir = Vec3::from_dir(e.pos.direction());
    let [a, b] = e.params;
    match target {
        SurfaceType::Sphere => points.iter().fold(0., |g: f64, p| g.max((p.subtracted(loc).modulus() - a).abs())),
        SurfaceType::Cylinder => points.iter().fold(0., |g: f64, p| g.max((Vec3::from_xyz(p.subtracted(loc)).crossed(&dir).magnitude() - a).abs())),
        SurfaceType::Cone => points.iter().fold(0., |g: f64, p| g.max(cone_distance2(&e.pos, a, b, p))).sqrt(),
        _ => 0.,
    }
}
