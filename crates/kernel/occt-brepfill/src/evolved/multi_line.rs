// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepFill_MultiLine and BRepFill_ApproxSeewing: the line where two faces of an evolved shape meet, above a bisector
//! of the spine. Each face is known by an iso along the spine and one across it.

use std::sync::Arc;

use occt_approx::bspl_compute_line::ParametrizationType;
use occt_approx::compute_line::ComputeLine;
use occt_approx::line_tool::{MultiLine as Points, MultiPointConstraint};
use occt_extrema2::extrema2d::ProjectPointOnCurve2d;
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{
    BSplineCurve, Curve, CurveType, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, Line, Plane,
    Shape as Continuity, Surface, SurfaceType, TrimmedCurve,
};
use occt_gp::{elclib, precision, Ax3, Dir, Dir2d, Pnt, Pnt2d, Vec2d};
use occt_int2d::GInter;
use occt_projapprox::geom_proj_lib::{curve2d, project_on_plane};
use occt_topo::brep::tool;
use occt_topo::{Edge, Explorer, Face, ShapeEnum};

use crate::{Error, Result};

const EPS: f64 = 5. * precision::confusion();

/// The curve that lies over two faces, in space and on both faces.
pub(super) struct Common {
    pub curve: HCurve,
    pub on_face1: HCurve2d,
    pub on_face2: HCurve2d,
}

/// `Geom_Plane(0, 0, 1, 0)`
pub(super) fn plane_xoy() -> Result<HSurface> {
    Ok(Arc::new(Surface::Plane(Plane::from_coefficients(0., 0., 1., 0.)?)))
}

/// `GeomProjLib::Curve2d(C, Plane)`
pub(super) fn on_plane(c: &HCurve, plane: &HSurface) -> Result<HCurve2d> {
    curve2d(c, plane)?.ok_or(Error::NullObject("GeomProjLib::Curve2d"))
}

/// The curve of an edge in its range, where the edge lies. It is moved also without a location, as in OCCT: this makes
/// the axes of a conic anew, to the last digit.
pub(super) fn placed_curve(e: &Edge) -> Result<HCurve> {
    let (c, loc, f, l) = tool::curve(e);
    let c = Curve::Trimmed(TrimmedCurve::with_defaults(c.ok_or(Error::NullObject("BRep_Tool::Curve"))?, f, l)?);
    Ok(Arc::new(c.transformed(loc.transformation())?))
}

/// `BRep_Tool::Surface(F)`: the surface where the face lies.
pub(super) fn surface_of(f: &Face) -> Result<HSurface> {
    tool::surface_transformed(f)?.ok_or(Error::NullObject("BRep_Tool::Surface"))
}

/// One of the two faces.
struct Side {
    face: Face,
    surface: HSurface,
    /// The iso along the spine, seen from above.
    along: Geom2dAdaptorCurve,
    /// The iso across the spine: its height over its distance to the spine.
    across: Geom2dAdaptorCurve,
    is_iso_u: bool,
    kind: SurfaceType,
}

fn is_iso_u(face: &Face, edge: &Edge) -> Result<bool> {
    let (c, f, _, _) = tool::curve_on_surface(edge, face);
    let c = c.ok_or(Error::Construction("BRepFill_MultiLine : Edge without PCurve"))?;
    let d = Dir2d::from_vec(&c.dn(f, 1)?)?;
    Ok(d.dot(&Dir2d::DX).abs() < d.dot(&Dir2d::DY).abs())
}

/// The bounds of the face in U and in V.
fn uv_bounds(face: &Face) -> ([f64; 2], [f64; 2]) {
    let mut bounds: Option<([f64; 2], [f64; 2])> = None;
    for e in Explorer::find(face, ShapeEnum::Edge) {
        let (p1, p2) = tool::uv_points_face(&Edge::from_shape_unchecked(e), face);
        let u = [p1.x().min(p2.x()), p1.x().max(p2.x())];
        let v = [p1.y().min(p2.y()), p1.y().max(p2.y())];
        bounds = Some(match bounds {
            None => (u, v),
            Some((bu, bv)) => ([bu[0].min(u[0]), bu[1].max(u[1])], [bv[0].min(v[0]), bv[1].max(v[1])]),
        });
    }
    bounds.unwrap_or_default()
}

impl Side {
    /// `inv`: the edge runs against the spine.
    fn new(face: &Face, edge: &Edge, inv: bool) -> Result<Side> {
        let is_iso_u = is_iso_u(face, edge)?;
        let surface = surface_of(face)?;
        let (u, v) = uv_bounds(face);
        let (mut range, mut across_range) = if is_iso_u { (v, u) } else { (u, v) };
        let iso = |t: f64| -> Result<HCurve> { Ok(Arc::new(if is_iso_u { surface.u_iso(t)? } else { surface.v_iso(t)? })) };
        let at_start = !tool::degenerated(edge) && !inv;
        let (first, second) = if at_start { (across_range[0], across_range[1]) } else { (across_range[1], across_range[0]) };
        let mut along = iso(first)?;
        // An iso that is a point does not show the way: the other end is taken.
        let on = GeomAdaptorCurve::new(&along)?;
        if on.get_type() == CurveType::Circle && on.circle()?.radius() < EPS {
            along = iso(second)?;
        }
        let across: HCurve = Arc::new(if is_iso_u { surface.v_iso(v[0])? } else { surface.u_iso(u[0])? });
        for (c, r) in [(&along, &mut range), (&across, &mut across_range)] {
            if c.is_periodic() {
                let (a, b) = elclib::adjust_periodic(c.first_parameter(), c.last_parameter(), precision::p_confusion(), r[0], r[1]);
                *r = [a, b];
            }
        }
        let start = along.d1(range[0])?;
        let upright: HSurface = Arc::new(Surface::Plane(Plane::new(Ax3::new(start.p, Dir::from_vec(start.d1)?, Dir::DZ)?)));
        Ok(Side {
            along: Geom2dAdaptorCurve::with_bounds(&on_plane(&along, &plane_xoy()?)?, range[0], range[1])?,
            across: Geom2dAdaptorCurve::with_bounds(&on_plane(&across, &upright)?, across_range[0], across_range[1])?,
            is_iso_u,
            kind: GeomAdaptorSurface::new(&surface)?.get_type(),
            surface,
            face: face.clone(),
        })
    }

    /// ValueOnFace: the parameters on the face of the point above the bisector at `t`.
    fn value(&self, bis: &Geom2dAdaptorCurve, t: f64) -> Result<Pnt2d> {
        const TOL: f64 = precision::confusion();
        let p = bis.value(t)?;
        let (along, across) = (&self.along, &self.across);
        let (first, last) = (along.first_parameter(), along.last_parameter());
        let curve = along.curve().ok_or(Error::NullObject("Geom2dAdaptor_Curve"))?;
        let ext = ProjectPointOnCurve2d::init(&p, curve, first, last)?;
        let (mut u, mut dist) = (0., precision::infinite());
        if ext.nb_points() != 0 {
            u = ext.lower_distance_parameter()?;
            dist = ext.lower_distance()?;
        }
        // The ends may be nearer.
        let d1 = p.distance(&along.value(first)?);
        let d2 = p.distance(&along.value(last)?);
        if d1 < dist || d2 < dist || (d1 - dist).abs() < EPS || (d2 - dist).abs() < EPS {
            if (d1 - d2).abs() < EPS {
                if along.get_type() != CurveType::Circle {
                    return Err(Error::Construction("BRepFill_MultiLine: ValueOnFace"));
                }
                let circle = along.circle()?;
                let axis = Vec2d::from_dir(circle.x_axis().direction());
                let mut angle = axis.angle(&bis.dn(bis.first_parameter(), 1)?)?;
                if !circle.is_direct() {
                    angle = -angle;
                }
                u = elclib::in_period(angle, first, first + 2. * std::f64::consts::PI);
                dist = circle.radius();
            } else if d1 < d2 {
                dist = d1;
                u = first;
            } else {
                dist = d2;
                u = last;
            }
        }

        let (vf, vl) = (across.first_parameter(), across.last_parameter());
        let (pf, pl) = (across.value(vf)?, across.value(vl)?);
        let v = if (dist - pf.y().abs()).abs() < TOL {
            vf
        } else if (dist - pl.y().abs()).abs() < TOL {
            vl
        } else {
            // The curve may lie on the side of the negative distances.
            if pf.y().min(pl.y()) < -TOL {
                dist = -dist;
            }
            let line: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(0., dist), Dir2d::DX)));
            let mut inter = GInter::new();
            inter.perform(across, &Geom2dAdaptorCurve::new(&line)?, 0., TOL)?;
            if !inter.is_done() {
                return Ok(Pnt2d::new(0., 0.));
            }
            if let Some(p) = inter.points().first() {
                p.param_on_first()
            } else if let Some(seg) = inter.segments().first() {
                let (v1, v2) = (seg.first_point()?.param_on_first(), seg.last_point()?.param_on_first());
                let (p1, p2) = (across.value(v1)?, across.value(v2)?);
                (dist - p1.y()) / (p2.y() - p1.y()) * (v2 - v1) + v1
            } else if (dist - pl.y()).abs() < (dist - pf.y()).abs() {
                vl
            } else {
                vf
            }
        };
        Ok(if self.is_iso_u { Pnt2d::new(v, u) } else { Pnt2d::new(u, v) })
    }

    /// The straight line on the face from `p1` to `p2` along an iso through `middle`, with the parameters `f` to `l`.
    fn iso_line(&self, p1: &Pnt2d, p2: &Pnt2d, middle: &Pnt2d, f: f64, l: f64) -> Result<HCurve2d> {
        let line = if !self.is_iso_u {
            if p1.y() < p2.y() {
                Line2d::from_pnt_dir(Pnt2d::new(middle.x(), p1.y() - f), Dir2d::DY)
            } else {
                Line2d::from_pnt_dir(Pnt2d::new(middle.x(), p1.y() + f), Dir2d::DY.reversed())
            }
        } else if p1.x() < p2.x() {
            Line2d::from_pnt_dir(Pnt2d::new(p1.x() - f, middle.y()), Dir2d::DX)
        } else {
            Line2d::from_pnt_dir(Pnt2d::new(p1.x() + f, middle.y()), Dir2d::DX.reversed())
        };
        Ok(Arc::new(Curve2d::Trimmed(TrimmedCurve2d::with_defaults(Arc::new(Curve2d::Line(line)), f, l)?)))
    }

    fn plane(&self) -> Result<HSurface> {
        let s = match &*self.surface {
            Surface::RectangularTrimmed(t) => t.basis_surface().clone(),
            _ => self.surface.clone(),
        };
        match &*s {
            Surface::Plane(_) => Ok(s),
            _ => Err(Error::NullObject("BRepFill_MultiLine: not a plane")),
        }
    }
}

/// When the line is known without an approximation.
#[derive(Clone, Copy, PartialEq)]
enum Particular {
    No,
    /// A straight bisector upright to the spine: isos of the two faces.
    Isos,
    /// A straight bisector and two planes.
    Planes,
}

/// BRepFill_MultiLine
pub(super) struct MultiLine {
    sides: [Side; 2],
    bis: Geom2dAdaptorCurve,
    particular: Particular,
    pub continuity: Continuity,
}

impl MultiLine {
    pub fn new(faces: [&Face; 2], edges: [&Edge; 2], inv: [bool; 2], bis: &HCurve2d) -> Result<MultiLine> {
        let sides = [Side::new(faces[0], edges[0], inv[0])?, Side::new(faces[1], edges[1], inv[1])?];
        let bis = Geom2dAdaptorCurve::new(bis)?;
        let mut m = MultiLine { sides, bis, particular: Particular::No, continuity: Continuity::C0 };
        if m.bis.get_type() == CurveType::Line {
            let (first, delta) = (m.bis.first_parameter(), m.bis.last_parameter() - m.bis.first_parameter());
            let p1 = m.sides[0].value(&m.bis, first + 0.1 * delta)?;
            let p2 = m.sides[0].value(&m.bis, first + 0.9 * delta)?;
            let moved = if m.sides[0].is_iso_u { p1.y() - p2.y() } else { p1.x() - p2.x() };
            if moved.abs() < EPS {
                m.particular = Particular::Isos;
                m.continuity = Continuity::G1;
            }
            if m.sides.iter().all(|s| s.kind == SurfaceType::Plane) {
                m.particular = Particular::Planes;
            }
        }
        Ok(m)
    }

    /// Curves(Curve, PCurve1, PCurve2) in the particular cases, else BRepFill_ApproxSeewing.
    pub fn curves(&self) -> Result<Common> {
        match self.particular {
            Particular::No => self.approximate(),
            Particular::Isos => self.isos(),
            Particular::Planes => {
                let line = self.bis.line()?;
                let (p, d) = (line.location(), line.direction());
                let line = Arc::new(Curve::Line(Line::from_pnt_dir(Pnt::new(p.x(), p.y(), 0.), Dir::new(d.x(), d.y(), 0.)?)));
                let line: HCurve = Arc::new(Curve::Trimmed(TrimmedCurve::with_defaults(line, self.bis.first_parameter(), self.bis.last_parameter())?));
                let planes = [self.sides[0].plane()?, self.sides[1].plane()?];
                let Surface::Plane(first) = &*planes[0] else {
                    return Err(Error::NullObject("BRepFill_MultiLine: not a plane"));
                };
                let curve = project_on_plane(&line, first.position(), &Dir::DZ, false)?.ok_or(Error::NullObject("GeomProjLib::ProjectOnPlane"))?;
                Ok(Common { on_face1: on_plane(&curve, &planes[0])?, on_face2: on_plane(&curve, &planes[1])?, curve })
            }
        }
    }

    fn isos(&self) -> Result<Common> {
        let (first, last) = (self.bis.first_parameter(), self.bis.last_parameter());
        // The ends can lie on degenerated points; the middle does not.
        let at = |s: &Side| -> Result<[Pnt2d; 3]> { Ok([s.value(&self.bis, first)?, s.value(&self.bis, last)?, s.value(&self.bis, 0.5 * (first + last))?]) };
        let [s1, s2] = &self.sides;
        let [p1, p2, middle] = at(s1)?;
        let (iso, a, b) = if s1.is_iso_u { (s1.surface.v_iso(middle.y())?, p1.x(), p2.x()) } else { (s1.surface.u_iso(middle.x())?, p1.y(), p2.y()) };
        let sense = a < b;
        let (from, to) = if sense { (a, b) } else { (b, a) };
        let curve: HCurve = Arc::new(Curve::Trimmed(TrimmedCurve::new(Arc::new(iso), from, to, sense, true)?));
        let (f, l) = (curve.first_parameter(), curve.last_parameter());
        let on_face1 = s1.iso_line(&p1, &p2, &middle, f, l)?;
        let [p1, p2, middle] = at(s2)?;
        Ok(Common { curve, on_face1, on_face2: s2.iso_line(&p1, &p2, &middle, f, l)? })
    }

    /// Value3dOnF1OnF2
    fn value(&self, t: f64) -> Result<(Pnt, Pnt2d, Pnt2d)> {
        let p1 = self.sides[0].value(&self.bis, t)?;
        let p2 = self.sides[1].value(&self.bis, t)?;
        let (s, l) = tool::surface(&self.sides[0].face);
        let mut p = s.ok_or(Error::NullObject("BRep_Tool::Surface"))?.d0(p1.x(), p1.y())?;
        p.transform(l.transformation());
        Ok((p, p1, p2))
    }

    /// BRepFill_ApproxSeewing: a B-spline through points at equal distances.
    fn approximate(&self) -> Result<Common> {
        const NB: usize = 50;
        let (u1, u2) = (self.bis.first_parameter(), self.bis.last_parameter());
        let du = (u2 - u1) / (2 * NB - 1) as f64;
        let mut lengths = Vec::with_capacity(2 * NB);
        let mut length = 0.;
        let mut before = self.value(u1)?.0;
        for i in 0..2 * NB {
            let u = u1 + i as f64 * du;
            let p = self.value(u)?.0;
            length += before.distance(&p);
            lengths.push((length, u));
            before = p;
        }
        let mut points = Vec::with_capacity(NB);
        points.push(self.value(u1)?);
        let step = length / (NB - 1) as f64;
        let mut wanted = step;
        let mut at = 0;
        for i in 2..NB {
            while lengths.get(at).ok_or(Error::OutOfRange("BRepFill_ApproxSeewing::Perform"))?.0 < wanted {
                occt_parallel::tick();
                at += 1;
            }
            let before = at.checked_sub(1).ok_or(Error::OutOfRange("BRepFill_ApproxSeewing::Perform"))?;
            let ((l0, t0), (l1, t1)) = (lengths[before], lengths[at]);
            let alpha = (wanted - l0) / (l1 - l0);
            points.push(self.value(t0 + alpha * (t1 - t0))?);
            wanted = i as f64 * step;
        }
        points.push(self.value(u2)?);

        let mut line = Points::new(NB as i32)?;
        for (i, (p, p1, p2)) in points.iter().enumerate() {
            line.set_value(i as i32 + 1, MultiPointConstraint::from_points(vec![[p.x(), p.y(), p.z()]], vec![[p1.x(), p1.y()], [p2.x(), p2.y()]]))?;
        }
        let mut fit = ComputeLine::new(4, 8, 1.0e-3, 1.0e-6, 5, true, ParametrizationType::ChordLength, false);
        fit.perform(&line)?;
        let (poles, poles1, poles2, knots, mults, degree): (Vec<Pnt>, Vec<Pnt2d>, Vec<Pnt2d>, _, _, _) = if fit.nb_multi_curves() == 0 {
            // Without an approximation the polygon is taken.
            let step = (u2 - u1) / (NB - 1) as f64;
            let mut knots: Vec<f64> = (0..NB).map(|i| u1 + i as f64 * step).collect();
            knots[NB - 1] = u2;
            let mut mults = vec![1; NB];
            mults[0] = 2;
            mults[NB - 1] = 2;
            (points.iter().map(|p| p.0).collect(), points.iter().map(|p| p.1).collect(), points.iter().map(|p| p.2).collect(), knots, mults, 1)
        } else {
            let s = fit.spline_value()?;
            let flat = |c: i32| s.curve.curve2(c).iter().map(|p| Pnt2d::new(p[0], p[1])).collect();
            let missing = Error::NullObject("AppParCurves_MultiBSpCurve");
            (
                s.curve.curve3(1).iter().map(|p| Pnt::new(p[0], p[1], p[2])).collect(),
                flat(2),
                flat(3),
                s.knots.clone().ok_or(missing.clone())?,
                s.mults.clone().ok_or(missing)?,
                s.degree(),
            )
        };
        Ok(Common {
            curve: Arc::new(Curve::BSpline(BSplineCurve::new(poles, knots.clone(), mults.clone(), degree, false)?)),
            on_face1: Arc::new(Curve2d::BSpline(BSplineCurve2d::new(poles1, knots.clone(), mults.clone(), degree, false)?)),
            on_face2: Arc::new(Curve2d::BSpline(BSplineCurve2d::new(poles2, knots, mults, degree, false)?)),
        })
    }
}
