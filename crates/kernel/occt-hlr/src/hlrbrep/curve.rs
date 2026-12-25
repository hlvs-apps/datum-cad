// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_Curve`, with `HLRBRep_CurveTool` and `HLRBRep_CLPropsATool`: an edge as the projector sees it, a
//! curve in the plane. A line and an ellipse have a parameter of their own there (`parameter_2d`); every evaluation
//! takes the parameter of the edge.

use crate::hlralgo::{minmax, Projector};
use crate::{Error, Result};
use occt_brepadaptor::BRepAdaptorCurve;
use occt_classify::lprop::{CLPropsBase2d, LPropCurve2d};
use occt_extrema::proj_lib::{project_plane, Elementary};
use occt_geom::{BSplineCurve, CurveType, GeomAdaptorCurve, Shape as Continuity};
use occt_gp::{gp, precision, Ax2d, Circ2d, Dir, Dir2d, Elips2d, Lin, Lin2d, Pln, Pnt, Pnt2d, Vec2d, Vec3};
use occt_int2d::ginter::Conic2d;
use occt_int2d::{proj_find_parameter, InterCurve, ParCurve};
use occt_topo::Edge;
use std::sync::Arc;

/// HLRBRep_Curve
#[derive(Clone)]
pub struct HlrCurve {
    curve: BRepAdaptorCurve,
    typ: CurveType,
    proj: Arc<Projector>,
    ox: f64,
    oz: f64,
    vx: f64,
    vz: f64,
    of: f64,
}

impl Default for HlrCurve {
    fn default() -> Self {
        HlrCurve {
            curve: BRepAdaptorCurve::default(),
            typ: CurveType::OtherCurve,
            proj: Arc::new(Projector::default()),
            ox: 0.0,
            oz: 0.0,
            vx: 0.0,
            vz: 0.0,
            of: 0.0,
        }
    }
}

impl HlrCurve {
    /// Projector(Proj)
    pub fn set_projector(&mut self, p: &Arc<Projector>) {
        self.proj = p.clone();
    }
    /// Curve(E)
    pub fn set_edge(&mut self, e: &Edge) -> Result<()> {
        Ok(self.curve.initialize(e)?)
    }
    /// Curve(), GetCurve()
    pub fn curve(&self) -> &BRepAdaptorCurve {
        &self.curve
    }
    pub fn get_type(&self) -> CurveType {
        self.typ
    }

    fn focus(&self) -> f64 {
        self.proj.focus().unwrap_or(0.0)
    }

    /// Parameter2d(P3d)
    pub fn parameter_2d(&self, p3d: f64) -> f64 {
        match self.typ {
            CurveType::Line if self.proj.perspective() => {
                let fm_oz = self.of - self.oz;
                self.of * p3d * (self.vx * fm_oz + self.ox * self.vz) / (fm_oz * (fm_oz - p3d * self.vz))
            }
            CurveType::Line => p3d * self.vx,
            CurveType::Ellipse => p3d + self.ox,
            _ => p3d,
        }
    }

    /// Parameter3d(P2d)
    pub fn parameter_3d(&self, p2d: f64) -> f64 {
        match self.typ {
            CurveType::Line if self.proj.perspective() => {
                let fm_oz = self.of - self.oz;
                p2d * fm_oz * fm_oz / (fm_oz * (self.of * self.vx + p2d * self.vz) + self.of * self.ox * self.vz)
            }
            CurveType::Line if self.vx <= gp::resolution() => p2d,
            CurveType::Line => p2d / self.vx,
            CurveType::Ellipse => p2d - self.ox,
            _ => p2d,
        }
    }

    /// Update(TotMin, TotMax): finds what the edge looks like from the projector and adds it to the boxes. Returns
    /// how far the curve may bulge out of the points taken for them.
    pub fn update(&mut self, tot_min: &mut [f64; 16], tot_max: &mut [f64; 16]) -> Result<f64> {
        let typ = self.curve.get_type();
        self.typ = CurveType::OtherCurve;
        let persp = self.proj.perspective();
        let trsf = *self.proj.transformation();
        match typ {
            CurveType::Line => self.typ = typ,
            CurveType::Circle if !persp => {
                let circle = self.curve.circle()?;
                let d1 = circle.axis().direction().transformed(&trsf);
                if d1.is_parallel(&Dir::DZ, precision::angular()) {
                    self.typ = CurveType::Circle;
                } else if d1.dot(&Dir::DZ).abs() < precision::angular() * 10.0 {
                    // The minor radius of an ellipse should not be too small.
                    self.typ = CurveType::OtherCurve;
                } else {
                    self.typ = CurveType::Ellipse;
                    let d3 = d1.crossed(&Dir::DZ)?;
                    let d2 = circle.x_axis().direction().transformed(&trsf);
                    self.ox = d3.angle_with_ref(&d2, &d1);
                }
            }
            CurveType::Ellipse if !persp => {
                let d1 = self.curve.ellipse()?.axis().direction().transformed(&trsf);
                if d1.is_parallel(&Dir::DZ, precision::angular()) {
                    self.ox = 0.0;
                    self.typ = CurveType::Ellipse;
                }
            }
            CurveType::BezierCurve => {
                if self.curve.degree()? == 1 {
                    self.typ = CurveType::Line;
                } else if !persp {
                    self.typ = typ;
                }
            }
            CurveType::BSplineCurve if !persp => self.typ = typ,
            _ => {}
        }
        if self.typ == CurveType::Line {
            // The length of the 3D Bezier curve.
            let mut l3d = 1.0;
            let l = if typ == CurveType::Line {
                self.curve.line()?
            } else {
                let c = self.curve.d1(0.0)?;
                l3d = c.p.distance(&self.curve.d0(1.0)?);
                Lin::from_pnt_dir(c.p, Dir::from_vec(c.d1)?)
            };
            let p = l.location().transformed(&trsf);
            let mut v = Vec3::from_dir(l.direction());
            v.transform(&trsf);
            if persp {
                let (mut f, mut vfx) = self.d1_2d(0.0)?;
                // A line that points at the eye has no direction in the plane: the numbers of it are NaN, as in OCCT, and
                // HlrData::update takes the edge for a point.
                vfx.divide(vfx.magnitude());
                self.vx = (vfx.x() * v.x() + vfx.y() * v.y()) * l3d;
                let l = -(vfx.x() * f.x() + vfx.y() * f.y());
                f = Pnt2d::new(f.x() + vfx.x() * l, f.y() + vfx.y() * l);
                self.ox = vfx.x() * (p.x() - f.x()) + vfx.y() * (p.y() - f.y());
                let mut vfz = Vec3::new(-f.x(), -f.y(), self.focus());
                self.of = vfz.magnitude();
                vfz.divide(self.of);
                self.vz = vfz.dot(&v);
                self.vz *= l3d;
                self.oz = vfz.dot(&Vec3::new(p.x() - f.x(), p.y() - f.y(), p.z()));
            } else {
                self.vx = (v.x() * v.x() + v.y() * v.y()).sqrt() * l3d;
            }
        }
        self.update_min_max(tot_min, tot_max)
    }

    /// UpdateMinMax(TotMin, TotMax)
    pub fn update_min_max(&self, tot_min: &mut [f64; 16], tot_max: &mut [f64; 16]) -> Result<f64> {
        const NB_PNT: i32 = 30;
        let mut a = self.curve.first_parameter();
        let b = self.curve.last_parameter();
        let mut tol_min_max = 0.0;
        let mut take = |u: f64| -> Result<[f64; 3]> {
            let (x, y, z) = self.proj.project_xyz(&self.value_3d(u)?);
            minmax::update_min_max(x, y, z, tot_min, tot_max);
            Ok([x, y, z])
        };
        let mut p = take(a)?;
        if self.typ != CurveType::Line {
            let step = (b - a) / (NB_PNT + 1) as f64;
            let mut pb = [0.0; 3];
            for i in 1..=NB_PNT {
                a += step;
                let pa = pb;
                pb = p;
                p = take(a)?;
                if i < 2 {
                    continue;
                }
                let length = |d: [f64; 3]| (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                let d1 = [0, 1, 2].map(|k| p[k] - pa[k]);
                let d2 = [0, 1, 2].map(|k| pb[k] - pa[k]);
                let (dd1, dd2) = (length(d1), length(d2));
                if dd1 > 0.0 && dd2 > 0.0 {
                    let q = (d1[0] * d2[0] + d1[1] * d2[1] + d1[2] * d2[2]) / (dd1 * dd2);
                    let dd1 = length([0, 1, 2].map(|k| pa[k] + q * d1[k] - pb[k]));
                    if dd1 > tol_min_max {
                        tol_min_max = dd1;
                    }
                }
            }
        }
        take(b)?;
        Ok(tol_min_max)
    }

    /// Z(U)
    pub fn z(&self, u: f64) -> Result<f64> {
        Ok(self.curve.d0(u)?.transformed(self.proj.transformation()).z())
    }

    /// Tangent(AtStart, P, D)
    pub fn tangent(&self, at_start: bool) -> Result<(Pnt2d, Dir2d)> {
        let u = if at_start { self.curve.first_parameter() } else { self.curve.last_parameter() };
        let p = self.value_2d(u)?;
        let mut clp = CLPropsBase2d::new(2, occt_math::epsilon(1.0));
        clp.set_parameter(self, u)?;
        Ok((p, clp.tangent(self)?))
    }

    /// Value3D(U)
    pub fn value_3d(&self, u: f64) -> Result<Pnt> {
        Ok(self.curve.d0(u)?)
    }
    /// D1(U, P, V) in space
    pub fn d1_3d(&self, u: f64) -> Result<(Pnt, Vec3)> {
        let d = self.curve.d1(u)?;
        Ok((d.p, d.d1))
    }
    /// D0(U, P)
    pub fn value_2d(&self, u: f64) -> Result<Pnt2d> {
        Ok(self.proj.project_2d(&self.curve.d0(u)?))
    }

    /// D1(U, P, V)
    pub fn d1_2d(&self, u: f64) -> Result<(Pnt2d, Vec2d)> {
        let d = self.curve.d1(u)?;
        if !self.proj.perspective() {
            return Ok(self.proj.project_d1(&d.p, &d.d1));
        }
        let t = self.proj.transformation();
        let p = d.p.transformed(t);
        let mut v = d.d1;
        v.transform(t);
        let f = self.focus();
        let r = 1.0 - p.z() / f;
        let e = v.z() / (f * r * r);
        Ok((Pnt2d::new(p.x() / r, p.y() / r), Vec2d::new(v.x() / r + p.x() * e, v.y() / r + p.y() * e)))
    }

    /// D2(U, P, V1, V2)
    pub fn d2_2d(&self, u: f64) -> Result<(Pnt2d, Vec2d, Vec2d)> {
        let d = self.curve.d2(u)?;
        let t = self.proj.transformation();
        let p = d.p.transformed(t);
        let (mut v1, mut v2) = (d.d1, d.d2);
        v1.transform(t);
        v2.transform(t);
        if !self.proj.perspective() {
            return Ok((Pnt2d::new(p.x(), p.y()), Vec2d::new(v1.x(), v1.y()), Vec2d::new(v2.x(), v2.y())));
        }
        let f = self.focus();
        let r = 1.0 - p.z() / f;
        let q = f * r * r;
        let e = v1.z() / q;
        let c = e * v1.z() / (f * r);
        Ok((
            Pnt2d::new(p.x() / r, p.y() / r),
            Vec2d::new(v1.x() / r + p.x() * e, v1.y() / r + p.y() * e),
            Vec2d::new(
                v2.x() / r + 2.0 * v1.x() * e + p.x() * v2.z() / q + 2.0 * p.x() * c,
                v2.y() / r + 2.0 * v1.y() * e + p.y() * v2.z() / q + 2.0 * p.y() * c,
            ),
        ))
    }

    /// FirstParameter(), in the plane
    pub fn first_parameter_2d(&self) -> f64 {
        self.parameter_2d(self.curve.first_parameter())
    }
    /// LastParameter(), in the plane
    pub fn last_parameter_2d(&self) -> f64 {
        self.parameter_2d(self.curve.last_parameter())
    }

    /// Line()
    pub fn line(&self) -> Result<Lin2d> {
        let (p, v) = self.d1_2d(0.0)?;
        Ok(Lin2d::new(p, Dir2d::from_vec(&v)?))
    }

    /// Circle()
    pub fn circle(&self) -> Result<Circ2d> {
        let c = self.curve.circle()?.transformed(self.proj.transformation());
        Ok(project_plane(&Pln::default(), &Elementary::Circle(c))?.circle()?)
    }

    /// Ellipse()
    pub fn ellipse(&self) -> Result<Elips2d> {
        let t = self.proj.transformation();
        if self.curve.get_type() == CurveType::Ellipse {
            let e = self.curve.ellipse()?.transformed(t);
            return Ok(project_plane(&Pln::default(), &Elementary::Ellipse(e))?.ellipse()?);
        }
        let c = self.curve.circle()?.transformed(t);
        let d1 = *c.axis().direction();
        let d3 = d1.crossed(&Dir::DZ)?;
        let d2 = d1.crossed(&d3)?;
        let rap = (d2.x() * d2.x() + d2.y() * d2.y()).sqrt();
        let d = Dir2d::new(d1.y(), -d1.x())?;
        let p = Pnt2d::new(c.location().x(), c.location().y());
        let mut el = Elips2d::new(&Ax2d::new(p, d), c.radius(), c.radius() * rap, true)?;
        if d1.z() < 0.0 {
            el.reverse();
        }
        Ok(el)
    }

    /// Poles(TP), PolesAndWeights(TP, TW) for a Bezier or B-spline curve of the edge.
    pub fn poles_and_weights(&self) -> Result<(Vec<Pnt2d>, Option<Vec<f64>>)> {
        if self.curve.get_type() == CurveType::BSplineCurve {
            Ok(self.bspline_poles_and_weights(&self.curve.bspline()?))
        } else {
            let b = self.curve.bezier()?;
            Ok((self.transform_poles(b.poles()), b.is_rational().then(|| b.weights())))
        }
    }
    /// Poles(aCurve, TP), PolesAndWeights(aCurve, TP, TW)
    pub fn bspline_poles_and_weights(&self, b: &BSplineCurve) -> (Vec<Pnt2d>, Option<Vec<f64>>) {
        (self.transform_poles(b.poles()), b.is_rational().then(|| b.weights()))
    }
    fn transform_poles(&self, poles: &[Pnt]) -> Vec<Pnt2d> {
        let t = self.proj.transformation();
        poles.iter().map(|p| p.transformed(t)).map(|p| Pnt2d::new(p.x(), p.y())).collect()
    }
}

fn int2d(e: Error) -> occt_int2d::Error {
    match e {
        Error::Int2d(e) => e,
        Error::Geom(e) => occt_int2d::Error::Geom(e),
        Error::Gp(e) => occt_int2d::Error::Gp(e),
        Error::BRepAdaptor(occt_brepadaptor::Error::Geom(e)) => occt_int2d::Error::Geom(e),
        _ => occt_int2d::Error::Construction("HLRBRep_Curve"),
    }
}

/// HLRBRep_CurveTool with HLRBRep_TheProjPCurOfCInter
impl ParCurve for HlrCurve {
    fn value(&self, u: f64) -> occt_int2d::Result<Pnt2d> {
        self.value_2d(u).map_err(int2d)
    }
    fn d1(&self, u: f64) -> occt_int2d::Result<(Pnt2d, Vec2d)> {
        self.d1_2d(u).map_err(int2d)
    }
    fn d2(&self, u: f64, norm: &mut Vec2d) -> occt_int2d::Result<(Pnt2d, Vec2d)> {
        let (p, t, n) = self.d2_2d(u).map_err(int2d)?;
        *norm = n;
        Ok((p, t))
    }
    fn eps_x(&self) -> f64 {
        1.0e-10
    }
    /// NbSamples(C, u1, u2)
    fn nb_samples(&self, u1: f64, u2: f64) -> occt_int2d::Result<i32> {
        let mut nbs = self.plain_nb_samples()?;
        if self.typ == CurveType::BSplineCurve {
            let c = self.curve.geom_curve().curve().ok_or(occt_int2d::Error::Construction("HLRBRep_Curve: no 3D curve"))?;
            let c = GeomAdaptorCurve::with_bounds(c, u1, u2)?;
            nbs = (c.nb_intervals(Continuity::CN)? + 1) * self.degree()?;
        }
        Ok(nbs.clamp(2, 50))
    }
    fn find_parameter(&self, p: &Pnt2d, _tol: f64) -> occt_int2d::Result<f64> {
        proj_find_parameter(self, p, self.first_parameter_2d(), self.last_parameter_2d())
    }
    fn find_parameter_in(&self, p: &Pnt2d, lo: f64, hi: f64, _tol: f64) -> occt_int2d::Result<f64> {
        proj_find_parameter(self, p, lo, hi)
    }
}

impl HlrCurve {
    fn degree(&self) -> occt_int2d::Result<i32> {
        self.curve.degree().map_err(|e| int2d(e.into()))
    }
    fn plain_nb_samples(&self) -> occt_int2d::Result<i32> {
        let err = |e: occt_brepadaptor::Error| int2d(e.into());
        Ok(match self.typ {
            CurveType::Line => 2,
            CurveType::BezierCurve => 3 + self.curve.nb_poles().map_err(err)?,
            CurveType::BSplineCurve => self.curve.nb_knots().map_err(err)? * self.degree()?,
            _ => 10,
        })
    }
}

impl InterCurve for HlrCurve {
    fn get_type(&self) -> CurveType {
        self.typ
    }
    fn first_parameter(&self) -> f64 {
        self.first_parameter_2d()
    }
    fn last_parameter(&self) -> f64 {
        self.last_parameter_2d()
    }
    fn nb_intervals(&self) -> occt_int2d::Result<i32> {
        self.curve.nb_intervals(Continuity::C1).map_err(|e| int2d(e.into()))
    }
    fn intervals(&self) -> occt_int2d::Result<Vec<f64>> {
        self.curve.intervals(Continuity::C1).map_err(|e| int2d(e.into()))
    }
    /// NbSamples(C)
    fn nb_samples_all(&self) -> occt_int2d::Result<i32> {
        Ok(self.plain_nb_samples()?.clamp(2, 50))
    }
    /// HLRBRep_Curve::DN gives a null vector.
    fn dn(&self, _u: f64, _n: i32) -> occt_int2d::Result<Vec2d> {
        Ok(Vec2d::default())
    }
    /// A parabola or hyperbola is never recognised: such an edge is an OtherCurve.
    fn conic(&self) -> occt_int2d::Result<Option<Conic2d>> {
        Ok(match self.typ {
            CurveType::Line => Some(Conic2d::Lin(self.line().map_err(int2d)?)),
            CurveType::Circle => Some(Conic2d::Circ(self.circle().map_err(int2d)?)),
            CurveType::Ellipse => Some(Conic2d::Elips(self.ellipse().map_err(int2d)?)),
            _ => None,
        })
    }
}

/// HLRBRep_CLPropsATool. HLRBRep_Curve::D3 is empty, so a third derivative leaves everything as it was.
impl LPropCurve2d for HlrCurve {
    fn first_parameter(&self) -> f64 {
        self.first_parameter_2d()
    }
    fn last_parameter(&self) -> f64 {
        self.last_parameter_2d()
    }
    fn d0(&self, u: f64) -> occt_classify::Result<Pnt2d> {
        self.value_2d(u).map_err(classify)
    }
    fn derive(&self, u: f64, order: i32, pnt: &mut Pnt2d, deriv: &mut [Vec2d; 3]) -> occt_classify::Result<()> {
        match order {
            0 => *pnt = self.value_2d(u).map_err(classify)?,
            1 => (*pnt, deriv[0]) = self.d1_2d(u).map_err(classify)?,
            2 => (*pnt, deriv[0], deriv[1]) = self.d2_2d(u).map_err(classify)?,
            _ => {}
        }
        Ok(())
    }
}

fn classify(e: Error) -> occt_classify::Error {
    match e {
        Error::Classify(e) => e,
        Error::Geom(e) => occt_classify::Error::Geom(e),
        _ => occt_classify::Error::LPropNotDefined,
    }
}
