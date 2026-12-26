// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomFill_LocationGuide`: the frame of a trihedron law with a guide; with a section law set by [`LocationGuide::set`]
//! the section is also turned about the tangent until it touches the guide.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_extrema2::curve::AdCurve;
use occt_extrema2::ext_cs::ExtCS;
use occt_geom::{
    BSplineCurve, Curve, GeomAdaptorSurface, GeomCurve, HSurface, Shape, Surface, SurfaceOfRevolution, TrimmedCurve,
};
use occt_gp::elclib::in_period;
use occt_gp::precision::confusion;
use occt_gp::{Ax1, Ax3, Dir, Mat, Pnt, Pnt2d, Trsf, Vec2d, Vec3};
use occt_math::function_set_root::FunctionSetRoot;
use occt_math::Vector;

use crate::location::function_guide::FunctionGuide;
use crate::location::{fuse_law_intervals, fused_intervals, is_not_identity, LocationLaw};
use crate::section::SectionLaw;
use crate::trihedron::guide::in_good_period;
use crate::trihedron::{GuideTrihedronAC, GuideTrihedronPlan, PipeError, TrihedronLaw};
use crate::{Error, Result};

const NB_PTS: usize = 21;
const NULL: Error = Error::NullObject("GeomFill_LocationGuide");

/// `gp_Ax3(gp::Origin(), gp::DZ(), gp::DX())`.
pub(crate) fn fixed_frame() -> Result<Ax3> {
    Ok(Ax3::new(Pnt::new(0.0, 0.0, 0.0), Dir::new(0.0, 0.0, 1.0)?, Dir::new(1.0, 0.0, 0.0)?)?)
}

/// The B-spline curve that a section law gives at `param`.
pub(crate) fn section_at(law: &mut dyn SectionLaw, param: f64) -> Result<Curve> {
    let (nb_poles, nb_knots, deg) = law.section_shape();
    let mut mults = vec![0; nb_knots];
    law.mults(&mut mults);
    let mut knots = vec![0.0; nb_knots];
    law.knots(&mut knots);
    let mut poles = vec![Pnt::default(); nb_poles];
    let mut weights = vec![0.0; nb_poles];
    law.d0(param, &mut poles, &mut weights)?;
    Ok(Curve::BSpline(if law.is_rational() {
        BSplineCurve::new_rational(poles, weights, knots, mults, deg, law.is_u_periodic(), true)?
    } else {
        BSplineCurve::new(poles, knots, mults, deg, law.is_u_periodic())?
    }))
}

/// `GeomFill_TrihedronWithGuide`: one of its two heirs.
pub enum GuideTrihedron {
    Ac(Box<GuideTrihedronAC>),
    Plan(Box<GuideTrihedronPlan>),
}

impl GuideTrihedron {
    fn law(&self) -> &dyn TrihedronLaw {
        match self {
            GuideTrihedron::Ac(l) => l.as_ref(),
            GuideTrihedron::Plan(l) => l.as_ref(),
        }
    }
    fn law_mut(&mut self) -> &mut dyn TrihedronLaw {
        match self {
            GuideTrihedron::Ac(l) => l.as_mut(),
            GuideTrihedron::Plan(l) => l.as_mut(),
        }
    }
    pub fn guide(&self) -> &CurveAdaptor {
        match self {
            GuideTrihedron::Ac(l) => l.guide(),
            GuideTrihedron::Plan(l) => l.guide(),
        }
    }
    /// Nothing to do for the law with a plane.
    fn origine(&mut self, or_acr1: f64, or_acr2: f64) {
        if let GuideTrihedron::Ac(l) = self {
            l.origine(or_acr1, or_acr2);
        }
    }
    /// The law with a plane never stores the point: OCCT returns the origin there.
    fn current_point_on_guide(&self) -> Pnt {
        match self {
            GuideTrihedron::Ac(l) => l.current_point_on_guide(),
            GuideTrihedron::Plan(_) => Pnt::new(0.0, 0.0, 0.0),
        }
    }
    fn copy(&self) -> Result<Self> {
        Ok(match self {
            GuideTrihedron::Ac(l) => GuideTrihedron::Ac(Box::new(l.copy()?)),
            GuideTrihedron::Plan(l) => GuideTrihedron::Plan(Box::new(l.copy()?)),
        })
    }
}

pub struct LocationGuide {
    my_law: GuideTrihedron,
    my_guide: CurveAdaptor,
    my_sec: Option<Box<dyn SectionLaw>>,
    my_curve: Option<CurveAdaptor>,
    my_trimmed: Option<CurveAdaptor>,
    /// Along the path: its parameter and the guide's; the angle and the section's parameter.
    my_poles2d: [Vec<Pnt2d>; 2],
    trans: Mat,
    with_trans: bool,
    rotation: bool,
    orig_param1: f64,
    orig_param2: f64,
    uf: f64,
    ul: f64,
    my_first_s: f64,
    my_last_s: f64,
    ratio: f64,
    tol_res: Vector,
    inf: Vector,
    sup: Vector,
    x: Vector,
    my_status: PipeError,
}

impl LocationGuide {
    pub fn new(triedre: GuideTrihedron) -> Result<Self> {
        let mut my_guide = triedre.guide().clone();
        if !my_guide.is_periodic()? {
            let mut f = my_guide.first_parameter();
            let mut l = my_guide.last_parameter();
            let delta = (l - f) / 100.0;
            f -= delta;
            l += delta;
            my_guide = my_guide.trim(f, l, delta * 1.0e-7)?;
        }
        Ok(Self {
            my_law: triedre,
            my_guide,
            my_sec: None,
            my_curve: None,
            my_trimmed: None,
            my_poles2d: [vec![Pnt2d::default(); NB_PTS], vec![Pnt2d::default(); NB_PTS]],
            trans: Mat::IDENTITY,
            with_trans: false,
            rotation: false,
            orig_param1: 0.0,
            orig_param2: 1.0,
            uf: 0.0,
            ul: 0.0,
            my_first_s: -505e77,
            my_last_s: -505e77,
            ratio: 0.0,
            tol_res: Vector::with_value(1, 3, 1.0e-6),
            inf: Vector::with_value(1, 3, 0.0),
            sup: Vector::with_value(1, 3, 0.0),
            x: Vector::with_value(1, 3, 0.0),
            my_status: PipeError::PipeOk,
        })
    }

    pub fn guide(&self) -> &CurveAdaptor {
        &self.my_guide
    }

    /// The path of the law.
    pub fn path(&self) -> Option<&CurveAdaptor> {
        self.my_curve.as_ref()
    }

    /// The curve of a constant section law.
    pub fn section(&self) -> Result<Curve> {
        self.my_sec.as_ref().ok_or(NULL)?.constant_section()
    }

    pub fn set_origine(&mut self, param1: f64, param2: f64) {
        self.orig_param1 = param1;
        self.orig_param2 = param2;
    }

    /// Sets the section law and, with `rotat`, turns it to the guide along the whole path. Returns the last angle.
    pub fn set(&mut self, section: Box<dyn SectionLaw>, rotat: bool, s_first: f64, s_last: f64, prec_angle: f64) -> Result<f64> {
        self.my_status = PipeError::PipeOk;
        self.my_first_s = s_first;
        self.my_last_s = s_last;
        self.ratio = match &self.my_curve {
            None => 0.0,
            Some(c) => (s_last - s_first) / (c.last_parameter() - c.first_parameter()),
        };
        self.my_sec = Some(section);
        if rotat {
            return self.set_rotation(prec_angle);
        }
        self.rotation = false;
        Ok(prec_angle)
    }

    pub fn erase_rotation(&mut self) {
        self.rotation = false;
        if self.my_status == PipeError::ImpossibleContact {
            self.my_status = PipeError::PipeOk;
        }
    }

    fn set_rotation(&mut self, prec_angle: f64) -> Result<f64> {
        let curve = self.my_curve.clone().ok_or(Error::Construction("GeomFill_LocationGuide::The path is not set !!"))?;
        let sec = self.my_sec.as_mut().ok_or(NULL)?.as_mut();
        let rep = fixed_frame()?;
        let mut last_angle = prec_angle;
        let mut old_angle = 0.0;
        let mut cur_angle = prec_angle;
        let f = curve.first_parameter();
        let l = curve.last_parameter();
        let uperiodic = sec.is_u_periodic();
        let delta_g = (self.my_guide.last_parameter() - self.my_guide.first_parameter()) / 5.0;
        let (_, nb_knots, _) = sec.section_shape();
        let (constant, err) = sec.is_constant();
        let const_section = if constant && err <= 1.0e-9 { Some(sec.constant_section()?) } else { None };
        match &const_section {
            Some(c) => {
                self.uf = c.first_parameter();
                self.ul = c.last_parameter();
            }
            None => {
                let mut knots = vec![0.0; nb_knots];
                sec.knots(&mut knots);
                self.uf = knots[0];
                self.ul = knots[nb_knots - 1];
            }
        }
        let (uf, ul) = (self.uf, self.ul);

        let delta = self.my_guide.last_parameter() - self.my_guide.first_parameter();
        self.inf[1] = self.my_guide.first_parameter() - delta / 10.0;
        self.sup[1] = self.my_guide.last_parameter() + delta / 10.0;
        self.inf[2] = -PI;
        self.sup[2] = 3.0 * PI;
        let delta = ul - uf;
        self.inf[3] = uf - delta / 10.0;
        self.sup[3] = ul + delta / 10.0;
        let u_period = if uperiodic { ul - uf } else { 0.0 };
        let guide = AdCurve::new(self.my_guide.clone())?;
        let mut u = 0.0;

        for ii in 1..=NB_PTS {
            let mut t = (NB_PTS - ii) as f64 * f + (ii - 1) as f64 * l;
            t /= (NB_PTS - 1) as f64;
            let p = curve.d0(t)?;
            let Some(t0) = self.my_law.law_mut().d0(t)? else {
                self.my_status = self.my_law.law().error_status();
                return Ok(last_angle);
            };
            let mut d = Dir::from_vec(t0.tangent)?;
            if self.with_trans {
                let mut m = Mat::from_cols(t0.normal.xyz(), t0.binormal.xyz(), t0.tangent.xyz());
                m.multiply(&self.trans);
                d = Dir::from_xyz(m.column(3)?)?;
            }
            let mut transfo = Trsf::default();
            transfo.set_transformation(&Ax3::new(p, d, Dir::from_vec(t0.normal)?)?, &rep);
            let section = match &const_section {
                Some(c) => c.clone(),
                None => {
                    u = self.my_first_s + (t - curve.first_parameter()) * self.ratio;
                    section_at(sec, u)?
                }
            };
            let mut s = Curve::Trimmed(TrimmedCurve::with_defaults(section, uf, ul)?);
            s.transform(&transfo)?;

            let revol: HSurface = Arc::new(Surface::Revolution(SurfaceOfRevolution::new(s, &Ax1::new(p, d))));
            let ga_revol = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&revol)?);
            let dist_mini = ExtCS::new(&guide, &ga_revol, confusion(), confusion())?;
            let the_u;
            let the_v;
            let mut w = 0.0;
            if !dist_mini.is_done() || dist_mini.nb_ext()? == 0 {
                let mut found = None;
                if ii > 1 {
                    // The way out: solve for the crossing, from the last point's answer.
                    self.x[1] = self.my_poles2d[0][ii - 2].y();
                    self.x[2] = self.my_poles2d[1][ii - 2].x();
                    self.x[3] = self.my_poles2d[1][ii - 2].y();
                    let mut e = FunctionGuide::new(sec, &self.my_guide, u)?;
                    e.set_param(&p, t0.tangent.xyz(), t0.normal.xyz())?;
                    let mut result = FunctionSetRoot::with_tolerance(&e, &self.tol_res, 100);
                    result.perform_bounded(&mut e, &self.x, &self.inf, &self.sup, false);
                    if result.is_done() && result.function_set_errors()?.norm() < self.tol_res[1] * self.tol_res[1] {
                        let rr = result.root()?;
                        found = Some((rr[2], rr[3]));
                    }
                }
                let Some((a, b)) = found else {
                    self.my_status = PipeError::ImpossibleContact;
                    return Ok(last_angle);
                };
                the_u = a;
                the_v = b;
            } else {
                let mut min_dist = f64::MAX;
                let mut jref = 0;
                for j in 1..=dist_mini.nb_ext()? {
                    let a_dist = dist_mini.square_distance(j)?;
                    if a_dist < min_dist {
                        min_dist = a_dist;
                        jref = j;
                    }
                }
                let (pc, ps) = dist_mini.points(jref)?;
                (the_u, the_v) = ps.parameter();
                w = pc.parameter();
            }

            // The guide's parameter near the last one.
            if ii > 1 {
                let prev = self.my_poles2d[0][ii - 2].y();
                if (w - prev).abs() > delta_g && self.my_guide.is_periodic()? {
                    in_good_period(prev, self.my_guide.period()?, &mut w);
                }
            }
            let mut angle = the_u;
            if ii > 1 && (angle - old_angle).abs() > PI {
                in_good_period(old_angle, 2.0 * PI, &mut angle);
            }
            let mut v = the_v;
            if ii > 1 && uperiodic {
                in_good_period(self.my_poles2d[1][ii - 2].y(), u_period, &mut v);
            }
            cur_angle = angle;
            self.my_poles2d[0][ii - 1] = Pnt2d::new(t, w);
            self.my_poles2d[1][ii - 1] = Pnt2d::new(angle, v);
            old_angle = angle;
        }
        last_angle = cur_angle;
        self.rotation = true;
        Ok(last_angle)
    }

    fn init_x(&mut self, param: f64) -> Result<()> {
        let p = &self.my_poles2d;
        let (mut ideb, mut ifin) = (0, NB_PTS - 1);
        if param == p[0][ideb].x() {
            ifin = ideb + 1;
        }
        if param == p[0][ifin].x() {
            ideb = ifin - 1;
        }
        while ideb + 1 != ifin {
            occt_parallel::tick();
            let idemi = (ideb + ifin) / 2;
            let valeur = p[0][idemi].x();
            if valeur < param {
                ideb = idemi;
            } else if valeur > param {
                ifin = idemi;
            } else {
                ideb = idemi;
                ifin = ideb + 1;
            }
        }
        let t1 = p[0][ideb].x();
        let t2 = p[0][ifin].x();
        let diff = t2 - t1;
        let (w1, w2) = (p[0][ideb].y(), p[0][ifin].y());
        let (p1, p2) = (p[1][ideb], p[1][ifin]);
        if diff > 1.0e-7 {
            let b = (param - t1) / diff;
            let a = (t2 - param) / diff;
            self.x[1] = a * w1 + b * w2;
            self.x[2] = a * p1.x() + b * p2.x();
            self.x[3] = a * p1.y() + b * p2.y();
        } else {
            self.x[1] = (w1 + w2) / 2.0;
            self.x[2] = (p1.x() + p2.x()) / 2.0;
            self.x[3] = (p1.y() + p2.y()) / 2.0;
        }
        if self.my_guide.is_periodic()? {
            self.x[1] = in_period(self.x[1], self.my_guide.first_parameter(), self.my_guide.last_parameter());
        }
        self.x[2] = in_period(self.x[2], 0.0, 2.0 * PI);
        if self.my_sec.as_ref().ok_or(NULL)?.is_u_periodic() {
            self.x[3] = in_period(self.x[3], self.uf, self.ul);
        }
        Ok(())
    }

    /// Turns the frame `m` at the path's point `p` until the section touches the guide.
    fn turn_to_guide(&mut self, param: f64, p: &Pnt, m: &mut Mat) -> Result<bool> {
        let first = self.my_curve.as_ref().ok_or(NULL)?.first_parameter();
        let u = self.my_first_s + (param - first) * self.ratio;
        self.init_x(param)?;
        let t = m.column(3)?;
        let mut b = m.column(2)?;
        let mut n = m.column(1)?;
        let mut e = FunctionGuide::new(self.my_sec.as_mut().ok_or(NULL)?.as_mut(), &self.my_guide, u)?;
        e.set_param(p, t, n)?;
        let mut result = FunctionSetRoot::with_tolerance(&e, &self.tol_res, 100);
        result.perform_bounded(&mut e, &self.x, &self.inf, &self.sup, false);
        if !result.is_done() {
            self.my_status = PipeError::ImpossibleContact;
            return Ok(false);
        }
        let mut rot = Mat::IDENTITY;
        rot.set_rotation(t, result.root()?[2])?;
        b.multiply_mat(&rot);
        n.multiply_mat(&rot);
        *m = Mat::from_cols(n, b, t);
        Ok(true)
    }

    /// The path's parameters and there the distance from the guide.
    pub fn compute_automatic_law(&mut self) -> Result<(PipeError, Vec<Pnt2d>)> {
        let curve = self.my_curve.clone().ok_or(NULL)?;
        let f = curve.first_parameter();
        let l = curve.last_parameter();
        let mut par_and_rad = vec![Pnt2d::default(); NB_PTS];
        for ii in 1..=NB_PTS {
            let mut t = (NB_PTS - ii) as f64 * f + (ii - 1) as f64 * l;
            t /= (NB_PTS - 1) as f64;
            let p = curve.d0(t)?;
            if self.my_law.law_mut().d0(t)?.is_none() {
                return Ok((self.my_law.law().error_status(), par_and_rad));
            }
            par_and_rad[ii - 1] = Pnt2d::new(t, p.distance(&self.my_law.current_point_on_guide()));
        }
        Ok((PipeError::PipeOk, par_and_rad))
    }
}

impl LocationLaw for LocationGuide {
    fn copy_box(&self) -> Result<Box<dyn LocationLaw>> {
        let mut copy = LocationGuide::new(self.my_law.copy()?)?;
        copy.set_origine(self.orig_param1, self.orig_param2);
        // OCCT: Set(mySec, rotation, ...). A copy has no path yet, so a law that turns cannot be copied.
        match &self.my_sec {
            Some(s) => {
                copy.set(s.copy_box(), self.rotation, self.my_first_s, self.my_last_s, self.my_poles2d[0][0].x())?;
            }
            None => {
                copy.my_first_s = self.my_first_s;
                copy.my_last_s = self.my_last_s;
            }
        }
        copy.set_trsf(&self.trans);
        Ok(Box::new(copy))
    }

    fn as_guide_mut(&mut self) -> Option<&mut LocationGuide> {
        Some(self)
    }

    fn set_curve(&mut self, c: &CurveAdaptor) -> Result<bool> {
        self.my_curve = Some(c.clone());
        self.my_trimmed = Some(c.clone());
        self.my_law.law_mut().set_curve(c)?;
        self.my_law.origine(self.orig_param1, self.orig_param2);
        self.my_status = self.my_law.law().error_status();
        if self.rotation {
            self.set_rotation(self.my_poles2d[0][0].x())?;
        }
        Ok(self.my_status == PipeError::PipeOk)
    }

    fn get_curve(&self) -> Option<&CurveAdaptor> {
        self.my_curve.as_ref()
    }

    fn set_trsf(&mut self, transfo: &Mat) {
        self.trans = *transfo;
        self.with_trans = is_not_identity(transfo);
    }

    fn error_status(&self) -> PipeError {
        self.my_status
    }

    fn d0(&mut self, param: f64) -> Result<Option<(Mat, Vec3)>> {
        let p = self.my_curve.as_ref().ok_or(NULL)?.d0(param)?;
        let v = Vec3::from_xyz(p.xyz());
        let Some(t0) = self.my_law.law_mut().d0(param)? else {
            self.my_status = self.my_law.law().error_status();
            return Ok(None);
        };
        let mut m = Mat::from_cols(t0.normal.xyz(), t0.binormal.xyz(), t0.tangent.xyz());
        if self.with_trans {
            m.multiply(&self.trans);
        }
        if self.rotation && !self.turn_to_guide(param, &p, &mut m)? {
            return Ok(None);
        }
        Ok(Some((m, v)))
    }

    fn d1(&mut self, param: f64, _: &mut [Pnt2d], _: &mut [Vec2d]) -> Result<Option<(Mat, Vec3, Mat, Vec3)>> {
        let c = self.my_curve.as_ref().ok_or(NULL)?.d1(param)?;
        let v = Vec3::from_xyz(c.p.xyz());
        let Some(t1) = self.my_law.law_mut().d1(param)? else {
            self.my_status = self.my_law.law().error_status();
            return Ok(None);
        };
        if self.rotation {
            return Ok(None);
        }
        let mut m = Mat::from_cols(t1.normal.xyz(), t1.binormal.xyz(), t1.tangent.xyz());
        let mut dm = Mat::from_cols(t1.dnormal.xyz(), t1.dbinormal.xyz(), t1.dtangent.xyz());
        if self.with_trans {
            m.multiply(&self.trans);
            dm.multiply(&self.trans);
        }
        Ok(Some((m, v, dm, c.d1)))
    }

    /// As in OCCT the transformation of `set_trsf` is lost here.
    fn d2(
        &mut self,
        param: f64,
        _: &mut [Pnt2d],
        _: &mut [Vec2d],
        _: &mut [Vec2d],
    ) -> Result<Option<(Mat, Vec3, Mat, Vec3, Mat, Vec3)>> {
        let c = self.my_curve.as_ref().ok_or(NULL)?.d2(param)?;
        let v = Vec3::from_xyz(c.p.xyz());
        let Some(t2) = self.my_law.law_mut().d2(param)? else {
            self.my_status = self.my_law.law().error_status();
            return Ok(None);
        };
        if self.rotation {
            return Ok(None);
        }
        let m = Mat::from_cols(t2.normal.xyz(), t2.binormal.xyz(), t2.tangent.xyz());
        let dm = Mat::from_cols(t2.dnormal.xyz(), t2.dbinormal.xyz(), t2.dtangent.xyz());
        let d2m = Mat::from_cols(t2.d2normal.xyz(), t2.d2binormal.xyz(), t2.d2tangent.xyz());
        Ok(Some((m, v, dm, c.d1, d2m, c.d2)))
    }

    fn nb_intervals(&self, s: Shape) -> Result<i32> {
        fuse_law_intervals(self.my_trimmed.as_ref().ok_or(NULL)?, self.my_law.law(), s)
    }

    fn intervals(&self, t: &mut [f64], s: Shape) -> Result<()> {
        fused_intervals(self.my_trimmed.as_ref().ok_or(NULL)?, self.my_law.law(), t, s)
    }

    fn set_interval(&mut self, first: f64, last: f64) -> Result<()> {
        self.my_law.law_mut().set_interval(first, last)?;
        self.my_trimmed = Some(self.my_curve.as_ref().ok_or(NULL)?.trim(first, last, 0.0)?);
        Ok(())
    }

    fn get_interval(&self) -> (f64, f64) {
        self.my_trimmed.as_ref().map_or((0.0, 0.0), |c| (c.first_parameter(), c.last_parameter()))
    }

    fn get_domain(&self) -> (f64, f64) {
        self.my_curve.as_ref().map_or((0.0, 0.0), |c| (c.first_parameter(), c.last_parameter()))
    }

    fn set_tolerance(&mut self, tol3d: f64, _tol2d: f64) {
        self.tol_res[1] = self.my_guide.resolution(tol3d).unwrap_or(self.tol_res[1]);
        self.tol_res[2] = tol3d / 100.0;
        self.tol_res[3] = tol3d / 100.0;
    }

    fn resolution(&self, _index: i32, tol: f64) -> Result<(f64, f64)> {
        Ok((tol / 100.0, tol / 100.0))
    }

    fn get_maximal_norm(&self) -> f64 {
        1.0
    }

    /// As in OCCT the points run on past the path's end: a tenth of it apart, but 22 of them.
    fn get_average_law(&mut self) -> Result<(Mat, Vec3)> {
        let avg = self.my_law.law_mut().get_average_law()?;
        let am = Mat::from_cols(avg.tangent.xyz(), avg.normal.xyz(), avg.binormal.xyz());
        let trimmed = self.my_trimmed.as_ref().ok_or(NULL)?;
        let mut av = Vec3::new(0.0, 0.0, 0.0);
        let delta = (trimmed.last_parameter() - trimmed.first_parameter()) / 10.0;
        let mut u = trimmed.first_parameter();
        for _ in 0..=NB_PTS {
            av += Vec3::from_xyz(trimmed.d0(u)?.xyz());
            u += delta;
        }
        av.divide((NB_PTS + 1) as f64);
        Ok((am, av))
    }

    fn rotation_centre(&self) -> Result<Pnt> {
        Err(Error::NotImplemented("GeomFill_LocationGuide::Rotation"))
    }
}
