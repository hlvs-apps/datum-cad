// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomFill_SectionPlacement`: finds the point of a path where a section belongs, and the motion that brings the
//! section into the path's frame there.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_bnd::bnd_box::BndBox;
use occt_bnd::geom_bnd_lib::add_curve;
use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_extrema::curve_tool::CurveTool;
use occt_extrema::ext_pc::ExtPC;
use occt_extrema2::curve::AdCurve;
use occt_extrema2::ext_cc::ExtCC;
use occt_extrema2::int_cs::HInter;
use occt_geom::{Curve, CurveType, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, HCurve, HSurface, Plane, Surface};
use occt_gp::precision::{angular, confusion, infinite, p_confusion, square_confusion, REAL_SMALL};
use occt_gp::{Ax1, Ax3, Dir, Pnt, Trsf, Vec3};

use crate::geomlib::axe_of_inertia;
use crate::location::LocationLaw;
use crate::{Error, Result};

/// The point at `param` and the unit tangent; higher derivatives stand in for one without length.
fn tangente(path: &CurveAdaptor, param: f64) -> Result<(Pnt, Vec3)> {
    let d = path.d1(param)?;
    let mut tang = d.d1;
    let mut norm = tang.magnitude();
    let mut ii = 2;
    while ii < 12 && norm < confusion() {
        occt_parallel::tick();
        tang = path.dn(param, ii)?;
        norm = tang.magnitude();
        ii += 1;
    }
    if norm > 100.0 * REAL_SMALL {
        tang.divide(norm);
    }
    Ok((d.p, tang))
}

fn penalite(angle: f64, dist: f64) -> f64 {
    let penal = if dist < 1.0 {
        dist.sqrt()
    } else if dist < 2.0 {
        dist * dist
    } else {
        dist + 2.0
    };
    penal + if angle > 1.0e-3 { 1.0 / angle - 2.0 / PI } else { 1.0e3 }
}

fn eval_angle(v1: &Vec3, v2: &Vec3) -> Result<f64> {
    let angle = v1.angle(v2)?;
    Ok(if angle > PI / 2.0 { PI - angle } else { angle })
}

/// The nearest of the extrema and both ends: distance and parameter.
fn dist_mini<C: CurveTool>(ext: &ExtPC<'_, C>, c: &C) -> Result<(f64, f64)> {
    let (dist1, dist2, _, _) = ext.trimmed_square_distances();
    let (mut d2, mut param) = if dist1 < dist2 { (dist1, c.first_parameter()) } else { (dist2, c.last_parameter()) };
    if ext.is_done() {
        for ii in 1..=ext.nb_ext()? {
            if ext.square_distance(ii)? < d2 {
                d2 = ext.square_distance(ii)?;
                param = ext.point(ii)?.parameter();
            }
        }
    }
    Ok((d2.sqrt(), param))
}

/// What is placed.
pub enum Section {
    Point(Pnt),
    Curve(HCurve),
}

pub struct SectionPlacement {
    my_point: Option<Pnt>,
    my_section: Option<HCurve>,
    my_adp_section: GeomAdaptorCurve,
    the_axe: Ax1,
    gabarit: f64,
    isplan: bool,
    sec_param: f64,
    path_param: f64,
    dist: f64,
    angle_max: f64,
}

impl SectionPlacement {
    pub fn new(section: &Section) -> Result<Self> {
        let mut s = Self {
            my_point: None,
            my_section: None,
            my_adp_section: GeomAdaptorCurve::default(),
            the_axe: Ax1::default(),
            gabarit: 0.0,
            isplan: false,
            sec_param: 0.0,
            path_param: 0.0,
            dist: f64::MAX,
            angle_max: 0.0,
        };
        let mut bnd = BndBox::new();
        match section {
            Section::Point(p) => {
                s.my_point = Some(*p);
                s.isplan = true;
                bnd.add_pnt(p);
            }
            Section::Curve(c) => {
                s.my_adp_section = GeomAdaptorCurve::new(c)?;
                s.my_section = Some(c.clone());
                add_curve(&s.my_adp_section, 1.0e-4, &mut bnd).map_err(|_| Error::Failure("GeomFill_SectionPlacement: box"))?;
            }
        }
        let (x0, y0, z0, x1, y1, z1) = bnd.get().map_err(|_| Error::Failure("GeomFill_SectionPlacement: box"))?;
        let (dx, dy, dz) = (x1 - x0, y1 - y0, z1 - z0);
        s.gabarit = (dx * dx + dy * dy + dz * dz).sqrt() / 2.0;
        s.gabarit += confusion();
        if s.my_point.is_none() {
            s.find_plane()?;
        }
        Ok(s)
    }

    /// The axis of the section's plane; of a section without one, its tangent in the middle.
    fn find_plane(&mut self) -> Result<()> {
        let c = &self.my_adp_section;
        let (p, v) = tangente(&CurveAdaptor::Geom(c.clone()), (c.first_parameter() + c.last_parameter()) / 2.0)?;
        self.the_axe = Ax1::new(p, Dir::from_vec(v)?);
        let conic = match c.get_type() {
            CurveType::Circle => Some(*c.circle()?.axis()),
            CurveType::Ellipse => Some(*c.ellipse()?.axis()),
            CurveType::Hyperbola => Some(*c.hyperbola()?.axis()),
            CurveType::Parabola => Some(*c.parabola()?.axis()),
            _ => None,
        };
        if let Some(axis) = conic {
            self.isplan = true;
            self.the_axe = axis;
            return Ok(());
        }
        let nb_poles = match c.get_type() {
            CurveType::Line => 0,
            CurveType::BezierCurve | CurveType::BSplineCurve => c.nb_poles()?,
            _ => 21,
        };
        if nb_poles <= 2 {
            return Ok(());
        }
        let (axe, issing) = axe_of_inertia(&self.sample(nb_poles)?, confusion())?;
        if !issing {
            self.isplan = true;
            self.the_axe = Ax1::new(*axe.location(), *axe.direction());
        }
        Ok(())
    }

    /// Points along the section: ten in every knot span of a B-spline.
    fn sample(&self, nb_poles: i32) -> Result<Vec<Pnt>> {
        let c = &self.my_adp_section;
        let mut first = c.first_parameter();
        let mut last = c.last_parameter();
        if c.is_periodic()? {
            let basis = match c.curve().map(|h| &**h) {
                Some(Curve::Trimmed(t)) => t.basis_curve().clone(),
                _ => c.curve().ok_or(Error::NullObject("GeomFill_SectionPlacement"))?.clone(),
            };
            let ufirst = basis.first_parameter();
            let period = basis.period()?;
            let u1 = ufirst + ((first - ufirst) / period).floor() * period;
            let u2 = u1 + period;
            if (first - u1).abs() <= p_confusion() {
                first = u1;
            }
            if (last - u2).abs() <= p_confusion() {
                last = u2;
            }
        }
        let mut pnts = Vec::new();
        let closed = c.is_closed()?;
        if c.get_type() == CurveType::BSplineCurve {
            const NB_LOCAL_PNTS: i32 = 10;
            let bc = c.bspline()?;
            let knot = |i: i32| bc.knots()[i as usize - 1];
            let (i1, i2) = bc.locate_u(first, confusion(), false);
            let (i3, i4) = bc.locate_u(last, confusion(), false);
            if i1 != i2 {
                let locallast = if knot(i2) < last { knot(i2) } else { last };
                let delta = (locallast - first) / f64::from(NB_LOCAL_PNTS);
                for j in 0..NB_LOCAL_PNTS {
                    pnts.push(c.value(first + f64::from(j) * delta)?);
                }
            }
            for i in i2..i3 {
                let mut t = knot(i);
                let delta = (knot(i + 1) - t) / f64::from(NB_LOCAL_PNTS);
                for _ in 0..NB_LOCAL_PNTS {
                    pnts.push(c.value(t)?);
                    t += delta;
                }
            }
            if i3 != i4 && first < knot(i3) {
                let mut t = knot(i3);
                let delta = (last - t) / f64::from(NB_LOCAL_PNTS);
                for _ in 0..NB_LOCAL_PNTS {
                    pnts.push(c.value(t)?);
                    t += delta;
                }
            }
        } else {
            let delta = (last - first) / f64::from(nb_poles - 1);
            for i in 0..nb_poles - 1 {
                pnts.push(c.value(first + f64::from(i) * delta)?);
            }
        }
        if !closed {
            pnts.push(c.value(last)?);
        }
        Ok(pnts)
    }

    /// Goes to the section's point nearest to `pon_path`.
    fn better_section_point(&mut self, pon_path: &Pnt) -> Result<()> {
        let ext = ExtPC::new(pon_path, &self.my_adp_section, confusion())?;
        if ext.is_done() {
            (self.dist, self.sec_param) = dist_mini(&ext, &self.my_adp_section)?;
        }
        Ok(())
    }

    /// Finds the place on the whole path.
    pub fn perform(&mut self, path: &CurveAdaptor, tol: f64) -> Result<()> {
        const INT_TOL: f64 = 1.0e-5;
        let first = path.first_parameter();
        let last = path.last_parameter();
        let adp = AdCurve::new(path.clone())?;
        if let Some(p) = self.my_point {
            let projector = ExtPC::new(&p, &adp, confusion())?;
            (self.dist, self.path_param) = dist_mini(&projector, &adp)?;
            self.angle_max = PI / 2.0;
            return Ok(());
        }

        self.path_param = first;
        self.sec_param = self.my_adp_section.first_parameter();
        let v_ref = Vec3::from_dir(self.the_axe.direction());
        let (mut pon_path, mut dp1) = tangente(path, self.path_param)?;
        self.dist = pon_path.distance(&self.my_adp_section.value(self.sec_param)?);
        if self.dist > tol {
            self.better_section_point(&pon_path)?;
        }
        self.angle_max = eval_angle(&v_ref, &dp1)?;

        if self.isplan {
            self.angle_max = PI / 2.0 - self.angle_max;
            let centre = *self.the_axe.location();
            let mut dist_center = infinite();
            let v1 = Vec3::from_points(&pon_path, &centre);
            if v1.dot(&v_ref).abs() <= INT_TOL {
                dist_center = v1.magnitude();
            }
            let plast = path.value(last)?;
            let v1 = Vec3::from_xyz(centre.xyz().subtracted(plast.xyz()));
            if v1.dot(&v_ref).abs() <= INT_TOL && v1.magnitude() < dist_center {
                dist_center = v1.magnitude();
                self.path_param = last;
            }

            let plan = Plane::new(Ax3::from_pnt_dir(centre, *self.the_axe.direction()));
            let hs: HSurface = Arc::new(Surface::Plane(plan));
            let inter = HInter::perform(&adp, &SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&hs)?))?;
            if inter.is_done() {
                for p in &inter.points {
                    let a_dist = path.value(p.w)?.distance(&centre);
                    if a_dist < dist_center {
                        dist_center = a_dist;
                        self.path_param = p.w;
                    }
                }
            }
            if !inter.is_done() || inter.points.is_empty() {
                let pln = plan.pln();
                let first_distance = pln.square_distance(&path.value(first)?);
                let last_distance = pln.square_distance(&path.value(last)?);
                if (first_distance.abs() < square_confusion() && last_distance.abs() < square_confusion())
                    || first_distance < last_distance
                {
                    self.path_param = first;
                } else {
                    self.path_param = last;
                    (pon_path, dp1) = tangente(path, self.path_param)?;
                    self.dist = pon_path.distance(&self.my_adp_section.value(self.sec_param)?);
                    if self.dist > tol {
                        self.better_section_point(&pon_path)?;
                    }
                    self.angle_max = PI / 2.0 - eval_angle(&v_ref, &dp1)?;
                }
            }
            return Ok(());
        }

        // Not planar.
        let sec = self.my_adp_section.clone();
        let mut pon_sec = sec.value(self.sec_param)?;
        let ext = ExtPC::new(&pon_path, &sec, confusion())?;
        if ext.is_done() {
            let (distaux, taux) = dist_mini(&ext, &sec)?;
            if distaux < self.dist {
                self.dist = distaux;
                self.sec_param = taux;
            }
        }
        if self.dist <= tol {
            return Ok(());
        }
        let (p, dp1) = tangente(path, last)?;
        let alpha = eval_angle(&v_ref, &dp1)?;
        let ext = ExtPC::new(&p, &sec, confusion())?;
        if ext.is_done() {
            let (distaux, taux) = dist_mini(&ext, &sec)?;
            if self.choix(distaux, alpha) {
                self.dist = distaux;
                self.sec_param = taux;
                self.angle_max = alpha;
                self.path_param = last;
            }
        }
        if self.dist <= tol {
            return Ok(());
        }
        let mut trouve = false;
        let ext = ExtCC::with_ranges(
            &adp,
            &sec,
            first,
            last,
            sec.first_parameter(),
            sec.last_parameter(),
            path.resolution(tol / 100.0)?,
            sec.resolution(tol / 100.0),
        )?;
        if ext.is_done() && !ext.is_parallel()? {
            for ii in 1..=ext.nb_ext()? {
                let distaux = ext.square_distance(ii)?.sqrt();
                let (p1, p2) = ext.points(ii)?;
                let (_, dp1) = tangente(path, p1.parameter())?;
                let alpha = eval_angle(&v_ref, &dp1)?;
                if self.choix(distaux, alpha) {
                    trouve = true;
                    self.dist = distaux;
                    self.path_param = p1.parameter();
                    self.sec_param = p2.parameter();
                    pon_sec = p2.value();
                    self.angle_max = alpha;
                }
            }
        }
        if !trouve {
            let pext = ExtPC::new(&pon_sec, &adp, confusion())?;
            if pext.is_done() {
                let (distaux, taux) = dist_mini(&pext, &adp)?;
                let (_, dp1) = tangente(path, taux)?;
                let alpha = eval_angle(&v_ref, &dp1)?;
                if self.choix(distaux, alpha) {
                    self.dist = distaux;
                    self.angle_max = alpha;
                    self.path_param = taux;
                }
            }
        }
        Ok(())
    }

    /// Takes the place at `param` of the path.
    pub fn perform_at(&mut self, path: &CurveAdaptor, param: f64, tol: f64) -> Result<()> {
        self.path_param = param;
        if let Some(p) = self.my_point {
            self.dist = path.value(self.path_param)?.distance(&p);
            self.angle_max = PI / 2.0;
            return Ok(());
        }
        self.sec_param = self.my_adp_section.first_parameter();
        let v_ref = Vec3::from_dir(self.the_axe.direction());
        let (pon_path, dp1) = tangente(path, self.path_param)?;
        self.dist = pon_path.distance(&self.my_adp_section.value(self.sec_param)?);
        if self.dist > tol {
            self.better_section_point(&pon_path)?;
        }
        self.angle_max = eval_angle(&v_ref, &dp1)?;
        if self.isplan {
            self.angle_max = PI / 2.0 - self.angle_max;
        }
        Ok(())
    }

    pub fn parameter_on_path(&self) -> f64 {
        self.path_param
    }
    pub fn parameter_on_section(&self) -> f64 {
        self.sec_param
    }
    pub fn distance(&self) -> f64 {
        self.dist
    }
    pub fn angle(&self) -> f64 {
        self.angle_max
    }

    /// The motion into the frame of `law` at the place found.
    pub fn transformation(&self, law: &mut dyn LocationLaw, with_translation: bool, with_correction: bool) -> Result<Trsf> {
        let (m, v) = law.d0(self.path_param)?.ok_or(Error::Failure("GeomFill_SectionPlacement: no frame there"))?;
        let paxe = Ax3::new(Pnt::from_xyz(v.xyz()), Dir::from_xyz(m.column(3)?)?, Dir::from_xyz(m.column(1)?)?)?;
        let mut p_section = Pnt::new(0.0, 0.0, 0.0);
        if with_translation || with_correction {
            p_section = match (&self.my_point, &self.my_section) {
                (Some(p), _) => *p,
                (None, Some(c)) => c.value(self.sec_param)?,
                (None, None) => return Err(Error::NullObject("GeomFill_SectionPlacement")),
            };
        }
        let mut rot = Trsf::default();
        if with_correction && self.my_point.is_none() {
            if !self.isplan {
                return Err(Error::Failure("Illegal usage: can't rotate non-planar profile"));
            }
            let profile_normal = *self.the_axe.direction();
            let spine_start_dir = *paxe.direction();
            if !profile_normal.is_parallel(&spine_start_dir, angular()) {
                let dir_axe = profile_normal.crossed(&spine_start_dir)?;
                let angle = profile_normal.angle_with_ref(&spine_start_dir, &dir_axe);
                rot.set_rotation(&Ax1::new(*self.the_axe.location(), dir_axe), angle);
            }
            p_section.transform(&rot);
        }
        let mut p = Pnt::new(0.0, 0.0, 0.0);
        if with_translation {
            let mut c = occt_gp::XYZ::default();
            c.set_linear_form_a1_xyz2(-1.0, p_section.xyz(), v.xyz());
            p = Pnt::from_xyz(c);
        }
        let saxe = Ax3::new(p, Dir::new(0.0, 0.0, 1.0)?, Dir::new(1.0, 0.0, 0.0)?)?;
        let mut tf = Trsf::default();
        tf.set_transformation(&saxe, &paxe);
        if with_correction {
            tf.multiply(&rot);
        }
        Ok(tf)
    }

    /// The section in the frame of the path; `modified` also turns it upright to the path.
    pub fn section(&self, law: &mut dyn LocationLaw, with_translation: bool, modified: bool) -> Result<Curve> {
        let t = self.transformation(law, with_translation, modified)?;
        Ok(self.my_section.as_ref().ok_or(Error::NullObject("GeomFill_SectionPlacement"))?.transformed(&t)?)
    }

    fn choix(&self, dist: f64, angle: f64) -> bool {
        let evoldist = dist - self.dist;
        let evolangle = angle - self.angle_max;
        evoldist < -self.gabarit
            || (evoldist.abs() < self.gabarit
                && (evolangle > 0.5 || penalite(angle, dist / self.gabarit) < penalite(self.angle_max, self.dist / self.gabarit)))
    }
}
