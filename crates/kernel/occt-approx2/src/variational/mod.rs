// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! AppDef_Variational (ModelingData/TKGeomBase/AppDef/AppDef_Variational.cxx): a smooth B-spline near a row of
//! multipoints. It minimises the distances together with tension, flexion and jerk, moves the parameters of the
//! points and cuts the curve where it has to.

mod criteria;
mod fem;

use std::cell::RefCell;
use std::f64::consts::FRAC_PI_2;
use std::rc::Rc;

use occt_approx::app_par_curves::{Constraint, ConstraintCouple, MultiBSpCurve, MultiCurve, MultiPoint};
use occt_approx::line_tool::{MultiLine, MultiLineTool};
use occt_convert::comp_polynomial::CompPolynomialToPoles;
use occt_geom::Shape;
use occt_gp::{precision, Vec2d, Vec3};
use occt_math::Vector;

use crate::error::{Error, Result};
use crate::plib_hermit_jacobi::HermitJacobi;
use criteria::{HCurve, LinearCriteria};
use fem::{Assembly, Curve};

/// A constraint: the point, from 0, and 0 for a passing point, 1 for a tangent and 2 for a curvature.
#[derive(Clone, Copy, Debug)]
struct Held {
    point: usize,
    kind: usize,
}

/// What a constraint asks of the tangent of one point: two directions across it (the second one only in space) and
/// what of them a curvature is measured with.
#[derive(Clone, Debug, Default)]
struct Across {
    theta: Vec<f64>,
    fthet: Vec<f64>,
}

#[derive(Clone, Debug)]
pub struct Variational {
    ssp: Rc<MultiLine>,
    constraints: Vec<ConstraintCouple>,
    nb_points: usize,
    nb_3d: usize,
    nb_2d: usize,
    dimension: usize,
    /// All coordinates of all points.
    points: Vec<f64>,
    max_degree: i32,
    max_segment: usize,
    nb_iterations: i32,
    tolerance: f64,
    continuity: Shape,
    niv_cont: i32,
    with_min_max: bool,
    with_cutting: bool,
    percent: [f64; 3],
    held: Vec<Held>,
    /// For each constraint the tangents and curvatures: for each point the tangent, then the curvature.
    tab_constraints: Vec<Vec<f64>>,
    across: Vec<Vec<Across>>,
    is_over_constrained: bool,
    is_created: bool,
    is_done: bool,
    criterion: Option<LinearCriteria>,
    parameters: Vec<f64>,
    knots: Vec<f64>,
    curve: MultiBSpCurve,
    /// The sum of the squared distances, and the roots of tension, flexion and jerk.
    criterium: [f64; 4],
    max_error: f64,
    max_error_index: usize,
    average_error: f64,
}

/// The errors of the points: the worst one and its index, the sum of squares and the sum.
#[derive(Clone, Copy, Debug, Default)]
struct Errors {
    point: usize,
    max: f64,
    quadratic: f64,
    average: f64,
}

fn shared(c: Curve) -> HCurve {
    Rc::new(RefCell::new(c))
}

fn sort(v: &mut [f64]) {
    v.sort_by(f64::total_cmp);
}

fn norm(v: &[f64]) -> f64 {
    Vector::from_slice(1, v).norm()
}

fn norm2(v: &[f64]) -> f64 {
    Vector::from_slice(1, v).norm2()
}

fn minus(a: &[f64], b: &[f64]) -> Vec<f64> {
    a.iter().zip(b).map(|(a, b)| a - b).collect()
}

/// A length below which a vector counts as none.
const EPS_NORM: f64 = 1.0e-9;
const EPS_LENGTH: f64 = precision::confusion() * 0.01;

/// The vector divided by its length, or null.
fn unit_or_null(v: &mut [f64]) {
    let n = norm(v);
    v.iter_mut().for_each(|x| *x = if n <= EPS_NORM { 0. } else { *x / n });
}

/// NearIndex: the last parameter that is not above `t`, or the next when it is that near; and on which side of all
/// parameters `t` lies.
fn near_index(t: f64, tab: &[f64], eps: f64) -> (usize, i32) {
    let last = tab.len() - 1;
    if t < tab[0] {
        return (0, -1);
    }
    if t > tab[last] {
        return (last, 1);
    }
    let (mut beg, mut fin) = (0, last);
    while beg + 1 < fin {
        occt_parallel::tick();
        let mid = (beg + fin + 2) / 2 - 1;
        if t >= tab[beg] && t <= tab[mid] {
            fin = mid;
        } else {
            beg = mid;
        }
    }
    (if (t - tab[fin]).abs() < eps { fin } else { beg }, 0)
}

/// GettingKnots: a new knot in each element of the degree `deg`, until there are `max` elements.
fn getting_knots(tab: &[f64], curve: &Curve, deg: usize, max: usize, new: &mut Vec<f64>) {
    const EPS: f64 = 1.0e-12;
    for el in 0..curve.nb_elements() {
        if curve.nb_elements() + new.len() >= max {
            break;
        }
        if curve.degree(el) != deg {
            continue;
        }
        let (a, b) = (curve.knots[el], curve.knots[el + 1]);
        let near = |t: f64, outside: usize| match near_index(t, tab, EPS) {
            (i, 0) => i,
            _ => outside,
        };
        let (i1, i2) = (near(a, 0), near(b, tab.len() - 1));
        new.push(if i2 > i1 {
            let i = (i1 + i2 + 2) / 2 - 1;
            let par = if (i1 + i2) % 2 == 0 { 2. * tab[i] } else { tab[i] + tab[i + 1] };
            (a + b + par) / 4.
        } else {
            (a + b) / 2.
        });
    }
}

/// NotParallel: some vector that is not parallel to `t`.
fn not_parallel(t: &Vec3) -> Option<Vec3> {
    let mut v = *t;
    for step in [Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.), Vec3::new(0., 0., 1.)] {
        v = v.added(&step);
        if v.cross_magnitude(t) > 1.0e-12 {
            return Some(v);
        }
    }
    None
}

/// InitTthetaF for a tangent of two or three coordinates.
fn across(tangent: &[f64], with_curvature: bool) -> Result<Across> {
    let t = Vec3::new(tangent[0], tangent[1], tangent.get(2).copied().unwrap_or(0.));
    let in_space = tangent.len() == 3;
    let v = if in_space { not_parallel(&t) } else { Some(Vec3::new(0., 0., 1.)) };
    let mut a = Across { theta: vec![0.; if in_space { 6 } else { 2 }], fthet: vec![0.; if in_space { 6 } else { 2 }] };
    let Some(v) = v else {
        return Ok(a);
    };
    let theta1 = v.crossed(&t).normalized()?;
    if !in_space {
        a.theta = vec![theta1.x(), theta1.y()];
        if with_curvature {
            let (xx, xy, yy) = (t.x() * t.x(), t.x() * t.y(), t.y() * t.y());
            a.fthet = vec![yy * theta1.x() - xy * theta1.y(), xx * theta1.y() - xy * theta1.x()];
        }
        return Ok(a);
    }
    let theta2 = t.crossed(&theta1).normalized()?;
    a.theta = [theta1, theta2].iter().flat_map(|v| [v.x(), v.y(), v.z()]).collect();
    if with_curvature {
        let (xx, xy, yy) = (t.x() * t.x(), t.x() * t.y(), t.y() * t.y());
        let (xz, yz, zz) = (t.x() * t.z(), t.y() * t.z(), t.z() * t.z());
        let f = |v: &Vec3| {
            [
                (zz + yy) * v.x() - xy * v.y() - xz * v.z(),
                (xx + zz) * v.y() - xy * v.x() - yz * v.z(),
                (xx + yy) * v.z() - xz * v.x() - yz * v.y(),
            ]
        };
        a.fthet = [f(&theta1), f(&theta2)].concat();
    }
    Ok(a)
}

fn niv_cont(c: Shape) -> Result<i32> {
    match c {
        Shape::C0 => Ok(0),
        Shape::C1 => Ok(1),
        Shape::C2 => Ok(2),
        _ => Err(Error::Construction("AppDef_Variational: continuity")),
    }
}

impl Variational {
    /// AppDef_Variational over all points of the line, with the default values of the C++: degree 14, 100 segments,
    /// C2, tolerance 1 for the sum of the errors, cutting, 2 iterations. The constraints name points from 1.
    pub fn new(ssp: &MultiLine, constraints: &[ConstraintCouple]) -> Result<Self> {
        let nb_points = ssp.points.len();
        if nb_points == 0 {
            return Err(Error::Construction("AppDef_Variational: no points"));
        }
        let ssp = Rc::new(ssp.clone());
        let (nb_3d, nb_2d) = (ssp.nb_p3d() as usize, ssp.nb_p2d() as usize);
        let points: Vec<f64> =
            ssp.points.iter().flat_map(|p| p.mp.p3.iter().flatten().chain(p.mp.p2.iter().flatten()).copied()).collect();
        let dimension = 2 * nb_2d + 3 * nb_3d;
        if points.len() != dimension * nb_points {
            return Err(Error::Dimension("AppDef_Variational: points"));
        }
        let mut v = Variational {
            criterion: Some(LinearCriteria::new(ssp.clone(), nb_points)),
            ssp,
            constraints: constraints.to_vec(),
            nb_points,
            nb_3d,
            nb_2d,
            dimension,
            points,
            max_degree: 14,
            max_segment: 100,
            nb_iterations: 2,
            tolerance: 1.,
            continuity: Shape::C2,
            niv_cont: 2,
            with_min_max: false,
            with_cutting: true,
            percent: [0.4, 0.2, 0.4],
            held: Vec::new(),
            tab_constraints: Vec::new(),
            across: Vec::new(),
            is_over_constrained: false,
            is_created: false,
            is_done: false,
            parameters: vec![0.; nb_points],
            knots: vec![0., 1.],
            curve: MultiBSpCurve::default(),
            criterium: [0.; 4],
            max_error: 0.,
            max_error_index: 0,
            average_error: 0.,
        };
        v.init()?;
        Ok(v)
    }

    fn init(&mut self) -> Result<()> {
        const WRONG: Error = Error::Construction("AppDef_Variational::Init");
        self.held.clear();
        self.tab_constraints.clear();
        self.across.clear();
        for c in &self.constraints {
            let kind = match c.constraint {
                Constraint::NoConstraint => continue,
                Constraint::PassPoint => 0,
                Constraint::TangencyPoint => 1,
                Constraint::CurvaturePoint => 2,
            };
            if c.index < 1 || c.index as usize > self.nb_points {
                return Err(WRONG);
            }
            let mut tab = vec![0.; 2 * self.dimension];
            let mut all = Vec::new();
            if kind > 0 {
                let (mut v3, mut v2) = (vec![[0.; 3]; self.nb_3d], vec![[0.; 2]; self.nb_2d]);
                let (mut c3, mut c2) = (v3.clone(), v2.clone());
                if !self.ssp.tangency(c.index, &mut v3, &mut v2) || (kind == 2 && !self.ssp.curvature(c.index, &mut c3, &mut c2)) {
                    return Err(WRONG);
                }
                for (i, (t, c)) in v3.iter().zip(&c3).enumerate() {
                    let t = Vec3::new(t[0], t[1], t[2]).normalized()?;
                    let cv = Vec3::new(c[0], c[1], c[2]);
                    if kind == 2 && !cv.normalized()?.is_normal(&t, precision::angular())? {
                        return Err(WRONG);
                    }
                    let t = [t.x(), t.y(), t.z()];
                    tab[6 * i..6 * i + 6].copy_from_slice(&[t, *c].concat());
                    all.push(across(&t, kind == 2)?);
                }
                for (i, (t, c)) in v2.iter().zip(&c2).enumerate() {
                    let t = Vec2d::new(t[0], t[1]).normalized()?;
                    if kind == 2 && (Vec2d::new(c[0], c[1]).angle(&t)?.abs() - FRAC_PI_2).abs() > precision::angular() {
                        return Err(WRONG);
                    }
                    let t = [t.x(), t.y()];
                    let at = 6 * self.nb_3d + 4 * i;
                    tab[at..at + 4].copy_from_slice(&[t, *c].concat());
                    all.push(across(&t, kind == 2)?);
                }
            }
            self.held.push(Held { point: c.index as usize - 1, kind });
            self.tab_constraints.push(tab);
            self.across.push(all);
        }
        let max_segment = if self.with_cutting { self.max_segment } else { 1 };
        if self.is_too_much(self.max_degree, self.niv_cont, max_segment) {
            self.is_over_constrained = true;
            self.is_created = false;
        } else {
            self.init_smooth_criterion()?;
            self.is_created = true;
        }
        Ok(())
    }

    /// Whether the constraints ask for more than so many segments have.
    fn is_too_much(&self, degree: i32, niv_cont: i32, segments: usize) -> bool {
        let asked: usize = self.held.iter().map(|h| h.kind + 1).sum();
        ((degree - niv_cont) as i64) * (segments as i64) < asked as i64
    }

    pub fn is_created(&self) -> bool {
        self.is_created
    }
    pub fn is_done(&self) -> bool {
        self.is_done
    }
    pub fn is_over_constrained(&self) -> bool {
        self.is_over_constrained
    }

    fn done(&self) -> Result<()> {
        if self.is_done {
            Ok(())
        } else {
            Err(Error::NotDone("AppDef_Variational"))
        }
    }
    pub fn value(&self) -> Result<&MultiBSpCurve> {
        self.done().map(|_| &self.curve)
    }
    pub fn max_error(&self) -> Result<f64> {
        self.done().map(|_| self.max_error)
    }
    /// The point with the largest error, from 1.
    pub fn max_error_index(&self) -> Result<usize> {
        self.done().map(|_| self.max_error_index + 1)
    }
    pub fn quadratic_error(&self) -> Result<f64> {
        self.done().map(|_| self.criterium[0])
    }
    pub fn average_error(&self) -> Result<f64> {
        self.done().map(|_| self.average_error)
    }
    pub fn parameters(&self) -> Result<&[f64]> {
        self.done().map(|_| &self.parameters[..])
    }
    pub fn knots(&self) -> Result<&[f64]> {
        self.done().map(|_| &self.knots[..])
    }
    /// Criterium: the first, second and third order.
    pub fn criterium(&self) -> Result<[f64; 3]> {
        self.done().map(|_| [self.criterium[1], self.criterium[2], self.criterium[3]])
    }

    /// False when the constraints are too many.
    pub fn set_constraints(&mut self, constraints: &[ConstraintCouple]) -> Result<bool> {
        self.constraints = constraints.to_vec();
        self.init()?;
        Ok(!self.is_over_constrained)
    }
    /// False when the constraints need a higher degree; the old one stays then. The same holds for the next ones.
    pub fn set_max_degree(&mut self, degree: i32) -> Result<bool> {
        if self.is_too_much(degree, self.niv_cont, self.max_segment) {
            return Ok(false);
        }
        self.max_degree = degree;
        self.init_smooth_criterion()?;
        Ok(true)
    }
    pub fn set_max_segment(&mut self, nb: usize) -> bool {
        if self.with_cutting && self.is_too_much(self.max_degree, self.niv_cont, nb) {
            return false;
        }
        self.max_segment = nb;
        true
    }
    pub fn set_continuity(&mut self, c: Shape) -> Result<bool> {
        let niv = niv_cont(c)?;
        if self.is_too_much(self.max_degree, niv, self.max_segment) {
            return Ok(false);
        }
        self.continuity = c;
        self.niv_cont = niv;
        self.init_smooth_criterion()?;
        Ok(true)
    }
    /// Whether the tolerance is for the largest error instead of the sum.
    pub fn set_with_min_max(&mut self, min_max: bool) -> Result<()> {
        self.with_min_max = min_max;
        self.init_smooth_criterion()
    }
    pub fn set_with_cutting(&mut self, cutting: bool) -> Result<bool> {
        let segments = if cutting { self.max_segment } else { self.knots.len() };
        if self.is_too_much(self.max_degree, self.niv_cont, segments) {
            return Ok(false);
        }
        self.with_cutting = cutting;
        self.init_smooth_criterion()?;
        Ok(true)
    }
    pub fn set_criterium_weight(&mut self, percent: [f64; 3]) -> Result<()> {
        if percent.iter().any(|&p| p < 0.) {
            return Err(Error::Domain("AppDef_Variational::SetCriteriumWeight"));
        }
        let total = percent[0] + percent[1] + percent[2];
        self.percent = percent.map(|p| p / total);
        self.init_smooth_criterion()
    }
    pub fn set_tolerance(&mut self, tol: f64) -> Result<()> {
        self.tolerance = tol;
        self.init_smooth_criterion()
    }
    pub fn set_nb_iterations(&mut self, nb: i32) {
        self.nb_iterations = nb;
    }

    pub fn approximate(&mut self) -> Result<()> {
        let (true, Some(mut j)) = (self.is_created, self.criterion.take()) else {
            return Err(Error::NotDone("AppDef_Variational::Approximate"));
        };
        let r = self.approximate_with(&mut j);
        self.criterion = Some(j);
        r
    }

    fn approximate_with(&mut self, j: &mut LinearCriteria) -> Result<()> {
        let (mut quadratic, quality) = j.weight();
        let mut curve = j.curve()?.clone();
        let mut distances = vec![0.; self.nb_points];
        self.the_motor(j, quality, &mut curve, &mut distances)?;
        if self.with_min_max && self.tolerance < self.max_error {
            self.adjusting(j, &mut quadratic, quality, &mut curve, &mut distances)?;
        }

        let mut c = curve.borrow_mut();
        let nb = c.nb_elements();
        let sizes: Vec<i32> = (0..nb).map(|i| c.degree(i) as i32 + 1).collect();
        let knots = c.knots.clone();
        // The C++ goes on with knots that fall together and reads behind the arrays.
        if knots.windows(2).any(|k| !(k[0] < k[1])) {
            return Err(Error::Construction("AppDef_Variational::Approximate: knots"));
        }
        let converter = CompPolynomialToPoles::new(
            nb as i32,
            self.niv_cont,
            self.dimension as i32,
            self.max_degree,
            &sizes,
            c.polynom(),
            &vec![[-1., 1.]; nb],
            &knots,
        )?;
        let poles = converter.poles.chunks_exact(self.dimension).map(|p| {
            let (in_space, in_plane) = p.split_at(3 * self.nb_3d);
            MultiPoint {
                p3: in_space.chunks_exact(3).map(|p| [p[0], p[1], p[2]]).collect(),
                p2: in_plane.chunks_exact(2).map(|p| [p[0], p[1]]).collect(),
            }
        });
        self.curve = MultiBSpCurve::from_curve(MultiCurve { poles: poles.collect() }, &converter.knots, &converter.mults);
        self.knots = converter.knots;
        self.is_done = true;
        Ok(())
    }

    /// TheMotor: the curve with the least criterion. Its cut, its parameters and the estimations of the criteria are
    /// made better in turn.
    fn the_motor(&mut self, j: &mut LinearCriteria, quality: f64, curve: &mut HCurve, distances: &mut [f64]) -> Result<()> {
        const BIG: f64 = 1.0e37;
        const SMALLEST: f64 = 1.0e-9;
        const MAX_NB_EST: i32 = 5;
        const DECIMATION: i32 = 4;
        let nb = self.nb_points;
        let nb_f = nb as f64;
        let nb_constraint = self.held.len();
        let (mut old_val, mut old_max) = ([BIG; 3], BIG);
        let mut val;
        let mut err;

        // The least estimations that count.
        let mut e = j.estimation();
        let j2min = (e[0] + 1.0e-8) * 1.0e-6;
        let j_min = [1.0e-8, j2min, j2min];
        for (e, m) in e.iter_mut().zip(j_min) {
            if *e < m {
                *e = m;
            }
        }
        j.set_estimation(e);

        let mut current = curve.clone();
        let mut ti = self.parameters.clone();
        let mut old_ti = ti.clone();
        let mut old = current.clone();
        let mut length = j.est_length;
        let mut old_length = length;
        j.set_curve(&current)?;
        let mut assembly = Assembly::new(j.assembly_table()?);
        let mut is_near;

        'cutting: loop {
            occt_parallel::tick();
            // The estimations are made better until they fit.
            let mut to_estimate = true;
            let mut assemble = true;
            let mut nb_est = 0;
            j.set_curve(&current)?;
            loop {
                occt_parallel::tick();
                let new = self.empty_copy(&current);
                j.set_parameters(&ti);
                let eps_degree = (quality * 0.1).min(length * 0.001);
                self.optimization(j, &mut assembly, assemble, eps_degree, &new, &ti)?;
                assemble = false;
                let icdana;
                (icdana, val) = j.quality_values(j_min)?;
                if icdana > 0 {
                    assemble = true;
                }
                let (max, quadratic, average) = j.error_values()?;
                err = Errors { point: 0, max, quadratic, average };
                is_near = (err.quadratic / nb_f).sqrt() < 2. * quality && self.nb_iterations > 1;
                let mut new_ti = ti.clone();
                if is_near {
                    err = self.project(&new, &ti, &mut new_ti, distances, 2);
                }

                let mut progress = 0;
                let mut count = |yes: bool| progress += i32::from(yes);
                if old_max > quality {
                    count(err.max < 0.95 * old_max);
                    count(err.max < 0.8 * old_max);
                    count(err.max < quality);
                    count(err.max < 0.99 * old_max && err.max < 1.1 * quality);
                }
                count(val[0] < 0.975 * old_val[0]);
                count(val[0] < 0.9 * old_val[0]);
                count(val[1] < 0.95 * old_val[1]);
                count(val[1] < 0.8 * old_val[1]);
                count(val[2] < 0.95 * old_val[2]);
                count(val[2] < 0.8 * old_val[2]);
                if old_val[1] > SMALLEST && old_val[2] > SMALLEST {
                    count(val[1] / old_val[1] + 2. * val[2] / old_val[2] < 2.8);
                }
                if progress < 2 && nb_est == 0 {
                    // The new knots are of no use.
                    val = old_val;
                    length = old_length;
                    current = old;
                    ti = old_ti;
                    break 'cutting;
                }
                old_val = val;
                old_length = length;
                old_max = err.max;
                current = new;
                ti = new_ti;

                nb_est += 1;
                to_estimate &= nb_est < MAX_NB_EST && icdana == 2 && progress > 0;
                if !to_estimate {
                    break;
                }
                if is_near {
                    sort(&mut ti);
                    length = current.borrow_mut().length(0., 1.)?;
                    j.est_length = length;
                    self.acr(&current, &mut ti, DECIMATION)?;
                    assemble = true;
                }
            }

            // Curve and parameters in turn.
            let mut iter = 1;
            let mut to_optimize = iter < self.nb_iterations && is_near;
            while to_optimize {
                occt_parallel::tick();
                iter += 1;
                old_val = val;
                old_max = err.max;
                old_length = length;
                old = current.clone();
                old_ti.clone_from(&ti);
                sort(&mut ti);
                length = current.borrow_mut().length(0., 1.)?;
                j.est_length = length;
                self.acr(&current, &mut ti, DECIMATION)?;

                let new = self.empty_copy(&current);
                j.set_parameters(&ti);
                let eps_degree = (quality * 0.1).min(length * 0.001);
                self.optimization(j, &mut assembly, true, eps_degree, &new, &ti)?;
                current = new.clone();
                (_, val) = j.quality_values(j_min)?;
                let mut new_ti = ti.clone();
                err = self.project(&current, &ti, &mut new_ti, distances, 2);

                let mut worse = 0;
                if nb_constraint < nb {
                    worse += i32::from(err.max > quality && err.max > 1.05 * old_max);
                    worse += i32::from(err.max > quality && err.max > 2. * old_max);
                    worse -= i32::from(old_max > quality && err.max <= 0.5 * old_max);
                }
                let e = j.estimation();
                for i in 0..3 {
                    worse += i32::from(val[i] > e[i] && val[i] > 1.1 * old_val[i]);
                }
                if worse >= 2 {
                    val = old_val;
                    err.max = old_max;
                    length = old_length;
                    current = old.clone();
                    ti.clone_from(&old_ti);
                    to_optimize = false;
                } else {
                    current = new;
                    ti = new_ti;
                }
                if iter >= self.nb_iterations {
                    to_optimize = false;
                }
            }

            // New knots.
            if current.borrow().nb_elements() >= self.max_segment || !self.with_cutting {
                break;
            }
            old_val = val;
            old_max = err.max;
            old = current.clone();
            old_ti.clone_from(&ti);
            sort(&mut ti);
            let (first, last) = (ti[0], ti[nb - 1]);
            if first != 0. || last != 1. {
                let scale = 1. / (last - first);
                for t in &mut ti[1..nb.max(2) - 1] {
                    *t = (*t - first) * scale;
                }
                ti[0] = 0.;
                ti[nb - 1] = 1.;
            }
            let Some(new) = self.split_curve(&current.borrow(), &ti) else { break };
            current = shared(new);
            j.set_curve(&current)?;
            assembly = Assembly::new(j.assembly_table()?);
        }

        let mut new_ti = ti.clone();
        err = self.project(&current, &ti, &mut new_ti, distances, 10);
        *curve = current;
        j.est_length = length;
        self.parameters = new_ti;
        self.criterium = [err.quadratic, val[0].sqrt(), val[1].sqrt(), val[2].sqrt()];
        self.max_error = err.max;
        self.max_error_index = err.point;
        self.average_error = err.average / if nb > nb_constraint { nb - nb_constraint } else { nb_constraint } as f64;
        Ok(())
    }

    /// A curve with the same knots and nothing else.
    fn empty_copy(&self, c: &HCurve) -> HCurve {
        let c = c.borrow();
        let mut new = Curve::new(c.dimension(), c.nb_elements(), c.base().clone());
        new.knots.clone_from(&c.knots);
        shared(new)
    }

    /// Optimization: solves the linear system for the parameters `ti` and puts the solution into the curve.
    fn optimization(&self, j: &mut LinearCriteria, a: &mut Assembly, assemble: bool, eps_degree: f64, curve: &HCurve, ti: &[f64]) -> Result<()> {
        let (nb_elements, work_degree) = {
            let c = curve.borrow();
            (c.nb_elements(), c.work_degree())
        };
        if assemble {
            a.nullify_matrix();
        }
        a.nullify_vector();
        for el in 0..nb_elements {
            if assemble {
                let h = j.hessian(el)?;
                for dim in 0..self.dimension {
                    a.add_matrix(el, dim, &h, work_degree + 1);
                }
            }
            for dim in 0..self.dimension {
                a.add_vector(el, dim, &j.gradient(el, dim)?);
            }
        }
        if assemble {
            if !self.held.is_empty() {
                self.assembling_constraints(&curve.borrow(), ti, j.est_length, a)?;
            }
            a.solve()?;
        }
        let solution = a.solution()?;
        j.set_curve(curve)?;
        j.input_vector(&solution, &a.assembly_table())?;

        // An element without a constraint inside may have a lower degree.
        let mut c = curve.borrow_mut();
        let mut next = 0;
        for el in 0..nb_elements {
            let held = |i: usize| ti[self.held[i].point];
            while next + 1 < self.held.len() && held(next) <= c.knots[el] {
                occt_parallel::tick();
                next += 1;
            }
            if self.held.is_empty() || held(next) <= c.knots[el] || held(next) >= c.knots[el + 1] {
                c.reduce_degree(el, eps_degree);
            } else if c.degree(el) < work_degree {
                c.set_degree(el, work_degree)?;
            }
        }
        Ok(())
    }

    /// Project: the parameters of the feet of the points on the curve, by Newton's method.
    fn project(&self, c: &HCurve, ti: &[f64], proj: &mut [f64], distances: &mut [f64], nb_iterations: i32) -> Errors {
        const THRESHOLD: f64 = 1.0e-9;
        const EPS: f64 = 1.0e-12;
        let mut c = c.borrow_mut();
        let mut err = Errors::default();
        let n = self.dimension;
        let (mut val, mut der, mut der2) = (vec![0.; n], vec![0.; n], vec![0.; n]);
        for (ipnt, p) in self.points.chunks_exact(n).enumerate() {
            let distance = |val: &[f64]| {
                let mut sum = 0.;
                for (v, p) in val.iter().zip(p) {
                    let aux = v - p;
                    sum += aux * aux;
                }
                sum.sqrt()
            };
            let mut t = ti[ipnt];
            c.d0(t, &mut val);
            let mut dist = distance(&val);
            let (mut converged, mut iter) = (0, 0);
            loop {
                occt_parallel::tick();
                iter += 1;
                let (t0, dist0) = (t, dist);
                c.d2(t, &mut der2);
                c.d1(t, &mut der);
                let (mut f1, mut f2) = (0., 0.);
                for i in 0..n {
                    let aux = val[i] - p[i];
                    let df = der[i];
                    f1 += aux * df;
                    f2 += df * df + aux * der2[i];
                }
                if f2.abs() < EPS {
                    break;
                }
                t -= f1 / f2;
                if t < 0. {
                    t = 0.;
                }
                if t > 1. {
                    t = 1.;
                }
                c.d0(t, &mut val);
                dist = distance(&val);
                let gain = dist0 - dist;
                if gain <= -THRESHOLD {
                    t = t0;
                    dist = dist0;
                    break;
                }
                converged = if gain <= THRESHOLD { converged + 1 } else { 0 };
                if converged >= 2 || iter >= nb_iterations {
                    break;
                }
            }
            proj[ipnt] = t;
            distances[ipnt] = dist;
            if dist > err.max {
                err.max = dist;
                err.point = ipnt;
            }
            err.quadratic += dist * dist;
            err.average += dist;
        }
        err
    }

    /// ACR: parameters by the length of the curve, for the points and for the knots.
    fn acr(&self, curve: &HCurve, ti: &mut [f64], decimation: i32) -> Result<()> {
        const EPS: f64 = 1.0e-8;
        let mut c = curve.borrow_mut();
        let last = ti.len() - 1;
        let last_knot = c.knots.len() - 1;
        let length = c.length(ti[0], ti[last])?;
        if last >= 1 {
            let delta = (ti[last] - ti[0]) / decimation as f64;
            let mut test = ti[0] + delta;
            let mut held = self.held.iter().map(|h| h.point).peekable();
            let (mut u_old, mut t_old, mut p_old) = (0., ti[0], 0);
            let (mut el, mut el_old) = (0, 0);
            ti[0] = 0.;
            let mut ipnt = 1;
            while ipnt <= last {
                occt_parallel::tick();
                while held.next_if(|&p| p < ipnt).is_some() { occt_parallel::tick(); }
                let mut t = ti[ipnt];
                if t >= test || held.peek() == Some(&ipnt) {
                    if ti[last] - t <= 1.0e-2 * delta {
                        ipnt = last;
                        t = ti[ipnt];
                    }
                    let mut u = c.length(ti[0], t)?;
                    u /= length;
                    while c.knots[el + 1] < t && el + 1 < last_knot {
                        occt_parallel::tick();
                        el += 1;
                    }
                    let inverse = 1. / (t - t_old);
                    let du = u - u_old;
                    for k in &mut c.knots[el_old + 1..=el] {
                        *k = u_old + (*k - t_old) * inverse * du;
                    }
                    for x in &mut ti[p_old + 1..ipnt] {
                        *x = u_old + (*x - t_old) * inverse * du;
                    }
                    ti[ipnt] = u;
                    u_old = u;
                    el_old = el;
                    t_old = t;
                    p_old = ipnt;
                }
                if t >= test {
                    test += ((t - test + EPS) / delta).ceil() * delta;
                    if test > 1. - EPS {
                        test = 1.;
                    }
                }
                ipnt += 1;
            }
        }
        ti[0] = 0.;
        ti[last] = 1.;
        for t in ti[..last].iter_mut().rev() {
            if !(*t > c.knots[last_knot]) {
                break;
            }
            *t = 1.;
        }
        c.knots[0] = 0.;
        c.knots[last_knot] = 1.;
        Ok(())
    }

    /// SplitCurve: the knots of a curve with more elements, first where the degree is highest. None when there are none.
    fn split_curve(&self, c: &Curve, ti: &[f64]) -> Option<Curve> {
        if c.nb_elements() >= self.max_segment {
            return None;
        }
        let mut new = Vec::new();
        for deg in [c.work_degree(), c.work_degree() - 1] {
            getting_knots(ti, c, deg, self.max_segment, &mut new);
        }
        if new.is_empty() {
            return None;
        }
        let mut out = Curve::new(c.dimension(), c.nb_elements() + new.len(), c.base().clone());
        out.knots = [&c.knots[..], &new].concat();
        sort(&mut out.knots);
        Some(out)
    }

    /// Adjusting: greater weights for the points that are too far away, and cuts there.
    fn adjusting(&mut self, j: &mut LinearCriteria, quadratic: &mut f64, quality: f64, curve: &mut HCurve, distances: &mut [f64]) -> Result<()> {
        const MAX_ITER: usize = 2;
        let mut weights = vec![1.; self.nb_points];
        let free = self.nb_points as f64 - self.held.len() as f64;
        let test = quality * 0.9;
        let mut j1 = (self.criterium[0] / free).sqrt();
        let mut iter = 0;
        loop {
            occt_parallel::tick();
            iter += 1;
            let old = (self.criterium, self.max_error, self.average_error);
            if j1 > test {
                *quadratic *= j1 / test;
            }
            let threshold = quality * 0.88;
            for (w, &d) in weights.iter_mut().zip(distances.iter()) {
                if d > test {
                    *w *= (d - threshold) / quality * 3. + 1.;
                }
            }
            let mut new = {
                let c = curve.borrow();
                let mut knots = c.knots.clone();
                if c.nb_elements() < self.max_segment && self.with_cutting {
                    let worst = self.parameters[self.max_error_index];
                    let (i, _) = near_index(worst, &knots, 0.);
                    let behind = *knots.get(i + 1).ok_or(Error::OutOfRange("AppDef_Variational::Adjusting"))?;
                    knots.insert(i + 1, (knots[i] + behind + worst * 2.) / 4.);
                }
                let mut new = Curve::new(self.dimension, knots.len() - 1, c.base().clone());
                new.knots = knots;
                shared(new)
            };
            let mut j_new = LinearCriteria::new(self.ssp.clone(), self.nb_points);
            j_new.est_length = j.est_length;
            j_new.set_estimation(j.estimation());
            j_new.set_parameters(&self.parameters);
            j_new.set_weight(*quadratic, quality, self.percent)?;
            j_new.set_point_weight(&weights);
            j_new.set_curve(&new)?;
            self.the_motor(&mut j_new, quality, &mut new, distances)?;

            j1 = (self.criterium[0] / free).sqrt();
            let limit = old.0[1].sqrt() + (old.1 - self.max_error) * 4.;
            let nb_elements = new.borrow().nb_elements();
            let rejected = (self.max_error > quality && self.max_error > old.1 * 1.01) || self.criterium[1].sqrt() > limit * 1.05;
            if rejected {
                (self.criterium, self.max_error, self.average_error) = old;
            } else {
                *j = j_new;
                *curve = new;
                j.set_curve(curve)?;
            }
            // Without cutting the C++ goes on for as long as the error becomes smaller.
            let is_long = iter > self.max_segment + MAX_ITER;
            if rejected || is_long || (iter >= MAX_ITER && self.max_segment == nb_elements) || self.max_error < quality {
                return Ok(());
            }
        }
    }

    fn init_smooth_criterion(&mut self) -> Result<()> {
        const EPS2: f64 = 1.0e-6;
        const EPS3: f64 = 1.0e-9;
        let length = self.init_parameters()?;
        let e = self.init_criterion_estimations(length);
        let quality = if !self.with_min_max && self.tolerance != 0. {
            self.tolerance
        } else if self.tolerance == 0. {
            1.
        } else {
            self.tolerance.max(EPS2 * length)
        };
        let mut quadratic = (self.nb_points as f64 - self.held.len() as f64).sqrt() * quality;
        if quadratic > EPS3 {
            quadratic = 1. / quadratic;
        }
        if quadratic == 0. {
            quadratic = e[0].sqrt().max(1.);
        }
        let base = Rc::new(HermitJacobi::new(self.max_degree, self.continuity)?);
        let curve = if self.with_cutting && !self.held.is_empty() {
            self.init_cutting(base)?
        } else {
            let mut c = Curve::new(self.dimension, 1, base);
            c.knots = vec![self.parameters[0], self.parameters[self.nb_points - 1]];
            c
        };
        let j = self.criterion.as_mut().ok_or(Error::NullObject("AppDef_SmoothCriterion"))?;
        j.set_parameters(&self.parameters);
        j.est_length = length;
        j.set_estimation(e);
        j.set_weight(quadratic, quality, self.percent)?;
        j.set_curve(&shared(curve))
    }

    /// InitParameters: by the lengths of the chords. Gives the whole length.
    fn init_parameters(&mut self) -> Result<f64> {
        let mut length = 0.;
        self.parameters = vec![0.; self.nb_points];
        let of = |i: usize| &self.points[i * self.dimension..][..self.dimension];
        for i in 1..self.nb_points {
            let mut dist = 0.;
            for (a, b) in of(i).iter().zip(of(i - 1)) {
                let aux = a - b;
                dist += aux * aux;
            }
            length += f64::sqrt(dist);
            self.parameters[i] = length;
        }
        if length <= EPS_LENGTH {
            return Err(Error::Construction("AppDef_Variational::InitParameters"));
        }
        let last = self.nb_points - 1;
        self.parameters[1..last].iter_mut().for_each(|p| *p /= length);
        self.parameters[last] = 1.;
        if self.nb_points < 10 {
            length *= 1. + 0.1 / (self.nb_points - 1) as f64;
        }
        Ok(length)
    }

    /// InitCriterionEstimations: tension, flexion and jerk from the tangents at the points.
    fn init_criterion_estimations(&self, length: f64) -> [f64; 3] {
        let last = self.nb_points - 1;
        let par = &self.parameters;
        // With two points the C++ takes the tangent of a third one, which is not there, for the last one.
        let tangents: Vec<Vec<f64>> = (0..=last).map(|i| self.est_tangent(i)).collect();
        let seconds: Vec<Vec<f64>> = (0..=last)
            .map(|i| match i {
                0 => self.est_second(i, &tangents[0], &tangents[1], length),
                _ if i == last => self.est_second(i, &tangents[i - 1], &tangents[i], length),
                _ => self.est_second(i, &tangents[i - 1], &tangents[i + 1], length),
            })
            .collect();
        let change = |a: usize, b: usize| norm2(&minus(&seconds[a], &seconds[b]));
        let mut delta = 0.5 * (par[1] - par[0]);
        if delta <= EPS_LENGTH {
            delta = 1.;
        }
        let mut e2 = norm2(&seconds[0]) * delta;
        let mut e3 = change(1, 0) / (4. * delta);
        for i in 1..last {
            let delta = 0.5 * (par[i + 1] - par[i - 1]);
            e2 += norm2(&seconds[i]) * delta;
            e3 += if delta > EPS_LENGTH { change(i + 1, i - 1) / (4. * delta) } else { 0. };
        }
        let mut delta = 0.5 * (par[last] - par[last - 1]);
        if delta <= EPS_LENGTH {
            delta = 1.;
        }
        e2 += norm2(&seconds[last]) * delta;
        e3 += change(last, last - 1) / (4. * delta);
        let square = length * length;
        [square, e2 * square, e3 * square]
    }

    /// The constraint at a point that asks for at least a tangent (1) or a curvature (2).
    fn held_at(&self, point: usize, kind: usize) -> Option<&[f64]> {
        let i = self.held.iter().position(|h| h.point >= point)?;
        let h = self.held[i];
        (h.point == point && h.kind >= kind).then(|| &self.tab_constraints[i][..])
    }

    /// The tangents (`second` = 0) or curvatures (1) of a constraint, one point after the other.
    fn gather(&self, tab: &[f64], second: usize) -> Vec<f64> {
        let (in_space, in_plane) = tab.split_at(6 * self.nb_3d);
        let part = |t: &[f64], n: usize| t.chunks_exact(2 * n).flat_map(|p| p[n * second..][..n].to_vec()).collect::<Vec<_>>();
        [part(in_space, 3), part(in_plane, 2)].concat()
    }

    fn est_tangent(&self, ipnt: usize) -> Vec<f64> {
        let n = self.dimension;
        let last = self.nb_points - 1;
        let p = |i: usize| &self.points[i * n..][..n];
        let mut weight = 1.;
        let mut tang = vec![0.; n];
        if ipnt == 0 || ipnt == last {
            if self.nb_points < 3 {
                weight = 0.;
            } else {
                let at = if ipnt == 0 { 0 } else { last - 2 };
                let (p1, p2, p3) = (p(at), p(at + 1), p(at + 2));
                let v1 = norm(&minus(p2, p1));
                let v2 = if v1 > EPS_LENGTH { norm(&minus(p3, p2)) } else { 0. };
                if v2 > EPS_LENGTH {
                    // The parabola through three points.
                    let mut d = v1 / (v1 + v2);
                    let d1 = 1. / (d * (1. - d));
                    if ipnt == 0 {
                        d *= d;
                        tang = (0..n).map(|i| ((d - 1.) * p1[i] + p2[i] - d * p3[i]) * d1).collect();
                    } else {
                        d *= d - 2.;
                        tang = (0..n).map(|i| ((d + 1.) * p1[i] - p2[i] - d * p3[i]) * d1).collect();
                    }
                } else {
                    tang = if ipnt == 0 { minus(p2, p1) } else { minus(p3, p2) };
                }
            }
        } else {
            tang = minus(p(ipnt + 1), p(ipnt - 1));
        }
        unit_or_null(&mut tang);
        let held = self.held_at(ipnt, 1).map(|t| self.gather(t, 0));
        let of_held = if held.is_some() { 1. } else { 0. };
        let held = held.unwrap_or_else(|| vec![0.; n]);
        let total = weight + of_held;
        let denom = if total == 0. { 1. } else { 1. / total };
        let mut tang: Vec<f64> = tang.iter().zip(&held).map(|(t, h)| (weight * t + of_held * h) * denom).collect();
        unit_or_null(&mut tang);
        tang
    }

    /// EstSecnd from the tangents before and behind.
    fn est_second(&self, ipnt: usize, t1: &[f64], t2: &[f64], length: f64) -> Vec<f64> {
        let last = self.nb_points - 1;
        let par = &self.parameters;
        let aux = par[(ipnt + 1).min(last)] - par[ipnt.saturating_sub(1)];
        let aux = if aux <= EPS_NORM { 1. } else { 1. / aux };
        let held = self.held_at(ipnt, 2).map(|t| self.gather(t, 1));
        let of_held = if held.is_some() { 1. } else { 0. };
        let held = held.unwrap_or_else(|| vec![0.; self.dimension]);
        let denom = 1. / (1. + of_held);
        (0..self.dimension).map(|i| ((t2[i] - t1[i]) * aux + of_held * length * held[i]) * denom).collect()
    }

    /// InitCutting: as many elements as the constraints need, cut from both ends in turn.
    fn init_cutting(&self, base: Rc<HermitJacobi>) -> Result<Curve> {
        const WRONG: Error = Error::Construction("AppDef_Variational::InitCutting");
        let room = self.max_degree - self.niv_cont;
        let nb_constr = self.held.len();
        let most = self.held.iter().map(|h| h.kind as i32 + 1).max().unwrap_or(-1);
        let asked: i32 = self.held.iter().map(|h| h.kind as i32 + 1).sum();
        if most > room {
            return Err(WRONG);
        }
        let mut free = (room - (self.max_degree + 1) / 4).max(self.niv_cont + 1);
        let max = i32::try_from(self.max_segment).unwrap_or(i32::MAX);
        let mut nb_elem = (asked + free - 1) / free;
        while nb_elem > max && free < room {
            occt_parallel::tick();
            free += 1;
            nb_elem = (asked + free - 1) / free;
        }
        if nb_elem > max {
            return Err(WRONG);
        }
        let mut curve = Curve::new(self.dimension, nb_elem as usize, base);
        let mut per_element = (asked - 1) / nb_elem + 1;
        let mut plus = nb_elem - (per_element * nb_elem - asked);
        // Constraints from 1; the C++ reads behind them when there are too few.
        let size = |i: usize| self.held.get(i.wrapping_sub(1)).map(|h| h.kind as i32 + 1).ok_or(WRONG);
        let par = |i: usize| self.held.get(i.wrapping_sub(1)).map(|h| self.parameters[h.point]).ok_or(WRONG);
        let (mut beg, mut fin, mut n_beg, mut n_fin) = (0, nb_constr + 1, 0, 0);
        let upper = nb_elem as usize;
        curve.knots[0] = self.parameters[0];
        curve.knots[upper] = self.parameters[self.nb_points - 1];
        let mut index = 0;
        let mut nb = 0;
        while nb_elem - nb > 1 {
            occt_parallel::tick();
            index += 1;
            nb += 1;
            if plus == 0 {
                per_element -= 1;
            }
            while n_beg < per_element && beg < fin {
                occt_parallel::tick();
                beg += 1;
                n_beg += size(beg)?;
            }
            if n_beg == per_element {
                n_beg = 0;
                curve.knots[index] = if plus == 1 && par(beg)? > curve.knots[index - 1] { par(beg)? } else { (par(beg)? + par(beg + 1)?) / 2. };
            } else {
                n_beg -= per_element;
                curve.knots[index] = par(beg)?;
            }
            plus -= 1;
            if plus == 0 {
                per_element -= 1;
            }
            if nb_elem - nb == 1 {
                break;
            }
            nb += 1;
            while n_fin < per_element && beg < fin {
                occt_parallel::tick();
                fin -= 1;
                n_fin += size(fin)?;
            }
            let at = upper - index;
            if n_fin == per_element {
                n_fin = 0;
                curve.knots[at] = (par(fin)? + par(fin - 1)?) / 2.;
            } else {
                n_fin -= per_element;
                curve.knots[at] = if par(fin)? < curve.knots[at] { par(fin)? } else { (par(fin)? + par(fin - 1)?) / 2. };
            }
        }
        Ok(curve)
    }

    /// AssemblingConstraints: the equations of the points that are held.
    fn assembling_constraints(&self, curve: &Curve, ti: &[f64], length: f64, a: &mut Assembly) -> Result<()> {
        let deg = curve.work_degree();
        let nb = self.held.len();
        let of_kind = |k: usize| self.held.iter().filter(|h| h.kind == k).count();
        let (tangents, curvatures) = (of_kind(1), of_kind(2));
        let ng_3d = 3 * nb + 3 * tangents + 5 * curvatures;
        let ng_2d = 2 * nb + 2 * tangents + 3 * curvatures;
        let beg_2d = ng_3d * self.nb_3d;
        let per_coord = nb + tangents + curvatures;
        let mut pass = 0;
        let mut curved = 0;
        let order = curve.base().niv_constr() as usize + 1;
        let mut el = 0;
        a.nullify_constraint();
        for (i, h) in self.held.iter().enumerate() {
            let t = ti[h.point];
            if let Some(k) = (el..curve.nb_elements()).find(|&k| t <= curve.knots[k + 1]) {
                el = k;
            }
            let (first, last) = (curve.knots[el], curve.knots[el + 1]);
            let coeff = (last - first) / 2.;
            let t = (t - (last + first) / 2.) / coeff;
            let mut g = [vec![0.; deg + 1], vec![0.; deg + 1], vec![0.; deg + 1]];
            let [g0, g1, g2] = &mut g;
            curve.base().d0123(h.kind as i32, t, g0, g1, g2, &mut [])?;
            for g in &mut g {
                for k in 1..order {
                    let mfact = coeff.powf(k as f64);
                    g[k] *= mfact;
                    g[k + order] *= mfact;
                }
            }
            let mfact = 1. / coeff;
            let mfact1 = mfact / coeff;
            g[1].iter_mut().for_each(|x| *x *= mfact);
            g[2].iter_mut().for_each(|x| *x *= mfact1);

            // The first equation of each coordinate, for the points in space and those in the plane.
            let first_equation = |pass: usize, dim: usize| {
                let in_space = 3 * self.nb_3d;
                if dim < in_space {
                    pass + dim / 3 * ng_3d + dim % 3 * per_coord
                } else {
                    let dim = dim - in_space;
                    pass + beg_2d + dim / 2 * ng_2d + dim % 2 * per_coord
                }
            };
            pass += 1;
            for dim in 0..self.dimension {
                a.add_constraint(first_equation(pass, dim), el, dim, &g[0], self.points[h.point * self.dimension + dim]);
            }
            if h.kind == 0 {
                continue;
            }
            pass += 1;
            let tangent = self.gather(&self.tab_constraints[i], 0);
            for dim in 0..self.dimension {
                a.add_constraint(first_equation(pass, dim), el, dim, &g[1], length * tangent[dim]);
            }
            if h.kind == 1 {
                continue;
            }
            // The curvature: one equation for each direction across the tangent.
            let curvature = self.gather(&self.tab_constraints[i], 1);
            for (k, across) in self.across[i].iter().enumerate() {
                let in_space = k < self.nb_3d;
                let (n, dim, mut equation) = if in_space {
                    (3, 3 * k, 3 * per_coord + 2 * curved + 1 + k * ng_3d)
                } else {
                    let k = k - self.nb_3d;
                    (2, 3 * self.nb_3d + 2 * k, beg_2d + 2 * per_coord + curved + 1 + k * ng_2d)
                };
                for (theta, fthet) in across.theta.chunks_exact(n).zip(across.fthet.chunks_exact(n)) {
                    let mut r = 0.;
                    for (c, t) in curvature[dim..].iter().zip(theta) {
                        r += c * t;
                    }
                    r *= length * length;
                    for (k, f) in fthet.iter().enumerate() {
                        let form: Vec<f64> = g[2].iter().map(|x| f * x).collect();
                        a.add_constraint(equation, el, dim + k, &form, if k == 0 { r } else { 0. });
                    }
                    equation += 1;
                }
            }
            curved += 1;
        }
        Ok(())
    }
}
