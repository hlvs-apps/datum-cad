// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Extrema_LocateExtCC (Extrema_LocateExtCC.cxx, Extrema_GenLocateExtCC.hxx, Extrema_GFuncExtCC.hxx): the extremum of
//! the distance between two curves nearest to a pair of starting parameters.

use occt_extrema::curve_tool::CurveTool;
use occt_extrema::POnCurv;
use occt_geom::CurveType;
use occt_gp::precision::{self, REAL_FIRST, REAL_LAST};
use occt_gp::{Pnt, Vec3};
use occt_math::{FunctionSet, FunctionSetRoot, FunctionSetWithDerivatives, Matrix, Vector};

use crate::{Error, Result};

const MIN_TOL: f64 = 1.0e-20;
const TOL_FACTOR: f64 = 1.0e-12;
const MIN_STEP: f64 = 1.0e-7;
const MAX_ORDER: i32 = 3;

/// One curve of Extrema_GFuncExtCC, with what the function keeps of it.
struct Side<'a, C: CurveTool + ?Sized> {
    c: &'a C,
    /// Below this length the first derivative counts as null.
    tol: f64,
    max_deriv_order: i32,
    infium: f64,
    supremum: f64,
    u: f64,
    p: Pnt,
    d: Vec3,
}

impl<'a, C: CurveTool + ?Sized> Side<'a, C> {
    fn new(c: &'a C) -> Result<Self> {
        let mut s = Side {
            c,
            tol: MIN_TOL,
            max_deriv_order: 0,
            infium: c.first_parameter(),
            supremum: c.last_parameter(),
            u: 0.0,
            p: Pnt::default(),
            d: Vec3::default(),
        };
        if matches!(
            c.get_type(),
            CurveType::BezierCurve | CurveType::BSplineCurve | CurveType::OffsetCurve | CurveType::OtherCurve
        ) {
            s.max_deriv_order = MAX_ORDER;
            s.tol = s.search_of_tolerance()?;
        }
        Ok(s)
    }

    /// SearchOfTolerance: a fraction of the longest of eleven derivatives.
    fn search_of_tolerance(&self) -> Result<f64> {
        const N_POINT: i32 = 10;
        let step = (self.supremum - self.infium) / f64::from(N_POINT);
        let mut max = -precision::infinite();
        for num in 0..=N_POINT {
            let mut u = self.infium + f64::from(num) * step;
            if u > self.supremum {
                u = self.supremum;
            }
            let vm = self.c.d1(u)?.1.magnitude();
            if vm > max {
                max = vm;
            }
        }
        Ok(f64::max(max * TOL_FACTOR, MIN_TOL))
    }

    /// The step that a share of the range gives.
    fn delta(&self, division_factor: f64) -> f64 {
        let du = if self.supremum >= REAL_LAST || self.infium <= REAL_FIRST { 0.0 } else { self.supremum - self.infium };
        f64::max(du * division_factor, MIN_STEP)
    }

    /// The part of Value for one curve, after the first derivative: what stands for a derivative that is null, and the
    /// length.
    fn direction(&mut self) -> Result<f64> {
        let mut nd = self.d.magnitude();
        // A length that is no number counts as one that is not null.
        if self.max_deriv_order == 0 || nd.is_nan() || nd > self.tol {
            return Ok(nd);
        }
        let a_delta = self.delta(1.0e-3);
        let mut n = 1;
        let (mut v, mut found);
        loop {
            occt_parallel::tick();
            n += 1;
            v = self.c.dn(self.u, n)?;
            nd = v.magnitude();
            found = nd > self.tol;
            if found || n >= self.max_deriv_order {
                break;
            }
        }
        if found {
            let u = if self.u - self.infium < a_delta { self.u + a_delta } else { self.u - a_delta };
            let p1 = self.c.value(self.u.min(u))?;
            let p2 = self.c.value(self.u.max(u))?;
            let v1 = Vec3::from_points(&p1, &p2);
            self.d = if v.dot(&v1) < 0.0 { v.reversed() } else { v };
        } else {
            let at = |u: f64| -> Result<Vec3> { Ok(Vec3::from_points(&Pnt::default(), &self.c.value(u)?)) };
            self.d = if self.u - self.infium < 2.0 * a_delta {
                let v1 = at(self.u)?;
                let v2 = at(self.u + a_delta)?;
                let v3 = at(self.u + 2.0 * a_delta)?;
                v1.multiplied(-3.0).added(&v2.multiplied(4.0)).subtracted(&v3)
            } else {
                let v1 = at(self.u - 2.0 * a_delta)?;
                let v2 = at(self.u - a_delta)?;
                let v3 = at(self.u)?;
                v1.subtracted(&v2.multiplied(4.0)).added(&v3.multiplied(3.0))
            };
        }
        Ok(self.d.magnitude())
    }

    /// GetStateNumber: the direction with the length 1.
    fn unit(&self) -> Vec3 {
        let mut d = self.d;
        let modulus = d.magnitude();
        if modulus > self.tol {
            d.divide(modulus);
        }
        d
    }
}

/// Extrema_GFuncExtCC (Extrema_CCLocFOfLocECC): the line between the points of two curves against both tangents.
struct FuncExtCC<'a, C1: CurveTool + ?Sized, C2: CurveTool + ?Sized> {
    s1: Side<'a, C1>,
    s2: Side<'a, C2>,
    tol: f64,
    /// The extrema met: the square distance and the two points.
    found: Vec<(f64, POnCurv, POnCurv)>,
    err: Option<Error>,
}

/// A pair of parameters.
fn uv(u: f64, v: f64) -> Vector {
    let mut r = Vector::new(1, 2);
    r[1] = u;
    r[2] = v;
    r
}

impl<'a, C1: CurveTool + ?Sized, C2: CurveTool + ?Sized> FuncExtCC<'a, C1, C2> {
    fn new(c1: &'a C1, c2: &'a C2) -> Result<Self> {
        Ok(FuncExtCC { s1: Side::new(c1)?, s2: Side::new(c2)?, tol: 1.0e-10, found: Vec::new(), err: None })
    }

    /// Value(UV, F)
    fn eval(&mut self, the_uv: &Vector, f: &mut Vector) -> Result<bool> {
        self.s1.u = the_uv[1];
        self.s2.u = the_uv[2];
        (self.s1.p, self.s1.d) = self.s1.c.d1(self.s1.u)?;
        (self.s2.p, self.s2.d) = self.s2.c.d1(self.s2.u)?;
        let p1p2 = Vec3::from_points(&self.s1.p, &self.s2.p);
        let ndu = self.s1.direction()?;
        if ndu <= MIN_TOL {
            return Ok(false);
        }
        let ndv = self.s2.direction()?;
        if ndv <= MIN_TOL {
            return Ok(false);
        }
        f[1] = p1p2.dot(&self.s1.d) / ndu;
        f[2] = p1p2.dot(&self.s2.d) / ndv;
        Ok(true)
    }

    /// The derivative of the equation `eq` along the parameter of the first curve (`on_first`) or of the second one,
    /// from three values.
    fn by_differences(&mut self, eq: i32, on_first: bool, f: &Vector) -> Result<Option<f64>> {
        let (my_u, my_v) = (self.s1.u, self.s2.u);
        let (at, infium, step) = if on_first {
            (my_u, self.s1.infium, self.s1.delta(0.01))
        } else {
            (my_v, self.s2.infium, self.s2.delta(0.01))
        };
        let place = |d: f64| if on_first { uv(my_u + d, my_v) } else { uv(my_u, my_v + d) };
        let (mut near, mut far) = (Vector::new(1, 2), Vector::new(1, 2));
        let d = if at - infium < 2.0 * step {
            if !(self.eval(&place(step), &mut near)? && self.eval(&place(2.0 * step), &mut far)?) {
                return Ok(None);
            }
            (-3.0 * f[eq] + 4.0 * near[eq] - far[eq]) / (2.0 * step)
        } else {
            if !(self.eval(&place(-step), &mut near)? && self.eval(&place(-(2.0 * step)), &mut far)?) {
                return Ok(None);
            }
            (far[eq] - 4.0 * near[eq] + 3.0 * f[eq]) / (2.0 * step)
        };
        self.s1.u = my_u;
        self.s2.u = my_v;
        Ok(Some(d))
    }

    /// Values(UV, F, DF)
    fn eval_with_derivatives(&mut self, the_uv: &Vector, f: &mut Vector, df: &mut Matrix) -> Result<bool> {
        if !self.eval(the_uv, f)? {
            return Ok(false);
        }
        let (p1, du, duu) = self.s1.c.d2(self.s1.u)?;
        let (p2, dv, dvv) = self.s2.c.d2(self.s2.u)?;
        self.s1.p = p1;
        self.s2.p = p2;
        let (my_du, my_dv) = (self.s1.d, self.s2.d);
        let p1p2 = Vec3::from_points(&p1, &p2);

        if self.s1.max_deriv_order != 0 && du.magnitude() <= self.s1.tol {
            let Some(d) = self.by_differences(1, true, f)? else { return Ok(false) };
            df[(1, 1)] = d;
            let Some(d) = self.by_differences(1, false, f)? else { return Ok(false) };
            df[(1, 2)] = d;
            (self.s1.p, self.s2.p, self.s1.d, self.s2.d) = (p1, p2, my_du, my_dv);
        } else {
            let ndu = my_du.magnitude();
            df[(1, 1)] = -ndu + (p1p2.dot(&duu) / ndu) - f[1] * (my_du.dot(&duu) / (ndu * ndu));
            df[(1, 2)] = my_dv.dot(&my_du) / ndu;
        }

        if self.s2.max_deriv_order != 0 && dv.magnitude() <= self.s2.tol {
            let Some(d) = self.by_differences(2, false, f)? else { return Ok(false) };
            df[(2, 2)] = d;
            let Some(d) = self.by_differences(2, true, f)? else { return Ok(false) };
            df[(2, 1)] = d;
            (self.s1.p, self.s2.p, self.s1.d, self.s2.d) = (p1, p2, my_du, my_dv);
        } else {
            let ndv = my_dv.magnitude();
            df[(2, 2)] = ndv + (p1p2.dot(&dvv) / ndv) - f[2] * (my_dv.dot(&dvv) / (ndv * ndv));
            df[(2, 1)] = -my_du.dot(&my_dv) / ndv;
        }
        Ok(true)
    }

    fn keep(&mut self, r: Result<bool>) -> bool {
        r.unwrap_or_else(|e| {
            self.err.get_or_insert(e);
            false
        })
    }
}

impl<C1: CurveTool + ?Sized, C2: CurveTool + ?Sized> FunctionSet for FuncExtCC<'_, C1, C2> {
    fn nb_variables(&self) -> i32 {
        2
    }
    fn nb_equations(&self) -> i32 {
        2
    }
    fn value(&mut self, x: &Vector, f: &mut Vector) -> bool {
        let r = self.eval(x, f);
        self.keep(r)
    }
    /// Keeps the point when it is an extremum.
    fn get_state_number(&mut self) -> i32 {
        let (du, dv) = (self.s1.unit(), self.s2.unit());
        let p1p2 = Vec3::from_points(&self.s1.p, &self.s2.p);
        if p1p2.dot(&du).abs() <= self.tol && p1p2.dot(&dv).abs() <= self.tol {
            self.found.push((
                self.s1.p.square_distance(&self.s2.p),
                POnCurv::new(self.s1.u, self.s1.p),
                POnCurv::new(self.s2.u, self.s2.p),
            ));
        }
        0
    }
}

impl<C1: CurveTool + ?Sized, C2: CurveTool + ?Sized> FunctionSetWithDerivatives for FuncExtCC<'_, C1, C2> {
    fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> bool {
        self.values(x, &mut Vector::new(1, 2), d)
    }
    fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> bool {
        let r = self.eval_with_derivatives(x, f, d);
        self.keep(r)
    }
}

/// Extrema_LocateExtCC: the square distance and the points of the extremum, nothing when there is none (IsDone false).
#[derive(Clone, Copy, Debug)]
pub struct LocateExtCC {
    result: Option<(f64, POnCurv, POnCurv)>,
}

impl LocateExtCC {
    /// Extrema_LocateExtCC(C1, C2, U0, V0)
    pub fn new<C1: CurveTool + ?Sized, C2: CurveTool + ?Sized>(c1: &C1, c2: &C2, u0: f64, v0: f64) -> Result<Self> {
        let order = |a: f64, b: f64| if a > b { (b, a) } else { (a, b) };
        let (uinf, usup) = order(c1.first_parameter(), c1.last_parameter());
        let (vinf, vsup) = order(c2.first_parameter(), c2.last_parameter());

        let mut f = FuncExtCC::new(c1, c2)?;
        let tol = uv(c1.resolution(precision::confusion()), c2.resolution(precision::confusion()));
        const TOLF: f64 = 1.0e-10;

        let mut s = FunctionSetRoot::with_tolerance(&f, &tol, 100);
        s.perform_bounded(&mut f, &uv(u0, v0), &uv(uinf, vinf), &uv(usup, vsup), false);
        if let Some(e) = f.err.take() {
            return Err(e);
        }
        let mut result = None;
        if s.is_done() {
            if let Some(&first) = f.found.first() {
                let mut ff = Vector::new(1, 2);
                f.eval(&uv(first.1.parameter(), first.2.parameter()), &mut ff)?;
                if ff[1] < TOLF && ff[2] < TOLF {
                    result = Some(first);
                }
            }
        }
        Ok(LocateExtCC { result })
    }

    pub fn is_done(&self) -> bool {
        self.result.is_some()
    }

    pub fn square_distance(&self) -> Result<f64> {
        self.result.map(|r| r.0).ok_or(Error::NotDone("Extrema_LocateExtCC"))
    }

    /// Point(P1, P2)
    pub fn point(&self) -> Result<(POnCurv, POnCurv)> {
        self.result.map(|r| (r.1, r.2)).ok_or(Error::NotDone("Extrema_LocateExtCC"))
    }
}
