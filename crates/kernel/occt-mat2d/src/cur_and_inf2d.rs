// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomLProp_CurAndInf2d (with LProp_CurAndInf, GeomLProp_NumericCurInf2d.pxx, GeomLProp_FuncCurExt2d.pxx,
//! GeomLProp_FuncCurNul2d.pxx): the extrema of curvature and the points of inflexion of a 2D curve.

use std::f64::consts::PI;

use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{CurveType, Geom2dAdaptorCurve, Shape};
use occt_gp::{elclib, gp, precision};
use occt_math::{BracketedRoot, Function, FunctionRoots, FunctionWithDerivative};

use crate::{Error, Result};

/// LProp_CIType
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CIType {
    Inflection,
    MinCur,
    MaxCur,
}

/// GeomLProp_CurAndInf2d
#[derive(Clone, Debug, Default)]
pub struct CurAndInf2d {
    points: Vec<(f64, CIType)>,
    is_done: bool,
}

impl CurAndInf2d {
    /// Perform(C): the extrema of curvature and the inflexions.
    pub fn perform(c: &HCurve2d) -> Result<CurAndInf2d> {
        let mut r = CurAndInf2d { points: Vec::new(), is_done: true };
        r.perform_cur_ext(c)?;
        r.perform_inf(c)?;
        Ok(r)
    }

    pub fn is_done(&self) -> bool {
        self.is_done
    }
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }
    /// The parameters with their kinds, in rising order.
    pub fn points(&self) -> &[(f64, CIType)] {
        &self.points
    }

    /// LProp_CurAndInf::AddInflection and AddExtCur: a parameter that is there already is not added.
    fn add(&mut self, param: f64, typ: CIType) {
        match self.points.last() {
            None => self.points.push((param, typ)),
            Some(&(last, _)) if param > last => self.points.push((param, typ)),
            _ => {
                if let Some(i) = self.points.iter().position(|&(p, _)| p > param) {
                    self.points.insert(i, (param, typ));
                }
            }
        }
    }
    fn add_ext_cur(&mut self, param: f64, is_min: bool) {
        self.add(param, if is_min { CIType::MinCur } else { CIType::MaxCur });
    }

    fn perform_cur_ext(&mut self, curve: &HCurve2d) -> Result<()> {
        let adaptor = Geom2dAdaptorCurve::new(curve)?;
        let (uf, ul) = (adaptor.first_parameter(), adaptor.last_parameter());
        match adaptor.get_type() {
            CurveType::Line | CurveType::Circle => {}
            CurveType::Ellipse => {
                let quarters = [(0.0, true), (PI / 2.0, false), (PI, true), (3.0 * PI / 2.0, false)];
                for (q, is_min) in quarters {
                    let u = elclib::in_period(q, uf, uf + 2.0 * PI);
                    if uf <= u && u <= ul {
                        self.add_ext_cur(u, is_min);
                    }
                }
            }
            CurveType::Hyperbola | CurveType::Parabola => {
                if uf <= 0.0 && ul >= 0.0 {
                    self.add_ext_cur(0.0, true);
                }
            }
            CurveType::BSplineCurve if adaptor.continuity()? < Shape::C3 => {
                self.is_done = true;
                let t = adaptor.intervals(Shape::C3)?;
                for w in t.windows(2) {
                    if !self.numeric_cur_ext(curve, w[0], w[1])? {
                        self.is_done = false;
                    }
                }
            }
            _ => self.is_done = self.numeric_cur_ext(curve, curve.first_parameter(), curve.last_parameter())?,
        }
        Ok(())
    }

    fn perform_inf(&mut self, curve: &HCurve2d) -> Result<()> {
        let adaptor = Geom2dAdaptorCurve::new(curve)?;
        match adaptor.get_type() {
            CurveType::Line | CurveType::Circle | CurveType::Ellipse | CurveType::Hyperbola | CurveType::Parabola => {}
            CurveType::BSplineCurve if adaptor.continuity()? < Shape::C3 => {
                self.is_done = true;
                let t = adaptor.intervals(Shape::C3)?;
                for w in t.windows(2) {
                    if !self.numeric_inf(curve, w[0], w[1])? {
                        self.is_done = false;
                    }
                }
            }
            _ => self.is_done = self.numeric_inf(curve, curve.first_parameter(), curve.last_parameter())?,
        }
        Ok(())
    }

    /// GeomLProp_NumericCurInf2d::PerformCurExt; the answer is its IsDone().
    fn numeric_cur_ext(&mut self, curve: &HCurve2d, umin: f64, umax: f64) -> Result<bool> {
        let eps_h = 1.0e-4 * (umax - umin);
        let mut func = FuncCurExt2d { curve, eps_x: eps_h, error: None };
        let roots = FunctionRoots::new(&mut func, umin, umax, 100, eps_h, eps_h, eps_h, 0.0);
        if !roots.is_done() {
            func.check()?;
            return Ok(false);
        }
        for &root in roots.roots() {
            let mut param = root;
            let refined =
                BracketedRoot::new(&mut func, param - eps_h, param + eps_h, precision::p_confusion(), 100, 1.0e-12);
            if refined.is_done() {
                param = refined.root()?;
            }
            func.check()?;
            let is_min_radius = func.is_min_kc(param)?;
            self.add_ext_cur(param, is_min_radius);
        }
        Ok(true)
    }

    /// GeomLProp_NumericCurInf2d::PerformInf; the answer is its IsDone().
    fn numeric_inf(&mut self, curve: &HCurve2d, umin: f64, umax: f64) -> Result<bool> {
        let mut func = FuncCurNul2d { curve, error: None };
        let roots = FunctionRoots::new(&mut func, umin, umax, 30, 1.0e-6, 1.0e-6, 1.0e-6, 0.0);
        if let Some(e) = func.error {
            return Err(e);
        }
        if !roots.is_done() {
            return Ok(false);
        }
        for &root in roots.roots() {
            self.add(root, CIType::Inflection);
        }
        Ok(true)
    }
}

/// GeomLProp_FuncCurExt2d: the derivative of the curvature.
struct FuncCurExt2d<'a> {
    curve: &'a Curve2d,
    eps_x: f64,
    /// An exception of the curve, which OCCT throws through the root finder.
    error: Option<Error>,
}

impl FuncCurExt2d<'_> {
    fn check(&mut self) -> Result<()> {
        self.error.take().map_or(Ok(()), Err)
    }

    /// The curvature, None where the first derivative vanishes.
    fn curvature(&self, u: f64) -> Result<Option<f64>> {
        let d = self.curve.d3(u)?;
        let cross12 = d.d1.crossed(&d.d2);
        let sq_norm1 = d.d1.square_magnitude();
        let norm1 = sq_norm1.sqrt();
        let norm1_cb = sq_norm1 * norm1;
        Ok(if norm1_cb < gp::resolution() { None } else { Some(cross12 / norm1_cb) })
    }

    /// IsMinKC: the radius of curvature has a minimum here.
    fn is_min_kc(&self, u: f64) -> Result<bool> {
        let mut delta = self.eps_x;
        let Some(curr) = self.curvature(u)? else { return Ok(false) };
        if u + delta > self.curve.last_parameter() {
            delta = -delta;
        }
        let Some(probe) = self.curvature(u + delta)? else { return Ok(false) };
        Ok(curr.abs() > probe.abs())
    }
}

impl Function for FuncCurExt2d<'_> {
    fn value(&mut self, u: f64, f: &mut f64) -> bool {
        let d = match self.curve.d3(u) {
            Ok(d) => d,
            Err(e) => {
                self.error.get_or_insert(e.into());
                return false;
            }
        };
        let cross12 = d.d1.crossed(&d.d2);
        let cross13 = d.d1.crossed(&d.d3);
        let dot12 = d.d1.dot(&d.d2);
        let sq_norm1 = d.d1.square_magnitude();
        let norm1 = sq_norm1.sqrt();
        let norm1_cb = sq_norm1 * norm1;
        let norm1_pow5 = norm1_cb * sq_norm1;
        if norm1_pow5 < gp::resolution() {
            return false;
        }
        *f = cross13 / norm1_cb - 3.0 * cross12 * dot12 / norm1_pow5;
        true
    }
}

impl FunctionWithDerivative for FuncCurExt2d<'_> {
    fn derivative(&mut self, u: f64, d: &mut f64) -> bool {
        let mut f = 0.0;
        self.values(u, &mut f, d)
    }
    fn values(&mut self, u: f64, f: &mut f64, d: &mut f64) -> bool {
        let mut f_next = 0.0;
        let mut delta = self.eps_x / 100.0;
        if u + delta > self.curve.last_parameter() {
            delta = -delta;
        }
        if !self.value(u, f) || !self.value(u + delta, &mut f_next) {
            return false;
        }
        *d = (f_next - *f) / delta;
        true
    }
}

/// GeomLProp_FuncCurNul2d: the sine of the angle between the first and the second derivative.
struct FuncCurNul2d<'a> {
    curve: &'a Curve2d,
    error: Option<Error>,
}

impl Function for FuncCurNul2d<'_> {
    fn value(&mut self, u: f64, f: &mut f64) -> bool {
        let mut d = 0.0;
        self.values(u, f, &mut d)
    }
}

impl FunctionWithDerivative for FuncCurNul2d<'_> {
    fn derivative(&mut self, u: f64, d: &mut f64) -> bool {
        let mut f = 0.0;
        self.values(u, &mut f, d)
    }
    fn values(&mut self, u: f64, f: &mut f64, d: &mut f64) -> bool {
        let v = match self.curve.d3(u) {
            Ok(v) => v,
            Err(e) => {
                self.error.get_or_insert(e.into());
                return false;
            }
        };
        let cross12 = v.d1.crossed(&v.d2);
        let cross13 = v.d1.crossed(&v.d3);
        let dot12 = v.d1.dot(&v.d2);
        let dot23 = v.d2.dot(&v.d3);
        let norm1 = v.d1.magnitude();
        let norm2 = v.d2.magnitude();
        *f = 0.0;
        *d = 0.0;
        if norm2 < 1.0e-4 {
            return true;
        }
        if norm1 * norm2 < gp::resolution() {
            return false;
        }
        let norm_prod = norm1 * norm2;
        *f = cross12 / norm_prod;
        *d = (cross13 - cross12 * dot12 / (norm1 * norm1) - cross12 * dot23 / (norm2 * norm2)) / norm_prod;
        true
    }
}
