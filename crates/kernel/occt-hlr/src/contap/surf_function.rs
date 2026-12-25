// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `Contap_SurfFunction.{hxx,lxx,cxx}`: the outline function on a surface, zero where the surface is seen from
//! the side, with the direction of the outline.

use crate::contap::{hcont_tool, surf_props, TFunction};
use occt_gp::{gp, Dir, Dir2d, Pnt, Vec3};
use occt_intss::adaptor::Surface;
use occt_intss::intwalk::iwalking::IWFunction;
use occt_intss::{Error, Result};
use occt_math::function::{FunctionSet, FunctionSetWithDerivatives};
use occt_math::{Matrix, Vector};
use std::f64::consts::PI;

/// From where the surface is seen, and what counts as its outline: myType with the fields that go with it.
#[derive(Clone, Copy, Debug)]
pub enum View {
    /// Contap_ContourStd: the normal is square to the direction.
    Direction(Dir),
    /// Contap_ContourPrs: the normal is square to the ray from the eye.
    Eye(Pnt),
    /// Contap_DraftStd: the normal has a given angle to the direction (the angle, and cos(PI / 2 + angle)).
    Draft(Dir, f64, f64),
}

impl View {
    /// Set(Direction, Angle)
    pub fn draft(d: Dir, angle: f64) -> View {
        View::Draft(d, angle, (PI / 2.0 + angle).cos())
    }
    pub fn function_type(&self) -> TFunction {
        match self {
            View::Direction(_) => TFunction::ContourStd,
            View::Eye(_) => TFunction::ContourPrs,
            View::Draft(..) => TFunction::DraftStd,
        }
    }
    pub(crate) fn value(&self, norm: &Vec3, p: &Pnt, mean: f64) -> f64 {
        match self {
            View::Direction(d) => norm.dot(&Vec3::from_dir(d)) / mean,
            View::Eye(eye) => norm.dot(&Vec3::from_points(eye, p)) / mean,
            View::Draft(d, _, cos_ang) => (norm.dot(&Vec3::from_dir(d)) - cos_ang * norm.magnitude()) / mean,
        }
    }
    pub(crate) fn gradient(&self, norm: &Vec3, dnu: &Vec3, dnv: &Vec3, p: &Pnt, mean: f64) -> (f64, f64) {
        match self {
            View::Direction(d) => {
                let d = Vec3::from_dir(d);
                (dnu.dot(&d) / mean, dnv.dot(&d) / mean)
            }
            View::Eye(eye) => {
                let ep = Vec3::from_points(eye, p);
                (dnu.dot(&ep) / mean, dnv.dot(&ep) / mean)
            }
            View::Draft(d, _, cos_ang) => {
                let d = Vec3::from_dir(d);
                // gp_Vec::Normalize's check is compiled out of OCCT's release build.
                let mut n = *norm;
                n.divide(norm.magnitude());
                let part = |dn: &Vec3| (dn.dot(&d) - cos_ang * dn.dot(&n)) / mean;
                (part(dnu), part(dnv))
            }
        }
    }
}

/// `Contap_SurfFunction`.
pub struct SurfFunction<'a> {
    surf: &'a Surface,
    mean: f64,
    view: View,
    tol: f64,
    solpt: Pnt,
    valf: f64,
    usol: f64,
    vsol: f64,
    fpu: f64,
    fpv: f64,
    d2d: Dir2d,
    d3d: Vec3,
    tangent: bool,
    computed: bool,
    derived: bool,
    err: Option<Error>,
}

/// The mean length of the normal on the sample points of the surface.
fn mean_of(s: &Surface) -> Result<f64> {
    let samples = hcont_tool::sample_points(s)?;
    let mut mean = 0.0;
    for (u, v) in &samples {
        mean += surf_props::normale(s, *u, *v)?.1.magnitude();
    }
    Ok(mean / samples.len() as f64)
}

impl<'a> SurfFunction<'a> {
    pub fn new(surf: &'a Surface, view: View) -> Result<Self> {
        Ok(Self {
            mean: mean_of(surf)?,
            surf,
            view,
            tol: 1.0e-6,
            solpt: Pnt::default(),
            valf: 0.0,
            usol: 0.0,
            vsol: 0.0,
            fpu: 0.0,
            fpv: 0.0,
            d2d: Dir2d::default(),
            d3d: Vec3::default(),
            tangent: false,
            computed: false,
            derived: false,
            err: None,
        })
    }

    /// Set(Tolerance)
    pub fn set_tolerance(&mut self, tol: f64) {
        self.tol = tol.max(1.0e-12);
    }
    pub fn view(&self) -> &View {
        &self.view
    }
    pub fn mean(&self) -> f64 {
        self.mean
    }
    pub fn surface(&self) -> &'a Surface {
        self.surf
    }
    /// The direction to look along at `p`: what ComputeInternalPoints crosses the outline's tangent with.
    pub(crate) fn regard(&self, p: &Pnt) -> Vec3 {
        match &self.view {
            View::Direction(d) | View::Draft(d, ..) => Vec3::from_dir(d),
            View::Eye(eye) => Vec3::from_points(eye, p),
        }
    }
    pub fn tolerance(&self) -> f64 {
        self.tol
    }
    pub fn point(&self) -> Pnt {
        self.solpt
    }

    fn derive(&mut self) -> Result<f64> {
        let (pt, norm, dnu, dnv) = surf_props::norm_and_dn(self.surf, self.usol, self.vsol)?;
        self.solpt = pt;
        (self.fpu, self.fpv) = self.view.gradient(&norm, &dnu, &dnv, &pt, self.mean);
        Ok(self.view.value(&norm, &pt, self.mean))
    }

    pub fn is_tangent(&mut self) -> Result<bool> {
        if !self.computed {
            self.computed = true;
            if !self.derived {
                self.derive()?;
                self.derived = true;
            }
            self.tangent = false;
            let d = (self.fpu * self.fpu + self.fpv * self.fpv).sqrt();
            if d <= gp::resolution() {
                self.tangent = true;
            } else {
                self.d2d = Dir2d::new(-self.fpv, self.fpu)?;
                let sd = self.surf.d1(self.usol, self.vsol)?;
                self.solpt = sd.p;
                self.d3d = Vec3::from_xyz(sd.d1u.xyz().multiplied(-self.fpv).added(sd.d1v.xyz().multiplied(self.fpu)));
                if self.d3d.magnitude() <= self.tol {
                    self.tangent = true;
                }
            }
        }
        Ok(self.tangent)
    }

    pub fn direction_3d(&mut self) -> Result<Vec3> {
        if self.is_tangent()? {
            return Err(Error::Failure("Contap_SurfFunction::Direction3d: StdFail_UndefinedDerivative"));
        }
        Ok(self.d3d)
    }

    pub fn direction_2d(&mut self) -> Result<Dir2d> {
        if self.is_tangent()? {
            return Err(Error::Failure("Contap_SurfFunction::Direction2d: StdFail_UndefinedDerivative"));
        }
        Ok(self.d2d)
    }

    fn keep<T>(&mut self, r: Result<T>) -> Option<T> {
        r.map_err(|e| self.err.get_or_insert(e)).ok()
    }

    /// The first evaluation error since the last call.
    pub fn check(&mut self) -> Result<()> {
        self.err.take().map_or(Ok(()), Err)
    }

    fn at(&mut self, x: &Vector) {
        self.usol = x[1];
        self.vsol = x[2];
        self.computed = false;
    }
}

impl FunctionSet for SurfFunction<'_> {
    fn nb_variables(&self) -> i32 {
        2
    }
    fn nb_equations(&self) -> i32 {
        1
    }
    fn value(&mut self, x: &Vector, f: &mut Vector) -> bool {
        self.at(x);
        self.derived = false;
        let r = surf_props::normale(self.surf, self.usol, self.vsol);
        let Some((pt, norm)) = self.keep(r) else { return false };
        self.solpt = pt;
        self.valf = self.view.value(&norm, &pt, self.mean);
        f[1] = self.valf;
        true
    }
}

impl FunctionSetWithDerivatives for SurfFunction<'_> {
    fn derivatives(&mut self, x: &Vector, grad: &mut Matrix) -> bool {
        self.at(x);
        let r = self.derive();
        if self.keep(r).is_none() {
            return false;
        }
        grad[(1, 1)] = self.fpu;
        grad[(1, 2)] = self.fpv;
        self.derived = true;
        true
    }
    fn values(&mut self, x: &Vector, f: &mut Vector, grad: &mut Matrix) -> bool {
        self.at(x);
        let r = self.derive();
        let Some(val) = self.keep(r) else { return false };
        self.valf = val;
        f[1] = val;
        grad[(1, 1)] = self.fpu;
        grad[(1, 2)] = self.fpv;
        self.derived = true;
        true
    }
}

impl<'a> IWFunction<'a> for SurfFunction<'a> {
    type Dup = SurfFunction<'a>;
    fn root(&self) -> f64 {
        self.valf
    }
    fn tolerance(&self) -> f64 {
        self.tol
    }
    fn point(&self) -> Pnt {
        self.solpt
    }
    fn is_tangent(&mut self) -> Result<bool> {
        SurfFunction::is_tangent(self)
    }
    fn direction_3d(&mut self) -> Result<Vec3> {
        SurfFunction::direction_3d(self)
    }
    fn direction_2d(&mut self) -> Result<Dir2d> {
        SurfFunction::direction_2d(self)
    }
    fn psurface(&self) -> Option<&'a Surface> {
        Some(self.surf)
    }
    /// Set(S): the searches set the surface the function has already.
    fn set_psurface(&mut self, ps: &'a Surface) {
        if !std::ptr::eq(ps, self.surf) {
            self.surf = ps;
            let r = mean_of(ps);
            if let Some(m) = self.keep(r) {
                self.mean = m;
            }
        }
        self.computed = false;
        self.derived = false;
    }
    fn take_error(&mut self) -> Option<Error> {
        self.err.take()
    }
    fn duplicate(&self) -> Self {
        SurfFunction { err: None, ..*self }
    }
}
