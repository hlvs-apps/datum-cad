// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomFill_Boundary` with `GeomFill_SimpleBound`, `GeomFill_BoundWithSurf` and `GeomFill_DegeneratedBound`.

use std::cell::RefCell;

use occt_brepadaptor::{CurveAdaptor, CurveOnSurface};
use occt_gp::{Pnt, Vec3};

use crate::law::{reparametrize, LawBSpFunc, LawFunction};
use crate::{Error, Result};

#[derive(Clone, Debug)]
enum Kind {
    Simple(Box<CurveAdaptor>),
    WithSurf(Box<CurveOnSurface>),
    Degenerated { point: Pnt, first: f64, last: f64 },
}

/// `GeomFill_Boundary`: one border of a filling.
#[derive(Clone, Debug)]
pub struct Boundary {
    kind: Kind,
    /// The parameter of the curve over the parameter of the border.
    par: Option<RefCell<LawBSpFunc>>,
    tol3d: f64,
    tolang: f64,
}

const NO_NORMALS: Error = Error::Failure("GeomFill_Boundary::Norm : Undefined normals");

impl Boundary {
    fn new(kind: Kind, tol3d: f64, tolang: f64) -> Self {
        Self { kind, par: None, tol3d, tolang }
    }

    /// `GeomFill_SimpleBound`: the surface goes through the curve.
    pub fn simple(curve: CurveAdaptor, tol3d: f64, tolang: f64) -> Self {
        Self::new(Kind::Simple(Box::new(curve)), tol3d, tolang)
    }

    /// `GeomFill_BoundWithSurf`: the surface goes through a curve on another surface and touches that surface there.
    pub fn with_surf(curve: CurveOnSurface, tol3d: f64, tolang: f64) -> Self {
        Self::new(Kind::WithSurf(Box::new(curve)), tol3d, tolang)
    }

    /// `GeomFill_DegeneratedBound`: a border that is one point.
    pub fn degenerated(point: Pnt, first: f64, last: f64, tol3d: f64, tolang: f64) -> Self {
        Self::new(Kind::Degenerated { point, first, last }, tol3d, tolang)
    }

    pub fn tol3d(&self) -> f64 {
        self.tol3d
    }

    pub fn set_tol3d(&mut self, tol: f64) {
        self.tol3d = tol;
    }

    pub fn tolang(&self) -> f64 {
        self.tolang
    }

    pub fn set_tolang(&mut self, tol: f64) {
        self.tolang = tol;
    }

    pub fn has_normals(&self) -> bool {
        matches!(self.kind, Kind::WithSurf(_))
    }

    pub fn is_degenerated(&self) -> bool {
        matches!(self.kind, Kind::Degenerated { .. })
    }

    fn parameter(&self, u: f64) -> Result<f64> {
        self.par.as_ref().map_or(Ok(u), |p| p.borrow_mut().value(u))
    }

    fn parameter_d1(&self, u: f64) -> Result<(f64, f64)> {
        self.par.as_ref().map_or(Ok((u, 1.0)), |p| p.borrow_mut().d1(u))
    }

    pub fn value(&self, u: f64) -> Result<Pnt> {
        match &self.kind {
            Kind::Simple(c) => Ok(c.value(self.parameter(u)?)?),
            Kind::WithSurf(c) => Ok(c.value(self.parameter(u)?)?),
            Kind::Degenerated { point, .. } => Ok(*point),
        }
    }

    pub fn d1(&self, u: f64) -> Result<(Pnt, Vec3)> {
        let (x, dx) = self.parameter_d1(u)?;
        let d = match &self.kind {
            Kind::Simple(c) => c.d1(x)?,
            Kind::WithSurf(c) => c.d1(x)?,
            Kind::Degenerated { point, .. } => return Ok((*point, Vec3::default())),
        };
        Ok((d.p, d.d1.multiplied(dx)))
    }

    /// `Norm`: the normal of the surface that is touched.
    pub fn norm(&self, u: f64) -> Result<Vec3> {
        let Kind::WithSurf(c) = &self.kind else { return Err(NO_NORMALS) };
        let (curve, surf) = (c.get_curve().ok_or(NO_NORMALS)?, c.get_surface().ok_or(NO_NORMALS)?);
        let uv = curve.value(self.parameter(u)?)?;
        let d = surf.d1(uv.x(), uv.y())?;
        Ok(d.d1u.crossed(&d.d1v).normalized()?)
    }

    pub fn d1_norm(&self, u: f64) -> Result<(Vec3, Vec3)> {
        let Kind::WithSurf(c) = &self.kind else { return Err(NO_NORMALS) };
        let (curve, surf) = (c.get_curve().ok_or(NO_NORMALS)?, c.get_surface().ok_or(NO_NORMALS)?);
        let (w, dw) = self.parameter_d1(u)?;
        let uv = curve.d1(w)?;
        let (dx, dy) = (uv.d1.x() * dw, uv.d1.y() * dw);
        let d = surf.d2(uv.p.x(), uv.p.y())?;
        let (su, sv) = (d.d1u, d.d1v);
        let n = su.crossed(&sv).normalized()?;
        let (nsuu, nsuv, nsvv) = (n.dot(&d.d2u), n.dot(&d.d2uv), n.dot(&d.d2v));
        let (susu, susv, svsv) = (su.dot(&su), su.dot(&sv), sv.dot(&sv));
        let deno = (susu * svsv) - (susv * susv);
        if deno.abs() < 1.0e-16 {
            // (OCCT multiplies by the step where it means to divide.)
            let step = self.norm(u + 1.0e-12)?;
            return Ok((n, n.multiplied(-1.0).added(&step).multiplied(1.0e-12)));
        }
        let a = (-nsuu * svsv + nsuv * susv) / deno;
        let b = (nsuu * susv - nsuv * susu) / deno;
        let c = (-nsuv * svsv + nsvv * susv) / deno;
        let d = (nsuv * susv - nsvv * susu) / deno;
        let along_u = su.multiplied(a).added(&sv.multiplied(b)).multiplied(dx);
        let along_v = su.multiplied(c).added(&sv.multiplied(d)).multiplied(dy);
        Ok((n, along_u.added(&along_v)))
    }

    /// `Reparametrize`: parameters from `first` to `last`, in the order of the length, from the other end when `rev`.
    #[allow(clippy::too_many_arguments)]
    pub fn reparametrize(&mut self, first: f64, last: f64, has_df: bool, has_dl: bool, df: f64, dl: f64, rev: bool) -> Result<()> {
        let curve = match &mut self.kind {
            Kind::Degenerated { first: f, last: l, .. } => {
                (*f, *l) = (first, last);
                return Ok(());
            }
            Kind::Simple(c) => reparametrize(c, first, last, has_df, has_dl, df, dl, rev, 30)?,
            Kind::WithSurf(c) => reparametrize(&CurveAdaptor::OnSurface(c.clone()), first, last, has_df, has_dl, df, dl, rev, 30)?,
        };
        let mut par = LawBSpFunc::new();
        par.set_curve(curve);
        self.par = Some(RefCell::new(par));
        Ok(())
    }

    pub fn bounds(&self) -> Result<(f64, f64)> {
        if let Some(p) = &self.par {
            return p.borrow_mut().bounds();
        }
        Ok(match &self.kind {
            Kind::Simple(c) => (c.first_parameter(), c.last_parameter()),
            Kind::WithSurf(c) => (c.first_parameter(), c.last_parameter()),
            Kind::Degenerated { first, last, .. } => (*first, *last),
        })
    }

    /// `Points`: both ends.
    pub fn points(&self) -> Result<(Pnt, Pnt)> {
        let (f, l) = self.bounds()?;
        Ok((self.value(f)?, self.value(l)?))
    }
}
