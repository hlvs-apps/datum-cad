// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `Contap_ArcFunction.{hxx,lxx,cxx}`: the outline function on an arc of the domain.

use crate::contap::surf_function::View;
use crate::contap::{hcont_tool, surf_props};
use occt_gp::Pnt;
use occt_intss::adaptor::{hsurface_tool, HCurve2d, Surface};
use occt_intss::intstart::search_on_boundaries::BoundaryFunction;
use occt_intss::intsurf::quadric::Quadric;
use occt_intss::{Error, Result};
use occt_math::function::{Function, FunctionWithDerivative};

/// `Contap_ArcFunction`.
pub struct ArcFunction<'a> {
    surf: &'a Surface,
    arc: Option<HCurve2d>,
    view: View,
    mean: f64,
    solpt: Pnt,
    seqpt: Vec<Pnt>,
    err: Option<Error>,
}

impl<'a> ArcFunction<'a> {
    /// `mean` is what [`crate::contap::SurfFunction`] found on the same surface.
    pub fn new(surf: &'a Surface, view: View, mean: f64) -> Self {
        ArcFunction { surf, arc: None, view, mean, solpt: Pnt::default(), seqpt: Vec::new(), err: None }
    }

    fn arc(&self) -> Result<&HCurve2d> {
        self.arc.as_ref().ok_or(Error::Failure("Contap_ArcFunction: no arc"))
    }

    fn try_value(&mut self, u: f64) -> Result<f64> {
        let p = self.arc()?.value(u)?;
        let (pt, norm) = surf_props::normale(self.surf, p.x(), p.y())?;
        self.solpt = pt;
        Ok(self.view.value(&norm, &pt, self.mean))
    }

    fn try_values(&mut self, u: f64) -> Result<(f64, f64)> {
        let c = self.arc()?.d1(u)?;
        let (pt, norm, dnu, dnv) = surf_props::norm_and_dn(self.surf, c.p.x(), c.p.y())?;
        self.solpt = pt;
        let f = self.view.value(&norm, &pt, self.mean);
        let (dfu, dfv) = self.view.gradient(&norm, &dnu, &dnv, &pt, self.mean);
        Ok((f, c.d1.x() * dfu + c.d1.y() * dfv))
    }

    fn keep<T>(&mut self, r: Result<T>) -> Option<T> {
        r.map_err(|e| self.err.get_or_insert(e)).ok()
    }
}

impl Function for ArcFunction<'_> {
    fn value(&mut self, u: f64, f: &mut f64) -> bool {
        let r = self.try_value(u);
        self.keep(r).map(|v| *f = v).is_some()
    }
    fn get_state_number(&mut self) -> i32 {
        self.seqpt.push(self.solpt);
        self.seqpt.len() as i32
    }
}

impl FunctionWithDerivative for ArcFunction<'_> {
    fn derivative(&mut self, u: f64, d: &mut f64) -> bool {
        let r = self.try_values(u);
        self.keep(r).map(|v| *d = v.1).is_some()
    }
    fn values(&mut self, u: f64, f: &mut f64, d: &mut f64) -> bool {
        let r = self.try_values(u);
        self.keep(r).map(|v| (*f, *d) = v).is_some()
    }
}

impl BoundaryFunction for ArcFunction<'_> {
    fn set_arc(&mut self, a: &HCurve2d) {
        self.arc = Some(a.clone());
        self.seqpt.clear();
    }
    fn nb_samples(&self) -> Result<i32> {
        Ok(hsurface_tool::nb_samples_u(self.surf)?
            .max(hsurface_tool::nb_samples_v(self.surf)?)
            .max(hcont_tool::nb_samples_on_arc(self.arc()?)?))
    }
    fn valpoint(&self, index: i32) -> Result<Pnt> {
        usize::try_from(index - 1)
            .ok()
            .and_then(|i| self.seqpt.get(i).copied())
            .ok_or(Error::OutOfRange("Contap_ArcFunction::Valpoint"))
    }
    fn last_computed_point(&self) -> Pnt {
        self.solpt
    }
    /// The quadric is never set: the search goes by the roots of the function.
    fn quadric(&self) -> Quadric {
        Quadric::default()
    }
    fn surface(&self) -> Option<&Surface> {
        Some(self.surf)
    }
    fn take_error(&mut self) -> Option<Error> {
        self.err.take()
    }
}
