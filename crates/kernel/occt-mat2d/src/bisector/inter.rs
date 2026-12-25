// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Bisector_Inter: the crossings of two bisectors, interval by interval.

use std::sync::Arc;

use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d};
use occt_geom::Geom2dAdaptorCurve;
use occt_gp::{elclib, precision, Ax2d, Dir2d, Pnt2d};
use occt_int2d::{Domain, GInter, Intersection, IntersectionPoint, Transition};
use occt_math::BissecNewton;

use super::{Bisec, BisecCC, BisectorCurve, FunctionInter};
use crate::{Error, Result};

/// Bisector_Inter
#[derive(Clone, Debug, Default)]
pub struct Inter {
    base: Intersection,
}

impl std::ops::Deref for Inter {
    type Target = Intersection;
    fn deref(&self) -> &Intersection {
        &self.base
    }
}

/// ConstructSegment: the line that has the parameter `umin` at the first point.
fn construct_segment(pmin: &Pnt2d, pmax: &Pnt2d, umin: f64) -> Result<HCurve2d> {
    let dir = Dir2d::new(pmax.x() - pmin.x(), pmax.y() - pmin.y())?;
    let loc = Pnt2d::new(pmin.x() - umin * dir.x(), pmin.y() - umin * dir.y());
    Ok(Arc::new(Curve2d::Line(Line2d::new(Ax2d::new(loc, dir)))))
}

/// The pieces of a bisector inside a domain. `last_index`: the number of the interval that may be an extension at the
/// end.
///
/// OCCT puts a piece at the index of its interval but counts the pieces, so with a first interval outside the domain it
/// would read an entry that was never written. The pieces lie side by side here.
fn pieces(bis: &HCurve2d, d: &Domain, last_index: usize) -> Result<Vec<(HCurve2d, Domain)>> {
    let curve = BisectorCurve::of(bis).ok_or(Error::NoSuchObject("Bisector_Curve"))?;
    let min_domain = if d.has_first_point() { d.first_parameter()? } else { -f64::MAX };
    let max_domain = if d.has_last_point() { d.last_parameter()? } else { f64::MAX };
    let mut r = Vec::new();
    for (i, (umin, umax)) in curve.intervals().into_iter().enumerate() {
        let index = i + 1;
        if umax > min_domain && umin < max_domain {
            let umin = if umin < min_domain { min_domain } else { umin };
            let umax = if max_domain < umax { max_domain } else { umax };
            let pmin = bis.d0(umin)?;
            let pmax = bis.d0(umax)?;
            let mut sd = Domain::default();
            sd.set_values(&pmin, umin, d.first_tolerance()?, &pmax, umax, d.last_tolerance()?);
            let extension =
                (index == 1 && curve.is_extend_at_start()) || (index == last_index && curve.is_extend_at_end());
            r.push((if extension { construct_segment(&pmin, &pmax, umin)? } else { bis.clone() }, sd));
        }
    }
    Ok(r)
}

impl Inter {
    /// Perform(C1, D1, C2, D2, TolConf, Tol, ComunElement). `common_element`: the bisectors have the second curve of
    /// the first and the first curve of the second in common.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        c1: &Bisec,
        d1: &Domain,
        c2: &Bisec,
        d2: &Domain,
        tol_conf: f64,
        tol: f64,
        common_element: bool,
    ) -> Result<Inter> {
        let bis1 = c1.value().basis_curve();
        let bis2 = c2.value().basis_curve();
        let nb1 = BisectorCurve::of(bis1).ok_or(Error::NoSuchObject("Bisector_Curve"))?.intervals().len();
        let parts1 = pieces(bis1, d1, nb1)?;
        // OCCT asks the first bisector for the number of intervals here as well.
        let parts2 = pieces(bis2, d2, nb1)?;
        let mut r = Inter::default();
        for (s1, sd1) in &parts1 {
            for (s2, sd2) in &parts2 {
                r.single_perform(s1, sd1, s2, sd2, tol_conf, tol, common_element)?;
            }
        }
        Ok(r)
    }

    /// SinglePerform
    #[allow(clippy::too_many_arguments)]
    fn single_perform(
        &mut self,
        bis1: &HCurve2d,
        d1: &Domain,
        bis2: &HCurve2d,
        d2: &Domain,
        tol_conf: f64,
        tol: f64,
        common_element: bool,
    ) -> Result<()> {
        let (kind1, kind2) = (BisectorCurve::of(bis1), BisectorCurve::of(bis2));
        let is_ana = |k: &Option<BisectorCurve>| matches!(k, Some(BisectorCurve::Ana(_)));
        let is_pc = |k: &Option<BisectorCurve>| matches!(k, Some(BisectorCurve::PC(_)));
        if is_ana(&kind1) || is_ana(&kind2) {
            let line_or_conic = |k: &Option<BisectorCurve>, c: &HCurve2d| match k {
                Some(BisectorCurve::Ana(a)) => a.geom2d_curve().clone(),
                _ => c.clone(),
            };
            let (c1, c2) = (line_or_conic(&kind1, bis1), line_or_conic(&kind2, bis2));
            self.test_bounds(&c1, d1, &c2, d2, tol_conf)?;
            self.intersect(&c1, d1, &c2, d2, tol_conf, tol)
        } else if is_pc(&kind1) || is_pc(&kind2) {
            self.intersect(bis1, d1, bis2, d2, tol_conf, tol)
        } else if let (true, Some(BisectorCurve::CC(b1)), Some(BisectorCurve::CC(b2))) = (common_element, kind1, kind2) {
            self.neighbour_perform(b1, d1, b2, d2, tol)
        } else {
            // One of the two is the segment of an extension.
            self.test_bounds(bis1, d1, bis2, d2, tol_conf)?;
            self.intersect(bis1, d1, bis2, d2, tol_conf, tol)
        }
    }

    fn intersect(&mut self, c1: &HCurve2d, d1: &Domain, c2: &HCurve2d, d2: &Domain, tol_conf: f64, tol: f64) -> Result<()> {
        let a1 = Geom2dAdaptorCurve::new(c1)?;
        let a2 = Geom2dAdaptorCurve::new(c2)?;
        let mut inter = GInter::new();
        inter.perform_domains(&a1, d1, &a2, d2, tol_conf, tol)?;
        self.base.append_inter(
            &inter,
            d1.first_parameter()?,
            d1.last_parameter()?,
            d2.first_parameter()?,
            d2.last_parameter()?,
        )?;
        Ok(())
    }

    /// NeighbourPerform: two computed bisectors, of A and B and of B and C. Both are given the parameters of B; the
    /// crossing is where their distances from B are equal.
    fn neighbour_perform(&mut self, bis1: &BisecCC, d1: &Domain, bis2: &BisecCC, d2: &Domain, tol: f64) -> Result<()> {
        let eps = precision::p_confusion();
        let bis_temp = bis2.change_guide();
        let guide = bis2.curve2();
        let mut umax = bis2.value_and_dist(d2.first_parameter()?)?.u2;
        let mut umin = bis2.value_and_dist(d2.last_parameter()?)?.u2;
        let (f1, l1) = (d1.first_parameter()?, d1.last_parameter()?);
        if umin < f1 {
            umin = f1;
        }
        if l1 < umax {
            umax = l1;
        }
        self.base.set_done(true);
        if umin - eps > umax + eps {
            return Ok(());
        }
        let mut f = FunctionInter { curve: guide, bisector1: bis1, bisector2: &bis_temp, error: None };
        let mut solution = BissecNewton::new(tol);
        solution.perform(&mut f, umin, umax, 20);
        if let Some(e) = f.error {
            return Err(e);
        }
        if !solution.is_done() {
            return Ok(());
        }
        let u_sol = solution.root()?;
        let l = bis_temp.value_and_dist(u_sol)?;
        let (t1, t2) = (Transition::default(), Transition::default());
        self.base.append_point(IntersectionPoint::new(l.p, u_sol, l.u2, t1, t2, false));
        Ok(())
    }

    /// TestBound with a line and another curve, in either order.
    fn test_bounds(&mut self, c1: &HCurve2d, d1: &Domain, c2: &HCurve2d, d2: &Domain, tol_conf: f64) -> Result<()> {
        match (&**c1, &**c2) {
            (Curve2d::Line(_), Curve2d::Line(_)) => Ok(()),
            (Curve2d::Line(l), _) => self.test_bound(l, d1, c2, d2, tol_conf, false),
            (_, Curve2d::Line(l)) => self.test_bound(l, d2, c1, d1, tol_conf, true),
            _ => Ok(()),
        }
    }

    /// TestBound: the ends of the second curve that lie on the line are crossings.
    fn test_bound(
        &mut self,
        line: &Line2d,
        d1: &Domain,
        bis2: &HCurve2d,
        d2: &Domain,
        tol: f64,
        reverse: bool,
    ) -> Result<()> {
        let l1 = line.lin2d();
        let bisec_algo = matches!(BisectorCurve::of(bis2), Some(BisectorCurve::CC(_)));
        let (f2, last2) = (d2.first_parameter()?, d2.last_parameter()?);
        let ends = [(f2, bis2.d0(f2)?), (last2, bis2.d0(last2)?)];
        for (u2, mut p) in ends {
            if l1.distance(&p) < tol {
                let u1 = elclib::parameter_lin2d(&l1, &p);
                if d1.first_parameter()? - d1.first_tolerance()? < u1 && d1.last_parameter()? + d1.last_tolerance()? > u1
                {
                    if bisec_algo {
                        p = elclib::value_lin2d(u1, &l1);
                    }
                    let (t1, t2) = (Transition::default(), Transition::default());
                    self.base.append_point(IntersectionPoint::new(p, u1, u2, t1, t2, reverse));
                }
            }
        }
        Ok(())
    }
}
