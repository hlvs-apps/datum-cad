// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `PerformApprox` of ProjLib_ProjectOnPlane.cxx (ModelingData/TKGeomBase/ProjLib), for the two crates that project a
//! curve onto a plane: each has its own kind of curve.

use occt_bspl::bsplclib;
use occt_geom::{BSplineCurve, CurveType};
use occt_gp::{precision, Ax3, Dir, Pnt, Pnt2d, Vec2d, Vec3};

use crate::app_cont::AppContFunction;
use crate::app_par_curves::Constraint;
use crate::compute_cline::ComputeCLine;
use crate::error::{Error, Result};

/// `ProjLib_OnPlane`: a curve, given by its point and its first derivative, projected onto `plane` along `dir`.
pub struct OnPlane<'a, V, D> {
    pub first: f64,
    pub last: f64,
    pub value: V,
    pub d1: D,
    pub plane: &'a Ax3,
    pub dir: &'a Dir,
}

impl<E, V, D> AppContFunction for OnPlane<'_, V, D>
where
    E: From<Error>,
    V: Fn(f64) -> std::result::Result<Pnt, E>,
    D: Fn(f64) -> std::result::Result<Vec3, E>,
{
    type Error = E;
    fn nb_pnt(&self) -> i32 {
        1
    }
    fn nb_pnt2d(&self) -> i32 {
        0
    }
    fn first_parameter(&self) -> f64 {
        self.first
    }
    fn last_parameter(&self) -> f64 {
        self.last
    }
    /// `OnPlane_Value`
    fn value(&self, t: f64, _: &mut [Pnt2d], p: &mut [Pnt]) -> std::result::Result<bool, E> {
        let point = (self.value)(t)?;
        let z = self.plane.direction();
        let mut alpha = Vec3::from_points(&point, self.plane.location()).dot(&Vec3::from_dir(z));
        alpha /= self.dir.dot(z);
        p[0].set_xyz(point.xyz() + alpha * self.dir.xyz());
        Ok(true)
    }
    /// `OnPlane_D1`
    fn d1(&self, t: f64, _: &mut [Vec2d], v: &mut [Vec3]) -> std::result::Result<bool, E> {
        let d = (self.d1)(t)?;
        let z = self.plane.direction();
        let mut alpha = d.dot(&Vec3::from_dir(z));
        alpha /= self.dir.dot(z);
        v[0] = Vec3(d.xyz() - alpha * self.dir.xyz());
        Ok(true)
    }
}

/// Approx_FitAndDivide on the projection `f` of a curve of the kind `ty`.
pub fn fit_on_plane<F: AppContFunction + ?Sized>(f: &F, ty: CurveType) -> std::result::Result<ComputeCLine, F::Error> {
    let (deg, nb_segm) = match ty {
        CurveType::Parabola => (2, 100),
        CurveType::Hyperbola => (14, 1000),
        _ => (8, 100),
    };
    let ends = Constraint::TangencyPoint;
    let mut fit = ComputeCLine::new(deg, deg, precision::approximation(), precision::p_approximation(), true, ends, ends);
    fit.set_max_segments(nb_segm);
    fit.perform(f)?;
    Ok(fit)
}

/// The Bezier pieces raised to one degree and joined, knots smoothed. None when not everything was approximated.
pub fn joined_pieces(fit: &ComputeCLine) -> Result<Option<BSplineCurve>> {
    if !fit.is_all_approximated() {
        return Ok(None);
    }
    let nb_curves = fit.nb_multi_curves();
    let max_deg = (1..=nb_curves).map(|i| fit.value(i).degree()).fold(0, i32::max);
    let mut poles: Vec<Pnt> = Vec::with_capacity((max_deg * nb_curves + 1) as usize);
    let mut knots = vec![0.0; (nb_curves + 1) as usize];
    let mut err_max = 0.0f64;
    for i in 1..=nb_curves {
        (knots[(i - 1) as usize], knots[i as usize]) = fit.parameters(i);
        let (e3, _) = fit.error(i);
        err_max = if err_max < e3 { e3 } else { err_max };
        let mc = fit.value(i);
        let mut local: Vec<Pnt> = mc.curve3(1).iter().map(|p| Pnt::new(p[0], p[1], p[2])).collect();
        if max_deg > mc.degree() {
            let mut raised = vec![Pnt::default(); (max_deg + 1) as usize];
            bsplclib::bezier_increase_degree::<Pnt, 3>(max_deg, &local, None, &mut raised, None);
            local = raised;
        }
        // The first pole of a piece takes the place of the last one before it.
        poles.pop();
        poles.extend(local.iter().take((max_deg + 1) as usize));
    }
    let mut mults = vec![max_deg; knots.len()];
    mults[0] = max_deg + 1;
    mults[nb_curves as usize] = max_deg + 1;
    let mut bs = BSplineCurve::new(poles, knots, mults, max_deg, false)?;
    for i in 2..=nb_curves {
        if bs.multiplicity(i)? == max_deg {
            bs.remove_knot(i, max_deg - 1, err_max)?;
        }
    }
    Ok(Some(bs))
}
