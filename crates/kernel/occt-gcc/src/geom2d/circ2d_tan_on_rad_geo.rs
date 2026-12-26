// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Circ2dTanOnRadGeo.

use super::curve_tool::{int_conic_curve, QualifiedCurve};
use crate::ent::{Position, QualifiedCirc, QualifiedLin};
use crate::error::{Error, Result};
use crate::util::{circ2d, cmax, cmin, dir2d, dir2d_xy, Arr1};
use occt_geom::{Adaptor2dCurve, Geom2dAdaptorCurve, OffsetAdaptorCurve2d};
use occt_gp::{elclib, Ax2d, Circ2d, Dir2d, Lin2d, Pnt2d};
use occt_int2d::{Conic2d, Domain, GInter, Intersection};
use std::f64::consts::PI;

/// The most solutions OCCT looks for.
const NB_SOL_MAX: i32 = 8;

#[derive(Clone, Debug)]
pub struct Circ2dTanOnRadGeo {
    well_done: bool,
    nbr_sol: i32,
    cirsol: Arr1<Circ2d>,
    qualifier1: Arr1<Position>,
    the_same1: Arr1<i32>,
    pnttg1sol: Arr1<Pnt2d>,
    pntcen3: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    pararg1: Arr1<f64>,
    parcen3: Arr1<f64>,
}

impl Circ2dTanOnRadGeo {
    fn empty(n: i32) -> Circ2dTanOnRadGeo {
        Circ2dTanOnRadGeo {
            well_done: false,
            nbr_sol: 0,
            cirsol: Arr1::new(n),
            qualifier1: Arr1::new(n),
            the_same1: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            pntcen3: Arr1::new(n),
            par1sol: Arr1::new(n),
            pararg1: Arr1::new(n),
            parcen3: Arr1::new(n),
        }
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::Geom2dGcc_Circ2dTanOnRadGeo(Geom2dGcc_QCurve Qualified1, gp_Lin2d OnLine, double Radius, double Tolerance)
    pub fn curve_lin(
        qualified1: &QualifiedCurve,
        on_line: &Lin2d,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2dTanOnRadGeo> {
        let mut s = Circ2dTanOnRadGeo::empty(NB_SOL_MAX);

        let dirx = Dir2d::DX;
        let tol = tolerance.abs();
        let thefirst = -100000.0;
        let thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut nbrcote1 = 0;
        let mut coef: Arr1<f64> = Arr1::new(2);
        let cu1 = qualified1.qualified();
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if qualified1.is_enclosed() {
                nbrcote1 = 1;
                coef.set(1, radius)?;
            } else if qualified1.is_outside() {
                nbrcote1 = 1;
                coef.set(1, -radius)?;
            } else if qualified1.is_unqualified() {
                nbrcote1 = 2;
                coef.set(1, radius)?;
                coef.set(2, -radius)?;
            }
            let d1 = Domain::default();
            let mut intp: Intersection;
            for jcote1 in 1..=nbrcote1 {
                let h_cu1 = cu1;
                let c2 = OffsetAdaptorCurve2d::new(h_cu1, -coef.at(jcote1)?);
                firstparam = cmax(c2.first_parameter(), thefirst);
                lastparam = cmin(c2.last_parameter(), thelast);
                let d2 = Domain::new(
                    &c2.value(firstparam)?,
                    firstparam,
                    tol,
                    &c2.value(lastparam)?,
                    lastparam,
                    tol,
                );
                intp = int_conic_curve(&Conic2d::Lin(*on_line), &d1, &c2, &d2, tol, tol)?;
                if intp.is_done() {
                    if !intp.is_empty()? {
                        let mut i = 1;
                        while i <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                            occt_parallel::tick();
                            s.nbr_sol += 1;
                            let center = *intp.point(i)?.value();
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            s.the_same1.set(s.nbr_sol, 0)?;
                            s.pararg1.set(s.nbr_sol, intp.point(i)?.param_on_second())?;
                            s.parcen3.set(s.nbr_sol, intp.point(i)?.param_on_first())?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.pnttg1sol.set(s.nbr_sol, cu1.value(s.pararg1.at(s.nbr_sol)?)?)?;
                            s.pntcen3.set(s.nbr_sol, center)?;
                            i += 1;
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::Geom2dGcc_Circ2dTanOnRadGeo(Geom2dGcc_QCurve Qualified1, gp_Circ2d OnCirc, double Radius, double Tolerance)
    pub fn curve_circ(
        qualified1: &QualifiedCurve,
        on_circ: &Circ2d,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2dTanOnRadGeo> {
        let mut s = Circ2dTanOnRadGeo::empty(NB_SOL_MAX);

        let dirx = Dir2d::DX;
        let thefirst = -100000.0;
        let thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        let tol = tolerance.abs();
        let mut nbrcote1 = 0;
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut cote1: Arr1<f64> = Arr1::new(2);
        let cu1 = qualified1.qualified();
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if qualified1.is_enclosed() {
                nbrcote1 = 1;
                cote1.set(1, radius)?;
            } else if qualified1.is_outside() {
                nbrcote1 = 1;
                cote1.set(1, -radius)?;
            } else if qualified1.is_unqualified() {
                nbrcote1 = 2;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
            }
            let mut d1 = Domain::new(
                &elclib::value_circ2d(0.0, on_circ),
                0.0,
                tol,
                &elclib::value_circ2d(2.0 * PI, on_circ),
                2.0 * PI,
                tol,
            );
            d1.set_equivalent_parameters(0.0, 2.0 * PI)?;
            let mut intp: Intersection;
            for jcote1 in 1..=nbrcote1 {
                let h_cu1 = cu1;
                let c2 = OffsetAdaptorCurve2d::new(h_cu1, -cote1.at(jcote1)?);
                firstparam = cmax(c2.first_parameter(), thefirst);
                lastparam = cmin(c2.last_parameter(), thelast);
                let d2 = Domain::new(
                    &c2.value(firstparam)?,
                    firstparam,
                    tol,
                    &c2.value(lastparam)?,
                    lastparam,
                    tol,
                );
                intp = int_conic_curve(&Conic2d::Circ(*on_circ), &d1, &c2, &d2, tol, tol)?;
                if intp.is_done() {
                    if !intp.is_empty()? {
                        let mut i = 1;
                        while i <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                            occt_parallel::tick();
                            s.nbr_sol += 1;
                            let center = *intp.point(i)?.value();
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            s.the_same1.set(s.nbr_sol, 0)?;
                            s.pararg1.set(s.nbr_sol, intp.point(i)?.param_on_second())?;
                            s.parcen3.set(s.nbr_sol, intp.point(i)?.param_on_first())?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.pnttg1sol.set(s.nbr_sol, cu1.value(s.pararg1.at(s.nbr_sol)?)?)?;
                            s.pntcen3.set(s.nbr_sol, center)?;
                            i += 1;
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::Geom2dGcc_Circ2dTanOnRadGeo(GccEnt_QualifiedCirc Qualified1, Geom2dAdaptor_Curve OnCurv, double Radius, double Tolerance)
    pub fn circ_curve(
        qualified1: &QualifiedCirc,
        on_curv: &Geom2dAdaptorCurve,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2dTanOnRadGeo> {
        let mut s = Circ2dTanOnRadGeo::empty(NB_SOL_MAX);

        let dirx = Dir2d::DX;
        let thefirst = -100000.0;
        let thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        let tol = tolerance.abs();
        let mut nbrcote1 = 0;
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut cote1: Arr1<f64> = Arr1::new(2);
        let c1 = qualified1.qualified();
        let center1 = *c1.location();
        let r1 = c1.radius();
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if qualified1.is_enclosed() {
                nbrcote1 = 1;
                cote1.set(1, radius)?;
            } else if qualified1.is_outside() {
                nbrcote1 = 1;
                cote1.set(1, -radius)?;
            } else if qualified1.is_unqualified() {
                nbrcote1 = 2;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
            }
            let mut intp: Intersection;
            for jcote1 in 1..=nbrcote1 {
                let circ = circ2d(&c1.x_axis(), r1 + cote1.at(jcote1)?);
                let mut d1 = Domain::new(
                    &elclib::value_circ2d(0.0, &circ),
                    0.0,
                    tol,
                    &elclib::value_circ2d(2.0 * PI, &circ),
                    2.0 * PI,
                    tol,
                );
                d1.set_equivalent_parameters(0.0, 2.0 * PI)?;
                firstparam = cmax(on_curv.first_parameter(), thefirst);
                lastparam = cmin(on_curv.last_parameter(), thelast);
                let d2 = Domain::new(
                    &on_curv.value(firstparam)?,
                    firstparam,
                    tol,
                    &on_curv.value(lastparam)?,
                    lastparam,
                    tol,
                );
                intp = int_conic_curve(&Conic2d::Circ(circ), &d1, on_curv, &d2, tol, tol)?;
                if intp.is_done() {
                    if !intp.is_empty()? {
                        let mut i = 1;
                        while i <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                            occt_parallel::tick();
                            s.nbr_sol += 1;
                            let center = *intp.point(i)?.value();
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            let distcc1 = center.distance(&center1);
                            if !qualified1.is_unqualified() {
                                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            } else if (distcc1 + radius - r1).abs() < tol {
                                s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                            } else if (distcc1 - r1 - radius).abs() < tol {
                                s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                            } else {
                                s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                            }
                            s.the_same1.set(s.nbr_sol, 0)?;
                            s.pararg1.set(s.nbr_sol, intp.point(i)?.param_on_first())?;
                            s.parcen3.set(s.nbr_sol, intp.point(i)?.param_on_second())?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.pnttg1sol
                                .set(s.nbr_sol, elclib::value_circ2d(s.pararg1.at(s.nbr_sol)?, &c1))?;
                            s.pntcen3.set(s.nbr_sol, center)?;
                            i += 1;
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::Geom2dGcc_Circ2dTanOnRadGeo(GccEnt_QualifiedLin Qualified1, Geom2dAdaptor_Curve OnCurv, double Radius, double Tolerance)
    pub fn lin_curve(
        qualified1: &QualifiedLin,
        on_curv: &Geom2dAdaptorCurve,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2dTanOnRadGeo> {
        let mut s = Circ2dTanOnRadGeo::empty(NB_SOL_MAX);

        let dirx = Dir2d::DX;
        let thefirst = -100000.0;
        let thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        let tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified()) {
            return Err(Error::BadQualifier);
        }
        let mut nbrcote1 = 0;
        let mut cote1: Arr1<f64> = Arr1::new(2);
        let l1 = qualified1.qualified();
        let origin1 = *l1.location();
        let dir1 = *l1.direction();
        let norm1 = dir2d(-dir1.y(), dir1.x());
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if qualified1.is_enclosed() {
                nbrcote1 = 1;
                cote1.set(1, radius)?;
            } else if qualified1.is_outside() {
                nbrcote1 = 1;
                cote1.set(1, -radius)?;
            } else if qualified1.is_unqualified() {
                nbrcote1 = 2;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
            }
            let mut intp: Intersection;
            for jcote1 in 1..=nbrcote1 {
                let point = Pnt2d::from_xy(dir1.xy() + cote1.at(jcote1)? * norm1.xy());
                let line = Lin2d::new(point, dir1);
                let d1 = Domain::default();
                firstparam = cmax(on_curv.first_parameter(), thefirst);
                lastparam = cmin(on_curv.last_parameter(), thelast);
                let d2 = Domain::new(
                    &on_curv.value(firstparam)?,
                    firstparam,
                    tol,
                    &on_curv.value(lastparam)?,
                    lastparam,
                    tol,
                );
                intp = int_conic_curve(&Conic2d::Lin(line), &d1, on_curv, &d2, tol, tol)?;
                if intp.is_done() {
                    if !intp.is_empty()? {
                        let mut i = 1;
                        while i <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                            occt_parallel::tick();
                            s.nbr_sol += 1;
                            let center = *intp.point(i)?.value();
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            let dc1 = dir2d_xy(origin1.xy() - center.xy());
                            if !qualified1.is_unqualified() {
                                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            } else if dc1.dot(&norm1) > 0.0 {
                                s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                            } else {
                                s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                            }
                            s.the_same1.set(s.nbr_sol, 0)?;
                            s.pararg1.set(s.nbr_sol, intp.point(i)?.param_on_first())?;
                            s.parcen3.set(s.nbr_sol, intp.point(i)?.param_on_second())?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.pnttg1sol
                                .set(s.nbr_sol, elclib::value_lin2d(s.pararg1.at(s.nbr_sol)?, &l1))?;
                            s.pntcen3.set(s.nbr_sol, center)?;
                            i += 1;
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::Geom2dGcc_Circ2dTanOnRadGeo(Geom2dGcc_QCurve Qualified1, Geom2dAdaptor_Curve OnCurv, double Radius, double Tolerance)
    pub fn curve_curve(
        qualified1: &QualifiedCurve,
        on_curv: &Geom2dAdaptorCurve,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2dTanOnRadGeo> {
        let mut s = Circ2dTanOnRadGeo::empty(NB_SOL_MAX);

        let dirx = Dir2d::DX;
        let thefirst = -100000.0;
        let thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        let tol = tolerance.abs();
        let mut nbrcote1 = 0;
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut cote1: Arr1<f64> = Arr1::new(2);
        let cu1 = qualified1.qualified();
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if qualified1.is_enclosed() {
                nbrcote1 = 1;
                cote1.set(1, radius)?;
            } else if qualified1.is_outside() {
                nbrcote1 = 1;
                cote1.set(1, -radius)?;
            } else if qualified1.is_unqualified() {
                nbrcote1 = 2;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
            }
            let mut intp = GInter::new();
            for jcote1 in 1..=nbrcote1 {
                let h_cu1 = cu1;
                let c1 = OffsetAdaptorCurve2d::new(h_cu1, -cote1.at(jcote1)?);
                firstparam = cmax(c1.first_parameter(), thefirst);
                lastparam = cmin(c1.last_parameter(), thelast);
                let d1 = Domain::new(
                    &c1.value(firstparam)?,
                    firstparam,
                    tol,
                    &c1.value(lastparam)?,
                    lastparam,
                    tol,
                );
                let h_on_curv = on_curv;
                let c2 = OffsetAdaptorCurve2d::unloaded(h_on_curv);
                firstparam = cmax(c2.first_parameter(), thefirst);
                lastparam = cmin(c2.last_parameter(), thelast);
                let d2 = Domain::new(
                    &c2.value(firstparam)?,
                    firstparam,
                    tol,
                    &c2.value(lastparam)?,
                    lastparam,
                    tol,
                );
                intp.perform_domains(&c1, &d1, &c2, &d2, tol, tol)?;
                if intp.is_done() {
                    if !intp.is_empty()? {
                        let mut i = 1;
                        while i <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                            occt_parallel::tick();
                            s.nbr_sol += 1;
                            let center = *intp.point(i)?.value();
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            s.the_same1.set(s.nbr_sol, 0)?;
                            s.pararg1.set(s.nbr_sol, intp.point(i)?.param_on_first())?;
                            s.parcen3.set(s.nbr_sol, intp.point(i)?.param_on_second())?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.pnttg1sol.set(s.nbr_sol, cu1.value(s.pararg1.at(s.nbr_sol)?)?)?;
                            s.pntcen3.set(s.nbr_sol, center)?;
                            i += 1;
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::Geom2dGcc_Circ2dTanOnRadGeo(gp_Pnt2d Point1, Geom2dAdaptor_Curve OnCurv, double Radius, double Tolerance)
    pub fn pnt_curve(
        point1: &Pnt2d,
        on_curv: &Geom2dAdaptorCurve,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2dTanOnRadGeo> {
        let mut s = Circ2dTanOnRadGeo::empty(NB_SOL_MAX);

        let dirx = Dir2d::DX;
        let thefirst = -100000.0;
        let thelast = 100000.0;
        let firstparam: f64;
        let lastparam: f64;
        let tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            let circ = circ2d(&Ax2d::new(*point1, Dir2d::DX), radius);
            let mut d1 = Domain::new(
                &elclib::value_circ2d(0.0, &circ),
                0.0,
                tol,
                &elclib::value_circ2d(2.0 * PI, &circ),
                2.0 * PI,
                tol,
            );
            d1.set_equivalent_parameters(0.0, 2.0 * PI)?;
            firstparam = cmax(on_curv.first_parameter(), thefirst);
            lastparam = cmin(on_curv.last_parameter(), thelast);
            let d2 = Domain::new(
                &on_curv.value(firstparam)?,
                firstparam,
                tol,
                &on_curv.value(lastparam)?,
                lastparam,
                tol,
            );
            let intp = int_conic_curve(&Conic2d::Circ(circ), &d1, on_curv, &d2, tol, tol)?;
            if intp.is_done() {
                if !intp.is_empty()? {
                    let mut i = 1;
                    while i <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                        occt_parallel::tick();
                        s.nbr_sol += 1;
                        let center = *intp.point(i)?.value();
                        s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                        s.qualifier1.set(s.nbr_sol, Position::NoQualifier)?;
                        s.the_same1.set(s.nbr_sol, 0)?;
                        s.pararg1.set(s.nbr_sol, intp.point(i)?.param_on_first())?;
                        s.parcen3.set(s.nbr_sol, intp.point(i)?.param_on_second())?;
                        s.par1sol.set(
                            s.nbr_sol,
                            elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                        )?;
                        s.pnttg1sol.set(s.nbr_sol, *point1)?;
                        s.pntcen3.set(s.nbr_sol, center)?;
                        i += 1;
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        if index > self.nbr_sol || index <= 0 {
            return Err(Error::OutOfRange);
        }
        Ok(self.cirsol.at(index)?)
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::WhichQualifier(int Index, GccEnt_Position Qualif1)
    pub fn which_qualifier(&self, index: i32) -> Result<Position> {
        let qualif1: Position;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            qualif1 = self.qualifier1.at(index)?;
        }
        Ok(qualif1)
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency1(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            par_sol = self.par1sol.at(index)?;
            par_arg = self.pararg1.at(index)?;
            pnt_sol = self.pnttg1sol.at(index)?;
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::CenterOn3(int Index, double ParArg, gp_Pnt2d PntSol)
    pub fn center_on3(&self, index: i32) -> Result<(f64, Pnt2d)> {
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            par_arg = self.parcen3.at(index)?;
            pnt_sol = self.pnttg1sol.at(index)?;
        }
        Ok((par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2dTanOnRadGeo::IsTheSame1(int Index)
    pub fn is_the_same1(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.the_same1.at(index)? == 0 {
            return Ok(false);
        }
        Ok(true)
    }
}
