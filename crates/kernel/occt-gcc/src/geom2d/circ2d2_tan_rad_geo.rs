// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Circ2d2TanRadGeo.

use super::curve_tool::{int_conic_curve, QualifiedCurve};
use crate::ent::{Position, QualifiedCirc, QualifiedLin};
use crate::error::{Error, Result};
use crate::util::{circ2d, cmax, cmin, dir2d, dir2d_xy, Arr1};
use occt_geom::{Adaptor2dCurve, OffsetAdaptorCurve2d};
use occt_gp::{elclib, precision, Ax2d, Circ2d, Dir2d, Lin2d, Pnt2d, Vec2d};
use occt_int2d::{Conic2d, Domain, GInter, Intersection};
use occt_math::poly::epsilon;
use std::f64::consts::PI;

/// The most solutions OCCT looks for.
const NB_SOL_MAX: i32 = 16;

#[derive(Clone, Debug)]
pub struct Circ2d2TanRadGeo {
    well_done: bool,
    nbr_sol: i32,
    cirsol: Arr1<Circ2d>,
    qualifier1: Arr1<Position>,
    qualifier2: Arr1<Position>,
    the_same1: Arr1<i32>,
    the_same2: Arr1<i32>,
    pnttg1sol: Arr1<Pnt2d>,
    pnttg2sol: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    par2sol: Arr1<f64>,
    pararg1: Arr1<f64>,
    pararg2: Arr1<f64>,
}

impl Circ2d2TanRadGeo {
    fn empty(n: i32) -> Circ2d2TanRadGeo {
        Circ2d2TanRadGeo {
            well_done: false,
            nbr_sol: 0,
            cirsol: Arr1::new(n),
            qualifier1: Arr1::new(n),
            qualifier2: Arr1::new(n),
            the_same1: Arr1::new(n),
            the_same2: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            pnttg2sol: Arr1::new(n),
            par1sol: Arr1::new(n),
            par2sol: Arr1::new(n),
            pararg1: Arr1::new(n),
            pararg2: Arr1::new(n),
        }
    }

    /// Geom2dGcc_Circ2d2TanRadGeo::Geom2dGcc_Circ2d2TanRadGeo(GccEnt_QualifiedLin Qualified1, Geom2dGcc_QCurve Qualified2, double Radius, double Tolerance)
    pub fn lin_curve(
        qualified1: &QualifiedLin,
        qualified2: &QualifiedCurve,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanRadGeo> {
        let mut s = Circ2d2TanRadGeo::empty(NB_SOL_MAX);

        let tol = tolerance.abs();
        let thefirst = -100000.0;
        let thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        let dirx = Dir2d::DX;
        let mut cote1: Arr1<f64> = Arr1::new(2);
        let mut cote2: Arr1<f64> = Arr1::new(2);
        let mut nbrcote1 = 0;
        let mut nbrcote2 = 0;
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let l1 = qualified1.qualified();
        let x1dir = l1.direction().x();
        let y1dir = l1.direction().y();
        let lxloc = l1.location().x();
        let lyloc = l1.location().y();
        let origin1 = Pnt2d::new(lxloc, lyloc);
        let norm_l1 = dir2d(-y1dir, x1dir);
        let cu2 = qualified2.qualified();
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if qualified1.is_enclosed() && qualified2.is_enclosed() {
                nbrcote1 = 1;
                nbrcote2 = 1;
                cote1.set(1, radius)?;
                cote2.set(1, radius)?;
            } else if qualified1.is_enclosed() && qualified2.is_outside() {
                nbrcote1 = 1;
                nbrcote2 = 1;
                cote1.set(1, radius)?;
                cote2.set(1, -radius)?;
            } else if qualified1.is_outside() && qualified2.is_enclosed() {
                nbrcote1 = 1;
                nbrcote2 = 1;
                cote1.set(1, -radius)?;
                cote2.set(1, radius)?;
            } else if qualified1.is_outside() && qualified2.is_outside() {
                nbrcote1 = 1;
                nbrcote2 = 1;
                cote1.set(1, -radius)?;
                cote2.set(1, -radius)?;
            }
            if qualified1.is_enclosed() && qualified2.is_unqualified() {
                nbrcote1 = 1;
                nbrcote2 = 2;
                cote1.set(1, radius)?;
                cote2.set(1, radius)?;
                cote2.set(2, -radius)?;
            }
            if qualified1.is_unqualified() && qualified2.is_enclosed() {
                nbrcote1 = 2;
                nbrcote2 = 1;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
                cote2.set(1, radius)?;
            } else if qualified1.is_outside() && qualified2.is_unqualified() {
                nbrcote1 = 1;
                nbrcote2 = 2;
                cote1.set(1, -radius)?;
                cote2.set(1, radius)?;
                cote2.set(2, -radius)?;
            }
            if qualified1.is_unqualified() && qualified2.is_outside() {
                nbrcote1 = 2;
                nbrcote2 = 1;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
                cote2.set(1, -radius)?;
            } else if qualified1.is_unqualified() && qualified2.is_unqualified() {
                nbrcote1 = 2;
                nbrcote2 = 2;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
                cote2.set(1, radius)?;
                cote2.set(2, -radius)?;
            }
            let dir = dir2d(-y1dir, x1dir);
            for jcote1 in 1..=nbrcote1 {
                let point = Pnt2d::from_xy(l1.location().xy() + cote1.at(jcote1)? * dir.xy());
                let line = Lin2d::new(point, *l1.direction());
                let d1 = Domain::default();
                let mut jcote2 = 1;
                while jcote2 <= nbrcote2 && s.nbr_sol < NB_SOL_MAX {
                    occt_parallel::tick();
                    let h_cu2 = cu2;
                    let c2 = OffsetAdaptorCurve2d::new(h_cu2, -cote2.at(jcote2)?);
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
                    let intp = int_conic_curve(&Conic2d::Lin(line), &d1, &c2, &d2, tol, tol)?;
                    if intp.is_done() {
                        if !intp.is_empty()? {
                            let mut i = 1;
                            while i <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                                occt_parallel::tick();
                                s.nbr_sol += 1;
                                let center = *intp.point(i)?.value();
                                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                let dc1 = dir2d_xy(origin1.xy() - center.xy());
                                s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                if !qualified1.is_unqualified() {
                                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                } else if dc1.dot(&norm_l1) > 0.0 {
                                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                } else {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                }
                                s.the_same1.set(s.nbr_sol, 0)?;
                                s.the_same2.set(s.nbr_sol, 0)?;
                                s.pararg1.set(s.nbr_sol, intp.point(i)?.param_on_first())?;
                                s.pararg2.set(s.nbr_sol, intp.point(i)?.param_on_second())?;
                                s.pnttg1sol
                                    .set(s.nbr_sol, elclib::value_lin2d(s.pararg1.at(s.nbr_sol)?, &l1))?;
                                s.pnttg2sol.set(s.nbr_sol, cu2.value(s.pararg2.at(s.nbr_sol)?)?)?;
                                s.par1sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                                )?;
                                s.par2sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                )?;
                                i += 1;
                            }
                        }
                        s.well_done = true;
                    }
                    jcote2 += 1;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanRadGeo::Geom2dGcc_Circ2d2TanRadGeo(GccEnt_QualifiedCirc Qualified1, Geom2dGcc_QCurve Qualified2, double Radius, double Tolerance)
    pub fn circ_curve(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCurve,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanRadGeo> {
        let mut s = Circ2d2TanRadGeo::empty(NB_SOL_MAX);

        let tol = tolerance.abs();
        let thefirst = -100000.0;
        let thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        let dirx = Dir2d::DX;
        let mut cote1: Arr1<f64> = Arr1::new(2);
        let mut cote2: Arr1<f64> = Arr1::new(2);
        let mut nbrcote1 = 0;
        let mut nbrcote2 = 0;
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let c1 = qualified1.qualified();
        let center1 = *c1.location();
        let cu2 = qualified2.qualified();
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if qualified1.is_enclosed() && qualified2.is_enclosed() {
                nbrcote1 = 1;
                nbrcote2 = 1;
                cote1.set(1, radius)?;
                cote2.set(1, radius)?;
            } else if qualified1.is_enclosed() && qualified2.is_outside() {
                nbrcote1 = 1;
                nbrcote2 = 1;
                cote1.set(1, radius)?;
                cote2.set(1, -radius)?;
            } else if qualified1.is_outside() && qualified2.is_enclosed() {
                nbrcote1 = 1;
                nbrcote2 = 1;
                cote1.set(1, -radius)?;
                cote2.set(1, radius)?;
            } else if qualified1.is_outside() && qualified2.is_outside() {
                nbrcote1 = 1;
                nbrcote2 = 1;
                cote1.set(1, -radius)?;
                cote2.set(1, -radius)?;
            }
            if qualified1.is_enclosed() && qualified2.is_unqualified() {
                nbrcote1 = 1;
                nbrcote2 = 2;
                cote1.set(1, radius)?;
                cote2.set(1, radius)?;
                cote2.set(2, -radius)?;
            }
            if qualified1.is_unqualified() && qualified2.is_enclosed() {
                nbrcote1 = 2;
                nbrcote2 = 1;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
                cote2.set(1, radius)?;
            } else if qualified1.is_outside() && qualified2.is_unqualified() {
                nbrcote1 = 1;
                nbrcote2 = 2;
                cote1.set(1, -radius)?;
                cote2.set(1, radius)?;
                cote2.set(2, -radius)?;
            }
            if qualified1.is_unqualified() && qualified2.is_outside() {
                nbrcote1 = 2;
                nbrcote2 = 1;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
                cote2.set(1, -radius)?;
            } else if qualified1.is_unqualified() && qualified2.is_unqualified() {
                nbrcote1 = 2;
                nbrcote2 = 2;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
                cote2.set(1, radius)?;
                cote2.set(2, -radius)?;
            }
            let r1 = c1.radius();
            let mut intp: Intersection;
            let mut jcote1 = 1;
            while jcote1 <= nbrcote1 && s.nbr_sol < NB_SOL_MAX {
                occt_parallel::tick();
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
                for jcote2 in 1..=nbrcote2 {
                    let h_cu2 = cu2;
                    let c2 = OffsetAdaptorCurve2d::new(h_cu2, -cote2.at(jcote2)?);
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
                    intp = int_conic_curve(&Conic2d::Circ(circ), &d1, &c2, &d2, tol, tol)?;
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
                                s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                s.the_same1.set(s.nbr_sol, 0)?;
                                s.the_same2.set(s.nbr_sol, 0)?;
                                s.pararg1.set(s.nbr_sol, intp.point(i)?.param_on_first())?;
                                s.pararg2.set(s.nbr_sol, intp.point(i)?.param_on_second())?;
                                s.pnttg1sol
                                    .set(s.nbr_sol, elclib::value_circ2d(s.pararg1.at(s.nbr_sol)?, &c1))?;
                                s.pnttg2sol.set(s.nbr_sol, cu2.value(s.pararg2.at(s.nbr_sol)?)?)?;
                                s.par1sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                                )?;
                                s.par2sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                )?;
                                i += 1;
                            }
                        }
                        s.well_done = true;
                    }
                }
                jcote1 += 1;
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanRadGeo::Geom2dGcc_Circ2d2TanRadGeo(Geom2dGcc_QCurve Qualified1, gp_Pnt2d Point2, double Radius, double Tolerance)
    pub fn curve_pnt(
        qualified1: &QualifiedCurve,
        point2: &Pnt2d,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanRadGeo> {
        let mut s = Circ2d2TanRadGeo::empty(NB_SOL_MAX);

        let tol = tolerance.abs();
        let thefirst = -100000.0;
        let thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        let dirx = Dir2d::DX;
        let mut cote1: Arr1<f64> = Arr1::new(2);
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
            let circ = circ2d(&Ax2d::new(*point2, Dir2d::DX), radius);
            let mut d1 = Domain::new(
                &elclib::value_circ2d(0.0, &circ),
                0.0,
                tol,
                &elclib::value_circ2d(PI + PI, &circ),
                PI + PI,
                tol,
            );
            d1.set_equivalent_parameters(0.0, PI + PI)?;
            let mut intp: Intersection;
            let mut jcote1 = 1;
            while jcote1 <= nbrcote1 && s.nbr_sol < NB_SOL_MAX {
                occt_parallel::tick();
                let h_cu1 = cu1;
                let cu2 = OffsetAdaptorCurve2d::new(h_cu1, -cote1.at(jcote1)?);
                firstparam = cmax(cu2.first_parameter(), thefirst);
                lastparam = cmin(cu2.last_parameter(), thelast);
                let d2 = Domain::new(
                    &cu2.value(firstparam)?,
                    firstparam,
                    tol,
                    &cu2.value(lastparam)?,
                    lastparam,
                    tol,
                );
                intp = int_conic_curve(&Conic2d::Circ(circ), &d1, &cu2, &d2, tol, tol)?;
                if intp.is_done() {
                    if !intp.is_empty()? {
                        let mut i = 1;
                        while i <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                            occt_parallel::tick();
                            s.nbr_sol += 1;
                            let center = *intp.point(i)?.value();
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                            s.the_same1.set(s.nbr_sol, 0)?;
                            s.the_same2.set(s.nbr_sol, 0)?;
                            s.pararg1.set(s.nbr_sol, intp.point(i)?.param_on_second())?;
                            s.pararg2.set(s.nbr_sol, 0.0)?;
                            s.pnttg1sol.set(s.nbr_sol, cu1.value(s.pararg1.at(s.nbr_sol)?)?)?;
                            s.pnttg2sol.set(s.nbr_sol, *point2)?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.par2sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                            )?;
                            i += 1;
                        }
                    }
                    s.well_done = true;
                }
                jcote1 += 1;
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanRadGeo::Geom2dGcc_Circ2d2TanRadGeo(Geom2dGcc_QCurve Qualified1, Geom2dGcc_QCurve Qualified2, double Radius, double Tolerance)
    pub fn curve_curve(
        qualified1: &QualifiedCurve,
        qualified2: &QualifiedCurve,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanRadGeo> {
        let mut s = Circ2d2TanRadGeo::empty(NB_SOL_MAX);

        let tol = tolerance.abs();
        let dirx = Dir2d::DX;
        let mut cote1: Arr1<f64> = Arr1::new(2);
        let mut cote2: Arr1<f64> = Arr1::new(2);
        let mut nbrcote1 = 0;
        let mut nbrcote2 = 0;
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let cu1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if qualified1.is_enclosed() && qualified2.is_enclosed() {
                nbrcote1 = 1;
                nbrcote2 = 1;
                cote1.set(1, radius)?;
                cote2.set(1, radius)?;
            } else if qualified1.is_enclosed() && qualified2.is_outside() {
                nbrcote1 = 1;
                nbrcote2 = 1;
                cote1.set(1, radius)?;
                cote2.set(1, -radius)?;
            } else if qualified1.is_outside() && qualified2.is_enclosed() {
                nbrcote1 = 1;
                nbrcote2 = 1;
                cote1.set(1, -radius)?;
                cote2.set(1, radius)?;
            } else if qualified1.is_outside() && qualified2.is_outside() {
                nbrcote1 = 1;
                nbrcote2 = 1;
                cote1.set(1, -radius)?;
                cote2.set(1, -radius)?;
            }
            if qualified1.is_enclosed() && qualified2.is_unqualified() {
                nbrcote1 = 1;
                nbrcote2 = 2;
                cote1.set(1, radius)?;
                cote2.set(1, radius)?;
                cote2.set(2, -radius)?;
            }
            if qualified1.is_unqualified() && qualified2.is_enclosed() {
                nbrcote1 = 2;
                nbrcote2 = 1;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
                cote2.set(1, radius)?;
            } else if qualified1.is_outside() && qualified2.is_unqualified() {
                nbrcote1 = 1;
                nbrcote2 = 2;
                cote1.set(1, -radius)?;
                cote2.set(1, radius)?;
                cote2.set(2, -radius)?;
            }
            if qualified1.is_unqualified() && qualified2.is_outside() {
                nbrcote1 = 2;
                nbrcote2 = 1;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
                cote2.set(1, -radius)?;
            } else if qualified1.is_unqualified() && qualified2.is_unqualified() {
                nbrcote1 = 2;
                nbrcote2 = 2;
                cote1.set(1, radius)?;
                cote1.set(2, -radius)?;
                cote2.set(1, radius)?;
                cote2.set(2, -radius)?;
            }
            let mut intp = GInter::new();
            for jcote1 in 1..=nbrcote1 {
                let h_cu1 = cu1;
                let c1 = OffsetAdaptorCurve2d::new(h_cu1, -cote1.at(jcote1)?);
                let mut jcote2 = 1;
                while jcote2 <= nbrcote2 && s.nbr_sol < NB_SOL_MAX {
                    occt_parallel::tick();
                    let h_cu2 = cu2;
                    let c2 = OffsetAdaptorCurve2d::new(h_cu2, -cote2.at(jcote2)?);
                    intp.perform(&c1, &c2, tol, tol)?;
                    if intp.is_done() {
                        if !intp.is_empty()? {
                            let a_sq_approx_tol = precision::approximation() * precision::approximation();
                            let mut i = 1;
                            while i <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                                occt_parallel::tick();
                                let mut a_u0 = intp.point(i)?.param_on_first();
                                let mut a_v0 = intp.point(i)?.param_on_second();
                                let a_u1 = a_u0 - precision::p_approximation();
                                let a_v1 = a_v0 - precision::p_approximation();
                                let a_u2 = a_u0 + precision::p_approximation();
                                let a_v2 = a_v0 + precision::p_approximation();
                                let p11 = c1.value(a_u1)?;
                                let p12 = c2.value(a_v1)?;
                                let p21 = c1.value(a_u2)?;
                                let p22 = c2.value(a_v2)?;
                                let a_dist1112 = p11.square_distance(&p12);
                                let a_dist1122 = p11.square_distance(&p22);
                                let a_dist1221 = p12.square_distance(&p21);
                                let a_dist2122 = p21.square_distance(&p22);
                                if cmin(a_dist1112, a_dist1122) <= a_sq_approx_tol
                                    && cmin(a_dist1221, a_dist2122) <= a_sq_approx_tol
                                {
                                    (a_u0, a_v0) = prec_root(&c1, &c2, a_u0, a_v0)?;
                                }
                                s.nbr_sol += 1;
                                let center = c1.value(a_u0)?;
                                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                s.the_same1.set(s.nbr_sol, 0)?;
                                s.the_same2.set(s.nbr_sol, 0)?;
                                s.pararg1.set(s.nbr_sol, intp.point(i)?.param_on_first())?;
                                s.pararg2.set(s.nbr_sol, intp.point(i)?.param_on_second())?;
                                s.pnttg1sol.set(s.nbr_sol, cu1.value(s.pararg1.at(s.nbr_sol)?)?)?;
                                s.pnttg2sol.set(s.nbr_sol, cu2.value(s.pararg2.at(s.nbr_sol)?)?)?;
                                s.par1sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                                )?;
                                s.par2sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                )?;
                                i += 1;
                            }
                        }
                        s.well_done = true;
                    }
                    jcote2 += 1;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanRadGeo::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Circ2d2TanRadGeo::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// Geom2dGcc_Circ2d2TanRadGeo::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        Ok(self.cirsol.at(index)?)
    }

    /// Geom2dGcc_Circ2d2TanRadGeo::WhichQualifier(int Index, GccEnt_Position Qualif1, GccEnt_Position Qualif2)
    pub fn which_qualifier(&self, index: i32) -> Result<(Position, Position)> {
        let qualif1: Position;
        let qualif2: Position;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            qualif1 = self.qualifier1.at(index)?;
            qualif2 = self.qualifier2.at(index)?;
        }
        Ok((qualif1, qualif2))
    }

    /// Geom2dGcc_Circ2d2TanRadGeo::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency1(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            if self.the_same1.at(index)? == 0 {
                par_sol = self.par1sol.at(index)?;
                par_arg = self.pararg1.at(index)?;
                pnt_sol = self.pnttg1sol.at(index)?;
            } else {
                return Err(Error::NotDone);
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2d2TanRadGeo::Tangency2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency2(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            if self.the_same2.at(index)? == 0 {
                par_sol = self.par2sol.at(index)?;
                par_arg = self.pararg2.at(index)?;
                pnt_sol = self.pnttg2sol.at(index)?;
            } else {
                return Err(Error::NotDone);
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2d2TanRadGeo::IsTheSame1(int Index)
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

    /// Geom2dGcc_Circ2d2TanRadGeo::IsTheSame2(int Index)
    pub fn is_the_same2(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.the_same2.at(index)? == 0 {
            return Ok(false);
        }
        Ok(true)
    }
}

/// Whether two numbers differ by less than the smallest double (IsEqual of Standard_Real.hxx).
fn is_equal(a: f64, b: f64) -> bool {
    (a - b).abs() < f64::MIN_POSITIVE
}

/// PrecRoot: moves a crossing of two curves that run nearly in the same direction to where they are nearest, by
/// Newton's method on the two scalar products of the connecting vector and the tangents. Returns the parameters.
fn prec_root(
    the_c1: &OffsetAdaptorCurve2d,
    the_c2: &OffsetAdaptorCurve2d,
    the_u0: f64,
    the_v0: f64,
) -> Result<(f64, f64)> {
    let mut the_ufinal = the_u0;
    let mut the_vfinal = the_v0;
    const NB_ITER_MAX: i32 = 100;
    let (mut a_u, mut a_v) = (the_u0, the_v0);
    let mut a_nb_iter = 0;
    let (mut a_step_u, mut a_step_v) = (0.0, 0.0);
    let mut a_sq_dist_prev = -f64::MAX;
    let mut cu = the_c1.d2(a_u)?;
    let mut cv = the_c2.d2(a_v)?;
    let a_cr_prod = cu.d1.crossed(&cv.d1).abs();
    if a_cr_prod * a_cr_prod > 1.0e-6 * cu.d1.square_magnitude() * cv.d1.square_magnitude() {
        return Ok((the_ufinal, the_vfinal));
    }
    loop {
        occt_parallel::tick();
        a_nb_iter += 1;
        let a_vuv = Vec2d::from_points(&cv.p, &cu.p);
        let a_sq_dist = a_vuv.square_magnitude();
        if is_equal(a_sq_dist, 0.0) {
            break;
        }
        if a_nb_iter == 1 || a_sq_dist < a_sq_dist_prev {
            a_sq_dist_prev = a_sq_dist;
            the_ufinal = a_u;
            the_vfinal = a_v;
        }
        let a_g1 = cu.d1.magnitude();
        let a_g2 = cv.d1.magnitude();
        // A point without a tangent is left alone.
        if is_equal(a_g1, 0.0) || is_equal(a_g2, 0.0) {
            break;
        }
        let a_f1 = a_vuv.dot(&cu.d1);
        let a_f2 = a_vuv.dot(&cv.d1);
        let a_fi_u = a_vuv.dot(&cu.d2);
        let a_fi_v = a_vuv.dot(&cv.d2);
        let a_psi_u = cu.d1.dot(&cu.d2);
        let a_psi_v = cv.d1.dot(&cv.d2);
        let a_theta = cu.d1.dot(&cv.d1);
        let a_s1 = a_f1 / a_g1;
        let a_s2 = a_f2 / a_g2;
        let a_ds1u = (a_g1 * a_g1 + a_fi_u) / a_g1 - (a_s1 * a_psi_u / (a_g1 * a_g1));
        let a_ds1v = -a_theta / a_g1;
        let a_ds2u = a_theta / a_g2;
        let a_ds2v = (a_fi_v - a_g2 * a_g2) / a_g2 - (a_s2 * a_psi_v / (a_g2 * a_g2));
        let a_det = a_ds1u * a_ds2v - a_ds1v * a_ds2u;
        if is_equal(a_det, 0.0) {
            if !is_equal(a_step_v, 0.0) && !is_equal(a_ds1u, 0.0) {
                a_v += a_step_v;
                a_u -= (a_ds1v * a_step_v - a_s1) / a_ds1u;
            } else if !is_equal(a_step_u, 0.0) && !is_equal(a_ds1v, 0.0) {
                a_u += a_step_u;
                a_v -= (a_ds1u * a_step_u - a_s1) / a_ds1v;
            } else {
                break;
            }
        } else {
            a_step_u = -(a_s1 * a_ds2v - a_s2 * a_ds1v) / a_det;
            a_step_v = -(a_s2 * a_ds1u - a_s1 * a_ds2u) / a_det;
            if a_step_u.abs() < epsilon(a_u.abs()) && a_step_v.abs() < epsilon(a_v.abs()) {
                break;
            }
            a_u += a_step_u;
            a_v += a_step_v;
        }
        cu = the_c1.d2(a_u)?;
        cv = the_c2.d2(a_v)?;
        if a_nb_iter > NB_ITER_MAX {
            break;
        }
    }
    Ok((the_ufinal, the_vfinal))
}
