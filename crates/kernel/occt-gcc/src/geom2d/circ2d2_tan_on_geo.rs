// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Circ2d2TanOnGeo.

use super::curve_tool::int_conic_curve;
use crate::ana::{Circ2dBisec, CircLin2dBisec, CircPnt2dBisec, Lin2dBisec, LinPnt2dBisec, Pnt2dBisec};
use crate::bisec::IType;
use crate::ent::{Position, QualifiedCirc, QualifiedLin};
use crate::error::{Error, Result};
use crate::util::{circ2d, cmax, cmin, dir2d, dir2d_xy, Arr1};
use occt_geom::{Adaptor2dCurve, Geom2dAdaptorCurve, OffsetAdaptorCurve2d};
use occt_gp::{elclib, Ax2d, Circ2d, Dir2d, Pnt2d, XY};
use occt_int2d::{Conic2d, Domain, Intersection};
use std::f64::consts::PI;

/// The most solutions OCCT looks for.
const NB_SOL_MAX: i32 = 8;

#[derive(Clone, Debug)]
pub struct Circ2d2TanOnGeo {
    well_done: bool,
    nbr_sol: i32,
    cirsol: Arr1<Circ2d>,
    qualifier1: Arr1<Position>,
    qualifier2: Arr1<Position>,
    the_same1: Arr1<i32>,
    the_same2: Arr1<i32>,
    pnttg1sol: Arr1<Pnt2d>,
    pnttg2sol: Arr1<Pnt2d>,
    pntcen: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    par2sol: Arr1<f64>,
    pararg1: Arr1<f64>,
    pararg2: Arr1<f64>,
    parcen3: Arr1<f64>,
}

impl Circ2d2TanOnGeo {
    fn empty(n: i32) -> Circ2d2TanOnGeo {
        Circ2d2TanOnGeo {
            well_done: false,
            nbr_sol: 0,
            cirsol: Arr1::new(n),
            qualifier1: Arr1::new(n),
            qualifier2: Arr1::new(n),
            the_same1: Arr1::new(n),
            the_same2: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            pnttg2sol: Arr1::new(n),
            pntcen: Arr1::new(n),
            par1sol: Arr1::new(n),
            par2sol: Arr1::new(n),
            pararg1: Arr1::new(n),
            pararg2: Arr1::new(n),
            parcen3: Arr1::new(n),
        }
    }

    /// Geom2dGcc_Circ2d2TanOnGeo::Geom2dGcc_Circ2d2TanOnGeo(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedCirc Qualified2, Geom2dAdaptor_Curve OnCurv, double Tolerance)
    pub fn circ_circ_curve(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCirc,
        on_curv: &Geom2dAdaptorCurve,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnGeo> {
        let mut s = Circ2d2TanOnGeo::empty(NB_SOL_MAX);

        s.well_done = false;
        let mut thefirst = -100000.0;
        let mut thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        let mut tol = tolerance.abs();
        s.nbr_sol = 0;
        let mut rbid: Arr1<f64> = Arr1::new(2);
        let mut r_bid: Arr1<f64> = Arr1::new(2);
        let mut radius: Arr1<f64> = Arr1::new(2);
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
        let mut c1 = qualified1.qualified();
        let mut c2 = qualified2.qualified();
        let mut r1 = c1.radius();
        let mut r2 = c2.radius();
        let mut dirx = Dir2d::DX;
        let mut center1 = *c1.location();
        let mut center2 = *c2.location();
        let mut bis = Circ2dBisec::circ_circ(&c1, &c2)?;
        if bis.is_done() {
            let mut intp: Intersection;
            let mut nbsolution = bis.nb_solutions()?;
            let h_cu2 = on_curv;
            let mut cu2 = OffsetAdaptorCurve2d::new(h_cu2, 0.0);
            firstparam = cmax(cu2.first_parameter(), thefirst);
            lastparam = cmin(cu2.last_parameter(), thelast);
            let mut d2 = Domain::new(
                &cu2.value(firstparam)?,
                firstparam,
                tol,
                &cu2.value(lastparam)?,
                lastparam,
                tol,
            );
            let mut tol1 = tolerance.abs();
            let mut tol2 = tol1;
            for i in 1..=nbsolution {
                let mut sol = bis.this_solution(i)?;
                let mut type_ = sol.arc_type();
                match type_ {
                    IType::Cir => {
                        let mut circ = sol.circle()?;
                        let mut d1 = Domain::new(
                            &elclib::value_circ2d(0.0, &circ),
                            0.0,
                            tol1,
                            &elclib::value_circ2d(2.0 * PI, &circ),
                            2.0 * PI,
                            tol2,
                        );
                        d1.set_equivalent_parameters(0.0, 2.0 * PI)?;
                        intp = int_conic_curve(&Conic2d::Circ(circ), &d1, &cu2, &d2, tol1, tol2)?;
                    }
                    IType::Ell => {
                        let mut elips = sol.ellipse()?;
                        let mut d1 = Domain::new(
                            &elclib::value_elips2d(0.0, &elips),
                            0.0,
                            tol1,
                            &elclib::value_elips2d(2.0 * PI, &elips),
                            2.0 * PI,
                            tol2,
                        );
                        d1.set_equivalent_parameters(0.0, 2.0 * PI)?;
                        intp = int_conic_curve(&Conic2d::Elips(elips), &d1, &cu2, &d2, tol1, tol2)?;
                    }
                    IType::Hpr => {
                        let mut hypr = sol.hyperbola()?;
                        let mut d1 = Domain::new(
                            &elclib::value_hypr2d(-4.0, &hypr),
                            -4.0,
                            tol1,
                            &elclib::value_hypr2d(4.0, &hypr),
                            4.0,
                            tol2,
                        );
                        intp = int_conic_curve(&Conic2d::Hypr(hypr), &d1, &cu2, &d2, tol1, tol2)?;
                    }
                    IType::Lin => {
                        let mut line = sol.line()?;
                        let mut d1 = Domain::default();
                        intp = int_conic_curve(&Conic2d::Lin(line), &d1, &cu2, &d2, tol1, tol2)?;
                    }
                    _ => {
                        return Err(Error::Construction);
                    }
                }
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for j in 1..=intp.nb_points()? {
                            let mut center = *intp.point(j)?.value();
                            let mut dist1 = center.distance(c1.location());
                            let mut dist2 = center.distance(c2.location());
                            let mut nbsol = 0;
                            let mut nnsol = 0;
                            r1 = c1.radius();
                            r2 = c2.radius();
                            if qualified1.is_enclosed() {
                                if dist1 - r1 < tol {
                                    nbsol = 1;
                                    rbid.set(1, (r1 - dist1).abs())?;
                                }
                            } else if qualified1.is_outside() {
                                if r1 - dist1 < tol {
                                    nbsol = 1;
                                    rbid.set(1, (dist1 - r1).abs())?;
                                }
                            } else if qualified1.is_enclosing() {
                                nbsol = 1;
                                rbid.set(1, dist1 + r1)?;
                            } else if qualified1.is_unqualified() {
                                nbsol = 2;
                                rbid.set(1, dist1 + r1)?;
                                rbid.set(1, (dist1 - r1).abs())?;
                            }
                            if qualified2.is_enclosed() && nbsol != 0 {
                                if dist2 - r2 < tol {
                                    r_bid.set(1, (r2 - dist2).abs())?;
                                }
                            } else if qualified2.is_outside() && nbsol != 0 {
                                if r2 - dist2 < tol {
                                    r_bid.set(1, (r2 - dist2).abs())?;
                                }
                            } else if qualified2.is_enclosing() && nbsol != 0 {
                                r_bid.set(1, dist2 + r2)?;
                            } else if qualified2.is_unqualified() && nbsol != 0 {
                                r_bid.set(1, dist2 + r2)?;
                                r_bid.set(2, (r2 - dist2).abs())?;
                            }
                            for isol in 1..=nbsol {
                                for jsol in 1..=nbsol {
                                    if (rbid.at(isol)? - r_bid.at(jsol)?).abs() <= tol {
                                        nnsol += 1;
                                        radius.set(nnsol, (r_bid.at(jsol)? + rbid.at(isol)?) / 2.0)?;
                                    }
                                }
                            }
                            if nnsol > 0 {
                                let mut k = 1;
                                while k <= nnsol && s.nbr_sol < NB_SOL_MAX {
                                    s.nbr_sol += 1;
                                    s.cirsol
                                        .set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius.at(k)?))?;
                                    let mut distcc1 = center.distance(&center1);
                                    let mut distcc2 = center.distance(&center2);
                                    if !qualified1.is_unqualified() {
                                        s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                    } else if (distcc1 + radius.at(i)? - r1).abs() < tol {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                    } else if (distcc1 - r1 - radius.at(i)?).abs() < tol {
                                        s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                    }
                                    if !qualified2.is_unqualified() {
                                        s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                    } else if (distcc2 + radius.at(i)? - r2).abs() < tol {
                                        s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                                    } else if (distcc2 - r2 - radius.at(i)?).abs() < tol {
                                        s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier2.set(s.nbr_sol, Position::Enclosing)?;
                                    }
                                    if dist1 <= tol && (radius.at(k)? - c1.radius()).abs() <= tol {
                                        s.the_same1.set(s.nbr_sol, 1)?;
                                    } else {
                                        s.the_same1.set(s.nbr_sol, 0)?;
                                        let mut dc1 = dir2d_xy(c1.location().xy() - center.xy());
                                        s.pnttg1sol
                                            .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius.at(k)? * dc1.xy()))?;
                                        s.par1sol.set(
                                            s.nbr_sol,
                                            elclib::parameter_circ2d(
                                                &s.cirsol.at(s.nbr_sol)?,
                                                &s.pnttg1sol.at(s.nbr_sol)?,
                                            ),
                                        )?;
                                        s.pararg1.set(
                                            s.nbr_sol,
                                            elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?),
                                        )?;
                                    }
                                    if dist2 <= tol && (radius.at(k)? - c2.radius()).abs() <= tol {
                                        s.the_same2.set(s.nbr_sol, 1)?;
                                    } else {
                                        s.the_same2.set(s.nbr_sol, 0)?;
                                        let mut dc2 = dir2d_xy(c2.location().xy() - center.xy());
                                        s.pnttg2sol
                                            .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius.at(k)? * dc2.xy()))?;
                                        s.par2sol.set(
                                            s.nbr_sol,
                                            elclib::parameter_circ2d(
                                                &s.cirsol.at(s.nbr_sol)?,
                                                &s.pnttg2sol.at(s.nbr_sol)?,
                                            ),
                                        )?;
                                        s.pararg2.set(
                                            s.nbr_sol,
                                            elclib::parameter_circ2d(&c2, &s.pnttg2sol.at(s.nbr_sol)?),
                                        )?;
                                    }
                                    s.pntcen.set(s.nbr_sol, center)?;
                                    s.parcen3.set(s.nbr_sol, intp.point(j)?.param_on_second())?;
                                    k += 1;
                                }
                                s.well_done = true;
                            }
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnGeo::Geom2dGcc_Circ2d2TanOnGeo(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedLin Qualified2, Geom2dAdaptor_Curve OnCurv, double Tolerance)
    pub fn circ_lin_curve(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedLin,
        on_curv: &Geom2dAdaptorCurve,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnGeo> {
        let mut s = Circ2d2TanOnGeo::empty(NB_SOL_MAX);

        s.well_done = false;
        let mut thefirst = -100000.0;
        let mut thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        s.nbr_sol = 0;
        let mut tol = tolerance.abs();
        let mut radius: f64;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut dirx = Dir2d::DX;
        let mut c1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let mut r1 = c1.radius();
        let mut center1 = *c1.location();
        let mut origin2 = *l2.location();
        let mut dir2 = *l2.direction();
        let mut norm_l2 = dir2d(-dir2.y(), dir2.x());
        let mut bis = CircLin2dBisec::circ_lin(&c1, &l2)?;
        if bis.is_done() {
            let mut tol1 = tolerance.abs();
            let mut tol2 = tol1;
            let mut intp: Intersection;
            let mut nbsolution = bis.nb_solutions()?;
            let h_cu2 = on_curv;
            let mut c2 = OffsetAdaptorCurve2d::new(h_cu2, 0.0);
            firstparam = cmax(c2.first_parameter(), thefirst);
            lastparam = cmin(c2.last_parameter(), thelast);
            let mut d2 = Domain::new(
                &c2.value(firstparam)?,
                firstparam,
                tol,
                &c2.value(lastparam)?,
                lastparam,
                tol,
            );
            for i in 1..=nbsolution {
                let mut sol = bis.this_solution(i)?;
                let mut type_ = sol.arc_type();
                match type_ {
                    IType::Lin => {
                        let mut line = sol.line()?;
                        let mut d1 = Domain::default();
                        intp = int_conic_curve(&Conic2d::Lin(line), &d1, &c2, &d2, tol1, tol2)?;
                    }
                    IType::Par => {
                        let mut parab = sol.parabola()?;
                        let mut d1 = Domain::new(
                            &elclib::value_parab2d(-40.0, &parab),
                            -40.0,
                            tol1,
                            &elclib::value_parab2d(40.0, &parab),
                            40.0,
                            tol1,
                        );
                        intp = int_conic_curve(&Conic2d::Parab(parab), &d1, &c2, &d2, tol1, tol2)?;
                    }
                    _ => {
                        return Err(Error::Construction);
                    }
                }
                if intp.is_done() {
                    if !intp.is_empty()? {
                        let mut j = 1;
                        while j <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                            let mut center = *intp.point(j)?.value();
                            let mut dist1 = center.distance(&center1);
                            let mut ok = false;
                            if qualified1.is_enclosed() {
                                if dist1 - r1 < tol {
                                    ok = true;
                                }
                            } else if qualified1.is_outside() {
                                if r1 - dist1 < tol {
                                    ok = true;
                                }
                            } else if qualified1.is_enclosing() || qualified1.is_unqualified() {
                                ok = true;
                            }
                            radius = l2.distance(&center);
                            if qualified2.is_enclosed() && ok {
                                ok = false;
                                if (origin2.x() - center.x()) * -dir2.y() + (origin2.y() - center.y()) * dir2.x() <= 0.0
                                {
                                    ok = true;
                                }
                            } else if qualified2.is_outside() && ok {
                                ok = false;
                                if (origin2.x() - center.x()) * -dir2.y() + (origin2.y() - center.y()) * dir2.x() >= 0.0
                                {
                                    ok = true;
                                }
                            }
                            if qualified1.is_enclosing() && dist1 > radius {
                                ok = false;
                            }
                            if ok {
                                s.nbr_sol += 1;
                                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                let mut dc2 = dir2d_xy(origin2.xy() - center.xy());
                                let mut distcc1 = center.distance(&center1);
                                if !qualified1.is_unqualified() {
                                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                } else if (distcc1 + radius - r1).abs() < tol {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                } else if (distcc1 - r1 - radius).abs() < tol {
                                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                } else {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                }
                                if !qualified2.is_unqualified() {
                                    s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                } else if dc2.dot(&norm_l2) > 0.0 {
                                    s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                                } else {
                                    s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                                }
                                if dist1 <= tol && (radius - c1.radius()).abs() <= tol {
                                    s.the_same1.set(s.nbr_sol, 1)?;
                                } else {
                                    s.the_same1.set(s.nbr_sol, 0)?;
                                    let mut dc1 = dir2d_xy(center1.xy() - center.xy());
                                    s.pnttg1sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc1.xy()))?;
                                    s.par1sol.set(
                                        s.nbr_sol,
                                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                                    )?;
                                    s.pararg1
                                        .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                                }
                                s.the_same2.set(s.nbr_sol, 0)?;
                                let mut sign = dc2.dot(&dir2d(-dir2.y(), dir2.x()));
                                dc2 = dir2d_xy(sign * XY::new(-dir2.y(), dir2.x()));
                                s.pnttg2sol
                                    .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc2.xy()))?;
                                s.par2sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                )?;
                                s.pararg2
                                    .set(s.nbr_sol, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(s.nbr_sol)?))?;
                                s.pntcen.set(s.nbr_sol, center)?;
                                s.parcen3.set(s.nbr_sol, intp.point(j)?.param_on_second())?;
                            }
                            j += 1;
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnGeo::Geom2dGcc_Circ2d2TanOnGeo(GccEnt_QualifiedLin Qualified1, GccEnt_QualifiedLin Qualified2, Geom2dAdaptor_Curve OnCurv, double Tolerance)
    pub fn lin_lin_curve(
        qualified1: &QualifiedLin,
        qualified2: &QualifiedLin,
        on_curv: &Geom2dAdaptorCurve,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnGeo> {
        let mut s = Circ2d2TanOnGeo::empty(NB_SOL_MAX);

        s.well_done = false;
        let mut thefirst = -100000.0;
        let mut thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut tol = tolerance.abs();
        let mut radius = 0.0;
        let mut dirx = Dir2d::DX;
        let mut l1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let mut dir1 = *l1.direction();
        let mut dir2 = *l2.direction();
        let mut dnor1 = dir2d(-dir1.y(), dir1.x());
        let mut dnor2 = dir2d(-dir2.y(), dir2.x());
        let mut origin1 = *l1.location();
        let mut origin2 = *l2.location();
        let mut bis = Lin2dBisec::lin_lin(&l1, &l2)?;
        if bis.is_done() {
            let mut tol1 = tolerance.abs();
            let mut tol2 = tol1;
            let mut intp: Intersection;
            let mut nbsolution = bis.nb_solutions()?;
            let h_cu2 = on_curv;
            let mut c2 = OffsetAdaptorCurve2d::new(h_cu2, 0.0);
            firstparam = cmax(c2.first_parameter(), thefirst);
            lastparam = cmin(c2.last_parameter(), thelast);
            let mut d2 = Domain::new(
                &c2.value(firstparam)?,
                firstparam,
                tol,
                &c2.value(lastparam)?,
                lastparam,
                tol,
            );
            let mut d1 = Domain::default();
            for i in 1..=nbsolution {
                intp = int_conic_curve(&Conic2d::Lin(bis.this_solution(i)?), &d1, &c2, &d2, tol1, tol2)?;
                if intp.is_done() {
                    if !intp.is_empty()? {
                        let mut j = 1;
                        while j <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                            let mut center = *intp.point(j)?.value();
                            let mut dist1 = l1.distance(&center);
                            let mut dist2 = l2.distance(&center);
                            let mut ok = false;
                            if qualified1.is_enclosed() {
                                if (origin1.x() - center.x()) * -dir1.y() + (origin1.y() - center.y()) * dir1.x() <= 0.0
                                {
                                    ok = true;
                                }
                            } else if qualified1.is_outside() {
                                if (origin1.x() - center.x()) * -dir1.y() + (origin1.y() - center.y()) * dir1.x() >= 0.0
                                {
                                    ok = true;
                                }
                            } else if qualified1.is_unqualified() {
                                ok = true;
                            }
                            if qualified2.is_enclosed() && ok {
                                ok = false;
                                if (origin2.x() - center.x()) * -dir2.y() + (origin2.y() - center.y()) * dir2.x() <= 0.0
                                {
                                    ok = true;
                                    radius = (dist1 + dist2) / 2.0;
                                }
                            } else if qualified2.is_outside() && ok {
                                ok = false;
                                if (origin2.x() - center.x()) * -dir2.y() + (origin2.y() - center.y()) * dir2.x() >= 0.0
                                {
                                    ok = true;
                                    radius = (dist1 + dist2) / 2.0;
                                }
                            } else if qualified2.is_unqualified() && ok {
                                radius = (dist1 + dist2) / 2.0;
                            }
                            if ok {
                                s.nbr_sol += 1;
                                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                let mut dc1 = dir2d_xy(origin1.xy() - center.xy());
                                let mut dc2 = dir2d_xy(origin2.xy() - center.xy());
                                if !qualified1.is_unqualified() {
                                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                } else if dc1.dot(&dnor1) > 0.0 {
                                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                } else {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                }
                                if !qualified2.is_unqualified() {
                                    s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                } else if dc2.dot(&dnor2) > 0.0 {
                                    s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                                } else {
                                    s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                                }
                                s.the_same1.set(s.nbr_sol, 0)?;
                                s.the_same2.set(s.nbr_sol, 0)?;
                                let mut sign = dc1.dot(&dnor1);
                                dc1 = dir2d_xy(sign * XY::new(-dir1.y(), dir1.x()));
                                s.pnttg1sol
                                    .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc1.xy()))?;
                                s.par1sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                                )?;
                                s.pararg1
                                    .set(s.nbr_sol, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                                sign = dc2.dot(&dir2d(-dir2.y(), dir2.x()));
                                dc2 = dir2d_xy(sign * XY::new(-dir2.y(), dir2.x()));
                                s.pnttg2sol
                                    .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc2.xy()))?;
                                s.par2sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                )?;
                                s.pararg2
                                    .set(s.nbr_sol, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(s.nbr_sol)?))?;
                                s.pntcen.set(s.nbr_sol, center)?;
                                s.parcen3.set(s.nbr_sol, intp.point(j)?.param_on_second())?;
                            }
                            j += 1;
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnGeo::Geom2dGcc_Circ2d2TanOnGeo(GccEnt_QualifiedCirc Qualified1, gp_Pnt2d Point2, Geom2dAdaptor_Curve OnCurv, double Tolerance)
    pub fn circ_pnt_curve(
        qualified1: &QualifiedCirc,
        point2: &Pnt2d,
        on_curv: &Geom2dAdaptorCurve,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnGeo> {
        let mut s = Circ2d2TanOnGeo::empty(NB_SOL_MAX);

        s.well_done = false;
        let mut thefirst = -100000.0;
        let mut thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut tol = tolerance.abs();
        let mut radius: f64;
        let mut dirx = Dir2d::DX;
        let mut c1 = qualified1.qualified();
        let mut r1 = c1.radius();
        let mut center1 = *c1.location();
        let mut bis = CircPnt2dBisec::circ_pnt(&c1, point2)?;
        if bis.is_done() {
            let mut tol1 = tolerance.abs();
            let mut tol2 = tol1;
            let mut intp: Intersection;
            let mut nbsolution = bis.nb_solutions()?;
            let h_cu2 = on_curv;
            let mut c2 = OffsetAdaptorCurve2d::new(h_cu2, 0.0);
            firstparam = cmax(c2.first_parameter(), thefirst);
            lastparam = cmin(c2.last_parameter(), thelast);
            let mut d2 = Domain::new(
                &c2.value(firstparam)?,
                firstparam,
                tol,
                &c2.value(lastparam)?,
                lastparam,
                tol,
            );
            for i in 1..=nbsolution {
                let mut sol = bis.this_solution(i)?;
                let mut type_ = sol.arc_type();
                match type_ {
                    IType::Cir => {
                        let mut circ = sol.circle()?;
                        let mut d1 = Domain::new(
                            &elclib::value_circ2d(0.0, &circ),
                            0.0,
                            tol1,
                            &elclib::value_circ2d(2.0 * PI, &circ),
                            2.0 * PI,
                            tol2,
                        );
                        d1.set_equivalent_parameters(0.0, 2.0 * PI)?;
                        intp = int_conic_curve(&Conic2d::Circ(circ), &d1, &c2, &d2, tol1, tol2)?;
                    }
                    IType::Lin => {
                        let mut line = sol.line()?;
                        let mut d1 = Domain::default();
                        intp = int_conic_curve(&Conic2d::Lin(line), &d1, &c2, &d2, tol1, tol2)?;
                    }
                    IType::Ell => {
                        let mut elips = sol.ellipse()?;
                        let mut d1 = Domain::new(
                            &elclib::value_elips2d(0.0, &elips),
                            0.0,
                            tol1,
                            &elclib::value_elips2d(2.0 * PI, &elips),
                            2.0 * PI,
                            tol2,
                        );
                        d1.set_equivalent_parameters(0.0, 2.0 * PI)?;
                        intp = int_conic_curve(&Conic2d::Elips(elips), &d1, &c2, &d2, tol1, tol2)?;
                    }
                    IType::Hpr => {
                        let mut hypr = sol.hyperbola()?;
                        let mut d1 = Domain::new(
                            &elclib::value_hypr2d(-4.0, &hypr),
                            -4.0,
                            tol1,
                            &elclib::value_hypr2d(4.0, &hypr),
                            4.0,
                            tol2,
                        );
                        intp = int_conic_curve(&Conic2d::Hypr(hypr), &d1, &c2, &d2, tol1, tol2)?;
                    }
                    _ => {
                        return Err(Error::Construction);
                    }
                }
                if intp.is_done() {
                    if !intp.is_empty()? {
                        let mut j = 1;
                        while j <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                            let mut center = *intp.point(j)?.value();
                            radius = center.distance(point2);
                            let mut dist1 = center1.distance(&center);
                            let mut ok = false;
                            if qualified1.is_enclosed() {
                                if dist1 - r1 <= tol {
                                    ok = true;
                                }
                            } else if qualified1.is_outside() {
                                if r1 - dist1 <= tol {
                                    ok = true;
                                }
                            } else if qualified1.is_enclosing() {
                                ok = true;
                            } else if qualified1.is_unqualified() {
                                ok = true;
                            }
                            if ok {
                                s.nbr_sol += 1;
                                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                let mut distcc1 = center.distance(&center1);
                                if !qualified1.is_unqualified() {
                                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                } else if (distcc1 + radius - r1).abs() < tol {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                } else if (distcc1 - r1 - radius).abs() < tol {
                                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                } else {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                }
                                s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                                if dist1 <= tol && (radius - r1).abs() <= tol {
                                    s.the_same1.set(s.nbr_sol, 1)?;
                                } else {
                                    s.the_same1.set(s.nbr_sol, 0)?;
                                    let mut dc1 = dir2d_xy(center1.xy() - center.xy());
                                    s.pnttg1sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc1.xy()))?;
                                    s.par1sol.set(s.nbr_sol, 0.0)?;
                                    s.par1sol.set(
                                        s.nbr_sol,
                                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                                    )?;
                                    s.pararg1
                                        .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                                }
                                s.the_same2.set(s.nbr_sol, 0)?;
                                s.pnttg2sol.set(s.nbr_sol, *point2)?;
                                s.pntcen.set(s.nbr_sol, center)?;
                                s.parcen3.set(s.nbr_sol, intp.point(j)?.param_on_second())?;
                                s.pararg2.set(s.nbr_sol, 0.0)?;
                                s.par2sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                )?;
                            }
                            j += 1;
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnGeo::Geom2dGcc_Circ2d2TanOnGeo(GccEnt_QualifiedLin Qualified1, gp_Pnt2d Point2, Geom2dAdaptor_Curve OnCurv, double Tolerance)
    pub fn lin_pnt_curve(
        qualified1: &QualifiedLin,
        point2: &Pnt2d,
        on_curv: &Geom2dAdaptorCurve,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnGeo> {
        let mut s = Circ2d2TanOnGeo::empty(NB_SOL_MAX);

        s.well_done = false;
        let mut thefirst = -100000.0;
        let mut thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        let mut tol = tolerance.abs();
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified()) {
            return Err(Error::BadQualifier);
        }
        let mut dirx = Dir2d::DX;
        let mut l1 = qualified1.qualified();
        let mut origin1 = *l1.location();
        let mut dir1 = *l1.direction();
        let mut normal = dir2d(-dir1.y(), dir1.x());
        let mut bis = LinPnt2dBisec::lin_pnt(&l1, point2)?;
        if bis.is_done() {
            let mut tol1 = tolerance.abs();
            let mut tol2 = tol1;
            let mut intp: Intersection;
            let h_cu2 = on_curv;
            let mut c2 = OffsetAdaptorCurve2d::new(h_cu2, 0.0);
            firstparam = cmax(c2.first_parameter(), thefirst);
            lastparam = cmin(c2.last_parameter(), thelast);
            let mut d2 = Domain::new(
                &c2.value(firstparam)?,
                firstparam,
                tol,
                &c2.value(lastparam)?,
                lastparam,
                tol,
            );
            let mut sol = bis.this_solution()?;
            let mut type_ = sol.arc_type();
            match type_ {
                IType::Lin => {
                    let mut line = sol.line()?;
                    let mut d1 = Domain::default();
                    intp = int_conic_curve(&Conic2d::Lin(line), &d1, &c2, &d2, tol1, tol2)?;
                }
                IType::Par => {
                    let mut parab = sol.parabola()?;
                    let mut d1 = Domain::new(
                        &elclib::value_parab2d(-40.0, &parab),
                        -40.0,
                        tol1,
                        &elclib::value_parab2d(40.0, &parab),
                        40.0,
                        tol1,
                    );
                    intp = int_conic_curve(&Conic2d::Parab(parab), &d1, &c2, &d2, tol1, tol2)?;
                }
                _ => {
                    return Err(Error::Construction);
                }
            }
            if intp.is_done() {
                if !intp.is_empty()? {
                    let mut j = 1;
                    while j <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                        let mut center = *intp.point(j)?.value();
                        let mut radius = l1.distance(&center);
                        let mut ok = false;
                        if qualified1.is_enclosed() {
                            if (origin1.x() - center.x()) * -dir1.y() + (origin1.y() - center.y()) * dir1.x() <= 0.0 {
                                ok = true;
                            }
                        } else if qualified1.is_outside() {
                            if (origin1.x() - center.x()) * -dir1.y() + (origin1.y() - center.y()) * dir1.x() >= 0.0 {
                                ok = true;
                            }
                        } else if qualified1.is_unqualified() {
                            ok = true;
                        }
                        if ok {
                            s.nbr_sol += 1;
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                            let mut dc2 = dir2d_xy(origin1.xy() - center.xy());
                            if !qualified1.is_unqualified() {
                                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            } else if dc2.dot(&normal) > 0.0 {
                                s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                            } else {
                                s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                            }
                            s.the_same1.set(s.nbr_sol, 0)?;
                            s.the_same2.set(s.nbr_sol, 0)?;
                            let mut dc1 = dir2d_xy(origin1.xy() - center.xy());
                            let mut sign = dc1.dot(&dir2d(-dir1.y(), dir1.x()));
                            dc1 = dir2d_xy(sign * XY::new(-dir1.y(), dir1.x()));
                            s.pnttg1sol
                                .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc1.xy()))?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.pararg1
                                .set(s.nbr_sol, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                            s.pnttg2sol.set(s.nbr_sol, *point2)?;
                            s.par2sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                            )?;
                            s.pararg2.set(s.nbr_sol, 0.0)?;
                            s.pntcen.set(s.nbr_sol, center)?;
                            s.parcen3.set(s.nbr_sol, intp.point(j)?.param_on_second())?;
                        }
                        j += 1;
                    }
                }
                s.well_done = true;
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnGeo::Geom2dGcc_Circ2d2TanOnGeo(gp_Pnt2d Point1, gp_Pnt2d Point2, Geom2dAdaptor_Curve OnCurv, double Tolerance)
    pub fn pnt_pnt_curve(
        point1: &Pnt2d,
        point2: &Pnt2d,
        on_curv: &Geom2dAdaptorCurve,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnGeo> {
        let mut s = Circ2d2TanOnGeo::empty(NB_SOL_MAX);

        s.well_done = false;
        let mut thefirst = -100000.0;
        let mut thelast = 100000.0;
        let mut firstparam: f64;
        let mut lastparam: f64;
        let mut tol = tolerance.abs();
        s.nbr_sol = 0;
        let mut dirx = Dir2d::DX;
        let mut bis = Pnt2dBisec::pnt_pnt(point1, point2)?;
        if bis.is_done() {
            let mut tol1 = tolerance.abs();
            let mut tol2 = tol1;
            let mut intp: Intersection;
            let h_cu2 = on_curv;
            let mut cu2 = OffsetAdaptorCurve2d::new(h_cu2, 0.0);
            firstparam = cmax(cu2.first_parameter(), thefirst);
            lastparam = cmin(cu2.last_parameter(), thelast);
            let mut d2 = Domain::new(
                &cu2.value(firstparam)?,
                firstparam,
                tol,
                &cu2.value(lastparam)?,
                lastparam,
                tol,
            );
            let mut d1 = Domain::default();
            if bis.has_solution()? {
                intp = int_conic_curve(&Conic2d::Lin(bis.this_solution()?), &d1, &cu2, &d2, tol1, tol2)?;
                if intp.is_done() {
                    if !intp.is_empty()? {
                        let mut j = 1;
                        while j <= intp.nb_points()? && s.nbr_sol < NB_SOL_MAX {
                            let mut center = *intp.point(j)?.value();
                            let mut radius = point2.distance(&center);
                            s.nbr_sol += 1;
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            s.qualifier1.set(s.nbr_sol, Position::NoQualifier)?;
                            s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                            s.the_same1.set(s.nbr_sol, 0)?;
                            s.the_same2.set(s.nbr_sol, 0)?;
                            s.pntcen.set(s.nbr_sol, center)?;
                            s.pnttg1sol.set(s.nbr_sol, *point1)?;
                            s.pnttg2sol.set(s.nbr_sol, *point2)?;
                            s.pararg1.set(s.nbr_sol, 0.0)?;
                            s.pararg2.set(s.nbr_sol, 0.0)?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.par2sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                            )?;
                            s.parcen3.set(s.nbr_sol, intp.point(j)?.param_on_second())?;
                            j += 1;
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnGeo::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Circ2d2TanOnGeo::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// Geom2dGcc_Circ2d2TanOnGeo::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        Ok(self.cirsol.at(index)?)
    }

    /// Geom2dGcc_Circ2d2TanOnGeo::WhichQualifier(int Index, GccEnt_Position Qualif1, GccEnt_Position Qualif2)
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

    /// Geom2dGcc_Circ2d2TanOnGeo::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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

    /// Geom2dGcc_Circ2d2TanOnGeo::Tangency2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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

    /// Geom2dGcc_Circ2d2TanOnGeo::CenterOn3(int Index, double ParArg, gp_Pnt2d PntSol)
    pub fn center_on3(&self, index: i32) -> Result<(f64, Pnt2d)> {
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            par_arg = self.parcen3.at(index)?;
            pnt_sol = self.pntcen.at(index)?;
        }
        Ok((par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2d2TanOnGeo::IsTheSame1(int Index)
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

    /// Geom2dGcc_Circ2d2TanOnGeo::IsTheSame2(int Index)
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
