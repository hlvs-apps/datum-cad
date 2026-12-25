// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_Circ2d2TanOn.

use crate::ana::{Circ2dBisec, CircLin2dBisec, CircPnt2dBisec, Lin2dBisec, LinPnt2dBisec};
use crate::bisec::IType;
use crate::ent::{Position, QualifiedCirc, QualifiedLin};
use crate::error::{Error, Result};
use crate::util::{circ2d, dir2d, dir2d_xy, Arr1, RESOLUTION};
use occt_gp::{elclib, precision, Ax2d, Circ2d, Dir2d, Lin2d, Pnt2d, Vec2d, XY};
use occt_intana::ana2d::{AnaIntersection, Conic};

#[derive(Clone, Debug)]
pub struct Circ2d2TanOn {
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

impl Circ2d2TanOn {
    fn empty(n: i32) -> Circ2d2TanOn {
        Circ2d2TanOn {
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

    /// GccAna_Circ2d2TanOn::GccAna_Circ2d2TanOn(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedCirc Qualified2, gp_Lin2d OnLine, double Tolerance)
    pub fn circ_circ_lin(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCirc,
        on_line: &Lin2d,
        tolerance: f64,
    ) -> Result<Circ2d2TanOn> {
        let mut s = Circ2d2TanOn::empty(4);

        s.the_same1.init(0);
        s.the_same2.init(0);
        s.well_done = false;
        s.nbr_sol = 0;
        let mut nbsol = 0;
        let mut tol = tolerance.abs();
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
        // OCCT has room for 2 and goes past it. An entry that was never written fits no qualifier.
        let mut radius: Arr1<f64> = Arr1::new(4);
        radius.init(f64::INFINITY);
        let mut dist1 = on_line.distance(&center1);
        let mut dist2 = on_line.distance(&center2);
        let mut d1 = dist1 + r1;
        let mut d2 = dist2 + r2;
        let mut d3 = dist1 - r1;
        let mut d4 = dist2 - r2;
        // Processing of boundary cases
        if (d3 - d4).abs() < tol
            && (qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            && (qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
        {
            nbsol += 1;
            radius.set(nbsol, d3.abs())?;
            s.well_done = true;
        }
        if (d1 - d2).abs() < tol
            && (qualified1.is_enclosing() || qualified1.is_unqualified())
            && (qualified2.is_enclosing() || qualified2.is_unqualified())
        {
            nbsol += 1;
            radius.set(nbsol, d1.abs())?;
            s.well_done = true;
        }
        if (d1 - d4).abs() < tol
            && (qualified1.is_enclosing() || qualified1.is_unqualified())
            && (qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
        {
            nbsol += 1;
            radius.set(nbsol, d1.abs())?;
            s.well_done = true;
        }
        if (d3 - d2).abs() < tol
            && (qualified2.is_enclosing() || qualified2.is_unqualified())
            && (qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
        {
            nbsol += 1;
            radius.set(nbsol, d3.abs())?;
            s.well_done = true;
        }
        let mut l = Lin2d::new(center1, dir2d_xy(center2.xy() - center1.xy()));
        let mut intp = AnaIntersection::lin_lin(on_line, &l);
        if intp.is_done() {
            if !intp.is_empty()? {
                for j in 1..=intp.nb_points()? {
                    let mut center = *intp.point(j)?.value();
                    for i in 1..=nbsol {
                        s.nbr_sol += 1;
                        s.cirsol
                            .set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius.at(i)?))?;
                        s.well_done = true;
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
                        let mut dc1 = dir2d_xy(center1.xy() - center.xy());
                        let mut dc2 = dir2d_xy(center2.xy() - center.xy());
                        s.pnttg1sol
                            .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius.at(i)? * dc1.xy()))?;
                        s.pnttg2sol
                            .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius.at(i)? * dc2.xy()))?;
                        s.par1sol.set(
                            s.nbr_sol,
                            elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                        )?;
                        s.pararg1
                            .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                        s.par2sol.set(
                            s.nbr_sol,
                            elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                        )?;
                        s.pararg2
                            .set(s.nbr_sol, elclib::parameter_circ2d(&c2, &s.pnttg2sol.at(s.nbr_sol)?))?;
                        s.pntcen.set(s.nbr_sol, *s.cirsol.at(s.nbr_sol)?.location())?;
                        s.parcen3
                            .set(s.nbr_sol, elclib::parameter_lin2d(on_line, &s.pntcen.at(s.nbr_sol)?))?;
                    }
                }
            }
        }
        // General case
        if !s.well_done {
            let mut bis = Circ2dBisec::circ_circ(&c1, &c2)?;
            if bis.is_done() {
                let mut rbid: Arr1<f64> = Arr1::new(2);
                let mut r_bid: Arr1<f64> = Arr1::new(2);
                let mut nbsolution = bis.nb_solutions()?;
                for i in 1..=nbsolution {
                    let mut sol = bis.this_solution(i)?;
                    let mut typ = sol.arc_type();
                    if typ == IType::Cir {
                        intp.perform_lin_circ(on_line, &sol.circle()?);
                    } else if typ == IType::Lin {
                        intp.perform_lin_lin(on_line, &sol.line()?);
                    } else if typ == IType::Hpr {
                        intp.perform_lin_conic(on_line, &Conic::from_hypr(&sol.hyperbola()?));
                    } else if typ == IType::Ell {
                        intp.perform_lin_conic(on_line, &Conic::from_elips(&sol.ellipse()?));
                    }
                    if intp.is_done() {
                        if !intp.is_empty()? {
                            for j in 1..=intp.nb_points()? {
                                let mut center = *intp.point(j)?.value();
                                dist1 = center.distance(&center1);
                                dist2 = center.distance(&center2);
                                nbsol = 0;
                                let mut nsol = 0;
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
                                        nsol = 1;
                                        r_bid.set(1, (r2 - dist2).abs())?;
                                    }
                                } else if qualified2.is_outside() && nbsol != 0 {
                                    if r2 - dist2 < tol {
                                        nsol = 1;
                                        r_bid.set(1, (r2 - dist2).abs())?;
                                    }
                                } else if qualified2.is_enclosing() && nbsol != 0 {
                                    nsol = 1;
                                    r_bid.set(1, dist2 + r2)?;
                                } else if qualified2.is_unqualified() && nbsol != 0 {
                                    nsol = 2;
                                    r_bid.set(1, dist2 + r2)?;
                                    r_bid.set(2, (r2 - dist2).abs())?;
                                }
                                for isol in 1..=nbsol {
                                    for jsol in 1..=nsol {
                                        if (rbid.at(isol)? - r_bid.at(jsol)?).abs() <= tol {
                                            nnsol += 1;
                                            radius.set(nnsol, (r_bid.at(jsol)? + rbid.at(isol)?) / 2.0)?;
                                        }
                                    }
                                }
                                if nnsol > 0 {
                                    for k in 1..=nnsol {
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
                                        if center.distance(&center1) <= tol
                                            && (radius.at(k)? - c1.radius()).abs() <= tol
                                        {
                                            s.the_same1.set(s.nbr_sol, 1)?;
                                        } else {
                                            s.the_same1.set(s.nbr_sol, 0)?;
                                            let mut dc1 = dir2d_xy(center1.xy() - center.xy());
                                            s.pnttg1sol.set(
                                                s.nbr_sol,
                                                Pnt2d::from_xy(center.xy() + radius.at(k)? * dc1.xy()),
                                            )?;
                                            s.par1sol.set(
                                                s.nbr_sol,
                                                elclib::parameter_circ2d(
                                                    &s.cirsol.at(s.nbr_sol)?,
                                                    &s.pnttg1sol.at(s.nbr_sol)?,
                                                ),
                                            )?;
                                            s.pararg1.set(
                                                s.nbr_sol,
                                                elclib::parameter_circ2d(&c1, &s.pnttg2sol.at(s.nbr_sol)?),
                                            )?;
                                        }
                                        if center.distance(&center2) <= tol
                                            && (radius.at(k)? - c2.radius()).abs() <= tol
                                        {
                                            s.the_same2.set(s.nbr_sol, 1)?;
                                        } else {
                                            s.the_same2.set(s.nbr_sol, 0)?;
                                            let mut dc2 = dir2d_xy(center2.xy() - center.xy());
                                            s.pnttg2sol.set(
                                                s.nbr_sol,
                                                Pnt2d::from_xy(center.xy() + radius.at(k)? * dc2.xy()),
                                            )?;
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
                                        s.parcen3.set(
                                            s.nbr_sol,
                                            elclib::parameter_lin2d(on_line, &s.pntcen.at(s.nbr_sol)?),
                                        )?;
                                    }
                                }
                            }
                        }
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanOn::GccAna_Circ2d2TanOn(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedLin Qualified2, gp_Lin2d OnLine, double Tolerance)
    pub fn circ_lin_lin(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedLin,
        on_line: &Lin2d,
        tolerance: f64,
    ) -> Result<Circ2d2TanOn> {
        let mut s = Circ2d2TanOn::empty(4);

        s.the_same1.init(0);
        s.the_same2.init(0);
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut tol = tolerance.abs();
        let mut radius = 0.0;
        let mut ok = false;
        let mut dirx = Dir2d::DX;
        let mut c1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let mut r1 = c1.radius();
        let mut center1 = *c1.location();
        let mut origin2 = *l2.location();
        let mut dir_l2 = *l2.direction();
        let mut norm_l2 = dir2d(-dir_l2.y(), dir_l2.x());
        // Processing of limit cases
        let mut distcl = on_line.distance(&center1);
        let mut pinterm =
            Pnt2d::from_xy(center1.xy() + distcl * XY::new(-on_line.direction().y(), on_line.direction().x()));
        if on_line.distance(&pinterm) > tolerance {
            pinterm =
                Pnt2d::from_xy(center1.xy() + distcl * XY::new(-on_line.direction().y(), on_line.direction().x()));
        }
        let mut dist2 = l2.distance(&pinterm);
        if qualified1.is_enclosed() || qualified1.is_outside() {
            if (distcl - r1 - dist2).abs() <= tol {
                ok = true;
            }
        } else if qualified1.is_enclosing() {
            if (dist2 - distcl - r1).abs() <= tol {
                ok = true;
            }
        } else if qualified1.is_unqualified() {
            ok = true;
        } else {
            return Err(Error::BadQualifier);
        }
        if ok {
            if qualified2.is_outside() {
                let mut pbid = Pnt2d::from_xy(pinterm.xy() + dist2 * XY::new(-dir_l2.y(), dir_l2.x()));
                if l2.distance(&pbid) <= tol {
                    s.well_done = true;
                }
            } else if qualified2.is_enclosed() {
                let mut pbid = Pnt2d::from_xy(pinterm.xy() - dist2 * XY::new(-dir_l2.y(), dir_l2.x()));
                if l2.distance(&pbid) <= tol {
                    s.well_done = true;
                }
            } else if qualified2.is_unqualified() {
                s.well_done = false;
            } else {
                return Err(Error::BadQualifier);
            }
        }
        if s.well_done {
            s.nbr_sol += 1;
            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(pinterm, dirx), dist2))?;
            let mut dc1 = dir2d_xy(center1.xy() - pinterm.xy());
            let mut dc2 = dir2d_xy(origin2.xy() - pinterm.xy());
            let mut distcc1 = pinterm.distance(&center1);
            if !qualified1.is_unqualified() {
                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
            } else if (distcc1 + dist2 - r1).abs() < tol {
                s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
            } else if (distcc1 - r1 - dist2).abs() < tol {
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
            let mut sign = dc2.dot(&dir2d(-dir_l2.y(), dir_l2.x()));
            dc2 = dir2d_xy(sign * XY::new(-dir_l2.y(), dir_l2.x()));
            s.pnttg1sol
                .set(s.nbr_sol, Pnt2d::from_xy(pinterm.xy() + dist2 * dc1.xy()))?;
            s.pnttg2sol
                .set(s.nbr_sol, Pnt2d::from_xy(pinterm.xy() + dist2 * dc2.xy()))?;
            s.par1sol.set(
                s.nbr_sol,
                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
            )?;
            s.pararg1
                .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
            s.par2sol.set(
                s.nbr_sol,
                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
            )?;
            s.pararg2
                .set(s.nbr_sol, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(s.nbr_sol)?))?;
            s.pntcen.set(s.nbr_sol, *s.cirsol.at(s.nbr_sol)?.location())?;
            s.parcen3
                .set(s.nbr_sol, elclib::parameter_lin2d(on_line, &s.pntcen.at(s.nbr_sol)?))?;
            return Ok(s);
        }
        // General case
        let mut bis = CircLin2dBisec::circ_lin(&c1, &l2)?;
        if bis.is_done() {
            let mut nbsolution = bis.nb_solutions()?;
            for i in 1..=nbsolution {
                let mut sol = bis.this_solution(i)?;
                let mut type_ = sol.arc_type();
                let mut intp = AnaIntersection::default();
                if type_ == IType::Lin {
                    intp.perform_lin_lin(on_line, &sol.line()?);
                } else if type_ == IType::Par {
                    intp.perform_lin_conic(on_line, &Conic::from_parab(&sol.parabola()?));
                }
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for j in 1..=intp.nb_points()? {
                            let mut center = *intp.point(j)?.value();
                            let mut dist1 = center.distance(&center1);
                            dist2 = l2.distance(&center);
                            ok = false;
                            if qualified1.is_enclosed() {
                                if dist1 - r1 < tolerance {
                                    if ((r1 - dist1).abs() - dist2).abs() < tolerance {
                                        ok = true;
                                    }
                                }
                            } else if qualified1.is_outside() {
                                if r1 - dist1 < tolerance {
                                    if ((r1 - dist1).abs() - dist2).abs() < tolerance {
                                        ok = true;
                                    }
                                }
                            } else if qualified1.is_enclosing() || qualified1.is_unqualified() {
                                ok = true;
                            }
                            if qualified2.is_enclosed() && ok {
                                if (origin2.x() - center.x()) * -dir_l2.y() + (origin2.y() - center.y()) * dir_l2.x()
                                    <= 0.0
                                {
                                    ok = true;
                                    radius = dist2;
                                }
                            } else if qualified2.is_outside() && ok {
                                if (origin2.x() - center.x()) * -dir_l2.y() + (origin2.y() - center.y()) * dir_l2.x()
                                    >= 0.0
                                {
                                    ok = true;
                                    radius = dist2;
                                }
                            } else if qualified2.is_unqualified() && ok {
                                ok = true;
                                radius = dist2;
                            }
                            if ok {
                                s.nbr_sol += 1;
                                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                let mut dc1 = dir2d_xy(center1.xy() - center.xy());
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
                                if center.distance(&center1) <= tolerance && (radius - c1.radius()).abs() <= tolerance {
                                    s.the_same1.set(s.nbr_sol, 1)?;
                                } else {
                                    s.the_same1.set(s.nbr_sol, 0)?;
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
                                let mut sign = dc2.dot(&dir2d(-dir_l2.y(), dir_l2.x()));
                                dc2 = dir2d_xy(sign * XY::new(-dir_l2.y(), dir_l2.x()));
                                s.pnttg2sol
                                    .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc2.xy()))?;
                                s.par2sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                )?;
                                s.pararg2
                                    .set(s.nbr_sol, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(s.nbr_sol)?))?;
                                s.pntcen.set(s.nbr_sol, center)?;
                                s.parcen3
                                    .set(s.nbr_sol, elclib::parameter_lin2d(on_line, &s.pntcen.at(s.nbr_sol)?))?;
                            }
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanOn::GccAna_Circ2d2TanOn(GccEnt_QualifiedLin Qualified1, GccEnt_QualifiedLin Qualified2, gp_Lin2d OnLine, double Tolerance)
    pub fn lin_lin_lin(
        qualified1: &QualifiedLin,
        qualified2: &QualifiedLin,
        on_line: &Lin2d,
        tolerance: f64,
    ) -> Result<Circ2d2TanOn> {
        let mut s = Circ2d2TanOn::empty(2);

        s.the_same1.init(0);
        s.the_same2.init(0);
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut dirx = Dir2d::DX;
        let mut tol = tolerance.abs();
        // Calculation of bisectrices of L1 and L2
        let mut l1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let mut origin_l1 = *l1.location();
        let mut origin_l2 = *l2.location();
        let mut bis = Lin2dBisec::lin_lin(&l1, &l2)?;
        if bis.is_done() {
            if bis.nb_solutions()? == 1 || bis.nb_solutions()? == 2 {
                // If 1 bisectrice, L1 and L2 are parallel
                // If 2 bisectrices, L1 and L2 are intersected
                for k in 1..=bis.nb_solutions()? {
                    let mut intp = AnaIntersection::lin_lin(&bis.this_solution(k)?, on_line);
                    if intp.is_done() {
                        s.well_done = true;
                        // For degenerated cases, no acceptable solution
                        // (OnLine and bisectrice strictly parallel or not)
                        if !intp.identical_elements()? && !intp.parallel_elements()? && !intp.is_empty()? {
                            // At maximum 1 point of intersection !
                            for l in 1..=intp.nb_points()? {
                                let mut pt = *intp.point(l)?.value();
                                let mut axe = Ax2d::new(pt, dirx);
                                let mut radius = l1.distance(&pt);
                                if !l1.contains(&pt, tol) && radius < 1.0 / tol && s.nbr_sol < 2 {
                                    // Acceptable solution : the radius is correct
                                    s.nbr_sol += 1;
                                    s.cirsol.set(s.nbr_sol, circ2d(&axe, radius))?;
                                }
                            }
                        }
                    }
                }
            }
        }
        // Parce following the qualifiers NbrSol acceptable solutions
        let mut i = 1;
        while i <= s.nbr_sol {
            let mut pbid = *s.cirsol.at(i)?.location();
            let mut radius = s.cirsol.at(i)?.radius();
            let mut ok = false;
            // Solution Outside or Enclosed / L1
            let mut dc1 = dir2d_xy(origin_l1.xy() - pbid.xy());
            let mut sign1 = dc1.dot(&dir2d(-l1.direction().y(), l1.direction().x()));
            if sign1 > 0.0 {
                ok = qualified1.is_unqualified() || qualified1.is_outside();
            } else {
                ok = qualified1.is_unqualified() || qualified1.is_enclosed();
            }
            // Solution Outside or Enclosed / L2
            let mut dc2 = dir2d_xy(origin_l2.xy() - pbid.xy());
            let mut sign2 = dc2.dot(&dir2d(-l2.direction().y(), l2.direction().x()));
            if sign2 > 0.0 {
                ok = ok && (qualified2.is_unqualified() || qualified2.is_outside());
            } else {
                ok = ok && (qualified2.is_unqualified() || qualified2.is_enclosed());
            }
            if ok {
                // Solution to be preserved
                dc1 = dir2d_xy(sign1 * XY::new(-l1.direction().y(), l1.direction().x()));
                s.pnttg1sol.set(i, Pnt2d::from_xy(pbid.xy() + radius * dc1.xy()))?;
                if sign1 > 0.0 {
                    s.qualifier1.set(i, Position::Outside)?;
                } else {
                    s.qualifier1.set(i, Position::Enclosed)?;
                }
                dc2 = dir2d_xy(sign2 * XY::new(-l2.direction().y(), l2.direction().x()));
                s.pnttg2sol.set(i, Pnt2d::from_xy(pbid.xy() + radius * dc2.xy()))?;
                if sign2 > 0.0 {
                    s.qualifier2.set(i, Position::Outside)?;
                } else {
                    s.qualifier2.set(i, Position::Enclosed)?;
                }
                s.pntcen.set(i, pbid)?;
                s.par1sol
                    .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg1sol.at(i)?))?;
                s.pararg1.set(i, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(i)?))?;
                s.par2sol
                    .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg2sol.at(i)?))?;
                s.pararg2.set(i, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(i)?))?;
                s.parcen3.set(i, elclib::parameter_lin2d(on_line, &s.pntcen.at(i)?))?;
            } else {
                // Solution to be rejected
                if i == s.nbr_sol {
                    s.nbr_sol -= 1;
                } else {
                    for k in i + 1..=s.nbr_sol {
                        s.cirsol.set(k - 1, s.cirsol.at(k)?)?;
                    }
                    s.nbr_sol -= 1;
                    i -= 1;
                }
            }
            i += 1;
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanOn::GccAna_Circ2d2TanOn(GccEnt_QualifiedCirc Qualified1, gp_Pnt2d Point2, gp_Lin2d OnLine, double Tolerance)
    pub fn circ_pnt_lin(
        qualified1: &QualifiedCirc,
        point2: &Pnt2d,
        on_line: &Lin2d,
        tolerance: f64,
    ) -> Result<Circ2d2TanOn> {
        let mut s = Circ2d2TanOn::empty(4);

        s.the_same1.init(0);
        s.the_same2.init(0);
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut radius: Arr1<f64> = Arr1::new(2);
        let mut dirx = Dir2d::DX;
        let mut c1 = qualified1.qualified();
        let mut r1 = c1.radius();
        let mut center1 = *c1.location();
        // Processing of boundary cases
        let mut dp2l = on_line.distance(point2);
        let mut donline = *on_line.direction();
        let mut pinterm = Pnt2d::from_xy(point2.xy() + dp2l * XY::new(-donline.y(), donline.x()));
        if on_line.distance(&pinterm) > tol {
            pinterm = Pnt2d::from_xy(point2.xy() - dp2l * XY::new(-donline.y(), donline.x()));
        }
        let mut dist = pinterm.distance(&center1);
        if qualified1.is_enclosed() && (r1 - dist - dp2l).abs() <= tol {
            s.well_done = true;
        } else if qualified1.is_enclosing() && (r1 + dist - dp2l).abs() <= tol {
            s.well_done = true;
        } else if qualified1.is_outside() && (dist - dp2l).abs() <= tol {
            s.well_done = true;
        } else if qualified1.is_unqualified()
            && ((dist - dp2l).abs() <= tol || (r1 - dist - dp2l).abs() <= tol || (r1 + dist - dp2l).abs() <= tol)
        {
            s.well_done = true;
        }
        if s.well_done {
            s.nbr_sol += 1;
            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(pinterm, dirx), dp2l))?;
            let mut dc1 = dir2d_xy(center1.xy() - pinterm.xy());
            let mut distcc1 = pinterm.distance(&center1);
            if !qualified1.is_unqualified() {
                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
            } else if (distcc1 + dp2l - r1).abs() < tol {
                s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
            } else if (distcc1 - r1 - dp2l).abs() < tol {
                s.qualifier1.set(s.nbr_sol, Position::Outside)?;
            } else {
                s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
            }
            s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
            s.pnttg1sol
                .set(s.nbr_sol, Pnt2d::from_xy(pinterm.xy() + dp2l * dc1.xy()))?;
            s.par1sol.set(
                s.nbr_sol,
                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
            )?;
            s.pararg1
                .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
            s.pnttg2sol.set(s.nbr_sol, *point2)?;
            s.par2sol.set(
                s.nbr_sol,
                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
            )?;
            s.pntcen.set(s.nbr_sol, *s.cirsol.at(s.nbr_sol)?.location())?;
            s.parcen3
                .set(s.nbr_sol, elclib::parameter_lin2d(on_line, &s.pntcen.at(s.nbr_sol)?))?;
            return Ok(s);
        }
        // General case
        let mut bis = CircPnt2dBisec::circ_pnt(&c1, point2)?;
        if bis.is_done() {
            let mut nbsolution = bis.nb_solutions()?;
            for i in 1..=nbsolution {
                let mut sol = bis.this_solution(i)?;
                let mut type_ = sol.arc_type();
                let mut intp = AnaIntersection::default();
                if type_ == IType::Lin {
                    intp.perform_lin_lin(on_line, &sol.line()?);
                } else if type_ == IType::Cir {
                    intp.perform_lin_circ(on_line, &sol.circle()?);
                } else if type_ == IType::Ell {
                    intp.perform_lin_conic(on_line, &Conic::from_elips(&sol.ellipse()?));
                } else if type_ == IType::Hpr {
                    intp.perform_lin_conic(on_line, &Conic::from_hypr(&sol.hyperbola()?));
                }
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for j in 1..=intp.nb_points()? {
                            let mut center = *intp.point(j)?.value();
                            let mut dist1 = center1.distance(&center);
                            let mut nbsol = 1;
                            let mut ok = false;
                            if qualified1.is_enclosed() {
                                if dist1 - c1.radius() <= tolerance {
                                    ok = true;
                                    radius.set(1, (c1.radius() - dist1).abs())?;
                                }
                            } else if qualified1.is_outside() {
                                if c1.radius() - dist1 <= tolerance {
                                    ok = true;
                                    radius.set(1, (c1.radius() - dist1).abs())?;
                                }
                            } else if qualified1.is_enclosing() {
                                ok = true;
                                radius.set(1, c1.radius() + dist1)?;
                            } else if qualified1.is_unqualified() {
                                let mut popradius = center.distance(point2);
                                if (popradius - dist1).abs() != 0.0 {
                                    ok = true;
                                    radius.set(1, popradius)?;
                                }
                            }
                            if ok {
                                for k in 1..=nbsol {
                                    s.nbr_sol += 1;
                                    s.cirsol
                                        .set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius.at(k)?))?;
                                    let mut distcc1 = center.distance(&center1);
                                    if !qualified1.is_unqualified() {
                                        s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                    } else if (distcc1 + radius.at(k)? - r1).abs() < tol {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                    } else if (distcc1 - r1 - radius.at(k)?).abs() < tol {
                                        s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                    }
                                    s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                                    if center.distance(&center1) <= tolerance
                                        && (radius.at(k)? - c1.radius()).abs() <= tolerance
                                    {
                                        s.the_same1.set(s.nbr_sol, 1)?;
                                    } else {
                                        s.the_same1.set(s.nbr_sol, 0)?;
                                        let mut dc1 = dir2d_xy(center1.xy() - center.xy());
                                        s.pnttg1sol
                                            .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius.at(k)? * dc1.xy()))?;
                                        s.par1sol.set(
                                            s.nbr_sol,
                                            elclib::parameter_circ2d(
                                                &s.cirsol.at(s.nbr_sol)?,
                                                &s.pnttg1sol.at(s.nbr_sol)?,
                                            ),
                                        )?;
                                        s.pararg1
                                            .set(i, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                                    }
                                    s.the_same2.set(s.nbr_sol, 0)?;
                                    s.pnttg2sol.set(s.nbr_sol, *point2)?;
                                    s.par2sol.set(
                                        s.nbr_sol,
                                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                    )?;
                                    s.pararg2.set(s.nbr_sol, 0.0)?;
                                    s.pntcen.set(s.nbr_sol, center)?;
                                    s.parcen3
                                        .set(s.nbr_sol, elclib::parameter_lin2d(on_line, &s.pntcen.at(s.nbr_sol)?))?;
                                }
                            }
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanOn::GccAna_Circ2d2TanOn(GccEnt_QualifiedLin Qualified1, gp_Pnt2d Point2, gp_Lin2d OnLine, double Tolerance)
    pub fn lin_pnt_lin(
        qualified1: &QualifiedLin,
        point2: &Pnt2d,
        on_line: &Lin2d,
        tolerance: f64,
    ) -> Result<Circ2d2TanOn> {
        let mut s = Circ2d2TanOn::empty(4);

        s.the_same1.init(0);
        s.the_same2.init(0);
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified()) {
            return Err(Error::BadQualifier);
        }
        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        let mut l1 = qualified1.qualified();
        let mut origin_l1 = *l1.location();
        let mut dir_l1 = *l1.direction();
        let mut normal = dir2d(-dir_l1.y(), dir_l1.x());
        // Processing of boundary cases
        if dir_l1.is_equal(on_line.direction(), precision::confusion())
            && on_line.distance(&origin_l1) < precision::confusion()
        {
            // POP : l2s 2 straight line are identic : no Sol
            s.nbr_sol = 0;
            return Ok(s);
        }
        let mut dp2l = on_line.distance(point2);
        let mut donline = *on_line.direction();
        let mut pinterm = Pnt2d::from_xy(point2.xy() + dp2l * XY::new(-donline.y(), donline.x()));
        if on_line.distance(&pinterm) > tol {
            pinterm = Pnt2d::from_xy(point2.xy() - dp2l * XY::new(-donline.y(), donline.x()));
        }
        let mut dist = l1.distance(&pinterm);
        if (dist - dp2l).abs() <= tol {
            let mut dirbid = dir2d_xy(origin_l1.xy() - pinterm.xy());
            if qualified1.is_enclosed() && dirbid.dot(&normal) < 0.0 {
                s.well_done = true;
            } else if qualified1.is_outside() && dirbid.dot(&normal) > 0.0 {
                s.well_done = true;
            } else if qualified1.is_unqualified() {
                s.well_done = true;
            }
            if s.well_done {
                s.nbr_sol += 1;
                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(pinterm, dirx), dp2l))?;
                s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                let mut dc2 = dir2d_xy(origin_l1.xy() - pinterm.xy());
                if !qualified1.is_unqualified() {
                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                } else if dc2.dot(&normal) > 0.0 {
                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                } else {
                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                }
                let mut sign = dc2.dot(&dir2d(-dir_l1.y(), dir_l1.x()));
                dc2 = dir2d_xy(sign * XY::new(-dir_l1.y(), dir_l1.x()));
                s.pnttg1sol
                    .set(s.nbr_sol, Pnt2d::from_xy(pinterm.xy() + dp2l * dc2.xy()))?;
                s.pnttg2sol.set(s.nbr_sol, *point2)?;
                s.pntcen.set(s.nbr_sol, pinterm)?;
                s.par1sol.set(
                    s.nbr_sol,
                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                )?;
                s.pararg1
                    .set(s.nbr_sol, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                s.par2sol.set(
                    s.nbr_sol,
                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                )?;
                s.pararg2.set(s.nbr_sol, 0.0)?;
                s.parcen3
                    .set(s.nbr_sol, elclib::parameter_lin2d(on_line, &s.pntcen.at(s.nbr_sol)?))?;
                return Ok(s);
            }
        }
        // General case
        let mut bis = LinPnt2dBisec::lin_pnt(&l1, point2)?;
        if bis.is_done() {
            let mut sol = bis.this_solution()?;
            let mut type_ = sol.arc_type();
            let mut intp = AnaIntersection::default();
            if type_ == IType::Lin {
                intp.perform_lin_lin(on_line, &sol.line()?);
            }
            if type_ == IType::Par {
                intp.perform_lin_conic(on_line, &Conic::from_parab(&sol.parabola()?));
            }
            if intp.is_done() {
                if !intp.is_empty()? {
                    for j in 1..=intp.nb_points()? {
                        let mut center = *intp.point(j)?.value();
                        let mut radius = l1.distance(&center);
                        let mut ok = false;
                        if qualified1.is_enclosed() {
                            if (origin_l1.x() - center.x()) * -dir_l1.y() + (origin_l1.y() - center.y()) * dir_l1.x()
                                <= 0.0
                            {
                                ok = true;
                            }
                        } else if qualified1.is_outside() {
                            if (origin_l1.x() - center.x()) * -dir_l1.y() + (origin_l1.y() - center.y()) * dir_l1.x()
                                >= 0.0
                            {
                                ok = true;
                            }
                        } else if qualified1.is_unqualified() {
                            ok = true;
                        }
                        if ok {
                            s.nbr_sol += 1;
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                            let mut dc2 = dir2d_xy(origin_l1.xy() - center.xy());
                            if !qualified1.is_unqualified() {
                                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            } else if dc2.dot(&normal) > 0.0 {
                                s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                            } else {
                                s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                            }
                            s.the_same1.set(s.nbr_sol, 0)?;
                            s.the_same2.set(s.nbr_sol, 0)?;
                            let mut dc1 = dir2d_xy(origin_l1.xy() - center.xy());
                            let mut sign = dc1.dot(&normal);
                            dc1 = dir2d_xy(sign * normal.xy());
                            s.pnttg1sol
                                .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc1.xy()))?;
                            s.pnttg2sol.set(s.nbr_sol, *point2)?;
                            s.pntcen.set(s.nbr_sol, center)?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.pararg1
                                .set(s.nbr_sol, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                            s.par2sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                            )?;
                            s.pararg2.set(s.nbr_sol, 0.0)?;
                            s.parcen3
                                .set(s.nbr_sol, elclib::parameter_lin2d(on_line, &s.pntcen.at(s.nbr_sol)?))?;
                        }
                    }
                }
                s.well_done = true;
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanOn::GccAna_Circ2d2TanOn(gp_Pnt2d Point1, gp_Pnt2d Point2, gp_Lin2d OnLine, double Tolerance)
    pub fn pnt_pnt_lin(point1: &Pnt2d, point2: &Pnt2d, on_line: &Lin2d, tolerance: f64) -> Result<Circ2d2TanOn> {
        let mut s = Circ2d2TanOn::empty(2);

        s.the_same1.init(0);
        s.the_same2.init(0);
        s.well_done = false;
        s.nbr_sol = 0;
        let mut dirx = Dir2d::DX;
        let mut dist = point1.distance(point2);
        if dist < tolerance.abs() {
            s.well_done = true;
        } else {
            let mut l1 = Lin2d::new(
                Pnt2d::from_xy((point1.xy() + point2.xy()).divided(2.0)),
                dir2d(point1.y() - point2.y(), point2.x() - point1.x()),
            );
            let mut intp = AnaIntersection::lin_lin(&l1, on_line);
            if intp.is_done() {
                if !intp.is_empty()? {
                    for i in 1..=intp.nb_points()? {
                        s.nbr_sol += 1;
                        let mut axe = Ax2d::new(*intp.point(i)?.value(), dirx);
                        s.cirsol
                            .set(s.nbr_sol, circ2d(&axe, point1.distance(intp.point(i)?.value())))?;
                        s.qualifier1.set(s.nbr_sol, Position::NoQualifier)?;
                        s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                        s.pnttg1sol.set(s.nbr_sol, *point1)?;
                        s.pnttg2sol.set(s.nbr_sol, *point2)?;
                        s.pntcen.set(s.nbr_sol, *s.cirsol.at(s.nbr_sol)?.location())?;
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
                        s.parcen3
                            .set(s.nbr_sol, elclib::parameter_lin2d(on_line, &s.pntcen.at(s.nbr_sol)?))?;
                    }
                }
                s.well_done = true;
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanOn::GccAna_Circ2d2TanOn(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedCirc Qualified2, gp_Circ2d OnCirc, double Tolerance)
    pub fn circ_circ_circ(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCirc,
        on_circ: &Circ2d,
        tolerance: f64,
    ) -> Result<Circ2d2TanOn> {
        let mut s = Circ2d2TanOn::empty(8);

        s.the_same1.init(0);
        s.the_same2.init(0);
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
        let mut tol = tolerance.abs();
        let mut c1 = qualified1.qualified();
        let mut c2 = qualified2.qualified();
        let mut dirx = Dir2d::DX;
        let mut radius: Arr1<f64> = Arr1::new(2);
        let mut rradius: Arr1<f64> = Arr1::new(2);
        let mut center1 = *c1.location();
        let mut center2 = *c2.location();
        let mut r1 = c1.radius();
        let mut r2 = c2.radius();
        // Processing of boundary cases
        let mut nbsol1 = 1;
        let mut nbsol2 = 0;
        let mut ron = on_circ.radius();
        let mut distcco = on_circ.location().distance(&center1);
        let mut dircc = dir2d_xy(on_circ.location().xy() - center1.xy());
        let mut pinterm = Pnt2d::from_xy(center1.xy() + (distcco - ron) * dircc.xy());
        let mut distcc2 = pinterm.distance(&center2);
        let mut distcc1 = pinterm.distance(&center1);
        let mut d1 = (distcc2 - r2 - (distcc1 - r1).abs()).abs();
        let mut d2 = (distcc2 + r2 - (distcc1 - r1).abs()).abs();
        let mut d3 = (distcc2 - r2 - (distcc1 + r1)).abs();
        let mut d4 = (distcc2 + r2 - (distcc1 + r1)).abs();
        if d1 > tol || d2 > tol || d3 > tol || d4 > tol {
            pinterm = Pnt2d::from_xy(center1.xy() + (distcco + ron) * dircc.xy());
            distcc2 = pinterm.distance(&center2);
            distcc1 = pinterm.distance(&center1);
            d1 = (distcc2 - r2 - (distcc1 - r1).abs()).abs();
            d2 = (distcc2 + r2 - (distcc1 - r1).abs()).abs();
            d3 = (distcc2 - r2 - (distcc1 + r1)).abs();
            d4 = (distcc2 + r2 - (distcc1 + r1)).abs();
            if d1 > tol || d2 > tol || d3 > tol || d4 > tol {
                nbsol1 = 0;
            }
        }
        if nbsol1 > 0 {
            if qualified1.is_enclosed() || qualified1.is_outside() {
                nbsol1 = 1;
                radius.set(1, (distcc1 - r1).abs())?;
            } else if qualified1.is_enclosing() {
                nbsol1 = 1;
                radius.set(1, r1 + distcc1)?;
            } else if qualified1.is_unqualified() {
                nbsol1 = 2;
                radius.set(1, (distcc1 - r1).abs())?;
                radius.set(2, r1 + distcc1)?;
            }
            if qualified2.is_enclosed() || qualified2.is_outside() {
                nbsol2 = 1;
                rradius.set(1, (distcc2 - r2).abs())?;
            } else if qualified2.is_enclosing() {
                nbsol2 = 1;
                rradius.set(1, r2 + distcc2)?;
            } else if qualified2.is_unqualified() {
                nbsol2 = 2;
                rradius.set(1, (distcc2 - r2).abs())?;
                rradius.set(2, r2 + distcc2)?;
            }
            for i in 1..=nbsol1 {
                for j in 1..=nbsol2 {
                    if (radius.at(i)? - rradius.at(j)?).abs() <= tol {
                        s.well_done = true;
                        s.nbr_sol += 1;
                        s.cirsol
                            .set(s.nbr_sol, circ2d(&Ax2d::new(pinterm, dirx), radius.at(i)?))?;
                        let mut dc1 = dir2d_xy(center1.xy() - pinterm.xy());
                        let mut dc2 = dir2d_xy(center2.xy() - pinterm.xy());
                        distcc1 = pinterm.distance(&center1);
                        distcc2 = pinterm.distance(&center2);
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
                        s.pnttg1sol
                            .set(s.nbr_sol, Pnt2d::from_xy(pinterm.xy() + radius.at(i)? * dc1.xy()))?;
                        s.pnttg2sol
                            .set(s.nbr_sol, Pnt2d::from_xy(pinterm.xy() + radius.at(i)? * dc2.xy()))?;
                        s.pntcen.set(s.nbr_sol, *s.cirsol.at(s.nbr_sol)?.location())?;
                        s.par1sol.set(
                            s.nbr_sol,
                            elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                        )?;
                        s.pararg1
                            .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                        s.par2sol.set(
                            s.nbr_sol,
                            elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                        )?;
                        s.pararg2
                            .set(s.nbr_sol, elclib::parameter_circ2d(&c2, &s.pnttg2sol.at(s.nbr_sol)?))?;
                        s.parcen3
                            .set(s.nbr_sol, elclib::parameter_circ2d(on_circ, &s.pntcen.at(s.nbr_sol)?))?;
                    }
                }
            }
            if s.well_done {
                return Ok(s);
            }
        }
        // General case
        let mut bis = Circ2dBisec::circ_circ(&c1, &c2)?;
        if bis.is_done() {
            let mut rbid: Arr1<f64> = Arr1::new(2);
            let mut r_bid: Arr1<f64> = Arr1::new(2);
            let mut nbsolution = bis.nb_solutions()?;
            for i in 1..=nbsolution {
                let mut sol = bis.this_solution(i)?;
                let mut typ = sol.arc_type();
                let mut intp = AnaIntersection::default();
                if typ == IType::Cir {
                    intp.perform_circ_circ(on_circ, &sol.circle()?);
                } else if typ == IType::Lin {
                    intp.perform_lin_circ(&sol.line()?, on_circ);
                } else if typ == IType::Hpr {
                    intp.perform_circ_conic(on_circ, &Conic::from_hypr(&sol.hyperbola()?));
                } else if typ == IType::Ell {
                    intp.perform_circ_conic(on_circ, &Conic::from_elips(&sol.ellipse()?));
                }
                if intp.is_done() {
                    if !intp.is_empty()? && !intp.parallel_elements()? && !intp.identical_elements()? {
                        for j in 1..=intp.nb_points()? {
                            let mut center = *intp.point(j)?.value();
                            let mut dist1 = center.distance(&center1);
                            let mut dist2 = center.distance(&center2);
                            let mut nbsol = 0;
                            let mut nsol = 0;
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
                                    nsol = 1;
                                    r_bid.set(1, (r2 - dist2).abs())?;
                                }
                            } else if qualified2.is_outside() && nbsol != 0 {
                                if r2 - dist2 < tol {
                                    nsol = 1;
                                    r_bid.set(1, (r2 - dist2).abs())?;
                                }
                            } else if qualified2.is_enclosing() && nbsol != 0 {
                                nsol = 1;
                                r_bid.set(1, dist2 + r2)?;
                            } else if qualified2.is_unqualified() && nbsol != 0 {
                                nsol = 2;
                                r_bid.set(1, dist2 + r2)?;
                                r_bid.set(2, (r2 - dist2).abs())?;
                            }
                            for isol in 1..=nbsol {
                                for jsol in 1..=nsol {
                                    if (rbid.at(isol)? - r_bid.at(jsol)?).abs() <= tol {
                                        nnsol += 1;
                                        radius.set(nnsol, (r_bid.at(jsol)? + rbid.at(isol)?) / 2.0)?;
                                    }
                                }
                            }
                            if nnsol > 0 {
                                for k in 1..=nnsol {
                                    s.nbr_sol += 1;
                                    s.cirsol
                                        .set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius.at(k)?))?;
                                    distcc1 = center.distance(&center1);
                                    distcc2 = center.distance(&center2);
                                    if !qualified1.is_unqualified() {
                                        s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                    } else if (distcc1 + radius.at(k)? - r1).abs() < tol {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                    } else if (distcc1 - r1 - radius.at(k)?).abs() < tol {
                                        s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                    }
                                    if !qualified2.is_unqualified() {
                                        s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                    } else if (distcc2 + radius.at(k)? - r2).abs() < tol {
                                        s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                                    } else if (distcc2 - r2 - radius.at(k)?).abs() < tol {
                                        s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier2.set(s.nbr_sol, Position::Enclosing)?;
                                    }
                                    if center.distance(&center1) <= tolerance
                                        && (radius.at(k)? - c1.radius()).abs() <= tolerance
                                    {
                                        s.the_same1.set(s.nbr_sol, 1)?;
                                    } else {
                                        s.the_same1.set(s.nbr_sol, 0)?;
                                        let mut dc1 = dir2d_xy(center1.xy() - center.xy());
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
                                    if center.distance(&center2) <= tolerance
                                        && (radius.at(k)? - c2.radius()).abs() <= tolerance
                                    {
                                        s.the_same2.set(s.nbr_sol, 1)?;
                                    } else {
                                        s.the_same2.set(s.nbr_sol, 0)?;
                                        let mut dc2 = dir2d_xy(center2.xy() - center.xy());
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
                                    s.parcen3
                                        .set(s.nbr_sol, elclib::parameter_circ2d(on_circ, &s.pntcen.at(s.nbr_sol)?))?;
                                }
                            }
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanOn::GccAna_Circ2d2TanOn(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedLin Qualified2, gp_Circ2d OnCirc, double Tolerance)
    pub fn circ_lin_circ(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedLin,
        on_circ: &Circ2d,
        tolerance: f64,
    ) -> Result<Circ2d2TanOn> {
        let mut s = Circ2d2TanOn::empty(4);

        s.the_same1.init(0);
        s.the_same2.init(0);
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut radius = 0.0;
        let mut dirx = Dir2d::DX;
        let mut c1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let mut r1 = c1.radius();
        let mut center1 = *c1.location();
        let mut origin2 = *l2.location();
        let mut dir_l2 = *l2.direction();
        let mut norm_l2 = dir2d(-dir_l2.y(), dir_l2.x());
        // Processing of boundary cases
        let mut tol = tolerance.abs();
        let mut rradius: Arr1<f64> = Arr1::new(2);
        let mut nbsol1 = 1;
        let mut ron = on_circ.radius();
        let mut distcco = on_circ.location().distance(&center1);
        let mut dircc = dir2d_xy(on_circ.location().xy() - center1.xy());
        let mut pinterm = Pnt2d::from_xy(center1.xy() + (distcco - ron) * dircc.xy());
        let mut distpl2 = l2.distance(&pinterm);
        let mut distcc1 = pinterm.distance(&center1);
        let mut d1 = (distpl2 - (distcc1 - r1).abs()).abs();
        let mut d2 = (distpl2 - (distcc1 + r1)).abs();
        if d1 > tol || d2 > tol {
            pinterm = Pnt2d::from_xy(center1.xy() + (distcco - ron) * dircc.xy());
            if d1 > tol || d2 > tol {
                nbsol1 = 0;
            }
        }
        if nbsol1 > 0 {
            if qualified1.is_enclosed() || qualified1.is_outside() {
                nbsol1 = 1;
                rradius.set(1, (distcc1 - r1).abs())?;
            } else if qualified1.is_enclosing() {
                nbsol1 = 1;
                rradius.set(1, r1 + distcc1)?;
            } else if qualified1.is_unqualified() {
                nbsol1 = 2;
                rradius.set(1, (distcc1 - r1).abs())?;
                rradius.set(2, r1 + distcc1)?;
            }
            let mut dirbid = dir2d_xy(origin2.xy() - pinterm.xy());
            let mut normal = dir2d(-dir_l2.y(), dir_l2.x());
            if qualified1.is_enclosed() && dirbid.dot(&normal) < 0.0 {
                nbsol1 = 0;
            } else if qualified1.is_outside() && dirbid.dot(&normal) < 0.0 {
                nbsol1 = 0;
            }
            for i in 1..=nbsol1 {
                if (rradius.at(i)? - distpl2).abs() <= tol {
                    s.well_done = true;
                    s.nbr_sol += 1;
                    s.cirsol
                        .set(s.nbr_sol, circ2d(&Ax2d::new(pinterm, dirx), rradius.at(i)?))?;
                    let mut dc1 = dir2d_xy(center1.xy() - pinterm.xy());
                    let mut dc2 = dir2d_xy(origin2.xy() - pinterm.xy());
                    distcc1 = pinterm.distance(&center1);
                    if !qualified1.is_unqualified() {
                        s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                    } else if (distcc1 + rradius.at(i)? - r1).abs() < tol {
                        s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                    } else if (distcc1 - r1 - rradius.at(i)?).abs() < tol {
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
                    let mut sign = dc2.dot(&dir2d(-dir_l2.y(), dir_l2.x()));
                    dc2 = dir2d_xy(sign * XY::new(-dir_l2.y(), dir_l2.x()));
                    s.pnttg1sol
                        .set(s.nbr_sol, Pnt2d::from_xy(pinterm.xy() + rradius.at(i)? * dc1.xy()))?;
                    s.pnttg2sol
                        .set(s.nbr_sol, Pnt2d::from_xy(pinterm.xy() + rradius.at(i)? * dc2.xy()))?;
                    s.par1sol.set(
                        s.nbr_sol,
                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                    )?;
                    s.pararg1
                        .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                    s.par2sol.set(
                        s.nbr_sol,
                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                    )?;
                    s.pararg2
                        .set(s.nbr_sol, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(s.nbr_sol)?))?;
                    s.parcen3
                        .set(s.nbr_sol, elclib::parameter_circ2d(on_circ, &s.pntcen.at(s.nbr_sol)?))?;
                }
            }
            if s.well_done {
                return Ok(s);
            }
        }
        // General case
        let mut bis = CircLin2dBisec::circ_lin(&c1, &l2)?;
        if bis.is_done() {
            let mut nbsolution = bis.nb_solutions()?;
            for i in 1..=nbsolution {
                let mut sol = bis.this_solution(i)?;
                let mut type_ = sol.arc_type();
                let mut intp = AnaIntersection::default();
                if type_ == IType::Lin {
                    intp.perform_lin_circ(&sol.line()?, on_circ);
                } else if type_ == IType::Par {
                    intp.perform_circ_conic(on_circ, &Conic::from_parab(&sol.parabola()?));
                }
                if intp.is_done() {
                    if !intp.is_empty()? && !intp.parallel_elements()? && !intp.identical_elements()? {
                        for j in 1..=intp.nb_points()? {
                            let mut center = *intp.point(j)?.value();
                            let mut dist1 = center.distance(&center1);
                            let mut dist2 = l2.distance(&center);
                            let mut ok = false;
                            if qualified1.is_enclosed() {
                                if dist1 - r1 < tolerance {
                                    if ((r1 - dist1).abs() - dist2).abs() < tolerance {
                                        ok = true;
                                    }
                                }
                            } else if qualified1.is_outside() {
                                if r1 - dist1 < tolerance {
                                    if ((r1 - dist1).abs() - dist2).abs() < tolerance {
                                        ok = true;
                                    }
                                }
                            } else if qualified1.is_enclosing() || qualified1.is_unqualified() {
                                ok = true;
                            }
                            if qualified2.is_enclosed() && ok {
                                if (origin2.x() - center.x()) * -dir_l2.y() + (origin2.y() - center.y()) * dir_l2.x()
                                    <= 0.0
                                {
                                    ok = true;
                                    radius = dist2;
                                }
                            } else if qualified2.is_outside() && ok {
                                if (origin2.x() - center.x()) * -dir_l2.y() + (origin2.y() - center.y()) * dir_l2.x()
                                    >= 0.0
                                {
                                    ok = true;
                                    radius = dist2;
                                }
                            } else if qualified2.is_unqualified() && ok {
                                ok = true;
                                radius = dist2;
                            }
                            if ok {
                                s.nbr_sol += 1;
                                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                let mut dc2 = dir2d_xy(origin2.xy() - center.xy());
                                distcc1 = center.distance(&center1);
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
                                if center.distance(&center1) <= tolerance && (radius - c1.radius()).abs() <= tolerance {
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
                                let mut sign = dc2.dot(&dir2d_xy(norm_l2.xy()));
                                dc2 = dir2d_xy(sign * norm_l2.xy());
                                s.pnttg2sol
                                    .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc2.xy()))?;
                                s.par2sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                )?;
                                s.pararg2
                                    .set(s.nbr_sol, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(s.nbr_sol)?))?;
                                s.pntcen.set(s.nbr_sol, center)?;
                                s.parcen3
                                    .set(s.nbr_sol, elclib::parameter_circ2d(on_circ, &s.pntcen.at(s.nbr_sol)?))?;
                            }
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanOn::GccAna_Circ2d2TanOn(GccEnt_QualifiedCirc Qualified1, gp_Pnt2d Point2, gp_Circ2d OnCirc, double Tolerance)
    pub fn circ_pnt_circ(
        qualified1: &QualifiedCirc,
        point2: &Pnt2d,
        on_circ: &Circ2d,
        tolerance: f64,
    ) -> Result<Circ2d2TanOn> {
        let mut s = Circ2d2TanOn::empty(4);

        s.the_same1.init(0);
        s.the_same2.init(0);
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut tol = tolerance.abs();
        let mut radius: Arr1<f64> = Arr1::new(2);
        let mut dirx = Dir2d::DX;
        let mut c1 = qualified1.qualified();
        let mut r1 = c1.radius();
        let mut center1 = *c1.location();
        // Processing of boundary cases
        let mut nbsol1 = 1;
        let mut ron = on_circ.radius();
        let mut distcco = on_circ.location().distance(&center1);
        let mut pinterm: Pnt2d;
        let mut dircc: Dir2d;
        let mut same_center = false;
        if !on_circ.location().is_equal(&center1, precision::confusion()) {
            dircc = dir2d_xy(on_circ.location().xy() - center1.xy());
            pinterm = Pnt2d::from_xy(center1.xy() + (distcco - ron) * dircc.xy());
            let mut distcc2 = pinterm.distance(point2);
            let mut distcc1 = pinterm.distance(&center1);
            let mut d1 = (distcc2 - (distcc1 - r1).abs()).abs();
            let mut d2 = (distcc2 - (distcc1 + r1)).abs();
            if d1 > tol || d2 > tol {
                if !same_center {
                    pinterm = Pnt2d::from_xy(center1.xy() + (distcco + ron) * dircc.xy());
                }
                distcc2 = pinterm.distance(point2);
                distcc1 = pinterm.distance(&center1);
                d1 = (distcc2 - (distcc1 - r1).abs()).abs();
                d2 = (distcc2 - (distcc1 + r1)).abs();
                if d1 > tol || d2 > tol {
                    nbsol1 = 0;
                }
            }
            if nbsol1 > 0 {
                if qualified1.is_enclosed() || qualified1.is_outside() {
                    nbsol1 = 1;
                    radius.set(1, (distcc1 - r1).abs())?;
                } else if qualified1.is_enclosing() {
                    nbsol1 = 1;
                    radius.set(1, r1 + distcc1)?;
                } else if qualified1.is_unqualified() {
                    nbsol1 = 2;
                    radius.set(1, (distcc1 - r1).abs())?;
                    radius.set(2, r1 + distcc1)?;
                }
                for i in 1..=nbsol1 {
                    s.well_done = true;
                    if i != 1 || !same_center {
                        s.nbr_sol += 1;
                        s.cirsol
                            .set(s.nbr_sol, circ2d(&Ax2d::new(pinterm, dirx), radius.at(i)?))?;
                        let mut dc1: Dir2d = Dir2d::default();
                        if !same_center {
                            dc1 = dir2d_xy(center1.xy() - pinterm.xy());
                        }
                        if !qualified1.is_unqualified() {
                            s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                        } else if (distcc1 + radius.at(i)? - r1).abs() < tol {
                            s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                        } else if (distcc1 - r1 - radius.at(i)?).abs() < tol {
                            s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                        } else {
                            s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                        }
                        s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                        if !same_center {
                            s.pnttg1sol
                                .set(s.nbr_sol, Pnt2d::from_xy(pinterm.xy() + radius.at(i)? * dc1.xy()))?;
                        } else {
                            s.pnttg1sol.set(s.nbr_sol, Pnt2d::from_xy(pinterm.xy()))?;
                        }
                        s.pnttg2sol.set(s.nbr_sol, *point2)?;
                        s.pntcen.set(s.nbr_sol, *s.cirsol.at(s.nbr_sol)?.location())?;
                        s.par1sol.set(
                            s.nbr_sol,
                            elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                        )?;
                        s.pararg1
                            .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                        s.par2sol.set(
                            s.nbr_sol,
                            elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                        )?;
                        s.pararg2.set(s.nbr_sol, 0.0)?;
                        s.parcen3
                            .set(s.nbr_sol, elclib::parameter_circ2d(on_circ, &s.pntcen.at(s.nbr_sol)?))?;
                    }
                }
                if s.well_done {
                    return Ok(s);
                }
            }
        }
        // General case
        let mut bis = CircPnt2dBisec::circ_pnt(&c1, point2)?;
        if bis.is_done() {
            let mut nbsolution = bis.nb_solutions()?;
            for i in 1..=nbsolution {
                let mut sol = bis.this_solution(i)?;
                let mut type_ = sol.arc_type();
                let mut intp = AnaIntersection::default();
                if type_ == IType::Lin {
                    intp.perform_lin_circ(&sol.line()?, on_circ);
                } else if type_ == IType::Cir {
                    intp.perform_circ_circ(on_circ, &sol.circle()?);
                } else if type_ == IType::Hpr {
                    intp.perform_circ_conic(on_circ, &Conic::from_hypr(&sol.hyperbola()?));
                } else if type_ == IType::Ell {
                    intp.perform_circ_conic(on_circ, &Conic::from_elips(&sol.ellipse()?));
                }
                if intp.is_done() {
                    if !intp.is_empty()? && !intp.parallel_elements()? && !intp.identical_elements()? {
                        for j in 1..=intp.nb_points()? {
                            let mut center = *intp.point(j)?.value();
                            let mut dist1 = center1.distance(&center);
                            let mut nbsol = 1;
                            let mut ok = false;
                            if qualified1.is_enclosed() {
                                if dist1 - c1.radius() <= tol {
                                    ok = true;
                                    radius.set(1, (c1.radius() - dist1).abs())?;
                                }
                            } else if qualified1.is_outside() {
                                if c1.radius() - dist1 <= tol {
                                    ok = true;
                                    radius.set(1, (c1.radius() - dist1).abs())?;
                                }
                            } else if qualified1.is_enclosing() {
                                ok = true;
                                radius.set(1, c1.radius() + dist1)?;
                            } else if qualified1.is_unqualified() {
                                ok = true;
                                nbsol = 2;
                                radius.set(1, (c1.radius() - dist1).abs())?;
                                radius.set(2, c1.radius() + dist1)?;
                            }
                            if ok {
                                for k in 1..=nbsol {
                                    // Pop : protection against case center1 == Center
                                    if center1.is_equal(&center, precision::confusion()) {
                                        continue;
                                    }
                                    if on_circ.distance(&center) > tol {
                                        continue;
                                    }
                                    if s.nbr_sol == 4 {
                                        break;
                                    }
                                    s.nbr_sol += 1;
                                    s.cirsol
                                        .set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius.at(k)?))?;
                                    let mut distcc1 = center.distance(&center1);
                                    if !qualified1.is_unqualified() {
                                        s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                    } else if (distcc1 + radius.at(k)? - r1).abs() < tol {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                    } else if (distcc1 - r1 - radius.at(k)?).abs() < tol {
                                        s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                    }
                                    s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                                    if distcc1 <= tol && (radius.at(k)? - c1.radius()).abs() <= tol {
                                        s.the_same1.set(s.nbr_sol, 1)?;
                                    } else {
                                        s.the_same1.set(s.nbr_sol, 0)?;
                                        let mut dc1 = dir2d_xy(center1.xy() - center.xy());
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
                                    s.the_same2.set(s.nbr_sol, 0)?;
                                    s.pntcen.set(s.nbr_sol, center)?;
                                    s.pnttg2sol.set(s.nbr_sol, *point2)?;
                                    s.pararg2.set(s.nbr_sol, 0.0)?;
                                    s.par2sol.set(
                                        s.nbr_sol,
                                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                    )?;
                                    s.parcen3
                                        .set(s.nbr_sol, elclib::parameter_circ2d(on_circ, &s.pntcen.at(s.nbr_sol)?))?;
                                }
                            }
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanOn::GccAna_Circ2d2TanOn(GccEnt_QualifiedLin Qualified1, GccEnt_QualifiedLin Qualified2, gp_Circ2d OnCirc, double)
    pub fn lin_lin_circ(
        qualified1: &QualifiedLin,
        qualified2: &QualifiedLin,
        on_circ: &Circ2d,
        _: f64,
    ) -> Result<Circ2d2TanOn> {
        let mut s = Circ2d2TanOn::empty(4);

        s.the_same1.init(0);
        s.the_same2.init(0);
        s.well_done = false;
        s.nbr_sol = 0;
        let mut dirx = Dir2d::DX;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut l1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let mut bis = Lin2dBisec::lin_lin(&l1, &l2)?;
        let mut i = 0;
        let mut j = 0;
        let mut nbsol = 0;
        let mut sgn = 1.0;
        let mut s_2 = 1.0;
        let mut ok = false;
        let mut d1 = *l1.direction();
        let mut d2 = *l2.direction();
        let mut dnor1 = dir2d(-d1.y(), d1.x());
        let mut dnor2 = dir2d(-d2.y(), d2.x());
        let mut x_ynor1 = XY::new(-d1.y(), d1.x());
        let mut x_ynor2 = XY::new(-d2.y(), d2.x());
        let mut origin_l1 = *l1.location();
        let mut origin_l2 = *l2.location();
        let mut dloc = origin_l1.xy() - origin_l2.xy();
        if d1.angle(&d2) <= RESOLUTION {
            if qualified1.is_enclosed() {
                ok = dloc.dot(x_ynor1) <= 0.0;
            } else if qualified1.is_outside() {
                ok = dloc.dot(x_ynor1) >= 0.0;
            } else {
                ok = true;
            }
            if qualified2.is_enclosed() {
                ok = dloc.dot(x_ynor2) >= 0.0;
            } else if qualified2.is_outside() {
                ok = dloc.dot(x_ynor2) <= 0.0;
            } else {
                ok = true;
            }
            if ok {
                let mut intp = AnaIntersection::lin_circ(&bis.this_solution(1)?, on_circ);
                if intp.is_done() {
                    s.well_done = true;
                    if !intp.is_empty()? {
                        for l in 1..=intp.nb_points()? {
                            s.nbr_sol += 1;
                            let mut pt = *intp.point(l)?.value();
                            let mut axe = Ax2d::new(pt, dirx);
                            s.cirsol.set(s.nbr_sol, circ2d(&axe, l1.distance(&pt)))?;
                            let mut dc1 = dir2d_xy(origin_l1.xy() - pt.xy());
                            let mut dc2 = dir2d_xy(origin_l2.xy() - pt.xy());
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
                        }
                    }
                }
            }
        } else if qualified1.is_enclosed() && qualified2.is_enclosed() {
            if bis.is_done() {
                if bis.nb_solutions()? == 2 {
                    nbsol = 1;
                    i = 2;
                    j = 1;
                    sgn = -1.0;
                }
            }
        } else if qualified1.is_enclosed() && qualified2.is_outside() {
            if bis.is_done() {
                if bis.nb_solutions()? >= 1 {
                    nbsol = 1;
                    i = 1;
                    j = 1;
                    if d1.angle(&d2) >= 0.0 {
                        sgn = -1.0;
                    }
                }
            }
        } else if qualified1.is_outside() && qualified2.is_enclosed() {
            if bis.is_done() {
                if bis.nb_solutions()? >= 1 {
                    nbsol = 1;
                    i = 1;
                    j = 1;
                    if d1.angle(&d2) <= 0.0 {
                        sgn = -1.0;
                    }
                }
            }
        } else if qualified1.is_outside() && qualified2.is_outside() {
            if bis.is_done() {
                if bis.nb_solutions()? >= 1 {
                    nbsol = 1;
                    i = 2;
                    j = 1;
                }
            }
        } else if qualified1.is_unqualified() && qualified2.is_enclosed() {
            if bis.is_done() {
                nbsol = 2;
                if bis.nb_solutions()? >= 1 {
                    i = 1;
                    j = 2;
                }
                if d1.angle(&d2) >= 0.0 {
                    s_2 = -1.0;
                } else {
                    sgn = -1.0;
                }
            }
        } else if qualified1.is_unqualified() && qualified2.is_outside() {
            if bis.is_done() {
                nbsol = 2;
                if bis.nb_solutions()? >= 1 {
                    i = 1;
                    j = 2;
                }
                if d1.angle(&d2) >= 0.0 {
                    s_2 = -1.0;
                    sgn = -1.0;
                }
            }
        } else if qualified1.is_enclosed() && qualified2.is_unqualified() {
            if bis.is_done() {
                nbsol = 2;
                if bis.nb_solutions()? >= 1 {
                    i = 1;
                    j = 2;
                }
                if d1.angle(&d2) >= 0.0 {
                    sgn = -1.0;
                } else {
                    s_2 = -1.0;
                }
            }
        } else if qualified1.is_outside() && qualified2.is_unqualified() {
            if bis.is_done() {
                nbsol = 2;
                if bis.nb_solutions()? >= 1 {
                    i = 1;
                    j = 2;
                }
                if d1.angle(&d2) <= 0.0 {
                    s_2 = -1.0;
                    sgn = -1.0;
                }
            }
        } else if qualified1.is_unqualified() && qualified2.is_unqualified() {
            nbsol = 4;
            i = 1;
            j = 2;
        }
        if nbsol >= 1 {
            if bis.is_done() {
                let mut kk = 0;
                for k in i..=i + j - 1 {
                    kk += 1;
                    let mut intp = AnaIntersection::lin_circ(&bis.this_solution(k)?, on_circ);
                    if intp.is_done() {
                        if !intp.is_empty()? {
                            for l in 1..=intp.nb_points()? {
                                let mut v =
                                    Vec2d::from_points(intp.point(l)?.value(), bis.this_solution(k)?.location());
                                if kk == 1 && sgn * v.dot(&Vec2d::from_dir(bis.this_solution(k)?.direction())) >= 0.0
                                    || kk == 2
                                        && sgn * s_2 * v.dot(&Vec2d::from_dir(bis.this_solution(k)?.direction())) >= 0.0
                                    || nbsol == 4
                                {
                                    s.nbr_sol += 1;
                                    let mut pt = *intp.point(i)?.value();
                                    let mut axe = Ax2d::new(pt, dirx);
                                    s.cirsol
                                        .set(s.nbr_sol, circ2d(&axe, l1.distance(intp.point(l)?.value())))?;
                                    let mut dc1 = dir2d_xy(origin_l1.xy() - pt.xy());
                                    let mut dc2 = dir2d_xy(origin_l2.xy() - pt.xy());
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
                                }
                            }
                        }
                        s.well_done = true;
                    }
                }
            }
        }
        if s.nbr_sol > 0 {
            i = 1;
            while i <= s.nbr_sol {
                let mut pbid = *s.cirsol.at(i)?.location();
                let mut radius = s.cirsol.at(i)?.radius();
                let mut dc2 = dir2d_xy(origin_l1.xy() - pbid.xy());
                let mut sign = dc2.dot(&dir2d(-l1.direction().y(), l1.direction().x()));
                dc2 = dir2d_xy(sign * XY::new(-l1.direction().y(), l1.direction().x()));
                s.pnttg1sol.set(i, Pnt2d::from_xy(pbid.xy() + radius * dc2.xy()))?;
                dc2 = dir2d_xy(origin_l2.xy() - pbid.xy());
                sign = dc2.dot(&dir2d(-l2.direction().y(), l2.direction().x()));
                dc2 = dir2d_xy(sign * XY::new(-l2.direction().y(), l2.direction().x()));
                s.pnttg2sol.set(i, Pnt2d::from_xy(pbid.xy() + radius * dc2.xy()))?;
                s.pntcen.set(i, pbid)?;
                s.par1sol
                    .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg1sol.at(i)?))?;
                s.pararg1.set(i, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(i)?))?;
                s.par2sol
                    .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg2sol.at(i)?))?;
                s.pararg2.set(i, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(i)?))?;
                s.parcen3.set(i, elclib::parameter_circ2d(on_circ, &s.pntcen.at(i)?))?;
                i += 1;
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanOn::GccAna_Circ2d2TanOn(GccEnt_QualifiedLin Qualified1, gp_Pnt2d Point2, gp_Circ2d OnCirc, double Tolerance)
    pub fn lin_pnt_circ(
        qualified1: &QualifiedLin,
        point2: &Pnt2d,
        on_circ: &Circ2d,
        tolerance: f64,
    ) -> Result<Circ2d2TanOn> {
        let mut s = Circ2d2TanOn::empty(4);

        s.the_same1.init(0);
        s.the_same2.init(0);
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified()) {
            return Err(Error::BadQualifier);
        }
        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        let mut l1 = qualified1.qualified();
        let mut origin_l1 = *l1.location();
        let mut dir_l1 = *l1.direction();
        let mut norm_l1 = dir2d(-dir_l1.y(), dir_l1.x());
        // Processing of boundary cases
        let mut ron = on_circ.radius();
        let mut distpc = on_circ.location().distance(point2);
        let mut dir = dir2d_xy(on_circ.location().xy() - point2.xy());
        let mut pinterm = Pnt2d::from_xy(point2.xy() + (distpc + ron) * dir.xy());
        let mut dist1 = l1.distance(&pinterm);
        if (dist1 - distpc + ron).abs() <= tol {
            dir = dir2d(-dir_l1.y(), dir_l1.x());
            let mut direc = dir2d_xy(origin_l1.xy() - pinterm.xy());
            if qualified1.is_outside() {
                if direc.dot(&dir) >= 0.0 {
                    s.well_done = true;
                }
            } else if qualified1.is_enclosed() {
                if direc.dot(&dir) <= 0.0 {
                    s.well_done = true;
                }
            } else {
                s.well_done = true;
            }
            if s.well_done {
                s.nbr_sol += 1;
                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(pinterm, dirx), dist1))?;
                let mut dc1 = dir2d_xy(origin_l1.xy() - pinterm.xy());
                let mut sign = dc1.dot(&norm_l1);
                if !qualified1.is_unqualified() {
                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                } else if dc1.dot(&norm_l1) > 0.0 {
                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                } else {
                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                }
                s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                dc1 = dir2d_xy(sign * XY::new(-dir_l1.y(), dir_l1.x()));
                s.pnttg1sol
                    .set(s.nbr_sol, Pnt2d::from_xy(pinterm.xy() + dist1 * dc1.xy()))?;
                s.par1sol.set(
                    s.nbr_sol,
                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                )?;
                s.pararg1
                    .set(s.nbr_sol, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                s.pntcen.set(s.nbr_sol, pinterm)?;
                s.parcen3
                    .set(s.nbr_sol, elclib::parameter_circ2d(on_circ, &s.pntcen.at(s.nbr_sol)?))?;
                s.parcen3.set(s.nbr_sol, 0.0)?;
                s.pnttg2sol.set(s.nbr_sol, *point2)?;
                s.pararg2.set(s.nbr_sol, 0.0)?;
                s.par2sol.set(
                    s.nbr_sol,
                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                )?;
                return Ok(s);
            }
        }
        // General case
        let mut bis = LinPnt2dBisec::lin_pnt(&l1, point2)?;
        if bis.is_done() {
            let mut sol = bis.this_solution()?;
            let mut type_ = sol.arc_type();
            let mut intp = AnaIntersection::default();
            if type_ == IType::Lin {
                intp.perform_lin_circ(&sol.line()?, on_circ);
            }
            if type_ == IType::Par {
                intp.perform_circ_conic(on_circ, &Conic::from_parab(&sol.parabola()?));
            }
            if intp.is_done() {
                if !intp.is_empty()? {
                    for j in 1..=intp.nb_points()? {
                        let mut center = *intp.point(j)?.value();
                        let mut radius = l1.distance(&center);
                        let mut ok = false;
                        if qualified1.is_enclosed() {
                            if (origin_l1.x() - center.x()) * -dir_l1.y() + (origin_l1.y() - center.y()) * dir_l1.x()
                                <= 0.0
                            {
                                ok = true;
                            }
                        } else if qualified1.is_outside() {
                            if (origin_l1.x() - center.x()) * -dir_l1.y() + (origin_l1.y() - center.y()) * dir_l1.x()
                                >= 0.0
                            {
                                ok = true;
                            }
                        } else if qualified1.is_unqualified() {
                            ok = true;
                        }
                        if ok {
                            s.nbr_sol += 1;
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            s.the_same1.set(s.nbr_sol, 0)?;
                            s.the_same2.set(s.nbr_sol, 0)?;
                            let mut dc1 = dir2d_xy(origin_l1.xy() - center.xy());
                            let mut sign = dc1.dot(&norm_l1);
                            if !qualified1.is_unqualified() {
                                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            } else if dc1.dot(&norm_l1) > 0.0 {
                                s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                            } else {
                                s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                            }
                            s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                            dc1 = dir2d_xy(sign * XY::new(-dir_l1.y(), dir_l1.x()));
                            s.pnttg1sol
                                .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + dist1 * dc1.xy()))?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.pararg1
                                .set(s.nbr_sol, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                            s.pntcen.set(s.nbr_sol, center)?;
                            s.parcen3
                                .set(s.nbr_sol, elclib::parameter_circ2d(on_circ, &s.pntcen.at(s.nbr_sol)?))?;
                            s.pnttg2sol.set(s.nbr_sol, *point2)?;
                            s.pararg2.set(s.nbr_sol, 0.0)?;
                            s.par2sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                            )?;
                            s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                        }
                    }
                }
                s.well_done = true;
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanOn::GccAna_Circ2d2TanOn(gp_Pnt2d Point1, gp_Pnt2d Point2, gp_Circ2d OnCirc, double Tolerance)
    pub fn pnt_pnt_circ(point1: &Pnt2d, point2: &Pnt2d, on_circ: &Circ2d, tolerance: f64) -> Result<Circ2d2TanOn> {
        let mut s = Circ2d2TanOn::empty(2);

        s.the_same1.init(0);
        s.the_same2.init(0);
        s.well_done = false;
        s.nbr_sol = 0;
        let mut dirx = Dir2d::DX;
        let mut tol = tolerance.abs();
        let mut dist = point1.distance(point2);
        let mut dp1cen = point1.distance(on_circ.location());
        let mut dp2cen = point2.distance(on_circ.location());
        let mut r = on_circ.radius();
        let mut c1 = *on_circ;
        if dist < tol || (dp1cen + 2.0 * r - dp2cen).abs() < tol || (dp2cen + 2.0 * r - dp1cen).abs() < tol {
            s.well_done = true;
            return Ok(s);
        }
        let mut l1 = Lin2d::new(
            Pnt2d::from_xy((point1.xy() + point2.xy()).divided(2.0)),
            dir2d(point1.y() - point2.y(), point2.x() - point1.x()),
        );
        if (dp1cen + 2.0 * r - dp2cen).abs() < tol || (dp2cen + 2.0 * r - dp1cen).abs() < tol {
            if (dp1cen + 2.0 * r - dp2cen).abs() < tol {
                c1 = circ2d(
                    &Ax2d::new(*on_circ.location(), dirx),
                    on_circ.radius() + (dp2cen - dp1cen - 2.0 * r).abs(),
                );
            } else if (dp1cen + 2.0 * r - dp2cen).abs() < tol {
                c1 = circ2d(
                    &Ax2d::new(*on_circ.location(), dirx),
                    on_circ.radius() + (dp2cen - dp1cen - 2.0 * r).abs(),
                );
            }
        }
        let mut intp = AnaIntersection::lin_circ(&l1, &c1);
        if intp.is_done() {
            if !intp.is_empty()? {
                for i in 1..=intp.nb_points()? {
                    s.nbr_sol += 1;
                    let mut axe = Ax2d::new(*intp.point(i)?.value(), dirx);
                    s.cirsol
                        .set(s.nbr_sol, circ2d(&axe, point1.distance(intp.point(i)?.value())))?;
                    s.qualifier1.set(s.nbr_sol, Position::NoQualifier)?;
                    s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                    s.pnttg1sol.set(s.nbr_sol, *point1)?;
                    s.pararg1.set(s.nbr_sol, 0.0)?;
                    s.par1sol.set(
                        s.nbr_sol,
                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                    )?;
                    s.pnttg2sol.set(s.nbr_sol, *point2)?;
                    s.pararg2.set(s.nbr_sol, 0.0)?;
                    s.par2sol.set(
                        s.nbr_sol,
                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                    )?;
                    s.pntcen.set(s.nbr_sol, *s.cirsol.at(s.nbr_sol)?.location())?;
                    s.parcen3
                        .set(s.nbr_sol, elclib::parameter_circ2d(on_circ, &s.pntcen.at(s.nbr_sol)?))?;
                }
            }
            s.well_done = true;
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanOn::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_Circ2d2TanOn::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// GccAna_Circ2d2TanOn::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        Ok(self.cirsol.at(index)?)
    }

    /// GccAna_Circ2d2TanOn::WhichQualifier(int Index, GccEnt_Position Qualif1, GccEnt_Position Qualif2)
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

    /// GccAna_Circ2d2TanOn::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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

    /// GccAna_Circ2d2TanOn::Tangency2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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

    /// GccAna_Circ2d2TanOn::CenterOn3(int Index, double ParArg, gp_Pnt2d PntSol)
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

    /// GccAna_Circ2d2TanOn::IsTheSame1(int Index)
    pub fn is_the_same1(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.the_same1.at(index)? == 0 {
            return Ok(false);
        }
        Ok(true)
    }

    /// GccAna_Circ2d2TanOn::IsTheSame2(int Index)
    pub fn is_the_same2(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.the_same2.at(index)? == 0 {
            return Ok(false);
        }
        Ok(true)
    }
}
