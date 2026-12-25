// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_Lin2d2Tan.

use crate::ent::{Position, QualifiedCirc};
use crate::error::{Error, Result};
use crate::util::{cmax, cmin, dir2d, dir2d_vec, Arr1};
use occt_gp::{elclib, Dir2d, Lin2d, Pnt2d, Vec2d, XY};

#[derive(Clone, Debug)]
pub struct Lin2d2Tan {
    well_done: bool,
    nbr_sol: i32,
    linsol: Arr1<Lin2d>,
    qualifier1: Arr1<Position>,
    qualifier2: Arr1<Position>,
    pnttg1sol: Arr1<Pnt2d>,
    pnttg2sol: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    par2sol: Arr1<f64>,
    pararg1: Arr1<f64>,
    pararg2: Arr1<f64>,
}

impl Lin2d2Tan {
    fn empty(n: i32) -> Lin2d2Tan {
        Lin2d2Tan {
            well_done: false,
            nbr_sol: 0,
            linsol: Arr1::new(n),
            qualifier1: Arr1::new(n),
            qualifier2: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            pnttg2sol: Arr1::new(n),
            par1sol: Arr1::new(n),
            par2sol: Arr1::new(n),
            pararg1: Arr1::new(n),
            pararg2: Arr1::new(n),
        }
    }

    /// GccAna_Lin2d2Tan::GccAna_Lin2d2Tan(gp_Pnt2d ThePoint1, gp_Pnt2d ThePoint2, double Tolerance)
    pub fn pnt_pnt(the_point1: &Pnt2d, the_point2: &Pnt2d, tolerance: f64) -> Result<Lin2d2Tan> {
        let mut s = Lin2d2Tan::empty(1);

        let mut tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        let mut dist = the_point1.distance(the_point2);
        s.qualifier1.set(1, Position::NoQualifier)?;
        s.qualifier2.set(1, Position::NoQualifier)?;
        if dist >= tol {
            let mut dir = dir2d(the_point2.x() - the_point1.x(), the_point2.y() - the_point1.y());
            s.linsol.set(1, Lin2d::new(*the_point1, dir))?;
            s.well_done = true;
            s.nbr_sol = 1;
            s.pnttg1sol.set(1, *the_point1)?;
            s.pnttg2sol.set(1, *the_point2)?;
            s.par1sol.set(
                s.nbr_sol,
                elclib::parameter_lin2d(&s.linsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
            )?;
            s.par2sol.set(
                s.nbr_sol,
                elclib::parameter_lin2d(&s.linsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
            )?;
            s.pararg1.set(1, 0.0)?;
            s.pararg2.set(1, 0.0)?;
        }
        Ok(s)
    }

    /// GccAna_Lin2d2Tan::GccAna_Lin2d2Tan(GccEnt_QualifiedCirc Qualified1, gp_Pnt2d ThePoint, double Tolerance)
    pub fn circ_pnt(qualified1: &QualifiedCirc, the_point: &Pnt2d, tolerance: f64) -> Result<Lin2d2Tan> {
        let mut s = Lin2d2Tan::empty(2);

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
        let mut c1 = qualified1.qualified();
        let mut r1 = c1.radius();
        if qualified1.is_enclosed() {
            return Err(Error::BadQualifier);
        } else if tol < r1 - the_point.distance(c1.location()) {
            s.well_done = true;
        } else if (the_point.distance(c1.location()) - r1).abs() <= tol {
            let mut dir = dir2d_vec(Vec2d::from_points(c1.location(), the_point));
            s.linsol.set(1, Lin2d::new(*the_point, dir2d(-dir.y(), dir.x())))?;
            s.qualifier1.set(1, qualified1.qualifier())?;
            s.qualifier2.set(1, Position::NoQualifier)?;
            s.well_done = true;
            s.nbr_sol = 1;
            s.pnttg1sol.set(1, *the_point)?;
            s.pnttg2sol.set(1, *the_point)?;
        } else {
            let mut signe = 1.0;
            let mut dist = the_point.distance(c1.location());
            let mut d = dist - (dist * dist - r1 * r1).sqrt();
            if qualified1.is_enclosing() {
                signe = 1.0;
                s.nbr_sol = 1;
            } else if qualified1.is_outside() {
                signe = -1.0;
                s.nbr_sol = 1;
            } else if qualified1.is_unqualified() {
                signe = 1.0;
                s.nbr_sol = 2;
            }
            for i in 1..=s.nbr_sol {
                let mut p1 = c1.location().rotated(the_point, (signe * r1 / dist).asin());
                let mut d1 = dir2d_vec(Vec2d::from_points(&p1, the_point));
                p1 = Pnt2d::from_xy(p1.xy() + d * d1.xy());
                s.linsol
                    .set(i, Lin2d::new(p1, dir2d_vec(Vec2d::from_points(&p1, the_point))))?;
                s.qualifier1.set(i, qualified1.qualifier())?;
                s.qualifier2.set(i, Position::NoQualifier)?;
                s.pnttg1sol.set(i, p1)?;
                s.pnttg2sol.set(i, *the_point)?;
                signe = -signe;
            }
            s.well_done = true;
        }
        for i in 1..=s.nbr_sol {
            s.par1sol
                .set(i, elclib::parameter_lin2d(&s.linsol.at(i)?, &s.pnttg1sol.at(i)?))?;
            s.par2sol
                .set(i, elclib::parameter_lin2d(&s.linsol.at(i)?, &s.pnttg2sol.at(i)?))?;
            s.pararg1.set(i, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(i)?))?;
            s.pararg2.set(i, 0.0)?;
        }
        Ok(s)
    }

    /// GccAna_Lin2d2Tan::GccAna_Lin2d2Tan(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedCirc Qualified2, double Tolerance)
    pub fn circ_circ(qualified1: &QualifiedCirc, qualified2: &QualifiedCirc, tolerance: f64) -> Result<Lin2d2Tan> {
        let mut s = Lin2d2Tan::empty(4);

        let mut tol = tolerance.abs();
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
        let mut c1 = qualified1.qualified();
        let mut c2 = qualified2.qualified();
        if qualified1.is_enclosed() || qualified2.is_enclosed() {
            return Err(Error::BadQualifier);
        } else {
            let mut r1 = c1.radius();
            let mut r2 = c2.radius();
            let mut d1: Dir2d;
            let mut signe = 1;
            let mut dist = c1.location().distance(c2.location());
            if tol < cmax(r1, r2) - dist - cmin(r1, r2) {
                s.well_done = true;
            } else if !qualified1.is_unqualified() || !qualified2.is_unqualified() {
                if qualified1.is_enclosing() && qualified2.is_enclosing() {
                    if (dist + cmin(r1, r2) - cmax(r1, r2)).abs() <= tol && dist >= tol {
                        if r1 < r2 {
                            d1 = dir2d_vec(Vec2d::from_points(c2.location(), c1.location()));
                        } else {
                            d1 = dir2d_vec(Vec2d::from_points(c1.location(), c2.location()));
                        }
                        let mut p1 = Pnt2d::from_xy(c1.location().xy() + r1 * d1.xy());
                        s.linsol.set(1, Lin2d::new(p1, dir2d(-d1.y(), d1.x())))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified2.qualifier())?;
                        s.pnttg1sol.set(1, p1)?;
                        s.pnttg2sol.set(1, p1)?;
                        s.well_done = true;
                        s.nbr_sol = 1;
                    } else {
                        let mut p1 = c2.location().rotated(c1.location(), ((r1 - r2) / dist).asin());
                        d1 = dir2d_vec(Vec2d::from_points(c1.location(), &p1));
                        p1 = Pnt2d::from_xy(c1.location().xy() + XY::new(r1 * d1.y(), -r1 * d1.x()));
                        s.linsol.set(1, Lin2d::new(p1, d1))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified1.qualifier())?;
                        s.pnttg1sol.set(1, p1)?;
                        s.pnttg2sol.set(
                            1,
                            Pnt2d::from_xy(c2.location().xy() + XY::new(r2 * d1.y(), -r2 * d1.x())),
                        )?;
                        s.well_done = true;
                        s.nbr_sol = 1;
                    }
                } else if qualified1.is_enclosing() && qualified2.is_outside()
                    || qualified2.is_enclosing() && qualified1.is_outside()
                {
                    if qualified1.is_enclosing() && qualified2.is_outside() {
                        signe = 1;
                    } else {
                        signe = -1;
                    }
                    if r1 + r2 - dist > tol {
                        s.well_done = true;
                    } else if (dist - r1 - r2).abs() < tol && dist > tol {
                        d1 = dir2d_vec(Vec2d::from_points(c1.location(), c2.location()));
                        let mut p1 = Pnt2d::from_xy(c1.location().xy() + r1 * d1.xy());
                        s.linsol.set(1, Lin2d::new(p1, dir2d(-d1.y(), d1.x())))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified1.qualifier())?;
                        s.pnttg1sol.set(1, p1)?;
                        s.pnttg2sol.set(1, p1)?;
                        s.well_done = true;
                        s.nbr_sol = 1;
                    } else {
                        let mut p1 = c2
                            .location()
                            .rotated(c1.location(), (signe as f64 * (r1 + r2) / dist).asin());
                        d1 = dir2d_vec(Vec2d::from_points(c1.location(), &p1));
                        p1 = Pnt2d::from_xy(c1.location().xy() + signe as f64 * XY::new(r1 * d1.y(), -r1 * d1.x()));
                        s.linsol.set(1, Lin2d::new(p1, d1))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified1.qualifier())?;
                        s.pnttg1sol.set(1, p1)?;
                        s.pnttg2sol.set(
                            1,
                            Pnt2d::from_xy(c2.location().xy() + signe as f64 * XY::new(-r2 * d1.y(), r2 * d1.x())),
                        )?;
                        s.well_done = true;
                        s.nbr_sol = 1;
                    }
                } else if qualified1.is_outside() && qualified2.is_outside() {
                    if (dist + cmin(r1, r2) - cmax(r1, r2)).abs() < tol && dist > tol {
                        if r1 < r2 {
                            d1 = dir2d_vec(Vec2d::from_points(c2.location(), c1.location()));
                        } else {
                            d1 = dir2d_vec(Vec2d::from_points(c1.location(), c2.location()));
                        }
                        s.linsol.set(
                            1,
                            Lin2d::new(
                                Pnt2d::from_xy(c1.location().xy() + r1 * d1.xy()),
                                dir2d(d1.y(), -d1.x()),
                            ),
                        )?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified1.qualifier())?;
                        s.pnttg1sol.set(1, Pnt2d::from_xy(c1.location().xy() + r1 * d1.xy()))?;
                        s.pnttg2sol.set(1, s.pnttg1sol.at(1)?)?;
                        s.well_done = true;
                        s.nbr_sol = 1;
                    } else {
                        let mut p1 = c2.location().rotated(c1.location(), ((r2 - r1) / dist).asin());
                        d1 = dir2d_vec(Vec2d::from_points(c1.location(), &p1));
                        p1 = Pnt2d::from_xy(c1.location().xy() + XY::new(-r1 * d1.y(), r1 * d1.x()));
                        s.linsol.set(1, Lin2d::new(p1, d1))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified1.qualifier())?;
                        s.pnttg1sol.set(1, p1)?;
                        s.pnttg2sol.set(
                            1,
                            Pnt2d::from_xy(c2.location().xy() + XY::new(-r2 * d1.y(), r2 * d1.x())),
                        )?;
                        s.well_done = true;
                        s.nbr_sol = 1;
                    }
                } else {
                    if qualified1.is_unqualified() && qualified2.is_enclosing()
                        || qualified2.is_unqualified() && qualified1.is_enclosing()
                    {
                        if qualified2.is_unqualified() {
                            signe = 1;
                        } else {
                            signe = -1;
                        }
                        if (dist + cmin(r1, r2) - cmax(r1, r2)).abs() < tol && dist > tol {
                            if r1 < r2 {
                                d1 = dir2d_vec(Vec2d::from_points(c2.location(), c1.location()));
                            } else {
                                d1 = dir2d_vec(Vec2d::from_points(c1.location(), c2.location()));
                            }
                            s.linsol.set(
                                1,
                                Lin2d::new(
                                    Pnt2d::from_xy(c1.location().xy() + r1 * d1.xy()),
                                    dir2d(-d1.y(), d1.x()),
                                ),
                            )?;
                            s.qualifier1.set(1, qualified1.qualifier())?;
                            s.qualifier2.set(1, qualified1.qualifier())?;
                            s.pnttg1sol.set(1, Pnt2d::from_xy(c1.location().xy() + r1 * d1.xy()))?;
                            s.pnttg2sol.set(1, s.pnttg1sol.at(1)?)?;
                            s.well_done = true;
                            s.nbr_sol = 1;
                        } else {
                            let mut p1 = c2.location().rotated(c1.location(), ((r1 - r2) / dist).asin());
                            d1 = dir2d_vec(Vec2d::from_points(c1.location(), &p1));
                            p1 = Pnt2d::from_xy(c1.location().xy() + XY::new(r1 * d1.y(), -r1 * d1.x()));
                            s.linsol.set(1, Lin2d::new(p1, d1))?;
                            s.qualifier1.set(1, qualified1.qualifier())?;
                            s.qualifier2.set(1, qualified1.qualifier())?;
                            s.pnttg1sol.set(1, p1)?;
                            s.pnttg2sol.set(
                                1,
                                Pnt2d::from_xy(c2.location().xy() + signe as f64 * XY::new(r2 * d1.y(), -r2 * d1.x())),
                            )?;
                            s.well_done = true;
                            s.nbr_sol = 1;
                            if cmin(r1, r2) + cmax(r1, r2) < dist {
                                let mut p2 = c2
                                    .location()
                                    .rotated(c1.location(), (signe as f64 * (r1 + r2) / dist).asin());
                                let mut d2 = dir2d_vec(Vec2d::from_points(c1.location(), &p2));
                                p2 = Pnt2d::from_xy(
                                    c1.location().xy() + signe as f64 * XY::new(r1 * d2.y(), -r1 * d2.x()),
                                );
                                s.linsol.set(2, Lin2d::new(p2, d2))?;
                                s.qualifier1.set(1, qualified1.qualifier())?;
                                s.qualifier2.set(1, qualified1.qualifier())?;
                                s.pnttg1sol.set(2, p1)?;
                                s.pnttg2sol.set(
                                    2,
                                    Pnt2d::from_xy(c2.location().xy() + XY::new(-r2 * d2.y(), r2 * d2.x())),
                                )?;
                                s.nbr_sol = 2;
                            }
                        }
                    } else if qualified1.is_unqualified() && qualified2.is_outside()
                        || qualified2.is_unqualified() && qualified1.is_outside()
                    {
                        if qualified2.is_unqualified() {
                            signe = 1;
                        } else {
                            signe = -1;
                        }
                        if (dist + cmin(r1, r2) - cmax(r1, r2)).abs() <= tol && dist >= tol {
                            if r1 < r2 {
                                d1 = dir2d_vec(Vec2d::from_points(c2.location(), c1.location()));
                            } else {
                                d1 = dir2d_vec(Vec2d::from_points(c1.location(), c2.location()));
                            }
                            s.linsol.set(
                                1,
                                Lin2d::new(
                                    Pnt2d::from_xy(c1.location().xy() + r1 * d1.xy()),
                                    dir2d(d1.y(), -d1.x()),
                                ),
                            )?;
                            s.qualifier1.set(1, qualified1.qualifier())?;
                            s.qualifier2.set(1, qualified1.qualifier())?;
                            s.pnttg1sol.set(1, Pnt2d::from_xy(c1.location().xy() + r1 * d1.xy()))?;
                            s.pnttg2sol.set(1, s.pnttg1sol.at(1)?)?;
                            s.well_done = true;
                            s.nbr_sol = 1;
                        } else {
                            let mut p1 = c2
                                .location()
                                .rotated(c1.location(), (signe as f64 * (r2 - r1) / dist).asin());
                            d1 = dir2d_vec(Vec2d::from_points(c1.location(), &p1));
                            p1 = Pnt2d::from_xy(c1.location().xy() + XY::new(-r1 * d1.y(), r1 * d1.x()));
                            s.linsol.set(1, Lin2d::new(p1, d1))?;
                            s.qualifier1.set(1, qualified1.qualifier())?;
                            s.qualifier2.set(1, qualified1.qualifier())?;
                            s.pnttg1sol.set(1, p1)?;
                            s.pnttg2sol.set(
                                1,
                                Pnt2d::from_xy(c2.location().xy() + signe as f64 * XY::new(-r2 * d1.y(), r2 * d1.x())),
                            )?;
                            s.well_done = true;
                            s.nbr_sol = 1;
                            if cmin(r1, r2) + cmax(r1, r2) < dist {
                                let mut p2 = c2
                                    .location()
                                    .rotated(c1.location(), (signe as f64 * (-r2 - r1) / dist).asin());
                                let mut d2 = dir2d_vec(Vec2d::from_points(c1.location(), &p2));
                                p2 = Pnt2d::from_xy(
                                    c1.location().xy() + signe as f64 * XY::new(-r1 * d2.y(), r1 * d2.x()),
                                );
                                s.linsol.set(2, Lin2d::new(p2, d2))?;
                                s.qualifier1.set(1, qualified1.qualifier())?;
                                s.qualifier2.set(1, qualified1.qualifier())?;
                                s.pnttg1sol.set(2, p2)?;
                                s.pnttg2sol.set(
                                    2,
                                    Pnt2d::from_xy(
                                        c2.location().xy() + signe as f64 * XY::new(r2 * d2.y(), -r2 * d2.x()),
                                    ),
                                )?;
                                s.nbr_sol = 2;
                            }
                        }
                    }
                }
            } else {
                for i in 1..=2 {
                    signe = -signe;
                    s.nbr_sol += 1;
                    let mut p1 = c2
                        .location()
                        .rotated(c1.location(), (signe as f64 * (r2 - r1) / dist).asin());
                    d1 = dir2d_vec(Vec2d::from_points(c1.location(), &p1));
                    p1 = Pnt2d::from_xy(c1.location().xy() + signe as f64 * XY::new(-r1 * d1.y(), r1 * d1.x()));
                    s.linsol.set(s.nbr_sol, Lin2d::new(p1, d1))?;
                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                    s.qualifier2.set(s.nbr_sol, qualified1.qualifier())?;
                    s.pnttg1sol.set(s.nbr_sol, p1)?;
                    s.pnttg2sol.set(
                        s.nbr_sol,
                        Pnt2d::from_xy(c2.location().xy() + signe as f64 * XY::new(-r2 * d1.y(), r2 * d1.x())),
                    )?;
                    s.well_done = true;
                    if cmin(r1, r2) + cmax(r1, r2) < dist {
                        let mut p2 = c2
                            .location()
                            .rotated(c1.location(), (signe as f64 * (r2 + r1) / dist).asin());
                        let mut d2 = dir2d_vec(Vec2d::from_points(c1.location(), &p2));
                        p2 = Pnt2d::from_xy(c1.location().xy() + signe as f64 * XY::new(r1 * d2.y(), -r1 * d2.x()));
                        s.nbr_sol += 1;
                        s.linsol.set(s.nbr_sol, Lin2d::new(p2, d2))?;
                        s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                        s.qualifier2.set(s.nbr_sol, qualified1.qualifier())?;
                        s.pnttg1sol.set(s.nbr_sol, p2)?;
                        s.pnttg2sol.set(
                            s.nbr_sol,
                            Pnt2d::from_xy(c2.location().xy() + signe as f64 * XY::new(-r2 * d2.y(), r2 * d2.x())),
                        )?;
                    }
                }
            }
        }
        for i in 1..=s.nbr_sol {
            s.par1sol
                .set(i, elclib::parameter_lin2d(&s.linsol.at(i)?, &s.pnttg1sol.at(i)?))?;
            s.par2sol
                .set(i, elclib::parameter_lin2d(&s.linsol.at(i)?, &s.pnttg2sol.at(i)?))?;
            s.pararg1.set(i, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(i)?))?;
            s.pararg2.set(i, elclib::parameter_circ2d(&c2, &s.pnttg2sol.at(i)?))?;
        }
        Ok(s)
    }

    /// GccAna_Lin2d2Tan::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_Lin2d2Tan::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// GccAna_Lin2d2Tan::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Lin2d> {
        if index > self.nbr_sol || index <= 0 {
            return Err(Error::OutOfRange);
        }
        Ok(self.linsol.at(index)?)
    }

    /// GccAna_Lin2d2Tan::WhichQualifier(int Index, GccEnt_Position Qualif1, GccEnt_Position Qualif2)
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

    /// GccAna_Lin2d2Tan::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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

    /// GccAna_Lin2d2Tan::Tangency2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency2(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            par_sol = self.par2sol.at(index)?;
            par_arg = self.pararg2.at(index)?;
            pnt_sol = self.pnttg2sol.at(index)?;
        }
        Ok((par_sol, par_arg, pnt_sol))
    }
}
