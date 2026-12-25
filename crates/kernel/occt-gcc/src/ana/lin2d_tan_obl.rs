// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_Lin2dTanObl.

use crate::ent::{Position, QualifiedCirc};
use crate::error::{Error, Result};
use crate::util::{dir2d, dir2d_xy, Arr1};
use occt_gp::{elclib, sin_cos, Lin2d, Pnt2d, XY};
use occt_intana::ana2d::AnaIntersection;

#[derive(Clone, Debug)]
pub struct Lin2dTanObl {
    well_done: bool,
    nbr_sol: i32,
    linsol: Arr1<Lin2d>,
    qualifier1: Arr1<Position>,
    pnttg1sol: Arr1<Pnt2d>,
    pntint2sol: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    par2sol: Arr1<f64>,
    pararg1: Arr1<f64>,
    pararg2: Arr1<f64>,
}

impl Lin2dTanObl {
    fn empty(n: i32) -> Lin2dTanObl {
        Lin2dTanObl {
            well_done: false,
            nbr_sol: 0,
            linsol: Arr1::new(n),
            qualifier1: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            pntint2sol: Arr1::new(n),
            par1sol: Arr1::new(n),
            par2sol: Arr1::new(n),
            pararg1: Arr1::new(n),
            pararg2: Arr1::new(n),
        }
    }

    /// GccAna_Lin2dTanObl::GccAna_Lin2dTanObl(gp_Pnt2d ThePoint, gp_Lin2d TheLine, double TheAngle)
    pub fn pnt_lin(the_point: &Pnt2d, the_line: &Lin2d, the_angle: f64) -> Result<Lin2dTanObl> {
        let mut s = Lin2dTanObl::empty(1);

        let mut cosa = the_line.direction().x();
        let mut sina = the_line.direction().y();
        s.linsol.set(
            1,
            Lin2d::new(
                *the_point,
                dir2d(
                    cosa * sin_cos(the_angle).1 - sina * sin_cos(the_angle).0,
                    sina * sin_cos(the_angle).1 + sin_cos(the_angle).0 * cosa,
                ),
            ),
        )?;
        s.qualifier1.set(1, Position::NoQualifier)?;
        s.pnttg1sol.set(1, *the_point)?;
        let mut intp = AnaIntersection::lin_lin(&s.linsol.at(1)?, the_line);
        if intp.is_done() {
            if !intp.is_empty()? {
                for i in 1..=intp.nb_points()? {
                    s.pntint2sol.set(1, *intp.point(i)?.value())?;
                }
            }
            s.par1sol
                .set(1, elclib::parameter_lin2d(&s.linsol.at(1)?, &s.pnttg1sol.at(1)?))?;
            s.par2sol
                .set(1, elclib::parameter_lin2d(&s.linsol.at(1)?, &s.pntint2sol.at(1)?))?;
            s.pararg1.set(1, 0.0)?;
            s.pararg2
                .set(1, elclib::parameter_lin2d(the_line, &s.pntint2sol.at(1)?))?;
            s.nbr_sol = 1;
            s.well_done = true;
        } else {
            s.well_done = false;
            s.nbr_sol = 0;
        }
        Ok(s)
    }

    /// GccAna_Lin2dTanObl::GccAna_Lin2dTanObl(GccEnt_QualifiedCirc Qualified1, gp_Lin2d TheLine, double TheAngle)
    pub fn circ_lin(qualified1: &QualifiedCirc, the_line: &Lin2d, the_angle: f64) -> Result<Lin2dTanObl> {
        let mut s = Lin2dTanObl::empty(2);

        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut cosa = the_line.direction().x();
        let mut sina = the_line.direction().y();
        if qualified1.is_enclosed() {
            return Err(Error::BadQualifier);
        } else {
            let mut c1 = qualified1.qualified();
            let mut r1 = c1.radius();
            if qualified1.is_enclosing() {
                let mut xy = XY::new(
                    sin_cos(the_angle).1 * cosa - sin_cos(the_angle).0 * sina,
                    sin_cos(the_angle).1 * sina + sin_cos(the_angle).0 * cosa,
                );
                s.pnttg1sol
                    .set(1, Pnt2d::from_xy(c1.location().xy() + r1 * XY::new(xy.y(), -xy.x())))?;
                s.linsol.set(1, Lin2d::new(s.pnttg1sol.at(1)?, dir2d_xy(xy)))?;
                s.qualifier1.set(1, qualified1.qualifier())?;
                let mut intp = AnaIntersection::lin_lin(&s.linsol.at(1)?, the_line);
                s.nbr_sol = 1;
                s.well_done = true;
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for i in 1..=intp.nb_points()? {
                            s.pntint2sol.set(1, *intp.point(i)?.value())?;
                        }
                    }
                }
            } else if qualified1.is_outside() {
                let mut xy = XY::new(
                    sin_cos(the_angle).1 * cosa - sin_cos(the_angle).0 * sina,
                    sin_cos(the_angle).1 * sina + sin_cos(the_angle).0 * cosa,
                );
                s.pnttg1sol
                    .set(1, Pnt2d::from_xy(c1.location().xy() + r1 * XY::new(-xy.y(), xy.x())))?;
                s.linsol.set(1, Lin2d::new(s.pnttg1sol.at(1)?, dir2d_xy(xy)))?;
                s.qualifier1.set(1, qualified1.qualifier())?;
                let mut intp = AnaIntersection::lin_lin(&s.linsol.at(1)?, the_line);
                s.well_done = true;
                s.nbr_sol = 1;
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for i in 1..=intp.nb_points()? {
                            s.pntint2sol.set(1, *intp.point(i)?.value())?;
                        }
                    }
                }
            } else if qualified1.is_unqualified() {
                let mut xy = XY::new(
                    sin_cos(the_angle).1 * cosa - sin_cos(the_angle).0 * sina,
                    sin_cos(the_angle).1 * sina + sin_cos(the_angle).0 * cosa,
                );
                s.pnttg1sol
                    .set(1, Pnt2d::from_xy(c1.location().xy() + r1 * XY::new(xy.y(), -xy.x())))?;
                s.linsol.set(1, Lin2d::new(s.pnttg1sol.at(1)?, dir2d_xy(xy)))?;
                s.qualifier1.set(1, Position::Enclosing)?;
                let mut intp = AnaIntersection::lin_lin(&s.linsol.at(1)?, the_line);
                s.well_done = true;
                s.nbr_sol = 1;
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for i in 1..=intp.nb_points()? {
                            s.pntint2sol.set(1, *intp.point(i)?.value())?;
                        }
                    }
                }
                s.pnttg1sol
                    .set(2, Pnt2d::from_xy(c1.location().xy() + r1 * XY::new(-xy.y(), xy.x())))?;
                s.linsol.set(2, Lin2d::new(s.pnttg1sol.at(2)?, dir2d_xy(xy)))?;
                s.qualifier1.set(2, Position::Outside)?;
                intp = AnaIntersection::lin_lin(&s.linsol.at(1)?, the_line);
                s.nbr_sol += 1;
                s.well_done = true;
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for i in 1..=intp.nb_points()? {
                            s.pntint2sol.set(2, *intp.point(i)?.value())?;
                        }
                    }
                }
            }
            for index in 1..=s.nbr_sol {
                s.par1sol.set(
                    index,
                    elclib::parameter_lin2d(&s.linsol.at(index)?, &s.pnttg1sol.at(index)?),
                )?;
                s.pararg1
                    .set(index, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(index)?))?;
                s.par2sol.set(
                    index,
                    elclib::parameter_lin2d(&s.linsol.at(index)?, &s.pntint2sol.at(index)?),
                )?;
                s.pararg2
                    .set(index, elclib::parameter_lin2d(the_line, &s.pntint2sol.at(index)?))?;
            }
        }
        Ok(s)
    }

    /// GccAna_Lin2dTanObl::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_Lin2dTanObl::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        Ok(self.nbr_sol)
    }

    /// GccAna_Lin2dTanObl::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Lin2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        Ok(self.linsol.at(index)?)
    }

    /// GccAna_Lin2dTanObl::WhichQualifier(int Index, GccEnt_Position Qualif1)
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

    /// GccAna_Lin2dTanObl::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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

    /// GccAna_Lin2dTanObl::Intersection2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn intersection2(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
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
            pnt_sol = self.pntint2sol.at(index)?;
        }
        Ok((par_sol, par_arg, pnt_sol))
    }
}
