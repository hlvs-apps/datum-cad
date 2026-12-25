// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_Lin2dBisec.

use crate::error::{Error, Result};
use crate::util::{dir2d_xy, Arr1};
use occt_gp::{elclib, Lin2d, Pnt2d, Vec2d, XY};
use occt_intana::ana2d::AnaIntersection;

#[derive(Clone, Debug)]
pub struct Lin2dBisec {
    well_done: bool,
    nbr_sol: i32,
    linsol: Arr1<Lin2d>,
    pntint1sol: Arr1<Pnt2d>,
    pntint2sol: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    par2sol: Arr1<f64>,
    pararg1: Arr1<f64>,
    pararg2: Arr1<f64>,
}

impl Lin2dBisec {
    fn empty(n: i32) -> Lin2dBisec {
        Lin2dBisec {
            well_done: false,
            nbr_sol: 0,
            linsol: Arr1::new(n),
            pntint1sol: Arr1::new(n),
            pntint2sol: Arr1::new(n),
            par1sol: Arr1::new(n),
            par2sol: Arr1::new(n),
            pararg1: Arr1::new(n),
            pararg2: Arr1::new(n),
        }
    }

    /// GccAna_Lin2dBisec::GccAna_Lin2dBisec(gp_Lin2d Lin1, gp_Lin2d Lin2)
    pub fn lin_lin(lin1: &Lin2d, lin2: &Lin2d) -> Result<Lin2dBisec> {
        let mut s = Lin2dBisec::empty(2);

        s.well_done = false;
        s.nbr_sol = 0;
        let mut intp = AnaIntersection::lin_lin(lin1, lin2);
        if intp.is_done() {
            if intp.parallel_elements()? {
                if intp.identical_elements()? {
                    s.nbr_sol = 1;
                    s.well_done = true;
                    s.linsol.set(s.nbr_sol, *lin1)?;
                } else {
                    // As straight lines can be concurrent for gp_Lin2d
                    // So dist = 0.0 (test of the angle too strict ?)
                    let mut dist = lin1.distance(lin2.location()) / 2.0;
                    let mut cross = Vec2d::new(-lin2.direction().y(), lin2.direction().x())
                        .dot(&Vec2d::from_points(lin2.location(), lin1.location()));
                    if cross < 0.0 {
                        dist = -dist;
                    }
                    s.nbr_sol += 1;
                    s.well_done = true;
                    s.linsol.set(
                        s.nbr_sol,
                        Lin2d::new(
                            Pnt2d::from_xy(
                                lin2.location().xy()
                                    + XY::new(-lin2.direction().y() * dist, lin2.direction().x() * dist),
                            ),
                            *lin2.direction(),
                        ),
                    )?;
                }
            } else {
                if !intp.is_empty()? {
                    for i in 1..=intp.nb_points()? {
                        s.nbr_sol += 1;
                        s.linsol.set(
                            s.nbr_sol,
                            Lin2d::new(
                                *intp.point(i)?.value(),
                                dir2d_xy(lin1.direction().xy() + lin2.direction().xy()),
                            ),
                        )?;
                        s.nbr_sol += 1;
                        s.linsol.set(
                            s.nbr_sol,
                            Lin2d::new(
                                *intp.point(i)?.value(),
                                dir2d_xy(lin1.direction().xy() - lin2.direction().xy()),
                            ),
                        )?;
                        if lin1.angle(lin2) >= 0.0 {
                            s.linsol.at_mut(s.nbr_sol)?.reverse();
                        }
                        s.well_done = true;
                    }
                }
            }
        }
        for i in 1..=s.nbr_sol {
            s.pntint1sol.set(i, *s.linsol.at(i)?.location())?;
            s.pntint2sol.set(i, s.pntint1sol.at(i)?)?;
            s.par1sol
                .set(i, elclib::parameter_lin2d(&s.linsol.at(i)?, &s.pntint1sol.at(i)?))?;
            s.par2sol
                .set(i, elclib::parameter_lin2d(&s.linsol.at(i)?, &s.pntint2sol.at(i)?))?;
            s.pararg1.set(i, elclib::parameter_lin2d(lin1, &s.pntint1sol.at(i)?))?;
            s.pararg2.set(i, elclib::parameter_lin2d(lin2, &s.pntint2sol.at(i)?))?;
        }
        Ok(s)
    }

    /// GccAna_Lin2dBisec::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_Lin2dBisec::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        Ok(self.nbr_sol)
    }

    /// GccAna_Lin2dBisec::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Lin2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        Ok(self.linsol.at(index)?)
    }

    /// GccAna_Lin2dBisec::Intersection1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn intersection1(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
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
            pnt_sol = self.pntint1sol.at(index)?;
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// GccAna_Lin2dBisec::Intersection2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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
