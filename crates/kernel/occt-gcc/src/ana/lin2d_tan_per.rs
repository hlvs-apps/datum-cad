// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_Lin2dTanPer.

use crate::ent::{Position, QualifiedCirc};
use crate::error::{Error, Result};
use crate::util::{dir2d, dir2d_xy, Arr1};
use occt_gp::{elclib, Circ2d, Lin2d, Pnt2d};
use occt_intana::ana2d::AnaIntersection;

#[derive(Clone, Debug)]
pub struct Lin2dTanPer {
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

impl Lin2dTanPer {
    fn empty(n: i32) -> Lin2dTanPer {
        Lin2dTanPer {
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

    /// GccAna_Lin2dTanPer::GccAna_Lin2dTanPer(gp_Pnt2d ThePnt, gp_Lin2d TheLin)
    pub fn pnt_lin(the_pnt: &Pnt2d, the_lin: &Lin2d) -> Result<Lin2dTanPer> {
        let mut s = Lin2dTanPer::empty(1);

        s.linsol.set(
            1,
            Lin2d::new(*the_pnt, dir2d(-the_lin.direction().y(), the_lin.direction().x())),
        )?;
        s.pnttg1sol.set(1, *the_pnt)?;
        let mut intp = AnaIntersection::lin_lin(&s.linsol.at(1)?, the_lin);
        if intp.is_done() {
            if !intp.is_empty()? {
                for i in 1..=intp.nb_points()? {
                    s.pntint2sol.set(1, *intp.point(i)?.value())?;
                }
            }
        }
        s.par1sol
            .set(1, elclib::parameter_lin2d(&s.linsol.at(1)?, &s.pnttg1sol.at(1)?))?;
        s.par2sol
            .set(1, elclib::parameter_lin2d(&s.linsol.at(1)?, &s.pntint2sol.at(1)?))?;
        s.pararg1.set(1, 0.0)?;
        s.pararg2
            .set(1, elclib::parameter_lin2d(the_lin, &s.pntint2sol.at(1)?))?;
        s.nbr_sol = 1;
        s.well_done = true;
        Ok(s)
    }

    /// GccAna_Lin2dTanPer::GccAna_Lin2dTanPer(gp_Pnt2d ThePnt, gp_Circ2d TheCircle)
    pub fn pnt_circ(the_pnt: &Pnt2d, the_circle: &Circ2d) -> Result<Lin2dTanPer> {
        let mut s = Lin2dTanPer::empty(1);

        s.linsol.set(
            1,
            Lin2d::new(*the_pnt, dir2d_xy(the_circle.location().xy() - the_pnt.xy())),
        )?;
        s.pnttg1sol.set(1, *the_pnt)?;
        let mut intp = AnaIntersection::lin_circ(&s.linsol.at(1)?, the_circle);
        if intp.is_done() {
            if !intp.is_empty()? {
                let maxdist = f64::MAX;
                for i in 1..=intp.nb_points()? {
                    if intp.point(i)?.value().distance(the_pnt) < maxdist {
                        s.pntint2sol.set(1, *intp.point(i)?.value())?;
                    }
                }
            }
        }
        s.par1sol
            .set(1, elclib::parameter_lin2d(&s.linsol.at(1)?, &s.pnttg1sol.at(1)?))?;
        s.par2sol
            .set(1, elclib::parameter_lin2d(&s.linsol.at(1)?, &s.pntint2sol.at(1)?))?;
        s.pararg1.set(1, 0.0)?;
        s.pararg2
            .set(1, elclib::parameter_circ2d(the_circle, &s.pntint2sol.at(1)?))?;
        s.nbr_sol = 1;
        s.well_done = true;
        Ok(s)
    }

    /// GccAna_Lin2dTanPer::GccAna_Lin2dTanPer(GccEnt_QualifiedCirc Qualified1, gp_Lin2d TheLin)
    pub fn circ_lin(qualified1: &QualifiedCirc, the_lin: &Lin2d) -> Result<Lin2dTanPer> {
        let mut s = Lin2dTanPer::empty(2);

        s.well_done = false;
        let mut nbsol = 0;
        let mut signe = 0;
        s.nbr_sol = 0;
        let mut c1 = qualified1.qualified();
        if qualified1.is_enclosed() {
            return Err(Error::BadQualifier);
        } else if qualified1.is_enclosing() {
            nbsol = 1;
            signe = -1;
        } else if qualified1.is_outside() {
            nbsol = 1;
            signe = 1;
        } else {
            nbsol = 2;
            signe = -1;
        }
        let mut xy = c1.radius() * the_lin.direction().xy();
        for j in 1..=nbsol {
            signe = -signe;
            s.nbr_sol += 1;
            s.linsol.set(
                s.nbr_sol,
                Lin2d::new(
                    Pnt2d::from_xy(c1.location().xy().added(signe as f64 * xy)),
                    dir2d(-the_lin.direction().y(), the_lin.direction().x()),
                ),
            )?;
            s.pnttg1sol
                .set(s.nbr_sol, Pnt2d::from_xy(c1.location().xy().added(signe as f64 * xy)))?;
            let mut intp = AnaIntersection::lin_lin(&s.linsol.at(s.nbr_sol)?, the_lin);
            if intp.is_done() {
                if !intp.is_empty()? {
                    for i in 1..=intp.nb_points()? {
                        s.pntint2sol.set(s.nbr_sol, *intp.point(i)?.value())?;
                    }
                }
            }
            s.par1sol.set(
                s.nbr_sol,
                elclib::parameter_lin2d(&s.linsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
            )?;
            s.par2sol.set(
                s.nbr_sol,
                elclib::parameter_lin2d(&s.linsol.at(s.nbr_sol)?, &s.pntint2sol.at(s.nbr_sol)?),
            )?;
            s.pararg1
                .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
            s.pararg2.set(
                s.nbr_sol,
                elclib::parameter_lin2d(the_lin, &s.pntint2sol.at(s.nbr_sol)?),
            )?;
            s.well_done = true;
        }
        Ok(s)
    }

    /// GccAna_Lin2dTanPer::GccAna_Lin2dTanPer(GccEnt_QualifiedCirc Qualified1, gp_Circ2d TheCircle)
    pub fn circ_circ(qualified1: &QualifiedCirc, the_circle: &Circ2d) -> Result<Lin2dTanPer> {
        let mut s = Lin2dTanPer::empty(2);

        s.well_done = false;
        s.nbr_sol = 0;
        let mut signe = 0;
        let mut c1 = qualified1.qualified();
        if qualified1.is_enclosed() {
            return Err(Error::BadQualifier);
        } else if qualified1.is_enclosing() {
            signe = -1;
            s.qualifier1.set(1, Position::Enclosing)?;
        } else if qualified1.is_outside() {
            signe = 1;
            s.qualifier1.set(1, Position::Outside)?;
        } else if qualified1.is_unqualified() {
            signe = -1;
            s.qualifier1.set(1, Position::Enclosing)?;
            s.qualifier1.set(2, Position::Outside)?;
        }
        for j in 1..=2 {
            s.nbr_sol += 1;
            signe = -signe;
            let mut d1 = dir2d_xy(the_circle.location().xy() - c1.location().xy());
            s.linsol.set(
                s.nbr_sol,
                Lin2d::new(
                    Pnt2d::from_xy(c1.location().xy() + signe as f64 * (d1.xy() * c1.radius())),
                    dir2d(-d1.y(), d1.x()),
                ),
            )?;
            s.pnttg1sol.set(
                s.nbr_sol,
                Pnt2d::from_xy(c1.location().xy() + signe as f64 * (d1.xy() * c1.radius())),
            )?;
            let mut intp = AnaIntersection::lin_circ(&s.linsol.at(s.nbr_sol)?, the_circle);
            if intp.is_done() {
                if !intp.is_empty()? {
                    let maxdist = f64::MAX;
                    for i in 1..=intp.nb_points()? {
                        if intp.point(i)?.value().distance(&s.pnttg1sol.at(s.nbr_sol)?) < maxdist {
                            s.pntint2sol.set(s.nbr_sol, *intp.point(i)?.value())?;
                        }
                    }
                }
            }
            s.par1sol.set(
                s.nbr_sol,
                elclib::parameter_lin2d(&s.linsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
            )?;
            s.par2sol.set(
                s.nbr_sol,
                elclib::parameter_lin2d(&s.linsol.at(s.nbr_sol)?, &s.pntint2sol.at(s.nbr_sol)?),
            )?;
            s.pararg1
                .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
            s.pararg2.set(
                s.nbr_sol,
                elclib::parameter_circ2d(the_circle, &s.pntint2sol.at(s.nbr_sol)?),
            )?;
            s.well_done = true;
        }
        Ok(s)
    }

    /// GccAna_Lin2dTanPer::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_Lin2dTanPer::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        Ok(self.nbr_sol)
    }

    /// GccAna_Lin2dTanPer::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Lin2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        Ok(self.linsol.at(index)?)
    }

    /// GccAna_Lin2dTanPer::WhichQualifier(int Index, GccEnt_Position Qualif1)
    pub fn which_qualifier(&self, index: i32) -> Result<Position> {
        let qualif1: Position;

        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            qualif1 = self.qualifier1.at(index)?;
        }
        Ok(qualif1)
    }

    /// GccAna_Lin2dTanPer::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d Pnt)
    pub fn tangency1(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            par_sol = self.par1sol.at(index)?;
            par_arg = self.pararg1.at(index)?;
            pnt = self.pnttg1sol.at(index)?;
        }
        Ok((par_sol, par_arg, pnt))
    }

    /// GccAna_Lin2dTanPer::Intersection2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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
