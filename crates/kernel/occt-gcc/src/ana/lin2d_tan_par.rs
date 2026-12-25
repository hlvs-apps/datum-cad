// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_Lin2dTanPar.

use crate::ent::{Position, QualifiedCirc};
use crate::error::{Error, Result};
use crate::util::Arr1;
use occt_gp::{elclib, Lin2d, Pnt2d, XY};

#[derive(Clone, Debug)]
pub struct Lin2dTanPar {
    well_done: bool,
    nbr_sol: i32,
    linsol: Arr1<Lin2d>,
    qualifier1: Arr1<Position>,
    pnttg1sol: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    pararg1: Arr1<f64>,
}

impl Lin2dTanPar {
    fn empty(n: i32) -> Lin2dTanPar {
        Lin2dTanPar {
            well_done: false,
            nbr_sol: 0,
            linsol: Arr1::new(n),
            qualifier1: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            par1sol: Arr1::new(n),
            pararg1: Arr1::new(n),
        }
    }

    /// GccAna_Lin2dTanPar::GccAna_Lin2dTanPar(gp_Pnt2d ThePoint, gp_Lin2d Lin1)
    pub fn pnt_lin(the_point: &Pnt2d, lin1: &Lin2d) -> Result<Lin2dTanPar> {
        let mut s = Lin2dTanPar::empty(1);

        s.linsol.set(1, Lin2d::new(*the_point, *lin1.direction()))?;
        s.qualifier1.set(1, Position::NoQualifier)?;
        s.pnttg1sol.set(1, *the_point)?;
        s.par1sol.set(1, 0.0)?;
        s.pararg1.set(1, 0.0)?;
        s.nbr_sol = 1;
        s.well_done = true;
        Ok(s)
    }

    /// GccAna_Lin2dTanPar::GccAna_Lin2dTanPar(GccEnt_QualifiedCirc Qualified1, gp_Lin2d Lin1)
    pub fn circ_lin(qualified1: &QualifiedCirc, lin1: &Lin2d) -> Result<Lin2dTanPar> {
        let mut s = Lin2dTanPar::empty(2);

        s.well_done = false;
        let mut signe = 0;
        let mut nbsol = 0;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut c1 = qualified1.qualified();
        let mut xdir = lin1.direction().x();
        let mut ydir = lin1.direction().y();
        if qualified1.is_enclosed() {
            return Err(Error::BadQualifier);
        } else if qualified1.is_enclosing() {
            nbsol = 1;
            signe = 1;
            s.qualifier1.set(1, Position::Enclosing)?;
        } else if qualified1.is_outside() {
            nbsol = 1;
            signe = -1;
            s.qualifier1.set(1, Position::Outside)?;
        } else {
            nbsol = 2;
            signe = -1;
            s.qualifier1.set(1, Position::Outside)?;
            s.qualifier1.set(2, Position::Enclosing)?;
        }
        let mut xy = XY::new(-c1.radius() * ydir, c1.radius() * xdir);
        for j in 1..=nbsol {
            signe = -signe;
            s.nbr_sol += 1;
            s.linsol.set(
                s.nbr_sol,
                Lin2d::new(
                    Pnt2d::from_xy(c1.location().xy().added(signe as f64 * xy)),
                    *lin1.direction(),
                ),
            )?;
            s.pnttg1sol
                .set(s.nbr_sol, Pnt2d::from_xy(c1.location().xy().added(signe as f64 * xy)))?;
            s.par1sol.set(s.nbr_sol, 0.0)?;
            s.pararg1
                .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
            s.well_done = true;
        }
        Ok(s)
    }

    /// GccAna_Lin2dTanPar::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_Lin2dTanPar::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        Ok(self.nbr_sol)
    }

    /// GccAna_Lin2dTanPar::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Lin2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        Ok(self.linsol.at(index)?)
    }

    /// GccAna_Lin2dTanPar::WhichQualifier(int Index, GccEnt_Position Qualif1)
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

    /// GccAna_Lin2dTanPar::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d Pnt)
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
}
