// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_Circ2dTanCen.

use crate::ent::{Position, QualifiedCirc};
use crate::error::{Error, Result};
use crate::util::{circ2d, dir2d, Arr1, RESOLUTION};
use occt_gp::{elclib, Ax2d, Circ2d, Dir2d, Lin2d, Pnt2d, XY};

#[derive(Clone, Debug)]
pub struct Circ2dTanCen {
    well_done: bool,
    nbr_sol: i32,
    cirsol: Arr1<Circ2d>,
    qualifier1: Arr1<Position>,
    the_same1: Arr1<i32>,
    pnttg1sol: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    pararg1: Arr1<f64>,
}

impl Circ2dTanCen {
    fn empty(n: i32) -> Circ2dTanCen {
        Circ2dTanCen {
            well_done: false,
            nbr_sol: 0,
            cirsol: Arr1::new(n),
            qualifier1: Arr1::new(n),
            the_same1: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            par1sol: Arr1::new(n),
            pararg1: Arr1::new(n),
        }
    }

    /// GccAna_Circ2dTanCen::GccAna_Circ2dTanCen(GccEnt_QualifiedCirc Qualified1, gp_Pnt2d Pcenter, double Tolerance)
    pub fn circ_pnt(qualified1: &QualifiedCirc, pcenter: &Pnt2d, tolerance: f64) -> Result<Circ2dTanCen> {
        let mut s = Circ2dTanCen::empty(2);

        s.nbr_sol = 0;
        let mut radius = 0.0;
        s.well_done = false;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut dirx = Dir2d::DX;
        let mut tol = tolerance.abs();
        let mut c1 = qualified1.qualified();
        let mut r1 = c1.radius();
        let mut center1 = *c1.location();
        let mut dist: f64;
        let mut signe = 0;
        let mut signe1 = 0;
        if !qualified1.is_unqualified() {
            dist = pcenter.distance(&center1);
            if qualified1.is_enclosed() {
                if dist - r1 <= tol {
                    radius = (r1 - dist).abs();
                    signe = 1;
                } else {
                    s.well_done = true;
                }
            } else if qualified1.is_enclosing() {
                radius = r1 + dist;
                signe = -1;
            } else if qualified1.is_outside() {
                if dist < r1 - tol {
                    s.well_done = true;
                } else {
                    radius = (r1 - dist).abs();
                    signe = -1;
                }
            }
            if signe != 0 {
                s.nbr_sol += 1;
                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(*pcenter, dirx), radius))?;
                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                if dist <= RESOLUTION {
                    s.the_same1.set(s.nbr_sol, 1)?;
                } else {
                    s.the_same1.set(s.nbr_sol, 0)?;
                    let mut d = dir2d(pcenter.x() - center1.x(), pcenter.y() - center1.y());
                    s.pnttg1sol
                        .set(s.nbr_sol, Pnt2d::from_xy(pcenter.xy() + signe as f64 * radius * d.xy()))?;
                    s.par1sol.set(
                        s.nbr_sol,
                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                    )?;
                    s.pararg1
                        .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                }
                s.well_done = true;
            }
        } else {
            dist = pcenter.distance(&center1);
            if dist >= RESOLUTION {
                signe = 1;
                for i in 1..=2 {
                    signe = -signe;
                    if r1 - dist <= 0.0 {
                        signe1 = -1;
                    } else {
                        signe1 = -signe;
                    }
                    radius = (r1 + signe as f64 * dist).abs();
                    s.nbr_sol += 1;
                    s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(*pcenter, dirx), radius))?;
                    let mut distcc1 = pcenter.distance(&center1);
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
                    s.well_done = true;
                    let mut d = dir2d(pcenter.x() - center1.x(), pcenter.y() - center1.y());
                    s.pnttg1sol.set(
                        s.nbr_sol,
                        Pnt2d::from_xy(pcenter.xy() + signe1 as f64 * radius * d.xy()),
                    )?;
                    s.par1sol.set(
                        s.nbr_sol,
                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                    )?;
                    s.pararg1
                        .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                }
            } else {
                s.nbr_sol += 1;
                s.cirsol.set(s.nbr_sol, c1)?;
                s.qualifier1.set(1, qualified1.qualifier())?;
                s.the_same1.set(s.nbr_sol, 1)?;
                s.well_done = true;
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2dTanCen::GccAna_Circ2dTanCen(gp_Lin2d Linetan, gp_Pnt2d Pcenter)
    pub fn lin_pnt(linetan: &Lin2d, pcenter: &Pnt2d) -> Result<Circ2dTanCen> {
        let mut s = Circ2dTanCen::empty(1);

        let mut dirx = Dir2d::DX;
        let mut rayon = linetan.distance(pcenter);
        s.cirsol.set(1, circ2d(&Ax2d::new(*pcenter, dirx), rayon))?;
        s.qualifier1.set(1, Position::NoQualifier)?;
        s.the_same1.set(1, 0)?;
        let mut xloc = linetan.location().x();
        let mut yloc = linetan.location().y();
        let mut xdir = linetan.direction().x();
        let mut ydir = linetan.direction().y();
        if dir2d(xloc - pcenter.x(), yloc - pcenter.y()).dot(&dir2d(-ydir, xdir)) > 0.0 {
            s.pnttg1sol
                .set(1, Pnt2d::from_xy(pcenter.xy() + rayon * XY::new(-ydir, xdir)))?;
            s.par1sol
                .set(1, elclib::parameter_circ2d(&s.cirsol.at(1)?, &s.pnttg1sol.at(1)?))?;
            s.pararg1
                .set(1, elclib::parameter_lin2d(linetan, &s.pnttg1sol.at(1)?))?;
        } else {
            s.pnttg1sol
                .set(1, Pnt2d::from_xy(pcenter.xy() + rayon * XY::new(ydir, -xdir)))?;
            s.par1sol
                .set(1, elclib::parameter_circ2d(&s.cirsol.at(1)?, &s.pnttg1sol.at(1)?))?;
            s.pararg1
                .set(1, elclib::parameter_lin2d(linetan, &s.pnttg1sol.at(1)?))?;
        }
        s.nbr_sol = 1;
        s.well_done = true;
        Ok(s)
    }

    /// GccAna_Circ2dTanCen::GccAna_Circ2dTanCen(gp_Pnt2d Point1, gp_Pnt2d Pcenter)
    pub fn pnt_pnt(point1: &Pnt2d, pcenter: &Pnt2d) -> Result<Circ2dTanCen> {
        let mut s = Circ2dTanCen::empty(1);

        let mut dirx = Dir2d::DX;
        let mut rayon = point1.distance(pcenter);
        s.cirsol.set(1, circ2d(&Ax2d::new(*pcenter, dirx), rayon))?;
        s.qualifier1.set(1, Position::NoQualifier)?;
        s.the_same1.set(1, 0)?;
        s.pnttg1sol.set(1, *point1)?;
        s.par1sol
            .set(1, elclib::parameter_circ2d(&s.cirsol.at(1)?, &s.pnttg1sol.at(1)?))?;
        s.pararg1.set(1, 0.0)?;
        s.nbr_sol = 1;
        s.well_done = true;
        Ok(s)
    }

    /// GccAna_Circ2dTanCen::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_Circ2dTanCen::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// GccAna_Circ2dTanCen::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        if index > self.nbr_sol || index <= 0 {
            return Err(Error::OutOfRange);
        }
        Ok(self.cirsol.at(index)?)
    }

    /// GccAna_Circ2dTanCen::WhichQualifier(int Index, GccEnt_Position Qualif1)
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

    /// GccAna_Circ2dTanCen::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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
                pnt_sol = self.pnttg1sol.at(index)?;
                par_sol = self.par1sol.at(index)?;
                par_arg = self.pararg1.at(index)?;
            } else {
                return Err(Error::NotDone);
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// GccAna_Circ2dTanCen::IsTheSame1(int Index)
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
