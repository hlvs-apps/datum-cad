// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Circ2dTanCen.

use super::curve_tool::QualifiedCurve;
use super::Circ2dTanCenGeo;
use crate::ana;
use crate::ent::{Position, QualifiedCirc};
use crate::error::{Error, Result};
use crate::util::Arr1;
use occt_geom::CurveType;
use occt_gp::{Circ2d, Pnt2d};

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

    /// Geom2dGcc_Circ2dTanCen::Geom2dGcc_Circ2dTanCen(Geom2dGcc_QualifiedCurve Qualified1, occ::handle<Geom2d_Point> PCenter, double Tolerance)
    pub fn curve_pnt(qualified1: &QualifiedCurve, p_center: &Pnt2d, tolerance: f64) -> Result<Circ2dTanCen> {
        let mut s = Circ2dTanCen::empty(2);

        let c1 = qualified1.qualified();
        let mut type1 = c1.get_type();
        // Appel a GccAna
        let mut pcenter = *p_center;
        s.nbr_sol = 0;
        if type1 == CurveType::Line || type1 == CurveType::Circle {
            if type1 == CurveType::Circle {
                let mut ccc1 = c1.circle()?;
                let mut c1_2 = ccc1;
                let mut qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
                let mut circ = ana::Circ2dTanCen::circ_pnt(&qc1, &pcenter, tolerance)?;
                s.well_done = circ.is_done();
                s.nbr_sol = circ.nb_solutions()?;
                for j in 1..=s.nbr_sol {
                    s.cirsol.set(j, circ.this_solution(j)?)?;
                    {
                        let out1 = circ.which_qualifier(j)?;
                        s.qualifier1.set(j, out1)?;
                    }
                    if circ.is_the_same1(j)? {
                        s.the_same1.set(j, 1)?;
                    } else {
                        s.the_same1.set(j, 0)?;
                    }
                    {
                        let (out1, out2, out3) = circ.tangency1(j)?;
                        s.par1sol.set(j, out1)?;
                        s.pararg1.set(j, out2)?;
                        s.pnttg1sol.set(j, out3)?;
                    }
                }
            } else {
                let mut ll1 = c1.line()?;
                let mut l1 = ll1;
                let mut circ = ana::Circ2dTanCen::lin_pnt(&l1, &pcenter)?;
                s.well_done = circ.is_done();
                s.nbr_sol = circ.nb_solutions()?;
                for j in 1..=s.nbr_sol {
                    s.cirsol.set(j, circ.this_solution(j)?)?;
                    {
                        let out1 = circ.which_qualifier(j)?;
                        s.qualifier1.set(j, out1)?;
                    }
                    if circ.is_the_same1(j)? {
                        s.the_same1.set(j, 1)?;
                    } else {
                        s.the_same1.set(j, 0)?;
                    }
                    {
                        let (out1, out2, out3) = circ.tangency1(j)?;
                        s.par1sol.set(j, out1)?;
                        s.pararg1.set(j, out2)?;
                        s.pnttg1sol.set(j, out3)?;
                    }
                }
            }
        } else {
            // Appel a GccGeo
            let mut qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
            let mut circ = Circ2dTanCenGeo::curve_pnt(&qc1, &pcenter, tolerance)?;
            s.well_done = circ.is_done();
            s.nbr_sol = circ.nb_solutions()?;
            for j in 1..=s.nbr_sol {
                s.cirsol.set(j, circ.this_solution(j)?)?;
                s.the_same1.set(j, 0)?;
                {
                    let (out1, out2, out3) = circ.tangency1(j)?;
                    s.par1sol.set(j, out1)?;
                    s.pararg1.set(j, out2)?;
                    s.pnttg1sol.set(j, out3)?;
                }
                {
                    let out1 = circ.which_qualifier(j)?;
                    s.qualifier1.set(j, out1)?;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2dTanCen::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Circ2dTanCen::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// Geom2dGcc_Circ2dTanCen::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        Ok(self.cirsol.at(index)?)
    }

    /// Geom2dGcc_Circ2dTanCen::WhichQualifier(int Index, GccEnt_Position Qualif1)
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

    /// Geom2dGcc_Circ2dTanCen::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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

    /// Geom2dGcc_Circ2dTanCen::IsTheSame1(int Index)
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
