// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Lin2dTanObl.

use super::curve_tool;
use super::curve_tool::QualifiedCurve;
use super::Lin2dTanOblIter;
use crate::ana;
use crate::ent::{Position, QualifiedCirc};
use crate::error::{Error, Result};
use crate::util::{dir2d_vec, Arr1};
use occt_geom::{CurveType, Geom2dAdaptorCurve};
use occt_gp::{Lin2d, Pnt2d, Vec2d};

#[derive(Clone, Debug)]
pub struct Lin2dTanObl {
    well_done: bool,
    paral2: bool,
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
            paral2: false,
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

    /// Geom2dGcc_Lin2dTanObl::Geom2dGcc_Lin2dTanObl(Geom2dGcc_QualifiedCurve Qualified1, gp_Lin2d TheLine, double TolAng, double Angle)
    pub fn curve_lin(qualified1: &QualifiedCurve, the_line: &Lin2d, tol_ang: f64, angle: f64) -> Result<Lin2dTanObl> {
        let mut s = Lin2dTanObl::empty(2);
        s.paral2 = false;

        let c1 = qualified1.qualified();
        let mut type1 = c1.get_type();
        // Appel a GccAna
        s.well_done = false;
        s.nbr_sol = 0;
        if type1 == CurveType::Circle {
            let mut ccc1 = c1.circle()?;
            let mut c1_2 = ccc1;
            let mut qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
            let mut lin = ana::Lin2dTanObl::circ_lin(&qc1, the_line, angle)?;
            s.well_done = lin.is_done();
            if s.well_done {
                s.nbr_sol = lin.nb_solutions()?;
                for i in 1..=s.nbr_sol {
                    s.linsol.set(i, lin.this_solution(i)?)?;
                    {
                        let (out1, out2, out3) = lin.tangency1(i)?;
                        s.par1sol.set(i, out1)?;
                        s.pararg1.set(i, out2)?;
                        s.pnttg1sol.set(i, out3)?;
                    }
                    {
                        let (out1, out2, out3) = lin.intersection2(i)?;
                        s.par2sol.set(i, out1)?;
                        s.pararg2.set(i, out2)?;
                        s.pntint2sol.set(i, out3)?;
                    }
                    {
                        let out1 = lin.which_qualifier(i)?;
                        s.qualifier1.set(i, out1)?;
                    }
                }
            }
        } else {
            let mut qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
            let mut a_first_par = c1.first_parameter();
            let mut a_last_par = c1.last_parameter();
            let mut a_nb_samples = curve_tool::nb_samples(c1);
            let mut a_step = (a_last_par - a_first_par) / a_nb_samples as f64;
            let mut param1 = a_first_par;
            let mut i: i32;
            i = 0;
            while i <= a_nb_samples && s.nbr_sol < 2 {
                let mut lin = Lin2dTanOblIter::curve_lin(&qc1, the_line, param1, tol_ang, angle)?;
                if lin.is_done() {
                    if s.add(s.nbr_sol + 1, &lin, tol_ang, c1)? {
                        s.nbr_sol += 1;
                    }
                }
                param1 += a_step;
                i += 1;
            }
            s.well_done = s.nbr_sol > 0;
        }
        Ok(s)
    }

    /// Geom2dGcc_Lin2dTanObl::Geom2dGcc_Lin2dTanObl(Geom2dGcc_QualifiedCurve Qualified1, gp_Lin2d TheLine, double TolAng, double Param1, double Angle)
    pub fn curve_lin_from(
        qualified1: &QualifiedCurve,
        the_line: &Lin2d,
        tol_ang: f64,
        param1: f64,
        angle: f64,
    ) -> Result<Lin2dTanObl> {
        let mut s = Lin2dTanObl::empty(2);
        s.paral2 = false;

        let c1 = qualified1.qualified();
        let mut type1 = c1.get_type();
        // Appel a GccAna
        s.well_done = false;
        s.nbr_sol = 0;
        if type1 == CurveType::Circle {
            let mut ccc1 = c1.circle()?;
            let mut c1_2 = ccc1;
            let mut qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
            let mut lin = ana::Lin2dTanObl::circ_lin(&qc1, the_line, angle)?;
            s.well_done = lin.is_done();
            if s.well_done {
                s.nbr_sol = lin.nb_solutions()?;
                for i in 1..=s.nbr_sol {
                    s.linsol.set(i, lin.this_solution(i)?)?;
                    {
                        let (out1, out2, out3) = lin.tangency1(i)?;
                        s.par1sol.set(i, out1)?;
                        s.pararg1.set(i, out2)?;
                        s.pnttg1sol.set(i, out3)?;
                    }
                    {
                        let (out1, out2, out3) = lin.intersection2(i)?;
                        s.par2sol.set(i, out1)?;
                        s.pararg2.set(i, out2)?;
                        s.pntint2sol.set(i, out3)?;
                    }
                    {
                        let out1 = lin.which_qualifier(i)?;
                        s.qualifier1.set(i, out1)?;
                    }
                }
            }
        } else {
            let mut qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
            let mut lin = Lin2dTanOblIter::curve_lin(&qc1, the_line, tol_ang, param1, angle)?;
            s.well_done = lin.is_done();
            if s.well_done {
                s.linsol.set(1, lin.this_solution()?)?;
                {
                    let (out1, out2, out3) = lin.tangency1()?;
                    s.par1sol.set(1, out1)?;
                    s.pararg1.set(1, out2)?;
                    s.pnttg1sol.set(1, out3)?;
                }
                {
                    let (out1, out2, out3) = lin.intersection2()?;
                    s.par2sol.set(1, out1)?;
                    s.pararg2.set(1, out2)?;
                    s.pntint2sol.set(1, out3)?;
                }
                {
                    let out1 = lin.which_qualifier()?;
                    s.qualifier1.set(1, out1)?;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Lin2dTanObl::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Lin2dTanObl::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// Geom2dGcc_Lin2dTanObl::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Lin2d> {
        if index > self.nbr_sol || index <= 0 {
            return Err(Error::OutOfRange);
        }
        Ok(self.linsol.at(index)?)
    }

    /// Geom2dGcc_Lin2dTanObl::WhichQualifier(int Index, GccEnt_Position Qualif1)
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

    /// Geom2dGcc_Lin2dTanObl::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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

    /// Geom2dGcc_Lin2dTanObl::Intersection2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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

    /// Geom2dGcc_Lin2dTanObl::Add(int theIndex, Geom2dGcc_Lin2dTanOblIter theLin, double theTol, Geom2dAdaptor_Curve theC1)
    pub fn add(
        &mut self,
        the_index: i32,
        the_lin: &Lin2dTanOblIter,
        the_tol: f64,
        the_c1: &Geom2dAdaptorCurve,
    ) -> Result<bool> {
        let mut i: i32;
        let mut a_par1sol: f64;
        let mut a_par2sol: f64;
        let mut a_par1arg: f64;
        let mut a_par2arg: f64;
        let mut a_pnt1_sol: Pnt2d;
        let mut a_pnt2_sol: Pnt2d;
        let mut a_lin = the_lin.this_solution()?;
        (a_par1sol, a_par1arg, a_pnt1_sol) = the_lin.tangency1()?;
        (a_par2sol, a_par2arg, a_pnt2_sol) = the_lin.intersection2()?;
        i = 1;
        while i < the_index {
            if (a_par1arg - self.pararg1.at(i)?).abs() <= the_tol && (a_par2arg - self.pararg2.at(i)?).abs() <= the_tol
            {
                return Ok(false);
            }
            i += 1;
        }
        let mut a_lin_dir = *a_lin.direction();
        let mut a_v_tan: Vec2d;
        let mut a_point: Pnt2d;
        (a_point, a_v_tan) = curve_tool::d1(the_c1, a_par1arg)?;
        if a_lin_dir.crossed(&dir2d_vec(a_v_tan)).abs() > the_tol {
            return Ok(false);
        }
        self.linsol.set(the_index, a_lin)?;
        self.par1sol.set(the_index, a_par1sol)?;
        self.pararg1.set(the_index, a_par1arg)?;
        self.pnttg1sol.set(the_index, a_pnt1_sol)?;
        self.par2sol.set(the_index, a_par2sol)?;
        self.pararg2.set(the_index, a_par2arg)?;
        self.pntint2sol.set(the_index, a_pnt2_sol)?;
        {
            let out1 = the_lin.which_qualifier()?;
            self.qualifier1.set(the_index, out1)?;
        }
        Ok(true)
    }
}
