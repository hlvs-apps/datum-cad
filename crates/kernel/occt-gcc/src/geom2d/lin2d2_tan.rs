// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Lin2d2Tan.

use super::curve_tool;
use super::curve_tool::QualifiedCurve;
use super::Lin2d2TanIter;
use crate::ana;
use crate::ent::{Position, QualifiedCirc};
use crate::error::{Error, Result};
use crate::util::{dir2d_vec, Arr1};
use occt_geom::{CurveType, Geom2dAdaptorCurve};
use occt_gp::{Lin2d, Pnt2d, Vec2d};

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

    /// Geom2dGcc_Lin2d2Tan::Geom2dGcc_Lin2d2Tan(Geom2dGcc_QualifiedCurve Qualified1, Geom2dGcc_QualifiedCurve Qualified2, double Tolang)
    pub fn curve_curve(qualified1: &QualifiedCurve, qualified2: &QualifiedCurve, tolang: f64) -> Result<Lin2d2Tan> {
        let mut s = Lin2d2Tan::empty(4);

        let c1 = qualified1.qualified();
        let c2 = qualified2.qualified();
        let type1 = c1.get_type();
        let type2 = c2.get_type();
        // Closed forms do for lines, circles and points.
        s.nbr_sol = 0;
        if type1 == CurveType::Circle && type2 == CurveType::Circle {
            let ccc1 = c1.circle()?;
            let c1_2 = ccc1;
            let ccc2 = c2.circle()?;
            let c2_2 = ccc2;
            let qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
            let qc2 = QualifiedCirc::new(c2_2, qualified2.qualifier());
            let lin = ana::Lin2d2Tan::circ_circ(&qc1, &qc2, tolang)?;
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
                        let (out1, out2, out3) = lin.tangency2(i)?;
                        s.par2sol.set(i, out1)?;
                        s.pararg2.set(i, out2)?;
                        s.pnttg2sol.set(i, out3)?;
                    }
                    {
                        let (out1, out2) = lin.which_qualifier(i)?;
                        s.qualifier1.set(i, out1)?;
                        s.qualifier2.set(i, out2)?;
                    }
                }
            }
        } else {
            let qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
            let a1_f_par = c1.first_parameter();
            let a1_l_par = c1.last_parameter();
            let a_nb_samples1 = curve_tool::nb_samples(c1);
            let a_step1 = (a1_l_par - a1_f_par) / a_nb_samples1 as f64;
            let mut param1 = a1_f_par;
            let qc2 = QualifiedCurve::new(c2, qualified2.qualifier());
            let a2_f_par = c2.first_parameter();
            let a2_l_par = c2.last_parameter();
            let a_nb_samples2 = curve_tool::nb_samples(c2);
            let a_step2 = (a2_l_par - a2_f_par) / a_nb_samples2 as f64;
            let mut param2: f64;
            let mut i: i32;
            let mut j: i32;
            i = 0;
            while i <= a_nb_samples1 && s.nbr_sol < 4 {
                occt_parallel::tick();
                param2 = a2_f_par;
                j = 0;
                while j <= a_nb_samples2 && s.nbr_sol < 4 {
                    occt_parallel::tick();
                    let lin = Lin2d2TanIter::curve_curve(&qc1, &qc2, param1, param2, tolang)?;
                    if lin.is_done() {
                        if s.add(s.nbr_sol + 1, &lin, tolang, c1, c2)? {
                            s.nbr_sol += 1;
                        }
                    }
                    param2 += a_step2;
                    j += 1;
                }
                param1 += a_step1;
                i += 1;
            }
            s.well_done = s.nbr_sol > 0;
        }
        Ok(s)
    }

    /// Geom2dGcc_Lin2d2Tan::Geom2dGcc_Lin2d2Tan(Geom2dGcc_QualifiedCurve Qualified1, gp_Pnt2d ThePoint, double Tolang)
    pub fn curve_pnt(qualified1: &QualifiedCurve, the_point: &Pnt2d, tolang: f64) -> Result<Lin2d2Tan> {
        let mut s = Lin2d2Tan::empty(2);

        let c1 = qualified1.qualified();
        let type1 = c1.get_type();
        // Closed forms do for lines, circles and points.
        s.nbr_sol = 0;
        if type1 == CurveType::Circle {
            let ccc1 = c1.circle()?;
            let c1_2 = ccc1;
            let qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
            let lin = ana::Lin2d2Tan::circ_pnt(&qc1, the_point, tolang)?;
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
                        let (out1, out2, out3) = lin.tangency2(i)?;
                        s.par2sol.set(i, out1)?;
                        s.pararg2.set(i, out2)?;
                        s.pnttg2sol.set(i, out3)?;
                    }
                    {
                        let (out1, out2) = lin.which_qualifier(i)?;
                        s.qualifier1.set(i, out1)?;
                        s.qualifier2.set(i, out2)?;
                    }
                }
            }
        } else {
            let qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
            let a_first_par = c1.first_parameter();
            let a_last_par = c1.last_parameter();
            let a_nb_samples = curve_tool::nb_samples(c1);
            let a_step = (a_last_par - a_first_par) / a_nb_samples as f64;
            let mut param1 = a_first_par;
            let mut i: i32;
            i = 0;
            while i <= a_nb_samples && s.nbr_sol < 2 {
                occt_parallel::tick();
                let lin = Lin2d2TanIter::curve_pnt(&qc1, the_point, param1, tolang)?;
                if lin.is_done() {
                    if s.add(s.nbr_sol + 1, &lin, tolang, c1, &Geom2dAdaptorCurve::default())? {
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

    /// Geom2dGcc_Lin2d2Tan::Geom2dGcc_Lin2d2Tan(Geom2dGcc_QualifiedCurve Qualified1, Geom2dGcc_QualifiedCurve Qualified2, double Tolang, double Param1, double Param2)
    pub fn curve_curve_from(
        qualified1: &QualifiedCurve,
        qualified2: &QualifiedCurve,
        tolang: f64,
        param1: f64,
        param2: f64,
    ) -> Result<Lin2d2Tan> {
        let mut s = Lin2d2Tan::empty(4);

        let c1 = qualified1.qualified();
        let c2 = qualified2.qualified();
        let type1 = c1.get_type();
        let type2 = c2.get_type();
        // Closed forms do for lines, circles and points.
        s.nbr_sol = 0;
        if type1 == CurveType::Circle && type2 == CurveType::Circle {
            let ccc1 = c1.circle()?;
            let c1_2 = ccc1;
            let ccc2 = c2.circle()?;
            let c2_2 = ccc2;
            let qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
            let qc2 = QualifiedCirc::new(c2_2, qualified2.qualifier());
            let lin = ana::Lin2d2Tan::circ_circ(&qc1, &qc2, tolang)?;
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
                        let (out1, out2, out3) = lin.tangency2(i)?;
                        s.par2sol.set(i, out1)?;
                        s.pararg2.set(i, out2)?;
                        s.pnttg2sol.set(i, out3)?;
                    }
                    {
                        let (out1, out2) = lin.which_qualifier(i)?;
                        s.qualifier1.set(i, out1)?;
                        s.qualifier2.set(i, out2)?;
                    }
                }
            }
        } else {
            let qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
            let qc2 = QualifiedCurve::new(c2, qualified2.qualifier());
            let lin = Lin2d2TanIter::curve_curve(&qc1, &qc2, param1, param2, tolang)?;
            s.well_done = lin.is_done();
            if s.well_done {
                s.nbr_sol = 1;
                s.linsol.set(1, lin.this_solution()?)?;
                {
                    let (out1, out2, out3) = lin.tangency1()?;
                    s.par1sol.set(1, out1)?;
                    s.pararg1.set(1, out2)?;
                    s.pnttg1sol.set(1, out3)?;
                }
                {
                    let (out1, out2, out3) = lin.tangency2()?;
                    s.par2sol.set(1, out1)?;
                    s.pararg2.set(1, out2)?;
                    s.pnttg2sol.set(1, out3)?;
                }
                {
                    let (out1, out2) = lin.which_qualifier()?;
                    s.qualifier1.set(1, out1)?;
                    s.qualifier2.set(1, out2)?;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Lin2d2Tan::Geom2dGcc_Lin2d2Tan(Geom2dGcc_QualifiedCurve Qualified1, gp_Pnt2d ThePoint, double Tolang, double Param1)
    pub fn curve_pnt_from(
        qualified1: &QualifiedCurve,
        the_point: &Pnt2d,
        tolang: f64,
        param1: f64,
    ) -> Result<Lin2d2Tan> {
        let mut s = Lin2d2Tan::empty(2);

        let c1 = qualified1.qualified();
        let type1 = c1.get_type();
        // Closed forms do for lines, circles and points.
        s.nbr_sol = 0;
        if type1 == CurveType::Circle {
            let ccc1 = c1.circle()?;
            let c1_2 = ccc1;
            let qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
            let lin = ana::Lin2d2Tan::circ_pnt(&qc1, the_point, tolang)?;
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
                        let (out1, out2, out3) = lin.tangency2(i)?;
                        s.par2sol.set(i, out1)?;
                        s.pararg2.set(i, out2)?;
                        s.pnttg2sol.set(i, out3)?;
                    }
                    {
                        let (out1, out2) = lin.which_qualifier(i)?;
                        s.qualifier1.set(i, out1)?;
                        s.qualifier2.set(i, out2)?;
                    }
                }
            }
        } else {
            let qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
            let lin = Lin2d2TanIter::curve_pnt(&qc1, the_point, param1, tolang)?;
            s.well_done = lin.is_done();
            if s.well_done {
                s.nbr_sol = 1;
                s.linsol.set(1, lin.this_solution()?)?;
                {
                    let (out1, out2, out3) = lin.tangency1()?;
                    s.par1sol.set(1, out1)?;
                    s.pararg1.set(1, out2)?;
                    s.pnttg1sol.set(1, out3)?;
                }
                {
                    let (out1, out2, out3) = lin.tangency2()?;
                    s.par2sol.set(1, out1)?;
                    s.pararg2.set(1, out2)?;
                    s.pnttg2sol.set(1, out3)?;
                }
                {
                    let (out1, out2) = lin.which_qualifier()?;
                    s.qualifier1.set(1, out1)?;
                    s.qualifier2.set(1, out2)?;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Lin2d2Tan::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Lin2d2Tan::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// Geom2dGcc_Lin2d2Tan::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Lin2d> {
        if index > self.nbr_sol || index <= 0 {
            return Err(Error::OutOfRange);
        }
        Ok(self.linsol.at(index)?)
    }

    /// Geom2dGcc_Lin2d2Tan::WhichQualifier(int Index, GccEnt_Position Qualif1, GccEnt_Position Qualif2)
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

    /// Geom2dGcc_Lin2d2Tan::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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

    /// Geom2dGcc_Lin2d2Tan::Tangency2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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

    /// Geom2dGcc_Lin2d2Tan::Add(int theIndex, Geom2dGcc_Lin2d2TanIter theLin, double theTol, Geom2dAdaptor_Curve theC1, Geom2dAdaptor_Curve theC2)
    pub fn add(
        &mut self,
        the_index: i32,
        the_lin: &Lin2d2TanIter,
        the_tol: f64,
        the_c1: &Geom2dAdaptorCurve,
        the_c2: &Geom2dAdaptorCurve,
    ) -> Result<bool> {
        let mut i: i32;
        let a_par1sol: f64;
        let a_par2sol: f64;
        let a_par1arg: f64;
        let a_par2arg: f64;
        let a_pnt1_sol: Pnt2d;
        let a_pnt2_sol: Pnt2d;
        let a_lin = the_lin.this_solution()?;
        (a_par1sol, a_par1arg, a_pnt1_sol) = the_lin.tangency1()?;
        (a_par2sol, a_par2arg, a_pnt2_sol) = the_lin.tangency2()?;
        i = 1;
        while i < the_index {
            occt_parallel::tick();
            if (a_par1arg - self.pararg1.at(i)?).abs() <= the_tol && (a_par2arg - self.pararg2.at(i)?).abs() <= the_tol
            {
                return Ok(false);
            }
            i += 1;
        }
        let a_lin_dir = *a_lin.direction();
        let mut a_v_tan: Vec2d;
        (_, a_v_tan) = curve_tool::d1(the_c1, a_par1arg)?;
        if a_lin_dir.crossed(&dir2d_vec(a_v_tan)).abs() > the_tol {
            return Ok(false);
        }
        if !!the_c2.is_initialized() {
            (_, a_v_tan) = curve_tool::d1(the_c2, a_par2arg)?;
            if a_lin_dir.crossed(&dir2d_vec(a_v_tan)).abs() > the_tol {
                return Ok(false);
            }
        }
        self.linsol.set(the_index, a_lin)?;
        self.par1sol.set(the_index, a_par1sol)?;
        self.pararg1.set(the_index, a_par1arg)?;
        self.pnttg1sol.set(the_index, a_pnt1_sol)?;
        self.par2sol.set(the_index, a_par2sol)?;
        self.pararg2.set(the_index, a_par2arg)?;
        self.pnttg2sol.set(the_index, a_pnt2_sol)?;
        {
            let (out1, out2) = the_lin.which_qualifier()?;
            self.qualifier1.set(the_index, out1)?;
            self.qualifier2.set(the_index, out2)?;
        }
        Ok(true)
    }
}
