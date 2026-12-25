// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Circ2d2TanRad.

use super::curve_tool::QualifiedCurve;
use super::Circ2d2TanRadGeo;
use crate::ana;
use crate::ent::{Position, QualifiedCirc, QualifiedLin};
use crate::error::{Error, Result};
use crate::util::Arr1;
use occt_geom::CurveType;
use occt_gp::{Circ2d, Pnt2d};

/// The most solutions OCCT looks for.
const NB_SOL_MAX: i32 = 16;

#[derive(Clone, Debug)]
pub struct Circ2d2TanRad {
    well_done: bool,
    cirsol: Arr1<Circ2d>,
    nbr_sol: i32,
    qualifier1: Arr1<Position>,
    qualifier2: Arr1<Position>,
    the_same1: Arr1<i32>,
    the_same2: Arr1<i32>,
    pnttg1sol: Arr1<Pnt2d>,
    pnttg2sol: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    par2sol: Arr1<f64>,
    pararg1: Arr1<f64>,
    pararg2: Arr1<f64>,
    invert: bool,
}

impl Circ2d2TanRad {
    fn empty(n: i32) -> Circ2d2TanRad {
        Circ2d2TanRad {
            well_done: false,
            cirsol: Arr1::new(n),
            nbr_sol: 0,
            qualifier1: Arr1::new(n),
            qualifier2: Arr1::new(n),
            the_same1: Arr1::new(n),
            the_same2: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            pnttg2sol: Arr1::new(n),
            par1sol: Arr1::new(n),
            par2sol: Arr1::new(n),
            pararg1: Arr1::new(n),
            pararg2: Arr1::new(n),
            invert: false,
        }
    }

    /// Geom2dGcc_Circ2d2TanRad::Geom2dGcc_Circ2d2TanRad(Geom2dGcc_QualifiedCurve Qualified1, Geom2dGcc_QualifiedCurve Qualified2, double Radius, double Tolerance)
    pub fn curve_curve(
        qualified1: &QualifiedCurve,
        qualified2: &QualifiedCurve,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanRad> {
        let mut s = Circ2d2TanRad::empty(NB_SOL_MAX);

        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            let c1 = qualified1.qualified();
            let c2 = qualified2.qualified();
            let mut type1 = c1.get_type();
            let mut type2 = c2.get_type();
            // Appel a GccAna
            s.invert = false;
            s.nbr_sol = 0;
            if (type1 == CurveType::Line || type1 == CurveType::Circle)
                && (type2 == CurveType::Line || type2 == CurveType::Circle)
            {
                if type1 == CurveType::Circle {
                    let mut ccc1 = c1.circle()?;
                    let mut c1_2 = ccc1;
                    let mut qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
                    if type2 == CurveType::Circle {
                        let mut ccc2 = c2.circle()?;
                        let mut c2_2 = ccc2;
                        let mut circ_ana = ana::Circ2d2TanRad::circ_circ(
                            &qc1,
                            &QualifiedCirc::new(c2_2, qualified2.qualifier()),
                            radius,
                            tolerance,
                        )?;
                        s.well_done = circ_ana.is_done();
                        s.nbr_sol = circ_ana.nb_solutions()?;
                        for i in 1..=s.nbr_sol {
                            {
                                let (out1, out2) = circ_ana.which_qualifier(i)?;
                                s.qualifier1.set(i, out1)?;
                                s.qualifier2.set(i, out2)?;
                            }
                        }
                        s.results_ana(&circ_ana)?;
                    } else {
                        let mut ll2 = c2.line()?;
                        let mut l2 = ll2;
                        if !qualified2.is_enclosing() {
                            let mut circ_ana = ana::Circ2d2TanRad::circ_lin(
                                &qc1,
                                &QualifiedLin::new(l2, qualified2.qualifier()),
                                radius,
                                tolerance,
                            )?;
                            s.well_done = circ_ana.is_done();
                            s.nbr_sol = circ_ana.nb_solutions()?;
                            for i in 1..=s.nbr_sol {
                                {
                                    let (out1, out2) = circ_ana.which_qualifier(i)?;
                                    s.qualifier1.set(i, out1)?;
                                    s.qualifier2.set(i, out2)?;
                                }
                            }
                            s.results_ana(&circ_ana)?;
                        } else {
                            s.well_done = false;
                            return Err(Error::BadQualifier);
                        }
                    }
                } else {
                    let mut ll1 = c1.line()?;
                    let mut l1 = ll1;
                    if qualified1.is_enclosing() {
                        s.well_done = false;
                        return Err(Error::BadQualifier);
                    } else {
                        let mut ql1 = QualifiedLin::new(l1, qualified1.qualifier());
                        if type2 == CurveType::Circle {
                            let mut ccc2 = c2.circle()?;
                            let mut c2_2 = ccc2;
                            s.invert = true;
                            let mut circ_ana = ana::Circ2d2TanRad::circ_lin(
                                &QualifiedCirc::new(c2_2, qualified2.qualifier()),
                                &ql1,
                                radius,
                                tolerance,
                            )?;
                            s.well_done = circ_ana.is_done();
                            s.nbr_sol = circ_ana.nb_solutions()?;
                            for i in 1..=s.nbr_sol {
                                {
                                    let (out1, out2) = circ_ana.which_qualifier(i)?;
                                    s.qualifier1.set(i, out1)?;
                                    s.qualifier2.set(i, out2)?;
                                }
                            }
                            s.results_ana(&circ_ana)?;
                        } else {
                            let mut ll2 = c2.line()?;
                            let mut l2 = ll2;
                            if !qualified2.is_enclosing() {
                                let mut circ_ana = ana::Circ2d2TanRad::lin_lin(
                                    &ql1,
                                    &QualifiedLin::new(l2, qualified2.qualifier()),
                                    radius,
                                    tolerance,
                                )?;
                                s.well_done = circ_ana.is_done();
                                s.nbr_sol = circ_ana.nb_solutions()?;
                                for i in 1..=s.nbr_sol {
                                    {
                                        let (out1, out2) = circ_ana.which_qualifier(i)?;
                                        s.qualifier1.set(i, out1)?;
                                        s.qualifier2.set(i, out2)?;
                                    }
                                }
                                s.results_ana(&circ_ana)?;
                            } else {
                                s.well_done = false;
                                return Err(Error::BadQualifier);
                            }
                        }
                    }
                }
            } else {
                // Appel a GccGeo
                if type1 == CurveType::Line {
                    let mut ll1 = c1.line()?;
                    let mut l1 = ll1;
                    if qualified1.is_enclosing() {
                        s.well_done = false;
                        return Err(Error::BadQualifier);
                    } else {
                        let mut ql1 = QualifiedLin::new(l1, qualified1.qualifier());
                        let mut qc2 = QualifiedCurve::new(c2, qualified2.qualifier());
                        let mut circ_geo = Circ2d2TanRadGeo::lin_curve(&ql1, &qc2, radius, tolerance)?;
                        s.well_done = circ_geo.is_done();
                        s.nbr_sol = circ_geo.nb_solutions()?;
                        for i in 1..=s.nbr_sol {
                            {
                                let (out1, out2) = circ_geo.which_qualifier(i)?;
                                s.qualifier1.set(i, out1)?;
                                s.qualifier2.set(i, out2)?;
                            }
                        }
                        s.results_geo(&circ_geo)?;
                    }
                } else if type1 == CurveType::Circle {
                    let mut ccc1 = c1.circle()?;
                    let mut c1_2 = ccc1;
                    let mut qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
                    let mut qc2 = QualifiedCurve::new(c2, qualified2.qualifier());
                    let mut circ_geo = Circ2d2TanRadGeo::circ_curve(&qc1, &qc2, radius, tolerance)?;
                    s.well_done = circ_geo.is_done();
                    s.nbr_sol = circ_geo.nb_solutions()?;
                    for i in 1..=s.nbr_sol {
                        {
                            let (out1, out2) = circ_geo.which_qualifier(i)?;
                            s.qualifier1.set(i, out1)?;
                            s.qualifier2.set(i, out2)?;
                        }
                    }
                    s.results_geo(&circ_geo)?;
                } else if type2 == CurveType::Line {
                    s.invert = true;
                    let mut ll2 = c2.line()?;
                    let mut l2 = ll2;
                    if qualified2.is_enclosing() {
                        s.well_done = false;
                        return Err(Error::BadQualifier);
                    } else {
                        let mut ql2 = QualifiedLin::new(l2, qualified2.qualifier());
                        let mut qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
                        let mut circ_geo = Circ2d2TanRadGeo::lin_curve(&ql2, &qc1, radius, tolerance)?;
                        s.well_done = circ_geo.is_done();
                        s.nbr_sol = circ_geo.nb_solutions()?;
                        for i in 1..=s.nbr_sol {
                            {
                                let (out1, out2) = circ_geo.which_qualifier(i)?;
                                s.qualifier1.set(i, out1)?;
                                s.qualifier2.set(i, out2)?;
                            }
                        }
                        s.results_geo(&circ_geo)?;
                    }
                } else if type2 == CurveType::Circle {
                    s.invert = true;
                    let mut ccc2 = c2.circle()?;
                    let mut c2_2 = ccc2;
                    let mut qc2 = QualifiedCirc::new(c2_2, qualified2.qualifier());
                    let mut qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
                    let mut circ_geo = Circ2d2TanRadGeo::circ_curve(&qc2, &qc1, radius, tolerance)?;
                    s.well_done = circ_geo.is_done();
                    s.nbr_sol = circ_geo.nb_solutions()?;
                    for i in 1..=s.nbr_sol {
                        {
                            let (out1, out2) = circ_geo.which_qualifier(i)?;
                            s.qualifier1.set(i, out1)?;
                            s.qualifier2.set(i, out2)?;
                        }
                    }
                    s.results_geo(&circ_geo)?;
                } else {
                    let mut qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
                    let mut qc2 = QualifiedCurve::new(c2, qualified2.qualifier());
                    let mut circ_geo = Circ2d2TanRadGeo::curve_curve(&qc1, &qc2, radius, tolerance)?;
                    s.well_done = circ_geo.is_done();
                    s.nbr_sol = circ_geo.nb_solutions()?;
                    for i in 1..=s.nbr_sol {
                        {
                            let (out1, out2) = circ_geo.which_qualifier(i)?;
                            s.qualifier1.set(i, out1)?;
                            s.qualifier2.set(i, out2)?;
                        }
                    }
                    s.results_geo(&circ_geo)?;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanRad::Geom2dGcc_Circ2d2TanRad(Geom2dGcc_QualifiedCurve Qualified1, occ::handle<Geom2d_Point> Point, double Radius, double Tolerance)
    pub fn curve_pnt(qualified1: &QualifiedCurve, point: &Pnt2d, radius: f64, tolerance: f64) -> Result<Circ2d2TanRad> {
        let mut s = Circ2d2TanRad::empty(NB_SOL_MAX);

        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            let c1 = qualified1.qualified();
            let mut type1 = c1.get_type();
            // Appel a GccAna
            s.invert = false;
            s.nbr_sol = 0;
            if type1 == CurveType::Line || type1 == CurveType::Circle {
                if type1 == CurveType::Circle {
                    let mut ccc1 = c1.circle()?;
                    let mut c1_2 = ccc1;
                    let mut qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
                    let mut circ_ana = ana::Circ2d2TanRad::circ_pnt(&qc1, point, radius, tolerance)?;
                    s.well_done = circ_ana.is_done();
                    s.nbr_sol = circ_ana.nb_solutions()?;
                    for i in 1..=s.nbr_sol {
                        {
                            let (out1, out2) = circ_ana.which_qualifier(i)?;
                            s.qualifier1.set(i, out1)?;
                            s.qualifier2.set(i, out2)?;
                        }
                    }
                    s.results_ana(&circ_ana)?;
                } else {
                    let mut lll1 = c1.line()?;
                    let mut l1 = lll1;
                    let mut ql1 = QualifiedLin::new(l1, qualified1.qualifier());
                    let mut circ_ana = ana::Circ2d2TanRad::lin_pnt(&ql1, point, radius, tolerance)?;
                    s.well_done = circ_ana.is_done();
                    s.nbr_sol = circ_ana.nb_solutions()?;
                    for i in 1..=s.nbr_sol {
                        {
                            let (out1, out2) = circ_ana.which_qualifier(i)?;
                            s.qualifier1.set(i, out1)?;
                            s.qualifier2.set(i, out2)?;
                        }
                    }
                    s.results_ana(&circ_ana)?;
                }
            } else {
                // Appel a GccGeo
                let mut qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
                let mut circ_geo = Circ2d2TanRadGeo::curve_pnt(&qc1, point, radius, tolerance)?;
                s.well_done = circ_geo.is_done();
                s.nbr_sol = circ_geo.nb_solutions()?;
                for i in 1..=s.nbr_sol {
                    {
                        let (out1, out2) = circ_geo.which_qualifier(i)?;
                        s.qualifier1.set(i, out1)?;
                        s.qualifier2.set(i, out2)?;
                    }
                }
                s.results_geo(&circ_geo)?;
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanRad::Geom2dGcc_Circ2d2TanRad(occ::handle<Geom2d_Point> Point1, occ::handle<Geom2d_Point> Point2, double Radius, double Tolerance)
    pub fn pnt_pnt(point1: &Pnt2d, point2: &Pnt2d, radius: f64, tolerance: f64) -> Result<Circ2d2TanRad> {
        let mut s = Circ2d2TanRad::empty(2);

        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            // Appel a GccAna
            s.invert = false;
            s.nbr_sol = 0;
            let mut circ_ana = ana::Circ2d2TanRad::pnt_pnt(point1, point2, radius, tolerance)?;
            s.well_done = circ_ana.is_done();
            s.nbr_sol = circ_ana.nb_solutions()?;
            for i in 1..=s.nbr_sol {
                {
                    let (out1, out2) = circ_ana.which_qualifier(i)?;
                    s.qualifier1.set(i, out1)?;
                    s.qualifier2.set(i, out2)?;
                }
            }
            s.results_ana(&circ_ana)?;
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanRad::Results(GccAna_Circ2d2TanRad Circ)
    pub fn results_ana(&mut self, circ: &ana::Circ2d2TanRad) -> Result<()> {
        for j in 1..=self.nbr_sol {
            self.cirsol.set(j, circ.this_solution(j)?)?;
            if circ.is_the_same1(j)? {
                self.the_same1.set(j, 1)?;
            } else {
                self.the_same1.set(j, 0)?;
            }
            if circ.is_the_same2(j)? {
                self.the_same2.set(j, 1)?;
            } else {
                self.the_same2.set(j, 0)?;
            }
            {
                let (out1, out2, out3) = circ.tangency1(j)?;
                self.par1sol.set(j, out1)?;
                self.pararg1.set(j, out2)?;
                self.pnttg1sol.set(j, out3)?;
            }
            {
                let (out1, out2, out3) = circ.tangency2(j)?;
                self.par2sol.set(j, out1)?;
                self.pararg2.set(j, out2)?;
                self.pnttg2sol.set(j, out3)?;
            }
        }
        Ok(())
    }

    /// Geom2dGcc_Circ2d2TanRad::Results(Geom2dGcc_Circ2d2TanRadGeo Circ)
    pub fn results_geo(&mut self, circ: &Circ2d2TanRadGeo) -> Result<()> {
        for j in 1..=self.nbr_sol {
            self.cirsol.set(j, circ.this_solution(j)?)?;
            if circ.is_the_same1(j)? {
                self.the_same1.set(j, 1)?;
            } else {
                self.the_same1.set(j, 0)?;
            }
            if circ.is_the_same2(j)? {
                self.the_same2.set(j, 1)?;
            } else {
                self.the_same2.set(j, 0)?;
            }
            {
                let (out1, out2, out3) = circ.tangency1(j)?;
                self.par1sol.set(j, out1)?;
                self.pararg1.set(j, out2)?;
                self.pnttg1sol.set(j, out3)?;
            }
            {
                let (out1, out2, out3) = circ.tangency2(j)?;
                self.par2sol.set(j, out1)?;
                self.pararg2.set(j, out2)?;
                self.pnttg2sol.set(j, out3)?;
            }
        }
        Ok(())
    }

    /// Geom2dGcc_Circ2d2TanRad::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Circ2d2TanRad::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// Geom2dGcc_Circ2d2TanRad::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        Ok(self.cirsol.at(index)?)
    }

    /// Geom2dGcc_Circ2d2TanRad::WhichQualifier(int Index, GccEnt_Position Qualif1, GccEnt_Position Qualif2)
    pub fn which_qualifier(&self, index: i32) -> Result<(Position, Position)> {
        let qualif1: Position;
        let qualif2: Position;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            if self.invert {
                qualif1 = self.qualifier2.at(index)?;
                qualif2 = self.qualifier1.at(index)?;
            } else {
                qualif1 = self.qualifier1.at(index)?;
                qualif2 = self.qualifier2.at(index)?;
            }
        }
        Ok((qualif1, qualif2))
    }

    /// Geom2dGcc_Circ2d2TanRad::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency1(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            if self.invert {
                if self.the_same2.at(index)? == 0 {
                    par_sol = self.par2sol.at(index)?;
                    par_arg = self.pararg2.at(index)?;
                    pnt_sol = self.pnttg2sol.at(index)?;
                } else {
                    return Err(Error::NotDone);
                }
            } else {
                if self.the_same1.at(index)? == 0 {
                    par_sol = self.par1sol.at(index)?;
                    par_arg = self.pararg1.at(index)?;
                    pnt_sol = self.pnttg1sol.at(index)?;
                } else {
                    return Err(Error::NotDone);
                }
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2d2TanRad::Tangency2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency2(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            if !self.invert {
                if self.the_same2.at(index)? == 0 {
                    par_sol = self.par2sol.at(index)?;
                    par_arg = self.pararg2.at(index)?;
                    pnt_sol = self.pnttg2sol.at(index)?;
                } else {
                    return Err(Error::NotDone);
                }
            } else {
                if self.the_same1.at(index)? == 0 {
                    par_sol = self.par1sol.at(index)?;
                    par_arg = self.pararg1.at(index)?;
                    pnt_sol = self.pnttg1sol.at(index)?;
                } else {
                    return Err(Error::NotDone);
                }
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2d2TanRad::IsTheSame1(int Index)
    pub fn is_the_same1(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.invert {
            return Ok(self.the_same2.at(index)? != 0);
        } else {
            return Ok(self.the_same1.at(index)? != 0);
        }
    }

    /// Geom2dGcc_Circ2d2TanRad::IsTheSame2(int Index)
    pub fn is_the_same2(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if !self.invert {
            return Ok(self.the_same2.at(index)? != 0);
        } else {
            return Ok(self.the_same1.at(index)? != 0);
        }
    }
}
