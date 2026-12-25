// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Circ2dTanOnRad.

use super::curve_tool::QualifiedCurve;
use super::Circ2dTanOnRadGeo;
use crate::ana;
use crate::ent::{Position, QualifiedCirc, QualifiedLin};
use crate::error::{Error, Result};
use crate::util::Arr1;
use occt_geom::{CurveType, Geom2dAdaptorCurve};
use occt_gp::{Circ2d, Pnt2d};

#[derive(Clone, Debug)]
pub struct Circ2dTanOnRad {
    well_done: bool,
    nbr_sol: i32,
    cirsol: Arr1<Circ2d>,
    qualifier1: Arr1<Position>,
    the_same1: Arr1<i32>,
    pnttg1sol: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    pararg1: Arr1<f64>,
    pntcen3: Arr1<Pnt2d>,
    parcen3: Arr1<f64>,
}

impl Circ2dTanOnRad {
    fn empty(n: i32) -> Circ2dTanOnRad {
        Circ2dTanOnRad {
            well_done: false,
            nbr_sol: 0,
            cirsol: Arr1::new(n),
            qualifier1: Arr1::new(n),
            the_same1: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            par1sol: Arr1::new(n),
            pararg1: Arr1::new(n),
            pntcen3: Arr1::new(n),
            parcen3: Arr1::new(n),
        }
    }

    /// Geom2dGcc_Circ2dTanOnRad::Geom2dGcc_Circ2dTanOnRad(Geom2dGcc_QualifiedCurve Qualified1, Geom2dAdaptor_Curve OnCurve, double Radius, double Tolerance)
    pub fn curve_curve(
        qualified1: &QualifiedCurve,
        on_curve: &Geom2dAdaptorCurve,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2dTanOnRad> {
        let mut s = Circ2dTanOnRad::empty(8);

        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            let c1 = qualified1.qualified();
            let mut type1 = c1.get_type();
            let mut type2 = on_curve.get_type();
            // Appel a GccAna
            s.nbr_sol = 0;
            if (type1 == CurveType::Line || type1 == CurveType::Circle)
                && (type2 == CurveType::Line || type2 == CurveType::Circle)
            {
                if type1 == CurveType::Circle {
                    let mut ccc1 = c1.circle()?;
                    let mut c1_2 = ccc1;
                    let mut qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
                    if type2 == CurveType::Circle {
                        let mut c_con = on_curve.circle()?;
                        let mut con = c_con;
                        let mut circ = ana::Circ2dTanOnRad::circ_circ(&qc1, &con, radius, tolerance)?;
                        s.well_done = circ.is_done();
                        s.nbr_sol = circ.nb_solutions()?;
                        s.results_ana(&circ)?;
                    } else {
                        let mut l_lon = on_curve.line()?;
                        let mut lon = l_lon;
                        let mut circ = ana::Circ2dTanOnRad::circ_lin(&qc1, &lon, radius, tolerance)?;
                        s.well_done = circ.is_done();
                        s.nbr_sol = circ.nb_solutions()?;
                        s.results_ana(&circ)?;
                    }
                } else {
                    let mut ll1 = c1.line()?;
                    let mut l1 = ll1;
                    let mut ql1 = QualifiedLin::new(l1, qualified1.qualifier());
                    if type2 == CurveType::Circle {
                        let mut c_con = on_curve.circle()?;
                        let mut con = c_con;
                        let mut circ = ana::Circ2dTanOnRad::lin_circ(&ql1, &con, radius, tolerance)?;
                        s.well_done = circ.is_done();
                        s.nbr_sol = circ.nb_solutions()?;
                        s.results_ana(&circ)?;
                    } else {
                        let mut l_lon = on_curve.line()?;
                        let mut lon = l_lon;
                        let mut circ = ana::Circ2dTanOnRad::lin_lin(&ql1, &lon, radius, tolerance)?;
                        s.well_done = circ.is_done();
                        s.nbr_sol = circ.nb_solutions()?;
                        s.results_ana(&circ)?;
                    }
                }
            } else {
                // Appel a GccGeo
                if type1 == CurveType::Circle {
                    let mut ccc1 = c1.circle()?;
                    let mut c1_2 = ccc1;
                    let mut qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
                    let mut circ_geo = Circ2dTanOnRadGeo::circ_curve(&qc1, on_curve, radius, tolerance)?;
                    s.well_done = circ_geo.is_done();
                    s.nbr_sol = circ_geo.nb_solutions()?;
                    s.results_geo(&circ_geo)?;
                } else if type1 == CurveType::Line {
                    let mut ll1 = c1.line()?;
                    let mut l1 = ll1;
                    let mut ql1 = QualifiedLin::new(l1, qualified1.qualifier());
                    let mut circ_geo = Circ2dTanOnRadGeo::lin_curve(&ql1, on_curve, radius, tolerance)?;
                    s.well_done = circ_geo.is_done();
                    s.nbr_sol = circ_geo.nb_solutions()?;
                    s.results_geo(&circ_geo)?;
                } else {
                    let mut qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
                    let mut circ_geo = Circ2dTanOnRadGeo::curve_curve(&qc1, on_curve, radius, tolerance)?;
                    s.well_done = circ_geo.is_done();
                    s.nbr_sol = circ_geo.nb_solutions()?;
                    s.results_geo(&circ_geo)?;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2dTanOnRad::Geom2dGcc_Circ2dTanOnRad(occ::handle<Geom2d_Point> Point1, Geom2dAdaptor_Curve OnCurve, double Radius, double Tolerance)
    pub fn pnt_curve(
        point1: &Pnt2d,
        on_curve: &Geom2dAdaptorCurve,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2dTanOnRad> {
        let mut s = Circ2dTanOnRad::empty(8);

        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            let mut point1_2 = *point1;
            let mut type2 = on_curve.get_type();
            // Appel a GccAna
            s.nbr_sol = 0;
            if type2 == CurveType::Line || type2 == CurveType::Circle {
                if type2 == CurveType::Circle {
                    let mut c_con = on_curve.circle()?;
                    let mut con = c_con;
                    let mut circ = ana::Circ2dTanOnRad::pnt_circ(&point1_2, &con, radius, tolerance)?;
                    s.well_done = circ.is_done();
                    s.nbr_sol = circ.nb_solutions()?;
                    s.results_ana(&circ)?;
                } else {
                    let mut l_lon = on_curve.line()?;
                    let mut lon = l_lon;
                    let mut circ = ana::Circ2dTanOnRad::pnt_lin(&point1_2, &lon, radius, tolerance)?;
                    s.well_done = circ.is_done();
                    s.nbr_sol = circ.nb_solutions()?;
                    s.results_ana(&circ)?;
                }
            } else {
                // Appel a GccGeo
                let mut circ_geo = Circ2dTanOnRadGeo::pnt_curve(&point1_2, on_curve, radius, tolerance)?;
                s.well_done = circ_geo.is_done();
                s.nbr_sol = circ_geo.nb_solutions()?;
                s.results_geo(&circ_geo)?;
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2dTanOnRad::Results(GccAna_Circ2dTanOnRad Circ)
    pub fn results_ana(&mut self, circ: &ana::Circ2dTanOnRad) -> Result<()> {
        for j in 1..=self.nbr_sol {
            self.cirsol.set(j, circ.this_solution(j)?)?;
            if circ.is_the_same1(j)? {
                self.the_same1.set(j, 1)?;
            } else {
                self.the_same1.set(j, 0)?;
            }
            {
                let (out1, out2, out3) = circ.tangency1(j)?;
                self.par1sol.set(j, out1)?;
                self.pararg1.set(j, out2)?;
                self.pnttg1sol.set(j, out3)?;
            }
            {
                let (out1, out2) = circ.center_on3(j)?;
                self.parcen3.set(j, out1)?;
                self.pntcen3.set(j, out2)?;
            }
            {
                let out1 = circ.which_qualifier(j)?;
                self.qualifier1.set(j, out1)?;
            }
        }
        Ok(())
    }

    /// Geom2dGcc_Circ2dTanOnRad::Results(Geom2dGcc_Circ2dTanOnRadGeo Circ)
    pub fn results_geo(&mut self, circ: &Circ2dTanOnRadGeo) -> Result<()> {
        for j in 1..=self.nbr_sol {
            self.cirsol.set(j, circ.this_solution(j)?)?;
            if circ.is_the_same1(j)? {
                self.the_same1.set(j, 1)?;
            } else {
                self.the_same1.set(j, 0)?;
            }
            {
                let (out1, out2, out3) = circ.tangency1(j)?;
                self.par1sol.set(j, out1)?;
                self.pararg1.set(j, out2)?;
                self.pnttg1sol.set(j, out3)?;
            }
            {
                let (out1, out2) = circ.center_on3(j)?;
                self.parcen3.set(j, out1)?;
                self.pntcen3.set(j, out2)?;
            }
            {
                let out1 = circ.which_qualifier(j)?;
                self.qualifier1.set(j, out1)?;
            }
        }
        Ok(())
    }

    /// Geom2dGcc_Circ2dTanOnRad::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Circ2dTanOnRad::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// Geom2dGcc_Circ2dTanOnRad::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        Ok(self.cirsol.at(index)?)
    }

    /// Geom2dGcc_Circ2dTanOnRad::WhichQualifier(int Index, GccEnt_Position Qualif1)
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

    /// Geom2dGcc_Circ2dTanOnRad::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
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

    /// Geom2dGcc_Circ2dTanOnRad::CenterOn3(int Index, double ParArg, gp_Pnt2d PntSol)
    pub fn center_on3(&self, index: i32) -> Result<(f64, Pnt2d)> {
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            par_arg = self.parcen3.at(index)?;
            pnt_sol = self.pntcen3.at(index)?;
        }
        Ok((par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2dTanOnRad::IsTheSame1(int Index)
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
