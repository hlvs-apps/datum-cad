// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Circ2dTanCenGeo.

use super::curve_tool;
use super::curve_tool::QualifiedCurve;
use crate::ent::Position;
use crate::error::{Error, Result};
use crate::util::{circ2d, Arr1, RESOLUTION};
use occt_gp::{Ax2d, Circ2d, Dir2d, Pnt2d, Vec2d};

#[derive(Clone, Debug)]
pub struct Circ2dTanCenGeo {
    well_done: bool,
    nbr_sol: i32,
    cirsol: Arr1<Circ2d>,
    qualifier1: Arr1<Position>,
    pnttg1sol: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    pararg1: Arr1<f64>,
}

impl Circ2dTanCenGeo {
    fn empty(n: i32) -> Circ2dTanCenGeo {
        Circ2dTanCenGeo {
            well_done: false,
            nbr_sol: 0,
            cirsol: Arr1::new(n),
            qualifier1: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            par1sol: Arr1::new(n),
            pararg1: Arr1::new(n),
        }
    }

    /// Geom2dGcc_Circ2dTanCenGeo::Geom2dGcc_Circ2dTanCenGeo(Geom2dGcc_QCurve Qualified1, gp_Pnt2d Pcenter, double Tolerance)
    pub fn curve_pnt(qualified1: &QualifiedCurve, pcenter: &Pnt2d, tolerance: f64) -> Result<Circ2dTanCenGeo> {
        let mut s = Circ2dTanCenGeo::empty(2);
        s.well_done = false;
        s.nbr_sol = 0;

        let mut tol = tolerance.abs();
        let mut p_tan: Arr1<Pnt2d> = Arr1::new(2);
        let index: Arr1<i32> = Arr1::new(2);
        let mut the_dist2: Arr1<f64> = Arr1::new(2);
        let mut the_param: Arr1<f64> = Arr1::new(2);
        the_dist2.set(1, f64::MAX)?;
        the_dist2.set(2, 0.0)?;
        let mut i = 1;
        let nbsol: i32;
        let dirx = Dir2d::DX;
        let mut the_par: f64;
        let curve = qualified1.qualified();
        let distmin = curve_tool::ext_pc2d(pcenter, curve, curve.first_parameter(), curve.last_parameter(), tol)?;
        if !distmin.is_done() {
            return Err(Error::Failure);
        }
        let nbext = distmin.nb_ext()?;
        if nbext == 0 {
            return Err(Error::Failure);
        }
        while i <= nbext {
            occt_parallel::tick();
            the_par = distmin.point(i)?.parameter();
            if distmin.square_distance(i)? < the_dist2.at(1)? {
                the_dist2.set(1, distmin.square_distance(i)?)?;
                the_param.set(1, the_par)?;
                p_tan.set(1, distmin.point(i)?.value())?;
            }
            if distmin.square_distance(i)? > the_dist2.at(2)? {
                the_dist2.set(2, distmin.square_distance(i)?)?;
                the_param.set(2, the_par)?;
                p_tan.set(2, distmin.point(i)?.value())?;
            }
            i += 1;
        }
        if index.at(1)? == index.at(2)? {
            nbsol = 1;
        } else {
            nbsol = 2;
        }
        i = 1;
        while i <= nbsol {
            occt_parallel::tick();
            let point1: Pnt2d;
            let tan1: Vec2d;
            (point1, tan1) = curve_tool::d1(curve, the_param.at(i)?)?;
            let normetan1 = tan1.magnitude();
            let vec1 = Vec2d::from_points(&point1, pcenter);
            let normevec1 = vec1.magnitude();
            let dot1: f64;
            if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                dot1 = vec1.dot(&tan1) / (normevec1 * normetan1);
            } else {
                dot1 = 0.0;
            }
            tol = 1e-12;
            if dot1 <= tol {
                let angle1 = vec1.angle(&tan1)?;
                if qualified1.is_unqualified()
                    || qualified1.is_enclosing() && angle1 <= 0.0
                    || qualified1.is_outside() && angle1 >= 0.0
                    || qualified1.is_enclosed() && angle1 <= 0.0
                {
                    s.nbr_sol += 1;
                    s.cirsol
                        .set(s.nbr_sol, circ2d(&Ax2d::new(*pcenter, dirx), the_dist2.at(i)?.sqrt()))?;
                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                    s.pararg1.set(s.nbr_sol, the_param.at(i)?)?;
                    s.par1sol.set(s.nbr_sol, 0.0)?;
                    s.pnttg1sol.set(s.nbr_sol, p_tan.at(i)?)?;
                    s.well_done = true;
                }
            }
            i += 1;
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2dTanCenGeo::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Circ2dTanCenGeo::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// Geom2dGcc_Circ2dTanCenGeo::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        if index > self.nbr_sol || index <= 0 {
            return Err(Error::OutOfRange);
        }
        Ok(self.cirsol.at(index)?)
    }

    /// Geom2dGcc_Circ2dTanCenGeo::WhichQualifier(int Index, GccEnt_Position Qualif1)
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

    /// Geom2dGcc_Circ2dTanCenGeo::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency1(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            pnt_sol = self.pnttg1sol.at(index)?;
            par_sol = self.par1sol.at(index)?;
            par_arg = self.pararg1.at(index)?;
        }
        Ok((par_sol, par_arg, pnt_sol))
    }
}
