// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Lin2dTanOblIter.

use super::curve_tool;
use super::curve_tool::QualifiedCurve;
use super::functions::FunctionTanObl;
use crate::ent::Position;
use crate::error::{Error, Result};
use crate::util::dir2d;
use occt_gp::{sin_cos, Lin2d, Pnt2d, Vec2d};
use occt_intana::ana2d::AnaIntersection;
use occt_math::FunctionRoot;
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct Lin2dTanOblIter {
    well_done: bool,
    paral2: bool,
    linsol: Lin2d,
    qualifier1: Position,
    pnttg1sol: Pnt2d,
    pntint2sol: Pnt2d,
    par1sol: f64,
    par2sol: f64,
    pararg1: f64,
    pararg2: f64,
}

impl Lin2dTanOblIter {
    fn empty() -> Lin2dTanOblIter {
        Lin2dTanOblIter {
            well_done: false,
            paral2: false,
            linsol: Lin2d::default(),
            qualifier1: Position::default(),
            pnttg1sol: Pnt2d::default(),
            pntint2sol: Pnt2d::default(),
            par1sol: 0.0,
            par2sol: 0.0,
            pararg1: 0.0,
            pararg2: 0.0,
        }
    }

    /// Geom2dGcc_Lin2dTanOblIter::Geom2dGcc_Lin2dTanOblIter(Geom2dGcc_QCurve Qualified1, gp_Lin2d TheLin, double Param1, double TolAng, double Angle)
    pub fn curve_lin(
        qualified1: &QualifiedCurve,
        the_lin: &Lin2d,
        param1: f64,
        tol_ang: f64,
        angle: f64,
    ) -> Result<Lin2dTanOblIter> {
        let mut s = Lin2dTanOblIter::empty();
        s.par2sol = 0.0;
        s.pararg2 = 0.0;

        s.par1sol = 0.0;
        s.pararg1 = 0.0;
        s.well_done = false;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        s.paral2 = false;
        let cu1 = qualified1.qualified();
        let mut u1 = cu1.first_parameter();
        let mut u2 = cu1.last_parameter();
        let mut dir = *the_lin.direction();
        let mut a = dir.x();
        let mut b = dir.y();
        let mut the_direction = dir;
        if angle.abs() > tol_ang.abs() {
            if (angle.abs() - PI).abs() <= tol_ang.abs() {
                s.paral2 = true;
                the_direction = dir.reversed();
            } else if (angle - PI / 2.0).abs() <= tol_ang.abs() {
                the_direction = dir2d(-b, a);
            } else if (angle + PI / 2.0).abs() <= tol_ang.abs() {
                the_direction = dir2d(b, -a);
            } else {
                the_direction = dir2d(
                    a * sin_cos(angle).1 - b * sin_cos(angle).0,
                    a * sin_cos(angle).0 + b * sin_cos(angle).1,
                );
            }
        } else {
            s.paral2 = true;
        }
        let mut func = FunctionTanObl::new(cu1, the_direction);
        let sol = FunctionRoot::new_bounded(&mut func, param1, curve_tool::eps_x(cu1, tol_ang.abs()), u1, u2, 100);
        func.take_error()?;
        if sol.is_done() {
            let mut usol = sol.root()?;
            let mut origine: Pnt2d;
            let mut vect1: Vec2d;
            let mut vect2: Vec2d;
            (origine, vect1, vect2) = curve_tool::d2(cu1, usol)?;
            let mut sign1 = vect1.xy().dot(the_direction.xy());
            let mut sign2 = vect2.xy().crossed(the_direction.xy());
            if qualified1.is_unqualified()
                || qualified1.is_enclosing() && sign2 <= 0.0
                || qualified1.is_outside() && sign1 <= 0.0 && sign2 >= 0.0
                || qualified1.is_enclosed() && sign1 >= 0.0 && sign2 >= 0.0
            {
                s.well_done = true;
                s.linsol = Lin2d::new(origine, the_direction);
                s.pnttg1sol = origine;
                s.qualifier1 = qualified1.qualifier();
                s.pararg1 = usol;
                s.par1sol = 0.0;
                if !s.paral2 {
                    let mut intp = AnaIntersection::lin_lin(&s.linsol, the_lin);
                    if intp.is_done() && !intp.is_empty()? {
                        if intp.nb_points()? == 1 {
                            s.pntint2sol = *intp.point(1)?.value();
                            s.par2sol = Vec2d::from_dir(s.linsol.direction())
                                .dot(&Vec2d::from_points(s.linsol.location(), &s.pntint2sol));
                            s.pararg2 = Vec2d::from_dir(the_lin.direction())
                                .dot(&Vec2d::from_points(the_lin.location(), &s.pntint2sol));
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Lin2dTanOblIter::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Lin2dTanOblIter::ThisSolution()
    pub fn this_solution(&self) -> Result<Lin2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        Ok(self.linsol)
    }

    /// Geom2dGcc_Lin2dTanOblIter::WhichQualifier(GccEnt_Position Qualif1)
    pub fn which_qualifier(&self) -> Result<Position> {
        let qualif1: Position;

        if !self.well_done {
            return Err(Error::NotDone);
        } else {
            qualif1 = self.qualifier1;
        }
        Ok(qualif1)
    }

    /// Geom2dGcc_Lin2dTanOblIter::IsParallel2()
    pub fn is_parallel2(&self) -> Result<bool> {
        Ok(self.paral2)
    }

    /// Geom2dGcc_Lin2dTanOblIter::Tangency1(double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency1(&self) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else {
            par_sol = self.par1sol;
            par_arg = self.pararg1;
            pnt_sol = self.pnttg1sol;
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// Geom2dGcc_Lin2dTanOblIter::Intersection2(double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn intersection2(&self) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if self.paral2 {
            return Err(Error::IsParallel);
        } else {
            pnt_sol = self.pntint2sol;
            par_sol = self.par2sol;
            par_arg = self.pararg2;
        }
        Ok((par_sol, par_arg, pnt_sol))
    }
}
