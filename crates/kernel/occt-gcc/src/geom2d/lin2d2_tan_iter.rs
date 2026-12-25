// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Lin2d2TanIter.

use super::curve_tool;
use super::curve_tool::QualifiedCurve;
use super::functions::{Elem, FunctionTanCirCu, FunctionTanCuCu, FunctionTanCuPnt};
use crate::ent::{Position, QualifiedCirc};
use crate::error::{Error, Result};
use crate::util::{dir2d, dir2d_vec};
use occt_gp::{Lin2d, Pnt2d, Vec2d, XY};
use occt_math::{FunctionRoot, FunctionSetRoot, Vector};

#[derive(Clone, Debug)]
pub struct Lin2d2TanIter {
    well_done: bool,
    linsol: Lin2d,
    qualifier1: Position,
    qualifier2: Position,
    pnttg1sol: Pnt2d,
    pnttg2sol: Pnt2d,
    par1sol: f64,
    par2sol: f64,
    pararg1: f64,
    pararg2: f64,
}

impl Lin2d2TanIter {
    fn empty() -> Lin2d2TanIter {
        Lin2d2TanIter {
            well_done: false,
            linsol: Lin2d::default(),
            qualifier1: Position::default(),
            qualifier2: Position::default(),
            pnttg1sol: Pnt2d::default(),
            pnttg2sol: Pnt2d::default(),
            par1sol: 0.0,
            par2sol: 0.0,
            pararg1: 0.0,
            pararg2: 0.0,
        }
    }

    /// Geom2dGcc_Lin2d2TanIter::Geom2dGcc_Lin2d2TanIter(GccEnt_QualifiedCirc Qualified1, Geom2dGcc_QCurve Qualified2, double Param2, double Tolang)
    pub fn circ_curve(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCurve,
        param2: f64,
        tolang: f64,
    ) -> Result<Lin2d2TanIter> {
        let mut s = Lin2d2TanIter::empty();

        s.par1sol = 0.0;
        s.pararg1 = 0.0;
        s.par2sol = 0.0;
        s.pararg2 = 0.0;
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        if qualified1.is_enclosed() {
            return Err(Error::BadQualifier);
        }
        let mut c1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let mut u1 = cu2.first_parameter();
        let mut u2 = cu2.last_parameter();
        let mut func = FunctionTanCirCu::new(c1, cu2)?;
        let sol = FunctionRoot::new_bounded(&mut func, param2, curve_tool::eps_x(cu2, tolang.abs()), u1, u2, 100);
        func.take_error()?;
        if sol.is_done() {
            let mut usol = sol.root()?;
            let mut norm: f64;
            norm = func.evaluate(usol)?;
            if norm.abs() < tolang {
                let mut origine: Pnt2d;
                let mut vect1: Vec2d;
                let mut vect2: Vec2d;
                (origine, vect1, vect2) = curve_tool::d2(cu2, usol)?;
                let mut vdir = Vec2d::from_xy(c1.location().xy() - origine.xy());
                let mut sign1 = vect1.dot(&vdir);
                if sign1 <= 0.0 {
                    vect1.reverse();
                }
                let mut sign2 = vect2.crossed(&vect1);
                if qualified2.is_unqualified()
                    || qualified2.is_enclosing() && sign2 <= 0.0
                    || qualified2.is_outside() && sign1 <= 0.0 && sign2 >= 0.0
                    || qualified2.is_enclosed() && sign1 >= 0.0 && sign2 >= 0.0
                {
                    if qualified1.is_unqualified()
                        || qualified1.is_outside() && vect1.angle(&vdir)? <= 0.0
                        || qualified1.is_enclosing() && vect1.angle(&vdir)? >= 0.0
                    {
                        let mut direc = dir2d_vec(vect1);
                        let mut r1 = c1.radius();
                        let mut normal = XY::new(-r1 * direc.y(), r1 * direc.x());
                        sign1 = vect1.crossed(&vdir);
                        if qualified1.is_enclosing() {
                            s.pnttg1sol = Pnt2d::from_xy(c1.location().xy() - normal);
                        } else if qualified1.is_outside() {
                            s.pnttg1sol = Pnt2d::from_xy(c1.location().xy() + normal);
                        } else {
                            if sign1 >= 0.0 {
                                s.pnttg1sol = Pnt2d::from_xy(c1.location().xy() - normal);
                            } else {
                                s.pnttg1sol = Pnt2d::from_xy(c1.location().xy() + normal);
                            }
                        }
                        // 	 if (gp_Vec2d(direc.XY()).Angle(gp_Vec2d(pnttg1sol,Origine)) <= Tol) {
                        s.pnttg2sol = origine;
                        s.linsol = Lin2d::new(s.pnttg1sol, direc);
                        s.well_done = true;
                        s.qualifier1 = qualified1.qualifier();
                        s.qualifier2 = qualified2.qualifier();
                        s.pararg2 = usol;
                        s.par1sol = 0.0;
                        s.par2sol = s.pnttg2sol.distance(&s.pnttg1sol);
                        s.pararg1 = 0.0;
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Lin2d2TanIter::Geom2dGcc_Lin2d2TanIter(Geom2dGcc_QCurve Qualified1, Geom2dGcc_QCurve Qualified2, double Param1, double Param2, double Tolang)
    pub fn curve_curve(
        qualified1: &QualifiedCurve,
        qualified2: &QualifiedCurve,
        param1: f64,
        param2: f64,
        tolang: f64,
    ) -> Result<Lin2d2TanIter> {
        let mut s = Lin2d2TanIter::empty();

        s.par1sol = 0.0;
        s.pararg1 = 0.0;
        s.par2sol = 0.0;
        s.pararg2 = 0.0;
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let cu1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let mut func = FunctionTanCuCu::new(Elem::Curve(cu1), Elem::Curve(cu2));
        let mut umin = Vector::new(1, 2);
        let mut umax = Vector::new(1, 2);
        let mut ufirst = Vector::new(1, 2);
        let mut tol = Vector::new(1, 2);
        umin[1] = cu1.first_parameter();
        umin[2] = cu2.first_parameter();
        umax[1] = cu1.last_parameter();
        umax[2] = cu2.last_parameter();
        ufirst[1] = param1;
        ufirst[2] = param2;
        tol[1] = curve_tool::eps_x(cu1, tolang.abs());
        tol[2] = curve_tool::eps_x(cu2, tolang.abs());
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut norm = Vector::new(1, 2);
            func.evaluate(&ufirst, &mut norm)?;
            if norm[1].abs() < tolang && norm[2].abs() < tolang {
                let mut point1: Pnt2d;
                let mut point2: Pnt2d;
                let mut vect11: Vec2d;
                let mut vect12: Vec2d;
                let mut vect21: Vec2d;
                let mut vect22: Vec2d;
                (point1, vect11, vect12) = curve_tool::d2(cu1, ufirst[1])?;
                (point2, vect21, vect22) = curve_tool::d2(cu2, ufirst[2])?;
                let mut vec = Vec2d::from_points(&Pnt2d::from_xy(point1.xy()), &Pnt2d::from_xy(point2.xy()));
                let mut angle1 = vec.angle(&vect12)?;
                let mut sign1 = vect11.dot(&vec);
                if qualified1.is_unqualified()
                    || qualified1.is_enclosing() && angle1 >= 0.0
                    || qualified1.is_outside() && angle1 <= 0.0 && sign1 <= 0.0
                    || qualified1.is_enclosed() && angle1 <= 0.0 && sign1 >= 0.0
                {
                    angle1 = vec.angle(&vect22)?;
                    sign1 = vect21.dot(&vec);
                    if qualified2.is_unqualified()
                        || qualified2.is_enclosing() && angle1 >= 0.0
                        || qualified2.is_outside() && angle1 <= 0.0 && sign1 <= 0.0
                        || qualified2.is_enclosed() && angle1 <= 0.0 && sign1 >= 0.0
                    {
                        s.qualifier1 = qualified1.qualifier();
                        s.qualifier2 = qualified2.qualifier();
                        s.pararg1 = ufirst[1];
                        s.par1sol = 0.0;
                        s.pnttg1sol = point1;
                        s.pararg2 = ufirst[2];
                        s.pnttg2sol = point2;
                        s.par2sol = s.pnttg2sol.distance(&s.pnttg1sol);
                        let mut dir = dir2d(s.pnttg2sol.x() - s.pnttg1sol.x(), s.pnttg2sol.y() - s.pnttg1sol.y());
                        s.linsol = Lin2d::new(s.pnttg1sol, dir);
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Lin2d2TanIter::Geom2dGcc_Lin2d2TanIter(Geom2dGcc_QCurve Qualified1, gp_Pnt2d ThePoint, double Param1, double Tolang)
    pub fn curve_pnt(
        qualified1: &QualifiedCurve,
        the_point: &Pnt2d,
        param1: f64,
        tolang: f64,
    ) -> Result<Lin2d2TanIter> {
        let mut s = Lin2d2TanIter::empty();

        s.par1sol = 0.0;
        s.pararg1 = 0.0;
        s.par2sol = 0.0;
        s.pararg2 = 0.0;
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let cu1 = qualified1.qualified();
        let mut u1 = cu1.first_parameter();
        let mut u2 = cu1.last_parameter();
        let mut func = FunctionTanCuPnt::new(cu1, *the_point);
        let sol = FunctionRoot::new_bounded(&mut func, param1, curve_tool::eps_x(cu1, tolang.abs()), u1, u2, 100);
        func.take_error()?;
        if sol.is_done() {
            let mut usol = sol.root()?;
            let mut norm: f64;
            norm = func.evaluate(usol)?;
            if norm.abs() < tolang {
                let mut origine: Pnt2d;
                let mut vect1: Vec2d;
                let mut vect2: Vec2d;
                (origine, vect1, vect2) = curve_tool::d2(cu1, usol)?;
                let mut vdir = Vec2d::from_xy(the_point.xy() - origine.xy());
                let mut sign1 = vect1.dot(&vdir);
                let mut sign2 = vect2.crossed(&vdir);
                if qualified1.is_unqualified()
                    || qualified1.is_enclosing() && (sign1 >= 0.0 && sign2 <= 0.0 || sign1 <= 0.0 && sign2 <= 0.0)
                    || qualified1.is_outside() && sign1 <= 0.0 && sign2 >= 0.0
                    || qualified1.is_enclosed() && sign1 >= 0.0 && sign2 >= 0.0
                {
                    s.well_done = true;
                    s.linsol = Lin2d::new(origine, dir2d_vec(vdir));
                    s.qualifier1 = qualified1.qualifier();
                    s.qualifier2 = Position::NoQualifier;
                    s.pnttg1sol = origine;
                    s.pnttg2sol = *the_point;
                    s.pararg1 = usol;
                    s.par1sol = 0.0;
                    s.pararg2 = the_point.distance(&origine);
                    s.par2sol = 0.0;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Lin2d2TanIter::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Lin2d2TanIter::ThisSolution()
    pub fn this_solution(&self) -> Result<Lin2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        Ok(self.linsol)
    }

    /// Geom2dGcc_Lin2d2TanIter::WhichQualifier(GccEnt_Position Qualif1, GccEnt_Position Qualif2)
    pub fn which_qualifier(&self) -> Result<(Position, Position)> {
        let qualif1: Position;
        let qualif2: Position;

        if !self.well_done {
            return Err(Error::NotDone);
        } else {
            qualif1 = self.qualifier1;
            qualif2 = self.qualifier2;
        }
        Ok((qualif1, qualif2))
    }

    /// Geom2dGcc_Lin2d2TanIter::Tangency1(double ParSol, double ParArg, gp_Pnt2d Pnt)
    pub fn tangency1(&self) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else {
            par_sol = self.par1sol;
            par_arg = self.pararg1;
            pnt = self.pnttg1sol;
        }
        Ok((par_sol, par_arg, pnt))
    }

    /// Geom2dGcc_Lin2d2TanIter::Tangency2(double ParSol, double ParArg, gp_Pnt2d Pnt)
    pub fn tangency2(&self) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else {
            par_sol = self.par2sol;
            par_arg = self.pararg2;
            pnt = self.pnttg2sol;
        }
        Ok((par_sol, par_arg, pnt))
    }
}
