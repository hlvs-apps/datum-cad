// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Circ2d3TanIter.

use super::curve_tool;
use super::curve_tool::QualifiedCurve;
use super::functions::{Elem, FunctionTanCuCuCu};
use super::Circ2d3Tan;
use crate::ana;
use crate::ent::{Position, QualifiedCirc, QualifiedLin};
use crate::error::{Error, Result};
use crate::util::{circ2d, RESOLUTION};
use occt_gp::{sin_cos, Ax2d, Circ2d, Dir2d, Pnt2d, Vec2d, XY};
use occt_math::{FunctionSetRoot, Vector};
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct Circ2d3TanIter {
    well_done: bool,
    cirsol: Circ2d,
    qualifier1: Position,
    qualifier2: Position,
    qualifier3: Position,
    the_same1: bool,
    the_same2: bool,
    the_same3: bool,
    pnttg1sol: Pnt2d,
    pnttg2sol: Pnt2d,
    pnttg3sol: Pnt2d,
    par1sol: f64,
    par2sol: f64,
    par3sol: f64,
    pararg1: f64,
    pararg2: f64,
    pararg3: f64,
}

impl Circ2d3TanIter {
    fn empty() -> Circ2d3TanIter {
        Circ2d3TanIter {
            well_done: false,
            cirsol: Circ2d::default(),
            qualifier1: Position::default(),
            qualifier2: Position::default(),
            qualifier3: Position::default(),
            the_same1: false,
            the_same2: false,
            the_same3: false,
            pnttg1sol: Pnt2d::default(),
            pnttg2sol: Pnt2d::default(),
            pnttg3sol: Pnt2d::default(),
            par1sol: 0.0,
            par2sol: 0.0,
            par3sol: 0.0,
            pararg1: 0.0,
            pararg2: 0.0,
            pararg3: 0.0,
        }
    }

    /// Geom2dGcc_Circ2d3TanIter::Geom2dGcc_Circ2d3TanIter(Geom2dGcc_QCurve Qualified1, Geom2dGcc_QCurve Qualified2, Geom2dGcc_QCurve Qualified3, double Param1, double Param2, double Param3, double Tolerance)
    pub fn curve_curve_curve(
        qualified1: &QualifiedCurve,
        qualified2: &QualifiedCurve,
        qualified3: &QualifiedCurve,
        param1: f64,
        param2: f64,
        param3: f64,
        tolerance: f64,
    ) -> Result<Circ2d3TanIter> {
        let mut s = Circ2d3TanIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.the_same3 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.par3sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.pararg3 = 0.0;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        s.qualifier3 = Position::NoQualifier;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
            || !(qualified3.is_enclosed()
                || qualified3.is_enclosing()
                || qualified3.is_outside()
                || qualified3.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let cu1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let cu3 = qualified3.qualified();
        let mut func = FunctionTanCuCuCu::new(Elem::Curve(cu1), Elem::Curve(cu2), Elem::Curve(cu3));
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[1] = cu1.first_parameter();
        umin[2] = cu2.first_parameter();
        umin[3] = cu3.first_parameter();
        umax[1] = cu1.last_parameter();
        umax[2] = cu2.last_parameter();
        umax[3] = cu3.last_parameter();
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = curve_tool::eps_x(cu1, tolerance.abs());
        tol_2[2] = curve_tool::eps_x(cu2, tolerance.abs());
        tol_2[3] = curve_tool::eps_x(cu3, tolerance.abs());
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            func.evaluate(&ufirst, &mut umin)?;
            let mut point1: Pnt2d;
            let mut point2: Pnt2d;
            let mut point3: Pnt2d;
            let mut tan1: Vec2d;
            let mut tan2: Vec2d;
            let mut tan3: Vec2d;
            (point1, tan1) = curve_tool::d1(cu1, ufirst[1])?;
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            (point3, tan3) = curve_tool::d1(cu3, ufirst[3])?;
            let mut circ = ana::Circ2d3Tan::pnt_pnt_pnt(&point1, &point2, &point3, tol)?;
            if circ.is_done() {
                s.cirsol = circ.this_solution(1)?;
                let mut centre = *s.cirsol.location();
                let mut normetan1 = tan1.magnitude();
                let mut normetan2 = tan2.magnitude();
                let mut normetan3 = tan3.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &centre);
                let mut vec2 = Vec2d::from_points(&point2, &centre);
                let mut vec3 = Vec2d::from_points(&point3, &centre);
                let mut normevec1 = vec1.magnitude();
                let mut normevec2 = vec2.magnitude();
                let mut normevec3 = vec3.magnitude();
                let mut dot1: f64;
                let mut dot2: f64;
                let mut dot3: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    dot1 = vec1.dot(&tan1) / (normevec1 * normetan1);
                } else {
                    dot1 = 0.0;
                }
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    dot2 = vec2.dot(&tan2) / (normevec2 * normetan2);
                } else {
                    dot2 = 0.0;
                }
                if normevec3 >= RESOLUTION && normetan3 >= RESOLUTION {
                    dot3 = vec3.dot(&tan3) / (normevec3 * normetan3);
                } else {
                    dot3 = 0.0;
                }
                tol = 1e-12;
                if dot1 <= tol && dot2 <= tol && dot3 <= tol {
                    let mut angle1 = vec1.angle(&tan1)?;
                    if qualified1.is_unqualified()
                        || qualified1.is_enclosing() && angle1 <= 0.0
                        || qualified1.is_outside() && angle1 >= 0.0
                        || qualified1.is_enclosed() && angle1 <= 0.0
                    {
                        angle1 = vec2.angle(&tan2)?;
                        if qualified2.is_unqualified()
                            || qualified2.is_enclosing() && angle1 <= 0.0
                            || qualified2.is_outside() && angle1 >= 0.0
                            || qualified2.is_enclosed() && angle1 <= 0.0
                        {
                            angle1 = vec3.angle(&tan3)?;
                            if qualified3.is_unqualified()
                                || qualified3.is_enclosing() && angle1 <= 0.0
                                || qualified3.is_outside() && angle1 >= 0.0
                                || qualified3.is_enclosed() && angle1 <= 0.0
                            {
                                s.qualifier1 = qualified1.qualifier();
                                s.qualifier2 = qualified2.qualifier();
                                s.qualifier3 = qualified3.qualifier();
                                s.pararg1 = ufirst[1];
                                s.par1sol = 0.0;
                                s.pnttg1sol = point1;
                                s.pararg2 = ufirst[2];
                                s.pnttg2sol = point2;
                                s.par2sol = s.pnttg2sol.distance(&s.pnttg1sol);
                                s.pnttg3sol = point3;
                                s.pararg3 = ufirst[3];
                                s.par3sol = s.pnttg3sol.distance(&s.pnttg1sol);
                                s.well_done = true;
                            }
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3TanIter::Geom2dGcc_Circ2d3TanIter(GccEnt_QualifiedCirc Qualified1, Geom2dGcc_QCurve Qualified2, Geom2dGcc_QCurve Qualified3, double Param1, double Param2, double Param3, double Tolerance)
    pub fn circ_curve_curve(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCurve,
        qualified3: &QualifiedCurve,
        param1: f64,
        param2: f64,
        param3: f64,
        tolerance: f64,
    ) -> Result<Circ2d3TanIter> {
        let mut s = Circ2d3TanIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.the_same3 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.par3sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.pararg3 = 0.0;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        s.qualifier3 = Position::NoQualifier;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
            || !(qualified3.is_enclosed()
                || qualified3.is_enclosing()
                || qualified3.is_outside()
                || qualified3.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut c1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let cu3 = qualified3.qualified();
        let mut func = FunctionTanCuCuCu::new(Elem::Circ(c1), Elem::Curve(cu2), Elem::Curve(cu3));
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[1] = 0.0;
        umin[2] = cu2.first_parameter();
        umin[3] = cu3.first_parameter();
        umax[1] = 2.0 * PI;
        umax[2] = cu2.last_parameter();
        umax[3] = cu3.last_parameter();
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = 2e-15 * PI;
        tol_2[2] = curve_tool::eps_x(cu2, tolerance.abs());
        tol_2[3] = curve_tool::eps_x(cu3, tolerance.abs());
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            func.evaluate(&ufirst, &mut umin)?;
            let mut centre1 = *c1.location();
            let mut r1 = c1.radius();
            let mut point1 = Pnt2d::from_xy(centre1.xy() + r1 * XY::new(sin_cos(ufirst[1]).1, sin_cos(ufirst[1]).0));
            let mut tan1 = Vec2d::from_xy(XY::new(-sin_cos(ufirst[1]).0, sin_cos(ufirst[1]).1));
            let mut point2: Pnt2d;
            let mut point3: Pnt2d;
            let mut tan2: Vec2d;
            let mut tan3: Vec2d;
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            (point3, tan3) = curve_tool::d1(cu3, ufirst[3])?;
            let mut circ = ana::Circ2d3Tan::pnt_pnt_pnt(&point1, &point2, &point3, tol)?;
            if circ.is_done() {
                s.cirsol = circ.this_solution(1)?;
                let mut centre = *s.cirsol.location();
                let mut dist = centre1.distance(&centre);
                let mut rsol = s.cirsol.radius();
                let mut normetan1 = tan1.magnitude();
                let mut normetan2 = tan2.magnitude();
                let mut normetan3 = tan3.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &centre);
                let mut vec2 = Vec2d::from_points(&point2, &centre);
                let mut vec3 = Vec2d::from_points(&point3, &centre);
                let mut normevec1 = vec1.magnitude();
                let mut normevec2 = vec2.magnitude();
                let mut normevec3 = vec3.magnitude();
                let mut dot1: f64;
                let mut dot2: f64;
                let mut dot3: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    dot1 = vec1.dot(&tan1) / (normevec1 * normetan1);
                } else {
                    dot1 = 0.0;
                }
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    dot2 = vec2.dot(&tan2) / (normevec2 * normetan2);
                } else {
                    dot2 = 0.0;
                }
                if normevec3 >= RESOLUTION && normetan3 >= RESOLUTION {
                    dot3 = vec3.dot(&tan3) / (normevec3 * normetan3);
                } else {
                    dot3 = 0.0;
                }
                tol = 1e-12;
                if dot1 <= tol && dot2 <= tol && dot3 <= tol {
                    if qualified1.is_unqualified()
                        || qualified1.is_enclosing() && rsol >= r1 && dist <= rsol
                        || qualified1.is_outside() && dist >= rsol
                        || qualified1.is_enclosed() && rsol <= r1 && dist <= rsol
                    {
                        let mut angle1 = vec2.angle(&tan2)?;
                        if qualified2.is_unqualified()
                            || qualified2.is_enclosing() && angle1 <= 0.0
                            || qualified2.is_outside() && angle1 >= 0.0
                            || qualified2.is_enclosed() && angle1 <= 0.0
                        {
                            angle1 = vec3.angle(&tan3)?;
                            if qualified3.is_unqualified()
                                || qualified3.is_enclosing() && angle1 <= 0.0
                                || qualified3.is_outside() && angle1 >= 0.0
                                || qualified3.is_enclosed() && angle1 <= 0.0
                            {
                                s.qualifier1 = qualified1.qualifier();
                                s.qualifier2 = qualified2.qualifier();
                                s.qualifier3 = qualified3.qualifier();
                                s.pararg1 = ufirst[1];
                                s.par1sol = 0.0;
                                s.pnttg1sol = point1;
                                s.pararg2 = ufirst[2];
                                s.pnttg2sol = point2;
                                s.par2sol = 0.0;
                                s.pararg3 = ufirst[3];
                                s.pnttg3sol = point3;
                                s.par3sol = 0.0;
                                s.well_done = true;
                            }
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3TanIter::Geom2dGcc_Circ2d3TanIter(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedCirc Qualified2, Geom2dGcc_QCurve Qualified3, double Param1, double Param2, double Param3, double Tolerance)
    pub fn circ_circ_curve(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCirc,
        qualified3: &QualifiedCurve,
        param1: f64,
        param2: f64,
        param3: f64,
        tolerance: f64,
    ) -> Result<Circ2d3TanIter> {
        let mut s = Circ2d3TanIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.the_same3 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.par3sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.pararg3 = 0.0;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        s.qualifier3 = Position::NoQualifier;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
            || !(qualified3.is_enclosed()
                || qualified3.is_enclosing()
                || qualified3.is_outside()
                || qualified3.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut c1 = qualified1.qualified();
        let mut c2 = qualified2.qualified();
        let cu3 = qualified3.qualified();
        let mut func = FunctionTanCuCuCu::new(Elem::Circ(c1), Elem::Circ(c2), Elem::Curve(cu3));
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[1] = 0.0;
        umin[2] = 0.0;
        umin[3] = cu3.first_parameter();
        umax[1] = 2.0 * PI;
        umax[2] = 2.0 * PI;
        umax[3] = cu3.last_parameter();
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = 2e-15 * PI;
        tol_2[2] = 2e-15 * PI;
        tol_2[3] = curve_tool::eps_x(cu3, tolerance.abs());
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            func.evaluate(&ufirst, &mut umin)?;
            let mut centre1 = *c1.location();
            let mut r1 = c1.radius();
            let mut point1 = Pnt2d::from_xy(centre1.xy() + r1 * XY::new(sin_cos(ufirst[1]).1, sin_cos(ufirst[1]).0));
            let mut tan1 = Vec2d::from_xy(XY::new(-sin_cos(ufirst[1]).0, sin_cos(ufirst[1]).1));
            let mut centre2 = *c2.location();
            let mut r2 = c2.radius();
            let mut point2 = Pnt2d::from_xy(centre2.xy() + r2 * XY::new(sin_cos(ufirst[2]).1, sin_cos(ufirst[2]).0));
            let mut tan2 = Vec2d::from_xy(XY::new(-sin_cos(ufirst[2]).0, sin_cos(ufirst[2]).1));
            let mut point3: Pnt2d;
            let mut tan3: Vec2d;
            (point3, tan3) = curve_tool::d1(cu3, ufirst[3])?;
            let mut circ = ana::Circ2d3Tan::pnt_pnt_pnt(&point1, &point2, &point3, tol)?;
            if circ.is_done() {
                s.cirsol = circ.this_solution(1)?;
                let mut centre = *s.cirsol.location();
                let mut dist = centre1.distance(&centre);
                let mut rsol = s.cirsol.radius();
                let mut normetan1 = tan1.magnitude();
                let mut normetan2 = tan2.magnitude();
                let mut normetan3 = tan3.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &centre);
                let mut vec2 = Vec2d::from_points(&point2, &centre);
                let mut vec3 = Vec2d::from_points(&point3, &centre);
                let mut normevec1 = vec1.magnitude();
                let mut normevec2 = vec2.magnitude();
                let mut normevec3 = vec3.magnitude();
                let mut dot1: f64;
                let mut dot2: f64;
                let mut dot3: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    dot1 = vec1.dot(&tan1) / (normevec1 * normetan1);
                } else {
                    dot1 = 0.0;
                }
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    dot2 = vec2.dot(&tan2) / (normevec2 * normetan2);
                } else {
                    dot2 = 0.0;
                }
                if normevec3 >= RESOLUTION && normetan3 >= RESOLUTION {
                    dot3 = vec3.dot(&tan3) / (normevec3 * normetan3);
                } else {
                    dot3 = 0.0;
                }
                tol = 1e-12;
                if dot1 <= tol && dot2 <= tol && dot3 <= tol {
                    if qualified1.is_unqualified()
                        || qualified1.is_enclosing() && rsol >= r1 && dist <= rsol
                        || qualified1.is_outside() && dist >= rsol
                        || qualified1.is_enclosed() && rsol <= r1 && dist <= rsol
                    {
                        dist = centre2.distance(&centre);
                        if qualified1.is_unqualified()
                            || qualified1.is_enclosing() && rsol >= r2 && dist <= rsol
                            || qualified1.is_outside() && dist >= rsol
                            || qualified1.is_enclosed() && rsol <= r2 && dist <= rsol
                        {
                            let mut vec = Vec2d::from_points(&point3, &centre);
                            let mut angle1 = vec.angle(&tan3)?;
                            if qualified3.is_unqualified()
                                || qualified3.is_enclosing() && angle1 <= 0.0
                                || qualified3.is_outside() && angle1 >= 0.0
                                || qualified3.is_enclosed() && angle1 <= 0.0
                            {
                                s.qualifier1 = qualified1.qualifier();
                                s.qualifier2 = qualified2.qualifier();
                                s.qualifier3 = qualified3.qualifier();
                                s.pararg1 = ufirst[1];
                                s.par1sol = 0.0;
                                s.pnttg1sol = point1;
                                s.pararg2 = ufirst[2];
                                s.pnttg2sol = point2;
                                s.par2sol = 0.0;
                                s.pararg3 = ufirst[3];
                                s.pnttg3sol = point3;
                                s.par3sol = 0.0;
                                s.well_done = true;
                            }
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3TanIter::Geom2dGcc_Circ2d3TanIter(GccEnt_QualifiedLin Qualified1, Geom2dGcc_QCurve Qualified2, Geom2dGcc_QCurve Qualified3, double Param1, double Param2, double Param3, double Tolerance)
    pub fn lin_curve_curve(
        qualified1: &QualifiedLin,
        qualified2: &QualifiedCurve,
        qualified3: &QualifiedCurve,
        param1: f64,
        param2: f64,
        param3: f64,
        tolerance: f64,
    ) -> Result<Circ2d3TanIter> {
        let mut s = Circ2d3TanIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.the_same3 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.par3sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.pararg3 = 0.0;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        s.qualifier3 = Position::NoQualifier;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
            || !(qualified3.is_enclosed()
                || qualified3.is_enclosing()
                || qualified3.is_outside()
                || qualified3.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut l1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let cu3 = qualified3.qualified();
        let mut func = FunctionTanCuCuCu::new(Elem::Lin(l1), Elem::Curve(cu2), Elem::Curve(cu3));
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[1] = -f64::MAX;
        umin[2] = cu2.first_parameter();
        umin[3] = cu3.first_parameter();
        umax[1] = f64::MAX;
        umax[2] = cu2.last_parameter();
        umax[3] = cu3.last_parameter();
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = 1e-15;
        tol_2[2] = curve_tool::eps_x(cu2, tolerance.abs());
        tol_2[3] = curve_tool::eps_x(cu3, tolerance.abs());
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            func.evaluate(&ufirst, &mut umin)?;
            let mut centre1 = *l1.location();
            let mut point1 = Pnt2d::from_xy(centre1.xy() + ufirst[1] * l1.direction().xy());
            let mut point2: Pnt2d;
            let mut point3: Pnt2d;
            let mut tan2: Vec2d;
            let mut tan3: Vec2d;
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            (point3, tan3) = curve_tool::d1(cu3, ufirst[3])?;
            let mut circ = ana::Circ2d3Tan::pnt_pnt_pnt(&point1, &point2, &point3, tol)?;
            if circ.is_done() {
                s.cirsol = circ.this_solution(1)?;
                let mut centre = *s.cirsol.location();
                let mut dummy1 = centre.xy() - l1.location().xy();
                let mut dummy2 = XY::new(-l1.direction().y(), l1.direction().x());
                let mut pscal = dummy1.dot(dummy2);
                let mut tan1 = Vec2d::from_xy(l1.direction().xy());
                let mut normetan1 = tan1.magnitude();
                let mut normetan2 = tan2.magnitude();
                let mut normetan3 = tan3.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &centre);
                let mut vec2 = Vec2d::from_points(&point2, &centre);
                let mut vec3 = Vec2d::from_points(&point3, &centre);
                let mut normevec1 = vec1.magnitude();
                let mut normevec2 = vec2.magnitude();
                let mut normevec3 = vec3.magnitude();
                let mut dot1: f64;
                let mut dot2: f64;
                let mut dot3: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    dot1 = vec1.dot(&tan1) / (normevec1 * normetan1);
                } else {
                    dot1 = 0.0;
                }
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    dot2 = vec2.dot(&tan2) / (normevec2 * normetan2);
                } else {
                    dot2 = 0.0;
                }
                if normevec3 >= RESOLUTION && normetan3 >= RESOLUTION {
                    dot3 = vec3.dot(&tan3) / (normevec3 * normetan3);
                } else {
                    dot3 = 0.0;
                }
                tol = 1e-12;
                if dot1 <= tol && dot2 <= tol && dot3 <= tol {
                    if qualified1.is_unqualified()
                        || qualified1.is_outside() && pscal <= 0.0
                        || qualified1.is_enclosed() && pscal >= 0.0
                    {
                        let mut vec = Vec2d::from_points(&point2, &centre);
                        let mut angle1 = vec.angle(&tan2)?;
                        if qualified2.is_unqualified()
                            || qualified2.is_enclosing() && angle1 <= 0.0
                            || qualified2.is_outside() && angle1 >= 0.0
                            || qualified2.is_enclosed() && angle1 <= 0.0
                        {
                            vec = Vec2d::from_points(&point3, &centre);
                            angle1 = vec.angle(&tan3)?;
                            if qualified3.is_unqualified()
                                || qualified3.is_enclosing() && angle1 <= 0.0
                                || qualified3.is_outside() && angle1 >= 0.0
                                || qualified3.is_enclosed() && angle1 <= 0.0
                            {
                                s.qualifier1 = qualified1.qualifier();
                                s.qualifier2 = qualified2.qualifier();
                                s.qualifier3 = qualified3.qualifier();
                                s.pararg1 = ufirst[1];
                                s.par1sol = 0.0;
                                s.pnttg1sol = point1;
                                s.pararg2 = ufirst[2];
                                s.pnttg2sol = point2;
                                s.par2sol = 0.0;
                                s.pararg3 = ufirst[3];
                                s.pnttg3sol = point3;
                                s.par3sol = 0.0;
                                s.well_done = true;
                            }
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3TanIter::Geom2dGcc_Circ2d3TanIter(GccEnt_QualifiedLin Qualified1, GccEnt_QualifiedLin Qualified2, Geom2dGcc_QCurve Qualified3, double Param1, double Param2, double Param3, double Tolerance)
    pub fn lin_lin_curve(
        qualified1: &QualifiedLin,
        qualified2: &QualifiedLin,
        qualified3: &QualifiedCurve,
        param1: f64,
        param2: f64,
        param3: f64,
        tolerance: f64,
    ) -> Result<Circ2d3TanIter> {
        let mut s = Circ2d3TanIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.the_same3 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.par3sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.pararg3 = 0.0;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        s.qualifier3 = Position::NoQualifier;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
            || !(qualified3.is_enclosed()
                || qualified3.is_enclosing()
                || qualified3.is_outside()
                || qualified3.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut l1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let cu3 = qualified3.qualified();
        let mut func = FunctionTanCuCuCu::new(Elem::Lin(l1), Elem::Lin(l2), Elem::Curve(cu3));
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[1] = -f64::MAX;
        umin[2] = -f64::MAX;
        umin[3] = cu3.first_parameter();
        umax[1] = f64::MAX;
        umax[2] = f64::MAX;
        umax[3] = cu3.last_parameter();
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = 1e-15;
        tol_2[2] = 1e-15;
        tol_2[3] = curve_tool::eps_x(cu3, tolerance.abs());
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            func.evaluate(&ufirst, &mut umin)?;
            let mut centre1 = *l1.location();
            let mut point1 = Pnt2d::from_xy(centre1.xy() + ufirst[1] * l1.direction().xy());
            let mut centre2 = *l2.location();
            let mut point2 = Pnt2d::from_xy(centre2.xy() + ufirst[2] * l2.direction().xy());
            let mut point3: Pnt2d;
            let mut tan3: Vec2d;
            (point3, tan3) = curve_tool::d1(cu3, ufirst[3])?;
            let mut circ = ana::Circ2d3Tan::pnt_pnt_pnt(&point1, &point2, &point3, tol)?;
            if circ.is_done() {
                s.cirsol = circ.this_solution(1)?;
                let mut centre = *s.cirsol.location();
                let mut pscal = centre.xy().dot(XY::new(-l1.direction().y(), l1.direction().x()));
                if qualified1.is_unqualified()
                    || qualified1.is_outside() && pscal <= 0.0
                    || qualified1.is_enclosed() && pscal >= 0.0
                {
                    let mut tan1 = Vec2d::from_xy(l1.direction().xy());
                    let mut tan2 = Vec2d::from_xy(l2.direction().xy());
                    let mut normetan1 = tan1.magnitude();
                    let mut normetan2 = tan2.magnitude();
                    let mut normetan3 = tan3.magnitude();
                    let mut vec1 = Vec2d::from_points(&point1, &centre);
                    let mut vec2 = Vec2d::from_points(&point2, &centre);
                    let mut vec3 = Vec2d::from_points(&point3, &centre);
                    let mut normevec1 = vec1.magnitude();
                    let mut normevec2 = vec2.magnitude();
                    let mut normevec3 = vec3.magnitude();
                    let mut dot1: f64;
                    let mut dot2: f64;
                    let mut dot3: f64;
                    if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                        dot1 = vec1.dot(&tan1) / (normevec1 * normetan1);
                    } else {
                        dot1 = 0.0;
                    }
                    if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                        dot2 = vec2.dot(&tan2) / (normevec2 * normetan2);
                    } else {
                        dot2 = 0.0;
                    }
                    if normevec3 >= RESOLUTION && normetan3 >= RESOLUTION {
                        dot3 = vec3.dot(&tan3) / (normevec3 * normetan3);
                    } else {
                        dot3 = 0.0;
                    }
                    tol = 1e-12;
                    if dot1 <= tol && dot2 <= tol && dot3 <= tol {
                        if qualified2.is_unqualified()
                            || qualified2.is_outside() && pscal <= 0.0
                            || qualified2.is_enclosed() && pscal >= 0.0
                        {
                            let mut angle1 = vec3.angle(&tan3)?;
                            if qualified3.is_unqualified()
                                || qualified3.is_enclosing() && angle1 <= 0.0
                                || qualified3.is_outside() && angle1 >= 0.0
                                || qualified3.is_enclosed() && angle1 <= 0.0
                            {
                                s.qualifier1 = qualified1.qualifier();
                                s.qualifier2 = qualified2.qualifier();
                                s.qualifier3 = qualified3.qualifier();
                                s.pararg1 = ufirst[1];
                                s.par1sol = 0.0;
                                s.pnttg1sol = point1;
                                s.pararg2 = ufirst[2];
                                s.pnttg2sol = point2;
                                s.par2sol = 0.0;
                                s.pararg3 = ufirst[3];
                                s.pnttg3sol = point3;
                                s.par3sol = 0.0;
                                s.well_done = true;
                            }
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3TanIter::Geom2dGcc_Circ2d3TanIter(Geom2dGcc_QCurve Qualified1, Geom2dGcc_QCurve Qualified2, gp_Pnt2d Point3, double Param1, double Param2, double Tolerance)
    pub fn curve_curve_pnt(
        qualified1: &QualifiedCurve,
        qualified2: &QualifiedCurve,
        point3: &Pnt2d,
        param1: f64,
        param2: f64,
        tolerance: f64,
    ) -> Result<Circ2d3TanIter> {
        let mut s = Circ2d3TanIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.the_same3 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.par3sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.pararg3 = 0.0;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        s.qualifier3 = Position::NoQualifier;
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
        let mut c1 = circ2d(&Ax2d::new(*point3, Dir2d::DX), 0.0);
        let cu1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let mut func = FunctionTanCuCuCu::new(Elem::Circ(c1), Elem::Curve(cu1), Elem::Curve(cu2));
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[1] = 0.0;
        umin[2] = cu1.first_parameter();
        umin[3] = cu2.first_parameter();
        umax[1] = 2.0 * PI;
        umax[2] = cu1.last_parameter();
        umax[3] = cu2.last_parameter();
        ufirst[1] = PI;
        ufirst[2] = param1;
        ufirst[3] = param2;
        tol_2[1] = 2e-15 * PI;
        tol_2[2] = curve_tool::eps_x(cu1, tolerance.abs());
        tol_2[3] = curve_tool::eps_x(cu2, tolerance.abs());
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            func.evaluate(&ufirst, &mut umin)?;
            let mut point1: Pnt2d;
            let mut point2: Pnt2d;
            let mut tan1: Vec2d;
            let mut tan2: Vec2d;
            (point1, tan1) = curve_tool::d1(cu1, ufirst[2])?;
            (point2, tan2) = curve_tool::d1(cu2, ufirst[3])?;
            let mut circ = ana::Circ2d3Tan::pnt_pnt_pnt(point3, &point1, &point2, tol)?;
            if circ.is_done() {
                s.cirsol = circ.this_solution(1)?;
                let mut centre = *s.cirsol.location();
                let mut tan3 = Vec2d::new(-sin_cos(ufirst[1]).0, sin_cos(ufirst[1]).1);
                let mut normetan1 = tan1.magnitude();
                let mut normetan2 = tan2.magnitude();
                let mut normetan3 = tan3.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &centre);
                let mut vec2 = Vec2d::from_points(&point2, &centre);
                let mut vec3 = Vec2d::from_points(point3, &centre);
                let mut normevec1 = vec1.magnitude();
                let mut normevec2 = vec2.magnitude();
                let mut normevec3 = vec3.magnitude();
                let mut dot1: f64;
                let mut dot2: f64;
                let mut dot3: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    dot1 = vec1.dot(&tan1) / (normevec1 * normetan1);
                } else {
                    dot1 = 0.0;
                }
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    dot2 = vec2.dot(&tan2) / (normevec2 * normetan2);
                } else {
                    dot2 = 0.0;
                }
                if normevec3 >= RESOLUTION && normetan3 >= RESOLUTION {
                    dot3 = vec3.dot(&tan3) / (normevec3 * normetan3);
                } else {
                    dot3 = 0.0;
                }
                tol = 1e-12;
                if dot1 <= tol && dot2 <= tol && dot3 <= tol {
                    let mut angle1 = vec1.angle(&tan1)?;
                    if qualified1.is_unqualified()
                        || qualified1.is_enclosing() && angle1 <= 0.0
                        || qualified1.is_outside() && angle1 >= 0.0
                        || qualified1.is_enclosed() && angle1 <= 0.0
                    {
                        angle1 = vec2.angle(&tan2)?;
                        if qualified1.is_unqualified()
                            || qualified1.is_enclosing() && angle1 <= 0.0
                            || qualified1.is_outside() && angle1 >= 0.0
                            || qualified1.is_enclosed() && angle1 <= 0.0
                        {
                            s.qualifier1 = qualified1.qualifier();
                            s.qualifier2 = qualified2.qualifier();
                            s.qualifier3 = Position::NoQualifier;
                            s.pararg1 = ufirst[2];
                            s.par1sol = 0.0;
                            s.pnttg1sol = point1;
                            s.pararg2 = ufirst[3];
                            s.pnttg2sol = point2;
                            s.par2sol = 0.0;
                            s.pararg3 = 0.0;
                            s.pnttg3sol = *point3;
                            s.par3sol = 0.0;
                            s.well_done = true;
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3TanIter::Geom2dGcc_Circ2d3TanIter(Geom2dGcc_QCurve Qualified1, gp_Pnt2d Point2, gp_Pnt2d Point3, double Param1, double Tolerance)
    pub fn curve_pnt_pnt(
        qualified1: &QualifiedCurve,
        point2: &Pnt2d,
        point3: &Pnt2d,
        param1: f64,
        tolerance: f64,
    ) -> Result<Circ2d3TanIter> {
        let mut s = Circ2d3TanIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.the_same3 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.par3sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.pararg3 = 0.0;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        s.qualifier3 = Position::NoQualifier;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut c1 = circ2d(&Ax2d::new(*point2, Dir2d::DX), 0.0);
        let mut c2 = circ2d(&Ax2d::new(*point3, Dir2d::DX), 0.0);
        let cu1 = qualified1.qualified();
        let mut func = FunctionTanCuCuCu::new(Elem::Circ(c1), Elem::Circ(c2), Elem::Curve(cu1));
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[1] = 0.0;
        umin[2] = 0.0;
        umin[3] = cu1.first_parameter();
        umax[1] = 2.0 * PI;
        umax[2] = 2.0 * PI;
        umax[3] = cu1.last_parameter();
        ufirst[1] = PI;
        ufirst[2] = PI;
        ufirst[3] = param1;
        tol_2[1] = 2e-15 * PI;
        tol_2[2] = 2e-15 * PI;
        tol_2[3] = curve_tool::eps_x(cu1, tolerance.abs());
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            func.evaluate(&ufirst, &mut umin)?;
            let mut point3_2: Pnt2d;
            let mut tan3: Vec2d;
            (point3_2, tan3) = curve_tool::d1(cu1, ufirst[3])?;
            let mut circ = ana::Circ2d3Tan::pnt_pnt_pnt(point2, point3, &point3_2, tol)?;
            if circ.is_done() {
                s.cirsol = circ.this_solution(1)?;
                let mut centre = *s.cirsol.location();
                let mut tan2 = Vec2d::new(-sin_cos(ufirst[2]).0, sin_cos(ufirst[2]).1);
                let mut tan1 = Vec2d::new(-sin_cos(ufirst[1]).0, sin_cos(ufirst[1]).1);
                let mut normetan1 = tan1.magnitude();
                let mut normetan2 = tan2.magnitude();
                let mut normetan3 = tan3.magnitude();
                let mut vec1 = Vec2d::from_points(point2, &centre);
                let mut vec2 = Vec2d::from_points(point3, &centre);
                let mut vec3 = Vec2d::from_points(&point3_2, &centre);
                let mut normevec1 = vec1.magnitude();
                let mut normevec2 = vec2.magnitude();
                let mut normevec3 = vec3.magnitude();
                let mut dot1: f64;
                let mut dot2: f64;
                let mut dot3: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    dot1 = vec1.dot(&tan1) / (normevec1 * normetan1);
                } else {
                    dot1 = 0.0;
                }
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    dot2 = vec2.dot(&tan2) / (normevec2 * normetan2);
                } else {
                    dot2 = 0.0;
                }
                if normevec3 >= RESOLUTION && normetan3 >= RESOLUTION {
                    dot3 = vec3.dot(&tan3) / (normevec3 * normetan3);
                } else {
                    dot3 = 0.0;
                }
                tol = 1e-12;
                if dot1 <= tol && dot2 <= tol && dot3 <= tol {
                    let mut angle1 = vec1.angle(&tan1)?;
                    if qualified1.is_unqualified()
                        || qualified1.is_enclosing() && angle1 <= 0.0
                        || qualified1.is_outside() && angle1 >= 0.0
                        || qualified1.is_enclosed() && angle1 <= 0.0
                    {
                        s.qualifier1 = qualified1.qualifier();
                        s.qualifier2 = Position::NoQualifier;
                        s.qualifier3 = Position::NoQualifier;
                        s.pararg1 = ufirst[3];
                        s.par1sol = 0.0;
                        s.pnttg1sol = point3_2;
                        s.pararg2 = 0.0;
                        s.pnttg2sol = *point2;
                        s.par2sol = 0.0;
                        s.pararg3 = 0.0;
                        s.pnttg3sol = *point3;
                        s.par3sol = 0.0;
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3TanIter::Geom2dGcc_Circ2d3TanIter(GccEnt_QualifiedLin Qualified1, Geom2dGcc_QCurve Qualified2, gp_Pnt2d Point3, double Param1, double Param2, double Tolerance)
    pub fn lin_curve_pnt(
        qualified1: &QualifiedLin,
        qualified2: &QualifiedCurve,
        point3: &Pnt2d,
        param1: f64,
        param2: f64,
        tolerance: f64,
    ) -> Result<Circ2d3TanIter> {
        let mut s = Circ2d3TanIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.the_same3 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.par3sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.pararg3 = 0.0;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        s.qualifier3 = Position::NoQualifier;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut l1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let mut c3 = circ2d(&Ax2d::new(*point3, Dir2d::DX), 0.0);
        let mut func = FunctionTanCuCuCu::new(Elem::Circ(c3), Elem::Lin(l1), Elem::Curve(cu2));
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[2] = -f64::MAX;
        umin[3] = cu2.first_parameter();
        umin[1] = 0.0;
        umax[2] = f64::MAX;
        umax[3] = cu2.last_parameter();
        umax[1] = 2.0 * PI;
        ufirst[2] = param1;
        ufirst[3] = param2;
        ufirst[1] = PI;
        tol_2[1] = 2e-15;
        tol_2[2] = 1e-15;
        tol_2[3] = curve_tool::eps_x(cu2, tolerance.abs());
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            func.evaluate(&ufirst, &mut umin)?;
            let mut centre1 = *l1.location();
            let mut point1 = Pnt2d::from_xy(centre1.xy() + ufirst[2] * l1.direction().xy());
            let mut point2: Pnt2d;
            let mut tan2: Vec2d;
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            let mut circ = ana::Circ2d3Tan::pnt_pnt_pnt(&point1, &point2, point3, tol)?;
            if circ.is_done() {
                s.cirsol = circ.this_solution(1)?;
                let mut centre = *s.cirsol.location();
                let mut pscal = centre.xy().dot(XY::new(-l1.direction().y(), l1.direction().x()));
                let mut tan1 = Vec2d::from_xy(l1.direction().xy());
                let mut tan3 = Vec2d::new(-sin_cos(ufirst[1]).0, sin_cos(ufirst[1]).1);
                let mut normetan1 = tan1.magnitude();
                let mut normetan2 = tan2.magnitude();
                let mut normetan3 = tan3.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &centre);
                let mut vec2 = Vec2d::from_points(&point2, &centre);
                let mut vec3 = Vec2d::from_points(point3, &centre);
                let mut normevec1 = vec1.magnitude();
                let mut normevec2 = vec2.magnitude();
                let mut normevec3 = vec3.magnitude();
                let mut dot1: f64;
                let mut dot2: f64;
                let mut dot3: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    dot1 = vec1.dot(&tan1) / (normevec1 * normetan1);
                } else {
                    dot1 = 0.0;
                }
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    dot2 = vec2.dot(&tan2) / (normevec2 * normetan2);
                } else {
                    dot2 = 0.0;
                }
                if normevec3 >= RESOLUTION && normetan3 >= RESOLUTION {
                    dot3 = vec3.dot(&tan3) / (normevec3 * normetan3);
                } else {
                    dot3 = 0.0;
                }
                tol = 1e-12;
                if dot1 <= tol && dot2 <= tol && dot3 <= tol {
                    if qualified1.is_unqualified()
                        || qualified1.is_outside() && pscal <= 0.0
                        || qualified1.is_enclosed() && pscal >= 0.0
                    {
                        let mut angle1 = vec2.angle(&tan2)?;
                        if qualified2.is_unqualified()
                            || qualified2.is_enclosing() && angle1 <= 0.0
                            || qualified2.is_outside() && angle1 >= 0.0
                            || qualified2.is_enclosed() && angle1 <= 0.0
                        {
                            s.qualifier1 = qualified1.qualifier();
                            s.qualifier2 = qualified2.qualifier();
                            s.qualifier3 = Position::NoQualifier;
                            s.pararg1 = ufirst[2];
                            s.par1sol = 0.0;
                            s.pnttg1sol = point1;
                            s.pararg2 = ufirst[3];
                            s.pnttg2sol = point2;
                            s.par2sol = 0.0;
                            s.pararg3 = 0.0;
                            s.pnttg3sol = *point3;
                            s.par3sol = 0.0;
                            s.well_done = true;
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3TanIter::Geom2dGcc_Circ2d3TanIter(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedLin Qualified2, Geom2dGcc_QCurve Qualified3, double Param1, double Param2, double Param3, double Tolerance)
    pub fn circ_lin_curve(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedLin,
        qualified3: &QualifiedCurve,
        param1: f64,
        param2: f64,
        param3: f64,
        tolerance: f64,
    ) -> Result<Circ2d3TanIter> {
        let mut s = Circ2d3TanIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.the_same3 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.par3sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.pararg3 = 0.0;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        s.qualifier3 = Position::NoQualifier;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
            || !(qualified3.is_enclosed()
                || qualified3.is_enclosing()
                || qualified3.is_outside()
                || qualified3.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut c1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let cu3 = qualified3.qualified();
        let mut func = FunctionTanCuCuCu::new(Elem::Circ(c1), Elem::Lin(l2), Elem::Curve(cu3));
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[1] = 0.0;
        umin[2] = -f64::MAX;
        umin[3] = cu3.first_parameter();
        umax[1] = 2.0 * PI;
        umax[2] = f64::MAX;
        umax[3] = cu3.last_parameter();
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = 2e-15 * PI;
        tol_2[2] = 1e-15;
        tol_2[3] = curve_tool::eps_x(cu3, tolerance.abs());
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        if root.is_done() {
            func.evaluate(&ufirst, &mut umin)?;
            ufirst.assign(root.root()?);
            let mut centre1 = *c1.location();
            let mut r1 = c1.radius();
            let mut point1 = Pnt2d::from_xy(centre1.xy() + r1 * XY::new(sin_cos(ufirst[1]).1, sin_cos(ufirst[1]).0));
            let mut centre2 = *l2.location();
            let mut point2 = Pnt2d::from_xy(centre2.xy() + ufirst[2] * l2.direction().xy());
            let mut point3: Pnt2d;
            let mut tan3: Vec2d;
            (point3, tan3) = curve_tool::d1(cu3, ufirst[3])?;
            let mut circ = ana::Circ2d3Tan::pnt_pnt_pnt(&point1, &point2, &point3, tol)?;
            if circ.is_done() {
                s.cirsol = circ.this_solution(1)?;
                let mut centre = *s.cirsol.location();
                let mut tan1 = Vec2d::new(-sin_cos(ufirst[1]).0, sin_cos(ufirst[1]).1);
                let mut tan2 = Vec2d::from_xy(l2.direction().xy());
                let mut normetan1 = tan1.magnitude();
                let mut normetan2 = tan2.magnitude();
                let mut normetan3 = tan3.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &centre);
                let mut vec2 = Vec2d::from_points(&point2, &centre);
                let mut vec3 = Vec2d::from_points(&point3, &centre);
                let mut normevec1 = vec1.magnitude();
                let mut normevec2 = vec2.magnitude();
                let mut normevec3 = vec3.magnitude();
                let mut dot1: f64;
                let mut dot2: f64;
                let mut dot3: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    dot1 = vec1.dot(&tan1) / (normevec1 * normetan1);
                } else {
                    dot1 = 0.0;
                }
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    dot2 = vec2.dot(&tan2) / (normevec2 * normetan2);
                } else {
                    dot2 = 0.0;
                }
                if normevec3 >= RESOLUTION && normetan3 >= RESOLUTION {
                    dot3 = vec3.dot(&tan3) / (normevec3 * normetan3);
                } else {
                    dot3 = 0.0;
                }
                tol = 1e-12;
                if dot1 <= tol && dot2 <= tol && dot3 <= tol {
                    let mut dist = centre1.distance(&centre);
                    let mut rsol = s.cirsol.radius();
                    if qualified1.is_unqualified()
                        || qualified1.is_enclosing() && rsol >= r1 && dist <= rsol
                        || qualified1.is_outside() && dist >= rsol
                        || qualified1.is_enclosed() && rsol <= r1 && dist <= rsol
                    {
                        let mut pscal = centre.xy().dot(XY::new(-l2.direction().y(), l2.direction().x()));
                        if qualified2.is_unqualified()
                            || qualified2.is_outside() && pscal <= 0.0
                            || qualified2.is_enclosed() && pscal >= 0.0
                        {
                            let mut angle1 = vec3.angle(&tan3)?;
                            if qualified3.is_unqualified()
                                || qualified3.is_enclosing() && angle1 <= 0.0
                                || qualified3.is_outside() && angle1 >= 0.0
                                || qualified3.is_enclosed() && angle1 <= 0.0
                            {
                                s.qualifier1 = qualified1.qualifier();
                                s.qualifier2 = qualified2.qualifier();
                                s.qualifier3 = qualified3.qualifier();
                                s.pararg1 = ufirst[1];
                                s.par1sol = 0.0;
                                s.pnttg1sol = point1;
                                s.pararg2 = ufirst[2];
                                s.pnttg2sol = point2;
                                s.par2sol = 0.0;
                                s.pararg3 = ufirst[3];
                                s.pnttg3sol = point3;
                                s.par3sol = 0.0;
                                s.well_done = true;
                            }
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3TanIter::Geom2dGcc_Circ2d3TanIter(GccEnt_QualifiedCirc Qualified1, Geom2dGcc_QCurve Qualified2, gp_Pnt2d Point3, double Param1, double Param2, double Tolerance)
    pub fn circ_curve_pnt(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCurve,
        point3: &Pnt2d,
        param1: f64,
        param2: f64,
        tolerance: f64,
    ) -> Result<Circ2d3TanIter> {
        let mut s = Circ2d3TanIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.the_same3 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.par3sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.pararg3 = 0.0;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        s.qualifier3 = Position::NoQualifier;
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
        let mut c1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let mut c3 = circ2d(&Ax2d::new(*point3, Dir2d::DX), 0.0);
        let mut func = FunctionTanCuCuCu::new(Elem::Circ(c1), Elem::Circ(c3), Elem::Curve(cu2));
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[1] = 0.0;
        umin[3] = cu2.first_parameter();
        umin[2] = 0.0;
        umax[1] = 2.0 * PI;
        umax[3] = cu2.last_parameter();
        umax[2] = 2.0 * PI;
        ufirst[1] = param1;
        ufirst[2] = PI;
        ufirst[3] = param2;
        tol_2[1] = 2e-15 * PI;
        tol_2[2] = 2e-15 * PI;
        tol_2[3] = curve_tool::eps_x(cu2, tolerance.abs());
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            func.evaluate(&ufirst, &mut umin)?;
            let mut centre1 = *c1.location();
            let mut r1 = c1.radius();
            let mut point1 = Pnt2d::from_xy(centre1.xy() + r1 * XY::new(sin_cos(ufirst[1]).1, sin_cos(ufirst[1]).0));
            let mut point2: Pnt2d;
            let mut tan2: Vec2d;
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            let mut circ = ana::Circ2d3Tan::pnt_pnt_pnt(&point1, &point2, point3, tol)?;
            if circ.is_done() {
                s.cirsol = circ.this_solution(1)?;
                let mut centre = *s.cirsol.location();
                let mut tan1 = Vec2d::new(-sin_cos(ufirst[1]).0, sin_cos(ufirst[1]).1);
                let mut tan3 = Vec2d::new(-sin_cos(ufirst[3]).0, sin_cos(ufirst[3]).1);
                let mut normetan2 = tan2.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &centre);
                let mut vec2 = Vec2d::from_points(&point2, &centre);
                let mut vec3 = Vec2d::from_points(point3, &centre);
                let mut normevec1 = vec1.magnitude();
                let mut normevec2 = vec2.magnitude();
                let mut normevec3 = vec3.magnitude();
                let mut dot1: f64;
                let mut dot2: f64;
                let mut dot3: f64;
                if normevec1 >= RESOLUTION {
                    dot1 = vec1.dot(&tan1) / normevec1;
                } else {
                    dot1 = 0.0;
                }
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    dot2 = vec2.dot(&tan2) / (normevec2 * normetan2);
                } else {
                    dot2 = 0.0;
                }
                if normevec3 >= RESOLUTION {
                    dot3 = vec3.dot(&tan3) / normevec3;
                } else {
                    dot3 = 0.0;
                }
                tol = 1e-12;
                if dot1 <= tol && dot2 <= tol && dot3 <= tol {
                    let mut dist = centre1.distance(&centre);
                    let mut rsol = s.cirsol.radius();
                    if qualified1.is_unqualified()
                        || qualified1.is_enclosing() && rsol >= r1 && dist <= rsol
                        || qualified1.is_outside() && dist >= rsol
                        || qualified1.is_enclosed() && rsol <= r1 && dist <= rsol
                    {
                        let mut angle1 = vec2.angle(&tan2)?;
                        if qualified2.is_unqualified()
                            || qualified2.is_enclosing() && angle1 <= 0.0
                            || qualified2.is_outside() && angle1 >= 0.0
                            || qualified2.is_enclosed() && angle1 <= 0.0
                        {
                            s.qualifier1 = qualified1.qualifier();
                            s.qualifier2 = qualified2.qualifier();
                            s.qualifier3 = Position::NoQualifier;
                            s.pararg1 = ufirst[1];
                            s.par1sol = 0.0;
                            s.pnttg1sol = point1;
                            s.pararg2 = ufirst[2];
                            s.pnttg2sol = point2;
                            s.par2sol = 0.0;
                            s.pararg3 = 0.0;
                            s.pnttg3sol = *point3;
                            s.par3sol = 0.0;
                            s.well_done = true;
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3TanIter::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Circ2d3TanIter::ThisSolution()
    pub fn this_solution(&self) -> Result<Circ2d> {
        Ok(self.cirsol)
    }

    /// Geom2dGcc_Circ2d3TanIter::WhichQualifier(GccEnt_Position Qualif1, GccEnt_Position Qualif2, GccEnt_Position Qualif3)
    pub fn which_qualifier(&self) -> Result<(Position, Position, Position)> {
        let qualif1: Position;
        let qualif2: Position;
        let qualif3: Position;

        if !self.well_done {
            return Err(Error::NotDone);
        } else {
            qualif1 = self.qualifier1;
            qualif2 = self.qualifier2;
            qualif3 = self.qualifier3;
        }
        Ok((qualif1, qualif2, qualif3))
    }

    /// Geom2dGcc_Circ2d3TanIter::Tangency1(double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency1(&self) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else {
            if self.the_same1 as i32 == 0 {
                par_sol = self.par1sol;
                par_arg = self.pararg1;
                pnt_sol = self.pnttg1sol;
            } else {
                return Err(Error::NotDone);
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2d3TanIter::Tangency2(double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency2(&self) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else {
            par_sol = self.par2sol;
            par_arg = self.pararg2;
            pnt_sol = self.pnttg2sol;
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2d3TanIter::Tangency3(double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency3(&self) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else {
            par_sol = self.par3sol;
            par_arg = self.pararg3;
            pnt_sol = self.pnttg3sol;
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2d3TanIter::IsTheSame1()
    pub fn is_the_same1(&self) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if self.the_same1 as i32 == 0 {
            return Ok(false);
        }
        Ok(true)
    }

    /// Geom2dGcc_Circ2d3TanIter::IsTheSame2()
    pub fn is_the_same2(&self) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if self.the_same3 as i32 == 0 {
            return Ok(false);
        }
        Ok(true)
    }

    /// Geom2dGcc_Circ2d3TanIter::IsTheSame3()
    pub fn is_the_same3(&self) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        Ok(true)
    }
}
