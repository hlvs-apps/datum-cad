// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Circ2d2TanOnIter.

use super::curve_tool;
use super::curve_tool::QualifiedCurve;
use super::functions::{Elem, FunctionTanCuCuOnCu};
use crate::ent::{Position, QualifiedCirc, QualifiedLin};
use crate::error::{Error, Result};
use crate::util::{circ2d, cmax, RESOLUTION};
use occt_geom::Geom2dAdaptorCurve;
use occt_gp::{elclib, sin_cos, Ax2d, Circ2d, Dir2d, Lin2d, Pnt2d, Vec2d, XY};
use occt_math::{FunctionSetRoot, Vector};
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct Circ2d2TanOnIter {
    well_done: bool,
    cirsol: Circ2d,
    qualifier1: Position,
    qualifier2: Position,
    the_same1: bool,
    the_same2: bool,
    pnttg1sol: Pnt2d,
    pnttg2sol: Pnt2d,
    pntcen: Pnt2d,
    par1sol: f64,
    par2sol: f64,
    pararg1: f64,
    pararg2: f64,
    parcen3: f64,
}

impl Circ2d2TanOnIter {
    fn empty() -> Circ2d2TanOnIter {
        Circ2d2TanOnIter {
            well_done: false,
            cirsol: Circ2d::default(),
            qualifier1: Position::default(),
            qualifier2: Position::default(),
            the_same1: false,
            the_same2: false,
            pnttg1sol: Pnt2d::default(),
            pnttg2sol: Pnt2d::default(),
            pntcen: Pnt2d::default(),
            par1sol: 0.0,
            par2sol: 0.0,
            pararg1: 0.0,
            pararg2: 0.0,
            parcen3: 0.0,
        }
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Geom2dGcc_Circ2d2TanOnIter(GccEnt_QualifiedLin Qualified1, Geom2dGcc_QCurve Qualified2, gp_Lin2d OnLine, double Param1, double Param2, double Param3, double Tolang)
    pub fn lin_curve_lin(
        qualified1: &QualifiedLin,
        qualified2: &QualifiedCurve,
        on_line: &Lin2d,
        param1: f64,
        param2: f64,
        param3: f64,
        tolang: f64,
    ) -> Result<Circ2d2TanOnIter> {
        let mut s = Circ2d2TanOnIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.parcen3 = 0.0;
        s.well_done = false;
        let mut tol = tolang.abs();
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut dirx = Dir2d::DX;
        let mut l1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let mut umin = Vector::new(1, 4);
        let mut umax = Vector::new(1, 4);
        let mut ufirst = Vector::new(1, 4);
        let mut tol_2 = Vector::new(1, 4);
        umin[1] = -f64::MAX;
        umin[2] = cu2.first_parameter();
        umin[3] = -f64::MAX;
        umin[4] = 0.0;
        umax[1] = f64::MAX;
        umax[2] = cu2.last_parameter();
        umax[3] = f64::MAX;
        umax[4] = f64::MAX;
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = 1e-15;
        tol_2[2] = curve_tool::eps_x(cu2, tolang);
        tol_2[3] = tol_2[1];
        tol_2[4] = tol_2[1];
        let mut point1 = elclib::value_lin2d(param1, &l1);
        let mut point2 = cu2.value(param2)?;
        let mut point3 = elclib::value_lin2d(param3, on_line);
        ufirst[4] = (point3.distance(&point2) + point3.distance(&point1)) / 2.0;
        let mut func = FunctionTanCuCuOnCu::new(
            Elem::Lin(l1),
            Elem::Curve(cu2),
            Elem::Lin(*on_line),
            cmax(ufirst[4], tol),
        );
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        func.evaluate(&ufirst, &mut umin)?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut tan1: Vec2d;
            let mut tan2: Vec2d;
            (point1, tan1) = elclib::d1_lin2d(ufirst[1], &l1);
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            let mut tan3 = Vec2d::from_xy(on_line.direction().xy());
            let mut point3new = Pnt2d::from_xy(on_line.location().xy() + ufirst[3] * tan3.xy());
            let mut dist1 = point3new.distance(&point1);
            let mut dist2 = point3new.distance(&point2);
            if (dist1 - dist2).abs() / 2.0 <= tol {
                s.cirsol = circ2d(&Ax2d::new(point3new, dirx), (dist1 + dist2) / 2.0);
                let mut normetan2 = tan2.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &point3new);
                let mut vec2 = Vec2d::from_points(&point2, &point3new);
                let mut normevec2 = vec2.magnitude();
                let mut angle2: f64;
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    angle2 = vec2.angle(&tan2)?;
                } else {
                    angle2 = 0.0;
                }
                let mut pscal = point3new.xy().dot(XY::new(-l1.direction().y(), l1.direction().x()));
                if qualified1.is_unqualified()
                    || qualified1.is_outside() && pscal <= 0.0
                    || qualified1.is_enclosed() && pscal >= 0.0
                {
                    if qualified2.is_unqualified()
                        || qualified2.is_enclosing() && angle2 <= 0.0
                        || qualified2.is_outside() && angle2 >= 0.0
                        || qualified2.is_enclosed() && angle2 <= 0.0
                    {
                        s.qualifier1 = qualified1.qualifier();
                        s.qualifier2 = qualified2.qualifier();
                        s.pnttg1sol = point1;
                        s.pararg1 = ufirst[1];
                        s.par1sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg1sol);
                        s.pnttg2sol = point2;
                        s.pararg2 = ufirst[2];
                        s.par2sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg2sol);
                        s.pntcen = point3new;
                        s.parcen3 = ufirst[3];
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Geom2dGcc_Circ2d2TanOnIter(Geom2dGcc_QCurve Qualified1, Geom2dGcc_QCurve Qualified2, gp_Lin2d OnLine, double Param1, double Param2, double Param3, double Tolerance)
    pub fn curve_curve_lin(
        qualified1: &QualifiedCurve,
        qualified2: &QualifiedCurve,
        on_line: &Lin2d,
        param1: f64,
        param2: f64,
        param3: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnIter> {
        let mut s = Circ2d2TanOnIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.parcen3 = 0.0;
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
        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        let cu1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let mut umin = Vector::new(1, 4);
        let mut umax = Vector::new(1, 4);
        let mut ufirst = Vector::new(1, 4);
        let mut tol_2 = Vector::new(1, 4);
        umin[1] = cu1.first_parameter();
        umin[2] = cu2.first_parameter();
        umin[3] = -f64::MAX;
        umin[4] = 0.0;
        umax[1] = cu1.last_parameter();
        umax[2] = cu2.last_parameter();
        umax[3] = f64::MAX;
        umax[4] = f64::MAX;
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = curve_tool::eps_x(cu1, tolerance.abs());
        tol_2[2] = curve_tool::eps_x(cu2, tolerance.abs());
        tol_2[3] = 1e-15;
        tol_2[4] = tol / 10.0;
        let mut point1 = cu1.value(param1)?;
        let mut point2 = cu2.value(param2)?;
        let mut point3 = elclib::value_lin2d(param3, on_line);
        ufirst[4] = (point3.distance(&point2) + point3.distance(&point1)) / 2.0;
        let mut func = FunctionTanCuCuOnCu::new(
            Elem::Curve(cu1),
            Elem::Curve(cu2),
            Elem::Lin(*on_line),
            cmax(ufirst[4], tol),
        );
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        func.evaluate(&ufirst, &mut umin)?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut tan1: Vec2d;
            let mut tan2: Vec2d;
            (point1, tan1) = curve_tool::d1(cu1, ufirst[1])?;
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            let mut tan3 = Vec2d::from_xy(on_line.direction().xy());
            let mut point3new = Pnt2d::from_xy(on_line.location().xy() + ufirst[3] * tan3.xy());
            let mut dist1 = point3new.distance(&point1);
            let mut dist2 = point3new.distance(&point2);
            if (dist1 + dist2) / 2.0 < tol {
                return Ok(s);
            }
            if (dist1 - dist2).abs() / 2.0 <= tol {
                s.cirsol = circ2d(&Ax2d::new(point3new, dirx), (dist1 + dist2) / 2.0);
                let mut normetan1 = tan1.magnitude();
                let mut normetan2 = tan2.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &point3new);
                let mut vec2 = Vec2d::from_points(&point2, &point3new);
                let mut normevec1 = vec1.magnitude();
                let mut normevec2 = vec2.magnitude();
                let mut angle1: f64;
                let mut angle2: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    angle1 = vec1.angle(&tan1)?;
                } else {
                    angle1 = 0.0;
                }
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    angle2 = vec2.angle(&tan2)?;
                } else {
                    angle2 = 0.0;
                }
                if qualified1.is_unqualified()
                    || qualified1.is_enclosing() && angle1 <= 0.0
                    || qualified1.is_outside() && angle1 >= 0.0
                    || qualified1.is_enclosed() && angle1 <= 0.0
                {
                    if qualified2.is_unqualified()
                        || qualified2.is_enclosing() && angle2 <= 0.0
                        || qualified2.is_outside() && angle2 >= 0.0
                        || qualified2.is_enclosed() && angle2 <= 0.0
                    {
                        s.qualifier1 = qualified1.qualifier();
                        s.qualifier2 = qualified2.qualifier();
                        s.pnttg1sol = point1;
                        s.pararg1 = ufirst[1];
                        s.par1sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg1sol);
                        s.pnttg2sol = point2;
                        s.pararg2 = ufirst[2];
                        s.par2sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg2sol);
                        s.pntcen = point3new;
                        s.parcen3 = ufirst[3];
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Geom2dGcc_Circ2d2TanOnIter(Geom2dGcc_QCurve Qualified1, gp_Pnt2d Point2, gp_Lin2d OnLine, double Param1, double Param2, double Tolerance)
    pub fn curve_pnt_lin(
        qualified1: &QualifiedCurve,
        point2: &Pnt2d,
        on_line: &Lin2d,
        param1: f64,
        param2: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnIter> {
        let mut s = Circ2d2TanOnIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.parcen3 = 0.0;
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
        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        let cu1 = qualified1.qualified();
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[1] = cu1.first_parameter();
        umin[2] = -f64::MAX;
        umin[3] = 0.0;
        umax[1] = cu1.last_parameter();
        umax[2] = f64::MAX;
        umax[3] = f64::MAX;
        ufirst[1] = param1;
        ufirst[2] = param2;
        tol_2[1] = curve_tool::eps_x(cu1, tolerance.abs());
        tol_2[2] = 1e-15;
        tol_2[3] = tol / 10.0;
        let mut point1 = cu1.value(param1)?;
        let mut point3 = elclib::value_lin2d(param2, on_line);
        ufirst[3] = (point3.distance(point2) + point3.distance(&point1)) / 2.0;
        let mut func = FunctionTanCuCuOnCu::new(
            Elem::Curve(cu1),
            Elem::Pnt(*point2),
            Elem::Lin(*on_line),
            cmax(ufirst[3], tol),
        );
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        func.evaluate(&ufirst, &mut umin)?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut point1new: Pnt2d;
            let mut point3new: Pnt2d;
            let mut tan1: Vec2d;
            let mut tan3: Vec2d;
            (point1new, tan1) = curve_tool::d1(cu1, ufirst[1])?;
            (point3new, tan3) = elclib::d1_lin2d(ufirst[2], on_line);
            let mut dist1 = point3new.distance(&point1new);
            let mut dist2 = point3new.distance(point2);
            if (dist1 - dist2).abs() / 2.0 <= tol {
                s.cirsol = circ2d(&Ax2d::new(point3new, dirx), (dist1 + dist2) / 2.0);
                let mut normetan1 = tan1.magnitude();
                let mut vec1 = Vec2d::from_points(&point1new, &point3new);
                let mut normevec1 = vec1.magnitude();
                let mut angle1: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    angle1 = vec1.angle(&tan1)?;
                } else {
                    angle1 = 0.0;
                }
                if qualified1.is_unqualified()
                    || qualified1.is_enclosing() && angle1 <= 0.0
                    || qualified1.is_outside() && angle1 >= 0.0
                    || qualified1.is_enclosed() && angle1 <= 0.0
                {
                    s.qualifier1 = qualified1.qualifier();
                    s.qualifier2 = Position::NoQualifier;
                    s.pnttg1sol = point1new;
                    s.pararg1 = ufirst[1];
                    s.par1sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg1sol);
                    s.pnttg2sol = *point2;
                    s.pararg2 = ufirst[2];
                    s.par2sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg2sol);
                    s.pntcen = point3new;
                    s.parcen3 = ufirst[3];
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Geom2dGcc_Circ2d2TanOnIter(GccEnt_QualifiedCirc Qualified1, Geom2dGcc_QCurve Qualified2, gp_Lin2d OnLine, double Param1, double Param2, double Param3, double Tolerance)
    pub fn circ_curve_lin(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCurve,
        on_line: &Lin2d,
        param1: f64,
        param2: f64,
        param3: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnIter> {
        let mut s = Circ2d2TanOnIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.parcen3 = 0.0;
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
        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        let mut c1 = qualified1.qualified();
        let mut r1 = c1.radius();
        let cu2 = qualified2.qualified();
        let mut umin = Vector::new(1, 4);
        let mut umax = Vector::new(1, 4);
        let mut ufirst = Vector::new(1, 4);
        let mut tol_2 = Vector::new(1, 4);
        umin[1] = -f64::MAX;
        umin[2] = cu2.first_parameter();
        umin[3] = -f64::MAX;
        umin[4] = 0.0;
        umax[1] = f64::MAX;
        umax[2] = cu2.last_parameter();
        umax[3] = f64::MAX;
        umax[4] = f64::MAX;
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = 2e-15 * PI;
        tol_2[2] = curve_tool::eps_x(cu2, tolerance.abs());
        tol_2[3] = 1e-15;
        tol_2[4] = tol / 10.0;
        let mut point1 = elclib::value_circ2d(param1, &c1);
        let mut point2 = cu2.value(param2)?;
        let mut point3 = elclib::value_lin2d(param3, on_line);
        ufirst[4] = (point3.distance(&point2) + point3.distance(&point1)) / 2.0;
        let mut func = FunctionTanCuCuOnCu::new(
            Elem::Circ(c1),
            Elem::Curve(cu2),
            Elem::Lin(*on_line),
            cmax(ufirst[4], tol),
        );
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        func.evaluate(&ufirst, &mut umin)?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut tan1: Vec2d;
            let mut tan2: Vec2d;
            let mut nor2: Vec2d;
            (point1, tan1, nor2) = elclib::d2_circ2d(ufirst[1], &c1);
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            point3 = elclib::value_lin2d(ufirst[1], on_line);
            let mut dist1 = point3.distance(&point1);
            let mut dist2 = point3.distance(&point2);
            if (dist1 - dist2).abs() / 2.0 <= tol {
                s.cirsol = circ2d(&Ax2d::new(point3, dirx), (dist1 + dist2) / 2.0);
                let mut normetan2 = tan2.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &point3);
                let mut vec2 = Vec2d::from_points(&point2, &point3);
                let mut normevec2 = vec2.magnitude();
                let mut angle2: f64;
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    angle2 = vec2.angle(&tan2)?;
                } else {
                    angle2 = 0.0;
                }
                let mut dist = c1.location().distance(&point3);
                let mut rsol = s.cirsol.radius();
                if qualified1.is_unqualified()
                    || qualified1.is_enclosing() && rsol >= r1 && dist <= rsol
                    || qualified1.is_outside() && dist >= rsol
                    || qualified1.is_enclosed() && rsol <= r1 && dist <= rsol
                {
                    if qualified2.is_unqualified()
                        || qualified2.is_enclosing() && angle2 <= 0.0
                        || qualified2.is_outside() && angle2 >= 0.0
                        || qualified2.is_enclosed() && angle2 <= 0.0
                    {
                        s.qualifier1 = qualified1.qualifier();
                        s.qualifier2 = qualified2.qualifier();
                        s.pnttg1sol = point1;
                        s.pararg1 = ufirst[1];
                        s.par1sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg1sol);
                        s.pnttg2sol = point2;
                        s.pararg2 = ufirst[2];
                        s.par2sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg2sol);
                        s.pntcen = point3;
                        s.parcen3 = ufirst[3];
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Geom2dGcc_Circ2d2TanOnIter(GccEnt_QualifiedCirc Qualified1, Geom2dGcc_QCurve Qualified2, gp_Circ2d OnCirc, double Param1, double Param2, double Param3, double Tolerance)
    pub fn circ_curve_circ(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCurve,
        on_circ: &Circ2d,
        param1: f64,
        param2: f64,
        param3: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnIter> {
        let mut s = Circ2d2TanOnIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.parcen3 = 0.0;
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
        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        let mut c1 = qualified1.qualified();
        let mut r1 = c1.radius();
        let cu2 = qualified2.qualified();
        let mut umin = Vector::new(1, 4);
        let mut umax = Vector::new(1, 4);
        let mut ufirst = Vector::new(1, 4);
        let mut tol_2 = Vector::new(1, 4);
        umin[1] = -f64::MAX;
        umin[2] = cu2.first_parameter();
        umin[3] = -f64::MAX;
        umin[4] = 0.0;
        umax[1] = f64::MAX;
        umax[2] = cu2.last_parameter();
        umax[3] = f64::MAX;
        umax[4] = f64::MAX;
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = 2e-15 * PI;
        tol_2[2] = curve_tool::eps_x(cu2, tolerance.abs());
        tol_2[3] = 2e-15 * PI;
        tol_2[4] = tol / 10.0;
        let mut point1 = elclib::value_circ2d(param1, &c1);
        let mut point2 = cu2.value(param2)?;
        let mut point3 = elclib::value_circ2d(param3, on_circ);
        ufirst[4] = (point3.distance(&point2) + point3.distance(&point1)) / 2.0;
        let mut func = FunctionTanCuCuOnCu::new(
            Elem::Circ(c1),
            Elem::Curve(cu2),
            Elem::Circ(*on_circ),
            cmax(ufirst[4], tol),
        );
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        func.evaluate(&ufirst, &mut umin)?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut tan1: Vec2d;
            let mut tan2: Vec2d;
            (point1, tan1) = elclib::d1_circ2d(ufirst[1], &c1);
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            point3 = elclib::value_circ2d(ufirst[3], on_circ);
            let mut dist1 = point3.distance(&point1);
            let mut dist2 = point3.distance(&point2);
            if (dist1 - dist2).abs() / 2.0 <= tol {
                s.cirsol = circ2d(&Ax2d::new(point3, dirx), (dist1 + dist2) / 2.0);
                let mut normetan2 = tan2.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &point3);
                let mut vec2 = Vec2d::from_points(&point2, &point3);
                let mut normevec2 = vec2.magnitude();
                let mut angle2: f64;
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    angle2 = vec2.angle(&tan2)?;
                } else {
                    angle2 = 0.0;
                }
                let mut dist = c1.location().distance(&point3);
                let mut rsol = s.cirsol.radius();
                if qualified1.is_unqualified()
                    || qualified1.is_enclosing() && rsol >= r1 && dist <= rsol
                    || qualified1.is_outside() && dist >= rsol
                    || qualified1.is_enclosed() && rsol <= r1 && dist <= rsol
                {
                    if qualified2.is_unqualified()
                        || qualified2.is_enclosing() && angle2 <= 0.0
                        || qualified2.is_outside() && angle2 >= 0.0
                        || qualified2.is_enclosed() && angle2 <= 0.0
                    {
                        s.qualifier1 = qualified1.qualifier();
                        s.qualifier2 = qualified2.qualifier();
                        s.pnttg1sol = point1;
                        s.pararg1 = ufirst[1];
                        s.par1sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg1sol);
                        s.pnttg2sol = point2;
                        s.pararg2 = ufirst[2];
                        s.par2sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg2sol);
                        s.pntcen = point3;
                        s.parcen3 = ufirst[3];
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Geom2dGcc_Circ2d2TanOnIter(GccEnt_QualifiedLin Qualified1, Geom2dGcc_QCurve Qualified2, gp_Circ2d OnCirc, double Param1, double Param2, double Param3, double Tolerance)
    pub fn lin_curve_circ(
        qualified1: &QualifiedLin,
        qualified2: &QualifiedCurve,
        on_circ: &Circ2d,
        param1: f64,
        param2: f64,
        param3: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnIter> {
        let mut s = Circ2d2TanOnIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.parcen3 = 0.0;
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        let mut l1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let mut umin = Vector::new(1, 4);
        let mut umax = Vector::new(1, 4);
        let mut ufirst = Vector::new(1, 4);
        let mut tol_2 = Vector::new(1, 4);
        umin[1] = -f64::MAX;
        umin[2] = cu2.first_parameter();
        umin[3] = -f64::MAX;
        umin[4] = 0.0;
        umax[1] = f64::MAX;
        umax[2] = cu2.last_parameter();
        umax[3] = f64::MAX;
        umax[4] = f64::MAX;
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = 1e-15;
        tol_2[2] = curve_tool::eps_x(cu2, tolerance.abs());
        tol_2[3] = 2e-15 * PI;
        tol_2[4] = tol / 10.0;
        let mut point1 = elclib::value_lin2d(param1, &l1);
        let mut point2 = cu2.value(param2)?;
        let mut point3 = elclib::value_circ2d(param3, on_circ);
        ufirst[4] = (point3.distance(&point2) + point3.distance(&point1)) / 2.0;
        let mut func = FunctionTanCuCuOnCu::new(
            Elem::Lin(l1),
            Elem::Curve(cu2),
            Elem::Circ(*on_circ),
            cmax(ufirst[4], tol),
        );
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        func.evaluate(&ufirst, &mut umin)?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut point1new: Pnt2d;
            let mut point2new: Pnt2d;
            let mut tan1: Vec2d;
            let mut tan2: Vec2d;
            (point1new, tan1) = elclib::d1_lin2d(ufirst[1], &l1);
            (point2new, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            point3 = elclib::value_circ2d(ufirst[3], on_circ);
            let mut dist1 = point3.distance(&point1new);
            let mut dist2 = point3.distance(&point2new);
            if (dist1 - dist2).abs() / 2.0 <= tol {
                s.cirsol = circ2d(&Ax2d::new(point3, dirx), (dist1 + dist2) / 2.0);
                let mut normetan2 = tan2.magnitude();
                let mut vec1 = Vec2d::from_points(&point1new, &point3);
                let mut vec2 = Vec2d::from_points(&point2new, &point3);
                let mut normevec2 = vec2.magnitude();
                let mut angle2: f64;
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    angle2 = vec2.angle(&tan2)?;
                } else {
                    angle2 = 0.0;
                }
                let mut pscal = point3.xy().dot(XY::new(-l1.direction().y(), l1.direction().x()));
                if qualified1.is_unqualified()
                    || qualified1.is_outside() && pscal <= 0.0
                    || qualified1.is_enclosed() && pscal >= 0.0
                {
                    if qualified2.is_unqualified()
                        || qualified2.is_enclosing() && angle2 <= 0.0
                        || qualified2.is_outside() && angle2 >= 0.0
                        || qualified2.is_enclosed() && angle2 <= 0.0
                    {
                        s.qualifier1 = qualified1.qualifier();
                        s.qualifier2 = qualified2.qualifier();
                        s.pnttg1sol = point1new;
                        s.pararg1 = ufirst[1];
                        s.par1sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg1sol);
                        s.pnttg2sol = point2new;
                        s.pararg2 = ufirst[2];
                        s.par2sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg2sol);
                        s.pntcen = point3;
                        s.parcen3 = ufirst[3];
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Geom2dGcc_Circ2d2TanOnIter(Geom2dGcc_QCurve Qualified1, Geom2dGcc_QCurve Qualified2, gp_Circ2d OnCirc, double Param1, double Param2, double Param3, double Tolerance)
    pub fn curve_curve_circ(
        qualified1: &QualifiedCurve,
        qualified2: &QualifiedCurve,
        on_circ: &Circ2d,
        param1: f64,
        param2: f64,
        param3: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnIter> {
        let mut s = Circ2d2TanOnIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.parcen3 = 0.0;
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
        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        let cu1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let mut umin = Vector::new(1, 4);
        let mut umax = Vector::new(1, 4);
        let mut ufirst = Vector::new(1, 4);
        let mut tol_2 = Vector::new(1, 4);
        umin[1] = cu1.first_parameter();
        umin[2] = cu2.first_parameter();
        umin[3] = -f64::MAX;
        umin[4] = 0.0;
        umax[1] = cu1.last_parameter();
        umax[2] = cu2.last_parameter();
        umax[3] = f64::MAX;
        umax[4] = f64::MAX;
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = curve_tool::eps_x(cu1, tolerance.abs());
        tol_2[2] = curve_tool::eps_x(cu2, tolerance.abs());
        tol_2[3] = 2e-15 * PI;
        tol_2[4] = tol / 10.0;
        let mut point1 = cu1.value(param1)?;
        let mut point2 = cu2.value(param2)?;
        let mut r1 = on_circ.radius();
        let mut point3 = Pnt2d::from_xy(on_circ.location().xy() + r1 * XY::new(sin_cos(param3).1, sin_cos(param3).0));
        ufirst[4] = (point3.distance(&point2) + point3.distance(&point1)) / 2.0;
        let mut func = FunctionTanCuCuOnCu::new(
            Elem::Curve(cu1),
            Elem::Curve(cu2),
            Elem::Circ(*on_circ),
            cmax(ufirst[4], tol),
        );
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        func.evaluate(&ufirst, &mut umin)?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut tan1: Vec2d;
            let mut tan2: Vec2d;
            (point1, tan1) = curve_tool::d1(cu1, ufirst[1])?;
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            point3 = Pnt2d::from_xy(on_circ.location().xy() + r1 * XY::new(sin_cos(ufirst[3]).1, sin_cos(ufirst[3]).0));
            let mut dist1 = point3.distance(&point1);
            let mut dist2 = point3.distance(&point2);
            if (dist1 - dist2).abs() / 2.0 <= tol {
                s.cirsol = circ2d(&Ax2d::new(point3, dirx), (dist1 + dist2) / 2.0);
                let mut normetan1 = tan1.magnitude();
                let mut normetan2 = tan2.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &point3);
                let mut vec2 = Vec2d::from_points(&point2, &point3);
                let mut normevec1 = vec1.magnitude();
                let mut normevec2 = vec2.magnitude();
                let mut angle1: f64;
                let mut angle2: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    angle1 = vec1.angle(&tan1)?;
                } else {
                    angle1 = 0.0;
                }
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    angle2 = vec2.angle(&tan2)?;
                } else {
                    angle2 = 0.0;
                }
                if qualified1.is_unqualified()
                    || qualified1.is_enclosing() && angle1 <= 0.0
                    || qualified1.is_outside() && angle1 >= 0.0
                    || qualified1.is_enclosed() && angle1 <= 0.0
                {
                    if qualified2.is_unqualified()
                        || qualified2.is_enclosing() && angle2 <= 0.0
                        || qualified2.is_outside() && angle2 >= 0.0
                        || qualified2.is_enclosed() && angle2 <= 0.0
                    {
                        s.qualifier1 = qualified1.qualifier();
                        s.qualifier2 = qualified2.qualifier();
                        s.pararg1 = ufirst[1];
                        s.par1sol = 0.0;
                        s.pnttg1sol = point1;
                        s.pararg2 = ufirst[2];
                        s.pnttg2sol = point2;
                        s.par2sol = s.pnttg2sol.distance(&s.pnttg1sol);
                        s.pntcen = point3;
                        s.parcen3 = ufirst[3];
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Geom2dGcc_Circ2d2TanOnIter(Geom2dGcc_QCurve Qualified1, gp_Pnt2d Point2, gp_Circ2d OnCirc, double Param1, double Param2, double Tolerance)
    pub fn curve_pnt_circ(
        qualified1: &QualifiedCurve,
        point2: &Pnt2d,
        on_circ: &Circ2d,
        param1: f64,
        param2: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnIter> {
        let mut s = Circ2d2TanOnIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.parcen3 = 0.0;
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
        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        let cu1 = qualified1.qualified();
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[1] = cu1.first_parameter();
        umin[2] = -f64::MAX;
        umin[3] = 0.0;
        umax[1] = cu1.last_parameter();
        umax[2] = f64::MAX;
        umax[3] = f64::MAX;
        ufirst[1] = param1;
        ufirst[2] = param2;
        tol_2[1] = curve_tool::eps_x(cu1, tolerance.abs());
        tol_2[2] = 2e-15 * PI;
        tol_2[3] = tol / 10.0;
        let mut point1 = cu1.value(param1)?;
        let mut point3 = elclib::value_circ2d(param2, on_circ);
        ufirst[3] = (point3.distance(point2) + point3.distance(&point1)) / 2.0;
        let mut func = FunctionTanCuCuOnCu::new(
            Elem::Curve(cu1),
            Elem::Pnt(*point2),
            Elem::Circ(*on_circ),
            cmax(ufirst[3], tol),
        );
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        func.evaluate(&ufirst, &mut umin)?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut point1new: Pnt2d;
            let mut point3new: Pnt2d;
            let mut tan1: Vec2d;
            let mut tan3: Vec2d;
            (point1new, tan1) = curve_tool::d1(cu1, ufirst[1])?;
            (point3new, tan3) = elclib::d1_circ2d(ufirst[2], on_circ);
            let mut dist1 = point3new.distance(&point1new);
            let mut dist2 = point3new.distance(point2);
            if (dist1 - dist2).abs() / 2.0 <= tol {
                s.cirsol = circ2d(&Ax2d::new(point3new, dirx), (dist1 + dist2) / 2.0);
                let mut normetan1 = tan1.magnitude();
                let mut vec1 = Vec2d::from_points(&point1new, &point3new);
                let mut normevec1 = vec1.magnitude();
                let mut angle1: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    angle1 = vec1.angle(&tan1)?;
                } else {
                    angle1 = 0.0;
                }
                if qualified1.is_unqualified()
                    || qualified1.is_enclosing() && angle1 <= 0.0
                    || qualified1.is_outside() && angle1 >= 0.0
                    || qualified1.is_enclosed() && angle1 <= 0.0
                {
                    s.qualifier1 = qualified1.qualifier();
                    s.qualifier2 = Position::NoQualifier;
                    s.pnttg1sol = point1new;
                    s.pararg1 = ufirst[1];
                    s.par1sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg1sol);
                    s.pnttg2sol = *point2;
                    s.pararg2 = 0.0;
                    s.par2sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg2sol);
                    s.pntcen = point3new;
                    s.parcen3 = ufirst[3];
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Geom2dGcc_Circ2d2TanOnIter(Geom2dGcc_QCurve Qualified1, Geom2dGcc_QCurve Qualified2, Geom2dAdaptor_Curve OnCurv, double Param1, double Param2, double Param3, double Tolerance)
    pub fn curve_curve_curve(
        qualified1: &QualifiedCurve,
        qualified2: &QualifiedCurve,
        on_curv: &Geom2dAdaptorCurve,
        param1: f64,
        param2: f64,
        param3: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnIter> {
        let mut s = Circ2d2TanOnIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.parcen3 = 0.0;
        s.well_done = false;
        let mut tol = tolerance.abs();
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
        let mut dirx = Dir2d::DX;
        let cu1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let mut umin = Vector::new(1, 4);
        let mut umax = Vector::new(1, 4);
        let mut ufirst = Vector::new(1, 4);
        let mut tol_2 = Vector::new(1, 4);
        umin[1] = cu1.first_parameter();
        umin[2] = cu2.first_parameter();
        umin[3] = on_curv.first_parameter();
        umin[4] = 0.0;
        umax[1] = cu1.last_parameter();
        umax[2] = cu2.last_parameter();
        umax[3] = on_curv.last_parameter();
        umax[4] = f64::MAX;
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param3;
        tol_2[1] = curve_tool::eps_x(cu1, tolerance.abs());
        tol_2[2] = curve_tool::eps_x(cu2, tolerance.abs());
        tol_2[3] = curve_tool::eps_x(on_curv, tolerance.abs());
        tol_2[4] = tol / 10.0;
        let mut point1 = cu1.value(param1)?;
        let mut point2 = cu2.value(param2)?;
        let mut point3 = on_curv.value(param3)?;
        ufirst[4] = (point3.distance(&point2) + point3.distance(&point1)) / 2.0;
        let mut func = FunctionTanCuCuOnCu::new(
            Elem::Curve(cu1),
            Elem::Curve(cu2),
            Elem::Curve(on_curv),
            cmax(ufirst[4], tol),
        );
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        func.evaluate(&ufirst, &mut umin)?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut tan1: Vec2d;
            let mut tan2: Vec2d;
            let mut tan3: Vec2d;
            (point1, tan1) = curve_tool::d1(cu1, ufirst[1])?;
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            (point3, tan3) = curve_tool::d1(on_curv, ufirst[3])?;
            let mut dist1 = point3.distance(&point1);
            let mut dist2 = point3.distance(&point2);
            if (dist1 - dist2).abs() / 2.0 <= tol {
                s.cirsol = circ2d(&Ax2d::new(point3, dirx), (dist1 + dist2) / 2.0);
                let mut normetan1 = tan1.magnitude();
                let mut normetan2 = tan2.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &point3);
                let mut vec2 = Vec2d::from_points(&point2, &point3);
                let mut normevec1 = vec1.magnitude();
                let mut normevec2 = vec2.magnitude();
                let mut angle1: f64;
                let mut angle2: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    angle1 = vec1.angle(&tan1)?;
                } else {
                    angle1 = 0.0;
                }
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    angle2 = vec2.angle(&tan2)?;
                } else {
                    angle2 = 0.0;
                }
                if qualified1.is_unqualified()
                    || qualified1.is_enclosing() && angle1 <= 0.0
                    || qualified1.is_outside() && angle1 >= 0.0
                    || qualified1.is_enclosed() && angle1 <= 0.0
                {
                    if qualified2.is_unqualified()
                        || qualified2.is_enclosing() && angle2 <= 0.0
                        || qualified2.is_outside() && angle2 >= 0.0
                        || qualified2.is_enclosed() && angle2 <= 0.0
                    {
                        s.qualifier1 = qualified1.qualifier();
                        s.qualifier2 = qualified2.qualifier();
                        s.pararg1 = ufirst[1];
                        s.par1sol = 0.0;
                        s.pnttg1sol = point1;
                        s.pararg2 = ufirst[2];
                        s.pnttg2sol = point2;
                        s.par2sol = s.pnttg2sol.distance(&s.pnttg1sol);
                        s.pntcen = point3;
                        s.parcen3 = ufirst[3];
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Geom2dGcc_Circ2d2TanOnIter(GccEnt_QualifiedCirc Qualified1, Geom2dGcc_QCurve Qualified2, Geom2dAdaptor_Curve OnCurv, double Param1, double Param2, double ParamOn, double Tolerance)
    pub fn circ_curve_curve(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCurve,
        on_curv: &Geom2dAdaptorCurve,
        param1: f64,
        param2: f64,
        param_on: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnIter> {
        let mut s = Circ2d2TanOnIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.parcen3 = 0.0;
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
        let mut tol = tolerance.abs();
        let mut c1 = qualified1.qualified();
        let mut r1 = c1.radius();
        let cu2 = qualified2.qualified();
        let mut umin = Vector::new(1, 4);
        let mut umax = Vector::new(1, 4);
        let mut ufirst = Vector::new(1, 4);
        let mut tol_2 = Vector::new(1, 4);
        umin[1] = -f64::MAX;
        umin[2] = cu2.first_parameter();
        umin[3] = on_curv.first_parameter();
        umin[4] = 0.0;
        umax[1] = f64::MAX;
        umax[2] = cu2.last_parameter();
        umax[3] = on_curv.last_parameter();
        umax[4] = f64::MAX;
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param_on;
        tol_2[1] = 2e-15 * PI;
        tol_2[2] = curve_tool::eps_x(cu2, tolerance.abs());
        tol_2[3] = curve_tool::eps_x(on_curv, tolerance.abs());
        tol_2[4] = tol / 10.0;
        let mut point1 = elclib::value_circ2d(param1, &c1);
        let mut point2 = cu2.value(param2)?;
        let mut point3 = on_curv.value(param_on)?;
        ufirst[4] = (point3.distance(&point2) + point3.distance(&point1)) / 2.0;
        let mut func = FunctionTanCuCuOnCu::new(
            Elem::Circ(c1),
            Elem::Curve(cu2),
            Elem::Curve(on_curv),
            cmax(ufirst[4], tol),
        );
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        func.evaluate(&ufirst, &mut umin)?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut tan1: Vec2d;
            let mut tan2: Vec2d;
            let mut tan3: Vec2d;
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            (point3, tan3) = curve_tool::d1(on_curv, ufirst[3])?;
            (point1, tan1) = elclib::d1_circ2d(ufirst[1], &c1);
            let mut dist1 = point3.distance(&point1);
            let mut dist2 = point3.distance(&point2);
            if (dist1 - dist2).abs() / 2.0 <= tol {
                let mut dirx = Dir2d::DX;
                s.cirsol = circ2d(&Ax2d::new(point3, dirx), (dist1 + dist2) / 2.0);
                let mut normetan2 = tan2.magnitude();
                let mut vec1 = Vec2d::from_points(&Pnt2d::from_xy(point1.xy()), &Pnt2d::from_xy(point3.xy()));
                let mut vec2 = Vec2d::from_points(&Pnt2d::from_xy(point2.xy()), &Pnt2d::from_xy(point3.xy()));
                let mut normevec2 = vec2.magnitude();
                let mut angle2: f64;
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    angle2 = vec2.angle(&tan2)?;
                } else {
                    angle2 = 0.0;
                }
                let mut dist = c1.location().distance(&point3);
                let mut rsol = s.cirsol.radius();
                if qualified1.is_unqualified()
                    || qualified1.is_enclosing() && rsol >= r1 && dist <= rsol
                    || qualified1.is_outside() && dist >= rsol
                    || qualified1.is_enclosed() && rsol <= r1 && dist <= rsol
                {
                    if qualified2.is_unqualified()
                        || qualified2.is_enclosing() && angle2 <= 0.0
                        || qualified2.is_outside() && angle2 >= 0.0
                        || qualified2.is_enclosed() && angle2 <= 0.0
                    {
                        s.qualifier1 = qualified1.qualifier();
                        s.qualifier2 = qualified2.qualifier();
                        s.pnttg1sol = point1;
                        s.pararg1 = ufirst[1];
                        s.par1sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg1sol);
                        s.pnttg2sol = point2;
                        s.pararg2 = ufirst[2];
                        s.par2sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg2sol);
                        s.pntcen = point3;
                        s.parcen3 = ufirst[3];
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Geom2dGcc_Circ2d2TanOnIter(GccEnt_QualifiedLin Qualified1, Geom2dGcc_QCurve Qualified2, Geom2dAdaptor_Curve OnCurv, double Param1, double Param2, double ParamOn, double Tolerance)
    pub fn lin_curve_curve(
        qualified1: &QualifiedLin,
        qualified2: &QualifiedCurve,
        on_curv: &Geom2dAdaptorCurve,
        param1: f64,
        param2: f64,
        param_on: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnIter> {
        let mut s = Circ2d2TanOnIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.parcen3 = 0.0;
        s.well_done = false;
        s.qualifier1 = Position::NoQualifier;
        s.qualifier2 = Position::NoQualifier;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        let mut l1 = qualified1.qualified();
        let cu2 = qualified2.qualified();
        let mut umin = Vector::new(1, 4);
        let mut umax = Vector::new(1, 4);
        let mut ufirst = Vector::new(1, 4);
        let mut tol_2 = Vector::new(1, 4);
        umin[1] = -f64::MAX;
        umin[2] = cu2.first_parameter();
        umin[3] = on_curv.first_parameter();
        umin[4] = 0.0;
        umax[1] = f64::MAX;
        umax[2] = cu2.last_parameter();
        umax[3] = on_curv.last_parameter();
        umax[4] = f64::MAX;
        ufirst[1] = param1;
        ufirst[2] = param2;
        ufirst[3] = param_on;
        tol_2[1] = 1e-15;
        tol_2[2] = curve_tool::eps_x(cu2, tolerance.abs());
        tol_2[3] = curve_tool::eps_x(on_curv, tolerance.abs());
        tol_2[4] = tol / 10.0;
        let mut point1 = elclib::value_lin2d(param1, &l1);
        let mut point2 = cu2.value(param2)?;
        let mut point3 = on_curv.value(param_on)?;
        ufirst[4] = (point3.distance(&point2) + point3.distance(&point1)) / 2.0;
        let mut func = FunctionTanCuCuOnCu::new(
            Elem::Lin(l1),
            Elem::Curve(cu2),
            Elem::Curve(on_curv),
            cmax(ufirst[4], tol),
        );
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        func.evaluate(&ufirst, &mut umin)?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut tan1: Vec2d;
            let mut tan2: Vec2d;
            let mut tan3: Vec2d;
            (point1, tan1) = elclib::d1_lin2d(ufirst[1], &l1);
            (point2, tan2) = curve_tool::d1(cu2, ufirst[2])?;
            (point3, tan3) = curve_tool::d1(on_curv, ufirst[3])?;
            let mut dist1 = point3.distance(&point1);
            let mut dist2 = point3.distance(&point2);
            if (dist1 - dist2).abs() / 2.0 <= tol {
                s.cirsol = circ2d(&Ax2d::new(point3, dirx), (dist1 + dist2) / 2.0);
                let mut normetan2 = tan2.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &point3);
                let mut vec2 = Vec2d::from_points(&point2, &point3);
                let mut normevec2 = vec2.magnitude();
                let mut angle2: f64;
                if normevec2 >= RESOLUTION && normetan2 >= RESOLUTION {
                    angle2 = vec2.angle(&tan2)?;
                } else {
                    angle2 = 0.0;
                }
                let mut pscal = point3.xy().dot(XY::new(-l1.direction().y(), l1.direction().x()));
                if qualified1.is_unqualified()
                    || qualified1.is_outside() && pscal <= 0.0
                    || qualified1.is_enclosed() && pscal >= 0.0
                {
                    if qualified2.is_unqualified()
                        || qualified2.is_enclosing() && angle2 <= 0.0
                        || qualified2.is_outside() && angle2 >= 0.0
                        || qualified2.is_enclosed() && angle2 <= 0.0
                    {
                        s.qualifier1 = qualified1.qualifier();
                        s.qualifier2 = qualified2.qualifier();
                        s.pnttg1sol = point1;
                        s.pararg1 = ufirst[1];
                        s.par1sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg1sol);
                        s.pnttg2sol = point2;
                        s.pararg2 = ufirst[2];
                        s.par2sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg2sol);
                        s.pntcen = point3;
                        s.parcen3 = ufirst[3];
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Geom2dGcc_Circ2d2TanOnIter(Geom2dGcc_QCurve Qualified1, gp_Pnt2d Point2, Geom2dAdaptor_Curve OnCurv, double Param1, double ParamOn, double Tolerance)
    pub fn curve_pnt_curve(
        qualified1: &QualifiedCurve,
        point2: &Pnt2d,
        on_curv: &Geom2dAdaptorCurve,
        param1: f64,
        param_on: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanOnIter> {
        let mut s = Circ2d2TanOnIter::empty();

        s.the_same1 = false;
        s.the_same2 = false;
        s.par1sol = 0.0;
        s.par2sol = 0.0;
        s.pararg1 = 0.0;
        s.pararg2 = 0.0;
        s.parcen3 = 0.0;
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
        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        let cu1 = qualified1.qualified();
        let mut umin = Vector::new(1, 3);
        let mut umax = Vector::new(1, 3);
        let mut ufirst = Vector::new(1, 3);
        let mut tol_2 = Vector::new(1, 3);
        umin[1] = cu1.first_parameter();
        umin[2] = -f64::MAX;
        umin[3] = on_curv.first_parameter();
        umax[1] = cu1.last_parameter();
        umax[2] = f64::MAX;
        umax[3] = on_curv.last_parameter();
        ufirst[1] = param1;
        ufirst[2] = param_on;
        tol_2[1] = curve_tool::eps_x(cu1, tolerance.abs());
        tol_2[2] = curve_tool::eps_x(on_curv, tolerance.abs());
        tol_2[3] = tol / 10.0;
        let mut point1 = cu1.value(param1)?;
        let mut point3 = on_curv.value(param_on)?;
        ufirst[3] = (point3.distance(point2) + point3.distance(&point1)) / 2.0;
        let mut func = FunctionTanCuCuOnCu::new(
            Elem::Curve(cu1),
            Elem::Pnt(*point2),
            Elem::Curve(on_curv),
            cmax(ufirst[3], tol),
        );
        let mut root = FunctionSetRoot::with_tolerance(&func, &tol_2, 100);
        root.perform_bounded(&mut func, &ufirst, &umin, &umax, false);
        func.take_error()?;
        func.evaluate(&ufirst, &mut umin)?;
        if root.is_done() {
            ufirst.assign(root.root()?);
            let mut tan1: Vec2d;
            let mut tan3: Vec2d;
            (point1, tan1) = curve_tool::d1(cu1, ufirst[1])?;
            (point3, tan3) = curve_tool::d1(on_curv, ufirst[3])?;
            let mut dist1 = point3.distance(&point1);
            let mut dist2 = point3.distance(point2);
            if (dist1 - dist2).abs() / 2.0 <= tol {
                s.cirsol = circ2d(&Ax2d::new(point3, dirx), (dist1 + dist2) / 2.0);
                let mut normetan1 = tan1.magnitude();
                let mut vec1 = Vec2d::from_points(&point1, &point3);
                let mut normevec1 = vec1.magnitude();
                let mut angle1: f64;
                if normevec1 >= RESOLUTION && normetan1 >= RESOLUTION {
                    angle1 = vec1.angle(&tan1)?;
                } else {
                    angle1 = 0.0;
                }
                if qualified1.is_unqualified()
                    || qualified1.is_enclosing() && angle1 <= 0.0
                    || qualified1.is_outside() && angle1 >= 0.0
                    || qualified1.is_enclosed() && angle1 <= 0.0
                {
                    s.qualifier1 = qualified1.qualifier();
                    s.qualifier2 = Position::NoQualifier;
                    s.pnttg1sol = point1;
                    s.pararg1 = ufirst[1];
                    s.par1sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg1sol);
                    s.pnttg2sol = *point2;
                    s.pararg2 = 0.0;
                    s.par2sol = elclib::parameter_circ2d(&s.cirsol, &s.pnttg2sol);
                    s.pntcen = point3;
                    s.parcen3 = ufirst[3];
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Circ2d2TanOnIter::ThisSolution()
    pub fn this_solution(&self) -> Result<Circ2d> {
        Ok(self.cirsol)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::WhichQualifier(GccEnt_Position Qualif1, GccEnt_Position Qualif2)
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

    /// Geom2dGcc_Circ2d2TanOnIter::Tangency1(double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency1(&self) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else {
            if self.the_same1 as i32 == 0 {
                par_sol = 0.0;
                par_arg = 0.0;
                pnt_sol = self.pnttg1sol;
            } else {
                return Err(Error::NotDone);
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2d2TanOnIter::Tangency2(double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency2(&self) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else {
            par_sol = 0.0;
            par_arg = 0.0;
            pnt_sol = self.pnttg2sol;
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2d2TanOnIter::CenterOn3(double ParArg, gp_Pnt2d PntSol)
    pub fn center_on3(&self) -> Result<(f64, Pnt2d)> {
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else {
            par_arg = 0.0;
            pnt_sol = self.pntcen;
        }
        Ok((par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2d2TanOnIter::IsTheSame1()
    pub fn is_the_same1(&self) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if self.the_same1 as i32 == 0 {
            return Ok(false);
        }
        Ok(true)
    }

    /// Geom2dGcc_Circ2d2TanOnIter::IsTheSame2()
    pub fn is_the_same2(&self) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        Ok(false)
    }
}
