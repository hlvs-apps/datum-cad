// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_AppFuncRoot`, `BRepBlend_AppFunc`, `BRepBlend_AppFuncRst` and `BRepBlend_AppFuncRstRst`: a blend
//! line and its function as an `Approx_SweepFunction`, which gives the section at any parameter of the guide.

use std::cell::RefCell;
use std::marker::PhantomData;

use occt_blend::blend::{
    raised, BlendAppFunction, BlendFunction, BlendPoint, BlendRstRstFunction, BlendSurfRstFunction,
};
use occt_blend::error::{Error, Result};
use occt_blend::linear::{std_max, std_min};
use occt_geom::Shape as GeomAbsShape;
use occt_geomfill::sweep_approx::ApproxSweepFunction;
use occt_gp::{Pnt, Pnt2d, Vec2d, Vec3};
use occt_math::{FunctionSetRoot, Vector};

use super::Line;

/// `Point` and `Vec`, which the three derived classes define: a section from the unknowns of the function and back.
pub trait SectionUnknowns {
    /// `Point(Func, Param, Sol, Pnt)`.
    fn point(func: &dyn BlendAppFunction, param: f64, sol: &Vector) -> BlendPoint;
    /// `Vec(Sol, Pnt)`.
    fn unknowns(sol: &mut Vector, pnt: &BlendPoint) -> Result<()>;
}

/// The unknowns of a section between two surfaces.
pub struct OnSurfaces;
/// The unknowns of a section between a surface and a restriction.
pub struct OnSurfRst;
/// The unknowns of a section between two restrictions.
pub struct OnRstRst;

impl SectionUnknowns for OnSurfaces {
    fn point(func: &dyn BlendAppFunction, param: f64, sol: &Vector) -> BlendPoint {
        BlendPoint::new_ss(func.pnt1(), func.pnt2(), param, sol[1], sol[2], sol[3], sol[4])
    }
    fn unknowns(sol: &mut Vector, pnt: &BlendPoint) -> Result<()> {
        (sol[1], sol[2]) = pnt.parameters_on_s1()?;
        (sol[3], sol[4]) = pnt.parameters_on_s2()?;
        Ok(())
    }
}

impl SectionUnknowns for OnSurfRst {
    fn point(func: &dyn BlendAppFunction, param: f64, sol: &Vector) -> BlendPoint {
        BlendPoint::new_sc(func.pnt1(), func.pnt2(), param, sol[1], sol[2], sol[3])
    }
    fn unknowns(sol: &mut Vector, pnt: &BlendPoint) -> Result<()> {
        (sol[1], sol[2]) = pnt.parameters_on_s()?;
        sol[3] = pnt.parameter_on_c()?;
        Ok(())
    }
}

impl SectionUnknowns for OnRstRst {
    fn point(func: &dyn BlendAppFunction, param: f64, sol: &Vector) -> BlendPoint {
        BlendPoint::new_cc(func.pnt1(), func.pnt2(), param, sol[1], sol[2])
    }
    fn unknowns(sol: &mut Vector, pnt: &BlendPoint) -> Result<()> {
        sol[1] = pnt.parameter_on_c1()?;
        sol[2] = pnt.parameter_on_c2()?;
        Ok(())
    }
}

/// Port of `BRepBlend_AppFuncRoot`. Sections that were hard to compute are added to the line.
pub struct AppFuncRoot<'a, K> {
    line: &'a mut Line,
    /// The queries of an `Approx_SweepFunction` are `const` in the C++, which casts it away for the blend function.
    func: RefCell<&'a mut dyn BlendAppFunction>,
    /// An exception of a query that cannot return one.
    error: RefCell<Option<Error>>,
    tolerance: Vector,
    pnt: BlendPoint,
    bary: Pnt,
    x1: Vector,
    x2: Vector,
    x_init: Vector,
    sol: Vector,
    solver: FunctionSetRoot,
    kind: PhantomData<K>,
}

/// Port of `BRepBlend_AppFunc`.
pub type AppFunc<'a> = AppFuncRoot<'a, OnSurfaces>;
/// Port of `BRepBlend_AppFuncRst`.
pub type AppFuncRst<'a> = AppFuncRoot<'a, OnSurfRst>;
/// Port of `BRepBlend_AppFuncRstRst`.
pub type AppFuncRstRst<'a> = AppFuncRoot<'a, OnRstRst>;

impl<'a> AppFuncRoot<'a, OnSurfaces> {
    pub fn new(line: &'a mut Line, func: &'a mut dyn BlendFunction, tol3d: f64, tol2d: f64) -> Result<Self> {
        Self::on(line, func, tol3d, tol2d)
    }
}

impl<'a> AppFuncRoot<'a, OnSurfRst> {
    pub fn new(line: &'a mut Line, func: &'a mut dyn BlendSurfRstFunction, tol3d: f64, tol2d: f64) -> Result<Self> {
        Self::on(line, func, tol3d, tol2d)
    }
}

impl<'a> AppFuncRoot<'a, OnRstRst> {
    pub fn new(line: &'a mut Line, func: &'a mut dyn BlendRstRstFunction, tol3d: f64, tol2d: f64) -> Result<Self> {
        Self::on(line, func, tol3d, tol2d)
    }
}

/// The tolerances of the unknowns, none above `tol2d`.
fn bounded_tolerance(func: &dyn BlendAppFunction, tol3d: f64, tol2d: f64) -> Result<Vector> {
    let dim = func.nb_variables();
    let mut tolerance = Vector::new(1, dim);
    func.get_tolerance(&mut tolerance, tol3d)?;
    for ii in 1..=dim {
        if tolerance[ii] > tol2d {
            tolerance[ii] = tol2d;
        }
    }
    Ok(tolerance)
}

impl<'a, K: SectionUnknowns> AppFuncRoot<'a, K> {
    fn on(line: &'a mut Line, func: &'a mut dyn BlendAppFunction, tol3d: f64, tol2d: f64) -> Result<Self> {
        let dim = func.nb_variables();
        let tolerance = bounded_tolerance(func, tol3d, tol2d)?;
        func.get_shape()?;

        // The middle of the box of the points, for rational sections.
        let mut bary = Pnt::new(0.0, 0.0, 0.0);
        if func.is_rational() {
            let (mut xmax, mut xmin) = (-1.0e100, 1.0e100);
            let (mut ymax, mut ymin) = (-1.0e100, 1.0e100);
            let (mut zmax, mut zmin) = (-1.0e100, 1.0e100);
            for p in line.points() {
                let (p1, p2) = (p.point_on_s1(), p.point_on_s2());
                xmax = std_max(std_max(p1.x(), p2.x()), xmax);
                xmin = std_min(std_min(p1.x(), p2.x()), xmin);
                ymax = std_max(std_max(p1.y(), p2.y()), ymax);
                ymin = std_min(std_min(p1.y(), p2.y()), ymin);
                zmax = std_max(std_max(p1.z(), p2.z()), zmax);
                zmin = std_min(std_min(p1.z(), p2.z()), zmin);
                bary.set_coord((xmax + xmin) / 2.0, (ymax + ymin) / 2.0, (zmax + zmin) / 2.0);
            }
        }
        let solver = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
        Ok(Self {
            line,
            func: RefCell::new(func),
            error: RefCell::new(None),
            tolerance,
            pnt: BlendPoint::default(),
            bary,
            x1: Vector::new(1, dim),
            x2: Vector::new(1, dim),
            x_init: Vector::new(1, dim),
            sol: Vector::new(1, dim),
            solver,
            kind: PhantomData,
        })
    }

    /// The line with the sections that were added.
    pub fn line(&self) -> &Line {
        self.line
    }

    /// `SearchPoint`: solves for the section at `param`. The start is the section of the line there, or lies between its
    /// neighbours. `false` when the line has no such parameter or the solver fails.
    fn search_point(&mut self, param: f64) -> Result<bool> {
        let func = &mut **self.func.get_mut();
        let i2 = self.line.nb_points();
        if param < self.line.point(1)?.parameter() || param > self.line.point(i2)?.parameter() {
            return Ok(false);
        }
        let (found, index) = search_location(self.line, param, 1, i2)?;
        if found {
            self.pnt = *self.line.point(index)?;
            K::unknowns(&mut self.x_init, &self.pnt)?;
        } else {
            self.pnt = *self.line.point(index)?;
            K::unknowns(&mut self.x1, &self.pnt)?;
            let t1 = self.pnt.parameter();
            self.pnt = *self.line.point(index + 1)?;
            K::unknowns(&mut self.x2, &self.pnt)?;
            let t2 = self.pnt.parameter();

            let parammt1 = (param - t1) / (t2 - t1);
            let t2m_param = (t2 - param) / (t2 - t1);
            for i in 1..=func.nb_variables() {
                self.x_init[i] = self.x2[i] * parammt1 + self.x1[i] * t2m_param;
            }
        }

        func.set_param(param)?;
        func.get_bounds(&mut self.x1, &mut self.x2)?;
        self.solver
            .perform_bounded(func, &self.x_init, &self.x1, &self.x2, false);
        raised(func)?;
        if !self.solver.is_done() {
            return Ok(false);
        }
        self.sol = self.solver.root()?.clone();
        self.pnt = K::point(func, param, &self.sol);
        if !found && self.solver.nb_iterations()? > 3 {
            self.line.insert_before(index + 1, self.pnt)?;
        }
        Ok(true)
    }

    fn keep<T>(&self, r: Result<T>, otherwise: T) -> T {
        r.unwrap_or_else(|e| {
            self.error.borrow_mut().get_or_insert(e);
            otherwise
        })
    }

    fn kept_error(&self) -> Result<()> {
        match self.error.borrow_mut().take() {
            Some(e) => Err(e),
            None => Ok(()),
        }
    }
}

/// `SearchLocation`: bisection. `true` with the index of the section at exactly `param`, or `false` with the index of
/// the section before it.
fn search_location(line: &Line, param: f64, first_index: usize, last_index: usize) -> Result<(bool, usize)> {
    let (mut ideb, mut ifin) = (first_index, last_index);
    if param == line.point(ideb)?.parameter() {
        return Ok((true, ideb));
    }
    if param == line.point(ifin)?.parameter() {
        return Ok((true, ifin));
    }
    while ideb + 1 != ifin {
        occt_parallel::tick();
        let idemi = (ideb + ifin) / 2;
        let valeur = line.point(idemi)?.parameter();
        if valeur < param {
            ideb = idemi;
        } else if valeur > param {
            ifin = idemi;
        } else {
            return Ok((true, idemi));
        }
    }
    Ok((false, ideb))
}

type Sweep<T> = occt_geomfill::Result<T>;

fn out(e: Error) -> occt_geomfill::Error {
    occt_geomfill::Error::Other(e.to_string())
}

impl<K: SectionUnknowns> ApproxSweepFunction for AppFuncRoot<'_, K> {
    fn d0(
        &mut self,
        param: f64,
        _first: f64,
        _last: f64,
        poles: &mut [Pnt],
        poles2d: &mut [Pnt2d],
        weights: &mut [f64],
    ) -> Sweep<bool> {
        self.kept_error().map_err(out)?;
        if !self.search_point(param).map_err(out)? {
            return Ok(false);
        }
        self.func
            .get_mut()
            .section_d0(&self.pnt, poles, poles2d, weights)
            .map_err(out)?;
        Ok(true)
    }

    fn d1(
        &mut self,
        param: f64,
        _first: f64,
        _last: f64,
        poles: &mut [Pnt],
        dpoles: &mut [Vec3],
        poles2d: &mut [Pnt2d],
        dpoles2d: &mut [Vec2d],
        weights: &mut [f64],
        dweights: &mut [f64],
    ) -> Sweep<bool> {
        self.kept_error().map_err(out)?;
        if !self.search_point(param).map_err(out)? {
            return Ok(false);
        }
        let func = self.func.get_mut();
        func.section_d1(&self.pnt, poles, dpoles, poles2d, dpoles2d, weights, dweights)
            .map_err(out)
    }

    fn d2(
        &mut self,
        param: f64,
        _first: f64,
        _last: f64,
        poles: &mut [Pnt],
        dpoles: &mut [Vec3],
        d2poles: &mut [Vec3],
        poles2d: &mut [Pnt2d],
        dpoles2d: &mut [Vec2d],
        d2poles2d: &mut [Vec2d],
        weights: &mut [f64],
        dweights: &mut [f64],
        d2weights: &mut [f64],
    ) -> Sweep<bool> {
        self.kept_error().map_err(out)?;
        if !self.search_point(param).map_err(out)? {
            return Ok(false);
        }
        let func = self.func.get_mut();
        func.section_d2(
            &self.pnt, poles, dpoles, d2poles, poles2d, dpoles2d, d2poles2d, weights, dweights, d2weights,
        )
        .map_err(out)
    }

    fn nb_2d_curves(&self) -> i32 {
        let shape = self.func.borrow_mut().get_shape();
        self.keep(shape, (0, 0, 0, 0)).3
    }

    fn section_shape(&self) -> (usize, usize, i32) {
        let shape = self.func.borrow_mut().get_shape();
        let (nb_poles, nb_knots, degree, _) = self.keep(shape, (0, 0, 0, 0));
        (nb_poles.max(0) as usize, nb_knots.max(0) as usize, degree)
    }

    fn knots(&self, tknots: &mut [f64]) {
        let r = self.func.borrow_mut().knots(tknots);
        self.keep(r, ());
    }

    fn mults(&self, tmults: &mut [i32]) {
        let r = self.func.borrow_mut().mults(tmults);
        self.keep(r, ());
    }

    fn is_rational(&self) -> bool {
        self.func.borrow().is_rational()
    }

    fn nb_intervals(&self, s: GeomAbsShape) -> Sweep<i32> {
        self.func.borrow().nb_intervals(s).map_err(out)
    }

    fn intervals(&self, t: &mut [f64], s: GeomAbsShape) -> Sweep<()> {
        self.func.borrow().intervals(t, s).map_err(out)
    }

    fn set_interval(&mut self, first: f64, last: f64) -> Sweep<()> {
        self.kept_error().map_err(out)?;
        self.func.get_mut().set_bounds(first, last).map_err(out)
    }

    fn resolution(&self, index: i32, tol: f64) -> Sweep<(f64, f64)> {
        self.func.borrow().resolution(index, tol).map_err(out)
    }

    fn get_tolerance(&self, bound_tol: f64, surf_tol: f64, angle_tol: f64, tol3d: &mut [f64]) {
        let n = tol3d.len() as i32;
        let (mut v3d, mut v1d) = (Vector::new(1, n), Vector::new(1, n));
        let r = self
            .func
            .borrow()
            .get_tolerance_uv(bound_tol, surf_tol, angle_tol, &mut v3d, &mut v1d);
        self.keep(r, ());
        tol3d.copy_from_slice(v3d.as_slice());
    }

    fn set_tolerance(&mut self, tol3d: f64, tol2d: f64) {
        let r = bounded_tolerance(&**self.func.get_mut(), tol3d, tol2d);
        if let Some(t) = self.keep(r.map(Some), None) {
            self.solver.set_tolerance(&t);
            self.tolerance = t;
        }
    }

    fn barycentre_of_surf(&mut self) -> Sweep<Pnt> {
        self.kept_error().map_err(out)?;
        Ok(self.bary)
    }

    fn maximal_section(&self) -> Sweep<f64> {
        self.func.borrow().get_section_size().map_err(out)
    }

    fn get_minimal_weight(&self, weights: &mut [f64]) -> Sweep<()> {
        self.func.borrow().get_minimal_weight(weights).map_err(out)
    }
}
