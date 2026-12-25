// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_AppSurf`: the B-spline surface through the sections of a blend line. It is `AppBlend_AppSurf`
//! with a blend function as the generator of the sections.

use std::cell::RefCell;
use std::ops::{Deref, DerefMut};

use occt_blend::blend::BlendAppFunction;
use occt_blend::error::Result;
use occt_geomfill::app_blend::{AppSurf as AppBlendAppSurf, SectionGenerator};
use occt_geomfill::profiler::GeomFillLine;
use occt_gp::{Pnt, Pnt2d, Vec2d, Vec3};

use super::{ext, Line};

/// The points of a line and the function that makes sections of them. The shape is asked for once, at the start.
struct Sections<'a> {
    line: &'a Line,
    func: RefCell<&'a mut dyn BlendAppFunction>,
    shape: (usize, usize, i32, usize),
    knots: Vec<f64>,
    mults: Vec<i32>,
}

impl<'a> Sections<'a> {
    fn new(line: &'a Line, func: &'a mut dyn BlendAppFunction) -> Result<Self> {
        let (nb_poles, nb_knots, degree, nb_poles_2d) = func.get_shape()?;
        let mut knots = vec![0.0; nb_knots as usize];
        let mut mults = vec![0; nb_knots as usize];
        func.knots(&mut knots)?;
        func.mults(&mut mults)?;
        Ok(Self {
            line,
            func: RefCell::new(func),
            shape: (nb_poles as usize, nb_knots as usize, degree, nb_poles_2d as usize),
            knots,
            mults,
        })
    }
}

fn back(e: occt_blend::Error) -> occt_geomfill::Error {
    occt_geomfill::Error::Other(e.to_string())
}

impl SectionGenerator for Sections<'_> {
    fn get_shape(&self) -> (usize, usize, i32, usize) {
        self.shape
    }

    fn knots(&self, tknots: &mut [f64]) {
        tknots.copy_from_slice(&self.knots);
    }

    fn mults(&self, tmults: &mut [i32]) {
        tmults.copy_from_slice(&self.mults);
    }

    fn section_d1(
        &self,
        p: i32,
        poles: &mut [Pnt],
        dpoles: &mut [Vec3],
        poles2d: &mut [Pnt2d],
        dpoles2d: &mut [Vec2d],
        weights: &mut [f64],
        dweights: &mut [f64],
    ) -> occt_geomfill::Result<bool> {
        let point = self.line.point(p as usize).map_err(back)?;
        let mut func = self.func.borrow_mut();
        func.section_d1(point, poles, dpoles, poles2d, dpoles2d, weights, dweights)
            .map_err(back)
    }

    fn section(
        &self,
        p: i32,
        poles: &mut [Pnt],
        poles2d: &mut [Pnt2d],
        weights: &mut [f64],
    ) -> occt_geomfill::Result<()> {
        let point = self.line.point(p as usize).map_err(back)?;
        let mut func = self.func.borrow_mut();
        func.section_d0(point, poles, poles2d, weights).map_err(back)
    }

    /// The parameter of a point of the line. The callers count from 1 to the number of points.
    fn parameter(&self, p: i32) -> f64 {
        self.line
            .point(p as usize)
            .map_or(f64::NAN, |point| self.func.borrow().parameter(point))
    }
}

/// Port of `BRepBlend_AppSurf`. The settings and the results are those of `AppBlend_AppSurf`.
#[derive(Clone, Debug, Default)]
pub struct AppSurf {
    app: AppBlendAppSurf,
}

impl Deref for AppSurf {
    type Target = AppBlendAppSurf;
    fn deref(&self) -> &AppBlendAppSurf {
        &self.app
    }
}

impl DerefMut for AppSurf {
    fn deref_mut(&mut self) -> &mut AppBlendAppSurf {
        &mut self.app
    }
}

impl AppSurf {
    /// `BRepBlend_AppSurf(Degmin, Degmax, Tol3d, Tol2d, NbIt, KnownParameters)`.
    pub fn new(degmin: i32, degmax: i32, tol3d: f64, tol2d: f64, nb_it: i32, known_parameters: bool) -> Self {
        Self {
            app: AppBlendAppSurf::with_params(degmin, degmax, tol3d, tol2d, nb_it, known_parameters),
        }
    }

    /// `Perform(Lin, SecGen, SpApprox)`.
    pub fn perform(&mut self, line: &Line, func: &mut dyn BlendAppFunction, sp_approx: bool) -> Result<()> {
        let points = GeomFillLine::new(line.nb_points() as i32);
        let sections = Sections::new(line, func)?;
        self.app.perform(&points, &sections, sp_approx).map_err(ext)
    }

    /// `PerformSmoothing(Lin, SecGen)`.
    pub fn perform_smoothing(&mut self, line: &Line, func: &mut dyn BlendAppFunction) -> Result<()> {
        let points = GeomFillLine::new(line.nb_points() as i32);
        let sections = Sections::new(line, func)?;
        self.app.perform_smoothing(&points, &sections).map_err(ext)
    }

    /// `Perform(Lin, SecGen, NbMaxP)`: in pieces of at most this many sections.
    pub fn perform_with_max_p(&mut self, line: &Line, func: &mut dyn BlendAppFunction, nb_max_p: i32) -> Result<()> {
        let points = GeomFillLine::new(line.nb_points() as i32);
        let sections = Sections::new(line, func)?;
        self.app.perform_with_max_p(&points, &sections, nb_max_p).map_err(ext)
    }
}
