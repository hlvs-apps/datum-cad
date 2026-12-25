// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_AppSurface`: the approximation of a blend by a B-spline surface and by curves on its supports.

use occt_blend::error::{Error, Result};
use occt_blend::linear::std_max;
use occt_geom::Shape as GeomAbsShape;
use occt_geomfill::sweep_approx::{ApproxSweepFunction, SweepApproximation};
use occt_gp::{Pnt, Pnt2d, Vec2d, Vec3};

use super::ext;

/// Port of `BRepBlend_AppSurface`.
pub struct AppSurface<'a> {
    approx: SweepApproximation<'a>,
    given_up: bool,
}

impl<'a> AppSurface<'a> {
    /// `BRepBlend_AppSurface(Func, First, Last, Tol3d, Tol2d, TolAngular, Continuity, Degmax, Segmax)`. The continuity is
    /// lowered as far as the function has no derivatives at `first`. No piece gets shorter than `shortest`: 0 as in OCCT.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        func: &'a mut dyn ApproxSweepFunction,
        first: f64,
        last: f64,
        tol3d: f64,
        tol2d: f64,
        tol_angular: f64,
        continuity: GeomAbsShape,
        degmax: i32,
        segmax: i32,
        shortest: f64,
    ) -> Result<Self> {
        let mut continuity = continuity;
        if continuity != GeomAbsShape::C0 {
            let nb2d = func.nb_2d_curves().max(1) as usize;
            let (nb_pol, _, _) = func.section_shape();
            let mut w = [vec![0.0; nb_pol], vec![0.0; nb_pol], vec![0.0; nb_pol]];
            let mut v = [vec![Vec3::default(); nb_pol], vec![Vec3::default(); nb_pol]];
            let mut v2d = [vec![Vec2d::default(); nb2d], vec![Vec2d::default(); nb2d]];
            let mut p = vec![Pnt::default(); nb_pol];
            let mut p2d = vec![Pnt2d::default(); nb2d];
            let ([w0, w1, w2], [v1, v2], [v2d1, v2d2]) = (&mut w, &mut v, &mut v2d);
            if continuity == GeomAbsShape::C2
                && !func
                    .d2(first, first, last, &mut p, v1, v2, &mut p2d, v2d1, v2d2, w0, w1, w2)
                    .map_err(ext)?
            {
                continuity = GeomAbsShape::C1;
            }
            if continuity == GeomAbsShape::C1
                && !func
                    .d1(first, first, last, &mut p, v1, &mut p2d, v2d1, w0, w1)
                    .map_err(ext)?
            {
                continuity = GeomAbsShape::C0;
            }
        }
        let mut approx = SweepApproximation::new(func);
        approx.set_shortest_piece(shortest);
        approx
            .perform(
                first,
                last,
                tol3d,
                tol3d,
                tol2d,
                tol_angular,
                continuity,
                degmax,
                segmax,
            )
            .map_err(ext)?;
        Ok(Self { approx, given_up: false })
    }

    pub fn is_done(&self) -> bool {
        self.approx.is_done() && !self.given_up
    }

    /// The surface is not to be used.
    pub fn give_up(&mut self) {
        self.given_up = true;
    }

    fn done(&self) -> Result<&SweepApproximation<'a>> {
        if !self.approx.is_done() {
            return Err(Error::NotDone("BRepBlend_AppSurface"));
        }
        Ok(&self.approx)
    }

    /// `SurfShape`: `(UDegree, VDegree, NbUPoles, NbVPoles, NbUKnots, NbVKnots)`.
    pub fn surf_shape(&self) -> Result<(i32, i32, usize, usize, usize, usize)> {
        let a = self.done()?;
        Ok((
            a.u_degree(),
            a.v_degree(),
            a.nb_u_poles(),
            a.nb_v_poles(),
            a.u_knots().len(),
            a.v_knots().len(),
        ))
    }

    pub fn u_degree(&self) -> Result<i32> {
        Ok(self.done()?.u_degree())
    }

    pub fn v_degree(&self) -> Result<i32> {
        Ok(self.done()?.v_degree())
    }

    /// `SurfPoles`, row by row: the pole `(i, j)` is at `i * nb_v_poles + j`.
    pub fn surf_poles(&self) -> Result<&[Pnt]> {
        Ok(self.done()?.surf_poles())
    }

    pub fn surf_weights(&self) -> Result<&[f64]> {
        Ok(self.done()?.surf_weights())
    }

    pub fn surf_u_knots(&self) -> Result<&[f64]> {
        Ok(self.done()?.u_knots())
    }

    pub fn surf_v_knots(&self) -> Result<&[f64]> {
        Ok(self.done()?.v_knots())
    }

    pub fn surf_u_mults(&self) -> Result<&[i32]> {
        Ok(self.done()?.u_mults())
    }

    pub fn surf_v_mults(&self) -> Result<&[i32]> {
        Ok(self.done()?.v_mults())
    }

    pub fn max_error_on_surf(&self) -> Result<f64> {
        self.approx.max_error_on_surf().map_err(ext)
    }

    pub fn nb_curves2d(&self) -> Result<usize> {
        Ok(self.done()?.nb_curves_2d())
    }

    /// `Curves2dShape`: `(Degree, NbPoles, NbKnots)`.
    pub fn curves2d_shape(&self) -> Result<(i32, usize, usize)> {
        let a = self.done()?;
        let nb_poles = if a.nb_curves_2d() == 0 {
            0
        } else {
            a.curve_2d_poles(0).len()
        };
        Ok((a.curves_2d_degree(), nb_poles, a.curves_2d_knots().len()))
    }

    pub fn curves2d_degree(&self) -> Result<i32> {
        Ok(self.done()?.curves_2d_degree())
    }

    fn curve_index(&self, index: usize) -> Result<usize> {
        if index == 0 || index > self.nb_curves2d()? {
            return Err(Error::OutOfRange("BRepBlend_AppSurface: number of a curve"));
        }
        Ok(index - 1)
    }

    /// `Curve2dPoles(Index)`, from 1.
    pub fn curve2d_poles(&self, index: usize) -> Result<&[Pnt2d]> {
        Ok(self.approx.curve_2d_poles(self.curve_index(index)?))
    }

    pub fn curves2d_knots(&self) -> Result<&[f64]> {
        Ok(self.done()?.curves_2d_knots())
    }

    pub fn curves2d_mults(&self) -> Result<&[i32]> {
        Ok(self.done()?.curves_2d_mults())
    }

    /// `TolReached`: `(Tol3d, Tol2d)`.
    pub fn tol_reached(&self) -> Result<(f64, f64)> {
        let tol3d = self.max_error_on_surf()?;
        let mut tol2d = 0.0;
        for ii in 1..=self.nb_curves2d()? {
            tol2d = std_max(tol2d, self.max2d_error(ii)?);
        }
        Ok((tol3d, tol2d))
    }

    /// `Max2dError(Index)`, from 1.
    pub fn max2d_error(&self, index: usize) -> Result<f64> {
        Ok(self.approx.max_2d_error(self.curve_index(index)?))
    }

    /// `TolCurveOnSurf(Index)`, from 1.
    pub fn tol_curve_on_surf(&self, index: usize) -> Result<f64> {
        Ok(self.approx.tol_curve_on_surf(self.curve_index(index)?))
    }
}
