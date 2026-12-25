// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_Corde`. The point of a surface at a given distance from the point of the spine, in the plane normal to it.

use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_gp::{Pnt, Pnt2d, Vec2d, Vec3};
use occt_math::{Gauss, Matrix, Vector};

use crate::error::{Error, Result};
use crate::linear::linear2;

/// The point of a surface at a given distance from the point of the spine, in the plane normal to it.
pub struct BlendFuncCorde {
    surf: SurfaceAdaptor,
    guide: CurveAdaptor,
    pts: Pnt,
    pt2d: Pnt2d,
    dis: f64,
    normtg: f64,
    the_d: f64,
    ptgui: Pnt,
    nplan: Vec3,
    d1gui: Vec3,
    d2gui: Vec3,
    tgs: Vec3,
    tg2d: Vec2d,
    istangent: bool,
}

impl BlendFuncCorde {
    pub fn new(s: SurfaceAdaptor, cg: CurveAdaptor) -> Self {
        Self {
            surf: s.clone(),
            guide: cg.clone(),
            pts: Pnt::default(),
            pt2d: Pnt2d::default(),
            dis: 0.0,
            normtg: 0.0,
            the_d: 0.0,
            ptgui: Pnt::default(),
            nplan: Vec3::default(),
            d1gui: Vec3::default(),
            d2gui: Vec3::default(),
            tgs: Vec3::default(),
            tg2d: Vec2d::default(),
            istangent: false,
        }
    }

    pub fn set_dist(&mut self, dist: f64) {
        self.dis = dist;
    }

    pub fn set_param(&mut self, param: f64) -> Result<()> {
        let r = self.guide.d2(param)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.d2gui = r.d2;
        self.normtg = self.d1gui.magnitude();
        self.nplan = self.d1gui.normalized()?;
        self.the_d = -(self.nplan.xyz().dot(self.ptgui.xyz()));
        Ok(())
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let r = self.surf.d1(x[1], x[2])?;
        self.pts = r.p;
        f[1] = self.nplan.xyz().dot(self.pts.xyz()) + self.the_d;
        let vref = Vec3::from_points(&self.ptgui, &self.pts);
        f[2] = vref.square_magnitude() - self.dis * self.dis;
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.surf.d1(x[1], x[2])?;
        self.pts = r.p;
        let d1u = r.d1u;
        let d1v = r.d1v;
        d[(1, 1)] = self.nplan.dot(&d1u);
        d[(1, 2)] = self.nplan.dot(&d1v);
        d[(2, 1)] = 2.0 * Vec3::from_points(&self.ptgui, &self.pts).dot(&d1u);
        d[(2, 2)] = 2.0 * Vec3::from_points(&self.ptgui, &self.pts).dot(&d1v);
        Ok(true)
    }

    pub fn point_on_s(&self) -> Pnt {
        self.pts
    }

    pub fn point_on_guide(&self) -> Result<Pnt> {
        Ok(self.ptgui)
    }

    pub fn n_plan(&self) -> Result<Vec3> {
        Ok(self.nplan)
    }

    pub fn is_tangency_point(&self) -> bool {
        self.istangent
    }

    pub fn tangent_on_s(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_Corde::TangentOnS"));
        }
        Ok(self.tgs)
    }

    pub fn tangent_2d_on_s(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_Corde::Tangent2dOnS"));
        }
        Ok(self.tg2d)
    }

    pub fn der_fguide(&mut self, sol: &Vector) -> Result<Vec2d> {
        let r = self.surf.d1(sol[1], sol[2])?;
        self.pts = r.p;
        let dnplan = linear2(
            1.0 / self.normtg,
            self.d2gui,
            -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
            self.nplan,
        );
        let temp = Vec3::from_xyz(self.pts.xyz() - self.ptgui.xyz());
        let mut der_f = Vec2d::default();
        der_f.set_x(dnplan.dot(&temp) - self.nplan.dot(&self.d1gui));
        der_f.set_y(-2.0 * self.d1gui.dot(&temp));
        Ok(der_f)
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut secmember = Vector::new(1, 2);
        let mut valsol = Vector::new(1, 2);
        let mut gradsol = Matrix::new(1, 2, 1, 2);
        self.value(sol, &mut valsol)?;
        self.derivatives(sol, &mut gradsol)?;
        if valsol[1].abs() <= tol && valsol[2].abs() <= tol * tol {
            let r = self.surf.d1(sol[1], sol[2])?;
            self.pts = r.p;
            let d1u = r.d1u;
            let d1v = r.d1v;
            let dnplan = linear2(
                1.0 / self.normtg,
                self.d2gui,
                -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
                self.nplan,
            );
            let mut temp = Vec3::default();
            temp.set_xyz(self.pts.xyz() - self.ptgui.xyz());
            secmember[1] = self.nplan.dot(&self.d1gui) - dnplan.dot(&temp);
            secmember[2] = 2.0 * self.d1gui.dot(&temp);
            //  gradsol*der = secmember
            //  with  der(1) = dU/dW, der(2) = dU/dW, W is the guide parameter
            let resol = Gauss::new(&gradsol, 1.0e-20)?;
            if resol.is_done() {
                resol.solve_in_place(&mut secmember)?;
                self.tgs = linear2(secmember[1], d1u, secmember[2], d1v);
                self.tg2d.set_coord(secmember[1], secmember[2]);
                self.istangent = false;
            } else {
                self.istangent = true;
            }
            return Ok(true);
        }
        Ok(false)
    }
}
