// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_ConstThroatWithPenetration`. A chamfer of constant throat that goes into one of the surfaces.

use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_gp::{Pnt, Vec2d, Vec3};
use occt_math::{Gauss, Matrix, Vector};

use crate::blend_func::gen_chamfer::gen_chamfer_methods;
use crate::blend_func::BlendFuncConstThroat;
use crate::error::{Error, Result};
use crate::linear::{linear2, std_min};

/// A chamfer of constant throat that goes into one of the surfaces.
pub struct BlendFuncConstThroatWithPenetration {
    base: BlendFuncConstThroat,
    error: Option<Error>,
}

impl BlendFuncConstThroatWithPenetration {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, c: CurveAdaptor) -> Self {
        Self {
            base: BlendFuncConstThroat::new(s1, s2, c),
            error: None,
        }
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut secmember = Vector::new(1, 4);
        let mut valsol = Vector::new(1, 4);
        let mut gradsol = Matrix::new(1, 4, 1, 4);
        self.value(sol, &mut valsol)?;
        self.derivatives(sol, &mut gradsol)?;
        self.base.base.tol = tol;
        if valsol[1].abs() <= tol && valsol[2].abs() <= tol && valsol[3].abs() <= tol * tol && valsol[4].abs() <= tol {
            let dnplan = linear2(
                1.0 / self.base.normtg,
                self.base.d2gui,
                -1.0 / self.base.normtg * (self.base.nplan.dot(&self.base.d2gui)),
                self.base.nplan,
            );
            let mut temp1 = Vec3::default();
            temp1.set_xyz(self.base.pts1.xyz() - self.base.ptgui.xyz());
            let mut temp2 = Vec3::default();
            temp2.set_xyz(self.base.pts2.xyz() - self.base.ptgui.xyz());
            let mut temp3 = Vec3::default();
            temp3.set_xyz(self.base.pts2.xyz() - self.base.pts1.xyz());
            let r = self.base.base.surf1.d1(sol[1], sol[2])?;
            self.base.pts1 = r.p;
            self.base.d1u1 = r.d1u;
            self.base.d1v1 = r.d1v;
            let r = self.base.base.surf2.d1(sol[3], sol[4])?;
            self.base.pts2 = r.p;
            self.base.d1u2 = r.d1u;
            self.base.d1v2 = r.d1v;
            secmember[1] = self.base.nplan.dot(&self.base.d1gui) - dnplan.dot(&temp1);
            secmember[2] = self.base.nplan.dot(&self.base.d1gui) - dnplan.dot(&temp2);
            secmember[3] = 2.0 * self.base.d1gui.dot(&temp1);
            secmember[4] = self.base.d1gui.dot(&temp3);
            let resol = Gauss::new(&gradsol, 1.0e-20)?;
            if resol.is_done() {
                resol.solve_in_place(&mut secmember)?;
                self.base.tg1 = linear2(secmember[1], self.base.d1u1, secmember[2], self.base.d1v1);
                self.base.tg2 = linear2(secmember[3], self.base.d1u2, secmember[4], self.base.d1v2);
                self.base.tg12d.set_coord(secmember[1], secmember[2]);
                self.base.tg22d.set_coord(secmember[3], secmember[4]);
                self.base.istangent = false;
            } else {
                self.base.istangent = true;
            }
            self.base.base.distmin = std_min(self.base.base.distmin, self.base.pts1.distance(&self.base.pts2));
            return Ok(true);
        }
        Ok(false)
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        self.base.pts1 = self.base.base.surf1.d0(x[1], x[2])?;
        self.base.pts2 = self.base.base.surf2.d0(x[3], x[4])?;
        f[1] = self.base.nplan.xyz().dot(self.base.pts1.xyz()) + self.base.the_d;
        f[2] = self.base.nplan.xyz().dot(self.base.pts2.xyz()) + self.base.the_d;
        let vref = Vec3::from_points(&self.base.ptgui, &self.base.pts1);
        f[3] = vref.square_magnitude() - self.base.throat * self.base.throat;
        let vec12 = Vec3::from_points(&self.base.pts1, &self.base.pts2);
        f[4] = vref.dot(&vec12);
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.base.base.surf1.d1(x[1], x[2])?;
        self.base.pts1 = r.p;
        self.base.d1u1 = r.d1u;
        self.base.d1v1 = r.d1v;
        let r = self.base.base.surf2.d1(x[3], x[4])?;
        self.base.pts2 = r.p;
        self.base.d1u2 = r.d1u;
        self.base.d1v2 = r.d1v;
        d[(1, 1)] = self.base.nplan.dot(&self.base.d1u1);
        d[(1, 2)] = self.base.nplan.dot(&self.base.d1v1);
        d[(1, 3)] = 0.0;
        d[(1, 4)] = 0.0;
        d[(2, 1)] = 0.0;
        d[(2, 2)] = 0.0;
        d[(2, 3)] = self.base.nplan.dot(&self.base.d1u2);
        d[(2, 4)] = self.base.nplan.dot(&self.base.d1v2);
        d[(3, 1)] = 2.0 * Vec3::from_points(&self.base.ptgui, &self.base.pts1).dot(&self.base.d1u1);
        d[(3, 2)] = 2.0 * Vec3::from_points(&self.base.ptgui, &self.base.pts1).dot(&self.base.d1v1);
        d[(3, 3)] = 0.0;
        d[(3, 4)] = 0.0;
        d[(4, 1)] = self.base.d1u1.dot(&Vec3::from_points(&self.base.pts1, &self.base.pts2))
            - Vec3::from_points(&self.base.ptgui, &self.base.pts1).dot(&self.base.d1u1);
        d[(4, 2)] = self.base.d1v1.dot(&Vec3::from_points(&self.base.pts1, &self.base.pts2))
            - Vec3::from_points(&self.base.ptgui, &self.base.pts1).dot(&self.base.d1v1);
        d[(4, 3)] = Vec3::from_points(&self.base.ptgui, &self.base.pts1).dot(&self.base.d1u2);
        d[(4, 4)] = Vec3::from_points(&self.base.ptgui, &self.base.pts1).dot(&self.base.d1v2);
        Ok(true)
    }

    pub fn tangent_on_s1(&self) -> Result<Vec3> {
        if self.base.istangent {
            return Err(Error::DomainError("BlendFunc_ConstThroatWithPenetration::TangentOnS1"));
        }
        Ok(self.base.tg1)
    }

    pub fn tangent_on_s2(&self) -> Result<Vec3> {
        if self.base.istangent {
            return Err(Error::DomainError("BlendFunc_ConstThroatWithPenetration::TangentOnS2"));
        }
        Ok(self.base.tg2)
    }

    pub fn tangent_2d_on_s1(&self) -> Result<Vec2d> {
        if self.base.istangent {
            return Err(Error::DomainError(
                "BlendFunc_ConstThroatWithPenetration::Tangent2dOnS1",
            ));
        }
        Ok(self.base.tg12d)
    }

    pub fn tangent_2d_on_s2(&self) -> Result<Vec2d> {
        if self.base.istangent {
            return Err(Error::DomainError(
                "BlendFunc_ConstThroatWithPenetration::Tangent2dOnS2",
            ));
        }
        Ok(self.base.tg22d)
    }

    pub fn get_section_size(&self) -> Result<f64> {
        Err(Error::NotImplemented(
            "BlendFunc_ConstThroatWithPenetration::GetSectionSize",
        ))
    }

    /// `BlendFunc_ConstThroat::Set(aThroat, , Choix)`. The second length is not used.
    pub fn set(&mut self, a_throat: f64, dist2: f64, choix: i32) {
        self.base.set(a_throat, dist2, choix);
    }

    pub fn set_param(&mut self, param: f64) -> Result<()> {
        self.base.set_param(param)
    }

    pub fn point_on_s1(&self) -> Pnt {
        self.base.point_on_s1()
    }

    pub fn point_on_s2(&self) -> Pnt {
        self.base.point_on_s2()
    }

    pub fn is_tangency_point(&self) -> bool {
        self.base.is_tangency_point()
    }

    pub fn tangent(&self, u1: f64, v1: f64, u2: f64, v2: f64) -> Result<(Vec3, Vec3, Vec3, Vec3)> {
        self.base.tangent(u1, v1, u2, v2)
    }
}

gen_chamfer_methods!(BlendFuncConstThroatWithPenetration, base.base);

crate::blend_function_set!(BlendFuncConstThroatWithPenetration);
crate::blend_app_function!(BlendFuncConstThroatWithPenetration);
crate::blend_function!(BlendFuncConstThroatWithPenetration);
