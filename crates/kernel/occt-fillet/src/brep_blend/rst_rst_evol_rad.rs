// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_RstRstEvolRad`. The function of a rolling ball of variable radius that touches two restriction curves.

use std::f64::consts::PI;

use occt_blend::blend::{BlendDecrochStatus, BlendPoint};
use occt_blend::blend_func::{
    geom_fill_circle, get_minimal_weights, get_shape, merge_intervals, next_shape, t3d_to_2d, SectionShape,
};
use occt_blend::error::{Error, Result, NULL};
use occt_blend::linear::{copy_into, linear2, linear2_plus, std_min};
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_convert::ParameterisationType;
use occt_geom::Shape as GeomAbsShape;
use occt_geomfill::law::{LawFunc, LawFunction};
use occt_gp::{elclib, precision, Ax2, Circ, Dir, Pnt, Pnt2d, Vec2d, Vec3};
use occt_math::{Gauss, Matrix, Svd, Vector};

/// The function of a rolling ball of variable radius that touches two restriction curves.
pub struct RstRstEvolRad {
    surf1: SurfaceAdaptor,
    surf2: SurfaceAdaptor,
    rst1: Curve2dAdaptor,
    rst2: Curve2dAdaptor,
    cons1: CurveOnSurface,
    cons2: CurveOnSurface,
    guide: CurveAdaptor,
    tguide: CurveAdaptor,
    ptrst1: Pnt,
    ptrst2: Pnt,
    pt2drst1: Pnt2d,
    pt2drst2: Pnt2d,
    prmrst1: f64,
    prmrst2: f64,
    istangent: bool,
    tgrst1: Vec3,
    tg2drst1: Vec2d,
    tgrst2: Vec3,
    tg2drst2: Vec2d,
    ray: f64,
    dray: f64,
    choix: i32,
    ptgui: Pnt,
    d1gui: Vec3,
    d2gui: Vec3,
    nplan: Vec3,
    normtg: f64,
    the_d: f64,
    surfref1: Option<SurfaceAdaptor>,
    rstref1: Option<Curve2dAdaptor>,
    surfref2: Option<SurfaceAdaptor>,
    rstref2: Option<Curve2dAdaptor>,
    maxang: f64,
    minang: f64,
    distmin: f64,
    my_s_shape: SectionShape,
    my_t_conv: ParameterisationType,
    tevol: LawFunc,
    fevol: LawFunc,
    error: Option<Error>,
}

impl RstRstEvolRad {
    pub fn new(
        surf1: SurfaceAdaptor,
        rst1: Curve2dAdaptor,
        surf2: SurfaceAdaptor,
        rst2: Curve2dAdaptor,
        c_guide: CurveAdaptor,
        evol: LawFunc,
    ) -> Result<Self> {
        Ok(Self {
            surf1: surf1.clone(),
            surf2: surf2.clone(),
            rst1: rst1.clone(),
            rst2: rst2.clone(),
            cons1: CurveOnSurface::new(rst1, surf1)?,
            cons2: CurveOnSurface::new(rst2, surf2)?,
            guide: c_guide.clone(),
            tguide: c_guide.clone(),
            ptrst1: Pnt::default(),
            ptrst2: Pnt::default(),
            pt2drst1: Pnt2d::default(),
            pt2drst2: Pnt2d::default(),
            prmrst1: 0.0,
            prmrst2: 0.0,
            istangent: true,
            tgrst1: Vec3::default(),
            tg2drst1: Vec2d::default(),
            tgrst2: Vec3::default(),
            tg2drst2: Vec2d::default(),
            ray: 0.0,
            dray: 0.0,
            choix: 0,
            ptgui: Pnt::default(),
            d1gui: Vec3::default(),
            d2gui: Vec3::default(),
            nplan: Vec3::default(),
            normtg: 0.0,
            the_d: 0.0,
            surfref1: None,
            rstref1: None,
            surfref2: None,
            rstref2: None,
            maxang: f64::MIN,
            minang: f64::MAX,
            distmin: f64::MAX,
            my_s_shape: SectionShape::Rational,
            my_t_conv: ParameterisationType::TgtThetaOver2,
            tevol: evol.clone(),
            fevol: evol.clone(),
            error: None,
        })
    }

    pub fn nb_variables(&self) -> i32 {
        2
    }

    /// `Blend_RstRstFunction::Pnt1`.
    pub fn pnt1(&self) -> Pnt {
        self.point_on_rst1()
    }

    /// `Blend_RstRstFunction::Pnt2`.
    pub fn pnt2(&self) -> Pnt {
        self.point_on_rst2()
    }

    pub fn nb_equations(&self) -> i32 {
        2
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        self.ptrst1 = self.cons1.value(x[1])?;
        self.ptrst2 = self.cons2.value(x[2])?;
        f[1] = self.nplan.xyz().dot(self.ptrst1.xyz()) + self.the_d;
        f[2] = self.nplan.xyz().dot(self.ptrst2.xyz()) + self.the_d;
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.cons1.d1(x[1])?;
        self.ptrst1 = r.p;
        let mut d11 = r.d1;
        let r = self.cons2.d1(x[2])?;
        self.ptrst2 = r.p;
        let mut d21 = r.d1;
        d[(1, 1)] = self.nplan.dot(&d11);
        d[(1, 2)] = 0.0;
        d[(2, 1)] = 0.0;
        d[(2, 2)] = self.nplan.dot(&d21);
        Ok(true)
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
        self.value(x, f)?;
        self.derivatives(x, d)?;
        Ok(true)
    }

    pub fn set_restriction(
        &mut self,
        surf_ref1: &SurfaceAdaptor,
        rst_ref1: &Curve2dAdaptor,
        surf_ref2: &SurfaceAdaptor,
        rst_ref2: &Curve2dAdaptor,
    ) -> Result<()> {
        self.surfref1 = Some(surf_ref1.clone());
        self.surfref2 = Some(surf_ref2.clone());
        self.rstref1 = Some(rst_ref1.clone());
        self.rstref2 = Some(rst_ref2.clone());
        Ok(())
    }

    pub fn set_param(&mut self, param: f64) -> Result<()> {
        self.d1gui = Vec3::new(0.0, 0.0, 0.0);
        self.nplan = Vec3::new(0.0, 0.0, 0.0);
        let r = self.tguide.d2(param)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.d2gui = r.d2;
        self.normtg = self.d1gui.magnitude();
        self.nplan.set_xyz(self.d1gui.normalized()?.xyz());
        let mut nplan_xyz = self.nplan.xyz();
        let mut ptgui_xyz = self.ptgui.xyz();
        self.the_d = nplan_xyz.dot(ptgui_xyz);
        self.the_d = self.the_d * (-1.0);
        //  theD   = - (nplan.XYZ().Dot(ptgui.XYZ()));
        (self.ray, self.dray) = self.tevol.d1(param)?;
        Ok(())
    }

    pub fn set_bounds(&mut self, first: f64, last: f64) -> Result<()> {
        self.tguide = self.guide.trim(first, last, 1.0e-12)?;
        self.tevol = self.fevol.trim(first, last, 1.0e-12)?;
        Ok(())
    }

    pub fn get_tolerance(&self, tolerance: &mut Vector, tol: f64) -> Result<()> {
        tolerance[1] = self.cons1.resolution(tol)?;
        tolerance[2] = self.cons2.resolution(tol)?;
        Ok(())
    }

    pub fn get_bounds(&self, inf_bound: &mut Vector, sup_bound: &mut Vector) -> Result<()> {
        inf_bound[1] = self.cons1.first_parameter();
        inf_bound[2] = self.cons2.first_parameter();
        sup_bound[1] = self.cons1.last_parameter();
        sup_bound[2] = self.cons2.last_parameter();
        Ok(())
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut valsol = Vector::new(1, 2);
        let mut secmember = Vector::new(1, 2);
        let mut gradsol = Matrix::new(1, 2, 1, 2);
        self.values(sol, &mut valsol, &mut gradsol)?;
        if valsol[1].abs() <= tol && valsol[2].abs() <= tol {
            // Calculation of tangents
            self.prmrst1 = sol[1];
            self.pt2drst1 = self.rst1.value(self.prmrst1)?;
            self.prmrst2 = sol[2];
            self.pt2drst2 = self.rst2.value(self.prmrst2)?;
            let r = self.cons1.d1(sol[1])?;
            self.ptrst1 = r.p;
            let mut d11 = r.d1;
            let r = self.cons2.d1(sol[2])?;
            self.ptrst2 = r.p;
            let mut d21 = r.d1;
            let mut dnplan = linear2(
                1.0 / self.normtg,
                self.d2gui,
                -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
                self.nplan,
            );
            let mut temp = Vec3::default();
            temp.set_xyz(self.ptrst1.xyz() - self.ptgui.xyz());
            secmember[1] = self.normtg - dnplan.dot(&temp);
            temp.set_xyz(self.ptrst2.xyz() - self.ptgui.xyz());
            secmember[2] = self.normtg - dnplan.dot(&temp);
            let resol = Gauss::new(&gradsol, 1.0e-20)?;
            if resol.is_done() {
                resol.solve_in_place(&mut secmember)?;
                self.istangent = false;
            } else {
                let mut sing_rs = Svd::new(&gradsol);
                if sing_rs.is_done() {
                    let mut dedt = secmember.clone();
                    sing_rs.solve(&dedt, &mut secmember, 1.0e-6)?;
                    self.istangent = false;
                } else {
                    self.istangent = true;
                }
            }
            if !self.istangent {
                self.tgrst1 = d11 * secmember[1];
                self.tgrst2 = d21 * secmember[2];
                let r = self.surf1.d1(self.pt2drst1.x(), self.pt2drst1.y())?;
                let mut d1urst1 = r.d1u;
                let mut d1vrst1 = r.d1v;
                let (mut a, mut b) = t3d_to_2d(self.tgrst1, d1urst1, d1vrst1)?;
                self.tg2drst1.set_coord(a, b);
                let r = self.surf2.d1(self.pt2drst2.x(), self.pt2drst2.y())?;
                let mut d1urst2 = r.d1u;
                let mut d1vrst2 = r.d1v;
                (a, b) = t3d_to_2d(self.tgrst1, d1urst2, d1vrst2)?;
                self.tg2drst2.set_coord(a, b);
            }
            let mut center = Pnt::default();
            let mut not_used = Vec3::default();
            let mut is_center =
                self.center_circle_rst1rst2(self.ptrst1, self.ptrst2, self.nplan, &mut center, &mut not_used)?;
            if !is_center {
                return Ok(false);
            }
            let mut n1 = Vec3::from_points(&center, &self.ptrst1);
            let mut n2 = Vec3::from_points(&center, &self.ptrst2);
            n1.normalize()?;
            n2.normalize()?;
            let mut cosa = n1.dot(&n2);
            let mut sina = self.nplan.dot(&n1.crossed(&n2));
            if self.choix % 2 != 0 {
                // nplan is changed into -nplan
                sina = -sina;
            }
            let mut angle = cosa.acos();
            if sina < 0.0 {
                angle = 2.0 * PI - angle;
            }
            if angle > self.maxang {
                self.maxang = angle;
            }
            if angle < self.minang {
                self.minang = angle;
            }
            self.distmin = std_min(self.distmin, self.ptrst1.distance(&self.ptrst2));
            return Ok(true);
        }
        self.istangent = true;
        Ok(false)
    }

    pub fn get_minimal_distance(&self) -> Result<f64> {
        Ok(self.distmin)
    }

    pub fn point_on_rst1(&self) -> Pnt {
        self.ptrst1
    }

    pub fn point_on_rst2(&self) -> Pnt {
        self.ptrst2
    }

    pub fn pnt2d_on_rst1(&self) -> Pnt2d {
        self.pt2drst1
    }

    pub fn pnt2d_on_rst2(&self) -> Pnt2d {
        self.pt2drst2
    }

    pub fn parameter_on_rst1(&self) -> f64 {
        self.prmrst1
    }

    pub fn parameter_on_rst2(&self) -> f64 {
        self.prmrst2
    }

    pub fn is_tangency_point(&self) -> bool {
        self.istangent
    }

    pub fn tangent_on_rst1(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BRepBlend_RstRstEvolRad::TangentOnRst1"));
        }
        Ok(self.tgrst1)
    }

    pub fn tangent_2d_on_rst1(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BRepBlend_RstRstEvolRad::Tangent2dOnRst1"));
        }
        Ok(self.tg2drst1)
    }

    pub fn tangent_on_rst2(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BRepBlend_RstRstEvolRad::TangentOnRst2"));
        }
        Ok(self.tgrst2)
    }

    pub fn tangent_2d_on_rst2(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BRepBlend_RstRstEvolRad::Tangent2dOnRst2"));
        }
        Ok(self.tg2drst2)
    }

    pub fn decroch(&self, sol: &Vector) -> Result<(BlendDecrochStatus, Vec3, Vec3, Vec3, Vec3)> {
        let mut n_rst1 = Vec3::default();
        let mut tg_rst1 = Vec3::default();
        let mut n_rst2 = Vec3::default();
        let mut tg_rst2 = Vec3::default();
        let (mut u, mut v) = self.rstref1.as_ref().ok_or(NULL)?.value(sol[1])?.coord();
        let r = self.surfref1.as_ref().ok_or(NULL)?.d1(u, v)?;
        let mut pt_tmp1 = r.p;
        let mut d1u = r.d1u;
        let mut d1v = r.d1v;
        // Normal to the reference surface 1
        n_rst1 = d1u.crossed(&d1v);
        (u, v) = self.rstref2.as_ref().ok_or(NULL)?.value(sol[2])?.coord();
        let r = self.surfref2.as_ref().ok_or(NULL)?.d1(u, v)?;
        let mut pt_tmp2 = r.p;
        d1u = r.d1u;
        d1v = r.d1v;
        // Normal to the reference surface 2
        n_rst2 = d1u.crossed(&d1v);
        let mut center = Pnt::default();
        let mut not_used = Vec3::default();
        self.center_circle_rst1rst2(pt_tmp1, pt_tmp2, self.nplan, &mut center, &mut not_used)?;
        let mut norm = self.nplan.crossed(&n_rst1).magnitude();
        let mut unsurnorm = 1.0 / norm;
        let mut n_rst1in_plane = linear2(self.nplan.dot(&n_rst1) * unsurnorm, self.nplan, -unsurnorm, n_rst1);
        let mut centptrst = Vec3::default();
        centptrst.set_xyz(pt_tmp1.xyz() - center.xyz());
        if centptrst.dot(&n_rst1in_plane) < 0.0 {
            n_rst1in_plane.reverse();
        }
        tg_rst1 = self.nplan.crossed(&centptrst);
        norm = self.nplan.crossed(&n_rst2).magnitude();
        unsurnorm = 1.0 / norm;
        let mut n_rst2in_plane = linear2(self.nplan.dot(&n_rst2) * unsurnorm, self.nplan, -unsurnorm, n_rst2);
        centptrst.set_xyz(pt_tmp2.xyz() - center.xyz());
        if centptrst.dot(&n_rst2in_plane) < 0.0 {
            n_rst2in_plane.reverse();
        }
        tg_rst2 = self.nplan.crossed(&centptrst);
        if self.choix % 2 != 0 {
            tg_rst1.reverse();
            tg_rst2.reverse();
        }
        // Vectors are returned
        if n_rst1in_plane.dot(&tg_rst1) > -1.0e-10 {
            if n_rst2in_plane.dot(&tg_rst2) < 1.0e-10 {
                return Ok((BlendDecrochStatus::DecrochBoth, n_rst1, tg_rst1, n_rst2, tg_rst2));
            } else {
                return Ok((BlendDecrochStatus::DecrochRst1, n_rst1, tg_rst1, n_rst2, tg_rst2));
            }
        } else {
            if n_rst2in_plane.dot(&tg_rst2) < 1.0e-10 {
                return Ok((BlendDecrochStatus::DecrochRst2, n_rst1, tg_rst1, n_rst2, tg_rst2));
            } else {
                return Ok((BlendDecrochStatus::NoDecroch, n_rst1, tg_rst1, n_rst2, tg_rst2));
            }
        }
    }

    pub fn set_choix(&mut self, choix: i32) {
        self.choix = choix;
    }

    pub fn set_section_shape(&mut self, type_section: SectionShape) {
        self.my_s_shape = type_section;
    }

    pub fn center_circle_rst1rst2(
        &self,
        pt_rst1: Pnt,
        pt_rst2: Pnt,
        np: Vec3,
        center: &mut Pnt,
        vd_med: &mut Vec3,
    ) -> Result<bool> {
        let mut rst1rst2 = Vec3::from_points(&pt_rst1, &pt_rst2);
        //,NRst1;  vdmedNor  vector director of the perpendicular bisector
        // distance between the middle of PtRst1,PtRst2 and Center
        // Calculate the center of the circle
        *vd_med = rst1rst2.crossed(&np);
        let mut norm2 = rst1rst2.square_magnitude();
        let mut dist = self.ray * self.ray - 0.25 * norm2;
        if self.choix > 2 {
            (*vd_med).reverse();
        }
        if dist < -1.0e-7 {
            return Ok(false);
        }
        if dist > 1.0e-7 {
            dist = dist.sqrt();
            let mut vdmed_nor = (*vd_med).normalized()?;
            (*center).set_xyz(rst1rst2.xyz() * 0.5 + pt_rst1.xyz() + (vdmed_nor.xyz() * dist));
        } else {
            (*center).set_xyz(rst1rst2.xyz() * 0.5 + pt_rst1.xyz());
        }
        Ok(true)
    }

    pub fn section_circ(&mut self, param: f64, u: f64, v: f64) -> Result<(f64, f64, Circ)> {
        let r = self.tguide.d1(param)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.ray = self.tevol.value(param)?;
        let mut np = self.d1gui.normalized()?;
        self.ptrst1 = self.cons1.value(u)?;
        self.ptrst2 = self.cons2.value(v)?;
        let mut not_used = Vec3::default();
        let mut center = Pnt::default();
        self.center_circle_rst1rst2(self.ptrst1, self.ptrst2, np, &mut center, &mut not_used)?;
        let mut c = Circ::default();
        c.set_radius(self.ray.abs())?;
        let mut ns = Vec3::from_points(&center, &self.ptrst1).normalized()?;
        if self.choix % 2 != 0 {
            np.reverse();
        }
        c.set_position(Ax2::new(center, Dir::from_vec(np)?, Dir::from_vec(ns)?)?);
        // ElCLib::Parameter(C, pts);
        let mut pdeb = 0.0;
        let mut pfin = elclib::circle_parameter(c.position(), &self.ptrst2);
        // Test negative and quasi null angles: Special case
        if pfin > 1.5 * PI {
            np.reverse();
            c.set_position(Ax2::new(center, Dir::from_vec(np)?, Dir::from_vec(ns)?)?);
            pfin = elclib::circle_parameter(c.position(), &self.ptrst2);
        }
        if pfin < precision::p_confusion() {
            pfin += precision::p_confusion();
        }
        Ok((pdeb, pfin, c))
    }

    pub fn is_rational(&self) -> bool {
        self.my_s_shape == SectionShape::Rational || self.my_s_shape == SectionShape::QuasiAngular
    }

    pub fn get_section_size(&self) -> Result<f64> {
        Ok(self.maxang * self.ray.abs())
    }

    pub fn get_minimal_weight(&self, weights: &mut [f64]) -> Result<()> {
        get_minimal_weights(self.my_s_shape, self.my_t_conv, self.minang, self.maxang, weights)?;
        Ok(())
    }

    pub fn nb_intervals(&self, s: GeomAbsShape) -> Result<i32> {
        let mut nb_int_courbe = self.guide.nb_intervals(next_shape(s))?;
        let mut nb_int_loi = self.fevol.nb_intervals(s)?;
        if nb_int_loi == 1 {
            return Ok(nb_int_courbe);
        }
        let mut int_c = vec![0.0; (nb_int_courbe + 1) as usize];
        let mut int_l = vec![0.0; (nb_int_loi + 1) as usize];
        let mut inter: Vec<f64> = Vec::new();
        copy_into(&mut int_c, &self.guide.intervals(next_shape(s))?);
        self.fevol.intervals(&mut int_l, s)?;
        merge_intervals(&int_c, &int_l, &mut inter);
        Ok((inter.len() as i32) - 1)
    }

    pub fn intervals(&self, t: &mut [f64], s: GeomAbsShape) -> Result<()> {
        let mut nb_int_courbe = self.guide.nb_intervals(next_shape(s))?;
        let mut nb_int_loi = self.fevol.nb_intervals(s)?;
        if nb_int_loi == 1 {
            copy_into(t, &self.guide.intervals(next_shape(s))?);
        } else {
            let mut int_c = vec![0.0; (nb_int_courbe + 1) as usize];
            let mut int_l = vec![0.0; (nb_int_loi + 1) as usize];
            let mut inter: Vec<f64> = Vec::new();
            copy_into(&mut int_c, &self.guide.intervals(next_shape(s))?);
            self.fevol.intervals(&mut int_l, s)?;
            merge_intervals(&int_c, &int_l, &mut inter);
            for ii in 1..=(inter.len() as i32) {
                t[(ii - 1) as usize] = inter[(ii - 1) as usize];
            }
        }
        Ok(())
    }

    pub fn get_shape(&mut self) -> Result<(i32, i32, i32, i32)> {
        let mut nb_poles: i32;
        let mut nb_knots: i32;
        let mut degree: i32;
        let mut nb_poles2d = 2;
        (nb_poles, nb_knots, degree, self.my_t_conv) = get_shape(self.my_s_shape, self.maxang, self.my_t_conv);
        Ok((nb_poles, nb_knots, degree, nb_poles2d))
    }

    pub fn get_tolerance_uv(
        &self,
        bound_tol: f64,
        surf_tol: f64,
        angle_tol: f64,
        tol3d: &mut Vector,
        tol1d: &mut Vector,
    ) -> Result<()> {
        let mut low = tol3d.lower();
        let mut up = tol3d.upper();
        let mut tol =
            geom_fill_circle::get_tolerance(self.my_t_conv, self.minang, self.ray.abs(), angle_tol, surf_tol)?;
        tol1d.init(surf_tol);
        tol3d.init(surf_tol);
        tol3d[up - 1] = std_min(tol, surf_tol);
        tol3d[low + 1] = tol3d[up - 1];
        tol3d[up] = std_min(tol, bound_tol);
        tol3d[low] = tol3d[up];
        Ok(())
    }

    pub fn knots(&mut self, t_knots: &mut [f64]) -> Result<()> {
        geom_fill_circle::knots(self.my_t_conv, t_knots);
        Ok(())
    }

    pub fn mults(&mut self, t_mults: &mut [i32]) -> Result<()> {
        geom_fill_circle::mults(self.my_t_conv, t_mults);
        Ok(())
    }

    pub fn section_d0(
        &mut self,
        p: &BlendPoint,
        poles: &mut [Pnt],
        poles2d: &mut [Pnt2d],
        weights: &mut [f64],
    ) -> Result<()> {
        let mut prm = p.parameter();
        let low = 0;
        let upp = poles.len() - 1;
        let r = self.tguide.d1(prm)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.ray = self.tevol.value(prm)?;
        self.nplan = self.d1gui.normalized()?;
        let mut u = p.parameter_on_c1()?;
        let mut v = p.parameter_on_c2()?;
        let mut pt2d1 = self.rst1.value(u)?;
        let mut pt2d2 = self.rst2.value(v)?;
        self.ptrst1 = self.cons1.value(u)?;
        self.ptrst2 = self.cons2.value(v)?;
        self.distmin = std_min(self.distmin, self.ptrst1.distance(&self.ptrst2));
        poles2d[0].set_coord(pt2d1.x(), pt2d1.y());
        poles2d[poles2d.len() - 1].set_coord(pt2d2.x(), pt2d2.y());
        // Linear Case
        if self.my_s_shape == SectionShape::Linear {
            poles[low] = self.ptrst1;
            poles[upp] = self.ptrst2;
            weights[low] = 1.0;
            weights[upp] = 1.0;
            return Ok(());
        }
        // Calculate the center of the circle
        let mut not_used = Vec3::default();
        let mut center = Pnt::default();
        self.center_circle_rst1rst2(self.ptrst1, self.ptrst2, self.nplan, &mut center, &mut not_used)?;
        // normals to the section with points
        let mut n1 = Vec3::from_points(&center, &self.ptrst1).normalized()?;
        let mut n2 = Vec3::from_points(&center, &self.ptrst2).normalized()?;
        if self.choix % 2 != 0 {
            self.nplan.reverse();
        }
        geom_fill_circle::get_circle(
            self.my_t_conv,
            &n1,
            &n2,
            &self.nplan,
            &self.ptrst1,
            &self.ptrst2,
            self.ray.abs(),
            &center,
            poles,
            weights,
        )?;
        Ok(())
    }

    pub fn section_d1(
        &mut self,
        p: &BlendPoint,
        poles: &mut [Pnt],
        d_poles: &mut [Vec3],
        poles2d: &mut [Pnt2d],
        d_poles2d: &mut [Vec2d],
        weights: &mut [f64],
        d_weights: &mut [f64],
    ) -> Result<bool> {
        //,np2, dnp2;
        let mut d1n1 = Vec3::default();
        let mut d1n2 = Vec3::default();
        let mut tgct = Vec3::default();
        let mut sol = Vector::new(1, 2);
        let mut valsol = Vector::new(1, 2);
        let mut secmember = Vector::new(1, 2);
        let mut gradsol = Matrix::new(1, 2, 1, 2);
        let mut prm = p.parameter();
        let low = 0;
        let upp = poles.len() - 1;
        let mut istgt: bool;
        let r = self.tguide.d2(prm)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.d2gui = r.d2;
        (self.ray, self.dray) = self.tevol.d1(prm)?;
        self.normtg = self.d1gui.magnitude();
        self.nplan = self.d1gui.normalized()?;
        let mut dnplan = linear2(
            1.0 / self.normtg,
            self.d2gui,
            -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
            self.nplan,
        );
        self.prmrst1 = p.parameter_on_c1()?;
        sol[1] = self.prmrst1;
        self.prmrst2 = p.parameter_on_c2()?;
        sol[2] = self.prmrst2;
        self.pt2drst1 = self.rst1.value(self.prmrst1)?;
        self.pt2drst2 = self.rst2.value(self.prmrst2)?;
        self.values(&sol, &mut valsol, &mut gradsol)?;
        let r = self.cons1.d1(sol[1])?;
        self.ptrst1 = r.p;
        let mut d11 = r.d1;
        let r = self.cons2.d1(sol[2])?;
        self.ptrst2 = r.p;
        let mut d21 = r.d1;
        let mut temp = Vec3::default();
        temp.set_xyz(self.ptrst1.xyz() - self.ptgui.xyz());
        secmember[1] = self.normtg - dnplan.dot(&temp);
        temp.set_xyz(self.ptrst2.xyz() - self.ptgui.xyz());
        secmember[2] = self.normtg - dnplan.dot(&temp);
        let resol = Gauss::new(&gradsol, 1.0e-9)?;
        if resol.is_done() {
            istgt = false;
            resol.solve_in_place(&mut secmember)?;
        } else {
            let mut sing_rs = Svd::new(&gradsol);
            if sing_rs.is_done() {
                let mut dedt = secmember.clone();
                sing_rs.solve(&dedt, &mut secmember, 1.0e-6)?;
                istgt = false;
            } else {
                istgt = true;
            }
        }
        let mut rst1rst2 = Vec3::from_points(&self.ptrst1, &self.ptrst2);
        let mut center = Pnt::default();
        let mut med = Vec3::default();
        let mut is_center = self.center_circle_rst1rst2(self.ptrst1, self.ptrst2, self.nplan, &mut center, &mut med)?;
        if !is_center {
            return Ok(false);
        }
        let mut normmed = med.magnitude();
        med.normalize()?;
        let mut n1 = Vec3::from_points(&center, &self.ptrst1);
        let mut n2 = Vec3::from_points(&center, &self.ptrst2);
        if !istgt {
            // secmember contains derivatives of parameters on curves
            // corresponding to t
            self.tgrst1 = d11 * secmember[1];
            self.tgrst2 = d21 * secmember[2];
            let mut norm2 = rst1rst2.square_magnitude();
            let mut d1rst1rst2 = self.tgrst2 - self.tgrst1;
            let mut dist = self.ray * self.ray - 0.25 * norm2;
            let mut invdray = self.dray / self.ray;
            if dist > 1.0e-7 {
                let mut d1p1p2cros_np = d1rst1rst2.crossed(&self.nplan) + rst1rst2.crossed(&dnplan);
                // derivative of the bisector
                let mut dmed = d1p1p2cros_np - (med * med.dot(&d1p1p2cros_np));
                dmed.divide(normmed);
                dist = dist.sqrt();
                let mut d1dist = (self.ray * self.dray - 0.25 * rst1rst2.dot(&d1rst1rst2)) / dist;
                if self.choix > 2 {
                    dmed.reverse();
                }
                // derivative of the coefficient Dist is located in dmed
                dmed = linear2(dist, dmed, d1dist, med);
                d1rst1rst2.multiply(0.5);
                // derivative of the Normal to the curve in P1
                d1n1 = (-(d1rst1rst2 + dmed + (n1 * invdray))).divided(self.ray);
                // derivative of the Normal to the curve in P2
                d1n2 = (d1rst1rst2 - dmed - (n2 * invdray)).divided(self.ray);
            } else {
                d1rst1rst2.multiply(0.5);
                // Normal to the curve in P1
                d1n1 = (-(d1rst1rst2 + (n1 * invdray))).divided(self.ray);
                // Normal to the curve in P2
                d1n2 = (d1rst1rst2 - (n2 * invdray)).divided(self.ray);
            }
        }
        n1.normalize()?;
        n2.normalize()?;
        // Tops 2D
        poles2d[0].set_coord(self.pt2drst1.x(), self.pt2drst1.y());
        poles2d[poles2d.len() - 1].set_coord(self.pt2drst2.x(), self.pt2drst2.y());
        if !istgt {
            let r = self.surf1.d1(self.pt2drst1.x(), self.pt2drst1.y())?;
            let mut d1urst = r.d1u;
            let mut d1vrst = r.d1v;
            let (mut a, mut b) = t3d_to_2d(self.tgrst1, d1urst, d1vrst)?;
            d_poles2d[0].set_coord(a, b);
            let r = self.surf2.d1(self.pt2drst2.x(), self.pt2drst2.y())?;
            d1urst = r.d1u;
            d1vrst = r.d1v;
            (a, b) = t3d_to_2d(self.tgrst2, d1urst, d1vrst)?;
            d_poles2d[poles2d.len() - 1].set_coord(a, b);
        }
        // Linear Case
        if self.my_s_shape == SectionShape::Linear {
            poles[low] = self.ptrst1;
            poles[upp] = self.ptrst2;
            weights[low] = 1.0;
            weights[upp] = 1.0;
            if !istgt {
                d_poles[low] = self.tgrst1;
                d_poles[upp] = self.tgrst2;
                d_weights[low] = 0.0;
                d_weights[upp] = 0.0;
            }
            return Ok(!istgt);
        }
        // Case of the circle
        // tangent to the center of the circle
        if !istgt {
            tgct = linear2_plus(-self.ray, d1n1, -self.dray, n1, self.tgrst1);
        }
        if self.choix % 2 != 0 {
            self.nplan.reverse();
            dnplan.reverse();
        }
        if !istgt {
            return geom_fill_circle::get_circle_d1(
                self.my_t_conv,
                &n1,
                &n2,
                &d1n1,
                &d1n2,
                &self.nplan,
                &dnplan,
                &self.ptrst1,
                &self.ptrst2,
                &self.tgrst1,
                &self.tgrst2,
                self.ray.abs(),
                self.dray,
                &center,
                &tgct,
                poles,
                d_poles,
                weights,
                d_weights,
            );
        } else {
            geom_fill_circle::get_circle(
                self.my_t_conv,
                &n1,
                &n2,
                &self.nplan,
                &self.ptrst1,
                &self.ptrst2,
                self.ray.abs(),
                &center,
                poles,
                weights,
            )?;
            return Ok(false);
        }
    }

    pub fn section_d2(
        &mut self,
        a0: &BlendPoint,
        a1: &mut [Pnt],
        a2: &mut [Vec3],
        a3: &mut [Vec3],
        a4: &mut [Pnt2d],
        a5: &mut [Vec2d],
        a6: &mut [Vec2d],
        a7: &mut [f64],
        a8: &mut [f64],
        a9: &mut [f64],
    ) -> Result<bool> {
        Ok(false)
    }

    pub fn resolution(&self, ic2d: i32, tol: f64) -> Result<(f64, f64)> {
        let mut tol_u: f64;
        let mut tol_v: f64;
        if ic2d == 1 {
            tol_u = self.surf1.u_resolution(tol)?;
            tol_v = self.surf1.v_resolution(tol)?;
        } else {
            tol_u = self.surf2.u_resolution(tol)?;
            tol_v = self.surf2.v_resolution(tol)?;
        }
        Ok((tol_u, tol_v))
    }
}

occt_blend::blend_function_set!(RstRstEvolRad);
occt_blend::blend_app_function!(RstRstEvolRad);
occt_blend::blend_rst_rst_function!(RstRstEvolRad);
