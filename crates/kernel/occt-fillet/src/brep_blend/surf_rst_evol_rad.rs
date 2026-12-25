// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_SurfRstEvolRad`. The function of a rolling ball of variable radius between a surface and a restriction curve.

use std::f64::consts::PI;

use occt_blend::blend::BlendPoint;
use occt_blend::blend_func::{
    geom_fill_circle, get_minimal_weights, get_shape, merge_intervals, next_shape, t3d_to_2d, SectionShape,
};
use occt_blend::error::{Error, Result, NULL};
use occt_blend::linear::{copy_into, linear1_plus, linear2, linear2_plus, linear3, linear3_plus, std_min};
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_convert::ParameterisationType;
use occt_geom::Shape as GeomAbsShape;
use occt_geomfill::law::{LawFunc, LawFunction};
use occt_gp::{elclib, precision, Ax2, Circ, Dir, Pnt, Pnt2d, Vec2d, Vec3};
use occt_math::{Gauss, Matrix, Svd, Vector};

/// The function of a rolling ball of variable radius between a surface and a restriction curve.
pub struct SurfRstEvolRad {
    surf: SurfaceAdaptor,
    surfrst: SurfaceAdaptor,
    rst: Curve2dAdaptor,
    cons: CurveOnSurface,
    guide: CurveAdaptor,
    tguide: CurveAdaptor,
    pts: Pnt,
    ptrst: Pnt,
    pt2ds: Pnt2d,
    pt2drst: Pnt2d,
    prmrst: f64,
    istangent: bool,
    tgs: Vec3,
    tg2ds: Vec2d,
    tgrst: Vec3,
    tg2drst: Vec2d,
    ray: f64,
    dray: f64,
    choix: i32,
    ptgui: Pnt,
    d1gui: Vec3,
    d2gui: Vec3,
    nplan: Vec3,
    normtg: f64,
    the_d: f64,
    surfref: Option<SurfaceAdaptor>,
    rstref: Option<Curve2dAdaptor>,
    maxang: f64,
    minang: f64,
    distmin: f64,
    my_s_shape: SectionShape,
    my_t_conv: ParameterisationType,
    tevol: LawFunc,
    fevol: LawFunc,
    sg1: f64,
    error: Option<Error>,
}

impl SurfRstEvolRad {
    pub fn new(
        surf: SurfaceAdaptor,
        surf_rst: SurfaceAdaptor,
        rst: Curve2dAdaptor,
        c_guide: CurveAdaptor,
        evol: LawFunc,
    ) -> Result<Self> {
        Ok(Self {
            surf: surf.clone(),
            surfrst: surf_rst.clone(),
            rst: rst.clone(),
            cons: CurveOnSurface::new(rst, surf_rst)?,
            guide: c_guide.clone(),
            tguide: c_guide.clone(),
            pts: Pnt::default(),
            ptrst: Pnt::default(),
            pt2ds: Pnt2d::default(),
            pt2drst: Pnt2d::default(),
            prmrst: 0.0,
            istangent: true,
            tgs: Vec3::default(),
            tg2ds: Vec2d::default(),
            tgrst: Vec3::default(),
            tg2drst: Vec2d::default(),
            ray: 0.0,
            dray: 0.0,
            choix: 0,
            ptgui: Pnt::default(),
            d1gui: Vec3::default(),
            d2gui: Vec3::default(),
            nplan: Vec3::default(),
            normtg: 0.0,
            the_d: 0.0,
            surfref: None,
            rstref: None,
            maxang: f64::MIN,
            minang: f64::MAX,
            distmin: f64::MAX,
            my_s_shape: SectionShape::Rational,
            my_t_conv: ParameterisationType::TgtThetaOver2,
            tevol: evol.clone(),
            fevol: evol.clone(),
            sg1: 0.0,
            error: None,
        })
    }

    pub fn nb_variables(&self) -> i32 {
        3
    }

    /// `Blend_SurfRstFunction::Pnt1`.
    pub fn pnt1(&self) -> Pnt {
        self.point_on_s()
    }

    /// `Blend_SurfRstFunction::Pnt2`.
    pub fn pnt2(&self) -> Pnt {
        self.point_on_rst()
    }

    pub fn nb_equations(&self) -> i32 {
        3
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let r = self.surf.d1(x[1], x[2])?;
        self.pts = r.p;
        let mut d1u1 = r.d1u;
        let mut d1v1 = r.d1v;
        self.ptrst = self.cons.value(x[3])?;
        f[1] = self.nplan.xyz().dot(self.pts.xyz()) + self.the_d;
        f[2] = self.nplan.xyz().dot(self.ptrst.xyz()) + self.the_d;
        let mut ns = d1u1.crossed(&d1v1);
        let mut norm = self.nplan.crossed(&ns).magnitude();
        ns = linear2(self.nplan.dot(&ns) / norm, self.nplan, -1.0 / norm, ns);
        let mut vref = linear1_plus(self.ray, ns, Vec3::from_points(&self.ptrst, &self.pts));
        f[3] = vref.square_magnitude() - self.ray * self.ray;
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.surf.d2(x[1], x[2])?;
        self.pts = r.p;
        let mut d1u1 = r.d1u;
        let mut d1v1 = r.d1v;
        let mut d2u1 = r.d2u;
        let mut d2v1 = r.d2v;
        let mut d2uv1 = r.d2uv;
        let r = self.cons.d1(x[3])?;
        self.ptrst = r.p;
        let mut d1 = r.d1;
        d[(1, 1)] = self.nplan.dot(&d1u1);
        d[(1, 2)] = self.nplan.dot(&d1v1);
        d[(1, 3)] = 0.0;
        d[(2, 1)] = 0.0;
        d[(2, 2)] = 0.0;
        d[(2, 3)] = self.nplan.dot(&d1);
        let mut ns = d1u1.crossed(&d1v1);
        let mut ncrossns = self.nplan.crossed(&ns);
        let mut norm = ncrossns.magnitude();
        let mut ndotns = self.nplan.dot(&ns);
        let mut vref = linear2(ndotns, self.nplan, -1.0, ns);
        vref.divide(norm);
        vref = linear1_plus(self.ray, vref, Vec3::from_points(&self.ptrst, &self.pts));
        // Derivative corresponding to u1
        let mut temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
        let mut grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
        let mut resul = linear3_plus(
            -self.ray / norm * (grosterme * ndotns - self.nplan.dot(&temp)),
            self.nplan,
            self.ray * grosterme / norm,
            ns,
            -self.ray / norm,
            temp,
            d1u1,
        );
        d[(3, 1)] = 2.0 * (resul.dot(&vref));
        // Derivative corresponding to v1
        temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
        grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
        resul = linear3_plus(
            -self.ray / norm * (grosterme * ndotns - self.nplan.dot(&temp)),
            self.nplan,
            self.ray * grosterme / norm,
            ns,
            -self.ray / norm,
            temp,
            d1v1,
        );
        d[(3, 2)] = 2.0 * (resul.dot(&vref));
        d[(3, 3)] = -2.0 * (d1.dot(&vref));
        Ok(true)
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.surf.d2(x[1], x[2])?;
        self.pts = r.p;
        let mut d1u1 = r.d1u;
        let mut d1v1 = r.d1v;
        let mut d2u1 = r.d2u;
        let mut d2v1 = r.d2v;
        let mut d2uv1 = r.d2uv;
        let r = self.cons.d1(x[3])?;
        self.ptrst = r.p;
        let mut d1 = r.d1;
        f[1] = self.nplan.xyz().dot(self.pts.xyz()) + self.the_d;
        f[2] = self.nplan.xyz().dot(self.ptrst.xyz()) + self.the_d;
        d[(1, 1)] = self.nplan.dot(&d1u1);
        d[(1, 2)] = self.nplan.dot(&d1v1);
        d[(1, 3)] = 0.0;
        d[(2, 1)] = 0.0;
        d[(2, 2)] = 0.0;
        d[(2, 3)] = self.nplan.dot(&d1);
        let mut ns = d1u1.crossed(&d1v1);
        let mut ncrossns = self.nplan.crossed(&ns);
        let mut norm = ncrossns.magnitude();
        let mut ndotns = self.nplan.dot(&ns);
        let mut vref = linear2(ndotns, self.nplan, -1.0, ns);
        vref.divide(norm);
        vref = linear1_plus(self.ray, vref, Vec3::from_points(&self.ptrst, &self.pts));
        f[3] = vref.square_magnitude() - self.ray * self.ray;
        // Derivative corresponding to u1
        let mut temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
        let mut grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
        let mut resul = linear3_plus(
            -self.ray / norm * (grosterme * ndotns - self.nplan.dot(&temp)),
            self.nplan,
            self.ray * grosterme / norm,
            ns,
            -self.ray / norm,
            temp,
            d1u1,
        );
        d[(3, 1)] = 2.0 * (resul.dot(&vref));
        // Derivative corresponding to v1
        temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
        grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
        resul = linear3_plus(
            -self.ray / norm * (grosterme * ndotns - self.nplan.dot(&temp)),
            self.nplan,
            self.ray * grosterme / norm,
            ns,
            -self.ray / norm,
            temp,
            d1v1,
        );
        d[(3, 2)] = 2.0 * (resul.dot(&vref));
        d[(3, 3)] = -2.0 * (d1.dot(&vref));
        Ok(true)
    }

    pub fn set_restriction(&mut self, surf_ref: &SurfaceAdaptor, rst_ref: &Curve2dAdaptor) -> Result<()> {
        self.surfref = Some(surf_ref.clone());
        self.rstref = Some(rst_ref.clone());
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
        (self.ray, self.dray) = self.tevol.d1(param)?;
        self.ray = self.sg1 * self.ray;
        self.dray = self.sg1 * self.dray;
        Ok(())
    }

    pub fn set_bounds(&mut self, first: f64, last: f64) -> Result<()> {
        self.tguide = self.guide.trim(first, last, 1.0e-12)?;
        self.tevol = self.fevol.trim(first, last, 1.0e-12)?;
        Ok(())
    }

    pub fn get_tolerance(&self, tolerance: &mut Vector, tol: f64) -> Result<()> {
        tolerance[1] = self.surf.u_resolution(tol)?;
        tolerance[2] = self.surf.v_resolution(tol)?;
        tolerance[3] = self.cons.resolution(tol)?;
        Ok(())
    }

    pub fn get_bounds(&self, inf_bound: &mut Vector, sup_bound: &mut Vector) -> Result<()> {
        inf_bound[1] = self.surf.first_u_parameter();
        inf_bound[2] = self.surf.first_v_parameter();
        inf_bound[3] = self.cons.first_parameter();
        sup_bound[1] = self.surf.last_u_parameter();
        sup_bound[2] = self.surf.last_v_parameter();
        sup_bound[3] = self.cons.last_parameter();
        if !precision::is_infinite(inf_bound[1]) && !precision::is_infinite(sup_bound[1]) {
            let mut range = sup_bound[1] - inf_bound[1];
            inf_bound[1] -= range;
            sup_bound[1] += range;
        }
        if !precision::is_infinite(inf_bound[2]) && !precision::is_infinite(sup_bound[2]) {
            let mut range = sup_bound[2] - inf_bound[2];
            inf_bound[2] -= range;
            sup_bound[2] += range;
        }
        Ok(())
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut valsol = Vector::new(1, 3);
        let mut secmember = Vector::new(1, 3);
        let mut gradsol = Matrix::new(1, 3, 1, 3);
        self.values(sol, &mut valsol, &mut gradsol)?;
        if valsol[1].abs() <= tol && valsol[2].abs() <= tol && valsol[3].abs() <= 2.0 * tol * self.ray.abs() {
            // Calculation of tangents
            self.pt2ds = Pnt2d::new(sol[1], sol[2]);
            self.prmrst = sol[3];
            self.pt2drst = self.rst.value(self.prmrst)?;
            let r = self.surf.d1(sol[1], sol[2])?;
            self.pts = r.p;
            let mut d1u1 = r.d1u;
            let mut d1v1 = r.d1v;
            let r = self.cons.d1(sol[3])?;
            self.ptrst = r.p;
            let mut d1 = r.d1;
            let mut dnplan = linear2(
                1.0 / self.normtg,
                self.d2gui,
                -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
                self.nplan,
            );
            let mut temp = Vec3::default();
            temp.set_xyz(self.pts.xyz() - self.ptgui.xyz());
            secmember[1] = self.normtg - dnplan.dot(&temp);
            temp.set_xyz(self.ptrst.xyz() - self.ptgui.xyz());
            secmember[2] = self.normtg - dnplan.dot(&temp);
            let mut ns = d1u1.crossed(&d1v1);
            let mut ncrossns = self.nplan.crossed(&ns);
            let mut ndotns = self.nplan.dot(&ns);
            let mut norm = ncrossns.magnitude();
            let mut grosterme = ncrossns.dot(&dnplan.crossed(&ns)) / norm / norm;
            let mut dnw = linear3(
                (dnplan.dot(&ns) - grosterme * ndotns) / norm,
                self.nplan,
                ndotns / norm,
                dnplan,
                grosterme / norm,
                ns,
            );
            ns = linear2(ndotns / norm, self.nplan, -1.0 / norm, ns);
            let mut resul = linear1_plus(self.ray, ns, Vec3::from_points(&self.ptrst, &self.pts));
            secmember[3] =
                -2.0 * self.ray * (dnw.dot(&resul)) - 2.0 * self.dray * (ns.dot(&resul)) + 2.0 * self.ray * self.dray;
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
                self.tgs = linear2(secmember[1], d1u1, secmember[2], d1v1);
                self.tgrst = d1 * secmember[3];
                self.tg2ds.set_coord(secmember[1], secmember[2]);
                let r = self.surfrst.d1(self.pt2drst.x(), self.pt2drst.y())?;
                let mut d1urst = r.d1u;
                let mut d1vrst = r.d1v;
                let (mut a, mut b) = t3d_to_2d(self.tgrst, d1urst, d1vrst)?;
                self.tg2drst.set_coord(a, b);
                self.istangent = false;
            } else {
                self.istangent = true;
            }
            // update of maxang
            if self.ray > 0.0 {
                ns.reverse();
            }
            let mut ns2 = -resul.normalized()?;
            let mut cosa = ns.dot(&ns2);
            let mut sina = self.nplan.dot(&ns.crossed(&ns2));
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
            self.distmin = std_min(self.distmin, self.pts.distance(&self.ptrst));
            return Ok(true);
        }
        self.istangent = true;
        Ok(false)
    }

    pub fn get_minimal_distance(&self) -> Result<f64> {
        Ok(self.distmin)
    }

    pub fn point_on_s(&self) -> Pnt {
        self.pts
    }

    pub fn point_on_rst(&self) -> Pnt {
        self.ptrst
    }

    pub fn pnt2d_on_s(&self) -> Pnt2d {
        self.pt2ds
    }

    pub fn pnt2d_on_rst(&self) -> Pnt2d {
        self.pt2drst
    }

    pub fn parameter_on_rst(&self) -> f64 {
        self.prmrst
    }

    pub fn is_tangency_point(&self) -> bool {
        self.istangent
    }

    pub fn tangent_on_s(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BRepBlend_SurfRstEvolRad::TangentOnS"));
        }
        Ok(self.tgs)
    }

    pub fn tangent_2d_on_s(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BRepBlend_SurfRstEvolRad::Tangent2dOnS"));
        }
        Ok(self.tg2ds)
    }

    pub fn tangent_on_rst(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BRepBlend_SurfRstEvolRad::TangentOnRst"));
        }
        Ok(self.tgrst)
    }

    pub fn tangent_2d_on_rst(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BRepBlend_SurfRstEvolRad::Tangent2dOnRst"));
        }
        Ok(self.tg2drst)
    }

    pub fn decroch(&self, sol: &Vector) -> Result<(bool, Vec3, Vec3)> {
        let mut ns = Vec3::default();
        let mut tg_s = Vec3::default();
        let r = self.surf.d1(sol[1], sol[2])?;
        let mut bid = r.p;
        let mut d1u = r.d1u;
        let mut d1v = r.d1v;
        let mut ns_in_plane = d1u.crossed(&d1v);
        ns = ns_in_plane;
        let mut norm = self.nplan.crossed(&ns).magnitude();
        let mut unsurnorm = 1.0 / norm;
        ns_in_plane = linear2(self.nplan.dot(&ns) * unsurnorm, self.nplan, -unsurnorm, ns);
        let mut center = Pnt::default();
        center.set_xyz(bid.xyz() + (ns_in_plane.xyz() * self.ray));
        if self.choix > 2 {
            ns_in_plane.reverse();
        }
        tg_s = self.nplan.crossed(&Vec3::from_points(&center, &bid));
        if self.choix % 2 == 1 {
            tg_s.reverse();
        }
        let (mut u, mut v) = self.rstref.as_ref().ok_or(NULL)?.value(sol[3])?.coord();
        let r = self.surfref.as_ref().ok_or(NULL)?.d1(u, v)?;
        bid = r.p;
        d1u = r.d1u;
        d1v = r.d1v;
        let mut n_rst = d1u.crossed(&d1v);
        norm = self.nplan.crossed(&n_rst).magnitude();
        unsurnorm = 1.0 / norm;
        let mut n_rst_in_plane = linear2(self.nplan.dot(&n_rst) * unsurnorm, self.nplan, -unsurnorm, n_rst);
        let mut centptrst = Vec3::from_points(&center, &bid);
        if centptrst.dot(&n_rst_in_plane) < 0.0 {
            n_rst_in_plane.reverse();
        }
        let mut tg_rst = self.nplan.crossed(&centptrst);
        if self.choix % 2 == 1 {
            tg_rst.reverse();
        }
        let mut nt = n_rst_in_plane.magnitude();
        nt *= tg_rst.magnitude();
        if nt.abs() < 1.0e-7 {
            // Singularity or Incoherence.
            return Ok((false, ns, tg_s));
        }
        let mut dot = n_rst_in_plane.dot(&tg_rst);
        dot /= nt;
        Ok((dot < 1.0e-10, ns, tg_s))
    }

    pub fn set_choix(&mut self, choix: i32) {
        self.choix = choix;
        match self.choix {
            1 | 2 => {
                self.sg1 = -1.0;
            }
            3 | 4 => {
                self.sg1 = 1.0;
            }
            _ => {
                self.sg1 = -1.0;
            }
        }
    }

    pub fn set_section_shape(&mut self, type_section: SectionShape) {
        self.my_s_shape = type_section;
    }

    pub fn section_circ(&mut self, param: f64, u: f64, v: f64, w: f64) -> Result<(f64, f64, Circ)> {
        let r = self.tguide.d1(param)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        let mut np = self.d1gui.normalized()?;
        self.ray = self.sg1 * self.tevol.value(param)?;
        let r = self.surf.d1(u, v)?;
        self.pts = r.p;
        let mut d1u1 = r.d1u;
        let mut d1v1 = r.d1v;
        self.ptrst = self.cons.value(w)?;
        let mut ns = d1u1.crossed(&d1v1);
        let mut norm = self.nplan.crossed(&ns).magnitude();
        ns = linear2(self.nplan.dot(&ns) / norm, self.nplan, -1.0 / norm, ns);
        let mut center = Pnt::default();
        center.set_xyz(self.pts.xyz() + (ns.xyz() * self.ray));
        let mut c = Circ::default();
        c.set_radius(self.ray.abs())?;
        if self.ray > 0.0 {
            ns.reverse();
        }
        if self.choix % 2 != 0 {
            np.reverse();
        }
        c.set_position(Ax2::new(center, Dir::from_vec(np)?, Dir::from_vec(ns)?)?);
        // ElCLib::Parameter(C,pts);
        let mut pdeb = 0.0;
        let mut pfin = elclib::circle_parameter(c.position(), &self.ptrst);
        // Test negative and almost null angles : Single Case
        if pfin > 1.5 * PI {
            np.reverse();
            c.set_position(Ax2::new(center, Dir::from_vec(np)?, Dir::from_vec(ns)?)?);
            pfin = elclib::circle_parameter(c.position(), &self.ptrst);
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

    pub fn get_minimal_weight(&self, weigths: &mut [f64]) -> Result<()> {
        get_minimal_weights(self.my_s_shape, self.my_t_conv, self.minang, self.maxang, weigths)?;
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

    pub fn section_d1(
        &mut self,
        p: &BlendPoint,
        poles: &mut [Pnt],
        d_poles: &mut [Vec3],
        poles2d: &mut [Pnt2d],
        d_poles2d: &mut [Vec2d],
        weigths: &mut [f64],
        d_weigths: &mut [f64],
    ) -> Result<bool> {
        //,np2,dnp2;
        let mut ns2: Vec3;
        let mut dn2w = Vec3::default();
        let mut tgct = Vec3::default();
        let mut a_dray: f64;
        let mut sol = Vector::new(1, 3);
        let mut valsol = Vector::new(1, 3);
        let mut secmember = Vector::new(1, 3);
        let mut gradsol = Matrix::new(1, 3, 1, 3);
        let mut prm = p.parameter();
        let low = 0;
        let upp = poles.len() - 1;
        let mut istgt: bool;
        let r = self.tguide.d2(prm)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.d2gui = r.d2;
        (self.ray, a_dray) = self.tevol.d1(prm)?;
        self.ray = self.sg1 * self.ray;
        a_dray = self.sg1 * a_dray;
        self.normtg = self.d1gui.magnitude();
        self.nplan = self.d1gui.normalized()?;
        let mut dnplan = linear2(
            1.0 / self.normtg,
            self.d2gui,
            -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
            self.nplan,
        );
        (sol[1], sol[2]) = p.parameters_on_s()?;
        self.prmrst = p.parameter_on_c()?;
        sol[3] = self.prmrst;
        self.pt2drst = self.rst.value(self.prmrst)?;
        self.values(&sol, &mut valsol, &mut gradsol)?;
        let r = self.surf.d2(sol[1], sol[2])?;
        self.pts = r.p;
        let mut d1u1 = r.d1u;
        let mut d1v1 = r.d1v;
        let mut d2u1 = r.d2u;
        let mut d2v1 = r.d2v;
        let mut d2uv1 = r.d2uv;
        let r = self.cons.d1(sol[3])?;
        self.ptrst = r.p;
        let mut d1 = r.d1;
        let mut temp = Vec3::default();
        temp.set_xyz(self.pts.xyz() - self.ptgui.xyz());
        secmember[1] = self.normtg - dnplan.dot(&temp);
        temp.set_xyz(self.ptrst.xyz() - self.ptgui.xyz());
        secmember[2] = self.normtg - dnplan.dot(&temp);
        let mut ns = d1u1.crossed(&d1v1);
        let mut ncrossns = self.nplan.crossed(&ns);
        let mut ndotns = self.nplan.dot(&ns);
        let mut norm = ncrossns.magnitude();
        if norm < 1.0e-15 {
            // Not enough, but it is not necessary to stop
            norm = 1.0;
        }
        // Derivative of n1 corresponding to w
        let mut grosterme = ncrossns.dot(&dnplan.crossed(&ns)) / norm / norm;
        let mut dnw = linear3(
            (dnplan.dot(&ns) - grosterme * ndotns) / norm,
            self.nplan,
            ndotns / norm,
            dnplan,
            grosterme / norm,
            ns,
        );
        temp = linear2(ndotns / norm, self.nplan, -1.0 / norm, ns);
        let mut resul = linear1_plus(self.ray, temp, Vec3::from_points(&self.ptrst, &self.pts));
        // secmember(3) = -2.*ray*(dnw.Dot(resul)); // jag 950105 il manquait ray
        secmember[3] =
            -2.0 * self.ray * (dnw.dot(&resul)) - 2.0 * a_dray * (temp.dot(&resul)) + 2.0 * self.ray * a_dray;
        let resol = Gauss::new(&gradsol, 1.0e-20)?;
        if resol.is_done() {
            resol.solve_in_place(&mut secmember)?;
            istgt = false;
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
        if !istgt {
            self.tgs = linear2(secmember[1], d1u1, secmember[2], d1v1);
            self.tgrst = d1 * secmember[3];
            // Derivative of n1 corresponding to u1
            temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
            grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
            let mut resulu = linear3(
                -(grosterme * ndotns - self.nplan.dot(&temp)) / norm,
                self.nplan,
                grosterme / norm,
                ns,
                -1.0 / norm,
                temp,
            );
            // Derivative of n1 corresponding to v1
            temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
            grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
            let mut resulv = linear3(
                -(grosterme * ndotns - self.nplan.dot(&temp)) / norm,
                self.nplan,
                grosterme / norm,
                ns,
                -1.0 / norm,
                temp,
            );
            dnw = linear2_plus(secmember[1], resulu, secmember[2], resulv, dnw);
            ns = linear2(ndotns / norm, self.nplan, -1.0 / norm, ns);
            dn2w = linear2_plus(self.ray, dnw, -1.0, self.tgrst, self.tgs);
            dn2w = linear1_plus(a_dray, ns, dn2w);
            norm = resul.magnitude();
            dn2w.divide(norm);
            ns2 = -resul.normalized()?;
            dn2w = linear2(ns2.dot(&dn2w), ns2, -1.0, dn2w);
            istgt = false;
        } else {
            ns = linear2(ndotns / norm, self.nplan, -1.0 / norm, ns);
            ns2 = -resul.normalized()?;
            istgt = true;
        }
        // Tops 2D
        poles2d[0].set_coord(sol[1], sol[2]);
        poles2d[poles2d.len() - 1].set_coord(self.pt2drst.x(), self.pt2drst.y());
        if !istgt {
            d_poles2d[0].set_coord(secmember[1], secmember[2]);
            let r = self.surfrst.d1(self.pt2drst.x(), self.pt2drst.y())?;
            let mut d1urst = r.d1u;
            let mut d1vrst = r.d1v;
            let (mut a, mut b) = t3d_to_2d(self.tgrst, d1urst, d1vrst)?;
            d_poles2d[poles2d.len() - 1].set_coord(a, b);
        }
        // Linear Case
        if self.my_s_shape == SectionShape::Linear {
            poles[low] = self.pts;
            poles[upp] = self.ptrst;
            weigths[low] = 1.0;
            weigths[upp] = 1.0;
            if !istgt {
                d_poles[low] = self.tgs;
                d_poles[upp] = self.tgrst;
                d_weigths[low] = 0.0;
                d_weigths[upp] = 0.0;
            }
            return Ok(!istgt);
        }
        // Case of the circle
        let mut center = Pnt::default();
        center.set_xyz(self.pts.xyz() + (ns.xyz() * self.ray));
        if !istgt {
            tgct = linear2_plus(self.ray, dnw, a_dray, ns, self.tgs);
        }
        if self.ray > 0.0 {
            ns.reverse();
            if !istgt {
                dnw.reverse();
            }
        }
        if self.choix % 2 != 0 {
            self.nplan.reverse();
            dnplan.reverse();
        }
        if !istgt {
            let mut rayprim: f64;
            if self.ray < 0.0 {
                // to avoid std::abs(dray) some lines below
                rayprim = -a_dray;
            } else {
                rayprim = a_dray;
            }
            return geom_fill_circle::get_circle_d1(
                self.my_t_conv,
                &ns,
                &ns2,
                &dnw,
                &dn2w,
                &self.nplan,
                &dnplan,
                &self.pts,
                &self.ptrst,
                &self.tgs,
                &self.tgrst,
                self.ray.abs(),
                rayprim,
                &center,
                &tgct,
                poles,
                d_poles,
                weigths,
                d_weigths,
            );
        } else {
            geom_fill_circle::get_circle(
                self.my_t_conv,
                &ns,
                &ns2,
                &self.nplan,
                &self.pts,
                &self.ptrst,
                self.ray.abs(),
                &center,
                poles,
                weigths,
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

    pub fn section_d0(
        &mut self,
        p: &BlendPoint,
        poles: &mut [Pnt],
        poles2d: &mut [Pnt2d],
        weigths: &mut [f64],
    ) -> Result<()> {
        //,d1;
        //,temp,np2;
        let mut prm = p.parameter();
        let low = 0;
        let upp = poles.len() - 1;
        let r = self.tguide.d1(prm)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.ray = self.tevol.value(prm)?;
        self.ray = self.sg1 * self.ray;
        self.nplan = self.d1gui.normalized()?;
        let (mut u1, mut v1) = p.parameters_on_s()?;
        // jlr : point on curve not on surface
        let mut w = p.parameter_on_c()?;
        let mut pt2d = self.rst.value(w)?;
        let r = self.surf.d1(u1, v1)?;
        self.pts = r.p;
        let mut d1u1 = r.d1u;
        let mut d1v1 = r.d1v;
        self.ptrst = self.cons.value(w)?;
        self.distmin = std_min(self.distmin, self.pts.distance(&self.ptrst));
        poles2d[0].set_coord(u1, v1);
        poles2d[poles2d.len() - 1].set_coord(pt2d.x(), pt2d.y());
        // Linear case
        if self.my_s_shape == SectionShape::Linear {
            poles[low] = self.pts;
            poles[upp] = self.ptrst;
            weigths[low] = 1.0;
            weigths[upp] = 1.0;
            return Ok(());
        }
        let mut ns = d1u1.crossed(&d1v1);
        let mut norm = self.nplan.crossed(&ns).magnitude();
        ns = linear2(self.nplan.dot(&ns) / norm, self.nplan, -1.0 / norm, ns);
        let mut center = Pnt::default();
        center.set_xyz(self.pts.xyz() + (ns.xyz() * self.ray));
        let mut ns2 = Vec3::from_points(&center, &self.ptrst).normalized()?;
        if self.ray > 0.0 {
            ns.reverse();
        }
        if self.choix % 2 != 0 {
            self.nplan.reverse();
        }
        geom_fill_circle::get_circle(
            self.my_t_conv,
            &ns,
            &ns2,
            &self.nplan,
            &self.pts,
            &self.ptrst,
            self.ray.abs(),
            &center,
            poles,
            weigths,
        )?;
        Ok(())
    }

    pub fn resolution(&self, ic2d: i32, tol: f64) -> Result<(f64, f64)> {
        let mut tol_u: f64;
        let mut tol_v: f64;
        if ic2d == 1 {
            tol_u = self.surf.u_resolution(tol)?;
            tol_v = self.surf.v_resolution(tol)?;
        } else {
            tol_u = self.surfrst.u_resolution(tol)?;
            tol_v = self.surfrst.v_resolution(tol)?;
        }
        Ok((tol_u, tol_v))
    }
}

occt_blend::blend_function_set!(SurfRstEvolRad);
occt_blend::blend_app_function!(SurfRstEvolRad);
occt_blend::blend_surf_rst_function!(SurfRstEvolRad);
