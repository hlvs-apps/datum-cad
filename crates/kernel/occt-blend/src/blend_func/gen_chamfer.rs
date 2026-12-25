// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_GenChamfer`. What the chamfers between two surfaces have in common: a straight section between two points.

use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_geom::Shape as GeomAbsShape;
use occt_gp::{elclib, precision, Dir, Lin, Pnt, Pnt2d, Vec2d, Vec3};
use occt_math::{Matrix, Vector};

use crate::blend::{raised, BlendFunction, BlendPoint};
use crate::blend_func::next_shape;
use crate::error::Result;
use crate::linear::copy_into;

/// What the chamfers between two surfaces have in common: a straight section between two points.
pub struct BlendFuncGenChamfer {
    pub(crate) surf1: SurfaceAdaptor,
    pub(crate) surf2: SurfaceAdaptor,
    pub(crate) curv: CurveAdaptor,
    pub(crate) choix: i32,
    pub(crate) tol: f64,
    pub(crate) distmin: f64,
}

impl BlendFuncGenChamfer {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, cg: CurveAdaptor) -> Self {
        Self {
            surf1: s1.clone(),
            surf2: s2.clone(),
            curv: cg.clone(),
            choix: 0,
            tol: 0.0,
            distmin: f64::MAX,
        }
    }

    pub fn nb_equations(&self) -> i32 {
        4
    }

    pub fn set_bounds(&mut self, _a0: f64, _a1: f64) -> Result<()> {
        Ok(())
    }

    pub fn get_tolerance(&self, tolerance: &mut Vector, tol: f64) -> Result<()> {
        tolerance[1] = self.surf1.u_resolution(tol)?;
        tolerance[2] = self.surf1.v_resolution(tol)?;
        tolerance[3] = self.surf2.u_resolution(tol)?;
        tolerance[4] = self.surf2.v_resolution(tol)?;
        Ok(())
    }

    pub fn get_bounds(&self, inf_bound: &mut Vector, sup_bound: &mut Vector) -> Result<()> {
        inf_bound[1] = self.surf1.first_u_parameter();
        inf_bound[2] = self.surf1.first_v_parameter();
        inf_bound[3] = self.surf2.first_u_parameter();
        inf_bound[4] = self.surf2.first_v_parameter();
        sup_bound[1] = self.surf1.last_u_parameter();
        sup_bound[2] = self.surf1.last_v_parameter();
        sup_bound[3] = self.surf2.last_u_parameter();
        sup_bound[4] = self.surf2.last_v_parameter();
        for i in 1..=4 {
            if !precision::is_infinite(inf_bound[i]) && !precision::is_infinite(sup_bound[i]) {
                let range = sup_bound[i] - inf_bound[i];
                inf_bound[i] -= range;
                sup_bound[i] += range;
            }
        }
        Ok(())
    }

    pub fn get_minimal_distance(&self) -> Result<f64> {
        Ok(self.distmin)
    }

    pub fn section_lin(&mut self, _a0: f64, u1: f64, v1: f64, u2: f64, v2: f64) -> Result<(f64, f64, Lin)> {
        let pts1 = self.surf1.value(u1, v1)?;
        let pts2 = self.surf2.value(u2, v2)?;
        let dir = Dir::from_vec(Vec3::from_points(&pts1, &pts2))?;
        let mut c = Lin::default();
        c.set_location(pts1);
        c.set_direction(dir);
        let pdeb = 0.0;
        let pfin = elclib::line_parameter(c.position(), &pts2);
        Ok((pdeb, pfin, c))
    }

    pub fn is_rational(&self) -> bool {
        false
    }

    pub fn get_minimal_weight(&self, weights: &mut [f64]) -> Result<()> {
        weights.fill(1.0);
        Ok(())
    }

    pub fn nb_intervals(&self, s: GeomAbsShape) -> Result<i32> {
        Ok(self.curv.nb_intervals(next_shape(s))?)
    }

    pub fn intervals(&self, t: &mut [f64], s: GeomAbsShape) -> Result<()> {
        copy_into(t, &self.curv.intervals(next_shape(s))?);
        Ok(())
    }

    pub fn get_shape(&mut self) -> Result<(i32, i32, i32, i32)> {
        let nb_poles = 2;
        let nb_poles2d = 2;
        let nb_knots = 2;
        let degree = 1;
        Ok((nb_poles, nb_knots, degree, nb_poles2d))
    }

    pub fn get_tolerance_uv(
        &self,
        bound_tol: f64,
        _a1: f64,
        _a2: f64,
        tol3d: &mut Vector,
        _a4: &mut Vector,
    ) -> Result<()> {
        tol3d.init(bound_tol);
        Ok(())
    }

    pub fn knots(&mut self, t_knots: &mut [f64]) -> Result<()> {
        t_knots[0] = 0.0;
        t_knots[1] = 1.0;
        Ok(())
    }

    pub fn mults(&mut self, t_mults: &mut [i32]) -> Result<()> {
        t_mults[0] = 2;
        t_mults[1] = 2;
        Ok(())
    }

    pub fn section_d2(
        &mut self,
        _a0: &BlendPoint,
        _a1: &mut [Pnt],
        _a2: &mut [Vec3],
        _a3: &mut [Vec3],
        _a4: &mut [Pnt2d],
        _a5: &mut [Vec2d],
        _a6: &mut [Vec2d],
        _a7: &mut [f64],
        _a8: &mut [f64],
        _a9: &mut [f64],
    ) -> Result<bool> {
        Ok(false)
    }

    pub fn resolution(&self, ic2d: i32, tol: f64) -> Result<(f64, f64)> {
        let tol_u: f64;
        let tol_v: f64;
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

/// `BlendFunc_GenChamfer::Section` with first derivatives, for the class `f` derived from it.
#[allow(clippy::too_many_arguments)]
pub(crate) fn section_d1<F: BlendFunction>(
    f: &mut F,
    tol: f64,
    p: &BlendPoint,
    poles: &mut [Pnt],
    d_poles: &mut [Vec3],
    poles2d: &mut [Pnt2d],
    d_poles2d: &mut [Vec2d],
    weights: &mut [f64],
    d_weights: &mut [f64],
) -> Result<bool> {
    let mut sol = Vector::new(1, 4);
    let mut valsol = Vector::new(1, 4);
    let mut gradsol = Matrix::new(1, 4, 1, 4);
    let (low, upp) = (0, poles.len() - 1);
    let upp2d = poles2d.len() - 1;
    (sol[1], sol[2]) = p.parameters_on_s1()?;
    (sol[3], sol[4]) = p.parameters_on_s2()?;
    f.set_param(p.parameter())?;
    f.values(&sol, &mut valsol, &mut gradsol);
    raised(f)?;
    f.is_solution(&sol, tol)?;
    let istgt = f.is_tangency_point();
    poles2d[0].set_coord(sol[1], sol[2]);
    poles2d[upp2d].set_coord(sol[3], sol[4]);
    if !istgt {
        d_poles2d[0] = f.tangent_2d_on_s1()?;
        d_poles2d[upp2d] = f.tangent_2d_on_s2()?;
    }
    poles[low] = f.point_on_s1();
    poles[upp] = f.point_on_s2();
    weights[low] = 1.0;
    weights[upp] = 1.0;
    if !istgt {
        d_poles[low] = f.tangent_on_s1()?;
        d_poles[upp] = f.tangent_on_s2()?;
        d_weights[low] = 0.0;
        d_weights[upp] = 0.0;
    }
    Ok(!istgt)
}

/// `BlendFunc_GenChamfer::Section` without derivatives, for the class `f` derived from it.
pub(crate) fn section_d0<F: BlendFunction>(
    f: &mut F,
    p: &BlendPoint,
    poles: &mut [Pnt],
    poles2d: &mut [Pnt2d],
    weights: &mut [f64],
) -> Result<()> {
    let (low, upp) = (0, poles.len() - 1);
    let mut x = Vector::new(1, 4);
    let mut fx = Vector::new(1, 4);
    (x[1], x[2]) = p.parameters_on_s1()?;
    (x[3], x[4]) = p.parameters_on_s2()?;
    poles2d[0].set_coord(x[1], x[2]);
    poles2d[poles2d.len() - 1].set_coord(x[3], x[4]);
    f.set_param(p.parameter())?;
    f.value(&x, &mut fx);
    raised(f)?;
    poles[low] = f.point_on_s1();
    poles[upp] = f.point_on_s2();
    weights[low] = 1.0;
    weights[upp] = 1.0;
    Ok(())
}

/// The methods that a class derived from `BlendFunc_GenChamfer` inherits. `$b` is the path to the common part.
macro_rules! gen_chamfer_methods {
    ($t:ty, $($b:ident).+) => {
        #[allow(clippy::too_many_arguments)]
        impl $t {
            /// `Blend_Function::NbVariables`.
            pub fn nb_variables(&self) -> i32 {
                4
            }
            pub fn nb_equations(&self) -> i32 {
                self.$($b).+.nb_equations()
            }
            pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
                let val = self.value(x, f)?;
                Ok(val && self.derivatives(x, d)?)
            }
            /// `Blend_Function::Pnt1`.
            pub fn pnt1(&self) -> occt_gp::Pnt {
                self.point_on_s1()
            }
            /// `Blend_Function::Pnt2`.
            pub fn pnt2(&self) -> occt_gp::Pnt {
                self.point_on_s2()
            }
            pub fn twist_on_s1(&self) -> Result<bool> {
                Ok(false)
            }
            pub fn twist_on_s2(&self) -> Result<bool> {
                Ok(false)
            }
            pub fn set_bounds(&mut self, first: f64, last: f64) -> Result<()> {
                self.$($b).+.set_bounds(first, last)
            }
            pub fn get_tolerance(&self, tolerance: &mut Vector, tol: f64) -> Result<()> {
                self.$($b).+.get_tolerance(tolerance, tol)
            }
            pub fn get_bounds(&self, inf_bound: &mut Vector, sup_bound: &mut Vector) -> Result<()> {
                self.$($b).+.get_bounds(inf_bound, sup_bound)
            }
            pub fn get_minimal_distance(&self) -> Result<f64> {
                self.$($b).+.get_minimal_distance()
            }
            pub fn is_rational(&self) -> bool {
                self.$($b).+.is_rational()
            }
            pub fn get_minimal_weight(&self, weights: &mut [f64]) -> Result<()> {
                self.$($b).+.get_minimal_weight(weights)
            }
            pub fn nb_intervals(&self, s: occt_geom::Shape) -> Result<i32> {
                self.$($b).+.nb_intervals(s)
            }
            pub fn intervals(&self, t: &mut [f64], s: occt_geom::Shape) -> Result<()> {
                self.$($b).+.intervals(t, s)
            }
            pub fn get_shape(&mut self) -> Result<(i32, i32, i32, i32)> {
                self.$($b).+.get_shape()
            }
            pub fn get_tolerance_uv(
                &self,
                bound_tol: f64,
                surf_tol: f64,
                angle_tol: f64,
                tol_3d: &mut Vector,
                tol_1d: &mut Vector,
            ) -> Result<()> {
                self.$($b).+.get_tolerance_uv(bound_tol, surf_tol, angle_tol, tol_3d, tol_1d)
            }
            pub fn knots(&mut self, t_knots: &mut [f64]) -> Result<()> {
                self.$($b).+.knots(t_knots)
            }
            pub fn mults(&mut self, t_mults: &mut [i32]) -> Result<()> {
                self.$($b).+.mults(t_mults)
            }
            /// `Section` as a line: `(Pdeb, Pfin, C)`.
            pub fn section_lin(
                &mut self,
                param: f64,
                u1: f64,
                v1: f64,
                u2: f64,
                v2: f64,
            ) -> Result<(f64, f64, occt_gp::Lin)> {
                self.$($b).+.section_lin(param, u1, v1, u2, v2)
            }
            pub fn section_d2(
                &mut self,
                _p: &$crate::blend::BlendPoint,
                _poles: &mut [occt_gp::Pnt],
                _d_poles: &mut [occt_gp::Vec3],
                _d2_poles: &mut [occt_gp::Vec3],
                _poles_2d: &mut [occt_gp::Pnt2d],
                _d_poles_2d: &mut [occt_gp::Vec2d],
                _d2_poles_2d: &mut [occt_gp::Vec2d],
                _weights: &mut [f64],
                _d_weights: &mut [f64],
                _d2_weights: &mut [f64],
            ) -> Result<bool> {
                Ok(false)
            }
            pub fn section_d1(
                &mut self,
                p: &$crate::blend::BlendPoint,
                poles: &mut [occt_gp::Pnt],
                d_poles: &mut [occt_gp::Vec3],
                poles_2d: &mut [occt_gp::Pnt2d],
                d_poles_2d: &mut [occt_gp::Vec2d],
                weights: &mut [f64],
                d_weights: &mut [f64],
            ) -> Result<bool> {
                let tol = self.$($b).+.tol;
                $crate::blend_func::gen_chamfer::section_d1(
                    self, tol, p, poles, d_poles, poles_2d, d_poles_2d, weights, d_weights,
                )
            }
            pub fn section_d0(
                &mut self,
                p: &$crate::blend::BlendPoint,
                poles: &mut [occt_gp::Pnt],
                poles_2d: &mut [occt_gp::Pnt2d],
                weights: &mut [f64],
            ) -> Result<()> {
                $crate::blend_func::gen_chamfer::section_d0(self, p, poles, poles_2d, weights)
            }
            pub fn resolution(&self, ic2d: i32, tol: f64) -> Result<(f64, f64)> {
                self.$($b).+.resolution(ic2d, tol)
            }
        }
    };
}
pub(crate) use gen_chamfer_methods;
