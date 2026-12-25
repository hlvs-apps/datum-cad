// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The blend functions are written like the C++ classes, as methods of a type. These macros make the traits of
//! `blend` out of them, so that each trait method calls the method of the same name.

/// `math_FunctionSetWithDerivatives` for a type whose `value`, `derivatives` and `values` return `Result<bool>` and
/// which has a field `error`.
#[macro_export]
macro_rules! blend_function_set {
    ($t:ty) => {
        impl $crate::blend::HoldsError for $t {
            fn take_error(&mut self) -> Option<$crate::Error> {
                self.error.take()
            }
        }
        impl $t {
            fn kept(&mut self, r: $crate::Result<bool>) -> bool {
                match r {
                    Ok(b) => b,
                    Err(e) => {
                        self.error.get_or_insert(e);
                        false
                    }
                }
            }
        }
        const _: () = {
            use occt_math::{Matrix, Vector};
            use $crate::Result;
            fn nb_variables(this: &$t) -> i32 {
                <$t>::nb_variables(this)
            }
            fn nb_equations(this: &$t) -> i32 {
                <$t>::nb_equations(this)
            }
            fn value(this: &mut $t, x: &Vector, f: &mut Vector) -> Result<bool> {
                <$t>::value(this, x, f)
            }
            fn derivatives(this: &mut $t, x: &Vector, d: &mut Matrix) -> Result<bool> {
                <$t>::derivatives(this, x, d)
            }
            fn values(this: &mut $t, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
                <$t>::values(this, x, f, d)
            }
            impl occt_math::FunctionSet for $t {
                fn nb_variables(&self) -> i32 {
                    nb_variables(self)
                }
                fn nb_equations(&self) -> i32 {
                    nb_equations(self)
                }
                fn value(&mut self, x: &Vector, f: &mut Vector) -> bool {
                    let r = value(self, x, f);
                    self.kept(r)
                }
            }
            impl occt_math::FunctionSetWithDerivatives for $t {
                fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> bool {
                    let r = derivatives(self, x, d);
                    self.kept(r)
                }
                fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> bool {
                    let r = values(self, x, f, d);
                    self.kept(r)
                }
            }
        };
    };
}

/// Trait methods that call the method of the same name.
#[macro_export]
macro_rules! blend_delegate {
    ($t:ty, $($trait_name:ident)::+ { $(fn $name:ident(&$($m:ident)? ; $($a:ident: $ty:ty),*) -> $r:ty;)* }) => {
        // The functions outside of the `impl` see the methods of the type only. Inside it the name of a method that the
        // type does not have would mean the trait method itself, which would then call itself for ever.
        const _: () = {
            $(
                #[allow(clippy::too_many_arguments)]
                fn $name(this: &$($m)? $t $(, $a: $ty)*) -> $r {
                    <$t>::$name(this $(, $a)*)
                }
            )*
            impl $($trait_name)::+ for $t {
                $(
                    #[allow(clippy::too_many_arguments)]
                    fn $name(&$($m)? self $(, $a: $ty)*) -> $r {
                        $name(self $(, $a)*)
                    }
                )*
            }
        };
    };
}

/// `Blend_AppFunction`.
#[macro_export]
macro_rules! blend_app_function {
    ($t:ty) => {
        $crate::blend_delegate!($t, $crate::blend::BlendAppFunction {
            fn set_param(&mut; param: f64) -> $crate::Result<()>;
            fn set_bounds(&mut; first: f64, last: f64) -> $crate::Result<()>;
            fn get_tolerance(&; tolerance: &mut occt_math::Vector, tol: f64) -> $crate::Result<()>;
            fn get_bounds(&; inf_bound: &mut occt_math::Vector, sup_bound: &mut occt_math::Vector) -> $crate::Result<()>;
            fn is_solution(&mut; sol: &occt_math::Vector, tol: f64) -> $crate::Result<bool>;
            fn get_minimal_distance(&;) -> $crate::Result<f64>;
            fn pnt1(&;) -> occt_gp::Pnt;
            fn pnt2(&;) -> occt_gp::Pnt;
            fn is_rational(&;) -> bool;
            fn get_section_size(&;) -> $crate::Result<f64>;
            fn get_minimal_weight(&; weights: &mut [f64]) -> $crate::Result<()>;
            fn nb_intervals(&; s: occt_geom::Shape) -> $crate::Result<i32>;
            fn intervals(&; t: &mut [f64], s: occt_geom::Shape) -> $crate::Result<()>;
            fn get_shape(&mut;) -> $crate::Result<(i32, i32, i32, i32)>;
            fn get_tolerance_uv(&; bound_tol: f64, surf_tol: f64, angle_tol: f64, tol_3d: &mut occt_math::Vector,
                tol_1d: &mut occt_math::Vector) -> $crate::Result<()>;
            fn knots(&mut; t_knots: &mut [f64]) -> $crate::Result<()>;
            fn mults(&mut; t_mults: &mut [i32]) -> $crate::Result<()>;
            fn section_d2(&mut; p: &$crate::blend::BlendPoint, poles: &mut [occt_gp::Pnt], d_poles: &mut [occt_gp::Vec3],
                d2_poles: &mut [occt_gp::Vec3], poles_2d: &mut [occt_gp::Pnt2d], d_poles_2d: &mut [occt_gp::Vec2d],
                d2_poles_2d: &mut [occt_gp::Vec2d], weights: &mut [f64], d_weights: &mut [f64], d2_weights: &mut [f64])
                -> $crate::Result<bool>;
            fn section_d1(&mut; p: &$crate::blend::BlendPoint, poles: &mut [occt_gp::Pnt], d_poles: &mut [occt_gp::Vec3],
                poles_2d: &mut [occt_gp::Pnt2d], d_poles_2d: &mut [occt_gp::Vec2d], weights: &mut [f64],
                d_weights: &mut [f64]) -> $crate::Result<bool>;
            fn section_d0(&mut; p: &$crate::blend::BlendPoint, poles: &mut [occt_gp::Pnt], poles_2d: &mut [occt_gp::Pnt2d],
                weights: &mut [f64]) -> $crate::Result<()>;
            fn resolution(&; ic2d: i32, tol: f64) -> $crate::Result<(f64, f64)>;
        });
    };
}

/// `Blend_Function`, without the two `Twist` methods that have a default.
#[macro_export]
macro_rules! blend_function {
    ($t:ty) => {
        $crate::blend_delegate!($t, $crate::blend::BlendFunction {
            fn point_on_s1(&;) -> occt_gp::Pnt;
            fn point_on_s2(&;) -> occt_gp::Pnt;
            fn is_tangency_point(&;) -> bool;
            fn tangent_on_s1(&;) -> $crate::Result<occt_gp::Vec3>;
            fn tangent_2d_on_s1(&;) -> $crate::Result<occt_gp::Vec2d>;
            fn tangent_on_s2(&;) -> $crate::Result<occt_gp::Vec3>;
            fn tangent_2d_on_s2(&;) -> $crate::Result<occt_gp::Vec2d>;
            fn tangent(&; u1: f64, v1: f64, u2: f64, v2: f64)
                -> $crate::Result<(occt_gp::Vec3, occt_gp::Vec3, occt_gp::Vec3, occt_gp::Vec3)>;
            fn twist_on_s1(&;) -> $crate::Result<bool>;
            fn twist_on_s2(&;) -> $crate::Result<bool>;
        });
    };
}

/// `Blend_CSFunction`.
#[macro_export]
macro_rules! blend_cs_function {
    ($t:ty) => {
        $crate::blend_delegate!($t, $crate::blend::BlendCSFunction {
            fn point_on_s(&;) -> occt_gp::Pnt;
            fn point_on_c(&;) -> occt_gp::Pnt;
            fn pnt2d(&;) -> occt_gp::Pnt2d;
            fn parameter_on_c(&;) -> f64;
            fn is_tangency_point(&;) -> bool;
            fn tangent_on_s(&;) -> $crate::Result<occt_gp::Vec3>;
            fn tangent_2d(&;) -> $crate::Result<occt_gp::Vec2d>;
            fn tangent_on_c(&;) -> $crate::Result<occt_gp::Vec3>;
            fn tangent(&; u: f64, v: f64) -> $crate::Result<(occt_gp::Vec3, occt_gp::Vec3)>;
        });
    };
}

/// `Blend_RstRstFunction`.
#[macro_export]
macro_rules! blend_rst_rst_function {
    ($t:ty) => {
        $crate::blend_delegate!($t, $crate::blend::BlendRstRstFunction {
            fn point_on_rst1(&;) -> occt_gp::Pnt;
            fn point_on_rst2(&;) -> occt_gp::Pnt;
            fn pnt2d_on_rst1(&;) -> occt_gp::Pnt2d;
            fn pnt2d_on_rst2(&;) -> occt_gp::Pnt2d;
            fn parameter_on_rst1(&;) -> f64;
            fn parameter_on_rst2(&;) -> f64;
            fn is_tangency_point(&;) -> bool;
            fn tangent_on_rst1(&;) -> $crate::Result<occt_gp::Vec3>;
            fn tangent_2d_on_rst1(&;) -> $crate::Result<occt_gp::Vec2d>;
            fn tangent_on_rst2(&;) -> $crate::Result<occt_gp::Vec3>;
            fn tangent_2d_on_rst2(&;) -> $crate::Result<occt_gp::Vec2d>;
            fn decroch(&; sol: &occt_math::Vector) -> $crate::Result<($crate::blend::BlendDecrochStatus,
                occt_gp::Vec3, occt_gp::Vec3, occt_gp::Vec3, occt_gp::Vec3)>;
        });
    };
}

/// `Blend_SurfRstFunction`.
#[macro_export]
macro_rules! blend_surf_rst_function {
    ($t:ty) => {
        $crate::blend_delegate!($t, $crate::blend::BlendSurfRstFunction {
            fn point_on_s(&;) -> occt_gp::Pnt;
            fn point_on_rst(&;) -> occt_gp::Pnt;
            fn pnt2d_on_s(&;) -> occt_gp::Pnt2d;
            fn pnt2d_on_rst(&;) -> occt_gp::Pnt2d;
            fn parameter_on_rst(&;) -> f64;
            fn is_tangency_point(&;) -> bool;
            fn tangent_on_s(&;) -> $crate::Result<occt_gp::Vec3>;
            fn tangent_2d_on_s(&;) -> $crate::Result<occt_gp::Vec2d>;
            fn tangent_on_rst(&;) -> $crate::Result<occt_gp::Vec3>;
            fn tangent_2d_on_rst(&;) -> $crate::Result<occt_gp::Vec2d>;
            fn decroch(&; sol: &occt_math::Vector) -> $crate::Result<(bool, occt_gp::Vec3, occt_gp::Vec3)>;
        });
    };
}

/// The inverse functions. The first argument names the trait: `BlendFuncInv`, `BlendSurfCurvFuncInv`,
/// `BlendSurfPointFuncInv` or `BlendCurvPointFuncInv`.
#[macro_export]
macro_rules! blend_func_inv {
    (BlendFuncInv, $t:ty) => {
        $crate::blend_func_inv!(@ BlendFuncInv, $t, fn set_curve(&mut; on_first: bool, c: &occt_brepadaptor::Curve2dAdaptor) -> $crate::Result<()>;);
    };
    (BlendSurfCurvFuncInv, $t:ty) => {
        $crate::blend_func_inv!(@ BlendSurfCurvFuncInv, $t, fn set_curve(&mut; c: &occt_brepadaptor::Curve2dAdaptor) -> $crate::Result<()>;);
    };
    ($tr:ident, $t:ty) => {
        $crate::blend_func_inv!(@ $tr, $t, fn set_point(&mut; p: occt_gp::Pnt) -> $crate::Result<()>;);
    };
    (@ $tr:ident, $t:ty, $($set:tt)*) => {
        $crate::blend_delegate!($t, $crate::blend::$tr {
            $($set)*
            fn get_tolerance(&; tolerance: &mut occt_math::Vector, tol: f64) -> $crate::Result<()>;
            fn get_bounds(&; inf_bound: &mut occt_math::Vector, sup_bound: &mut occt_math::Vector) -> $crate::Result<()>;
            fn is_solution(&mut; sol: &occt_math::Vector, tol: f64) -> $crate::Result<bool>;
        });
    };
}
