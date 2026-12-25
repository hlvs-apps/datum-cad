// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! AdvApp2Var: approximation of a function of two variables by a B-spline surface, patch by patch, through Jacobi
//! polynomials and with constraints on the borders of the patches.
//!
//! Port of TKGeomBase/AdvApp2Var. The part that OCCT translated from Fortran (AdvApp2Var_MathBase,
//! AdvApp2Var_ApproxF2var) works on flat arrays in Fortran's layout; each function gives the layout of its arrays.
//! AdvApp2Var_SysBase hands out memory: `Vec` does that here.
//!
//! Left out because no caller reaches it: an odd number of roots (AdvApp2Var_Context only asks for even ones) and the
//! constraint order -1 (AdvApp2Var_ApproxAFunc2Var maps C0, C1, C2 to 0, 1, 2).

mod approx_a_func2var;
mod approx_f2var;
mod context;
mod framework;
mod math_base;
mod network;

pub use approx_a_func2var::{ApproxAFunc2Var, FavorIso, Tolerances};
pub use context::Context;
pub use framework::{Framework, Iso, IsoType, Node};
pub use network::{Criterion, CriterionRepartition, CriterionType, Network, Patch};

use crate::error::Result;

/// One call of [`EvaluatorFunc2Var::evaluate`]: points on a line of constant u or v.
#[derive(Clone, Copy, Debug)]
pub struct EvalRequest<'a> {
    pub dimension: usize,
    pub u_start_end: [f64; 2],
    pub v_start_end: [f64; 2],
    /// 1: u is constant, 2: v is constant.
    pub favor_iso: i32,
    pub const_param: f64,
    /// The values of the other parameter.
    pub parameters: &'a [f64],
    pub u_order: usize,
    pub v_order: usize,
}

/// AdvApp2Var_EvaluatorFunc2Var: the function to approximate.
pub trait EvaluatorFunc2Var {
    /// Writes `dimension` numbers per parameter and returns OCCT's error code, 0 when all is well. An `Err` is an
    /// exception that leaves the evaluation.
    fn evaluate(&self, request: &EvalRequest, result: &mut [f64]) -> Result<i32>;
}
