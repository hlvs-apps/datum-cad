//! PARAMETRIC tracking (parametric export, Phase 1): which expression over the part
//! function's parameters every number of an evaluation is.
//!
//! This module holds the expression graph ([`expr`]); the evaluator's shadow that
//! builds it follows.

pub mod expr;

pub use expr::{ExprArena, ExprError, ExprEval, ExprId, ExprNode, Func, Node, DISPLAY_LIMIT};
