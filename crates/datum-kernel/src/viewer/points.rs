//! Exact distances between sub-shapes, and exact points of them.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use super::{ClosestRaw, OcctCtx, PointRaw, PointRuleRaw, SubShapeRaw};
use crate::error::{not_yet, Result};

/// The nearest points of `a` and `b`, and how far they are apart (mm).
pub fn closest_points(ctx: &OcctCtx, a: &SubShapeRaw, b: &SubShapeRaw) -> Result<ClosestRaw> {
    not_yet("closest_points")
}

/// The point of `on` that `rule` means, the nearest one to `near` where there are several.
pub fn point_on(
    ctx: &OcctCtx,
    on: &SubShapeRaw,
    rule: &PointRuleRaw,
    near: &[f64; 3],
) -> Result<PointRaw> {
    not_yet("point_on")
}
