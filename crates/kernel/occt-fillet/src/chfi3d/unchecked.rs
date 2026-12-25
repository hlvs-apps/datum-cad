// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Functions of `gp` as the release build of OCCT has them, without the tests of their arguments: a null vector gives
//! numbers that are not a number (NaN), and every comparison with one of them is false.

use occt_gp::{Dir, Dir2d, Vec2d, Vec3};

/// `gp_Vec::Normalize()`.
pub(crate) fn normalize(v: &mut Vec3) {
    v.divide(v.magnitude());
}

/// `gp_Vec::Angle(Other)`.
pub(crate) fn angle(v: &Vec3, other: &Vec3) -> f64 {
    v.angle(other).unwrap_or(f64::NAN)
}

/// `gp_Dir(gp_Vec)`.
pub(crate) fn dir(v: &Vec3) -> Dir {
    Dir::from_vec(*v).unwrap_or_else(|_| Dir::from_xyz_unchecked(v.xyz().divided(v.magnitude())))
}

/// `gp_Dir2d(gp_Vec2d)`.
pub(crate) fn dir2d(v: &Vec2d) -> Dir2d {
    Dir2d::from_vec(v).unwrap_or_else(|_| Dir2d::from_xy_unchecked(v.xy().divided(v.magnitude())))
}
