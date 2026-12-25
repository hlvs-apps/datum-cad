// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `gp_Vec::SetLinearForm` and `gp_Vec2d::SetLinearForm` as functions that return the vector, and `std::min` and
//! `std::max`.

use occt_gp::{Dir, Dir2d, Vec2d, Vec3, XY, XYZ};

/// How many periods a parameter may lie away from the place where it is wanted.
pub const MAX_TURNS: usize = 1_000_000;

/// `Normalized` and `Normalize` of `gp_Vec` and `gp_XYZ` as a release build of OCCT has them, without the check for a zero
/// length: such a vector becomes one of NaN, and the solver goes on to another section.
pub trait Unit: Copy {
    fn unit(&self) -> Self;
    fn make_unit(&mut self) {
        *self = self.unit();
    }
}

impl Unit for XYZ {
    #[inline]
    fn unit(&self) -> XYZ {
        self.divided(self.modulus())
    }
}

impl Unit for Vec3 {
    #[inline]
    fn unit(&self) -> Vec3 {
        Vec3::from_xyz(self.xyz().unit())
    }
}

/// `gp_Dir(V)` as OCCT's release build has it inside its libraries: a vector without length gives coordinates that are
/// not numbers, and every comparison with the direction is false. For directions that are only compared; one that
/// becomes an axis has to be a direction.
#[inline]
pub fn dir_unchecked(v: Vec3) -> Dir {
    Dir::from_vec(v).unwrap_or_else(|_| Dir::from_xyz_unchecked(v.xyz().unit()))
}

/// `gp_Dir2d(X, Y)` in the same way.
#[inline]
pub fn dir2d_unchecked(x: f64, y: f64) -> Dir2d {
    Dir2d::new(x, y).unwrap_or_else(|_| Dir2d::from_xy_unchecked(XY::new(x, y).divided((x * x + y * y).sqrt())))
}

/// `a1 * v1 + v2`
#[inline]
pub fn linear1_plus(a1: f64, v1: Vec3, v2: Vec3) -> Vec3 {
    let mut r = Vec3::default();
    r.set_linear_form_a1_v2(a1, &v1, &v2);
    r
}

/// `a1 * v1 + a2 * v2`
#[inline]
pub fn linear2(a1: f64, v1: Vec3, a2: f64, v2: Vec3) -> Vec3 {
    let mut r = Vec3::default();
    r.set_linear_form_a2(a1, &v1, a2, &v2);
    r
}

/// `a1 * v1 + a2 * v2 + v3`
#[inline]
pub fn linear2_plus(a1: f64, v1: Vec3, a2: f64, v2: Vec3, v3: Vec3) -> Vec3 {
    let mut r = Vec3::default();
    r.set_linear_form_a2_v3(a1, &v1, a2, &v2, &v3);
    r
}

/// `a1 * v1 + a2 * v2 + a3 * v3`
#[inline]
pub fn linear3(a1: f64, v1: Vec3, a2: f64, v2: Vec3, a3: f64, v3: Vec3) -> Vec3 {
    let mut r = Vec3::default();
    r.set_linear_form_a3(a1, &v1, a2, &v2, a3, &v3);
    r
}

/// `a1 * v1 + a2 * v2 + a3 * v3 + v4`
#[inline]
pub fn linear3_plus(a1: f64, v1: Vec3, a2: f64, v2: Vec3, a3: f64, v3: Vec3, v4: Vec3) -> Vec3 {
    let mut r = Vec3::default();
    r.set_linear_form_a3_v4(a1, &v1, a2, &v2, a3, &v3, &v4);
    r
}

/// `a1 * v1 + a2 * v2` in the plane.
#[inline]
pub fn linear2_2d(a1: f64, v1: Vec2d, a2: f64, v2: Vec2d) -> Vec2d {
    Vec2d::new(a1 * v1.x() + a2 * v2.x(), a1 * v1.y() + a2 * v2.y())
}

/// `a1 * v1 + a2 * v2` for coordinates.
#[inline]
pub fn linear2_xyz(a1: f64, v1: XYZ, a2: f64, v2: XYZ) -> XYZ {
    let mut r = XYZ::default();
    r.set_linear_form_a2(a1, v1, a2, v2);
    r
}

/// `a1 * v1 + v2` for coordinates.
#[inline]
pub fn linear1_plus_xyz(a1: f64, v1: XYZ, v2: XYZ) -> XYZ {
    let mut r = XYZ::default();
    r.set_linear_form_a1_xyz2(a1, v1, v2);
    r
}

/// `std::min`: the first argument when they are equal or cannot be compared.
#[inline]
pub fn std_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// `std::max`: the first argument when they are equal or cannot be compared.
#[inline]
pub fn std_max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// Copies values into the array of the caller, which may be longer.
#[inline]
pub fn copy_into(t: &mut [f64], v: &[f64]) {
    for (d, s) in t.iter_mut().zip(v) {
        *d = *s;
    }
}
