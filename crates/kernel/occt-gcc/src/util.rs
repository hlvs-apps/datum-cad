// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the translated classes share: NCollection_Array1 from 1 on, and gp's constructors as OCCT's library runs
//! them. The library is built without the `Raise_if` checks, so a null vector gives NaN and a negative radius stays.

use crate::error::{Error, Result};
use occt_gp::precision::REAL_SMALL;
use occt_gp::{Ax22d, Ax2d, Circ2d, Dir2d, Elips2d, Hypr2d, Parab2d, Vec2d, XY};

/// gp::Resolution()
pub(crate) const RESOLUTION: f64 = REAL_SMALL;

/// The most entries an [`Arr1`] grows to.
const MOST: usize = 64;

/// NCollection_Array1<T>(1, n). OCCT leaves the entries unwritten and does not check the index; here they start at
/// their default. OCCT writes past the end when there are more solutions than it made room for; here the array grows. A
/// read outside is an error.
#[derive(Clone, Debug)]
pub(crate) struct Arr1<T> {
    entries: Vec<T>,
    /// What an entry holds that was never written.
    unwritten: T,
}

impl<T: Copy + Default> Arr1<T> {
    pub(crate) fn new(n: i32) -> Self {
        Arr1 {
            entries: vec![T::default(); n.max(0) as usize],
            unwritten: T::default(),
        }
    }
    #[inline]
    pub(crate) fn at(&self, i: i32) -> Result<T> {
        self.entries.get((i - 1) as usize).copied().ok_or(Error::OutOfRange)
    }
    #[inline]
    pub(crate) fn set(&mut self, i: i32, v: T) -> Result<()> {
        *self.at_mut(i)? = v;
        Ok(())
    }
    #[inline]
    pub(crate) fn at_mut(&mut self, i: i32) -> Result<&mut T> {
        let i = usize::try_from(i).unwrap_or(0);
        if i > self.entries.len() && i <= MOST {
            self.entries.resize(i, self.unwritten);
        }
        self.entries.get_mut(i.wrapping_sub(1)).ok_or(Error::OutOfRange)
    }
    /// Init(v)
    pub(crate) fn init(&mut self, v: T) {
        self.entries.fill(v);
        self.unwritten = v;
    }
    /// Upper()
    pub(crate) fn upper(&self) -> i32 {
        self.entries.len() as i32
    }
}

/// gp_Dir2d(X, Y)
#[inline]
pub(crate) fn dir2d(x: f64, y: f64) -> Dir2d {
    let sq = x * x + y * y;
    if sq >= (1.0 - REAL_SMALL) && sq <= (1.0 + REAL_SMALL) {
        return Dir2d::from_xy_unchecked(XY::new(x, y));
    }
    let d = sq.sqrt();
    Dir2d::from_xy_unchecked(XY::new(x / d, y / d))
}

/// gp_Dir2d(gp_XY)
#[inline]
pub(crate) fn dir2d_xy(v: XY) -> Dir2d {
    dir2d(v.x(), v.y())
}

/// gp_Dir2d(gp_Vec2d)
#[inline]
pub(crate) fn dir2d_vec(v: Vec2d) -> Dir2d {
    dir2d(v.x(), v.y())
}

/// gp_Circ2d(XAxis, Radius)
#[inline]
pub(crate) fn circ2d(x_axis: &Ax2d, radius: f64) -> Circ2d {
    Circ2d::from_parts_unchecked(Ax22d::from_ax2d(x_axis, true), radius)
}

/// gp_Elips2d(MajorAxis, MajorRadius, MinorRadius)
#[inline]
pub(crate) fn elips2d(major_axis: &Ax2d, major_radius: f64, minor_radius: f64) -> Elips2d {
    Elips2d::from_parts_unchecked(Ax22d::from_ax2d(major_axis, true), major_radius, minor_radius)
}

/// gp_Hypr2d(MajorAxis, MajorRadius, MinorRadius)
#[inline]
pub(crate) fn hypr2d(major_axis: &Ax2d, major_radius: f64, minor_radius: f64) -> Hypr2d {
    Hypr2d::from_parts_unchecked(Ax22d::from_ax2d(major_axis, true), major_radius, minor_radius)
}

/// gp_Parab2d(MirrorAxis, FocalLength)
#[inline]
pub(crate) fn parab2d(mirror_axis: &Ax2d, focal: f64) -> Parab2d {
    Parab2d::from_parts_unchecked(Ax22d::from_ax2d(mirror_axis, true), focal)
}

/// std::max: the first argument unless it is smaller.
#[inline]
pub(crate) fn cmax(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// std::min: the first argument unless the second is smaller.
#[inline]
pub(crate) fn cmin(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
