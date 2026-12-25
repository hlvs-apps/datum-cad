//! Moved, turned and mirrored shapes.

use occt_brepbuilder2::modifier::Transform;
use occt_gp::{gp, Ax1, Ax2, Dir, Pnt, Trsf, Vec3};
use occt_topo::{Location, Shape};

use crate::context::OcctCtx;
use crate::error::{called, fail, Answer, Result};
use crate::history::FaceHist;
use crate::primitives::finite;
use crate::volumes::signed_volume;

const ORIGIN: Pnt = Pnt::new(0.0, 0.0, 0.0);

/// The direction of `v`, which must not be zero.
fn direction(v: [f64; 3], what: &str) -> Answer<Dir> {
    let [x, y, z] = v;
    if (x * x + y * y + z * z).sqrt() < 1e-12 {
        fail!("{what} must be non-zero");
    }
    Ok(Dir::new(x, y, z)?)
}

/// The move that `locate` makes, and every pair query with a place: a turn about an axis through the
/// origin, and then a translation. A zero axis is one of no turn.
pub(crate) fn placement(axis: [f64; 3], angle: f64, by: [f64; 3]) -> Answer<Trsf> {
    if !finite(&axis) || !angle.is_finite() || !finite(&by) {
        fail!("arguments must be finite");
    }
    let mut turn = Trsf::default();
    if angle != 0.0 {
        let axis = direction(axis, "the rotation axis")?;
        turn.set_rotation(&Ax1::new(ORIGIN, axis), angle);
    }
    let [dx, dy, dz] = by;
    let mut shift = Trsf::default();
    shift.set_translation(&Vec3::new(dx, dy, dz));
    Ok(shift.multiplied(&turn))
}

/// `s` moved by `by` without a copy of its geometry: another location of the same shape.
pub(crate) fn placed(s: &Shape, by: &Trsf) -> Shape {
    s.moved(&Location::new(by))
}

/// `s` moved by `by`, with geometry of its own.
pub(crate) fn transformed(s: &Shape, by: &Trsf) -> Answer<Shape> {
    let moved = Transform::new(s, by, true)?;
    let moved = moved.shape()?;
    if moved.is_null() {
        fail!("the move produced a null shape");
    }
    Ok(moved.clone())
}

impl OcctCtx {
    /// `h` moved by `by`, a copy of its own.
    fn push_transformed(&mut self, h: usize, by: &Trsf) -> Answer<usize> {
        let moved = transformed(self.shape(h)?, by)?;
        self.push(moved, FaceHist::Same(h))
    }

    pub fn translate(&mut self, h: usize, dx: f64, dy: f64, dz: f64) -> Result<usize> {
        called("translate", || {
            if !finite(&[dx, dy, dz]) {
                fail!("offset must be finite");
            }
            self.push_transformed(h, &placement([0.0; 3], 0.0, [dx, dy, dz])?)
        })
    }

    /// `h` turned about the Z axis (rad).
    pub fn rotate_z(&mut self, h: usize, angle: f64) -> Result<usize> {
        called("rotate_z", || {
            if !angle.is_finite() {
                fail!("angle must be finite");
            }
            let mut turn = Trsf::default();
            turn.set_rotation(&gp::OZ, angle);
            self.push_transformed(h, &turn)
        })
    }

    /// `h` turned about an axis through the origin (rad).
    pub fn rotate(&mut self, h: usize, ax: f64, ay: f64, az: f64, angle: f64) -> Result<usize> {
        called("rotate", || {
            if !finite(&[ax, ay, az, angle]) {
                fail!("axis and angle must be finite");
            }
            let axis = direction([ax, ay, az], "axis direction")?;
            let mut turn = Trsf::default();
            turn.set_rotation(&Ax1::new(ORIGIN, axis), angle);
            self.push_transformed(h, &turn)
        })
    }

    /// `h` turned about an axis through the origin and then translated, sharing its geometry.
    pub fn locate(
        &mut self,
        h: usize,
        ax: f64,
        ay: f64,
        az: f64,
        angle: f64,
        dx: f64,
        dy: f64,
        dz: f64,
    ) -> Result<usize> {
        called("locate", || {
            let by = placement([ax, ay, az], angle, [dx, dy, dz])?;
            let moved = placed(self.shape(h)?, &by);
            self.push(moved, FaceHist::Same(h))
        })
    }

    /// `h` mirrored in the plane through the origin with this normal, and right side out.
    pub fn mirror(&mut self, h: usize, nx: f64, ny: f64, nz: f64) -> Result<usize> {
        called("mirror", || {
            if !finite(&[nx, ny, nz]) {
                fail!("the plane normal must be finite");
            }
            let normal = direction([nx, ny, nz], "the plane normal")?;
            let mut flip = Trsf::default();
            flip.set_mirror_ax2(&Ax2::from_pnt_dir(ORIGIN, normal));
            let mut image = transformed(self.shape(h)?, &flip)?;
            if signed_volume(&image)? < 0.0 {
                image.reverse();
            }
            if !crate::brep::is_valid(&image)? {
                fail!("the reflected shape is not a valid solid");
            }
            self.push(image, FaceHist::Same(h))
        })
    }
}
