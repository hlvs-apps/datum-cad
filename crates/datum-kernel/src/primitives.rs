//! The primitive solids.

use std::f64::consts::PI;

use occt_bop::ArgumentAnalyzer;
use occt_brepextrema::nearest::crossing_itself;
use occt_gp::{gp, Pnt};
use occt_parallel::work;
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_prim::MakeRevol;
use occt_topo::brep::tool::is_closed;
use occt_topo::{Explorer, Face, Orientation, Shape, ShapeEnum};

use crate::context::OcctCtx;
use crate::error::{called, fail, Answer, Result};
use crate::history::FaceHist;
use crate::profiles::polygon_face;
use crate::volumes::signed_volume;

/// `values` are numbers above 0. (An infinite one makes the kernel build a solid on which later
/// operations never end.)
pub(crate) fn positive(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite() && *v > 0.0)
}

pub(crate) fn finite(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite())
}

/// The volume of `solid`, negative where it is inside out. An error when it is not valid or holds none.
fn valid_volume(solid: &Shape) -> Answer<f64> {
    if solid.is_null() {
        fail!("produced a null solid");
    }
    if !crate::brep::is_valid(solid)? {
        fail!("produced an invalid solid");
    }
    let volume = signed_volume(solid)?;
    if !volume.is_finite() {
        fail!("the result has a non-finite volume");
    }
    if volume.abs() <= 1e-9 {
        fail!("the result encloses no volume");
    }
    Ok(volume)
}

/// `solid`, turned right side out. An error when it is not valid or holds no volume.
pub(crate) fn valid_positive_solid(mut solid: Shape) -> Answer<Shape> {
    if valid_volume(&solid)? < 0.0 {
        solid.reverse();
    }
    if solid.shape_type() == ShapeEnum::Solid && solid.orientation() == Orientation::Reversed {
        // The shell is turned, not the solid around it: a boolean takes a solid that is marked as
        // reversed within a compound for its complement.
        let turned = occt_topo::Builder.make_solid();
        for shell in occt_topo::topods::Iterator::of(&solid) {
            work::tick();
            occt_topo::Builder.add(&turned, &shell)?;
        }
        return Ok(turned.into_shape());
    }
    Ok(solid)
}

/// An error when the `volume` of a sweep or a loft is negative. The kernel has turned it already by what is beyond one
/// of its walls. So another wall faces the other way, and they cross. `what` names it.
pub(crate) fn require_right_side_out(volume: f64, what: &str) -> Answer<()> {
    if volume < 0.0 {
        fail!("{what} intersects itself");
    }
    Ok(())
}

/// `solid`, a sweep that the kernel has turned already. An error when it is not valid, holds no volume or crosses itself so
/// that its volume is negative.
pub(crate) fn valid_swept_solid(solid: Shape) -> Answer<Shape> {
    require_right_side_out(valid_volume(&solid)?, "the swept solid")?;
    Ok(solid)
}

/// An error when faces of `solid` cross each other. That a solid is valid does not say so. `what` names it.
pub(crate) fn require_no_crossing(solid: &Shape, what: &str) -> Answer<()> {
    let mut check = ArgumentAnalyzer::new();
    check.set_shape1(solid.clone());
    check.self_inter_mode = true;
    check.perform();
    if let Some(why) = check.failure() {
        fail!("could not check whether {what} intersects itself: {why}");
    }
    if check.has_faulty() {
        fail!("{what} intersects itself");
    }
    require_no_fold(solid, what)
}

/// An error when a face of `solid` goes through itself, as the wall of a smooth loft may between two sections, or that of a
/// sweep around a tight bend. `what` names the solid. (A face of which that cannot be told passes.)
pub(crate) fn require_no_fold(solid: &Shape, what: &str) -> Answer<()> {
    let faces = Explorer::find(solid, ShapeEnum::Face);
    let faces: Vec<Face> = faces.map(Face::from_shape_unchecked).collect();
    if let Some(place) = crossing_itself(&faces)? {
        let p = place.points[0];
        fail!(
            "{what} intersects itself at ({:.4}, {:.4}, {:.4})",
            p.x(),
            p.y(),
            p.z()
        );
    }
    Ok(())
}

/// `solid`, turned right side out: one valid solid inside one closed shell whose faces do not cross. An error
/// for anything else.
pub(crate) fn sound_solid(solid: Shape) -> Answer<Shape> {
    if solid.is_null() || solid.shape_type() != ShapeEnum::Solid {
        fail!("the surfaces did not produce one solid");
    }
    let shells: Vec<Shape> = Explorer::find(&solid, ShapeEnum::Shell).collect();
    match &shells[..] {
        [shell] if is_closed(shell) => {}
        [] | [_] => fail!("the solid has an open or missing shell"),
        _ => fail!("the solid contains more than one shell"),
    }
    let solid = valid_positive_solid(solid)?;
    require_no_crossing(&solid, "the solid")?;
    Ok(solid)
}

impl OcctCtx {
    /// A cylinder on the plane z = 0, about the Z axis.
    pub fn cylinder(&mut self, diameter: f64, height: f64) -> Result<usize> {
        called("cylinder", || {
            if !positive(&[diameter, height]) {
                fail!("diameter and height must be positive and finite");
            }
            let solid = MakeOneAxis::cylinder(diameter / 2.0, height).solid()?;
            self.push(solid.into_shape(), FaceHist::New)
        })
    }

    /// A cone about the Z axis with its base on z = 0. One of the radii may be 0.
    pub fn cone(&mut self, base_r: f64, top_r: f64, height: f64) -> Result<usize> {
        called("cone", || {
            let radii = finite(&[base_r, top_r]) && base_r.min(top_r) >= 0.0;
            if !radii || base_r.max(top_r) == 0.0 || !positive(&[height]) {
                fail!(
                    "radii must be non-negative and finite (not both zero) and height must be \
                     positive and finite"
                );
            }
            let solid = MakeOneAxis::cone(base_r, top_r, height)?.solid()?;
            self.push(solid.into_shape(), FaceHist::New)
        })
    }

    /// A box from the origin.
    pub fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> Result<usize> {
        called("box", || {
            if !positive(&[dx, dy, dz]) {
                fail!("all extents must be positive and finite");
            }
            let solid = MakeBox::new(dx, dy, dz).solid()?;
            self.push(solid.into_shape(), FaceHist::New)
        })
    }

    /// The rectangle from the Z axis to x = `width`, and from z = 0 to `height`, turned about that axis.
    pub fn revolve(&mut self, width: f64, height: f64, angle: f64) -> Result<usize> {
        called("revolve", || {
            if !positive(&[width, height]) {
                fail!("width and height must be positive and finite");
            }
            if !positive(&[angle]) || angle > 2.0 * PI + 1e-9 {
                fail!("angle must be in (0, 2*pi] and finite");
            }
            let corners = [(0.0, 0.0), (width, 0.0), (width, height), (0.0, height)];
            let face = polygon_face(corners.iter().map(|&(x, z)| Pnt::new(x, 0.0, z)))?;
            let solid = MakeRevol::new(&face, &gp::OZ, angle, false)?.shape;
            if solid.is_null() {
                fail!("produced a null solid");
            }
            self.push(solid, FaceHist::New)
        })
    }

    /// A sphere about the origin.
    pub fn sphere(&mut self, diameter: f64) -> Result<usize> {
        called("sphere", || {
            if !positive(&[diameter]) {
                fail!("the diameter must be positive and finite");
            }
            let solid = MakeOneAxis::sphere(diameter / 2.0).solid()?;
            self.push(valid_positive_solid(solid.into_shape())?, FaceHist::New)
        })
    }
}
