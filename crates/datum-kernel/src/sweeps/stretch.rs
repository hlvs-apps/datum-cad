//! The walls that a profile draws along a stretch of a spine, and the solid inside the walls of all stretches.

use occt_brepadaptor::BRepAdaptorSurface;
use occt_brepbuilder::MakeSolid;
use occt_brepbuilder2::make_wire::MakeWire;
use occt_brepfill::api::MakePipeShell;
use occt_brepfill::TypeOfContact;
use occt_geom::SurfaceType;
use occt_gp::Dir;
use occt_parallel::work;
use occt_sewing::Sewing;
use occt_shapefix::ShapeFixShapeTolerance;
use occt_topo::{Edge, Explorer, Face, Shape, ShapeEnum, Shell, Vertex, Wire};

use crate::error::{fail, Answer};
use crate::primitives::{valid_positive_solid, valid_swept_solid};
use crate::profiles::flat_face;

/// How a section keeps its place across the spine.
pub(super) enum Kept<'a> {
    /// By the bend of the spine, for a circle.
    ByBend,
    /// In the plane through this direction, as a thread is cut.
    In(Dir),
    /// Towards a second spine: to where the plane across the first one meets it.
    Towards(&'a Wire),
}

/// The walls of a stretch, and how far (mm) they may lie off the exact ones.
pub(super) struct Walls {
    pub shell: Shape,
    pub error: f64,
}

/// The wire of `edges`, one after the other.
pub(super) fn wire(edges: &[Edge]) -> Answer<Wire> {
    let made = MakeWire::from_edges(edges)?;
    if !made.is_done() {
        fail!("could not join the edges of the spine");
    }
    Ok(made.wire()?.clone())
}

/// The kernel's sweep of `sections` along `spine`, each at its vertex of it, or where the kernel finds it to
/// be. `segments`: how many pieces a wall may have along the spine, if not the kernel's own number.
pub(super) fn pipe(
    spine: &Wire,
    kept: Kept,
    sections: &[(&Shape, Option<Vertex>)],
    segments: Option<i32>,
) -> Answer<MakePipeShell> {
    let mut pipe = MakePipeShell::new(spine);
    match kept {
        Kept::ByBend => pipe.set_mode_frenet(true)?,
        Kept::In(direction) => pipe.set_mode_binormal(&direction)?,
        Kept::Towards(guide) => {
            pipe.set_mode_auxiliary_spine(guide, false, TypeOfContact::NoContact)?
        }
    }
    if let Some(segments) = segments {
        pipe.set_max_segments(segments);
    }
    for (section, place) in sections {
        work::tick();
        match place {
            Some(vertex) => pipe.add_at(section, vertex, false, false)?,
            None => pipe.add(section, false, false)?,
        }
    }
    pipe.build()?;
    if !pipe.is_done() {
        fail!("the pipe operation failed");
    }
    Ok(pipe)
}

pub(super) fn walls(pipe: &MakePipeShell) -> Walls {
    Walls {
        shell: pipe.shape().clone(),
        error: pipe.error_on_surface(),
    }
}

/// The solid of the walls of `pipe` and flat faces at both ends.
pub(super) fn capped(mut pipe: MakePipeShell) -> Answer<Shape> {
    if !pipe.make_solid()? {
        fail!("could not cap the swept shell into a solid");
    }
    let solid = valid_swept_solid(pipe.shape().clone())?;
    declare(&solid, pipe.error_on_surface(), |wall| {
        wall != SurfaceType::Plane
    })?;
    Ok(solid)
}

/// Gives the walls of `solid` the tolerance `error`. The kernel gives them 1e-7, whatever it knows of their
/// error. What is drawn to touch the exact wall (a cone on the ridge of a thread) then lies off the wall, and
/// a boolean finds dozens of small crossings where the two are one.
fn declare(solid: &Shape, error: f64, is_wall: impl Fn(SurfaceType) -> bool) -> Answer<()> {
    if !error.is_finite() || error <= 0.0 {
        return Ok(());
    }
    for face in Explorer::find(solid, ShapeEnum::Face) {
        work::tick();
        let surface = BRepAdaptorSurface::new(&Face::from_shape_unchecked(face.clone()), false)?;
        if is_wall(surface.get_type()) {
            // (Only ever larger, on the face, its edges and their vertices.)
            ShapeFixShapeTolerance.limit_tolerance(&face, error, 0.0, ShapeEnum::Shape);
        }
    }
    Ok(())
}

/// The flat face at an end of a sweep, inside the section there.
pub(super) fn cap(section: &Shape) -> Answer<Shape> {
    flat_face(&Wire::from_shape_unchecked(section.clone()))
}

/// The one solid inside the walls of all stretches and the `caps` of an open path. Two stretches have the
/// same section where they meet. `fitted_only`: other walls than splines are exact.
pub(super) fn sewn(stretches: &[Walls], caps: &[Shape], fitted_only: bool) -> Answer<Shape> {
    let mut sewing = Sewing::default();
    for walls in stretches {
        work::tick();
        for face in Explorer::find(&walls.shell, ShapeEnum::Face) {
            work::tick();
            sewing.add(&face)?;
        }
    }
    for cap in caps {
        work::tick();
        sewing.add(cap)?;
    }
    sewing.perform()?;
    if sewing.sewed_shape().is_null() || sewing.nb_free_edges() != 0 {
        fail!("could not close the sweep (its stretches do not meet)");
    }
    let shells: Vec<Shape> = Explorer::find(sewing.sewed_shape(), ShapeEnum::Shell).collect();
    let [shell] = &shells[..] else {
        fail!("the sweep did not sew into one closed shell");
    };
    let solid = MakeSolid::from_shells(&[Shell::from_shape_unchecked(shell.clone())])?;
    let solid = valid_positive_solid(solid.shape().clone())?;
    let error = stretches
        .iter()
        .map(|walls| walls.error)
        .fold(0.0, f64::max);
    declare(&solid, error, |wall| match fitted_only {
        true => wall == SurfaceType::BSplineSurface,
        false => wall != SurfaceType::Plane,
    })?;
    Ok(solid)
}
