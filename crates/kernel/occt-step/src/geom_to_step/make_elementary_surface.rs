// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeElementarySurface`.

use super::make_conical_surface::make_conical_surface;
use super::make_cylindrical_surface::make_cylindrical_surface;
use super::make_plane::make_plane;
use super::make_spherical_surface::make_spherical_surface;
use super::make_toroidal_surface::make_toroidal_surface;
use crate::entities::step_geom::ElementarySurface;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use occt_geom::Surface;

/// `None`: the surface is of another kind.
pub fn make_elementary_surface(
    model: &mut StepModel,
    s: &Surface,
    factors: &StepFactors,
) -> Result<Option<Ref<ElementarySurface>>> {
    Ok(Some(match s {
        Surface::Cylinder(s) => make_cylindrical_surface(model, s, factors).into(),
        Surface::Cone(s) => make_conical_surface(model, s, factors)?.into(),
        Surface::Sphere(s) => make_spherical_surface(model, s, factors).into(),
        Surface::Torus(s) => make_toroidal_surface(model, s, factors).into(),
        Surface::Plane(s) => make_plane(model, &s.pln(), factors).into(),
        _ => return Ok(None),
    }))
}
