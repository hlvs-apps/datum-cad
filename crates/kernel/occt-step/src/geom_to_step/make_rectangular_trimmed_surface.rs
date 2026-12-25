// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeRectangularTrimmedSurface`.

use super::bounded_surface;
use super::make_surface::make_surface;
use crate::entities::step_geom::RectangularTrimmedSurface;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use occt_geom::{GeomSurface, Surface};
use std::f64::consts::PI;

/// Angles are written in degrees, whatever the unit of the file is, as in OCCT. `None`: the surface it is cut from cannot
/// be written.
pub fn make_rectangular_trimmed_surface(
    model: &mut StepModel,
    s: &occt_geom::RectangularTrimmedSurface,
    factors: &StepFactors,
) -> Result<Option<Ref<RectangularTrimmedSurface>>> {
    let Some(basis_surface) = make_surface(model, s.basis_surface(), factors)? else { return Ok(None) };
    let (u1, u2, v1, v2) = s.bounds();
    let angle_fact = 180. / PI;
    let length_fact = factors.length_factor;
    let (u_fact, v_fact) = match &**s.basis_surface() {
        Surface::Cylinder(_) => (angle_fact, 1. / length_fact),
        Surface::Revolution(_) => (angle_fact, 1.),
        Surface::Torus(_) | Surface::Sphere(_) => (angle_fact, angle_fact),
        Surface::Cone(s) => (angle_fact, s.semi_angle().cos() / length_fact),
        Surface::Plane(_) => (1. / length_fact, 1. / length_fact),
        _ => (1., 1.),
    };
    Ok(Some(model.make(RectangularTrimmedSurface {
        base: bounded_surface(),
        basis_surface: Some(basis_surface),
        u1: u1 * u_fact,
        u2: u2 * u_fact,
        v1: v1 * v_fact,
        v2: v2 * v_fact,
        usense: true,
        vsense: true,
    })))
}
